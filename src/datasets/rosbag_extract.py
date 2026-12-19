"""Extract stereo images and a ground-truth trajectory from a ROS1 bag into the
EuRoC/ASL layout that ORB-SLAM2's stereo example reads:

    OUT/cam0/data/<t_ns>.png, OUT/cam1/data/<t_ns>.png
    OUT/times.txt            one t_ns per line (stereo pairs only)
    OUT/groundtruth.tum      TUM trajectory from the GT topic (omitted when gt is None,
                             e.g. FusionPortable, whose GT is a separate file)
    OUT/extract_info.yaml    bag path, topics, counts, pairing tolerance

Topic names come from the dataset config, never from guesses.
Only left/right images whose header stamps differ by <= pair_tol_ns are kept.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

if __package__ in (None, ""):  # run as a script: make src/ importable
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from io_utils import savetxt_lf  # noqa: E402

TYPESTORE = get_typestore(Stores.ROS1_NOETIC)


def _stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def _image_bytes(msg, msgtype: str) -> bytes:
    """Return an encoded image (PNG/JPEG bytes) for writing to disk."""
    if msgtype == "sensor_msgs/msg/CompressedImage":
        return bytes(msg.data)
    if msgtype == "sensor_msgs/msg/Image":
        import cv2  # optional dependency, only for raw images

        enc = msg.encoding.lower()
        dtype = np.uint16 if "16" in enc else np.uint8
        ch = {"mono8": 1, "mono16": 1, "bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4}.get(enc)
        if ch is None:
            raise ValueError(f"unsupported raw encoding {msg.encoding}")
        img = np.frombuffer(bytes(msg.data), dtype=dtype).reshape(msg.height, msg.width, ch)
        if enc == "rgb8":
            img = img[..., ::-1]
        ok, buf = cv2.imencode(".png", img)
        if not ok:
            raise IOError("PNG encoding failed")
        return buf.tobytes()
    raise ValueError(f"unsupported image type {msgtype}")


def _pose_of(msg, msgtype: str):
    if msgtype == "nav_msgs/msg/Odometry":
        pose = msg.pose.pose
    elif msgtype == "geometry_msgs/msg/PoseStamped":
        pose = msg.pose
    else:
        raise ValueError(f"unsupported GT type {msgtype}")
    p, o = pose.position, pose.orientation
    return [p.x, p.y, p.z], [o.x, o.y, o.z, o.w]


def extract(bag: Path, out: Path, left: str, right: str, gt: str | None, pair_tol_ns: int = 1_000_000,
            ext: str | None = None) -> dict:
    out = Path(out)
    (out / "cam0" / "data").mkdir(parents=True, exist_ok=True)
    (out / "cam1" / "data").mkdir(parents=True, exist_ok=True)
    lefts, rights, gt_rows, types = {}, {}, [], {}
    with Reader(bag) as reader:
        wanted = {left, right} | ({gt} if gt else set())
        conns = [c for c in reader.connections if c.topic in wanted]
        found = {c.topic for c in conns}
        missing = wanted - found
        if missing:
            avail = sorted({c.topic for c in reader.connections})
            raise KeyError(f"topics not in bag: {sorted(missing)}; available: {avail}")
        for conn, _t, raw in reader.messages(connections=conns):
            msg = TYPESTORE.deserialize_ros1(raw, conn.msgtype)
            types[conn.topic] = conn.msgtype
            if conn.topic == gt:
                p, q = _pose_of(msg, conn.msgtype)
                gt_rows.append([_stamp_ns(msg) * 1e-9, *p, *q])
                continue
            stamp = _stamp_ns(msg)
            data = _image_bytes(msg, conn.msgtype)
            suffix = ext or (".jpg" if data[:2] == b"\xff\xd8" else ".png")
            side = "cam0" if conn.topic == left else "cam1"
            fname = out / side / "data" / f"{stamp}{suffix}"
            fname.write_bytes(data)
            (lefts if side == "cam0" else rights)[stamp] = fname

    # Pair left/right by nearest stamp within tolerance; rename right to the left stamp.
    r_stamps = np.array(sorted(rights), dtype=np.int64)
    pairs = []
    for ls in sorted(lefts):
        if len(r_stamps) == 0:
            break
        k = int(np.searchsorted(r_stamps, ls))
        best = min((c for c in (k - 1, k) if 0 <= c < len(r_stamps)), key=lambda c: abs(r_stamps[c] - ls))
        if abs(int(r_stamps[best]) - ls) <= pair_tol_ns:
            pairs.append((ls, int(r_stamps[best])))
    paired_right = {}
    for ls, rs in pairs:
        src = rights[rs]
        dst = src.with_name(f"{ls}{src.suffix}")
        if src != dst:
            src.replace(dst)
        paired_right[rs] = dst
    unpaired = [lefts[s] for s in lefts if s not in {p[0] for p in pairs}]
    unpaired += [rights[s] for s in rights if s not in paired_right]
    for f in unpaired:
        f.unlink(missing_ok=True)

    (out / "times.txt").write_text("".join(f"{ls}\n" for ls, _ in pairs), newline="\n")
    gt_arr = np.array(sorted(gt_rows), dtype=float)
    if len(gt_arr):
        # Drop exact duplicate stamps (keep first) so the trajectory is strictly increasing.
        _, first = np.unique(gt_arr[:, 0], return_index=True)
        gt_arr = gt_arr[np.sort(first)]
    if gt:
        savetxt_lf(out / "groundtruth.tum", gt_arr, fmt="%.9f")
    info = {
        "bag": str(bag), "topics": {"left": left, "right": right, "gt": gt},
        "msgtypes": types, "pair_tol_ns": pair_tol_ns,
        "n_left": len(lefts), "n_right": len(rights), "n_pairs": len(pairs),
        "n_gt": int(len(gt_arr)),
    }
    (out / "extract_info.yaml").write_text(yaml.safe_dump(info, sort_keys=False), newline="\n")
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", required=True, help="dataset yaml with bag path and topics")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text())
    info = extract(Path(cfg["bag"]), Path(args.out), cfg["topics"]["left"], cfg["topics"]["right"],
                   cfg["topics"].get("gt"), int(cfg.get("pair_tol_ns", 1_000_000)))
    print(yaml.safe_dump(info, sort_keys=False))


if __name__ == "__main__":
    main()
