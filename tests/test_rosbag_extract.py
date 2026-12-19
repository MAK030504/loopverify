"""Extractor test on a synthetic ROS1 bag (CSE-style topics and message types)."""
import numpy as np
import pytest
import yaml
from rosbags.rosbag1 import Writer

from datasets.rosbag_extract import TYPESTORE, extract
from datasets.trajectory import load_tum

T = TYPESTORE.types
FAKE_JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 16


def _header(ns, frame="cam"):
    return T["std_msgs/msg/Header"](seq=0, stamp=T["builtin_interfaces/msg/Time"](sec=ns // 10**9, nanosec=ns % 10**9),
                                    frame_id=frame)


def _cimg(ns):
    return T["sensor_msgs/msg/CompressedImage"](header=_header(ns), format="jpeg",
                                                data=np.frombuffer(FAKE_JPEG, dtype=np.uint8))


def _odom(ns, x):
    P, Q = T["geometry_msgs/msg/Point"], T["geometry_msgs/msg/Quaternion"]
    pose = T["geometry_msgs/msg/Pose"](position=P(x=x, y=0.0, z=0.0), orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0))
    pwc = T["geometry_msgs/msg/PoseWithCovariance"](pose=pose, covariance=np.zeros(36))
    V3 = T["geometry_msgs/msg/Vector3"]
    tw = T["geometry_msgs/msg/Twist"](linear=V3(x=0.0, y=0.0, z=0.0), angular=V3(x=0.0, y=0.0, z=0.0))
    twc = T["geometry_msgs/msg/TwistWithCovariance"](twist=tw, covariance=np.zeros(36))
    return T["nav_msgs/msg/Odometry"](header=_header(ns, "world"), child_frame_id="base", pose=pwc, twist=twc)


@pytest.fixture
def bag(tmp_path):
    path = tmp_path / "test.bag"
    with Writer(path) as w:
        cl = w.add_connection("/carter/rgb_left/compressed", "sensor_msgs/msg/CompressedImage", typestore=TYPESTORE)
        cr = w.add_connection("/carter/rgb_right/compressed", "sensor_msgs/msg/CompressedImage", typestore=TYPESTORE)
        cg = w.add_connection("/carter/gt_pose", "nav_msgs/msg/Odometry", typestore=TYPESTORE)
        base = 1_700_000_000 * 10**9
        for k in range(5):
            ns = base + k * 33_333_333
            w.write(cl, ns, TYPESTORE.serialize_ros1(_cimg(ns), "sensor_msgs/msg/CompressedImage"))
            if k != 2:  # right image of frame 2 is missing -> that pair must be dropped
                rns = ns + 200_000  # 0.2 ms offset, inside tolerance
                w.write(cr, rns, TYPESTORE.serialize_ros1(_cimg(rns), "sensor_msgs/msg/CompressedImage"))
        for k in range(20):
            ns = base + k * 8_333_333
            w.write(cg, ns, TYPESTORE.serialize_ros1(_odom(ns, 0.1 * k), "nav_msgs/msg/Odometry"))
    return path


def test_extract_pairs_and_gt(bag, tmp_path):
    out = tmp_path / "out"
    info = extract(bag, out, "/carter/rgb_left/compressed", "/carter/rgb_right/compressed", "/carter/gt_pose")
    assert info["n_left"] == 5 and info["n_right"] == 4 and info["n_pairs"] == 4
    stamps = [int(s) for s in (out / "times.txt").read_text().split()]
    assert len(stamps) == 4
    for s in stamps:  # right image renamed to the left stamp
        assert (out / "cam0" / "data" / f"{s}.jpg").read_bytes() == FAKE_JPEG
        assert (out / "cam1" / "data" / f"{s}.jpg").exists()
    assert len(list((out / "cam0" / "data").iterdir())) == 4  # unpaired left removed
    gt = load_tum(out / "groundtruth.tum")
    assert len(gt) == 20 and gt.p[-1, 0] == pytest.approx(1.9)
    assert yaml.safe_load((out / "extract_info.yaml").read_text())["n_gt"] == 20


def test_text_outputs_use_lf(bag, tmp_path):
    """ORB-SLAM2 reads "<stamp>\\r" as a file name if times.txt has CRLF endings (LOG.md M2.7)."""
    out = tmp_path / "out"
    extract(bag, out, "/carter/rgb_left/compressed", "/carter/rgb_right/compressed", "/carter/gt_pose")
    for name in ("times.txt", "groundtruth.tum", "extract_info.yaml"):
        data = (out / name).read_bytes()
        assert data and b"\r" not in data, name
    names = {f.stem for f in (out / "cam0" / "data").iterdir()}
    assert set((out / "times.txt").read_bytes().decode().split("\n")[:-1]) == names


def test_missing_topic_raises(bag, tmp_path):
    with pytest.raises(KeyError, match="not in bag"):
        extract(bag, tmp_path / "o", "/nope", "/carter/rgb_right/compressed", "/carter/gt_pose")


def test_extract_without_gt_topic(bag, tmp_path):
    out = tmp_path / "o"
    info = extract(bag, out, "/carter/rgb_left/compressed", "/carter/rgb_right/compressed", None)
    assert info["n_pairs"] > 0 and info["n_gt"] == 0
    assert not (out / "groundtruth.tum").exists()
