"""Extract one EuRoC sequence from the official ETH Research Collection zip
using HTTP range requests, so the whole archive (about 12 GB for Machine
Hall) is not downloaded.

Source record: https://doi.org/10.3929/ethz-b-000690084
Licence stated there: "In Copyright - Non-Commercial Use Permitted".

Usage:
    python scripts/fetch_euroc_seq.py --list
    python scripts/fetch_euroc_seq.py --member MH_01_easy --only MH_01_easy.zip --out data/euroc
"""
import argparse
import io
import os
import subprocess
import sys
import zipfile

ARCHIVES = {
    # Name on the record page -> bitstream download URL (checked 2026-12-18).
    "machine_hall": "https://www.research-collection.ethz.ch/server/api/core/"
                    "bitstreams/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content",
}


class HttpRangeFile(io.RawIOBase):
    """Read-only, seekable file object backed by HTTP range requests."""

    def __init__(self, url):
        # Range reads go through curl: on this machine Python's OpenSSL store
        # rejects the server's chain while curl (Windows store) accepts it.
        # Certificate verification stays on in both.
        self.url = url
        # HEAD returns no Content-Length here; a 1-byte range request returns
        # "Content-Range: bytes 0-0/<total>".
        head = subprocess.run(["curl", "-sSfL", "--max-time", "60", "-r", "0-0",
                               "-D", "-", "-o", os.devnull, url],
                              check=True, capture_output=True, text=True).stdout
        ranges = [l.split("/")[-1].strip() for l in head.splitlines()
                  if l.lower().startswith("content-range:")]
        if not ranges:
            raise IOError("server did not return Content-Range; cannot read remotely")
        self.size = int(ranges[-1])
        self.pos = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=io.SEEK_SET):
        base = {io.SEEK_SET: 0, io.SEEK_CUR: self.pos, io.SEEK_END: self.size}[whence]
        self.pos = base + offset
        return self.pos

    def read(self, n=-1):
        if n is None or n < 0:
            n = self.size - self.pos
        if n == 0 or self.pos >= self.size:
            return b""
        end = min(self.pos + n, self.size) - 1
        data = subprocess.run(["curl", "-sSfL", "--retry", "3", "--max-time", "600",
                               "-r", f"{self.pos}-{end}", self.url],
                              check=True, capture_output=True).stdout
        if len(data) != end - self.pos + 1:
            raise IOError(f"expected {end - self.pos + 1} bytes, got {len(data)}")
        self.pos += len(data)
        return data

    def readinto(self, b):
        data = self.read(len(b))
        b[: len(data)] = data
        return len(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--archive", default="machine_hall", choices=sorted(ARCHIVES))
    ap.add_argument("--list", action="store_true", help="list top-level entries and sizes")
    ap.add_argument("--member", help="path prefix inside the zip to extract, e.g. MH_01_easy")
    ap.add_argument("--only", help="keep only entries whose name ends with this, e.g. .zip")
    ap.add_argument("--out", default="data/euroc")
    args = ap.parse_args()

    f = io.BufferedReader(HttpRangeFile(ARCHIVES[args.archive]), buffer_size=8 << 20)
    zf = zipfile.ZipFile(f)
    infos = zf.infolist()
    if args.list:
        totals = {}
        for i in infos:
            parts = i.filename.split("/")
            key = "/".join(parts[:2]) if len(parts) > 2 else i.filename
            totals[key] = totals.get(key, 0) + i.compress_size
        for k, v in sorted(totals.items()):
            print(f"{v / 1e6:12.1f} MB  {k}")
        return
    if not args.member:
        sys.exit("give --list or --member")
    sel = [i for i in infos if args.member in i.filename.split("/")
           and not i.filename.endswith(("/", ".DS_Store"))
           and (args.only is None or i.filename.endswith(args.only))]
    if not sel:
        sys.exit(f"no entries contain path component {args.member!r}")
    print(f"extracting {len(sel)} entries, {sum(i.compress_size for i in sel) / 1e6:.1f} MB compressed")
    os.makedirs(args.out, exist_ok=True)
    for k, i in enumerate(sel):
        zf.extract(i, args.out)
        if k % 500 == 0:
            print(f"  {k}/{len(sel)} {i.filename}", flush=True)
    print("done")


if __name__ == "__main__":
    main()
