"""Downloads a MediaPipe Pose Landmarker model (.task) into models/ for laptop/posture_monitor.py.

    py laptop/get_pose_model.py          # full (default, about 9.4 MB)
    py laptop/get_pose_model.py lite     # about 5.8 MB: faster, less accurate
    py laptop/get_pose_model.py heavy    # about 30.7 MB: slower, more accurate

The files come from Google's MediaPipe model bucket (the links on the Pose Landmarker page,
https://developers.google.com/edge/mediapipe/solutions/vision/pose_landmarker). Version 1 is pinned, and
the size and MD5 checked, so every run gets the same file. models/*.task is git-ignored. Standard library
only: any Python 3.12+ runs it.
"""

from __future__ import annotations

import base64
import hashlib
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
URL = "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_{v}/float16/1/pose_landmarker_{v}.task"
# (bytes, base64 MD5) of version 1, as the bucket reported them on 2026-12-01.
EXPECTED = {
    "lite": (5777746, "BKdd33yBGsehpFIyZt19iA=="),
    "full": (9398198, "g4eWidNz0UO+CUyXI1Xkjg=="),
    "heavy": (30664242, "RT3sTQLMxNPOgStt6E+lFg=="),
}


def main() -> int:
    variant = sys.argv[1] if len(sys.argv) > 1 else "full"
    if variant not in EXPECTED:
        print(f"Unknown model {variant!r}: choose lite, full or heavy.")
        return 2
    size, md5 = EXPECTED[variant]
    dest = ROOT / "models" / f"pose_landmarker_{variant}.task"
    if dest.exists() and dest.stat().st_size == size:
        if base64.b64encode(hashlib.md5(dest.read_bytes()).digest()).decode() == md5:
            print(f"{dest.relative_to(ROOT)} is already there (checked).")
            return 0
    url = URL.format(v=variant)
    print(f"Downloading {url}\n  ({size / 1e6:.1f} MB) -> {dest.relative_to(ROOT)}")
    with urllib.request.urlopen(url, timeout=60) as resp:
        data = resp.read()
    got = base64.b64encode(hashlib.md5(data).digest()).decode()
    if len(data) != size or got != md5:
        print(f"Download check failed: {len(data)} bytes, MD5 {got} (expected {size} bytes, {md5}). Nothing saved.")
        return 1
    dest.parent.mkdir(exist_ok=True)
    tmp = dest.with_suffix(".part")
    tmp.write_bytes(data)
    tmp.replace(dest)
    print("Saved and checked.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
