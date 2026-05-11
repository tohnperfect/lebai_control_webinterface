#!/usr/bin/env python3
"""
Capture one color + depth snapshot from the RealSense camera service.

Saves to snapshots/<timestamp>_color.jpg and snapshots/<timestamp>_depth.png
(16-bit PNG, units = millimeters) next to this script.

Usage: python snapshot.py
"""

import base64
import time
from pathlib import Path

import cv2
import numpy as np
import requests

CAMERA_URL = "http://192.168.31.192:8000"
SAVE_DIR = Path(__file__).resolve().parent / "snapshots"
WARMUP_FRAMES = 60  # ~2 s at 30 fps; enough for auto-exposure to converge


def main():
    s = requests.Session()
    s.post(f"{CAMERA_URL}/cameras/start_all", json={
        "enable_color": True, "enable_depth": True,
        "color_config": {"width": 640, "height": 480, "fps": 30},
        "depth_config": {"width": 640, "height": 480, "fps": 30},
    })
    try:
        cams = s.get(f"{CAMERA_URL}/cameras").json()
        cid = cams[0]["serial_number"]

        # Drain stale frames. The first frame after start_all is often a
        # firmware-cached image from before the stream restart, and the
        # service may also be holding the last frame from a prior session.
        # We discard a few fetches and watch the frame_number tick forward
        # so we know the pipeline is producing live data before we save.
        last_fn = None
        fresh = 0
        for _ in range(max(WARMUP_FRAMES * 3, 30)):
            cj = s.get(f"{CAMERA_URL}/cameras/{cid}/frame/color",
                       params={"format": "jpeg"}).json()
            fn = cj.get("frame_number")
            if last_fn is not None and fn != last_fn:
                fresh += 1
                if fresh >= WARMUP_FRAMES:
                    break
            last_fn = fn

        # Color: server returns base64-encoded JPEG; write raw bytes so the
        # snapshot doesn't go through a re-encode.
        cj = s.get(f"{CAMERA_URL}/cameras/{cid}/frame/color",
                   params={"format": "jpeg"}).json()
        color_bytes = base64.b64decode(cj["data"])

        # Depth: raw uint16 in millimeters.
        dj = s.get(f"{CAMERA_URL}/cameras/{cid}/frame/depth",
                   params={"colormap": False, "format": "raw"}).json()
        depth = np.frombuffer(
            base64.b64decode(dj["data"]),
            dtype=np.dtype(dj.get("dtype", "uint16")),
        ).reshape(dj["height"], dj["width"])

        SAVE_DIR.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        color_path = SAVE_DIR / f"{ts}_color.jpg"
        depth_path = SAVE_DIR / f"{ts}_depth.png"
        color_path.write_bytes(color_bytes)
        cv2.imwrite(str(depth_path), depth)

        print(f"Saved {color_path}")
        print(f"Saved {depth_path}")
    finally:
        s.post(f"{CAMERA_URL}/cameras/stop_all")


if __name__ == "__main__":
    main()
