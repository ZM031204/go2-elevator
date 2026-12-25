#!/usr/bin/env python3
"""Standalone X11 / MobaXterm live viewer for ReBot Arm MJPEG preview stream.

Completely decoupled from arm motion and navigation processes: closing the
window, pressing Q/Esc, or losing MobaXterm SSH/X11 never interrupts the robot.

Usage in a MobaXterm SSH tab (X11 forwarding enabled by default in MobaXterm):
    rebot-view
    rebot-view --port 8090
    rebot-view --url http://172.101.2.225:8090/stream
"""
from __future__ import annotations

import argparse
import os
import sys
import time
import urllib.error
import urllib.request

import cv2
import numpy as np


def _make_wait_frame(url: str, status_text: str) -> np.ndarray:
    canvas = np.full((360, 640, 3), 20, dtype=np.uint8)
    cv2.rectangle(canvas, (12, 12), (628, 348), (60, 75, 95), 1)
    cv2.putText(canvas, "ReBot Arm Live Preview (MobaXterm X11)", (28, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 195, 90), 2, cv2.LINE_AA)
    cv2.putText(canvas, f"Stream: {url}", (28, 175), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (220, 230, 240), 1, cv2.LINE_AA)
    cv2.putText(canvas, status_text[:72], (28, 215), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (120, 210, 255), 1, cv2.LINE_AA)
    cv2.putText(canvas, "Auto-reconnecting... Press Q or Esc to quit (safe for robot).", (28, 275), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (150, 165, 185), 1, cv2.LINE_AA)
    return canvas


def _iter_mjpeg_frames(url: str, timeout_s: float = 5.0):
    req = urllib.request.Request(url, headers={"User-Agent": "rebot-view/1.0"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        buf = bytearray()
        while True:
            chunk = resp.read(16384)
            if not chunk:
                break
            buf.extend(chunk)
            while True:
                soi = buf.find(b"\xff\xd8")
                if soi < 0:
                    if len(buf) > 1024 * 1024:
                        del buf[:-2]
                    break
                eoi = buf.find(b"\xff\xd9", soi + 2)
                if eoi < 0:
                    if soi > 0:
                        del buf[:soi]
                    break
                jpg = bytes(buf[soi : eoi + 2])
                del buf[: eoi + 2]
                yield jpg


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Standalone MobaXterm X11 viewer for ReBot Arm MJPEG preview")
    p.add_argument("--host", default="127.0.0.1", help="Preview server host (default 127.0.0.1 on NX)")
    p.add_argument("--port", type=int, default=int(os.environ.get("REBOT_PREVIEW_PORT", "8090")))
    p.add_argument("--url", default=None, help="Full MJPEG stream URL (overrides --host/--port)")
    p.add_argument("--window", default="ReBot Arm Elevator Preview (Q/Esc quit)")
    args = p.parse_args(argv)

    if not os.environ.get("DISPLAY"):
        print(
            "[rebot-view] ERROR: DISPLAY is not set. In MobaXterm, ensure 'X11-Forwarding' is enabled "
            "in SSH session settings, or open http://<NX_IP>:8090/ directly in your Windows browser.",
            file=sys.stderr,
            flush=True,
        )
        return 1

    url = args.url or f"http://{args.host}:{args.port}/stream"
    print(f"[rebot-view] Connecting to {url} (DISPLAY={os.environ.get('DISPLAY')})...", file=sys.stderr, flush=True)
    cv2.namedWindow(args.window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(args.window, 760, 520)

    try:
        while True:
            cv2.imshow(args.window, _make_wait_frame(url, "Waiting for vision_daemon / elevator skill..."))
            key = cv2.waitKey(80) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                return 0
            try:
                for jpg in _iter_mjpeg_frames(url, timeout_s=4.0):
                    arr = np.frombuffer(jpg, dtype=np.uint8)
                    frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if frame is not None:
                        cv2.imshow(args.window, frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q"), ord("Q")):
                        return 0
                    if cv2.getWindowProperty(args.window, cv2.WND_PROP_VISIBLE) < 1:
                        return 0
            except (urllib.error.URLError, TimeoutError, OSError) as exc:
                cv2.imshow(args.window, _make_wait_frame(url, f"Standby: {exc}"))
                for _ in range(10):
                    key = cv2.waitKey(80) & 0xFF
                    if key in (27, ord("q"), ord("Q")):
                        return 0
                    if cv2.getWindowProperty(args.window, cv2.WND_PROP_VISIBLE) < 1:
                        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
