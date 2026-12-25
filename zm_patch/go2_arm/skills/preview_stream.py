"""Lightweight HTTP MJPEG preview server & frame annotators for elevator arm skills.

Designed for zero-risk remote monitoring on Jetson NX (browser or MobaXterm X11
viewer `rebot-view`):
- Hosted persistently inside `vision_daemon` (or a local fallback thread when
  `--no-daemon`), so closing/disconnecting MobaXterm or a browser NEVER affects
  arm motion or stdout JSON purity.
- Pure standard-library `ThreadingHTTPServer` serving:
  - `GET /`            Dark-mode HTML live viewer with status badge
  - `GET /stream`      `multipart/x-mixed-replace` MJPEG stream
  - `GET /snapshot.jpg` Latest annotated JPEG frame
  - `GET /status`      JSON metadata (stage, target, state, frame_id, URLs)
"""
from __future__ import annotations

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
import os
import socket
import socketserver
import subprocess
import threading
import time
from typing import Any, Optional, Sequence

import cv2
import numpy as np

DEFAULT_PREVIEW_PORT = int(os.environ.get("REBOT_PREVIEW_PORT", "8090"))
DEFAULT_PREVIEW_HOST = os.environ.get("REBOT_PREVIEW_HOST", "0.0.0.0")
_BOUNDARY = b"rebotframe"

_INDEX_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ReBot Arm Elevator Live Preview</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0f1115; color: #e6edf3;
         display: flex; flex-direction: column; align-items: center; min-height: 100vh; padding: 14px; box-sizing: border-box; }
  header { width: 100%; max-width: 920px; display: flex; justify-content: space-between; align-items: center;
           gap: 12px; flex-wrap: wrap; margin-bottom: 10px; }
  h1 { font-size: 16px; margin: 0; font-weight: 600; color: #58a6ff; }
  .badge { font-size: 13px; padding: 4px 10px; border-radius: 999px; background: #1f2937; border: 1px solid #374151; }
  .frame-wrap { width: 100%; max-width: 920px; background: #000; border: 1px solid #30363d; border-radius: 8px;
                overflow: hidden; box-shadow: 0 8px 24px rgba(0,0,0,0.45); }
  img { width: 100%; height: auto; display: block; }
  footer { width: 100%; max-width: 920px; margin-top: 8px; font-size: 12px; color: #8b949e;
           display: flex; justify-content: space-between; flex-wrap: wrap; gap: 8px; }
  code { background: #161b22; padding: 2px 6px; border-radius: 4px; color: #c9d1d9; }
</style>
</head>
<body>
  <header>
    <h1>ReBot Arm Elevator Live Preview</h1>
    <div id="status" class="badge">Connecting...</div>
  </header>
  <div class="frame-wrap">
    <img id="stream" src="/stream" alt="ReBot Arm Live Stream">
  </div>
  <footer>
    <div id="meta">Waiting for elevator skill frame...</div>
    <div>Endpoints: <code>/stream</code> <code>/snapshot.jpg</code> <code>/status</code> | MobaXterm X11: <code>rebot-view</code></div>
  </footer>
<script>
const img = document.getElementById('stream');
img.onerror = () => { setTimeout(() => { img.src = '/stream?t=' + Date.now(); }, 1000); };
async function pollStatus() {
  try {
    const r = await fetch('/status', { cache: 'no-store' });
    if (!r.ok) return;
    const d = await r.json();
    const m = d.meta || {};
    const stage = m.stage || 'IDLE';
    const target = m.target ? (' ' + m.target) : '';
    const state = m.state || 'WAITING';
    document.getElementById('status').textContent = `[${stage}${target}] ${state}`;
    const parts = [];
    if (d.seq) parts.push('frames=' + d.seq);
    if (m.backend) parts.push('backend=' + m.backend);
    if (m.detected_floors && m.detected_floors.length) parts.push('floors=' + m.detected_floors.join(','));
    if (m.detail) parts.push(m.detail);
    document.getElementById('meta').textContent = parts.join(' | ') || 'Ready';
  } catch (e) {}
}
setInterval(pollStatus, 800);
pollStatus();
</script>
</body>
</html>
"""


def detect_lan_ips() -> list[str]:
    """Return non-loopback IPv4 addresses on this host (LAN/Wi-Fi/hotspot first)."""
    ips: list[str] = []
    # 1. Preferred outbound route IP (works without sending any network packet).
    for target in (("172.101.0.1", 80), ("10.0.0.1", 80), ("8.8.8.8", 80)):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(target)
                ip = s.getsockname()[0]
                if ip and not ip.startswith("127.") and ip not in ips:
                    ips.append(ip)
        except OSError:
            pass
    # 2. All interface IPv4 addresses via `hostname -I` (fast, Linux built-in).
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, stderr=subprocess.DEVNULL, timeout=1.0)
        for token in out.split():
            if "." in token and ":" not in token and not token.startswith("127."):
                # Deprioritize docker/link-local bridges behind real LAN/Wi-Fi IPs.
                if token not in ips:
                    ips.append(token)
    except Exception:
        pass
    # Sort so docker (172.17.x) and Go2 internal eth (192.168.123.x) appear after Wi-Fi/LAN.
    def _rank(ip: str) -> int:
        if ip.startswith("192.168.123.") or ip.startswith("172.17.") or ip.startswith("172.18."):
            return 2
        return 0

    ips.sort(key=_rank)
    return ips


def detect_lan_urls(port: int) -> list[str]:
    ips = detect_lan_ips()
    if not ips:
        return [f"http://127.0.0.1:{int(port)}/"]
    return [f"http://{ip}:{int(port)}/" for ip in ips[:3]]


def _make_standby_jpeg(message: str = "ReBot Arm Preview READY - waiting for elevator skill...") -> bytes:
    canvas = np.full((360, 640, 3), 18, dtype=np.uint8)
    cv2.rectangle(canvas, (14, 14), (626, 346), (55, 65, 81), 1)
    cv2.putText(canvas, "ReBot Arm Live Preview", (36, 155), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 190, 90), 2, cv2.LINE_AA)
    cv2.putText(canvas, message, (36, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (210, 220, 230), 1, cv2.LINE_AA)
    cv2.putText(canvas, "Browser: http://<NX_IP>:8090/   |   MobaXterm X11: rebot-view", (36, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (140, 155, 175), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return buf.tobytes() if ok else b""


class PreviewHub:
    """Thread-safe latest-frame broadcaster for HTTP MJPEG & snapshot clients."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._seq: int = 0
        self._updated_at: float = 0.0
        self._meta: dict[str, Any] = {"stage": "IDLE", "state": "WAITING"}
        self._standby_jpeg: Optional[bytes] = None

    def _standby(self) -> bytes:
        if self._standby_jpeg is None:
            self._standby_jpeg = _make_standby_jpeg()
        return self._standby_jpeg

    def update(self, jpeg_bytes: bytes, meta: Optional[dict[str, Any]] = None) -> int:
        if not jpeg_bytes:
            return self._seq
        with self._cond:
            self._jpeg = bytes(jpeg_bytes)
            self._seq += 1
            self._updated_at = time.time()
            if meta:
                self._meta = dict(meta)
            self._cond.notify_all()
            return self._seq

    def snapshot(self) -> tuple[int, bytes, dict[str, Any]]:
        with self._cond:
            jpeg = self._jpeg if self._jpeg is not None else self._standby()
            return self._seq, jpeg, dict(self._meta)

    def status(self, *, port: int, urls: list[str]) -> dict[str, Any]:
        with self._cond:
            return {
                "ok": True,
                "port": int(port),
                "urls": list(urls),
                "seq": self._seq,
                "updated_at": round(self._updated_at, 3),
                "meta": dict(self._meta),
            }

    def wait_next(self, last_seq: int, timeout_s: float = 1.0) -> tuple[int, bytes, dict[str, Any]]:
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout=max(0.05, float(timeout_s)))
            jpeg = self._jpeg if self._jpeg is not None else self._standby()
            return self._seq, jpeg, dict(self._meta)


class _ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class PreviewHTTPServer:
    """Background daemon-threaded HTTP MJPEG server wrapping a `PreviewHub`."""

    def __init__(
        self,
        *,
        host: str = DEFAULT_PREVIEW_HOST,
        port: int = DEFAULT_PREVIEW_PORT,
        hub: Optional[PreviewHub] = None,
    ) -> None:
        self.host = str(host)
        self.requested_port = int(port)
        self.hub = hub if hub is not None else PreviewHub()
        self._httpd: Optional[_ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self.bound_port: int = 0
        self.urls: list[str] = []

    @property
    def running(self) -> bool:
        return self._httpd is not None and not self._stop_event.is_set()

    def start(self) -> bool:
        if self._httpd is not None:
            return True
        hub = self.hub
        stop_event = self._stop_event
        server_ref = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt: str, *args: Any) -> None:  # pragma: no cover - quiet
                return

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    body = _INDEX_HTML.encode("utf-8")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/status":
                    body = json.dumps(
                        hub.status(port=server_ref.bound_port, urls=server_ref.urls),
                        ensure_ascii=False,
                        separators=(",", ":"),
                    ).encode("utf-8")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/snapshot.jpg":
                    _, jpeg, _ = hub.snapshot()
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpeg)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(jpeg)
                    return

                if path == "/stream":
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Age", "0")
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={_BOUNDARY.decode('ascii')}")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while not stop_event.is_set():
                            seq, jpeg, _ = hub.wait_next(last_seq, timeout_s=1.0)
                            last_seq = seq
                            header = (
                                b"--" + _BOUNDARY + b"\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                b"Content-Length: " + str(len(jpeg)).encode("ascii") + b"\r\n\r\n"
                            )
                            self.wfile.write(header)
                            self.wfile.write(jpeg)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

        try:
            self._stop_event.clear()
            httpd = _ThreadingHTTPServer((self.host, self.requested_port), _Handler)
            self.bound_port = int(httpd.server_address[1])
            self.urls = detect_lan_urls(self.bound_port)
            self._httpd = httpd
            self._thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.25}, name="rebot-preview-http", daemon=True)
            self._thread.start()
            return True
        except OSError:
            self._httpd = None
            return False

    def stop(self) -> None:
        self._stop_event.set()
        httpd = self._httpd
        self._httpd = None
        if httpd is not None:
            try:
                httpd.shutdown()
            except Exception:
                pass
            try:
                httpd.server_close()
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None


def _draw_banner(display: np.ndarray, top_line: str, sub_line: str = "", *, accent: tuple[int, int, int] = (50, 220, 90)) -> np.ndarray:
    h, w = display.shape[:2]
    bar_h = 46 if sub_line else 28
    overlay = display.copy()
    cv2.rectangle(overlay, (0, 0), (w, bar_h), (18, 22, 28), -1)
    cv2.addWeighted(overlay, 0.72, display, 0.28, 0.0, display)
    cv2.line(display, (0, bar_h), (w, bar_h), accent, 2)
    cv2.putText(display, top_line, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.56, accent, 2, cv2.LINE_AA)
    if sub_line:
        cv2.putText(display, sub_line, (10, 39), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (225, 232, 240), 1, cv2.LINE_AA)
    return display


def _resize_max_side(image: np.ndarray, max_side: int) -> tuple[np.ndarray, float, float]:
    h, w = image.shape[:2]
    if max(h, w) <= max_side:
        return image.copy(), 1.0, 1.0
    scale = float(max_side) / float(max(h, w))
    out = cv2.resize(image, (max(1, round(w * scale)), max(1, round(h * scale))))
    return out, out.shape[1] / float(w), out.shape[0] / float(h)


def _encode_jpeg(display: np.ndarray, quality: int = 75) -> bytes:
    ok, buf = cv2.imencode(".jpg", display, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else b""


def render_call_preview(
    image: np.ndarray,
    result: Any = None,
    *,
    direction: str,
    state_banner: str,
    target_ring: Any = None,
    base_point: Optional[Sequence[float]] = None,
    frame_id: int = 0,
    remaining_s: Optional[float] = None,
    max_side: int = 640,
    quality: int = 75,
) -> bytes:
    """Render annotated elevator call-button frame to compact JPEG bytes."""
    h, w = image.shape[:2]
    if result is not None:
        from elevator.call_panel_261112 import draw_result as draw_call_result

        display = draw_call_result(image, result, max_side=max_side)
        sx = display.shape[1] / float(w)
        sy = display.shape[0] / float(h)
    else:
        display, sx, sy = _resize_max_side(image, max_side)

    if target_ring is not None:
        cx = round(float(target_ring.x) * sx)
        cy = round(float(target_ring.y) * sy)
        rad = max(8, round(float(target_ring.radius) * math.sqrt(sx * sy)))
        cv2.circle(display, (cx, cy), rad + 5, (0, 255, 120), 3, cv2.LINE_AA)
        cv2.drawMarker(display, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(
            display,
            f"TARGET {direction}",
            (max(6, cx - rad), max(64, cy - rad - 12)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (0, 255, 120),
            2,
            cv2.LINE_AA,
        )

    is_err = any(tok in state_banner.upper() for tok in ("ERROR", "NOT_FOUND", "FAIL"))
    is_lock = any(tok in state_banner.upper() for tok in ("LOCK", "PRESS", "SUCCESS"))
    accent = (80, 90, 255) if is_err else ((60, 235, 110) if is_lock else (60, 210, 255))
    top = f"[CALL {direction}] {state_banner}"
    sub_parts = [f"frame={frame_id}"]
    if remaining_s is not None:
        sub_parts.append(f"rem={max(0.0, remaining_s):.1f}s")
    if result is not None:
        sub_parts.append(f"det={getattr(result, 'state', '?')}({getattr(result, 'stable_observations', 0)})")
    if base_point is not None and len(base_point) >= 3:
        sub_parts.append(f"base=({base_point[0]:.3f},{base_point[1]:.3f},{base_point[2]:.3f})m")
    _draw_banner(display, top, " | ".join(sub_parts), accent=accent)
    return _encode_jpeg(display, quality=quality)


def render_floor_preview(
    image: np.ndarray,
    result: Any = None,
    *,
    floor: str,
    state_banner: str,
    target_button: Any = None,
    detected_floors: Optional[Sequence[str]] = None,
    backend: str = "",
    base_point: Optional[Sequence[float]] = None,
    frame_id: int = 0,
    remaining_s: Optional[float] = None,
    max_side: int = 640,
    quality: int = 75,
) -> bytes:
    """Render annotated elevator cabin floor-panel frame to compact JPEG bytes."""
    h, w = image.shape[:2]
    if result is not None:
        from elevator.perception import draw_result as draw_floor_result

        annotated = draw_floor_result(image, result, offline=True, targets=(str(floor),))
        display, sx_a, sy_a = _resize_max_side(annotated, max_side)
        sx = display.shape[1] / float(w)
        sy = display.shape[0] / float(h)
        _ = (sx_a, sy_a)
    else:
        display, sx, sy = _resize_max_side(image, max_side)

    if target_button is not None and hasattr(target_button, "ring"):
        ring = target_button.ring
        cx = round(float(ring.x) * sx)
        cy = round(float(ring.y) * sy)
        rad = max(8, round(float(ring.radius) * math.sqrt(sx * sy)))
        cv2.circle(display, (cx, cy), rad + 5, (0, 255, 120), 3, cv2.LINE_AA)
        cv2.drawMarker(display, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(
            display,
            f"TARGET F{floor}",
            (max(6, cx - rad), max(64, cy - rad - 12)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (0, 255, 120),
            2,
            cv2.LINE_AA,
        )

    is_err = any(tok in state_banner.upper() for tok in ("ERROR", "NOT_FOUND", "FAIL"))
    is_lock = any(tok in state_banner.upper() for tok in ("LOCK", "PRESS", "SUCCESS"))
    accent = (80, 90, 255) if is_err else ((60, 235, 110) if is_lock else (60, 210, 255))
    top = f"[FLOOR {floor}] {state_banner}"
    sub_parts = [f"frame={frame_id}"]
    if remaining_s is not None:
        sub_parts.append(f"rem={max(0.0, remaining_s):.1f}s")
    if backend:
        sub_parts.append(f"ocr={backend}")
    if detected_floors:
        sub_parts.append("seen=" + ",".join(str(x) for x in detected_floors[:8]))
    if base_point is not None and len(base_point) >= 3:
        sub_parts.append(f"base=({base_point[0]:.3f},{base_point[1]:.3f},{base_point[2]:.3f})m")
    _draw_banner(display, top, " | ".join(sub_parts), accent=accent)
    return _encode_jpeg(display, quality=quality)
