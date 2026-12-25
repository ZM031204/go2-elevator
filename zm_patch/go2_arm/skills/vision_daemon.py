"""Local Unix-socket vision prewarm daemon and client for elevator/grasp skills.

Design goals:
- Warm up lightweight PP-OCRv6 (`geometry_only=True`) immediately (~0.8-1.5s),
  making `arm_press_elevator_floor` zero-cold-start after `arm_press_elevator_call`.
- Order-independent: if `arm_press_elevator_floor` is invoked directly without
  calling `arm_press_elevator_call` first, it starts the daemon asynchronously in
  parallel with arm enable + head-up (~2.5s), hiding warmup completely.
- Optional background YOLO prewarm (`--preload-yolo`) for future post-elevator
  grasping skills without blocking OCR readiness.
- Automatic idle shutdown (default 15 min) to free GPU VRAM when no skills run.
- Pure standard-library Unix socket protocol (length-prefixed JSON + optional raw
  BGR image bytes) with automatic local fallback on the client side.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any, Optional

import numpy as np

from .preview_stream import DEFAULT_PREVIEW_PORT, PreviewHTTPServer

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

DEFAULT_IDLE_TIMEOUT_S = 900.0
_HEADER = struct.Struct("!II")  # (json_len, binary_len)
_MAX_JSON_BYTES = 8 * 1024 * 1024
_MAX_BIN_BYTES = 32 * 1024 * 1024


def default_socket_path() -> str:
    env_path = os.environ.get("REBOT_VISION_SOCKET")
    if env_path:
        return env_path
    return f"/tmp/rebot_arm_vision_daemon_{os.getuid()}.sock"


def default_log_path() -> Path:
    return Path(f"/tmp/rebot_arm_vision_daemon_{os.getuid()}.log")


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    if isinstance(obj, Path):
        return str(obj)
    if isinstance(obj, (set, frozenset)):
        return list(obj)
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


def _send_packet(conn: socket.socket, meta: dict[str, Any], payload: bytes = b"") -> None:
    meta_bytes = json.dumps(meta, ensure_ascii=False, separators=(",", ":"), default=_json_default).encode("utf-8")
    conn.sendall(_HEADER.pack(len(meta_bytes), len(payload)))
    conn.sendall(meta_bytes)
    if payload:
        conn.sendall(payload)


def _recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("vision daemon socket closed unexpectedly")
        buf.extend(chunk)
    return bytes(buf)


def _recv_packet(conn: socket.socket) -> tuple[dict[str, Any], bytes]:
    raw_hdr = _recv_exact(conn, _HEADER.size)
    meta_len, bin_len = _HEADER.unpack(raw_hdr)
    if meta_len > _MAX_JSON_BYTES or bin_len > _MAX_BIN_BYTES:
        raise ValueError(f"oversized daemon packet: meta={meta_len}, bin={bin_len}")
    meta = json.loads(_recv_exact(conn, meta_len).decode("utf-8"))
    payload = _recv_exact(conn, bin_len) if bin_len > 0 else b""
    return meta, payload


def serialize_frame_result(result: Any) -> dict[str, Any]:
    """Losslessly serialize elevator.perception.FrameResult into JSON-safe dict."""
    buttons = []
    for b in result.buttons:
        buttons.append(
            {
                "ring": [float(b.ring.x), float(b.ring.y), float(b.ring.radius), float(b.ring.edge_support)],
                "text": b.text,
                "confidence": None if b.confidence is None else float(b.confidence),
                "text_bbox": None if b.text_bbox is None else [int(v) for v in b.text_bbox],
                "variants": [[str(t), float(s)] for t, s in (b.variants or [])],
                "status": str(b.status),
                "observations": int(b.observations),
                "text_region_source": str(b.text_region_source),
            }
        )
    return {
        "captured_at": float(result.captured_at),
        "image_shape": [int(result.image_shape[0]), int(result.image_shape[1])],
        "panel_bbox": None if result.panel_bbox is None else [int(v) for v in result.panel_bbox],
        "panel_source": str(result.panel_source),
        "buttons": buttons,
        "yolo_detections": list(result.yolo_detections),
        "timings_ms": {str(k): float(v) for k, v in result.timings_ms.items()},
        "errors": [str(e) for e in result.errors],
        "tracking": result.tracking,
        "ocr_backend": result.ocr_backend,
    }


def deserialize_frame_result(data: dict[str, Any]) -> Any:
    """Reconstruct elevator.perception.FrameResult from serialized dict."""
    from elevator.perception import ButtonObservation, FrameResult, Ring

    buttons = []
    for item in data.get("buttons", []):
        rx, ry, rr, re = item["ring"]
        bbox = item.get("text_bbox")
        buttons.append(
            ButtonObservation(
                ring=Ring(float(rx), float(ry), float(rr), float(re)),
                text=item.get("text"),
                confidence=item.get("confidence"),
                text_bbox=None if bbox is None else tuple(int(v) for v in bbox),
                variants=[(str(t), float(s)) for t, s in item.get("variants", [])],
                status=str(item.get("status", "NO_TEXT")),
                observations=int(item.get("observations", 0)),
                text_region_source=str(item.get("text_region_source", "bright_glyph_components")),
            )
        )
    pb = data.get("panel_bbox")
    shape = data.get("image_shape", [0, 0])
    return FrameResult(
        captured_at=float(data["captured_at"]),
        image_shape=(int(shape[0]), int(shape[1])),
        panel_bbox=None if pb is None else tuple(int(v) for v in pb),
        panel_source=str(data.get("panel_source", "NO_PANEL")),
        buttons=buttons,
        yolo_detections=list(data.get("yolo_detections", [])),
        timings_ms={str(k): float(v) for k, v in data.get("timings_ms", {}).items()},
        errors=[str(e) for e in data.get("errors", [])],
        tracking=dict(data.get("tracking", {})),
        ocr_backend=dict(data.get("ocr_backend", {})),
    )


def auto_detect_ocr_engine(project_root: Path) -> Optional[Path]:
    """Return Jetson TensorRT PP-OCRv6 engine path when native engine + .so exist."""
    engine = project_root / "models" / "261120_ppocrv6_tensorrt" / "PP-OCRv6_rec_small.engine"
    lib = project_root / "models" / "261120_ppocrv6_tensorrt" / "librebot_ocr_trt.so"
    if engine.is_file() and lib.is_file():
        return engine
    return None


def auto_detect_yolo_engine(project_root: Path) -> Optional[Path]:
    engine = project_root / "models" / "261120_yoloe_tensorrt" / "yoloe-26l-seg.engine"
    lib = project_root / "models" / "261120_yoloe_tensorrt" / "librebot_yolo_trt.so"
    if engine.is_file() and lib.is_file():
        return engine
    return None


def reset_panel_detector(detector: Any) -> None:
    """Reset FastPanelPerception (`request_refresh`) or legacy detectors (`reset`)."""
    if hasattr(detector, "request_refresh"):
        detector.request_refresh()
    elif hasattr(detector, "reset"):
        detector.reset()


def build_panel_detector(
    cfg: dict[str, Any],
    options: dict[str, Any],
    *,
    ocr_device: Optional[str] = None,
    ocr_engine: Optional[Path] = None,
    project_root: Path = PROJECT_ROOT,
) -> Any:
    """Create FastPanelPerception with geometry_only=True (zero YOLO overhead)."""
    from elevator.panel_261112 import FastPanelPerception

    ocr_cfg = options.get("ocr", {})
    model_dir = ocr_cfg.get("model_dir")
    resolved_model_dir = None
    if model_dir:
        p = Path(model_dir)
        resolved_model_dir = p if p.is_absolute() else (project_root / p)

    effective_device = ocr_device or str(ocr_cfg.get("device", "auto"))
    effective_engine = ocr_engine if ocr_engine is not None else auto_detect_ocr_engine(project_root)

    args = SimpleNamespace(
        device=str((cfg.get("yolo") or {}).get("device", "0")),
        roi=None,
        max_side=1200,
        geometry_only=True,
        workflow_evidence=True,
        ocr_threads=4,
        ocr_min_score=float(ocr_cfg.get("min_confidence", 0.70)),
        ocr_device=effective_device,
        ocr_gpu_index=int(ocr_cfg.get("gpu_index", 0)),
        ocr_model_dir=resolved_model_dir,
        ocr_engine=effective_engine,
        ocr_preprocessing=str(ocr_cfg.get("preprocessing", "bright_dark")),
        ocr_buttons_per_update=int(ocr_cfg.get("buttons_per_update", 6)),
        ocr_refresh_s=float(ocr_cfg.get("refresh_s", 2.0)),
    )
    return FastPanelPerception(cfg, args)


class VisionDaemonServer:
    """Local Unix-socket server keeping OCR (and optional YOLO) warm across skills."""

    def __init__(
        self,
        socket_path: str,
        *,
        config_path: Path,
        workflow_path: Path,
        ocr_device: Optional[str] = None,
        ocr_engine: Optional[Path] = None,
        preload_yolo: bool = False,
        idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
        detector_factory: Any = None,
        enable_preview: bool = True,
        preview_port: int = DEFAULT_PREVIEW_PORT,
    ) -> None:
        self.socket_path = str(socket_path)
        self.config_path = Path(config_path)
        self.workflow_path = Path(workflow_path)
        self.ocr_device = ocr_device
        self.ocr_engine = ocr_engine
        self.preload_yolo = bool(preload_yolo)
        self.idle_timeout_s = max(1.0, float(idle_timeout_s))
        self._detector_factory = detector_factory
        self.enable_preview = bool(enable_preview)
        self.preview_port = int(preview_port)

        self._started_at = time.monotonic()
        self._last_activity = self._started_at
        self._stop_event = threading.Event()
        self._ocr_ready_event = threading.Event()
        self._proc_lock = threading.Lock()

        self._panel: Any = None
        self._yolo_model: Any = None
        self._ocr_error: Optional[str] = None
        self._yolo_error: Optional[str] = None
        self._ocr_load_s: Optional[float] = None
        self._yolo_load_s: Optional[float] = None
        self._server_sock: Optional[socket.socket] = None
        self._preview_server: Optional[PreviewHTTPServer] = None
        self._requests_handled = 0

    def _init_models(self) -> None:
        t0 = time.perf_counter()
        cfg = None
        try:
            if self._detector_factory is not None:
                self._panel = self._detector_factory()
            else:
                from elevator import app

                cfg = app.read_yaml(self.config_path)
                options = app.load_workflow(self.workflow_path)
                self._panel = build_panel_detector(
                    cfg,
                    options,
                    ocr_device=self.ocr_device,
                    ocr_engine=self.ocr_engine,
                )
            self._ocr_load_s = round(time.perf_counter() - t0, 3)
            print(
                f"[VisionDaemon] OCR ready in {self._ocr_load_s:.2f}s "
                f"backend={getattr(self._panel, 'backend_info', {})}",
                file=sys.stderr,
                flush=True,
            )
        except Exception as exc:
            self._ocr_error = f"{type(exc).__name__}: {exc}"
            print(f"[VisionDaemon] OCR init failed: {self._ocr_error}", file=sys.stderr, flush=True)
        finally:
            self._ocr_ready_event.set()

        if self.preload_yolo and not self._stop_event.is_set():
            t1 = time.perf_counter()
            try:
                from elevator import app
                from utils.yolo_utils import load_yolo

                if cfg is None:
                    cfg = app.read_yaml(self.config_path)
                yolo_engine = auto_detect_yolo_engine(PROJECT_ROOT)
                if yolo_engine is not None:
                    from elevator.tensorrt_yolo import TensorRTYolo
                    from utils.yolo_utils import resolve_yolo_model_path

                    yolo_cfg = cfg.get("yolo", {})
                    model_path = resolve_yolo_model_path(yolo_cfg.get("model_name", ""), PROJECT_ROOT)
                    classes = list(yolo_cfg.get("custom_classes", [])) if yolo_cfg.get("use_world", True) else []
                    self._yolo_model = TensorRTYolo(
                        yolo_engine, model_path, classes, str(yolo_cfg.get("device", "0"))
                    )
                else:
                    self._yolo_model, _ = load_yolo(cfg, project_root=PROJECT_ROOT)
                self._yolo_load_s = round(time.perf_counter() - t1, 3)
                print(f"[VisionDaemon] YOLO prewarmed in {self._yolo_load_s:.2f}s", file=sys.stderr, flush=True)
            except Exception as exc:
                self._yolo_error = f"{type(exc).__name__}: {exc}"
                print(f"[VisionDaemon] YOLO prewarm failed: {self._yolo_error}", file=sys.stderr, flush=True)

    def _status_payload(self) -> dict[str, Any]:
        preview_running = bool(self._preview_server is not None and self._preview_server.running)
        return {
            "ok": True,
            "pid": os.getpid(),
            "socket": self.socket_path,
            "ocr_ready": bool(self._panel is not None),
            "ocr_error": self._ocr_error,
            "ocr_load_s": self._ocr_load_s,
            "yolo_ready": bool(self._yolo_model is not None),
            "yolo_error": self._yolo_error,
            "yolo_load_s": self._yolo_load_s,
            "backend": getattr(self._panel, "backend_info", {}) if self._panel is not None else {},
            "preview_running": preview_running,
            "preview_port": self._preview_server.bound_port if preview_running and self._preview_server is not None else 0,
            "preview_urls": list(self._preview_server.urls) if preview_running and self._preview_server is not None else [],
            "uptime_s": round(time.monotonic() - self._started_at, 2),
            "idle_s": round(time.monotonic() - self._last_activity, 2),
            "idle_timeout_s": self.idle_timeout_s,
            "requests_handled": self._requests_handled,
        }

    def _handle_client(self, conn: socket.socket) -> None:
        with conn:
            conn.settimeout(30.0)
            try:
                req, payload = _recv_packet(conn)
            except Exception as exc:
                try:
                    _send_packet(conn, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})
                except Exception:
                    pass
                return

            self._last_activity = time.monotonic()
            op = str(req.get("op", ""))

            if op == "ping":
                _send_packet(conn, self._status_payload())
                return

            if op == "shutdown":
                _send_packet(conn, {"ok": True, "stopping": True, "pid": os.getpid()})
                self._stop_event.set()
                return

            if op == "publish_preview":
                if self._preview_server is None or not self._preview_server.running:
                    _send_packet(conn, {"ok": False, "error": "preview server not running"})
                    return
                seq = self._preview_server.hub.update(payload, req.get("meta"))
                _send_packet(
                    conn,
                    {
                        "ok": True,
                        "seq": seq,
                        "preview_port": self._preview_server.bound_port,
                        "preview_urls": list(self._preview_server.urls),
                    },
                )
                return

            if op == "reset_panel":
                wait_s = float(req.get("wait_ready_s", 10.0))
                self._ocr_ready_event.wait(timeout=max(0.1, wait_s))
                if self._panel is None:
                    _send_packet(conn, {"ok": False, "error": self._ocr_error or "OCR detector not ready"})
                    return
                try:
                    with self._proc_lock:
                        reset_panel_detector(self._panel)
                    self._requests_handled += 1
                    _send_packet(conn, {"ok": True})
                except Exception as exc:
                    _send_packet(conn, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})
                return

            if op == "process_panel":
                wait_s = float(req.get("wait_ready_s", 10.0))
                self._ocr_ready_event.wait(timeout=max(0.1, wait_s))
                if self._panel is None:
                    _send_packet(conn, {"ok": False, "error": self._ocr_error or "OCR detector not ready"})
                    return
                try:
                    shape = tuple(int(v) for v in req["shape"])
                    dtype = np.dtype(req.get("dtype", "uint8"))
                    image = np.frombuffer(payload, dtype=dtype).reshape(shape).copy()
                    captured_at = float(req["captured_at"])
                    focus_px = req.get("focus_px")
                    focus_tuple = None if focus_px is None else (float(focus_px[0]), float(focus_px[1]))
                    with self._proc_lock:
                        result = self._panel.process(image, captured_at=captured_at, focus_px=focus_tuple)
                    self._requests_handled += 1
                    _send_packet(conn, {"ok": True, "result": serialize_frame_result(result)})
                except Exception as exc:
                    _send_packet(conn, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})
                return

            _send_packet(conn, {"ok": False, "error": f"unknown op: {op!r}"})

    def serve_forever(self) -> int:
        sock_file = Path(self.socket_path)
        if sock_file.exists():
            # Probe whether an existing daemon is already alive.
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.settimeout(0.5)
            try:
                probe.connect(self.socket_path)
                probe.close()
                print(f"[VisionDaemon] Another daemon is already serving {self.socket_path}", file=sys.stderr, flush=True)
                return 0
            except OSError:
                probe.close()
                try:
                    sock_file.unlink()
                except OSError:
                    pass

        sock_file.parent.mkdir(parents=True, exist_ok=True)
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(self.socket_path)
        os.chmod(self.socket_path, 0o600)
        srv.listen(8)
        srv.settimeout(0.5)
        self._server_sock = srv

        if self.enable_preview:
            preview = PreviewHTTPServer(port=self.preview_port)
            if preview.start():
                self._preview_server = preview
                print(
                    f"[VisionDaemon] Live preview HTTP server on port {preview.bound_port}: {', '.join(preview.urls)}",
                    file=sys.stderr,
                    flush=True,
                )
            else:
                print(
                    f"[VisionDaemon] Preview HTTP port {self.preview_port} unavailable; continuing without preview.",
                    file=sys.stderr,
                    flush=True,
                )

        init_thread = threading.Thread(target=self._init_models, name="vision-daemon-init", daemon=True)
        init_thread.start()

        print(
            f"[VisionDaemon] Listening on {self.socket_path} (pid={os.getpid()}, idle_timeout={self.idle_timeout_s:.0f}s)",
            file=sys.stderr,
            flush=True,
        )

        try:
            while not self._stop_event.is_set():
                if time.monotonic() - self._last_activity >= self.idle_timeout_s:
                    print("[VisionDaemon] Idle timeout reached; shutting down cleanly.", file=sys.stderr, flush=True)
                    break
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                try:
                    self._handle_client(conn)
                except Exception as exc:
                    print(f"[VisionDaemon] Unhandled client error: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        finally:
            if self._preview_server is not None:
                try:
                    self._preview_server.stop()
                except Exception:
                    pass
                self._preview_server = None
            try:
                srv.close()
            except Exception:
                pass
            try:
                if sock_file.exists():
                    sock_file.unlink()
            except OSError:
                pass
        return 0


class VisionDaemonClient:
    """Thin client used by elevator skills with non-blocking prewarm + fallback."""

    def __init__(self, socket_path: Optional[str] = None, *, timeout_s: float = 15.0) -> None:
        self.socket_path = socket_path or default_socket_path()
        self.timeout_s = float(timeout_s)

    def _call(self, meta: dict[str, Any], payload: bytes = b"", timeout_s: Optional[float] = None) -> dict[str, Any]:
        conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        conn.settimeout(self.timeout_s if timeout_s is None else float(timeout_s))
        try:
            conn.connect(self.socket_path)
            _send_packet(conn, meta, payload)
            resp, _ = _recv_packet(conn)
            return resp
        finally:
            conn.close()

    def ping(self, timeout_s: float = 1.0) -> Optional[dict[str, Any]]:
        try:
            resp = self._call({"op": "ping"}, timeout_s=timeout_s)
            return resp if resp.get("ok") else None
        except OSError:
            return None

    def ensure_started_async(
        self,
        *,
        config_path: Path,
        workflow_path: Path,
        ocr_device: Optional[str] = None,
        ocr_engine: Optional[Path] = None,
        preload_yolo: bool = False,
        idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
        enable_preview: bool = True,
        preview_port: int = DEFAULT_PREVIEW_PORT,
        python_exe: Optional[str] = None,
    ) -> dict[str, Any]:
        """Ensure background vision daemon is running without blocking for model load."""
        status = self.ping(timeout_s=0.4)
        if status is not None:
            return {
                "started_new": False,
                "already_running": True,
                "ocr_ready": bool(status.get("ocr_ready")),
                "pid": status.get("pid"),
                "preview_port": status.get("preview_port", 0),
                "preview_urls": status.get("preview_urls", []),
            }

        cmd = [
            python_exe or sys.executable,
            "-m",
            "go2_arm.skills.vision_daemon",
            "serve",
            "--socket",
            self.socket_path,
            "--config",
            str(config_path),
            "--workflow-config",
            str(workflow_path),
            "--idle-timeout",
            str(float(idle_timeout_s)),
            "--preview-port",
            str(int(preview_port)),
        ]
        if not enable_preview:
            cmd.append("--no-preview")
        if ocr_device:
            cmd.extend(["--ocr-device", str(ocr_device)])
        if ocr_engine is not None:
            cmd.extend(["--ocr-engine", str(ocr_engine)])
        if preload_yolo:
            cmd.append("--preload-yolo")

        log_path = default_log_path()
        env = os.environ.copy()
        existing_pp = env.get("PYTHONPATH", "")
        sdk_str = str(PROJECT_ROOT / "sdk" / "reBotArm_control_py")
        root_str = str(PROJECT_ROOT)
        prefix = f"{sdk_str}:{root_str}"
        env["PYTHONPATH"] = f"{prefix}:{existing_pp}" if existing_pp else prefix

        with log_path.open("ab") as log_fp:
            proc = subprocess.Popen(
                cmd,
                cwd=str(PROJECT_ROOT),
                stdin=subprocess.DEVNULL,
                stdout=log_fp,
                stderr=log_fp,
                start_new_session=True,
                close_fds=True,
                env=env,
            )
        return {"started_new": True, "already_running": False, "ocr_ready": False, "pid": proc.pid, "log_path": str(log_path)}

    def wait_ocr_ready(self, timeout_s: float = 15.0) -> dict[str, Any]:
        deadline = time.monotonic() + float(timeout_s)
        last_status: Optional[dict[str, Any]] = None
        while time.monotonic() < deadline:
            st = self.ping(timeout_s=0.5)
            if st is not None:
                last_status = st
                if st.get("ocr_ready"):
                    return st
                if st.get("ocr_error"):
                    raise RuntimeError(f"vision daemon OCR init failed: {st['ocr_error']}")
            time.sleep(0.08)
        raise TimeoutError(f"vision daemon OCR did not become ready within {timeout_s:.1f}s (last={last_status})")

    def reset_panel(self, wait_ready_s: float = 10.0) -> None:
        resp = self._call({"op": "reset_panel", "wait_ready_s": float(wait_ready_s)}, timeout_s=max(5.0, wait_ready_s + 2.0))
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "reset_panel failed"))

    def process_panel(
        self,
        image: np.ndarray,
        *,
        captured_at: float,
        focus_px: Optional[tuple[float, float]] = None,
        wait_ready_s: float = 10.0,
    ) -> Any:
        arr = np.ascontiguousarray(image)
        resp = self._call(
            {
                "op": "process_panel",
                "shape": list(arr.shape),
                "dtype": str(arr.dtype),
                "captured_at": float(captured_at),
                "focus_px": None if focus_px is None else [float(focus_px[0]), float(focus_px[1])],
                "wait_ready_s": float(wait_ready_s),
            },
            payload=arr.tobytes(),
            timeout_s=max(self.timeout_s, wait_ready_s + 5.0),
        )
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "process_panel failed"))
        return deserialize_frame_result(resp["result"])

    def publish_preview(
        self,
        jpeg_bytes: bytes,
        meta: Optional[dict[str, Any]] = None,
        *,
        timeout_s: float = 0.25,
    ) -> Optional[dict[str, Any]]:
        """Best-effort push of a compressed preview JPEG frame to the daemon HTTP server."""
        if not jpeg_bytes:
            return None
        try:
            resp = self._call(
                {"op": "publish_preview", "meta": dict(meta or {})},
                payload=jpeg_bytes,
                timeout_s=timeout_s,
            )
            return resp if resp.get("ok") else None
        except Exception:
            return None

    def shutdown(self, timeout_s: float = 3.0) -> bool:
        try:
            resp = self._call({"op": "shutdown"}, timeout_s=timeout_s)
            return bool(resp.get("ok"))
        except OSError:
            return False


def _parse_cli(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Local vision prewarm daemon for elevator skills")
    sub = p.add_subparsers(dest="action", required=True)

    for name in ("serve", "start"):
        sp = sub.add_parser(name)
        sp.add_argument("--socket", default=default_socket_path())
        sp.add_argument("--config", type=Path, default=PROJECT_ROOT / "config/default.yaml")
        sp.add_argument("--workflow-config", type=Path, default=PROJECT_ROOT / "config/261105_my_elevator.yaml")
        sp.add_argument("--ocr-device", choices=("cuda", "cpu", "auto"), default=None)
        sp.add_argument("--ocr-engine", type=Path, default=None)
        sp.add_argument("--preload-yolo", action="store_true")
        sp.add_argument("--idle-timeout", type=float, default=DEFAULT_IDLE_TIMEOUT_S)
        sp.add_argument("--preview-port", type=int, default=DEFAULT_PREVIEW_PORT)
        sp.add_argument("--no-preview", action="store_true")
        if name == "start":
            sp.add_argument("--wait-ready", action="store_true")

    for name in ("status", "stop"):
        sp = sub.add_parser(name)
        sp.add_argument("--socket", default=default_socket_path())

    return p.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    args = _parse_cli(argv)
    if args.action == "serve":
        server = VisionDaemonServer(
            args.socket,
            config_path=args.config,
            workflow_path=args.workflow_config,
            ocr_device=args.ocr_device,
            ocr_engine=args.ocr_engine,
            preload_yolo=args.preload_yolo,
            idle_timeout_s=args.idle_timeout,
            enable_preview=not args.no_preview,
            preview_port=args.preview_port,
        )

        def _handle_sig(_signum, _frame):
            server._stop_event.set()

        signal.signal(signal.SIGTERM, _handle_sig)
        signal.signal(signal.SIGINT, _handle_sig)
        return server.serve_forever()

    client = VisionDaemonClient(args.socket)
    if args.action == "start":
        info = client.ensure_started_async(
            config_path=args.config,
            workflow_path=args.workflow_config,
            ocr_device=args.ocr_device,
            ocr_engine=args.ocr_engine,
            preload_yolo=args.preload_yolo,
            idle_timeout_s=args.idle_timeout,
            enable_preview=not args.no_preview,
            preview_port=args.preview_port,
        )
        if args.wait_ready:
            st = client.wait_ocr_ready(timeout_s=30.0)
            info["status"] = st
        print(json.dumps(info, ensure_ascii=False, separators=(",", ":")))
        return 0

    if args.action == "status":
        st = client.ping(timeout_s=1.0)
        if st is None:
            print(json.dumps({"running": False, "socket": args.socket}, ensure_ascii=False, separators=(",", ":")))
            return 1
        st["running"] = True
        print(json.dumps(st, ensure_ascii=False, separators=(",", ":")))
        return 0

    if args.action == "stop":
        stopped = client.shutdown()
        print(json.dumps({"stopped": stopped, "socket": args.socket}, ensure_ascii=False, separators=(",", ":")))
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
