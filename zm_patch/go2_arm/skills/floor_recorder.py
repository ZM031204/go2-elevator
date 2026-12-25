"""Asynchronous lightweight camera + OCR session recorder for cabin floor recognition.

Captures sampled frames (raw lossless RGB PNG, aligned uint16 depth NPY, annotated
preview JPEG) plus per-frame OCR diagnostic JSONL (every detected ring and all raw
PP-OCR (text, score) variants) on a non-blocking background thread so arm/OCR loops
never stall. All log messages go strictly to stderr so skill stdout stays pure JSON.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import queue
import re
import shutil
import sys
import threading
import time
from typing import Any, Callable, Optional

import cv2
import numpy as np


DEFAULT_RECORD_KEEP_LAST = 15
DEFAULT_RECORD_INTERVAL_S = 0.30
DEFAULT_RECORD_MAX_QUEUE = 16


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.floating):
        return float(obj)
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, np.bool_):
        return bool(obj)
    if isinstance(obj, Path):
        return str(obj)
    if isinstance(obj, (set, frozenset)):
        return sorted(str(x) for x in obj)
    return str(obj)


def _sanitize_floor_tag(floor: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", str(floor).strip())
    return cleaned or "unknown"


def serialize_ocr_debug_entry(
    *,
    frame_id: int,
    state: str,
    target_floor: str,
    result: Any,
    detected_floors: list[str],
    last_reason: str,
    vision_backend: str,
    wall_time: float,
) -> dict[str, Any]:
    """Extract rich per-frame OCR & ring diagnostic metadata (JSON-serializable)."""
    buttons_out: list[dict[str, Any]] = []
    for b in getattr(result, "buttons", ()) or ():
        ring = getattr(b, "ring", None)
        center = (
            [round(float(ring.x), 2), round(float(ring.y), 2)]
            if ring is not None
            else None
        )
        radius = round(float(ring.radius), 2) if ring is not None else None
        edge_support = round(float(ring.edge_support), 4) if ring is not None else None
        bbox = getattr(b, "text_bbox", None)
        variants = [
            [str(t), round(float(s), 4)]
            for t, s in (getattr(b, "variants", None) or ())
        ]
        buttons_out.append(
            {
                "center": center,
                "radius": radius,
                "edge_support": edge_support,
                "text": getattr(b, "text", None),
                "confidence": (
                    None
                    if getattr(b, "confidence", None) is None
                    else round(float(b.confidence), 4)
                ),
                "status": str(getattr(b, "status", "UNKNOWN")),
                "observations": int(getattr(b, "observations", 0)),
                "text_bbox": None if bbox is None else [int(v) for v in bbox],
                "text_region_source": str(getattr(b, "text_region_source", "")),
                "variants": variants,
            }
        )

    pb = getattr(result, "panel_bbox", None)
    tracking = getattr(result, "tracking", None) or {}
    tracking_summary: dict[str, Any] = {}
    if isinstance(tracking, dict):
        for k in ("geometry_mode", "ocr_inferred_patches", "ocr_batches", "panel_stable"):
            if k in tracking:
                tracking_summary[k] = tracking[k]
        cache = tracking.get("display_label_cache")
        if isinstance(cache, dict):
            tracking_summary["display_label_cache_count"] = len(cache)

    return {
        "frame_id": int(frame_id),
        "state": str(state),
        "target_floor": str(target_floor),
        "wall_time": round(float(wall_time), 3),
        "captured_at": round(float(getattr(result, "captured_at", 0.0)), 4),
        "vision_backend": str(vision_backend),
        "last_reason": str(last_reason),
        "detected_floors": list(detected_floors),
        "panel_bbox": None if pb is None else [int(v) for v in pb],
        "panel_source": str(getattr(result, "panel_source", "NO_PANEL")),
        "button_count": len(buttons_out),
        "buttons": buttons_out,
        "errors": [str(e) for e in (getattr(result, "errors", None) or ())],
        "timings_ms": {
            str(k): round(float(v), 2)
            for k, v in (getattr(result, "timings_ms", None) or {}).items()
        },
        "ocr_backend": dict(getattr(result, "ocr_backend", None) or {}),
        "tracking": tracking_summary,
    }


class FloorSessionRecorder:
    """Non-blocking background writer for cabin floor recognition frames & OCR logs."""

    def __init__(
        self,
        *,
        base_dir: Path,
        target_floor: str,
        enabled: bool = True,
        keep_last: int = DEFAULT_RECORD_KEEP_LAST,
        min_interval_s: float = DEFAULT_RECORD_INTERVAL_S,
        max_queue: int = DEFAULT_RECORD_MAX_QUEUE,
    ) -> None:
        self.base_dir = Path(base_dir)
        self.target_floor = str(target_floor)
        self.enabled = bool(enabled)
        self.keep_last = max(1, int(keep_last))
        self.min_interval_s = max(0.0, float(min_interval_s))
        self._queue: queue.Queue[Optional[dict[str, Any]]] = queue.Queue(maxsize=max(2, int(max_queue)))
        self._thread: Optional[threading.Thread] = None
        self._session_dir: Optional[Path] = None
        self._last_enqueued = 0.0
        self._frames_saved = 0
        self._frames_dropped = 0
        self._closed = False
        self._error: Optional[str] = None
        self._lock = threading.Lock()

        if self.enabled:
            self._prepare_session_dir()

    @property
    def session_dir(self) -> Optional[Path]:
        return self._session_dir

    @property
    def session_dir_str(self) -> Optional[str]:
        return str(self._session_dir) if self._session_dir is not None else None

    def _prepare_session_dir(self) -> None:
        try:
            self.base_dir.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
            tag = _sanitize_floor_tag(self.target_floor)
            candidate = self.base_dir / f"floor_{stamp}_F{tag}"
            suffix = 1
            while candidate.exists():
                candidate = self.base_dir / f"floor_{stamp}_{os.getpid()}_{suffix}_F{tag}"
                suffix += 1
            candidate.mkdir(parents=True, exist_ok=True)
            self._session_dir = candidate
            self._prune_old_sessions()
            self._thread = threading.Thread(
                target=self._writer_loop,
                name="floor-session-recorder",
                daemon=True,
            )
            self._thread.start()
        except Exception as exc:
            self._error = f"{type(exc).__name__}: {exc}"
            self.enabled = False
            self._session_dir = None
            print(f"[FloorRecorder] Disabled due to init error: {self._error}", file=sys.stderr, flush=True)

    def _prune_old_sessions(self) -> None:
        try:
            existing = sorted(
                (p for p in self.base_dir.iterdir() if p.is_dir() and p.name.startswith("floor_")),
                key=lambda p: (p.stat().st_mtime, p.name),
            )
            excess = len(existing) - self.keep_last
            for old in existing[: max(0, excess)]:
                if old != self._session_dir:
                    shutil.rmtree(old, ignore_errors=True)
        except Exception:
            pass

    def record_frame(
        self,
        *,
        frame_id: int,
        color: np.ndarray,
        depth_mm: Optional[np.ndarray],
        result: Any,
        detected_floors: list[str],
        last_reason: str,
        vision_backend: str,
        state: str = "SEARCHING",
        annotated_jpeg: Optional[bytes] = None,
        render_annotated_fn: Optional[Callable[[], bytes]] = None,
        force: bool = False,
    ) -> bool:
        """Enqueue one sampled frame without blocking the caller."""
        if not self.enabled or self._closed or self._session_dir is None:
            return False
        now_mono = time.monotonic()
        if not force and self._last_enqueued > 0.0 and (now_mono - self._last_enqueued) < self.min_interval_s:
            return False

        debug_entry = serialize_ocr_debug_entry(
            frame_id=frame_id,
            state=state,
            target_floor=self.target_floor,
            result=result,
            detected_floors=detected_floors,
            last_reason=last_reason,
            vision_backend=vision_backend,
            wall_time=time.time(),
        )
        item = {
            "frame_id": int(frame_id),
            "state": str(state),
            "color": color,
            "depth_mm": depth_mm,
            "annotated_jpeg": annotated_jpeg,
            "render_annotated_fn": render_annotated_fn,
            "debug_entry": debug_entry,
        }
        try:
            self._queue.put_nowait(item)
            self._last_enqueued = now_mono
            return True
        except queue.Full:
            if force:
                try:
                    self._queue.get_nowait()
                    with self._lock:
                        self._frames_dropped += 1
                    self._queue.put_nowait(item)
                    self._last_enqueued = now_mono
                    return True
                except Exception:
                    pass
            with self._lock:
                self._frames_dropped += 1
            return False

    def _writer_loop(self) -> None:
        assert self._session_dir is not None
        jsonl_path = self._session_dir / "ocr_debug.jsonl"
        try:
            with jsonl_path.open("a", encoding="utf-8") as log_fp:
                while True:
                    item = self._queue.get()
                    if item is None:
                        break
                    try:
                        fid = int(item["frame_id"])
                        raw_path = self._session_dir / f"raw_{fid:04d}.png"
                        cv2.imwrite(
                            str(raw_path),
                            item["color"],
                            [int(cv2.IMWRITE_PNG_COMPRESSION), 1],
                        )
                        depth = item["depth_mm"]
                        if depth is not None:
                            np.save(str(self._session_dir / f"depth_{fid:04d}.npy"), depth)

                        jpg = item["annotated_jpeg"]
                        if not jpg and item["render_annotated_fn"] is not None:
                            try:
                                jpg = item["render_annotated_fn"]()
                            except Exception:
                                jpg = None
                        if jpg:
                            (self._session_dir / f"annotated_{fid:04d}.jpg").write_bytes(jpg)

                        line = json.dumps(
                            item["debug_entry"],
                            ensure_ascii=False,
                            separators=(",", ":"),
                            default=_json_default,
                        )
                        log_fp.write(line + "\n")
                        log_fp.flush()
                        with self._lock:
                            self._frames_saved += 1
                    except Exception as exc:
                        with self._lock:
                            self._error = f"{type(exc).__name__}: {exc}"
        except Exception as exc:
            with self._lock:
                self._error = f"{type(exc).__name__}: {exc}"

    def info(self) -> dict[str, Any]:
        with self._lock:
            out: dict[str, Any] = {
                "enabled": self.enabled,
                "dir": self.session_dir_str,
                "frames_saved": self._frames_saved,
                "frames_dropped": self._frames_dropped,
            }
            if self._error:
                out["error"] = self._error
            return out

    def close(
        self,
        *,
        final_status: str = "",
        summary: Optional[dict[str, Any]] = None,
        timeout_s: float = 2.5,
    ) -> dict[str, Any]:
        if self._closed:
            return self.info()
        self._closed = True
        if self._thread is not None:
            try:
                self._queue.put(None, timeout=0.5)
            except queue.Full:
                try:
                    self._queue.get_nowait()
                    self._queue.put_nowait(None)
                except Exception:
                    pass
            self._thread.join(timeout=max(0.1, float(timeout_s)))
            self._thread = None

        info = self.info()
        if self._session_dir is not None:
            try:
                meta = {
                    "target_floor": self.target_floor,
                    "final_status": str(final_status),
                    "frames_saved": info["frames_saved"],
                    "frames_dropped": info["frames_dropped"],
                    "closed_at": round(time.time(), 3),
                }
                if summary:
                    meta.update(summary)
                (self._session_dir / "session_meta.json").write_text(
                    json.dumps(meta, ensure_ascii=False, indent=2, default=_json_default),
                    encoding="utf-8",
                )
            except Exception:
                pass
            print(
                f"[FloorRecorder] Saved {info['frames_saved']} frames "
                f"(dropped={info['frames_dropped']}) to {self._session_dir}",
                file=sys.stderr,
                flush=True,
            )
        return info
