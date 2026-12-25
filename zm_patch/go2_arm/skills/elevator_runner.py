"""Shared non-interactive execution core for standalone elevator arm skills.

Provides:
- `StdoutJsonChannel`: duplicates OS fd 1 and routes all process/C++ stdout logs
  to stderr so stdout ALWAYS emits strictly one compact JSON object.
- `run_press_call`: standalone non-interactive UP/DOWN call-button skill using
  the proven 2nd head-up pose (`[0, -40, -75, -10, 0, 0]`), pure OpenCV ring
  detection, and background prewarm of `vision_daemon`.
- `run_press_floor`: standalone non-interactive numeric floor-button skill using
  the proven 1st head-up pose (`[0, -25, -50, -10, 0, 0]`), reusing the warm
  `vision_daemon` (or starting it in parallel with arm head-up when CALL was
  skipped, with automatic in-process fallback).
- Safe finish: always homes (`safe_home`) and closes only the host control
  session (`close_control_session`) so motors remain powered ON and locked at
  0° home while the quadruped walks in/out of the elevator.
"""
from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any, Callable, Optional

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from ..go2.stance_lock import (
    DEFAULT_DOCKER_CONTAINER,
    DEFAULT_LOCK_SETTLE_S,
    DEFAULT_ROS_SETUP,
    Go2StanceLocker,
    SPORT_API_BALANCE_STAND,
    SPORT_API_STAND_UP,
    SPORT_API_STOP_MOVE,
)
from .floor_recorder import DEFAULT_RECORD_INTERVAL_S, DEFAULT_RECORD_KEEP_LAST, FloorSessionRecorder
from .preview_stream import (
    DEFAULT_PREVIEW_PORT,
    PreviewHTTPServer,
    detect_lan_urls,
    render_call_preview,
    render_floor_preview,
)
from .vision_daemon import (
    DEFAULT_IDLE_TIMEOUT_S,
    VisionDaemonClient,
    auto_detect_ocr_engine,
    build_panel_detector,
    default_socket_path,
    reset_panel_detector,
)


class _PreviewPublisher:
    """Throttled, best-effort preview frame publisher (daemon HTTP or local fallback)."""

    def __init__(
        self,
        *,
        enabled: bool,
        port: int,
        daemon_client: Any = None,
        min_interval_s: float = 0.10,
    ) -> None:
        self.enabled = bool(enabled)
        self.port = int(port)
        self._daemon_client = daemon_client
        self._min_interval_s = max(0.02, float(min_interval_s))
        self._last_sent = 0.0
        self._local_server: Optional[PreviewHTTPServer] = None
        self._announced = False
        self._urls: list[str] = []
        self._bound_port: int = self.port if self.enabled else 0
        self._frames_sent = 0

    def _announce(self, urls: list[str], port: int) -> None:
        if self._announced:
            return
        self._announced = True
        self._urls = list(urls)
        self._bound_port = int(port)
        if urls:
            print(
                f"[Preview] Live stream: {urls[0]} | MobaXterm X11: rebot-view --port {self._bound_port}",
                file=sys.stderr,
                flush=True,
            )

    def start(self) -> None:
        if not self.enabled:
            return
        if self._daemon_client is None:
            srv = PreviewHTTPServer(port=self.port)
            if srv.start():
                self._local_server = srv
                self._announce(srv.urls, srv.bound_port)
        else:
            urls: list[str] = []
            port = self.port
            try:
                st = self._daemon_client.ping(timeout_s=0.15)
                if isinstance(st, dict) and st.get("preview_running"):
                    urls = list(st.get("preview_urls") or [])
                    port = int(st.get("preview_port") or self.port)
            except Exception:
                pass
            if not urls and self.port > 0:
                urls = detect_lan_urls(self.port)
            if urls:
                self._announce(urls, port)

    def set_daemon_client(self, client: Any) -> None:
        self._daemon_client = client
        if self.enabled and client is None and self._local_server is None:
            self.start()

    def publish(self, render_fn: Callable[[], bytes], meta: dict[str, Any], *, force: bool = False) -> Optional[bytes]:
        if not self.enabled:
            return None
        now = time.monotonic()
        if not force and (now - self._last_sent) < self._min_interval_s:
            return None
        try:
            jpeg = render_fn()
            if not jpeg:
                return None
            self._last_sent = now
            if self._daemon_client is not None:
                resp = self._daemon_client.publish_preview(jpeg, meta)
                if isinstance(resp, dict) and resp.get("ok"):
                    self._frames_sent += 1
                    urls = list(resp.get("preview_urls") or [])
                    if urls:
                        self._announce(urls, int(resp.get("preview_port") or self.port))
                    return jpeg
            if self._local_server is None and self._daemon_client is None:
                self.start()
            if self._local_server is not None and self._local_server.running:
                self._local_server.hub.update(jpeg, meta)
                self._frames_sent += 1
            return jpeg
        except Exception:
            # Preview is strictly best-effort and must never affect arm control.
            return None

    def info(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "port": self._bound_port,
            "urls": list(self._urls),
            "frames_sent": self._frames_sent,
        }

    def close(self) -> None:
        if self._local_server is not None:
            try:
                self._local_server.stop()
            except Exception:
                pass
            self._local_server = None


class StdoutJsonChannel:
    """Redirect fd 1 + sys.stdout to stderr while preserving a clean JSON emitter."""

    def __init__(self) -> None:
        self._saved_fd: Optional[int] = None
        self._orig_stdout: Any = None
        self._json_stream: Any = None
        self._emitted = False

    def __enter__(self) -> "StdoutJsonChannel":
        sys.stdout.flush()
        sys.stderr.flush()
        self._orig_stdout = sys.stdout
        try:
            self._saved_fd = os.dup(1)
            os.dup2(2, 1)
            self._json_stream = os.fdopen(self._saved_fd, "w", encoding="utf-8", buffering=1)
        except OSError:
            self._saved_fd = None
            self._json_stream = self._orig_stdout
        sys.stdout = sys.stderr
        return self

    def emit(self, payload: dict[str, Any]) -> None:
        line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        stream = self._json_stream if self._json_stream is not None else self._orig_stdout
        stream.write(line + "\n")
        stream.flush()
        self._emitted = True

    def __exit__(self, *args: Any) -> None:
        try:
            sys.stdout.flush()
        except Exception:
            pass
        if self._saved_fd is not None:
            try:
                if self._json_stream is not None:
                    self._json_stream.flush()
                os.dup2(self._saved_fd, 1)
            except OSError:
                pass
            try:
                if self._json_stream is not None:
                    self._json_stream.close()
            except Exception:
                pass
        if self._orig_stdout is not None:
            sys.stdout = self._orig_stdout


def normalize_direction(raw: str) -> str:
    val = str(raw).strip().upper()
    mapping = {"UP": "UP", "U": "UP", "DOWN": "DOWN", "D": "DOWN"}
    if val not in mapping:
        raise ValueError(f"invalid --direction {raw!r}; expected UP or DOWN")
    return mapping[val]


def normalize_floor_arg(raw: str) -> str:
    from elevator import geometry

    text = str(raw).strip().upper()
    if re.fullmatch(r"B[0-9]{1,2}", text):
        text = "-" + text[1:]
    return geometry.normalize_floor_id(text)


def parse_view_deg(raw: Optional[str]) -> Optional[list[float]]:
    if raw is None:
        return None
    parts = [p.strip() for p in str(raw).replace(";", ",").split(",") if p.strip()]
    vals = [float(p) for p in parts]
    if len(vals) != 6 or not np.all(np.isfinite(vals)):
        raise ValueError("--view-deg requires exactly 6 finite joint angles in degrees")
    return vals


def default_call_view_deg(options: dict[str, Any], limits: np.ndarray) -> list[float]:
    """Compute the proven 2nd head-up call-button view (initial + 1x retry delta)."""
    from elevator import journey_261113 as journey

    initial = options.get("initial_poses", {})
    base = list(initial.get("call_view_deg", options["startup_view"]["joints_deg"][:6]))
    delta = options.get("search_retry_delta_deg", list(journey.SearchState.DEFAULT_RETRY_DELTA_DEG))
    goal = journey.relative_head_target(base, delta, limits)
    if goal is None:
        return [float(v) for v in base]
    return [float(round(v, 4)) for v in goal.tolist()]


def default_floor_view_deg(options: dict[str, Any]) -> list[float]:
    """Return the proven 1st head-up floor-button view."""
    initial = options.get("initial_poses", {})
    base = list(initial.get("floor_view_deg", options["startup_view"]["joints_deg"][:6]))
    return [float(v) for v in base]


def _load_configs(config_path: Path, workflow_path: Path, journey_path: Path) -> tuple[dict, dict, dict]:
    from elevator import app, journey_261113 as journey

    cfg = copy.deepcopy(app.read_yaml(config_path))
    options = app.load_workflow(workflow_path)
    cfg = app.apply_initial_poses(cfg, options)
    options["elevator"]["panel_type"] = "physical"
    settings = journey.load_settings(journey_path, options)
    return cfg, options, settings


def _load_hand_eye_for_cfg(cfg: dict[str, Any], project_root: Path) -> Optional[np.ndarray]:
    from utils.camera_utils import load_hand_eye

    cam_type = str((cfg.get("camera") or {}).get("type", "")).lower()
    T, mode = load_hand_eye(project_root, cam_type)
    if T is None or mode != "eye_in_hand":
        return None
    return np.asarray(T, dtype=float)


def _capture_snapshot(
    camera: Any,
    robot: Any,
    frame_id: int,
    generation: int = 1,
    *,
    with_arm_feedback: bool = False,
) -> Optional[Any]:
    from elevator import geometry, motion

    color, depth_mm = camera.get_frame()
    if color is None or depth_mm is None:
        return None
    captured_at = time.perf_counter()
    arm_feedback = None
    if robot is not None:
        if with_arm_feedback and isinstance(robot, motion.Robot):
            T_base_end, arm_feedback = robot.pose_with_feedback()
        else:
            T_base_end = robot.pose()
    else:
        T_base_end = np.eye(4, dtype=float)
    return geometry.Snapshot(
        frame_id=frame_id,
        captured_at=captured_at,
        color=color.copy(),
        depth_mm=depth_mm.copy(),
        K=np.asarray(camera.K, dtype=float).copy(),
        D=np.asarray(camera.D, dtype=float).copy(),
        T_base_end=np.asarray(T_base_end, dtype=float).copy(),
        generation=generation,
        arm_feedback=arm_feedback,
    )


class _InlineRefinementWorker:
    """Synchronous worker adapter allowing `app.reacquire_button` to reuse the live skill detector."""

    def __init__(
        self,
        process_fn: Callable[[Any, Optional[tuple[float, float]]], Any],
        on_result: Optional[Callable[[Any, Any], None]] = None,
    ) -> None:
        self._process_fn = process_fn
        self._on_result = on_result
        self._ready: Optional[tuple[Any, Any]] = None
        self.pending = None

    def submit(self, snapshot: Any, *, kind: str = "panel", focus_px: Optional[tuple[float, float]] = None) -> None:
        del kind
        result = self._process_fn(snapshot, focus_px)
        self._ready = (snapshot, result)
        if self._on_result is not None:
            try:
                self._on_result(snapshot, result)
            except Exception:
                pass

    def receive(self) -> Optional[tuple[Any, Any]]:
        item = self._ready
        self._ready = None
        return item


def _execute_button_plan_b(
    *,
    robot: Any,
    camera: Any,
    hand_eye: np.ndarray,
    cfg: dict[str, Any],
    options: dict[str, Any],
    settings: dict[str, Any],
    matched_snap: Any,
    matched_button: Any,
    corrected_base: np.ndarray,
    raw_offset: list[float],
    kind: str,
    label: str,
    press_stage: str,
    is_cancelled: Callable[[], bool],
    frame_id_ref: list[int],
    reset_detector: Callable[[], None],
    process_frame: Callable[[Any, Optional[tuple[float, float]]], Any],
    on_refine_frame: Optional[Callable[[Any, Any], None]] = None,
) -> dict[str, Any]:
    """Execute button press with optional perpendicular panel-normal standoff + close-up visual refinement.

    Graceful fallbacks:
    1) If `refinement.enabled` is False, delegates directly to `app.execute_button`.
    2) If `geometry.measure_button_surface` fails (e.g. specular depth hole around rim),
       falls back cleanly to `app.execute_button` (still benefiting from Plan-B calibration).
    3) If close-up reacquire times out after reaching the perpendicular standoff, presses the
       Plan-B calibrated perpendicular target directly from standoff instead of aborting the ride.
    """
    from elevator import app, geometry, motion

    elev = options["elevator"]
    ref_cfg = elev.get("refinement") or {}
    button_orientation = str(elev.get("button_orientation", "free"))
    position_only = button_orientation == "free"
    tip_offset = options["tool"]["tip_offset_in_end_m"]
    start_pose = robot.pose()
    level = start_pose if position_only else geometry.level_pose(start_pose, tip_offset)

    if not ref_cfg.get("enabled", False):
        app.execute_button(
            robot,
            corrected_base,
            level,
            elev,
            tip_offset,
            press_stage,
            is_cancelled,
            **({"position_only": True} if position_only else {}),
        )
        return {"enabled": False, "used": False, "status": "DISABLED"}

    try:
        surface = geometry.measure_button_surface(
            matched_snap,
            matched_button,
            hand_eye,
            cfg,
            vertical_panel=bool(ref_cfg.get("vertical_panel", True)),
        )
    except ValueError as exc:
        print(
            f"[Refinement] 初始帧面板法向估计失败 ({exc})，回退至 Plan-B 标定单次按压。",
            file=sys.stderr,
            flush=True,
        )
        app.execute_button(
            robot,
            corrected_base,
            level,
            elev,
            tip_offset,
            press_stage,
            is_cancelled,
            **({"position_only": True} if position_only else {}),
        )
        return {"enabled": True, "used": False, "status": "SURFACE_FALLBACK", "reason": str(exc)}

    standoff_pose_box: list[Optional[np.ndarray]] = [None]
    refined_point_box: list[Optional[np.ndarray]] = [None]
    worker = _InlineRefinementWorker(process_frame, on_result=on_refine_frame)

    def _remember(pose: np.ndarray) -> None:
        standoff_pose_box[0] = np.asarray(pose, dtype=float).copy()

    def _capture_close() -> Optional[Any]:
        frame_id_ref[0] += 1
        return _capture_snapshot(camera, robot, frame_id_ref[0], generation=2, with_arm_feedback=True)

    def _refresh() -> Any:
        reset_detector()
        new_btn = app.reacquire_button(
            _capture_close,
            worker,
            kind,
            label,
            options,
            hand_eye,
            cfg,
            is_cancelled,
            generation=2,
            settle_s=float(settings.get("settle_s", 0.3)),
            hint_point_base=surface.point_base,
        )
        refined_point_box[0] = np.asarray(new_btn.point_base, dtype=float).copy()
        return new_btn

    try:
        app.execute_refined_button(
            robot,
            surface,
            elev,
            tip_offset,
            press_stage,
            _refresh,
            is_cancelled,
            position_only=position_only,
            target_offset=raw_offset,
            remember_retreat=_remember,
        )
    except app.ButtonRefinementError as exc:
        if "同键重新定位超时" not in str(exc) or standoff_pose_box[0] is None:
            raise
        standoff_pose = standoff_pose_box[0]
        target_pt = geometry.offset_target_base(surface.point_base, raw_offset)
        poses = app.refined_button_poses(target_pt, surface.outward_base, level, elev, tip_offset)
        poses["approach"] = poses["retreat"] = standoff_pose
        err = geometry.tip_position(robot.pose(), tip_offset) - geometry.tip_position(poses["surface"], tip_offset)
        gap = float(err @ surface.outward_base)
        lateral = float(np.linalg.norm(err - gap * surface.outward_base))
        if gap < 0.03:
            raise
        print(
            f"[Refinement] 前置点二次复核超时 ({exc})，使用 Plan-B 标定法向目标从前置点继续完成按压"
            f" (gap={gap * 1000:.1f}mm, lateral={lateral * 1000:.1f}mm)。",
            file=sys.stderr,
            flush=True,
        )
        if press_stage == "contact":
            time_scale = max(1.0, float(np.hypot(gap, lateral)) / 0.10)
            if position_only:
                robot.move_position(
                    geometry.tip_position(poses["surface"], tip_offset),
                    elev["contact_duration_s"] * time_scale,
                    is_cancelled,
                    tip_offset=tip_offset,
                )
            else:
                robot.move(poses["surface"], elev["contact_duration_s"] * time_scale, is_cancelled)
            app._dwell_before_retreat(robot, elev["dwell_s"], is_cancelled)
            hold_vlim = float(ref_cfg.get("hold_joint_vlim_rad_s", 0.15))
            retreat_settle = motion.SettledArrival("retreat", hold_vlim, hold_measured=True)
            if position_only:
                robot.move_position(
                    geometry.tip_position(poses["retreat"], tip_offset),
                    elev["retreat_duration_s"] * time_scale,
                    is_cancelled,
                    tip_offset=tip_offset,
                    settle=retreat_settle,
                )
            else:
                robot.move(poses["retreat"], elev["retreat_duration_s"] * time_scale, is_cancelled, settle=retreat_settle)
        return {
            "enabled": True,
            "used": True,
            "status": "REACQUIRE_TIMEOUT_FALLBACK",
            "reason": str(exc),
            "outward_base": [round(float(v), 4) for v in surface.outward_base.tolist()],
            "plane_rms_mm": round(float(surface.plane_rms_m) * 1000.0, 2),
        }

    corr_mm = (
        round(float(np.linalg.norm(refined_point_box[0] - surface.point_base)) * 1000.0, 2)
        if refined_point_box[0] is not None
        else None
    )
    return {
        "enabled": True,
        "used": True,
        "status": "REFINED",
        "outward_base": [round(float(v), 4) for v in surface.outward_base.tolist()],
        "plane_rms_mm": round(float(surface.plane_rms_m) * 1000.0, 2),
        "correction_mm": corr_mm,
    }


def _finish_robot_locked(robot: Any, *, disable_on_exit: bool) -> tuple[bool, bool, Optional[str]]:
    """Safely home the arm and keep motors locked at 0° (unless disable_on_exit=True)."""
    if robot is None or not getattr(robot, "started", False):
        return False, False, None
    try:
        if disable_on_exit:
            robot.close(home=True)
            return True, False, None
        robot.finish_task(home=True)
        return True, True, None
    except BaseException as exc:
        # finish_task already attempted stop + close_control_session without disabling.
        return False, not disable_on_exit, f"{type(exc).__name__}: {exc}"


def _unlock_dog_after_arm(dog_locker: Any, dog_state: dict[str, Any]) -> Optional[str]:
    """Release Go2 StandUp lock (`BalanceStand`) strictly AFTER arm home/lock finishes."""
    if dog_locker is None or not dog_state.get("locked") or dog_state.get("unlocked"):
        return None
    try:
        dog_state["unlock"] = dog_locker.unlock_balance()
        dog_state["unlocked"] = True
        return None
    except BaseException as exc:
        err = f"{type(exc).__name__}: {exc}"
        dog_state["unlocked"] = False
        dog_state["unlock_error"] = err
        return err


def _install_cancel_signals() -> tuple[Callable[[], bool], Callable[[], None]]:
    cancelled = threading.Event()
    prev_int = signal.getsignal(signal.SIGINT)
    prev_term = signal.getsignal(signal.SIGTERM)

    def _on_sig(_signum: int, _frame: Any) -> None:
        cancelled.set()

    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGINT, _on_sig)
        signal.signal(signal.SIGTERM, _handle_term := _on_sig)
        del _handle_term

    def _restore() -> None:
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGINT, prev_int)
            signal.signal(signal.SIGTERM, prev_term)

    return cancelled.is_set, _restore


def run_press_call(
    *,
    direction: str,
    execute: bool = False,
    dry_run: bool = False,
    simulate: bool = False,
    press_stage: str = "contact",
    timeout_s: float = 12.0,
    view_deg: Optional[list[float]] = None,
    config_path: Path = PROJECT_ROOT / "config/default.yaml",
    workflow_path: Path = PROJECT_ROOT / "config/261105_my_elevator.yaml",
    journey_path: Path = PROJECT_ROOT / "config/261113_my_journey.yaml",
    socket_path: Optional[str] = None,
    use_daemon: bool = True,
    preload_yolo: bool = False,
    ocr_device: Optional[str] = None,
    ocr_engine: Optional[Path] = None,
    idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
    disable_on_exit: bool = False,
    dog_lock: bool = True,
    dog_lock_settle_s: float = DEFAULT_LOCK_SETTLE_S,
    dog_backend: str = "auto",
    dog_docker_container: str = DEFAULT_DOCKER_CONTAINER,
    dog_ros_setup: str = DEFAULT_ROS_SETUP,
    strict_stop_move: bool = False,
    enable_preview: bool = True,
    preview_port: int = DEFAULT_PREVIEW_PORT,
    camera_factory: Any = None,
    robot_factory: Any = None,
    detector_factory: Any = None,
    daemon_client_factory: Any = None,
    dog_locker_factory: Any = None,
) -> tuple[int, dict[str, Any]]:
    """Run standalone elevator UP/DOWN call-button skill."""
    from elevator import app, geometry, journey_261113 as journey, motion
    from elevator.call_panel_261112 import CallPanelDetector

    started_at = time.monotonic()
    norm_dir = normalize_direction(direction)
    if press_stage not in ("approach", "contact"):
        raise ValueError(f"invalid --press-stage {press_stage!r}; expected approach or contact")
    if timeout_s <= 0 or not np.isfinite(timeout_s):
        raise ValueError("--timeout must be a positive finite number")
    if dog_lock_settle_s < 0 or not np.isfinite(dog_lock_settle_s):
        raise ValueError("--dog-lock-settle must be a finite non-negative number")
    if sum(bool(x) for x in (execute, dry_run, simulate)) != 1:
        raise ValueError("specify exactly one of --execute, --dry-run, or --simulate")

    cfg, options, settings = _load_configs(config_path, workflow_path, journey_path)
    limits = motion.configured_arm_position_limits(cfg)
    target_view = default_call_view_deg(options, limits) if view_deg is None else [float(v) for v in view_deg]
    motion.checked_head_goal(target_view, limits)
    call_offset = journey.effective_call_offset(settings, options).tolist()
    button_orientation = str(options["elevator"].get("button_orientation", "free"))

    if simulate:
        return 0, {
            "status": "SUCCESS",
            "mode": "ELEVATOR_CALL_SIMULATE",
            "direction": norm_dir,
            "press_stage": press_stage,
            "view_joints_deg": target_view,
            "call_target_offset_base_m": call_offset,
            "joint_zero_offset_deg": [round(float(v), 4) for v in np.degrees(motion.configured_joint_zero_offset_rad(cfg)).tolist()],
            "refinement": dict(options["elevator"].get("refinement") or {}),
            "button_orientation": button_orientation,
            "standoff_m": float(options["elevator"]["standoff_m"]),
            "keep_locked_at_home": not disable_on_exit,
            "dog_stance_lock": {
                "enabled": bool(dog_lock),
                "stop_api_id": SPORT_API_STOP_MOVE,
                "lock_api_id": SPORT_API_STAND_UP,
                "unlock_api_id": SPORT_API_BALANCE_STAND,
                "settle_s": float(dog_lock_settle_s),
                "backend": str(dog_backend),
                "strict_stop_move": bool(strict_stop_move),
            },
            "preview": {
                "enabled": bool(enable_preview),
                "port": int(preview_port) if enable_preview else 0,
            },
            "daemon_enabled": bool(use_daemon),
            "preload_yolo": bool(preload_yolo),
            "elapsed_s": round(time.monotonic() - started_at, 3),
        }

    # Prewarm vision daemon in background while call-button stage runs pure OpenCV!
    daemon_client: Optional[Any] = None
    daemon_info: dict[str, Any] = {"enabled": False}
    if use_daemon:
        client = (
            daemon_client_factory(socket_path or default_socket_path())
            if daemon_client_factory is not None
            else VisionDaemonClient(socket_path or default_socket_path())
        )
        try:
            daemon_info = client.ensure_started_async(
                config_path=config_path,
                workflow_path=workflow_path,
                ocr_device=ocr_device or str(options.get("ocr", {}).get("device", "auto")),
                ocr_engine=ocr_engine if ocr_engine is not None else auto_detect_ocr_engine(PROJECT_ROOT),
                preload_yolo=preload_yolo,
                idle_timeout_s=idle_timeout_s,
                enable_preview=enable_preview,
                preview_port=preview_port,
            )
            daemon_info["enabled"] = True
            daemon_client = client
        except Exception as exc:
            print(f"[CallSkill] Vision daemon prewarm skipped: {exc}", file=sys.stderr, flush=True)
            daemon_info = {"enabled": False, "error": str(exc)}

    preview = _PreviewPublisher(enabled=enable_preview, port=preview_port, daemon_client=daemon_client)
    preview.start()

    is_cancelled, restore_signals = _install_cancel_signals()
    camera = None
    robot = None
    dog_locker = None
    dog_lock_active = bool(execute and dog_lock)
    dog_state: dict[str, Any] = {
        "enabled": dog_lock_active,
        "locked": False,
        "unlocked": False,
    }
    if not dog_lock_active:
        dog_state["reason"] = "dry_run" if dry_run else "disabled_by_flag"
    mode_label = "ELEVATOR_CALL_EXECUTE" if execute else "ELEVATOR_CALL_DRY_RUN"

    try:
        hand_eye = _load_hand_eye_for_cfg(cfg, PROJECT_ROOT)
        if hand_eye is None:
            raise RuntimeError("eye-in-hand hand_eye.npz calibration not found")

        if camera_factory is not None:
            camera = camera_factory(cfg)
        else:
            from drivers.camera import make_camera

            camera = make_camera(cfg)
        camera.open()
        camera.warm_up(10)

        if dog_lock_active:
            dog_locker = (
                dog_locker_factory()
                if dog_locker_factory is not None
                else Go2StanceLocker(
                    backend=dog_backend,
                    container=dog_docker_container,
                    ros_setup=dog_ros_setup,
                    settle_s=dog_lock_settle_s,
                    require_stop_move_ack=strict_stop_move,
                )
            )
            dog_state["lock"] = dog_locker.lock_stand()
            dog_state["locked"] = True

        if execute:
            runtime_cfg = app.robot_runtime_config(cfg, options)
            robot = robot_factory(runtime_cfg) if robot_factory is not None else motion.Robot(runtime_cfg)
            robot.start(gripper_posvel=True)
            head_goal = target_view + [float(options["gripper"]["closed_angle_deg"])]
            robot.head_up(
                head_goal,
                duration=float(options["startup_view"]["duration_s"]),
                cancelled=is_cancelled,
                closed_tolerance=float(options["gripper"]["closed_tolerance_rad"]),
                wait_for_arrival=bool(options["startup_view"]["wait_for_arrival"]),
            )
            settle_s = float(settings.get("settle_s", 0.3))
            if settle_s > 0:
                time.sleep(settle_s)

        detector = detector_factory() if detector_factory is not None else CallPanelDetector(required=3)
        deadline = time.monotonic() + float(timeout_s)
        frame_id = 0
        matched_snap = None
        matched_ring = None
        matched_res = None
        last_snap = None
        last_res = None
        last_state = "NO_FRAME"

        while time.monotonic() < deadline:
            if is_cancelled():
                raise motion.MotionCancelled("interrupted by signal")
            frame_id += 1
            snap = _capture_snapshot(camera, robot, frame_id, generation=1)
            if snap is None:
                time.sleep(0.02)
                continue
            res = detector.process(snap.color, captured_at=snap.captured_at, generation=1)
            last_snap = snap
            last_res = res
            last_state = str(getattr(res, "state", "UNKNOWN"))
            rem = max(0.0, deadline - time.monotonic())
            preview.publish(
                lambda _img=snap.color, _res=res, _st=last_state, _fid=frame_id, _rem=rem: render_call_preview(
                    _img, _res, direction=norm_dir, state_banner=f"SEARCHING ({_st})", frame_id=_fid, remaining_s=_rem
                ),
                {"stage": "CALL", "target": norm_dir, "state": f"SEARCHING:{last_state}", "frame_id": frame_id},
            )
            if last_state == "STABLE" and len(res.pair) == 2:
                idx = 0 if norm_dir == "UP" else 1
                candidate_ring = res.pair[idx]
                try:
                    camera_point, base_point = geometry.point_from_button(
                        snap, SimpleNamespace(ring=candidate_ring), hand_eye, cfg
                    )
                    corrected_base = geometry.offset_target_base(base_point, call_offset)
                except ValueError as exc:
                    last_state = f"GEOMETRY_RETRY:{exc}"
                    time.sleep(0.03)
                    continue
                matched_snap = snap
                matched_ring = candidate_ring
                matched_res = res
                break
            time.sleep(0.02)

        if matched_snap is None or matched_ring is None:
            if last_snap is not None:
                preview.publish(
                    lambda: render_call_preview(
                        last_snap.color,
                        last_res,
                        direction=norm_dir,
                        state_banner=f"NOT_FOUND ({last_state})",
                        frame_id=frame_id,
                    ),
                    {"stage": "CALL", "target": norm_dir, "state": "NOT_FOUND", "detail": last_state},
                    force=True,
                )
            homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
            robot = None
            dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
            payload: dict[str, Any] = {
                "status": "NOT_FOUND",
                "mode": mode_label,
                "direction": norm_dir,
                "press_stage": press_stage,
                "view_joints_deg": target_view,
                "last_state": last_state,
                "frames_checked": frame_id,
                "homed": homed,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "daemon_prewarm": daemon_info,
                "preview": preview.info(),
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"未在 {timeout_s:.1f}s 内稳定检测到外呼双键 (last_state={last_state})",
            }
            if home_err:
                payload["home_error"] = home_err
            if dog_unlock_err:
                payload["dog_unlock_error"] = dog_unlock_err
            return 1, payload

        preview.publish(
            lambda: render_call_preview(
                matched_snap.color,
                matched_res,
                direction=norm_dir,
                state_banner="TARGET LOCKED -> PRESSING" if execute else "TARGET LOCKED (DRY RUN)",
                target_ring=matched_ring,
                base_point=corrected_base,
                frame_id=frame_id,
            ),
            {"stage": "CALL", "target": norm_dir, "state": "PRESSING" if execute else "LOCKED", "frame_id": frame_id},
            force=True,
        )

        refinement_info: dict[str, Any] = {"enabled": bool((options["elevator"].get("refinement") or {}).get("enabled", False)), "used": False, "status": "DRY_RUN"}
        if execute:
            frame_counter = [frame_id]
            call_label = "U" if norm_dir == "UP" else "D"

            def _reset_call() -> None:
                if hasattr(detector, "reset"):
                    detector.reset()

            def _proc_call(snap: Any, _focus: Optional[tuple[float, float]]) -> Any:
                return detector.process(snap.color, captured_at=snap.captured_at, generation=snap.generation)

            def _preview_call_refine(snap: Any, res_r: Any) -> None:
                preview.publish(
                    lambda _img=snap.color, _res=res_r, _fid=snap.frame_id: render_call_preview(
                        _img, _res, direction=norm_dir, state_banner="STANDOFF REFINING", frame_id=_fid
                    ),
                    {"stage": "CALL", "target": norm_dir, "state": "REFINING", "frame_id": snap.frame_id},
                )

            refinement_info = _execute_button_plan_b(
                robot=robot,
                camera=camera,
                hand_eye=hand_eye,
                cfg=cfg,
                options=options,
                settings=settings,
                matched_snap=matched_snap,
                matched_button=SimpleNamespace(ring=matched_ring),
                corrected_base=corrected_base,
                raw_offset=call_offset,
                kind="call",
                label=call_label,
                press_stage=press_stage,
                is_cancelled=is_cancelled,
                frame_id_ref=frame_counter,
                reset_detector=_reset_call,
                process_frame=_proc_call,
                on_refine_frame=_preview_call_refine,
            )
            frame_id = frame_counter[0]

        homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
        robot = None
        dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
        if execute and not homed:
            payload = {
                "status": "ERROR",
                "mode": mode_label,
                "direction": norm_dir,
                "press_stage": press_stage,
                "homed": False,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "daemon_prewarm": daemon_info,
                "preview": preview.info(),
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"按压已完成但回零未确认：{home_err}",
            }
            if dog_unlock_err:
                payload["dog_unlock_error"] = dog_unlock_err
            return 1, payload
        if dog_unlock_err:
            return 1, {
                "status": "ERROR",
                "mode": mode_label,
                "direction": norm_dir,
                "press_stage": press_stage,
                "homed": homed,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "dog_unlock_error": dog_unlock_err,
                "daemon_prewarm": daemon_info,
                "preview": preview.info(),
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"机械臂已回零锁止，但机器狗解除站立锁定(BalanceStand)失败：{dog_unlock_err}",
            }

        preview.publish(
            lambda: render_call_preview(
                matched_snap.color,
                matched_res,
                direction=norm_dir,
                state_banner="SUCCESS (HOMED & LOCKED)",
                target_ring=matched_ring,
                base_point=corrected_base,
                frame_id=frame_id,
            ),
            {"stage": "CALL", "target": norm_dir, "state": "SUCCESS", "frame_id": frame_id},
            force=True,
        )

        return 0, {
            "status": "SUCCESS",
            "mode": mode_label,
            "direction": norm_dir,
            "press_stage": press_stage,
            "view_joints_deg": target_view,
            "pixel_center": [int(matched_ring.center[0]), int(matched_ring.center[1])],
            "button_camera_m": [round(float(v), 5) for v in camera_point.tolist()],
            "button_base_m": [round(float(v), 5) for v in corrected_base.tolist()],
            "call_target_offset_base_m": call_offset,
            "joint_zero_offset_deg": [round(float(v), 4) for v in np.degrees(motion.configured_joint_zero_offset_rad(cfg)).tolist()],
            "refinement": refinement_info,
            "frames_checked": frame_id,
            "homed": homed,
            "motors_locked": locked,
            "dog_stance": dog_state,
            "daemon_prewarm": daemon_info,
            "preview": preview.info(),
            "elapsed_s": round(time.monotonic() - started_at, 3),
        }
    except BaseException as exc:
        homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
        robot = None
        dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
        payload = {
            "status": "ERROR",
            "mode": mode_label,
            "direction": norm_dir,
            "press_stage": press_stage,
            "homed": homed,
            "motors_locked": locked,
            "dog_stance": dog_state,
            "daemon_prewarm": daemon_info,
            "preview": preview.info(),
            "elapsed_s": round(time.monotonic() - started_at, 3),
            "message": f"{type(exc).__name__}: {exc}",
        }
        if home_err:
            payload["home_error"] = home_err
        if dog_unlock_err:
            payload["dog_unlock_error"] = dog_unlock_err
        return 1, payload
    finally:
        preview.close()
        if robot is not None:
            _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
            robot = None
        if dog_locker is not None:
            _unlock_dog_after_arm(dog_locker, dog_state)
            try:
                dog_locker.close()
            except Exception:
                pass
        if camera is not None:
            try:
                camera.close()
            except Exception:
                pass
        restore_signals()


def run_press_floor(
    *,
    floor: str,
    execute: bool = False,
    dry_run: bool = False,
    simulate: bool = False,
    press_stage: str = "contact",
    timeout_s: float = 15.0,
    view_deg: Optional[list[float]] = None,
    config_path: Path = PROJECT_ROOT / "config/default.yaml",
    workflow_path: Path = PROJECT_ROOT / "config/261105_my_elevator.yaml",
    journey_path: Path = PROJECT_ROOT / "config/261113_my_journey.yaml",
    socket_path: Optional[str] = None,
    use_daemon: bool = True,
    preload_yolo: bool = False,
    ocr_device: Optional[str] = None,
    ocr_engine: Optional[Path] = None,
    idle_timeout_s: float = DEFAULT_IDLE_TIMEOUT_S,
    disable_on_exit: bool = False,
    dog_lock: bool = True,
    dog_lock_settle_s: float = DEFAULT_LOCK_SETTLE_S,
    dog_backend: str = "auto",
    dog_docker_container: str = DEFAULT_DOCKER_CONTAINER,
    dog_ros_setup: str = DEFAULT_ROS_SETUP,
    strict_stop_move: bool = False,
    enable_preview: bool = True,
    preview_port: int = DEFAULT_PREVIEW_PORT,
    record_frames: bool = True,
    record_dir: Optional[Path] = None,
    record_interval_s: float = DEFAULT_RECORD_INTERVAL_S,
    record_keep_last: int = DEFAULT_RECORD_KEEP_LAST,
    camera_factory: Any = None,
    robot_factory: Any = None,
    local_detector_factory: Any = None,
    daemon_client_factory: Any = None,
    dog_locker_factory: Any = None,
) -> tuple[int, dict[str, Any]]:
    """Run standalone elevator numeric floor-button skill."""
    from elevator import app, geometry, motion

    started_at = time.monotonic()
    norm_floor = normalize_floor_arg(floor)
    if press_stage not in ("approach", "contact"):
        raise ValueError(f"invalid --press-stage {press_stage!r}; expected approach or contact")
    if timeout_s <= 0 or not np.isfinite(timeout_s):
        raise ValueError("--timeout must be a positive finite number")
    if dog_lock_settle_s < 0 or not np.isfinite(dog_lock_settle_s):
        raise ValueError("--dog-lock-settle must be a finite non-negative number")
    if sum(bool(x) for x in (execute, dry_run, simulate)) != 1:
        raise ValueError("specify exactly one of --execute, --dry-run, or --simulate")

    cfg, options, settings = _load_configs(config_path, workflow_path, journey_path)
    limits = motion.configured_arm_position_limits(cfg)
    target_view = default_floor_view_deg(options) if view_deg is None else [float(v) for v in view_deg]
    motion.checked_head_goal(target_view, limits)
    floor_offset = [float(v) for v in options["elevator"]["target_offset_base_m"]]
    button_orientation = str(options["elevator"].get("button_orientation", "free"))

    if simulate:
        return 0, {
            "status": "SUCCESS",
            "mode": "ELEVATOR_FLOOR_SIMULATE",
            "floor": norm_floor,
            "press_stage": press_stage,
            "view_joints_deg": target_view,
            "floor_target_offset_base_m": floor_offset,
            "joint_zero_offset_deg": [round(float(v), 4) for v in np.degrees(motion.configured_joint_zero_offset_rad(cfg)).tolist()],
            "refinement": dict(options["elevator"].get("refinement") or {}),
            "button_orientation": button_orientation,
            "standoff_m": float(options["elevator"]["standoff_m"]),
            "geometry_only": True,
            "keep_locked_at_home": not disable_on_exit,
            "dog_stance_lock": {
                "enabled": bool(dog_lock),
                "stop_api_id": SPORT_API_STOP_MOVE,
                "lock_api_id": SPORT_API_STAND_UP,
                "unlock_api_id": SPORT_API_BALANCE_STAND,
                "settle_s": float(dog_lock_settle_s),
                "backend": str(dog_backend),
                "strict_stop_move": bool(strict_stop_move),
            },
            "preview": {
                "enabled": bool(enable_preview),
                "port": int(preview_port) if enable_preview else 0,
            },
            "recording": {
                "enabled": bool(record_frames),
                "base_dir": str(record_dir if record_dir is not None else (PROJECT_ROOT / "recordings")),
            },
            "daemon_enabled": bool(use_daemon),
            "elapsed_s": round(time.monotonic() - started_at, 3),
        }

    # Step A: Start/probe vision daemon FIRST so if CALL was skipped, OCR warms up
    # in parallel with camera open + dog StandUp lock + arm enable + head-up!
    daemon_client: Optional[Any] = None
    daemon_meta: dict[str, Any] = {"enabled": False}
    if use_daemon:
        daemon_client = (
            daemon_client_factory(socket_path or default_socket_path())
            if daemon_client_factory is not None
            else VisionDaemonClient(socket_path or default_socket_path())
        )
        try:
            daemon_meta = daemon_client.ensure_started_async(
                config_path=config_path,
                workflow_path=workflow_path,
                ocr_device=ocr_device or str(options.get("ocr", {}).get("device", "auto")),
                ocr_engine=ocr_engine if ocr_engine is not None else auto_detect_ocr_engine(PROJECT_ROOT),
                preload_yolo=preload_yolo,
                idle_timeout_s=idle_timeout_s,
                enable_preview=enable_preview,
                preview_port=preview_port,
            )
            daemon_meta["enabled"] = True
        except Exception as exc:
            print(f"[FloorSkill] Vision daemon start failed; will fallback locally: {exc}", file=sys.stderr, flush=True)
            daemon_client = None
            daemon_meta = {"enabled": False, "error": str(exc)}

    preview = _PreviewPublisher(enabled=enable_preview, port=preview_port, daemon_client=daemon_client)
    preview.start()
    recorder = FloorSessionRecorder(
        base_dir=record_dir if record_dir is not None else (PROJECT_ROOT / "recordings"),
        target_floor=norm_floor,
        enabled=bool(record_frames),
        keep_last=record_keep_last,
        min_interval_s=record_interval_s,
    )

    is_cancelled, restore_signals = _install_cancel_signals()
    camera = None
    robot = None
    dog_locker = None
    dog_lock_active = bool(execute and dog_lock)
    dog_state: dict[str, Any] = {
        "enabled": dog_lock_active,
        "locked": False,
        "unlocked": False,
    }
    if not dog_lock_active:
        dog_state["reason"] = "dry_run" if dry_run else "disabled_by_flag"
    mode_label = "ELEVATOR_FLOOR_EXECUTE" if execute else "ELEVATOR_FLOOR_DRY_RUN"
    vision_backend = "daemon"

    try:
        hand_eye = _load_hand_eye_for_cfg(cfg, PROJECT_ROOT)
        if hand_eye is None:
            raise RuntimeError("eye-in-hand hand_eye.npz calibration not found")

        if camera_factory is not None:
            camera = camera_factory(cfg)
        else:
            from drivers.camera import make_camera

            camera = make_camera(cfg)
        camera.open()
        camera.warm_up(10)

        if dog_lock_active:
            dog_locker = (
                dog_locker_factory()
                if dog_locker_factory is not None
                else Go2StanceLocker(
                    backend=dog_backend,
                    container=dog_docker_container,
                    ros_setup=dog_ros_setup,
                    settle_s=dog_lock_settle_s,
                    require_stop_move_ack=strict_stop_move,
                )
            )
            dog_state["lock"] = dog_locker.lock_stand()
            dog_state["locked"] = True

        if execute:
            runtime_cfg = app.robot_runtime_config(cfg, options)
            robot = robot_factory(runtime_cfg) if robot_factory is not None else motion.Robot(runtime_cfg)
            robot.start(gripper_posvel=True)
            head_goal = target_view + [float(options["gripper"]["closed_angle_deg"])]
            robot.head_up(
                head_goal,
                duration=float(options["startup_view"]["duration_s"]),
                cancelled=is_cancelled,
                closed_tolerance=float(options["gripper"]["closed_tolerance_rad"]),
                wait_for_arrival=bool(options["startup_view"]["wait_for_arrival"]),
            )
            settle_s = float(settings.get("settle_s", 0.3))
            if settle_s > 0:
                time.sleep(settle_s)

        # Step B: Attach to warm daemon, or fall back seamlessly to local OCR!
        local_detector: Any = None
        if daemon_client is not None:
            try:
                st = daemon_client.wait_ocr_ready(timeout_s=15.0)
                daemon_client.reset_panel(wait_ready_s=5.0)
                daemon_meta["ocr_ready"] = True
                daemon_meta["ocr_load_s"] = st.get("ocr_load_s")
                vision_backend = "daemon_hot" if daemon_meta.get("already_running") else "daemon_parallel"
            except Exception as exc:
                print(
                    f"[FloorSkill] Vision daemon unavailable ({exc}); falling back to local geometry_only OCR",
                    file=sys.stderr,
                    flush=True,
                )
                daemon_client = None
                preview.set_daemon_client(None)
                daemon_meta["fallback_reason"] = str(exc)

        if daemon_client is None:
            vision_backend = "local_fallback" if use_daemon else "local"
            local_detector = (
                local_detector_factory(cfg, options)
                if local_detector_factory is not None
                else build_panel_detector(
                    cfg,
                    options,
                    ocr_device=ocr_device,
                    ocr_engine=ocr_engine,
                )
            )
            reset_panel_detector(local_detector)

        tracker = app._tracker(options)
        min_conf = float(options["ocr"]["min_confidence"])
        deadline = time.monotonic() + float(timeout_s)
        frame_id = 0
        matched_snap = None
        matched_button = None
        matched_res = None
        last_snap = None
        last_res = None
        detected_floors: set[str] = set()
        last_reason = "NO_PANEL"

        while time.monotonic() < deadline:
            if is_cancelled():
                raise motion.MotionCancelled("interrupted by signal")
            frame_id += 1
            snap = _capture_snapshot(camera, robot, frame_id, generation=1)
            if snap is None:
                time.sleep(0.02)
                continue

            if daemon_client is not None:
                try:
                    res = daemon_client.process_panel(snap.color, captured_at=snap.captured_at)
                except Exception as exc:
                    print(
                        f"[FloorSkill] Daemon frame error ({exc}); switching to local fallback",
                        file=sys.stderr,
                        flush=True,
                    )
                    daemon_client = None
                    preview.set_daemon_client(None)
                    vision_backend = "local_fallback"
                    local_detector = (
                        local_detector_factory(cfg, options)
                        if local_detector_factory is not None
                        else build_panel_detector(cfg, options, ocr_device=ocr_device, ocr_engine=ocr_engine)
                    )
                    reset_panel_detector(local_detector)
                    res = local_detector.process(snap.color, captured_at=snap.captured_at)
            else:
                res = local_detector.process(snap.color, captured_at=snap.captured_at)

            last_snap = snap
            last_res = res
            tracker.update(res, snap.generation, camera_pose=snap.T_base_end, now=snap.captured_at)
            for b in res.buttons:
                if b.text is not None:
                    detected_floors.add(str(b.text))
            for cached in (res.tracking or {}).get("display_label_cache", {}).values():
                if isinstance(cached, dict) and cached.get("text") is not None:
                    detected_floors.add(str(cached["text"]))
            for mem in tracker.cached_labels(now=snap.captured_at):
                detected_floors.add(str(mem.label))

            rem = max(0.0, deadline - time.monotonic())
            sorted_floors = sorted(detected_floors)
            render_search = (
                lambda _img=snap.color, _res=res, _fl=sorted_floors, _bk=vision_backend, _fid=frame_id, _rem=rem, _lr=last_reason: render_floor_preview(
                    _img,
                    _res,
                    floor=norm_floor,
                    state_banner=f"SEARCHING ({_lr})",
                    detected_floors=_fl,
                    backend=_bk,
                    frame_id=_fid,
                    remaining_s=_rem,
                )
            )
            preview_jpg = preview.publish(
                render_search,
                {
                    "stage": "FLOOR",
                    "target": norm_floor,
                    "state": f"SEARCHING:{last_reason}",
                    "backend": vision_backend,
                    "detected_floors": sorted_floors,
                    "frame_id": frame_id,
                },
            )
            recorder.record_frame(
                frame_id=frame_id,
                color=snap.color,
                depth_mm=snap.depth_mm,
                result=res,
                detected_floors=sorted_floors,
                last_reason=last_reason,
                vision_backend=vision_backend,
                state="SEARCHING",
                annotated_jpeg=preview_jpg,
                render_annotated_fn=None if preview_jpg else render_search,
            )

            if res.errors:
                last_reason = ";".join(res.errors)
                time.sleep(0.02)
                continue
            if res.panel_bbox is None or not tracker.panel.stable:
                last_reason = "PANEL_UNSTABLE" if res.panel_bbox is not None else "NO_PANEL"
                time.sleep(0.02)
                continue

            try:
                button = geometry.select_floor(res, tracker, norm_floor, min_conf, now=snap.captured_at)
                camera_point, base_point = geometry.point_from_button(snap, button, hand_eye, cfg)
                corrected_base = geometry.offset_target_base(base_point, floor_offset)
            except ValueError as exc:
                last_reason = str(exc)
                time.sleep(0.02)
                continue

            matched_snap = snap
            matched_button = button
            matched_res = res
            break

        if matched_snap is None or matched_button is None:
            if last_snap is not None:
                render_not_found = lambda: render_floor_preview(
                    last_snap.color,
                    last_res,
                    floor=norm_floor,
                    state_banner=f"NOT_FOUND ({last_reason})",
                    detected_floors=sorted(detected_floors),
                    backend=vision_backend,
                    frame_id=frame_id,
                )
                nf_jpg = preview.publish(
                    render_not_found,
                    {
                        "stage": "FLOOR",
                        "target": norm_floor,
                        "state": "NOT_FOUND",
                        "backend": vision_backend,
                        "detected_floors": sorted(detected_floors),
                        "detail": last_reason,
                    },
                    force=True,
                )
                recorder.record_frame(
                    frame_id=frame_id,
                    color=last_snap.color,
                    depth_mm=last_snap.depth_mm,
                    result=last_res,
                    detected_floors=sorted(detected_floors),
                    last_reason=last_reason,
                    vision_backend=vision_backend,
                    state="NOT_FOUND",
                    annotated_jpeg=nf_jpg,
                    render_annotated_fn=None if nf_jpg else render_not_found,
                    force=True,
                )
            homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
            robot = None
            dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
            rec_info = recorder.close(
                final_status="NOT_FOUND",
                summary={
                    "detected_floors": sorted(detected_floors),
                    "last_reason": last_reason,
                    "frames_checked": frame_id,
                    "vision_backend": vision_backend,
                    "view_joints_deg": target_view,
                },
            )
            payload: dict[str, Any] = {
                "status": "NOT_FOUND",
                "mode": mode_label,
                "floor": norm_floor,
                "press_stage": press_stage,
                "view_joints_deg": target_view,
                "detected_floors": sorted(detected_floors),
                "last_reason": last_reason,
                "frames_checked": frame_id,
                "vision_backend": vision_backend,
                "daemon_info": daemon_meta,
                "preview": preview.info(),
                "recording": rec_info,
                "recording_dir": rec_info.get("dir"),
                "homed": homed,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"未在 {timeout_s:.1f}s 内稳定识别到 {norm_floor} 楼按键 ({last_reason})",
            }
            if home_err:
                payload["home_error"] = home_err
            if dog_unlock_err:
                payload["dog_unlock_error"] = dog_unlock_err
            return 1, payload

        render_locked = lambda: render_floor_preview(
            matched_snap.color,
            matched_res,
            floor=norm_floor,
            state_banner="TARGET LOCKED -> PRESSING" if execute else "TARGET LOCKED (DRY RUN)",
            target_button=matched_button,
            detected_floors=sorted(detected_floors),
            backend=vision_backend,
            base_point=corrected_base,
            frame_id=frame_id,
        )
        locked_jpg = preview.publish(
            render_locked,
            {
                "stage": "FLOOR",
                "target": norm_floor,
                "state": "PRESSING" if execute else "LOCKED",
                "backend": vision_backend,
                "detected_floors": sorted(detected_floors),
                "frame_id": frame_id,
            },
            force=True,
        )
        recorder.record_frame(
            frame_id=frame_id,
            color=matched_snap.color,
            depth_mm=matched_snap.depth_mm,
            result=matched_res,
            detected_floors=sorted(detected_floors),
            last_reason="LOCKED",
            vision_backend=vision_backend,
            state="LOCKED",
            annotated_jpeg=locked_jpg,
            render_annotated_fn=None if locked_jpg else render_locked,
            force=True,
        )

        refinement_info: dict[str, Any] = {"enabled": bool((options["elevator"].get("refinement") or {}).get("enabled", False)), "used": False, "status": "DRY_RUN"}
        if execute:
            frame_counter = [frame_id]

            def _reset_floor_detector() -> None:
                nonlocal daemon_client, local_detector, vision_backend
                if daemon_client is not None:
                    try:
                        daemon_client.reset_panel(wait_ready_s=5.0)
                        return
                    except Exception as exc:
                        print(
                            f"[FloorSkill] Daemon reset error during refine ({exc}); switching to local fallback",
                            file=sys.stderr,
                            flush=True,
                        )
                        daemon_client = None
                        preview.set_daemon_client(None)
                        vision_backend = "local_fallback"
                if local_detector is None:
                    local_detector = (
                        local_detector_factory(cfg, options)
                        if local_detector_factory is not None
                        else build_panel_detector(cfg, options, ocr_device=ocr_device, ocr_engine=ocr_engine)
                    )
                reset_panel_detector(local_detector)

            def _proc_floor(snap: Any, focus_px: Optional[tuple[float, float]]) -> Any:
                nonlocal daemon_client, local_detector, vision_backend
                if daemon_client is not None:
                    try:
                        return daemon_client.process_panel(
                            snap.color, captured_at=snap.captured_at, focus_px=focus_px
                        )
                    except Exception as exc:
                        print(
                            f"[FloorSkill] Daemon refine error ({exc}); switching to local fallback",
                            file=sys.stderr,
                            flush=True,
                        )
                        daemon_client = None
                        preview.set_daemon_client(None)
                        vision_backend = "local_fallback"
                        local_detector = (
                            local_detector_factory(cfg, options)
                            if local_detector_factory is not None
                            else build_panel_detector(cfg, options, ocr_device=ocr_device, ocr_engine=ocr_engine)
                        )
                        reset_panel_detector(local_detector)
                try:
                    return local_detector.process(snap.color, captured_at=snap.captured_at, focus_px=focus_px)
                except TypeError:
                    return local_detector.process(snap.color, captured_at=snap.captured_at)

            def _preview_floor_refine(snap: Any, res_r: Any) -> None:
                preview.publish(
                    lambda _img=snap.color, _res=res_r, _fid=snap.frame_id: render_floor_preview(
                        _img,
                        _res,
                        floor=norm_floor,
                        state_banner="STANDOFF REFINING",
                        detected_floors=sorted(detected_floors),
                        backend=vision_backend,
                        frame_id=_fid,
                    ),
                    {
                        "stage": "FLOOR",
                        "target": norm_floor,
                        "state": "REFINING",
                        "backend": vision_backend,
                        "frame_id": snap.frame_id,
                    },
                )

            refinement_info = _execute_button_plan_b(
                robot=robot,
                camera=camera,
                hand_eye=hand_eye,
                cfg=cfg,
                options=options,
                settings=settings,
                matched_snap=matched_snap,
                matched_button=matched_button,
                corrected_base=corrected_base,
                raw_offset=floor_offset,
                kind="panel",
                label=norm_floor,
                press_stage=press_stage,
                is_cancelled=is_cancelled,
                frame_id_ref=frame_counter,
                reset_detector=_reset_floor_detector,
                process_frame=_proc_floor,
                on_refine_frame=_preview_floor_refine,
            )
            frame_id = frame_counter[0]

        homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
        robot = None
        dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
        if execute and not homed:
            payload = {
                "status": "ERROR",
                "mode": mode_label,
                "floor": norm_floor,
                "press_stage": press_stage,
                "vision_backend": vision_backend,
                "preview": preview.info(),
                "homed": False,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"按压已完成但回零未确认：{home_err}",
            }
            if dog_unlock_err:
                payload["dog_unlock_error"] = dog_unlock_err
            return 1, payload
        if dog_unlock_err:
            return 1, {
                "status": "ERROR",
                "mode": mode_label,
                "floor": norm_floor,
                "press_stage": press_stage,
                "vision_backend": vision_backend,
                "preview": preview.info(),
                "homed": homed,
                "motors_locked": locked,
                "dog_stance": dog_state,
                "dog_unlock_error": dog_unlock_err,
                "elapsed_s": round(time.monotonic() - started_at, 3),
                "message": f"机械臂已回零锁止，但机器狗解除站立锁定(BalanceStand)失败：{dog_unlock_err}",
            }

        preview.publish(
            lambda: render_floor_preview(
                matched_snap.color,
                matched_res,
                floor=norm_floor,
                state_banner="SUCCESS (HOMED & LOCKED)",
                target_button=matched_button,
                detected_floors=sorted(detected_floors),
                backend=vision_backend,
                base_point=corrected_base,
                frame_id=frame_id,
            ),
            {
                "stage": "FLOOR",
                "target": norm_floor,
                "state": "SUCCESS",
                "backend": vision_backend,
                "detected_floors": sorted(detected_floors),
                "frame_id": frame_id,
            },
            force=True,
        )

        rec_info = recorder.close(
            final_status="SUCCESS",
            summary={
                "detected_floors": sorted(detected_floors),
                "frames_checked": frame_id,
                "vision_backend": vision_backend,
                "view_joints_deg": target_view,
                "pixel_center": [int(matched_button.ring.center[0]), int(matched_button.ring.center[1])],
            },
        )
        return 0, {
            "status": "SUCCESS",
            "mode": mode_label,
            "floor": norm_floor,
            "press_stage": press_stage,
            "view_joints_deg": target_view,
            "detected_floors": sorted(detected_floors),
            "pixel_center": [int(matched_button.ring.center[0]), int(matched_button.ring.center[1])],
            "button_camera_m": [round(float(v), 5) for v in camera_point.tolist()],
            "button_base_m": [round(float(v), 5) for v in corrected_base.tolist()],
            "floor_target_offset_base_m": floor_offset,
            "joint_zero_offset_deg": [round(float(v), 4) for v in np.degrees(motion.configured_joint_zero_offset_rad(cfg)).tolist()],
            "refinement": refinement_info,
            "frames_checked": frame_id,
            "vision_backend": vision_backend,
            "daemon_info": daemon_meta,
            "preview": preview.info(),
            "recording": rec_info,
            "recording_dir": rec_info.get("dir"),
            "homed": homed,
            "motors_locked": locked,
            "dog_stance": dog_state,
            "elapsed_s": round(time.monotonic() - started_at, 3),
        }
    except BaseException as exc:
        homed, locked, home_err = _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
        robot = None
        dog_unlock_err = _unlock_dog_after_arm(dog_locker, dog_state)
        rec_info = recorder.close(
            final_status="ERROR",
            summary={"error": f"{type(exc).__name__}: {exc}", "vision_backend": vision_backend},
        )
        payload = {
            "status": "ERROR",
            "mode": mode_label,
            "floor": norm_floor,
            "press_stage": press_stage,
            "vision_backend": vision_backend,
            "preview": preview.info(),
            "recording": rec_info,
            "recording_dir": rec_info.get("dir"),
            "homed": homed,
            "motors_locked": locked,
            "dog_stance": dog_state,
            "elapsed_s": round(time.monotonic() - started_at, 3),
            "message": f"{type(exc).__name__}: {exc}",
        }
        if home_err:
            payload["home_error"] = home_err
        if dog_unlock_err:
            payload["dog_unlock_error"] = dog_unlock_err
        return 1, payload
    finally:
        recorder.close(final_status="FINALLY")
        preview.close()
        if robot is not None:
            _finish_robot_locked(robot, disable_on_exit=disable_on_exit)
            robot = None
        if dog_locker is not None:
            _unlock_dog_after_arm(dog_locker, dog_state)
            try:
                dog_locker.close()
            except Exception:
                pass
        if camera is not None:
            try:
                camera.close()
            except Exception:
                pass
        restore_signals()
