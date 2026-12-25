#!/usr/bin/env python3
"""Standalone non-interactive CLI skill for pressing elevator cabin floor buttons."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys


def _bootstrap_root() -> Path:
    env_root = os.environ.get("REBOT_PROJECT_ROOT")
    if env_root and (Path(env_root) / "go2_arm" / "skills").is_dir():
        root = Path(env_root).resolve()
    else:
        root = Path(__file__).resolve().parents[3]
    for path in (root, root / "sdk" / "reBotArm_control_py"):
        path_str = str(path)
        if path.is_dir():
            if path_str in sys.path:
                sys.path.remove(path_str)
            sys.path.insert(0, path_str)
    return root


ROOT = _bootstrap_root()

from go2_arm.go2.stance_lock import DEFAULT_DOCKER_CONTAINER, DEFAULT_LOCK_SETTLE_S, DEFAULT_ROS_SETUP
from go2_arm.skills.elevator_runner import StdoutJsonChannel, parse_view_deg, run_press_floor
from go2_arm.skills.preview_stream import DEFAULT_PREVIEW_PORT
from go2_arm.skills.vision_daemon import DEFAULT_IDLE_TIMEOUT_S


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Press elevator cabin numeric floor button with arm + eye-in-hand camera")
    p.add_argument("--floor", required=True, help="Target floor (e.g. 3, 12, -1, B1)")
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--execute", action="store_true", help="Execute real arm motion and lock at 0° home on exit")
    mode.add_argument("--dry-run", action="store_true", help="Run live camera detection only without moving the arm")
    mode.add_argument("--simulate", action="store_true", help="Offline config/view/offset validation without devices")
    p.add_argument("--press-stage", choices=("approach", "contact"), default="contact")
    p.add_argument("--timeout", type=float, default=15.0, help="Detection timeout in seconds")
    p.add_argument("--view-deg", default=None, help="Optional 6 comma-separated joint angles in degrees")
    p.add_argument("--config", type=Path, default=ROOT / "config/default.yaml")
    p.add_argument("--workflow-config", type=Path, default=ROOT / "config/261105_my_elevator.yaml")
    p.add_argument("--journey-config", type=Path, default=ROOT / "config/261113_my_journey.yaml")
    p.add_argument("--vision-socket", default=None, help="Override Unix socket path for vision prewarm daemon")
    p.add_argument("--no-daemon", action="store_true", help="Disable vision daemon and run geometry_only OCR in-process")
    p.add_argument("--preload-yolo", action="store_true", help="Also prewarm YOLOE after OCR in background daemon")
    p.add_argument("--ocr-device", choices=("cuda", "cpu", "auto"), default=None)
    p.add_argument("--ocr-engine", type=Path, default=None)
    p.add_argument("--idle-timeout", type=float, default=DEFAULT_IDLE_TIMEOUT_S)
    p.add_argument("--disable-on-exit", action="store_true", help="Disable motors after homing (default keeps locked at 0°)")
    p.add_argument("--no-dog-lock", action="store_true", help="Skip Go2 StandUp stance lock/unlock in --execute mode")
    p.add_argument("--dog-lock-settle", type=float, default=DEFAULT_LOCK_SETTLE_S, help="Seconds to settle after Go2 StandUp")
    p.add_argument("--dog-backend", choices=("auto", "ros2_docker", "unitree_sdk2py"), default="auto")
    p.add_argument("--dog-docker-container", default=DEFAULT_DOCKER_CONTAINER)
    p.add_argument("--dog-ros-setup", default=DEFAULT_ROS_SETUP)
    p.add_argument("--strict-stop-move", action="store_true", help="Abort if StopMove(1003) is unconfirmed (default warns and proceeds to StandUp)")
    p.add_argument("--preview-port", type=int, default=DEFAULT_PREVIEW_PORT, help="HTTP MJPEG live preview port (default 8090)")
    p.add_argument("--no-preview", action="store_true", help="Disable HTTP MJPEG live camera preview forwarding")
    p.add_argument("--no-record", action="store_true", help="Disable automatic async camera/OCR frame recording")
    p.add_argument("--record-dir", type=Path, default=None, help="Override base directory for floor recognition recordings")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    with StdoutJsonChannel() as out:
        try:
            args = parse_args(argv)
            code, payload = run_press_floor(
                floor=args.floor,
                execute=args.execute,
                dry_run=args.dry_run,
                simulate=args.simulate,
                press_stage=args.press_stage,
                timeout_s=args.timeout,
                view_deg=parse_view_deg(args.view_deg),
                config_path=args.config,
                workflow_path=args.workflow_config,
                journey_path=args.journey_config,
                socket_path=args.vision_socket,
                use_daemon=not args.no_daemon,
                preload_yolo=args.preload_yolo,
                ocr_device=args.ocr_device,
                ocr_engine=args.ocr_engine,
                idle_timeout_s=args.idle_timeout,
                disable_on_exit=args.disable_on_exit,
                dog_lock=not args.no_dog_lock,
                dog_lock_settle_s=args.dog_lock_settle,
                dog_backend=args.dog_backend,
                dog_docker_container=args.dog_docker_container,
                dog_ros_setup=args.dog_ros_setup,
                strict_stop_move=args.strict_stop_move,
                enable_preview=not args.no_preview,
                preview_port=args.preview_port,
                record_frames=not args.no_record,
                record_dir=args.record_dir,
            )
            out.emit(payload)
            return code
        except SystemExit as exc:
            if not out._emitted and exc.code not in (0, None):
                out.emit({"status": "ERROR", "message": f"invalid CLI arguments (exit={exc.code})"})
            return int(exc.code) if isinstance(exc.code, int) else 1
        except Exception as exc:
            out.emit({"status": "ERROR", "message": f"{type(exc).__name__}: {exc}"})
            return 1


if __name__ == "__main__":
    raise SystemExit(main())
