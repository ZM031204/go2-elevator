"""Offline regression tests for standalone elevator skills & vision prewarm daemon.

Covers:
- VisionDaemonServer <-> VisionDaemonClient over real Unix domain socket (serialize,
  reset_panel, process_panel, idle auto-shutdown).
- arm_press_elevator_call: 2nd head-up pose [0,-40,-75,-10,0,0], call-only Y offset,
  background daemon prewarm, lock-at-home exit (finish_task(home=True)), timeout & error safety.
- arm_press_elevator_floor: 1st head-up pose [0,-25,-50,-10,0,0], floor offset,
  hot daemon reuse after CALL, standalone execution when CALL is skipped (parallel warmup),
  seamless local fallback when daemon is unavailable, B1 -> -1 normalization, lock-at-home exit.
- Real bash wrapper (.sh) + install.sh + strict single-line stdout JSON purity.
"""
from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from elevator import app, perception
from elevator.call_panel_261112 import CallPanelResult
from go2_arm.go2.stance_lock import (
    Go2StanceLocker,
    SPORT_API_BALANCE_STAND,
    SPORT_API_STAND_UP,
    SPORT_API_STOP_MOVE,
    StanceCommandResult,
    _ROS2_DOCKER_HELPER_CODE,
)
from go2_arm.skills.elevator_runner import (
    StdoutJsonChannel,
    default_call_view_deg,
    default_floor_view_deg,
    normalize_direction,
    normalize_floor_arg,
    run_press_call,
    run_press_floor,
)
from go2_arm.skills.preview_stream import (
    PreviewHTTPServer,
    render_call_preview,
    render_floor_preview,
)
from go2_arm.skills.vision_daemon import (
    VisionDaemonClient,
    VisionDaemonServer,
    deserialize_frame_result,
    serialize_frame_result,
)


def _fake_camera():
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    depth = np.full((480, 640), 400, dtype=np.uint16)  # 0.40 m valid depth everywhere
    K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    D = np.zeros((1, 5), dtype=float)
    cam = Mock()
    cam.K = K
    cam.D = D
    cam.get_frame.side_effect = lambda: (color.copy(), depth.copy())
    return cam


def _fake_robot(events: list[str] | None = None):
    robot = Mock()
    robot.started = False

    def _start(**_kw):
        robot.started = True
        if events is not None:
            events.append("robot_start")

    def _head_up(*_a, **_kw):
        if events is not None:
            events.append("robot_head_up")

    def _finish(**_kw):
        robot.started = False
        if events is not None:
            events.append("robot_finish_task")

    def _close(**_kw):
        robot.started = False
        if events is not None:
            events.append("robot_close")

    robot.start.side_effect = _start
    robot.head_up.side_effect = _head_up
    robot.finish_task.side_effect = _finish
    robot.close.side_effect = _close
    T = np.eye(4, dtype=float)
    T[:3, 3] = [0.25, 0.0, 0.30]
    robot.pose.return_value = T
    return robot


def _fake_dog_locker(events: list[str] | None = None, *, fail_lock: bool = False, fail_unlock: bool = False):
    locker = Mock()

    def _lock():
        if events is not None:
            events.append("dog_lock")
        if fail_lock:
            raise RuntimeError("Go2 StandUp(1004) rejected")
        return {"backend": "fake", "stand_up": {"ok": True, "api_id": SPORT_API_STAND_UP, "code": 0}}

    def _unlock():
        if events is not None:
            events.append("dog_unlock")
        if fail_unlock:
            raise RuntimeError("Go2 BalanceStand(1002) timeout")
        return {"backend": "fake", "balance_stand": {"ok": True, "api_id": SPORT_API_BALANCE_STAND, "code": 0}}

    def _close():
        if events is not None:
            events.append("dog_close")

    locker.lock_stand.side_effect = _lock
    locker.unlock_balance.side_effect = _unlock
    locker.close.side_effect = _close
    return locker


class _FakePanelDetector:
    def __init__(self, floor_text: str = "3"):
        self.floor_text = floor_text
        self.reset_calls = 0
        self.process_calls = 0
        self.backend_info = {"backend": "fake_ocr", "actual_device": "cpu"}

    def request_refresh(self):
        self.reset_calls += 1

    def process(self, image: np.ndarray, captured_at: float | None = None, focus_px=None):
        self.process_calls += 1
        at = float(time.perf_counter() if captured_at is None else captured_at)
        layout = [
            (260.0, 180.0, self.floor_text),
            (360.0, 180.0, "4"),
            (260.0, 280.0, "1"),
            (360.0, 280.0, "2"),
        ]
        buttons = []
        for cx, cy, label in layout:
            ring = perception.Ring(cx, cy, 22.0, 0.95)
            buttons.append(
                perception.ButtonObservation(
                    ring=ring,
                    text=label,
                    confidence=0.96,
                    text_bbox=(int(cx - 10), int(cy - 10), int(cx + 10), int(cy + 10)),
                    variants=[(label, 0.96)],
                    status="STABLE",
                    observations=3,
                )
            )
        return perception.FrameResult(
            captured_at=at,
            image_shape=(int(image.shape[0]), int(image.shape[1])),
            panel_bbox=(210, 130, 410, 330),
            panel_source="GEOMETRY_PROPOSAL",
            buttons=buttons,
            timings_ms={"total": 8.5, "ocr": 4.2},
            tracking={"geometry_mode": "CURRENT_HOUGH", "np_val": np.float64(1.25)},
            ocr_backend=dict(self.backend_info),
        )


class VisionDaemonTests(unittest.TestCase):
    def test_frame_result_json_roundtrip(self):
        det = _FakePanelDetector("3")
        raw = det.process(np.zeros((480, 640, 3), dtype=np.uint8), captured_at=123.45)
        blob = serialize_frame_result(raw)
        restored = deserialize_frame_result(blob)
        self.assertEqual(restored.captured_at, 123.45)
        self.assertEqual(restored.panel_bbox, (210, 130, 410, 330))
        self.assertEqual(len(restored.buttons), 4)
        self.assertEqual(restored.buttons[0].text, "3")
        self.assertAlmostEqual(restored.buttons[0].ring.x, 260.0)
        self.assertEqual(restored.buttons[0].text_bbox, (250, 170, 270, 190))
        self.assertEqual(restored.ocr_backend["backend"], "fake_ocr")

    def test_unix_socket_daemon_ping_reset_process_and_shutdown(self):
        fake_det = _FakePanelDetector("5")
        with tempfile.TemporaryDirectory() as tmp:
            sock = str(Path(tmp) / "vision.sock")
            server = VisionDaemonServer(
                sock,
                config_path=PROJECT_ROOT / "config/default.yaml",
                workflow_path=PROJECT_ROOT / "config/261105_my_elevator.yaml",
                idle_timeout_s=30.0,
                detector_factory=lambda: fake_det,
                preview_port=0,
            )
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                client = VisionDaemonClient(sock, timeout_s=5.0)
                st = client.wait_ocr_ready(timeout_s=5.0)
                self.assertTrue(st["ocr_ready"])
                self.assertEqual(st["backend"]["backend"], "fake_ocr")

                client.reset_panel()
                self.assertEqual(fake_det.reset_calls, 1)

                res = client.process_panel(np.zeros((480, 640, 3), dtype=np.uint8), captured_at=55.0)
                self.assertEqual(res.buttons[0].text, "5")
                self.assertEqual(fake_det.process_calls, 1)

                self.assertTrue(client.shutdown())
            finally:
                t.join(timeout=3.0)
            self.assertFalse(Path(sock).exists())

    def test_unix_socket_daemon_idle_auto_exit(self):
        with tempfile.TemporaryDirectory() as tmp:
            sock = str(Path(tmp) / "idle.sock")
            server = VisionDaemonServer(
                sock,
                config_path=PROJECT_ROOT / "config/default.yaml",
                workflow_path=PROJECT_ROOT / "config/261105_my_elevator.yaml",
                idle_timeout_s=1.0,
                detector_factory=lambda: _FakePanelDetector("2"),
                enable_preview=False,
            )
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            t.join(timeout=4.0)
            self.assertFalse(t.is_alive())
            self.assertFalse(Path(sock).exists())


class ElevatorCallSkillTests(unittest.TestCase):
    def test_simulate_uses_second_head_up_and_call_offset(self):
        code, payload = run_press_call(direction="up", simulate=True)
        self.assertEqual(code, 0)
        self.assertEqual(payload["status"], "SUCCESS")
        self.assertEqual(payload["mode"], "ELEVATOR_CALL_SIMULATE")
        self.assertEqual(payload["direction"], "UP")
        # 2nd head-up: [-25, -50] + [-15, -25] = [-40, -75]
        self.assertEqual(payload["view_joints_deg"], [0.0, -40.0, -75.0, -10.0, 0.0, 0.0])
        self.assertEqual(payload["call_target_offset_base_m"], [0.043, 0.040, 0.023])
        self.assertTrue(payload["keep_locked_at_home"])
        self.assertTrue(payload["dog_stance_lock"]["enabled"])
        self.assertEqual(payload["dog_stance_lock"]["lock_api_id"], SPORT_API_STAND_UP)
        self.assertEqual(payload["dog_stance_lock"]["unlock_api_id"], SPORT_API_BALANCE_STAND)

    def test_execute_prewarms_daemon_presses_selected_direction_and_locks_at_home(self):
        for direction, expected_y_px in (("UP", 200), ("DOWN", 280)):
            with self.subTest(direction=direction):
                events: list[str] = []
                cam = _fake_camera()
                robot = _fake_robot(events)
                dog = _fake_dog_locker(events)
                up_ring = perception.Ring(320.0, 200.0, 22.0, 0.96)
                down_ring = perception.Ring(320.0, 280.0, 22.0, 0.95)
                det = Mock()
                det.process.return_value = CallPanelResult(
                    captured_at=1.0,
                    image_shape=(480, 640),
                    state="STABLE",
                    reason="OK",
                    pair=(up_ring, down_ring),
                )
                daemon_client = Mock()
                daemon_client.ensure_started_async.return_value = {
                    "started_new": True,
                    "already_running": False,
                    "ocr_ready": False,
                    "pid": 4321,
                }

                with patch.object(app, "execute_button", side_effect=lambda *a, **kw: events.append("execute_button")) as exec_btn, \
                     patch("go2_arm.skills.elevator_runner.time.sleep"):
                    code, payload = run_press_call(
                        direction=direction,
                        execute=True,
                        press_stage="contact",
                        camera_factory=lambda _cfg: cam,
                        robot_factory=lambda _cfg: robot,
                        detector_factory=lambda: det,
                        daemon_client_factory=lambda _sock: daemon_client,
                        dog_locker_factory=lambda: dog,
                    )

                self.assertEqual(code, 0)
                self.assertEqual(payload["status"], "SUCCESS")
                self.assertEqual(payload["mode"], "ELEVATOR_CALL_EXECUTE")
                self.assertEqual(payload["pixel_center"], [320, expected_y_px])
                self.assertTrue(payload["homed"])
                self.assertTrue(payload["motors_locked"])
                self.assertTrue(payload["dog_stance"]["locked"])
                self.assertTrue(payload["dog_stance"]["unlocked"])
                # Strict sequence: Go2 StandUp BEFORE arm, arm home+lock BEFORE Go2 BalanceStand
                self.assertEqual(
                    events,
                    ["dog_lock", "robot_start", "robot_head_up", "execute_button", "robot_finish_task", "dog_unlock", "dog_close"],
                )
                # Direct 2nd head-up angle + closed gripper
                robot.head_up.assert_called_once()
                self.assertEqual(robot.head_up.call_args.args[0], [0.0, -40.0, -75.0, -10.0, 0.0, 0.0, 0.0])
                # Background prewarm triggered once
                daemon_client.ensure_started_async.assert_called_once()
                # Kept motors powered ON and locked at home via finish_task(home=True), NOT close()
                robot.finish_task.assert_called_once_with(home=True)
                robot.close.assert_not_called()
                exec_btn.assert_called_once()
                cam.close.assert_called_once()

    def test_timeout_not_found_still_homes_and_locks_motors(self):
        events: list[str] = []
        cam = _fake_camera()
        robot = _fake_robot(events)
        dog = _fake_dog_locker(events)
        det = Mock()
        det.process.return_value = CallPanelResult(
            captured_at=1.0, image_shape=(480, 640), state="NO_PAIR", reason="NO_PAIR", pair=()
        )
        with patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_call(
                direction="DOWN",
                execute=True,
                timeout_s=0.05,
                use_daemon=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                detector_factory=lambda: det,
                dog_locker_factory=lambda: dog,
            )
        self.assertEqual(code, 1)
        self.assertEqual(payload["status"], "NOT_FOUND")
        self.assertTrue(payload["homed"])
        self.assertTrue(payload["motors_locked"])
        self.assertTrue(payload["dog_stance"]["locked"])
        self.assertTrue(payload["dog_stance"]["unlocked"])
        self.assertEqual(events, ["dog_lock", "robot_start", "robot_head_up", "robot_finish_task", "dog_unlock", "dog_close"])
        robot.finish_task.assert_called_once_with(home=True)

    def test_dog_lock_failure_aborts_before_starting_arm(self):
        events: list[str] = []
        cam = _fake_camera()
        robot = _fake_robot(events)
        dog = _fake_dog_locker(events, fail_lock=True)
        with patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_call(
                direction="UP",
                execute=True,
                use_daemon=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                dog_locker_factory=lambda: dog,
            )
        self.assertEqual(code, 1)
        self.assertEqual(payload["status"], "ERROR")
        self.assertIn("StandUp", payload["message"])
        self.assertFalse(payload["dog_stance"]["locked"])
        robot.start.assert_not_called()
        self.assertEqual(events, ["dog_lock", "dog_close"])

    def test_press_exception_still_homes_arm_before_unlocking_dog(self):
        events: list[str] = []
        cam = _fake_camera()
        robot = _fake_robot(events)
        dog = _fake_dog_locker(events)
        up_ring = perception.Ring(320.0, 200.0, 22.0, 0.96)
        down_ring = perception.Ring(320.0, 280.0, 22.0, 0.95)
        det = Mock()
        det.process.return_value = CallPanelResult(
            captured_at=1.0, image_shape=(480, 640), state="STABLE", reason="OK", pair=(up_ring, down_ring)
        )

        def _boom(*_a, **_kw):
            events.append("execute_button_fail")
            raise RuntimeError("IK planning failed")

        with patch.object(app, "execute_button", side_effect=_boom), \
             patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_call(
                direction="UP",
                execute=True,
                use_daemon=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                detector_factory=lambda: det,
                dog_locker_factory=lambda: dog,
            )
        self.assertEqual(code, 1)
        self.assertEqual(payload["status"], "ERROR")
        self.assertTrue(payload["homed"])
        self.assertTrue(payload["dog_stance"]["unlocked"])
        self.assertEqual(
            events,
            ["dog_lock", "robot_start", "robot_head_up", "execute_button_fail", "robot_finish_task", "dog_unlock", "dog_close"],
        )


class ElevatorFloorSkillTests(unittest.TestCase):
    def test_simulate_uses_first_head_up_geometry_only_and_normalizes_b1(self):
        code, payload = run_press_floor(floor="B1", simulate=True)
        self.assertEqual(code, 0)
        self.assertEqual(payload["status"], "SUCCESS")
        self.assertEqual(payload["mode"], "ELEVATOR_FLOOR_SIMULATE")
        self.assertEqual(payload["floor"], "-1")
        self.assertEqual(payload["view_joints_deg"], [0.0, -25.0, -50.0, -10.0, 0.0, 0.0])
        self.assertEqual(payload["floor_target_offset_base_m"], [0.043, 0.045, 0.023])
        self.assertTrue(payload["geometry_only"])
        self.assertTrue(payload["keep_locked_at_home"])
        self.assertTrue(payload["dog_stance_lock"]["enabled"])

    def test_execute_reuses_hot_daemon_after_call_and_standalone_parallel_start(self):
        for already_running, expected_backend in ((True, "daemon_hot"), (False, "daemon_parallel")):
            with self.subTest(already_running=already_running):
                fake_det = _FakePanelDetector("3")
                with tempfile.TemporaryDirectory() as tmp:
                    sock = str(Path(tmp) / "floor.sock")
                    server = VisionDaemonServer(
                        sock,
                        config_path=PROJECT_ROOT / "config/default.yaml",
                        workflow_path=PROJECT_ROOT / "config/261105_my_elevator.yaml",
                        idle_timeout_s=30.0,
                        detector_factory=lambda: fake_det,
                        preview_port=0,
                    )
                    t = threading.Thread(target=server.serve_forever, daemon=True)
                    t.start()
                    try:
                        real_client = VisionDaemonClient(sock, timeout_s=5.0)
                        real_client.wait_ocr_ready(timeout_s=5.0)
                        wrapped = Mock(wraps=real_client)
                        wrapped.ensure_started_async.return_value = {
                            "started_new": not already_running,
                            "already_running": already_running,
                            "ocr_ready": already_running,
                            "pid": 1234,
                        }
                        events: list[str] = []
                        cam = _fake_camera()
                        robot = _fake_robot(events)
                        dog = _fake_dog_locker(events)

                        with patch.object(app, "execute_button", side_effect=lambda *a, **kw: events.append("execute_button")) as exec_btn, \
                             patch("go2_arm.skills.elevator_runner.time.sleep"):
                            code, payload = run_press_floor(
                                floor="3",
                                execute=True,
                                socket_path=sock,
                                record_frames=False,
                                camera_factory=lambda _cfg: cam,
                                robot_factory=lambda _cfg: robot,
                                daemon_client_factory=lambda _s: wrapped,
                                dog_locker_factory=lambda: dog,
                            )

                        self.assertEqual(code, 0)
                        self.assertEqual(payload["status"], "SUCCESS")
                        self.assertEqual(payload["vision_backend"], expected_backend)
                        self.assertIn("3", payload["detected_floors"])
                        self.assertTrue(payload["homed"])
                        self.assertTrue(payload["motors_locked"])
                        self.assertTrue(payload["dog_stance"]["locked"])
                        self.assertTrue(payload["dog_stance"]["unlocked"])
                        self.assertEqual(
                            events,
                            ["dog_lock", "robot_start", "robot_head_up", "execute_button", "robot_finish_task", "dog_unlock", "dog_close"],
                        )
                        self.assertEqual(robot.head_up.call_args.args[0], [0.0, -25.0, -50.0, -10.0, 0.0, 0.0, 0.0])
                        self.assertGreaterEqual(fake_det.reset_calls, 1)
                        robot.finish_task.assert_called_once_with(home=True)
                        exec_btn.assert_called_once()
                    finally:
                        VisionDaemonClient(sock).shutdown()
                        t.join(timeout=3.0)

    def test_execute_falls_back_locally_when_daemon_unavailable(self):
        cam = _fake_camera()
        robot = _fake_robot()
        dog = _fake_dog_locker()
        broken_client = Mock()
        broken_client.ensure_started_async.return_value = {"started_new": True, "already_running": False}
        broken_client.wait_ocr_ready.side_effect = TimeoutError("daemon crashed")

        with patch.object(app, "execute_button") as exec_btn, \
             patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_floor(
                floor="3",
                execute=True,
                record_frames=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                daemon_client_factory=lambda _s: broken_client,
                local_detector_factory=lambda _cfg, _opt: _FakePanelDetector("3"),
                dog_locker_factory=lambda: dog,
            )

        self.assertEqual(code, 0)
        self.assertEqual(payload["status"], "SUCCESS")
        self.assertEqual(payload["vision_backend"], "local_fallback")
        self.assertTrue(payload["homed"])
        self.assertTrue(payload["motors_locked"])
        self.assertTrue(payload["dog_stance"]["unlocked"])
        exec_btn.assert_called_once()
        robot.finish_task.assert_called_once_with(home=True)

    def test_missing_floor_returns_not_found_with_detected_floors_and_locks_at_home(self):
        events: list[str] = []
        cam = _fake_camera()
        robot = _fake_robot(events)
        dog = _fake_dog_locker(events)
        with patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_floor(
                floor="9",
                execute=True,
                timeout_s=0.05,
                use_daemon=False,
                record_frames=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                local_detector_factory=lambda _cfg, _opt: _FakePanelDetector("3"),
                dog_locker_factory=lambda: dog,
            )
        self.assertEqual(code, 1)
        self.assertEqual(payload["status"], "NOT_FOUND")
        self.assertIn("3", payload["detected_floors"])
        self.assertTrue(payload["homed"])
        self.assertTrue(payload["motors_locked"])
        self.assertTrue(payload["dog_stance"]["unlocked"])
        self.assertEqual(events, ["dog_lock", "robot_start", "robot_head_up", "robot_finish_task", "dog_unlock", "dog_close"])
        robot.finish_task.assert_called_once_with(home=True)

    def test_no_dog_lock_flag_skips_dog_locker_completely(self):
        cam = _fake_camera()
        robot = _fake_robot()
        factory = Mock()
        with patch.object(app, "execute_button"), \
             patch("go2_arm.skills.elevator_runner.time.sleep"):
            code, payload = run_press_floor(
                floor="3",
                execute=True,
                use_daemon=False,
                dog_lock=False,
                record_frames=False,
                camera_factory=lambda _cfg: cam,
                robot_factory=lambda _cfg: robot,
                local_detector_factory=lambda _cfg, _opt: _FakePanelDetector("3"),
                dog_locker_factory=factory,
            )
        self.assertEqual(code, 0)
        self.assertFalse(payload["dog_stance"]["enabled"])
        self.assertEqual(payload["dog_stance"]["reason"], "disabled_by_flag")
        factory.assert_not_called()


class Go2StanceLockerTests(unittest.TestCase):
    def test_lock_and_unlock_sequence_and_retry(self):
        calls: list[tuple[int, str]] = []
        unlock_attempts = {"n": 0}

        class _FakeTransport:
            name = "fake_ros2_docker"

            def call_api(self, api_id: int, action: str, *, parameter=None, timeout_s: float = 3.0):
                calls.append((api_id, action))
                if api_id == SPORT_API_BALANCE_STAND:
                    unlock_attempts["n"] += 1
                    if unlock_attempts["n"] == 1:
                        return StanceCommandResult(ok=False, api_id=api_id, action=action, error="transient timeout", backend=self.name)
                return StanceCommandResult(ok=True, api_id=api_id, action=action, code=0, backend=self.name)

            def close(self):
                pass

        locker = Go2StanceLocker(transport=_FakeTransport(), settle_s=0.0, stop_pause_s=0.0)
        with patch("go2_arm.go2.stance_lock.time.sleep"):
            lock_info = locker.lock_stand()
            self.assertTrue(locker.locked)
            self.assertEqual(lock_info["stand_up"]["api_id"], SPORT_API_STAND_UP)

            unlock_info = locker.unlock_balance(retries=2)
            self.assertFalse(locker.locked)
            self.assertEqual(unlock_info["attempts"], 2)
            self.assertEqual(unlock_info["balance_stand"]["api_id"], SPORT_API_BALANCE_STAND)

        self.assertEqual(
            calls,
            [
                (SPORT_API_STOP_MOVE, "StopMove"),
                (SPORT_API_STAND_UP, "StandUp"),
                (SPORT_API_BALANCE_STAND, "BalanceStand"),
                (SPORT_API_BALANCE_STAND, "BalanceStand"),
            ],
        )

    def test_v54_stop_move_best_effort_fallback_and_strict_mode(self):
        """V5.4: StopMove failure warns & continues to StandUp by default; strict mode aborts."""
        class _StopMoveRejectedTransport:
            name = "fake_ros2_docker"

            def __init__(self, *, fail_stand_up: bool = False):
                self.calls: list[int] = []
                self.fail_stand_up = fail_stand_up

            def call_api(self, api_id: int, action: str, *, parameter=None, timeout_s: float = 3.0):
                self.calls.append(api_id)
                if api_id == SPORT_API_STOP_MOVE:
                    return StanceCommandResult(ok=False, api_id=api_id, action=action, code=-1, error="code=-1", backend=self.name)
                if api_id == SPORT_API_STAND_UP and self.fail_stand_up:
                    return StanceCommandResult(ok=False, api_id=api_id, action=action, code=-1, error="standup rejected", backend=self.name)
                return StanceCommandResult(ok=True, api_id=api_id, action=action, code=0, backend=self.name)

            def close(self):
                pass

        # 1. Default V5.4 mode: StopMove rejected -> warns -> StandUp succeeds.
        t1 = _StopMoveRejectedTransport()
        locker1 = Go2StanceLocker(transport=t1, settle_s=0.0, stop_pause_s=0.0)
        info = locker1.lock_stand()
        self.assertTrue(locker1.locked)
        self.assertIn("stop_move_warning", info)
        self.assertEqual(t1.calls, [SPORT_API_STOP_MOVE, SPORT_API_STAND_UP])

        # 2. Strict mode: StopMove rejected -> aborts BEFORE StandUp.
        t2 = _StopMoveRejectedTransport()
        locker2 = Go2StanceLocker(transport=t2, settle_s=0.0, stop_pause_s=0.0, require_stop_move_ack=True)
        with self.assertRaises(RuntimeError):
            locker2.lock_stand()
        self.assertFalse(locker2.locked)
        self.assertEqual(t2.calls, [SPORT_API_STOP_MOVE])

        # 3. Default mode STILL aborts strictly if StandUp itself fails!
        t3 = _StopMoveRejectedTransport(fail_stand_up=True)
        locker3 = Go2StanceLocker(transport=t3, settle_s=0.0, stop_pause_s=0.0)
        with self.assertRaises(RuntimeError):
            locker3.lock_stand()
        self.assertFalse(locker3.locked)
        self.assertEqual(t3.calls, [SPORT_API_STOP_MOVE, SPORT_API_STAND_UP])

    def test_v54_helper_allocates_fresh_req_id_per_resend(self):
        self.assertIn("alloc_req_id", _ROS2_DOCKER_HELPER_CODE)
        self.assertIn("sent_ids.append(req_id)", _ROS2_DOCKER_HELPER_CODE)
        self.assertIn("for rid in sent_ids:", _ROS2_DOCKER_HELPER_CODE)


class PreviewStreamTests(unittest.TestCase):
    def test_http_preview_server_and_daemon_publish_endpoints(self):
        import urllib.request

        fake_det = _FakePanelDetector("3")
        with tempfile.TemporaryDirectory() as tmp:
            sock = str(Path(tmp) / "preview.sock")
            server = VisionDaemonServer(
                sock,
                config_path=PROJECT_ROOT / "config/default.yaml",
                workflow_path=PROJECT_ROOT / "config/261105_my_elevator.yaml",
                idle_timeout_s=30.0,
                detector_factory=lambda: fake_det,
                enable_preview=True,
                preview_port=0,
            )
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                client = VisionDaemonClient(sock, timeout_s=5.0)
                st = client.wait_ocr_ready(timeout_s=5.0)
                self.assertTrue(st["preview_running"])
                port = int(st["preview_port"])
                self.assertGreater(port, 0)

                # Push annotated call and floor frames through Unix socket
                img = np.full((480, 640, 3), 40, dtype=np.uint8)
                up_ring = perception.Ring(320.0, 200.0, 22.0, 0.96)
                down_ring = perception.Ring(320.0, 280.0, 22.0, 0.95)
                call_res = CallPanelResult(
                    captured_at=1.0, image_shape=(480, 640), state="STABLE", reason="OK", pair=(up_ring, down_ring)
                )
                jpg_call = render_call_preview(
                    img, call_res, direction="DOWN", state_banner="TARGET LOCKED -> PRESSING", target_ring=down_ring, frame_id=3
                )
                self.assertTrue(jpg_call.startswith(b"\xff\xd8"))
                pub_resp = client.publish_preview(jpg_call, {"stage": "CALL", "target": "DOWN", "state": "PRESSING"})
                self.assertIsNotNone(pub_resp)
                self.assertTrue(pub_resp["ok"])

                # Verify HTML, /status, /snapshot.jpg, and /stream
                base = f"http://127.0.0.1:{port}"
                with urllib.request.urlopen(base + "/", timeout=3.0) as r:
                    html = r.read().decode("utf-8")
                    self.assertIn("/stream", html)
                with urllib.request.urlopen(base + "/status", timeout=3.0) as r:
                    status_json = json.loads(r.read().decode("utf-8"))
                    self.assertEqual(status_json["meta"]["stage"], "CALL")
                    self.assertEqual(status_json["meta"]["target"], "DOWN")
                with urllib.request.urlopen(base + "/snapshot.jpg", timeout=3.0) as r:
                    snap_bytes = r.read()
                    self.assertEqual(snap_bytes, jpg_call)
                with urllib.request.urlopen(base + "/stream", timeout=3.0) as r:
                    chunk = r.read(1024)
                    self.assertIn(b"--rebotframe", chunk)
                    self.assertIn(b"image/jpeg", chunk)

                # Also verify floor preview renderer produces valid JPEG
                floor_res = fake_det.process(img, captured_at=2.0)
                jpg_floor = render_floor_preview(
                    img,
                    floor_res,
                    floor="3",
                    state_banner="SUCCESS (HOMED & LOCKED)",
                    target_button=floor_res.buttons[0],
                    detected_floors=["1", "2", "3", "4"],
                    backend="daemon_hot",
                    frame_id=5,
                )
                self.assertTrue(jpg_floor.startswith(b"\xff\xd8"))

                self.assertTrue(client.shutdown())
            finally:
                t.join(timeout=3.0)


class AntiGlareOcrRetryTests(unittest.TestCase):
    def test_antiglare_clahe_retry_recovers_unread_floor_3_in_numeric_column(self):
        import cv2
        from elevator import panel_261112 as panel_mod

        img = np.full((500, 500, 3), 185, dtype=np.uint8)
        ring3 = perception.Ring(120.0, 120.0, 32.0, 0.95)
        cv2.putText(img, "3", (106, 130), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (240, 240, 240), 2, cv2.LINE_AA)
        views, box = panel_mod.antiglare_glyph_views(img, ring3)
        self.assertEqual(len(views), 3)
        self.assertIsNotNone(box)
        # Flat image must return empty without hallucinating views.
        self.assertEqual(panel_mod.antiglare_glyph_views(np.full_like(img, 100), ring3), ([], None))

        backend = perception._OCRBatch()
        backend.min_score = 0.70
        backend.engine = NS()
        backend.input_type = NS
        backend.backend_info = {}
        ocr = panel_mod.RegionOCR(backend)

        rings = [ring3] + [perception.Ring(120.0, 200.0 + 70.0 * i, 32.0, 0.95) for i in range(3)]
        entries = [dict(glyph={"shape_candidates": []}, best=None, ring=r) for r in rings]
        original = [perception.ButtonObservation(ring3, variants=[("", 0.0), ("3", 0.55)])] + [
            perception.ButtonObservation(r, str(i + 4), 0.96) for i, r in enumerate(rings[1:])
        ]

        frame = Mock(stats={"inferred_patches": 3, "batches": 1})
        frame.recognize.return_value = [("3", 0.92), ("3", 0.95), ("", 0.10)]
        with patch.object(perception, "_FrameRecognition", return_value=frame):
            recovered = ocr.retry_unread(img, rings, list(original), entries, list(range(4)))
        self.assertEqual(recovered[0].text, "3")
        self.assertEqual(recovered[0].text_region_source, "antiglare_clahe_retry")

        # Conflicting numeric reads must still be rejected.
        conflict = list(original)
        conflict[0] = perception.ButtonObservation(ring3, variants=[("3", 0.85), ("8", 0.82)])
        with patch.object(perception, "_FrameRecognition", return_value=frame):
            rejected = ocr.retry_unread(img, rings, conflict, entries, list(range(4)))
        self.assertIsNone(rejected[0].text)

    def test_horizontal_panel_chained_rim_recovery_recovers_1_minus1_and_8(self):
        import cv2
        from elevator import panel_261112 as panel_mod

        img = np.full((600, 1100, 3), 65, dtype=np.uint8)
        # Synthetic horizontal accessibility panel: row y=360 has [-1, 1, 2..7], top-left has [8] above -1.
        xs = [160, 240, 320, 400, 480, 560, 640, 720]
        all_rings = [perception.Ring(float(x), 360.0, 22.0 if x <= 240 else 25.0, 1.0) for x in xs]
        all_rings.append(perception.Ring(160.0, 280.0, 22.0, 1.0))  # floor 8 above -1
        for r in all_rings:
            cv2.circle(img, (int(r.x), int(r.y)), int(r.radius), (235, 235, 235), 2)
        # Seed only buttons 2..7 (simulating missed green-bezel 1 isolating -1 and 8).
        seeds = all_rings[2:8]
        added, info = panel_mod.recover_panel_rims(img, seeds)
        self.assertLessEqual(info["guided_probes"], 12)
        self.assertEqual(len(added), 3)
        for target in (all_rings[1], all_rings[0], all_rings[-1]):  # 1, -1, 8
            self.assertTrue(
                any(np.hypot(r.x - target.x, r.y - target.y) < 8.0 for r in added),
                msg=f"Missing target {target} in recovered {added}",
            )


class FloorRecorderTests(unittest.TestCase):
    def test_floor_recorder_saves_raw_depth_annotated_and_ocr_variants_without_stdout_pollution(self):
        cam = _fake_camera()
        robot = _fake_robot()
        dog = _fake_dog_locker()
        with tempfile.TemporaryDirectory() as tmp:
            rec_base = Path(tmp) / "recordings"
            with patch.object(app, "execute_button"), \
                 patch("go2_arm.skills.elevator_runner.time.sleep"):
                code, payload = run_press_floor(
                    floor="3",
                    execute=True,
                    use_daemon=False,
                    enable_preview=False,
                    record_frames=True,
                    record_dir=rec_base,
                    record_interval_s=0.0,
                    record_keep_last=2,
                    camera_factory=lambda _cfg: cam,
                    robot_factory=lambda _cfg: robot,
                    local_detector_factory=lambda _cfg, _opt: _FakePanelDetector("3"),
                    dog_locker_factory=lambda: dog,
                )
            self.assertEqual(code, 0)
            self.assertEqual(payload["status"], "SUCCESS")
            rec_dir = Path(payload["recording_dir"])
            self.assertTrue(rec_dir.is_dir())
            self.assertEqual(rec_dir.parent, rec_base)
            self.assertGreaterEqual(payload["recording"]["frames_saved"], 1)

            raw_files = sorted(rec_dir.glob("raw_*.png"))
            depth_files = sorted(rec_dir.glob("depth_*.npy"))
            ann_files = sorted(rec_dir.glob("annotated_*.jpg"))
            self.assertGreaterEqual(len(raw_files), 1)
            self.assertEqual(len(raw_files), len(depth_files))
            self.assertEqual(len(raw_files), len(ann_files))
            depth_arr = np.load(depth_files[0])
            self.assertEqual(depth_arr.dtype, np.uint16)
            self.assertEqual(depth_arr.shape, (480, 640))

            jsonl_lines = [
                json.loads(line)
                for line in (rec_dir / "ocr_debug.jsonl").read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]
            self.assertGreaterEqual(len(jsonl_lines), 1)
            self.assertEqual(jsonl_lines[-1]["state"], "LOCKED")
            self.assertEqual(jsonl_lines[-1]["button_count"], 4)
            self.assertEqual(jsonl_lines[-1]["buttons"][0]["variants"], [["3", 0.96]])
            meta = json.loads((rec_dir / "session_meta.json").read_text(encoding="utf-8"))
            self.assertEqual(meta["final_status"], "SUCCESS")

            # Rolling retention keeps at most keep_last=2 sessions.
            for _ in range(3):
                with patch.object(app, "execute_button"), \
                     patch("go2_arm.skills.elevator_runner.time.sleep"):
                    run_press_floor(
                        floor="3",
                        execute=True,
                        use_daemon=False,
                        enable_preview=False,
                        record_frames=True,
                        record_dir=rec_base,
                        record_keep_last=2,
                        camera_factory=lambda _cfg: _fake_camera(),
                        robot_factory=lambda _cfg: _fake_robot(),
                        local_detector_factory=lambda _cfg, _opt: _FakePanelDetector("3"),
                        dog_locker_factory=lambda: _fake_dog_locker(),
                    )
            kept = [p for p in rec_base.iterdir() if p.is_dir() and p.name.startswith("floor_")]
            self.assertLessEqual(len(kept), 2)


class ShellEntrypointAndStdoutPurityTests(unittest.TestCase):
    def test_press_call_sh_simulate_emits_strict_single_line_json(self):
        script = PROJECT_ROOT / "skills/arm_press_elevator_call/scripts/press_call.sh"
        proc = subprocess.run(
            ["bash", str(script), "--direction", "UP", "--simulate"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
        self.assertEqual(len(lines), 1, msg=f"Expected single JSON line on stdout, got: {proc.stdout!r}")
        data = json.loads(lines[0])
        self.assertEqual(data["status"], "SUCCESS")
        self.assertEqual(data["mode"], "ELEVATOR_CALL_SIMULATE")
        self.assertEqual(data["view_joints_deg"], [0.0, -40.0, -75.0, -10.0, 0.0, 0.0])

    def test_press_floor_sh_simulate_emits_strict_single_line_json(self):
        script = PROJECT_ROOT / "skills/arm_press_elevator_floor/scripts/press_floor.sh"
        proc = subprocess.run(
            ["bash", str(script), "--floor", "B1", "--simulate"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
        self.assertEqual(len(lines), 1, msg=f"Expected single JSON line on stdout, got: {proc.stdout!r}")
        data = json.loads(lines[0])
        self.assertEqual(data["status"], "SUCCESS")
        self.assertEqual(data["mode"], "ELEVATOR_FLOOR_SIMULATE")
        self.assertEqual(data["floor"], "-1")
        self.assertEqual(data["view_joints_deg"], [0.0, -25.0, -50.0, -10.0, 0.0, 0.0])

    def test_install_scripts_succeed_for_both_skills(self):
        for rel in (
            "skills/arm_press_elevator_call/scripts/install.sh",
            "skills/arm_press_elevator_floor/scripts/install.sh",
        ):
            with self.subTest(script=rel):
                proc = subprocess.run(
                    ["bash", str(PROJECT_ROOT / rel)],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
                self.assertIn("dependencies are available", proc.stdout)


if __name__ == "__main__":
    unittest.main()
