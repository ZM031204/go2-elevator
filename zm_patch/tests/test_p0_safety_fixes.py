"""P0 underlying safety regression tests (P0-1, P0-2, P0-3, P0-5, P0-6, P0-7).

All tests run completely offline without touching /dev/ttyACM0 or real motors.
"""
from __future__ import annotations

import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from drivers.robot.grasp_driver import ensure_rebot_sdk_in_syspath

ensure_rebot_sdk_in_syspath()

from elevator import motion
from reBotArm_control_py.actuator import rebotarm as rebotarm_mod
from reBotArm_control_py.actuator.rebotarm import JointGroup, RebotArm
from reBotArm_control_py.controllers import GravityCompensation, RebotArmEndPose, TorqueLimitError
from reBotArm_control_py.kinematics import get_joint_limits, get_joint_names, load_robot_model, pad_q_for_model
from reBotArm_control_py.kinematics.inverse_kinematics import IKParams as SolveIKParams, solve_ik
from reBotArm_control_py.trajectory.clik_tracker import (
    JointTrajectoryPoint,
    _clamp_config,
    _joint_limit_grad,
)


def _fake_jcfg(name: str, mid: int = 1):
    return NS(
        name=name,
        vendor="damiao",
        motor_id=mid,
        feedback_id=mid + 16,
        model="4340",
        mode="pos_vel",
        kp=20.0,
        kd=1.0,
        vlim=3.0,
        vel_kp=0.01,
        vel_ki=0.004,
        pos_kp=100.0,
        pos_ki=0.5,
    )


def _make_stub_rebotarm(n_arm: int = 6, with_gripper: bool = True):
    """Create a RebotArm instance wired to in-memory fake bus & motors (no hardware)."""
    arm = object.__new__(RebotArm)
    arm._bus_lock = threading.RLock()
    arm._connected = True
    arm._running = False
    arm._ctrl_thread = None
    arm._ctrl_fn = None
    arm._loop_error = None
    arm._comm_error_count = 0
    arm._last_comm_error = None
    arm._state_timestamps = {}
    arm._rate = 500.0
    arm._ctrl_rate = 500.0
    arm._channel = "/dev/mock"
    arm._ctrl_mode = "posvel"
    arm._arm_control_mode = "posvel"

    bus = NS(
        poll_feedback_once=Mock(),
        enable_all=Mock(),
        disable_all=Mock(),
        shutdown=Mock(),
        close_bus=Mock(),
        close=Mock(),
    )
    arm._ctrl_map = {"damiao": bus}
    arm._motor_map = {}
    arm._all_joints = []

    arm_jcfgs = [_fake_jcfg(f"joint{i}", i) for i in range(1, n_arm + 1)]
    for i, jc in enumerate(arm_jcfgs):
        st = NS(pos=0.1 * (i + 1), vel=0.01 * i, torq=0.2 * i, status_code=1)
        m = Mock()
        m._state = st
        m.get_state = Mock(side_effect=lambda m=m: m._state)
        arm._motor_map[jc.name] = m
        arm._all_joints.append(jc)

    arm_names = [jc.name for jc in arm_jcfgs]
    groups_def = {"arm": {"joints": arm_names}}

    if with_gripper:
        g_jc = _fake_jcfg("gripper", n_arm + 1)
        g_st = NS(pos=-0.2, vel=0.0, torq=0.05, status_code=1)
        gm = Mock()
        gm._state = g_st
        gm.get_state = Mock(side_effect=lambda gm=gm: gm._state)
        arm._motor_map["gripper"] = gm
        arm._all_joints.append(g_jc)
        groups_def["gripper"] = {"joints": ["gripper"]}

    arm._groups_def = groups_def
    arm._groups = {}
    arm._build_groups()
    return arm, bus


class P0_1_NoSilentZeroFeedbackTests(unittest.TestCase):
    def test_rebotarm_get_state_raises_on_missing_feedback_instead_of_zero(self):
        arm, _ = _make_stub_rebotarm()
        arm._motor_map["joint3"]._state = None
        with self.assertRaisesRegex(RuntimeError, "joint3"):
            arm.get_state(request_feedback=False)
        # Explicit opt-in allow_missing=True preserves fallback when caller asks for it.
        pos, vel, torq = arm.get_state(request_feedback=False, allow_missing=True)
        self.assertEqual(pos[2], 0.0)
        self.assertAlmostEqual(pos[0], 0.1)

    def test_joint_group_positions_and_velocities_raise_on_none_or_nan(self):
        arm, _ = _make_stub_rebotarm()
        arm._motor_map["joint2"]._state = None
        with self.assertRaisesRegex(RuntimeError, "joint2"):
            arm.arm.get_positions(request_feedback=False)
        with self.assertRaisesRegex(RuntimeError, "joint2"):
            arm.arm.get_velocities(request_feedback=False)

        arm._motor_map["joint2"]._state = NS(pos=float("nan"), vel=0.0, torq=0.0, status_code=1)
        with self.assertRaisesRegex(RuntimeError, "joint2"):
            arm.arm.get_positions(request_feedback=False)

    def test_robot_stop_rejects_missing_feedback_and_never_slams_target_to_zero(self):
        arm, _ = _make_stub_rebotarm()
        arm.disconnect = Mock()
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True
        held = np.array([0.2, -0.4, -0.6, 0.1, 0.3, -0.2])
        ctrl._q_target[:] = held
        arm._motor_map["joint3"]._state = None

        robot = motion.Robot({})
        robot.arm = arm
        robot.controller = ctrl
        robot.driver = None
        robot.started = True

        with self.assertRaisesRegex(motion.ArmFeedbackError, "joint3"):
            robot.stop(disconnect_on_fault=False)
        np.testing.assert_allclose(ctrl._q_target, held)


class P0_2_ConcurrencyAndThreadSafetyTests(unittest.TestCase):
    def test_target_lock_prevents_torn_q_target_and_vlim_under_concurrent_updates(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True
        ctrl.set_torque_limits(None)

        observed = []

        def record_pos_vel(q_cmd, vlim=None):
            observed.append((np.array(q_cmd, copy=True), np.array(vlim, copy=True)))

        arm.arm.send_pos_vel = record_pos_vel
        stop = threading.Event()
        val_a = np.full(6, 0.15)
        val_b = np.full(6, -0.45)
        vlim_a = np.full(6, 0.25)
        vlim_b = np.full(6, 1.25)

        with ctrl._target_lock:
            ctrl._q_target[:] = val_a
            ctrl._vlim_override = vlim_a.copy()

        def writer():
            toggle = False
            while not stop.is_set():
                with ctrl._target_lock:
                    if toggle:
                        ctrl._q_target[:] = val_a
                        ctrl._vlim_override = vlim_a.copy()
                    else:
                        ctrl._q_target[:] = val_b
                        ctrl._vlim_override = vlim_b.copy()
                toggle = not toggle

        t = threading.Thread(target=writer, daemon=True)
        t.start()
        try:
            for _ in range(400):
                ctrl._loop_cb(arm, 0.002)
        finally:
            stop.set()
            t.join(timeout=1.0)

        self.assertEqual(len(observed), 400)
        for q_cmd, vlim in observed:
            if np.allclose(q_cmd, val_a):
                np.testing.assert_allclose(vlim, vlim_a)
            elif np.allclose(q_cmd, val_b):
                np.testing.assert_allclose(vlim, vlim_b)
            else:
                self.fail(f"Observed torn target vector: q={q_cmd}, vlim={vlim}")

    def test_endpose_separates_pinocchio_data_between_planning_and_ctrl_loop(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        ctrl = RebotArmEndPose(arm, arm_control_mode="mit")
        self.assertIsNot(ctrl._data, ctrl._ctrl_data)

    def test_bus_lock_serializes_concurrent_send_and_poll(self):
        arm, bus = _make_stub_rebotarm(with_gripper=False)
        self.assertIs(arm.arm._bus_lock, arm._bus_lock)

        active = 0
        overlap = False
        probe_lock = threading.Lock()

        def slow_bus_op(*_a, **_kw):
            nonlocal active, overlap
            with probe_lock:
                active += 1
                if active > 1:
                    overlap = True
            time.sleep(0.002)
            with probe_lock:
                active -= 1

        bus.poll_feedback_once.side_effect = slow_bus_op
        for m in arm._motor_map.values():
            m.send_pos_vel.side_effect = slow_bus_op

        errors = []

        def t_send():
            try:
                for _ in range(15):
                    arm.arm.send_pos_vel(np.zeros(6))
            except Exception as exc:
                errors.append(exc)

        def t_poll():
            try:
                for _ in range(15):
                    arm.arm.get_positions(request_feedback=False)
            except Exception as exc:
                errors.append(exc)

        t1 = threading.Thread(target=t_send)
        t2 = threading.Thread(target=t_poll)
        t1.start()
        t2.start()
        t1.join(timeout=5.0)
        t2.join(timeout=5.0)
        self.assertFalse(errors)
        self.assertFalse(overlap)

    def test_send_loop_clears_moving_on_early_stop_and_start_joint_sender_joins_prior(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._traj = [np.zeros(6) for _ in range(10)]
        ctrl._moving = True
        ctrl._stop_send.set()
        ctrl._send_loop(1.0)
        self.assertFalse(ctrl._moving)

        joined = []
        prior_done = threading.Event()

        def slow_prior():
            time.sleep(0.05)
            prior_done.set()
            joined.append("prior_done")

        prev = threading.Thread(target=slow_prior, daemon=True)
        prev.start()
        ctrl._send_thread = prev
        ctrl._send_loop = lambda dur: joined.append(f"new:{prior_done.is_set()}")

        robot = motion.Robot({})
        robot.controller = ctrl
        robot._start_joint_sender([np.zeros(6), np.ones(6)], 0.1)
        ctrl._send_thread.join(timeout=1.0)
        self.assertEqual(joined, ["prior_done", "new:True"])


class P0_3_MidAirDropAndExitSafetyTests(unittest.TestCase):
    def test_endpose_start_primes_q_target_from_live_feedback_before_enable(self):
        arm, _ = _make_stub_rebotarm()
        events = []
        live_q = np.array([0.1, -0.4, -0.6, 0.2, 0.3, -0.1, -0.2])
        arm.connect = Mock(side_effect=lambda: events.append("connect"))
        arm.get_state = Mock(return_value=(live_q.copy(), np.zeros(7), np.zeros(7)))
        arm.arm.mode_pos_vel = Mock(side_effect=lambda: events.append("mode_arm"))
        arm.gripper.mode_mit = Mock(side_effect=lambda: events.append("mode_gripper"))

        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")

        def on_enable_arm():
            np.testing.assert_allclose(ctrl._q_target, live_q[:6])
            events.append("enable_arm")

        arm.arm.enable = Mock(side_effect=on_enable_arm)
        arm.gripper.enable = Mock(side_effect=lambda: events.append("enable_gripper"))
        arm.start_control_loop = Mock(side_effect=lambda cb: events.append("start_loop"))

        ctrl.start()
        self.assertEqual(
            events,
            ["connect", "mode_arm", "mode_gripper", "enable_arm", "enable_gripper", "start_loop"],
        )
        np.testing.assert_allclose(ctrl._q_target, live_q[:6])

    def test_safe_home_restores_vlim_override_on_exception_and_returns_bool(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True

        # Already near home -> True
        arm.get_state = Mock(return_value=(np.zeros(6), np.zeros(6), np.zeros(6)))
        self.assertTrue(ctrl.safe_home())
        self.assertIsNone(ctrl._vlim_override)

        # Exception during settle -> _vlim_override still restored to None
        calls = [0]

        def flaky_state():
            calls[0] += 1
            if calls[0] == 1:
                return (np.full(6, 0.5), np.zeros(6), np.zeros(6))
            raise RuntimeError("bus lost")

        arm.get_state = Mock(side_effect=flaky_state)
        with patch("reBotArm_control_py.controllers.rebotarm_endpose_controller.time.sleep"):
            with self.assertRaisesRegex(RuntimeError, "bus lost"):
                ctrl.safe_home()
        self.assertIsNone(ctrl._vlim_override)

    def test_open_gripper_preserves_mit_gains(self):
        arm, _ = _make_stub_rebotarm(with_gripper=True)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        kp_before = arm.gripper._mit_kp.copy()
        kd_before = arm.gripper._mit_kd.copy()
        ctrl.open_gripper(pos=-1.5)
        self.assertEqual(ctrl._gripper_target, -1.5)
        np.testing.assert_array_equal(arm.gripper._mit_kp, kp_before)
        np.testing.assert_array_equal(arm.gripper._mit_kd, kd_before)

    def test_start_driver_refuses_blind_disable_on_elevated_enabled_arm_and_keeps_it_held(self):
        events = []

        class FakeManagedArm(motion.ArmLifecycle):
            control_loop_active = False

        arm = FakeManagedArm()
        arm._connected = False
        arm._application_controller = None
        arm._channel = "/dev/mock"
        arm.connect = Mock(side_effect=lambda: events.append("connect"))
        arm.stop_control_loop = Mock(side_effect=lambda: events.append("stop_loop"))
        bus = NS(
            poll_feedback_once=Mock(),
            shutdown=Mock(side_effect=lambda: events.append("shutdown")),
            close_bus=Mock(side_effect=lambda: events.append("close_bus")),
            close=Mock(side_effect=lambda: events.append("close")),
        )
        arm._ctrl_map = {"damiao": bus}
        arm._motor_map = {}
        arm._all_joints = []
        for i, name in enumerate(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]):
            pos = -0.5 if name == "joint2" else 0.0
            m = NS(
                state=NS(status_code=1, pos=pos, vel=0.0, torq=0.0),
                request_feedback=Mock(),
                disable=Mock(side_effect=lambda name=name: events.append("disable:" + name)),
                enable=Mock(side_effect=lambda name=name: events.append("enable:" + name)),
                write_register_f32=Mock(),
                ensure_mode=Mock(),
                close=Mock(side_effect=lambda name=name: events.append("close_handle:" + name)),
            )
            m.get_state = Mock(side_effect=lambda m=m: m.state)
            arm._motor_map[name] = m
            arm._all_joints.append(_fake_jcfg(name, i + 1))

        c = NS(_running=False, _arm_control_mode="posvel", _stop_send=threading.Event(), _send_thread=None)
        d = NS(
            _arm=arm,
            _controller=c,
            _gripper_name="gripper",
            _loop_cb=Mock(),
            _arm_group=NS(_jcfgs=arm._all_joints[:6]),
            _gripper_group=NS(_jcfgs=arm._all_joints[6:]),
            _prime_arm_target=Mock(),
            _prime_gripper_state=Mock(),
        )
        arm.start_control_loop = Mock()

        with patch.object(motion.time, "sleep"):
            with self.assertRaises(motion.ElevatedArmError):
                motion.start_driver(d)

        # Must NOT have disabled any motor or called native shutdown!
        self.assertFalse(any(e.startswith("disable:") for e in events))
        self.assertNotIn("shutdown", events)
        self.assertIn("close_bus", events)
        bus.close.assert_called_once()

    def test_robot_stop_preserves_mit_payload_when_holding_and_damps_when_idle(self):
        arm, _ = _make_stub_rebotarm()
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True

        gm = Mock()
        gm.get_state = Mock(return_value=NS(pos=-0.8, vel=0.0, torq=0.3))
        driver = NS(
            _state_lock=threading.Lock(),
            _STATE_IDLE="idle",
            _STATE_HOLDING="holding",
            _state="holding",
            _target_pos=-0.8,
            _hold_torque=0.4,
            _kp_move=5.0,
            _kd_move=1.0,
            _tau_max=1.5,
            _gripper_motor=gm,
            _elevator_gripper_posvel=False,
        )
        robot = motion.Robot({})
        robot.arm = arm
        robot.controller = ctrl
        robot.driver = driver
        robot.started = True

        # Holding state -> preserve grip!
        robot.stop(disconnect_on_fault=False)
        self.assertEqual(driver._state, "holding")
        gm.send_mit.assert_called_once_with(-0.8, 0.0, 5.0, 1.0, 0.4)

        # Idle state -> gentle damping
        gm.send_mit.reset_mock()
        driver._state = "idle"
        robot.stop(disconnect_on_fault=False)
        self.assertEqual(driver._state, "idle")
        gm.send_mit.assert_called_once_with(0.0, 0.0, 0.0, 0.5, 0.0)

    def test_gravity_comp_skips_disable_drop_when_elevated_and_no_500hz_request_flood(self):
        arm, _ = _make_stub_rebotarm(with_gripper=True)
        # Joint2 elevated at -0.6 rad and enabled
        arm._motor_map["joint2"]._state = NS(pos=-0.6, vel=0.0, torq=0.5, status_code=1)
        arm.connect = Mock()
        arm.disable_all = Mock()
        arm.enable_all = Mock()
        arm.start_control_loop = Mock()
        arm.arm.mode_mit = Mock()
        arm.gripper.mode_mit = Mock()

        gc = GravityCompensation(arm)
        gc.start()
        arm.disable_all.assert_not_called()
        arm.enable_all.assert_called_once()

        # Reset request_feedback mocks and run _loop_cb: must NOT call request_feedback!
        for m in arm._motor_map.values():
            m.request_feedback.reset_mock()
        gc._loop_cb(arm, 0.002)
        for m in arm._motor_map.values():
            m.request_feedback.assert_not_called()

    def test_main_exit_homes_before_releasing_gripper(self):
        from scripts import main as grasp_main

        events = []
        fake_cam = Mock()
        fake_cam.K = np.eye(3, dtype=np.float32)
        fake_cam.get_frame.return_value = (np.zeros((10, 10, 3), dtype=np.uint8), np.zeros((10, 10), dtype=np.uint16))
        fake_arm = Mock()
        fake_arm.disconnect.side_effect = lambda: events.append("disconnect")
        fake_ctrl = Mock()
        fake_ctrl._running = True
        fake_ctrl._send_thread = None
        fake_ctrl.move_to_traj.return_value = True
        fake_ctrl.safe_home.side_effect = lambda: (events.append("safe_home") or True)
        fake_driver = Mock()
        fake_driver.release_gripper.side_effect = lambda: events.append("release_gripper")

        with patch.object(grasp_main, "parse_args", return_value=NS(config="config/default.yaml", dry_run=True)), \
             patch.object(grasp_main, "load_config", return_value={"camera": {"type": "realsense"}, "robot": {}, "yolo": {}, "grasp_pipeline": {}}), \
             patch.object(grasp_main, "make_camera", return_value=fake_cam), \
             patch.object(grasp_main, "load_hand_eye", return_value=(None, None)), \
             patch.object(grasp_main, "load_yolo", return_value=(Mock(predict=Mock(return_value=[])), {})), \
             patch.object(grasp_main, "selected_arm_config", return_value=NS(controller_mode="posvel")), \
             patch.object(grasp_main, "RebotArm", return_value=fake_arm), \
             patch.object(grasp_main, "RebotArmEndPose", return_value=fake_ctrl), \
             patch.object(grasp_main, "GraspDriver", return_value=fake_driver), \
             patch.object(grasp_main, "_wait_motion"), \
             patch.object(grasp_main, "estimate_grasps", return_value=[]), \
             patch.object(grasp_main.cv2, "namedWindow"), \
             patch.object(grasp_main.cv2, "imshow"), \
             patch.object(grasp_main.cv2, "waitKey", return_value=ord("q")), \
             patch.object(grasp_main.cv2, "getWindowProperty", return_value=1.0), \
             patch.object(grasp_main.cv2, "destroyAllWindows"):
            rc = grasp_main.main()

        self.assertEqual(rc, 0)
        self.assertEqual(events, ["safe_home", "release_gripper", "disconnect"])

    def test_switch_gripper_to_mit_roundtrip(self):
        arm, _ = _make_stub_rebotarm()
        arm._ctrl_thread = NS(is_alive=lambda: True)
        events = []

        def stop_loop():
            events.append("stop_loop")
            arm._ctrl_thread = None

        def start_loop(cb):
            events.append("start_loop")
            arm._ctrl_thread = NS(is_alive=lambda: True)

        arm.stop_control_loop = Mock(side_effect=stop_loop)
        arm.start_control_loop = Mock(side_effect=start_loop)
        ctrl = NS(_running=True, _send_thread=None, torque_fault=None)
        gm = arm._motor_map["gripper"]
        gm.disable.side_effect = lambda: events.append("disable_gripper")
        gm.ensure_mode.side_effect = lambda *a: events.append(f"mode:{a[0]}")
        gm.enable.side_effect = lambda: events.append("enable_gripper")
        driver = NS(
            _elevator_gripper_posvel=True,
            _state_lock=threading.Lock(),
            _STATE_IDLE="idle",
            _state="idle",
            _gripper_motor=gm,
            _gripper_group=arm.gripper,
            _prime_arm_target=Mock(side_effect=lambda: events.append("prime_arm")),
            _loop_cb=Mock(),
        )
        robot = motion.Robot({})
        robot.arm = arm
        robot.controller = ctrl
        robot.driver = driver
        robot.started = True

        with patch.object(motion.time, "sleep"):
            robot.switch_gripper_to_mit()
        self.assertFalse(driver._elevator_gripper_posvel)
        self.assertEqual(arm.gripper._mode, "mit")
        self.assertEqual(
            events,
            ["stop_loop", "prime_arm", "disable_gripper", "mode:1", "enable_gripper", "start_loop"],
        )


class P0_5_BusFloodingTimestampsAndLifecycleTests(unittest.TestCase):
    def test_joint_group_request_feedback_false_never_sends_request_frames(self):
        arm, bus = _make_stub_rebotarm()
        q = arm.arm.get_positions(request_feedback=False)
        qd = arm.arm.get_velocities(request_feedback=False)
        self.assertEqual(q.shape, (6,))
        self.assertEqual(qd.shape, (6,))
        self.assertEqual(bus.poll_feedback_once.call_count, 2)
        for m in arm._motor_map.values():
            m.request_feedback.assert_not_called()

    def test_feedback_age_and_comm_error_counters(self):
        arm, _ = _make_stub_rebotarm()
        self.assertIsNone(arm.last_feedback_age_s())
        arm.arm.get_positions(request_feedback=False)
        arm.gripper.get_positions(request_feedback=False)
        age = arm.last_feedback_age_s()
        self.assertIsNotNone(age)
        self.assertLess(age, 1.0)

        arm._motor_map["joint1"].send_pos_vel.side_effect = rebotarm_mod.CallError("serial timeout")
        arm.arm.send_pos_vel(np.zeros(6))
        self.assertGreaterEqual(arm.comm_error_count, 1)
        self.assertIn("joint1", arm.last_comm_error)

    def test_estop_stops_control_loop_before_disabling(self):
        arm, _ = _make_stub_rebotarm()
        events = []
        arm.stop_control_loop = Mock(side_effect=lambda: events.append("stop_loop"))
        arm.disable_all = Mock(side_effect=lambda: events.append("disable_all"))
        arm.estop()
        self.assertEqual(events, ["stop_loop", "disable_all"])

    def test_disconnect_closes_motors_before_ctrl_and_reconnect_updates_groups_in_place(self):
        arm, bus = _make_stub_rebotarm()
        events = []
        for name, m in arm._motor_map.items():
            m.close.side_effect = lambda n=name: events.append("motor_close:" + n)
        bus.shutdown.side_effect = lambda: events.append("bus_shutdown")
        bus.close.side_effect = lambda: events.append("bus_close")

        arm_group_ref = arm.arm
        arm.disconnect()
        self.assertFalse(arm._connected)
        self.assertLess(events.index("motor_close:gripper"), events.index("bus_close"))
        self.assertIn("bus_shutdown", events)

        # Now test reconnect() updates existing JointGroup in place and restores _connected=True.
        new_bus = Mock()
        new_motors = {}

        def fake_add(mid, fid, model):
            m = Mock()
            new_motors[mid] = m
            return m

        new_bus.add_damiao_motor.side_effect = fake_add
        with patch.object(arm, "_make_controller", return_value=new_bus):
            arm.reconnect()

        self.assertTrue(arm._connected)
        self.assertIs(arm.arm, arm_group_ref)
        self.assertIs(arm_group_ref._mm["joint1"], new_motors[1])
        self.assertIs(arm_group_ref._cm["damiao"], new_bus)

    def test_make_controller_recognizes_serial_by_id_path(self):
        arm, _ = _make_stub_rebotarm()
        arm._channel = "/dev/serial/by-id/usb-Damiao_USB2CAN-if00"
        fake_ctrl_cls = Mock()
        fake_ctrl_cls.from_dm_serial.return_value = "SERIAL_CTRL"
        with patch.object(rebotarm_mod, "Controller", fake_ctrl_cls):
            ctrl = arm._make_controller("damiao")
        self.assertEqual(ctrl, "SERIAL_CTRL")
        fake_ctrl_cls.from_dm_serial.assert_called_once_with(
            "/dev/serial/by-id/usb-Damiao_USB2CAN-if00", 921600
        )

    def test_control_loop_crash_clears_running_and_records_error(self):
        arm, _ = _make_stub_rebotarm()
        arm._running = True

        def bad_cb(_robot, _dt):
            raise RuntimeError("boom in loop")

        arm._ctrl_fn = bad_cb
        arm._ctrl_rate = 500.0
        with self.assertRaisesRegex(RuntimeError, "boom in loop"):
            arm._control_loop_impl()
        self.assertFalse(arm._running)
        self.assertIsInstance(arm.last_loop_error, RuntimeError)
        self.assertIn("boom in loop", str(arm.last_loop_error))


class P0_6_MultiJointTorqueGuardTests(unittest.TestCase):
    def test_torque_guard_debounces_single_spike_and_trips_on_sustained_overload(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True
        ctrl.set_torque_limits([10.0, 10.0, 10.0, 5.0, 5.0, 5.0], trip_samples=3)
        ctrl._q_target[:] = np.full(6, 0.9)

        # Two over-limit ticks followed by normal reading -> debounced, no trip.
        arm._motor_map["joint4"]._state = NS(pos=0.4, vel=0.0, torq=-6.2, status_code=1)
        ctrl._loop_cb(arm, 0.002)
        ctrl._loop_cb(arm, 0.002)
        self.assertIsNone(ctrl.torque_fault)
        arm._motor_map["joint4"]._state = NS(pos=0.4, vel=0.0, torq=-1.0, status_code=1)
        ctrl._loop_cb(arm, 0.002)
        self.assertIsNone(ctrl.torque_fault)

        # Three consecutive over-limit ticks -> trip, stop sender, freeze at measured q, cap vlim.
        arm._motor_map["joint4"]._state = NS(pos=0.4, vel=0.0, torq=-6.5, status_code=1)
        ctrl._loop_cb(arm, 0.002)
        ctrl._loop_cb(arm, 0.002)
        self.assertIsNone(ctrl.torque_fault)
        ctrl._loop_cb(arm, 0.002)

        self.assertIsInstance(ctrl.torque_fault, TorqueLimitError)
        self.assertEqual(ctrl.torque_fault.joint_name, "joint4")
        self.assertTrue(ctrl._stop_send.is_set())
        self.assertAlmostEqual(ctrl._q_target[3], 0.4)
        self.assertIsNotNone(ctrl._vlim_override)
        self.assertTrue(np.all(ctrl._vlim_override <= 0.15 + 1e-9))

        # Subsequent motion rejected until cleared.
        with self.assertRaises(TorqueLimitError):
            ctrl.move_to_traj(0.25, 0.0, 0.30, 0.0, 0.0, 0.0, duration=2.0)
        with self.assertRaises(TorqueLimitError):
            ctrl.move_to_ik(0.25, 0.0, 0.30)

        ctrl.clear_torque_fault()
        self.assertIsNone(ctrl.torque_fault)

    def test_robot_surfaces_torque_fault_and_records_all_six_torques(self):
        arm, _ = _make_stub_rebotarm()
        arm._ctrl_thread = NS(is_alive=lambda: True)
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True
        robot = motion.Robot({})
        robot.arm = arm
        robot.controller = ctrl
        robot.driver = None
        robot.started = True

        fb = robot._read_arm_feedback(request_feedback=False)
        self.assertIsNotNone(fb.torques_nm)
        self.assertEqual(fb.torques_nm.shape, (6,))
        self.assertAlmostEqual(fb.joint4_torque_nm, 0.6)

        ctrl._torque_fault = TorqueLimitError("joint2", 18.0, 15.0)
        with self.assertRaises(TorqueLimitError):
            robot._check_cancel(lambda: False)


class P0_7_IKAndTrajectorySafetyTests(unittest.TestCase):
    def test_get_joint_limits_uses_zero_based_idx_q_without_off_by_one(self):
        model = load_robot_model()
        names = get_joint_names(model)
        limits = get_joint_limits(model)
        self.assertEqual(len(limits), len(names))
        for name, (lo, hi) in zip(names, limits):
            jid = model.getJointId(name)
            iq = model.joints[jid].idx_q
            self.assertAlmostEqual(lo, float(model.lowerPositionLimit[iq]))
            self.assertAlmostEqual(hi, float(model.upperPositionLimit[iq]))

    def test_solve_ik_masks_passive_columns_and_handles_singular_start(self):
        import pinocchio as pin

        model = load_robot_model()
        data = model.createData()
        from reBotArm_control_py.kinematics import compute_fk, get_end_effector_frame_id

        fid = get_end_effector_frame_id(model)
        q_target_cfg = pad_q_for_model(model, np.radians([10, -25, -40, 15, 20, -10]), 6)
        T_goal = pin.SE3(compute_fk(model, q_target_cfg)[2])

        # Start at exact home (singular / outstretched) with non-zero passive gripper joint.
        q_init = np.zeros(model.nq)
        if model.nq > 6:
            q_init[6:] = 0.015
        res = solve_ik(model, data, fid, T_goal, q_init, SolveIKParams(max_iter=200), controlled_joints=6)
        self.assertTrue(np.all(np.isfinite(res.q)))
        if model.nq > 6:
            # Passive joints are untouched
            np.testing.assert_allclose(q_init[6:], 0.015)

    def test_clik_clamp_config_preserves_infinite_limits_and_grad_is_bounded(self):
        model = load_robot_model().copy()
        model.lowerPositionLimit[0] = -np.inf
        model.upperPositionLimit[0] = np.inf
        q_in = np.zeros(model.nq)
        q_in[0] = 4.2
        q_out = _clamp_config(model, q_in)
        self.assertAlmostEqual(q_out[0], 4.2)

        # Very close to lower limit -> gradient stays bounded by max_grad=20.0
        q_near = np.zeros(model.nq)
        q_near[1] = float(model.lowerPositionLimit[1]) + 2e-6
        grad = _joint_limit_grad(model, q_near)
        self.assertTrue(np.all(np.isfinite(grad)))
        self.assertLessEqual(float(np.max(np.abs(grad))), 20.0 + 1e-9)

    def test_move_to_traj_rejects_diverged_clik_and_handles_nonpositive_duration(self):
        arm, _ = _make_stub_rebotarm(with_gripper=False)
        q_home = np.radians([0, -20, -40, 0, 20, 0])
        arm.get_state = Mock(return_value=(q_home.copy(), np.zeros(6), np.zeros(6)))
        ctrl = RebotArmEndPose(arm, arm_control_mode="posvel")
        ctrl._running = True

        # Mock a diverged CLIK waypoint (ik_success=False, large pos error) -> must return False without starting thread!
        bad_pts = [
            JointTrajectoryPoint(0.0, pad_q_for_model(ctrl._model, q_home, 6), True, 0.0, 0.0),
            JointTrajectoryPoint(0.5, pad_q_for_model(ctrl._model, q_home, 6), False, 0.05, 0.2),
        ]
        with patch("reBotArm_control_py.controllers.rebotarm_endpose_controller.track_trajectory", return_value=bad_pts), \
             patch("reBotArm_control_py.controllers.rebotarm_endpose_controller.threading.Thread") as th:
            from reBotArm_control_py.kinematics import compute_fk
            from utils.transforms import mat4_to_pose6d

            pose = mat4_to_pose6d(compute_fk(ctrl._model, pad_q_for_model(ctrl._model, q_home, 6))[2])
            ok = ctrl.move_to_traj(*pose, duration=1.0)
        self.assertFalse(ok)
        th.assert_not_called()

        # Non-positive duration (duration=0.0) must NOT raise TypeError on T_target.translation - T_start[:3, 3]!
        good_pts = [
            JointTrajectoryPoint(0.0, pad_q_for_model(ctrl._model, q_home, 6), True, 0.0, 0.0),
            JointTrajectoryPoint(1.0, pad_q_for_model(ctrl._model, q_home, 6), True, 0.0, 0.0),
        ]
        with patch("reBotArm_control_py.controllers.rebotarm_endpose_controller.track_trajectory", return_value=good_pts), \
             patch("reBotArm_control_py.controllers.rebotarm_endpose_controller.threading.Thread") as th:
            th.return_value.is_alive.return_value = False
            ok_zero = ctrl.move_to_traj(*pose, duration=0.0)
        self.assertTrue(ok_zero)
        th.assert_called_once()


if __name__ == "__main__":
    unittest.main()
