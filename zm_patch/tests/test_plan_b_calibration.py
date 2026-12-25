"""Offline regression tests for Arm Plan B:
- Software joint zero offset (J4/J5) in RebotArmEndPose, GraspDriver, and motion.py
- Raw motor-space preservation for safe_home() and head_up()
- High-button 6-DOF -> position-IK fallback in app.execute_refined_button
- Close-range perpendicular standoff refinement + safe fallbacks in elevator_runner
"""
from __future__ import annotations

from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
for p in (PROJECT_ROOT, PROJECT_ROOT / "sdk" / "reBotArm_control_py"):
    s = str(p)
    if s not in sys.path:
        sys.path.insert(0, s)

from elevator import app, geometry, motion, perception
from go2_arm.skills.elevator_runner import _execute_button_plan_b


class PlanBSoftwareZeroOffsetTests(unittest.TestCase):
    def test_config_loads_plan_b_calibration_and_hand_eye(self):
        cfg = app.read_yaml(PROJECT_ROOT / "config/default.yaml")
        options = app.load_workflow(PROJECT_ROOT / "config/261105_my_elevator.yaml")
        # Active baseline config is reverted to proven zero-offset + empirical compensation,
        # while Plan B artifacts (`hand_eye_plan_b.npz`) and software hooks remain preserved.
        dq_rad = motion.configured_joint_zero_offset_rad(cfg)
        self.assertEqual(dq_rad.shape, (6,))
        np.testing.assert_allclose(dq_rad, np.zeros(6), atol=1e-9)
        comp = cfg["calibration"]["hand_eye_compensation_m"]
        self.assertEqual([comp["x"], comp["y"], comp["z"]], [-0.02, -0.02, -0.05])
        self.assertEqual(options["elevator"]["target_offset_base_m"], [0.043, 0.045, 0.023])
        self.assertFalse(options["elevator"]["refinement"]["enabled"])

        # Preserved Plan B calibration artifact remains intact and loadable.
        he_planb_path = PROJECT_ROOT / "config/calibration/realsense_d405/hand_eye_plan_b.npz"
        he_pb = np.load(str(he_planb_path), allow_pickle=False)
        self.assertEqual(he_pb["T_result"].shape, (4, 4))
        self.assertEqual(str(he_pb["mode"][0]), "eye_in_hand")
        self.assertAlmostEqual(float(he_pb["T_result"][1, 3]), 0.009, delta=0.001)
        np.testing.assert_allclose(he_pb["joint_zero_offset_deg"][3:5], [7.5475, -6.9502], atol=1e-3)

    def test_configured_joint_zero_offset_rejects_excessive_values(self):
        with self.assertRaises(ValueError):
            motion.configured_joint_zero_offset_rad({"calibration": {"joint_zero_offset_deg": [0, 0, 0, 30.0, 0, 0]}})
        with self.assertRaises(ValueError):
            motion.configured_joint_zero_offset_rad({"calibration": {"joint_zero_offset_deg": [0, 0, 0]}})
        np.testing.assert_allclose(motion.configured_joint_zero_offset_rad({}), np.zeros(6))

    def test_endpose_controller_fk_ik_roundtrip_and_raw_home(self):
        from reBotArm_control_py.controllers import RebotArmEndPose
        from reBotArm_control_py.kinematics import compute_fk, pad_q_for_model

        dq_rad = np.radians([0.0, 0.0, 0.0, 7.5475, -6.9502, 0.0])
        q_motor_state = np.radians([5.0, -35.0, -55.0, -10.0, 4.0, 0.0])

        fake_arm = Mock()
        fake_arm.arm_control_mode = "posvel"
        fake_arm.has_gripper = False
        arm_group = Mock()
        arm_group.num_joints = 6
        arm_group._pv_vlim = np.full(6, 3.0)
        arm_group._mit_kp = np.full(6, 20.0)
        arm_group._mit_kd = np.full(6, 2.0)
        fake_arm.groups = {"arm": arm_group}
        fake_arm.get_state.side_effect = lambda **_kw: (q_motor_state.copy(), np.zeros(6), np.zeros(6))

        ctrl = RebotArmEndPose(fake_arm, arm_control_mode="posvel", joint_zero_offset_rad=dq_rad)
        ctrl._running = True

        # Choose a reachable physical target pose in model space and verify move_to_ik outputs q_motor = q_model - dq!
        q_true_model = np.radians([12.0, -50.0, -50.0, 0.0, -5.0, 0.0])
        _, _, T_target = compute_fk(ctrl._model, pad_q_for_model(ctrl._model, q_true_model, 6))
        from utils.transforms import mat4_to_pose6d

        pose6 = mat4_to_pose6d(T_target)
        ok = ctrl.move_to_ik(*pose6)
        self.assertTrue(ok)
        q_cmd_motor = ctrl._q_target.copy()
        # Resulting physical pose when motor executes q_cmd_motor: q_phys = q_cmd_motor + dq_rad
        _, _, T_actual = compute_fk(ctrl._model, pad_q_for_model(ctrl._model, q_cmd_motor + dq_rad, 6))
        pos_err_mm = float(np.linalg.norm(T_actual[:3, 3] - T_target[:3, 3]) * 1000.0)
        self.assertLess(pos_err_mm, 0.5)
        # Motor command MUST differ from raw model IK by exactly -dq_rad on J4/J5.
        _, _, T_unshifted = compute_fk(ctrl._model, pad_q_for_model(ctrl._model, q_cmd_motor, 6))
        self.assertGreater(float(np.linalg.norm(T_unshifted[:3, 3] - T_target[:3, 3]) * 1000.0), 15.0)

        # Position trajectory planning must also map q_start_motor -> q_model -> q_cmd_motor.
        target_tip = T_target[:3, 3].copy()
        plan = motion.plan_position_trajectory(ctrl, q_motor_state, target_tip, duration=0.5)
        q_end_motor = plan["points"][-1]
        _, _, T_pos_actual = compute_fk(ctrl._model, pad_q_for_model(ctrl._model, q_end_motor + dq_rad, 6))
        self.assertLess(float(np.linalg.norm(T_pos_actual[:3, 3] - target_tip) * 1000.0), 0.5)

        # safe_home MUST drive to raw motor 0.0 (not -dq_rad).
        q_near_zero = np.zeros(6)
        fake_arm.get_state.side_effect = lambda **_kw: (q_near_zero.copy(), np.zeros(6), np.zeros(6))
        self.assertTrue(ctrl.safe_home())
        np.testing.assert_allclose(ctrl._q_target, np.zeros(6), atol=1e-9)


class PlanBRefinementFallbackTests(unittest.TestCase):
    def _make_surface_and_env(self):
        cfg = app.read_yaml(PROJECT_ROOT / "config/default.yaml")
        cfg["calibration"]["hand_eye_compensation_m"] = {"x": 0.0, "y": 0.0, "z": 0.0}
        options = app.load_workflow(PROJECT_ROOT / "config/261105_my_elevator.yaml")
        options["elevator"]["standoff_m"] = 0.18
        options["elevator"]["refinement"].update(
            enabled=True, standoff_face_panel=True, reacquire_timeout_s=1.0, max_correction_m=0.05
        )
        options["elevator"]["dwell_s"] = 0.0
        T_pose = np.eye(4, dtype=float)
        T_pose[:3, 3] = [0.22, 0.0, 0.45]
        # Synthetic button on a flat vertical wall at x=0.52m, y=0.0m, z=0.45m (outward=[-1,0,0])
        K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
        D = np.zeros((1, 5), dtype=float)
        he = np.array(
            [
                [0.0, 0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, -1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        color = np.zeros((480, 640, 3), dtype=np.uint8)
        depth = np.full((480, 640), 300, dtype=np.uint16)  # 0.30 m flat vertical plane!
        snap = geometry.Snapshot(1, time.perf_counter(), color, depth, K, D, T_pose.copy(), generation=1)
        ring = perception.Ring(320.0, 240.0, 22.0, 0.95)
        btn = NS(ring=ring)
        return cfg, options, he, snap, btn, T_pose

    def test_high_button_6dof_failure_falls_back_to_position_ik(self):
        cfg, options, he, snap, btn, T_pose = self._make_surface_and_env()
        surface = geometry.measure_button_surface(snap, btn, he, cfg, vertical_panel=True)

        robot = Mock()
        current_pose = [T_pose.copy()]
        robot.pose.side_effect = lambda: current_pose[0].copy()

        def _fail_6dof(target, duration, *_a, **_kw):
            raise motion.TrajectoryPlanningError(target, duration)

        def _ok_pos(tip, *_a, **_kw):
            T = current_pose[0].copy()
            T[:3, 3] = np.asarray(tip, float)
            current_pose[0] = T
            return T

        robot.move.side_effect = _fail_6dof
        robot.move_position.side_effect = _ok_pos

        def _refresh():
            snap2 = geometry.Snapshot(
                2, time.perf_counter(), snap.color, snap.depth_mm, snap.K, snap.D, current_pose[0].copy(), generation=2
            )
            return geometry.ButtonPoint(snap2, btn, surface.point_camera, surface.point_base)

        app.execute_refined_button(
            robot, surface, options["elevator"], [0.0, 0.0, 0.0], "contact", _refresh, position_only=True
        )
        # approach tried 6-DOF once, fell back to move_position, then surface + retreat used move_position
        self.assertEqual(robot.move.call_count, 1)
        self.assertEqual(robot.move_position.call_count, 3)

    def test_runner_falls_back_cleanly_on_reacquire_timeout_at_standoff(self):
        cfg, options, he, snap, btn, T_pose = self._make_surface_and_env()
        cam = Mock()
        cam.K = snap.K
        cam.D = snap.D
        cam.get_frame.side_effect = lambda: (snap.color.copy(), snap.depth_mm.copy())

        robot = Mock()
        current_pose = [T_pose.copy()]
        robot.pose.side_effect = lambda: current_pose[0].copy()

        def _move(target, *_a, **_kw):
            current_pose[0] = np.asarray(target, float).copy()

        def _move_pos(tip, *_a, **_kw):
            T = current_pose[0].copy()
            T[:3, 3] = np.asarray(tip, float)
            current_pose[0] = T
            return T

        robot.move.side_effect = _move
        robot.move_position.side_effect = _move_pos

        # Simulate close-up reacquire timing out due to glare
        with patch.object(app, "reacquire_button", side_effect=app.ButtonRefinementError("同键重新定位超时（设置 5s）")):
            info = _execute_button_plan_b(
                robot=robot,
                camera=cam,
                hand_eye=he,
                cfg=cfg,
                options=options,
                settings={"settle_s": 0.0},
                matched_snap=snap,
                matched_button=btn,
                corrected_base=np.array([0.52, 0.0, 0.45]),
                raw_offset=[0.0, 0.0, 0.0],
                kind="panel",
                label="3",
                press_stage="contact",
                is_cancelled=lambda: False,
                frame_id_ref=[1],
                reset_detector=lambda: None,
                process_frame=lambda _s, _f: NS(errors=["glare"], panel_bbox=None, buttons=[], tracking={}),
            )
        self.assertEqual(info["status"], "REACQUIRE_TIMEOUT_FALLBACK")
        self.assertTrue(info["used"])
        # Reached standoff via 6-DOF move, then pressed surface + retreated via move_position!
        self.assertEqual(robot.move.call_count, 1)
        self.assertEqual(robot.move_position.call_count, 2)


if __name__ == "__main__":
    unittest.main()
