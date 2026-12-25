"""RebotArmEndPose — 末端位姿控制器（IK + 轨迹规划）。

同时支持两种运动模式：

  - ``move_to_ik(...)``   即时 IK 求解，关节角度一步到位。
  - ``move_to_traj(...)`` SE(3) 测地线规划 + CLIK 跟踪，平滑轨迹运动。

arm 部分支持两种控制模式（由 ``arm_control_mode`` 选择）：

  - ``"posvel"``（默认）：位置+速度模式，电机内部 PID 闭环。
  - ``"mit"``           ：MIT 阻抗控制模式，主机下发 pos/vel/kp/kd/tau 五元组。

控制循环中按组发送：rebotarm.arm.send_pos_vel() → rebotarm.gripper.send_mit()
（posvel 模式），或 rebotarm.arm.send_mit() → rebotarm.gripper.send_mit()（mit 模式）。

使用示例::
----
    from reBotArm_control_py.controllers import RebotArmEndPose

    rebotarm = RebotArm()

    # POS_VEL 模式（默认）
    ctrl = RebotArmEndPose(rebotarm, arm_control_mode="posvel")
    ctrl.start()
    ctrl.move_to_ik(x=0.3, y=0.0, z=0.3)
    ctrl.move_to_traj(x=0.3, y=0.0, z=0.3, duration=2.0)
    ctrl.end()
----
    from reBotArm_control_py.controllers import RebotArmEndPose

    rebotarm = RebotArm()

    # MIT 模式
    ctrl_mit = RebotArmEndPose(rebotarm, arm_control_mode="mit")
    ctrl_mit.start()
    ctrl_mit.move_to_ik(x=0.3, y=0.0, z=0.3)
    ctrl_mit.move_to_traj(x=0.3, y=0.0, z=0.3, duration=2.0)
    ctrl_mit.end()

上下文管理器::

    with RebotArmEndPose(rebotarm, arm_control_mode="mit") as ctrl:
        ctrl.move_to_ik(x=0.3, y=0.0, z=0.3)
"""

from __future__ import annotations

import threading
import time
from typing import Optional

import numpy as np

from ..dynamics import compute_generalized_gravity
from ..kinematics import (
    compute_fk,
    pos_rot_to_se3,
    get_end_effector_frame_id,
    load_robot_model,
    pad_q_for_model,
)
from ..kinematics.inverse_kinematics import (
    solve_ik,
    IKParams as TrajIKParams,
)
from ..trajectory import (
    TrajProfile,
    TrajPlanParams,
    IKParams as ClikIKParams,
    plan_cartesian_geodesic_trajectory,
    track_trajectory,
)
from ..actuator import RebotArm


class TorqueLimitError(RuntimeError):
    """Raised/latched when one or more arm joints exceed the configured safety torque limit."""

    def __init__(
        self,
        joint_name: str,
        measured_nm: float,
        limit_nm: float,
        all_torques_nm: Optional[np.ndarray] = None,
    ) -> None:
        self.joint_name = joint_name
        self.measured_nm = float(measured_nm)
        self.limit_nm = float(limit_nm)
        self.all_torques_nm = None if all_torques_nm is None else np.asarray(all_torques_nm, dtype=np.float64).copy()
        super().__init__(
            f"关节力矩超限保护触发：{joint_name} 实测 {measured_nm:+.2f} Nm 超过上限 ±{limit_nm:.2f} Nm"
        )


class RebotArmEndPose:

    def __init__(
        self,
        rebotarm: RebotArm,
        dt: float = 0.01,
        profile: TrajProfile = TrajProfile.MIN_JERK,
        arm_control_mode: str | None = None,
        use_gravity_ff: bool = True,
        torque_limit_ratio: float = 0.75,
        torque_trip_samples: int = 3,
        joint_zero_offset_rad: Optional[np.ndarray | list[float]] = None,
    ) -> None:
        if arm_control_mode is None:
            arm_control_mode = rebotarm.arm_control_mode
        if arm_control_mode not in ("mit", "posvel"):
            raise ValueError("arm_control_mode must be 'mit' or 'posvel'")
        self._arm_control_mode = arm_control_mode
        self._use_gravity_ff = use_gravity_ff
        self.rebotarm = rebotarm
        self._arm_group = rebotarm.groups.get("arm", None)
        self._gripper_group = rebotarm.groups.get("gripper", None)
        self._has_gripper = rebotarm.has_gripper

        if self._arm_group is None:
            raise ValueError("配置中缺少 arm 组，请检查 groups 配置")

        self._n = self._arm_group.num_joints
        self._dt = dt
        self._model = load_robot_model()
        self._end_frame_id = get_end_effector_frame_id(self._model)
        # Main-thread planning Data vs 500 Hz control-thread Data (never shared across threads).
        self._data = self._model.createData()
        self._ctrl_data = self._model.createData()

        self._traj_params = TrajPlanParams(dt=dt, profile=profile)
        self._ik_solver_params = TrajIKParams(
            max_iter=200, tolerance=1e-4, step_size=0.5, damping=1e-6,
        )
        self._clik_params = ClikIKParams(
            max_iter=200, tolerance=1e-4, damping=1e-6, step_size=0.8,
        )

        self._target_lock = threading.RLock()
        self._q_target: np.ndarray = np.zeros(self._n)
        self._qd_target: np.ndarray = np.zeros(self._n)
        self._gripper_target: float = 0.0
        self._running = False

        self._traj: list[np.ndarray] = []
        self._moving = False
        self._send_thread: Optional[threading.Thread] = None
        self._stop_send = threading.Event()

        self._home_vel: float = 0.5
        self._vlim_override: Optional[np.ndarray] = None

        effort = np.asarray(self._model.effortLimit[: self._n], dtype=np.float64)
        self._torque_limits_nm: np.ndarray = np.where(
            np.isfinite(effort) & (effort > 0.0),
            effort * float(torque_limit_ratio),
            np.inf,
        )
        self._torque_trip_samples: int = max(1, int(torque_trip_samples))
        self._torque_over_counts: np.ndarray = np.zeros(self._n, dtype=np.int32)
        self._torque_fault: Optional[TorqueLimitError] = None
        self._q_zero_offset: np.ndarray = np.zeros(self._n, dtype=np.float64)
        if joint_zero_offset_rad is not None:
            self.set_joint_zero_offset(joint_zero_offset_rad)

    @property
    def joint_zero_offset_rad(self) -> np.ndarray:
        return self._q_zero_offset.copy()

    def set_joint_zero_offset(self, offset_rad: Optional[np.ndarray | list[float]]) -> None:
        """Configure software joint zero offsets (q_model = q_motor + offset_rad).

        Applied strictly in Cartesian kinematics (FK / IK / gravity FF) while keeping
        raw motor-space operations (`start`, `safe_home`) untouched.
        """
        if offset_rad is None:
            self._q_zero_offset = np.zeros(self._n, dtype=np.float64)
            return
        arr = np.asarray(offset_rad, dtype=np.float64).reshape(-1)
        if arr.shape != (self._n,) or not np.all(np.isfinite(arr)):
            raise ValueError(f"joint_zero_offset_rad 需要长度为 {self._n} 的有限数组")
        if np.any(np.abs(arr) > np.radians(25.0)):
            raise ValueError(f"joint_zero_offset_rad 超出安全范围 (±25°): {np.degrees(arr).tolist()}")
        self._q_zero_offset = arr.copy()

    def motor_to_model_q(self, q_motor: np.ndarray) -> np.ndarray:
        q = np.asarray(q_motor, dtype=np.float64).copy()
        q[: self._n] = q[: self._n] + self._q_zero_offset
        return q

    def model_to_motor_q(self, q_model: np.ndarray) -> np.ndarray:
        q = np.asarray(q_model, dtype=np.float64).copy()
        q[: self._n] = q[: self._n] - self._q_zero_offset
        return q

    @property
    def torque_fault(self) -> Optional[TorqueLimitError]:
        with self._target_lock:
            return self._torque_fault

    @property
    def torque_limits_nm(self) -> np.ndarray:
        with self._target_lock:
            return self._torque_limits_nm.copy()

    def set_torque_limits(
        self,
        limits_nm: Optional[np.ndarray | list[float] | float],
        *,
        trip_samples: Optional[int] = None,
    ) -> None:
        """Configure per-joint absolute torque trip thresholds (Nm); None disables."""
        with self._target_lock:
            if limits_nm is None:
                self._torque_limits_nm = np.full(self._n, np.inf, dtype=np.float64)
            else:
                arr = np.asarray(limits_nm, dtype=np.float64)
                if arr.ndim == 0:
                    arr = np.full(self._n, float(arr), dtype=np.float64)
                if arr.shape != (self._n,) or np.any(np.isnan(arr)) or np.any(arr <= 0.0):
                    raise ValueError(f"torque_limits_nm 需要长度为 {self._n} 的正数数组或正标量")
                self._torque_limits_nm = arr.copy()
            if trip_samples is not None:
                if int(trip_samples) < 1:
                    raise ValueError("trip_samples 必须 >= 1")
                self._torque_trip_samples = int(trip_samples)
            self._torque_over_counts.fill(0)

    def clear_torque_fault(self) -> None:
        with self._target_lock:
            self._torque_fault = None
            self._torque_over_counts.fill(0)

    def _stop_active_sender(self, timeout: float = 5.0) -> None:
        self._stop_send.set()
        thread = self._send_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)
            if thread.is_alive():
                raise RuntimeError("上一轨迹发送线程未能在超时内停止")

    def _is_control_loop_alive(self) -> bool:
        if hasattr(self.rebotarm, "control_loop_active") and getattr(self.rebotarm, "_ctrl_thread", None) is not None:
            return bool(self.rebotarm.control_loop_active)
        return True

    # ── 生命周期 ───────────────────────────────────────────────────────────

    def start(self) -> None:
        self.rebotarm.connect()
        if self._arm_group:
            if self._arm_control_mode == "mit":
                self._arm_group.mode_mit(
                    kp=self._arm_group._mit_kp,
                    kd=self._arm_group._mit_kd,
                )
            else:
                self._arm_group.mode_pos_vel()
        if self._has_gripper:
            self._gripper_group.mode_mit()
        # Prime arm target from live measured state BEFORE enabling to prevent slam-to-zero.
        q_curr, _, _ = self.rebotarm.get_state()
        q_arm = np.asarray(q_curr[: self._n], dtype=np.float64)
        if q_arm.shape != (self._n,) or not np.all(np.isfinite(q_arm)):
            raise RuntimeError("启动时未能读取有效六轴关节反馈，拒绝使能")
        with self._target_lock:
            self._q_target[:] = q_arm
            self._qd_target[:] = 0.0
            self._vlim_override = None
            self._torque_fault = None
            self._torque_over_counts.fill(0)
        if self._arm_group:
            self._arm_group.enable()
        if self._has_gripper:
            self._gripper_group.enable()
        self.rebotarm.start_control_loop(self._loop_cb)
        self._running = True

    def end(self, *, disconnect_on_timeout: bool = True) -> bool:
        if not self._running:
            return True
        homed = self.safe_home()
        if not homed:
            print("[RebotArmEndPose/end] 警告：safe_home 未在超时内确认回零到位！", flush=True)
        if homed or disconnect_on_timeout:
            self.rebotarm.disconnect()
            self._running = False
        return homed

    def __enter__(self) -> "RebotArmEndPose":
        return self

    def __exit__(self, *args) -> None:
        self.end()

    # ── 公共 API ───────────────────────────────────────────────────────────

    def set_gripper_target(self, pos: float) -> None:
        with self._target_lock:
            self._gripper_target = float(pos)

    def open_gripper(self, pos: float = 0.0) -> None:
        if self._has_gripper:
            with self._target_lock:
                self._gripper_target = float(pos)

    def close_gripper(self) -> None:
        if self._has_gripper:
            with self._target_lock:
                self._gripper_target = 0.0

    def safe_home(
        self,
        max_vel: float = 0.5,
        send_freq: float = 50.0,
        settle_thresh: float = 0.01,
        timeout: float = 15.0,
    ) -> bool:
        if not self._running or not self._is_control_loop_alive():
            return False

        self._stop_active_sender(timeout=2.0)

        q_curr, _, _ = self.rebotarm.get_state()
        q_curr = np.asarray(q_curr[: self._n], dtype=np.float64)
        if q_curr.shape != (self._n,) or not np.all(np.isfinite(q_curr)):
            raise RuntimeError("safe_home 读取到无效关节反馈")
        q_start = q_curr.copy()

        home_pos = np.zeros(self._n)
        q_err = np.abs(home_pos - q_start)
        max_err = float(np.max(q_err))
        if max_err < settle_thresh:
            with self._target_lock:
                self._q_target[:] = 0.0
                self._qd_target[:] = 0.0
            return True

        t_ramp = max_err / max_vel
        t_total = t_ramp * 2.0
        dt_send = 1.0 / send_freq
        num_steps = max(2, int(t_total / dt_send))

        t = np.linspace(0, t_total, num_steps)
        traj = np.zeros((num_steps, self._n))
        for i in range(self._n):
            err_i = home_pos[i] - q_start[i]
            s = t / t_total
            traj[:, i] = q_start[i] + err_i * (10.0 * s ** 3 - 15.0 * s ** 4 + 6.0 * s ** 5)

        interval = t_total / num_steps if num_steps > 0 else dt_send
        deadline = time.monotonic() + timeout
        timed_out = False
        with self._target_lock:
            self._vlim_override = np.full(self._n, max_vel, dtype=np.float64)
        try:
            for i in range(num_steps):
                if time.monotonic() > deadline:
                    print("[safe_home] 轨迹发送超时", flush=True)
                    timed_out = True
                    break
                with self._target_lock:
                    self._q_target[:] = traj[i]
                time.sleep(interval)

            if not timed_out:
                with self._target_lock:
                    self._q_target[:] = 0.0
                settle_deadline = time.monotonic() + 3.0
                while time.monotonic() < settle_deadline:
                    q_now, _, _ = self.rebotarm.get_state()
                    if np.max(np.abs(q_now[: self._n])) < settle_thresh:
                        return True
                    time.sleep(self._dt)
                print("[safe_home] 等待回零停稳超时", flush=True)
            return False
        finally:
            with self._target_lock:
                self._vlim_override = None

    def move_to_ik(
        self,
        x: float,
        y: float,
        z: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
    ) -> bool:
        if not self._running or not self._is_control_loop_alive():
            return False
        if self.torque_fault is not None:
            raise self.torque_fault

        self._stop_active_sender(timeout=2.0)
        q_curr, _, _ = self.rebotarm.get_state()
        q_curr = pad_q_for_model(self._model, self.motor_to_model_q(q_curr[: self._n]), self._n)
        T_target = pos_rot_to_se3(
            np.array([x, y, z]), roll=roll, pitch=pitch, yaw=yaw,
        )

        result = solve_ik(
            self._model, self._data, self._end_frame_id,
            T_target, q_curr, self._ik_solver_params,
            controlled_joints=self._n,
        )
        if not result.success:
            print(f"[RebotArmEndPose/IK] IK 未收敛  err={result.error:.3e}")
            return False

        q_cmd_motor = self.model_to_motor_q(result.q[: self._n])
        with self._target_lock:
            self._q_target[:] = q_cmd_motor
            self._qd_target[:] = 0.0
        return True

    def move_to_traj(
        self,
        x: float,
        y: float,
        z: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        duration: float = 2.0,
    ) -> bool:
        if not self._running or not self._is_control_loop_alive():
            return False
        if self.torque_fault is not None:
            raise self.torque_fault

        # Stop any active trajectory BEFORE reading q_start to prevent stale start pose.
        self._stop_active_sender(timeout=5.0)

        q_start, _, _ = self.rebotarm.get_state()
        q_start = pad_q_for_model(self._model, self.motor_to_model_q(q_start[: self._n]), self._n)

        T_target = pos_rot_to_se3(
            np.array([x, y, z]), roll=roll, pitch=pitch, yaw=yaw,
        )

        ik_result = solve_ik(
            self._model, self._data, self._end_frame_id,
            T_target, q_start, self._ik_solver_params,
            controlled_joints=self._n,
        )
        if not ik_result.success:
            print(f"[RebotArmEndPose/Traj] IK 失败  err={ik_result.error:.4f}")
            return False

        q_end = ik_result.q
        q_end_padded = pad_q_for_model(self._model, q_end, self._n)

        T_start = compute_fk(self._model, q_start)[2]
        T_end = compute_fk(self._model, q_end_padded)[2]

        if duration <= 0:
            dist = float(np.linalg.norm(T_target.translation - T_start[:3, 3]))
            duration = max(1.0, dist / 0.1)

        cart_traj = plan_cartesian_geodesic_trajectory(
            T_start, T_end, duration, self._traj_params,
        )

        joint_traj = track_trajectory(
            self._model, self._end_frame_id,
            cart_traj.trajectory, q_start, self._clik_params,
            null_gain=0.1,
            controlled_joints=self._n,
        )
        if not joint_traj:
            print("[RebotArmEndPose/Traj] 轨迹为空")
            return False

        max_pos_err_m = 0.008
        max_rot_err_rad = 0.03
        bad_idx = []
        for i, pt in enumerate(joint_traj):
            if pt.ik_success:
                continue
            pos_e = getattr(pt, "pos_error_m", None)
            rot_e = getattr(pt, "rot_error_rad", None)
            if (
                pos_e is None
                or rot_e is None
                or not np.isfinite(pos_e)
                or not np.isfinite(rot_e)
                or pos_e > max_pos_err_m
                or rot_e > max_rot_err_rad
            ):
                bad_idx.append(i)
        if bad_idx:
            print(
                f"[RebotArmEndPose/Traj] CLIK 存在发散/超差路径点：{bad_idx[:5]}"
                f"（共 {len(bad_idx)}/{len(joint_traj)} 点），拒绝发送",
                flush=True,
            )
            return False

        pts = [self.model_to_motor_q(pt.q[: self._n].copy()) for pt in joint_traj]
        arr = np.asarray(pts, dtype=np.float64)
        if not np.all(np.isfinite(arr)):
            print("[RebotArmEndPose/Traj] 轨迹含非有限数值，拒绝发送")
            return False
        if len(arr) >= 2:
            max_jump = float(np.max(np.abs(np.diff(arr, axis=0))))
            if max_jump > 0.6:
                print(f"[RebotArmEndPose/Traj] 检测到异常单步关节跳变 ({max_jump:.3f} rad)，拒绝发送")
                return False

        with self._target_lock:
            self._traj = pts
            self._moving = True
            self._stop_send.clear()
        self._send_thread = threading.Thread(
            target=self._send_loop, args=(duration,), daemon=True,
        )
        self._send_thread.start()
        return True

    def _check_torque_limits_locked(self) -> Optional[TorqueLimitError]:
        """Inspect cached arm motor torques inside 500 Hz loop without extra bus requests."""
        if self._torque_fault is not None or self._arm_group is None:
            return self._torque_fault
        if not np.any(np.isfinite(self._torque_limits_nm)):
            return None
        mm = getattr(self._arm_group, "_mm", None)
        jcfgs = getattr(self._arm_group, "_jcfgs", None)
        if not mm or not jcfgs:
            return None
        torques = np.full(self._n, np.nan, dtype=np.float64)
        positions = np.full(self._n, np.nan, dtype=np.float64)
        for i, jc in enumerate(jcfgs[: self._n]):
            motor = mm.get(jc.name)
            st = None if motor is None else motor.get_state()
            if st is None:
                continue
            tval = getattr(st, "torq", None)
            pval = getattr(st, "pos", None)
            if tval is not None and np.isfinite(tval):
                torques[i] = float(tval)
            if pval is not None and np.isfinite(pval):
                positions[i] = float(pval)
        for i in range(self._n):
            lim = float(self._torque_limits_nm[i])
            if np.isfinite(lim) and np.isfinite(torques[i]) and abs(torques[i]) > lim:
                self._torque_over_counts[i] += 1
                if self._torque_over_counts[i] >= self._torque_trip_samples:
                    jname = jcfgs[i].name
                    self._torque_fault = TorqueLimitError(jname, torques[i], lim, torques)
                    self._stop_send.set()
                    if np.all(np.isfinite(positions)):
                        self._q_target[:] = positions
                    self._qd_target[:] = 0.0
                    native = getattr(self._arm_group, "_pv_vlim", None)
                    if native is not None:
                        self._vlim_override = np.minimum(np.asarray(native, dtype=np.float64), 0.15)
                    print(f"[TorqueGuard] {self._torque_fault}；已停止轨迹并原地低速保持", flush=True)
                    return self._torque_fault
            else:
                self._torque_over_counts[i] = 0
        return None

    # ── 控制循环 ───────────────────────────────────────────────────────────

    def _loop_cb(self, _: RebotArm, dt: float) -> None:
        with self._target_lock:
            self._check_torque_limits_locked()
            q_cmd = self._q_target.copy()
            qd_cmd = self._qd_target.copy()
            vlim_override = None if self._vlim_override is None else self._vlim_override.copy()
            gripper_cmd = self._gripper_target

        if self._arm_group:
            if self._arm_control_mode == "mit":
                tau_ff = np.zeros(self._n)
                if self._use_gravity_ff:
                    q_now = self._arm_group.get_positions(request_feedback=False)
                    q_now = pad_q_for_model(self._model, self.motor_to_model_q(q_now[: self._n]), self._n)
                    tau_ff = compute_generalized_gravity(self._model, q_now, self._ctrl_data)[: self._n]

                self._arm_group.send_mit(
                    q_cmd,
                    vel=qd_cmd,
                    kp=self._arm_group._mit_kp,
                    kd=self._arm_group._mit_kd,
                    tau=tau_ff,
                )
            else:
                vlim = vlim_override if vlim_override is not None else self._arm_group._pv_vlim
                self._arm_group.send_pos_vel(q_cmd, vlim=vlim)
        if self._has_gripper:
            self._gripper_group.send_mit(
                np.array([gripper_cmd]),
                kp=self._gripper_group._mit_kp,
                kd=self._gripper_group._mit_kd,
            )

    # ── 轨迹发送线程 ──────────────────────────────────────────────────────

    def _send_loop(self, duration: float) -> None:
        try:
            n = len(self._traj)
            interval = duration / n if n > 0 else self._dt
            for i in range(n):
                if self._stop_send.is_set():
                    return
                with self._target_lock:
                    self._q_target[:] = self._traj[i]
                time.sleep(interval)
        finally:
            with self._target_lock:
                self._moving = False
