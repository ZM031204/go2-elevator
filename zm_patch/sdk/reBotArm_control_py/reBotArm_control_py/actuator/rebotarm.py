"""reBotArm 分组控制系统 — JointGroup 架构。

配置驱动的硬件抽象层：
  - 所有参数均在 config/rebotarm.yaml 中定义（hardware_yaml 指定硬件配置文件）
  - 关节按 groups 分组，每组独立控制模式
  - 统一 loop 中按组顺序同步发送，防止总线争用

使用示例::

    # arm 组 POS_VEL，gripper 组 MIT（解耦混合控制）
    arm = RebotArm()
    arm.connect()
    arm.arm.enable()
    arm.gripper.enable()
    arm.arm.mode_pos_vel()
    arm.gripper.mode_mit()

    def loop(ref, dt):
        ref.arm.send_pos_vel(joint_pos)
        ref.gripper.send_mit(gripper_pos)

    arm.start_control_loop(loop)

    # 全部组 MIT（纯测试）
    arm.arm.mode_mit()
    arm.gripper.mode_mit()

    arm.disconnect()
"""
from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional

import numpy as np
import yaml

from motorbridge import Controller, Mode, CallError

_CFG_DIR = Path(__file__).parent.parent.parent / "config"
_GLOBAL_CFG = _CFG_DIR / "rebotarm.yaml"


def _resolve_hw_cfg_path(hw_yaml: str | None = None) -> Path:
    if hw_yaml is None:
        if not _GLOBAL_CFG.exists():
            raise FileNotFoundError(f"{_GLOBAL_CFG} not found")
        data = yaml.safe_load(_GLOBAL_CFG.read_text())
        hw_yaml = data.get("hardware_yaml") if data else None
        if not hw_yaml:
            raise ValueError("hardware_yaml not set in rebotarm.yaml")

    p = Path(hw_yaml)
    if p.is_absolute():
        return p
    path = _CFG_DIR / hw_yaml
    if path.exists():
        return path
    raise FileNotFoundError(f"hardware config not found: {path}")


# --------------------------------------------------------------------------
# 配置加载
# --------------------------------------------------------------------------

@dataclass
class JointCfg:
    name: str
    motor_id: int
    feedback_id: int
    model: str
    vendor: str = "damiao"
    kp: float = 0.0
    kd: float = 0.0
    vel_kp: float = 0.0
    vel_ki: float = 0.0
    pos_kp: float = 0.0
    pos_ki: float = 0.0
    vlim: float = 0.0


def load_cfg(hw_yaml: str | None = None) -> dict:
    hw_path = _resolve_hw_cfg_path(hw_yaml)

    with open(hw_path, "r") as f:
        data = yaml.safe_load(f)

    joints = []
    for j in data.get("joints", []):
        mc = j.get("MIT", {})
        pc = j.get("POS_VEL", {})
        joints.append(JointCfg(
            name=j["name"],
            motor_id=int(j["motor_id"]),
            feedback_id=int(j["feedback_id"]),
            model=str(j.get("model", "4340P")),
            vendor=str(j.get("vendor", "damiao")).lower(),
            kp=float(mc.get("kp", 0.0)),
            kd=float(mc.get("kd", 0.0)),
            vel_kp=float(pc.get("vel_kp", 0.0)),
            vel_ki=float(pc.get("vel_ki", 0.0)),
            pos_kp=float(pc.get("pos_kp", 0.0)),
            pos_ki=float(pc.get("pos_ki", 0.0)),
            vlim=float(pc.get("vlim", 2.0)),
        ))

    return {
        "name": data.get("name", "reBotArm"),
        "channel": data.get("channel", "/dev/ttyACM0"),
        "rate": float(data.get("rate", 500.0)),
        "groups": data.get("groups", {}),
        "joints": joints,
        "arm_control_mode": str(data.get("arm_control_mode", "posvel")),
    }


def load_gravity_compensation_config(
    profile: str,
    hw_yaml: str | None = None,
) -> dict:
    """Load one gravity-compensation profile from the active hardware YAML.

    Profile values override the legacy/default keys directly under
    ``gravity_compensation``. Hardware YAML files without ``profiles`` remain
    compatible and return their legacy/default gravity-compensation mapping.
    """
    hw_path = _resolve_hw_cfg_path(hw_yaml)
    with open(hw_path, "r") as f:
        data = yaml.safe_load(f) or {}

    gravity_cfg = data.get("gravity_compensation", {}) or {}
    if not isinstance(gravity_cfg, dict):
        raise TypeError("gravity_compensation must be a mapping")

    profiles = gravity_cfg.get("profiles", {}) or {}
    if not isinstance(profiles, dict):
        raise TypeError("gravity_compensation.profiles must be a mapping")

    if not profiles:
        return {
            key: value
            for key, value in gravity_cfg.items()
            if key != "profiles"
        }
    if profile not in profiles:
        available = ", ".join(sorted(str(name) for name in profiles))
        raise KeyError(
            f"Unknown gravity-compensation profile {profile!r}; "
            f"available: {available}"
        )

    profile_cfg = profiles[profile]
    if not isinstance(profile_cfg, dict):
        raise TypeError(
            f"gravity_compensation.profiles.{profile} must be a mapping"
        )

    merged = {
        key: value
        for key, value in gravity_cfg.items()
        if key != "profiles"
    }
    merged.update(profile_cfg)
    return merged


# --------------------------------------------------------------------------
# NoOpGroup — 无执行器时的空操作桩
# --------------------------------------------------------------------------

class NoOpGroup:
    """当配置中不存在 gripper 组时的空实现。

    所有属性和方法与 JointGroup 接口兼容，但不对电机发送任何指令，
    方便用户代码在有/无夹爪时共用同一套逻辑，无需条件判断。
    """

    name: str = "gripper"
    _mode: str = "mit"

    @property
    def num_joints(self) -> int:
        return 0

    @property
    def joint_names(self) -> List[str]:
        return []

    @property
    def mode(self) -> str:
        return "mit"

    def enable(self) -> None:
        pass

    def disable(self) -> None:
        pass

    def mode_mit(self, kp=None, kd=None) -> bool:
        self._mode = "mit"
        return True

    def mode_pos_vel(self, vlim=None) -> bool:
        self._mode = "pos_vel"
        return True

    def mode_vel(self) -> bool:
        self._mode = "vel"
        return True

    def send_mit(self, pos, vel=None, kp=None, kd=None, tau=None) -> None:
        pass

    def send_pos_vel(self, pos, vlim=None) -> None:
        pass

    def send_vel(self, vel) -> None:
        pass

    def get_positions(self) -> np.ndarray:
        return np.array([], dtype=np.float64)

    def get_velocities(self) -> np.ndarray:
        return np.array([], dtype=np.float64)

    def __repr__(self) -> str:
        return "NoOpGroup(gripper, no actuator)"


# --------------------------------------------------------------------------
# JointGroup — 单组关节控制
# --------------------------------------------------------------------------

class JointGroup:
    """一组关节的独立控制器。

    每组拥有独立的控制模式（MIT / POS_VEL）、PID 参数和电机列表，
    可单独使能、切换模式、发送命令。

    由 RebotArm 通过 __getattr__ 代理访问，例如 arm.arm / arm.gripper。
    组内关节数量、顺序由配置决定。
    """

    def __init__(
        self,
        name: str,
        joint_names: List[str],
        all_joints: List[JointCfg],
        motor_map: Dict[str, any],
        ctrl_map: Dict[str, Controller],
        bus_lock: Optional[threading.RLock] = None,
        on_comm_error: Optional[Callable[[str, BaseException], None]] = None,
        state_timestamps: Optional[Dict[str, float]] = None,
    ) -> None:
        self.name = name
        self._jn: List[str] = joint_names
        self._jcfgs: List[JointCfg] = [
            next(j for j in all_joints if j.name == n) for n in joint_names
        ]
        self._mm: Dict[str, any] = motor_map
        self._cm: Dict[str, Controller] = ctrl_map
        self._bus_lock: threading.RLock = bus_lock if bus_lock is not None else threading.RLock()
        self._on_comm_error = on_comm_error
        self._state_timestamps: Dict[str, float] = state_timestamps if state_timestamps is not None else {}
        self._mode: str = "mit"
        self._mit_kp: np.ndarray = np.array([j.kp for j in self._jcfgs], dtype=np.float64)
        self._mit_kd: np.ndarray = np.array([j.kd for j in self._jcfgs], dtype=np.float64)
        self._pv_vlim: np.ndarray = np.array([j.vlim for j in self._jcfgs], dtype=np.float64)

    def _record_comm_error(self, context: str, exc: BaseException) -> None:
        if self._on_comm_error is not None:
            self._on_comm_error(context, exc)

    # ── 属性 ────────────────────────────────────────────────────────────

    @property
    def num_joints(self) -> int:
        return len(self._jn)

    @property
    def joint_names(self) -> List[str]:
        return list(self._jn)

    @property
    def mode(self) -> str:
        return self._mode

    # ── 使能 / 失能 ────────────────────────────────────────────────────

    def enable(self) -> None:
        by_vendor: Dict[str, List[str]] = {}
        for jc in self._jcfgs:
            by_vendor.setdefault(jc.vendor, []).append(jc.name)
        for vendor in by_vendor:
            try:
                self._cm[vendor].enable_all()
            except CallError as e:
                print(f"[{self.name}/enable] {e}")
            time.sleep(0.05)

    def disable(self) -> None:
        by_vendor: Dict[str, List[str]] = {}
        for jc in self._jcfgs:
            by_vendor.setdefault(jc.vendor, []).append(jc.name)
        for vendor in by_vendor:
            try:
                self._cm[vendor].disable_all()
            except CallError as e:
                print(f"[{self.name}/disable] {e}")
            time.sleep(0.05)

    # ── 模式切换 ────────────────────────────────────────────────────────

    def _write_pv_params(self, jc: JointCfg) -> None:
        m = self._mm[jc.name]
        try:
            if jc.vendor == "robstride":
                m.robstride_write_param_f32(0x7017, jc.vlim)
                time.sleep(0.01)
                m.robstride_write_param_f32(0x701F, jc.vel_kp)
                time.sleep(0.01)
                m.robstride_write_param_f32(0x7020, jc.vel_ki)
                time.sleep(0.01)
                m.robstride_write_param_f32(0x701E, jc.pos_kp)
            elif jc.vendor == "damiao":
                m.write_register_f32(25, jc.vel_kp)
                m.write_register_f32(26, jc.vel_ki)
                m.write_register_f32(27, jc.pos_kp)
                m.write_register_f32(28, jc.pos_ki)
            time.sleep(0.02)
        except Exception as e:
            print(f"[{self.name}/pv_params/{jc.name}] {e}")

    def mode_mit(
        self,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
    ) -> bool:
        self._mode = "mit"
        if kp is not None:
            self._mit_kp = np.asarray(kp, dtype=np.float64).reshape(-1)
        if kd is not None:
            self._mit_kd = np.asarray(kd, dtype=np.float64).reshape(-1)
        ok = True
        for jc in self._jcfgs:
            try:
                self._mm[jc.name].ensure_mode(Mode.MIT, 1000)
            except CallError as e:
                print(f"[{self.name}/mode_mit/{jc.name}] {e}")
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        return ok

    def mode_pos_vel(
        self,
        vlim: Optional[np.ndarray] = None,
    ) -> bool:
        self._mode = "pos_vel"
        if vlim is not None:
            self._pv_vlim = np.asarray(vlim, dtype=np.float64).reshape(-1)
        ok = True
        for jc in self._jcfgs:
            self._write_pv_params(jc)
            try:
                self._mm[jc.name].ensure_mode(Mode.POS_VEL, 1000)
            except CallError as e:
                print(f"[{self.name}/mode_pos_vel/{jc.name}] {e}")
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        return ok

    def mode_vel(self) -> bool:
        self._mode = "vel"
        ok = True
        for jc in self._jcfgs:
            try:
                self._mm[jc.name].ensure_mode(Mode.VEL, 1000)
            except CallError as e:
                print(f"[{self.name}/mode_vel/{jc.name}] {e}")
                ok = False
            time.sleep(0.05)
        time.sleep(0.2)
        return ok

    # ── MIT 发送 ────────────────────────────────────────────────────────

    def send_mit(
        self,
        pos: np.ndarray,
        vel: Optional[np.ndarray] = None,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
        tau: Optional[np.ndarray] = None,
    ) -> None:
        n = self.num_joints
        pos = np.asarray(pos, dtype=np.float64).reshape(-1)
        if vel is None:
            vel = np.zeros(n)
        if tau is None:
            tau = np.zeros(n)
        if kp is None:
            kp = self._mit_kp
        if kd is None:
            kd = self._mit_kd

        with self._bus_lock:
            for i, jc in enumerate(self._jcfgs):
                try:
                    self._mm[jc.name].send_mit(
                        float(pos[i]),
                        float(vel[i]),
                        float(kp[i]),
                        float(kd[i]),
                        float(tau[i]),
                    )
                except CallError as exc:
                    self._record_comm_error(f"send_mit:{jc.name}", exc)

    # ── POS_VEL 发送 ───────────────────────────────────────────────────

    def send_pos_vel(
        self,
        pos: np.ndarray,
        vlim: Optional[np.ndarray] = None,
    ) -> None:
        pos = np.asarray(pos, dtype=np.float64).reshape(-1)
        if vlim is None:
            vlim = self._pv_vlim
        vlim = np.asarray(vlim, dtype=np.float64).reshape(-1)
        with self._bus_lock:
            for i in range(min(len(pos), len(vlim))):
                jc = self._jcfgs[i]
                try:
                    self._mm[jc.name].send_pos_vel(
                        float(pos[i]),
                        float(vlim[i]),
                    )
                except CallError as exc:
                    self._record_comm_error(f"send_pos_vel:{jc.name}", exc)

    # ── VEL 发送 ───────────────────────────────────────────────────────

    def send_vel(self, vel: np.ndarray) -> None:
        vel = np.asarray(vel, dtype=np.float64).reshape(-1)
        with self._bus_lock:
            for i in range(min(len(vel), self.num_joints)):
                jc = self._jcfgs[i]
                try:
                    self._mm[jc.name].send_vel(float(vel[i]))
                except CallError as exc:
                    self._record_comm_error(f"send_vel:{jc.name}", exc)

    # ── 状态读取 ───────────────────────────────────────────────────────

    def _poll_feedback(self) -> None:
        """仅处理 CAN 接收队列中的反馈帧（快速，无总线发送）。"""
        seen: set[str] = set()
        with self._bus_lock:
            for jc in self._jcfgs:
                if jc.vendor not in seen:
                    seen.add(jc.vendor)
                    try:
                        self._cm[jc.vendor].poll_feedback_once()
                    except Exception as exc:
                        self._record_comm_error(f"poll_feedback:{jc.vendor}", exc)

    def _request_feedback(self) -> None:
        """发送显式反馈请求帧 + 处理接收队列（慢，有总线发送）。"""
        with self._bus_lock:
            for jc in self._jcfgs:
                try:
                    self._mm[jc.name].request_feedback()
                except Exception as exc:
                    self._record_comm_error(f"request_feedback:{jc.name}", exc)
            self._poll_feedback()

    def get_positions(
        self,
        request_feedback: bool = True,
        *,
        allow_missing: bool = False,
    ) -> np.ndarray:
        if request_feedback:
            self._request_feedback()
        else:
            self._poll_feedback()

        now = time.monotonic()
        out: list[float] = []
        missing: list[str] = []
        with self._bus_lock:
            for jc in self._jcfgs:
                m = self._mm[jc.name]
                st = m.get_state()
                if st is not None and np.isfinite(st.pos):
                    self._state_timestamps[jc.name] = now
                    out.append(float(st.pos))
                    continue
                if jc.vendor == "robstride":
                    try:
                        val = float(m.robstride_get_param_f32(0x7019))
                        if np.isfinite(val):
                            self._state_timestamps[jc.name] = now
                            out.append(val)
                            continue
                    except CallError as exc:
                        self._record_comm_error(f"sdo_pos:{jc.name}", exc)
                missing.append(jc.name)
                out.append(0.0)
        if missing and not allow_missing:
            raise RuntimeError(f"缺少有效电机位置反馈：{missing}（拒绝静默归零）")
        return np.array(out, dtype=np.float64)

    def get_velocities(
        self,
        request_feedback: bool = True,
        *,
        allow_missing: bool = False,
    ) -> np.ndarray:
        if request_feedback:
            self._request_feedback()
        else:
            self._poll_feedback()
        now = time.monotonic()
        out: list[float] = []
        missing: list[str] = []
        with self._bus_lock:
            for jc in self._jcfgs:
                st = self._mm[jc.name].get_state()
                if st is not None and np.isfinite(st.vel):
                    self._state_timestamps[jc.name] = now
                    out.append(float(st.vel))
                else:
                    missing.append(jc.name)
                    out.append(0.0)
        if missing and not allow_missing:
            raise RuntimeError(f"缺少有效电机速度反馈：{missing}（拒绝静默归零）")
        return np.array(out, dtype=np.float64)

    def __repr__(self) -> str:
        return f"JointGroup({self.name!r}, joints={self.num_joints}, mode={self._mode})"


# --------------------------------------------------------------------------
# RebotArm — 分组控制器容器
# --------------------------------------------------------------------------

class RebotArm:
    """reBotArm 分组控制系统。

    持有多个 JointGroup，每组独立控制模式，独立发送命令，
    在同一个控制循环中按组顺序同步发送，防止总线争用。

    按组访问（通过 __getattr__）::

        arm.arm       # 机械臂关节组
        arm.gripper   # 夹爪关节组（如果有）

    也可以通过 groups 字典::

        arm.groups["arm"]
        arm.groups["gripper"]

    手动添加组::

        arm.add_group("custom", ["joint1", "joint2"])
    """

    def __init__(self, hw_yaml: str | None = None, channel: str | None = None) -> None:
        self._hw_yaml = _resolve_hw_cfg_path(hw_yaml).name
        cfg = load_cfg(hw_yaml)

        self._name: str = cfg["name"]
        env_channel = os.environ.get("REBOTARM_CHANNEL", "").strip()
        self._channel: str = channel or env_channel or cfg["channel"]
        self._rate: float = cfg["rate"]
        self._all_joints: List[JointCfg] = cfg["joints"]
        self._groups_def: dict = cfg["groups"]
        self._arm_control_mode: str = cfg.get("arm_control_mode", "posvel")

        self._ctrl_map: Dict[str, Controller] = {}
        self._motor_map: Dict[str, any] = {}
        self._groups: Dict[str, JointGroup] = {}
        self._bus_lock = threading.RLock()
        self._state_timestamps: Dict[str, float] = {}
        self._comm_error_count: int = 0
        self._last_comm_error: Optional[str] = None
        self._loop_error: Optional[BaseException] = None

        self._running = False
        self._ctrl_thread: Optional[threading.Thread] = None
        self._ctrl_fn: Optional[Callable] = None
        self._ctrl_rate: float = self._rate
        self._connected: bool = False

        self._build_groups()

    def _record_comm_error(self, context: str, exc: BaseException) -> None:
        self._comm_error_count += 1
        self._last_comm_error = f"{context}: {type(exc).__name__}: {exc}"

    @property
    def comm_error_count(self) -> int:
        return self._comm_error_count

    @property
    def last_comm_error(self) -> Optional[str]:
        return self._last_comm_error

    @property
    def last_loop_error(self) -> Optional[BaseException]:
        return self._loop_error

    def last_feedback_age_s(self, joint_names: Optional[List[str]] = None) -> Optional[float]:
        """Return max age (seconds) since last valid host feedback across joints, or None if unseen."""
        names = [j.name for j in self._all_joints] if joint_names is None else list(joint_names)
        if not names:
            return None
        now = time.monotonic()
        ages: list[float] = []
        with self._bus_lock:
            for name in names:
                ts = self._state_timestamps.get(name)
                if ts is None:
                    return None
                ages.append(max(0.0, now - ts))
        return max(ages)

    def connect(self) -> None:
        """连接总线、注册电机。模式切换需在 connect 后调用。"""
        with self._bus_lock:
            if self._connected:
                return
            self._setup_motors()
            self._connected = True

    def _make_controller(self, vendor: str) -> Controller:
        resolved = os.path.realpath(self._channel)
        if self._channel.startswith("/dev/tty") or resolved.startswith("/dev/tty") or self._channel.startswith("/dev/serial/"):
            return Controller.from_dm_serial(self._channel, 921600)
        return Controller(self._channel)

    def _setup_motors(self) -> None:
        for jc in self._all_joints:
            vendor = jc.vendor
            if vendor not in self._ctrl_map:
                self._ctrl_map[vendor] = self._make_controller(vendor)
            ctrl = self._ctrl_map[vendor]

            if vendor == "damiao":
                mot = ctrl.add_damiao_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "robstride":
                mot = ctrl.add_robstride_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "myactuator":
                mot = ctrl.add_myactuator_motor(jc.motor_id, jc.feedback_id, jc.model)
            elif vendor == "hightorque":
                mot = ctrl.add_hightorque_motor(jc.motor_id, jc.feedback_id, jc.model)
            else:
                raise ValueError(f"Unsupported vendor: {vendor}")

            self._motor_map[jc.name] = mot

    def _build_groups(self) -> None:
        for gname, gdef in self._groups_def.items():
            joints_def = gdef.get("joints", [])
            existing = self._groups.get(gname)
            if isinstance(existing, JointGroup):
                existing._mm = self._motor_map
                existing._cm = self._ctrl_map
                existing._bus_lock = self._bus_lock
                existing._on_comm_error = self._record_comm_error
                existing._state_timestamps = self._state_timestamps
                continue
            g = JointGroup(
                name=gname,
                joint_names=joints_def,
                all_joints=self._all_joints,
                motor_map=self._motor_map,
                ctrl_map=self._ctrl_map,
                bus_lock=self._bus_lock,
                on_comm_error=self._record_comm_error,
                state_timestamps=self._state_timestamps,
            )
            self._groups[gname] = g
        if "gripper" not in self._groups:
            self._groups["gripper"] = NoOpGroup()

    # ── 属性 ────────────────────────────────────────────────────────────

    @property
    def num_joints(self) -> int:
        return len(self._all_joints)

    @property
    def joint_names(self) -> List[str]:
        return [j.name for j in self._all_joints]

    @property
    def groups(self) -> Dict[str, JointGroup]:
        return self._groups

    @property
    def control_loop_active(self) -> bool:
        t = getattr(self, "_ctrl_thread", None)
        return t is not None and t.is_alive()

    @property
    def rate(self) -> float:
        return self._ctrl_rate

    @property
    def has_gripper(self) -> bool:
        return not isinstance(self._groups.get("gripper", None), NoOpGroup)

    @property
    def arm_control_mode(self) -> str:
        """从硬件配置文件读取的默认 arm 控制模式（"mit" 或 "posvel"）。"""
        return self._arm_control_mode

    @property
    def hardware_yaml(self) -> str:
        return self._hw_yaml

    def __getattr__(self, name: str) -> any:
        if name.startswith("_"):
            raise AttributeError(name)
        if name in self._groups:
            return self._groups[name]
        raise AttributeError(name)

    # ── 手动添加组 ────────────────────────────────────────────────────

    def add_group(self, name: str, joint_names: List[str]) -> JointGroup:
        if name in self._groups:
            raise ValueError(f"组 {name!r} 已存在")
        g = JointGroup(
            name=name,
            joint_names=joint_names,
            all_joints=self._all_joints,
            motor_map=self._motor_map,
            ctrl_map=self._ctrl_map,
            bus_lock=self._bus_lock,
            on_comm_error=self._record_comm_error,
            state_timestamps=self._state_timestamps,
        )
        self._groups[name] = g
        return g

    # ── 全局使能 / 失能 ────────────────────────────────────────────────

    def enable_all(self) -> None:
        for g in self._groups.values():
            g.enable()

    def disable_all(self) -> None:
        for g in self._groups.values():
            g.disable()

    # ── 零点 ────────────────────────────────────────────────────────────

    def set_zero(self, poll_max: int = 200, poll_interval: float = 0.05) -> None:
        self.disable_all()
        time.sleep(0.3)
        for jc in self._all_joints:
            for _ in range(poll_max):
                for m in self._motor_map.values():
                    try:
                        m.request_feedback()
                    except Exception:
                        pass
                for ctrl in self._ctrl_map.values():
                    try:
                        ctrl.poll_feedback_once()
                    except Exception:
                        pass
                st = self._motor_map[jc.name].get_state()
                if st is not None and st.status_code == 0:
                    break
                time.sleep(poll_interval)
            try:
                self._motor_map[jc.name].set_zero_position()
            except CallError as e:
                print(f"[set_zero] {jc.name}: {e}")
            time.sleep(0.1)

    # ── 全局状态读取 ───────────────────────────────────────────────────

    def get_state(
        self,
        request_feedback: bool = True,
        *,
        allow_missing: bool = False,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos, vel, torq = [], [], []
        missing: list[str] = []
        now = time.monotonic()
        with self._bus_lock:
            if request_feedback:
                for name, m in self._motor_map.items():
                    try:
                        m.request_feedback()
                    except Exception as exc:
                        self._record_comm_error(f"request_feedback:{name}", exc)
            for vendor, ctrl in self._ctrl_map.items():
                try:
                    ctrl.poll_feedback_once()
                except Exception as exc:
                    self._record_comm_error(f"poll_feedback:{vendor}", exc)
            for jc in self._all_joints:
                m = self._motor_map.get(jc.name)
                st = None if m is None else m.get_state()
                if st is not None and np.isfinite([st.pos, st.vel, st.torq]).all():
                    self._state_timestamps[jc.name] = now
                    pos.append(float(st.pos))
                    vel.append(float(st.vel))
                    torq.append(float(st.torq))
                else:
                    missing.append(jc.name)
                    pos.append(0.0)
                    vel.append(0.0)
                    torq.append(0.0)
        if missing and not allow_missing:
            raise RuntimeError(f"缺少有效电机反馈：{missing}（拒绝静默归零）")
        return (
            np.array(pos, dtype=np.float64),
            np.array(vel, dtype=np.float64),
            np.array(torq, dtype=np.float64),
        )

    def get_positions(self) -> np.ndarray:
        return self.get_state()[0]

    def get_velocities(self) -> np.ndarray:
        return self.get_state()[1]

    def get_torques(self) -> np.ndarray:
        return self.get_state()[2]

    # ── 生命周期 ────────────────────────────────────────────────────────

    def disconnect(self) -> None:
        if not self._connected and not self._ctrl_map and not self._motor_map:
            return
        self.stop_control_loop()
        with self._bus_lock:
            try:
                self.disable_all()
            except Exception as exc:
                self._record_comm_error("disconnect:disable_all", exc)
            time.sleep(0.5)
            for vendor, ctrl in list(self._ctrl_map.items()):
                try:
                    ctrl.shutdown()
                except Exception as exc:
                    self._record_comm_error(f"disconnect:shutdown:{vendor}", exc)
                time.sleep(0.1)
            for name, motor in list(self._motor_map.items()):
                close_fn = getattr(motor, "close", None)
                if close_fn is not None:
                    try:
                        close_fn()
                    except Exception as exc:
                        self._record_comm_error(f"disconnect:motor_close:{name}", exc)
            for vendor, ctrl in list(self._ctrl_map.items()):
                try:
                    ctrl.close()
                except Exception as exc:
                    self._record_comm_error(f"disconnect:ctrl_close:{vendor}", exc)
            self._ctrl_map.clear()
            self._motor_map.clear()
            self._state_timestamps.clear()
            self._connected = False

    def estop(self) -> None:
        self.stop_control_loop()
        with self._bus_lock:
            self.disable_all()

    def reconnect(
        self,
        init_delay: float = 1.0,
        post_setup_delay: float = 0.5,
    ) -> None:
        self.disconnect()
        time.sleep(init_delay)
        with self._bus_lock:
            self._setup_motors()
            self._build_groups()
            self._connected = True
        time.sleep(post_setup_delay)
        print("[reconnect] 控制器和电机已重新初始化")

    # ── 控制循环 ────────────────────────────────────────────────────────

    def start_control_loop(
        self,
        control_fn: Callable[["RebotArm", float], None],
        rate: Optional[float] = None,
    ) -> None:
        if self.control_loop_active:
            raise RuntimeError("控制循环已在运行，请先调用 stop_control_loop()")
        self._loop_error = None
        self._running = True
        self._ctrl_rate = rate if rate is not None else self._rate
        self._ctrl_fn = control_fn
        self._ctrl_thread = threading.Thread(
            target=self._control_loop_impl,
            name="rebotarm-control-loop",
            daemon=True,
        )
        self._ctrl_thread.start()

    def _control_loop_impl(self) -> None:
        dt = 1.0 / self._ctrl_rate
        try:
            while self._running:
                t0 = time.perf_counter()
                try:
                    self._ctrl_fn(self, dt)
                except Exception as exc:
                    self._loop_error = exc
                    if self._running:
                        raise
                elapsed = time.perf_counter() - t0
                sleep_time = dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
        finally:
            self._running = False

    def stop_control_loop(self) -> None:
        self._running = False
        t = getattr(self, "_ctrl_thread", None)
        if t is not None and t.is_alive():
            t.join(timeout=5.0)

    # ── 上下文管理器 ───────────────────────────────────────────────────────

    def __enter__(self) -> "RebotArm":
        return self

    def __exit__(self, *args) -> None:
        self.disconnect()

    def __repr__(self) -> str:
        gs = ", ".join(f"{k}({g.num_joints}j)" for k, g in self._groups.items())
        return f"RebotArm({self._name!r}, [{gs}], rate={self._ctrl_rate}Hz)"
