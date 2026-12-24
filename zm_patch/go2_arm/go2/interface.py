"""Unitree GO2 quadruped state & locomotion interface contract.

Concrete implementations (Unitree SDK2 Python / CycloneDDS / ROS 2 / Mock)
should implement `Go2BaseInterface` so arm skills and coordinators stay
decoupled from transport details.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, Tuple


@dataclass(frozen=True)
class Go2BaseState:
    """Snapshot of GO2 torso pose, velocity, and stance stability."""

    timestamp_monotonic_s: float
    rpy_rad: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    linear_vel_mps: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw_rate_rad_s: float = 0.0
    body_height_m: float = 0.33
    standing_still: bool = True


class Go2BaseInterface(Protocol):
    def get_state(self) -> Go2BaseState:
        ...

    def is_settled(
        self,
        max_lin_vel_mps: float = 0.03,
        max_yaw_rate_rad_s: float = 0.05,
        max_age_s: float = 0.2,
    ) -> bool:
        ...

    def set_body_pose(self, roll_rad: float = 0.0, pitch_rad: float = 0.0, height_delta_m: float = 0.0) -> bool:
        ...

    def move_relative(self, dx_m: float, dy_m: float, dyaw_rad: float, timeout_s: float = 10.0) -> bool:
        ...

    def stop(self) -> None:
        ...
