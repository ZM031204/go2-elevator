"""Headless, preemptable Skill primitives for arm and quadruped-arm orchestration."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import threading
from typing import Any, Optional, Protocol


class SkillStatus(str, Enum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"
    UNREACHABLE = "unreachable"
    TIMEOUT = "timeout"


class CancellationToken:
    """Thread-safe cancellation signal replacing OpenCV/TTY polling callbacks."""

    def __init__(self) -> None:
        self._event = threading.Event()
        self._reason: str = ""
        self._lock = threading.Lock()

    def cancel(self, reason: str = "cancelled") -> None:
        with self._lock:
            if not self._reason:
                self._reason = reason
            self._event.set()

    @property
    def is_cancelled(self) -> bool:
        return self._event.is_set()

    @property
    def reason(self) -> str:
        with self._lock:
            return self._reason

    def as_callback(self):
        """Compatibility adapter for legacy motion APIs expecting `cancelled() -> bool`."""
        return self._event.is_set


@dataclass
class BaseAdjustmentHint:
    """Suggested GO2 base motion when an arm target is outside single-arm reach."""

    dx_m: float = 0.0
    dy_m: float = 0.0
    dyaw_rad: float = 0.0
    body_height_delta_m: float = 0.0
    body_pitch_delta_rad: float = 0.0


@dataclass
class SkillResult:
    status: SkillStatus
    message: str = ""
    error_code: Optional[str] = None
    data: dict[str, Any] = field(default_factory=dict)
    base_hint: Optional[BaseAdjustmentHint] = None

    @property
    def ok(self) -> bool:
        return self.status is SkillStatus.SUCCEEDED


class BaseSkill(Protocol):
    name: str

    def execute(self, goal: dict[str, Any], token: CancellationToken) -> SkillResult:
        ...
