"""Offline contract tests for the new go2_arm package scaffold."""

from __future__ import annotations

import unittest

from go2_arm import __version__
from go2_arm.go2 import Go2BaseState
from go2_arm.skills import BaseAdjustmentHint, CancellationToken, SkillResult, SkillStatus


class Go2ArmScaffoldTests(unittest.TestCase):
    def test_version_present(self) -> None:
        self.assertTrue(isinstance(__version__, str) and len(__version__) > 0)

    def test_cancellation_token_preserves_first_reason(self) -> None:
        token = CancellationToken()
        cb = token.as_callback()
        self.assertFalse(token.is_cancelled)
        self.assertFalse(cb())

        token.cancel("estop")
        token.cancel("timeout")
        self.assertTrue(token.is_cancelled)
        self.assertTrue(cb())
        self.assertEqual(token.reason, "estop")

    def test_skill_result_with_base_hint(self) -> None:
        hint = BaseAdjustmentHint(dx_m=0.15, body_height_delta_m=-0.08, body_pitch_delta_rad=0.15)
        res = SkillResult(
            status=SkillStatus.UNREACHABLE,
            message="Target below tabletop reach; crouch GO2",
            error_code="IK_LOW_Z",
            base_hint=hint,
        )
        self.assertFalse(res.ok)
        self.assertEqual(res.base_hint.dx_m, 0.15)

        ok_res = SkillResult(status=SkillStatus.SUCCEEDED, message="done")
        self.assertTrue(ok_res.ok)

    def test_go2_base_state_defaults(self) -> None:
        state = Go2BaseState(timestamp_monotonic_s=12.5)
        self.assertTrue(state.standing_still)
        self.assertEqual(state.rpy_rad, (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
