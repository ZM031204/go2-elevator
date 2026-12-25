import copy
import json
import math
from pathlib import Path
import unittest

from policy import CompletionGate, StationaryWindow, validate_config, yaw_of

CONFIG = json.loads((Path(__file__).parent / "mission.json").read_text())


class CompletionTests(unittest.TestCase):
    def setUp(self):
        self.c = copy.deepcopy(CONFIG)
        self.goal = self.c["goals"][0]
        self.gate = CompletionGate(self.c, self.goal)

    def sample(self, t, **changes):
        result = dict(x=self.goal["x"], y=self.goal["y"], yaw=yaw_of(self.goal["quaternion"]),
                      speed=0.0, rx=t, stamp=t, frame="map")
        result.update(changes)
        return result

    def test_success_requires_stopped_window(self):
        self.gate.result(4)
        self.assertFalse(self.gate.observe(self.sample(1), 1, True))
        results = [self.gate.observe(self.sample(1 + n * 0.2), 1 + n * 0.2, True) for n in range(1, 7)]
        self.assertTrue(results[-1])

    def test_abort_cancel_or_no_result_never_advances(self):
        for status in (None, 0, 1, 2, 3, 5, 6):
            self.gate.result(status)
            for n in range(10):
                self.assertFalse(self.gate.observe(self.sample(n + 1), n + 1, True))

    def test_success_at_wrong_position_is_rejected(self):
        self.gate.result(4)
        self.assertFalse(self.gate.observe(self.sample(1, x=0), 1, True))

    def test_wrong_yaw_is_rejected(self):
        self.gate.result(4)
        self.assertFalse(self.gate.observe(self.sample(1, yaw=0), 1, True))

    def test_stale_pose_is_rejected(self):
        self.gate.result(4)
        self.assertFalse(self.gate.observe(self.sample(1), 3, True))

    def test_repeated_timestamps_do_not_accumulate(self):
        self.gate.result(4)
        for n in range(20):
            self.assertFalse(self.gate.observe(self.sample(n * 0.1, stamp=1), n * 0.1, True))

    def test_moving_command_resets_window(self):
        self.gate.result(4)
        self.gate.observe(self.sample(1), 1, True)
        self.assertFalse(self.gate.observe(self.sample(1.1), 1.1, False))
        self.assertEqual(self.gate.samples, [])

    def test_pose_jumps_cannot_be_a_stopped_robot(self):
        self.gate.result(4)
        self.gate.observe(self.sample(1), 1, True)
        self.assertFalse(self.gate.observe(self.sample(1.01, x=self.goal["x"] + .1), 1.01, True))

    def test_invalid_frame_or_nan_cannot_pass(self):
        self.gate.result(4)
        self.assertFalse(self.gate.observe(self.sample(1, frame="odom"), 1, True))
        self.assertFalse(self.gate.observe(self.sample(1, speed=math.nan), 1, True))

    def test_configuration_rejects_nonfinite_limits(self):
        self.c["goal_timeout"] = float("inf")
        with self.assertRaises(ValueError):
            validate_config(self.c)

    def test_configuration_validates_start_pose(self):
        validate_config(self.c)
        bad = copy.deepcopy(self.c)
        bad["start_pose"]["yaw"] = float("nan")
        with self.assertRaises(ValueError):
            validate_config(bad)

    def test_configuration_validates_exit_block(self):
        validate_config(self.c)
        self.assertEqual(self.c["third"]["after_turn_forward_m"], 0.55)
        self.assertEqual(self.c["third"]["turn_right_deg"], 92.0)
        self.assertEqual(self.c["third"]["direct_speed"], 0.45)
        self.assertEqual(self.c["exit"]["back_m"], 0.55)
        self.assertEqual(self.c["exit"]["turn_right_deg"], 90.0)
        self.assertEqual(self.c["exit"]["forward_m"], 2.00)
        bad = copy.deepcopy(self.c)
        bad["exit"]["forward_m"] = -1.0
        with self.assertRaises(ValueError):
            validate_config(bad)

    def test_steady_despite_small_pose_jitter(self):
        gate = StationaryWindow(self.c)
        for i in range(20):
            t = i / 10
            ready = gate.observe(self.sample(t, x=.006 * (-1)**i), t, True)
        self.assertTrue(ready)

    def test_drift_rotation_and_remote_motion(self):
        lin = self.c["linear_speed_limit"]
        ang = self.c["angular_speed_limit"]
        for key, rate in [('x', lin * 1.4), ('yaw', ang * 1.3), ('speed', lin * 2.0)]:
            gate = StationaryWindow(self.c)
            for i in range(30):
                t = i / 10
                self.assertFalse(gate.observe(self.sample(t, **{key: t * rate}), t, True))

    def test_invalid_data_resets_stationary_window(self):
        lin = self.c["linear_speed_limit"]
        for override in (dict(stamp=1), dict(frame='odom'), dict(x=1.), dict(speed=lin + .02), dict(rx=0.)):
            gate = StationaryWindow(self.c, self.goal)
            for i in range(12):
                t = i / 10
                gate.observe(self.sample(t), t, True)
            self.assertFalse(gate.observe(self.sample(1.2, **override), 1.2, True))
            self.assertFalse(gate.samples)
            self.assertFalse(gate.observe(self.sample(1.3), 1.3, False))

    def test_recovery_after_spike_requires_new_window(self):
        lin = self.c["linear_speed_limit"]
        gate = StationaryWindow(self.c, self.goal)
        for i in range(24):
            t = i / 10
            ready = gate.observe(self.sample(t, speed=(lin + .05) if i == 11 else 0.), t, True)
            if 11 <= i < 22:
                self.assertFalse(ready)
        self.assertTrue(ready)


if __name__ == "__main__":
    unittest.main()
