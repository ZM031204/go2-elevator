import json
import unittest

from host import arm_success


class ArmTests(unittest.TestCase):
    success = dict(status='SUCCESS', mode='ELEVATOR_CALL_EXECUTE', direction='DOWN',
                   press_stage='contact', homed=True, motors_locked=True)

    def test_success(self):
        self.assertTrue(arm_success(0, json.dumps(self.success)))
        stance = dict(enabled=True, locked=True, unlocked=True)
        self.assertTrue(arm_success(0, json.dumps(dict(self.success, dog_stance=stance))))

    def test_fail_closed(self):
        for key, value in [('status', 'NOT_FOUND'), ('mode', 'ELEVATOR_CALL_SIMULATE'),
                           ('direction', 'UP'), ('press_stage', 'approach'), ('homed', False),
                           ('motors_locked', False), ('dog_unlock_error', 'failed'),
                           ('dog_stance', dict(enabled=True, locked=True, unlocked=False))]:
            self.assertFalse(arm_success(0, json.dumps(dict(self.success, **{key: value}))))
        self.assertFalse(arm_success(1, json.dumps(self.success)))
        for bad in ['[]', '{}', 'not json', 'null']:
            self.assertFalse(arm_success(0, bad))
