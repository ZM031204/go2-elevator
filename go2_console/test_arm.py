import json
import socket
import tempfile
import threading
import time
import unittest

from host import arm_success, serve_arm_requests


class ArmTests(unittest.TestCase):
    success = dict(status='SUCCESS', mode='ELEVATOR_CALL_EXECUTE', direction='DOWN',
                   press_stage='contact', homed=True, motors_locked=True)

    def test_success(self):
        self.assertTrue(arm_success(0, json.dumps(self.success)))
        stance = dict(enabled=True, locked=True, unlocked=True)
        self.assertTrue(arm_success(0, json.dumps(dict(self.success, dog_stance=stance))))
        # V5.4: best-effort StopMove warning is acceptable when StandUp lock & BalanceStand unlock succeeded.
        stance_warn = dict(enabled=True, locked=True, unlocked=True,
                           stop_move_warning='StopMove timed out; proceeded to StandUp')
        self.assertTrue(arm_success(0, json.dumps(dict(self.success, dog_stance=stance_warn))))
        floor_ok = dict(status='SUCCESS', mode='ELEVATOR_FLOOR_EXECUTE', floor='3',
                        press_stage='contact', homed=True, motors_locked=True, dog_stance=stance)
        self.assertTrue(arm_success(0, json.dumps(floor_ok), mode='ELEVATOR_FLOOR_EXECUTE'))

    def test_fail_closed(self):
        for key, value in [('status', 'NOT_FOUND'), ('mode', 'ELEVATOR_CALL_SIMULATE'),
                           ('direction', 'UP'), ('press_stage', 'approach'), ('homed', False),
                           ('motors_locked', False), ('dog_unlock_error', 'failed'),
                           ('dog_stance', dict(enabled=True, locked=True, unlocked=False))]:
            self.assertFalse(arm_success(0, json.dumps(dict(self.success, **{key: value}))))
        self.assertFalse(arm_success(1, json.dumps(self.success)))
        for bad in ['[]', '{}', 'not json', 'null']:
            self.assertFalse(arm_success(0, bad))

    def test_serve_arm_requests_handles_call_and_floor(self):
        """Regression test for V5.3 host.py:262 break bug that broke inside-cabin Floor 3 call."""
        seen = []

        class FakeProc:
            def __init__(self):
                self.done = False

            def poll(self):
                return 0 if self.done else None

            def wait(self):
                return 0

        proc = FakeProc()
        with tempfile.TemporaryDirectory(prefix='go2_host_sock_') as tmp:
            sock_path = tmp + '/arm'
            with socket.socket(socket.AF_UNIX) as listener:
                listener.bind(sock_path)
                listener.listen(2)

                def client():
                    replies = []
                    for code in (b'D', b'F'):
                        with socket.socket(socket.AF_UNIX) as cli:
                            cli.settimeout(3)
                            cli.connect(sock_path)
                            cli.sendall(code)
                            replies.append(cli.recv(1))
                    seen.append(('replies', replies))
                    proc.done = True

                worker = threading.Thread(target=client, daemon=True)
                worker.start()

                def handler(req, _link):
                    seen.append(('req', req))
                    return True

                rc = serve_arm_requests(listener, proc, handler)
                worker.join(timeout=5)
                self.assertEqual(rc, 0)
                self.assertEqual(seen, [('req', b'D'), ('req', b'F'), ('replies', [b'Y', b'Y'])])
