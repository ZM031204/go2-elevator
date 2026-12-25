"""Real ROS Action integration on a localhost-only test domain. No robot API."""
import contextlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

# Set before importing rclpy; do not source the robot DDS interface XML here.
os.environ["ROS_DOMAIN_ID"] = "219"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["CYCLONEDDS_URI"] = ('<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo'
                                 '</NetworkInterfaceAddress><AllowMulticast>true</AllowMulticast>'
                                 '</General></Domain></CycloneDDS>')

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

import ros_ops
from ros_ops import Observer, run_sequence, watch_door
from test_door import scene

HERE = Path(__file__).parent


def server(scenario, report):
    rclpy.init()
    node = Node("fake_navigation_server")
    group = ReentrantCallbackGroup()
    goals = []
    state = [None]
    odom_pub = node.create_publisher(Odometry, "/go2_console_test/odom", 10)
    cmd_pub = node.create_publisher(Twist, "/go2_console_test/cmd", 10)
    lidar_pub = node.create_publisher(PointCloud2, '/livox/lidar', 10)
    scan = PointCloud2()
    scan.header.frame_id = 'livox_frame'
    scan.fields = [PointField(name=k, offset=i * 4, datatype=7, count=1) for i, k in enumerate('xyz')]
    scan.height = 1
    scan.point_step = 12
    closed = scene('closed').tobytes()
    opened = scene('open').tobytes()

    def tick():
        message = Odometry()
        message.header.frame_id = "map"
        message.header.stamp = node.get_clock().now().to_msg()
        if state[0] is not None:
            message.pose.pose = state[0]
        else:
            message.pose.pose.orientation.w = 1.0
        odom_pub.publish(message)
        if scenario != 'stale' or scan.header.stamp.sec == 0:
            scan.header.stamp = message.header.stamp
        scan.data = opened if len(goals) >= 3 else closed
        scan.row_step = len(scan.data)
        scan.width = scan.row_step // scan.point_step
        lidar_pub.publish(scan)

    def accept(goal):
        goals.append([goal.pose.pose.position.x, goal.pose.pose.position.y, time.monotonic()])
        Path(report).write_text(json.dumps(goals))
        return GoalResponse.REJECT if scenario == "reject" else GoalResponse.ACCEPT

    def execute(handle):
        if scenario != 'false_success':
            state[0] = handle.request.pose.pose
        if len(goals) == 2 and scenario == 'offset':
            state[0].position.y -= .192
        if len(goals) == 3 and scenario == 'third_far':
            state[0].position.x += .16
        if scenario == 'timeout' or (len(goals) == 2 and scenario in ('takeover', 'manual_exit', 'cancel_unconfirmed')):
            state[0].position.x += .06
            until = time.monotonic() + 10
            while time.monotonic() < until:
                if handle.is_cancel_requested:
                    cmd_pub.publish(Twist())
                    handle.canceled()
                    return NavigateToPose.Result()
                if scenario == 'cancel_unconfirmed' and time.monotonic() > until - 9:
                    handle.abort()
                    return NavigateToPose.Result()
                time.sleep(.03)
        if (scenario == 'abort' or (scenario == 'second_abort' and len(goals) == 2)
                or (scenario == 'third_abort' and len(goals) == 3)):
            handle.abort()
            return NavigateToPose.Result()
        time.sleep(.2)
        # Match this NX planner: one terminal zero command, no idle heartbeat.
        if not (scenario == 'missing_stop' and len(goals) == 2):
            cmd_pub.publish(Twist())
        handle.succeed()
        return NavigateToPose.Result()

    action = ActionServer(node, NavigateToPose, "/go2_console_test/navigate", execute,
                          goal_callback=accept, cancel_callback=lambda _: (CancelResponse.REJECT
                              if scenario == 'cancel_unconfirmed' else CancelResponse.ACCEPT),
                          callback_group=group)
    node.create_timer(.05, tick, callback_group=group)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    executor.spin()


class TestObserver(Observer):
    def fresh(self, key, seconds=1.5):
        if key in ("lidar", "imu", "obstacles"):
            return True  # These unrelated streams are not needed to test Action sequencing.
        return super().fresh(key, seconds)


def test(scenario):
    config = json.loads((HERE / "mission.json").read_text())
    config.update(action="/go2_console_test/navigate", odom="/go2_console_test/odom",
                  body_odom="/go2_console_test/body_odom",
                  command_topic="/go2_console_test/cmd", settle_seconds=.3, minimum_samples=5,
                  goal_timeout=1.5, verification_timeout=.7)
    config['third'].update(goal_timeout=2., verification_timeout=.7, door_watch_interval=.12)
    config['door']['timeout_seconds'] = .4
    if scenario in ('takeover', 'manual_exit'):
        config['goal_timeout'] = 12.
    else:
        config['goal_timeout'] = 1.5
    with tempfile.TemporaryDirectory(prefix='go2_action_test_') as directory:
        report = str(Path(directory) / 'goals.json')
        log = open(str(Path(directory) / 'server.log'), 'w')
        child = subprocess.Popen([sys.executable, str(__file__), '--server', scenario, report], stdout=log, stderr=log)
        node = None
        try:
            rclpy.init()
            node = TestObserver(config)
            if not node.action.wait_for_server(timeout_sec=8):
                raise RuntimeError('Fixture Action did not start')
            until = time.monotonic() + .7
            while time.monotonic() < until:
                node.spin()
            if scenario == 'interrupt_between_goals':
                node.create_timer(.4, lambda: setattr(node, 'stop_requested', True))
            original_poll = ros_ops.poll_key
            if scenario in ('takeover', 'manual_exit'):
                started = time.monotonic()
                ros_ops.poll_key = lambda: '0' if time.monotonic() - started > .5 else None
            events = []

            def confirm(n, goal, reason, third=False, prompt_text=None):
                assert not n.active_goals() and n.zero_command(False)
                if prompt_text and '3 楼' in prompt_text:
                    events.append('floor_confirm')
                    return True
                events.append('adjust' if third else ('manual' if '接管' in reason else 'auto'))
                return not third and scenario not in ('exit', 'manual_exit')

            def press(n, anchor, floor=False):
                events.append('press_floor' if floor else 'press')
                assert not n.active_goals() and n.zero_command(False)
                if scenario == 'arm_failure':
                    raise RuntimeError('模拟机械臂失败')
                if scenario == 'cancel_arm':
                    n.stop_requested = True

            def move(n, forward=0., left=0., speed=.45, heading=None, lidar_stop_m=None,
                     odom_source='map', stop_as_arrived=False):
                expected_h = ros_ops.corridor_heading(config)
                turn_rad = math.radians(config['third'].get('turn_right_deg', 92.0))
                exit_turn_rad = math.radians(config['exit'].get('turn_right_deg', 90.0))
                right_h = ros_ops.angle_difference(expected_h - turn_rad, 0.0)
                exit_h = ros_ops.angle_difference(right_h - exit_turn_rad, 0.0)
                if 'entry_turn' not in events:
                    events.append('entry_move')
                    assert abs(forward - 1.50) < 1e-6 and abs(left) < 1e-9, (forward, left)
                    assert abs(speed - 0.45) < 1e-6, speed
                    assert heading is not None and abs(heading - expected_h) < 1e-6, (heading, expected_h)
                    assert lidar_stop_m is not None and abs(lidar_stop_m - 0.25) < 1e-6, lidar_stop_m
                elif 'press_floor' not in events:
                    events.append('approach_move')
                    assert abs(forward - 0.55) < 1e-6 and abs(left) < 1e-9, (forward, left)
                    assert abs(speed - 0.28) < 1e-6, speed
                    assert heading is not None and abs(ros_ops.angle_difference(heading, right_h)) < 1e-6, heading
                    assert lidar_stop_m is None, lidar_stop_m
                elif 'exit_turn' not in events:
                    events.append('exit_back')
                    assert abs(forward + 0.55) < 1e-6 and abs(left) < 1e-9, (forward, left)
                    assert abs(speed - 0.30) < 1e-6, speed
                    assert heading is not None and abs(ros_ops.angle_difference(heading, right_h)) < 1e-6, heading
                else:
                    events.append('exit_move')
                    assert abs(forward - 2.00) < 1e-6 and abs(left) < 1e-9, (forward, left)
                    assert abs(speed - 0.45) < 1e-6, speed
                    assert heading is not None and abs(ros_ops.angle_difference(heading, exit_h)) < 1e-6, heading
                    assert lidar_stop_m is not None and abs(lidar_stop_m - 0.30) < 1e-6, lidar_stop_m

            def turn(n, target_yaw, **_kw):
                expected_h = ros_ops.corridor_heading(config)
                turn_rad = math.radians(config['third'].get('turn_right_deg', 92.0))
                exit_turn_rad = math.radians(config['exit'].get('turn_right_deg', 90.0))
                if 'press_floor' not in events:
                    events.append('entry_turn')
                    expected_yaw = ros_ops.angle_difference(expected_h - turn_rad, 0.0)
                    assert abs(ros_ops.angle_difference(target_yaw, expected_yaw)) < 1e-6, (target_yaw, expected_yaw)
                else:
                    events.append('exit_turn')
                    expected_yaw = ros_ops.angle_difference(expected_h - turn_rad - exit_turn_rad, 0.0)
                    assert abs(ros_ops.angle_difference(target_yaw, expected_yaw)) < 1e-6, (target_yaw, expected_yaw)

            def watch_cabin(n, c, require_closed_first=True):
                assert require_closed_first is True
                # Exercise real watch_cabin_door state machine:
                # 1) start-floor still OPEN -> must NOT exit early
                # 2) door closes -> locks reference plane after closed_hold_s
                # 3) arrival floor opens (with 1 UNKNOWN glitch) -> returns True
                c_fast = dict(c)
                c_fast['exit'] = dict(c.get('exit') or {}, door_watch_interval=0.05)
                c_fast['cabin_door'] = dict(c.get('cabin_door') or {}, closed_hold_s=0.12, open_hold_s=0.12)
                seq = [
                    ('OPEN', None), ('OPEN', None),
                    ('CLOSED', (0.02, 1.10)), ('CLOSED', (0.01, 1.12)), ('CLOSED', (0.0, 1.11)), ('CLOSED', (0.01, 1.10)),
                    ('CLOSED', (0.01, 1.10)),
                    ('OPEN', None), ('UNKNOWN', None), ('OPEN', None), ('OPEN', None), ('OPEN', None),
                ]
                idx = [0]
                seen_refs = []

                def fake_reader(_n, monitor=True, reference_plane=None, guard=None):
                    seen_refs.append(reference_plane)
                    item = seq[min(idx[0], len(seq) - 1)]
                    idx[0] += 1
                    return item

                ok = ros_ops.watch_cabin_door(n, c_fast, require_closed_first=True, check_fn=fake_reader)
                assert ok is True
                assert any(r is not None and abs(r[1] - 1.105) < 0.03 for r in seen_refs), seen_refs
                assert idx[0] >= 10, idx[0]  # Did not trigger on initial start-floor OPEN!
                events.append('cabin_watch')
                return True

            def monitor(n, c, anchor):
                events.append('watch')
                if scenario == 'door_entry':
                    return watch_door(n, c, anchor, auto_enter=True, move=move, turn=turn,
                                      confirm=confirm, press=press, watch_cabin=watch_cabin)
                n.create_timer(.75, lambda: setattr(n, 'stop_requested', True))
                return watch_door(n, c, anchor)

            transcript = io.StringIO()
            result = None
            with contextlib.redirect_stdout(transcript):
                try:
                    result = run_sequence(node, config, preflight=False, confirm=confirm, press=press,
                                          watch=monitor)
                except (RuntimeError, TimeoutError) as exc:
                    print(exc)
            ros_ops.poll_key = original_poll
            output = transcript.getvalue()
            goals = json.loads(Path(report).read_text())
            expected = {
                'success': (3, ['auto', 'press', 'watch']),
                'door_entry': (3, ['auto', 'press', 'watch', 'entry_move', 'entry_turn', 'approach_move',
                                   'floor_confirm', 'press_floor', 'exit_back', 'exit_turn', 'cabin_watch', 'exit_move']),
                'takeover': (3, ['manual', 'press', 'watch']),
                'exit': (2, ['auto']), 'manual_exit': (2, ['manual']), 'third_far': (3, ['auto', 'press', 'adjust']),
                'second_abort': (2, []), 'missing_stop': (2, []), 'arm_failure': (2, ['auto', 'press']), 'cancel_arm': (2, ['auto', 'press']),
                'stale': (3, ['auto', 'press', 'watch']), 'offset': (3, ['manual', 'press', 'watch']),
                'cancel_unconfirmed': (2, []), 'third_abort': (3, ['auto', 'press']),
            }.get(scenario, (1, []))
            assert (len(goals), events) == expected, (scenario, goals, events, output)
            if 'watch' in events:
                assert result == 0 and output.count('[计时1]') >= (1 if scenario == 'stale' else 2), output
                assert '[第三点到位]' in output, output
                if scenario != 'door_entry':
                    assert '[门监测] 已停止' in output, output
                assert ('点云时间戳未更新' if scenario == 'stale' else '(OPEN)') in output, output
            else:
                assert '[电梯门]' not in output, output
            if len(goals) == 3:
                dx = goals[2][0] - goals[1][0]
                dy = goals[2][1] - goals[1][1] + (.192 if scenario == 'offset' else 0.)
                if scenario == 'takeover':
                    dx -= .06
                assert abs(math.hypot(dx, dy) - .80) < 1.e-5 and dx < -.79, goals
            if scenario in ('exit', 'manual_exit', 'third_far'):
                assert result == 0, output
            if scenario == 'takeover':
                print(output, flush=True)
            print('PASS', scenario, len(goals), events, flush=True)
        finally:
            if node:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            log.close()


if __name__ == '__main__':
    if sys.argv[1:2] == ['--server']:
        server(sys.argv[2], sys.argv[3])
    else:
        for scenario in ('success', 'door_entry', 'takeover', 'exit', 'manual_exit', 'third_far', 'arm_failure', 'cancel_arm',
                         'offset', 'cancel_unconfirmed', 'stale', 'third_abort', 'second_abort', 'reject', 'abort',
                         'false_success', 'timeout', 'interrupt_between_goals', 'missing_stop'):
            test(scenario)
