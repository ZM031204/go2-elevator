"""Offline loopback test of direct_move with a fake odom/cmd_vel bridge."""
import json, math, os, subprocess, sys, time
from pathlib import Path
os.environ['ROS_DOMAIN_ID'] = '221'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['CYCLONEDDS_URI'] = ('<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo'
                                '</NetworkInterfaceAddress><AllowMulticast>true</AllowMulticast>'
                                '</General></Domain></CycloneDDS>')
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

HERE = Path(__file__).resolve().parent

def server():
    rclpy.init()
    n = Node('fake_bridge')
    state = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'cmdt': 0.0, 'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
    pub = n.create_publisher(Odometry, '/go2_console_test/odom', 10)
    body_pub = n.create_publisher(Odometry, '/go2_console_test/body_odom', 10)
    def on_cmd(m):
        state['vx'], state['vy'], state['wz'] = m.linear.x, m.linear.y, m.angular.z
        state['cmdt'] = time.monotonic()
    n.create_subscription(Twist, '/go2_console_test/cmd', on_cmd, 10)
    last = time.monotonic()
    def tick():
        nonlocal last
        now = time.monotonic(); dt = now - last; last = now
        if now - state['cmdt'] > 0.5:
            state['vx'] = state['vy'] = state['wz'] = 0.0
        c, s = math.cos(state['yaw']), math.sin(state['yaw'])
        state['x'] += (c * state['vx'] - s * state['vy']) * dt
        state['y'] += (s * state['vx'] + c * state['vy']) * dt
        state['yaw'] += state['wz'] * dt
        m = Odometry(); m.header.frame_id = 'map'; m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.position.x = state['x']; m.pose.pose.position.y = state['y']
        m.pose.pose.orientation.z = math.sin(state['yaw'] / 2); m.pose.pose.orientation.w = math.cos(state['yaw'] / 2)
        m.twist.twist.linear.x = state['vx']; m.twist.twist.linear.y = state['vy']
        pub.publish(m)
        bm = Odometry(); bm.header.frame_id = 'odom'; bm.header.stamp = m.header.stamp
        bm.pose.pose.position.x = state['x'] + 10.0; bm.pose.pose.position.y = state['y'] - 5.0
        bm.pose.pose.orientation = m.pose.pose.orientation
        bm.twist = m.twist
        body_pub.publish(bm)
    n.create_timer(0.02, tick)
    rclpy.spin(n)

if __name__ == '__main__':
    if sys.argv[1:2] == ['--server']:
        server(); raise SystemExit
    sys.path.insert(0, str(HERE))
    from ros_ops import Observer, direct_move, direct_turn
    child = subprocess.Popen([sys.executable, str(__file__), '--server'])
    try:
        config = json.loads((HERE / 'mission.json').read_text())
        config.update(action='/go2_console_test/navigate', odom='/go2_console_test/odom',
                      body_odom='/go2_console_test/body_odom', command_topic='/go2_console_test/cmd')
        rclpy.init(); node = Observer(config)
        end = time.monotonic() + 2
        while time.monotonic() < end and (not node.fresh('odom') or not node.fresh('body_odom')):
            node.spin(0.05)
        assert node.fresh('odom') and node.fresh('body_odom'), 'no odom'
        r1 = direct_move(node, forward=0.5, left=0.0, speed=0.15)
        assert abs(r1['distance'] - 0.5) < 0.04, r1
        r2 = direct_move(node, forward=0.0, left=0.6, speed=0.12)
        assert abs(r2['distance'] - 0.6) < 0.05, r2
        assert abs(node.odom['x'] - 0.487) < 0.06 and abs(node.odom['y'] - 0.586) < 0.06, node.odom
        # V5.4: turn toward +Y (90 deg), then move straight along corridor heading (+Y) by 0.80 m, then turn right 90 deg.
        t1 = direct_turn(node, math.pi / 2)
        assert abs(t1['error']) < 0.10, t1
        x0, y0 = node.odom['x'], node.odom['y']
        r3 = direct_move(node, forward=0.80, left=0.0, speed=0.18, heading=math.pi / 2)
        assert abs(r3['forward'] - 0.80) < 0.05 and abs(r3['left']) < 0.04, r3
        assert abs((node.odom['x'] - x0)) < 0.05 and abs((node.odom['y'] - y0) - 0.80) < 0.05, node.odom
        # V5.4 corridor recovery: start skewed by +7 deg off heading=pi/2 and verify straight corridor tracking.
        t_skew = direct_turn(node, math.pi / 2 + 0.12, yaw_tol=0.03)
        assert abs(t_skew['error']) < 0.05, t_skew
        x1, y1 = node.odom['x'], node.odom['y']
        r4 = direct_move(node, forward=0.80, left=0.0, speed=0.28, heading=math.pi / 2)
        assert abs(r4['forward'] - 0.80) < 0.05 and abs(r4['left']) < 0.04, r4
        assert abs((node.odom['x'] - x1)) < 0.05 and abs((node.odom['y'] - y1) - 0.80) < 0.05, node.odom
        assert abs(node.odom['yaw'] - math.pi / 2) < 0.06, node.odom
        t2 = direct_turn(node, 0.0, odom_source='body')
        assert abs(t2['error']) < 0.10, t2
        # V5.4 mirror-immune body_odom test: corrupt map odom by +15 m while moving on body_odom!
        node.odom = dict(node.odom, x=99.0, y=-99.0, yaw=-2.5)
        r5 = direct_move(node, forward=0.50, left=0.0, speed=0.45, heading=0.0, odom_source='body')
        assert abs(r5['forward'] - 0.50) < 0.05 and abs(r5['left']) < 0.04, r5
        # V5.5.2: reverse 0.55 m at 0.30 m/s -> turn right 90 deg (yaw_tol=0.05, min_wz>=0.32) -> forward 1.20 m at 0.45 m/s on body_odom.
        t_start = time.monotonic()
        r_back = direct_move(node, forward=-0.55, left=0.0, speed=0.30, heading=0.0, odom_source='body')
        assert abs(r_back['forward'] + 0.55) < 0.05 and abs(r_back['left']) < 0.04, r_back
        t_exit = direct_turn(node, -math.pi / 2, odom_source='body')
        assert abs(t_exit['error']) < 0.06, t_exit
        r_exit = direct_move(node, forward=1.20, left=0.0, speed=0.45, heading=-math.pi / 2, odom_source='body')
        elapsed_exit = time.monotonic() - t_start
        assert abs(r_exit['forward'] - 1.20) < 0.06 and abs(r_exit['left']) < 0.04, r_exit
        assert elapsed_exit < 10.5, f'V5.5.2 exit leg too slow: {elapsed_exit:.2f}s'
        # V5.5.2: verify exit_elevator() uses locked closed-door plane slope + live body_odom yaw to cancel IMU drift.
        from ros_ops import exit_elevator
        seen_headings = []

        def fake_move(n, forward=0.0, left=0.0, speed=0.45, heading=None, lidar_stop_m=None, odom_source='map'):
            seen_headings.append((forward, heading))

        def fake_turn(n, target_yaw, **_kw):
            pass

        def fake_watch_cabin(n, c, require_closed_first=True):
            n.last_cabin_door_plane = (0.08, 0.70)
            # Simulate +6 deg IMU yaw drift while riding elevator (live yaw = -84 deg vs exit_yaw = -90 deg)
            n.body_odom = dict(n.body_odom, yaw=math.radians(-84.0))
            return True

        node.body_odom = dict(node.body_odom, yaw=0.0)
        exit_elevator(node, config, panel_yaw=0.0, odom_source='body',
                      move=fake_move, turn=fake_turn, watch_cabin=fake_watch_cabin)
        assert len(seen_headings) == 2, seen_headings
        expected_exit_h = math.radians(-84.0) - math.atan(0.08)
        assert abs(seen_headings[1][1] - expected_exit_h) < 1e-6, (seen_headings[1][1], expected_exit_h)
        print('PASS direct_move & direct_turn V5.5.2 (map + body_odom + exit + door-normal):',
              round(r1['distance'], 3), round(r4['forward'], 3), round(r5['forward'], 3),
              round(r_back['forward'], 3), round(r_exit['forward'], 3),
              f'turn_err={math.degrees(t_exit["error"]):+.2f}deg {elapsed_exit:.2f}s', flush=True)
        node.destroy_node(); rclpy.shutdown()
    finally:
        child.terminate(); child.wait(timeout=5)
