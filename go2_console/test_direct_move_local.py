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
    n.create_timer(0.02, tick)
    rclpy.spin(n)

if __name__ == '__main__':
    if sys.argv[1:2] == ['--server']:
        server(); raise SystemExit
    sys.path.insert(0, str(HERE))
    from ros_ops import Observer, direct_move
    child = subprocess.Popen([sys.executable, str(__file__), '--server'])
    try:
        config = json.loads((HERE / 'mission.json').read_text())
        config.update(action='/go2_console_test/navigate', odom='/go2_console_test/odom',
                      command_topic='/go2_console_test/cmd')
        rclpy.init(); node = Observer(config)
        end = time.monotonic() + 2
        while time.monotonic() < end and not node.fresh('odom'):
            node.spin(0.05)
        assert node.fresh('odom'), 'no odom'
        r1 = direct_move(node, forward=0.5, left=0.0, speed=0.15)
        assert abs(r1['distance'] - 0.5) < 0.04, r1
        r2 = direct_move(node, forward=0.0, left=0.6, speed=0.12)
        assert abs(r2['distance'] - 0.6) < 0.05, r2
        assert abs(node.odom['x'] - 0.487) < 0.06 and abs(node.odom['y'] - 0.586) < 0.06, node.odom
        print('PASS direct_move forward', r1['distance'], 'left', r2['distance'], 'pos', node.odom['x'], node.odom['y'], flush=True)
        node.destroy_node(); rclpy.shutdown()
    finally:
        child.terminate(); child.wait(timeout=5)
