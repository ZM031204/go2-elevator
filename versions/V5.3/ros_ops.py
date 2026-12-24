#!/usr/bin/env python3
"""ROS checks, owned Action-goal sequencing and bounded direct-motion primitives.

Go2 elevator console V5.3 (2026-12-24).
V5.3: removed 10 s near-goal auto-cancel (normal continuous navigation; press 0
during goal2 to cancel and take over manually); added short closed-loop direct
motion on /cmd_vel; after arm press choose 1=nav to third point or 2=skip nav and
direct left 0.60 m (also press 2 during nav); 4/6 open door rule; door monitor no
longer aborts when remote control repositions the dog; forward 1.20 m after open.
"""
__version__ = "5.3"
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import sys
import termios
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_srvs.srv import Trigger

from door import classify, validate_door, xyz_view
from policy import StationaryWindow, angle_difference, validate_config, yaw_of

HERE = Path(__file__).resolve().parent
LIDAR = '/livox/lidar'


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1000000000 + stamp.nanosec


class Observer(Node):
    def __init__(self, config=None):
        super().__init__("go2_console_check_" + str(__import__("os").getpid()))
        self.config = config or json.loads((HERE / "mission.json").read_text())
        self.last = {}
        self.counts = {}
        self.odom = None
        self.commands = None
        self.map = None
        self.statuses = {}
        self.stop_requested = False
        c = self.config
        self.lidar_stamp = 0
        self.create_subscription(PointCloud2, LIDAR, lambda m: self.touch("lidar", m), qos_profile_sensor_data)
        self.create_subscription(Imu, "/livox/imu", lambda m: self.touch("imu", m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/MY_NAV_POINTS", lambda m: self.touch("obstacles", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, c["odom"], self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, c["command_topic"], self.on_command, 10)
        self.create_subscription(GoalStatusArray, c["action"] + "/_action/status", self.on_status,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, "/GRID_MAP", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionClient(self, NavigateToPose, c["action"])

    def destroy_node(self):
        # Foxy's ActionClient finalizer otherwise accesses an already-dead node.
        if self.action is not None:
            self.action.destroy()
            self.action = None
        return super().destroy_node()

    def touch(self, key, message):
        if key == "lidar":
            if message.width * message.height == 0 or not message.data:
                return
            self.lidar_stamp = max(self.lidar_stamp, stamp_ns(message))
        if key == "obstacles" and not message.header.frame_id:
            return
        if key == "imu":
            values = (message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z,
                      message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z)
            if not all(math.isfinite(x) for x in values):
                return
        self.last[key] = time.monotonic()
        self.counts[key] = self.counts.get(key, 0) + 1

    def on_odom(self, message):
        q = message.pose.pose.orientation
        p = message.pose.pose.position
        v = message.twist.twist.linear
        try:
            yaw = yaw_of([q.x, q.y, q.z, q.w])
        except ValueError:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if not all(math.isfinite(x) for x in (p.x, p.y, v.x, v.y)):
            return
        self.odom = dict(x=p.x, y=p.y, yaw=yaw, speed=math.hypot(v.x, v.y),
                         frame=message.header.frame_id, stamp=stamp, rx=time.monotonic())
        self.touch("odom", message)

    def on_command(self, message):
        self.commands = (message.linear.x, message.linear.y, message.angular.z)
        self.touch("command", message)

    def on_map(self, message):
        if message.info.width and message.info.height and message.info.resolution > 0:
            self.map = message
            self.touch("map", message)

    def on_status(self, message):
        self.statuses = {bytes(s.goal_info.goal_id.uuid): s.status for s in message.status_list}
        self.touch("status", message)

    def spin(self, duration=0.1):
        rclpy.spin_once(self, timeout_sec=duration)

    def fresh(self, key, seconds=1.5):
        return 0 <= time.monotonic() - self.last.get(key, -math.inf) <= seconds

    def zero_command(self, require_fresh=True):
        # V5.3: no /cmd_vel received yet means no motion command is active.
        # Previously a fresh helper process (elevator-continue) failed ensure_idle
        # with "未确认零速度" even after wait_stopped passed.
        if self.commands is None:
            return not require_fresh
        return ((not require_fresh or self.fresh("command", 0.8))
                and all(math.isfinite(v) and abs(v) <= 1e-3 for v in self.commands))

    def active_goals(self, except_id=None):
        return [g for g, status in self.statuses.items() if status in (1, 2, 3) and g != except_id]

    def wait_future(self, future, timeout, interruptible=True):
        end = time.monotonic() + timeout
        while not future.done():
            if interruptible and self.stop_requested:
                raise RuntimeError("Interrupted; canceling owned goal")
            if time.monotonic() >= end:
                raise TimeoutError("ROS response deadline expired")
            self.spin()
        if future.exception():
            raise future.exception()
        return future.result()

    def parameter(self, node, name):
        client = self.create_client(GetParameters, node + "/get_parameters")
        try:
            if not client.wait_for_service(timeout_sec=2):
                raise RuntimeError("Missing parameter service: " + node)
            request = GetParameters.Request(names=[name])
            response = self.wait_future(client.call_async(request), 3)
            value = response.values[0]
            return {1: value.bool_value, 2: value.integer_value, 3: value.double_value,
                    4: value.string_value}.get(value.type)
        finally:
            self.destroy_client(client)

    def infrastructure(self, bridge_required=True, rviz_required=False):
        nodes = self.get_node_names()
        missing = []
        for name in ("lio_localization", "m20_dog_local_planner_v04", "astar_node_v04", "pcl_pass_grid_v04"):
            if nodes.count(name) != 1:
                missing.append(name + " count=" + str(nodes.count(name)))
        if bridge_required and nodes.count("twist_to_go2_bridge") != 1:
            missing.append("velocity bridge")
        if rviz_required and "go2_console_rviz" not in nodes:
            missing.append("RViz")
        for key in ("lidar", "imu"):
            if not self.fresh(key) or self.counts.get(key, 0) < 2:
                missing.append("live " + key)
        if self.map is None:
            missing.append("loaded /GRID_MAP")
        if not self.action.server_is_ready():
            missing.append("/navigate_to_pose Action")
        return missing

    def pose_text(self):
        if not self.odom:
            return '[定位] 未收到 /ODOM'
        p = self.odom
        return ('[定位] {} ({:.3f}, {:.3f}) m，航向 {:.1f} 度，速度 {:.3f} m/s，数据年龄 {:.2f} s'
                .format(p['frame'], p['x'], p['y'], math.degrees(p['yaw']), p['speed'], time.monotonic() - p['rx']))

    def wait_stopped(self, goal=None, limits=None, timeout=8.):
        gate = StationaryWindow(limits or self.config, goal)
        deadline = time.monotonic() + timeout
        last_rx = self.odom['rx'] if self.odom else None
        ready = False
        while time.monotonic() < deadline:
            self.spin(.05)
            now = time.monotonic()
            if self.stop_requested:
                raise RuntimeError('已取消当前任务')
            if self.active_goals():
                raise RuntimeError('检测到其他活动导航目标')
            quiet = self.zero_command(require_fresh=False) or (goal is None and self.commands is None)
            if not quiet:
                raise RuntimeError('停止检查：速度指令非零或缺失，cmd_vel={}'.format(self.commands))
            if not self.fresh('odom', self.config['freshness_seconds']):
                ready = gate.reset('定位断流或过期')
            elif self.odom['rx'] != last_rx:
                last_rx = self.odom['rx']
                ready = gate.observe(self.odom, now, quiet)
            if ready:
                print('[停稳通过] ' + gate.reason + '；' + self.pose_text(), flush=True)
                return gate
        raise TimeoutError('停稳未通过：{}；{}。请松开遥控器，检查点云与地图后执行 ~/go2.sh check。'.format(
            gate.reason, self.pose_text()))

    def mission_preflight(self):
        end = time.monotonic() + 8
        while time.monotonic() < end:
            self.spin()
            if not self.infrastructure() and self.fresh("odom") and self.fresh("obstacles"):
                break
        missing = self.infrastructure()
        for key in ("odom", "obstacles"):
            if not self.fresh(key):
                missing.append("fresh " + key)
        if missing:
            raise RuntimeError("Not ready: " + ", ".join(missing) + ". Set/verify initial pose in RViz first.")
        if self.active_goals():
            raise RuntimeError("Another navigation goal is active. Cancel it first; it will not be preempted.")
        if self.commands is not None and not self.zero_command(require_fresh=False):
            raise RuntimeError('存在非零速度指令：{}'.format(self.commands))
        if self.odom["frame"] != self.config["frame"]:
            raise RuntimeError("ODOM is not in map frame")
        if self.parameter("/twist_to_go2_bridge", "dry_run") is not False:
            raise RuntimeError("Real bridge is not enabled")
        expected = "/ros2_ws/src/nav_bringup/map/office0824/office_0824_grid.yaml"
        if self.parameter("/dog_map_server", "yaml_filename") != expected:
            raise RuntimeError("Unexpected navigation map; old elevator coordinates cannot be assumed valid")
        self.wait_stopped()


def cancel_navigation(node):
    client = node.create_client(Trigger, "/CANCEL_NAV_PLANNER")
    if not client.wait_for_service(timeout_sec=3):
        raise RuntimeError("Cancel service unavailable")
    try:
        response = node.wait_future(client.call_async(Trigger.Request()), 5, interruptible=False)
        if not response.success:
            raise RuntimeError("Cancel rejected: " + response.message)
        print("Cancel accepted: " + response.message, flush=True)
        return response
    finally:
        node.destroy_client(client)


def record_scan(cloud, config, state):
    # Only store the live robot's last eight xyz scans, after the timed section.
    if os.environ.get('ROS_DOMAIN_ID') != '0':
        return
    directory = HERE / 'runtime' / 'door_scans'
    try:
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / ('door_{}.npz'.format(time.time_ns()))
        np.savez(str(path), x=cloud['x'], y=cloud['y'], z=cloud['z'],
                 config=json.dumps(config), state=state)
        for old in sorted(directory.glob('door_[0-9]*.npz'))[:-8]:
            old.unlink(missing_ok=True)
        print('[复盘] ' + path.name, flush=True)
    except OSError as exc:
        print('[提示] 未能保存复盘点云：' + str(exc), flush=True)


def check_door(node, monitor=False, previous=None, guard=None):
    config = node.config
    c = config['door']

    def check_stationary():
        if node.stop_requested:
            raise RuntimeError('已取消电梯门检测')
        if guard:
            guard()

    check_stationary()

    # A new volatile reader excludes the navigation reader's queued messages.
    # MID360 uses its own time base: compare only sensor stamps to one another.
    baseline = node.lidar_stamp
    cloud = received = None
    reason = '未收到新点云'

    def receive(message):
        nonlocal cloud, received, reason
        now = time.monotonic()
        if stamp_ns(message) <= baseline:
            reason = '点云时间戳未更新'
            return
        try:
            cloud = xyz_view(message, c['frame'])
        except ValueError as exc:
            reason = str(exc)
            return
        received = now

    if not monitor:
        print('[雷达] 开始采集 {}，门中心左偏 {:.2f} m。'.format(LIDAR, c['center_left_m']), flush=True)
    started = time.monotonic()
    deadline = started + c['timeout_seconds']
    sub = node.create_subscription(PointCloud2, LIDAR, receive, qos_profile_sensor_data)
    try:
        while received is None:
            left = deadline - time.monotonic()
            if left <= 0:
                break
            node.spin(min(.05, left))
            check_stationary()
        if received is None or received > deadline:
            print('[计时1] 雷达获取超时 {:.3f} ms\n[计时2] 判定未执行\n[电梯门] 无法判断 (UNKNOWN)：{}'.format(
                (time.monotonic() - started) * 1000, reason), flush=True)
            return 'UNKNOWN'
        state, detail = classify(cloud, c)
        finished = time.monotonic()
        check_stationary()
        label = {'OPEN': '已开门', 'CLOSED': '已关门', 'UNKNOWN': '无法判断'}[state]
        print('[计时1] 雷达获取 {:.3f} ms（{} 点）'.format((received - started) * 1000, cloud.size), flush=True)
        print('[计时2] 门状态判断 {:.3f} ms'.format((finished - received) * 1000), flush=True)
        print('[电梯门] {} ({})：{}'.format(label, state, detail), flush=True)
        # Every monitor frame is useful for replaying door transitions. The
        # runtime folder remains bounded, while the host recorder copies new
        # scans out before older entries roll off.
        record_scan(cloud, c, state)
        return state
    finally:
        node.destroy_subscription(sub)


def third_goal(config, pose=None):
    base = config['goals'][1]
    if pose is None:
        pose = dict(x=base['x'], y=base['y'], yaw=yaw_of(base['quaternion']))
    yaw = pose['yaw']
    offset = config['third']['left_offset_m']
    return dict(name='elevator_door_center', x=pose['x'] - math.sin(yaw) * offset,
                y=pose['y'] + math.cos(yaw) * offset, z=base['z'],
                quaternion=[0., 0., math.sin(yaw/2), math.cos(yaw/2)])


def offset_text(goal, pose):
    dx, dy = goal['x'] - pose['x'], goal['y'] - pose['y']
    co, si = math.cos(pose['yaw']), math.sin(pose['yaw'])
    front, left = dx * co + dy * si, -dx * si + dy * co
    yaw = math.degrees(angle_difference(yaw_of(goal['quaternion']), pose['yaw']))
    return ('距目标 {:.3f} m；相对机身：{} {:.3f} m、{} {:.3f} m、{} {:.1f} 度；地图 Δx={:+.3f} Δy={:+.3f} m'
            .format(math.hypot(dx, dy), '前' if front >= 0 else '后', abs(front),
                    '左' if left >= 0 else '右', abs(left), '左转' if yaw >= 0 else '右转', abs(yaw), dx, dy))


def manual_confirm(node, goal, reason, third=False):
    if not sys.stdin.isatty():
        raise RuntimeError('无交互终端，停止任务')
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print(reason, flush=True)
    print('[定位参考] ' + offset_text(goal, node.odom), flush=True)
    text = ('微调至第三点 5 cm 内并停稳，1=复核后监测' if third else
            '核对按钮距离、机械臂工作区和左侧通道，必要时遥控调整并松杆。1=确认到位，按 DOWN 后左移 0.50 m')
    print('[人工核验] ' + text + '；0=结束任务。请输入 0 或 1 并回车：', flush=True)
    while True:
        node.spin(.05)
        if node.stop_requested or node.active_goals():
            raise RuntimeError('已取消或出现其他目标，人工确认作废')
        if not select.select([sys.stdin], [], [], 0)[0]:
            continue
        line = sys.stdin.readline()
        if not line or line.strip() == '0':
            return False
        if line.strip() == '1':
            return True
        print('请输入 0 或 1 并回车。', flush=True)


def ensure_idle(node):
    if node.stop_requested or node.active_goals() or not node.zero_command(require_fresh=False):
        raise RuntimeError('任务取消、存在活动目标或未确认零速度')
    if not node.fresh('odom', node.config['freshness_seconds']) or node.odom['frame'] != node.config['frame']:
        raise RuntimeError('地图定位不可用')


def poll_key():
    """Return one pending non-blocking stdin line, or None when no TTY/input."""
    if not sys.stdin.isatty():
        return None
    if not select.select([sys.stdin], [], [], 0)[0]:
        return None
    line = sys.stdin.readline()
    return line.strip() if line else ''


def direct_move(node, forward=0.0, left=0.0, speed=0.12, timeout=None):
    """Closed-loop bounded straight move on /cmd_vel (bridge) using /ODOM feedback."""
    distance = math.hypot(forward, left)
    if distance <= 1e-6:
        return dict(forward=0.0, left=0.0, distance=0.0)
    if not node.fresh('odom', node.config['freshness_seconds']) or node.odom['frame'] != node.config['frame']:
        raise RuntimeError('地图定位不可用，未执行直接移动')
    if node.active_goals():
        raise RuntimeError('存在活动导航目标，请先取消导航再直接移动')
    if not node.zero_command(require_fresh=False):
        raise RuntimeError('当前速度指令非零，未执行直接移动：{}'.format(node.commands))
    start = dict(node.odom)
    yaw = start['yaw']
    tx = start['x'] + forward * math.cos(yaw) - left * math.sin(yaw)
    ty = start['y'] + forward * math.sin(yaw) + left * math.cos(yaw)
    speed = max(0.05, min(0.30, float(speed)))
    if timeout is None:
        timeout = max(4.0, distance / speed * 2.5 + 3.0)
    pub = node.create_publisher(Twist, node.config['command_topic'], 10)
    stop = Twist()
    moved = False
    try:
        end = time.monotonic() + 2.0
        while pub.get_subscription_count() < 1 and time.monotonic() < end:
            node.spin(0.05)
        if pub.get_subscription_count() < 1:
            raise RuntimeError('{} 无订阅者（速度桥未启动）'.format(node.config['command_topic']))
        print('[直接移动] 开始：{} 前 {:.2f} m、左 {:.2f} m，限速 {:.2f} m/s；'
              '起定位 ({:.3f}, {:.3f}) 航向 {:.1f}°'.format(
                  node.config['command_topic'], forward, left, speed,
                  start['x'], start['y'], math.degrees(yaw)), flush=True)
        deadline = time.monotonic() + timeout
        next_send = 0.0
        while time.monotonic() < deadline:
            if node.stop_requested:
                break
            now = time.monotonic()
            if now >= next_send:
                dx, dy = tx - node.odom['x'], ty - node.odom['y']
                remaining = math.hypot(dx, dy)
                if remaining <= 0.015:
                    break
                ex = math.cos(yaw) * dx + math.sin(yaw) * dy
                ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
                mag = min(speed, max(0.04, remaining * 1.2))
                vx = max(-0.30, min(0.30, ex / remaining * mag))
                vy = max(-0.20, min(0.20, ey / remaining * mag))
                message = Twist()
                message.linear.x = vx
                message.linear.y = vy
                yaw_error = angle_difference(yaw, node.odom['yaw'])
                message.angular.z = max(-0.15, min(0.15, 0.8 * yaw_error))
                pub.publish(message)
                moved = True
                next_send = now + 0.05
            node.spin(0.01)
    finally:
        try:
            for _ in range(8):
                pub.publish(stop)
                node.spin(0.05)
            if moved:
                until = time.monotonic() + 1.5
                while time.monotonic() < until:
                    node.spin(0.05)
                    if node.odom['speed'] <= 0.03 and node.zero_command(require_fresh=False):
                        break
        finally:
            node.destroy_publisher(pub)
    final = dict(node.odom)
    mx, my = final['x'] - start['x'], final['y'] - start['y']
    actual_forward = math.cos(yaw) * mx + math.sin(yaw) * my
    actual_left = -math.sin(yaw) * mx + math.cos(yaw) * my
    print('[直接移动] 结束：计划前 {:.2f} m、左 {:.2f} m；实际前 {:.3f} m、左 {:.3f} m，'
          '位移 {:.3f} m，末速度 {:.3f} m/s'.format(
              forward, left, actual_forward, actual_left, math.hypot(actual_forward, actual_left),
              final['speed']), flush=True)
    return dict(forward=actual_forward, left=actual_left,
                distance=math.hypot(actual_forward, actual_left), speed=final['speed'])


def cancel_active_goal(node):
    """Cancel every active navigation goal through the planner service and settle."""
    cancel_navigation(node)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline and node.active_goals():
        node.spin(0.05)
    node.wait_stopped(timeout=5.0)


def request_arm(node, anchor, floor=False):
    deadline = time.monotonic() + node.config['arm_timeout']
    with socket.socket(socket.AF_UNIX) as link:
        link.settimeout(2)
        link.connect(os.environ['GO2_ARM_SOCKET'])
        ensure_idle(node)
        link.sendall(b'F' if floor else b'D')
        while time.monotonic() < deadline:
            node.spin(.05)
            ensure_idle(node)
            if (math.hypot(node.odom['x'] - anchor['x'], node.odom['y'] - anchor['y']) > .10
                    or abs(angle_difference(node.odom['yaw'], anchor['yaw'])) > .15):
                raise RuntimeError('按键期间底盘位姿发生明显变化，停止后续导航')
            if select.select([link], [], [], 0)[0]:
                if link.recv(1) != b'Y':
                    raise RuntimeError('机械臂按压或回零锁止未确认，禁止第三点导航')
                print('[机械臂] 按压流程成功并回零锁止，未独立验证按钮触发。', flush=True)
                return
        raise TimeoutError('机械臂任务超时，停止后续导航')


def cancel_owned_goal(node, handle, result_future):
    reply = node.wait_future(handle.cancel_goal_async(), 5, interruptible=False)
    final = node.wait_future(result_future, 5, interruptible=False)
    if final.status != 4 and not (reply.return_code == 0 and final.status == 5):
        raise RuntimeError('未确认本目标取消：回复 {}，终态 {}，请现场接管'.format(reply.return_code, final.status))
    print('[导航] 本目标终态={}，检查停车。'.format(final.status), flush=True)
    return final.status


def navigate(node, config, goal, index):
    if node.stop_requested or node.active_goals():
        raise RuntimeError('任务已中止或存在其他目标')
    streams = ('lidar', 'imu', 'odom', 'obstacles')
    if any(not node.fresh(key) for key in streams):
        raise RuntimeError('导航输入已过期，未发送目标')
    request = NavigateToPose.Goal()
    request.pose.header.frame_id = config['frame']
    request.pose.header.stamp = node.get_clock().now().to_msg()
    p = request.pose.pose.position
    p.x, p.y, p.z = float(goal['x']), float(goal['y']), float(goal['z'])
    q = goal['quaternion']
    norm = math.sqrt(sum(v * v for v in q))
    orient = request.pose.pose.orientation
    orient.x, orient.y, orient.z, orient.w = [v / norm for v in q]
    print('Sending goal {}/3: {} ({:.3f}, {:.3f})'.format(index, goal['name'], p.x, p.y), flush=True)
    # Resolve acceptance even on Ctrl+C so the owned goal can be canceled.
    initial_commands = node.counts.get('command', 0)
    handle = node.wait_future(node.action.send_goal_async(request), 8, interruptible=False)
    if not handle.accepted:
        raise RuntimeError('导航目标被拒绝')
    own_id = bytes(handle.goal_id.uuid)
    result = handle.get_result_async()
    deadline = time.monotonic() + config['goal_timeout']
    next_report = 0.
    canceled = False
    node.nav_aborted_key = None
    try:
        while not result.done():
            node.spin(.03)
            now = time.monotonic()
            if node.stop_requested or node.active_goals(except_id=own_id):
                raise RuntimeError('任务取消或出现其他目标')
            if now >= deadline:
                raise TimeoutError('导航点 {} 超时'.format(index))
            for key in streams:
                if not node.fresh(key, 2.):
                    raise RuntimeError('导航数据断流：' + key)
            if result.done():
                break
            if now >= next_report:
                print('Goal {}：{}'.format(index, offset_text(goal, node.odom)), flush=True)
                next_report = now + 3
            # V5.3: 取消 0.10 m / 10 s 自动取消，持续导航直到到达或人工打断。
            pressed = poll_key()
            if index == 2 and pressed == '0':
                print('[人工接管] 收到 0：取消自主导航，停稳后请遥控调整，再按 1 执行按键。', flush=True)
                node.nav_aborted_key = '0'
                canceled = cancel_owned_goal(node, handle, result) == 5
                break
            if index == 3 and pressed == '2':
                print('[第三点] 收到 2：退出导航，停稳后直接写死左移，进入门检测。', flush=True)
                node.nav_aborted_key = '2'
                canceled = cancel_owned_goal(node, handle, result) == 5
                break
    except BaseException:
        if not result.done():
            try:
                cancel_owned_goal(node, handle, result)
            except Exception as exc:
                print('[警告] 未确认取消，请现场检查停车：' + str(exc), flush=True)
        raise
    final = result.result()
    if not canceled and (not final or final.status != 4):
        raise RuntimeError('目标 {} 未成功，终态 {}'.format(index, getattr(final, 'status', None)))
    until = time.monotonic() + 2
    while (own_id in node.active_goals() or not node.zero_command(False)
           or node.counts.get('command', 0) == initial_commands) and time.monotonic() < until:
        node.spin(.05)
    if node.counts.get('command', 0) == initial_commands:
        raise RuntimeError('未收到本次目标的停车指令，请现场检查，不继续执行')
    ensure_idle(node)
    # A terminal Action and physical rest are separate from map accuracy.
    if index == 1:
        node.wait_stopped(goal, limits=config, timeout=config['verification_timeout'])
    else:
        node.wait_stopped()
    ensure_idle(node)
    print('[点{}] {}'.format(index, offset_text(goal, node.odom)), flush=True)
    if not canceled:
        print('CONFIRMED goal {}: Action SUCCEEDED，已停稳。'.format(index), flush=True)
    return not canceled


def in_target(pose, goal, limits):
    return (math.hypot(pose['x'] - goal['x'], pose['y'] - goal['y']) <= limits['xy_tolerance']
            and abs(angle_difference(pose['yaw'], yaw_of(goal['quaternion']))) <= limits['yaw_tolerance'])


def third_choice(node, config):
    """After the arm press: 1 = navigate to third point, 2 = direct left move."""
    if not sys.stdin.isatty():
        raise RuntimeError('无交互终端，停止任务')
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    third = config['third']
    print('[第三点选择] 1=正常导航左移 {:.2f} m（导航中可按 2 退出）；'
          '2=退出导航，直接写死左移 {:.2f} m 后进入门检测。请输入 1 或 2 并回车：'.format(
              third['left_offset_m'], third['fallback_left_m']), flush=True)
    while True:
        node.spin(.05)
        if node.stop_requested:
            raise RuntimeError('已取消当前任务')
        if not select.select([sys.stdin], [], [], 0)[0]:
            continue
        line = sys.stdin.readline()
        if not line:
            raise RuntimeError('输入结束，停止任务')
        value = line.strip()
        if value == '1':
            return 'nav'
        if value == '2':
            return 'direct'
        print('请输入 1 或 2 并回车。', flush=True)


def run_sequence(node, config, preflight=True, confirm=manual_confirm, press=request_arm, watch=None,
                 choose=None, move=None):
    validate_door(config['door'])
    first, second = config['goals']
    if preflight:
        node.mission_preflight()
    navigate(node, config, first, 1)
    success = navigate(node, config, second, 2)
    second_limits = dict(config, xy_tolerance=config.get('goal2_xy_tolerance', config['xy_tolerance']))
    if success and in_target(node.odom, second, second_limits):
        reason = '[第二点] 自主到达，请核验实际按钮位置。'
    else:
        reason = '[人工接管] 自主导航已结束并停稳，请遥控至按钮前。'
    if not confirm(node, second, reason):
        print('[退出] 未按键，未发第三点。', flush=True)
        return 0
    node.wait_stopped()
    ensure_idle(node)
    if any(not node.fresh(k) for k in ('imu', 'lidar', 'obstacles')):
        raise RuntimeError('传感器数据已过期，未按键')
    anchor = dict(node.odom)
    press(node, anchor)
    if preflight:
        node.mission_preflight()
    else:
        node.wait_stopped()
    ensure_idle(node)
    if (math.hypot(node.odom['x'] - anchor['x'], node.odom['y'] - anchor['y']) > .10
            or abs(angle_difference(node.odom['yaw'], anchor['yaw'])) > .15):
        raise RuntimeError('按键后位姿发生变化，请人工检查，未发第三点')
    limits = dict(config, **config['third'])
    direct = (move or direct_move)
    action = (choose or third_choice)(node, config)
    if action == 'direct':
        print('[第三点] 选择 2：退出导航，直接写死向左 {:.2f} m。'.format(limits['fallback_left_m']), flush=True)
        direct(node, forward=0.0, left=limits['fallback_left_m'], speed=limits['direct_speed'])
        node.wait_stopped()
        ensure_idle(node)
        print('[第三点到位] 写死左移完成。', flush=True)
    else:
        goal = third_goal(config, anchor)
        print('[第三点] 以核验位置 ({:.3f}, {:.3f}) 为基准，向左 {:.2f} m（导航中可按 2 切换写死左移）。'.format(
            anchor['x'], anchor['y'], limits['left_offset_m']), flush=True)
        navigate(node, limits, goal, 3)
        if getattr(node, 'nav_aborted_key', None) == '2':
            print('[第三点] 已退出导航，直接写死向左 {:.2f} m。'.format(limits['fallback_left_m']), flush=True)
            ensure_idle(node)
            direct(node, forward=0.0, left=limits['fallback_left_m'], speed=limits['direct_speed'])
            node.wait_stopped()
            ensure_idle(node)
            print('[第三点到位] 写死左移完成。', flush=True)
        else:
            if not in_target(node.odom, goal, limits):
                if not confirm(node, goal, '[第三点] 停车位置未达精度，请人工微调。', third=True):
                    return 0
            node.wait_stopped(goal, limits=limits, timeout=limits['verification_timeout'])
            print('[第三点到位] 已通过 5 cm 验收。', flush=True)
    return (watch or watch_door)(node, config, dict(node.odom))


def continue_from_button(node, config, confirm=None, watch=None, choose=None, move=None):
    """Resume after the operator verifies the call button and arm is clear."""
    if confirm is None:
        confirm = manual_confirm
    if watch is None:
        watch = watch_door
    node.mission_preflight()
    node.wait_stopped()
    ensure_idle(node)
    anchor = dict(node.odom)
    limits = dict(config, **config['third'])
    direct = move or direct_move
    action = (choose or third_choice)(node, config)
    done = False
    if action == 'direct':
        print('[恢复流程] 人工选择 2：退出导航，直接写死向左 {:.2f} m。'.format(
            limits['fallback_left_m']), flush=True)
        direct(node, forward=0.0, left=limits['fallback_left_m'], speed=limits['direct_speed'])
        node.wait_stopped()
        ensure_idle(node)
        done = True
    else:
        goal = third_goal(config, anchor)
        print('[恢复流程] 人工确认按键已完成；从当前位姿向左 {:.2f} m（导航中可按 2 切换写死左移）。'.format(
            limits['left_offset_m']), flush=True)
        navigate(node, limits, goal, 3)
        if getattr(node, 'nav_aborted_key', None) == '2':
            print('[恢复流程] 收到 2：退出导航，直接写死向左 {:.2f} m。'.format(
                limits['fallback_left_m']), flush=True)
            ensure_idle(node)
            direct(node, forward=0.0, left=limits['fallback_left_m'], speed=limits['direct_speed'])
            node.wait_stopped()
            ensure_idle(node)
            done = True
        else:
            if not in_target(node.odom, goal, limits):
                if not confirm(node, goal, '[门口] 横移未在 5 cm 内，请人工调整并松杆。', third=True):
                    return 0
            node.wait_stopped(goal, limits=limits, timeout=limits['verification_timeout'])
    if done:
        print('[门口] 写死左移完成，开始持续检测电梯门。', flush=True)
    else:
        print('[门口] 横移到位，开始持续检测电梯门。', flush=True)
    return watch(node, config, dict(node.odom))


def watch_door(node, config, anchor=None):
    interval = config['third']['door_watch_interval']
    previous = None
    open_since = None

    def guard():
        # V5.3: 遥控器微调站位不再终止门检测；只响应明确的停止请求。
        if node.stop_requested:
            raise RuntimeError('已取消电梯门检测')

    print('[门监测] 持续检测，不自动进梯。Ctrl+C 返回终端。', flush=True)
    try:
        while not node.stop_requested:
            start = time.monotonic()
            previous = check_door(node, monitor=True, previous=previous, guard=guard)
            if previous == 'OPEN':
                if open_since is None:
                    open_since = time.monotonic()
                elif time.monotonic() - open_since >= 3.0:
                    print('[门监测] OPEN 连续 3 秒，开始进梯动作。', flush=True)
                    ensure_idle(node)
                    base = dict(node.odom)
                    yaw = base['yaw']
                    entry_m = config['third'].get('entry_forward_m', 1.20)
                    print('[门监测] 进梯前进 {:.2f} m。'.format(entry_m), flush=True)
                    forward = dict(name='elevator_entry_forward',
                                   x=base['x'] + entry_m * math.cos(yaw),
                                   y=base['y'] + entry_m * math.sin(yaw), z=config['goals'][1]['z'],
                                   quaternion=[0., 0., math.sin(yaw/2), math.cos(yaw/2)])
                    navigate(node, config, forward, 4)
                    right_yaw = yaw - math.pi / 2
                    turn = dict(name='elevator_floor_panel', x=node.odom['x'], y=node.odom['y'],
                                z=config['goals'][1]['z'],
                                quaternion=[0., 0., math.sin(right_yaw/2), math.cos(right_yaw/2)])
                    navigate(node, config, turn, 5)
                    if not manual_confirm(node, turn, '[进梯后] 请核验机器狗已在电梯内停稳，并正对数字楼层面板。', third=True):
                        return 0
                    node.wait_stopped()
                    ensure_idle(node)
                    request_arm(node, dict(node.odom), floor=True)
                    return 0
            else:
                open_since = None
            while not node.stop_requested and time.monotonic() < start + interval:
                guard()
                node.spin(.05)
    except RuntimeError:
        if not node.stop_requested:
            raise
    print('[门监测] 已停止。', flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["probe", "preflight", "mission", "continue", "watch", "door", "check", "cancel", "move"])
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--timeout", type=float, default=5)
    parser.add_argument("--direction", choices=["forward", "back", "left", "right"], default="forward")
    parser.add_argument("--distance", type=float, default=0.5)
    parser.add_argument("--speed", type=float, default=0.12)
    parser.add_argument("--cancel-nav", action="store_true", help="先取消活动导航目标，再直接移动")
    args = parser.parse_args()
    config = json.loads((HERE / "mission.json").read_text())
    validate_config(config)
    if args.command in ('mission', 'continue', 'watch', 'door'):
        validate_door(config['door'])
    if args.command == "mission" and not args.execute:
        print(json.dumps(config, indent=2))
        print('[预览] 两点导航(第2点 3 cm 容差，前移 6 cm；导航中按 0 取消并人工接管) → 人工 1 → '
              'DOWN 外呼 → 按1 导航左移 0.50 m / 按2 退出导航写死左移 0.60 m/导航中按2 → '
              '持续监测(4/6 深处即 OPEN，连续 3 s 后进梯 1.20 m、右转) → 人工确认 → 3 楼按键。')
        print('第三点示例（按原第二点估算）：', third_goal(config))
        print("PREVIEW ONLY. To move: ~/go2.sh elevator --execute")
        return 0
    if args.command == 'continue' and not args.execute:
        print('[预览] 当前停稳位置 → 向左横移 0.50 m → 持续检测，4/6 深处即 OPEN，连续 3 s → '
              '进梯 1.20 m → 右转 → 人工确认在轿厢内 → 按 3 楼。')
        return 0
    if args.command == 'move' and not args.execute:
        print('[预览] 直接 {} {:.2f} m，速度上限 {:.2f} m/s{}。实际执行请加 --execute。'.format(
            args.direction, args.distance, args.speed, '（先取消导航目标）' if args.cancel_nav else ''))
        return 0
    lock = None
    if args.command in ("mission", "continue"):
        if not sys.stdin.isatty() or not os.environ.get('GO2_ARM_SOCKET'):
            parser.error('请在交互终端使用宿主机 ~/go2.sh elevator --execute')
        (HERE / 'runtime').mkdir(exist_ok=True)
        lock = open(str(HERE / "runtime" / "mission.lock"), "a+")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('[拒绝] 已有任务运行，未发送新目标。')
            return 1
        text = Path("/proc/self/stat").read_text()
        start = text[text.rfind(")") + 2:].split()[19]
        (HERE / "runtime" / "mission_process.json").write_text(json.dumps({"pid": os.getpid(), "start": start}))
    rclpy.init()
    node = Observer(config)
    # Keep ROS alive long enough to send an owned cancellation on Ctrl+C.
    signal.signal(signal.SIGINT, lambda *_: setattr(node, "stop_requested", True))
    signal.signal(signal.SIGTERM, lambda *_: setattr(node, "stop_requested", True))
    signal.signal(signal.SIGHUP, lambda *_: setattr(node, 'stop_requested', True))
    try:
        if args.command == "probe":
            end = time.monotonic() + args.timeout
            while time.monotonic() < end:
                node.spin()
            data = {"sensor_ready": node.fresh("lidar") and node.fresh("imu"),
                    "counts": node.counts, "nodes": node.get_node_names(),
                    "odom_ready": node.fresh("odom"), "infrastructure_missing": node.infrastructure()}
            print(json.dumps(data))
        elif args.command == "preflight":
            end = time.monotonic() + 2
            while time.monotonic() < end:
                node.spin()
            existing = set(node.get_node_names()) & {"lio_localization", "m20_dog_local_planner_v04", "twist_to_go2_bridge"}
            if existing:
                raise RuntimeError("Existing unmanaged nodes: " + ", ".join(sorted(existing)))
            if node.count_publishers("/cmd_vel"):
                raise RuntimeError("Existing /cmd_vel publisher; stop its task before startup")
        elif args.command == "cancel":
            cancel_navigation(node)
        elif args.command == 'move':
            if args.distance <= 0 or not math.isfinite(args.distance) or args.speed <= 0:
                raise RuntimeError('distance/speed 必须为正数')
            if args.cancel_nav:
                cancel_active_goal(node)
            else:
                node.wait_stopped()
                ensure_idle(node)
            forward, left = {'forward': (args.distance, 0.0), 'back': (-args.distance, 0.0),
                             'left': (0.0, args.distance), 'right': (0.0, -args.distance)}[args.direction]
            direct_move(node, forward, left, args.speed)
        elif args.command == 'door':
            return 2 if check_door(node) == 'UNKNOWN' else 0
        elif args.command == 'check':
            print('[只读检查] 不发送导航目标，请先松开遥控器。', flush=True)
            node.wait_stopped()
            print('停稳检查通过，不代表定位正确；请在 RViz 核对实际位置、朝向和地图重合。')
        elif args.command == 'watch':
            return watch_door(node, config)
        elif args.command == 'continue':
            return continue_from_button(node, config)
        else:
            return run_sequence(node, config)
        return 0
    except (RuntimeError, OSError, KeyboardInterrupt) as exc:
        print("[FAILED] " + str(exc), flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if lock:
            (HERE / "runtime" / "mission_process.json").unlink(missing_ok=True)
            lock.close()


if __name__ == "__main__":
    raise SystemExit(main())
