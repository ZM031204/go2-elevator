#!/usr/bin/env python3
"""ROS checks, owned Action-goal sequencing and bounded direct-motion primitives.

Go2 elevator console V5.5 (2026-12-25).
V5.5: faster body-odom elevator entry/exit (direct_speed=0.45 m/s, max clamp 0.60 m/s,
max_wz=0.85 rad/s); persistent /cmd_vel publisher + shorter brake/settle pauses to remove
the ~2 s dead gap between entry straight, turn, and panel approach; after-turn panel
approach increased to 0.40 m with gentle lidar early-arrival stop; full automatic
single-door exit sequence after Floor 3 press: back 0.40 m -> right 90 deg -> self-calibrating
inside-cabin door monitor (CLOSED hold 1.5 s -> OPEN hold 2.0 s) -> forward 2.00 m out of
the elevator; added standalone `door-exit` and `exit-elevator` commands.
"""
__version__ = "5.5"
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
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_srvs.srv import Trigger

from door import classify, classify_cabin, validate_cabin_door, validate_door, xyz_view
from policy import StationaryWindow, angle_difference, validate_config, yaw_of

HERE = Path(__file__).resolve().parent
LIDAR = '/livox/lidar'
DEFAULT_CABIN_DOOR = {
    'timeout_seconds': 3.0,
    'frame': 'livox_frame',
    'yaw_deg': 0.0,
    'pitch_deg': 12.0,
    'z_min_m': -0.05,
    'z_max_m': 0.70,
    'min_door_m': 0.35,
    'max_door_m': 2.50,
    'width_m': 0.72,
    'plane_tol_m': 0.14,
    'depth_gain_m': 0.45,
    'closed_hold_s': 1.5,
    'open_hold_s': 2.0,
}


def cabin_door_config(config):
    merged = dict(DEFAULT_CABIN_DOOR)
    merged.update(config.get('cabin_door') or {})
    return merged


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
        self.body_odom = None
        self.commands = None
        self.map = None
        self.statuses = {}
        self.stop_requested = False
        self._cmd_pub = None
        self.last_cabin_door_plane = None
        c = self.config
        self.lidar_stamp = 0
        self.create_subscription(PointCloud2, LIDAR, lambda m: self.touch("lidar", m), qos_profile_sensor_data)
        self.create_subscription(Imu, "/livox/imu", lambda m: self.touch("imu", m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/MY_NAV_POINTS", lambda m: self.touch("obstacles", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, c["odom"], self.on_odom, qos_profile_sensor_data)
        if c.get("body_odom"):
            self.create_subscription(Odometry, c["body_odom"], self.on_body_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, c["command_topic"], self.on_command, 10)
        self.create_subscription(GoalStatusArray, c["action"] + "/_action/status", self.on_status,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, "/GRID_MAP", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionClient(self, NavigateToPose, c["action"])

    def cmd_publisher(self):
        """Lazily create and reuse one /cmd_vel publisher across direct motion segments."""
        if self._cmd_pub is None:
            self._cmd_pub = self.create_publisher(Twist, self.config["command_topic"], 10)
        return self._cmd_pub

    def destroy_node(self):
        # Foxy's ActionClient finalizer otherwise accesses an already-dead node.
        if self._cmd_pub is not None:
            self.destroy_publisher(self._cmd_pub)
            self._cmd_pub = None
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

    def on_body_odom(self, message):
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
        self.body_odom = dict(x=p.x, y=p.y, yaw=yaw, speed=math.hypot(v.x, v.y),
                              frame=message.header.frame_id, stamp=stamp, rx=time.monotonic())
        self.touch("body_odom", message)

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


def publish_initial_pose(node, pose_dict, wait_seconds=4.0):
    """Publish /initialpose in map frame so superlio_localization relocalizes without RViz."""
    x = float(pose_dict['x'])
    y = float(pose_dict['y'])
    z = float(pose_dict.get('z', 0.0))
    yaw = float(pose_dict['yaw'])
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        end = time.monotonic() + 2.5
        while pub.get_subscription_count() < 1 and time.monotonic() < end:
            node.spin(0.05)
        if pub.get_subscription_count() < 1:
            raise RuntimeError('/initialpose 无订阅者（定位节点 lio_localization 未启动）')
        # Brief DDS discovery settle before publishing a single clean relocalization request.
        settle = time.monotonic() + 0.15
        while time.monotonic() < settle:
            node.spin(0.05)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = node.config['frame']
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = z
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.pose.covariance = [0.0] * 36
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        baseline_count = node.counts.get('odom', 0)
        pub.publish(msg)
        print('[重定位] 已发布默认起点 /initialpose: ({:.3f}, {:.3f}) m，航向 {:.1f}°'.format(
            x, y, math.degrees(yaw)), flush=True)
        deadline = time.monotonic() + max(0.5, float(wait_seconds))
        while time.monotonic() < deadline:
            node.spin(0.05)
            if node.counts.get('odom', 0) >= baseline_count + 5 and node.fresh('odom', 1.0):
                break
        print(node.pose_text(), flush=True)
        return 0
    finally:
        node.destroy_publisher(pub)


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


def check_cabin_door(node, monitor=False, reference_plane=None, guard=None):
    """Single-scan inside-cabin elevator door check (self-calibrates on closed car door)."""
    c = cabin_door_config(node.config)

    def check_stationary():
        if node.stop_requested:
            raise RuntimeError('已取消轿厢内电梯门检测')
        if guard:
            guard()

    check_stationary()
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
        print('[轿厢雷达] 开始采集 {}（门宽窗口 {:.2f} m，门距范围 {:.2f}~{:.2f} m）。'.format(
            LIDAR, c['width_m'], c['min_door_m'], c['max_door_m']), flush=True)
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
            print('[计时1] 轿厢雷达获取超时 {:.3f} ms\n[计时2] 判定未执行\n[轿厢门] 无法判断 (UNKNOWN)：{}'.format(
                (time.monotonic() - started) * 1000, reason), flush=True)
            return 'UNKNOWN', None
        state, detail, measured_plane = classify_cabin(cloud, c, reference_plane=reference_plane)
        finished = time.monotonic()
        check_stationary()
        label = {'OPEN': '已开门', 'CLOSED': '已关门', 'UNKNOWN': '无法判断'}[state]
        print('[计时1] 轿厢雷达获取 {:.3f} ms（{} 点）'.format((received - started) * 1000, cloud.size), flush=True)
        print('[计时2] 轿厢门判断 {:.3f} ms'.format((finished - received) * 1000), flush=True)
        print('[轿厢门] {} ({})：{}'.format(label, state, detail), flush=True)
        record_scan(cloud, dict(c, mode='cabin', reference_plane=list(reference_plane) if reference_plane else None), state)
        return state, measured_plane
    finally:
        node.destroy_subscription(sub)


def corridor_heading(config):
    """Map-frame heading of the goal1 -> goal2 corridor vector (facing elevator)."""
    first, second = config['goals'][0], config['goals'][1]
    dx = float(second['x']) - float(first['x'])
    dy = float(second['y']) - float(first['y'])
    if math.hypot(dx, dy) < 1e-6:
        return yaw_of(second['quaternion'])
    return math.atan2(dy, dx)


def third_goal(config, pose=None):
    base = config['goals'][1]
    if pose is None:
        pose = dict(x=base['x'], y=base['y'], yaw=corridor_heading(config))
    yaw = corridor_heading(config)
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


def manual_confirm(node, goal, reason, third=False, prompt_text=None):
    if not sys.stdin.isatty():
        raise RuntimeError('无交互终端，停止任务')
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print(reason, flush=True)
    print('[定位参考] ' + offset_text(goal, node.odom), flush=True)
    if prompt_text is not None:
        text = prompt_text
    elif third:
        tol_cm = node.config['third']['xy_tolerance'] * 100.0
        text = '微调至第三点 {:.0f} cm 内并停稳，1=复核后监测'.format(tol_cm)
    else:
        left_m = node.config['third']['left_offset_m']
        text = ('核对按钮距离、机械臂工作区和左侧通道，必要时遥控调整并松杆。'
                '1=确认到位，按 DOWN 后向左平移导航 {:.2f} m'.format(left_m))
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


def ensure_idle(node, require_map_odom=True):
    if node.stop_requested or node.active_goals() or not node.zero_command(require_fresh=False):
        raise RuntimeError('任务取消、存在活动目标或未确认零速度')
    if require_map_odom and (
            not node.fresh('odom', node.config['freshness_seconds']) or node.odom['frame'] != node.config['frame']):
        raise RuntimeError('地图定位不可用')


def _read_odom(node, odom_source='map', action_label='直接移动'):
    if odom_source == 'body':
        if not node.fresh('body_odom', node.config['freshness_seconds']) or node.body_odom is None:
            raise RuntimeError('Go2 本体里程计不可用，未执行' + action_label)
        return node.body_odom
    if not node.fresh('odom', node.config['freshness_seconds']) or node.odom is None or node.odom['frame'] != node.config['frame']:
        raise RuntimeError('地图定位不可用，未执行' + action_label)
    return node.odom


def poll_key():
    """Return one pending non-blocking stdin line, or None when no TTY/input."""
    if not sys.stdin.isatty():
        return None
    if not select.select([sys.stdin], [], [], 0)[0]:
        return None
    line = sys.stdin.readline()
    return line.strip() if line else ''


def direct_move(node, forward=0.0, left=0.0, speed=0.45, timeout=None, heading=None,
                lidar_stop_m=None, odom_source='map', stop_as_arrived=False):
    """Closed-loop bounded straight move on /cmd_vel using /ODOM or Go2 body_odom feedback.

    When odom_source='body', tracks relative displacement/yaw on Go2's proprioceptive
    /utlidar/robot_odom (immune to elevator mirrors and missing cabin PCD maps).
    When heading is given (radians in the selected odom frame), forward/left are defined
    along that fixed heading instead of start['yaw'], and velocity errors are projected
    into the live base_link frame each cycle.
    When lidar_stop_m > 0 and forward > 0, live /livox/lidar points directly ahead
    within lidar_stop_m trigger an immediate brake (raising RuntimeError unless
    stop_as_arrived=True for gentle panel approach).
    """
    distance = math.hypot(forward, left)
    if distance <= 1e-6:
        return dict(forward=0.0, left=0.0, distance=0.0, speed=0.0, stopped_early=False)
    start = dict(_read_odom(node, odom_source, '直接移动'))
    if node.active_goals():
        raise RuntimeError('存在活动导航目标，请先取消导航再直接移动')
    if not node.zero_command(require_fresh=False):
        raise RuntimeError('当前速度指令非零，未执行直接移动：{}'.format(node.commands))
    tag = '直接移动(本体里程计)' if odom_source == 'body' else '直接移动'
    ref_yaw = start['yaw'] if heading is None else float(heading)
    tx = start['x'] + forward * math.cos(ref_yaw) - left * math.sin(ref_yaw)
    ty = start['y'] + forward * math.sin(ref_yaw) + left * math.cos(ref_yaw)
    speed = max(0.08, min(0.60, float(speed)))
    if timeout is None:
        timeout = max(5.0, distance / speed * 2.5 + 3.0)
    pub = node.cmd_publisher()
    stop = Twist()
    moved = False
    obstacle_hits = 0
    obstacle_blocked = False
    odom_jump_err = None
    prev_xy = (start['x'], start['y'])
    lidar_sub = None
    if lidar_stop_m is not None and lidar_stop_m > 0 and forward > 0:
        door_frame = node.config.get('door', {}).get('frame', 'livox_frame')
        stop_dist = float(lidar_stop_m)

        def on_lidar_safety(message):
            nonlocal obstacle_hits, obstacle_blocked
            try:
                cloud = xyz_view(message, door_frame)
            except ValueError:
                return
            x = cloud['x'].ravel()
            y = cloud['y'].ravel()
            z = cloud['z'].ravel()
            with np.errstate(invalid='ignore'):
                hit = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
                       & (x > 0.15) & (x < stop_dist)
                       & (np.abs(y) < 0.14)
                       & (z > 0.0) & (z < 0.50))
            if int(hit.sum()) >= 15:
                obstacle_hits += 1
                if obstacle_hits >= 2:
                    obstacle_blocked = True
            else:
                obstacle_hits = 0

        lidar_sub = node.create_subscription(PointCloud2, LIDAR, on_lidar_safety, qos_profile_sensor_data)
    try:
        if pub.get_subscription_count() < 1:
            end = time.monotonic() + 2.0
            while pub.get_subscription_count() < 1 and time.monotonic() < end:
                node.spin(0.05)
        if pub.get_subscription_count() < 1:
            raise RuntimeError('{} 无订阅者（速度桥未启动）'.format(node.config['command_topic']))
        print('[{}] 开始：{} 前 {:.2f} m、左 {:.2f} m，限速 {:.2f} m/s；'
              '起定位 ({:.3f}, {:.3f}) 机身航向 {:.1f}°，参考方向 {:.1f}°'.format(
                  tag, node.config['command_topic'], forward, left, speed,
                  start['x'], start['y'], math.degrees(start['yaw']), math.degrees(ref_yaw)), flush=True)
        deadline = time.monotonic() + timeout
        next_send = 0.0
        while time.monotonic() < deadline:
            if node.stop_requested or obstacle_blocked:
                break
            now = time.monotonic()
            if now >= next_send:
                cur = node.body_odom if odom_source == 'body' else node.odom
                step_jump = math.hypot(cur['x'] - prev_xy[0], cur['y'] - prev_xy[1])
                if step_jump > 0.35:
                    odom_jump_err = '里程计单步跳变 {:.2f} m（疑似定位发散），已紧急刹停'.format(step_jump)
                    break
                prev_xy = (cur['x'], cur['y'])
                dx, dy = tx - cur['x'], ty - cur['y']
                remaining = math.hypot(dx, dy)
                if remaining <= 0.025:
                    break
                cur_yaw = cur['yaw']
                yaw_error = angle_difference(ref_yaw, cur_yaw)
                if abs(left) <= 1e-6 and forward > 0 and heading is not None:
                    # V5.5.2: Corridor-aligned tracking with true cross-track error (cte)
                    # and raised finishing speed floor above Go2 deadzone so approach/exit never stalls.
                    along_err = math.cos(ref_yaw) * dx + math.sin(ref_yaw) * dy
                    cte = -math.sin(ref_yaw) * dx + math.cos(ref_yaw) * dy
                    if along_err <= 0.02 and abs(cte) <= 0.04:
                        break
                    if abs(along_err) <= 0.015:
                        v_along = 0.0
                    else:
                        floor_fwd = min(speed, 0.28) if abs(along_err) > 0.20 else min(speed, 0.16)
                        v_along = math.copysign(min(speed, max(floor_fwd, abs(along_err) * 1.35)), along_err)
                    if abs(cte) > 0.04:
                        v_lat = math.copysign(min(0.28, max(0.16, 1.5 * abs(cte))), cte)
                    else:
                        v_lat = max(-0.14, min(0.14, 1.2 * cte))
                    rel_yaw = angle_difference(cur_yaw, ref_yaw)
                    vx = max(-0.60, min(0.60, math.cos(rel_yaw) * v_along + math.sin(rel_yaw) * v_lat))
                    vy = max(-0.30, min(0.30, -math.sin(rel_yaw) * v_along + math.cos(rel_yaw) * v_lat))
                    if abs(yaw_error) > 0.05:
                        wz = math.copysign(min(0.50, max(0.32, 1.8 * abs(yaw_error))), yaw_error)
                    else:
                        wz = max(-0.20, min(0.20, 1.2 * yaw_error))
                else:
                    # Project world displacement into LIVE base_link frame (covers reverse & lateral).
                    ex = math.cos(cur_yaw) * dx + math.sin(cur_yaw) * dy
                    ey = -math.sin(cur_yaw) * dx + math.cos(cur_yaw) * dy
                    floor_speed = min(speed, 0.25) if remaining > 0.18 else min(speed, 0.18)
                    mag = min(speed, max(floor_speed, remaining * 1.35))
                    vx = max(-0.60, min(0.60, ex / remaining * mag))
                    vy = max(-0.30, min(0.30, ey / remaining * mag))
                    wz = max(-0.35, min(0.35, 1.2 * yaw_error))
                message = Twist()
                message.linear.x = vx
                message.linear.y = vy
                message.angular.z = wz
                pub.publish(message)
                moved = True
                next_send = now + 0.05
            node.spin(0.01)
    finally:
        try:
            for _ in range(4):
                pub.publish(stop)
                node.spin(0.05)
            if moved:
                until = time.monotonic() + 0.5
                while time.monotonic() < until:
                    node.spin(0.05)
                    cur_end = node.body_odom if odom_source == 'body' else node.odom
                    if cur_end is not None and cur_end['speed'] <= 0.08 and node.zero_command(require_fresh=False):
                        break
        finally:
            if lidar_sub is not None:
                node.destroy_subscription(lidar_sub)
    if obstacle_blocked and not stop_as_arrived:
        raise RuntimeError('直接移动前方 {:.2f} m 内检测到障碍物，已紧急刹停'.format(float(lidar_stop_m)))
    if obstacle_blocked and stop_as_arrived:
        print('[{}] 前方 {:.2f} m 内已接近面板/障碍物，提前刹停并视为到位。'.format(
            tag, float(lidar_stop_m)), flush=True)
    if odom_jump_err:
        raise RuntimeError(odom_jump_err)
    final = dict(node.body_odom if odom_source == 'body' else node.odom)
    mx, my = final['x'] - start['x'], final['y'] - start['y']
    actual_forward = math.cos(ref_yaw) * mx + math.sin(ref_yaw) * my
    actual_left = -math.sin(ref_yaw) * mx + math.cos(ref_yaw) * my
    print('[{}] 结束：计划前 {:.2f} m、左 {:.2f} m；实际前 {:.3f} m、左 {:.3f} m，'
          '位移 {:.3f} m，末速度 {:.3f} m/s'.format(
              tag, forward, left, actual_forward, actual_left, math.hypot(actual_forward, actual_left),
              final['speed']), flush=True)
    return dict(forward=actual_forward, left=actual_left,
                distance=math.hypot(actual_forward, actual_left), speed=final['speed'],
                stopped_early=bool(obstacle_blocked))


def direct_turn(node, target_yaw, max_wz=0.85, yaw_tol=0.05, timeout=12.0, odom_source='map'):
    """Closed-loop in-place rotation on /cmd_vel using /ODOM or Go2 body_odom yaw feedback."""
    start = dict(_read_odom(node, odom_source, '原地转向'))
    if node.active_goals():
        raise RuntimeError('存在活动导航目标，请先取消导航再原地转向')
    if not node.zero_command(require_fresh=False):
        raise RuntimeError('当前速度指令非零，未执行原地转向：{}'.format(node.commands))
    tag = '原地转向(本体里程计)' if odom_source == 'body' else '原地转向'
    target_yaw = float(target_yaw)
    max_wz = max(0.25, min(1.05, float(max_wz)))
    pub = node.cmd_publisher()
    stop = Twist()
    moved = False
    try:
        if pub.get_subscription_count() < 1:
            end = time.monotonic() + 2.0
            while pub.get_subscription_count() < 1 and time.monotonic() < end:
                node.spin(0.05)
        if pub.get_subscription_count() < 1:
            raise RuntimeError('{} 无订阅者（速度桥未启动）'.format(node.config['command_topic']))
        print('[{}] 开始：当前航向 {:.1f}° → 目标航向 {:.1f}°'.format(
            tag, math.degrees(start['yaw']), math.degrees(target_yaw)), flush=True)
        deadline = time.monotonic() + timeout
        next_send = 0.0
        while time.monotonic() < deadline:
            if node.stop_requested:
                break
            now = time.monotonic()
            if now >= next_send:
                cur = node.body_odom if odom_source == 'body' else node.odom
                err = angle_difference(target_yaw, cur['yaw'])
                if abs(err) <= yaw_tol:
                    break
                min_wz = 0.50 if abs(err) > 0.25 else 0.32
                wz = math.copysign(min(max_wz, max(min_wz, abs(err) * 1.3)), err)
                message = Twist()
                message.angular.z = wz
                pub.publish(message)
                moved = True
                next_send = now + 0.05
            node.spin(0.01)
    finally:
        for _ in range(4):
            pub.publish(stop)
            node.spin(0.05)
        if moved:
            until = time.monotonic() + 0.5
            while time.monotonic() < until:
                node.spin(0.05)
                cur_end = node.body_odom if odom_source == 'body' else node.odom
                if cur_end is not None and cur_end['speed'] <= 0.08 and node.zero_command(require_fresh=False):
                    break
    final_cur = node.body_odom if odom_source == 'body' else node.odom
    final_yaw = final_cur['yaw']
    final_err = angle_difference(target_yaw, final_yaw)
    print('[{}] 结束：目标 {:.1f}°，实际 {:.1f}°，误差 {:.1f}°'.format(
        tag, math.degrees(target_yaw), math.degrees(final_yaw), math.degrees(final_err)), flush=True)
    return dict(target_yaw=target_yaw, yaw=final_yaw, error=final_err)


def pause_calm(node, seconds=0.6):
    """Non-fatal short settle pause that never aborts due to manual nudges or cabin odom jitter."""
    until = time.monotonic() + max(0.0, float(seconds))
    while time.monotonic() < until:
        if node.stop_requested:
            raise RuntimeError('已取消当前任务')
        node.spin(0.05)


def wait_stopped_patient(node, timeout=4.0):
    """Wait for remote stick release without crashing the mission on transient motion."""
    while not node.stop_requested:
        try:
            return node.wait_stopped(timeout=timeout)
        except TimeoutError as exc:
            print('[提示] {}（如正在遥控调整，松杆后将自动继续）'.format(exc), flush=True)
    raise RuntimeError('已取消当前任务')


def cancel_active_goal(node):
    """Cancel every active navigation goal through the planner service and settle."""
    cancel_navigation(node)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline and node.active_goals():
        node.spin(0.05)
    node.wait_stopped(timeout=5.0)


def request_arm(node, anchor, floor=False):
    _ = anchor
    deadline = time.monotonic() + node.config['arm_timeout']
    with socket.socket(socket.AF_UNIX) as link:
        link.settimeout(2)
        link.connect(os.environ['GO2_ARM_SOCKET'])
        ensure_idle(node, require_map_odom=not floor)
        link.sendall(b'F' if floor else b'D')
        while time.monotonic() < deadline:
            node.spin(.05)
            if node.stop_requested or node.active_goals():
                raise RuntimeError('任务取消或存在活动目标，中止机械臂任务')
            if select.select([link], [], [], 0)[0]:
                if link.recv(1) != b'Y':
                    raise RuntimeError('机械臂按压或回零锁止未确认，停止后续流程')
                print('[机械臂] 按压流程成功并回零锁止，未独立验证按钮触发。', flush=True)
                return
        raise TimeoutError('机械臂任务超时，停止后续流程')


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
    # V5.4: Goal 2/3 allow immediate operator remote nudging without aborting!
    if index == 1:
        node.wait_stopped(goal, limits=config, timeout=config['verification_timeout'])
    else:
        try:
            node.wait_stopped(timeout=2.0)
        except TimeoutError:
            print('[提示] 点{} 结束后检测到微小移动/遥控微调，继续进入后续流程。'.format(index), flush=True)
    ensure_idle(node)
    print('[点{}] {}'.format(index, offset_text(goal, node.odom)), flush=True)
    if not canceled:
        print('CONFIRMED goal {}: Action SUCCEEDED，已停稳。'.format(index), flush=True)
    return not canceled


def in_target(pose, goal, limits):
    return (math.hypot(pose['x'] - goal['x'], pose['y'] - goal['y']) <= limits['xy_tolerance']
            and abs(angle_difference(pose['yaw'], yaw_of(goal['quaternion']))) <= limits['yaw_tolerance'])


def run_sequence(node, config, preflight=True, confirm=manual_confirm, press=request_arm, watch=None):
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
    wait_stopped_patient(node, timeout=4.0)
    ensure_idle(node)
    if any(not node.fresh(k) for k in ('imu', 'lidar', 'obstacles')):
        raise RuntimeError('传感器数据已过期，未按键')
    anchor = dict(node.odom)
    press(node, anchor)
    pause_calm(node, 0.5)
    ensure_idle(node)
    # V5.4: use live pose after arm press as anchor (never abort due to manual nudges or StandUp shift).
    anchor = dict(node.odom)
    limits = dict(config, **config['third'])
    goal = third_goal(config, anchor)
    print('[第三点] 以当前位置 ({:.3f}, {:.3f}) 为基准，沿通道左法向导航平移 {:.2f} m。'.format(
        anchor['x'], anchor['y'], limits['left_offset_m']), flush=True)
    navigate(node, limits, goal, 3)
    if not in_target(node.odom, goal, limits):
        if not confirm(node, goal, '[第三点] 停车位置未达精度，请人工微调。', third=True):
            return 0
    pause_calm(node, 0.5)
    print('[第三点到位] 已通过 {:.0f} cm 验收。'.format(limits['xy_tolerance'] * 100.0), flush=True)
    return (watch or watch_door)(node, config, dict(node.odom))


def continue_from_button(node, config, confirm=None, watch=None):
    """Resume after the operator verifies the call button and arm is clear."""
    if confirm is None:
        confirm = manual_confirm
    if watch is None:
        watch = watch_door
    node.mission_preflight()
    wait_stopped_patient(node, timeout=4.0)
    ensure_idle(node)
    anchor = dict(node.odom)
    limits = dict(config, **config['third'])
    goal = third_goal(config, anchor)
    print('[恢复流程] 人工确认按键已完成；沿通道左法向导航平移 {:.2f} m。'.format(
        limits['left_offset_m']), flush=True)
    navigate(node, limits, goal, 3)
    if not in_target(node.odom, goal, limits):
        if not confirm(node, goal, '[门口] 横移未在 {:.0f} cm 内，请人工调整并松杆。'.format(
                limits['xy_tolerance'] * 100.0), third=True):
            return 0
    pause_calm(node, 0.5)
    print('[门口] 横移到位，开始持续检测电梯门。', flush=True)
    return watch(node, config, dict(node.odom))


def watch_cabin_door(node, config, require_closed_first=True, check_fn=None):
    """Two-phase inside-cabin door monitor: confirm CLOSED (lock car door plane) -> confirm OPEN."""
    c = cabin_door_config(config)
    validate_cabin_door(c)
    ex = config.get('exit') or {}
    interval = float(ex.get('door_watch_interval', 0.5))
    closed_hold_s = float(c.get('closed_hold_s', 1.5))
    open_hold_s = float(c.get('open_hold_s', 2.0))
    ref_plane = None
    node.last_cabin_door_plane = None
    closed_since = None
    closed_samples = []
    closed_glitch = 0
    open_since = None
    open_glitch = 0

    def guard():
        if node.stop_requested:
            raise RuntimeError('已取消轿厢内电梯门检测')

    if require_closed_first:
        print('[出梯门监测] 阶段1：等待确认轿门关闭持续 {:.1f} s 并自校准门距（防止在出发层误出梯）。Ctrl+C 中止。'.format(
            closed_hold_s), flush=True)
    else:
        print('[出梯门监测] 等待检测轿门打开持续 {:.1f} s。Ctrl+C 中止。'.format(open_hold_s), flush=True)
    reader = check_fn or check_cabin_door
    try:
        while not node.stop_requested:
            start = time.monotonic()
            state, measured = reader(node, monitor=True, reference_plane=ref_plane, guard=guard)
            if ref_plane is None and require_closed_first:
                if state == 'CLOSED' and measured is not None:
                    closed_glitch = 0
                    closed_samples.append(measured)
                    if closed_since is None:
                        closed_since = time.monotonic()
                    if time.monotonic() - closed_since >= closed_hold_s:
                        slopes = [p[0] for p in closed_samples]
                        planes = [p[1] for p in closed_samples]
                        ref_plane = (float(np.median(slopes)), float(np.median(planes)))
                        node.last_cabin_door_plane = ref_plane
                        print('[出梯门监测] 阶段1完成：已确认关门（锁存轿门 {:.2f} m，斜率 {:+.2f}）；'
                              '进入阶段2：等待到达开门持续 {:.1f} s。'.format(
                                  ref_plane[1], ref_plane[0], open_hold_s), flush=True)
                elif state == 'OPEN':
                    closed_since = None
                    closed_samples.clear()
                    closed_glitch = 0
                else:
                    closed_glitch += 1
                    if closed_glitch >= 2:
                        closed_since = None
                        closed_samples.clear()
            else:
                if state == 'OPEN':
                    open_glitch = 0
                    if open_since is None:
                        open_since = time.monotonic()
                elif state == 'CLOSED':
                    open_since = None
                    open_glitch = 0
                else:
                    open_glitch += 1
                    if open_glitch >= 2:
                        open_since = None
                if state == 'OPEN' and open_since is not None and time.monotonic() - open_since >= open_hold_s:
                    print('[出梯门监测] 阶段2完成：检测到轿门打开持续 {:.1f} s，准许出梯。'.format(
                        open_hold_s), flush=True)
                    return True
            while not node.stop_requested and time.monotonic() < start + interval:
                guard()
                node.spin(.05)
    except RuntimeError:
        if not node.stop_requested:
            raise
    print('[出梯门监测] 已停止。', flush=True)
    return False


def exit_elevator(node, config, panel_yaw=None, odom_source=None, move=None, turn=None, watch_cabin=None):
    """Single-door automatic exit on local body odometry: back -> right 90 deg -> wait door -> forward."""
    validate_cabin_door(cabin_door_config(config))
    ex = config.get('exit') or {}
    back_m = float(ex.get('back_m', 0.55))
    turn_right_deg = float(ex.get('turn_right_deg', 90.0))
    forward_m = float(ex.get('forward_m', 2.00))
    back_speed = float(ex.get('back_speed', 0.30))
    forward_speed = float(ex.get('forward_speed', 0.45))
    lidar_stop_m = float(ex.get('lidar_stop_m', 0.30))

    if odom_source is None:
        use_body = bool(config.get('body_odom')) and node.fresh('body_odom', config['freshness_seconds'])
        odom_source = 'body' if use_body else 'map'
    ensure_idle(node, require_map_odom=(odom_source != 'body'))
    if panel_yaw is None:
        panel_yaw = float(_read_odom(node, odom_source, '出电梯')['yaw'])
    else:
        panel_yaw = float(panel_yaw)
    exit_yaw = angle_difference(panel_yaw - math.radians(turn_right_deg), 0.0)
    move_kw = {'odom_source': odom_source} if odom_source == 'body' else {}
    turn_kw = {'odom_source': odom_source} if odom_source == 'body' else {}

    print('[出梯流程] 开始：后退 {:.2f} m → 右转 {:.0f}°（目标航向 {:.1f}°）→ 轿厢门监测 → 直行 {:.2f} m 出梯（{}）。'.format(
        back_m, turn_right_deg, math.degrees(exit_yaw), forward_m,
        '本体里程计' if odom_source == 'body' else '/ODOM'), flush=True)
    if back_m > 1e-6:
        (move or direct_move)(node, forward=-back_m, left=0.0, speed=back_speed,
                              heading=panel_yaw, **move_kw)
        pause_calm(node, 0.25)
    if abs(turn_right_deg) > 1e-3:
        print('[出梯流程] 后退到位，原地右转 {:.0f}° 面向电梯门（目标航向 {:.1f}°）。'.format(
            turn_right_deg, math.degrees(exit_yaw)), flush=True)
        (turn or direct_turn)(node, exit_yaw, **turn_kw)
        pause_calm(node, 0.25)
    door_ready = (watch_cabin or watch_cabin_door)(node, config, require_closed_first=True)
    if not door_ready:
        print('[出梯流程] 门监测未确认开门，已中止出梯。', flush=True)
        return 0
    ensure_idle(node, require_map_odom=(odom_source != 'body'))
    exit_move_heading = exit_yaw
    locked_plane = getattr(node, 'last_cabin_door_plane', None)
    if locked_plane is not None and len(locked_plane) >= 2:
        try:
            live_pose = _read_odom(node, odom_source, '出梯直行')
            live_yaw = float(live_pose['yaw'])
            if abs(angle_difference(live_yaw, exit_yaw)) <= 0.45:
                door_slope = float(locked_plane[0])
                door_corr = max(-0.26, min(0.26, -math.atan(door_slope)))
                exit_move_heading = angle_difference(live_yaw + door_corr, 0.0)
                print('[出梯流程] 依据锁存轿门法向(斜率 {:+.3f} → 修正 {:+.1f}°) + 当前实时航向 {:.1f}°'
                      ' → 出梯参考航向 {:.1f}°（免疫乘梯期间航向漂移）。'.format(
                          door_slope, math.degrees(door_corr),
                          math.degrees(live_yaw), math.degrees(exit_move_heading)), flush=True)
        except RuntimeError:
            pass
    print('[出梯流程] 电梯门已开，直线前进 {:.2f} m 驶出电梯（限速 {:.2f} m/s）。'.format(
        forward_m, forward_speed), flush=True)
    (move or direct_move)(node, forward=forward_m, left=0.0, speed=forward_speed,
                          heading=exit_move_heading, lidar_stop_m=lidar_stop_m, **move_kw)
    print('[出梯完成] 已安全驶出电梯 {:.2f} m。'.format(forward_m), flush=True)
    return 0


def watch_door(node, config, anchor=None, auto_enter=True, move=None, turn=None,
               confirm=None, press=None, watch_cabin=None):
    interval = config['third']['door_watch_interval']
    open_hold_s = float(config['third'].get('door_open_hold_s', 2.0))
    entry_m = float(config['third'].get('entry_forward_m', 1.50))
    entry_turn_deg = float(config['third'].get('turn_right_deg', 92.0))
    after_turn_m = float(config['third'].get('after_turn_forward_m', 0.55))
    direct_speed = float(config['third'].get('direct_speed', 0.45))
    panel_speed = float(config['third'].get('panel_speed', min(direct_speed, 0.28)))
    auto_exit = bool((config.get('exit') or {}).get('auto_exit', True))
    previous = None
    open_since = None
    non_open_streak = 0

    def guard():
        # 遥控器微调站位不再终止门检测；只响应明确的停止请求。
        if node.stop_requested:
            raise RuntimeError('已取消电梯门检测')

    if auto_enter:
        exit_note = ' → 3 楼后自动出梯' if auto_exit else ''
        print('[门监测] 持续检测中；OPEN 连续 {:.1f} 秒后沿通道直线进梯 {:.2f} m（{:.2f} m/s）、右转 {:.0f}°、再前进 {:.2f} m{}。Ctrl+C 返回终端。'.format(
            open_hold_s, entry_m, direct_speed, entry_turn_deg, after_turn_m, exit_note), flush=True)
    else:
        print('[门监测] 只读持续检测（不自动进梯）。Ctrl+C 返回终端。', flush=True)
    try:
        while not node.stop_requested:
            start = time.monotonic()
            previous = check_door(node, monitor=True, previous=previous, guard=guard)
            if auto_enter:
                if previous == 'OPEN':
                    non_open_streak = 0
                    if open_since is None:
                        open_since = time.monotonic()
                elif previous == 'CLOSED':
                    open_since = None
                    non_open_streak = 0
                else:
                    # Single UNKNOWN frame while door is wide open does not reset hold timer.
                    non_open_streak += 1
                    if non_open_streak >= 2:
                        open_since = None
                if previous == 'OPEN' and open_since is not None and time.monotonic() - open_since >= open_hold_s:
                    heading = corridor_heading(config)
                    use_body = bool(config.get('body_odom')) and node.fresh('body_odom', config['freshness_seconds'])
                    odom_source = 'body' if use_body else 'map'
                    ensure_idle(node, require_map_odom=not use_body)
                    pre_yaw_err = (angle_difference(heading, node.odom['yaw'])
                                   if node.fresh('odom', config['freshness_seconds']) and node.odom is not None
                                   else 0.0)
                    if use_body:
                        entry_yaw = angle_difference(node.body_odom['yaw'] + pre_yaw_err, 0.0)
                        right_yaw = angle_difference(entry_yaw - math.radians(entry_turn_deg), 0.0)
                        print('[门监测] OPEN 连续 {:.1f} 秒，切换至 Go2 本体里程计 ({}) 闭环进梯 {:.2f} m'
                              '（免疫轿厢镜面与无地图导致的激光定位发散）。'.format(
                                  open_hold_s, config['body_odom'], entry_m), flush=True)
                    else:
                        entry_yaw = heading
                        right_yaw = angle_difference(heading - math.radians(entry_turn_deg), 0.0)
                        print('[门监测] OPEN 连续 {:.1f} 秒，未收到本体里程计，沿通道方向 {:.1f}° 回退使用 /ODOM 进梯 {:.2f} m。'.format(
                            open_hold_s, math.degrees(heading), entry_m), flush=True)
                    move_kw = {'odom_source': odom_source} if odom_source == 'body' else {}
                    turn_kw = {'odom_source': odom_source} if odom_source == 'body' else {}
                    if abs(pre_yaw_err) > 0.05:
                        print('[门监测] 进梯前机身航向偏差 {:+.1f}°，先原地回正。'.format(
                            math.degrees(pre_yaw_err)), flush=True)
                        (turn or direct_turn)(node, entry_yaw, max_wz=0.75, yaw_tol=0.03, timeout=5.0, **turn_kw)
                        pause_calm(node, 0.2)
                    (move or direct_move)(node, forward=entry_m, left=0.0, speed=direct_speed,
                                          heading=entry_yaw, lidar_stop_m=0.25, **move_kw)
                    pause_calm(node, 0.25)
                    print('[门监测] 进梯到位，原地右转 {:.0f}° 对准轿厢楼层面板（目标航向 {:.1f}°）。'.format(
                        entry_turn_deg, math.degrees(right_yaw)), flush=True)
                    (turn or direct_turn)(node, right_yaw, **turn_kw)
                    pause_calm(node, 0.25)
                    if after_turn_m > 1e-6:
                        print('[门监测] 右转完成，向数字楼层面板方向前进 {:.2f} m（关闭近墙提前截停，本体里程计慢速闭环）。'.format(after_turn_m), flush=True)
                        (move or direct_move)(node, forward=after_turn_m, left=0.0,
                                              speed=panel_speed,
                                              heading=right_yaw, lidar_stop_m=None,
                                              **move_kw)
                        pause_calm(node, 0.3)
                    ref_pose = node.body_odom if use_body else node.odom
                    disp_pose = node.odom or ref_pose
                    disp_yaw = (heading - math.pi / 2) if node.odom is not None else right_yaw
                    turn_goal = dict(name='elevator_floor_panel', x=disp_pose['x'], y=disp_pose['y'],
                                     z=config['goals'][1]['z'],
                                     quaternion=[0., 0., math.sin(disp_yaw / 2), math.cos(disp_yaw / 2)])
                    ask = confirm or manual_confirm
                    if not ask(node, turn_goal,
                               '[进梯后] 请核验机器狗已在电梯内停稳，并正对数字楼层面板。',
                               third=True,
                               prompt_text='确认已在轿厢内停稳并正对数字楼层面板，必要时遥控微调并松杆。1=开始按 3 楼'):
                        return 0
                    pause_calm(node, 0.3)
                    (press or request_arm)(node, dict(ref_pose), floor=True)
                    if auto_exit:
                        pause_calm(node, 0.4)
                        return exit_elevator(node, config, panel_yaw=right_yaw, odom_source=odom_source,
                                             move=move, turn=turn, watch_cabin=watch_cabin)
                    return 0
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
    parser.add_argument("command", choices=["probe", "preflight", "mission", "continue", "exit", "watch", "door", "door-exit", "check", "pose", "cancel", "move"])
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--preset", default="home", help="pose preset name in mission.json (default: home)")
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
    if args.command in ('mission', 'continue', 'exit', 'door-exit'):
        validate_cabin_door(cabin_door_config(config))
    ex = config.get('exit') or {}
    if args.command == "mission" and not args.execute:
        print(json.dumps(config, indent=2))
        print('[预览] 两点导航 → 人工 1 → DOWN 外呼 → 左移导航 {:.2f} m → '
              '持续监测(OPEN 连续 {:.1f} s 后以 {:.2f} m/s 直线进梯 {:.2f} m、右转 {:.0f}°、前进 {:.2f} m) → '
              '人工确认按 3 楼 → 全自动出梯(后退 {:.2f} m → 右转 {:.0f}° → 轿厢先关门再开门 → {:.2f} m/s 直行 {:.2f} m)。'.format(
                  config['third']['left_offset_m'],
                  config['third'].get('door_open_hold_s', 2.0),
                  config['third'].get('direct_speed', 0.45),
                  config['third']['entry_forward_m'],
                  config['third'].get('turn_right_deg', 92.0),
                  config['third'].get('after_turn_forward_m', 0.55),
                  ex.get('back_m', 0.55),
                  ex.get('turn_right_deg', 90.0),
                  ex.get('forward_speed', 0.45),
                  ex.get('forward_m', 2.00)))
        print('通道方向（点1→点2）：{:.2f}°；第三点示例（按第二点估算）：'.format(
            math.degrees(corridor_heading(config))), third_goal(config))
        print("PREVIEW ONLY. To move: ~/go2.sh elevator --execute")
        return 0
    if args.command == 'continue' and not args.execute:
        print('[预览] 当前停稳位置 → 左移导航 {:.2f} m → 持续检测(OPEN 连续 {:.1f} s) → '
              '以 {:.2f} m/s 进梯 {:.2f} m → 右转 {:.0f}° → 前进 {:.2f} m → 人工确认按 3 楼 → '
              '全自动出梯(后退 {:.2f} m → 右转 {:.0f}° → 轿厢门监测 → 直行 {:.2f} m)。'.format(
                  config['third']['left_offset_m'],
                  config['third'].get('door_open_hold_s', 2.0),
                  config['third'].get('direct_speed', 0.45),
                  config['third']['entry_forward_m'],
                  config['third'].get('turn_right_deg', 92.0),
                  config['third'].get('after_turn_forward_m', 0.55),
                  ex.get('back_m', 0.55),
                  ex.get('turn_right_deg', 90.0),
                  ex.get('forward_m', 2.00)))
        return 0
    if args.command == 'exit' and not args.execute:
        cd = cabin_door_config(config)
        print('[预览] 轿厢出梯独立流程（本体里程计）：后退 {:.2f} m（{:.2f} m/s）→ 原地右转 {:.0f}° → '
              '轿厢门两阶段监测（先关门 {:.1f} s 锁存门距，再开门 {:.1f} s）→ 直行 {:.2f} m（{:.2f} m/s）。'
              '实际执行请加 --execute。'.format(
                  ex.get('back_m', 0.55), ex.get('back_speed', 0.30),
                  ex.get('turn_right_deg', 90.0), cd['closed_hold_s'], cd['open_hold_s'],
                  ex.get('forward_m', 2.00), ex.get('forward_speed', 0.45)))
        return 0
    if args.command == 'move' and not args.execute:
        print('[预览] 直接 {} {:.2f} m，速度上限 {:.2f} m/s{}。实际执行请加 --execute。'.format(
            args.direction, args.distance, args.speed, '（先取消导航目标）' if args.cancel_nav else ''))
        return 0
    lock = None
    if args.command in ("mission", "continue", "exit"):
        if args.command in ("mission", "continue") and (not sys.stdin.isatty() or not os.environ.get('GO2_ARM_SOCKET')):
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
        elif args.command == 'door-exit':
            state, _ = check_cabin_door(node)
            return 2 if state == 'UNKNOWN' else 0
        elif args.command == 'exit':
            end = time.monotonic() + 2.0
            while time.monotonic() < end and not node.fresh('body_odom') and not node.fresh('odom'):
                node.spin(0.05)
            return exit_elevator(node, config)
        elif args.command == 'check':
            print('[只读检查] 不发送导航目标，请先松开遥控器。', flush=True)
            node.wait_stopped()
            print('停稳检查通过，不代表定位正确；请在 RViz 核对实际位置、朝向和地图重合。')
        elif args.command == 'pose':
            if args.preset != 'home':
                raise RuntimeError('暂只支持默认起点预设 home，收到：' + str(args.preset))
            start_pose = config.get('start_pose')
            if not start_pose:
                raise RuntimeError('mission.json 中未配置 start_pose 默认起点')
            return publish_initial_pose(node, start_pose)
        elif args.command == 'watch':
            return watch_door(node, config, auto_enter=False)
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
