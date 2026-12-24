#!/usr/bin/env python3
"""ROS checks and owned Action-goal sequencing; no direct motion publisher."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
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
from policy import CompletionGate, StationaryWindow, validate_config, yaw_of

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
        return ((not require_fresh or self.fresh("command", 0.8)) and self.commands is not None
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

    def wait_stopped(self, goal=None, delay=0.):
        gate = StationaryWindow(self.config, goal)
        earliest = time.monotonic() + delay
        deadline = earliest + (3.0 if goal else 8.0)
        last_rx = None
        ready = False
        warned = False
        while time.monotonic() < deadline:
            self.spin(.05)
            now = time.monotonic()
            if self.stop_requested:
                raise RuntimeError('已取消电梯门检测' if goal else '已取消出发检查')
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
            if now >= earliest and ready:
                print('[停稳通过] ' + gate.reason + '；' + self.pose_text(), flush=True)
                return gate
            if goal and now >= earliest and not warned:
                print('[等待复核] ' + gate.reason + '，最多再等 3 s，不重复发目标。', flush=True)
                warned = True
        raise RuntimeError('停稳未通过：{}；{}。请松开遥控器，检查点云与地图后执行 ~/go2.sh check。'.format(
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


def check_door(node, after_navigation=False):
    config = node.config
    c = config['door']
    goal = config['goals'][-1]

    gate = None

    def check_stationary():
        if node.stop_requested:
            raise RuntimeError('已取消电梯门检测')
        if not after_navigation:
            return
        if node.active_goals() or not node.zero_command(require_fresh=False):
            raise RuntimeError('检测到新目标或非零指令，取消检测：cmd_vel={}'.format(node.commands))
        if not node.fresh('odom', config['freshness_seconds']):
            raise RuntimeError('采集期间定位过期；' + node.pose_text())
        if gate and node.odom['rx'] != gate.samples[-1]['rx']:
            if not gate.observe(node.odom, time.monotonic(), True):
                raise RuntimeError('采集期间停稳失效：' + gate.reason + '；' + node.pose_text())

    check_stationary()
    if after_navigation:
        print('[导航完成] 两点均已确认停稳，等待 {:.1f} s 后采集雷达。'.format(c['delay_seconds']), flush=True)
        gate = node.wait_stopped(goal, c['delay_seconds'])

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
        record_scan(cloud, c, state)
        return state
    finally:
        node.destroy_subscription(sub)


def run_sequence(node, config, preflight=True):
    """Send the next goal only after this goal's final success and stopped-pose gate."""
    validate_door(config['door'])
    if len(config['goals']) != 2:
        raise ValueError('电梯任务必须配置两个导航点')
    if preflight:
        node.mission_preflight()
    handle = None
    pending_accept = None
    try:
        for index, goal in enumerate(config["goals"], 1):
            if node.stop_requested:
                raise RuntimeError("Mission interrupted")
            if node.active_goals():
                raise RuntimeError("A different active goal was detected")
            if any(not node.fresh(key, 2.0) for key in ("lidar", "imu", "odom", "obstacles")):
                raise RuntimeError("Inputs are not fresh before dispatch; remaining goals will NOT be sent")
            request = NavigateToPose.Goal()
            request.pose.header.frame_id = config["frame"]
            request.pose.header.stamp = node.get_clock().now().to_msg()
            p = request.pose.pose.position
            p.x, p.y, p.z = float(goal["x"]), float(goal["y"]), float(goal["z"])
            q = goal["quaternion"]
            norm = math.sqrt(sum(v * v for v in q))
            orientation = request.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = [v / norm for v in q]
            print("Sending goal {}/{}: {} ({:.2f}, {:.2f})".format(
                index, len(config["goals"]), goal["name"], goal["x"], goal["y"]), flush=True)
            pending_accept = node.action.send_goal_async(request)
            handle = node.wait_future(pending_accept, 8)
            pending_accept = None
            if not handle.accepted:
                raise RuntimeError("Goal rejected; remaining goals will NOT be sent")
            own_id = bytes(handle.goal_id.uuid)
            result_future = handle.get_result_async()
            deadline = time.monotonic() + config["goal_timeout"]
            next_report = 0.0
            while not result_future.done():
                node.spin()
                if node.stop_requested:
                    raise RuntimeError("Interrupted")
                if time.monotonic() >= deadline:
                    raise TimeoutError("Goal timeout")
                if node.active_goals(except_id=own_id):
                    raise RuntimeError("Goal was preempted by another client")
                for key in ("lidar", "imu", "odom", "obstacles"):
                    if not node.fresh(key, 2.0):
                        raise RuntimeError("Stream lost during navigation: " + key)
                if time.monotonic() >= next_report and node.odom:
                    distance = math.hypot(node.odom["x"] - goal["x"], node.odom["y"] - goal["y"])
                    print("Goal {} remaining {:.2f} m".format(index, distance), flush=True)
                    next_report = time.monotonic() + 3
            result = result_future.result()
            if result is None or result.status != 4:
                raise RuntimeError("Goal ended with status {}; remaining goals will NOT be sent".format(
                    getattr(result, "status", None)))
            gate = CompletionGate(config, goal)
            gate.result(result.status)
            end = time.monotonic() + config["verification_timeout"]
            last_stamp = None
            verified = False
            while time.monotonic() < end:
                node.spin()
                if node.stop_requested or node.active_goals(except_id=own_id):
                    raise RuntimeError("Interrupted or a different goal became active during verification")
                if node.odom is None:
                    continue
                if not node.fresh("odom", config["freshness_seconds"]):
                    raise RuntimeError("Stale odometry after Action success")
                if node.odom["stamp"] == last_stamp:
                    continue
                last_stamp = node.odom["stamp"]
                if gate.observe(dict(node.odom), time.monotonic(), node.zero_command(require_fresh=False)):
                    verified = True
                    break
            if not verified:
                raise RuntimeError("Action succeeded, but stopped target pose was NOT verified; no next goal")
            print("CONFIRMED goal {}: Action SUCCEEDED + target pose + stopped for {:.1f}s".format(
                index, config["settle_seconds"]), flush=True)
            handle = None
            # Wait for the status stream to reflect the finished owned UUID.
            until = time.monotonic() + 2
            while own_id in node.active_goals() and time.monotonic() < until:
                node.spin()
            if own_id in node.active_goals():
                raise RuntimeError("Action status is not terminal; no next goal")
        state = check_door(node, after_navigation=True)
        print('[任务完成] MISSION COMPLETE: 两点导航和检测流程结束，不执行后续动作。', flush=True)
        return state
    except BaseException:
        if pending_accept is not None:
            try:
                handle = node.wait_future(pending_accept, 8, interruptible=False)
            except Exception:
                print("Goal acceptance unresolved. Use go2.sh cancel and manual control.", flush=True)
        if handle is not None and handle.accepted:
            try:
                cancel = node.wait_future(handle.cancel_goal_async(), 5, interruptible=False)
                print("Owned-goal cancel reply code=" + str(cancel.return_code), flush=True)
                final = node.wait_future(handle.get_result_async(), 5, interruptible=False)
                print("Owned-goal terminal status=" + str(final.status), flush=True)
            except Exception as exc:
                print("Cancel could not be confirmed: " + str(exc), flush=True)
        raise


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["probe", "preflight", "mission", "door", "check", "cancel"])
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--timeout", type=float, default=5)
    args = parser.parse_args()
    config = json.loads((HERE / "mission.json").read_text())
    validate_config(config)
    if args.command in ('mission', 'door'):
        validate_door(config['door'])
    if args.command == "mission" and not args.execute:
        print(json.dumps(config, indent=2))
        print("PREVIEW ONLY. To move: ~/go2.sh elevator --execute")
        return 0
    lock = None
    if args.command == "mission":
        lock = open(str(HERE / "runtime" / "mission.lock"), "a+")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        text = Path("/proc/self/stat").read_text()
        start = text[text.rfind(")") + 2:].split()[19]
        (HERE / "runtime" / "mission_process.json").write_text(json.dumps({"pid": os.getpid(), "start": start}))
    rclpy.init()
    node = Observer(config)
    # Keep ROS alive long enough to send an owned cancellation on Ctrl+C.
    signal.signal(signal.SIGINT, lambda *_: setattr(node, "stop_requested", True))
    signal.signal(signal.SIGTERM, lambda *_: setattr(node, "stop_requested", True))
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
        elif args.command == 'door':
            return 2 if check_door(node) == 'UNKNOWN' else 0
        elif args.command == 'check':
            print('[只读检查] 不发送导航目标，请先松开遥控器。', flush=True)
            node.wait_stopped()
            print('停稳检查通过，不代表定位正确；请在 RViz 核对实际位置、朝向和地图重合。')
        else:
            return 2 if run_sequence(node, config) == 'UNKNOWN' else 0
        return 0
    except (RuntimeError, TimeoutError, KeyboardInterrupt) as exc:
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
