"""Completion policy, independent of ROS so failure cases can be tested."""
import math


def yaw_of(quaternion):
    if len(quaternion) != 4 or not all(math.isfinite(v) for v in quaternion):
        raise ValueError("Invalid quaternion")
    norm = math.sqrt(sum(v * v for v in quaternion))
    if norm < 1e-9:
        raise ValueError("Zero quaternion")
    x, y, z, w = (v / norm for v in quaternion)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def validate_config(config):
    for key in ("xy_tolerance", "goal2_xy_tolerance", "yaw_tolerance", "linear_speed_limit", "angular_speed_limit",
                "settle_seconds", "freshness_seconds", "goal_timeout", "verification_timeout"):
        value = config[key]
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid positive number: " + key)
    if not isinstance(config["minimum_samples"], int) or config["minimum_samples"] < 3:
        raise ValueError("minimum_samples must be at least 3")
    if len(config['goals']) != 2:
        raise ValueError('Expected two fixed goals before the relative third goal')
    # V5.4: 取消 0.10 m / 10 s 近点自动取消及 2 号写死左移；旧字段保留可选兼容校验。
    for key in ('near_goal_distance', 'near_goal_timeout'):
        if key in config and (not math.isfinite(config[key]) or config[key] <= 0):
            raise ValueError('Invalid mission parameter: ' + key)
    if 'fallback_left_m' in config['third'] and (
            not math.isfinite(config['third']['fallback_left_m']) or config['third']['fallback_left_m'] <= 0):
        raise ValueError('Invalid mission parameter: fallback_left_m')
    if 'door_open_hold_s' in config['third'] and (
            not math.isfinite(config['third']['door_open_hold_s']) or config['third']['door_open_hold_s'] <= 0):
        raise ValueError('Invalid mission parameter: door_open_hold_s')
    if 'after_turn_forward_m' in config['third'] and (
            not math.isfinite(config['third']['after_turn_forward_m']) or config['third']['after_turn_forward_m'] < 0):
        raise ValueError('Invalid mission parameter: after_turn_forward_m')
    if 'turn_right_deg' in config['third'] and (
            not isinstance(config['third']['turn_right_deg'], (int, float))
            or not math.isfinite(config['third']['turn_right_deg'])):
        raise ValueError('Invalid mission parameter: turn_right_deg')
    if 'panel_speed' in config['third'] and (
            not math.isfinite(config['third']['panel_speed']) or config['third']['panel_speed'] <= 0):
        raise ValueError('Invalid mission parameter: panel_speed')
    if 'exit' in config:
        ex = config['exit']
        if not isinstance(ex, dict):
            raise ValueError('Invalid exit configuration')
        for key in ('back_m', 'forward_m', 'back_speed', 'forward_speed', 'lidar_stop_m', 'door_watch_interval'):
            if key in ex and (not isinstance(ex[key], (int, float)) or not math.isfinite(ex[key]) or ex[key] <= 0):
                raise ValueError('Invalid exit parameter: ' + key)
        if 'turn_right_deg' in ex and (
                not isinstance(ex['turn_right_deg'], (int, float)) or not math.isfinite(ex['turn_right_deg'])):
            raise ValueError('Invalid exit parameter: turn_right_deg')
    for group, keys in ((config, ('arm_timeout',)),
                        (config['third'], ('left_offset_m', 'entry_forward_m', 'direct_speed',
                                           'xy_tolerance', 'yaw_tolerance', 'goal_timeout',
                                           'verification_timeout', 'door_watch_interval'))):
        for key in keys:
            if not math.isfinite(group[key]) or group[key] <= 0:
                raise ValueError('Invalid mission parameter: ' + key)
    if 'start_pose' in config:
        sp = config['start_pose']
        if not isinstance(sp, dict) or not all(
                isinstance(sp.get(k), (int, float)) and math.isfinite(sp[k]) for k in ('x', 'y', 'z', 'yaw')):
            raise ValueError('Invalid start_pose')
    for goal in config["goals"]:
        if not all(math.isfinite(goal[k]) for k in ("x", "y", "z")):
            raise ValueError("Invalid goal position")
        yaw_of(goal["quaternion"])


class StationaryWindow:
    """Judge rest over a sliding time window, independent of Action success."""

    def __init__(self, config, goal=None):
        self.c = config
        self.goal = goal
        self.samples = []
        self.reason = '等待新的定位样本'
        self.last_stamp = None

    def reset(self, reason):
        self.samples.clear()
        self.reason = reason
        return False

    def observe(self, p, now, quiet):
        c = self.c
        if not quiet:
            return self.reset('收到非零速度指令')
        if not p or p['frame'] != c['frame']:
            return self.reset('缺少地图坐标系定位')
        if not all(math.isfinite(p[k]) for k in ('x', 'y', 'yaw', 'speed', 'stamp', 'rx')):
            return self.reset('定位数值无效')
        if not 0 <= now - p['rx'] <= c['freshness_seconds']:
            return self.reset('定位数据过期 {:.2f} s'.format(now - p['rx']))
        if self.last_stamp is not None and p['stamp'] <= self.last_stamp:
            return self.reset('定位时间戳未递增')
        self.last_stamp = p['stamp']
        if self.goal:
            distance = math.hypot(p['x'] - self.goal['x'], p['y'] - self.goal['y'])
            angle = abs(angle_difference(p['yaw'], yaw_of(self.goal['quaternion'])))
            if distance > c['xy_tolerance'] or angle > c['yaw_tolerance']:
                return self.reset('终点偏差 {:.3f} m / {:.3f} rad'.format(distance, angle))
        if p['speed'] > c['linear_speed_limit']:
            return self.reset('定位速度 {:.3f} m/s 超过 {:.3f}'.format(p['speed'], c['linear_speed_limit']))
        if self.samples:
            prev = self.samples[-1]
            dt, ds = p['rx'] - prev['rx'], p['stamp'] - prev['stamp']
            if dt <= 0 or max(dt, ds) > c['freshness_seconds']:
                return self.reset('定位采样间断 {:.3f} s'.format(max(dt, ds)))
        self.samples.append(p)
        duration = c['settle_seconds']
        while len(self.samples) > 1 and p['rx'] - self.samples[1]['rx'] >= duration:
            self.samples.pop(0)
        first = self.samples[0]
        if (len(self.samples) < c['minimum_samples'] or p['rx'] - first['rx'] < duration
                or p['stamp'] - first['stamp'] < .8 * duration):
            return False
        # Compare the spread of the whole window, not millimetres / callback jitter.
        xs = [s['x'] for s in self.samples]
        ys = [s['y'] for s in self.samples]
        angles = [angle_difference(s['yaw'], first['yaw']) for s in self.samples]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        turn = max(angles) - min(angles)
        self.reason = '窗口位置跨度 {:.3f} m，航向跨度 {:.3f} rad'.format(span, turn)
        return (span <= .8 * duration * c['linear_speed_limit']
                and turn <= .8 * duration * c['angular_speed_limit'])


class CompletionGate:
    """Require an owned SUCCEEDED result and fresh post-result stopped poses."""

    def __init__(self, config, goal):
        self.config = config
        self.goal = goal
        self.target_yaw = yaw_of(goal["quaternion"])
        self.result_status = None
        self.samples = []

    def result(self, status):
        self.result_status = status
        self.samples = []

    def observe(self, sample, now, command_is_zero):
        c = self.config
        values = [sample[k] for k in ("x", "y", "yaw", "speed", "rx", "stamp")]
        valid = (self.result_status == 4 and sample["frame"] == c["frame"]
                 and all(math.isfinite(v) for v in values)
                 and 0 <= now - sample["rx"] <= c["freshness_seconds"]
                 and command_is_zero
                 and sample["speed"] <= c["linear_speed_limit"]
                 and math.hypot(sample["x"] - self.goal["x"], sample["y"] - self.goal["y"])
                 <= c["xy_tolerance"]
                 and abs(angle_difference(sample["yaw"], self.target_yaw)) <= c["yaw_tolerance"])
        if not valid:
            self.samples = []
            return False
        if self.samples:
            previous = self.samples[-1]
            dt = sample["rx"] - previous["rx"]
            if sample["stamp"] <= previous["stamp"] or dt <= 0 or dt > c["freshness_seconds"]:
                self.samples = []
                return False
            position_speed = math.hypot(sample["x"] - previous["x"], sample["y"] - previous["y"]) / dt
            rotation_speed = abs(angle_difference(sample["yaw"], previous["yaw"])) / dt
            if position_speed > c["linear_speed_limit"] or rotation_speed > c["angular_speed_limit"]:
                self.samples = []
                return False
        self.samples.append(sample)
        return (len(self.samples) >= c["minimum_samples"]
                and self.samples[-1]["rx"] - self.samples[0]["rx"] >= c["settle_seconds"])
