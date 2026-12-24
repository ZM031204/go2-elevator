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
    for key in ("xy_tolerance", "yaw_tolerance", "linear_speed_limit", "angular_speed_limit",
                "settle_seconds", "freshness_seconds", "goal_timeout", "verification_timeout"):
        value = config[key]
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid positive number: " + key)
    if not isinstance(config["minimum_samples"], int) or config["minimum_samples"] < 3:
        raise ValueError("minimum_samples must be at least 3")
    if not config["goals"]:
        raise ValueError("Mission contains no goals")
    for goal in config["goals"]:
        if not all(math.isfinite(goal[k]) for k in ("x", "y", "z")):
            raise ValueError("Invalid goal position")
        yaw_of(goal["quaternion"])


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
