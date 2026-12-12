"""仅用于录制。时间比较和 HDF5 存储均使用整数纳秒。"""
from types import SimpleNamespace

import numpy as np


def stamp_ns(msg):
    if isinstance(msg, tuple):
        return msg[0]  # 无 header 的 PosCmd 在订阅回调中打戳
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def nearest(queue, target):
    # 单调队列只需保留基准两侧各一条，等距时优先较早的样本。
    while len(queue) > 1 and abs(stamp_ns(queue[1]) - target) < abs(stamp_ns(queue[0]) - target):
        queue.popleft()
    return queue[0] if queue else None


def arm_error(name, msg):
    if msg is None:
        return "missing"
    if name.endswith("_pose"):
        pose = msg[1]
        values = [pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw]
        return "" if np.isfinite(values).all() else "invalid_pose"
    fields = [msg.position]
    if name.startswith("follower_"):
        fields.extend([msg.velocity, msg.effort])
    if any(len(v) != 7 or not np.isfinite(v).all() for v in fields):
        return "invalid_joint"
    return ""


def missing_arm(name):
    # 不复制上一帧，否则无法区分等待和通信故障。
    if name.endswith("_pose"):
        return SimpleNamespace(**dict.fromkeys(("x", "y", "z", "roll", "pitch", "yaw"), np.nan))
    nan = np.full(7, np.nan)
    return SimpleNamespace(position=nan, velocity=nan, effort=nan)


class IdleStop:
    def __init__(self, args):
        self.args = args
        self.anchor = None

    def update(self, ns, positions):
        if not self.args.stop_on_idle:
            return False
        if not np.isfinite(positions).all():
            self.anchor = None
            return False
        # 以静止段起点为参照，避免缓慢连续移动被当成静止。
        if (self.anchor is None or ns - self.last > max(100_000_000, 2e9 / self.args.frame_rate)
                or np.max(np.abs(positions - self.anchor)) > self.args.idle_threshold):
            self.anchor = positions.copy()
            self.start = ns
        self.last = ns
        return ns - self.start >= self.args.idle_seconds * 1e9
