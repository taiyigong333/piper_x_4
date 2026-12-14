"""接收 ROS 和 CAN 消息，管理起录触发、短缓存与停止判定。"""
import json
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from realsense2_camera_msgs.msg import Metadata
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from collection_timing import IdleStop, stamp_ns
from hdf5_layout import ARM_SIDES


class Session:
    def __init__(self, args):
        self.args, self.sides = args, ARM_SIDES[args.side]
        self.lock = threading.RLock()
        self.writer = None
        self.fatal = {}
        self.info = {}
        self.partial = None
        self.camera_rx = {}

    def receive_image(self, name, msg):
        # 起录前也检查真实图像回调，不能用节点存在或 CameraInfo 代替 RGB 出图。
        now = time.time_ns()
        with self.lock:
            self.camera_rx[name] = time.monotonic()
            self.accept("cameras/"+name, dict(timestamp_ns=stamp_ns(msg), receive_ns=now), msg)

    def stale_cameras(self):
        with self.lock:
            now = time.monotonic()
            return [name for name in self.args.camera_names
                    if name not in self.camera_rx or now-self.camera_rx[name] > 1.0]

    def cameras_ready(self, timeout=5.0):
        deadline = time.monotonic()+timeout
        while missing := self.stale_cameras():
            if time.monotonic() >= deadline:
                print(f"未开始录制：{missing} 未收到近期 RGB。请检查 camera.log、USB 连接及 "
                      "color_qos=DEFAULT，恢复后重新按回车。", flush=True)
                return False
            if not rclpy.ok():
                raise KeyboardInterrupt
            time.sleep(.05)
        return True

    def arm(self, writer, now):
        with self.lock:
            self.writer, self.ready = writer, now
            self.start = None if self.args.start_on_motion else now
            self.trigger = "manual"
            self.last_can_rx = now
            self.pending = deque(maxlen=16384)
            self.anchors, self.packet, self.positions = {}, {}, {}
            self.idle, self.stop = IdleStop(self.args), False

    def fail(self, key, message):
        with self.lock:
            self.fatal[key] = message
            if self.writer:
                self.writer.fail(key, message)

    def accept(self, key, row, image=None):
        with self.lock:
            if not self.writer:
                return
            ns = row["timestamp_ns"]
            if key.startswith("can/"):
                self.last_can_rx = row["receive_ns"]
            if self.start is None:
                if min(row.get("subframe_ns", [ns])) < self.ready:
                    return
                # 短缓存只用于找回先于触发回调到达、源时间却在起点之后的样本。
                self.pending.append((key, row, image))
                while self.pending and self.pending[0][1]["receive_ns"] < row["receive_ns"]-250_000_000:
                    self.pending.popleft()
                if "/leader/" not in key or not row.get("valid", True):
                    return
                value = np.asarray(row.get("qpos", row.get("width")))
                if not np.isfinite(value).all():
                    return
                anchor, last = self.anchors.get(key, (value, 0))
                if ns <= last:
                    return
                self.anchors[key] = anchor, ns
                if np.max(abs(value-anchor)) <= self.args.idle_threshold:
                    return
                self.start = min(row.get("subframe_ns", [ns]))
                self.trigger = key
                print(f"检测到运动 {key}，开始录制 {self.start}", flush=True)
                while self.pending:
                    self.accept(*self.pending.popleft())
                return
            if ns > 0 and min(row.get("subframe_ns", [ns])) < self.start:
                return
            if row.get("kernel_drops") or row.get("recv_flags"):
                self.writer.fail(key, "内核丢包或截断")
            self.writer.put(key, row, image)
            if self.args.stop_on_idle and key.endswith(("/follower/joint", "/follower/gripper")):
                self.positions[key] = (ns, np.atleast_1d(row.get("qpos", row.get("width"))))
                if len(self.positions) == len(self.sides)*2:
                    stamps, values = zip(*self.positions.values())
                    if max(stamps)-min(stamps) <= self.args.sync_tolerance_ms*1e6:
                        self.stop = self.idle.update(max(stamps), np.concatenate(values))

    def receive_arm(self, side, msg):
        now = time.time_ns()
        seq, pub, rows = json.loads(msg.data)
        with self.lock:
            if not self.writer or pub < self.ready:
                return
            if self.start and side in self.packet and seq != self.packet[side]+1:
                self.writer.fail(side, f"ROS 包序号中断 {self.packet[side]} -> {seq}")
            self.packet[side] = seq
            for key, row in rows.items():
                self.accept(side+"/"+key, dict(row, publish_ns=pub, receive_ns=now, packet=seq))

    def subscribe(self, node):
        for side in self.sides:
            node.create_subscription(String, f"/piper/{side}/samples_v2",
                                     lambda msg, s=side: self.receive_arm(s, msg), 128)
        for view, name in zip(("front", *self.sides), self.args.camera_names):
            topic = getattr(self.args, "img_"+view+"_topic")
            parent = topic.rsplit("/", 1)[0]
            # 大图分片在 BEST_EFFORT 下没有重传，双相机录制使用可靠订阅。
            node.create_subscription(Image, topic, lambda msg, n=name: self.receive_image(n, msg),
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            node.create_subscription(Metadata, parent+"/metadata", lambda msg, n=name: self.accept(
                "metadata/"+n, dict(timestamp_ns=stamp_ns(msg), receive_ns=time.time_ns(),
                                    json_data=msg.json_data)), qos_profile_sensor_data)
            node.create_subscription(CameraInfo, parent+"/camera_info", lambda msg, n=name:
                                     self.info.update({n: dict(k=list(msg.k), d=list(msg.d),
                                                               width=msg.width, height=msg.height,
                                                               model=msg.distortion_model)}),
                                     qos_profile_sensor_data)
