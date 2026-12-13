from collections import deque
import threading
import time

import cv2
import dm_env
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from piper_msgs.msg import PiperStatusMsg, PosCmd
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Header, Int32, String

from collection_logs import progress
from collection_timing import IdleStop, arm_error, missing_arm, nearest, stamp_ns
from hdf5_layout import ARM_SIDES
from ros_runtime import BackgroundExecutor, WallRate


# 保留 get_collection_frame 的字段顺序，同时从同一份定义创建订阅和同步队列。
# 每项依次为话题配置字段前缀、队列名、消息类型、侧别。
COLLECTION_STREAMS = (
    ("img_front", "front_image_queue", Image, "front"),
    ("img_left", "left_image_queue", Image, "left"),
    ("img_right", "right_image_queue", Image, "right"),
    ("img_front_depth", "front_depth_image_queue", Image, "front"),
    ("img_left_depth", "left_depth_image_queue", Image, "left"),
    ("img_right_depth", "right_depth_image_queue", Image, "right"),
    ("follower_arm_left", "follower_left_arm_queue", JointState, "left"),
    ("follower_arm_right", "follower_right_arm_queue", JointState, "right"),
    ("follower_arm_left_pose", "follower_arm_left_pose_queue", PosCmd, "left"),
    ("follower_arm_right_pose", "follower_arm_right_pose_queue", PosCmd, "right"),
    ("leader_arm_left", "leader_left_arm_queue", JointState, "left"),
    ("leader_arm_right", "leader_right_arm_queue", JointState, "right"),
)


class RosOperator:
    queue_size_limit = 2000
    image_queue_limit = 8
    default_leader_move_duration = 3.0
    default_leader_move_rate_hz = 10
    teach_publish_repeats = 3
    teach_publish_interval = 0.05
    teach_mode_settle_time = 0.5
    teach_config_settle_time = 2.0

    def __init__(self, args, mode):
        self.args = args
        if mode not in {"collection", "inference", "dagger"}:
            raise ValueError(f"Unsupported RosOperator mode: {mode}")
        self.mode = mode
        self.is_dagger = mode == "dagger"
        if mode == "collection":
            self.collection_ready = threading.Condition()
            self.collection_sides = ARM_SIDES[getattr(args, "side", "both")]
            self.collection_streams = {
                name: (queue, msg_type)
                for name, queue, msg_type, side in COLLECTION_STREAMS
                if (side == "front" or side in self.collection_sides)
                and (args.use_depth_image or not name.endswith("_depth"))
            }
        self.bridge = CvBridge()

        self.follower_arm_left_publisher = None
        self.follower_arm_right_publisher = None
        self.follower_arm_left_pose_publisher = None
        self.follower_arm_right_pose_publisher = None
        self._leader_cmd_left_pub = None
        self._leader_cmd_right_pub = None
        self.follower_arm_publish_thread = None
        self.follower_arm_publish_lock = threading.Lock()
        self.follower_arm_publish_lock.acquire()

        self._init_queues()
        self.init_ros()
        self.executor = BackgroundExecutor(self.node)

    def close(self):
        self.executor.close()
        self.node.destroy_node()

    def _queue_attribute_names(self):
        if self.mode == "collection":
            return [queue for queue, _ in self.collection_streams.values()]
        queue_names = [
            "front_image_queue",
            "left_image_queue",
            "right_image_queue",
            "follower_left_arm_queue",
            "follower_right_arm_queue",
        ]

        if self.args.use_depth_image:
            queue_names.extend(
                [
                    "front_depth_image_queue",
                    "left_depth_image_queue",
                    "right_depth_image_queue",
                ]
            )

        queue_names.extend(["follower_arm_left_pose_queue", "follower_arm_right_pose_queue"])
        if self.is_dagger:
            queue_names.extend(["leader_left_arm_queue", "leader_right_arm_queue"])
        return queue_names

    def _init_queues(self):
        self.recording = False
        self.episode_start_ns = None
        self.motion_anchors = {}
        self.armed = False
        self.raw_streams = {}
        self.status_samples = {}
        self.stamp_errors = {}
        self.last_received_ns = {}
        # 与固定相机缓存等长。单调钟只用于等待预算，不替换 ROS 采样时间。
        self.front_arrivals = deque(maxlen=self.image_queue_limit)
        self.last_collection_ns = None
        for attr_name in self._queue_attribute_names():
            limit = self.queue_size_limit
            if self.mode == "collection" and "image" in attr_name:
                # 组帧只需要近期图像，缺一路输入时也要限制其余相机占用的内存。
                limit = self.image_queue_limit
            setattr(self, attr_name, deque(maxlen=limit))

    def init(self):
        self.reset()

    def reset(self, start_ns=None):
        if self.mode == "collection":
            with self.collection_ready:
                self._init_queues()
                self.episode_start_ns = start_ns
                self.status_samples = {side: [] for side in getattr(self, "collection_sides", ())}
                if getattr(self.args, "record_raw", False):
                    self.raw_streams = {name: [] for name in self.collection_streams if not name.startswith("img_")}
                if getattr(self.args, "camera_diagnostics", False):
                    for name in self.collection_streams:
                        if name.startswith("img_"):
                            self.raw_streams[name] = []
                self.armed = getattr(self.args, "start_on_motion", False)
                self.recording = True
        else:
            self._init_queues()

    def _make_queue_callback(self, attr_name, stamp_now=False):
        stream = next((k for k, (attr, _) in getattr(self, "collection_streams", {}).items()
                       if attr == attr_name), None)

        def _callback(msg):
            data = (self.node.get_clock().now().nanoseconds, msg) if stamp_now else msg
            if self.mode == "collection":
                with self.collection_ready:
                    ns = stamp_ns(data)
                    # 回车时仍有在途的曝光帧。按源时间排除录制起点之前的样本。
                    if self.episode_start_ns is not None and ns < self.episode_start_ns:
                        return
                    # 准备阶段只观察有效主臂广播。相机、状态、高频流均不记录起动前的数据。
                    if self.armed:
                        if not stream or not stream.startswith("leader_arm_") or ns <= 0 or arm_error(stream, data):
                            return
                        pos = np.asarray(data.position)
                        anchor, last = self.motion_anchors.get(stream, (pos.copy(), 0))
                        if ns <= last:
                            return
                        self.motion_anchors[stream] = (anchor, ns)
                        if np.max(np.abs(pos-anchor)) <= self.args.idle_threshold:
                            return
                        self.episode_start_ns = ns
                        self.armed = False
                        print(f"检测到主臂运动，开始采集 {ns} ns", flush=True)
                    # 在去重前只留时间戳，避免缓存第二份图像。
                    diagnostic = stream in self.raw_streams and stream.startswith("img_")
                    if self.recording and diagnostic:
                        self.raw_streams[stream].append(ns)
                    if ns <= self.last_received_ns.get(attr_name, 0):
                        if attr_name not in self.stamp_errors:
                            print(f"时间戳无效、重复或倒退，丢弃 {attr_name} {ns}")
                        self.stamp_errors[attr_name] = "invalid_timestamp"
                        return
                    self.stamp_errors.pop(attr_name, None)
                    self.last_received_ns[attr_name] = ns
                    # 在最近邻匹配丢弃多余关节样本前独立保留每个新时间戳。
                    if self.recording and stream in self.raw_streams and not diagnostic:
                        self.raw_streams[stream].append(data)
                    if stream == "img_front":
                        self.front_arrivals.append((ns, time.monotonic()))
                    getattr(self, attr_name).append(data)
                    self.collection_ready.notify()
            else:
                getattr(self, attr_name).append(data)

        return _callback

    def _status_callback(self, side):
        def append(msg):
            with self.collection_ready:
                if self.recording and not self.armed:
                    self.status_samples[side].append(
                        (self.node.get_clock().now().nanoseconds, msg.arm_status, msg.err_code))
        return append

    def _register_subscribers(self, subscriber_specs):
        for topic, msg_type, callback in subscriber_specs:
            # RealSense 的传感器话题允许 best-effort 发布端。
            qos = qos_profile_sensor_data if msg_type is Image else 1000
            self.node.create_subscription(msg_type, topic, callback, qos)

    def _get_msg_stamp(self, msg):
        if isinstance(msg, tuple):
            return msg[0] * 1e-9
        stamp = msg.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    def _format_sync_failure(self, stream_map, frame_time=None):
        missing_streams = []
        stale_streams = []
        stream_states = []
        for name, queue in stream_map.items():
            if len(queue) == 0:
                missing_streams.append(name)
                stream_states.append(f"{name}:len=0")
                continue
            latest_stamp = self._get_msg_stamp(queue[-1])
            if frame_time is not None and latest_stamp < frame_time:
                stale_streams.append(f"{name}={latest_stamp:.6f}")
            if frame_time is None:
                stream_states.append(f"{name}:len={len(queue)},latest={latest_stamp:.6f}")
            else:
                stream_states.append(
                    f"{name}:len={len(queue)},latest={latest_stamp:.6f},delta={latest_stamp - frame_time:+.4f}s"
                )

        details = []
        if frame_time is not None:
            details.append(f"frame_time={frame_time:.6f}")
        if missing_streams:
            details.append("missing=" + ",".join(missing_streams))
        if stale_streams:
            details.append("stale=" + ",".join(stale_streams))
        if stream_states:
            details.append("streams=[" + "; ".join(stream_states) + "]")
        return " | ".join(details) if details else "unknown sync state"

    def _resolve_frame_time(self, camera_queues):
        return min(self._get_msg_stamp(queue[-1]) for queue in camera_queues)

    def _validate_stream_sync(self, stream_map, frame_time):
        for queue in stream_map.values():
            if len(queue) == 0 or self._get_msg_stamp(queue[-1]) < frame_time:
                return False
        return True

    def _pop_synced_message(self, queue, frame_time):
        while self._get_msg_stamp(queue[0]) < frame_time:
            queue.popleft()
        return queue.popleft()

    def _pop_synced_image(self, queue, frame_time):
        return self.bridge.imgmsg_to_cv2(self._pop_synced_message(queue, frame_time), "passthrough")

    def _collection_depth(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        if image.dtype != np.uint16:
            raise ValueError(f"Expected uint16 depth image, got {image.dtype}")
        if image.shape == (480, 640):
            return image
        # 旧相机只有 400 行有效深度，保留原版上下补零的位置和像素值。
        if image.shape == (400, 640):
            return cv2.copyMakeBorder(image, 40, 40, 0, 0, cv2.BORDER_CONSTANT, value=0)
        if image.ndim != 2:
            raise ValueError(f"深度图必须为二维，收到 {image.shape}")
        return image

    def _peek_latest_message(self, queue):
        return queue[-1]

    def _peek_latest_image(self, queue, border_padding=None):
        image = self.bridge.imgmsg_to_cv2(queue[-1], "passthrough")
        if border_padding is not None:
            top, bottom, left, right = border_padding
            image = cv2.copyMakeBorder(image, top, bottom, left, right, cv2.BORDER_CONSTANT, value=0)
        return image

    def _format_zero_value_failure(self, named_values):
        zero_fields = [name for name, values in named_values if np.allclose(values, 0.0)]
        if not zero_fields:
            return None
        return "all_zero=" + ",".join(zero_fields)

    def _build_single_arm_pose(self, follower_arm_pose, follower_arm_joint_state):
        return np.array(
            [
                follower_arm_pose.x,
                follower_arm_pose.y,
                follower_arm_pose.z,
                follower_arm_pose.roll,
                follower_arm_pose.pitch,
                follower_arm_pose.yaw,
                follower_arm_joint_state.position[-1],
            ]
        )

    def build_follower_arm_pose(self, follower_arm_left_pose, follower_arm_right_pose, follower_arm_left, follower_arm_right):
        left_pose = self._build_single_arm_pose(follower_arm_left_pose, follower_arm_left)
        right_pose = self._build_single_arm_pose(follower_arm_right_pose, follower_arm_right)
        return np.concatenate((left_pose, right_pose), axis=0)

    def _camera_queues(self):
        camera_queues = [self.front_image_queue, self.left_image_queue, self.right_image_queue]
        if self.args.use_depth_image:
            camera_queues.extend(
                [
                    self.front_depth_image_queue,
                    self.left_depth_image_queue,
                    self.right_depth_image_queue,
                ]
            )
        return camera_queues

    def _inference_stream_map(self):
        stream_map = {
            "img_front": self.front_image_queue,
            "img_left": self.left_image_queue,
            "img_right": self.right_image_queue,
            "follower_arm_left": self.follower_left_arm_queue,
            "follower_arm_right": self.follower_right_arm_queue,
            "follower_arm_left_pose": self.follower_arm_left_pose_queue,
            "follower_arm_right_pose": self.follower_arm_right_pose_queue,
        }
        if self.args.use_depth_image:
            stream_map.update(
                {
                    "img_front_depth": self.front_depth_image_queue,
                    "img_left_depth": self.left_depth_image_queue,
                    "img_right_depth": self.right_depth_image_queue,
                }
            )
        return stream_map

    def get_collection_frame(self, timeout=0.0):
        deadline = time.monotonic() + timeout
        with self.collection_ready:
            streams = {name: getattr(self, queue) for name, (queue, _) in self.collection_streams.items()}
            tolerance = round(getattr(self.args, "sync_tolerance_ms", 20) * 1e6)
            cameras = [name for name in streams if name.startswith("img_")]
            front = streams["img_front"]
            while True:
                now = time.monotonic()
                wait = deadline - now
                if front:
                    target = stamp_ns(front[0])
                    # 从入队开始计时，主臂停发时多帧可并行等待，避免 60 Hz 下逐帧累加 20 ms。
                    arrival = next((at for ns, at in self.front_arrivals if ns == target), now)
                    arm_deadline = arrival + tolerance / 1e9
                    # 相机缺帧时不拼接旧图。若下一张已经太晚，直接推进基准。
                    candidates = {name: nearest(q, target) for name, q in streams.items()}
                    offsets = {k: stamp_ns(v) - target for k, v in candidates.items() if v is not None}
                    if any(abs(offsets.get(k, 0)) > tolerance and stamp_ns(streams[k][-1]) > target
                           for k in cameras):
                        front.popleft()
                        continue
                    images_ready = all(k in offsets and abs(offsets[k]) <= tolerance for k in cameras)
                    caught_up = all(q and stamp_ns(q[-1]) >= target for q in streams.values())
                    if images_ready and (caught_up or now >= arm_deadline):
                        messages, errors, stamps = {}, {}, {}
                        for name, queue in streams.items():
                            msg = candidates[name]
                            if name not in cameras:
                                error = arm_error(name, msg)
                                # 主臂恢复广播时不能把下一周期的目标提前消耗在暂停帧。
                                future_limit = tolerance
                                if name.startswith("leader_arm_"):
                                    future_limit = min(tolerance, 500_000_000 / self.args.frame_rate)
                                if msg is not None and not -tolerance <= offsets[name] <= future_limit:
                                    error = "out_of_sync"
                                if error:
                                    attr = self.collection_streams[name][0]
                                    errors[name] = self.stamp_errors.get(attr, error)
                                    stamps[name] = -1
                                    messages[name] = None
                                    continue
                            messages[name] = queue.popleft()
                            stamps[name] = stamp_ns(msg)
                        self.last_collection_ns = stamps
                        self.collection_errors = errors
                        self.future_streams = {k for k in errors if offsets.get(k, 0) > 0}
                        break
                    if images_ready:
                        wait = min(wait, arm_deadline - now)
                if wait <= 0:
                    return False, self._format_sync_failure(streams, stamp_ns(front[0]) * 1e-9 if front else None)
                self.collection_ready.wait(wait)

        # 图像转换放在锁外，订阅线程可继续接收下一帧。
        frame = {}
        for name, msg in messages.items():
            _, msg_type = self.collection_streams[name]
            if msg is None:
                frame[name] = missing_arm(name)
            elif name.endswith("_depth"):
                frame[name] = self._collection_depth(msg)
            elif msg_type is Image:
                frame[name] = self.bridge.imgmsg_to_cv2(msg, "passthrough")
            else:
                frame[name] = msg[1] if msg_type is PosCmd else msg
        return True, tuple(frame.get(name) for name, _, _, _ in COLLECTION_STREAMS)

    def get_inference_frame(self):
        stream_map = self._inference_stream_map()
        if any(len(queue) == 0 for queue in stream_map.values()):
            return False, self._format_sync_failure(stream_map)

        frame_time = self._resolve_frame_time(self._camera_queues())
        if not self._validate_stream_sync(stream_map, frame_time):
            return False, self._format_sync_failure(stream_map, frame_time)

        img_front = self._pop_synced_image(self.front_image_queue, frame_time)
        img_left = self._pop_synced_image(self.left_image_queue, frame_time)
        img_right = self._pop_synced_image(self.right_image_queue, frame_time)
        follower_arm_left = self._pop_synced_message(self.follower_left_arm_queue, frame_time)
        follower_arm_right = self._pop_synced_message(self.follower_right_arm_queue, frame_time)
        _, follower_arm_left_pose = self._pop_synced_message(self.follower_arm_left_pose_queue, frame_time)
        _, follower_arm_right_pose = self._pop_synced_message(self.follower_arm_right_pose_queue, frame_time)

        img_front_depth = None
        img_left_depth = None
        img_right_depth = None
        if self.args.use_depth_image:
            img_front_depth = self._pop_synced_image(self.front_depth_image_queue, frame_time)
            img_left_depth = self._pop_synced_image(self.left_depth_image_queue, frame_time)
            img_right_depth = self._pop_synced_image(self.right_depth_image_queue, frame_time)

        return (
            True,
            (
                img_front,
                img_left,
                img_right,
                img_front_depth,
                img_left_depth,
                img_right_depth,
                follower_arm_left,
                follower_arm_right,
                follower_arm_left_pose,
                follower_arm_right_pose,
            ),
        )

    def get_latest_inference_frame(self):
        stream_map = self._inference_stream_map()
        if any(len(queue) == 0 for queue in stream_map.values()):
            return False, self._format_sync_failure(stream_map)

        img_front = self._peek_latest_image(self.front_image_queue)
        img_left = self._peek_latest_image(self.left_image_queue)
        img_right = self._peek_latest_image(self.right_image_queue)
        follower_arm_left = self._peek_latest_message(self.follower_left_arm_queue)
        follower_arm_right = self._peek_latest_message(self.follower_right_arm_queue)
        _, follower_arm_left_pose = self._peek_latest_message(self.follower_arm_left_pose_queue)
        _, follower_arm_right_pose = self._peek_latest_message(self.follower_arm_right_pose_queue)

        img_front_depth = None
        img_left_depth = None
        img_right_depth = None
        if self.args.use_depth_image:
            img_front_depth = self._peek_latest_image(self.front_depth_image_queue)
            img_left_depth = self._peek_latest_image(self.left_depth_image_queue)
            img_right_depth = self._peek_latest_image(self.right_depth_image_queue)

        return (
            True,
            (
                img_front,
                img_left,
                img_right,
                img_front_depth,
                img_left_depth,
                img_right_depth,
                follower_arm_left,
                follower_arm_right,
                follower_arm_left_pose,
                follower_arm_right_pose,
            ),
        )

    def get_frame(self):
        if self.mode == "collection":
            return self.get_collection_frame()
        return self.get_inference_frame()

    def get_dagger_frame(self):
        """Time-synced frame for DAgger data collection.

        Returns the same fields as get_collection_frame() but can be called from
        a dagger-mode RosOperator.
        Leader arm positions are recorded as DAgger actions; follower positions
        and images are recorded as observations.
        """
        stream_map = {
            "img_front": self.front_image_queue,
            "img_left": self.left_image_queue,
            "img_right": self.right_image_queue,
            "leader_arm_left": self.leader_left_arm_queue,
            "leader_arm_right": self.leader_right_arm_queue,
            "follower_arm_left": self.follower_left_arm_queue,
            "follower_arm_right": self.follower_right_arm_queue,
            "follower_arm_left_pose": self.follower_arm_left_pose_queue,
            "follower_arm_right_pose": self.follower_arm_right_pose_queue,
        }
        if any(len(queue) == 0 for queue in stream_map.values()):
            return False, self._format_sync_failure(stream_map)

        frame_time = self._resolve_frame_time(self._camera_queues())
        if not self._validate_stream_sync(stream_map, frame_time):
            return False, self._format_sync_failure(stream_map, frame_time)

        img_front = self._pop_synced_image(self.front_image_queue, frame_time)
        img_left = self._pop_synced_image(self.left_image_queue, frame_time)
        img_right = self._pop_synced_image(self.right_image_queue, frame_time)
        leader_arm_left = self._pop_synced_message(self.leader_left_arm_queue, frame_time)
        leader_arm_right = self._pop_synced_message(self.leader_right_arm_queue, frame_time)
        follower_arm_left = self._pop_synced_message(self.follower_left_arm_queue, frame_time)
        follower_arm_right = self._pop_synced_message(self.follower_right_arm_queue, frame_time)
        _, follower_arm_left_pose = self._pop_synced_message(self.follower_arm_left_pose_queue, frame_time)
        _, follower_arm_right_pose = self._pop_synced_message(self.follower_arm_right_pose_queue, frame_time)

        return (
            True,
            (
                img_front,
                img_left,
                img_right,
                None,  # depth (unused)
                None,
                None,
                follower_arm_left,
                follower_arm_right,
                follower_arm_left_pose,
                follower_arm_right_pose,
                leader_arm_left,
                leader_arm_right,
            ),
        )

    def init_ros(self):
        node_name = "record_episodes" if self.mode == "collection" else "joint_state_publisher"
        self.node = Node(node_name)

        if self.mode == "collection":
            for side in self.collection_sides:
                self.node.create_subscription(PiperStatusMsg, getattr(self.args, f"follower_arm_{side}_status_topic"),
                                              self._status_callback(side), 100)
            self._register_subscribers(
                (getattr(self.args, f"{name}_topic"), msg_type, self._make_queue_callback(queue, msg_type is PosCmd))
                for name, (queue, msg_type) in self.collection_streams.items()
            )
            return

        subscriber_specs = [
            (self.args.img_front_topic, Image, self._make_queue_callback("front_image_queue")),
            (self.args.img_left_topic, Image, self._make_queue_callback("left_image_queue")),
            (self.args.img_right_topic, Image, self._make_queue_callback("right_image_queue")),
            (self.args.follower_arm_left_topic, JointState, self._make_queue_callback("follower_left_arm_queue")),
            (self.args.follower_arm_right_topic, JointState, self._make_queue_callback("follower_right_arm_queue")),
        ]
        if self.args.use_depth_image:
            subscriber_specs.extend(
                [
                    (self.args.img_front_depth_topic, Image, self._make_queue_callback("front_depth_image_queue")),
                    (self.args.img_left_depth_topic, Image, self._make_queue_callback("left_depth_image_queue")),
                    (self.args.img_right_depth_topic, Image, self._make_queue_callback("right_depth_image_queue")),
                ]
            )

        subscriber_specs.extend(
            [
                (
                    self.args.follower_arm_left_pose_topic,
                    PosCmd,
                    self._make_queue_callback("follower_arm_left_pose_queue", True),
                ),
                (
                    self.args.follower_arm_right_pose_topic,
                    PosCmd,
                    self._make_queue_callback("follower_arm_right_pose_queue", True),
                ),
            ]
        )
        if self.is_dagger:
            subscriber_specs.extend(
                [
                    (self.args.leader_arm_left_topic, JointState, self._make_queue_callback("leader_left_arm_queue")),
                    (self.args.leader_arm_right_topic, JointState, self._make_queue_callback("leader_right_arm_queue")),
                ]
            )

        self._register_subscribers(subscriber_specs)

        if self.mode in {"inference", "dagger"}:
            left_cmd_topic = getattr(self.args, "follower_cmd_left_topic", self.args.leader_arm_left_topic)
            right_cmd_topic = getattr(self.args, "follower_cmd_right_topic", self.args.leader_arm_right_topic)
            self.follower_arm_left_publisher = self.node.create_publisher(JointState, left_cmd_topic, 10)
            self.follower_arm_right_publisher = self.node.create_publisher(JointState, right_cmd_topic, 10)
            self.follower_arm_left_pose_publisher = self.node.create_publisher(PosCmd, self.args.pos_cmd_left_topic, 10)
            self.follower_arm_right_pose_publisher = self.node.create_publisher(PosCmd, self.args.pos_cmd_right_topic, 10)

            if self.is_dagger:
                self._teach_enable_left_pub = self.node.create_publisher(
                    Bool, getattr(self.args, "teach_leader_enable_left_topic", "/teach/leader_enable_left"), 10
                )
                self._teach_enable_right_pub = self.node.create_publisher(
                    Bool, getattr(self.args, "teach_leader_enable_right_topic", "/teach/leader_enable_right"), 10
                )
                self._teach_config_left_pub = self.node.create_publisher(
                    String, getattr(self.args, "teach_leader_config_left_topic", "/teach/leader_config_left"), 10
                )
                self._teach_config_right_pub = self.node.create_publisher(
                    String, getattr(self.args, "teach_leader_config_right_topic", "/teach/leader_config_right"), 10
                )
                self._teach_mode_left_pub = self.node.create_publisher(
                    Int32, getattr(self.args, "teach_leader_mode_left_topic", "/teach/teach_mode_left"), 10
                )
                self._teach_mode_right_pub = self.node.create_publisher(
                    Int32, getattr(self.args, "teach_leader_mode_right_topic", "/teach/teach_mode_right"), 10
                )
                self._leader_cmd_left_pub = self.node.create_publisher(
                    JointState, getattr(self.args, "leader_cmd_left_topic", "/leader_cmd/joint_left"), 10
                )
                self._leader_cmd_right_pub = self.node.create_publisher(
                    JointState, getattr(self.args, "leader_cmd_right_topic", "/leader_cmd/joint_right"), 10
                )

    def process(self, keyboard_handler):
        """
        默认按空格结束，显式开启静止停录后也可由计时触发。
        Returns: (timesteps, actions, user_choice)
            - user_choice: 's' to save, 'q' to discard
        """
        timesteps = []
        actions = []
        count = 0

        previous_leaders = {}
        idle = IdleStop(self.args)
        auto_stop = False
        rate = WallRate(self.args.frame_rate)
        last_warning = None
        last_progress = time.monotonic()
        last_frame_time = last_sync_report = time.monotonic()

        print("已准备，等待主臂目标变化，空格可结束" if self.armed else "开始录制")

        while rclpy.ok():
            key = keyboard_handler.get_key()
            if key == " " or auto_stop:
                with self.collection_ready:
                    self.recording = False
                    self.armed = False
                print("停止原因：静止计时达到阈值" if auto_stop else "停止原因：收到空格")
                print(f"已采集 {len(timesteps)} 组观测 · s 保存 / q 丢弃", flush=True)
                choice = keyboard_handler.wait_for_key(["s", "q", "S", "Q"])
                choice = choice.lower()
                print(choice)
                return timesteps, actions, choice

            success, result = self.get_collection_frame(timeout=min(rate.period, 0.1))
            if not success:
                now = time.monotonic()
                if self.armed:
                    last_frame_time = now
                    continue
                if now - max(last_frame_time, last_sync_report) >= 1:
                    print(f"连续 {now - last_frame_time:.1f}s 未组帧：{result}")
                    for name, (queue, _) in self.collection_streams.items():
                        if not getattr(self, queue):
                            topic = getattr(self.args, f"{name}_topic")
                            print(f"  {name} -> {topic}，发布者数={self.node.count_publishers(topic)}")
                    last_sync_report = now
                continue

            (
                img_front,
                img_left,
                img_right,
                img_front_depth,
                img_left_depth,
                img_right_depth,
                follower_arm_left,
                follower_arm_right,
                follower_arm_left_pose,
                follower_arm_right_pose,
                leader_arm_left,
                leader_arm_right,
            ) = result

            last_frame_time = time.monotonic()
            rgb = (image for image in (img_front, img_left, img_right) if image is not None)
            observation = {"images": dict(zip(self.args.camera_names, rgb))}
            if self.args.use_depth_image:
                depth = (image for image in (img_front_depth, img_left_depth, img_right_depth) if image is not None)
                observation["images_depth"] = dict(zip(self.args.camera_names, depth))

            followers = {"left": follower_arm_left, "right": follower_arm_right}
            poses = {"left": follower_arm_left_pose, "right": follower_arm_right_pose}
            leaders = {"left": leader_arm_left, "right": leader_arm_right}
            observation["timestamps"] = self.last_collection_ns
            observation["errors"] = self.collection_errors
            observation["future_streams"] = self.future_streams
            if self.collection_errors != last_warning:
                if self.collection_errors and all(
                        name.startswith("leader_arm_") and reason in ("missing", "out_of_sync")
                        for name, reason in self.collection_errors.items()):
                    print(f"第 {count} 帧主臂暂无同步目标，继续录制，保存时核验等待状态", flush=True)
                elif self.collection_errors:
                    print(f"第 {count} 帧缺报或异常 {self.collection_errors}，继续录制，保存时判定等待或隔离", flush=True)
                elif last_warning:
                    print(f"第 {count} 帧恢复同步")
                last_warning = self.collection_errors

            for key, field in (("qpos", "position"), ("qvel", "velocity"), ("effort", "effort")):
                observation[key] = np.concatenate(
                    [getattr(followers[side], field) for side in self.collection_sides]
                )
            observation["eef_pose"] = np.concatenate([
                self._build_single_arm_pose(poses[side], followers[side]) for side in self.collection_sides
            ])
            action = np.concatenate([leaders[side].position for side in self.collection_sides])
            observation["leader/qpos"] = action
            velocities, efforts = [], []
            for side in self.collection_sides:
                msg = leaders[side]
                stamp = self.last_collection_ns[f"leader_arm_{side}"]
                position = np.asarray(msg.position)
                velocity = np.full(7, np.nan)
                if side in previous_leaders:
                    old_stamp, old_position = previous_leaders[side]
                    dt = (stamp - old_stamp) * 1e-9
                    # 首帧、时间跳变和断流后不跨缺口求导。
                    if 0 < dt <= max(0.1, 2 / self.args.frame_rate):
                        velocity = (position - old_position) / dt
                if stamp < 0:
                    previous_leaders.pop(side, None)
                else:
                    previous_leaders[side] = stamp, position
                velocities.append(velocity)
                effort = np.full(7, np.nan)
                # 旧节点七列全零是占位；新版节点显式标记六轴力矩未知。
                if len(msg.effort) == 7 and np.isnan(msg.effort[:6]).all():
                    effort[-1] = msg.effort[6]
                efforts.append(effort)
            observation["leader/qvel"] = np.concatenate(velocities)
            observation["leader/effort"] = np.concatenate(efforts)

            positions = np.concatenate([action, observation["qpos"]])
            if self.collection_errors:
                positions.fill(np.nan)
            auto_stop = idle.update(self.last_collection_ns["img_front"], positions)
            count += 1

            if count == 1:
                timesteps.append(
                    dm_env.TimeStep(
                        step_type=dm_env.StepType.FIRST,
                        reward=None,
                        discount=None,
                        observation=observation,
                    )
                )
                rate.sleep()
                continue

            timesteps.append(
                dm_env.TimeStep(
                    step_type=dm_env.StepType.MID,
                    reward=None,
                    discount=None,
                    observation=observation,
                )
            )
            actions.append(action)
            # 限制终端刷新频率，避免高帧率采集时逐帧打印。
            if last_frame_time - last_progress >= 1:
                last_progress = last_frame_time
                elapsed = (self.last_collection_ns["img_front"] -
                           timesteps[0].observation["timestamps"]["img_front"]) / 1e9
                progress(f"录制中 · {elapsed:.1f} 秒 · {count} 帧 · 空格结束")
            if not rclpy.ok():
                break
            rate.sleep()

        print("len(timesteps): ", len(timesteps))
        print("len(actions)  : ", len(actions))
        return timesteps, actions, "q"

    def _make_joint_state(self, joint_positions):
        joint_state_msg = JointState()
        joint_state_msg.header = Header()
        joint_state_msg.header.stamp = self.node.get_clock().now().to_msg()
        joint_state_msg.name = ["joint0", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
        joint_state_msg.position = list(joint_positions)
        joint_state_msg.velocity = [0.0] * 7
        joint_state_msg.effort = [0.0] * 7
        return joint_state_msg

    def _publish_joint_pair(self, left_publisher, right_publisher, left_joint_positions, right_joint_positions):
        left_msg = self._make_joint_state(left_joint_positions)
        right_msg = self._make_joint_state(right_joint_positions)
        left_publisher.publish(left_msg)
        right_publisher.publish(right_msg)

    def follower_arm_publish(self, left_joint_positions, right_joint_positions):
        self._publish_joint_pair(
            self.follower_arm_left_publisher,
            self.follower_arm_right_publisher,
            left_joint_positions,
            right_joint_positions,
        )

    def leader_arm_publish(self, left_joint_positions, right_joint_positions):
        self._publish_joint_pair(
            self._leader_cmd_left_pub,
            self._leader_cmd_right_pub,
            left_joint_positions,
            right_joint_positions,
        )

    def forward_leader_to_follower(self):
        """Forward 4CAN leader actions to follower command topics during DAgger takeover."""
        if len(self.leader_left_arm_queue) == 0 or len(self.leader_right_arm_queue) == 0:
            return False
        left_positions = list(self.leader_left_arm_queue[-1].position)
        right_positions = list(self.leader_right_arm_queue[-1].position)
        self.follower_arm_publish(left_positions, right_positions)
        return True

    def follower_arm_pose_publish(self, left_pose, right_pose):
        pose_msg = PosCmd()
        pose_msg.x, pose_msg.y, pose_msg.z = left_pose[:3]
        pose_msg.roll, pose_msg.pitch, pose_msg.yaw = left_pose[3:6]
        pose_msg.gripper = left_pose[6]
        self.follower_arm_left_pose_publisher.publish(pose_msg)

        pose_msg.x, pose_msg.y, pose_msg.z = right_pose[:3]
        pose_msg.roll, pose_msg.pitch, pose_msg.yaw = right_pose[3:6]
        pose_msg.gripper = right_pose[6]
        self.follower_arm_right_pose_publisher.publish(pose_msg)

    def follower_arm_publish_continuous(self, left_joint_positions, right_joint_positions):
        rate = WallRate(self.args.publish_rate)
        current_left_arm = None
        current_right_arm = None
        while rclpy.ok():
            if len(self.follower_left_arm_queue) != 0:
                current_left_arm = list(self.follower_left_arm_queue[-1].position)
            if len(self.follower_right_arm_queue) != 0:
                current_right_arm = list(self.follower_right_arm_queue[-1].position)
            if current_left_arm is None or current_right_arm is None:
                rate.sleep()
                continue
            break

        left_direction = [
            1 if left_joint_positions[i] - current_left_arm[i] > 0 else -1 for i in range(len(left_joint_positions))
        ]
        right_direction = [
            1 if right_joint_positions[i] - current_right_arm[i] > 0 else -1 for i in range(len(right_joint_positions))
        ]
        moving = True
        step = 0
        while moving and rclpy.ok():
            if self.follower_arm_publish_lock.acquire(False):
                return
            left_diff = [abs(left_joint_positions[i] - current_left_arm[i]) for i in range(len(left_joint_positions))]
            right_diff = [
                abs(right_joint_positions[i] - current_right_arm[i]) for i in range(len(right_joint_positions))
            ]
            moving = False
            for i in range(len(left_joint_positions)):
                if left_diff[i] < self.args.arm_steps_length[i]:
                    current_left_arm[i] = left_joint_positions[i]
                else:
                    current_left_arm[i] += left_direction[i] * self.args.arm_steps_length[i]
                    moving = True
            for i in range(len(right_joint_positions)):
                if right_diff[i] < self.args.arm_steps_length[i]:
                    current_right_arm[i] = right_joint_positions[i]
                else:
                    current_right_arm[i] += right_direction[i] * self.args.arm_steps_length[i]
                    moving = True
            self.follower_arm_publish(current_left_arm, current_right_arm)
            step += 1
            print("follower_arm_publish_continuous:", step)
            rate.sleep()


    def _publish_repeated_pair(self, left_publisher, right_publisher, msg, repeats=None):
        repeat_count = self.teach_publish_repeats if repeats is None else repeats
        for _ in range(repeat_count):
            left_publisher.publish(msg)
            right_publisher.publish(msg)
            time.sleep(self.teach_publish_interval)

    def _publish_teach_enable(self, enabled):
        self._publish_repeated_pair(self._teach_enable_left_pub, self._teach_enable_right_pub, Bool(data=enabled))

    def _publish_teach_config(self, config):
        self._publish_repeated_pair(self._teach_config_left_pub, self._teach_config_right_pub, String(data=config))

    def _publish_teach_mode(self, teach_mode):
        self._publish_repeated_pair(self._teach_mode_left_pub, self._teach_mode_right_pub, Int32(data=teach_mode))

    def _publish_leader_targets_for_duration(self, left_positions, right_positions):
        rate = WallRate(self.default_leader_move_rate_hz)
        end_time = (self.node.get_clock().now().nanoseconds * 1e-9) + self.default_leader_move_duration
        while rclpy.ok() and (self.node.get_clock().now().nanoseconds * 1e-9) < end_time:
            self.leader_arm_publish(left_positions, right_positions)
            rate.sleep()

    def set_leaders_can_control(self):
        """Put DAgger leader arms in CAN-control mode before publishing leader commands."""
        if not self.is_dagger:
            return True
        self._publish_teach_mode(0)
        time.sleep(self.teach_mode_settle_time)
        self._publish_teach_config("follower")
        time.sleep(self.teach_config_settle_time)
        self._publish_teach_enable(True)
        time.sleep(self.teach_config_settle_time)
        self.node.get_logger().info("DAgger: leader arms are in CAN-control mode")
        return True

    def set_leaders_drag_teach(self):
        """Put DAgger leader arms in drag-teach mode for human demonstration."""
        if not self.is_dagger:
            return True
        self._publish_teach_enable(True)
        time.sleep(self.teach_mode_settle_time)
        self._publish_teach_config("leader")
        time.sleep(self.teach_config_settle_time)
        self._publish_teach_mode(1)
        time.sleep(self.teach_mode_settle_time)
        self.node.get_logger().info("DAgger: leader arms are in drag-teach mode")
        return True

    def move_leaders_to_pose(self, left_positions, right_positions, description):
        """Move DAgger leader arms to a target pose after entering CAN-control mode."""
        if self._leader_cmd_left_pub is None or self._leader_cmd_right_pub is None:
            self.node.get_logger().warning("DAgger: leader command publishers are not available; skipping leader move")
            return False
        self.set_leaders_can_control()
        self.node.get_logger().info(f"DAgger: moving leader arms to {description}")
        self._publish_leader_targets_for_duration(left_positions, right_positions)
        return True

    def move_arms_to_initial_pose(self, left_positions, right_positions):
        """Move both leader and follower arms back to the task initial pose."""
        self.node.get_logger().info("DAgger: moving leader and follower arms to task initial pose")
        leader_ok = True
        if self.is_dagger:
            leader_ok = self.move_leaders_to_pose(
                left_positions,
                right_positions,
                "task initial pose",
            )
        self.follower_arm_publish_continuous(left_positions, right_positions)
        return leader_ok

    def move_leaders_to_follower_pose(self):
        if len(self.follower_left_arm_queue) == 0 or len(self.follower_right_arm_queue) == 0:
            self.node.get_logger().error("DAgger: cannot sync leader arms, follower arm queues are empty")
            return False
        left_positions = list(self.follower_left_arm_queue[-1].position)
        right_positions = list(self.follower_right_arm_queue[-1].position)
        return self.move_leaders_to_pose(
            left_positions,
            right_positions,
            "current follower positions",
        )

    def enter_dagger_mode(self):
        """Enable 4CAN leader arms, sync them to followers, then enter drag-teach mode."""
        if not self.move_leaders_to_follower_pose():
            return False

        return self.set_leaders_drag_teach()

    def exit_dagger_mode(self):
        """Return 4CAN leader arms to CAN-control mode so inference can resume."""
        self.set_leaders_can_control()
        self.node.get_logger().info("DAgger: leader arms are back in CAN-control mode")
        return True


def get_ros_observation(args, ros_operator):
    rate = WallRate(args.publish_rate)
    print_flag = True

    while rclpy.ok():
        result = ros_operator.get_inference_frame()
        success, frame_or_error = result
        if not success:
            if print_flag:
                print(f"syn fail when get_ros_observation: {frame_or_error}")
                print_flag = False
            rate.sleep()
            continue
        print_flag = True
        (
            img_front,
            img_left,
            img_right,
            img_front_depth,
            img_left_depth,
            img_right_depth,
            follower_arm_left,
            follower_arm_right,
            follower_arm_left_pose,
            follower_arm_right_pose,
        ) = frame_or_error
        return (
            img_front,
            img_left,
            img_right,
            follower_arm_left,
            follower_arm_right,
            follower_arm_left_pose,
            follower_arm_right_pose,
        )


def get_latest_ros_observation(args, ros_operator):
    rate = WallRate(args.publish_rate)
    print_flag = True

    while rclpy.ok():
        success, frame_or_error = ros_operator.get_latest_inference_frame()
        if not success:
            if print_flag:
                print(f"latest obs unavailable: {frame_or_error}")
                print_flag = False
            rate.sleep()
            continue
        print_flag = True
        (
            img_front,
            img_left,
            img_right,
            img_front_depth,
            img_left_depth,
            img_right_depth,
            follower_arm_left,
            follower_arm_right,
            follower_arm_left_pose,
            follower_arm_right_pose,
        ) = frame_or_error
        return (
            img_front,
            img_left,
            img_right,
            follower_arm_left,
            follower_arm_right,
            follower_arm_left_pose,
            follower_arm_right_pose,
        )
