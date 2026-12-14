"""V2 的只读采集循环。旧的在线组帧和推理不经过这里。"""
import json
import os
import subprocess
import threading
import time
from collections import deque
from contextlib import ExitStack
from importlib.metadata import version
from pathlib import Path
from uuid import uuid4

import h5py
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from realsense2_camera_msgs.msg import Metadata
from pyAgxArm import ArmModel
from pyAgxArm.utiles.mdh_kinematics import get_mdh

from can_recorder import CanReader, counters
from collection_devices import recording_devices, device_settings, resolve_can_port
from collection_timing import IdleStop, stamp_ns
from episode_alignment import alignment
from hdf5_layout import ARM_SIDES
from piper_config import load_config, arm_parameters
from raw_recorder import Recorder
from ros_runtime import BackgroundExecutor


def configuration(args):
    git = subprocess.run(["git", "rev-parse", "HEAD"], cwd=Path(__file__).parent,
                         capture_output=True, text=True)
    arms = {s: arm_parameters(load_config("arms"), s) for s in ARM_SIDES[args.side]}
    return dict(vars(args), image_qos="RELIABLE depth=10", arms=arms, cameras=load_config("cameras"), requested=device_settings(args),
                git=git.stdout.strip(), sdk=version("pyAgxArm"), mdh=get_mdh(ArmModel.PIPER_X),
                time_source="host realtime ns; ROS camera header proxy; SDK max subframe; CAN kernel",
                action_rule="next grid, independent causal leader joint and gripper")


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


def record(session, executor, keyboard, directory, index, config, interfaces):
    args = session.args
    tmp = directory / f".episode_{index}_{uuid4().hex}.partial"
    initial = {i: counters(i) for i in interfaces}
    writer = Recorder(tmp, config, args.image_workers, args.image_queue_frames, args.flush_seconds)
    print(f"录制临时文件 {tmp}", flush=True)
    session.partial = tmp
    session.arm(writer, time.time_ns())
    reason = "interrupted"
    print("等待主臂运动" if args.start_on_motion else "开始录制", flush=True)
    last = time.monotonic()
    try:
        while rclpy.ok():
            if session.fatal or not executor.thread.is_alive() or writer.error or writer.failures:
                reason = "fault"
                writer.fail("runtime", str(session.fatal or writer.error or "线程或写入异常"))
                break
            if keyboard.get_key() == " " or session.stop:
                reason = "idle" if session.stop else "space"
                break
            if time.monotonic()-last > 2:
                last = time.monotonic()
                stale = session.stale_cameras()
                if stale:
                    print(f"相机断流：{stale} 最近 1 秒无 RGB，检查 camera.log", flush=True)
                if interfaces and time.time_ns()-session.last_can_rx >= 2_000_000_000:
                    print(f"最近 2 秒 {interfaces[0]} 无 CAN 报文，请检查右侧主从臂供电、接线及总线连接", flush=True)
                elif session.start is None:
                    print("等待右侧主臂关节或夹爪运动触发", flush=True)
                print(f"已写入 {sum(writer.written.values())} 条，队列 {writer.queue.qsize()}，"
                      f"图像 {dict(writer.encoded)}", flush=True)
            time.sleep(.01)
    finally:
        with session.lock:
            end = time.time_ns()
            session.writer = None
            session.pending.clear()
        if reason == "interrupted":
            writer.fail("runtime", reason)
        if session.start is None:
            print("本段未触发，无正式样本")
        try:
            for interface in interfaces:
                now = counters(interface)
                if session.start is not None and (now != initial[interface] or not writer.received["can/"+interface]):
                    writer.fail(interface, f"CAN 无数据或错误计数变化 {initial[interface]} -> {now}")
        except OSError as exc:
            writer.fail("can", str(exc))
        print(f"[1/3] 排空编码与写盘队列，待核对 {sum(writer.received.values())} 条记录", flush=True)
        writer.close(start_ns=session.start or end, end_ns=end, trigger=session.trigger,
                     stop_reason=reason, camera_info=json.dumps(session.info.copy()))
    if session.start is None and reason != "fault":
        tmp.unlink()
        return False
    if reason != "fault":
        print(f"原始写入完成 {sum(writer.written.values())} 条 · s 保存 / q 丢弃", flush=True)
        if keyboard.wait_for_key(["s", "q", "S", "Q"]).lower() == "q":
            tmp.unlink()
            return False
    print(f"[2/3] 核对原始数据，计算 FK 和 {args.frame_rate} Hz 网格", flush=True)
    with h5py.File(tmp, "r+") as root:
        root.attrs["quarantined"] = True
        if root.attrs["raw_complete"]:
            try:
                grid = alignment(root, args.frame_rate)
                print(f"有效训练对 {grid['training_valid_eef'][:].sum()}/{len(grid['training_valid_eef'])}", flush=True)
            except Exception as exc:
                root.attrs.update(quarantined=True, error_types=str(exc))
                print(f"对齐失败，可从原始组重建 {exc}")
        isolated = root.attrs["quarantined"]
        if isolated:
            print("隔离原因", writer.failures, root.attrs.get("error_types", ""), flush=True)
    print("[3/3] 文件已关闭，正在写入最终路径", flush=True)
    dest = directory / f"episode_{index}.hdf5"
    if isolated:
        dest = directory / "errors" / f"episode_{index}_{time.time_ns()}.hdf5"
        dest.parent.mkdir(exist_ok=True)
    # 原子发布且拒绝覆盖，冲突时保留原始临时文件。
    os.link(tmp, dest)
    tmp.unlink()
    session.partial = None
    print(f"已{'隔离' if isolated else '保存'} {dest}", flush=True)
    return not isolated


def exit_message(session):
    if session.partial is not None and session.partial.exists():
        return f"录制或保存中断，临时文件待核验 {session.partial}"
    return "已退出采集，无待处理的临时文件。"


def run_v2(args, directory, logs, keyboard, next_index):
    config = configuration(args)
    if args.side != "right":
        raise ValueError("V2 仅右侧")
    # 仅在现场启动时解析设备，离线重建和压力测试不依赖 USB。
    serial = load_config("arms").get("v2_right_can_serial")
    arm = config["arms"]["right"]
    port = resolve_can_port(arm["can_port"], serial)
    arm["can_port"] = port
    config["v2_right_can_serial"] = serial
    interfaces = [a["can_port"] for a in config["arms"].values()] if args.record_raw_can else []
    if len(set(interfaces)) != len(interfaces):
        raise ValueError("左右 CAN 接口重复")
    index = args.episode_idx or next_index(directory)
    session = Session(args)
    # Ctrl+C 交给 Python 主线程，先由 ExitStack 停止订阅线程，再关闭 ROS 上下文。
    # 保留 ROS 的 SIGTERM 处理，避免改变进程管理器的停止行为。
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    try:
        with ExitStack() as stack:
            node = rclpy.create_node("piper_collect_v2")
            stack.callback(node.destroy_node)
            session.subscribe(node)
            executor = BackgroundExecutor(node)
            stack.callback(executor.close)
            stack.enter_context(recording_devices(args, node, logs, right_can=port))
            for interface in interfaces:
                stack.callback(CanReader(interface, session.accept, session.fail).close)
            keyboard.setup()
            stack.callback(keyboard.cleanup)
            while rclpy.ok():
                print(f"{directory}/episode_{index} 回车准备 · 空格停止 · Ctrl+C 退出", flush=True)
                keyboard.wait_for_key(["\n", "\r"])
                if (directory/f"episode_{index}.hdf5").exists():
                    raise FileExistsError(f"episode_{index} 已存在，请使用新编号")
                missing = [s for s in session.sides if node.count_publishers(f"/piper/{s}/samples_v2") != 1]
                if missing or session.fatal or not executor.thread.is_alive():
                    raise RuntimeError(f"检查 V2 mode 0 发布节点 {missing} 和接收线程 {session.fatal}")
                if not session.cameras_ready():
                    continue
                with logs.episode(index):
                    if record(session, executor, keyboard, directory, index, config, interfaces):
                        index += 1
    except KeyboardInterrupt:
        # 按下 Ctrl+C 时可能已在等待下一段，只有真实存在的临时文件才提示。
        print(exit_message(session), flush=True)
    finally:
        rclpy.try_shutdown()
