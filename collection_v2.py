"""V2 的只读采集循环。旧的在线组帧和推理不经过这里。"""
import json
import os
import subprocess
import time
from contextlib import ExitStack
from importlib.metadata import version
from pathlib import Path
from uuid import uuid4

import h5py
import rclpy
from rclpy.signals import SignalHandlerOptions
from pyAgxArm import ArmModel
from pyAgxArm.utiles.mdh_kinematics import get_mdh

from collection_devices import camera_overrides, device_settings, recording_devices, resolve_can_port
from hdf5_layout import ARM_SIDES
from piper_config import arm_parameters, load_config, merge_config
from piper_v2.can_recorder import CanReader, counters
from piper_v2.episode_alignment import alignment
from piper_v2.raw_recorder import Recorder
from piper_v2.session import Session
from ros_runtime import BackgroundExecutor


def configuration(args):
    git = subprocess.run(["git", "rev-parse", "HEAD"], cwd=Path(__file__).parent,
                         capture_output=True, text=True)
    arms = {s: arm_parameters(load_config("arms"), s) for s in ARM_SIDES[args.side]}
    requested = device_settings(args)
    # 外部节点的实际参数由外部管理，不能把未下发的预设写成实际请求。
    overrides = camera_overrides(args, requested[0]) if args.start_devices else {}
    cameras = merge_config(load_config("cameras"), {"cameras": overrides})
    return dict(vars(args), image_qos="RELIABLE depth=10", arms=arms, cameras=cameras,
                requested=requested, camera_overrides=overrides,
                git=git.stdout.strip(), sdk=version("pyAgxArm"), mdh=get_mdh(ArmModel.PIPER_X),
                time_source="host realtime ns; ROS camera header proxy; SDK max subframe; CAN kernel",
                action_rule="next grid, independent causal leader joint and gripper")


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
            stack.enter_context(recording_devices(args, node, logs, right_can=port,
                                                  camera_config=config["camera_overrides"]))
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
