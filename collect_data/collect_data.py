# -- coding: UTF-8
import argparse
import os
import select
import sys
import termios
import time
import tty
from contextlib import ExitStack
from threading import Event

import h5py
import numpy as np
import rclpy
from std_srvs.srv import Trigger
from pyAgxArm import ArmModel
from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh, get_mdh

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from collection_logs import collection_session
from collection_devices import device_settings, recording_devices, validate_devices
from episode_signals import label_episode, write_raw, write_training
from hdf5_layout import ARM_SIDES, ARM_WIDTH
from piper_config import episode_directory, parse_workflow
from ros_operator import RosOperator


class KeyboardHandler:
    """Non-blocking keyboard input handler for terminal."""

    def __init__(self):
        self.old_settings = None

    def setup(self):
        """Set terminal to raw mode for non-blocking input."""
        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    def cleanup(self):
        """Restore terminal settings."""
        if self.old_settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)

    def get_key(self):
        """Get a key if one is pressed, otherwise return None (non-blocking)."""
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None

    def wait_for_key(self, valid_keys):
        """Wait for a specific key from valid_keys list (blocking)."""
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
                if key in valid_keys:
                    return key
        raise KeyboardInterrupt


def call_trigger_service(node, service_name, timeout):
    print(f"\033[33mCalling {service_name}...\033[0m")
    client = node.create_client(Trigger, service_name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"服务不可用：{service_name}")
        # 订阅执行器会处理响应，键盘主线程无需再次 spin 同一个节点。
        finished = Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: finished.set())
        deadline = time.monotonic() + timeout
        while not finished.wait(0.1):
            if not rclpy.ok():
                raise KeyboardInterrupt
            if time.monotonic() >= deadline:
                raise TimeoutError(f"服务响应超时：{service_name}")
        response = future.result()
    finally:
        node.destroy_client(client)
    if not response.success:
        raise RuntimeError(f"{service_name} failed: {response.message}")
    print(f"\033[32m{service_name} succeeded: {response.message}\033[0m")


def configure_zero_mode(args, node):
    if args.fix_zero == "none" and (args.side != "both" or not args.restore_before_recording):
        # 单侧已在原厂联动模式时，采集器只订阅数据。
        return
    for side in ARM_SIDES[args.side]:
        if args.fix_zero != side:
            service = getattr(args, f"restore_arm_{side}_service")
            call_trigger_service(node, service, args.zero_arm_service_timeout)
    if args.fix_zero == "none":
        return

    service_name = args.zero_arm_left_service if args.fix_zero == "left" else args.zero_arm_right_service
    call_trigger_service(node, service_name, args.zero_arm_service_timeout)
    if args.zero_arm_settle_time > 0:
        print(f"\033[33mWaiting {args.zero_arm_settle_time:.1f}s for zero position to settle...\033[0m")
        time.sleep(args.zero_arm_settle_time)
    print(f"\033[32m{args.fix_zero} arm zero-position mode requested.\033[0m")


def save_data(args, timesteps, actions, dataset_path, *, raw=None, status=None):
    observations = [ts.observation for ts in timesteps]
    timed = "timestamps" in observations[0]
    status = status or {}
    labels = label_episode(args, observations, status, raw) if timed else {}
    errors = set()
    pauses = set()
    leader_issues = pauses if args.keep_leader_pauses and len(actions) else errors

    # 跨长缺口时没有可靠的下一帧动作，即使缺口后恢复了静止也不填。
    for side, (_, waiting, verified, _) in labels.items():
        if any(state or code for _, state, code in status.get(side, [])):
            errors.add(f"follower_arm_{side}:status_fault")
        for i in np.flatnonzero(waiting):
            if i and not verified[i-1] and (observations[i]["timestamps"]["img_front"] -
                      observations[i-1]["timestamps"]["img_front"] > 1.5e9/args.frame_rate):
                leader_issues.add(f"leader_arm_{side}:gap_before_wait")
    for i, obs in enumerate(observations):
        for name, reason in obs.get("errors", {}).items():
            if any(name == f"leader_arm_{side}" and waiting[i] for side, (_, waiting, _, _) in labels.items()):
                continue
            if name.startswith("leader_arm_") and reason in ("missing", "out_of_sync"):
                leader_issues.add(f"{name}:{reason}")
            else:
                errors.add(f"{name}:{reason}")
    # 并发故障仍完整记录原因，不能因允许主臂暂停而掩盖从臂错误。
    if errors:
        errors.update(pauses)
    errors = sorted(errors)
    if timed and len(observations) != len(actions) + 1:
        raise ValueError("下一帧动作需要额外一帧观测")
    if errors:
        # 隔离目录独立编号，保留最后一张图，即使只有一个异常样本。
        directory = os.path.join(os.path.dirname(dataset_path), "errors")
        os.makedirs(directory, exist_ok=True)
        dataset_path = os.path.join(directory, f"episode_{get_next_episode_idx(directory)}")
        actions = [*actions, np.full_like(observations[-1]["leader/qpos"], np.nan, dtype=float)]
        print(f"错误：整段隔离到 {dataset_path}.hdf5，原因 {errors}", flush=True)
    data_size = len(actions)
    arm_width = ARM_WIDTH * len(ARM_SIDES[args.side])
    data_dict = {
        "/observations/qpos": [],
        "/observations/qvel": [],
        "/observations/effort": [],
        "/observations/eef_pose": [],
        "/action": [],
        "/collect": [],
    }

    leader_fields = ("qpos", "qvel", "effort", "eef_pose")
    for field in leader_fields:
        data_dict[f"/observations/leader/{field}"] = []
    mdh = get_mdh(ArmModel.PIPER_X)
    for cam_name in args.camera_names:
        data_dict[f"/observations/images/{cam_name}"] = []
        if args.use_depth_image:
            data_dict[f"/observations/images_depth/{cam_name}"] = []

    # 最后一组不一定保留为观测，但仍是最后一个动作的来源。
    for obs in observations:
        # 主臂法兰位姿在写盘时由同一观测的广播角计算，避免占用采样周期。
        pose = []
        for joints in obs["leader/qpos"].reshape(-1, ARM_WIDTH):
            if not np.isfinite(joints).all():
                pose.extend([np.nan] * ARM_WIDTH)
                continue
            pose.extend([*fk_from_mdh(mdh, joints[:6].tolist()), joints[-1]])
        obs["leader/eef_pose"] = np.asarray(pose)

    for action, ts in zip(actions, timesteps):

        data_dict["/observations/qpos"].append(ts.observation["qpos"])
        data_dict["/observations/qvel"].append(ts.observation["qvel"])
        data_dict["/observations/effort"].append(ts.observation["effort"])
        data_dict["/observations/eef_pose"].append(ts.observation["eef_pose"])

        for field in ("qpos", "qvel", "effort"):
            data_dict[f"/observations/leader/{field}"].append(ts.observation[f"leader/{field}"])
        data_dict["/observations/leader/eef_pose"].append(ts.observation["leader/eef_pose"])
        data_dict["/action"].append(action)
        data_dict["/collect"].append("teleop")

        for cam_name in args.camera_names:
            data_dict[f"/observations/images/{cam_name}"].append(ts.observation["images"][cam_name])
            if args.use_depth_image:
                data_dict[f"/observations/images_depth/{cam_name}"].append(ts.observation["images_depth"][cam_name])

    t0 = time.time()
    with h5py.File(dataset_path + ".hdf5", "w", rdcc_nbytes=1024**2 * 2) as root:
        # 固化当时的文本，避免日后配置变更影响原始样本。两种保存路径共用这里。
        metadata = root.create_group("metadata")
        for field in ("task_name", "subdir", "language_instruction", "comment"):
            metadata.create_dataset(field, data=getattr(args, field), dtype=h5py.string_dtype("utf-8"))
        root.attrs["arm_side"] = args.side
        root.attrs["frame_rate"] = args.frame_rate
        if timed and args.start_devices:
            profiles, rates = device_settings(args)
            for role, profile in profiles.items():
                root.attrs[f"requested_rgb_{role}"] = profile
            for side, rate in rates.items():
                root.attrs[f"requested_arm_hz_{side}"] = rate
        if timed:
            write_timing(root, args, observations, data_size, errors)
            root.attrs["leader_pause_types"] = ",".join(sorted(pauses))
            root.attrs["start_on_motion"] = args.start_on_motion
        obs = root.create_group("observations")
        leader_group = obs.create_group("leader")
        sources = {"qpos": "CAN broadcast target", "qvel": "target finite difference",
                   "eef_pose": "target forward kinematics (Piper X flange)",
                   "effort": "gripper force command only; NaN = unavailable"}
        for field in leader_fields:
            dataset = leader_group.create_dataset(field, (data_size, arm_width), dtype="f4")
            dataset.attrs["source"] = sources[field]
        # 各相机独立使用实际分辨率，不因更换相机档位拉伸或裁切。
        for key in ("images", "images_depth"):
            if key == "images_depth" and not args.use_depth_image:
                continue
            group = obs.create_group(key)
            for name in args.camera_names:
                frames = data_dict.pop(f"/observations/{key}/{name}")
                shape = frames[0].shape
                if any(frame.shape != shape for frame in frames):
                    raise ValueError(f"{name} 录制中途分辨率变化，无法写入同一条轨迹")
                ds = group.create_dataset(name, (data_size, *shape), dtype=frames[0].dtype, chunks=(1, *shape))
                # 逐帧写入，以免高分辨率录制时复制整段图像。
                for i, frame in enumerate(frames):
                    ds[i] = frame

        _ = obs.create_dataset("qpos", (data_size, arm_width), dtype="f4")
        _ = obs.create_dataset("qvel", (data_size, arm_width), dtype="f4")
        _ = obs.create_dataset("effort", (data_size, arm_width), dtype="f4")
        _ = obs.create_dataset("eef_pose", (data_size, arm_width), dtype="f4")
        _ = root.create_dataset("action", (data_size, arm_width), dtype="f4")
        _ = root.create_dataset("collect", (data_size,), dtype=h5py.string_dtype(encoding="utf-8"))

        # data_dict write into h5py.File
        for name, array in data_dict.items():
            root[name][...] = array
        if timed:
            if raw:
                write_raw(root, raw, ARM_SIDES[args.side])
            write_training(root, args, observations, labels, status)
            incomplete = any(not np.isfinite(root[key][:]).all() for key in ("action_joint", "action_eef"))
            root.attrs["incomplete_actions"] = incomplete
            if incomplete:
                print("存在未补值的动作，训练请过滤 training_valid，禁止整段直接回放")
            for side, (_, wait, _, _) in labels.items():
                print(f"{side} 自动等待 {int(wait.sum())} 帧，关节动作取从臂 "
                      f"{int((root[f'status/{side}/action_source'][:] == 2).sum())} 行")
    print(f"\033[32m\nSaving: {time.time() - t0:.1f} secs. %s \033[0m\n" % dataset_path)
    return dataset_path


def write_timing(root, args, observations, size, errors):
    root.attrs["quarantined"] = bool(errors)
    root.attrs["error_types"] = ",".join(errors)
    root.attrs["sync_tolerance_ms"] = args.sync_tolerance_ms
    times = root.create_group("timestamps")
    times.attrs["unit"] = "ns"
    times.attrs["reference"] = "img_front"
    times.attrs["action_offset_frames"] = 1
    valid = root.create_group("valid")
    reasons = root.create_group("errors")
    for name in observations[0]["timestamps"]:
        stamps = np.array([obs["timestamps"][name] for obs in observations], dtype=np.int64)
        dataset = times.create_dataset(name, data=stamps[:size])
        dataset.attrs["source"] = "ROS callback" if name.endswith("_pose") else "ROS header"
        dataset.attrs["topic"] = getattr(args, name + "_topic")
        valid[name] = stamps[:size] >= 0
        reasons.create_dataset(name, data=[obs["errors"].get(name, "") for obs in observations[:size]],
                               dtype=h5py.string_dtype())
        if name.startswith("leader_arm_"):
            # 正常文件最后一个动作也有独立的下一帧时间，异常文件末行无下一帧。
            key = name.replace("leader_arm_", "action_")
            next_ns = np.append(stamps[1:], np.int64(-1))[:size]
            times[key] = next_ns
            valid[key] = next_ns >= 0
    front = times["img_front"][:]
    times["relative"] = front - front[0]
    # 正常文件的最后一行也要能识别跨缺口的下一帧目标。
    all_front = np.array([o["timestamps"]["img_front"] for o in observations], dtype=np.int64)
    intervals = np.append(np.diff(all_front), np.int64(-1))[:size]
    times["next_frame_dt"] = intervals
    valid["continuous"] = (intervals > 0) & (intervals <= 1.5e9 / args.frame_rate)


def get_arguments(argv=None):
    parser = argparse.ArgumentParser(argument_default=argparse.SUPPRESS)
    parser.add_argument("--dataset_dir", type=str, help="Dataset directory.")
    parser.add_argument("--language_instruction", type=str, help="写入每段 HDF5 的任务描述")
    parser.add_argument("--comment", type=str, help="本次采集注释，仅供记录")
    parser.add_argument("--subdir", type=str, help="任务下的相对路径，例如 dynamic_pick/slow")
    parser.add_argument("--task_name", type=str, help="Task name and optional profile key in tasks.yaml.")
    parser.add_argument("--episode_idx", type=int, help="Starting episode index. Use 0 for automatic numbering.")
    parser.add_argument("--frame_rate", type=int, help="Collection rate in Hz.")
    parser.add_argument("--start_on_motion", action=argparse.BooleanOptionalAction, help="主臂目标变化后开始记录")
    parser.add_argument("--keep_leader_pauses", action=argparse.BooleanOptionalAction, help="主臂暂停保留整段，未确认动作不补")
    parser.add_argument("--stop_on_idle", action=argparse.BooleanOptionalAction, help="静止后进入保存提示")
    parser.add_argument("--idle_seconds", type=float, help="静止持续秒数")
    parser.add_argument("--idle_threshold", type=float, help="静止容差，关节 rad、夹爪 m")
    parser.add_argument("--sync_tolerance_ms", type=float, help="各路相对固定相机最大偏差毫秒")
    parser.add_argument("--camera_diagnostics", action=argparse.BooleanOptionalAction,
                        help="记录相机组帧和去重前的 ROS header 时间戳")
    parser.add_argument("--record_raw", action=argparse.BooleanOptionalAction, help="保留组帧前的机械臂话题")
    parser.add_argument("--settle_min_ms", type=float, help="分析主臂停发的最短时长 ms")
    parser.add_argument("--settle_window_ms", type=float, help="从臂停稳核验窗口 ms")
    parser.add_argument("--settle_target_deg", type=float, help="各轴距最后广播目标的容差 °")
    parser.add_argument("--settle_range_deg", type=float, help="各轴停稳峰峰值上限 °")
    parser.add_argument("--wait_seconds", type=float, help="缺报期间判定持续静止的最短秒数")
    parser.add_argument("--status_timeout_ms", type=float, help="从臂状态允许的最大年龄，毫秒")
    for side in ("left", "right"):
        parser.add_argument(f"--follower_arm_{side}_status_topic", type=str)
    parser.add_argument("--start_devices", action=argparse.BooleanOptionalAction, help="一并启动只读 mode 0 和相机")
    parser.add_argument("--resolution", type=str, help="RGB 宽x高，需要 --start_devices")
    parser.add_argument("--camera_fps", type=int, help="RGB 相机频率，需要 --start_devices")
    parser.add_argument("--arm_hz", type=int, help="机械臂 ROS 发布频率，需要 --start_devices")
    parser.add_argument("--side", choices=tuple(ARM_SIDES), type=str, help="Arm pair(s) to record.")
    parser.add_argument("--camera_names", nargs="+", type=str, help="Image keys in front, left, right order.")
    parser.add_argument("--use_depth_image", action=argparse.BooleanOptionalAction, help="Record depth images.")

    parser.add_argument("--img_front_topic", type=str, help="Front RGB topic.")
    parser.add_argument("--img_left_topic", type=str, help="Left wrist RGB topic.")
    parser.add_argument("--img_right_topic", type=str, help="Right wrist RGB topic.")
    parser.add_argument("--img_front_depth_topic", type=str, help="Front depth topic.")
    parser.add_argument("--img_left_depth_topic", type=str, help="Left wrist depth topic.")
    parser.add_argument("--img_right_depth_topic", type=str, help="Right wrist depth topic.")

    parser.add_argument("--leader_arm_left_topic", type=str, help="Left leader joint topic.")
    parser.add_argument("--leader_arm_right_topic", type=str, help="Right leader joint topic.")
    parser.add_argument("--follower_arm_left_topic", type=str, help="Left follower joint topic.")
    parser.add_argument("--follower_arm_right_topic", type=str, help="Right follower joint topic.")
    parser.add_argument("--follower_arm_left_pose_topic", type=str, help="Left follower pose topic.")
    parser.add_argument("--follower_arm_right_pose_topic", type=str, help="Right follower pose topic.")

    parser.add_argument("--restore_before_recording", action=argparse.BooleanOptionalAction,
                        help="双侧 fix_zero=none 时是否请求恢复拖动服务")
    parser.add_argument("--fix_zero", type=str, choices=["none", "left", "right"], help="Arm pair to zero at startup.")
    parser.add_argument("--zero_arm_left_service", type=str, help="Zero the left arm pair.")
    parser.add_argument("--zero_arm_right_service", type=str, help="Zero the right arm pair.")
    parser.add_argument("--restore_arm_left_service", type=str, help="Restore left leader-follower mode.")
    parser.add_argument("--restore_arm_right_service", type=str, help="Restore right leader-follower mode.")
    parser.add_argument("--zero_arm_service_timeout", type=float, help="Service timeout in seconds.")
    parser.add_argument("--zero_arm_settle_time", type=float, help="Time to wait after zeroing in seconds.")
    parser.add_argument("--schema_version", type=int, choices=(1, 2))
    parser.add_argument("--front_exposure", type=int, help="V2 主视角手动曝光，0 沿用预设")
    parser.add_argument("--right_exposure", type=int, help="V2 右腕手动曝光，0 沿用预设")
    parser.add_argument("--record_raw_can", action=argparse.BooleanOptionalAction)
    for key in ("camera_tolerance_ms", "joint_tolerance_ms", "pose_tolerance_ms", "flush_seconds"):
        parser.add_argument("--"+key, type=float)
    for key in ("image_workers", "image_queue_frames"):
        parser.add_argument("--"+key, type=int)
    args = parse_workflow(parser, "collection", argv)
    validate_devices(parser, args)
    if args.schema_version == 2:
        if args.side != "right":
            parser.error("V2 当前只支持主视角、右腕和右侧主从臂，请使用 --side right")
        if args.use_depth_image or not args.record_raw or args.fix_zero != "none" or args.restore_before_recording:
            parser.error("V2 仅支持只读 RGB 原始录制，请关闭回零、恢复及深度")
        if min(args.camera_tolerance_ms, args.joint_tolerance_ms, args.pose_tolerance_ms,
               args.flush_seconds, args.image_workers, args.image_queue_frames) <= 0 or args.frame_rate > 1000:
            parser.error("V2 容差、队列和写盘参数必须为正，网格频率不得超过 1000 Hz")
        if any(not name or "/" in name or name in (".", "..") for name in args.camera_names):
            parser.error("相机键必须是独立的 HDF5 名称")
    if not (0 < args.settle_window_ms <= args.settle_min_ms and
            0 < args.settle_range_deg <= args.settle_target_deg):
        parser.error("收尾窗口及角度应为正，窗口不超过停发时长，静止范围不超过目标容差")
    if min(args.wait_seconds, args.status_timeout_ms) <= 0:
        parser.error("等待时长和状态时限必须为正")
    if args.idle_seconds <= 0 or args.idle_threshold < 0 or args.sync_tolerance_ms <= 0:
        parser.error("静止时长和同步容差必须为正，静止阈值不能为负")
    if len(args.camera_names) != 3 or len(set(args.camera_names)) != 3:
        parser.error("--camera_names 需要三个不同的键，按全局、左腕、右腕顺序排列")
    if args.fix_zero != "none" and args.fix_zero not in ARM_SIDES[args.side]:
        parser.error("--fix_zero 必须指定当前录制的侧别，或使用 none")
    # 先按配置的固定槽位取名，再让订阅、组帧和写盘使用同一组相机。
    args.camera_names = [
        name for view, name in zip(("front", "left", "right"), args.camera_names)
        if view == "front" or view in ARM_SIDES[args.side]
    ]
    return args


def get_next_episode_idx(dataset_dir):
    """Find the next available episode index in the dataset directory."""
    if not os.path.exists(dataset_dir):
        return 0
    existing_episodes = [f for f in os.listdir(dataset_dir) if f.startswith("episode_") and f.endswith(".hdf5")]
    if not existing_episodes:
        return 0
    indices = []
    for ep in existing_episodes:
        try:
            idx = int(ep.replace("episode_", "").replace(".hdf5", ""))
            indices.append(idx)
        except ValueError:
            continue
    return max(indices) + 1 if indices else 0


def main():
    args = get_arguments()
    dataset_dir = episode_directory(args)

    dataset_dir.mkdir(parents=True, exist_ok=True)
    with collection_session(dataset_dir) as logs:
        logs.record("collector", f"实际参数 {vars(args)}")
        if args.schema_version == 2:
            from collection_v2 import run_v2
            run_v2(args, dataset_dir, logs, KeyboardHandler(), get_next_episode_idx)
        else:
            run_collection(args, dataset_dir, logs)


def run_collection(args, dataset_dir, logs):
    print(f"保存目录 {dataset_dir}\n任务描述 {args.language_instruction or '（未设置）'}"
          f"\n采集注释 {args.comment or '（未设置）'}", flush=True)

    # Initialize keyboard handler
    keyboard_handler = KeyboardHandler()

    # Start with provided episode_idx or find next available
    if args.episode_idx == 0:
        # Auto-detect next available episode index
        current_episode_idx = get_next_episode_idx(dataset_dir)
    else:
        current_episode_idx = args.episode_idx

    rclpy.init()
    devices = ExitStack()
    ros_operator = None
    try:
        ros_operator = RosOperator(args, mode="collection")
        devices.enter_context(recording_devices(args, ros_operator.node, logs))
        for name in ros_operator.collection_streams:
            if name.startswith("img_"):
                print(f"相机订阅 {name} -> {getattr(args, name + '_topic')}", flush=True)
        configure_zero_mode(args, ros_operator.node)
        keyboard_handler.setup()
        print("回车准备 · 空格结束 · s 保存 · q 丢弃 · Ctrl+C 退出")
        while rclpy.ok():
            print(f"\n[{args.side}] episode_{current_episode_idx} · 按回车准备", flush=True)
            # Wait for Enter key to start
            keyboard_handler.wait_for_key(["\n", "\r"])
            print()

            with logs.episode(current_episode_idx):
                # Clear the data queues before starting new episode
                ros_operator.reset(start_ns=ros_operator.node.get_clock().now().nanoseconds)

                # Collect data until space is pressed
                timesteps, actions, choice = ros_operator.process(keyboard_handler)

                if choice == "s":
                    # Save the data
                    if not actions and not any(ts.observation.get("errors") for ts in timesteps):
                        print("没有可保存的完整数据")
                    else:
                        dataset_path = os.path.join(dataset_dir, "episode_" + str(current_episode_idx))
                        saved = save_data(args, timesteps, actions, dataset_path,
                                          raw=ros_operator.raw_streams, status=ros_operator.status_samples)
                        if saved == dataset_path:
                            print(f"Episode {current_episode_idx} 保存成功")
                            current_episode_idx += 1
                else:
                    # Discard the data
                    print(f"已丢弃 {len(timesteps)} 组观测")

                del timesteps, actions  # 避免在录制下一段时仍占用上一段的图像内存。
            time.sleep(0.5)

    except KeyboardInterrupt:
        print("\n正在退出采集")
    finally:
        keyboard_handler.cleanup()
        if ros_operator is not None:
            ros_operator.close()
        rclpy.try_shutdown()
        devices.close()
        print("采集结束")


if __name__ == "__main__":
    main()

# python collect_data_ori.py --dataset_dir ~/data --task_name aloha_mobile_dummy --episode_idx 0
# Controls: Press SPACE to stop, then 's' to save or 'q' to discard
