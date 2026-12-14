# coding=utf-8
import argparse
import os
import sys
import time

import h5py
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from piper_msgs.msg import PosCmd

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from hdf5_layout import ARM_SIDES, ARM_WIDTH, read_episode_side, resolved_actions, split_arm_values
from piper_config import episode_directory, parse_workflow
from ros_runtime import WallRate


def load_hdf5(dataset_dir, dataset_name, frame_rate=None):
    dataset_path = os.path.join(dataset_dir, dataset_name + ".hdf5")
    if not os.path.isfile(dataset_path):
        raise FileNotFoundError(f"Dataset does not exist at {dataset_path}")

    with h5py.File(dataset_path, "r") as root:
        if root.attrs.get("quarantined", False):
            raise ValueError("异常采集文件已隔离，禁止直接用于回放或转换")
        if root.attrs.get("schema_version") == 2:
            from hdf5_layout import v2_arrays, v2_grid
            import numpy as np
            grid = v2_grid(root)
            arrays = v2_arrays(root)
            action = arrays["action_joint"]
            direct = arrays["observations/eef_pose"]
            # 回放不允许剪掉无效网格后重新连接轨迹，也不允许改变采集时间尺度。
            if frame_rate is not None and frame_rate != root.attrs["frame_rate"]:
                raise ValueError("V2 回放频率必须和网格一致")
            if (not len(action) or not grid["training_valid_eef"][:].all()
                    or not grid["training_valid_joint"][:].all()
                    or not np.isfinite(action).all() or not np.isfinite(direct).all()):
                raise ValueError("V2 轨迹不完整，禁止回放")
            side = read_episode_side(root, arrays["observations/qpos"], action, direct)
            return action, direct, side
        qpos = root["/observations/qpos"][()]
        action = resolved_actions(root)
        eef_pose = root["/observations/eef_pose"][()]

        side = read_episode_side(root, qpos, action, eef_pose)

    return action, eef_pose, side


def publish_joint_replay(publisher, msg, timestamp, positions):
    msg.header.stamp = timestamp
    msg.position = positions.tolist()
    publisher.publish(msg)


def publish_eef_replay(publisher, eef_pose):
    # ROS 2 生成的消息字段要求 Python float。
    x, y, z, roll, pitch, yaw, gripper = map(float, eef_pose)
    publisher.publish(PosCmd(
        x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, gripper=gripper,
        mode1=0, mode2=0,
    ))


def replay(node, args):
    dataset_dir = episode_directory(args)
    dataset_name = f"episode_{args.episode_idx}"
    actions, eef_poses, arm_side = load_hdf5(dataset_dir, dataset_name, args.frame_rate)
    if len(actions) == 0:
        return

    sides = ARM_SIDES[arm_side]
    joint_mode = args.replay_mode == "joint"
    msg_type = JointState if joint_mode else PosCmd
    topic_fields = "control_arm_{}_topic" if joint_mode else "control_arm_{}_pose_topic"
    topics = {side: getattr(args, topic_fields.format(side)) for side in sides}
    publishers = {side: node.create_publisher(msg_type, topic, 10) for side, topic in topics.items()}
    if joint_mode:
        joint_msg = JointState(name=[f"joint{i}" for i in range(ARM_WIDTH)])

    print(f"HDF5 arm_side={arm_side}, replay_mode={args.replay_mode}", flush=True)
    # 等待文件对应侧的 DDS 订阅，避免首帧丢失。
    deadline = time.monotonic() + 5.0
    while rclpy.ok() and not all(pub.get_subscription_count() for pub in publishers.values()):
        if time.monotonic() >= deadline:
            missing = [topics[side] for side, pub in publishers.items() if not pub.get_subscription_count()]
            raise RuntimeError(f"回放话题尚未连接，请检查对应侧 mode 1 节点：{', '.join(missing)}")
        time.sleep(0.05)

    rate = WallRate(args.frame_rate)
    values = actions if joint_mode else eef_poses
    for frame in values:
        if not rclpy.ok():
            break
        if joint_mode:
            stamp = node.get_clock().now().to_msg()
        for side, target in split_arm_values(frame, sides):
            if joint_mode:
                publish_joint_replay(publishers[side], joint_msg, stamp, target)
            else:
                publish_eef_replay(publishers[side], target)
            print(f"{args.replay_mode} replay {side}:", np.round(target, 4))
        rate.sleep()


def main(args):
    rclpy.init()
    node = Node("replay_node")
    try:
        replay(node, args)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def get_arguments(argv=None):
    parser = argparse.ArgumentParser(argument_default=argparse.SUPPRESS)
    parser.add_argument("--dataset_dir", type=str, help="Dataset directory.")
    parser.add_argument("--subdir", type=str, help="任务下的相对路径，例如 dynamic_pick/slow")
    parser.add_argument("--task_name", type=str, help="Task name and optional profile key in tasks.yaml.")
    parser.add_argument("--episode_idx", type=int, help="Episode index.")
    parser.add_argument("--frame_rate", type=int, help="Replay rate in Hz.")
    parser.add_argument("--replay_mode", type=str, choices=["joint", "eef"], help="Replay joints or end-effector poses.")
    parser.add_argument("--control_arm_left_topic", type=str, help="Left joint command topic.")
    parser.add_argument("--control_arm_right_topic", type=str, help="Right joint command topic.")
    parser.add_argument("--control_arm_left_pose_topic", type=str, help="Left end-effector command topic.")
    parser.add_argument("--control_arm_right_pose_topic", type=str, help="Right end-effector command topic.")
    return parse_workflow(parser, "replay", argv)


if __name__ == "__main__":
    main(get_arguments())
