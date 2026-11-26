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
    sys.path.append(PROJECT_ROOT)

from piper_config import parse_workflow
from ros_runtime import WallRate


def load_hdf5(dataset_dir, dataset_name):
    dataset_path = os.path.join(dataset_dir, dataset_name + ".hdf5")
    if not os.path.isfile(dataset_path):
        raise FileNotFoundError(f"Dataset does not exist at {dataset_path}")

    with h5py.File(dataset_path, "r") as root:
        qpos = root["/observations/qpos"][()]
        action = root["/action"][()]
        eef_pose = root["/observations/eef_pose"][()]

    return qpos, action, eef_pose


def publish_joint_replay(
    joint_state_msg,
    timestamp,
    action,
    joint_left_publisher,
    joint_right_publisher,
):
    joint_state_msg.header.stamp = timestamp

    joint_state_msg.position = action[:7].tolist()
    joint_left_publisher.publish(joint_state_msg)

    joint_state_msg.position = action[7:].tolist()
    joint_right_publisher.publish(joint_state_msg)


def publish_eef_replay(left_publisher, right_publisher, eef_pose):
    # HDF5 数组是 NumPy float32，ROS 2 生成的消息字段要求 Python float。
    eef_pose = list(map(float, eef_pose))
    left_msg = PosCmd()
    left_msg.x = eef_pose[0]
    left_msg.y = eef_pose[1]
    left_msg.z = eef_pose[2]
    left_msg.roll = eef_pose[3]
    left_msg.pitch = eef_pose[4]
    left_msg.yaw = eef_pose[5]
    left_msg.gripper = eef_pose[6]
    left_msg.mode1 = 0
    left_msg.mode2 = 0
    left_publisher.publish(left_msg)

    right_msg = PosCmd()
    right_msg.x = eef_pose[7]
    right_msg.y = eef_pose[8]
    right_msg.z = eef_pose[9]
    right_msg.roll = eef_pose[10]
    right_msg.pitch = eef_pose[11]
    right_msg.yaw = eef_pose[12]
    right_msg.gripper = eef_pose[13]
    right_msg.mode1 = 0
    right_msg.mode2 = 0
    right_publisher.publish(right_msg)


def replay(node, args):
    dataset_dir = os.path.join(args.dataset_dir, args.task_name)
    dataset_name = f"episode_{args.episode_idx}"
    _, actions, eef_poses = load_hdf5(dataset_dir, dataset_name)
    if len(actions) == 0:
        return

    if args.replay_mode == "joint":
        msg_type = JointState
        topics = (args.control_arm_left_topic, args.control_arm_right_topic)
        joint_state_msg = JointState(
            name=["joint0", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
        )
    else:
        msg_type = PosCmd
        topics = (args.control_arm_left_pose_topic, args.control_arm_right_pose_topic)
    left_publisher, right_publisher = (node.create_publisher(msg_type, topic, 10) for topic in topics)
    selected = (left_publisher, right_publisher)
    # 等待两侧 DDS 发现后再发首帧，避免回放开始时丢掉一侧动作。
    deadline = time.monotonic() + 5.0
    while rclpy.ok() and not all(pub.get_subscription_count() for pub in selected):
        if time.monotonic() >= deadline:
            raise RuntimeError("左右回放话题尚未连接，请检查 mode 1 节点")
        time.sleep(0.05)

    rate = WallRate(args.frame_rate)

    for index in range(len(actions)):
        if not rclpy.ok():
            break

        if args.replay_mode == "joint":
            publish_joint_replay(
                joint_state_msg,
                node.get_clock().now().to_msg(),
                actions[index],
                left_publisher,
                right_publisher,
            )
            print(
                "joint replay",
                "left_action:",
                np.round(actions[index][:7], 4),
                "right_action:",
                np.round(actions[index][7:], 4),
            )
        else:
            publish_eef_replay(
                left_publisher,
                right_publisher,
                eef_poses[index],
            )
            print(
                "eef replay",
                "left_eef:",
                np.round(eef_poses[index][:7], 4),
                "right_eef:",
                np.round(eef_poses[index][7:], 4),
            )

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
