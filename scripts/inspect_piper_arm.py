#!/usr/bin/env python3
"""采样 Piper CAN 反馈，逐台核验时可查询固件。"""

import argparse
import json
import math
import time
from collections import Counter

import can
from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config, resolve_firmware_profile


ARM_LABELS = ("left-leader", "left-follower", "right-leader", "right-follower")
ARM_STATUS = 0x2A1
POSE_Z_RX = 0x2A3
LEADER_JOINT_IDS = (0x155, 0x156, 0x157)
LEADER_GRIPPER_ID = 0x159
ARM_FEEDBACK_IDS = (0x2A5, 0x2A6, 0x2A7, 0x2A8)
FRAME_IDS = (ARM_STATUS, POSE_Z_RX, *LEADER_JOINT_IDS, LEADER_GRIPPER_ID, *ARM_FEEDBACK_IDS)


def sample(bus, seconds):
    counts = Counter()
    heights = Counter()
    states = Counter()
    deadline = time.monotonic() + seconds
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if not frame.is_rx or frame.is_error_frame or frame.is_remote_frame or len(frame.data) != 8:
            continue
        frame_id = frame.arbitration_id
        counts[frame_id] += 1
        if frame_id == POSE_Z_RX:
            # 直接读同一帧里的 Z，避免把共线两台臂的位姿子帧拼在一起。
            heights[int.from_bytes(frame.data[:4], "big", signed=True)] += 1
        elif frame_id == ARM_STATUS:
            states[(frame.data[0], frame.data[1])] += 1
    return counts, heights, states


def read_firmware(channel):
    # 固件查询的报文适用于各档位，取得主控版本后再由 SDK 匹配档位。
    config = create_agx_arm_config(
        robot=ArmModel.PIPER_X,
        firmeware_version=PiperFW.DEFAULT,
        channel=channel,
        interface="socketcan",
        bitrate=1_000_000,
    )
    for _ in range(2):
        # SDK 会在接收频率为零时清除固件响应。等首批反馈被统计后再查询。
        # 超时后重新创建驱动，防止残留的分帧内容混入下一次回复。
        robot = AgxArmFactory.create_arm(config)
        try:
            robot.connect()
            deadline = time.monotonic() + 1.0
            while robot.get_fps() <= 0 and time.monotonic() < deadline:
                time.sleep(0.02)
            firmware = robot.get_firmware(timeout=2.0)
            if firmware is not None:
                return firmware
        finally:
            robot.disconnect()
    return None


def main():
    parser = argparse.ArgumentParser(description="检查 Piper X 末端 Z、主臂目标广播和单臂固件")
    parser.add_argument("channel", help="SocketCAN 接口，例如 can1")
    parser.add_argument("--seconds", type=float, default=2.0, help="被动采样时长，默认 2 秒")
    parser.add_argument("--label", choices=ARM_LABELS, help="实体臂的侧别与预期角色，随检查结果输出")
    parser.add_argument(
        "--isolated",
        action="store_true",
        help="确认总线只接一台臂后，允许发送固件查询",
    )
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds 必须是有限正数")

    filters = [{"can_id": frame_id, "can_mask": 0x7FF, "extended": False} for frame_id in FRAME_IDS]
    print(f"{args.channel} · {args.label or 'unlabeled'} · 采样 {args.seconds:g} 秒", flush=True)
    try:
        with can.Bus(interface="socketcan", channel=args.channel, can_filters=filters) as bus:
            counts, heights, states = sample(bus, args.seconds)
        print("末端 Z（基座坐标）和帧数")
        for z_um, count in heights.most_common(8):
            print(f"  {z_um / 1000:8.3f} mm  {count:5d} 帧")
        if not heights:
            print("  未收到末端 Z 反馈")
        for (mode, status), count in states.most_common(8):
            print(f"控制模式 0x{mode:02X}，机械臂状态 0x{status:02X}，{count} 帧")

        print("主臂目标帧数", " ".join(f"0x{key:03X}={counts[key]}" for key in (
            *LEADER_JOINT_IDS, LEADER_GRIPPER_ID,
        )))
        print("关节与夹爪反馈帧数", " ".join(f"0x{key:03X}={counts[key]}" for key in ARM_FEEDBACK_IDS))
        if all(counts[key] for key in LEADER_JOINT_IDS):
            print("观察到三组关节目标广播。")
        else:
            print("三组关节目标广播未齐全，实际联动角色待核验。")

        if args.isolated:
            firmware = read_firmware(args.channel)
            if firmware is None:
                print("两次查询后仍未取得完整固件信息。可在保持单臂接线的情况下检查 0x4AF 回包。")
                return 1
            print("固件", json.dumps(firmware, ensure_ascii=False))
            profile = resolve_firmware_profile(ArmModel.PIPER_X, firmware["software_version"])
            print(f"SDK 固件档位 {profile}")
    except (OSError, RuntimeError, ValueError, KeyError, can.CanError) as exc:
        parser.exit(1, f"检查失败：{exc}\n")
    return 0 if counts or args.isolated else 1


if __name__ == "__main__":
    raise SystemExit(main())
