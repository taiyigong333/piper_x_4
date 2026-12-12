"""共线示教工位的只读回位引导，按单对主从显示关节误差。"""
import argparse
import math
import sys
import time
from pathlib import Path

import h5py
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdf5_layout import ARM_SIDES, ARM_WIDTH, read_episode_side


def episode_target(path, side, index):
    with h5py.File(path, "r") as file:
        if file.attrs.get("quarantined", False):
            raise ValueError("异常采集文件已隔离，禁止直接用于回放或转换")
        qpos = file["observations/qpos"]
        sides = ARM_SIDES[read_episode_side(file, qpos, file["action"], file["observations/eef_pose"])]
        if side not in sides or not 0 <= index < len(qpos):
            raise ValueError("文件缺少所选侧，或帧号越界")
        start = sides.index(side) * ARM_WIDTH
        return qpos[index, start:start + 6]


def monitor(node, target, side, speed, tolerance, lag, stall, timeout):
    sources = {}
    def receiver(role):
        def receive(msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            values = np.asarray(msg.position[:6])
            if values.shape != (6,) or not np.isfinite(values).all():
                raise ValueError(f"{role} 的六轴位置无效")
            sources[role] = stamp, values
        return receive

    for role in ("leader", "follower"):
        node.create_subscription(JointState, f"/{role}/joint_{side}", receiver(role), 1)
    start = last_progress = time.monotonic()
    best = math.inf
    previous = {}
    settled = None
    next_check = start
    next_report = start
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        if now < next_check:
            continue
        next_check = now + 0.10
        if now - start >= timeout:
            raise ValueError("回位引导超时")
        if len(sources) != 2:
            if now - start > 2:
                raise ValueError("缺少新鲜的主臂目标或从臂反馈")
            continue
        clock_now = node.get_clock().now().nanoseconds * 1e-9
        stamps = [stamp for stamp, _ in sources.values()]
        if not all(0 <= clock_now - stamp <= 0.25 for stamp in stamps) or max(stamps) - min(stamps) > 0.1:
            raise ValueError("主从消息过期或时间不一致")
        for role, (stamp, position) in sources.items():
            if role in previous:
                old_stamp, old_position = previous[role]
                dt = stamp - old_stamp
                if dt < 0 or (dt > 0 and np.max(abs(position - old_position)) > speed * dt):
                    raise ValueError(f"{role} 时间倒退或关节移动过快")
        previous = sources.copy()
        leader, follower = sources["leader"][1], sources["follower"][1]
        if np.max(abs(leader - follower)) > lag:
            raise ValueError("主从跟随偏差过大，检查阻挡或联动")
        error = max(np.max(abs(target - arm)) for arm in (leader, follower))
        if error <= tolerance:
            if settled is None:
                settled = now
            if now - settled >= 0.5:
                print("主臂广播目标和从臂反馈均在容差内持续 0.5 秒。")
                return
        else:
            settled = None
        if error < best - tolerance / 4:
            best, last_progress = error, now
        if now - last_progress > stall:
            raise ValueError("持续没有接近目标，可能卡住或拖动暂停")
        if now >= next_report:
            print("剩余角度（目标减当前，度） 主臂", np.round(np.degrees(target - leader), 1),
                  " 从臂", np.round(np.degrees(target - follower), 1), flush=True)
            next_report = now + 0.5
    raise ValueError("ROS 已关闭")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", required=True, choices=["left", "right"])
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--episode", type=Path, help="从所选行的从臂六轴反馈取目标")
    group.add_argument("--joints", nargs=6, type=float, help="目标六轴角，单位 rad")
    parser.add_argument("--frame", type=int, default=0)
    parser.add_argument("--speed", type=float, default=0.12, help="超速告警阈值 rad/s")
    parser.add_argument("--tolerance", type=float, default=0.03, help="每关节到位容差 rad")
    parser.add_argument("--lag", type=float, default=0.12, help="主从最大允许偏差 rad")
    parser.add_argument("--stall", type=float, default=5, help="没有进展的最长时间 s")
    parser.add_argument("--timeout", type=float, default=90)
    args = parser.parse_args()
    try:
        target = np.asarray(args.joints if args.joints is not None else episode_target(args.episode, args.side, args.frame))
        if not np.isfinite(target).all() or not all(math.isfinite(x) and x > 0 for x in
                (args.speed, args.tolerance, args.lag, args.stall, args.timeout)):
            raise ValueError("目标必须有限，各监测阈值必须为正有限数值")
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    print("只读引导：缓慢手动拖动主臂，使从臂跟随。出现告警时立即停止拖动；异常运动使用工位急停。", flush=True)
    rclpy.init()
    node = Node("guide_pair_return")
    try:
        monitor(node, target, args.side, args.speed, args.tolerance, args.lag, args.stall, args.timeout)
    except (KeyboardInterrupt, ValueError) as exc:
        print(f"停止拖动。引导已退出：{exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
