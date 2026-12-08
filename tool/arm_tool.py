from __future__ import annotations

import argparse
from contextlib import contextmanager
import sys
import time


FIRMWARES = ("default", "v183", "v188", "v189")
MOTION_MODES = ("p", "j", "l", "c", "mit", "js", "cpv")
CONTROL_MODES = {
    0: "待机",
    1: "CAN 指令控制",
    2: "示教",
    3: "以太网控制",
    4: "Wi-Fi 控制",
    5: "遥控",
    6: "联动示教输入",
    7: "离线轨迹",
}


def parse_rating(value: str) -> tuple[int, int]:
    joint, separator, level = value.partition("=")
    if separator and joint in ("1", "2", "3", "4", "5", "6", "all") and level.isascii():
        if level.isdecimal() and len(level) <= 2 and int(level) <= 10:
            return (255 if joint == "all" else int(joint), int(level))
    raise argparse.ArgumentTypeError("使用 关节=等级（如 2=4 或 all=3），等级为 0–10")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Piper X 模式与六轴助力设置")
    parser.add_argument("--can", required=True, help="SocketCAN 接口，例如 can1")
    parser.add_argument("--fw", required=True, choices=FIRMWARES, help="目标臂固件档位")
    parser.add_argument("--isolated", action="store_true", required=True,
                        help="确认该 CAN 总线上只接了目标臂")
    commands = parser.add_subparsers(dest="command", required=True, metavar="命令")
    commands.add_parser("status", help="查看控制模式、运动模式及示教状态反馈")
    mode = commands.add_parser("mode", help="设置主从角色、恢复拖动或设置 CAN 运动模式")
    mode.add_argument("mode", choices=("leader", "follower", "restore-drag", "can"),
                      help="主臂零力拖动、从臂受控、恢复既有主臂拖动、CAN 控制")
    mode.add_argument("--motion", choices=MOTION_MODES, help="CAN 运动模式，默认 j")
    assist = commands.add_parser("assist", help="读取或设置六轴助力")
    actions = assist.add_subparsers(dest="action", required=True, metavar="操作")
    actions.add_parser("get", help="读取 J1–J6 助力等级")
    assist_set = actions.add_parser("set", help="调整指定关节或六轴助力")
    assist_set.add_argument("ratings", nargs="+", type=parse_rating, metavar="关节=等级")

    args = parser.parse_args(argv)
    if args.command == "mode" and args.motion and args.mode != "can":
        parser.error("--motion 仅用于 mode can")
    if args.command == "assist" and args.action == "set":
        joints = [joint for joint, _ in args.ratings]
        if len(joints) != len(set(joints)) or (255 in joints and len(joints) > 1):
            parser.error("每个关节只能设置一次，all 需要单独使用")
    return args


def make_arm(channel: str, firmware: str):
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

    config = create_agx_arm_config(
        robot=ArmModel.PIPER_X,
        firmeware_version=firmware,  # 保留 SDK 参数的原始拼写。
        channel=channel,
        interface="socketcan",
        bitrate=1_000_000,
    )
    return AgxArmFactory.create_arm(config)


@contextmanager
def arm_connection(channel: str, firmware: str):
    arm = make_arm(channel, firmware)
    try:
        arm.connect()
        yield arm
    finally:
        arm.disconnect()


def read_status(arm) -> str:
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        feedback = arm.get_arm_status()
        if feedback is not None:
            status = feedback.msg
            ctrl_name = CONTROL_MODES.get(status.ctrl_mode, "未知")
            return (f"控制模式 {ctrl_name}（{status.ctrl_mode:#04x}）\n"
                    f"运动模式码 {status.mode_feedback:#04x}，示教状态码 {status.teach_status:#04x}，"
                    f"机械臂状态码 {status.arm_status:#04x}，到位状态码 {status.motion_status:#04x}")
        time.sleep(0.02)
    raise RuntimeError("1 秒内未收到臂端状态反馈")


def switch_mode(arm, mode: str, motion: str | None) -> str:
    # 模式接口没有应答，手臂是否切换以臂端反馈和现场观察为准。
    if mode == "leader":
        arm.set_leader_mode()
        label = "主臂零力拖动"
    elif mode == "follower":
        arm.set_follower_mode()
        label = "从臂受控"
    elif mode == "restore-drag":
        arm.restore_leader_drag_mode()
        label = "恢复主臂零力拖动"
    else:
        motion = motion or "j"
        arm.set_motion_mode(motion)
        label = f"CAN 运动模式 {motion}"
    return f"已发送模式请求（{label}），请通过状态反馈或现场观察确认。"


def read_assist(arm) -> list[int]:
    feedback = arm.get_joint_assistance_rating()
    if feedback is None or len(feedback.msg) != 6:
        raise RuntimeError("未收到六轴助力等级反馈")
    return list(feedback.msg)


def set_assist(arm, ratings: list[tuple[int, int]]):
    # SDK 每次回读并验证完整六轴配置，因此可以逐轴确认，失败时停止后续写入。
    for joint, level in ratings:
        label = "J1–J6" if joint == 255 else f"J{joint}"
        try:
            verified = arm.set_joint_assistance_rating(joint_index=joint, rating=level)
        except Exception as exc:
            raise RuntimeError(f"{label}={level} 未得到确认，已停止后续写入。"
                               f"请重新读取助力等级。{exc}") from exc
        if not verified:
            raise RuntimeError(f"{label}={level} 未得到确认，已停止后续写入。"
                               "请重新读取助力等级。")
        yield joint, level


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        with arm_connection(args.can, args.fw) as arm:
            if args.command == "status":
                print(read_status(arm))
            elif args.command == "mode":
                print(switch_mode(arm, args.mode, args.motion))
            elif args.action == "get":
                print("  ".join(f"J{joint}={level}"
                                for joint, level in enumerate(read_assist(arm), 1)))
            else:
                for joint, level in set_assist(arm, args.ratings):
                    label = "J1–J6" if joint == 255 else f"J{joint}"
                    print(f"{label}={level} 已回读确认", flush=True)
    except KeyboardInterrupt:
        print("操作中断，请在继续前查询臂端状态。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"操作失败（{args.can} / {args.fw}）。{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
