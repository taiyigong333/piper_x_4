"""为 CAN 上单独连接的 Piper X 设置主从角色。"""

import argparse

from can import CanError
from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config, resolve_firmware_profile

from piper_config import load_config
from scripts.inspect_piper_arm import ARM_LABELS, read_firmware


def main(argv=None):
    parser = argparse.ArgumentParser(description="给单独接入 CAN 的 Piper X 设置主从角色")
    parser.add_argument("label", choices=ARM_LABELS, help="目标实体臂的英文标签")
    parser.add_argument(
        "--isolated",
        action="store_true",
        required=True,
        help="确认目标侧 CAN 只接了标签对应的这一台臂",
    )
    args = parser.parse_args(argv)
    side, role = args.label.split("-")

    try:
        channel = load_config("arms")["arms"][side]["can_port"]
        print(f"{args.label} · {channel} · 查询当前单臂固件", flush=True)
        firmware = read_firmware(channel)
        if firmware is None:
            raise RuntimeError("两次查询均未取得完整固件信息，角色设置尚未发送")
        version = firmware["software_version"]
        profile = resolve_firmware_profile(ArmModel.PIPER_X, version)
        config = create_agx_arm_config(
            robot=ArmModel.PIPER_X,
            firmeware_version=profile,
            channel=channel,
            interface="socketcan",
            bitrate=1_000_000,
        )
        # 角色指令在同一 CAN 上广播。--isolated 由操作者现场确认目标臂。
        robot = AgxArmFactory.create_arm(config)
        try:
            robot.connect()
            if role == "leader":
                robot.set_leader_mode()
            else:
                robot.set_follower_mode()
        finally:
            robot.disconnect()
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, CanError) as exc:
        parser.exit(1, f"设置失败：{exc}\n")
    print(f"{args.label} · {version} / {profile} · 角色设置已发送，请并线验收。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
