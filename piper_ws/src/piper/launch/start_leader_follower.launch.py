from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from piper_config import arm_parameters, load_config


def arm_nodes(context):
    settings = load_config("arms", LaunchConfiguration("config").perform(context))
    side_arg = LaunchConfiguration("side").perform(context)
    sides = ("left", "right") if side_arg == "both" else (side_arg,)
    config = {side: arm_parameters(settings, side) for side in sides}
    if len({params["can_port"] for params in config.values()}) != len(sides):
        raise ValueError("每侧需要独立的 CAN 接口")

    mode = int(LaunchConfiguration("mode").perform(context))
    services = LaunchConfiguration("allow_teleop_services").perform(context) == "true"
    auto_enable = LaunchConfiguration("auto_enable").perform(context) == "true"
    if mode == 1 and LaunchConfiguration("isolated_followers").perform(context) != "true":
        raise ValueError("回放需要断开主臂并确认 isolated_followers:=true")
    if (mode == 1 or services) and any(not config[side]["firmware"] for side in sides):
        raise ValueError("启用机械臂控制前，请在配置中填写各侧确认过的 firmware")

    actions = []
    for side in sides:
        node = Node(
            package="piper",
            executable="piper_start_leader_follower_node.py",
            name=f"piper_{side}",
            parameters=[config[side], {
                "side": side, "mode": mode, "auto_enable": auto_enable,
                "allow_teleop_services": services,
            }],
            output="screen",
        )
        actions.extend([
            RegisterEventHandler(OnProcessExit(
                target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason=f"piper_{side} 已退出"))],
            )),
            node,
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="覆盖默认 arms.yaml"),
        DeclareLaunchArgument("side", default_value="both", choices=["left", "right", "both"]),
        DeclareLaunchArgument("mode", default_value="0", choices=["0", "1"]),
        DeclareLaunchArgument("auto_enable", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("allow_teleop_services", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("isolated_followers", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=arm_nodes),
    ])
