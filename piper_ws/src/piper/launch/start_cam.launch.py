from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_nodes(context):
    config_path = Path(LaunchConfiguration("config").perform(context)).expanduser()
    config = yaml.safe_load(config_path.read_text())["cameras"]
    selection = LaunchConfiguration("cameras").perform(context)
    roles = ("front", "left", "right") if selection == "all" else ("front", "left")
    serials = [str(config[role]["serial"] or "") for role in roles]
    if not all(serials) or len(set(serials)) != len(serials):
        raise ValueError("请为每台启用的相机填写不同的序列号")
    depth = LaunchConfiguration("depth").perform(context) == "true"
    cameras = []
    for role, serial in zip(roles, serials):
        name = f"camera_{role[0]}"
        # D405 的彩色流归属 Depth Module，驱动会将其发布到 image_rect_raw。
        default_module = "rgb_camera" if role == "front" else "depth_module"
        module = config[role].get("color_module", default_module)
        cameras.append(Node(
            package="realsense2_camera",
            executable="realsense2_camera_node",
            name=name,
            namespace="/",
            parameters=[{
                "serial_no": f"_{serial}",
                "enable_color": True,
                f"{module}.color_profile": str(config[role].get("profile", "640x480x30")),
                "enable_depth": depth,
                "depth_module.depth_profile": "640x480x30",
                "enable_infra1": False,
                "enable_infra2": False,
                "enable_gyro": False,
                "enable_accel": False,
            }],
            remappings=[
                ("~/color/image_rect_raw", "~/color/image_raw"),
                ("~/depth/image_rect_raw", "~/depth/image_raw"),
            ],
            output="screen",
        ))
    return cameras


def generate_launch_description():
    config = str(Path(get_package_share_directory("piper")) / "config" / "piperx.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config),
        DeclareLaunchArgument("cameras", default_value="first", choices=["first", "all"]),
        DeclareLaunchArgument("depth", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=camera_nodes),
    ])
