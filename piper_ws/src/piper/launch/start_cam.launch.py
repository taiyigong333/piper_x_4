from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from piper_config import load_config, merge_config


def camera_nodes(context):
    settings = load_config("cameras", LaunchConfiguration("config").perform(context))
    config = settings["cameras"]
    selection = LaunchConfiguration("cameras").perform(context)
    roles = {
        "first": ("front", "left"),
        "left": ("front", "left"),
        "right": ("front", "right"),
        "all": ("front", "left", "right"),
    }[selection]
    serials = [str(config[role]["serial"] or "") for role in roles]
    if not all(serials) or len(set(serials)) != len(serials):
        raise ValueError("请为每台启用的相机填写不同的序列号")
    depth = LaunchConfiguration("depth").perform(context)
    cameras = []
    for role, serial in zip(roles, serials):
        name = f"camera_{role[0]}"
        camera = merge_config(settings["camera_defaults"], config[role])
        params = dict(camera["ros_parameters"])
        # 序列号和 RGB 档位以相机自己的字段为准，避免驱动选错设备。
        params["serial_no"] = f"_{serial}"
        params[f"{camera['color_module']}.color_profile"] = str(camera["profile"])
        if depth != "config":
            params["enable_depth"] = depth == "true"
        cameras.append(Node(
            package="realsense2_camera",
            executable="realsense2_camera_node",
            name=name,
            namespace="/",
            parameters=[params],
            remappings=[
                ("~/color/image_rect_raw", "~/color/image_raw"),
                ("~/depth/image_rect_raw", "~/depth/image_raw"),
            ],
            output="screen",
        ))
    return cameras


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="覆盖默认 cameras.yaml"),
        DeclareLaunchArgument("cameras", default_value="first", choices=["first", "left", "right", "all"]),
        DeclareLaunchArgument("depth", default_value="config", choices=["config", "false", "true"]),
        OpaqueFunction(function=camera_nodes),
    ])
