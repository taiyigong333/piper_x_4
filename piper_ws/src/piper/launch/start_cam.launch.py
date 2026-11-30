import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from piper_config import load_config, merge_config


def device_serials(config, roles):
    # 驱动只接受设备序列号；按同一设备信息块匹配 ASIC，避免误选另一只腕相机。
    devices = []
    serials = []
    for role in roles:
        entry = config[role]
        serial = str(entry["serial"] or "")
        kind = entry.get("serial_type", "device")
        if kind == "asic":
            if not devices:
                output = subprocess.check_output(["rs-enumerate-devices", "-S"], text=True, timeout=10)
                for block in output.split("Device info:")[1:]:
                    fields = dict(tuple(part.strip() for part in line.split(":", 1))
                                  for line in block.splitlines() if ":" in line)
                    devices.append(fields)
            matches = [d["Serial Number"] for d in devices
                       if d.get("Asic Serial Number") == serial and d.get("Serial Number")]
            if len(matches) != 1:
                raise ValueError(f"{role} 的 ASIC 序列号 {serial} 未匹配到唯一在线设备")
            serial = matches[0]
        elif kind != "device":
            raise ValueError(f"{role}.serial_type 应为 device 或 asic")
        serials.append(serial)
    if not all(serials) or len(set(serials)) != len(serials):
        raise ValueError("请为每台启用的相机填写不同的序列号")
    return serials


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
    serials = device_serials(config, roles)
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
