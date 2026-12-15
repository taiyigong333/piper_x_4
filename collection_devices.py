"""按需启动只读采集设备，复用原 launch 的 config 覆盖机制。"""
import json
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import yaml

from hdf5_layout import ARM_SIDES
from piper_config import load_config, merge_config


def device_settings(args):
    cameras = load_config("cameras")
    arms = load_config("arms")
    roles = ("front", *ARM_SIDES[args.side])
    profiles = {}
    for role in roles:
        camera = merge_config(cameras["camera_defaults"], cameras["cameras"][role])
        resolution, fps = camera["profile"].rsplit("x", 1)
        profiles[role] = f"{args.resolution or resolution}x{args.camera_fps or fps}"
    rates = {}
    for side in ARM_SIDES[args.side]:
        settings = merge_config(arms["arm_defaults"], arms["arms"][side])
        rates[side] = args.arm_hz or settings["publish_hz"]
    return profiles, rates


def camera_overrides(args, profiles):
    """生成 launch 使用的相机覆盖项，同时供 HDF5 保存同一份请求。"""
    cameras = {role: {"profile": value} for role, value in profiles.items()}
    if getattr(args, "schema_version", 1) == 2:
        # 显式按角色选取。当前右腕与旧工位左腕均为 D405，不能继承左侧的配置。
        preset = load_config("cameras_v2")
        for role, camera in cameras.items():
            params = preset["cameras"][role]["ros_parameters"]
            params = dict(params, color_qos="DEFAULT")
            # 只修改本次 launch 副本，下一次正式采集仍从原预设加载。
            exposure = getattr(args, role + "_exposure", 0)
            if exposure:
                module = {"front": "rgb_camera", "right": "depth_module"}[role]
                params[module + ".exposure"] = exposure
                params[module + ".enable_auto_exposure"] = False
            camera["ros_parameters"] = params
    return cameras


def validate_devices(parser, args):
    exposures = (getattr(args, "front_exposure", 0), getattr(args, "right_exposure", 0))
    if min(exposures) < 0:
        parser.error("曝光覆盖值必须为正，0 表示沿用预设")
    if any(exposures) and (args.schema_version != 2 or not args.start_devices):
        parser.error("曝光覆盖仅适用于 V2 自动启动的相机")
    if args.resolution and not re.fullmatch(r"[1-9]\d*x[1-9]\d*", args.resolution):
        parser.error("--resolution 格式应为 宽x高，例如 640x480")
    if min(args.arm_hz, args.camera_fps) < 0:
        parser.error("设备频率不能为负，0 表示继承配置")
    if (args.resolution or args.camera_fps or args.arm_hz) and not args.start_devices:
        parser.error("设备参数需要 --start_devices，无法通过录制器修改外部运行中的设备")
    if args.start_devices and (args.fix_zero != "none" or (args.side == "both" and args.restore_before_recording)):
        parser.error("一键启动仅支持只读采集，请关闭回零和恢复服务")


def resolve_can_port(configured, serial=None, *, sys_net=Path("/sys/class/net")):
    """只读核对 V2 右侧设备，不能把唯一在线的适配器直接当成右侧。"""
    links = json.loads(subprocess.check_output(
        ["ip", "-j", "-details", "link", "show", "type", "can"], text=True))
    # 固定按配置选口。序列号只核对身份，禁止自动切到其他总线。
    link = next((row for row in links if row["ifname"] == configured), None)
    if link is None:
        states = ", ".join(row["ifname"] + (" UP" if "UP" in row["flags"] else " DOWN")
                           for row in links) or "无"
        raise ValueError(f"Device '{configured}' does not exist. 右侧 CAN 接口不存在，"
                         f"当前接口：{states}。请执行 ip -details link show type can 核对。")
    name = link["ifname"]
    if serial:
        try:
            actual = (sys_net/name/"device"/".."/"serial").read_text().strip()
        except FileNotFoundError:
            actual = "无法读取"
        if actual != serial:
            raise RuntimeError(f"右侧 {name} 序列号不符，预期 {serial}，实际 {actual}。请核对 USB 接线。")
    info = link["linkinfo"]["info_data"]
    if "UP" not in link["flags"]:
        raise RuntimeError(f"右侧 {name} 处于 DOWN。核对适配器后执行 sudo ip link set {name} up type can bitrate 1000000")
    bitrate = info.get("bittiming", {}).get("bitrate")
    if bitrate != 1_000_000 or info.get("state") in ("BUS-OFF", "STOPPED"):
        raise RuntimeError(f"右侧 {name} 需要 1 Mbps，当前速率 {bitrate}，状态 {info.get('state')}")
    print(f"V2 右侧 CAN 实际接口 {name}，配置 {configured}，序列号 {serial}，1 Mbps", flush=True)
    return name


@contextmanager
def recording_devices(args, node, logs=None, *, right_can=None, camera_config=None):
    if not args.start_devices:
        yield
        return
    profiles, rates = device_settings(args)
    names = {f"camera_{role[0]}" for role in profiles} | {f"piper_{side}" for side in rates}
    # 先给 DDS 留出发现时间，禁止重复启动已在运行的设备节点。
    time.sleep(1)
    existing = names.intersection(node.get_node_names())
    if existing:
        raise RuntimeError(f"设备节点已运行 {sorted(existing)}，请使用外部录制流程或先关闭原节点")
    print(f"请求 RGB 档位 {profiles}，机械臂发布 Hz {rates}，组帧 {args.frame_rate} Hz")
    root = Path(__file__).resolve().parent
    processes = []
    readers = []
    with tempfile.TemporaryDirectory(prefix="piper-collect-") as directory:
        # 配置由启动文件再次与本地设置合并，保留相机序列号、曝光和固件。
        config = Path(directory) / "override.yaml"
        overrides = {side: {"publish_hz": hz} for side, hz in rates.items()}
        if right_can is not None:
            # launch 和原始 CAN 监听必须指向同一适配器。
            overrides["right"]["can_port"] = right_can
        cameras = camera_config if camera_config is not None else camera_overrides(args, profiles)
        config.write_text(yaml.safe_dump({
            "cameras": cameras,
            "arms": overrides,
        }))
        selection = "all" if args.side == "both" else args.side
        commands = [
            [root/"start_mode0.sh", f"side:={args.side}"],
            [root/"start_cam.sh", f"cameras:={selection}", f"depth:={str(args.use_depth_image).lower()}"],
        ]
        try:
            for source, cmd in zip(("arm", "camera"), commands):
                options = {}
                if logs:
                    options = dict(stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                   encoding="utf-8", errors="replace",
                                   env=dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0"))
                    logs.record(source, f"启动 {cmd}")
                proc = subprocess.Popen([*cmd, f"config:={config}"], cwd=root,
                                        stdin=subprocess.DEVNULL, start_new_session=True, **options)
                processes.append(proc)
                if logs:
                    reader = threading.Thread(target=logs.drain, args=(source, proc), daemon=True)
                    reader.start()
                    readers.append(reader)
            deadline = time.monotonic() + 35
            while True:
                if any(p.poll() is not None for p in processes):
                    raise RuntimeError("设备启动失败，请检查本次日志目录中的 arm.log 和 camera.log")
                if names.issubset(node.get_node_names()):
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError(f"等待设备节点超时，未发现 {names.difference(node.get_node_names())}")
                time.sleep(.2)
            yield
        finally:
            if getattr(args, "schema_version", 1) == 2:
                print("正在关闭本次启动的相机和只读机械臂节点…", flush=True)
            if logs:
                logs.stopping.set()
            # 只关闭本次创建的 launch，让它负责清理自己的子进程。
            for proc in processes:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
            for proc in processes:
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(timeout=5)
            for reader in readers:
                reader.join(timeout=3)
