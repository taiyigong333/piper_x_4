# Piper X 四臂示教采集教程

[曝光与运动模糊测试命令及配置](../04-测试与验证/测试方案/2026-12-15_曝光与运动模糊对照.md) · 640×360、60→30 Hz，基线 150/4000、A 75/4000、B 50/2000。曝光测试单独存储，检查命令为 `python collect_data/compare_camera_v2.py --exposure`。

2026-12-15 起 V2 默认 640×360。见[视场实测与动态模糊对比](../04-测试与验证/实测记录/2026-12-15_640x360视场与动态模糊.md)。正式六组路径不变，三档测试写入 `datasets/camera_test_v2/640x360/`。旧数据仍在 `640x480/`，对比旧档时显式传入 `--root datasets/camera_test_v2/640x480`。

适用于 `piperx` 工位的 Ubuntu 22.04、ROS 2 Humble 和 piper-aio 移植版。左主和左从共用一路 CAN，右主和右从共用另一路 CAN。主臂直接给同侧从臂发目标，电脑可录左侧、右侧或双侧 HDF5，保存主臂目标、从臂反馈和对应相机图像。截至 2026 年 11 月 30 日，三台相机已识别，右侧共线跟随有历史实测，工位当前仅枚举到右侧 can1；左侧和双侧机械臂实录待 can0 接入后验收。[项目迁移计划](../05-V2升级/piper-aio%20ROS%202%20Humble%20迁移实施计划.md)

## 右侧 V2 快速开始 · 2026-12-14

先用 `ssh piperx` 登录工位。现场设备核对见第 1 节。

### 快速试拍 60→30 Hz

在 Mac 终端执行下方命令。回车准备，移动主臂或夹爪触发，空格停止，按 s 保存。记下“已保存”后的文件名，回到准备界面再按 Ctrl+C。查看器中选 `camera_test_v2/640x360/60hz_to_30hz` 和刚保存的编号。

```bash
ssh -t piperx 'cd /home/cv/gcj/new/projectt/data_collect/code && source scripts/ros_env.sh && python collect_data/collect_data.py --config config/v2/camera_test/60hz_to_30hz.yaml'
```

### V2 旋转红方块正式采集

V2 自动启动相机时使用 `config/devices/cameras_v2.yaml`。默认使用方案 A，主视角曝光 75、增益 48、锐度 50，右腕曝光 4000、增益 64、锐度 49。两路白平衡 4600，自动曝光和自动白平衡均关闭。正式档位为 640×360、60→30 Hz。部分早期实录的右腕使用自动曝光，比较亮度时请区分批次。手动启动外部节点时需自行应用这些参数。[方案 A 参数 JSON](../../config/devices/d405_d435i_2026_12_15_a.json)。A 的主视角偏暗，建议先开漫射补光。

六组的公共采集参数和语言指令统一维护在 `config/defaults/tasks.yaml` 的 `rotating_red_square_v2` 下。分组 YAML 只需选择任务、目录、版本和注释。

在 piperx 上使用右侧 can1、主视角和右腕。两路 RGB 均为 640×360、60 Hz，固定网格 30 Hz，匹配容差 10 ms。保留原始 CAN。转盘请在现场设置，以下配置只记录条件。六组共用训练指令 `grasp the rotating red square`。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh
ip -brief link show type can
```

确认接口 UP，按同一观察方向核对转盘。每次只选一条命令，程序自动启动设备。

|方向|速度|启动命令|
|---|---|---|
|顺时针|10°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/cw_slow.yaml`|
|顺时针|20°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/cw_medium.yaml`|
|顺时针|30°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/cw_fast.yaml`|
|逆时针|10°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/ccw_slow.yaml`|
|逆时针|20°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/ccw_medium.yaml`|
|逆时针|30°/s|`python collect_data/collect_data.py --config config/v2/rotating_red_square/ccw_fast.yaml`|

回车准备，主臂关节或夹爪变化后起录，静止不自动结束。空格停止，待写盘完成按 s 保存或 q 丢弃。看到“已保存”后回车继续同组，或 Ctrl+C 退出，等设备关闭再换组。保存期间不要用 Ctrl+C 代替停止。各组独立编号，输出 `datasets/rotating_red_square_v2/<cw或ccw>/<slow、medium或fast>/episode_N.hdf5`，与 V1 和频率测试分开。

首条顺时针低速数据可用 `python collect_data/check_v2.py datasets/rotating_red_square_v2/cw/slow/episode_0.hdf5 --verify-images` 复核。

**图像空点**。每个网格点先选容差内最近的图像。两个点选到同一张时，时间差较小者保留，另一点标为无效，原图仍在。60 Hz 网格每秒需要 60 张，实测主视角 59.52 Hz，平均约 2.08 秒少一个匹配。30 Hz 网格约每 33.33 ms 选一次图，通常有两张候选。边界或断流仍可能缺图。

**动作时间**。第 i 个观测配下一网格的主臂目标。查看 `aligned/30hz/right/actions` 中有效的 `joint_age_ns`、`gripper_age_ns`，除以 1,000,000 得到目标时刻减去所选源时间的毫秒数。停发时保持旧目标会使该值增大。结合 held 标记和原始 CAN 判断是否漏用了更新的完整目标。物理跟随延迟需另比从臂反馈。沿用现有跨周期快照策略，不额外过滤或重建。

### V2 数据查看器

在个人电脑上运行下面的命令，保持终端打开。在浏览器访问 <http://127.0.0.1:8765>。按 Ctrl+C 关闭此次查看服务和隧道。

```bash
ssh -t -L 8765:127.0.0.1:8765 piperx 'cd /home/cv/gcj/new/projectt/data_collect/code && source scripts/ros_env.sh && python collect_data/view_episodes.py --root datasets'
```

- 在任务列表选 `camera_test_v2/640x360/60hz_to_30hz` 查看测试段。正式录制后选 `rotating_red_square_v2/cw/slow` 等分组，再选 `episode_N.hdf5`。支持已完成对齐的 V2 HDF5，LeRobot v2.1 目录另用回读脚本。
- 60→30 按 30 Hz 网格回看。N 个网格点展示 N−1 行，每行包含当前主视角、右腕、从臂反馈、同帧主臂目标与下一网格动作。时间偏差为图像时间减网格时间。主臂停发时关节和夹爪分别保持已有目标。
- 橙色标记可用“下一处异常”定位。某路无匹配图像时显示 `MISSING`，另一路仍可查看。训练对无效也可能由状态或位姿缺失引起。占位图仅用于预览，训练不会使用。
- “高频机械臂数据”展示各流的频率、间隔及样本统计。相邻图像查重仅比较网格选中的相邻有效图像。若需复核频率测试目录的原始 RGB，登录工位加载 ROS 环境后运行 `python collect_data/compare_camera_v2.py --verify-pixels`。

### 正式分组检查与导出

以顺时针低速为例。在仓库根目录加载 `source scripts/ros_env.sh` 后，按实际组别修改 `group`，用已保存的文件名替换示例编号。先检查单条，再按组导出。六组共用训练指令，分组导出便于追溯方向和速度。

```bash
group=cw/slow
d="datasets/rotating_red_square_v2/$group"
python collect_data/check_v2.py "$d/episode_0.hdf5" --verify-images
```

确认 `raw_complete` 和 `aligned_complete` 为 True、`quarantined` 为 False，两路图像均可解码，写入数与接收数一致。查看 `valid_pairs` 和 `segments`，确认连续段长度满足训练需要。若看到临时文件或隔离提示，先保留文件和同组日志排查。

```bash
name="red_${group%/*}_${group#*/}"
out="datasets/lerobot/${name}_$(date +%Y%m%d_%H%M%S)"
scripts/lerobot_python.sh convert_data/convert_v2.py "$d"/episode_*.hdf5 \
  --repo-id "local/$name" --output "$out" --window 16 &&
scripts/lerobot_python.sh convert_data/check_lerobot_v21.py "$out" --full
```

这里的 16 是示例最短连续训练对数。转换会跳过更短的片段，一个原始文件可能生成多条训练序列。输出目录须为新路径，保留原始 HDF5。

[六段实录与当前处理决定](../04-测试与验证/实测记录/2026-12-14_可靠传输后六段复核.md)

### 核对录制时的相机参数

在 piperx 项目根目录加载 `source scripts/ros_env.sh`，将示例路径替换为要查的已保存文件。命令只读 HDF5，无需连接设备。

```bash
python - datasets/camera_test_v2/640x360/60hz_to_30hz/episode_0.hdf5 <<'PY'
import json
import sys
import h5py

keys = ("actual_exposure", "gain_level", "manual_white_balance", "sharpness",
        "auto_exposure", "auto_white_balance_temperature")
with h5py.File(sys.argv[1], "r") as f:
    cfg = json.loads(f["metadata/config_json"].asstr()[()])
    print("启动请求", cfg.get("camera_overrides") or "未记录或使用外部节点")
    for name in ("cam_high", "cam_right_wrist"):
        stream = f.get(f"raw/metadata/{name}/json_data")
        if stream is None or not len(stream):
            print(name, "无帧元数据，无法确认")
            continue
        rows = [json.loads(row) for row in stream.asstr()[-60:]]
        print(name, len(rows), {key: {row.get(key) for row in rows} for key in keys})
PY
```

按上方六个字段的顺序，方案 A 主视角预期为 `75、48、4600、50、0、0`（旧基线曝光为 150），右腕为 `4000、64、4600、49、0、0`。最后两项分别表示自动曝光和自动白平衡是否开启。若记录有多个值，请检查参数是否在录制中变化。缺字段显示 `None`，不能据此认定设置已生效。

`camera_overrides` 从 `e9549ec` 开始记录启动请求。旧文件可能没有这个字段。以上抽查每路最后最多 60 条元数据，不覆盖整段，也不能替代 24 项驱动参数回读。

### V2 右侧双相机三档频率测试

[三档实录检查报告](../04-测试与验证/实测记录/2026-12-14_右侧三档实录与传输诊断.md)。V2 已改用 RELIABLE 图像订阅。回车时检查两路 RGB，空格后先排空写盘队列，按 s 后对齐和保存。等“已保存”或“已隔离”后再 Ctrl+C。用 `python collect_data/compare_camera_v2.py --verify-pixels` 逐帧查重。

右侧 V2 固定使用 can1，序列号 0033001F4648570220393831 仅用于核对身份，不自动切换接口。缺失时终端和 collector.log 均显示具体错误和现有接口状态。用 `ip -s -details link show type can` 检查 UP、1 Mbps 和 RX packets 是否增长。若持续为零，先核对两臂供电和 CAN 共线连接。

主视角和右腕均请求 640×360 RGB。第一项为每路图像请求频率，第二项为从运动起点独立生成的训练网格频率。右侧机械臂发布频率仍继承现场配置。先按第 1 节检查 can1 和相机，默认自动启动设备，勿重复启动。每次只运行一条，结束一档后 Ctrl+C 退出，等设备节点关闭再换档。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh

# A  30 Hz 图像，30 Hz 网格
python collect_data/collect_data.py --config config/v2/camera_test/30hz_to_30hz.yaml

# B  60 Hz 图像，60 Hz 网格
python collect_data/collect_data.py --config config/v2/camera_test/60hz_to_60hz.yaml

# C  60 Hz 图像，30 Hz 网格
python collect_data/collect_data.py --config config/v2/camera_test/60hz_to_30hz.yaml
```

回车准备，主臂或夹爪运动后开始计时，空格结束，s 保存，q 丢弃。建议每档录 3 段，每段约 30 秒，重复相同的移动、停顿、夹爪开合和恢复动作。静止测试可加 --no-start_on_motion，但主臂没有有效广播时不会生成有效动作。

输出在 datasets/camera_test_v2/640x360/ 下，子目录与 YAML 同名去掉扩展名。C 与原 config/v2/collection.yaml 共用目录，自动追加编号，比较时注意区分既有文件。测试配置没有预设训练指令。

```bash
python collect_data/compare_camera_v2.py
python collect_data/check_v2.py datasets/camera_test_v2/640x360/60hz_to_60hz/episode_0.hdf5 --verify-images
```

- 对比两路实测 fps、帧间隔、接收与写入数、异常时间、帧号缺口、匹配率和两种动作的有效对数。30 Hz 与 60 Hz 的期望帧间隔各约 33.33 和 16.67 ms。元数据不全时帧号缺口不能断定为设备掉帧，None 表示无法判断。
- 相机自由运行，按输入半周期留余量，A 初测容差 17 ms，B/C 为 10 ms。比较时同时看绝对偏差 P95。网格应等间隔，无重复索引，接收写入一致。C 的原始图像数约为网格数的两倍，匹配率分母仍是网格点数。正常目录不代表每个点都有效。
- 需要只比较网格频率时，可对同一个 B 文件用 realign_episode.py 另建 30 Hz 结果，避免操作差异。独立重对齐文件不要放进三档原始录制目录。

### 右侧双相机录制与导出

在 piperx 工位先核对右侧 CAN 接口、主视角 D435i 和右腕 D405。下面的 V2 配置会一并启动右侧只读 mode 0 和两台相机，已有同名节点时不要重复启动。示例任务为抓取旋转红方块，其他任务请一起修改分组路径和指令。原始图像请求 640×360、每路 60 Hz，训练网格 30 Hz。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh
ip -brief link show type can
rs-enumerate-devices -s
python collect_data/collect_data.py --config config/v2/collection.yaml \
  --task_name demo_right --subdir v2/red_block \
  --language_instruction "grasp the rotating red square"
```

1. 回车准备。右侧主臂关节或夹爪发生变化后正式起录。空格停止，按 s 保存或 q 丢弃。未触发时不会生成正式文件。Ctrl+C 退出。
2. 正常文件位于 `datasets/demo_right/v2/red_block/episode_*.hdf5`。先看日志和检查报告，特别是 raw_complete、aligned_complete、quarantined、两路实际 fps、帧号缺口、有效训练对和软件丢失数。隔离段在 errors/，不要拿来训练。以下假设第一段编号为 0。
3. 输出目录每次使用新名称。只有连续有效片段才会写入，示例要求每段至少 16 个训练对。若只有短测数据，可先用 --window 1。当前工位已配置独立转换环境，直接用下列脚本，无需退出 ROS 终端。

```bash
d=datasets/demo_right/v2/red_block
python collect_data/check_v2.py "$d/episode_0.hdf5" --verify-images
out="datasets/lerobot/right_red_$(date +%Y%m%d_%H%M%S)"
scripts/lerobot_python.sh convert_data/convert_v2.py "$d"/episode_*.hdf5 \
  --repo-id local/right_red --output "$out" --window 16
scripts/lerobot_python.sh convert_data/check_lerobot_v21.py "$out" --full
```

HDF5 V2 是本项目的原始采集格式，LeRobot Dataset v2.1 是离线导出的训练格式。保留原始 HDF5，便于无损查图、核对源时间和重新对齐。导出的 AV1 视频有损。

[LeRobot 版本与安装](https://github.com/taiyigong333/piper_x_4/blob/main/docs/01-部署与设备/环境与配置.md) · [转换和回读说明](https://github.com/taiyigong333/piper_x_4/blob/main/docs/02-采集与使用/数据查看与转换.md)。第 3 至 5 节保留旧版操作。

## 1. 登录工位并检查设备

在每个终端登录到同一台工位并进入项目目录。录制终端使用工位本机或交互式 SSH，以便接收按键。首次只做短测，每次现场测试控制在 1 分钟内。

```bash
ssh piperx
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh
ip -details link show type can
rs-enumerate-devices -s
```

已部署工位从上面的命令开始。如果是新装工位，先准备 Ubuntu 22.04、ROS 2 Humble、colcon、uv、RealSense SDK 和项目的 ROS 依赖，然后在项目目录执行初始化。首次部署的依赖要求见仓库使用指南。[部署指南](https://github.com/taiyigong333/piper_x_4/blob/main/docs/01-部署与设备/环境与配置.md#安装与更新)

```bash
git submodule update --init third_party/pyAgxArm
./scripts/setup_humble.sh
./scripts/setup_realsense.sh
source scripts/ros_env.sh
```

确认左右 CAN 分开、接口处于 `UP`、速率为 1 Mbps，并按 USB 适配器和物理接线核对侧别。工位记录中右侧为 `can1`，左侧预设 `can0`。确认接口存在且处于 `DOWN` 时，由有权限的操作者启用对应接口。已为 `UP` 且速率正确的接口可跳过。

```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

确认全局 D435i 和左右腕 D405 各自的实际安装位置及序列号。用本机覆盖文件保存设置，保留已有配置。下面的 `<...>` 必须替换成现场核验值，也可按同样的字段结构补到已有文件中。

```bash
mkdir -p config/local
nano config/local/arms.yaml
nano config/local/cameras.yaml
```

`config/local/arms.yaml` 示例。右侧两台已读到 `S-V1.9-1`，对应 `v189`。左侧档位以逐台查询结果为准。如果同侧两台固件对应不同档位，先核实这组配置的解码和控制兼容性。

```yaml
arms:
  left:
    can_port: can0
    firmware: "<左侧经核实的 SDK 档位>"
  right:
    can_port: can1
    firmware: v189
```

`config/local/cameras.yaml` 示例。三台已在仓库中绑定，下列为当前设备值。基础 RGB 档位为 640×480、30 FPS，正式 V2 任务覆盖为 640×360、60 FPS。

```yaml
cameras:
  front:
    serial: "263022073726"
  left:
    serial: "262622271729"
  right:
    serial: "412623070382"
    serial_type: asic
```

## 2. 确认主从角色与跟随

已经能正常跟随的一对，直接进入只读检查。需要查询固件或改角色时，先停同侧控制程序，按设备停机流程调整接线，每次只把目标臂接到该侧 USB-CAN。下面以右侧为例。查询本身即可满足固件核对，只有需要改角色时才执行对应的设置命令。

```bash
# 只接右从臂时执行
python scripts/inspect_piper_arm.py can1 --isolated --label right-follower
# 仅在需要改成从臂时执行
python -m scripts.set_piper_role right-follower --isolated
```

按停机流程换接，确认 CAN 只接右主臂后再执行下面的指令。

```bash
python scripts/inspect_piper_arm.py can1 --isolated --label right-leader
# 仅在需要改成主臂时执行
python -m scripts.set_piper_role right-leader --isolated
```

左侧同理，将接口和标签改成实际左侧 CAN、`left-follower`、`left-leader`。`--isolated` 由操作者确认物理接线，主从模式设置会广播到同一条母线。

将一对主从并回同侧 CAN，先确认运动范围清空、两臂初始姿态接近，按松灵说明先给从臂上电，再给主臂上电。首次轻拖时看同侧从臂是否跟随。主臂保持联动输出时，停录或退出 ROS 后，从臂仍可继续跟随。遇到非预期运动，使用工位急停。[松灵双臂联动指南](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/double_piper.MD#L9-L35)

## 3. 录制单侧 HDF5

每个终端均按第 1 节登录和加载环境。确保对应侧的主从已经联动。三个任务的侧别和写盘目录已内置。右侧三个终端分别执行：

```bash
./start_mode0.sh side:=right
./start_cam.sh cameras:=right depth:=false
python collect_data/collect_data.py --task_name demo_right
```

右腕 D405 的设备序列号为 `419122270341`；`412623070382` 是同一台的 ASIC 序列号。YAML 保留尾号 82 的 ASIC 编号，启动时自动转换为设备编号，右腕话题为 `/camera_r/color/image_raw`。

左侧使用下列命令。

```bash
# 终端 1，启动左侧只读监听
./start_mode0.sh side:=left
# 终端 2，启动全局和左腕相机
./start_cam.sh cameras:=left depth:=false
# 终端 3，录制左侧 HDF5
python collect_data/collect_data.py \
  --dataset_dir "$PWD/datasets" --task_name demo_left --side left \
  --fix_zero none --no-use_depth_image
```

录制终端按 **回车** 开始，**空格** 停止，**s** 保存或 **q** 丢弃，**Ctrl+C** 退出。文件根属性 `arm_side` 标记 `left` 或 `right`，每步保存七维机械臂数据、全局图像和对应腕部图像。需要保留原始 ROS 话题时可使用 rosbag。[原始话题录包](https://github.com/taiyigong333/piper_x_4/blob/main/docs/02-采集与使用/数据采集.md#单侧-rosbag-采集) · [左右任务配置](https://github.com/taiyigong333/piper_x_4/blob/main/docs/01-部署与设备/环境与配置.md#单侧-hdf5-任务示例)

这里的单侧命令使用 V1。工位基础配置只为 front 和 left 设置了手动成像参数，右腕 V2 使用独立预设。右腕 D405 已实机回读锐度 49，详见[成像参数复核](../04-测试与验证/实测记录/2026-12-14_V2相机参数复核.md)。

## 4. 录制双侧标准 HDF5

接齐两对主从和三台相机后，结束单侧检查进程。三个终端分别按第 1 节登录并进入项目目录。

```bash
# 终端 1，双侧只读监听，先确认原厂主从已正常联动
./start_mode0.sh side:=both
```

```bash
# 终端 2，三路 RGB
./start_cam.sh cameras:=all depth:=false
```

```bash
# 终端 3
source scripts/ros_env.sh

# 逐项等到一条真实消息，超时则检查相应设备或联动状态
for side in left right; do
  timeout --foreground 5 ros2 topic echo --no-daemon "/leader/joint_${side}" sensor_msgs/msg/JointState --once
  timeout --foreground 5 ros2 topic echo --no-daemon "/follower/joint_${side}" sensor_msgs/msg/JointState --once
  timeout --foreground 5 ros2 topic echo --no-daemon "/follower/end_pose_euler_${side}" piper_msgs/msg/PosCmd --once
done
for view in f l r; do
  timeout --foreground 5 ros2 topic echo --no-daemon "/camera_${view}/color/image_raw" sensor_msgs/msg/Image \
    --once --qos-reliability best_effort --field header
done
```

检查左右主从话题中各有七个位置值，并确认相机与实际视角对应。若图像话题存在但没有收到帧，检查相机序列号、画面流和 USB 连接。若从臂有反馈但主臂目标缺失，先检查主臂联动输出和夹爪宽度模式。单次检查接近 1 分钟时，结束本轮后分项复查。

在终端 3 启动采集。内置 demo 任务默认只读，启动时跳过回零和恢复服务。配置中的 `use_depth_image` 保持 `false`，避免采集器等待未启动的深度流。

```bash
python collect_data/collect_data.py \
  --dataset_dir "$PWD/datasets" \
  --task_name demo --side both \
  --fix_zero none
```

1. 等待显示 episode 已就绪，按 **回车**开始，再手动操作主臂完成任务。
2. 第一次录约 **25 秒**。完成后按 **空格**结束当前段，再按 **s** 保存或 **q** 丢弃。保存成功后可继续录下一段。
3. 用 **Ctrl+C** 退出录制器。文件保存在 `datasets/demo/episode_<编号>.hdf5`，默认从空目录的 0 或现有最大编号的下一号开始。

## 5. 查看与回放

在工位进入项目并加载环境后，可用浏览器逐帧对照多相机画面、主臂目标和从臂反馈：

```bash
python collect_data/view_episodes.py --root "$PWD/datasets"
```

在工位浏览器打开 <http://127.0.0.1:8765>。从个人电脑查看时，另开本机终端执行 `ssh -N -L 8765:127.0.0.1:8765 piperx`，再打开该地址。选择任务和录制段，拖动时间轴或播放。左右两侧分开展示，每行主臂目标沿用训练文件的下一有效时刻配对约定。

下面用右侧的 `demo_right` 举例。左侧改成 `demo_left`，双侧改成 `demo`。编号换成刚保存的文件。SSH 终端可先检查侧别、帧数和相机键。

```bash
python - "$PWD/datasets/demo_right/episode_0.hdf5" <<'PYTHON'
import sys
import h5py

with h5py.File(sys.argv[1], "r") as episode:
    qpos = episode["observations/qpos"]
    action = episode["action"]
    legacy_both = qpos.ndim == 2 and qpos.shape[1] == 14
    side = episode.attrs.get("arm_side", "both" if legacy_both else "未知")
    print("arm_side", side, "qpos", qpos.shape, "action", action.shape)
    for name, images in episode["observations/images"].items():
        print(name, images.shape)
PYTHON
```

单侧的状态与动作宽度为 7，双侧为 14，顺序先左后右。`qpos` 是从臂反馈，`action` 是主臂广播目标。每路图像的帧数应与动作一致。在工位图形桌面可以导出视频和标有侧别的曲线。

```bash
python collect_data/visualize_episodes.py \
  --dataset_dir "$PWD/datasets" --task_name demo_right --episode_idx 0
```

真机回放前先查看曲线，核对首帧与从臂起始姿态，并物理隔离主臂。按仓库指南启动匹配侧的 mode 1 和确认使能。回放器根据文件侧别发布，`joint` 读取主臂关节目标，`eef` 读取从臂末端位姿。[真机回放命令](https://github.com/taiyigong333/piper_x_4/blob/main/docs/02-采集与使用/真机回放.md#hdf5-真机回放)

## 6. 主臂退出示教后仍能拖动

如果所说的退出示教是停止 HDF5 录制、退出 ROS 节点，或关闭了轨迹示教录制，主臂依然可拖动可以符合预期。设置 `set_leader_mode()` 本身就会让臂端进入主臂零力拖动模式。ROS 的 `mode 0` 是监听与采集入口，录制的按键只控制数据写盘流程。自定义双侧任务可显式配置启动时通过服务恢复主臂拖动，单侧使用 `--fix_zero none` 时只订阅数据。厂商协议把联动角色、控制模式反馈和轨迹示教状态分开，因此仅凭界面显示“非示教”，还无法确定臂端已经退出主臂拖动状态。[角色设置与恢复拖动](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/pyAgxArm/protocols/can_protocol/drivers/piper/default/driver.py#L1321-L1358) · [状态字段定义](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/pyAgxArm/protocols/can_protocol/drivers/piper/default/driver.py#L406-L471)

要分辨是主臂仍在联动输出，还是只是关节可以被动带动，在运动范围清空时用已启动的只读节点检查 `/leader/joint_right`。退出录制后如仍有新鲜目标且从臂仍跟随，说明该对的共线联动仍在运行。若已经明确把这台实体臂切到受控模式并预期使能保持，但它依然明显松软或下沉，先停止拖动、托稳手臂，按停机流程隔离另一台臂和发指令的程序，再核对该台的控制模式、驱动使能和故障。共线上的 `/follower/arm_status_right` 无法单独证明那台实体主臂的当前模式。[松灵 CAN 报文说明](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/double_piper.MD#L33-L55)


## 7. 主臂数据和低速回位

新 HDF5 的 `observations/leader` 保存同帧广播目标、按实际消息时差求得的目标速度、Piper X 正运动学法兰目标和夹爪指令力。六轴实测力矩及实体主臂独立反馈在共线上无法可靠区分。浏览器按来源展示，旧文件仍可查看。

需要让一对主从共同回到某一示教姿态时，在 mode 0 共线跟随正常后，运行：

```bash
python scripts/guide_pair_return.py --side right --episode datasets/demo_right/episode_0.hdf5 --frame 0
```

这是人工低速拖动回位引导，只监测六个关节。默认超速阈值 0.12 rad/s；主从偏差、失鲜、停滞或超时均会告警。出现告警立即停止拖动，异常运动使用现场急停。固件原有主从同回零服务只接受固定回零，没有可验证的低速和防卡停机接口。详见[回位操作](https://github.com/taiyigong333/piper_x_4/blob/main/docs/01-部署与设备/主从臂配对与联动.md#低速回到指定关节姿态)。
