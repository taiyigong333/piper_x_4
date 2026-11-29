# piperx 使用指南

在 Ubuntu 22.04 上通过 ROS 2 Humble 和 pyAgxArm 运行 piper-aio。每侧一对 Piper X 主从共用一路 CAN。阶段一检查单对主从、全局 D435i 和一台腕部 D405。阶段二接齐两对主从和三台相机后，按原版入口录制 HDF5。数据格式、ROS 接口和验收范围见 [功能说明](PIPER_AIO_FEATURES.md)。

## 进入项目

每个运行终端都从项目根目录开始。录制终端需要接收键盘输入，请使用交互式 SSH 或 piperx 本机终端。

```bash
ssh piperx
cd /home/cv/gcj/new/projectt/data_collect/code
```

## 安装与更新

已部署的 piperx 可以直接进入设备检查。首次安装或应用依赖、ROS 包变更时，在项目根目录运行以下命令。

```bash
git submodule update --init third_party/pyAgxArm
./scripts/setup_humble.sh
./scripts/setup_realsense.sh
```

项目用 uv 和系统 Python 3.10 创建 `.venv`，继承系统 OpenCV 和 ROS 模块，由 `uv.lock` 固定 Python 依赖。RealSense ROS 4.55.1 安装在 `.deps/realsense-install`，使用 librealsense 2.55.1。离线准备时，可将固定版本的源码压缩包作为 `setup_realsense.sh` 的第一个参数，脚本会校验 SHA-256。

新机器安装前需准备 Ubuntu 22.04、ROS 2 Humble、colcon、uv、`ros-humble-cv-bridge`、`python3-opencv`、`ros-humble-diagnostic-updater`、`ros-humble-image-transport` 和 librealsense 2.55.1 开发文件。

## 配置目录

项目根目录的 [`config/`](../config/) 管理运行参数。提交到 Git 的文件是默认值，`config/local/` 存放本机覆盖并由 Git 忽略。局部调整只需写要改的字段，字典按键合并，列表整体替换。

| 文件 | 管理内容 |
| --- | --- |
| [`cameras.yaml`](../config/cameras.yaml) | 全局和逐台相机的序列号、RGB 流、深度流及 RealSense ROS 参数 |
| [`arms.yaml`](../config/arms.yaml) | 每侧 CAN、固件档位、反馈时限、回放速度、夹爪和使能参数 |
| [`collection.yaml`](../config/collection.yaml) | 采集目录、任务名、帧率、图像键名、话题和回零服务 |
| [`replay.yaml`](../config/replay.yaml) | 回放输入、帧率、关节或末端模式及指令话题 |
| [`tasks.yaml`](../config/tasks.yaml) | 按名字保存任务说明、采集和回放覆盖，以及原版推理任务设置 |
| [`conversion.yaml`](../config/conversion.yaml) | LeRobot 转换帧率、排除列表、编码与写入参数、默认任务说明 |

默认加载对应文件，再覆盖 `config/local/` 的同名文件。相机和机械臂也可用 `config:=/绝对路径/文件.yaml` 临时覆盖设备设置，原来用 `arms` 和 `cameras` 共存的 YAML 仍可通过该参数传入。采集、回放和转换可用 `--config 文件.yaml` 再覆盖一层。采集和回放随后应用 `tasks.yaml` 的同名任务配置，最后以显式命令行选项为准。设备配置重启对应节点后生效，使用项目的启动脚本时无需重新编译。

### 修改相机

例如在 `config/local/cameras.yaml` 调整左腕帧率，并给全局相机设置自动曝光。

```yaml
cameras:
  left:
    profile: "640x480x15"
  front:
    ros_parameters:
      rgb_camera.enable_auto_exposure: true
```

`camera_defaults.ros_parameters` 为各相机提供公共设置，逐台的 `ros_parameters` 可覆盖它。字段名以相机驱动为准，可用 `ros2 param list /camera_f` 或 `/camera_l` 查询。D405 彩色流属于 `depth_module`，D435i 属于 `rgb_camera`。可在 YAML 里按相机设置深度流，启动参数 `depth:=true` 或 `false` 可临时统一打开或关闭。原版 HDF5 的 RGB 图像尺寸固定为 640×480。默认仅录 RGB。试录深度时，启动三台相机并启用深度流，确认三路深度话题均在更新，再在采集配置中设置 `use_depth_image: true`。录制器原样保存 640×480 的 uint16 深度帧；旧版 640×400 输入上下各补 40 行零。其他尺寸或类型会在取帧时报告错误。三相机深度实录尚待验收。

### 配置任务

例如在 `config/local/tasks.yaml` 新增 `demo`。数据目录的相对路径按命令执行时所在的目录解析。

```yaml
demo:
  language_instruction: "Move the block to the tray."
  collection:
    dataset_dir: datasets
    frame_rate: 30
  replay:
    dataset_dir: datasets
    replay_mode: joint
```

采集和回放通过 `--task_name demo` 使用这份任务配置。也可在 `config/local/collection.yaml` 或 `config/local/replay.yaml` 写 `task_name: demo`，启动脚本时省略该参数。LeRobot 转换按 `--repo_ids` 的目录名匹配任务说明，通用默认值写在 `conversion.yaml`。

## 配置设备

```bash
ip -details link show type can
rs-enumerate-devices -s
mkdir -p config/local
```

用 `config/local/arms.yaml` 和 `config/local/cameras.yaml` 记录现场角色与序列号。默认配置暂将 `can0` 映射至左侧、`can1` 映射至右侧，D405 暂映射到左腕。用物理位置核对这三个映射。Linux 可能在重新插拔后重新分配 CAN 名，按 [工位记录](../HANDOFF.md) 的适配器序列号核对。

每条总线使用 1 Mbps。如果接口在开机后处于 DOWN，由管理员执行对应命令。

```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

空的 `firmware` 允许只读启动，SDK 使用 Piper 各档位共有的反馈解码。在独立 CAN 上逐台确认固件版本后，为同侧主从在配置中填写 `default`（≤ S-V1.8-2）、`v183`（S-V1.8-3～7）、`v188`（S-V1.8-8）或 `v189`（≥ S-V1.8-9）。两台臂总线共线时避免发固件查询。若同侧主从跨版本，先核对该组合的解码和控制。可在每侧配置 `publish_hz`、`max_frame_age_sec`、`max_frame_skew_sec`、`joint_speed_percent` 和 `eef_speed_percent`。[SDK 固件参考](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/firmware_reference.md)

## 逐台确认固件和主从角色

实体标签和检查脚本统一采用 `side-role` 命名。标签表示工位为实体臂分配的角色，最终用并线联动和主臂话题确认。机身序列号另外记在工位记录中。

| 实体臂 | 英文标签 |
| --- | --- |
| 左主臂 | `left-leader` |
| 左从臂 | `left-follower` |
| 右主臂 | `right-leader` |
| 右从臂 | `right-follower` |

### 1. 贴标并准备单臂接线

当前右侧使用 `can1`。按工位给出的末端高度关系，把高位臂贴为 `right-leader`、低位臂贴为 `right-follower`。用于定标签的共享 CAN 静止采样 Z 分别为 466.564 mm 和 185.245 mm。Z 以各自基座为参考。两基座高度一致时可直接比较读数，基座不同高度时以同一物理基准判断末端高低。

停止该侧机械臂节点和占用 `can1` 的控制工具。断开另一台臂的 CAN 支线，每次只接当前要检查的一台。进入项目环境。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh
ip -brief link show type can
```

### 2. 单接右主臂并读固件

确认只有贴了 `right-leader` 标签的实体臂接入 CAN，再执行下面的命令。记下输出里的末端 Z、主控版本和 `SDK 固件档位`。`--isolated` 表示现场已确认只有一台臂接线，此时脚本才向总线发送固件查询。脚本会等待 SDK 开始统计反馈，查询超时后重新连接并重试一次。

```bash
python scripts/inspect_piper_arm.py can1 --isolated --label right-leader
```

### 3. 单接右从臂并读固件

断开主臂的 CAN 支线，只接 `right-follower`，再查询并记录这台臂的数据。

```bash
python scripts/inspect_piper_arm.py can1 --isolated --label right-follower
```

### 4. 需要重新设置时逐台写入角色

已有联动角色的工位可直接做下一步验收。需要设置时，先停止同侧控制程序，再让该侧 CAN 只接当前目标臂。按接线选择一条命令，完成后换接下一台。 `--isolated` 表示操作者已确认单臂接线，因为角色指令使用同一条 CAN 广播。

```bash
# 只接右从臂时执行
python -m scripts.set_piper_role right-follower --isolated

# 换接右主臂后执行
python -m scripts.set_piper_role right-leader --isolated

# 只接左从臂时执行
python -m scripts.set_piper_role left-follower --isolated

# 换接左主臂后执行
python -m scripts.set_piper_role left-leader --isolated
```

命令按标签读取 `config/arms.yaml` 和 `config/local/arms.yaml` 中对应侧的 CAN 接口。右侧当前为 `can1`，左侧默认 `can0`，按现场接线核对。脚本会读取当前单臂固件，自动选择 SDK 档位，再发送角色设置。收到“角色设置已发送”后，按下一步验证生效。[厂商主从接口](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/piper_api.md#leader-follower-arm)

### 5. 并线验收

把两台臂接回同一条 `can1`。在机械臂终端启动 `./start_mode0.sh side:=right`。另开终端，从项目目录加载环境，运行下面的命令并轻拖 `right-leader`。看到 `right-follower` 跟随且收到一条主臂目标后，再开始录制。

```bash
source scripts/ros_env.sh
timeout --foreground 5 ros2 topic echo --no-daemon \
  /leader/joint_right sensor_msgs/msg/JointState --once
```

两台并线时，运行 `python scripts/inspect_piper_arm.py can1` 可被动检查两组 Z 和目标帧计数。

## 共线跟随的停止与恢复

右主臂和右从臂设定角色并接回同一条 `can1` 后，主臂直接广播关节和夹爪目标，从臂接收后自动跟随。两臂姿态有差异时，从臂可能先追到主臂当前目标。停止录制、退出 ROS 节点或关闭电脑的 CAN 接口，只会停止电脑侧的采集或通信，两台臂仍可在共线上通信。

- **停止当前跟随。** 停止拖动，待两台臂静止后按设备停机流程操作，再断开两臂之间的 CAN 通路。若出现非预期运动，使用工位急停。
- **恢复共线跟随。** 按设备停机流程恢复接线，核对两台臂的起始姿态和角色。恢复运行后轻拖主臂，确认从臂跟随且主臂目标话题有数据，再录制。

SDK 的角色设置、回零和恢复拖动接口各有独立用途。回零会主动运动，关节失能会改变保持力矩。当前共线部署的日常暂停和恢复通过上面的接线流程完成。[厂商主从与电机接口](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/piper_api.md#leader-follower-arm)

如果工位需要由软件主动暂停和恢复跟随，需要把每对的主臂、从臂分接独立 CAN，由主机读取主臂并向从臂转发目标。单对需两路 CAN，双对需四路。这个方案尚待部署，在验收中需检查暂停后的从臂状态，以及恢复时两臂姿态差和目标是否新鲜。[功能说明](PIPER_AIO_FEATURES.md#控制拓扑)

## 阶段一检查单侧设备

在两个终端分别运行，每个终端都从项目根目录开始。启动脚本自动读取本机覆盖。

```bash
./start_mode0.sh side:=left
```

```bash
./start_cam.sh cameras:=first
```

在第三个终端各读取一条消息。单次现场检查控制在 1 分钟内。检查右侧或两侧时，可将机械臂启动参数改为 `side:=right` 或 `side:=both`。

```bash
source scripts/ros_env.sh
timeout --foreground 5 ros2 topic echo --no-daemon /follower/joint_left sensor_msgs/msg/JointState --once
timeout --foreground 5 ros2 topic echo --no-daemon /leader/joint_left sensor_msgs/msg/JointState --once
timeout --foreground 5 ros2 topic echo --no-daemon /camera_l/color/image_raw sensor_msgs/msg/Image --once --qos-reliability best_effort --field header
```

`JointState` 七列为六轴和夹爪宽度，单位分别为 rad 和 m。法兰位姿在 `/follower/end_pose_left`，采集器读取对应 `/follower/end_pose_euler_left`。相机 RGB 话题命名为 `/camera_f/color/image_raw` 和 `/camera_l/color/image_raw`。D405 彩色流由驱动的 Depth Module 提供，启动脚本已配好 640×480、30 FPS 和话题映射。只读启动遇到 `等待主臂六轴和宽度模式夹爪广播目标` 时，现场检查主臂是否处于联动示教状态，再短时核对同一 CAN 上的 `155`、`156`、`157`、`159` 帧。

## 阶段二录制双侧示教

在启用双侧录制前，接齐全局、左腕和右腕三台相机，填好各自序列号、两侧 CAN 和固件档位，并确认两路主臂目标都在发布。结束阶段一的启动进程，再分别在终端 1 和终端 2 启动机械臂与相机。

```bash
./start_mode0.sh side:=both allow_teleop_services:=true
```

```bash
./start_cam.sh cameras:=all
```

在终端 3 启动录制。采集器默认请求恢复两侧拖动模式。设置 `--fix_zero left` 或 `--fix_zero right` 时，所选侧会收到主从回零请求，另一侧恢复拖动。

```bash
source scripts/ros_env.sh
python collect_data/collect_data.py --dataset_dir "$PWD/datasets" --task_name demo
```

1. 回车开始录制，首次实机验收录约 25 秒即可。
2. 按空格结束当前段，再按 `s` 保存或 `q` 丢弃。用 `Ctrl+C` 结束程序。
3. 在 `datasets/demo/` 查看保存的 `episode_<编号>.hdf5`。默认从现有最大编号的下一号开始，空目录从 0 开始。手动指定 `--episode_idx` 时选用未使用的编号，保存会覆盖同名文件。

## 查看已录轨迹

通过 SSH 可以先核对文件内的步数、14 维数组和图像尺寸。

```bash
source scripts/ros_env.sh
python - "$PWD/datasets/demo/episode_0.hdf5" <<'PYTHON'
import sys
import h5py

with h5py.File(sys.argv[1], "r") as episode:
    print("qpos", episode["observations/qpos"].shape, "action", episode["action"].shape)
    for camera, images in episode["observations/images"].items():
        print(camera, images.shape)
PYTHON
```

在带图形桌面的环境运行查看器。它会打开 OpenCV 窗口，并在 episode 同目录生成 `episode_0_video.mp4`、`episode_0_qpos.png` 和 `episode_0_eef_pose.png`。将示例编号换成你刚保存的编号。

```bash
source scripts/ros_env.sh
python collect_data/visualize_episodes.py --dataset_dir "$PWD/datasets" --task_name demo --episode_idx 0
```

可运行 `python convert_data/dataset_filter.py --root_dir "$PWD/datasets/demo"`，按关节状态和动作筛查异常轨迹。

## 转换为 LeRobot v2.1

LeRobot v2.1 转换使用原版 `convert_data/` 和固定的 `lerobot` 子模块，可放在独立 uv 环境。系统需具备 FFmpeg。转换前核对 `config/conversion.yaml` 中的帧率和排除列表。首次转换可使用新的输出数据集名，转换器会删除已有的同名输出目录。

```bash
git submodule update --init lerobot
export PATH="$HOME/.local/bin:$PATH"
uv venv --python /usr/bin/python3 .deps/lerobot-venv
uv pip install --python .deps/lerobot-venv/bin/python -e ./lerobot 'datasets==3.6.0' h5py pyyaml
.deps/lerobot-venv/bin/python convert_data/convert_to_lerobot.py \
  --src_path "$PWD/datasets" --tgt_path "$PWD/datasets/lerobot" \
  --repo_ids demo --save_repoid demo --cut_head --cut_tail
```

## 真机回放

真机回放前结束 mode 0，物理断开主臂在 CAN 上的指令来源，让每路 CAN 仅连接对应从臂。填好固件档位，并在配置中设定现场可接受的关节及末端速度。真机测试排在标准采集闭环之后。`isolated_followers:=true` 由操作者确认物理隔离，启动 mode 1 会尝试使能从臂。

```bash
./start_mode1.sh isolated_followers:=true
```

```bash
source scripts/ros_env.sh
python collect_data/replay_data.py --dataset_dir "$PWD/datasets" --task_name demo --episode_idx 0 --replay_mode joint
```

`--replay_mode eef` 使用已记录的末端位姿。退出录制、相机或回放进程时，在其对应终端按 `Ctrl+C`。

## 排查常见问题

| 现象 | 检查项 |
| --- | --- |
| 录制启动提示服务不可用 | 两侧 mode 0 是否使用了 `allow_teleop_services:=true`，固件档位和服务名是否匹配。可用 `ros2 service list` 查看。 |
| CAN 已 UP，两侧话题都没有消息 | 用 `ip -s link show dev can0` 和 `ip -s link show dev can1` 比较数秒前后的 RX 包数。若均无增长，先现场检查供电、接线与设备工作状态。RX 增长后再核对报文 ID 和 ROS 话题。 |
| `ros2 topic echo` 出现 `!rclpy.ok()` | 用 `ros2 daemon stop` 和 `ros2 daemon start` 重启命令行后台进程。也可给 `topic echo` 加 `--no-daemon` 并显式指定消息类型。 |
| 停止 ROS 后从臂仍在跟随 | 原厂联动经两臂之间的 CAN 直连。按停止与恢复流程隔离两臂的 CAN 通路。[共线跟随操作](#共线跟随的停止与恢复) |
| 从臂有反馈，主臂话题没有消息 | 核对物理侧别和主臂是否进入原厂联动示教。只读检查同一 CAN 是否出现 `0x155`～`0x157` 与 `0x159`。 |
| 出现 `syn fail` 或保存时显示 0 帧 | 查看日志中 `missing=` 和 `stale=`，确认三路 RGB、两路主臂目标及两侧从臂关节和位姿话题都在持续更新。 |
| 回放提示左右话题尚未连接 | 检查两侧 mode 1 订阅是否已启动，以及关节或末端模式的指令话题与回放配置是否匹配。 |

使用 `./start_cam.sh --show-args` 可查看相机启动选项。在加载 `scripts/ros_env.sh` 后，给录制、查看或回放脚本加 `--help` 可查看命令参数。
