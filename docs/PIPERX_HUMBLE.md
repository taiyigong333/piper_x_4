# piperx 使用说明

在 Ubuntu 22.04 上通过 ROS 2 Humble 和 pyAgxArm 运行 piper-aio。每侧一对 Piper X 主从共用一路 CAN。阶段一检查单对主从、全局 D435i 和一台腕部 D405。阶段二接齐两对主从和三台相机后，按原版入口录制 HDF5。

## 安装与更新

```bash
ssh piperx
cd /home/cv/gcj/new/projectt/data_collect/code
git submodule update --init third_party/pyAgxArm
./scripts/setup_humble.sh
./scripts/setup_realsense.sh
```

piperx 已安装 Humble、colcon、uv、系统 OpenCV 和 librealsense 2.55.1。项目用 uv 和系统 Python 3.10 创建 `.venv`，继承 ROS 的 `rclpy` 和 `cv_bridge` 所需的系统模块，`uv.lock` 固定 Python 依赖。RealSense ROS 4.55.1 编译到项目下的 `.deps/realsense-install`。离线准备时，可将固定版本的源码压缩包作为 `setup_realsense.sh` 的第一个参数，脚本会校验 SHA-256。新机器需要先准备 Humble、colcon、uv、`ros-humble-cv-bridge`、`python3-opencv`、`ros-humble-diagnostic-updater`、`ros-humble-image-transport` 及 librealsense 2.55.1 开发文件。

## 配置设备

```bash
ip -details link show type can
rs-enumerate-devices -s
cp -n piper_ws/src/piper/config/piperx.yaml piperx.local.yaml
```

用 `piperx.local.yaml` 记录现场角色与序列号，以下命令用 `config:=` 传入它。默认配置暂将 `can0` 映射至左侧、`can1` 映射至右侧，D405 暂映射到左腕。用物理位置核对这三个映射。Linux 可能在重新插拔后重新分配 CAN 名，按 [工位记录](../HANDOFF.md) 的适配器序列号核对。

每条总线使用 1 Mbps。如果接口在开机后处于 DOWN，由管理员执行对应命令。

```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

空的 `firmware` 允许只读启动，SDK 使用 Piper 各档位共有的反馈解码。在独立 CAN 上逐台确认固件版本后，为同侧主从在配置中填写 `default`（≤ S-V1.8-2）、`v183`（S-V1.8-3～7）、`v188`（S-V1.8-8）或 `v189`（≥ S-V1.8-9）。两台臂总线共线时避免发固件查询。若同侧主从跨版本，先核对该组合的解码和控制。可在每侧配置 `publish_hz`、`max_frame_age_sec`、`max_frame_skew_sec`、`joint_speed_percent` 和 `eef_speed_percent`。[SDK 固件参考](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/firmware_reference.md)

## 阶段一启动

在两个终端分别运行，每个终端都从项目根目录开始。用本地配置时分别追加 `config:="$PWD/piperx.local.yaml"`。

```bash
./start_mode0.sh side:=left
```

```bash
./start_cam.sh cameras:=first
```

在第三个终端读取一条消息即可。单次现场检查控制在 1 分钟内。

```bash
source scripts/ros_env.sh
timeout 5 ros2 topic echo /follower/joint_left --once
timeout 5 ros2 topic echo /leader/joint_left --once
timeout 5 ros2 topic echo /camera_l/color/image_raw --once --qos-reliability best_effort --field header
```

`JointState` 七列为六轴和夹爪宽度，单位分别为 rad 和 m。法兰位姿在 `/follower/end_pose_left`，采集器读取对应 `/follower/end_pose_euler_left`。相机 RGB 话题命名为 `/camera_f/color/image_raw` 和 `/camera_l/color/image_raw`。D405 彩色流由驱动的 Depth Module 提供，启动脚本已配好 640×480、30 FPS 和话题映射。只读启动遇到 `等待主臂六轴和宽度模式夹爪广播目标` 时，现场检查主臂是否处于联动示教状态，再短时核对同一 CAN 上的 `155`、`156`、`157`、`159` 帧。

## 阶段二录制和查看

填好右腕 D405 的序列号、两侧 CAN 和固件档位。确认原厂联动和主臂目标发布后，在不同终端分别启动下列命令。打开示教服务后，采集脚本启动会调用原版恢复拖动服务。设置 `--fix_zero left` 或 `right` 时，所选侧会收到主从回零请求。

```bash
./start_mode0.sh side:=both allow_teleop_services:=true config:="$PWD/piperx.local.yaml"
./start_cam.sh cameras:=all config:="$PWD/piperx.local.yaml"
```

```bash
source scripts/ros_env.sh
python collect_data/collect_data.py --dataset_dir "$PWD/datasets" --task_name demo
```

回车开始录制，空格停止，按 `s` 保存或 `q` 丢弃。首次录制约 25 秒即可。输出为 `datasets/demo/episode_0.hdf5`（编号自动递增）。文件保留三路 `cam_high`、`cam_left_wrist`、`cam_right_wrist` 和左七维、右七维布局。状态取从臂反馈，动作取主臂广播目标。写盘仍使用 `state[t] + cmd[t+1]`。

```bash
source scripts/ros_env.sh
python collect_data/visualize_episodes.py --dataset_dir "$PWD/datasets" --task_name demo --episode_idx 0
```

LeRobot v2.1 转换使用原版 `convert_data/` 和固定的 `lerobot` 子模块，可放在独立 uv 环境。系统需具备 FFmpeg。

```bash
git submodule update --init lerobot
export PATH="$HOME/.local/bin:$PATH"
uv venv --python /usr/bin/python3 .deps/lerobot-venv
uv pip install --python .deps/lerobot-venv/bin/python -e ./lerobot 'datasets==3.6.0' h5py
.deps/lerobot-venv/bin/python convert_data/convert_to_lerobot.py \
  --src_path "$PWD/datasets" --tgt_path "$PWD/datasets/lerobot" \
  --repo_ids demo --save_repoid demo --cut_head --cut_tail
```

## 回放

真机回放前结束 mode 0，物理断开主臂在 CAN 上的指令来源，让每路 CAN 仅连接对应从臂。填好固件档位，并在配置中设定现场可接受的关节及末端速度。真机测试排在标准采集闭环之后。

```bash
./start_mode1.sh isolated_followers:=true config:="$PWD/piperx.local.yaml"
```

```bash
source scripts/ros_env.sh
python collect_data/replay_data.py --dataset_dir "$PWD/datasets" --task_name demo --episode_idx 0 --replay_mode joint
```

`--replay_mode eef` 使用已记录的末端位姿。4CAN DAgger 和策略推理仍在上游 ROS 1 代码中，排在 2CAN 闭环之后迁移。
