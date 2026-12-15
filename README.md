# Piper X 数据采集

当前 V2 流程采集右侧主从臂、主视角和右腕 RGB。两路相机以 640×360、60 FPS 采集，按 30 Hz 网格对齐。原始数据保存在 HDF5，可离线导出 LeRobot Dataset v2.1。旧版单臂和双臂任务保留在 V1。

[文档总览](docs/README.md) · [部署](docs/01-部署与设备/环境与配置.md) · [任务采集](docs/06-任务采集/README.md) · [查看与导出](docs/02-采集与使用/数据查看与转换.md#v2-数据查看器) · [测试记录](docs/04-测试与验证/README.md) · [项目交接](docs/05-V2升级/CODEX_HANDOFF.md)

V2 自动启动默认使用**方案 A**，主视角曝光 75、增益 48，右腕曝光 4000、增益 64。采集前检查补光和夹爪暗部细节。[参数 JSON](config/devices/d405_d435i_2026_12_15_a.json) · [使用与核对](docs/01-部署与设备/环境与配置.md#修改相机)

## 快速开始

**正式采集**请打开[顺时针与逆时针 × 10、20、30°/s 六组命令](docs/06-任务采集/旋转红方块.md)。转盘在现场单独设置。下方命令用于频率测试，文件写入测试目录。

在已部署的 piperx 工位进入仓库根目录。确认右侧 `can1` 为 UP，主从臂配对正常，两路相机空闲。以下示例自动启动采集节点，无需另开相机或机械臂进程。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code
source scripts/ros_env.sh
ip -brief link show can1
python collect_data/collect_data.py --config config/v2/camera_test/60hz_to_30hz.yaml
```

回车准备，移动主臂或夹爪触发。空格停止，按 `s` 保存或 `q` 丢弃。看到“已保存”后回车继续，或按 Ctrl+C 退出。测试结果在 `datasets/camera_test_v2/640x360/60hz_to_30hz/`。

## 项目文件树

下列为主要目录和入口。带“本机”标记的内容由工位维护，Git 不跟踪。

```text
.
├── README.md                       项目入口
├── docs/                           教程、规范、验证和交接
│   ├── README.md                   按操作查找文档
│   ├── 01-部署与设备/               环境、接线、设备配置和排障
│   ├── 02-采集与使用/               示教、录制、日志、查看和导出
│   ├── 03-数据规范/                 HDF5 字段、时间轴和有效性
│   ├── 04-测试与验证/               测试方案、实测记录和离线回归
│   ├── 05-V2升级/                   实施计划和当前 CODEX_HANDOFF.md
│   ├── 06-任务采集/                 各任务的采集步骤、分组命令和保存位置
│   ├── HANDOFF.md                  历史交接记录
│   └── 项目说明.md                  上游项目与旧版流程参考
├── config/                         运行时 YAML 配置和相机参数归档
│   ├── devices/                    机械臂、相机预设及方案 A 参数 JSON
│   ├── defaults/                   collection.yaml、tasks.yaml、replay.yaml、conversion.yaml
│   ├── v2/                         右侧双相机采集入口
│   │   ├── collection.yaml         通用录制，与 60→30 频率测试共用默认输出
│   │   ├── rotating_red_square/    顺时针、逆时针各三档速度
│   │   ├── camera_test/            30→30、60→60、60→30 Hz
│   │   └── exposure_test/          基线、A、B 三组曝光对照
│   ├── v1/                         旧版旋转任务和相机测试
│   └── local/                      本机覆盖，保留原文件名
├── collect_data/                   采集、查看、质量检查和重对齐命令
├── collection_v2.py                V2 启动、录制、保存和退出
├── collection_devices.py           设备参数合并与节点管理
├── piper_v2/                       消息接收、CAN、编码写盘、时间对齐和质量统计
├── piper_config.py                 配置加载、参数校验和旧路径兼容
├── hdf5_layout.py                  HDF5 读取与连续有效段筛选
├── convert_data/                   LeRobot 转换与回读检查
├── scripts/                        ROS 环境、依赖安装和设备检查
├── piper_ws/                       Piper ROS 2 工作区
├── camera_ws/                      相机工作区与驱动相关文件
├── lerobot/                        LeRobot 子模块
├── third_party/pyAgxArm/           机械臂 SDK 子模块
├── inference/                      推理客户端与运行入口
├── tool/                           辅助工具
├── tests/                          自动化回归测试
└── datasets/                       本机采集数据、日志和导出结果
```

## 选择配置

|要做的事|配置或命令|数据目录|
|---|---|---|
|正式采集，顺时针低速示例|[cw_slow.yaml](config/v2/rotating_red_square/cw_slow.yaml)|`datasets/rotating_red_square_v2/cw/slow/`|
|比较相机和网格频率|[三档配置](config/v2/camera_test/) · `python collect_data/compare_camera_v2.py`|`datasets/camera_test_v2/640x360/`|
|比较运动模糊|[曝光测试步骤](docs/04-测试与验证/测试方案/2026-12-15_曝光与运动模糊对照.md) · `python collect_data/compare_camera_v2.py --exposure`|`datasets/exposure_test_v2/640x360/60hz_to_30hz/`|
|查看已保存文件|`python collect_data/view_episodes.py --root datasets`|浏览器打开 <http://127.0.0.1:8765>，远程访问见[隧道命令](docs/02-采集与使用/数据查看与转换.md#v2-数据查看器)|

- [任务公共参数](config/defaults/tasks.yaml) 管理六组正式采集的频率、分辨率和训练指令。分组 YAML 定义方向、速度标签与输出子目录，现场另行设置转盘。
- [基础相机配置](config/devices/cameras.yaml) 选择设备，[V2 成像参数](config/devices/cameras_v2.yaml) 设置曝光、增益和白平衡。工位覆盖仍写在 `config/local/`。
- 原有采集命令的旧 `--config` 路径仍可解析。[配置目录与迁移说明](docs/01-部署与设备/环境与配置.md#配置目录) 列出新路径和优先级。数据目录及 HDF5 格式不变。

## 离线检查

在已加载 ROS 环境的仓库根目录运行 `python -m unittest discover -s tests`。测试不要求实际录制。涉及真实设备时另按[现场验收方案](docs/04-测试与验证/测试方案/2026-12-14_V2右侧.md)核对。
