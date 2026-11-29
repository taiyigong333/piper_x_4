# Piper AIO 功能说明

piperx 部署版使用 ROS 2 Humble 和 pyAgxArm，把左右两对 Piper X 的示教动作、从臂反馈和三路 RealSense 图像录入同一个 HDF5 episode。每侧各有一个主臂和一个从臂，共用一条 CAN。正常示教时，由机械臂原厂联动执行跟随，主机通过 CAN 读取数据并录制。[使用指南](PIPERX_HUMBLE.md)

## 功能与验收状态

| 功能 | 项目提供的能力 | 验收状态 |
| --- | --- | --- |
| 只读联调 | 启动一侧或两侧机械臂，读取从臂关节、夹爪、法兰位姿和状态。mode 0 同时监听主臂广播目标。 | 11 月 29 日右侧已读到主臂关节及夹爪目标和从臂反馈。左侧联动仍待复核。 |
| 共线跟随 | 同侧主臂直接向从臂广播目标，主机可被动监听供录制使用。 | 11 月 29 日确认右主臂和右从臂并线后跟随。 |
| 主机主动切换 | 规划以独立 CAN 和主机转发控制单侧跟随的启停。 | 待部署与验收。 |
| RealSense 图像 | 按序列号绑定全局和左右腕视角，可逐台配置彩色流和 RealSense ROS 参数。 | D435i 和一台 D405 已同时发布 640×480 RGB。第二台 D405、三相机并行和深度流待验证。 |
| 示教录制 | 按键开始、停止、保存或丢弃一条轨迹。录制器同步图像、从臂观测和主臂目标，生成原版 HDF5。 | 三路图像、14 维字段和常规时间配对通过合成数据验证。真实示教待验收。 |
| 离线查看与筛查 | 读取 HDF5，查看三路 RGB 合成视频、关节和末端曲线，可按关节状态和动作筛查异常 episode。 | 提供原版入口。真实 episode 的回看和筛查待验证。 |
| 真机回放 | 回放关节目标或从臂末端位姿。mode 1 在与主臂隔离的 CAN 上控制对应从臂。 | 两种 ROS 话题均通过合成数据验证。真机使能和运动待验收。 |
| LeRobot v2.1 转换 | 按任务转换 HDF5，可按配置标注指令、排除文件、设置帧率和编码。 | 已用替身验证配置传递。完整编码和训练端读取待验收。 |
| 4CAN DAgger 和策略推理 | 仓库保留上游入口和任务参数。 | 当前属于上游 ROS 1 流程，Humble 迁移待开展。 |

现场设备、CAN 侧别、固件和联调记录由交接文档维护。[工位与验证记录](../HANDOFF.md)

## 控制拓扑

当前部署每对主从共用一路 CAN，主从跟随取决于两臂角色和总线连通。piper-aio 的 ROS 2 监听与录制进程可以独立开始或停止。退出这些进程时，设备间的跟随仍由原厂联动处理。[共线跟随的停止与恢复](PIPERX_HUMBLE.md#共线跟随的停止与恢复)

Humble 的 `arms.yaml` 只定义左右各一个 `can_port`，现有启动文件按侧启动一个节点。仓库中的 `start_dagger.sh` 使用 ROS 1 的 `roslaunch`，四臂独立 CAN 的完整控制和采集入口待迁移到 Humble。[机械臂配置](../config/arms.yaml) · [Humble 启动文件](../piper_ws/src/piper/launch/start_leader_follower.launch.py) · [上游启动脚本](../start_dagger.sh)

需要主机控制跟随启停时，每台臂使用独立 CAN，由主机为每一对控制目标转发。暂停时停止转发，具体的保持行为和输入超时处置需在从臂上验证。恢复前需核对当前姿态与主臂目标的偏差，避免突然追赶。这一控制流程列为后续实施项。

## ROS 2 数据流

```mermaid
flowchart LR
    CAN[左右各一条主从 CAN] --> SDK[pyAgxArm 读取反馈和目标]
    SDK --> ROS[机械臂 ROS 话题]
    CAM[全局和左右腕相机] --> IMG[图像 ROS 话题]
    ROS --> COL[录制器配对观测和动作]
    IMG --> COL
    COL --> FILE[HDF5 episode]
    FILE --> USE[查看 回放和转换]
```

表中的 `{side}` 取 `left` 或 `right`，`{view}` 取 `f`、`l` 或 `r`，分别对应全局、左腕和右腕。

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/follower/joint_{side}` | `sensor_msgs/msg/JointState` | 六轴位置、速度及夹爪宽度和力 |
| `/follower/end_pose_{side}` | `geometry_msgs/msg/PoseStamped` | 从臂法兰位置和四元数 |
| `/follower/end_pose_euler_{side}` | `piper_msgs/msg/PosCmd` | 从臂法兰位置、欧拉角和夹爪宽度，录制器使用这个话题 |
| `/follower/arm_status_{side}` | `piper_msgs/msg/PiperStatusMsg` | 控制模式、机械臂状态和故障位 |
| `/leader/joint_{side}` | `sensor_msgs/msg/JointState` | mode 0 发布主臂广播目标，mode 1 在相同话题订阅关节回放目标 |
| `/follower/pos_cmd_{side}` | `piper_msgs/msg/PosCmd` | mode 1 的末端回放目标 |
| `/camera_{view}/color/image_raw` | `sensor_msgs/msg/Image` | 彩色图像 |
| `/camera_{view}/depth/image_raw` | `sensor_msgs/msg/Image` | 设备启用深度流时发布的深度图像 |

mode 0 默认只读。填写固件档位并开启示教服务后，可通过 `/can_{side}/go_zero_leader`、`/can_{side}/go_zero_leader_follower`、`/can_{side}/restore_leader_follower_mode` 请求主臂回零、主从回零或恢复拖动。服务成功表示已发送请求，到位状态需通过设备反馈确认。[机械臂节点](../piper_ws/src/piper/scripts/piper_start_leader_follower_node.py) · [相机节点](../piper_ws/src/piper/launch/start_cam.launch.py)

## HDF5 数据约定

一条 episode 存为 `<dataset_dir>/<task_name>/episode_<编号>.hdf5`。下表的 $T$ 为保存的步数。14 维机械臂数组的前 7 维属于左侧，后 7 维属于右侧。

| 数据集 | 形状和类型 | 内容 |
| --- | --- | --- |
| `/observations/images/{camera}` | `(T, 480, 640, 3)`，`uint8` | 默认图像键为 `cam_high`、`cam_left_wrist`、`cam_right_wrist` |
| `/observations/qpos` | `(T, 14)`，`float32` | 从臂六轴位置（rad）和夹爪宽度（m） |
| `/observations/qvel` | `(T, 14)`，`float32` | 从臂六轴速度（rad/s），每侧夹爪速度填 0 |
| `/observations/effort` | `(T, 14)`，`float32` | 每侧前六项填 0，第七项记录夹爪力（N） |
| `/observations/eef_pose` | `(T, 14)`，`float32` | 各侧 `[x, y, z, roll, pitch, yaw, gripper]`，位置与宽度用 m，角度用 rad |
| `/action` | `(T, 14)`，`float32` | 主臂在 CAN 上广播的六轴目标和夹爪宽度 |
| `/collect` | `(T,)`，UTF-8 字符串 | 普通示教记录为 `teleop` |
| `/observations/images_depth/{camera}` | 写盘定义为 `(T, 480, 640)`，`uint16` | 可选深度字段，640×480 原样保存，640×400 上下各补 40 行零。两种尺寸已用合成帧写盘回读，三相机实录待验收 |

录制器取各相机队列最新时间戳中的最早值作为配对基准，再从每个必需队列取达到该时刻的首条消息。第一组同步样本通过关节数据检查时，录制器先缓存观测，再使用下一组有效目标，常规结果为 `state[t] + cmd[t+1]`。若第一组样本因关节全零被丢弃，原版逻辑仍推进同步样本计数，固定一帧偏移需要单独核对。关节回放读取 `/action`，末端回放读取 `/observations/eef_pose`。[同步与采样](../ros_operator.py) · [写盘](../collect_data/collect_data.py) · [回放](../collect_data/replay_data.py)

## 参数入口

相机、机械臂、录制、回放和转换各有默认 YAML。任务文件按任务名提供语言指令和流程覆盖。各工位的改动放在 `config/local/`。采集和回放接受同名任务覆盖，显式命令行参数优先。LeRobot 转换以输入目录名匹配任务指令。[默认配置](../config/) · [参数示例](PIPERX_HUMBLE.md#配置目录)
