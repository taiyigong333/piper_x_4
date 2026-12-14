# piper-aio ROS 2 Humble 迁移实施计划

以 piper-aio 上游提交 `8229e3e` 为基线，在 Ubuntu 22.04 上把 ROS 1 接口移到 ROS 2 Humble，把 `piper_sdk` 换成 `pyAgxArm`。机械臂沿用普通示教的原厂联动，每对主从共用一路 CAN。先接左侧一对 Piper X、全局 D435 和左腕 D405，验收驱动与话题。通过后加右侧主从和右腕 D405，按原版流程录一条 HDF5。**每次测试最多 1 分钟。** [piper-aio 上游](https://github.com/innovator-zero/piper-aio/tree/8229e3e0fc5b6e190137190e01ab3e9de2d474c6)

## 迁移范围

| 模块 | 必要改动 | 兼容要求 |
| --- | --- | --- |
| ROS 工作区和启动脚本 | 用 ament 和 colcon 构建现有 ROS 包。将 ROS 1 launch 改成 ROS 2 launch，更新 `start_cam.sh`、`start_mode0.sh`、`start_mode1.sh` 的启动命令。用 rosidl 生成现有 `piper_msgs`。 | 沿用脚本入口、运行模式、消息字段、话题、服务名和参数含义。保留 `PosCmd`、`PiperStatusMsg` 以及标准消息原有用途。 |
| `piper_start_leader_follower_node.py` | 用 `rclpy` 移植节点。换用 `ArmModel.PIPER_X`、对应固件档位及 SocketCAN。把 SDK 调用集中在机械臂接入层。 | 逐项对照原有反馈字段、命令来源、关节顺序、单位、状态码、使能和回零行为。关节消息继续用节点 ROS 时钟在发布时盖章。 |
| `camera_ws` 和相机配置 | 用 Humble 版官方 RealSense ROS 驱动按序列号启动相机，并将 RGB 话题映射到原采集器的 `/camera_f/color/image_raw`、`/camera_l/color/image_raw`、`/camera_r/color/image_raw`。 | 双对采集时保证原版所需的三路图像、尺寸和编码。优先使用各机支持的 `640×480` RGB 配置，现场核对 D405 流模式与订阅 QoS。 |
| `ros_operator.py`、`collect_data.py`、回放入口 | 将发布、订阅、服务调用、时钟和节点退出替换为 ROS 2 接口。键盘等待期间仍处理订阅回调。 | 沿用原来的参数、同步队列、配帧、保存和丢弃逻辑。保留回零和恢复拖动的原有调用时机。关节和末端回放沿用原有控制模式和分支。 |
| 查看与 LeRobot 转换 | 直接使用原版可视化和 LeRobot v2.1 转换脚本验证输出。 | HDF5 文件名、键名、形状、动作含义及转换字段遵循原版。 |

在 Ubuntu 22.04 的 Humble Python 3.10 环境中核对 `rclpy`、`cv_bridge`、`pyAgxArm` 和原有采集依赖。先在独立 CAN 上逐台核对固件，再使用显式固件档位接入共线。用短采样对照原始 CAN 与 SDK 读数，检查六轴子帧是否齐全，并核对夹爪反馈和控制报文的宽度模式。[Humble 安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [RealSense ROS](https://github.com/realsenseai/realsense-ros/tree/ros2-master) · [pyAgxArm 固件参考](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/firmware_reference.md)

### pyAgxArm 接口对照

| 原版用途 | pyAgxArm 接入 |
| --- | --- |
| 从臂实测反馈 | 用 `get_joint_angles()`、`get_gripper_status()`、`get_motor_states()` 和 `get_flange_pose()` 填原版反馈字段。关节角按 rad、夹爪开口按 m，保留原版速度和 `effort` 各分量的含义。 |
| 主臂广播目标 | 用 `get_leader_joint_angles()` 和 `get_gripper_ctrl_states()` 读取对应的关节、夹爪目标。继续发布到 `/leader/joint_left`、`/leader/joint_right`。 |
| 回零、恢复遥操和回放 | 将三个原服务映射到 `move_leader_to_home()`、`move_leader_follower_to_home()`、`restore_leader_drag_mode()`。回放分别验证关节、末端、夹爪控制以及原有使能和速度设置。 |

4CAN DAgger 和推理保留原版流程，排在普通采集验收之后。DAgger 的拖动进入和退出使用原版 `MotionCtrl_1`，需要先核验选定 SDK 与固件上的等价调用，再验收接管、退出和恢复。[原版驱动](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/piper_ws/src/piper/scripts/piper_start_leader_follower_node.py) · [pyAgxArm 主从接口](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/piper_api.md#leader-follower-arm)

## 原版采集基线

- **操作。** 用原采集入口录制，回车开始、空格停止、`s` 保存或 `q` 丢弃。保留启动时的恢复拖动和 `--fix_zero` 行为。
- **配帧。** 继续从三路相机最新时间戳中取最小值作为基准，各队列取达到该时刻的第一条消息。普通示教首个有效样本只存 observation，写盘仍按原逻辑将 `state[t]` 与下一条有效样本的主臂目标 `cmd[t+1]` 配对。
- **文件。** 继续输出 `episode_<n>.hdf5`，保留 `cam_high`、`cam_left_wrist`、`cam_right_wrist` 以及 `qpos`、`qvel`、`effort`、`eef_pose`、`action` 和 `collect`。双对关节数组为 14 维，先左后右。LeRobot 转换继续沿用原有 `action` 和单独构造的 `eef_action` 字段语义。 [原版配帧](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/ros_operator.py#L149-L161) · [首帧处理](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/ros_operator.py#L649-L668) · [HDF5 写盘](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/collect_data/collect_data.py#L77-L139) · [LeRobot 字段映射](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/convert_data/convert_to_lerobot.py#L190-L202)

## 两阶段短测

**第一阶段的验收点是设备与 ROS 话题。** 原版采集同时要求三路图像、左右主臂目标、左右从臂反馈和末端位姿。`--fix_zero` 会调用指定侧的回零服务，采集时仍读取该侧话题。因此标准 HDF5 闭环排在双对设备接齐后。[必需话题](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/ros_operator.py#L205-L275) · [原版回零参数](https://github.com/innovator-zero/piper-aio/blob/8229e3e0fc5b6e190137190e01ab3e9de2d474c6/collect_data/collect_data.py#L52-L74)

| 阶段 | 单次窗口 | 通过条件 |
| --- | --- | --- |
| 1A 单对主从 | 15 秒 | 在 `can_left` 对照主臂目标、从臂反馈及夹爪开度，核对原话题和 6 轴加夹爪的字段，查看从臂法兰位姿话题。 |
| 1B D435 和 D405 | 15 秒 | 两路 RGB 可预览，分辨率、编码、序列号和话题与配置相符，时间戳连续更新。 |
| 1C 单对与相机同时运行 | 20 秒 | 短时示教时，机械臂话题和两路图像同时稳定更新。通过后接入右侧主从和第二台 D405。 |
| 2A 双对主从 | 10 秒 | 左、右分别动作一次，检查同侧跟随和话题路由。 |
| 2B 三相机 | 15 秒 | 三路图像均可由原采集器订阅，视角与 `cam_high`、`cam_left_wrist`、`cam_right_wrist` 对应。 |
| 2C 原版采集闭环 | 25 秒 | 用原键盘流程保存一条轨迹。检查 HDF5 的三路图像、`(T, 14)` 状态和动作及左、右列顺序。 |

每阶段现场采样合计 50 秒。另用同一 HDF5 的短片段做原版查看器及转换回读，每次最多 60 秒。用少量固定输入检查原版与移植版写盘的字段、维度和首帧配对。真机回放在采集闭环通过后按原 mode 1 做 5–10 秒片段。

## 工位交接

当前完成兼容范围与测试计划的修订。第一次联调记录左侧固件和夹爪、CAN 映射、两台相机序列号及 Humble 依赖版本。阶段 1 留下短测结果及实际话题清单，阶段 2 留下首条标准 HDF5、原版查看结果和转换回读记录。
