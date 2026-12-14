# 右侧采集交接 · 2026-12-14

[右侧 V2 三档频率测试](../02-采集与使用/数据采集.md#v2-右侧双相机三档频率测试) · 30→30、60→60、60→30 Hz，使用 config/camera_test_v2/，结果用 collect_data/compare_camera_v2.py 汇总。

2026-12-14 已配置独立的 LeRobot Dataset v2.1 转换环境。用历史右侧双相机画面和合成机械臂信号构造 61 个观测、60 个候选动作，在第 30 个网格（从 0 计）移除右腕图像。实际输出两段 30 和 29 帧、4 个 AV1 视频、2 个 Parquet。TorchCodec、PyAV 均逐帧回读通过，核对动作、状态、任务文本和 grid_index。AV1 有损，保留无损 HDF5。尚未用现场新录制的 V2 数据验收。

[右侧录制到 Dataset v2.1](../02-采集与使用/数据采集.md#右侧双相机录制与导出) · [转换和回读](../02-采集与使用/数据查看与转换.md#右侧-v2-导出与回读) · [独立环境](../01-部署与设备/环境与配置.md#lerobot-dataset-v21-环境)

本次范围以用户最新要求为准，仅主视角、右腕、右主从臂。不上线双臂 V2。旧任务保留 V1，新入口为 config/collection_v2.yaml。先阅读[用法与字段](../03-数据规范/V2右侧采集.md)、[离线结果](../04-测试与验证/实测记录/2026-12-14_V2右侧离线.md)和[待测方案](../04-测试与验证/测试方案/2026-12-14_V2右侧.md)。

服务器 /home/cv/gcj/new/projectt/data_collect/code，origin 为 taiyigong333/piper_x_4。复核 git status -sb、git log -1。保留现场 config/local。主流程 collect_data/collect_data.py → collection_v2.Session → raw_recorder.Recorder → episode_alignment.alignment → hdf5_layout。设备源在 piper_ws/src/piper/scripts，CAN 仅读，时间对照和收尾见 episode_quality。旧的 ros_operator、episode_signals 仍服务 V1，其从臂补值规则不适用于 V2。

加载 source scripts/ros_env.sh 后运行 python -m unittest discover -s tests -v。首要待办是现场核验右侧 can1、两台相机和发布节点。确认曝光时钟映射，核对六轴和夹爪停发恢复时的独立序号、健康状态和按段清零。只有实机测试通过后再考虑切换旧任务。无需回写旧 HDF5。
