# 右侧采集交接 · 2026-12-14

[曝光与运动模糊测试命令及配置](../04-测试与验证/测试方案/2026-12-15_曝光与运动模糊对照.md) · 640×360、60→30 Hz，基线 150/4000、A 75/4000、B 50/2000。曝光测试单独存储，检查命令为 `python collect_data/compare_camera_v2.py --exposure`。 2026-12-15 三档相机回读通过，61 项回归通过，待实录对比。

2026-12-15 起 V2 默认 640×360。见[视场实测与动态模糊对比](../04-测试与验证/实测记录/2026-12-15_640x360视场与动态模糊.md)。正式六组路径不变，三档测试写入 `datasets/camera_test_v2/640x360/`。旧数据仍在 `640x480/`，对比旧档时显式传入 `--root datasets/camera_test_v2/640x480`。

采集教程、计划、规范和报告统一在 [config/docs](../README.md) 更新。根目录仅留导航。新增测试同步更新测试索引。不要另建本机副本或旧 docs 目录。

[23:00 手动曝光实录](../04-测试与验证/实测记录/2026-12-14_手动曝光60转30两段复核.md) 已验证两条连续保存和正常退出。第 2 段右腕暗部细节较弱，第 3 段夹爪更清晰。从臂跨周期仍按已有约定处理。正式六组录制及分组导出待验。

当前代码基线 `e9549ec`。新成像效果测试使用 `config/camera_test_v2/60hz_to_30hz.yaml`。测试目录可能同时有旧自动曝光和新手动曝光样本，先按保存路径和[帧元数据](../03-数据规范/V2右侧采集.md#核对录制时的相机参数)确认批次。历史六段的统计不代表新曝光的画面效果。

[双相机实机回读](../04-测试与验证/实测记录/2026-12-14_V2相机参数复核.md)。指定 JSON 的 24 项成像参数已在正式 60 FPS 档回读通过，未启动机械臂。58 项回归通过，10 份配置解析结果保持一致。频率测试的两条新实录已核对帧元数据。

[V2 查看器](../02-采集与使用/数据查看与转换.md#v2-数据查看器) 已修复缺图引起的 HTTP 400。六条测试实录通过首、中、末行双路图像与关节动作抽查，时间轴无效点与掩码一致。56 项回归测试通过。下一步在正式分组上检查浏览器播放、保存后退出与[分组导出](../02-采集与使用/数据查看与转换.md#正式分组检查与导出)。

[可靠传输后六段复核](../04-测试与验证/实测记录/2026-12-14_可靠传输后六段复核.md)。图像无内部缺帧。用户接受本批误差，允许 SDK 跨周期快照，保留现有逻辑。历史报告的重建建议不作为导出条件。

[正式采集六组](../02-采集与使用/数据采集.md#v2-旋转红方块正式采集) 使用 config/rotating_red_square_v2/，60→30 Hz，独立输出。V2 仅让 rclpy 接管 SIGTERM，Ctrl+C 由 Python 主线程依序关闭订阅、节点和上下文。55 项测试通过，使用真实 ROS 和模拟设备在等待回车时发 SIGINT 10 次，均正常退出。后续 60→30 实机测试已正常退出。

[三档实录质量与传输修复](../04-测试与验证/实测记录/2026-12-14_右侧三档实录与传输诊断.md)。V2 图像改为 RELIABLE 订阅。回车后检查两路是否都在出 RGB，最多等待 5 秒，缺流时提示并返回准备，不创建空段。若用外部节点，请确认彩色发布支持可靠传输。空格后先排空编码与写盘，按 s 后计算 FK、对齐并发布文件。看到“已保存”或“已隔离”再 Ctrl+C 可正常退出。若在保存期间退出，检查提示的实际临时文件路径。使用 `python collect_data/compare_camera_v2.py --verify-pixels` 检查每段每路完全重复的图像，区分元数据断号与有元数据却没有 RGB。

[右侧 V2 三档频率测试](../02-采集与使用/数据采集.md#v2-右侧双相机三档频率测试) · 30→30、60→60、60→30 Hz，使用 config/camera_test_v2/，结果用 collect_data/compare_camera_v2.py 汇总。

2026-12-14 已配置独立的 LeRobot Dataset v2.1 转换环境。用历史右侧双相机画面和合成机械臂信号构造 61 个观测、60 个候选动作，在第 30 个网格（从 0 计）移除右腕图像。实际输出两段 30 和 29 帧、4 个 AV1 视频、2 个 Parquet。TorchCodec、PyAV 均逐帧回读通过，核对动作、状态、任务文本和 grid_index。AV1 有损，保留无损 HDF5。后续三档实录各取 episode_0 已完成 v2.1 导出回读，详见上方报告。

[右侧录制到 Dataset v2.1](../02-采集与使用/数据采集.md#右侧双相机录制与导出) · [转换和回读](../02-采集与使用/数据查看与转换.md#右侧-v2-导出与回读) · [独立环境](../01-部署与设备/环境与配置.md#lerobot-dataset-v21-环境)

本次范围以用户最新要求为准，仅主视角、右腕、右主从臂。不上线双臂 V2。旧任务保留 V1，通用测试入口为 config/collection_v2.yaml。先阅读[用法与字段](../03-数据规范/V2右侧采集.md)、[离线结果](../04-测试与验证/实测记录/2026-12-14_V2右侧离线.md)和[待测方案](../04-测试与验证/测试方案/2026-12-14_V2右侧.md)。

服务器 /home/cv/gcj/new/projectt/data_collect/code，origin 为 taiyigong333/piper_x_4。复核 git status -sb、git log -1。保留现场 config/local。设备源在 piper_ws/src/piper/scripts，CAN 仅读。旧的 ros_operator、episode_signals 仍服务 V1，其从臂补值规则不适用于 V2。

加载 source scripts/ros_env.sh 后运行 python -m unittest discover -s tests -v。可靠传输后已完成六段复测，现场下一步验证正式分组保存和退出。确认曝光时钟映射，核对六轴和夹爪停发恢复时的独立序号、健康状态和按段清零。只有实机测试通过后再考虑切换旧任务。无需回写旧 HDF5。

## 右侧 V2 代码与配置

|需要修改的内容|入口|
|---|---|
|六个方向与速度标签| `config/rotating_red_square_v2/*.yaml`，保留原启动命令 |
|正式采集共用参数和指令| `config/tasks.yaml` 的 `rotating_red_square_v2`，显式命令行覆盖优先 |
|设备身份、成像和频率| `config/cameras.yaml` 及本地覆盖选择设备，`config/cameras_v2.yaml` 管理成像，任务配置选择 FPS 和网格 |
|启动和保存流程| `collect_data/collect_data.py` → `collection_v2.py`，设备启动共用 `collection_devices.py` |
|订阅和触发| `piper_v2/session.py`。只读 CAN 接收在 `piper_v2/can_recorder.py` |
|异步写盘和无损压缩| `piper_v2/raw_recorder.py`、`piper_v2/image_codec.py` |
|网格对齐和质量统计| `piper_v2/episode_alignment.py`、`piper_v2/episode_quality.py` |
|查看及训练读取| `hdf5_layout.py`，查看入口 `collect_data/view_episodes.py`，转换入口 `convert_data/convert_v2.py` |

外部 Python 脚本若直接导入原根目录的五个内部模块，需要加 `piper_v2.` 前缀，例如 `from piper_v2.image_codec import decode`。采集入口、HDF5 结构和历史数据路径保持不变。
