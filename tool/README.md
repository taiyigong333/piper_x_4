# Piper X 模式和助力工具

在 Ubuntu 的机械臂工位运行。需要桌面会话、Python 3.9 或更新版本、Git、Tkinter，以及已启用的 1 Mbps SocketCAN 接口。Ubuntu 默认 Python 缺少 Tkinter 时，可安装 `python3-tk`。工具用工位已有的 `uv` 创建目录内的 `.venv`，没有 `uv` 的工位可用 Python 的 `venv`。安装优先使用版本一致的项目内 SDK 源码，缺少 SDK 源码或依赖缓存时需要联网。

```bash
cd /home/cv/gcj/new/projectt/data_collect/code/tool
./run.sh setup
./run.sh
```

先停止目标侧的采集和控制程序，将目标臂单独接入 CAN，清空运动范围并准备好工位急停。四臂工位同侧主从共总线，设置和点动指令可能被同线设备接收。检查接线后，在窗口里勾选「该 CAN 仅连接目标臂」。窗口预填的 `can1` 和 `v189` 对应工位资料中右侧的 S-V1.9-1，操作其他臂时按实际接口和固件修改。命令行可用 `./run.sh --help` 查看，`--isolated` 对应窗口里的单臂接线确认。

窗口有三个页签。

- **模式与状态**选择并应用模式，然后查询臂端状态。主从角色还需现场确认。
- **六轴助力**读取 J1–J6。只填写要调整的关节，点击「应用已填关节」，或用「应用到六轴」为全部关节设置同一等级。
- **CAN 点动测试**先在「模式与状态」中应用 CAN 控制。单关节点动可选 J1–J6，每次移动 0.5°。末端点动可选基座坐标的 X/Y/Z，每次平移 2 mm，法兰姿态保持不变。测试命令分别使用 `move_j` 和 `move_l`，并向臂端发送 5% 速度档。工具要求六轴已使能、臂端状态正常、六轴实际速度连续 0.25 秒不超过 0.2°/s，随后根据位置反馈判断是否到达。臂端的「到位状态码」记录控制器对目标的反馈，可能在静止时仍显示未到位。若超时或异常，请现场确认机械臂状态后再操作。

## 模式

```bash
./run.sh --can can1 --fw v189 --isolated status
./run.sh --can can1 --fw v189 --isolated mode leader
./run.sh --can can1 --fw v189 --isolated mode can --motion j
```

| 命令 | 含义 |
| --- | --- |
| `mode leader` | 设为联动主臂，进入零力拖动 |
| `mode follower` | 设为联动从臂，接收跟随控制 |
| `mode restore-drag` | 已配置为主臂时恢复零力拖动 |
| `mode can --motion p` | CAN 笛卡尔点位模式 |
| `mode can --motion j` | CAN 关节位置速度模式，省略 `--motion` 时使用此档 |
| `mode can --motion l` | CAN 直线模式 |
| `mode can --motion c` | CAN 圆弧模式 |
| `mode can --motion mit` | CAN MIT 电机透传模式 |
| `mode can --motion js` | CAN 快速关节跟踪（MIT 透传）模式 |
| `mode can --motion cpv` | CAN 关节 CPV 位置和速度模式 |

模式接口只发送切换请求。用 `status` 查看臂端控制模式、运动模式、示教状态和设备状态码。点动前按工位流程人工使能，工具不会自动使能或复位。

## 六轴助力

每轴可设为整数 0–10。每次写入由 SDK 检查控制器应答并回读六轴配置。批量设置按参数顺序逐轴执行，遇到未确认项立即停止。此时用 `assist get` 核对实际配置，先前成功的设置可能已生效。

```bash
./run.sh --can can1 --fw v189 --isolated assist get
./run.sh --can can1 --fw v189 --isolated assist set 2=4
./run.sh --can can1 --fw v189 --isolated assist set 1=3 4=6
./run.sh --can can1 --fw v189 --isolated assist set all=3
```

SDK 固定为四臂项目所引用的版本。[官方 Piper API](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/piper_api.md) · [固件档位参考](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/piper/firmware_reference.md)

维护入口和验证记录见 [交接文档](HANDOFF.md)。
