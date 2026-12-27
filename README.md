# FLAG_SCOUT_PiPER-h

松灵 AgileX **`SCOUT MINI`（支持普通轮 / 麦克纳姆轮 Omni）+ `PiPER-H`（固件 `S-V1.9-1` / V3 协议）** 一体化移动操作控制工具包与 **WebGL 3D 控制台 `AGILEX Studio`**。

- **零第三方依赖即可运行仿真/预览与全套 252 项离线测试**（纯 Python 标准库 + 本地离线 Three.js `0.147.0`，无外部 CDN）。
- 支持 **双单元槽位架构**（`UNIT-0` 实机绑定 `PiPER-H + SCOUT MINI`、`UNIT-1` 预留第二组仿真/扩展槽）。
- 已完成 **`PiPER-H`（拖动示教、`MOVE_P/MOVE_L`、`MIT soft/balanced/crisp`）与 `SCOUT MINI` 四向低速实机基准测试**，详见 [docs/REAL_HARDWARE_BENCHMARKS.md](docs/REAL_HARDWARE_BENCHMARKS.md) 与 [docs/ACCEPTANCE_CHECKLIST_20261227.md](docs/ACCEPTANCE_CHECKLIST_20261227.md)。

## 快速启动

### 1. 仿真 / 预览模式（无需硬件）

```bash
python3 -B -m deploy.robot_studio.server --host 127.0.0.1 --port 8790
```

浏览器打开：`http://127.0.0.1:8790/`

### 2. 连接真实硬件（macOS `candleLight` USB-CAN）

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-hardware.txt

# 仅只读遥测（3D 实时镜像真机）
python3 -B -m deploy.robot_studio.server --host 127.0.0.1 --port 8790 --live-readonly

# 允许界面二次解锁（LIVE ARMED）后启用真机一键回零 / 纯拖动示教
python3 -B -m deploy.robot_studio.server --host 127.0.0.1 --port 8790 --live-readonly --allow-live-arm
```

> 硬件适配器默认序列号写在 `deploy/agilex_status.py`、`deploy/piper_go_home.py` 和 `deploy/agilex/99-agilex-can.rules` 中（按序列号而非 USB 枚举顺序绑定）。换用其他 `candleLight` 适配器前，请先替换为你自己的设备序列号。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `deploy/robot_studio/` | **AGILEX Studio** WebGL 3D 移动操作控制台（后端 REST API + 15 Hz JSONL 录制回放 + Three.js 3D 一体化数字孪生 + 一键拖动示教） |
| `deploy/robot_studio/live_piper.py` | `PiPER-H`（`S-V1.9-1` / V3 协议）`gs_usb` 实时双向桥接器（`MOVE_P`/`MOVE_L`/`MOVE_J`/`MIT`/V3 `0x159` 夹爪/一键拖动示教/退出锁稳/防 USB FIFO 超时排空） |
| `deploy/robot_studio/live_scout.py` | `SCOUT MINI` CAN V2 受控桥接器（`standard`/`omni` 麦轮双 profile、40 Hz 控制、加速度斜坡、250 ms 看门狗、急停与安全释放） |
| `deploy/scout_live_test.py` | `SCOUT MINI` 四向低速实车验证脚本（默认 `--dry-run`，加 `--execute` 下发低速脉冲并自动归零待机） |
| `deploy/piper_ee_and_force_tune.py` | `PiPER-H` 末端 `MOVE_P/MOVE_L` 与 `MIT` 三档实测整定脚本 |
| `deploy/generate_benchmark_report.py` | 纯 Python 标准库录包交叉验证辨识与出版级深色 SVG 图表生成器 |
| `deploy/acceptance_check.py` | 严格只读的 `AGILEX Studio` 实时健康度、文件完整性与可选单测一键验收脚本 |
| `deploy/robot_studio/arm_sdk.py` / `kinematics.py` / `teleop.py` | 8 种控制模式、原生 `0x2A2–0x2A4` / `0x2AA–0x2AC` 反馈解码、离线 DLS IK/FK、遥操适配器接口 |
| `deploy/robot_studio/base_sdk.py` | `SCOUT MINI` 普通轮/麦轮全向 SDK（全向直控、螃蟹平移、原地自旋、模拟阿克曼、绕点公转、8 字/方框宏） |
| `deploy/piper_go_home.py` | `PiPER-H` 五次平滑插值缓慢回零工具（默认 `--dry-run`，加 `--execute` 实机回零） |
| `deploy/agilex_status.py` | 双路 `candleLight` USB-CAN 只读诊断工具（支持 `--watch`、`--json`、`--piper-ack`） |
| `deploy/scout_mini.py` / `deploy/piper_arm.py` | 底盘 ROS 2 点动接口与机械臂离线解码/预览工具 |
| `deploy/agilex_tuning/` | 控制模式与性能边界手册、PiPER 二阶仿真基准、SCOUT Omni 50 Hz 响应控制器与 Nav2 预设 YAML |
| `deploy/agilex/` | Ubuntu 车端部署包（`udev` 规则、`setup_can.sh`、`preflight_check.sh`、换麦轮与上电 SOP） |
| `tests/` | 131 项离线单元测试（无需连接真实硬件） |

## 常用命令行工具

```bash
# 只读检查底盘与机械臂状态
python3 -m deploy.agilex_status --piper-ack
python3 -m deploy.agilex_status scout --watch --interval 1 --json

# PiPER-H 缓慢平滑回零（先预览，确认安全后加 --execute）
python3 -m deploy.piper_go_home --duration 8.0 --speed 15
python3 -m deploy.piper_go_home --duration 8.0 --speed 15 --execute

# 运行离线基准
python3 -B -m deploy.agilex_tuning.piper_benchmark
python3 -B -m deploy.agilex_tuning.scout_omni_controller --benchmark

# 运行全部 131 项离线单元测试
python3 -B -m unittest discover -s tests -p "test_*.py"
```

## 安全说明

- 默认启动为 `SIMULATION / PREVIEW` 安全模式；`--allow-live-arm` 仍需界面二次点击「解锁」才可触发 `arm_0` 实机拖动/回零。
- `SCOUT MINI` 在当前 Studio 后端保持严格只读，存在 `0x0004`（遥控信号丢失保护）时禁止下发运动指令。
- 急停快捷键 **`Space`**：立刻终止拖动/回放并尝试在当前实测关节角锁定悬停，不突然失能坠落。
- 重力补偿模型目前为近似未标定参数，实机开启拖动时建议 `Kd=0.15`、`Kp=0.0`、`重力补偿增益=0%` 起步，一手轻托后再缓慢上调。
