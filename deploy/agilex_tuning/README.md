# SCOUT MINI 与 PiPER 离线调参入口

**[本机实测] 普通轮底盘报 `0x0004`，PiPER 未使能。** 当前仅做离线预览。麦轮仿真不代表本车已支持横移，禁止据此启动驱动或发送 CAN 指令。

## 文件索引

并行工人正在生成和校验脚本与预设，以下文件均已到位。先读手册，再对照离线结果。

| 文件 | 用途 |
| --- | --- |
| [CONTROL_SPECS_AND_TUNING_GUIDE.md](CONTROL_SPECS_AND_TUNING_GUIDE.md) | 实测快照、控制模式、性能边界、分级调参与验收清单 |
| [piper_control_modes.py](piper_control_modes.py) | PiPER 模式切换预览、MIT 与外部阻抗计算 |
| [piper_benchmark.py](piper_benchmark.py) | PiPER 响应基准测试 |
| [scout_omni_controller.py](scout_omni_controller.py) | 麦轮指令限幅、前馈补偿、加减速和模拟急停 |
| [scout_omni_presets.yaml](scout_omni_presets.yaml) | 麦轮调参预设，实车使用前须逐项标定 |

## 离线运行

在仓库根目录执行。无需连接 USB-CAN。**[待实车标定]** 示例中的预设增益、速度、限幅和模拟结果均不得用作本车验收数据。

### PiPER 模式预览

打印各模式的计划步骤。`EnableCheck` 仅表示计划中包含使能检查。

```bash
python3 -B - <<'PY'
from deploy.agilex_tuning.piper_control_modes import ControlMode, PiperModeAdapterStub

adapter = PiperModeAdapterStub()
for mode in ControlMode:
    plan = adapter.preview(mode)
    assert plan["preview_only"]
    print(mode.value, "→", " / ".join(step["state"] for step in plan["steps"]))
PY
```

用仓库已有测试核对反馈解析与预览保护。实测姿态会触发 [piper_arm.py](../piper_arm.py) 的占位软限位。保留原始读数，先核对铭牌和零位，禁止为通过预览而放宽限位。

```bash
python3 -B -m unittest discover -s tests -p test_piper_arm.py -k measured
```

### PiPER 单关节仿真基准

表格和 JSON 均应标有 `SIMULATION_ONLY`。其中 `delay_ms` 是模型设定的延迟，`ss_rad` 是末段平均绝对误差。手册实车验收另测起动延迟和稳态最大绝对误差。

```bash
python3 -B -m deploy.agilex_tuning.piper_benchmark
python3 -B -m deploy.agilex_tuning.piper_benchmark --json
```

### Omni 横移与模拟急停

先看 `SIMULATION_ONLY` 报告中的 `common_step`，比较相同输入下各预设的横移滞后。再看 `profile_limits`，了解各预设自身限幅下的响应。`peak_slip_index` 是模型指标，`estop_zero_latency_s` 只记录指令归零时间。

```bash
python3 -B -m deploy.agilex_tuning.scout_omni_controller --benchmark
```

从 YAML 读取预设并与内置值核对。检查首个周期的横移分量为正、模拟急停后各分量归零。实车制动距离和停稳时间须另测。

```bash
python3 -B - <<'PY'
from time import monotonic
from deploy.agilex_tuning.scout_omni_controller import PRESETS, OmniResponseController, load_presets

profiles = load_presets()
assert profiles == PRESETS, "请核对 YAML 与内置预设的差异"
sim = OmniResponseController(profiles["safe_bringup"], simulation_only=True)
now = monotonic()
sim.command_direction("strafe_left", sim.profile.max_vy, now=now)
first = sim.step(now)
stopped = sim.trigger_estop()
assert first["vy"] > 0 and not any(stopped.values())
print("横移首个周期", first)
print("模拟急停", stopped)
PY
```

## 上游文档

- [SCOUT MINI 与 PiPER 联调记录](../docs/scout_mini.md)含本机快照与接口说明。
- [车端部署入口](../agilex/README.md)含遥控保护排障、通信预检与换轮流程。
