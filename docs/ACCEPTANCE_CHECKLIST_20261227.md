# 2026-12-27 21:30 车臂实机验收

**到场再操作。** 一人操作，一人守硬件急停，清空车道、夹爪和机械臂扫掠区。按现场规程确认急停有效、负载与限位匹配。遇失联、异响、抖动、下坠或非预期运动，立即硬件急停，排查后从第 1 步重查。网页停止不能替代硬件急停。参见 [PiPER 安全说明](https://static1.squarespace.com/static/5e76e0c52a318c0c1a850442/t/66fa9477f980111a86b42e8b/1727698043682/PiPER%2Bquick%2Bstart%2Buser%2Bmanual%2BEN%281%29.pdf#page=3)和 [SCOUT MINI 手册](https://www.agilex-italia.it/wp-content/uploads/2024/02/SCOUT_MINI_E-BOOK.pdf)，具体操作以现场型号手册为准。

## 1. 状态与健康度

在仓库根目录对已运行的 Studio 执行。脚本只发固定 GET，不启动服务、不访问 USB、不解锁。

```sh
python3 deploy/acceptance_check.py --url http://127.0.0.1:8790 --check-files --json
```

- [ ] 退出码 `0` 表示所选检查通过，`1` 表示检查未通过，`2` 表示地址无效或连接失败。失败时先查 `checks`，暂停实机操作。省略 `--json` 可逐项查看。另加 `--check-tests` 会启动全量单测，建议在隔离的开发环境运行。
- [ ] 选 **UNIT-0**，确认非仿真、非回放，车臂静止且反馈持续刷新。两端 `connected=true`、`error_code=0`、`fault_code=0`、`ee_active=false`。核对电压和当前控制权。若 `base_0` 仅有 `battery_voltage_v` 或嵌套遥测，缺少顶层 `voltage_v`、`control_mode` 仍应报缺项。待机时原生 IK 可为空。

## 2. PiPER-H 纯拖动示教

- [ ] 固定底盘并隔离其驱动。打开「力控 / MIT → 纯拖动示教」，对照 [控制器默认值](../deploy/robot_studio/live_piper.py)复核黄金参数。**Kp = 0，界面 Kd = 0.10**。按 J1 → J6 逐轴核对，调整总滑块会覆盖分轴值。

| 补偿 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 重力 | 100% | 100% | 95% | 100% | 110% | 100% |
| 摩擦 | 120% | 100% | 100% | 100% | 100% | 100% |

- [ ] 确认标定和负载适用，按现场规程支撑防坠，人工确认实机授权后才点「开始拖动示教」。小幅引导，检查无突跳、明显回弹或持续漂移。保持支撑点「退出并锁稳」，确认锁稳后再撤支撑。

## 3. AGILEX Studio 单项点按

仅由现场人员操作。每项从实测位置开始，先低速小幅验证路径，停稳后再试目标档位。每次只提交一次，逐项核对实物和反馈。若操作返回 `preview_only=true`、按钮被锁或反馈不更新，记为待验，禁止连续重发。

- [ ] **末端 & IK** 勾选原生 IK，先 **MOVE_P 60%**，再 **MOVE_L 50%**。选净空内的小位移，分别核对终点与直线路径，观察 `end_pose`、原生 IK 回读和 `ee_active` 回落。
- [ ] **MIT balanced** 点「均衡」会触发当前位置保持。核对 J1–J3 的 Kp/Kd 为 1.5/0.08，J4–J6 为 14/0.65，保持期间无明显漂移或振荡。
- [ ] **MOVE_J** 在关节页点「读取当前」，只改一轴的小角度，核对其余五轴后低速提交，检查 `joints_deg` 与实物一致。
- [ ] **夹爪** 确认夹持区无人无物，核对力矩，小幅改变开度并点「应用夹爪」，核对 `gripper_mm` 与实际开合方向。按规程收拢、支撑并去使能机械臂。

## 4. SCOUT MINI 四向低速复测

- [ ] 按[底盘联调流程](../deploy/agilex/WHEEL_SWITCH_AND_BRINGUP_SOP.md)检查遥控链路、控制权和唯一控制源。普通轮用 `standard`，禁止横移。依次短点 **前进 → 后退 → 左转 → 右转**，每项松开后核对方向、车轮停转、速度归零和故障码为零，再做下一项。
- [ ] [历史四向记录](../reports/runs/live/scout_mini_live_test_20261227.json)为直行 ±0.10 m/s、转向 ±0.30 rad/s，各 0.6 s。峰值为绝对值，方向须现场观察。换麦轮前停车、断电并可靠支撑。确认轮位、固件和控制器支持后，实机轮型切到 `omni`，核对 `allow_vy=true` 再单独验横移。仅选网页「麦轮」不足以确认硬件切换。

## 5. 开源仓库 CI 与图表

- [ ] 停车并按规程结束实机控制。在 [Weiandfish/FLAG_SCOUT_PiPER-h Actions](https://github.com/Weiandfish/FLAG_SCOUT_PiPER-h/actions) 核对目标提交 SHA、各作业结果、测试通过数和跳过数。无对应运行或仅旧提交通过时，记为待验。
- [ ] 在同一提交打开 README 和四张 SVG，对照[本地基准图](../reports/runs/live/plots/)及[末端与 MIT 记录](../reports/runs/live/piper_h_ee_force_tune_20261227.json)。检查末端误差单位 mm、MIT 回稳时间换算为 ms、拖动图 FF 为前馈指令、底盘四向末速度为零。缺测值保留 N/A。记录本次提交、各项通过或待验及异常，历史图表与本次结果分开记录。
