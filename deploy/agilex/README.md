# SCOUT MINI + PiPER 车端部署

Mac 已锁定两只适配器，最近一次底盘反馈仍有 **0x0004**。Ubuntu 车端尚未验证，先排障，禁止点动。原始记录和点动接口见 [车臂联调说明](../docs/scout_mini.md)。

| 顺序 | 文件 | 用途 |
| --- | --- | --- |
| 1 | [联调与换轮 SOP](WHEEL_SWITCH_AND_BRINGUP_SOP.md) | 从断电检查开始，逐项核对遥控保护、普通轮、Omni 和机械臂 |
| 2 | [99-agilex-can.rules](99-agilex-can.rules) | 按 USB 序列号固定接口名，安装后按 SOP 重新枚举 |
| 3 | [setup_can.sh](setup_can.sh) | 默认只打印计划。仅 `--apply` 修改选中接口，支持 `--target scout\|piper\|both` 和 `--down` |
| 4 | [preflight_check.sh](preflight_check.sh) | 默认只读检查双路 CAN、ROS 域和速度发布者，给出手动抓帧建议。非零退出表示检查失败或不完整 |

在仓库根目录离线预览，无需连接设备。实车点动还需仓库中的 `deploy.scout_mini` 和车端 ROS 2 工作空间。

```bash
deploy/agilex/setup_can.sh --dry-run
deploy/agilex/preflight_check.sh --dry-run
```

两个脚本均不发送 CAN 数据帧、不启动控制驱动、不使能机械臂。接口上线后控制器可参与 CAN 应答，先退出所有可能发令的程序。
