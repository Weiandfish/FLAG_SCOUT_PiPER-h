# 松灵 SCOUT MINI 与 PiPER 联调

## 本机实测

2026-12-26 首次接入 Mac。从照片可读出 SCOUT MINI 和 PiPER 标识，底盘安装普通轮。两只 candleLight 的 USB 型号都是 `1d50:606f`。按适配器序列号区分设备，USB 插入顺序和 Linux 的 can0、can1 编号都可能改变。

| 设备 | USB-CAN 适配器序列号 | CAN 速率 | 收到的反馈 |
| --- | --- | --- | --- |
| SCOUT MINI | `0049003E4548570120353731` | 500 kbit/s | 0x211、0x221、四个驱动器等 |
| PiPER | `002D00194548570320353731` | 1 Mbit/s | 0x2A1 至 0x2A8、六个驱动器、0x4AF 版本响应 |

底盘首次多轮采样均收到 `0x211  02 03 01 18 00 04 00 00`。按 [SCOUT MINI 手册表 3.1 和 3.2](https://www.agilex-italia.it/wp-content/uploads/2024/02/SCOUT_MINI_E-BOOK.pdf#page=19)，状态 0x02、模式 0x03、28.0 V、故障字节 0x04 表示遥控模式下的遥控信号丢失保护。0x221 的前向速度、角速度均为零。先保持摇杆回中、周围净空，核对遥控器供电、对频和接收机连接。故障存在时不要尝试运动或强制切换控制权。

机械臂返回主控标识 `Piper_H_MC`、硬件 `H-V1.2-1`、软件 `S-V1.9-1`。版本取自 [PiPER SDK](https://github.com/agilexrobotics/piper_sdk) 的 0x4AF 版本查询。六轴和夹爪有反馈，采样时待机，六轴均未使能，状态和故障码均为零。主控标识不能单独确定整臂销售子型号。未做使能、回零、夹爪动作或底盘试跑。

## 在 Mac 复查

在仓库根目录执行。检查程序会占用并配置适配器，先退出其他正在使用这两只 USB-CAN 的驱动。底盘只监听。臂端识别到 PiPER 帧后开启正常接收，以便 CAN 控制器应答。脚本不发 CAN 数据帧，不查询版本。若交换了适配器与车臂的接线，需要先重新核实序列号。

```bash
PY="$HOME/Library/Caches/agilex-status/bin/python"
"$PY" -m deploy.agilex_status         # 两路
"$PY" -m deploy.agilex_status scout   # 只查底盘
"$PY" -m deploy.agilex_status piper   # 只查机械臂
```

此 Mac 已有 libusb，检查程序用隔离环境。若缓存清理后需重建，执行以下命令。

```bash
python3 -m venv "$HOME/Library/Caches/agilex-status"
"$HOME/Library/Caches/agilex-status/bin/python" -m pip install pyusb==1.3.1 gs-usb==0.3.1
```

## 底盘接口

命令行与 Python 默认只预览。方向以车头为准，左转指从上向下看逆时针原地旋转。速度为车体坐标系下的开环目标，按时间点动，不保证精确位移或角度。

| 动作 | 命令 | 速度分量 | 轮型 |
| --- | --- | --- | --- |
| 前进、后退 | `forward`、`backward` | +vx、−vx | 两种 |
| 原地左转、右转 | `turn_left`、`turn_right` | +wz、−wz | 两种 |
| 向左、向右平移 | `strafe_left`、`strafe_right` | +vy、−vy | 仅 mecanum |
| 停车 | `stop` | 全零 | 两种 |

```bash
python3 -m deploy.scout_mini turn_left --speed 0.2 --seconds 0.4
python3 -m deploy.scout_mini strafe_right --wheels mecanum
python3 -m unittest discover -s tests -p test_scout_mini.py
```

```python
from deploy.scout_mini import drive, move

move("forward", speed=0.08, seconds=0.4)
move("turn_right", speed=0.2, seconds=0.4)
move("strafe_left", wheels="mecanum")
drive(vx=0.04, vy=0.03, wz=-0.1, wheels="mecanum", seconds=0.5)
move("stop")
```

调试限幅为合成线速度 0.15 m/s、角速度 0.4 rad/s、单次 0.05 至 2 秒。普通轮拒绝任何非零 vy。换轮前先确认该车的控制器和固件支持 Omni，核对滚子安装方向，再使用 Omni 驱动和 `wheels="mecanum"`。软件参数不能核实实物轮型。

## 真机发送条件

当前 Mac 做了 USB-CAN 读取和离线测试。运动发送依赖 Linux、ROS 2、[松灵 scout_ros2](https://github.com/agilexrobotics/scout_ros2/tree/bf0110ff44cc70cdda2931d69f0e2669a3e26b9d) 和 ugv_sdk。先核实底盘 CAN 口、排除故障、确认机械臂收拢固定、场地净空且现场人员能随时停车。官方驱动启动会请求命令控制权，检查阶段不要启动。根据实际轮型选择一个驱动，`<底盘接口>` 需替换为已核实的 SocketCAN 接口名。

| 轮型 | 官方驱动 |
| --- | --- |
| 普通轮 | `ros2 launch scout_base scout_mini_base.launch.py port_name:=<底盘接口>` |
| 麦克纳姆轮 | `ros2 launch scout_base scout_mini_omni_base.launch.py port_name:=<底盘接口>` |

命令行显式加 `--execute` 或在 Python 传 `execute=True` 才发布 ROS 2 Twist。接口要求独立 ROS 域中的 /scout 是 /cmd_vel 唯一订阅者。发非零指令前检查驱动参数、其他发布者和 /scout_status，要求底盘状态正常、故障码为零且处于 CAN 控制模式。点动期间检查状态消息是否持续到达，结束或中断时尝试连发三帧零速。状态消息可能来自驱动缓存，无法代替独立的 CAN 失联保护。程序崩溃、掉线或其他控制源持续发令时，软件停车无法保证生效。首次真机运动前须核实硬件停机和超时保护。
