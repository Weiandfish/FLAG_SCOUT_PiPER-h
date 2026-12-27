# SCOUT MINI 换轮与车臂分级联调

**当前禁止运动。** [Mac 实测记录](../docs/scout_mini.md)中普通轮底盘报 `0x0004`、28.0 V，PiPER 待机、未使能、无故障。以下全是待 Ubuntu 车端验证的步骤。命令从仓库根目录逐条执行，任一条件不满足就停在该步。

## 1　断电检查与遥控保护

- [ ] 断电后固定底盘，用额定承载足够的支架架空四轮，清空轮周及臂工作区。臂收拢固定、保持未使能。指定一人操作、一人守硬件急停，确认停机范围和失联保护。异常立即急停，停止发令，查明原因后再复位。
- [ ] 核对遥控器电量、接收机供电与插接、对频和链路指示，摇杆回中。按本车手册上电检查遥控连接。遥控器优先级高，禁止靠强切 CAN 控制权或清故障帧绕过保护。
- [ ] 必须复查连续 `0x211`。若尚无监听环境，仅先完成第 2 节通信部署，再回此项。按[手册表 3.1、3.2](https://www.agilex-italia.it/wp-content/uploads/2024/02/SCOUT_MINI_E-BOOK.pdf#page=19)，从 0 编号，字节 0 状态应为 `00`，字节 4–5 故障应为 `00 00`。原样本 `02 03 01 18 00 04 00 00` 表示遥控模式下丢信号。确认 `0x221` 速度为零，车轮静止。此时不要求字节 1 已为 CAN 模式。

## 2　Ubuntu 通信部署与只读核验

- [ ] 工控机具备 Bash、`gs_usb`、`iproute2`、`can-utils`、ROS 2 和已构建的 [ugv_sdk、scout_ros2](https://github.com/agilexrobotics/scout_ros2/tree/bf0110ff44cc70cdda2931d69f0e2669a3e26b9d)。关闭可能占用总线或发布速度的服务。断电循线给两端贴标，逐路核对转接器，禁止凭 USB 顺序猜测。

| 车端接口 | candleLight 1d50:606f 序列号 | bit/s | 预期周期帧 |
| --- | --- | ---: | --- |
| `can_scout` | `0049003E4548570120353731` | 500000 | `0x211`、`0x221` |
| `can_piper` | `002D00194548570320353731` | 1000000 | `0x2A1`–`0x2A8`、`0x261`–`0x266` |

- [ ] 检查 /etc/udev/rules.d 中的同名文件和其他 CAN 命名规则。已有同名文件先比对并保留旧版，确认后才安装。只在车端执行：

```bash
sudo install -m 0644 deploy/agilex/99-agilex-can.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

- [ ] 安全停机后逐只重插 USB 或重启工控机。对每路运行 `udevadm info --attribute-walk --path=/sys/class/net/can_scout`（另一路改为 `can_piper`），核对同一 USB 父设备的 VID、PID、序列号和实际接线。别名只跟随适配器。
- [ ] 每个终端先加载对应 ROS 2 和工作空间的 `setup.bash`，分配同一个现场独占的非默认域（下例 42 仅示例）。核对预览后再配置。重复配置会中断通信。

```bash
export ROS_DOMAIN_ID=42
deploy/agilex/setup_can.sh --dry-run
sudo deploy/agilex/setup_can.sh --apply
deploy/agilex/preflight_check.sh
```

- [ ] 两路均有管理标志 `UP`、CAN 状态 `ERROR-ACTIVE`、上表速率、`qlen 1000`、`restart-ms 100`。后者仅用于 [bus-off 自动恢复](https://docs.kernel.org/networking/can.html)，不提供运动超时保护。按预检提示手动抓帧，必要时单独用 `timeout 3s candump can_scout,211:7FF` 复查。确认两路帧型和实时数值，完成第 1 节后才可继续。
- [ ] 无驱动时可能尚无 `/cmd_vel`。在独立域内重复预检，确认无其他发布者、订阅者或控制进程。发现任何未知节点、查询报错或反馈中断，禁止启动驱动。

## 3　普通轮首次点动

- [ ] 保持架空、净空，核实硬件急停与控制器超时停机功能。按本车手册交接控制权。**启动驱动会请求控制权**，此时才单独运行 `ros2 launch scout_base scout_mini_base.launch.py port_name:=can_scout`。不得同时启动两种驱动。
- [ ] 另一终端重跑预检，按下表逐项确认。ROS 发现有延迟，状态可能来自缓存，须与连续 CAN 帧、实物交叉核对。

| 核验 | 放行条件 |
| --- | --- |
| `ros2 topic info /cmd_vel -v` | 0 个发布者，唯一订阅者为根命名空间下的 `/scout` |
| `ros2 param dump /scout` | `port_name=can_scout`、`is_scout_mini=true`、`is_omni_wheel=false`、`simulated_robot=false` |
| `ros2 topic echo /scout_status` | 持续更新，`vehicle_state=0`、`error_code=0`、`control_mode=1`，且 `0x211` 字节 1 为 `01` |

先用 `python3 -m deploy.scout_mini forward --speed 0.04 --seconds 0.2` 预览。替换动作逐项检查，明确放行后才在单条命令末加 `--execute`。旋转用 `--speed 0.1`（rad/s）。停车用 `python3 -m deploy.scout_mini stop --execute`。每项后核实轮停、速度归零，再做下一项。软件停车不能替代硬件急停。

- [ ] `stop` 静止 → `forward` 前进 → `backward` 后退 → `turn_left` 俯视逆时针 → `turn_right` 顺时针 → `stop`。普通轮禁止横移。
- [ ] 架空核对轮向与停止响应，按厂家流程验收急停及复位无自启。停机断电、撤架落地后，在封闭平坦净空区重新通过前述检查，逐项确认实际方向与停车。

## 4　麦克纳姆轮 / Omni 专项

- [ ] 先由松灵确认本车控制器、固件和轮组支持 Omni，并按厂家流程设置底盘模式。停车、退出驱动、断电防复启、可靠支撑后换轮。软件选项不能切换硬件能力。
- [ ] 车头朝上俯视，检查四轮上方滚子轴线，对角同向、相邻镜像。向车心相交为 X，反向排列为 O。以该套件官方手册的观察面、轮位图和紧固要求为准，未确定 X/O 时禁止试转。
- [ ] 重做第 1、2 节。只启动 `ros2 launch scout_base scout_mini_omni_base.launch.py port_name:=can_scout`。重复第 3 节核验，改为 `is_omni_wheel=true`，点动选 `--wheels mecanum` 或 Python 的 `wheels="mecanum"`。
- [ ] 先架空再落地，分开验证前后、`strafe_left` 左移、`strafe_right` 右移、左前斜移、左右原地旋转、停车和急停。横移不得明显偏航。斜移用下行预览，逐项放行后才将 `execute` 改为 `True`。

```bash
python3 -c 'from deploy.scout_mini import drive; print(drive(vx=0.03, vy=0.03, wheels="mecanum", seconds=0.2, execute=False))'
```

## 5　PiPER 首次使能前

- [ ] 底盘停稳、防滚、退出底盘驱动并隔离底盘运动。按铭牌确认整臂子型号、夹爪、安装方向及匹配的[官方 SDK](https://github.com/agilexrobotics/piper_sdk) 与手册。Mac 读到的 `Piper_H_MC / H-V1.2-1 / S-V1.9-1` 仅为主控信息。
- [ ] 核对 `can_piper` 连续反馈、状态和故障均为零、六轴均未使能、关节位置可信。核实机械与软件限位、线束余量、扫掠区和断电下坠风险，指定专人守臂端急停。
- [ ] 满足手册规定的支撑与解锁条件后，由现场人员按对应型号流程手动使能。零负载、低速、小幅逐轴测试，检查停止响应。异常立即急停，勿盲目回零。收工按手册支撑、收拢、去使能并退出驱动。

两端安全停机、退出所有控制程序后，按需执行 `sudo deploy/agilex/setup_can.sh --target both --down --apply`。关闭 CAN 不能代替停车或去使能。

## 6　排障速查

| 现象 | 停机后检查 |
| --- | --- |
| USB 顺序漂移、仍叫 can0/can1 | 查 `gs_usb`、父设备序列号和冲突规则，重新加载并逐只重插 |
| 波特率错配、BUS-OFF | `ip -details -statistics link show dev can_scout`，另一口同查。核对线缆、速率，再用 `--target scout` 或 `--target piper` 单路配置 |
| CAN 无 ACK、重复同一帧 | 查对端供电、CAN_H/L、终端匹配、速率和只听模式。纯监听节点不应答，不用试发控制帧探测 |
| 双路接反、帧型不符 | 停机断电循线，重新核对序列号与标签，恢复正确接线后逐路复验 |
| `0x0004` 不消除 | 回第 1 节查遥控链路和接收机，保留原始帧联系松灵，禁止抢控 |
| `/scout` 参数不匹配 | 查 ROS 域、重复节点、工作空间版本、轮型与 launch 文件，退出错误驱动再复核，勿跳过点动保护 |
