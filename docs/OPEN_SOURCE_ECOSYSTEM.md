# PiPER-H 与 SCOUT MINI 开源项目选型

[离线仿真] AGILEX Studio 的仿真与预览使用 Python 标准库和本地 Three.js。macOS 真机桥通过 [PyUSB 与 gs-usb](../requirements-hardware.txt) 访问 candleLight。下列项目分别用于核对协议、离线标定和车端集成，均无需加入默认启动依赖。

## 横向比较

前两列为 [公开资料]，链接指向上游。最后一列是本仓库的选择，涉及真机的建议均属 [待实车标定]。

| 项目、定位与主要依赖 | 优势与使用边界 | 在本仓库怎样用 |
| --- | --- | --- |
| [piper_sdk](https://github.com/agilexrobotics/piper_sdk) · 官方 PiPER Python 接口，依赖 python-can | [V3 变更表](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/V3/CHANGELOG-V3.MD)逐字节描述协议。V2 和 V3 部分帧共用 ID，但 MOVE M 枚举、MIT 力矩位宽不同 | 用 V3 帧作为[编解码](../deploy/robot_studio/kinematics.py)对照，逐字节测试模式、零值和边界值，避免混用 V2 示例 |
| [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm) · 官方多机型 Python 驱动，依赖 python-can 和相应后端 | 统一 PiPER、Nero 等设备接口，提供 MIT 控制。上游 macOS 示例用 slcan，与本项目直接访问 gs_usb 的路径不同 | 新硬件可单独实现适配器。先对照只读角度、速度和力矩量纲，再评估替换传输层，保留现有授权检查 |
| [Reimagine-Robotics/piper_control](https://github.com/Reimagine-Robotics/piper_control) · Python 封装与标定工具，依赖 piper_sdk、NumPy，重力扩展用 MuJoCo、SciPy | 可记录轨迹与反馈，复用模型计算。[1.4.0](https://pypi.org/project/piper-control/1.4.0/) 支持回归，[1.5.0](https://pypi.org/project/piper-control/1.5.0/) 改用直接模型。采样程序会移动机械臂 | 单独建离线分析环境，按版本复核 NPZ 字段、单位和拟合调用。只导入通过留出验证的参数 |
| [kehuanjack/agilex-arm-gravity-compensation](https://github.com/kehuanjack/agilex-arm-gravity-compensation/blob/imp/README.md) · `imp` 分支，pyAgxArm、Pinocchio、URDF 与碰撞库 | 提供重力、关节阻抗和笛卡尔阻抗示例，便于检查动力学。模型质心、安装方向与末端附件直接影响输出 | 先离线对比同姿态的重力向量和符号。单独核验 PiPER-H 描述文件，禁止直接沿用其他型号增益 |
| [piper_ros](https://github.com/agilexrobotics/piper_ros) · 机械臂 ROS 工作区，所查 Noetic 说明使用 catkin、piper_sdk、MoveIt | 有机械臂描述、驱动和规划示例。ROS 发行版、构建工具、固件与 URDF 需配套 | 先核对关节名、零位与 TF。做 ROS 2 集成前单独确认目标分支与消息类型，禁止将 Noetic 启动说明当作 ROS 2 配置 |
| [ugv_sdk](https://github.com/westonrobot/ugv_sdk) / [scout_ros2](https://github.com/agilexrobotics/scout_ros2) · C++ 底盘 SDK 与 ROS 2 封装，依赖 CMake、Asio、CAN 和 ROS 2 工作区 | SDK 支持 Mini Skid、Omni。ROS 节点提供状态、消息、模型和控制，轮型需匹配启动文件，驱动可能请求控制权 | 实车运动留给 Linux 车端。按[轮型与驱动检查](../deploy/docs/scout_mini.md)核实状态、唯一指令源和停车路径。Studio 的底盘 USB 链路保持只读 |
| [piper-physics](https://docs.rs/piper-physics/0.0.3/piper_physics/) · Rust crate，nalgebra，默认特性依赖原生 MuJoCo | 可分别计算纯重力、含速度项的部分逆动力学和含加速度项的完整逆动力学。需要 Rust 与原生库环境 | 离线批量复算同一组姿态，用纯重力模式交叉核对。与 Python 端共用模型时，两者一致仍不能验证真实质量与质心 |

## 集成顺序

1. **协议先行。** [公开资料] V3 的 `0x151` 用 `0x06` 选择 MOVE M，`0x15A–0x15F` 使用 12 位 `t_ref`，原 CRC 半字节改作力矩字段。编码范围不能充当关节安全限值。用[离线桥接测试](../tests/test_live_piper.py)核对帧与异常退出。
2. **统一数据再比较模型。** [已真机验证] 本项目的[零位保持电流](GRAVITY_AND_FRICTION_CALIBRATION.md)只覆盖给定夹爪和固件。[待实车标定] 对照工具统一关节顺序、正方向、rad、rad/s、N·m 和重力方向，区分电流、关节力矩与协议指令值。先比较静态残差，再引入摩擦。
3. **真机只保留一个写入方。** [待实车标定] 从 Studio 切到上游 SDK 或 ROS 驱动前，先托稳停机、退出原控制进程、释放适配器，再用只读反馈核对身份。进程内锁无法约束另一个驱动。接入边界见[系统架构](ARCHITECTURE.md)。
