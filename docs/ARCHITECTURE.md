# AGILEX Studio 系统架构

浏览器提交意图并显示快照，Python 后端管理设备状态和授权，PiPER 接收线程在本地推进真机动作。**只有 `arm_0` 的拖动和回零有真机动作路径。Studio 中的 SCOUT 始终只读。**

## 数据流与控制边界

实线表示仓库已有调用或数据流，虚线表示待接入的接口。锁节点表示访问约束。箭头指向数据接收方，双向箭头表示请求与反馈。

```mermaid
flowchart LR
    UI["浏览器 · Three.js 3D"] <--> API["server.py · REST"]
    API <--> HUB["HardwareHub · 状态与授权"]
    HUB <--> SIM["Arm / Base SDK · 预览与仿真"]
    TEL["TeleopAdapters · 默认空输入"] --> SIM
    HUB <--> REC["Recorder / Replay"]
    REC <--> LOG["JSONL 快照"]
    HUB <--> USB["_USB_LOCK · 进程内互斥"]
    USB <--> ARM["LivePiPERBridge"]
    ARM <--> PIP["PiPER-H · arm_0"]
    CAR["SCOUT MINI · base_0"] --> RX["SCOUT 只读接收"]
    RX --> USB
    MODEL["kinematics.py · 近似重力"] --> ARM
    GC["GravityCalib · 标定模型"] -.-> ARM
    FC["FrictionComp · 摩擦前馈"] -.-> ARM
    HUB -.-> ROS["ROS 2 Bridge · 预留"]
    ROS -.-> LINUX["Linux 车端 ROS 2"]
```

- **[离线仿真]** 默认监听 `127.0.0.1:8765`。同源页面轮询 `GET /api/state`，通过 `POST /api/…` 提交操作。Hub 更新双单元状态。UNIT-0 可绑定实机，UNIT-1 的 `arm_1/base_1` 仅仿真。浏览器刷新率、Hub 更新和 CAN 收发各自独立。
- **[已真机验证]** [只读记录](../deploy/docs/scout_mini.md)覆盖已登记设备和 PiPER 主控版本。真机遥测使用独立适配器，PiPER 为 1 Mbit/s，正常应答 CAN 帧，SCOUT 为 500 kbit/s 静默监听。只读记录不证明动作或安全功能已验收。
- **[待实车标定]** 图中的 GravityCalib 和 FrictionComp 表示拟接入的计算环节。当前真机桥从实测角计算近似重力。TeleopAdapters 对应现有输入过滤接口，默认 `NullTeleopAdapter`。ROS 2 Bridge 尚未连到 Hub，车端点动由独立程序负责。

## 哪些操作会写硬件

| 启动与授权状态 | Studio 行为 |
| --- | --- |
| 无硬件参数 | 仿真与帧预览，不初始化 USB 设备 |
| 仅 `--live-readonly` | 后台读取车臂遥测，禁止真机运动 |
| `--allow-live-arm` 未解锁 | 允许请求解锁。此时不能启动真机动作 |
| `--allow-live-arm` 加 `POST /api/system/arm_live` 设置 `armed=true` | 允许显式请求 `arm_0` 拖动或回零。若未加 `--live-readonly`，首次真机动作可按需连接 PiPER |
| 两个参数同时启用并解锁 | 使用已有遥测连接，允许上述真机操作。此组合已具备写入能力 |

真机路径为 `/api/arm/arm_0/` 下的 `drag_start`、`drag_params`、`drag_stop` 和 `home`。其中 `drag_start` 和 `home`可能先进入 `enabling`。应跟踪 `drag_active`、`home_active`、`enabled_joints` 和 `alarm`。HTTP 成功只表示请求已受理。全局 `preview_only=false` 也不代表普通关节、夹爪或底盘接口能写真机。

## 关键安全不变量

1. **授权与互斥。** Hub 检查启动权限、解锁状态、槽位、急停与回放状态。拖动和回零互斥。连接期间取消操作会使旧请求失效。默认只监听本机，禁止将控制服务直接暴露到公共网络。
2. **通信串行化。** Hub 的 `_lock` 保护状态与命令，模块级 `_USB_LOCK` 为共享可重入锁，串行化发现、SCOUT 读取与 PiPER 收发。锁只在本进程内有效，外部 SDK 与 ROS 驱动不得并发控制同一硬件。
3. **真机反馈优先。** 桥检查 `0x2A1`、`0x2A5–0x2A7`、`0x261–0x266` 的 0.3 s 新鲜度、错误码、示教状态和软限位。使能等待上限 2.5 s，动作期间要求保持六轴使能。这里的阈值是代码配置，不保证最坏停车时间。
4. **异常退出。** 拖动停止、动作故障、撤销解锁或软件急停时，活动中的桥尝试切回位置控制，目标取最后有效实测角。禁止用仿真角、零位或旧目标替代。锁位发送可能失败，不能依赖浏览器断连触发停车。现场必须具备独立防坠和硬件急停。
5. **底盘与回放隔离。** SCOUT 的 `0x0004` 遥控信号丢失故障位会阻止受保护的底盘操作。录制和回放互斥，回放启动时停止现有动作并撤销解锁。JSONL 按约 15 Hz 记录快照，仅供显示与复盘，不得作为真机指令流或同步高速标定数据。

## 目录与入口

| 入口 | 职责 |
| --- | --- |
| [web/](../deploy/robot_studio/web/) · [server.py](../deploy/robot_studio/server.py) | 本地 Three.js、交互、静态资源与 REST 分发 |
| [hardware_hub.py](../deploy/robot_studio/hardware_hub.py) · [live_piper.py](../deploy/robot_studio/live_piper.py) | 设备注册、授权、SCOUT 采集、USB 互斥、PiPER 动作与看门狗 |
| [arm_sdk.py](../deploy/robot_studio/arm_sdk.py) · [base_sdk.py](../deploy/robot_studio/base_sdk.py) · [kinematics.py](../deploy/robot_studio/kinematics.py) | 车臂状态、仿真、FK/IK、帧编解码与近似重力 |
| [teleop.py](../deploy/robot_studio/teleop.py) · [recorder.py](../deploy/robot_studio/recorder.py) | 输入源、使能开关与滤波，JSONL 录制及时间轴 |
| [agilex_status.py](../deploy/agilex_status.py) · [piper_go_home.py](../deploy/piper_go_home.py) | 设备诊断、回零插值与位置帧封装 |
| [scout_mini.py](../deploy/scout_mini.py) · [agilex/](../deploy/agilex/) | 独立 ROS 2 点动、车端部署与上电检查 |
| [tests/](../tests/) · [标定指南](GRAVITY_AND_FRICTION_CALIBRATION.md) · [开源生态](OPEN_SOURCE_ECOSYSTEM.md) | 离线回归、真机验收方法、上游协议与模型选型 |
