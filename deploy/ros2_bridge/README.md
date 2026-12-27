# SCOUT MINI Omni + PiPER 的 ROS 2 桥接模板

**初始参考，实车必须标定。** [现有记录](../docs/scout_mini.md)中的底盘装普通轮，曾报遥控丢失保护。先核实轮型、固件和故障状态。普通轮禁止加载全向配置。以下 ROS 命令仅供 Ubuntu 工控机使用，首次验证应在隔离 ROS 域、无底盘驱动的环境进行。

直接复制本目录即可。提供 Nav2 四个节点段、两段静态 TF 和独立 Python 看门狗。车端另需底盘驱动、定位、地图、激光、里程计以及机器人描述。此模板不使能机械臂，也不申请底盘控制权。

## 1. 准备 Ubuntu 和 Nav2 参数

Ubuntu 22.04 推荐 Humble。Jazzy 的官方 Ubuntu 二进制包面向 24.04，固定 22.04 时可用隔离的 24.04 Jazzy 容器，需另验 DDS、时钟和驱动兼容性。见 [ROS REP-2000](https://www.ros.org/reps/rep-2000.html)。先配好对应的 ROS 软件源和基础安装。进入复制后的目录，各终端使用相同的 ROS 环境和隔离域。

```bash
source /opt/ros/humble/setup.bash  # 24.04 + Jazzy 改为 /opt/ros/jazzy/setup.bash
sudo apt install "ros-$ROS_DISTRO-navigation2" "ros-$ROS_DISTRO-nav2-bringup" \
  "ros-$ROS_DISTRO-tf2-ros" "ros-$ROS_DISTRO-launch-ros" python3-yaml
```

用对应发行版的完整参数作底稿，整段替换控制器、平滑器和两张代价地图。已有车端配置时将 `BASE` 指向该文件，复核传感器和外廓设置。下例适用于无命名空间的标准布局，输出文件已存在时会拒绝覆盖。

```bash
BASE="$(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml"
python3 - "$BASE" <<'PY'
from pathlib import Path
import sys, yaml

params = yaml.safe_load(Path(sys.argv[1]).read_text())
params.update(yaml.safe_load(Path("nav2_scout_omni.yaml").read_text()))
for node in ("bt_navigator", "behavior_server"):
    params[node]["ros__parameters"]["robot_base_frame"] = "base_footprint"
params["amcl"]["ros__parameters"].update(
    base_frame_id="base_footprint", odom_frame_id="odom",
    robot_model_type="nav2_amcl::OmniMotionModel")
with open("nav2_merged.yaml", "x") as out:
    yaml.safe_dump(params, out, sort_keys=False)
PY
```

保留发行版的规划器、行为树、定位和已有防撞节点。Humble 使用 `progress_checker_plugin`，Jazzy 使用 `progress_checker_plugins`，模板同时给出。全链统一为非 stamped 的 `geometry_msgs/msg/Twist`。核对 [Humble 启动文件](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/navigation_launch.py) 和 [Jazzy 启动文件](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/launch/navigation_launch.py) 与本机版本是否一致。

## 2. 对齐 TF 和话题

坐标为前、左、上，单位米。定位提供 `map → odom`，驱动或融合节点提供 `odom → base_footprint`，机器人描述提供 `base_footprint → base_link` 及激光外参。每条边仅允许一个发布源。里程计的 `header.frame_id` 和 `child_frame_id` 分别为 `odom`、`base_footprint`，核对实际横移反馈和符号。

- 默认与 [scene3d.js](../robot_studio/web/scene3d.js) 地面原点对齐。若 `base_link` 与地面等高，使用 `ros2 launch "$PWD/mobile_manip_tf.launch.py"`。第一段从 `base_link` 到 `piper_mount_link` 平移 `(0.16, 0, 0.29)`，第二段到 `piper_base_link` 为恒等变换。
- [sim_models](../sim_models/generate_mobile_manip_models.py) 的 `base_link` 位于轮轴，离地 0.105 m。此时在上述命令末尾加 `mount_z:=0.185`，安装面离地仍为 0.29 m。若 URDF 已提供同名 TF，不要重复启动。实车按实测原点和安装姿态修订。

| 话题 | 类型 | 发布者 → 订阅者 |
| --- | --- | --- |
| `/cmd_vel_nav` | Twist | DWB 或经仲裁的恢复动作 → 平滑器、看门狗原始指令输入 |
| `/cmd_vel_smoothed` | Twist | Jazzy 平滑器 → collision_monitor（启用时） |
| `/cmd_vel` | Twist | Humble 平滑器或 Jazzy 防撞节点 → 看门狗最终输入 |
| `/scout/cmd_vel` | Twist | 看门狗 → 唯一底盘驱动 |
| `/odom` | nav_msgs/Odometry | 里程计 → Nav2 |
| `/scan`、`/map` | sensor_msgs/LaserScan、nav_msgs/OccupancyGrid | 激光和地图源 → 定位、代价地图 |
| `/tf`、`/tf_static` | tf2_msgs/TFMessage | 定位、底盘、机器人描述及本 launch → TF 消费者 |
| `/scout_status`、`/joint_states` | scout_msgs/ScoutStatus、sensor_msgs/JointState | 驱动 → 外部状态监控、机器人状态发布器 |

在车端启动文件中检查以下接线。

1. **驱动必须改订阅**。在底盘驱动的 Node 中设置 `remappings=[('/cmd_vel', '/scout/cmd_vel')]`，并核对 `odom_frame=odom`、`base_frame=base_footprint`。驱动沿用默认 `/cmd_vel` 会绕过看门狗。禁止将看门狗输入输出重映射到同一话题。
2. Humble 默认的 `behavior_server` 可直接发到 `/cmd_vel`。在所用本地 launch 的该节点上追加 `('cmd_vel', 'cmd_vel_nav')` 重映射，组件模式也需对应修改。Jazzy 核对恢复动作已走原始输入，保留防撞链路。保证同一时刻只有一个原始指令源，遥控或策略接入前先仲裁。
3. 看门狗用深度 1、可靠传输的两个订阅。用 `ros2 topic info -v` 分别核对三路速度话题的消息类型、QoS 和端点。原始输入必须来自平滑前的真实指令，禁止把平滑后的输出回接为心跳。

## 3. 在隔离环境启动和验收

先启动上面的静态 TF。另开终端启动看门狗，默认 `wheels:=standard`，任一输入中出现非零 vy 会拒绝整帧并发零。下例仅用于麦轮仿真或已确认的 Omni。

```bash
python3 cmd_vel_watchdog_node.py --ros-args -p wheels:=mecanum
```

准备好仿真的地图、定位、TF、里程计和激光后，在已核对话题路由的导航启动文件中传入合并参数。下例用发行版入口，若已自定义路由则换成本地入口。所有节点时钟需一致。

```bash
ros2 launch nav2_bringup navigation_launch.py params_file:="$PWD/nav2_merged.yaml" use_sim_time:=false
ros2 run tf2_ros tf2_echo base_link piper_base_link  # 另开终端
ros2 topic echo /scout/cmd_vel
```

**安全核查**

- [ ] 参考 [safe_bringup](../agilex_tuning/scout_omni_presets.yaml)，合成线速度上限 0.15 m/s，角速度绝对值上限 0.40 rad/s。单独测量侧向加减速、打滑、停车距离，保持 DWB、平滑器和看门狗限值一致。普通轮另配非全向控制器。
- [ ] 收拢并固定机械臂，按轮组、载荷和夹爪的最大投影替换两张地图中的占位矩形，标定膨胀半径、雷达有效量程和盲区。二维雷达无法覆盖所有悬空障碍。未验证动态外廓时禁止边行驶边伸臂。
- [ ] 在无驱动的隔离域分别中断两路输入，尤其要模拟平滑器仍在发旧速度。任一路自最后接收起满 **250 ms** 即由独立稳态时钟定时器直接发零，绕过减速斜坡。测量负载下的实际发布延迟，检查恢复后需新指令才能运动。Twist 不带时间戳，无法识别上游持续重发的陈旧原始指令。
- [ ] [SCOUT MINI 手册](https://www.agilex-italia.it/wp-content/uploads/2024/02/SCOUT_MINI_E-BOOK.pdf#page=40) 的 **500 ms** 保护针对底盘未收到 CAN 控制帧。确认下游驱动失联时不会持续重发旧命令。Python 调度、DDS 和制动均有延迟，250 ms 是软件发零期限，不能保证车辆在该时刻停稳。独立验证硬件急停、故障联锁和失联保护。看门狗本身不检查底盘状态。

仓库根目录可运行离线测试，无须 ROS 或设备。

```bash
python3 -B -m unittest discover -s tests -p test_ros2_bridge_config.py -v
```
