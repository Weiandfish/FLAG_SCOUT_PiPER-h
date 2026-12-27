# SCOUT MINI + 铝支架 + PiPER-H 仿真模型

在仓库根目录运行。生成器和测试只需 Python 3.9+ 标准库，无需 ROS、厂商 SDK、网格文件或 USB-CAN。

```bash
python3 -m deploy.sim_models.generate_mobile_manip_models --out-dir /tmp/agilex_models --wheels mecanum
```

输出目录中有三份文件。

| 文件 | 用途 |
| --- | --- |
| `scout_mini_piper_h_mecanum.urdf` | ROS 2、RViz 和 Isaac Sim 的机器人描述 |
| `scout_mini_piper_h_mecanum.mjcf.xml` | 包含自由底盘、灯光、地面和执行器的 MuJoCo 场景 |
| `manifest.json` | 文件名、轮型、安装偏移、关节限位（度）、夹爪参数和近似标记 |

普通轮用 `--wheels standard`，文件名中的 `mecanum` 相应改为 `standard`。可用 `--gripper-mass-kg 0.60` 指定整个夹爪的质量。重复导出会更新同名文件，保留两套清单时请使用不同输出目录。

## ROS 2 / RViz

加载 ROS 2 环境并安装 [urdf_tutorial](https://github.com/ros/urdf_tutorial/blob/ros2/launch/display.launch.py) 及其依赖后运行以下命令。

```bash
ros2 launch urdf_tutorial display.launch.py model:=/tmp/agilex_models/scout_mini_piper_h_mecanum.urdf
```

在 RViz 将 **Fixed Frame** 设为 `base_link`，查看 **RobotModel**。用 Joint State Publisher GUI 拖动六轴，给两个夹爪滑块设置相同位移。URDF 根链接带惯量，若 KDL 提示忽略根惯量，需要计入底盘动力学时可在下游模型加一个无惯量的虚拟父链接。

## MuJoCo

在已安装 MuJoCo 的 Python 环境中，用下面的代码直接加载字符串并推进一步。也可将上表的 `.mjcf.xml` 交给 `mujoco.MjModel.from_xml_path`。

```python
import mujoco
from deploy.sim_models.generate_mobile_manip_models import generate_mjcf

model = mujoco.MjModel.from_xml_string(generate_mjcf())
data = mujoco.MjData(model)
assert model.nu == 12
for side in ("left", "right"):
    data.actuator(f"gripper_{side}_drive").ctrl[0] = 0.05
mujoco.mj_step(model, data)
```

四轮使用速度目标（rad/s），六轴和两指使用位置目标（rad、m）。执行器名为关节名加 `_drive`。双指独立驱动，示例给出全开目标，实际达到目标需要多个时间步。[MJCF 的 XYZ 外旋](https://mujoco.readthedocs.io/en/stable/XMLreference.html#compiler) 与 URDF 的 RPY 对应。

## Isaac Sim

1. 在 [URDF Importer](https://docs.isaacsim.omniverse.nvidia.com/latest/importer_exporter/ext_isaacsim_asset_importer_urdf.html) 中通过 **File → Import** 选择 `.urdf`，指定 USD 保存位置。
2. 将 **Base Type** 设为 **Mobile**（旧版取消 **Fix Base**），保留文件中的惯量和碰撞体。需要单独查看 `mount_link` 时禁用固定关节合并。
3. 添加地面，将 `base_link` 放到地面上方约 0.105 m。检查四轮接地、关节方向和限位，再启动仿真。轮关节使用速度驱动，机械臂和夹爪使用位置驱动。

## 近似范围与校准

两种 XML 及清单均标注 `approximate_for_sim_not_cad`。坐标与尺寸参考仓库的 [Robot Studio 预览](../robot_studio/web/scene3d.js) 和 [PiPER-H 运动学](../robot_studio/kinematics.py)。

- `base_link` 在四轮轴心的几何中心，X 朝车头、Y 朝左、Z 朝上。轮半径 0.105 m，轴距 0.32 m，轮距 0.47 m。铝支架顶面中心 `mount_link` 位于底盘系 `(+0.16, 0, +0.185) m`，即离地 0.29 m。J1 在该处安装，前移量只计一次。
- `piper_j1` 到 `piper_j6` 依次为 ±154°、0～195°、−175～0°、±127°、±90°、±170°，XML 中均为弧度。沿第六轴局部 +Z 方向 0.091 m 为指尖中点的轴向位置。
- `gripper_left` 和 `gripper_right` 沿局部 +Y 和 −Y 各移动 0～0.05 m，内侧净开口为两者位移之和，最大 100 mm。夹爪质量的 80% 分给 J6 的掌座，两个手指各占 10%。
- 麦轮有交错斜滚子外观，两种轮型都用整轮圆柱接触。没有独立滚子或方向性摩擦，无法据此验证麦轮横移。支架和臂段使用简化实体，惯量按均匀密度计算。
- **用于实车对照前**，请按实车铭牌、对应版本的厂商 URDF 和装配标定值核对车型、轮径、安装位姿、关节零位与方向、工具偏移、质量、质心及惯量。模型中的驱动增益、力矩及速度参数仅供仿真，请勿直接用于实车控制。

## 离线测试

```bash
python3 -B -m unittest discover -s tests -p 'test_sim_models.py' -v
```

测试在内存中捕获 CLI 输出并解析 XML 和清单。MuJoCo 引擎加载可用上方的示例单独验证。
