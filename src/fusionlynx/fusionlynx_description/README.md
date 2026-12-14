# fusionlynx_description

`fusionlynx_description` 是 FusionLynx 麦克纳姆轮机器人的物理几何、URDF/Xacro 模型、传感器安装外参与静态 TF 权威定义包。它为实机与 Gazebo 仿真提供唯一的机器人描述真源，并通过编码器驱动四轮关节状态发布。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | 机器人几何模型、传感器安装外参、静态 TF 树唯一真源 |
| 输入来源 | `config/robot_params.yaml`、`/motioncore/encoder_raw` (`motioncore_msgs/msg/EncoderRaw`) |
| 输出内容 | `/robot_description`、`/joint_states`、静态 TF (`base_link -> imu_link / mag_link / body / lidar_link -> unilidar_lidar / camera_link`) |
| 主要入口 | `launch/display.launch.py`、`urdf/robot.urdf.xacro` |

## 架构

```mermaid
flowchart LR
    A[config/robot_params.yaml] --> B[launch/display.launch.py]
    B --> C[xacro urdf/robot.urdf.xacro]
    C --> D[robot_state_publisher]
    E[/motioncore/encoder_raw] --> F[static_joint_state_publisher.py]
    F --> G[/joint_states]
    G --> D
    D --> H[Static TF: base_link -> sensors]
    B --> I[static_transform_publisher: lidar_link -> unilidar_lidar]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库验证环境 |
| ROS 2 | Humble | 基于 `ament_cmake` 与 Humble launch API |
| Python | 3.10+ | 运行 `display.launch.py` 与 `static_joint_state_publisher.py` |

### 需要拉取的代码与依赖仓库

本包位于主工作区 `src/fusionlynx/fusionlynx_description`，运行时依赖一方子模块 `src/motioncore` 中的 `motioncore_msgs`：

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
git submodule update --init --recursive src/motioncore
```

### ROS 2 依赖

| 包 | 用途 |
|---|---|
| `ament_cmake` | 构建与资源安装 (`launch`、`config`、`urdf`、`meshes`、`scripts`) |
| `launch` / `launch_ros` | 启动编排与节点参数传递 |
| `rclpy` | `EncoderJointStatePublisher` 节点运行 |
| `motioncore_msgs` | 订阅 `/motioncore/encoder_raw` (`EncoderRaw`) |
| `sensor_msgs` | 发布 `/joint_states` (`JointState`) |
| `robot_state_publisher` | 发布 URDF 描述与静态 TF 树 |
| `xacro` | 展开 `urdf/robot.urdf.xacro` 生成完整 URDF |
| `rviz2` | 可选模型与 TF 树可视化 |
| `joint_state_publisher_gui` | `use_joint_state_gui:=true` 时手动滑块调试车轮关节 |
| `tf2_ros` | 发布 `lidar_link -> unilidar_lidar` 恒等静态变换 |
| `ament_lint_auto` / `ament_lint_common` | 测试阶段代码规范 lint 检查 (`test_depend`) |

### 系统依赖安装

```bash
sudo apt update
sudo apt install -y \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-joint-state-publisher-gui \
  ros-humble-tf2-ros \
  python3-yaml
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_description
source install/setup.bash
```

> 每次修改 `urdf/*.xacro`、`config/robot_params.yaml` 或 `meshes/` 后，必须重新执行 `colcon build` 并重新 `source install/setup.bash`，以保证运行时读取已安装资源。

## 运行与使用

```bash
# 默认模式：订阅 /motioncore/encoder_raw 发布车轮关节并启动 RViz2
ros2 launch fusionlynx_description display.launch.py

# 无头模式（常用于 PC 侧无界面或与 slam.launch.py 组合）
ros2 launch fusionlynx_description display.launch.py use_rviz:=false

# 离线滑块调试车轮关节（不依赖 MotionCore 硬件）
ros2 launch fusionlynx_description display.launch.py use_joint_state_gui:=true
```

## Interface

- `[launch/display.launch.py:generate_launch_description]`：启动入口，声明参数 `params_file`（默认 `config/robot_params.yaml`）、`use_sim_time`（默认 `false`）、`use_rviz`（默认 `true`）、`use_joint_state_gui`（默认 `false`）。
- `[scripts/static_joint_state_publisher.py:EncoderJointStatePublisher]`：节点 `encoder_joint_state_publisher`，订阅 `encoder_topic`（默认 `/motioncore/encoder_raw`），按 `ticks_per_rev`、`encoder_sign`、`zero_offset_ticks` 换算弧度并按 `publish_rate` 发布 `/joint_states`。
- `[urdf/robot.urdf.xacro:robot]`：组合 `urdf/materials.xacro`、`urdf/base.xacro`、`urdf/wheels.xacro`、`urdf/lidar.xacro`、`urdf/camera.xacro` 宏并导出完整 URDF。
- `[config/robot_params.yaml]`：集中声明轮径（`wheel_radius=0.04`）、轴距/轮距（`wheel_base=track_width=0.2141`）与各传感器 `xyz`/`rpy` 安装外参。

## Invariants

- `[urdf/robot.urdf.xacro]` 与 `[config/robot_params.yaml]` 是物理尺寸与传感器外参的唯一真源；当两者默认值不一致时，以 `display.launch.py` 传入的 `params_file` 为准。
- `[launch/display.launch.py:_launch_setup]` 仅发布静态 TF（`base_link -> sensors` 及 `lidar_link -> unilidar_lidar`），严禁发布动态 `odom -> base_link` 或 `map -> odom`。
- `[scripts/static_joint_state_publisher.py:EncoderJointStatePublisher.__init__]` 要求 `joint_names`、`encoder_sign`、`zero_offset_ticks` 长度均为 4，且 `publish_rate > 0`、`ticks_per_rev > 0`，否则抛出 `RuntimeError` 快速失败。
- `wheel_radius`、`wheel_base`、`track_width` 必须与 `src/motioncore/wheel_kinematics` 保持同一物理标定值。

## Side Effects

- `[launch/display.launch.py:_launch_setup]` 通过 `subprocess.check_output(["xacro", ...])` 在启动阶段展开 Xacro。
- 向 ROS 2 图发布 `/robot_description`、`/joint_states`、`/tf_static`；当 `use_rviz:=true` 时打开 `rviz2` 图形窗口。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_description
source install/setup.bash

# 校验 Xacro 展开无语法错误
xacro $(ros2 pkg prefix fusionlynx_description)/share/fusionlynx_description/urdf/robot.urdf.xacro > /tmp/fusionlynx_check.urdf

# 启动并检查静态 TF 链
ros2 launch fusionlynx_description display.launch.py use_rviz:=false use_joint_state_gui:=false
ros2 run tf2_ros tf2_echo base_link lidar_link
ros2 run tf2_ros tf2_echo base_link body
ros2 run tf2_ros tf2_echo lidar_link unilidar_lidar
```
