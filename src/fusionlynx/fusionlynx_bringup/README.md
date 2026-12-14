# fusionlynx_bringup

`fusionlynx_bringup` 提供 FusionLynx 实机 PC 侧的一键组合启动入口，按顺序拉起 `fusionlynx_description`（URDF/静态 TF/RViz2）与 `fusionlynx_slam`（FAST-LIO + `state_fusion_backend` + RTAB-Map）。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | PC 侧系统级一键组合启动包（纯 launch 编排，不含算法源码） |
| 编排子包 | `fusionlynx_description`、`fusionlynx_slam` |
| 前置硬件层 | 树莓派或本机已运行 `motioncore_bringup` 与 `unitree_lidar_ros2` (`publish_tf:=false`) |
| 主要入口 | `launch/pc.launch.py` |

## 架构

```mermaid
flowchart LR
    H[Hardware Layer: motioncore_bringup + unitree_lidar_ros2] --> P[pc.launch.py]
    P --> D[fusionlynx_description/display.launch.py]
    P -->|TimerAction 1.0s| S[fusionlynx_slam/slam.launch.py]
    D --> TF1[Static TF + /joint_states + RViz2]
    S --> TF2[/odom + TF odom->base_link + TF map->odom]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | PC 主机端运行环境 |
| ROS 2 | Humble | 与树莓派硬件端保持相同 `ROS_DOMAIN_ID` |

### 需要拉取的代码与依赖仓库

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
git submodule update --init --recursive src/FAST_LIO src/livox_ros_driver2 src/motioncore
```

### ROS 2 依赖

| 包 | 用途 |
|---|---|
| `ament_cmake` | 安装 `launch/` 目录与 `README.md` |
| `launch` / `launch_ros` | 启动参数声明与 `TimerAction` 延时拉起 |
| `fusionlynx_description` | 启动 `robot_state_publisher`、编码器关节发布与唯一 RViz2 |
| `fusionlynx_slam` | 启动 FAST-LIO、`state_fusion_backend` 与 RTAB-Map |

### 系统依赖安装

请先满足下层依赖包的系统依赖（详见 [fusionlynx_description](../fusionlynx_description/README.md) 与 [fusionlynx_slam](../fusionlynx_slam/README.md)）：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-rviz2 \
  ros-humble-gtsam ros-humble-rtabmap-ros ros-humble-pcl-ros ros-humble-pcl-conversions \
  python3-yaml
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_bringup
source install/setup.bash
```

## 运行与使用

先在树莓派（或直连硬件的终端）启动 MotionCore 与 UniLidar 驱动，再在 PC 侧执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch fusionlynx_bringup pc.launch.py
```

基于已有 RTAB-Map LiDAR 地图重新定位时，必须显式传入 `localization:=true`：

```bash
ros2 launch fusionlynx_bringup pc.launch.py \
  mapping_database_path:=/absolute/path/fusionlynx_lidar_map.db \
  localization:=true \
  initial_pose:="x y z roll pitch yaw"
```

按指定实验 Profile 启动并关闭 RViz：

```bash
ros2 launch fusionlynx_bringup pc.launch.py fusion_profile:=E use_rviz:=false
```

## Interface

- `[launch/pc.launch.py:generate_launch_description]`：声明参数 `use_rviz`（默认 `true`）、`use_joint_state_gui`（默认 `false`）、`run_fast_lio`、`run_state_fusion`、`run_mapping`、`fusion_profile`、`wheel_odom_topic`、`fast_lio_odom_topic`、`mapping_database_path`（默认 `/tmp/fusionlynx_%Y%m%d_%H%M%S.db`）、`localization`（默认 `false`）、`initial_pose`、`rtabmap_args`。

## Invariants

- **唯一动态 TF 权威**：
  - `map -> odom`：仅由 RTAB-Map 发布；
  - `odom -> base_link`：仅由 `state_fusion_backend` 发布；
  - `base_link -> sensors`：仅由 `robot_state_publisher` 与静态 TF 发布；
  - FAST-LIO 强制不发动态 TF，且其独立 RViz 窗口强制关闭 (`fast_lio_rviz: "false"`)。
- `[launch/pc.launch.py]` 通过 `TimerAction(period=1.0)` 保证 `robot_state_publisher` 与静态 TF 先于 SLAM 节点就绪。
- **部署边界**：本包刻意不启动 `motioncore_bringup` 或 `unitree_lidar_ros2`，避免在分体部署中二次拉起硬件驱动；也不得通过修改 bringup 掩盖子系统缺陷。
- 默认 `mapping_database_path` 每次启动生成带时间戳的 `/tmp/fusionlynx_*.db`，续图或定位必须显式传入既有路径。

## Side Effects

- 在 `/tmp/` 下生成新的 RTAB-Map SQLite 数据库（除非显式覆盖 `mapping_database_path`）。
- 拉起完整 PC 侧 ROS 2 节点图与 RViz2 图形界面。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_bringup
source install/setup.bash

# 检查所有启动参数与子包引用解析
ros2 launch fusionlynx_bringup pc.launch.py --show-args
```
