# fusionlynx_slam

`fusionlynx_slam` 是 FusionLynx SLAM 系统的顶层启动与配置编排包，负责统一组合 FAST-LIO 前端、`state_fusion_backend` 固定滞后状态融合后端与 `fusionlynx_mapping` (RTAB-Map) 建图定位模块，并提供隔离的 FAST-LIO 到 `base_link` 桥接验证入口。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | 顶层 SLAM 编排与参数配置包（算法本身由各独立子包提供） |
| 编排子包 | `fast_lio`、`state_fusion_backend`、`fusionlynx_mapping` |
| 核心配置 | `config/fusionlynx_slam.yaml`、参数测定文档 (`parameter_measurement_plan.md` / `参数测定方案.md`) |
| 主要入口 | `launch/slam.launch.py`、`launch/fast_lio_base_test.launch.py`、`scripts/fast_lio_base_bridge.py` |

## 架构

```mermaid
flowchart LR
    U[/unilidar/cloud & /unilidar/imu] --> F[fast_lio: publish_tf=false]
    M[/motioncore/wheel_odom & imu & mag] --> S[state_fusion_backend]
    F -->|/fast_lio/odom| S
    S -->|/odom & TF odom->base_link| R[fusionlynx_mapping / RTAB-Map]
    F -->|/fast_lio/cloud_registered_body| R
    R --> O[/rtabmap/map & /rtabmap/cloud_map & TF map->odom]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库验证环境 |
| ROS 2 | Humble | 基于 `ament_cmake` 与 Humble launch |
| C++17 / PCL / Eigen3 | 系统安装 | 编译依赖子模块 `fast_lio` 所需 |
| GTSAM / RTAB-Map | `ros-humble-gtsam` 4.2、`ros-humble-rtabmap-ros` | 由 `state_fusion_backend` 与 `fusionlynx_mapping` 所需 |

### 需要拉取的代码与依赖仓库

编译与运行本包需要拉取以下子模块（`fast_lio` 编译依赖 `livox_ros_driver2`）：

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
git submodule update --init --recursive src/FAST_LIO src/livox_ros_driver2 src/motioncore
```

> 若从零编译 `livox_ros_driver2`（`fast_lio` 依赖其消息定义），需先安装 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2.git)（详见根 [README.md](../../../README.md)）。

### ROS 2 依赖

| 包 | 用途 |
|---|---|
| `fast_lio` | LiDAR-惯导里程计前端（子模块 `src/FAST_LIO`） |
| `state_fusion_backend` | 轮式 + LIO 固定滞后因子图融合后端 |
| `fusionlynx_mapping` | RTAB-Map 建图与定位启动封装 |
| `fusionlynx_description` | 提供静态 `base_link -> lidar_link / body` TF 树 |
| `launch` / `launch_ros` | 顶层与隔离验证 launch 启动编排 |
| `rclpy` / `nav_msgs` / `geometry_msgs` / `tf2_ros` | `fast_lio_base_bridge.py` 隔离验证桥接节点 |

### 系统依赖安装

```bash
sudo apt update
sudo apt install -y \
  libpcl-dev libeigen3-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-gtsam ros-humble-rtabmap-ros
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_slam
source install/setup.bash
```

## 运行与使用

### 运行前置条件

`slam.launch.py` 不启动 MotionCore 驱动、UniLidar 驱动和 `robot_state_publisher`。实机或隔离运行时需先启动底层驱动与机器人描述：

```bash
ros2 launch motioncore_bringup motioncore_bringup.launch.py
ros2 launch unitree_lidar_ros2 launch.py publish_tf:=false
ros2 launch fusionlynx_description display.launch.py use_rviz:=false
ros2 launch fusionlynx_slam slam.launch.py
```

> 分体部署（树莓派 + PC）时，在树莓派运行硬件驱动，在 PC 运行 `fusionlynx_description` 与 `fusionlynx_slam`（或直接使用 `fusionlynx_bringup pc.launch.py`）。

### 常用启动参数

```bash
# 默认全栈（FAST-LIO 无独立 RViz + state_fusion_backend + RTAB-Map）
ros2 launch fusionlynx_slam slam.launch.py

# 仅建图（外部已提供 /odom 与 /fast_lio/cloud_registered_body）
ros2 launch fusionlynx_slam slam.launch.py run_fast_lio:=false run_state_fusion:=false

# 指定 FAST-LIO 配置或关闭建图
ros2 launch fusionlynx_slam slam.launch.py fast_lio_config_file:=unilidar_L2.yaml run_mapping:=false

# 基于已有 RTAB-Map LiDAR 数据库定位
ros2 launch fusionlynx_slam slam.launch.py \
  mapping_database_path:=/absolute/path/fusionlynx_lidar_map.db \
  localization:=true \
  initial_pose:="x y z roll pitch yaw"
```

### 隔离验证：FAST-LIO 到 `base_link` 桥接链

在评估轮速/LIO 融合前，可运行不启动 `state_fusion_backend` 的隔离验证链：

```bash
ros2 launch fusionlynx_slam fast_lio_base_test.launch.py use_rviz:=true
```

该链通过运行时 TF `base_link <- lidar_link` 将 FAST-LIO 的 `camera_init -> lidar_link` 转换并首帧归零，仅发布 `/fast_lio/base_odom` 与 `fast_lio_odom -> base_link`，不发布生产 `/odom` 或 `odom -> base_link`。

## Interface

- `[launch/slam.launch.py:generate_launch_description]`：声明参数 `run_fast_lio`、`run_state_fusion`、`run_mapping`、`system_params_file`（默认 `config/fusionlynx_slam.yaml`）、`fusion_profile`、`wheel_odom_topic`、`fast_lio_odom_topic`、`mapping_database_path`、`localization`、`initial_pose`、`rtabmap_args`、`fast_lio_config_path`、`fast_lio_config_file`（默认 `unilidar_L2.yaml`）、`fast_lio_rviz`、`fast_lio_rviz_config`。
- `[launch/fast_lio_base_test.launch.py:generate_launch_description]`：启动 FAST-LIO + `fast_lio_base_bridge.py` + RTAB-Map 隔离验证链，声明参数 `use_rviz`、`use_mapping`（默认 `true`）、`mapping_database_path`（默认 `~/.ros/fusionlynx_fast_lio_base_test.db`）、`localization`、`initial_pose`、`rtabmap_args`、`fast_lio_config_path`、`fast_lio_config_file`、`tf_lookup_timeout_sec`（默认 `0.05`）。
- `[scripts/fast_lio_base_bridge.py:FastLioBaseBridge]`：节点类，订阅 `/fast_lio/odom`，查询 `base_link <- lidar_link` 静态 TF，发布 `/fast_lio/base_odom` 与 `fast_lio_odom -> base_link`。
- `[config/fusionlynx_slam.yaml]`：系统级默认融合参数（默认 `fusion_profile: D`）。

## Invariants

- `[launch/slam.launch.py]` 强制向 FAST-LIO 传入 `publish_tf: "false"`，确保动态 `odom -> base_link` 唯一归属 `state_fusion_backend`。
- `[scripts/fast_lio_base_bridge.py:FastLioBaseBridge]` 严禁硬编码第二套 `lidar_to_base_xyz/rpy` 外参，必须从运行时 TF 树查询，且拒绝错误 frame、无效或倒退时间戳；隔离验证结果不得等同于正式融合验收。
- `localization:=true` 必须与包含 `Data.scan` 的 LiDAR 数据库配合使用，单独传入 `mapping_database_path` 不会切换至定位模式。
- 参数调优顺序必须遵循 `parameter_measurement_plan.md` / `参数测定方案.md`：先核对坐标系、时间同步和物理外参，严禁用增大噪声协方差掩盖系统接口错误。

## Side Effects

- 级联启动 `fast_lio`、`state_fusion_backend`、`fusionlynx_mapping` 进程及对应话题、动态 TF 与 RTAB-Map SQLite 数据库读写。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_slam
source install/setup.bash

# 检查 launch 参数与依赖解析
ros2 launch fusionlynx_slam slam.launch.py --show-args
ros2 launch fusionlynx_slam fast_lio_base_test.launch.py --show-args

# 隔离链路运行时核查（需已启动硬件驱动与 fusionlynx_description）
ros2 topic echo /fast_lio/odom --once
ros2 topic echo /fast_lio/base_odom --once
ros2 run tf2_ros tf2_echo fast_lio_odom base_link
ros2 run tf2_ros tf2_echo base_link lidar_link
ros2 run tf2_ros tf2_echo base_link body
ros2 topic hz /fast_lio/base_odom
```
