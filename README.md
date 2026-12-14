# FusionLynx ROS 2

FusionLynx ROS 2 是面向 MotionCore 麦克纳姆轮移动机器人平台的研究型 ROS 2 Humble 总集成仓库，负责机器人描述与静态外参、4D UniLidar L2 + FAST-LIO 前端、GTSAM 固定滞后轮速/LIO 状态融合、RTAB-Map 建图与定位、Gazebo Classic 11 + Nav2 闭环仿真评测、实机 PC 侧一键 bringup 及实验分析脚本。

## System Overview

| 项目 | 说明 |
|---|---|
| 目标平台 | MotionCore 麦克纳姆轮移动机器人 + Unitree 4D UniLidar L2 + Astra Pro 相机 + 树莓派 4B / PC 分体架构 |
| 核心生产管线 | MotionCore 固件 → SDK → ROS 2 驱动 → URDF/静态 TF → 轮速 + FAST-LIO → `state_fusion_backend` (`/odom`) → RTAB-Map (`map -> odom`) |
| 仿真评测管线 | Gazebo Classic 11 (`warehouse_lab` / `corridor_atrium` / `fusionlynx_arena`) + 4D L2 适配 + 滑移扰动 + Nav2 + 离线重算评测 |
| 对比基线 | `orbslam3_ros`（仅作对比实验，不替代生产 FAST-LIO 主链） |
| 权威文档入口 | [AGENTS.md](./AGENTS.md)、[docs/architecture.md](./docs/architecture.md)、[docs/tf.md](./docs/tf.md)、[docs/fusion.md](./docs/fusion.md)、[docs/slam.md](./docs/slam.md)、[docs/deployment.md](./docs/deployment.md) |

## 架构

```mermaid
flowchart LR
    FW[MotionCore Firmware & SDK] --> MC[motioncore-ros2 Driver & Wheel Odom]
    UL[Unitree UniLidar L2 Driver] --> FL[FAST-LIO Frontend: publish_tf=false]
    MC -->|/motioncore/wheel_odom & imu & mag| SFB[state_fusion_backend: GTSAM Fixed-Lag]
    FL -->|/fast_lio/odom| SFB
    DESC[fusionlynx_description: URDF & Static TF] --> SFB
    SFB -->|/odom & TF odom->base_link| RTAB[fusionlynx_mapping / RTAB-Map]
    FL -->|/fast_lio/cloud_registered_body| RTAB
    RTAB -->|/rtabmap/map & /rtabmap/cloud_map & TF map->odom| EVAL[Scripts / Nav2 / Thesis Artifacts]
```

| 层级 | 仓库 / 包 | 职责 |
|---|---|---|
| 下位机与主机 SDK | `MotionCore-Firmware`、`motioncore-client` (`src/motioncore-sdk-v1.0.0/`) | 电机闭环、编码器/IMU 采样、串口线协议与 C/C++/Python SDK |
| 硬件 ROS 2 驱动 | `src/motioncore`、`src/unitree_lidar_ros2`、`src/ros2_astra_camera` | 硬件接入、`/cmd_vel` 下发、轮速里程计、原始 4D 点云与 IMU 发布 |
| 机器人几何与外参 | `src/fusionlynx/fusionlynx_description` | URDF/Xacro、STL 网格与全部 `base_link -> sensors` 静态 TF 唯一真源 |
| LIO 前端与状态融合 | `src/FAST_LIO`、`src/fusionlynx/state_fusion_backend` | 局部激光惯导估计、LIO 健康状态机与权威 `/odom` / `odom -> base_link` |
| 建图定位与系统编排 | `src/fusionlynx/fusionlynx_mapping`、`fusionlynx_slam`、`fusionlynx_bringup` | RTAB-Map 建图/ICP 回环/数据库定位（`map -> odom`）与一键启动 |
| 仿真与评测工具链 | `src/fusionlynx/fusionlynx_gazebo`、`scripts/`、`tools/mineru_mcp/` | Gazebo Classic 11 + Nav2 全栈仿真、rosbag2 采集与轨迹/点云离线分析 |

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 实测 `22.04.5 LTS` |
| ROS 2 | Humble Hawksbill | 全部构建与启动均基于 `/opt/ros/humble` |
| 编译器与构建 | GCC 11+ (C++17)、CMake 3.22+、`colcon` | 实测 GCC 11.4.0、CMake 3.22.1 |
| Python | 3.10+ | 实测 `3.10.12` |
| GTSAM | `ros-humble-gtsam` 4.2.0（含 `GTSAM_UNSTABLE`） | `state_fusion_backend` 必须 |
| RTAB-Map | `ros-humble-rtabmap-ros` 0.23.x | `fusionlynx_mapping` / `fusionlynx_gazebo` 必须 |
| Gazebo + Nav2（仿真） | Gazebo Classic 11、`ros-humble-navigation2` 1.1.x | 仅运行 `fusionlynx_gazebo` 必须 |

### 需要拉取的代码与依赖仓库

#### 1. 主仓库与 Git 子模块（全部位于 `.gitmodules`）

| 路径 | 仓库地址 | 角色 | 是否必须 |
|---|---|---|---|
| `/`（本仓库） | `https://github.com/X-IOT-study/fusionlynx-ros2.git` | FusionLynx 总集成工作区 | 必须 |
| `src/motioncore` | `https://github.com/X-IOT-study/motioncore-ros2.git` | MotionCore ROS 2 驱动、消息、轮速运动学与 IMU 预处理 | 必须（`fusionlynx_description` 依赖 `motioncore_msgs`） |
| `src/FAST_LIO` | `https://github.com/X-IOT-study/FAST_LIO_ROS2.git` | 生产 LIO 前端（适配 UniLidar L2） | 必须 |
| `src/livox_ros_driver2` | `https://github.com/X-IOT-study/livox_ros_driver2.git` | FAST-LIO 编译期接口依赖 | 必须（编译 `fast_lio` 所需） |
| `src/ros2_astra_camera` | `https://github.com/X-IOT-study/ros2_astra_camera.git` | Astra Pro 深度相机驱动 | 可选（仅使用深度相机时） |
| `src/orbslam3_ros` | `https://github.com/X-IOT-study/orbslam3_ros.git` | 视觉 SLAM 对比基线 | 可选（仅视觉对比实验时） |

#### 2. 外部配套仓库与第三方 SDK

| 组件 | 仓库 / 获取方式 | 默认安装位置 | 适用范围 |
|---|---|---|---|
| `MotionCore-Firmware` | `https://github.com/X-IOT-study/MotionCore-Firmware.git` | 独立克隆（下位机烧录） | 实机硬件 |
| `motioncore-client` | `https://github.com/X-IOT-study/motioncore-client.git` | 独立克隆（本仓库已内置 `src/motioncore-sdk-v1.0.0/` 快照） | 实机 SDK 开发 |
| `Livox-SDK2` | `https://github.com/Livox-SDK/Livox-SDK2.git` | `/usr/local` (`cmake && make && sudo make install`) | 编译 `livox_ros_driver2` 所需 |
| `unilidar-sdk2` | Unitree 官方 UniLidar L2 SDK2 | `/usr/local/unilidar-sdk2`（可用 `-DUNILIDAR_SDK_DIR` 覆盖） | 仅编译 `unitree_lidar_ros2` 实机驱动所需 |
| `ORB_SLAM3` + `Pangolin` | `https://github.com/X-IOT-study/ORB_SLAM3.git` | 独立构建（详见 `src/orbslam3_ros/README_zh.md`） | 仅编译 `orbslam3_ros` 对比基线所需 |

## 快速开始：拉取代码、安装依赖与编译

### 1. 克隆仓库并拉取子模块

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
git submodule update --init --recursive
```

### 2. 安装系统与 ROS 2 依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git python3-colcon-common-extensions python3-rosdep \
  libeigen3-dev libpcl-dev libboost-system-dev \
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-rviz2 \
  ros-humble-joint-state-publisher-gui ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
  ros-humble-rclcpp-lifecycle ros-humble-diagnostic-msgs \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-gtsam ros-humble-rtabmap-ros \
  ros-humble-ament-cmake-gtest \
  python3-yaml python3-numpy python3-matplotlib

# 若使用 Gazebo 仿真与 Nav2 自主导航，额外安装：
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup
```

若本机尚未安装 `Livox-SDK2`（`livox_ros_driver2` 编译依赖）：

```bash
mkdir -p ~/tools && cd ~/tools
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir -p build && cd build
cmake .. && make -j$(nproc)
sudo make install
```

### 3. 按场景编译工作区

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

# 场景 A：核心融合与 Gazebo 4D 雷达 SLAM + Nav2 仿真（无需实机 SDK）
colcon build --symlink-install --packages-up-to state_fusion_backend fusionlynx_gazebo

# 场景 B：实机 PC 侧完整 SLAM/融合/建图链路
colcon build --symlink-install --packages-up-to fusionlynx_bringup

# 场景 C：实机 UniLidar L2 硬件驱动（需先安装 /usr/local/unilidar-sdk2）
colcon build --symlink-install --packages-select unitree_lidar_ros2

# 生效安装空间
source install/setup.bash
```

> 如需跳过不需要的对比/相机子模块执行全仓构建，可使用 `--packages-ignore orbslam3_ros astra_camera`。

### 4. 快速运行示例

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# Gazebo 4D 雷达融合 SLAM + 2D 栅格 + Nav2 自主导航仿真与定量评测
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py gui:=true use_rviz:=true
ros2 run fusionlynx_gazebo run_slam_nav2_eval.py /tmp/fusionlynx_eval

# 实机 PC 侧一键启动（需先在硬件端启动 motioncore_bringup 与 unitree_lidar_ros2）
ros2 launch fusionlynx_bringup pc.launch.py
```

## Subdirectories & System Boundaries

- `src/fusionlynx/`：[src/fusionlynx/README.md](./src/fusionlynx/README.md) — FusionLynx 自有 ROS 2 核心包族总览（含以下 6 个包）：
  - `fusionlynx_description`：[src/fusionlynx/fusionlynx_description/README.md](./src/fusionlynx/fusionlynx_description/README.md) — 机器人 URDF/Xacro、传感器外参与静态 TF 真源
  - `state_fusion_backend`：[src/fusionlynx/state_fusion_backend/README.md](./src/fusionlynx/state_fusion_backend/README.md) — GTSAM 4.2 固定滞后轮速/LIO 融合与权威 `/odom`
  - `fusionlynx_mapping`：[src/fusionlynx/fusionlynx_mapping/README.md](./src/fusionlynx/fusionlynx_mapping/README.md) — RTAB-Map 建图、ICP 回环与保存数据库定位
  - `fusionlynx_slam`：[src/fusionlynx/fusionlynx_slam/README.md](./src/fusionlynx/fusionlynx_slam/README.md) — 顶层 SLAM 组合与 FAST-LIO 隔离桥接验证
  - `fusionlynx_bringup`：[src/fusionlynx/fusionlynx_bringup/README.md](./src/fusionlynx/fusionlynx_bringup/README.md) — 实机 PC 侧一键系统组合启动
  - `fusionlynx_gazebo`：[src/fusionlynx/fusionlynx_gazebo/README.md](./src/fusionlynx/fusionlynx_gazebo/README.md) — Gazebo Classic 11 仿真、4D L2 适配、Nav2 与定量评测
- `src/unitree_lidar_ros2/`：[src/unitree_lidar_ros2/README.md](./src/unitree_lidar_ros2/README.md) — Unitree UniLidar L2 ROS 2 硬件驱动（`publish_tf:=false`）
- `scripts/`：[scripts/README.md](./scripts/README.md) — rosbag2 采集、profile 自动实验、RTAB-Map 导出与 `evo` 对比脚本
- `data/`：[data/README.md](./data/README.md) — 实验数据边界与轻量清单约定（原始大文件不入 Git）
- `tools/mineru_mcp/`：[tools/mineru_mcp/README.md](./tools/mineru_mcp/README.md) — 本地 MinerU PDF 解析 MCP stdio 封装
- `docs/`：[docs/architecture.md](./docs/architecture.md) — 架构契约、TF、融合、SLAM、部署与 Git 工作流规范（历史归档见 [docs/archive/README.md](./docs/archive/README.md)）
- 外部/一方子模块与 SDK 快照：`src/motioncore/`、`src/motioncore-sdk-v1.0.0/`、`src/FAST_LIO/`、`src/livox_ros_driver2/`、`src/orbslam3_ros/`、`src/ros2_astra_camera/`（遵循子模块独立版本边界，详见 [docs/development/git_workflow.md](./docs/development/git_workflow.md)）

## Global Invariants

- **单权威动态 TF**：`state_fusion_backend` 唯一发布 `odom -> base_link`，RTAB-Map 唯一发布 `map -> odom`，`fusionlynx_description` 唯一发布 `base_link -> sensors` 静态 TF；FAST-LIO 与 `unitree_lidar_ros2` 在集成系统中必须关闭竞争性 TF。
- **话题与控制契约**：`/cmd_vel` 为统一运动控制接口；`/odom` 为权威局部融合里程计（非 RTAB-Map 输出）；`fusionlynx_gazebo/scripts/persistent_map_viz_node.py` 仅作 RViz2 可视化叠加层，严禁发 TF 或 `/map`。
- **仓库卫生与分支治理**：禁止直推 `main`、禁止绕过 `.githooks`、禁止 `git add .` / `git add -A`；原始 rosbag、点云、RTAB-Map 数据库、构建输出、论文手稿（`paper_rewriting*`）与本地硬编码路径严禁入库。

## Global Side Effects

- `colcon build` 在工作区根目录生成 `build/`、`install/`、`log/`（已由 `.gitignore` 排除）；运行时默认在 `/tmp/` 或 `~/.ros/` 写入 RTAB-Map SQLite 数据库、评测产物与临时缓存。
- 实机与仿真运行期间向 ROS 2 DDS 域发布传感器、`/odom`、`/cmd_vel`、`/tf`、`/tf_static` 与 `/rtabmap/*` 话题。

## System Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

# 1. 编译核心自有包与仿真链
colcon build --symlink-install --packages-up-to fusionlynx_bringup fusionlynx_gazebo

# 2. 运行全部单元测试（state_fusion_backend C++ gtest + fusionlynx_gazebo Python unittest）
colcon test --packages-select state_fusion_backend fusionlynx_gazebo
colcon test-result --verbose --test-result-base build/state_fusion_backend
colcon test-result --verbose --test-result-base build/fusionlynx_gazebo

# 3. 校验关键 launch 参数解析
source install/setup.bash
ros2 launch fusionlynx_bringup pc.launch.py --show-args
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py --show-args
```
