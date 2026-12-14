# state_fusion_backend

`state_fusion_backend` 是 FusionLynx 的固定滞后因子图状态估计后端，基于 GTSAM 4.2 `IncrementalFixedLagSmoother` 融合轮式里程计与 FAST-LIO 相对位姿，并以生命周期节点形式输出全系统唯一的权威融合里程计 `/odom` 与动态 TF `odom -> base_link`。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | 权威局部状态估计器，唯一拥有 `/odom` 与动态 TF `odom -> base_link` |
| 输入话题 | `/motioncore/wheel_odom`、`/fast_lio/odom`、`/motioncore/imu/data`（健康评估）、`/motioncore/imu/mag`（健康评估） |
| 输出内容 | `/odom` (`nav_msgs/msg/Odometry`)、`odom -> base_link` 动态 TF、`/motioncore/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`) |
| 核心库与节点 | `libstate_fusion_backend_core`、`state_fusion_backend_node`、`launch/fusion.launch.py` |
| 实验矩阵 | 支持 Vault `fusion_profile` `A`–`G` 及 `default`/`custom` 开关模式 |

## 架构

```mermaid
flowchart LR
    W[/motioncore/wheel_odom] --> N[StateFusionBackendNode]
    L[/fast_lio/odom] --> N
    I[/motioncore/imu/data] --> N
    M[/motioncore/imu/mag] --> N
    N --> H[LioHealthMonitor]
    N --> B[FusionBackend]
    H --> G[FactorGraphBuilder]
    B --> G
    G --> S[GTSAM IncrementalFixedLagSmoother]
    S --> O[/odom + TF odom->base_link + /motioncore/diagnostics]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库测试环境 |
| ROS 2 | Humble | 使用 `rclcpp_lifecycle` 生命周期节点 |
| 编译器 | GCC 11+ / Clang（C++17） | `CMakeLists.txt` 开启 `-Wall -Wextra -Wpedantic` |
| GTSAM | 4.2.0（含 `GTSAM_UNSTABLE`） | 提供 `IncrementalFixedLagSmoother` |

### 需要拉取的代码与依赖仓库

本包位于主仓库 `src/fusionlynx/state_fusion_backend`，独立编译不依赖外部子模块；运行完整实机/仿真链路时需初始化子模块：

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
# 仅编译与单测本包时无需拉取子模块；运行完整融合链路时按需拉取：
git submodule update --init --recursive src/FAST_LIO src/livox_ros_driver2 src/motioncore
```

### ROS 2 与第三方依赖

| 包 / 库 | 类型 | 用途 |
|---|---|---|
| `gtsam` (`GTSAM`, `GTSAM_UNSTABLE`) | 第三方 / ROS apt | Pose3 因子图、Huber 鲁棒核、固定滞后平滑器 |
| `rclcpp` / `rclcpp_lifecycle` | ROS 2 | 生命周期节点状态机与定时器调度 |
| `nav_msgs` / `geometry_msgs` / `sensor_msgs` | ROS 2 | 里程计、位姿、IMU、磁力计消息 |
| `diagnostic_msgs` | ROS 2 | 发布 `/motioncore/diagnostics` 逐帧健康与创新指标 |
| `tf2` / `tf2_ros` / `tf2_geometry_msgs` | ROS 2 | 广播唯一 `odom -> base_link` 动态 TF |
| `launch` / `launch_ros` | ROS 2 (`exec_depend`) | 运行 `launch/fusion.launch.py` 与参数覆盖 |
| `ament_cmake_gtest` | 测试依赖 | `test_lio_health_monitor` 与 `test_fusion_backend` 单元测试 |

### 系统依赖安装

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake \
  ros-humble-gtsam \
  ros-humble-rclcpp-lifecycle \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-diagnostic-msgs \
  ros-humble-ament-cmake-gtest
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to state_fusion_backend
source install/setup.bash
```

## 核心设计与融合策略

### 传感器输入与外参契约

```text
/motioncore/wheel_odom  -> Wheel Between 相对因子
/motioncore/imu/data    -> LIO 健康评估：静止检测与航向一致性
/motioncore/imu/mag     -> LIO 健康评估：磁场模长稳定性
/fast_lio/odom          -> FAST-LIO 连续相对 Pose3 因子

/odom                   -> 权威融合里程计
odom -> base_link       -> 权威动态 TF
```

当前 v1 契约中，MotionCore IMU 与 MAG 仅订阅并校验时间戳以评估 FAST-LIO 健康状态，不直接进入定位因子图（核心因子图为 Wheel + FAST-LIO + 可选平面软先验；IMU 预积分与标定后的纯航向 MAG 因子为后续扩展，MAG 永不约束 Z 轴）。

FAST-LIO 内部维护 IMU/body 状态并以 `camera_init -> lidar_link` 发布 `/fast_lio/odom`；本后端通过 `lio_lidar_to_base_*` 外参将其折算至 `base_link`，保持输出契约为 `odom -> base_link`（静态 `base_link -> lidar_link` 与 `base_link -> body` 由 `fusionlynx_description` 提供）。

### LIO 自适应健康管理

不对 LIO 做低通滤波。每个 FAST-LIO 样本都会结合当前轮速增量、缓存的 MotionCore IMU 样本、轮速+状态预测与有效 LIO 协方差对角元构建质量上下文：

- 因子图使用连续 FAST-LIO 位姿间的**相对变换**；绝对帧仅用于初始化和恢复对齐，防止前端原点漂移变成逐帧绝对先验。
- 使用 6 维位姿残差与 NIS 评估创新，并用配置的 LIO 位姿/旋转 sigma 作为协方差下限（噪声地板），避免前端近零内部协方差触发误判或过自信因子。
- 轮速与 IMU 运动一致性独立于绝对位移幅值评估，保留真实微小运动。
- 磁场模长突变仅放大 LIO 健康缩放系数，不构造磁航向因子。
- 静止判定要求轮速与 IMU 陀螺阈值持续满足 `static_min_duration`；开启 `use_static_anchor`（Profile F/G）时在确认停车后放大 LIO 协方差并施加有限协方差静止锚。
- `DEGRADED` 保留放大协方差的 LIO 因子并叠加 Huber 鲁棒核（Profile E–G）；`FAILED` 仅剔除 LIO 因子并回退到启用的 Wheel / 平面先验；恢复阶段进入 `RECOVERING`，先将首个稳定 LIO 位姿对齐当前融合状态后再恢复相对因子入图。

### LIO 状态转换日志

仅在健康状态发生转换时打印日志，逐帧高频细节输出至 `/motioncore/diagnostics`（详见 `docs/fusionlynx_lio_logging.md`）：

- `INFO`：初始化或恢复到 `HEALTHY`；
- `WARN`：`DEGRADED` 或 `RECOVERING`（含降权或拒绝）；
- `ERROR`：`FAILED`（含接收超时或不可恢复跟踪丢失）。

### 输出时序与单调事件时钟

回调仅校验并入队样本；唯一由定时器驱动的 `process_pending()` 执行 GTSAM 更新与融合里程计发布。独立的轮速预测定时器在仅轮速模式（Profile A）及 Profile C–G 的 LIO 超时期间发布 `/odom` 与 `odom -> base_link`。

- Profile C–G 以 FAST-LIO 测量时间戳为主时钟，并挂载不晚于该时刻的最新轮速样本；健康 LIO 运行期间不发布超前于最新 LIO 的轮速时间戳，保证跨机传输延迟下的因果顺序。
- 超时看门狗严格使用 steady-clock 接收间隔而非跨传感器 Header 时间差；超出 `reorder_window` 或倒退事件被拒绝，超前超过 `max_future_stamp` 的轮速样本被拒绝。

### Fusion Profiles（Vault `config_fusion_matrix`）

| Profile | Wheel | FAST-LIO | LIO health | Planar prior | Static anchor | Kernel |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| A | yes | no | no | no | no | Gaussian |
| B | no | yes | no | no | no | Gaussian |
| C | yes | yes | no | yes | no | Gaussian |
| D | yes | yes | no | yes | no | Huber |
| E | yes | yes | yes | yes | no | Huber |
| F | yes | yes | yes | yes | yes | Huber |
| G | yes | yes | yes | no | yes | Huber |

默认 YAML（`config/state_fusion_backend.yaml`）设 `fusion_profile: D`；launch 参数留空时保持 YAML 配置，显式传入 `fusion_profile:=default` 或 `custom` 才按单个开关运行。

## 运行与使用

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 默认参数启动（fusion_profile=D）
ros2 launch state_fusion_backend fusion.launch.py

# 显式指定实验 Profile 与话题覆盖
ros2 launch state_fusion_backend fusion.launch.py \
  fusion_profile:=E \
  wheel_odom_topic:=/motioncore/wheel_odom \
  fast_lio_odom_topic:=/fast_lio/odom
```

## Interface

- `[launch/fusion.launch.py:generate_launch_description]`：声明参数 `params_file`、`fusion_profile`、`wheel_odom_topic`、`fast_lio_odom_topic`（映射到节点参数 `fastlio_topic`）。
- `[src/main.cpp:main]`：初始化 ROS 2，自动触发 `state_fusion_backend_node` 的 `configure` 与 `activate` 生命周期跃迁并进入 `spin`。
- `[include/state_fusion_backend/state_fusion_backend_node.hpp:StateFusionBackendNode]`：生命周期回调 `on_configure`、`on_activate`，调度入口 `process_pending`，发布入口 `publish_result`、`publish_diagnostics`。
- `[include/state_fusion_backend/fusion_backend.hpp:FusionBackend]`：ROS 无关 GTSAM Pose3 固定滞后核心，提供 `update`、`predicted_pose`、`convert_lio_pose_to_base`、`reset`。
- `[include/state_fusion_backend/lio_health_monitor.hpp:LioHealthMonitor]`：健康状态机 `observe`、`check_timeout` 与状态枚举 `LioHealthState` (`HEALTHY`, `DEGRADED`, `FAILED`, `RECOVERING`)。
- `[include/state_fusion_backend/factor_graph_builder.hpp:FactorGraphBuilder]`、`[include/state_fusion_backend/factor_types.hpp:FactorType, FactorReliabilityState, FactorReliabilityDecision, factor_type_name]` 与 `[include/state_fusion_backend/factors.hpp]`：可插拔因子构建器 `build_initialization`、`build_motion`、语义因子类型枚举与自定义 `PlanarPriorFactor`、`MagneticHeadingFactor`。

## Invariants

- 本包是全系统唯一的 `/odom` 与动态 TF `odom -> base_link` 发布权威；未激活生命周期状态时严禁发布。
- `[src/state_fusion_backend_node.cpp:process_pending]` 独占 GTSAM 更新路径，传感器回调只允许校验与入队，不得并发写平滑器。
- `[src/lio_health_monitor.cpp:check_timeout]` 仅依据 steady-clock 接收年龄判断超时，绝不拿跨传感器 Header 时间差作超时依据。
- `[src/fusion_backend.cpp:FusionBackend::update]` 恢复后的首帧 LIO 仅对齐状态不插入相对因子，防止恢复跳变。
- `lio_lidar_to_base_xyz/rpy` 必须与 `fusionlynx_description` 的物理安装外参一致，不得在下游用无根据的 identity 变换掩盖安装误差。

## Side Effects

- 向 ROS 2 图广播动态 TF `odom -> base_link`，并发布 `/odom` 与 `/motioncore/diagnostics`。
- 状态转换时通过 `RCLCPP_INFO/WARN/ERROR` 输出结构化健康跃迁日志；配置或激活失败时 `[src/main.cpp:main]` 立即 `rclcpp::shutdown()` 并返回非零退出码。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to state_fusion_backend
colcon test --packages-select state_fusion_backend
colcon test-result --verbose --test-result-base build/state_fusion_backend
```
