# fusionlynx_gazebo

`fusionlynx_gazebo` 是 FusionLynx 麦克纳姆轮机器人的独立 Gazebo Classic 11 仿真与定量评测包，集成 4D UniLidar L2 点云协议适配、可复现麦克纳姆滑移/噪声轮速扰动、FAST-LIO + `state_fusion_backend` 融合、RTAB-Map 2D/3D 建图、Nav2 自主导航与闭环轨迹评测内核。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | 独立 Gazebo Classic 11 仿真环境、传感器适配器、Nav2 自主覆盖与 SLAM 定量评测包 |
| 复用真源 | 直接复用 `fusionlynx_description` 的 Xacro/STL/`robot_params.yaml` 与 `state_fusion_backend` 权威 YAML |
| 仿真场景 | `fusionlynx_arena.world` (16m×12m)、`warehouse_lab.world` / `warehouse_lab_cyberpunk.world` (20m×16m)、`corridor_atrium.world` (22m×14m) |
| 核心启动入口 | `launch/sim.launch.py`、`launch/sim_slam.launch.py`、`launch/sim_slam_nav2.launch.py` |
| 评测与测试 | `scripts/run_slam_eval.py`、`scripts/run_slam_nav2_eval.py`、`test/test_gazebo_eval_and_sim.py`、`test/test_sim_smoke.py` |

## 架构

```mermaid
flowchart LR
    G[Gazebo Classic 11 + fusionlynx_gazebo.urdf.xacro] -->|/sim/planar_odom_raw| W[wheel_odom_sim_node.py]
    G -->|/unilidar/cloud_raw| L[unilidar_4d_sim_node.py]
    W -->|/motioncore/wheel_odom| F[state_fusion_backend]
    L -->|/unilidar/cloud| FL[fast_lio]
    G -->|/unilidar/imu| FL
    FL -->|/fast_lio/odom| F
    F -->|/odom & TF odom->base_link| R[RTAB-Map 2D/3D]
    FL -->|/fast_lio/cloud_registered_body| R
    R -->|/rtabmap/map & TF map->odom| N[Nav2 Stack]
    N -->|/cmd_vel| G
    G -->|/sim/ground_truth/odom| E[run_slam_nav2_eval.py + eval_core.py]
    F -->|/odom| E
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库验证环境 |
| ROS 2 | Humble | 基于 `ament_cmake` + `ament_cmake_python` |
| Gazebo Classic | 11.x（实测 11.10.2） | 使用 `libgazebo_ros_planar_move.so`、`ray_sensor`、`imu_sensor`、`p3d` |
| Nav2 | `ros-humble-navigation2` 1.1.x | 使用 `RegulatedPurePursuitController` 与 `NavfnPlanner` |
| Python | 3.10+ (`numpy`, `matplotlib`, `pyyaml`) | 仿真内核、评测与论文图渲染 |
| Blender（可选） | 5.2+（仅重生成 `.world`/网格时） | `scripts/build_blender_scenes.py` 离线重建场景资产 |

### 需要拉取的代码与依赖仓库

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
git submodule update --init --recursive src/FAST_LIO src/livox_ros_driver2 src/motioncore
```

> 说明：`fast_lio` 依赖 `livox_ros_driver2` 接口，`fusionlynx_description` 运行依赖 `motioncore_msgs`（位于 `src/motioncore`）。

### ROS 2 依赖

| 包 | 用途 |
|---|---|
| `gazebo_ros` / `gazebo_plugins` | Gazebo Classic 11 仿真服务器、模型生成与传感器/运动学插件 |
| `fusionlynx_description` | 唯一真源 URDF 宏、网格与 `robot_params.yaml` |
| `fast_lio` | 仿真 LiDAR-惯导前端（加载 `config/unilidar_L2_sim.yaml`） |
| `state_fusion_backend` | 固定滞后状态融合后端（加载权威 `state_fusion_backend.yaml`） |
| `rtabmap_launch` | 2D 占据栅格 (`/rtabmap/map`) 与 3D 点云 (`/rtabmap/cloud_map`) 权威建图 |
| `nav2_controller` / `nav2_planner` / `nav2_bt_navigator` / `nav2_behaviors` / `nav2_smoother` / `nav2_velocity_smoother` / `nav2_lifecycle_manager` | 自主导航与避障控制链 |
| `robot_state_publisher` / `xacro` / `tf2_ros` / `rviz2` | 静态 TF 发布与可视化 |
| `launch` / `launch_ros` / `ament_index_python` / `rclpy` | 启动编排、包资源定位与 Python 节点运行 |
| `action_msgs` / `nav2_msgs` / `nav_msgs` / `geometry_msgs` / `sensor_msgs` / `rosgraph_msgs` / `visualization_msgs` | Nav2 动作接口、里程计/点云/时钟与航点 Marker 消息 |
| `python3-numpy` / `python3-matplotlib` / `python3-yaml` | 仿真内核与定量评测绘图 |

### 系统依赖安装

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-rtabmap-ros \
  ros-humble-gtsam \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  python3-numpy python3-matplotlib python3-yaml
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to fusionlynx_gazebo
source install/setup.bash
```

## 仿真传感器契约与保真度边界

### 模拟传感器契约

- `/cmd_vel` (`geometry_msgs/msg/Twist`) → 全向运动驱动 (`libgazebo_ros_planar_move.so`)
- `/sim/planar_odom_raw` → `wheel_odom_sim_node.py` → `/motioncore/wheel_odom` @ 50 Hz（固定种子麦克纳姆滑移与运动缩放高斯噪声；仅冒烟检查时可设 `wheel_odom_noise:=false`）
- `/joint_states` (`sensor_msgs/msg/JointState`) @ 30 Hz
- `/unilidar/cloud_raw` → `unilidar_4d_sim_node.py` → `/unilidar/cloud`（`unilidar_ros::Point` 22 字节二进制布局：`x, y, z, intensity, ring[0..35], time=0.0`，360°×96° 半球 36 线，供 FAST-LIO `lidar_type: 5`）@ 10 Hz
- `/unilidar/imu` (`frame: body`) @ 200 Hz；`/motioncore/imu/data` (`frame: imu_link`) @ 100 Hz
- `/camera/image_raw` & `/camera/camera_info` (640×480) @ 15 Hz
- `/sim/ground_truth/odom` (`frame: world`) @ 50 Hz
- `/rtabmap/map`（0.05 m 2D 占据栅格）与 `/rtabmap/cloud_map`（权威 3D 地图）
- **RViz2 纯可视化叠加层** (`persistent_map_viz_node.py`)：仅发布 `/fusionlynx/persistent_map_cloud`、`/fusionlynx/fused_path`、`/fusionlynx/gt_path` 用于 RViz2 观察，不发 TF、不发 `/map`、不计入 SLAM 指标。

### 已知保真度限制

- **瞬时射线采样 (`time = 0.0`)**：Gazebo Classic `libgazebo_ros_ray_sensor.so` 瞬时采样全部 360×36 射线，`unilidar_4d_sim_node.py` 不伪造扫描内时间偏移，因此仿真不检验 FAST-LIO 连续时间运动去畸变。
- **运动学底盘 + 合成滑移**：`libgazebo_ros_planar_move.so` 不建模 ODE 麦克纳姆滚轮接触力学，轮速打滑与噪声由 `wheel_odom_sim_node.py` 下游注入；**禁止**用 `wheel_odom_noise:=false` 的零滑移结果宣称融合增益。
- **Nav2 控制器**：`config/nav2_params.yaml` 使用 `RegulatedPurePursuitController`（差分跟踪模式，`vy = 0`）。

### Blender 场景重生成（可选）

```bash
cd ~/ros2_ws/src/fusionlynx/fusionlynx_gazebo
blender -b -P scripts/build_blender_scenes.py -- --out-dir worlds
```

## 运行与使用

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 1. 纯 Gazebo 仿真
ros2 launch fusionlynx_gazebo sim.launch.py gui:=true use_rviz:=true

# 2. Gazebo + FAST-LIO + state_fusion_backend
ros2 launch fusionlynx_gazebo sim_slam.launch.py gui:=true use_rviz:=true

# 3. 完整全栈：Gazebo (warehouse_lab) + FAST-LIO + 状态融合 + RTAB-Map + Nav2
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py gui:=true use_rviz:=true \
  wheel_odom_noise:=true wheel_odom_seed:=42

# 4. 可选：暗黑赛博朋克风格场景与 RViz2 配色
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py \
  world:=$(ros2 pkg prefix fusionlynx_gazebo)/share/fusionlynx_gazebo/worlds/warehouse_lab_cyberpunk.world \
  rviz_config:=$(ros2 pkg prefix fusionlynx_gazebo)/share/fusionlynx_gazebo/config/sim_slam_nav2_cyberpunk.rviz

# 5. 可选：加载已有持久化 RTAB-Map 数据库
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py \
  mapping_database_path:=/tmp/warehouse_lab.db delete_db_on_start:=false
```

### 闭环导航与定量评测

```bash
# 运行闭环 SLAM + 2D 栅格 + Nav2 自主覆盖评测（默认 21 航点 full_coverage）
ros2 run fusionlynx_gazebo run_slam_nav2_eval.py /tmp/fusionlynx_eval

# 基于已保存 trajectories.npz 确定性离线重算指标与论文图表
ros2 run fusionlynx_gazebo run_slam_nav2_eval.py --recompute /tmp/fusionlynx_eval

# 纯全向 6 段闭环 SLAM 定量评测（配合 sim_slam.launch.py）
ros2 run fusionlynx_gazebo run_slam_eval.py /tmp/fusionlynx_slam_metrics.json
```

## Interface

- `[launch/sim.launch.py:generate_launch_description]`：基础仿真与可选 SLAM/融合/建图入口（参数 `world`、`gui`、`use_rviz`、`rviz_config`、`robot_params_file`、`x`、`y`、`z`、`yaw`、`run_fast_lio`、`run_state_fusion`、`run_mapping`、`fusion_profile`、`mapping_database_path`、`delete_db_on_start`、`wheel_odom_noise`、`wheel_odom_seed`）。
- `[launch/sim_slam.launch.py:generate_launch_description]` & `[launch/sim_slam_nav2.launch.py:generate_launch_description]`：SLAM 与 SLAM+Nav2 全栈组合入口（后者额外声明 `nav2_params_file` 默认 `config/nav2_params.yaml`）。
- `[fusionlynx_gazebo/__init__.py]`：统一重导出 `eval_core` 与 `sim_kernels` 公共接口。
- `[fusionlynx_gazebo/eval_core.py]`：导出 `compute_synced_ate`、`compute_se2_rpe`、`lio_pose_to_base_in_cam`、`occupancy_grid_to_pgm_and_yaml`、`recompute_from_saved_dir`、`render_eval_figure`。
- `[fusionlynx_gazebo/sim_kernels.py]`：导出 `PackedVoxelMap`、`WheelOdomNoiseModel`、`UNILIDAR_OUT_DTYPE`、`build_xyz_input_dtype`、`convert_unilidar_cloud`。
- `[scripts/unilidar_4d_sim_node.py:Unilidar4DSimNode]`、`[scripts/wheel_odom_sim_node.py:WheelOdomSimNode]`、`[scripts/persistent_map_viz_node.py:PersistentMapVizNode]`。
- `[scripts/run_slam_eval.py:SlamEvaluator]`、`[scripts/run_slam_nav2_eval.py:SlamNav2Evaluator, ROUTES]`。

## Invariants

- `[launch/sim.launch.py:_launch_setup]` 在 `run_state_fusion:=true` 时强制 `publish_sim_odom_tf=false` 与 `publish_tf=false`，确保 `odom -> base_link` 唯一归属 `state_fusion_backend`。
- `[launch/sim.launch.py:_launch_setup]` 在 `wheel_odom_noise:=true` 时覆盖 `wheel_*_sigma` / `lio_*_sigma` 物理权重，使 10 Hz FAST-LIO 在滑移场景下主导局部估计。
- `[scripts/persistent_map_viz_node.py:PersistentMapVizNode]` 仅作 RViz2 可视化叠加，严禁发布 TF 或 `/map`，不计入定量指标。
- `[worlds/warehouse_lab_cyberpunk.world]` 与 `[worlds/warehouse_lab.world]` 必须共享完全一致的 `warehouse_lab_collision.stl`，所有霓虹导轨均为纯视觉无碰撞，保证动力学与导航评测等价。
- `[fusionlynx_gazebo/eval_core.py:compute_synced_ate]` 仅在真值时间重叠区间插值对齐，不做时间外推。

## Side Effects

- `sim.launch.py` 启动 `gzserver` / `gzclient`、`rviz2` 及 RTAB-Map SQLite 数据库读写（默认 `/tmp/fusionlynx_sim_*.db`），并设置 `GAZEBO_MODEL_PATH` 与 X11 HiDPI 环境变量。
- `run_slam_nav2_eval.py` 向目标目录写入 `slam_metrics.json`、`trajectories.npz`、`slam_eval_figure.pdf`、`slam_eval_card.png` 以及导出的 `persistent_map/*.{pgm,yaml,png}`。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select fusionlynx_gazebo
colcon test --packages-select fusionlynx_gazebo
colcon test-result --verbose --test-result-base build/fusionlynx_gazebo
source install/setup.bash

# 纯仿真冒烟检查（需先启动 sim.launch.py）
ros2 run fusionlynx_gazebo test_sim_smoke.py /motioncore/wheel_odom

# 融合链冒烟检查（需先启动 sim_slam.launch.py 或 sim_slam_nav2.launch.py）
ros2 run fusionlynx_gazebo test_sim_smoke.py /odom
```
