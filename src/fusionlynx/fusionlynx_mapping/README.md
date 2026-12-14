# fusionlynx_mapping

`fusionlynx_mapping` 是 FusionLynx 的 RTAB-Map 建图与定位集成包。它不包含手写点云累积器或 ikd-Tree 建图实现，由 RTAB-Map 统一负责 3D 建图、基于 ICP 的 LiDAR 临近回环检测、基于已保存数据库的定位以及全局动态 TF `map -> odom`。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | RTAB-Map ROS 2 集成封装，唯一拥有动态 TF `map -> odom` 与权威地图数据库 |
| 输入话题与 TF | `/odom`、`/fast_lio/cloud_registered_body`、`odom -> base_link -> body` |
| 输出内容 | `/rtabmap/cloud_map`、`/rtabmap/map`、动态 TF `map -> odom`、SQLite 图数据库 (`.db`) |
| 主要入口 | `launch/mapping.launch.py` |

## 架构

```mermaid
flowchart LR
    O[/odom] --> R[rtabmap_launch / rtabmap]
    C[/fast_lio/cloud_registered_body] --> R
    T[TF: odom->base_link->body] --> R
    R --> M[/rtabmap/map & /rtabmap/cloud_map]
    R --> TF[TF: map -> odom]
    R <--> DB[(SQLite .db: Node.pose + Data.scan)]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库验证环境 |
| ROS 2 | Humble | 基于 `ament_cmake` 与 `rtabmap_launch` |
| `ros-humble-rtabmap-ros` | 0.23.x（实测 0.23.13） | 提供 `rtabmap_launch/launch/rtabmap.launch.py` |

### 需要拉取的代码与依赖仓库

本包为纯 launch 资源包，位于主仓库 `src/fusionlynx/fusionlynx_mapping`：

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
cd ~/ros2_ws
```

### ROS 2 依赖

| 包 | 用途 |
|---|---|
| `ament_cmake` | 安装 `launch/` 目录与 `README.md` |
| `launch` / `launch_ros` | 启动参数声明与子 launch 编排 |
| `rtabmap_launch` | 底层 RTAB-Map 节点与建图/定位参数入口 |

### 系统依赖安装

```bash
sudo apt update
sudo apt install -y ros-humble-rtabmap-ros
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select fusionlynx_mapping
source install/setup.bash
```

## 运行与使用

### 在线建图

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch fusionlynx_mapping mapping.launch.py
```

默认参数配置：

```text
approx_sync: true
approx_sync_max_interval: 0.10
topic_queue_size: 30
sync_queue_size: 30
publish_tf_map: true
publish_tf_odom: false
rtabmap_viz: false
localization: false
initial_pose: ""
```

默认 `rtabmap_args` 启用纯 LiDAR ICP 临近回环（无视觉图像时不支持视觉词袋回环）：

```text
--Reg/Strategy 1
--RGBD/ProximityBySpace true
--RGBD/ProximityByTime false
--RGBD/NeighborLinkRefining true
--RGBD/ProximityPathMaxNeighbors 1
--RGBD/ProximityGlobalScanMap true
--Icp/CorrespondenceRatio 0.1
```

### 加载已有地图进行定位

`database_path` 仅选择 SQLite 文件，不会自动切换到定位模式；加载既有地图定位必须显式传入 `localization:=true`：

```bash
ros2 launch fusionlynx_mapping mapping.launch.py \
  database_path:=/absolute/path/fusionlynx_lidar_map.db \
  localization:=true \
  initial_pose:="3.2 -1.4 0.0 0.0 0.0 1.57"
```

若起始位姿未知，可通过 `rtabmap_args` 强化全局扫描匹配：

```bash
ros2 launch fusionlynx_mapping mapping.launch.py \
  database_path:=/absolute/path/fusionlynx_lidar_map.db \
  localization:=true \
  rtabmap_args:="--Reg/Strategy 1 --RGBD/ProximityGlobalScanMap true --Icp/CorrespondenceRatio 0.1"
```

定位模式下 RTAB-Map 内部设置 `Mem/IncrementalMemory=false`、`Mem/InitWMWithAllNodes=true`，读取已有图结构而不追加新节点。

## Interface

- `[launch/mapping.launch.py:generate_launch_description]`：声明参数 `database_path`（默认 `~/.ros/fusionlynx_rtabmap.db`）、`localization`、`initial_pose`、`rtabmap_args`、`approx_sync`、`approx_sync_max_interval`、`topic_queue_size`、`sync_queue_size`、`frame_id`（`base_link`）、`map_frame_id`（`map`）、`odom_topic`（`/odom`）、`scan_cloud_topic`（`/fast_lio/cloud_registered_body`）、`publish_tf_map`、`rtabmap_viz`。

## Invariants

- `[launch/mapping.launch.py]` 固定传入 `publish_tf_odom: "false"` 且刻意不设置 `odom_frame_id`：在 Humble `rtabmap_launch` 中，设置 `odom_frame_id` 会改走 TF 树而放弃订阅 `/odom` 话题；FusionLynx 强制要求消费融合后端的 `/odom`。
- 必须消费机体系去畸变点云 `/fast_lio/cloud_registered_body`，严禁替换为已全局配准的 `/fast_lio/cloud_registered` 或 `/fast_lio/local_map`（避免被 `/odom` 二次变换）。
- 必须保持 `approx_sync:=true`，因 `/odom` 与 `/fast_lio/cloud_registered_body` 来自独立节点，Header 时间戳通常不完全相等。
- 定位用 `.db` 必须由同一 LiDAR 契约生成，包含 `Node.pose`、图连接与序列化 `Data.scan`；仅含 RGB-D 记录的旧库或导出的 `.pcd`/TUM 文件不能用于纯 LiDAR 定位。
- RTAB-Map 绝不发布 `/odom`；若 `/odom` 缺失，须排查 `state_fusion_backend` 与 `/fast_lio/odom`。

## Side Effects

- 在 `database_path` 对应路径创建或读写 SQLite 地图数据库（默认 `~/.ros/fusionlynx_rtabmap.db`）。
- 向 ROS 2 图广播 `map -> odom` 动态 TF，并发布 `/rtabmap/map`、`/rtabmap/cloud_map` 等建图话题。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select fusionlynx_mapping
source install/setup.bash

# 验证 launch 参数与依赖解析
ros2 launch fusionlynx_mapping mapping.launch.py --show-args
```
