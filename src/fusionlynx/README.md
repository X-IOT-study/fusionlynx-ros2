# src/fusionlynx

`src/fusionlynx/` 是 FusionLynx ROS 2 自有核心包族目录，聚合机器人物理描述、FAST-LIO 顶层编排、GTSAM 固定滞后状态融合后端、RTAB-Map 建图定位集成、PC 侧一键 bringup 以及 Gazebo Classic 11 仿真与定量评测包。

## Overview

```mermaid
flowchart LR
    DESC[fusionlynx_description] --> BRING[fusionlynx_bringup]
    DESC --> GAZ[fusionlynx_gazebo]
    SFB[state_fusion_backend] --> SLAM[fusionlynx_slam]
    SFB --> GAZ
    MAP[fusionlynx_mapping] --> SLAM
    SLAM --> BRING
```

本目录包级开发约束见 [AGENTS.md](./AGENTS.md)。

## Subdirectories & Boundaries

| 子包 | 契约文档 | 核心职责与边界 |
|---|---|---|
| `fusionlynx_description` | [fusionlynx_description/README.md](./fusionlynx_description/README.md) | 机器人 URDF/Xacro、STL 网格、传感器物理外参唯一真源与静态 TF (`base_link -> sensors`) |
| `state_fusion_backend` | [state_fusion_backend/README.md](./state_fusion_backend/README.md) | GTSAM 4.2 固定滞后因子图融合，唯一拥有权威 `/odom` 与动态 TF `odom -> base_link` |
| `fusionlynx_mapping` | [fusionlynx_mapping/README.md](./fusionlynx_mapping/README.md) | RTAB-Map 集成封装，唯一拥有动态 TF `map -> odom`、ICP 回环与 SQLite 地图定位数据库 |
| `fusionlynx_slam` | [fusionlynx_slam/README.md](./fusionlynx_slam/README.md) | 顶层 SLAM 编排（FAST-LIO + `state_fusion_backend` + `fusionlynx_mapping`）与隔离桥接验证 |
| `fusionlynx_bringup` | [fusionlynx_bringup/README.md](./fusionlynx_bringup/README.md) | 实机 PC 侧一键启动入口 (`pc.launch.py`)，按序拉起描述与 SLAM 链路，不重复启动硬件驱动 |
| `fusionlynx_gazebo` | [fusionlynx_gazebo/README.md](./fusionlynx_gazebo/README.md) | 独立 Gazebo Classic 11 仿真、4D UniLidar 适配、麦克纳姆滑移仿真、Nav2 导航与定量评测 |
| `fusionlynx_loop_closure` | 预留目录（仅含空 `config/`、`launch/`，非独立 ROS 包） | 预留扩展占位，当前生产回环由 `fusionlynx_mapping` 内 RTAB-Map ICP 负责 |

## 统一编译与测试

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

# 一次性编译全部 FusionLynx 自有包及其上游工作区依赖
colcon build --symlink-install --packages-up-to fusionlynx_bringup fusionlynx_gazebo
source install/setup.bash

# 运行全部自有包单元测试
colcon test --packages-select state_fusion_backend fusionlynx_gazebo
colcon test-result --verbose --test-result-base build/state_fusion_backend
colcon test-result --verbose --test-result-base build/fusionlynx_gazebo
```
