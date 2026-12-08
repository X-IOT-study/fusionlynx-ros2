# FusionLynx ROS 2

FusionLynx ROS 2 是 MotionCore 麦克纳姆机器人研究项目的总集成仓库，负责机器人描述、
FAST-LIO、GTSAM 状态融合、RTAB-Map 建图、Gazebo 4D 激光雷达仿真与 Nav2 自主导航、
系统 bringup、实验分析脚本及研究文档。

## 仓库结构

```text
fusionlynx-ros2
├── src/fusionlynx/              项目自有 ROS 2 包
│   ├── fusionlynx_description/  URDF/Xacro、传感器外参与 RViz 配置
│   ├── fusionlynx_slam/         FAST-LIO 系统级集成配置
│   ├── state_fusion_backend/    轮式里程计 + LIO 固定滞后因子图融合（/odom）
│   ├── fusionlynx_mapping/      RTAB-Map 建图与回环配置
│   ├── fusionlynx_loop_closure/ 回环与定位辅助组件
│   ├── fusionlynx_bringup/      实机 PC 侧系统组合启动
│   └── fusionlynx_gazebo/       Gazebo Classic 11 仿真（4D L2 雷达 + 2D 栅格 + Nav2）
├── src/motioncore/              motioncore-ros2 一方子模块
├── src/FAST_LIO/                FAST-LIO 固定版本子模块
├── src/livox_ros_driver2/       固定版本子模块
├── src/orbslam3_ros/            固定版本子模块（仅对比用）
├── src/ros2_astra_camera/       固定版本子模块
├── docs/                        架构契约、开发规范与历史归档
└── scripts/                     实验采集、轨迹评测与离线分析脚本
```

MotionCore 固件和主机端 SDK 使用独立仓库维护：

```text
motioncore-firmware
motioncore-client
```

## 获取源码

```bash
git clone https://github.com/X-IOT-study/fusionlynx-ros2.git
cd fusionlynx-ros2
git submodule update --init --recursive
```

## 构建与运行

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to state_fusion_backend fusionlynx_gazebo
source install/setup.bash
```

Gazebo 4D 激光雷达融合 SLAM + 2D 栅格地图 + Nav2 自主导航仿真：

```bash
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py gui:=true use_rviz:=true
ros2 run fusionlynx_gazebo run_slam_nav2_demo.py
```

完整架构与接口契约见 `docs/architecture.md`，Git 管理规则见
`docs/development/git_workflow.md`。原始 rosbag、点云、数据库和构建输出不进入 Git，
实验记录维护在 Research Vault。
