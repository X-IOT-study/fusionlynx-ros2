# unitree_lidar_ros2

`unitree_lidar_ros2` 是 Unitree 4D UniLidar L2 激光雷达的 ROS 2 Humble 驱动快照包，基于静态库 `unilidar-sdk2` 读取雷达点云与内置 IMU 并发布为 ROS 2 话题，适配 FusionLynx 的单源 TF 架构。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | Unitree UniLidar L2 硬件驱动节点（网口 UDP / 串口双模式） |
| 硬件输入 | UniLidar L2 雷达数据流（默认网口 `192.168.1.62:6101` → 本机 `192.168.1.2:6201`，或串口 `/dev/ttyACM0`） |
| 输出话题 | `/unilidar/cloud` (`sensor_msgs/msg/PointCloud2`)、`/unilidar/imu` (`sensor_msgs/msg/Imu`) |
| 主要入口 | `unitree_lidar_ros2_node`、`launch/launch.py` |

## 架构

```mermaid
flowchart LR
    H[Unitree UniLidar L2 Hardware] -->|UDP / Serial| SDK[libunilidar_sdk2.a]
    SDK --> N[UnitreeLidarSDKNode]
    N --> C[/unilidar/cloud frame=unilidar_lidar]
    N --> I[/unilidar/imu frame=unilidar_imu]
```

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 实机采集端（PC 或树莓派） |
| ROS 2 | Humble | 基于 `ament_cmake` |
| 编译器 | C++17（GCC / Clang） | `CMakeLists.txt` 开启 `-Wall -Wextra -Wpedantic` |
| `unilidar-sdk2` | 静态库 `libunilidar_sdk2.a` | 默认搜索路径 `/usr/local/unilidar-sdk2` |

### 需要拉取的代码与依赖 SDK

1. 驱动源码随主仓库 `src/unitree_lidar_ros2` 提供：
   ```bash
   git clone https://github.com/X-IOT-study/fusionlynx-ros2.git ~/ros2_ws
   ```
2. 提前获取并安装 Unitree 官方 `unilidar_sdk2` 至 `/usr/local/unilidar-sdk2`（或通过 `-DUNILIDAR_SDK_DIR=<path>` 指定），目录中必须包含：
   - `<UNILIDAR_SDK_DIR>/include/unitree_lidar_sdk.h`
   - `<UNILIDAR_SDK_DIR>/include/unitree_lidar_sdk_pcl.h`
   - `<UNILIDAR_SDK_DIR>/lib/libunilidar_sdk2.a`

### ROS 2 与系统依赖

| 包 / 库 | 用途 |
|---|---|
| `rclcpp` / `std_msgs` / `sensor_msgs` / `geometry_msgs` | ROS 2 节点、点云与 IMU 消息 |
| `pcl_conversions` / `PCL` (`libpcl-dev`) | 点云格式与 PCL 转换 |
| `tf2_ros` | 可选独立诊断 TF 广播（集成时关闭） |
| `Boost::system` | 底层 SDK 静态库链接依赖 |
| `ament_lint_auto` / `ament_lint_common` | 测试阶段代码规范 lint 检查 (`test_depend`) |

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake libpcl-dev libboost-system-dev \
  ros-humble-pcl-conversions ros-humble-tf2-ros
```

## 编译与安装

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

# 使用默认 SDK 路径 (/usr/local/unilidar-sdk2)
colcon build --symlink-install --packages-select unitree_lidar_ros2

# 若 SDK 安装在自定义目录：
colcon build --symlink-install --packages-select unitree_lidar_ros2 \
  --cmake-args -DUNILIDAR_SDK_DIR=/path/to/unilidar-sdk2

source install/setup.bash
```

## 运行与使用

### 与 FusionLynx 集成运行（推荐，禁用驱动 TF）

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch unitree_lidar_ros2 launch.py publish_tf:=false
```

### 独立调试可视化（未启动 `fusionlynx_description` 时）

```bash
ros2 launch unitree_lidar_ros2 launch.py publish_tf:=true rviz:=true
```

## Interface

- `[src/unitree_lidar_ros2_node.cpp:main]` & `[include/unitree_lidar_ros2.hpp:UnitreeLidarSDKNode]`：驱动节点入口与定时回调 `timer_callback`。
- `[launch/launch.py:generate_launch_description]`：声明参数 `publish_tf`（默认 `false`）、`rviz`（默认 `false`）；节点内联参数包含 `initialize_type`（`1`=串口，`2`=网口）、`work_mode`（`0`=网口，`8`=串口）、`use_system_timestamp`（`True`）、`lidar_ip`/`lidar_port`、`local_ip`/`local_port`、`serial_port`/`baudrate`、`cloud_topic`（`unilidar/cloud`）、`imu_topic`（`unilidar/imu`）、`cloud_frame`（`unilidar_lidar`）、`imu_frame`（`unilidar_imu`）。
- `[CMakeLists.txt:UNILIDAR_SDK_DIR]`：可配置 CMake 缓存路径变量，默认 `/usr/local/unilidar-sdk2`。

## Invariants

- **TF 发布策略**：在 FusionLynx 集成系统中 `publish_tf` 必须保持 `false`。`fusionlynx_description` 唯一拥有 `base_link -> lidar_link -> unilidar_lidar` 静态链；若同时开启驱动 `publish_tf:=true`，驱动的 `unilidar_imu -> unilidar_lidar` 诊断边会为 `unilidar_lidar` 引入第二个父节点并破坏 TF 树。
- `lidar_link` 与 `unilidar_lidar` 采用同一 UniLidar L2 坐标轴，LiDAR 到 IMU 外参由 FAST-LIO 配置维护，不通过驱动 TF 额外转换。
- 禁止在未同步验证时间域的情况下关闭 `use_system_timestamp`。

## Side Effects

- 绑定本机 UDP 端口（默认 `192.168.1.2:6201`）或打开串口设备（默认 `/dev/ttyACM0`）与激光雷达硬件通信。
- 当 `rviz:=true` 时启动 `rviz2` 并加载 `rviz/view.rviz`。

## Verification

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select unitree_lidar_ros2
source install/setup.bash

# 检查 launch 参数解析
ros2 launch unitree_lidar_ros2 launch.py --show-args

# 连接硬件后检查话题与帧名
ros2 topic hz /unilidar/cloud
ros2 topic hz /unilidar/imu
ros2 topic echo /unilidar/cloud --no-arr --once
```
