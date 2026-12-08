# fusionlynx_gazebo

Standalone Gazebo Classic 11 simulation package for the FusionLynx mecanum robot,
4D UniLidar L2 sensor stack, FAST-LIO + GTSAM state fusion, RTAB-Map 2D/3D mapping,
and Nav2 autonomous navigation.

## Design

- **Single source of truth for robot geometry & extrinsics**: `urdf/fusionlynx_gazebo.urdf.xacro`
  reuses `materials.xacro`, `base.xacro`, `lidar.xacro`, `camera.xacro`, STL meshes, and
  `robot_params.yaml` directly from `fusionlynx_description`.
- **Single dynamic TF authority**:
  - `state_fusion_backend` owns `odom -> base_link` when `run_state_fusion:=true`
    (`fusionlynx_planar_move` sets `publish_odom_tf:=false`).
  - RTAB-Map owns `map -> odom` when `run_mapping:=true`.
- **4D UniLidar L2 & simulated sensor contracts**:
  - `/cmd_vel` (`geometry_msgs/msg/Twist`) -> holonomic mecanum drive (`libgazebo_ros_planar_move.so`)
  - `/motioncore/wheel_odom` (`nav_msgs/msg/Odometry`) @ 50 Hz
  - `/joint_states` (`sensor_msgs/msg/JointState`) @ 30 Hz
  - `/unilidar/cloud_raw` -> `unilidar_4d_sim_node.py` -> `/unilidar/cloud`
    (true 4D `unilidar_ros::Point`: `x, y, z, intensity, ring[0..17], time[sec]`,
    360° × 96° hemispherical FOV, consumed by FAST-LIO `lidar_type: 5`) @ 10 Hz
  - `/unilidar/imu` (`sensor_msgs/msg/Imu`, frame `body`) @ 200 Hz
  - `/motioncore/imu/data` (`sensor_msgs/msg/Imu`, frame `imu_link`) @ 100 Hz
  - `/camera/image_raw` & `/camera/camera_info` (640×480) @ 15 Hz
  - `/sim/ground_truth/odom` (`nav_msgs/msg/Odometry`, frame `world`) @ 50 Hz
  - `/rtabmap/map` (2D occupancy grid, 0.05 m resolution) & `/rtabmap/cloud_map` (3D map)
- **Blender-exported 3D worlds**:
  - `worlds/fusionlynx_arena.world`: 16 m × 12 m indoor SLAM test arena
  - `worlds/warehouse_lab.world`: 20 m × 16 m industrial robotics warehouse bay
  - `worlds/corridor_atrium.world`: 22 m × 14 m multi-room corridor & atrium
  - Regenerate Blender worlds via `blender -b -P scripts/build_blender_scenes.py -- --out-dir worlds`

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fusionlynx_gazebo
source install/setup.bash
```

## Launch

Pure Gazebo simulation:

```bash
ros2 launch fusionlynx_gazebo sim.launch.py gui:=true use_rviz:=true
```

Gazebo + 4D FAST-LIO + `state_fusion_backend`:

```bash
ros2 launch fusionlynx_gazebo sim_slam.launch.py gui:=true use_rviz:=true
```

Full stack: Gazebo (`warehouse_lab`) + 4D FAST-LIO + `state_fusion_backend` + RTAB-Map (2D Grid + 3D Cloud) + Nav2:

```bash
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py gui:=true use_rviz:=true
```

## Verification & Evaluation

```bash
# Automated smoke test
ros2 run fusionlynx_gazebo test_sim_smoke.py /odom

# Closed-loop 4D SLAM + 2D GridMap + Nav2 autonomous navigation evaluation
ros2 run fusionlynx_gazebo run_slam_nav2_demo.py /tmp/fusionlynx_eval
```
