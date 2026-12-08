# fusionlynx_gazebo

Standalone Gazebo Classic 11 simulation package for the FusionLynx mecanum robot,
UniLidar L2 sensor stack, FAST-LIO + GTSAM state fusion, RTAB-Map 2D/3D mapping,
and Nav2 autonomous navigation.

## Design

- **Single source of truth for robot geometry & extrinsics**: `urdf/fusionlynx_gazebo.urdf.xacro`
  reuses `materials.xacro`, `base.xacro`, `lidar.xacro`, `camera.xacro`, STL meshes, and
  `robot_params.yaml` directly from `fusionlynx_description`. `state_fusion_backend` loads
  its authoritative `state_fusion_backend/config/state_fusion_backend.yaml` with `use_sim_time:=true`.
- **Single dynamic TF authority**:
  - `state_fusion_backend` owns `odom -> base_link` when `run_state_fusion:=true`
    (`fusionlynx_planar_move` sets `publish_odom_tf:=false`).
  - RTAB-Map owns `map -> odom` when `run_mapping:=true`.
- **Simulated sensor contracts**:
  - `/cmd_vel` (`geometry_msgs/msg/Twist`) -> holonomic drive (`libgazebo_ros_planar_move.so`)
  - `/sim/planar_odom_raw` -> `wheel_odom_sim_node.py` -> `/motioncore/wheel_odom`
    (`nav_msgs/msg/Odometry`) @ 50 Hz (injects configurable seeded mecanum slip and
    motion-scaled Gaussian noise; set `wheel_odom_noise:=false` for ideal zero-slip pass-through)
  - `/joint_states` (`sensor_msgs/msg/JointState`) @ 30 Hz
  - `/unilidar/cloud_raw` -> `unilidar_4d_sim_node.py` -> `/unilidar/cloud`
    (`unilidar_ros::Point` binary layout: `x, y, z, intensity, ring[0..35], time=0.0`,
    360° × 96° hemispherical FOV, 36 simulated vertical rings, consumed by FAST-LIO
    `lidar_type: 5`) @ 10 Hz
  - `/unilidar/imu` (`sensor_msgs/msg/Imu`, frame `body`) @ 200 Hz
  - `/motioncore/imu/data` (`sensor_msgs/msg/Imu`, frame `imu_link`) @ 100 Hz
  - `/camera/image_raw` & `/camera/camera_info` (640×480) @ 15 Hz
  - `/sim/ground_truth/odom` (`nav_msgs/msg/Odometry`, frame `world`) @ 50 Hz
  - `/rtabmap/map` (2D occupancy grid, 0.05 m resolution) & `/rtabmap/cloud_map` (authoritative 3D map)
  - **RViz2 visualization-only overlay** (`persistent_map_viz_node.py`): publishes
    `/fusionlynx/persistent_map_cloud`, `/fusionlynx/fused_path`, and `/fusionlynx/gt_path`
    for RViz2 inspection only (publishes no TF and no `/map`, excluded from SLAM evaluation metrics).
- **Blender-exported 3D worlds**:
  - `worlds/fusionlynx_arena.world`: 16 m × 12 m indoor SLAM test arena
  - `worlds/warehouse_lab.world`: 20 m × 16 m industrial robotics warehouse bay
  - `worlds/corridor_atrium.world`: 22 m × 14 m multi-room corridor & atrium
  - Regenerate Blender worlds from the package root via:
    `blender -b -P scripts/build_blender_scenes.py -- --out-dir worlds`

## Simulation Fidelity & Known Limits

- **Instantaneous LiDAR raycasting (`time = 0.0`)**: Gazebo Classic's `libgazebo_ros_ray_sensor.so`
  samples all 360 × 36 rays simultaneously at `msg.header.stamp`. `unilidar_4d_sim_node.py`
  sets per-point `time = 0.0` to match the `unilidar_ros::Point` schema without fabricating
  intra-scan skew; continuous-time FAST-LIO motion deskewing is therefore not exercised in Gazebo.
- **Kinematic base + synthetic wheel slip**: `libgazebo_ros_planar_move.so` actuates the chassis
  without ODE roller contact dynamics; wheel slip and odometry noise are injected downstream in
  `wheel_odom_sim_node.py` (`wheel_odom_noise:=true`, `wheel_odom_seed:=42`). Disable with
  `wheel_odom_noise:=false` only for ideal-kinematics smoke checks—never claim fusion improvement
  from a zero-slip run.
- **Nav2 controller**: `config/nav2_params.yaml` uses `RegulatedPurePursuitController`
  (differential-drive tracking mode, `vy = 0`).

## Build & Test

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fusionlynx_gazebo
colcon test --packages-select fusionlynx_gazebo
colcon test-result --verbose --test-result-base build/fusionlynx_gazebo
source install/setup.bash
```

## Launch

Pure Gazebo simulation:

```bash
ros2 launch fusionlynx_gazebo sim.launch.py gui:=true use_rviz:=true
```

Gazebo + FAST-LIO + `state_fusion_backend`:

```bash
ros2 launch fusionlynx_gazebo sim_slam.launch.py gui:=true use_rviz:=true
```

Full stack: Gazebo (`warehouse_lab`) + FAST-LIO + `state_fusion_backend` + RTAB-Map (2D Grid + 3D Cloud) + Nav2:

```bash
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py gui:=true use_rviz:=true \
  wheel_odom_noise:=true wheel_odom_seed:=42
```

Optional persistent RTAB-Map database reload:

```bash
ros2 launch fusionlynx_gazebo sim_slam_nav2.launch.py \
  mapping_database_path:=/tmp/warehouse_lab.db delete_db_on_start:=false
```

## Verification & Evaluation

```bash
# Smoke test against pure sim.launch.py (/motioncore/wheel_odom)
ros2 run fusionlynx_gazebo test_sim_smoke.py /motioncore/wheel_odom

# Smoke test against sim_slam.launch.py or sim_slam_nav2.launch.py (fused /odom)
ros2 run fusionlynx_gazebo test_sim_smoke.py /odom

# Closed-loop SLAM + 2D GridMap + Nav2 autonomous navigation evaluation
ros2 run fusionlynx_gazebo run_slam_nav2_demo.py /tmp/fusionlynx_eval

# Offline deterministic recomputation of metrics, NPZ error arrays, and figures
ros2 run fusionlynx_gazebo run_slam_nav2_demo.py --recompute /tmp/fusionlynx_eval
```
