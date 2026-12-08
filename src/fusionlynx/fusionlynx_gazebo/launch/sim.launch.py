#!/usr/bin/env python3
"""Launch the FusionLynx robot in Gazebo Classic 11 with optional SLAM/fusion stack."""

import os
import subprocess
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _as_xyz(value):
    return " ".join(str(item) for item in value)


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes")


def _load_robot_config(params_file):
    with open(params_file, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    sim_share = get_package_share_directory("fusionlynx_gazebo")
    desc_share = get_package_share_directory("fusionlynx_description")
    fusion_share = get_package_share_directory("state_fusion_backend")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    world_file = LaunchConfiguration("world").perform(context)
    gui = _as_bool(LaunchConfiguration("gui").perform(context))
    use_rviz = _as_bool(LaunchConfiguration("use_rviz").perform(context))
    run_fast_lio = _as_bool(LaunchConfiguration("run_fast_lio").perform(context))
    run_state_fusion = _as_bool(LaunchConfiguration("run_state_fusion").perform(context))
    run_mapping = _as_bool(LaunchConfiguration("run_mapping").perform(context))
    spawn_x = LaunchConfiguration("x").perform(context)
    spawn_y = LaunchConfiguration("y").perform(context)
    spawn_z = LaunchConfiguration("z").perform(context)
    spawn_yaw = LaunchConfiguration("yaw").perform(context)
    params_file = LaunchConfiguration("robot_params_file").perform(context)
    fusion_profile = LaunchConfiguration("fusion_profile").perform(context)
    default_db = datetime.now().strftime("/tmp/fusionlynx_sim_%Y%m%d_%H%M%S.db")
    mapping_db = LaunchConfiguration("mapping_database_path").perform(context).strip() or default_db
    delete_db_on_start = _as_bool(LaunchConfiguration("delete_db_on_start").perform(context))
    wheel_odom_noise = _as_bool(LaunchConfiguration("wheel_odom_noise").perform(context))
    wheel_odom_seed = int(LaunchConfiguration("wheel_odom_seed").perform(context))

    cfg = _load_robot_config(params_file)
    xacro_file = os.path.join(sim_share, "urdf", "fusionlynx_gazebo.urdf.xacro")
    rviz_config = LaunchConfiguration("rviz_config").perform(context) or os.path.join(
        desc_share, "config", "display.rviz"
    )

    # Preserve single dynamic TF authority:
    # - When state_fusion_backend is enabled, it owns odom -> base_link.
    # - When state_fusion_backend is disabled (pure sim mode), planar_move can publish odom -> base_link.
    publish_sim_odom_tf = "false" if run_state_fusion else "true"
    wheel_odom_frame = "odom_wheel" if run_state_fusion else "odom"

    xacro_cmd = [
        "xacro",
        xacro_file,
        f"robot_name:={cfg.get('robot_name', 'fusionlynx')}",
        f"base_link:={cfg.get('base_link', 'base_link')}",
        f"imu_link:={cfg.get('imu_link', 'imu_link')}",
        f"mag_link:={cfg.get('mag_link', 'mag_link')}",
        f"body_link:={cfg.get('body_link', 'body')}",
        f"lidar_link:={cfg.get('lidar_link', 'lidar_link')}",
        f"camera_link:={cfg.get('camera_link', 'camera_link')}",
        f"base_length:={cfg.get('base_length', 0.280382)}",
        f"base_width:={cfg.get('base_width', 0.192242)}",
        f"base_height:={cfg.get('base_height', 0.151138)}",
        f"wheel_radius:={cfg.get('wheel_radius', 0.04)}",
        f"wheel_width:={cfg.get('wheel_width', 0.0352)}",
        f"wheel_base:={cfg.get('wheel_base', 0.2141)}",
        f"track_width:={cfg.get('track_width', 0.2141)}",
        f"wheel_fl_xyz:={_as_xyz(cfg.get('wheel_fl_xyz', [0.11, 0.1035, -0.043073]))}",
        f"wheel_fr_xyz:={_as_xyz(cfg.get('wheel_fr_xyz', [0.11, -0.1035, -0.043073]))}",
        f"wheel_rl_xyz:={_as_xyz(cfg.get('wheel_rl_xyz', [-0.11, 0.1035, -0.039499]))}",
        f"wheel_rr_xyz:={_as_xyz(cfg.get('wheel_rr_xyz', [-0.11, -0.1035, -0.039499]))}",
        f"imu_xyz:={_as_xyz(cfg.get('imu_xyz', [0.006176, 0.0125, 0.023]))}",
        f"imu_rpy:={_as_xyz(cfg.get('imu_rpy', [0, 0, -1.5707963]))}",
        f"mag_xyz:={_as_xyz(cfg.get('mag_xyz', [0.006176, 0.0125, 0.023]))}",
        f"mag_rpy:={_as_xyz(cfg.get('mag_rpy', [-3.1415926, 0, -1.5707963]))}",
        f"body_xyz:={_as_xyz(cfg.get('fast_lio_body_xyz', [0.018482107, -0.012812206, 0.12667]))}",
        f"body_rpy:={_as_xyz(cfg.get('fast_lio_body_rpy', [0, 0, 1.16937]))}",
        f"lidar_xyz:={_as_xyz(cfg.get('lidar_xyz', [0.008, 0.0, 0.12]))}",
        f"lidar_rpy:={_as_xyz(cfg.get('lidar_rpy', [0.0, 0.0, 1.1693706]))}",
        f"camera_xyz:={_as_xyz(cfg.get('camera_xyz', [0.145, 0.0, 0.06]))}",
        f"camera_rpy:={_as_xyz(cfg.get('camera_rpy', [0.0, 0.0, 0.0]))}",
        f"publish_sim_odom_tf:={publish_sim_odom_tf}",
        f"wheel_odom_frame:={wheel_odom_frame}",
    ]
    robot_description = subprocess.check_output(xacro_cmd, text=True)

    # Ensure Gazebo Classic resolves package://fusionlynx_description/meshes/...
    # and model://fusionlynx_gazebo/worlds/meshes/... in both isolated and merged installs.
    model_roots = [os.path.dirname(desc_share), os.path.dirname(sim_share)]
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    if existing_model_path:
        model_roots.append(existing_model_path)
    gazebo_model_path = ":".join(dict.fromkeys(model_roots))

    actions = [
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        # Prevent Qt5 HiDPI fractional-scaling mismatch with OGRE GLX viewports
        # (fixes clipped/partial viewport & black-frame flickering in gzclient and rviz2 on HiDPI X11)
        SetEnvironmentVariable("QT_AUTO_SCREEN_SCALE_FACTOR", "0"),
        SetEnvironmentVariable("QT_ENABLE_HIGHDPI_SCALING", "0"),
        SetEnvironmentVariable("QT_SCALE_FACTOR", "1"),
        SetEnvironmentVariable("QT_SCREEN_SCALE_FACTORS", "1"),
        SetEnvironmentVariable("QT_FONT_DPI", "96"),
        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb"),
        SetEnvironmentVariable("OGRE_RTT_MODE", "Copy"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, "launch", "gzserver.launch.py")
            ),
            launch_arguments={
                "world": world_file,
                "verbose": "false",
            }.items(),
        ),
    ]

    if gui:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_share, "launch", "gzclient.launch.py")
                ),
            )
        )

    actions.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {"robot_description": robot_description},
                {"use_sim_time": True},
            ],
        )
    )

    actions.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_link_to_unilidar_lidar_tf",
            output="screen",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                "--frame-id", "lidar_link",
                "--child-frame-id", "unilidar_lidar",
            ],
            parameters=[{"use_sim_time": True}],
        )
    )

    actions.append(
        Node(
            package="fusionlynx_gazebo",
            executable="wheel_odom_sim_node.py",
            name="wheel_odom_sim_node",
            output="screen",
            parameters=[
                {"use_sim_time": True},
                {"input_topic": "/sim/planar_odom_raw"},
                {"output_topic": "/motioncore/wheel_odom"},
                {"enable_noise": wheel_odom_noise},
                {"seed": wheel_odom_seed},
            ],
        )
    )

    actions.append(
        Node(
            package="fusionlynx_gazebo",
            executable="unilidar_4d_sim_node.py",
            name="unilidar_4d_sim_node",
            output="screen",
            parameters=[
                {"use_sim_time": True},
                {"input_topic": "/unilidar/cloud_raw"},
                {"output_topic": "/unilidar/cloud"},
                {"num_rings": 36},
                {"min_elev_deg": -6.0},
                {"max_elev_deg": 90.0},
            ],
        )
    )

    actions.append(
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package="gazebo_ros",
                    executable="spawn_entity.py",
                    name="spawn_fusionlynx",
                    output="screen",
                    arguments=[
                        "-topic", "robot_description",
                        "-entity", cfg.get("robot_name", "fusionlynx"),
                        "-x", spawn_x,
                        "-y", spawn_y,
                        "-z", spawn_z,
                        "-Y", spawn_yaw,
                    ],
                )
            ],
        )
    )

    if run_fast_lio:
        actions.append(
            TimerAction(
                period=4.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution(
                                [FindPackageShare("fast_lio"), "launch", "mapping.launch.py"]
                            )
                        ),
                        launch_arguments={
                            "use_sim_time": "true",
                            "config_path": os.path.join(sim_share, "config"),
                            "config_file": "unilidar_L2_sim.yaml",
                            "rviz": "false",
                            "publish_tf": "false",
                        }.items(),
                    )
                ],
            )
        )

    if run_state_fusion:
        fusion_overrides = {"use_sim_time": True}
        if fusion_profile:
            fusion_overrides["fusion_profile"] = fusion_profile
        if wheel_odom_noise:
            # Physically calibrated weights when mecanum wheel slip is enabled:
            # 10 Hz FAST-LIO dominates local odometry while 50 Hz wheel odom provides smooth propagation.
            fusion_overrides.update(
                {
                    "wheel_x_sigma": 0.12,
                    "wheel_y_sigma": 0.15,
                    "wheel_yaw_sigma": 0.15,
                    "lio_position_sigma": 0.02,
                    "lio_rotation_sigma": 0.015,
                }
            )
        actions.append(
            TimerAction(
                period=4.5,
                actions=[
                    Node(
                        package="state_fusion_backend",
                        executable="state_fusion_backend_node",
                        name="state_fusion_backend_node",
                        output="screen",
                        parameters=[
                            os.path.join(fusion_share, "config", "state_fusion_backend.yaml"),
                            fusion_overrides,
                        ],
                    )
                ],
            )
        )

    if run_mapping:
        rtabmap_delete_flag = "--delete_db_on_start " if delete_db_on_start else ""
        actions.append(
            TimerAction(
                period=6.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution(
                                [
                                    FindPackageShare("rtabmap_launch"),
                                    "launch",
                                    "rtabmap.launch.py",
                                ]
                            )
                        ),
                        launch_arguments={
                            "use_sim_time": "true",
                            "frame_id": "base_link",
                            "map_frame_id": "map",
                            "odom_topic": "/odom",
                            "publish_tf_odom": "false",
                            "publish_tf_map": "true",
                            "subscribe_scan_cloud": "true",
                            "scan_cloud_topic": "/fast_lio/cloud_registered_body",
                            "scan_normal_k": "0",
                            "qos": "2",
                            "depth": "false",
                            "visual_odometry": "false",
                            "icp_odometry": "false",
                            "subscribe_rgb": "false",
                            "subscribe_rgbd": "false",
                            "approx_sync": "true",
                            "approx_sync_max_interval": "0.10",
                            "topic_queue_size": "30",
                            "sync_queue_size": "30",
                            "rviz": "false",
                            "rtabmap_viz": "false",
                            "database_path": mapping_db,
                            "rtabmap_args": (
                                f"{rtabmap_delete_flag}"
                                "--Reg/Strategy 1 "
                                "--Reg/Force3DoF true "
                                "--Rtabmap/DetectionRate 2.0 "
                                "--RGBD/LinearUpdate 0.08 "
                                "--RGBD/AngularUpdate 0.08 "
                                "--RGBD/ProximityBySpace true "
                                "--RGBD/ProximityByTime false "
                                "--RGBD/NeighborLinkRefining true "
                                "--RGBD/ProximityPathMaxNeighbors 1 "
                                "--RGBD/ProximityGlobalScanMap true "
                                "--Icp/CorrespondenceRatio 0.1 "
                                "--Grid/Sensor 0 "
                                "--Grid/3D false "
                                "--Grid/NormalsSegmentation false "
                                "--Grid/RayTracing true "
                                "--Grid/CellSize 0.05 "
                                "--Grid/VoxelSize 0.05 "
                                "--Grid/RangeMin 0.35 "
                                "--Grid/RangeMax 16.0 "
                                "--Grid/MaxObstacleHeight 2.0 "
                                "--Grid/MinGroundHeight -0.15 "
                                "--Grid/MaxGroundHeight 0.15 "
                                "--GridGlobal/MinSize 24.0"
                            ),
                        }.items(),
                    ),
                    Node(
                        package="fusionlynx_gazebo",
                        executable="persistent_map_viz_node.py",
                        name="persistent_map_viz_node",
                        output="screen",
                        parameters=[
                            {"use_sim_time": True},
                            {"scan_topic": "/fast_lio/cloud_registered_body"},
                            {"map_frame": "map"},
                            {"voxel_size": 0.04},
                        ],
                    ),
                ],
            )
        )

    if use_rviz:
        rviz_args = ["-d", rviz_config]
        qss_path = os.path.join(sim_share, "config", "rviz_dark_cyberpunk.qss")
        if "cyberpunk" in os.path.basename(rviz_config).lower() and os.path.isfile(qss_path):
            rviz_args.extend(["-stylesheet", qss_path])
        actions.append(
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        name="rviz2",
                        output="screen",
                        arguments=rviz_args,
                        parameters=[{"use_sim_time": True}],
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    sim_share = get_package_share_directory("fusionlynx_gazebo")
    desc_share = get_package_share_directory("fusionlynx_description")
    default_world = os.path.join(sim_share, "worlds", "fusionlynx_arena.world")
    default_params = os.path.join(desc_share, "config", "robot_params.yaml")
    default_db = datetime.now().strftime("/tmp/fusionlynx_sim_%Y%m%d_%H%M%S.db")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Path to Gazebo Classic world file.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start gzclient GUI alongside gzserver.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Start RViz2 with fusionlynx_description display config.",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value="",
                description="Optional RViz2 config path override.",
            ),
            DeclareLaunchArgument(
                "robot_params_file",
                default_value=default_params,
                description="Authoritative FusionLynx geometry and extrinsics YAML.",
            ),
            DeclareLaunchArgument("x", default_value="0.0", description="Spawn X (m)."),
            DeclareLaunchArgument("y", default_value="0.0", description="Spawn Y (m)."),
            DeclareLaunchArgument("z", default_value="0.10", description="Spawn Z (m)."),
            DeclareLaunchArgument("yaw", default_value="0.0", description="Spawn yaw (rad)."),
            DeclareLaunchArgument(
                "run_fast_lio",
                default_value="false",
                description="Launch FAST-LIO frontend with simulated UniLidar L2 config.",
            ),
            DeclareLaunchArgument(
                "run_state_fusion",
                default_value="false",
                description="Launch state_fusion_backend (owns odom -> base_link when true).",
            ),
            DeclareLaunchArgument(
                "run_mapping",
                default_value="false",
                description="Launch RTAB-Map mapping backend.",
            ),
            DeclareLaunchArgument(
                "fusion_profile",
                default_value="",
                description="Optional A-G Vault fusion profile override.",
            ),
            DeclareLaunchArgument(
                "mapping_database_path",
                default_value=default_db,
                description="RTAB-Map database path when run_mapping:=true.",
            ),
            DeclareLaunchArgument(
                "delete_db_on_start",
                default_value="true",
                description="Delete RTAB-Map database on start (set false to reload an existing persistent map).",
            ),
            DeclareLaunchArgument(
                "wheel_odom_noise",
                default_value="true",
                description="Enable simulated mecanum slip and Gaussian noise on /motioncore/wheel_odom.",
            ),
            DeclareLaunchArgument(
                "wheel_odom_seed",
                default_value="42",
                description="RNG seed for wheel_odom_sim_node.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
