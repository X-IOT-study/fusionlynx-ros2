#!/usr/bin/env python3
"""Launch FusionLynx Gazebo 3D scene + 4D UniLidar L2 + FAST-LIO + state_fusion_backend + RTAB-Map (2D Grid + 3D Cloud) + Nav2 + RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_share = get_package_share_directory("fusionlynx_gazebo")
    default_world = os.path.join(sim_share, "worlds", "warehouse_lab.world")
    default_rviz = os.path.join(sim_share, "config", "sim_slam_nav2.rviz")
    default_nav2_params = os.path.join(sim_share, "config", "nav2_params.yaml")
    nav2_params = LaunchConfiguration("nav2_params_file")

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    nav2_nodes = [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[nav2_params, {"use_sim_time": True}],
            remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel")],
        ),
    ]

    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"autostart": True},
            {"bond_timeout": 15.0},
            {"node_names": lifecycle_nodes},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Gazebo world (warehouse_lab.world, corridor_atrium.world, or fusionlynx_arena.world).",
            ),
            DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI."),
            DeclareLaunchArgument("use_rviz", default_value="true", description="Launch RViz2."),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=default_rviz,
                description="RViz2 configuration file.",
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=default_nav2_params,
                description="Nav2 parameters YAML tuned for FusionLynx.",
            ),
            DeclareLaunchArgument(
                "mapping_database_path",
                default_value="",
                description="Optional persistent RTAB-Map database path.",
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("fusionlynx_gazebo"), "launch", "sim.launch.py"]
                    )
                ),
                launch_arguments={
                    "world": LaunchConfiguration("world"),
                    "gui": LaunchConfiguration("gui"),
                    "use_rviz": LaunchConfiguration("use_rviz"),
                    "rviz_config": LaunchConfiguration("rviz_config"),
                    "run_fast_lio": "true",
                    "run_state_fusion": "true",
                    "run_mapping": "true",
                    "mapping_database_path": LaunchConfiguration("mapping_database_path"),
                    "delete_db_on_start": LaunchConfiguration("delete_db_on_start"),
                    "wheel_odom_noise": LaunchConfiguration("wheel_odom_noise"),
                    "wheel_odom_seed": LaunchConfiguration("wheel_odom_seed"),
                }.items(),
            ),
            TimerAction(period=9.0, actions=nav2_nodes),
            TimerAction(period=12.0, actions=[lifecycle_manager_node]),
        ]
    )
