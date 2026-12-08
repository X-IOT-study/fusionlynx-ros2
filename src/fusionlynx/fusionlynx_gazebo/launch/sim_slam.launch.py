#!/usr/bin/env python3
"""Launch FusionLynx Gazebo simulation together with FAST-LIO and state_fusion_backend."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_share = get_package_share_directory("fusionlynx_gazebo")
    default_world = os.path.join(sim_share, "worlds", "fusionlynx_arena.world")

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=default_world, description="Gazebo world file."),
            DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI."),
            DeclareLaunchArgument("use_rviz", default_value="true", description="Launch RViz2."),
            DeclareLaunchArgument(
                "run_mapping",
                default_value="false",
                description="Also launch RTAB-Map mapping backend.",
            ),
            DeclareLaunchArgument(
                "fusion_profile",
                default_value="",
                description="Optional A-G Vault fusion profile override.",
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
                    "run_fast_lio": "true",
                    "run_state_fusion": "true",
                    "run_mapping": LaunchConfiguration("run_mapping"),
                    "fusion_profile": LaunchConfiguration("fusion_profile"),
                    "wheel_odom_noise": LaunchConfiguration("wheel_odom_noise"),
                    "wheel_odom_seed": LaunchConfiguration("wheel_odom_seed"),
                }.items(),
            ),
        ]
    )
