#!/usr/bin/env python3
"""Launch FusionLynx Gazebo simulation together with FAST-LIO and state_fusion_backend."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("fusionlynx_gazebo"), "launch", "sim.launch.py"]
                    )
                ),
                launch_arguments={
                    "gui": LaunchConfiguration("gui"),
                    "use_rviz": LaunchConfiguration("use_rviz"),
                    "run_fast_lio": "true",
                    "run_state_fusion": "true",
                    "run_mapping": LaunchConfiguration("run_mapping"),
                    "fusion_profile": LaunchConfiguration("fusion_profile"),
                }.items(),
            ),
        ]
    )
