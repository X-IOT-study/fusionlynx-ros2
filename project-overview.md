# Project Overview

FusionLynx is a thesis-oriented ROS 2 Humble workspace for a MotionCore mecanum
robot. It integrates MotionCore hardware, wheel odometry, Unitree 4D UniLidar L2
+ FAST-LIO, GTSAM wheel/LIO fixed-lag fusion, RTAB-Map 2D/3D mapping, Gazebo
Classic 11 simulation with Nav2 autonomous navigation (`fusionlynx_gazebo`),
evaluation scripts, and thesis artifacts.

Start with:

1. `AGENTS.md` for stable workspace rules.
2. `docs/architecture.md` for system ownership and interfaces.
3. `docs/tf.md` for transforms and sensor extrinsics.
4. `docs/fusion.md` for state estimation.
5. `docs/slam.md` for FAST-LIO and RTAB-Map.
6. `docs/deployment.md` for build and runtime operations.
7. `docs/development.md` and `docs/development/git_workflow.md` for workflow.
8. `src/fusionlynx/AGENTS.md` for package-local rules.
9. `src/fusionlynx/fusionlynx_gazebo/README.md` for Gazebo 4D-LiDAR SLAM & Nav2 simulation.
10. `docs/AGENTS.full.md` and `docs/archive/` for historical rule/planning archives.

The Research Vault at `/home/dream/Documents/work_xxxx/SLAM_Thesis_Vault` is
part of the project, not optional documentation. Keep experiments traceable
from configuration to result and interpretation.
