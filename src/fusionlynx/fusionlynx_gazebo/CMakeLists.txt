cmake_minimum_required(VERSION 3.8)
project(fusionlynx_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
    urdf
    worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/persistent_map_viz_node.py
    scripts/run_slam_demo.py
    scripts/run_slam_nav2_demo.py
    scripts/unilidar_4d_sim_node.py
    test/test_sim_smoke.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
