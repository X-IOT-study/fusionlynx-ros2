cmake_minimum_required(VERSION 3.8)
project(fusionlynx_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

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
    scripts/wheel_odom_sim_node.py
    test/test_sim_smoke.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_test(
    NAME test_gazebo_eval_and_sim
    COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p "test_gazebo_*.py" -v
  )
  set_tests_properties(
    test_gazebo_eval_and_sim
    PROPERTIES ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$ENV{PYTHONPATH}"
  )
endif()

ament_package()
