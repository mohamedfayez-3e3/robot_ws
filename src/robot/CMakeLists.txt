cmake_minimum_required(VERSION 3.8)

project(robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
    meshes
    urdf
    worlds
  DESTINATION
    share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/gripper_control.py
    scripts/esp32_bridge.py
  DESTINATION
    lib/${PROJECT_NAME}
)

ament_package()