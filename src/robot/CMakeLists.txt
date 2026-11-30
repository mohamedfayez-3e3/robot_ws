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
    scripts/pick_and_place.py
  DESTINATION
    lib/${PROJECT_NAME}
)
ament_package()
