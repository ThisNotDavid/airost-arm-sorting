cmake_minimum_required(VERSION 3.10)
project(fabri_arm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
