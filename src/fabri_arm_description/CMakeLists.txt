cmake_minimum_required(VERSION 3.8)
project(fabri_arm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/sim_check.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_firmware_fk test/test_firmware_fk.py)
endif()

ament_package()
