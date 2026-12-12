cmake_minimum_required(VERSION 3.22)
project(hl_perception)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/object_pose_source.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
