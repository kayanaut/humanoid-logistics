cmake_minimum_required(VERSION 3.22)
project(hl_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world test/test_world.py TIMEOUT 180)
endif()

ament_package()
