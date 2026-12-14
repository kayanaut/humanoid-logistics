cmake_minimum_required(VERSION 3.22)
project(hl_moveit_config)

find_package(ament_cmake REQUIRED)

add_library(hl_move_group_keep_plugins_loaded SHARED src/keep_plugins_loaded.cpp)
install(TARGETS hl_move_group_keep_plugins_loaded LIBRARY DESTINATION lib)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_srdf test/test_srdf.py TIMEOUT 300)
endif()

ament_package()
