cmake_minimum_required(VERSION 3.22)
project(hl_navigation)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(composition_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

add_library(velocity_gate STATIC src/velocity_gate.cpp src/stop_brake.cpp)
target_compile_features(velocity_gate PUBLIC cxx_std_17)
target_include_directories(velocity_gate PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(cmd_vel_gate src/cmd_vel_gate.cpp)
target_link_libraries(cmd_vel_gate velocity_gate rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS} ${nav_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(nav2_servers src/nav2_servers.cpp)
target_compile_features(nav2_servers PUBLIC cxx_std_17)
target_link_libraries(nav2_servers rclcpp::rclcpp rclcpp_components::component_manager
  ${composition_interfaces_TARGETS})

ament_python_install_package(${PROJECT_NAME})
install(TARGETS cmd_vel_gate nav2_servers DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/lidar_filter.py scripts/cmd_vel_shaper.py scripts/station_fit.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_gate test/test_velocity_gate.cpp)
  target_link_libraries(test_velocity_gate velocity_gate)
  ament_add_gtest(test_stop_brake test/test_stop_brake.cpp)
  target_link_libraries(test_stop_brake velocity_gate)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cmd_vel_shaper test/test_cmd_vel_shaper.py)
  ament_add_pytest_test(test_navigation test/test_navigation.py)
  ament_add_pytest_test(test_outline_fit test/test_outline_fit.py)
  ament_add_pytest_test(test_localization test/test_localization.py)
endif()

ament_package()
