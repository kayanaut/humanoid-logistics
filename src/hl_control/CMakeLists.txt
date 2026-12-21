cmake_minimum_required(VERSION 3.22)
project(hl_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

generate_parameter_library(freeze_controller_parameters src/freeze_controller_parameters.yaml)
generate_parameter_library(planar_base_controller_parameters
  src/planar_base_controller_parameters.yaml)

# Controller plugins, loaded by controller_manager through pluginlib.
add_library(hl_control SHARED
  src/freeze_controller.cpp
  src/planar_base_controller.cpp
  src/planar_base_motion.cpp)
target_compile_features(hl_control PUBLIC cxx_std_17)
target_include_directories(hl_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(hl_control
  PUBLIC
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  PRIVATE
  freeze_controller_parameters
  planar_base_controller_parameters
  pluginlib::pluginlib)

pluginlib_export_plugin_description_file(controller_interface hl_control_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS hl_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_freeze_controller test/test_freeze_controller.cpp)
  target_link_libraries(test_freeze_controller hl_control)

  ament_add_gtest(test_planar_base test/test_planar_base.cpp)
  target_link_libraries(test_planar_base hl_control)

  ament_add_gtest(test_load_controllers test/test_load_controllers.cpp)
  target_link_libraries(test_load_controllers
    controller_interface::controller_interface pluginlib::pluginlib rclcpp::rclcpp)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_joint_ownership test/test_joint_ownership.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
