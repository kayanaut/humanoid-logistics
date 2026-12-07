cmake_minimum_required(VERSION 3.22)
project(hl_gz_plugins)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

# The motor model has no ROS or Gazebo dependency, so it is unit-tested on its own.
add_library(hl_pd_actuator STATIC src/pd_actuator.cpp)
set_target_properties(hl_pd_actuator PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(hl_pd_actuator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(hl_pd_actuator PUBLIC cxx_std_17)

# The gz_ros2_control system plugin. Only gz_ros2_control's headers are used: linking its
# plugin library would load the stock hardware plugins as a side effect.
get_target_property(gz_ros2_control_headers
  gz_ros2_control::gz_ros2_control-system INTERFACE_INCLUDE_DIRECTORIES)
add_library(hl_gz_lowcmd_system SHARED src/lowcmd_system.cpp)
target_include_directories(hl_gz_lowcmd_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_include_directories(hl_gz_lowcmd_system PUBLIC ${gz_ros2_control_headers})
target_link_libraries(hl_gz_lowcmd_system
  hl_pd_actuator
  ${diagnostic_msgs_TARGETS}
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  gz-sim::gz-sim
  gz-transport::core
  gz-msgs::core)

pluginlib_export_plugin_description_file(gz_ros2_control hl_gz_lowcmd_system.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS hl_pd_actuator hl_gz_lowcmd_system
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pd_actuator test/test_pd_actuator.cpp)
  target_link_libraries(test_pd_actuator hl_pd_actuator)

  ament_add_gtest(test_plugin_loading test/test_plugin_loading.cpp)
  target_include_directories(test_plugin_loading PRIVATE ${gz_ros2_control_headers})
  target_link_libraries(test_plugin_loading
    hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp gz-sim::gz-sim)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(gz_ros2_control hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
