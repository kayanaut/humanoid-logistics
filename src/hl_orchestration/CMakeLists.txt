cmake_minimum_required(VERSION 3.22)
project(hl_orchestration)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hl_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

add_executable(mission_manager src/mission_manager.cpp)
target_compile_features(mission_manager PUBLIC cxx_std_17)
ament_target_dependencies(mission_manager ament_index_cpp behaviortree_cpp geometry_msgs hl_msgs
  nav2_msgs rclcpp rclcpp_action std_msgs std_srvs vision_msgs yaml_cpp_vendor)
target_link_libraries(mission_manager yaml-cpp)
install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_recover test/test_recover.cpp)
  target_include_directories(test_recover PRIVATE src)
  target_compile_features(test_recover PUBLIC cxx_std_17)
  ament_target_dependencies(test_recover behaviortree_cpp rclcpp vision_msgs)
  ament_add_gtest(test_locate_slot test/test_locate_slot.cpp)
  target_include_directories(test_locate_slot PRIVATE src)
  target_compile_features(test_locate_slot PUBLIC cxx_std_17)
  ament_target_dependencies(test_locate_slot behaviortree_cpp geometry_msgs hl_msgs nav2_msgs
    rclcpp rclcpp_action vision_msgs)

  # The real mission_manager against scripted mocks; no Gazebo, so it runs in CI.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_mission_manager.py
    TARGET test_mission_manager
    TIMEOUT 600
    ENV ROS_DOMAIN_ID=71)
  add_launch_test(test/test_deliver_box.py
    TARGET test_deliver_box
    TIMEOUT 600
    ENV ROS_DOMAIN_ID=74)
endif()

ament_package()
