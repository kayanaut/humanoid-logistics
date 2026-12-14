cmake_minimum_required(VERSION 3.22)
project(hl_orchestration)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hl_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

add_executable(mission_manager src/mission_manager.cpp)
target_compile_features(mission_manager PUBLIC cxx_std_17)
ament_target_dependencies(mission_manager ament_index_cpp behaviortree_cpp geometry_msgs hl_msgs rclcpp
  rclcpp_action std_msgs vision_msgs yaml_cpp_vendor)
target_link_libraries(mission_manager yaml-cpp)
install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # The real mission_manager against scripted mocks; no Gazebo, so it runs in CI.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_mission_manager.py
    TARGET test_mission_manager
    TIMEOUT 600
    ENV ROS_DOMAIN_ID=71)
endif()

ament_package()
