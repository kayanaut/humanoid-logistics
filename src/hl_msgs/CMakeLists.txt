cmake_minimum_required(VERSION 3.22)
project(hl_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ApproachObject.action"
  "action/ExecuteMission.action"
  "action/Pick.action"
  "action/Place.action"
  "action/Retreat.action"
  "action/SetPosture.action"
  "msg/MissionEvent.msg"
  "msg/MissionStatus.msg"
  "srv/CheckObject.srv"
  "srv/SetEStop.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
