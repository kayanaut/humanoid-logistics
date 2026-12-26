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
find_package(onnxruntime_vendor REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

generate_parameter_library(freeze_controller_parameters src/freeze_controller_parameters.yaml)
generate_parameter_library(planar_base_controller_parameters
  src/planar_base_controller_parameters.yaml)

# Controller plugins, loaded by controller_manager through pluginlib.
add_library(hl_control SHARED
  src/freeze_controller.cpp
  src/policy_controller.cpp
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
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  PRIVATE
  freeze_controller_parameters
  planar_base_controller_parameters
  onnxruntime::onnxruntime
  pluginlib::pluginlib
  yaml-cpp)

# CPU-only deterministic replay of NVIDIA's saved debug-observation/debug-action traces.
add_executable(p3_policy_replay src/policy_replay.cpp)
target_compile_features(p3_policy_replay PRIVATE cxx_std_17)
target_link_libraries(p3_policy_replay PRIVATE onnxruntime::onnxruntime yaml-cpp)

# Keep policy files out of source control, but fetch one known bundle into the build and install
# trees. The YAML is pinned to Isaac ROS 5.0 and declares the expected model checksum.
set(_p3_policy_dir "${CMAKE_CURRENT_BINARY_DIR}/Velocity-G1-History-v0")
set(_p3_policy_yaml "${_p3_policy_dir}/agile_velocity.yaml")
set(_p3_policy_model "${_p3_policy_dir}/agile_velocity.onnx")
set(_p3_yaml_url
  "https://raw.githubusercontent.com/NVIDIA-ISAAC-ROS/isaac_ros_learned_policies/564e93b21d41b1d8048a224288969fed09727660/isaac_ros_agile_unitree_g1/data/agile_velocity.yaml")
set(_p3_model_url
  "https://github.com/nvidia-isaac/WBC-AGILE/raw/ad4ff6ee6b38da207592b3e71dcee4c118049f6d/agile/data/policy/velocity_g1/unitree_g1_velocity_e2e.onnx")
set(_p3_model_sha256 "8995f2462ba2d0d83afe08905148f6373990d50018610663a539225d268ef33b")
set(_p3_yaml_sha256 "b2648754c57863704225f47035b6628d6e1a68829673b759bff2e40cced0c0c2")
file(MAKE_DIRECTORY "${_p3_policy_dir}")
if(NOT EXISTS "${_p3_policy_yaml}")
  file(DOWNLOAD "${_p3_yaml_url}" "${_p3_policy_yaml}"
    EXPECTED_HASH "SHA256=${_p3_yaml_sha256}" STATUS _p3_yaml_status)
  list(GET _p3_yaml_status 0 _p3_yaml_code)
  if(NOT _p3_yaml_code EQUAL 0)
    list(GET _p3_yaml_status 1 _p3_yaml_error)
    message(FATAL_ERROR "Could not fetch the pinned AGILE policy YAML: ${_p3_yaml_error}")
  endif()
endif()
file(SHA256 "${_p3_policy_yaml}" _p3_actual_yaml_sha256)
if(NOT _p3_actual_yaml_sha256 STREQUAL _p3_yaml_sha256)
  message(FATAL_ERROR "AGILE YAML checksum mismatch: ${_p3_actual_yaml_sha256}")
endif()
if(NOT EXISTS "${_p3_policy_model}")
  file(DOWNLOAD "${_p3_model_url}" "${_p3_policy_model}"
    EXPECTED_HASH "SHA256=${_p3_model_sha256}" STATUS _p3_model_status)
  list(GET _p3_model_status 0 _p3_model_code)
  if(NOT _p3_model_code EQUAL 0)
    list(GET _p3_model_status 1 _p3_model_error)
    message(FATAL_ERROR "Could not fetch the pinned AGILE ONNX model: ${_p3_model_error}")
  endif()
endif()
file(SHA256 "${_p3_policy_model}" _p3_actual_model_sha256)
if(NOT _p3_actual_model_sha256 STREQUAL _p3_model_sha256)
  message(FATAL_ERROR "AGILE ONNX checksum mismatch: ${_p3_actual_model_sha256}")
endif()
file(READ "${_p3_policy_yaml}" _p3_yaml_contents)
if(NOT _p3_yaml_contents MATCHES "Velocity-G1-History-v0" OR
    NOT _p3_yaml_contents MATCHES "${_p3_model_sha256}" OR
    NOT _p3_yaml_contents MATCHES "agile_velocity.onnx")
  message(FATAL_ERROR "Fetched YAML does not match the pinned History model contract")
endif()
install(DIRECTORY "${_p3_policy_dir}/"
  DESTINATION share/${PROJECT_NAME}/policies/Velocity-G1-History-v0)

pluginlib_export_plugin_description_file(controller_interface hl_control_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS hl_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS p3_policy_replay RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_freeze_controller test/test_freeze_controller.cpp)
  target_link_libraries(test_freeze_controller hl_control)

  ament_add_gtest(test_planar_base test/test_planar_base.cpp)
  target_link_libraries(test_planar_base hl_control)

  ament_add_gtest(test_policy_controller test/test_policy_controller.cpp)
  target_link_libraries(test_policy_controller hl_control)
  target_compile_definitions(test_policy_controller PRIVATE
    HL_POLICY_YAML="${_p3_policy_yaml}")

  ament_add_gtest(test_load_controllers test/test_load_controllers.cpp)
  target_link_libraries(test_load_controllers
    controller_interface::controller_interface pluginlib::pluginlib rclcpp::rclcpp)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_joint_ownership test/test_joint_ownership.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
