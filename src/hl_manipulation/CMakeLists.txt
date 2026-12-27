cmake_minimum_required(VERSION 3.22)
project(hl_manipulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/manipulation_server.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_kinematics test/test_kinematics.py TIMEOUT 300)
  ament_add_pytest_test(test_geometry test/test_geometry.py TIMEOUT 60)
  ament_add_pytest_test(test_ik_planner test/test_ik_planner.py TIMEOUT 60)
  ament_add_pytest_test(test_deadline test/test_deadline.py TIMEOUT 60)
  ament_add_pytest_test(test_moveit_executor test/test_moveit_executor.py TIMEOUT 60)
  ament_add_pytest_test(test_cell_clearance test/test_cell_clearance.py TIMEOUT 600)
  ament_add_pytest_test(test_contact_parameters test/test_contact_parameters.py TIMEOUT 300)
  ament_add_pytest_test(test_grip_monitor test/test_grip_monitor.py TIMEOUT 60)
  # move_group on the saved robot model, without Gazebo: runs in CI.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_pilz_squeeze.py
    TARGET test_pilz_squeeze
    TIMEOUT 300
    ENV ROS_DOMAIN_ID=72 HL_EVIDENCE_DIR=${CMAKE_BINARY_DIR}/evidence)
endif()

ament_package()
