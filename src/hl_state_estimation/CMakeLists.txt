cmake_minimum_required(VERSION 3.22)
project(hl_state_estimation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/planar_odometry.py scripts/p3_ground_truth.py
  scripts/p3_leg_odometry.py scripts/p3_pelvis_tf.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_planar test/test_planar.py)
  ament_add_pytest_test(test_leg_kinematics test/test_leg_kinematics.py)
endif()

ament_package()
