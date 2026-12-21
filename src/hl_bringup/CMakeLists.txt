cmake_minimum_required(VERSION 3.22)
project(hl_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # System tests in the running simulation (headless, GPU rendering for the sensor tests).
  # Label 'simulator': excluded from CI (ctest -LE simulator), run with scripts/dev.sh sim-test.
  # Each test has its own ROS domain and Gazebo partition, so it does not see a simulation that
  # a developer is running at the same time.
  find_package(launch_testing_ament_cmake REQUIRED)
  set(_domain 61)
  foreach(_test test_pd_step_response test_controller_ownership_runtime test_mcap_roundtrip
      test_estop_during_pick test_moveit_execution test_planar_base)
    # ENV is passed through to ament_add_test; it must come before LABELS (a list argument).
    add_launch_test(test/${_test}.py
      TARGET ${_test}
      TIMEOUT 1800
      ENV ROS_DOMAIN_ID=${_domain} GZ_PARTITION=hl_${_test}
        HL_EVIDENCE_DIR=${CMAKE_BINARY_DIR}/evidence
      LABELS simulator)
    math(EXPR _domain "${_domain} + 1")
  endforeach()
endif()

ament_package()
