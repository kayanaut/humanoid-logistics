cmake_minimum_required(VERSION 3.22)
project(hl_safety)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/safety_supervisor.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_watchdog test/test_watchdog.py)
  ament_add_pytest_test(test_supervisor_reset test/test_supervisor_reset.py TIMEOUT 60
    ENV ROS_DOMAIN_ID=73)
endif()

ament_package()
