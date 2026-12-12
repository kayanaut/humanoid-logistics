cmake_minimum_required(VERSION 3.22)
project(hl_monitoring)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch layouts DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_foxglove_bridge.py scripts/record_trial.py scripts/kpi_logger.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_monitoring test/test_monitoring.py TIMEOUT 120)
endif()

ament_package()
