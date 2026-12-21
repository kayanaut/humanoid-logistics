cmake_minimum_required(VERSION 3.22)
project(hl_experiments)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/arm_demo.py scripts/perf_baseline.py scripts/squeeze_spike.py
  scripts/run_p1_campaign.py scripts/replay_p1_case.py scripts/audit_p1.py scripts/reconcile_p1.py
  scripts/parking_sweep.py scripts/navigation_report.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES scripts/p1_report.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_p1_report test/test_p1_report.py TIMEOUT 60)
  ament_add_pytest_test(test_navigation_report test/test_navigation_report.py TIMEOUT 60)
  ament_add_pytest_test(test_arm_demo test/test_arm_demo.py TIMEOUT 600)
endif()

ament_package()
