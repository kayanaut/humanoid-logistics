cmake_minimum_required(VERSION 3.22)
project(hl_experiments)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/arm_demo.py scripts/perf_baseline.py scripts/squeeze_spike.py
  scripts/run_p1_campaign.py scripts/replay_p1_case.py scripts/audit_p1.py scripts/reconcile_p1.py
  scripts/parking_sweep.py scripts/navigation_report.py scripts/run_p3_pilot.py
  scripts/p3_command_sequence.py scripts/p3_monitor.py scripts/p3_replay_trace.py
  scripts/p3_course.py scripts/p3_tracking.py scripts/p3_profiles.py scripts/run_p3_sweep.py scripts/p3_navigation_trial.py
  scripts/run_p3_navigation.py scripts/run_p3_payload_sweep.py scripts/summarize_p3_g3.py scripts/p3_mujoco_reference.py
  scripts/p4_approach_trials.py scripts/p4_delivery_trial.py
  scripts/p4_stop_trials.py scripts/run_p4_delivery.py scripts/summarize_p4_g4.py
  scripts/p5_network_study.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(FILES scripts/p1_report.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_p1_report test/test_p1_report.py TIMEOUT 60)
  ament_add_pytest_test(test_navigation_report test/test_navigation_report.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_course test/test_p3_course.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_tracking test/test_p3_tracking.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_profiles test/test_p3_profiles.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_campaign test/test_p3_campaign.py TIMEOUT 60)
  ament_add_pytest_test(test_p4_campaign test/test_p4_campaign.py TIMEOUT 60)
  ament_add_pytest_test(test_p4_g4 test/test_p4_g4.py TIMEOUT 60)
  ament_add_pytest_test(test_p5_network test/test_p5_network.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_g3 test/test_p3_g3.py TIMEOUT 60)
  ament_add_pytest_test(test_p3_batch_estimate test/test_p3_batch_estimate.py TIMEOUT 60)
  ament_add_pytest_test(test_arm_demo test/test_arm_demo.py TIMEOUT 600)
endif()

ament_package()
