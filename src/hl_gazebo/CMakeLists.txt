cmake_minimum_required(VERSION 3.22)
project(hl_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/grasp_assist.py scripts/make_markers.py scripts/make_scenario.py
  scripts/scenario_publisher.py scripts/fault_injector.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world test/test_world.py TIMEOUT 180)
  ament_add_pytest_test(test_attachment test/test_attachment.py TIMEOUT 60)
  ament_add_pytest_test(test_scenario test/test_scenario.py TIMEOUT 300)
  ament_add_pytest_test(test_faults test/test_faults.py TIMEOUT 60)
  ament_add_pytest_test(test_warehouse test/test_warehouse.py TIMEOUT 300)
endif()

ament_package()
