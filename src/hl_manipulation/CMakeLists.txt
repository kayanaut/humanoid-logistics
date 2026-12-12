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
  ament_add_pytest_test(test_cell_clearance test/test_cell_clearance.py TIMEOUT 600)
endif()

ament_package()
