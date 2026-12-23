cmake_minimum_required(VERSION 3.22)
project(hl_locomotion_skills)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/locomotion_server.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_motion_laws test/test_motion_laws.py)
  ament_add_pytest_test(test_clearance test/test_clearance.py)
  ament_add_pytest_test(test_locomotion_server test/test_locomotion_server.py TIMEOUT 180
    ENV ROS_DOMAIN_ID=75)
endif()

ament_package()
