cmake_minimum_required(VERSION 3.22)
project(hl_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# hl_description.urdf_model: the kinematics/inertia helpers used by the generator and the tests.
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch rviz urdf DESTINATION share/${PROJECT_NAME})
# Vendored upstream description (unmodified; provenance in third_party/unitree_g1/SOURCE.md).
install(DIRECTORY third_party DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/build_body_xacro.py scripts/fetch_g1_assets.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The vendored files are upstream's, not ours: no copyright/style checks on them.
  set(AMENT_LINT_AUTO_FILE_EXCLUDE third_party/*)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300)
endif()

ament_package()
