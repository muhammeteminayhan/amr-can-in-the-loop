cmake_minimum_required(VERSION 3.16)
project(amr_bringup C CXX)  # launch_testing needs a compiler-enabled project to find PythonLibs

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/drive_enable.py DESTINATION lib/${PROJECT_NAME} RENAME drive_enable)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_drive_enable test/test_drive_enable.py TIMEOUT 60)
  add_launch_test(test/test_mock_control.py TIMEOUT 120)
  # Needs vcan0; skips itself without it (fails when AMR_REQUIRE_VCAN=1).
  add_launch_test(test/test_can_control.py TIMEOUT 180)
endif()

ament_package()
