cmake_minimum_required(VERSION 3.16)
project(amr_bringup C CXX)  # launch_testing needs a compiler-enabled project to find PythonLibs

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_mock_control.py TIMEOUT 120)
endif()

ament_package()
