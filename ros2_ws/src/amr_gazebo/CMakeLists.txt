cmake_minimum_required(VERSION 3.16)
project(amr_gazebo C CXX)  # C/CXX: launch_testing needs PythonLibs

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Starts Gazebo headless; needs a working EGL (GPU or Mesa) for the LiDAR.
  add_launch_test(test/test_sim_gz.py TIMEOUT 240)
endif()

ament_package()
