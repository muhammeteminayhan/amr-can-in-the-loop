cmake_minimum_required(VERSION 3.16)
project(amr_navigation NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_speed_mask.py DESTINATION lib/${PROJECT_NAME})

ament_package()
