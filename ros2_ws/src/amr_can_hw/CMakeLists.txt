cmake_minimum_required(VERSION 3.16)
project(amr_can_hw CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)
find_package(amr_can_io REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# ROS-free protocol client (unit-tested on its own).
add_library(amr_drive_client STATIC src/drive_client.cpp)
target_include_directories(amr_drive_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(amr_drive_client PUBLIC amr_can_protocol::amr_can_protocol)
target_compile_options(amr_drive_client PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(amr_drive_client PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(${PROJECT_NAME} SHARED src/can_system.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_drive_client amr_can_io::amr_can_io)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface pluginlib rclcpp rclcpp_lifecycle)
# Warnings as errors on our code; ROS headers are included as system headers.
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)

pluginlib_export_plugin_description_file(hardware_interface amr_can_hw_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS amr_drive_client ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(amr_ecu_core REQUIRED)
  find_package(amr_ecu_sim REQUIRED)
  ament_add_gtest(test_drive_client test/test_drive_client.cpp)
  target_link_libraries(test_drive_client amr_drive_client amr_ecu_sim::amr_ecu_sim
    amr_can_io::amr_can_io)
  ament_add_gtest(test_can_system test/test_can_system.cpp)
  target_link_libraries(test_can_system ${PROJECT_NAME} amr_ecu_sim::amr_ecu_sim)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol amr_can_io hardware_interface pluginlib rclcpp
  rclcpp_lifecycle)
ament_package()
