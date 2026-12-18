cmake_minimum_required(VERSION 3.16)
project(amr_controllers CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)
find_package(controller_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/ecu_status_broadcaster.cpp
  src/loop_probe.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_can_protocol::amr_can_protocol)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  controller_interface diagnostic_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)

pluginlib_export_plugin_description_file(controller_interface amr_controllers_plugins.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ecu_status_broadcaster test/test_ecu_status_broadcaster.cpp)
  target_link_libraries(test_ecu_status_broadcaster ${PROJECT_NAME})
  ament_add_gtest(test_loop_probe test/test_loop_probe.cpp)
  target_link_libraries(test_loop_probe ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol controller_interface diagnostic_msgs
  hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools)
ament_package()
