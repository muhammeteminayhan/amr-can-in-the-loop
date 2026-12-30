cmake_minimum_required(VERSION 3.16)
project(amr_safety C CXX)  # C: launch_testing needs PythonLibs

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)
find_package(amr_can_io REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# ROS-free cores (tested here and in amr_fmea_tests against the ECU core).
add_library(${PROJECT_NAME} STATIC src/estop_sender.cpp src/command_gate.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_can_protocol::amr_can_protocol)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(estop_node src/estop_node.cpp)
target_link_libraries(estop_node ${PROJECT_NAME} amr_can_io::amr_can_io)
ament_target_dependencies(estop_node rclcpp std_msgs std_srvs)
target_compile_options(estop_node PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)

add_executable(safety_supervisor src/safety_supervisor.cpp)
target_link_libraries(safety_supervisor ${PROJECT_NAME})
ament_target_dependencies(safety_supervisor geometry_msgs rclcpp std_msgs)
target_compile_options(safety_supervisor PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS estop_node safety_supervisor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_gate test/test_command_gate.cpp)
  target_link_libraries(test_command_gate ${PROJECT_NAME})
  ament_add_gtest(test_estop_sender test/test_estop_sender.cpp)
  target_link_libraries(test_estop_sender ${PROJECT_NAME} amr_can_io::amr_can_io)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_supervisor_node.py TIMEOUT 60)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol)
ament_package()
