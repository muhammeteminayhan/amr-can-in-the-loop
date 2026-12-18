cmake_minimum_required(VERSION 3.16)
project(amr_ecu_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)
find_package(amr_can_io REQUIRED)
find_package(amr_ecu_core REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME} STATIC
  src/motor_model.cpp src/config_yaml.cpp src/linux_hal.cpp src/ecu_loop.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_ecu_core::amr_ecu_core yaml-cpp)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(ecu_sim src/ecu_sim_main.cpp)
target_link_libraries(ecu_sim ${PROJECT_NAME} amr_can_io::amr_can_io)
target_compile_options(ecu_sim PRIVATE ${AMR_CXX_WARNINGS})

# Gazebo as the plant (M6 can mode): a ROS thread relays through ros_gz_bridge.
# rclcpp headers do not build under -Wconversion; the ROS-free parts above do.
add_executable(ecu_sim_gz src/ecu_sim_gz_main.cpp)
target_link_libraries(ecu_sim_gz ${PROJECT_NAME} amr_can_io::amr_can_io)
ament_target_dependencies(ecu_sim_gz rclcpp rosgraph_msgs sensor_msgs std_msgs)
target_compile_options(ecu_sim_gz PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS ecu_sim ecu_sim_gz DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_model test/test_motor_model.cpp)
  target_link_libraries(test_motor_model ${PROJECT_NAME})
  ament_add_gtest(test_gz_plant test/test_gz_plant.cpp)
  target_link_libraries(test_gz_plant ${PROJECT_NAME} amr_can_io::amr_can_io)
  ament_add_gtest(test_config_yaml test/test_config_yaml.cpp
    ENV AMR_ECU_SIM_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/ecu_sim.yaml)
  target_link_libraries(test_config_yaml ${PROJECT_NAME})
  ament_add_gtest(test_ecu_with_motor_model test/test_ecu_with_motor_model.cpp
    ENV AMR_ECU_SIM_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/ecu_sim.yaml)
  target_link_libraries(test_ecu_with_motor_model ${PROJECT_NAME} amr_can_io::amr_can_io)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_ecu_core amr_can_io yaml_cpp_vendor yaml-cpp)
ament_package()
