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

add_library(${PROJECT_NAME} STATIC src/motor_model.cpp src/config_yaml.cpp src/linux_hal.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_ecu_core::amr_ecu_core yaml-cpp)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(ecu_sim src/ecu_sim_main.cpp)
target_link_libraries(ecu_sim ${PROJECT_NAME} amr_can_io::amr_can_io)
target_compile_options(ecu_sim PRIVATE ${AMR_CXX_WARNINGS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS ecu_sim DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_model test/test_motor_model.cpp)
  target_link_libraries(test_motor_model ${PROJECT_NAME})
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
