cmake_minimum_required(VERSION 3.16)
project(amr_fault_injector CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)
find_package(amr_can_io REQUIRED)
find_package(amr_ecu_sim REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} STATIC src/can_timing.cpp src/scenario.cpp src/injector.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_can_protocol::amr_can_protocol yaml-cpp)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(fault_injector src/fault_injector_main.cpp)
target_link_libraries(fault_injector ${PROJECT_NAME} amr_can_io::amr_can_io
  amr_ecu_sim::amr_ecu_sim)
target_compile_options(fault_injector PRIVATE ${AMR_CXX_WARNINGS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS fault_injector DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY scenarios DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(amr_can_hw REQUIRED)
  ament_add_gtest(test_can_timing test/test_can_timing.cpp)
  target_link_libraries(test_can_timing ${PROJECT_NAME})
  ament_add_gtest(test_scenario test/test_scenario.cpp
    ENV AMR_SCENARIO_DIR=${CMAKE_CURRENT_SOURCE_DIR}/scenarios)
  target_link_libraries(test_scenario ${PROJECT_NAME})
  ament_add_gtest(test_injector test/test_injector.cpp)
  target_link_libraries(test_injector ${PROJECT_NAME})
  # Host client + injector + real ECU core on simulated time.
  ament_add_gtest(test_injector_with_ecu test/test_injector_with_ecu.cpp)
  target_link_libraries(test_injector_with_ecu ${PROJECT_NAME} amr_can_hw::amr_drive_client
    amr_ecu_sim::amr_ecu_sim amr_can_io::amr_can_io)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol yaml_cpp_vendor yaml-cpp)
ament_package()
