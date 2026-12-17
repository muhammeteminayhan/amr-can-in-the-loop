cmake_minimum_required(VERSION 3.16)
project(amr_ecu_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow
  -Wdouble-promotion)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)

# Firmware core: no exceptions or RTTI needed, so the same sources build for an MCU.
add_library(${PROJECT_NAME} STATIC src/ecu.cpp src/config.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_can_protocol::amr_can_protocol)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS} -fno-exceptions -fno-rtti)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(amr_can_io REQUIRED)
  foreach(t test_state_machine test_pi test_velocity_estimator test_ecu_io)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} ${PROJECT_NAME} amr_can_io::amr_can_io)
    target_include_directories(${t} PRIVATE test)
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol)
ament_package()
