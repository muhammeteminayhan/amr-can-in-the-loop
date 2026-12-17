cmake_minimum_required(VERSION 3.16)
project(amr_can_io CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(AMR_CXX_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow)

find_package(ament_cmake REQUIRED)
find_package(amr_can_protocol REQUIRED)

add_library(${PROJECT_NAME} STATIC src/memory_bus.cpp src/socketcan_bus.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC amr_can_protocol::amr_can_protocol)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_memory_bus test/test_memory_bus.cpp)
  target_link_libraries(test_memory_bus ${PROJECT_NAME})
  ament_add_gtest(test_socketcan test/test_socketcan.cpp)
  target_link_libraries(test_socketcan ${PROJECT_NAME})
  set_tests_properties(test_socketcan PROPERTIES LABELS "vcan")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(amr_can_protocol)
ament_package()
