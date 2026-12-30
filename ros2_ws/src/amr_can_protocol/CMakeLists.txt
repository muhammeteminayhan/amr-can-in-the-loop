cmake_minimum_required(VERSION 3.16)
project(amr_can_protocol C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

set(AMR_WARNINGS -Wall -Wextra -Wpedantic -Werror)
set(AMR_CXX_WARNINGS ${AMR_WARNINGS} -Wconversion -Wsign-conversion -Wshadow)

# cantools output is compiled as-is; only our own code gets -Wconversion.
add_library(amr_can_generated OBJECT generated/amr.c)
target_compile_options(amr_can_generated PRIVATE ${AMR_WARNINGS})
set_target_properties(amr_can_generated PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(${PROJECT_NAME} STATIC
  src/e2e.cpp
  src/messages.cpp
  $<TARGET_OBJECTS:amr_can_generated>)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/generated)
target_compile_options(${PROJECT_NAME} PRIVATE ${AMR_CXX_WARNINGS})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Prints one frame of every message in candump -L format (used by the Python
# cross-check against the DBC).
add_executable(dump_frames tools/dump_frames.cpp)
target_link_libraries(dump_frames ${PROJECT_NAME})
target_compile_options(dump_frames PRIVATE ${AMR_CXX_WARNINGS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS dump_frames DESTINATION lib/${PROJECT_NAME})
install(FILES dbc/amr.dbc DESTINATION share/${PROJECT_NAME}/dbc)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_e2e test/test_e2e.cpp)
  target_link_libraries(test_e2e ${PROJECT_NAME})
  ament_add_gtest(test_messages test/test_messages.cpp)
  target_link_libraries(test_messages ${PROJECT_NAME})
  ament_add_gtest(test_tx_schedule test/test_tx_schedule.cpp)
  target_link_libraries(test_tx_schedule ${PROJECT_NAME})
  ament_add_pytest_test(test_dbc test/test_dbc.py
    ENV
      AMR_DBC=${CMAKE_CURRENT_SOURCE_DIR}/dbc/amr.dbc
      AMR_DUMP_FRAMES=$<TARGET_FILE:dump_frames>
      AMR_FIXTURES=${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
