cmake_minimum_required(VERSION 3.16)
project(amr_fmea_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(amr_can_hw REQUIRED)
  find_package(amr_can_io REQUIRED)
  find_package(amr_ecu_sim REQUIRED)
  find_package(amr_fault_injector REQUIRED)
  find_package(amr_safety REQUIRED)
  set(FMEA_LIBS amr_can_hw::amr_drive_client amr_fault_injector::amr_fault_injector
    amr_safety::amr_safety amr_ecu_sim::amr_ecu_sim amr_can_io::amr_can_io)
  foreach(t test_faults test_estop)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} ${FMEA_LIBS})
    target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -Werror -Wshadow)
  endforeach()
endif()

ament_package()
