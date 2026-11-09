cmake_minimum_required(VERSION 3.16)
project(quat_attitude_controllers CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The controller cores live in the PX4 branch (single source of truth); this
# standalone build only needs the header-only PX4 matrix library.
set(PX4_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../PX4-Autopilot CACHE PATH "PX4-Autopilot checkout")
set(CORE_DIR ${PX4_DIR}/src/lib/quat_attitude_control CACHE PATH "directory with the controller headers")
set(REF_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../reference/reference CACHE PATH "reference CSVs")

include(FetchContent)
FetchContent_Declare(googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  URL_HASH SHA256=1f357c27ca988c3f7c6b4bf68a9395005ac6761f034046e9dde0896e3aba00e4)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

enable_testing()
add_executable(test_law_check test/test_law_check.cpp)
target_include_directories(test_law_check PRIVATE ${CORE_DIR} test/stubs ${PX4_DIR}/src/lib/matrix test)
target_compile_definitions(test_law_check PRIVATE REF_DIR_DEFAULT="${REF_DIR}")
target_compile_options(test_law_check PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_link_libraries(test_law_check PRIVATE gtest gtest_main)
add_test(NAME law_check COMMAND test_law_check)
