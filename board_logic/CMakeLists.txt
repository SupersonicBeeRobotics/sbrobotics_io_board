# Board logic without hardware code. Used by the Blue Pill firmware and by the
# simulated IO board.
cmake_minimum_required(VERSION 3.16)
project(io_board CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(io_board STATIC
  src/board.cpp
  src/motor.cpp
  src/pulse_meter.cpp
  src/speed_controller.cpp
)
target_include_directories(io_board PUBLIC include)
# The Blue Pill has no room for exceptions and RTTI.
target_compile_options(io_board PRIVATE -Wall -Wextra -Wpedantic -Wconversion -fno-exceptions -fno-rtti)

include(CTest)
if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(io_board_test test/board_test.cpp test/pulse_meter_test.cpp test/speed_controller_test.cpp)
  target_include_directories(io_board_test PRIVATE simulation)
  target_link_libraries(io_board_test io_board GTest::gtest_main)
  gtest_discover_tests(io_board_test)
endif()
