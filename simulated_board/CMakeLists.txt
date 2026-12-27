cmake_minimum_required(VERSION 3.18)
project(sbrobotics_simulated_io_board C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-transport REQUIRED)

# The same sources as in the firmware.
set(IO_BOARD_CAN_DRIVER ${CMAKE_CURRENT_SOURCE_DIR}/src)
add_subdirectory(../board_logic board_logic)
add_subdirectory(../canopen canopen)

add_library(simulated_can STATIC src/can_port.cpp src/co_driver.cpp)
target_compile_options(simulated_can PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(simulated_can PUBLIC io_board_canopen)
target_include_directories(simulated_can PUBLIC src ../board_logic/simulation)
# The CANopen stack calls the driver functions.
target_link_libraries(io_board_canopen PUBLIC simulated_can)

add_executable(simulated_board src/main.cpp)
target_compile_options(simulated_board PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(simulated_board simulated_can gz-transport::gz-transport gz-msgs::gz-msgs)
install(TARGETS simulated_board DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(can_board_test test/can_board_test.cpp)
  target_link_libraries(can_board_test simulated_can)
endif()

ament_package()
