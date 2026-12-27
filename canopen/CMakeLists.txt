# CANopen layer of the IO board. The target must provide CO_driver_target.h (set
# IO_BOARD_CAN_DRIVER to its folder) and the CAN driver functions.
include(FetchContent)
FetchContent_Declare(canopennode
  GIT_REPOSITORY https://github.com/CANopenNode/CANopenNode.git
  GIT_TAG ac2140717c3c498d9b0351bce052bab630a74764  # v4.1
  SOURCE_SUBDIR none  # it has no CMakeLists.txt
)
FetchContent_MakeAvailable(canopennode)

add_library(io_board_canopen STATIC
  can_board.cpp
  OD.c
  ${canopennode_SOURCE_DIR}/CANopen.c
  ${canopennode_SOURCE_DIR}/301/CO_Emergency.c
  ${canopennode_SOURCE_DIR}/301/CO_NMT_Heartbeat.c
  ${canopennode_SOURCE_DIR}/301/CO_ODinterface.c
  ${canopennode_SOURCE_DIR}/301/CO_PDO.c
  ${canopennode_SOURCE_DIR}/301/CO_SDOserver.c
)
target_include_directories(io_board_canopen PUBLIC . ${IO_BOARD_CAN_DRIVER})
target_include_directories(io_board_canopen SYSTEM PUBLIC ${canopennode_SOURCE_DIR})
target_link_libraries(io_board_canopen PUBLIC io_board)
