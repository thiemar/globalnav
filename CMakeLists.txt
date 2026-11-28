cmake_minimum_required(VERSION 3.22)
project(globalnav VERSION 1.0.0 LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(GLOBALNAV_BOARD host CACHE STRING "Target board: host, or a directory under boards/")
set(GLOBALNAV_BOOTLOADER mubl CACHE STRING "Bootloader layout: mubl (default) or none (flash at 0x08000000 over SWD)")
set_property(CACHE GLOBALNAV_BOOTLOADER PROPERTY STRINGS mubl none)
set(GLOBALNAV_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(GLOBALNAV_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/third_party")

if(NOT GLOBALNAV_BOOTLOADER STREQUAL "mubl" AND NOT GLOBALNAV_BOOTLOADER STREQUAL "none")
    message(FATAL_ERROR "GLOBALNAV_BOOTLOADER must be mubl or none (got '${GLOBALNAV_BOOTLOADER}')")
endif()

set(GLOBALNAV_BOARD_DIR "${GLOBALNAV_ROOT}/boards/${GLOBALNAV_BOARD}")
if(NOT EXISTS "${GLOBALNAV_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown GLOBALNAV_BOARD '${GLOBALNAV_BOARD}': no ${GLOBALNAV_BOARD_DIR}/board.cmake")
endif()
include("${GLOBALNAV_BOARD_DIR}/board.cmake")

set(GLOBALNAV_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Wdouble-promotion)
set(GLOBALNAV_HOST_SANITIZERS -fsanitize=address,undefined -fno-omit-frame-pointer)

# Short git hash stamped into the µBL application descriptor and GetNodeInfo.
execute_process(COMMAND git rev-parse --short=8 HEAD
                WORKING_DIRECTORY "${GLOBALNAV_ROOT}"
                OUTPUT_VARIABLE GLOBALNAV_GIT_SHORT
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT GLOBALNAV_GIT_SHORT MATCHES "^[0-9a-fA-F]+$")
    set(GLOBALNAV_GIT_SHORT 00000000)
endif()

# Generated sfwa/dronecan C library (types, transport, node services).
add_library(globalnav_dronecan STATIC src/dronecan/dronecan.c)
target_include_directories(globalnav_dronecan SYSTEM PUBLIC src/dronecan)

# Portable core and u-blox driver: built identically for host tests and every MCU target.
add_library(globalnav_core STATIC
    src/core/config.cpp
    src/core/crc.cpp
    src/core/gnss_time.cpp
    src/core/node.cpp
    src/core/scheduler.cpp
    src/drivers/ublox.cpp
)
target_include_directories(globalnav_core PUBLIC src)
target_link_libraries(globalnav_core PUBLIC globalnav_dronecan)
target_compile_options(globalnav_core PRIVATE ${GLOBALNAV_WARNINGS})

if(GLOBALNAV_CHIP STREQUAL "host")
    enable_testing()
    add_subdirectory(tests)
else()
    include("${GLOBALNAV_ROOT}/cmake/firmware.cmake")
endif()
