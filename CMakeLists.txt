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

if(NOT GLOBALNAV_BOOTLOADER STREQUAL "mubl" AND NOT GLOBALNAV_BOOTLOADER STREQUAL "none")
    message(FATAL_ERROR "GLOBALNAV_BOOTLOADER must be mubl or none (got '${GLOBALNAV_BOOTLOADER}')")
endif()

set(GLOBALNAV_BOARD_DIR "${GLOBALNAV_ROOT}/boards/${GLOBALNAV_BOARD}")
if(NOT EXISTS "${GLOBALNAV_BOARD_DIR}/board.cmake")
    message(FATAL_ERROR "Unknown GLOBALNAV_BOARD '${GLOBALNAV_BOARD}': no ${GLOBALNAV_BOARD_DIR}/board.cmake")
endif()
include("${GLOBALNAV_BOARD_DIR}/board.cmake")

add_subdirectory(third_party/mucore)

set(MCU_GEO_NO_LIBM ON CACHE BOOL "Build mcu-geo without libm" FORCE)
set(MCU_GEO_BUILD_TESTS OFF CACHE BOOL "Build mcu-geo unit tests" FORCE)
add_subdirectory(third_party/mcu-geo EXCLUDE_FROM_ALL)
foreach(_mcu_geo_tgt mcu_geo_nav mcu_geo_wgs84 mcu_geo_gnss_time)
    get_target_property(_mcu_geo_inc ${_mcu_geo_tgt} INTERFACE_INCLUDE_DIRECTORIES)
    if(_mcu_geo_inc)
        set_target_properties(${_mcu_geo_tgt} PROPERTIES
            INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_mcu_geo_inc}")
    endif()
endforeach()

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
    src/core/gnss_time.cpp
    src/core/node.cpp
    src/drivers/ublox.cpp
)
target_include_directories(globalnav_core PUBLIC src)
target_link_libraries(globalnav_core PUBLIC mucore::core globalnav_dronecan)
target_link_libraries(globalnav_core PRIVATE mcu_geo::nav mcu_geo::wgs84 mcu_geo::gnss_time)
target_compile_options(globalnav_core PRIVATE ${MUCORE_WARNINGS}
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)

if(GLOBALNAV_CHIP STREQUAL "host")
    enable_testing()
    add_subdirectory(tests)
else()
    mucore_add_firmware(
        TARGET globalnav
        OUTPUT_NAME "${GLOBALNAV_BOARD}-app"
        BOARD "${GLOBALNAV_BOARD}"
        BOARD_DIR "${GLOBALNAV_BOARD_DIR}"
        BOOTLOADER "${GLOBALNAV_BOOTLOADER}"
        BOOTLOADER_NAME "${GLOBALNAV_BOARD}-bootloader"
        BOOTLOADER_MAX_SIZE "${GLOBALNAV_BOOTLOADER_MAX_SIZE}"
        CHIP "${GLOBALNAV_CHIP}"
        DEVICE "${GLOBALNAV_DEVICE}"
        VERSION_MAJOR ${PROJECT_VERSION_MAJOR}
        VERSION_MINOR ${PROJECT_VERSION_MINOR}
        GIT_SHORT "${GLOBALNAV_GIT_SHORT}"
        FLASH_SIZE_NO_BL "${GLOBALNAV_FLASH_SIZE_NO_BL}"
        CONFIG_ORIGIN "${GLOBALNAV_CONFIG_ORIGIN}"
        CONFIG_SIZE "${GLOBALNAV_CONFIG_SIZE}"
        RAM_SIZE "${GLOBALNAV_RAM_SIZE}"
        DRONECAN_IMAGE
        COMBINED_IMAGE
        SOURCES
            "${GLOBALNAV_BOARD_DIR}/board.cpp"
            src/app/can_task.cpp
            src/app/gnss_task.cpp
            src/app/main.cpp
            src/app/status_task.cpp
        LIBRARIES globalnav_core globalnav_dronecan mcu_geo_nav mcu_geo_wgs84 mcu_geo_gnss_time
        INCLUDE_DIRS "${GLOBALNAV_ROOT}/src"
    )
endif()
