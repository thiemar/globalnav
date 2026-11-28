# Firmware build for one MCU board:
#   - Application ELF, binary, float-only check, and fault-vector check
#   - When GLOBALNAV_BOOTLOADER=mubl: builds µBL from third_party/mubl with boards/<board>/mubl,
#     derives memory.ld from mubl/board.h, stamps the ArduPilot/µBL descriptor, generates .apj,
#     and creates a DroneCAN file-server named copy (<board_name>-<hw>-<sw>.<git>.bin).
#   - When GLOBALNAV_BOOTLOADER=none: links directly at 0x08000000 for SWD flashing.

find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(GLOBALNAV_MUBL_DIR "${GLOBALNAV_THIRD_PARTY}/mubl")
set(GLOBALNAV_MUBL_BOARD_DIR "${GLOBALNAV_BOARD_DIR}/mubl")

# Parse MUBL_BOARD_NAME, MUBL_BOARD_ID, and hardware version from boards/<board>/mubl/board.h.
file(STRINGS "${GLOBALNAV_MUBL_BOARD_DIR}/board.h" _mubl_lines
     REGEX "^#define MUBL_(BOARD_NAME|BOARD_ID|HW_VERSION_MAJOR|HW_VERSION_MINOR) ")
foreach(_line IN LISTS _mubl_lines)
    if(_line MATCHES "^#define (MUBL_[A-Z_]+) +\"?([^\" ]+)\"?")
        set(GLOBALNAV_${CMAKE_MATCH_1} "${CMAKE_MATCH_2}")
    endif()
endforeach()
foreach(_name MUBL_BOARD_NAME MUBL_BOARD_ID MUBL_HW_VERSION_MAJOR MUBL_HW_VERSION_MINOR)
    if(NOT DEFINED GLOBALNAV_${_name})
        message(FATAL_ERROR "${GLOBALNAV_MUBL_BOARD_DIR}/board.h does not define ${_name}")
    endif()
endforeach()

# Generate memory.ld either from mubl/board.h (single source of truth) or directly for SWD.
set(GLOBALNAV_MEMORY_LD "${CMAKE_BINARY_DIR}/memory.ld")
if(GLOBALNAV_BOOTLOADER STREQUAL "mubl")
    if(NOT EXISTS "${GLOBALNAV_MUBL_DIR}/Makefile")
        message(FATAL_ERROR "third_party/mubl is empty: run git submodule update --init")
    endif()
    add_custom_command(OUTPUT ${GLOBALNAV_MEMORY_LD}
        COMMAND ${CMAKE_C_COMPILER} -E -P -x c -I${GLOBALNAV_MUBL_BOARD_DIR} -I${GLOBALNAV_MUBL_DIR}/src
                ${GLOBALNAV_ROOT}/cmake/memory.ld.S -o ${GLOBALNAV_MEMORY_LD}
        DEPENDS ${GLOBALNAV_ROOT}/cmake/memory.ld.S ${GLOBALNAV_MUBL_BOARD_DIR}/board.h
                ${GLOBALNAV_MUBL_DIR}/src/mubl_config.h
        COMMENT "memory.ld from mubl/board.h"
        VERBATIM)
    add_custom_target(globalnav_memory_ld DEPENDS ${GLOBALNAV_MEMORY_LD})
    set(GLOBALNAV_MEMORY_INCLUDE "INCLUDE memory.ld")
else()
    file(WRITE "${GLOBALNAV_MEMORY_LD}"
        "MEMORY\n{\n"
        "    FLASH        (rx) : ORIGIN = 0x08000000, LENGTH = ${GLOBALNAV_FLASH_SIZE_NO_BL}\n"
        "    CONFIG_FLASH (r)  : ORIGIN = ${GLOBALNAV_CONFIG_ORIGIN}, LENGTH = ${GLOBALNAV_CONFIG_SIZE}\n"
        "    RAM          (rw) : ORIGIN = 0x20000000, LENGTH = ${GLOBALNAV_RAM_SIZE}\n"
        "}\n")
    set(GLOBALNAV_MEMORY_INCLUDE "INCLUDE memory.ld")
endif()

include("${GLOBALNAV_ROOT}/src/chip/${GLOBALNAV_CHIP}/chip.cmake")

# Apply Cortex-M flags to the portable core and sfwa/dronecan libraries.
set(GLOBALNAV_FW_COMMON_FLAGS ${GLOBALNAV_CPU_FLAGS} -ffunction-sections -fdata-sections -fno-common -fno-math-errno)
set(GLOBALNAV_FW_CXX_FLAGS -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit)

target_compile_options(globalnav_dronecan PRIVATE ${GLOBALNAV_FW_COMMON_FLAGS})
target_compile_options(globalnav_core PRIVATE ${GLOBALNAV_FW_COMMON_FLAGS}
                       $<$<COMPILE_LANGUAGE:CXX>:${GLOBALNAV_FW_CXX_FLAGS}>)

set(GLOBALNAV_APP_NAME "${GLOBALNAV_BOARD}-app")
add_executable(globalnav
    ${GLOBALNAV_CHIP_SOURCES}
    "${GLOBALNAV_BOARD_DIR}/board.cpp"
    src/app/can_task.cpp
    src/app/gnss_task.cpp
    src/app/main.cpp
    src/app/status_task.cpp
    src/mubl/${GLOBALNAV_BOOTLOADER}.cpp
)
set_target_properties(globalnav PROPERTIES OUTPUT_NAME "${GLOBALNAV_APP_NAME}" SUFFIX .elf)

target_include_directories(globalnav PRIVATE
    src
    ${GLOBALNAV_CHIP_INCLUDES}
    "${GLOBALNAV_BOARD_DIR}"
)
if(GLOBALNAV_BOOTLOADER STREQUAL "mubl")
    target_include_directories(globalnav PRIVATE
        "${GLOBALNAV_MUBL_DIR}/src"
        "${GLOBALNAV_MUBL_DIR}/app"
    )
    add_dependencies(globalnav globalnav_memory_ld)
endif()

math(EXPR GLOBALNAV_GIT_HASH_VALUE "0x${GLOBALNAV_GIT_SHORT}" OUTPUT_FORMAT HEXADECIMAL)
target_compile_definitions(globalnav PRIVATE
    ${GLOBALNAV_CHIP_DEFINES}
    GLOBALNAV_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    GLOBALNAV_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    GLOBALNAV_GIT_HASH=${GLOBALNAV_GIT_HASH_VALUE}U
)
target_compile_options(globalnav PRIVATE
    ${GLOBALNAV_FW_COMMON_FLAGS}
    ${GLOBALNAV_WARNINGS}
    $<$<COMPILE_LANGUAGE:CXX>:${GLOBALNAV_FW_CXX_FLAGS}>
)
target_link_options(globalnav PRIVATE
    ${GLOBALNAV_CPU_FLAGS}
    -T${GLOBALNAV_LINKER_SCRIPT}
    -L${CMAKE_BINARY_DIR}
    -nostartfiles
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--gc-sections
    -Wl,--no-warn-rwx-segments
    -Wl,-Map=${CMAKE_BINARY_DIR}/${GLOBALNAV_APP_NAME}.map
    -Wl,--print-memory-usage
)
target_link_libraries(globalnav PRIVATE globalnav_core)
set_target_properties(globalnav PROPERTIES LINK_DEPENDS "${GLOBALNAV_LINKER_SCRIPT};${GLOBALNAV_MEMORY_LD}")

set(GLOBALNAV_APP_BIN "${CMAKE_BINARY_DIR}/${GLOBALNAV_APP_NAME}.bin")
if(GLOBALNAV_BOOTLOADER STREQUAL "none")
    add_custom_command(TARGET globalnav POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:globalnav> ${GLOBALNAV_APP_BIN}
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:globalnav>
        COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_ROOT}/tools/check_float_only.py
                --objdump ${CMAKE_OBJDUMP} $<TARGET_FILE:globalnav>
        COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_ROOT}/tools/check_fault_vectors.py
                --objdump ${CMAKE_OBJDUMP} --nm ${CMAKE_NM} $<TARGET_FILE:globalnav>
        BYPRODUCTS ${GLOBALNAV_APP_BIN}
        COMMENT "${GLOBALNAV_APP_NAME}.bin for 0x08000000 (no bootloader), checks"
        VERBATIM)
    return()
endif()

set(GLOBALNAV_MUBL_IMAGE "${GLOBALNAV_MUBL_DIR}/tools/mubl_image.py")
set(GLOBALNAV_APP_APJ "${CMAKE_BINARY_DIR}/${GLOBALNAV_APP_NAME}.apj")
set(GLOBALNAV_DC_IMAGE
    "${CMAKE_BINARY_DIR}/${GLOBALNAV_MUBL_BOARD_NAME}-${GLOBALNAV_MUBL_HW_VERSION_MAJOR}.${GLOBALNAV_MUBL_HW_VERSION_MINOR}-${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}.${GLOBALNAV_GIT_SHORT}.bin")

add_custom_command(TARGET globalnav POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:globalnav> ${GLOBALNAV_APP_BIN}
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:globalnav>
    COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_ROOT}/tools/check_float_only.py
            --objdump ${CMAKE_OBJDUMP} $<TARGET_FILE:globalnav>
    COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_ROOT}/tools/check_fault_vectors.py
            --objdump ${CMAKE_OBJDUMP} --nm ${CMAKE_NM} $<TARGET_FILE:globalnav>
    COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_MUBL_IMAGE} stamp ${GLOBALNAV_APP_BIN}
    COMMAND ${Python3_EXECUTABLE} ${GLOBALNAV_MUBL_IMAGE} apj ${GLOBALNAV_APP_BIN}
            --board-id ${GLOBALNAV_MUBL_BOARD_ID} -o ${GLOBALNAV_APP_APJ}
    COMMAND ${CMAKE_COMMAND} -E copy ${GLOBALNAV_APP_BIN} ${GLOBALNAV_DC_IMAGE}
    BYPRODUCTS ${GLOBALNAV_APP_BIN} ${GLOBALNAV_APP_APJ} ${GLOBALNAV_DC_IMAGE}
    COMMENT "${GLOBALNAV_APP_NAME}.bin (stamped for mubl), .apj, DroneCAN image, checks"
    VERBATIM)

# --- µBL Bootloader ---------------------------------------------------------------------------
find_program(GLOBALNAV_MAKE NAMES gmake make REQUIRED)
string(REGEX REPLACE "gcc(\\.exe)?$" "" GLOBALNAV_CROSS "${CMAKE_C_COMPILER}")
set(GLOBALNAV_MUBL_BUILD "${CMAKE_BINARY_DIR}/mubl")
set(GLOBALNAV_BL_NAME "${GLOBALNAV_BOARD}-bootloader")
if(NOT DEFINED GLOBALNAV_BOOTLOADER_MAX_SIZE)
    set(GLOBALNAV_BOOTLOADER_MAX_SIZE 0)
endif()

add_custom_target(bootloader ALL
    COMMAND ${GLOBALNAV_MAKE} --no-print-directory -C ${GLOBALNAV_MUBL_DIR}
            BOARD=${GLOBALNAV_BOARD}
            BOARD_DIR=${GLOBALNAV_MUBL_BOARD_DIR}
            BUILD=${GLOBALNAV_MUBL_BUILD}
            CROSS=${GLOBALNAV_CROSS}
    COMMAND ${CMAKE_COMMAND} -E copy ${GLOBALNAV_MUBL_BUILD}/mubl.elf ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.elf
    COMMAND ${CMAKE_COMMAND} -E copy ${GLOBALNAV_MUBL_BUILD}/mubl.bin ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.bin
    COMMAND ${CMAKE_COMMAND} -E copy ${GLOBALNAV_MUBL_BUILD}/mubl.hex ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.hex
    COMMAND ${CMAKE_COMMAND} -DFILE=${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.bin
            -DMAX_SIZE=${GLOBALNAV_BOOTLOADER_MAX_SIZE} -P ${GLOBALNAV_ROOT}/cmake/check_size.cmake
    BYPRODUCTS ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.elf
               ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.bin
               ${CMAKE_BINARY_DIR}/${GLOBALNAV_BL_NAME}.hex
    COMMENT "${GLOBALNAV_BL_NAME} (mubl)"
    VERBATIM)
