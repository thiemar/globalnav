# STM32F302 (Cortex-M4F with FPv4-SP): compiler flags, CMSIS headers, chip drivers, linker script.
set(GLOBALNAV_CPU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

if(NOT DEFINED GLOBALNAV_MIN_STACK)
    set(GLOBALNAV_MIN_STACK 2K)
endif()

set(GLOBALNAV_CHIP_INCLUDES
    "${GLOBALNAV_THIRD_PARTY}/CMSIS_6/CMSIS/Core/Include"
    "${GLOBALNAV_THIRD_PARTY}/cmsis-device-f3/Include"
    "${GLOBALNAV_ROOT}/src/chip/stm32f3"
)
set(GLOBALNAV_CHIP_DEFINES ${GLOBALNAV_DEVICE})

set(GLOBALNAV_CHIP_SOURCES
    src/arch/cortex_m/fault.cpp
    src/arch/cortex_m/irq.cpp
    src/arch/cortex_m/sched_backend.cpp
    src/arch/cortex_m/startup.cpp
    src/chip/stm32f3/can.cpp
    src/chip/stm32f3/clock.cpp
    src/chip/stm32f3/flash.cpp
    src/chip/stm32f3/gpio.cpp
    src/chip/stm32f3/timebase.cpp
    src/chip/stm32f3/uart.cpp
)

configure_file("${GLOBALNAV_ROOT}/src/chip/stm32f3/stm32f3.ld.in" "${CMAKE_BINARY_DIR}/globalnav.ld" @ONLY)
set(GLOBALNAV_LINKER_SCRIPT "${CMAKE_BINARY_DIR}/globalnav.ld")
