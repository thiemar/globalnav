# Thiemar GPS001 rev 1 (STM32F302K8U6, 64 KiB flash, 16 KiB SRAM, 8 MHz MEMS oscillator,
# u-blox NEO-7N GNSS receiver, TJA1051TK/3 CAN transceiver).
#
# Flash layout (32 x 2 KiB pages = 64 KiB):
#   0x08000000 - 0x080027FF (10 KiB): µBL bootloader (when GLOBALNAV_BOOTLOADER=mubl)
#   0x08002800 - 0x0800EFFF (50 KiB): globalnav application image
#   0x0800F000 - 0x0800FFFF ( 4 KiB): persistent runtime config (2 x 2 KiB ping-pong pages)
#
# DroneCAN name, board ID, hardware version, and memory map are defined once in mubl/board.h.
set(GLOBALNAV_CHIP stm32f3)
set(GLOBALNAV_DEVICE STM32F302x8)
set(GLOBALNAV_CONFIG_ORIGIN 0x0800F000)
set(GLOBALNAV_CONFIG_SIZE 4K)
set(GLOBALNAV_FLASH_SIZE_NO_BL 60K)
set(GLOBALNAV_RAM_SIZE 16K)
set(GLOBALNAV_BOOTLOADER_MAX_SIZE 10240)
