/*
 * µBL bootloader board file for the Thiemar GPS001 rev 1 (GlobalNav).
 *
 * Hardware (UAV Schematics/gps, GPS001_rev1):
 *   MCU:  STM32F302K8U6 (UFQFPN32, 64 KiB flash in 2 KiB pages, 16 KiB RAM)
 *   CLK:  Abracon ASDMB-8.000MHZ-LC-T (8 MHz active MEMS oscillator on
 * PF0/OSC_IN -> HSE bypass) CAN:  NXP TJA1051TK/3 on PA11 (RX, AF9) / PA12 (TX,
 * AF9); silent pin S tied to GND GNSS: u-blox NEO-7N on PA2 (USART2_TX), PA3
 * (USART2_RX), PA4 (RESET_N), PA5 (TIMEPULSE)
 *
 * Flash layout:
 *   0x08000000 - 0x080027FF (10 KiB): µBL bootloader
 *   0x08002800 - 0x0800EFFF (50 KiB): globalnav application image
 *   0x0800F000 - 0x0800FFFF ( 4 KiB): persistent parameter pages (kept across
 * firmware updates)
 *
 * PA4 (NEO-7N RESET_N) stays Hi-Z (reset-default input) while µBL runs so the
 * receiver keeps its warm ephemeris across quick bootloader transitions.
 */
#define MUBL_FAMILY MUBL_FAMILY_F3
#define MUBL_BOARD_NAME "com.thiemar.globalnav-v1"
#define MUBL_BOARD_ID 3024
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

#define MUBL_BL_SIZE (10 * 1024)
#define MUBL_APP_SIZE (64 * 1024 - MUBL_BL_SIZE - 4 * 1024)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (16 * 1024)
#define MUBL_HSE_HZ 8000000
#define MUBL_HSE_BYPASS 1

#define MUBL_DRONECAN 1
#define MUBL_LINK_PRIORITY MUBL_LINK_DRONECAN
/* Hold boot until µBL completes CAN autobaud and dynamic node ID allocation,
 * then wait MUBL_BOOT_DELAY_MS before launching the app (guarantees a race-free
 * update window). */
#define MUBL_DC_WAIT_ALLOC 1
/* Stay in the bootloader after three boots the application did not confirm
 * (crash loops). */
#define MUBL_MAX_BOOT_ATTEMPTS 3

#define MUBL_CAN_RX_PIN MUBL_PIN('A', 11, 9)
#define MUBL_CAN_TX_PIN MUBL_PIN('A', 12, 9)
