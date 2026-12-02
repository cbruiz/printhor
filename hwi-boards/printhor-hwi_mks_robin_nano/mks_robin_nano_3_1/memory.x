/* MKS ROBIN NANO v3.1 - STM32F407VE */
/* The MKS bootloader (nano_v3_bootloader.bin, ~42KB) takes flash sectors 0-2 and jumps to the */
/* application at 0x0800C000 (as Marlin's `board_build.offset = 0xC000`). The application starts */
/* on a sector boundary (sector 3), so flashing it never erases the bootloader */
MEMORY
{
    FLASH : ORIGIN = 0x08000000 + 48K, LENGTH =  512K - 48K /* BANK_1_REGION_1 + BANK_1_REGION_2 + BANK_1_REGION_3 */
    RAM   : ORIGIN = 0x20000000, LENGTH =  128K /* SRAM + SRAM2 */
}
