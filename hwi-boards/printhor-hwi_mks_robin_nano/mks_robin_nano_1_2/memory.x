/* MKS ROBIN NANO v1.2 - STM32F103VET6 */
/* The MKS bootloader takes the first 28KB of the flash and jumps to the application at 0x08007000 */
/* (as Marlin's `board_build.offset = 0x7000`). It flashes `Robin_nano35.bin` or `Robin_nano43.bin` */
/* (by the display) from the SD card, which must be encrypted as Marlin's (see the board README) */
MEMORY
{
    FLASH : ORIGIN = 0x08000000 + 28K, LENGTH =  512K - 28K
    RAM   : ORIGIN = 0x20000000, LENGTH =  64K
}
