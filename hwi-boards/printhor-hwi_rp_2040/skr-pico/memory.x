/* BTT SKR Pico V1.0: RP2040 with 2 MB of QSPI flash (W25Q16) */
MEMORY {
    BOOT2 : ORIGIN = 0x10000000, LENGTH = 0x100
    /* The last 4 KB sector (0x101FF000) holds the settings (M500): the image must not reach it */
    FLASH : ORIGIN = 0x10000100, LENGTH = 2048K - 0x100 - 4K

    /* All the RAM banks as one block (striped) */
    RAM   : ORIGIN = 0x20000000, LENGTH = 264K
}
