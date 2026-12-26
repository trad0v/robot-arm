/* The limits of the smallest STM32H5, the H503 (128 KB flash, 32 KB RAM), at the addresses of the emulated M33 board */
MEMORY { FLASH (rx) : ORIGIN = 0x10000000, LENGTH = 128K  RAM (rwx) : ORIGIN = 0x38000000, LENGTH = 32K }
