/* The limits of an STM32F103C8 (64 KB flash, 20 KB RAM) at the addresses of the emulated M3 board */
MEMORY { FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 64K  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 20K }
