/* The limits of an STM32F103CB (128 KB flash, 20 KB RAM) at the addresses of the emulated M4F board */
MEMORY { FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 128K  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 20K }
