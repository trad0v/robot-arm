/* What every board file provides, besides its vector table and start-up code. */
#ifndef BOARD_H
#define BOARD_H
#include <stddef.h>
#include <stdint.h>
/* serial link to the ROS computer (see port/port.h) */
void board_uart_open(uint32_t baud);
void board_uart_write(const uint8_t *p, size_t n);   /* background only, may block */
uint32_t board_random(void);              /* must differ on every boot */
void board_log(const char *fmt, ...);     /* debug text; may do nothing */
void board_exit(void);                    /* emulator: stop. real board: safe stop */
/* servos: board_servo_write(), board_servo_read() and board_servo_power_lost(), declared in arm/arm.h. In tests, test/sim.c provides them. */
#endif
