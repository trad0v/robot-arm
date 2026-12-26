/* What zenoh-pico needs from a bare-metal chip: a memory pool, a clock and one serial port.
   The board file supplies board_uart_open(), board_uart_write() and board_random(), see boards/board.h. */
#ifndef PORT_H
#define PORT_H
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* Call from the UART receive interrupt (or once per byte of a finished DMA block). */
void port_rx_byte(uint8_t b);

bool port_frame_ready(void);          /* a whole frame is waiting */
void port_read_timeout(uint32_t ms);  /* how long a read waits for one */
void port_reset(void);                /* free the whole pool and forget received bytes */
extern size_t port_pool_peak;         /* most bytes of the pool ever in use, for sizing it */
extern jmp_buf port_pool_full;        /* zenoh-pico does not survive a failed allocation everywhere. So a full pool never returns NULL:
                                         it jumps here, and main() starts the link again with an empty pool */
#endif
