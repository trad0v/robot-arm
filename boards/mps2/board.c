/* Emulated Arm boards in QEMU: mps2-an385 (Cortex-M3), mps2-an386 (M4F), and mps2-an505 (M33, the core of the STM32H5)
   with -DUART1_BASE=0x50201000u -DUART1_IRQ=35. */
#include "startup.h"
#include "semihosting.h"
#include "port.h"
#ifndef UART1_BASE
#define UART1_BASE 0x40005000u
#define UART1_IRQ 2
#endif
#define UART1 ((volatile uint32_t *)UART1_BASE)
__attribute__((weak)) void port_rx_byte(uint8_t b) { (void)b; } /* tests without a ROS link */
void UART1_RX_Handler(void) { UART1[3] = 2u; while (UART1[1] & 2u) port_rx_byte((uint8_t)UART1[0]); }
void board_uart_open(uint32_t baud) {
    (void)baud;                                                 /* the emulated UART has no speed */
    UART1[4] = 16u;
    UART1[2] = 1u | 2u | 8u;                                    /* transmit, receive, receive interrupt */
    *(volatile uint8_t *)(0xE000E400u + UART1_IRQ) = 0x10u;     /* priority 1: more urgent than every task */
    ((volatile uint32_t *)0xE000E100u)[UART1_IRQ / 32] = 1u << (UART1_IRQ % 32);
}
void board_uart_write(const uint8_t *p, size_t n) { while (n--) { while (UART1[1] & 1u) {} UART1[0] = *p++; } }

__attribute__((section(".vectors"), used)) const vector_t vectors[16 + 64] = {
    CORE_VECTORS, [16 ... 79] = rt_dispatch, [16 + UART1_IRQ] = UART1_RX_Handler };
