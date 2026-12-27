/* STM32F405 (Cortex-M4F). USART1 on PA9/PA10 is the ROS link. Plain registers, no vendor code.
   With -DEMULATED it runs in QEMU (-M olimex-stm32-h405), which has this USART but ignores clocks and pins.
   So on a real board, check in this order: clock, pins, baud rate. */
#include "startup.h"
#include "port.h"
#ifdef EMULATED
#include "semihosting.h"
#else
#error "Real board: add the PLL set-up for CPU_HZ, board_random() from the RNG at 0x50060800, board_log(), and board_exit() that stops the servos"
#endif
#ifndef R                         /* overrun.c has registers of its own */
#define R(a) (*(volatile uint32_t *)(a))
#endif
#define USART1_SR  R(0x40011000u)
#define USART1_DR  R(0x40011004u)
#define USART1_BRR R(0x40011008u)
#define USART1_CR1 R(0x4001100Cu)
#define USART1_IRQ 37
#ifndef PCLK2_HZ
#define PCLK2_HZ 84000000u
#endif
#define RXNE (1u << 5)
#define ORE  (1u << 3)
/* An overrun raises this interrupt too, sometimes with no byte to fetch. Reading SR and then DR ends it; an STM32H5 needs USART_ICR. */
void USART1_IRQHandler(void) {
    for (uint32_t sr; (sr = USART1_SR) & (RXNE | ORE);) {
        uint8_t byte = (uint8_t)USART1_DR;
        if (sr & RXNE) port_rx_byte(byte);
    }
}
void board_uart_open(uint32_t baud) {
    R(0x40023830u) |= 1u;                                             /* clock to port A */
    R(0x40023844u) |= 1u << 4;                                        /* clock to USART1 */
    R(0x40020000u) = (R(0x40020000u) & ~(0xFu << 18)) | (0xAu << 18); /* PA9, PA10: alternate function */
    R(0x40020024u) = (R(0x40020024u) & ~(0xFFu << 4)) | (0x77u << 4); /* number 7 = USART1 */
    USART1_BRR = (PCLK2_HZ + baud / 2u) / baud;
    USART1_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);      /* on, receive interrupt, transmit, receive */
    *(volatile uint8_t *)(0xE000E400u + USART1_IRQ) = 0x10u;          /* priority 1: more urgent than every task */
    R(0xE000E104u) = 1u << (USART1_IRQ - 32);
}
void board_uart_write(const uint8_t *p, size_t n) { while (n--) { while (!(USART1_SR & (1u << 7))) {} USART1_DR = *p++; } }

__attribute__((section(".vectors"), used)) const vector_t vectors[16 + 82] = {
    CORE_VECTORS, [16 ... 97] = rt_dispatch, [16 + USART1_IRQ] = USART1_IRQHandler };
