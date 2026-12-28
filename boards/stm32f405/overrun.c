/* The serial interrupt of this board when a byte is lost. The emulator never loses one, so this test puts its own SR and DR in the
   place of the real ones. They behave as the reference manual says (RM0090, USART_SR): reading DR takes the byte and clears RXNE.
   PE, FE, NF, ORE and IDLE only go when SR is read while they are set, and DR after that. */
#include <stdbool.h>
#include <stdint.h>
static volatile uint32_t *reg(uint32_t address);
#define R(a) (*reg(a))
#include "board.c"
_Static_assert(RXNE == 1u << 5 && ORE == 1u << 3, "in the reference manual, RXNE is bit 5 of USART_SR and ORE is bit 3");

static uint32_t sr, seen;                 /* seen: the flags that go with the next read of DR */
static bool too_late;                     /* the next byte is complete before DR is read, and is lost */
static unsigned bytes, accesses;

static volatile uint32_t *reg(uint32_t address) {
    static volatile uint32_t value;
    if (++accesses > 100) { board_log("FAILED: the interrupt never ends\n"); board_exit(); }
    value = 0;
    if (address == 0x40011000u) {         /* SR */
        value = sr; seen = sr & 0x1Fu;
        if (too_late) sr |= ORE;
        too_late = false;
    } else if (address == 0x40011004u) {  /* DR */
        value = 'x'; sr &= ~(RXNE | seen);
    }
    return &value;
}
void port_rx_byte(uint8_t b) { bytes += b == 'x' ? 1 : 100; }

int main(void) {
    unsigned cases = 0, frozen = 0, wrong = 0;
    for (uint32_t start = 0; start < 2u << 10; start++) {                   /* ten status bits in every combination, and one more for too_late */
        if (start >> 10 && !(start & RXNE)) continue;                       /* ORE alone, and a byte between the two reads: every handler loses that one */
        sr = start & 0x3FFu; too_late = start >> 10; bytes = accesses = 0; cases++;
        int calls = 0;
        while (sr & (RXNE | ORE) && calls < 10) { USART1_IRQHandler(); calls++; }     /* the chip calls it again as long as one of the two is set */
        frozen += calls == 10;
        wrong += bytes != !!(start & RXNE);
    }
    board_log("%u cases: %u times the interrupt never ended, %u times a byte was dropped or made up\n", cases, frozen, wrong);
    board_log(frozen || wrong ? "FAILED\n" : "PASSED\n");
    return 0;
}
