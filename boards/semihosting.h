/* Text output and exit through a debugger or emulator. Without one attached, BKPT is a hard fault: not for a board on its own. */
#include <stdarg.h>
#include <stdio.h>
static int sh(int op, const void *arg) {
    register int r0 __asm__("r0") = op; register const void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}
void board_exit(void) { sh(0x18, (void *)0x20026); for (;;) {} }
void board_log(const char *f, ...) { char b[200]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); sh(4, b); }
uint32_t board_random(void) {             /* seeded from the PC clock: fine for tests, not for a product */
    static uint32_t x;
    if (!x) x = ((uint32_t)sh(0x10, 0) * 2654435761u ^ (uint32_t)sh(0x11, 0)) | 1u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}
