#include "rt.h"
volatile uint32_t g_fast; static uint32_t k, seed = 1;
/* Stress version of the tick: wakes the writer every few hundred instructions, sometimes the urgent reader too.
   The gap changes on every tick, inside the interrupt, so the reader always gets a long enough gap sooner or later. */
void SysTick_Handler(void) {
    if (!g_fast) return;
    seed = seed * 1664525u + 1013904223u;
    *(volatile uint32_t *)0xE000E014u = 9u + (seed >> 27);
    rt_wake(1);
    if ((++k & 3u) == 0) rt_wake(0);
}
