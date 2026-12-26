/* Start-up code shared by all Cortex-M boards. Include it once, before the vector table. */
#include <stdint.h>
#include "board.h"
#include "rt.h"
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void SysTick_Handler(void);
void Reset_Handler(void) {
#ifdef __ARM_FP
    *(volatile uint32_t *)0xE000ED88u |= 0xFu << 20;            /* CPACR: switch the FPU on before any float */
    __asm__ volatile("dsb\n isb");
#endif
    uint32_t *s = &_sidata;
    for (uint32_t *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    board_exit();
}
/* no C heap: a stray malloc() fails instead of eating the stack (used: only the C library calls it, so -flto would drop it) */
__attribute__((used)) void *_sbrk(int n) { (void)n; return (void *)-1; }
/* longjmp() refers to the C++ unwinder; this stub keeps its 3 KB out */
__attribute__((used)) void __aeabi_unwind_cpp_pr0(void) {}
void Fault_Handler(void) {
    uint32_t n;
    __asm__ volatile("mrs %0, ipsr" : "=r"(n));
    board_log("FAULT: exception %lu, CFSR %08lx\n", (unsigned long)n, (unsigned long)*(volatile uint32_t *)0xE000ED28u);
    board_exit();
}
typedef void (*vector_t)(void);
#define CORE_VECTORS [0] = (vector_t)&_estack, [1] = Reset_Handler, [2 ... 6] = Fault_Handler, \
    [11] = Fault_Handler, [12] = Fault_Handler, [14] = Fault_Handler, [15] = SysTick_Handler
