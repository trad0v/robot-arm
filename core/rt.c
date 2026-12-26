#include "rt.h"

#define NVIC_ISER ((volatile uint32_t *)0xE000E100u)
#define NVIC_ISPR ((volatile uint32_t *)0xE000E200u)
#define NVIC_IPR  ((volatile uint8_t *)0xE000E400u)
#define SCB_SHPR3 (*(volatile uint32_t *)0xE000ED20u)
#define SYST_CSR  (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR  (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR  (*(volatile uint32_t *)0xE000E018u)
#ifndef RT_PRIO_BITS
#define RT_PRIO_BITS 4 /* STM32F1/F4/H5 implement 4 priority bits */
#endif

static const rt_task_t *g_tasks;
static unsigned g_count;
static volatile uint32_t g_ms;

uint32_t rt_ms(void) { return g_ms; }

void rt_wake(unsigned i) {
    uint8_t irq = g_tasks[i].irq;
    NVIC_ISPR[irq >> 5] = 1u << (irq & 31u);
}

/* Every task interrupt lands here; the active exception number picks the task. */
void rt_dispatch(void) {
    uint32_t ipsr;
    __asm__ volatile("mrs %0, ipsr" : "=r"(ipsr));
    uint32_t irq = (ipsr & 0x1FFu) - 16u;
    for (unsigned i = 0; i < g_count; i++) {
        if (g_tasks[i].irq == irq) { g_tasks[i].run(); return; }
    }
}

void rt_tick(void) {
    uint32_t now = ++g_ms;
    for (unsigned i = 0; i < g_count; i++) {
        if (g_tasks[i].period_ms && now % g_tasks[i].period_ms == 0) rt_wake(i);
    }
}

/* With the STM32 HAL, define your own: void SysTick_Handler(void) { HAL_IncTick(); rt_tick(); } */
__attribute__((weak)) void SysTick_Handler(void) { rt_tick(); }

void rt_start(const rt_task_t *tasks, unsigned count, uint32_t cpu_hz) {
    g_tasks = tasks;
    g_count = count;
    for (unsigned i = 0; i < count; i++) {
        uint8_t irq = tasks[i].irq;
        NVIC_IPR[irq] = (uint8_t)(tasks[i].priority << (8 - RT_PRIO_BITS));
        NVIC_ISER[irq >> 5] = 1u << (irq & 31u);
    }
    SCB_SHPR3 &= 0x00FFFFFFu; /* SysTick at the top priority */
    SYST_RVR = cpu_hz / 1000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u;
}
