/* The arm controller: two tasks, and the ROS link in the background. */
#include "arm.h"
#include "board.h"
#include "pick_action.h"
#include "port.h"
#ifndef CPU_HZ
#error "set -DCPU_HZ to the core clock"
#endif

static const rt_task_t tasks[] = {
    { servo_task, 20, 2, 1 },    /* every 1 ms  */
    { pick_task,  21, 3, 10 },   /* every 10 ms */
};

/* Paint the free RAM at start-up; later, whatever is still painted was never used by the stack. */
#ifdef __arm__
extern uint32_t _ebss, _estack;
#define PAINT 0xDEADBEEFu
static void paint_stack(void) { uint32_t *sp; __asm__ volatile("mov %0, sp" : "=r"(sp)); for (uint32_t *p = &_ebss; p < sp - 16; p++) *p = PAINT; }
static unsigned stack_peak(void) { uint32_t *p = &_ebss; while (*p == PAINT) p++; return (unsigned)((uint8_t *)&_estack - (uint8_t *)p); }
#else
static void paint_stack(void) {}
static unsigned stack_peak(void) { return 0; }
#endif

int main(void) {
    paint_stack();
    rt_start(tasks, sizeof tasks / sizeof tasks[0], CPU_HZ);
    if (setjmp(port_pool_full)) board_log("ERROR: the memory pool is full, raise PORT_POOL_BYTES. Starting the link again\n");
    for (;;) {
        while (!pick_action_start("serial/ros")) {}          /* waits up to 1 s for the router, then tries again */
        board_log("[%lu ms] link up, pool peak %u, stack peak %u\n", (unsigned long)rt_ms(), (unsigned)port_pool_peak, stack_peak());
        pick_phase_t last = PICK_IDLE; pick_status_t s;
        while (pick_action_spin()) {
            if (!pick_status_read(&s) || s.phase == last) continue;
            last = s.phase;
            board_log("[%lu ms] job %lu phase %d %s | pool peak %u, stack peak %u\n", (unsigned long)rt_ms(), (unsigned long)s.id, s.phase, s.why, (unsigned)port_pool_peak, stack_peak());
        }
        board_log("[%lu ms] link lost\n", (unsigned long)rt_ms()); /* the tasks above carry on meanwhile */
    }
}
