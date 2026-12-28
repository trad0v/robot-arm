/* Instruction counts on the emulated core. Run with -icount shift=0 so that 1 instruction = 1 ns. */
#include "arm.h"
#include "port.h"
#include "board.h"
#define CVR (*(volatile uint32_t *)0xE000E018u)
#define CSR (*(volatile uint32_t *)0xE000E010u)
#define RVR (*(volatile uint32_t *)0xE000E014u)
static uint32_t t0; static uint32_t base;
#define COST(name, n, code) do { t0 = CVR; for (int i = 0; i < (n); i++) { __asm__ volatile("" ::: "memory"); code; } uint32_t d = (t0 - CVR) & 0xFFFFFFu; d = d * 40u / (n); if (!base) base = d; board_log("%-28s %6lu instructions\n", name, (unsigned long)(d - base)); } while (0)
static const rt_task_t none[] = { { servo_task, 20, 2, 0 } };
int main(void) {
    rt_start(none, 1, 25000000u); CSR = 0; RVR = 0xFFFFFFu; CVR = 0; CSR = 5u;   /* free-running, no interrupt */
    joints_t j = { .q = { 0.1f, 0.9f, -1.2f, -1.2f } }; joint_state_t st; vec3_t at = { 0.25f, 0.05f, 0.02f }; volatile float sink;
    joint_target_t target = { .pose = j };
    COST("empty loop", 1000, );
    COST("publish joint_target", 1000, joint_target_publish(&target));
    COST("read joint_target", 1000, joint_target_read(&target));
    COST("arm_fk", 200, sink = arm_fk(j.q).x);
    COST("arm_ik", 200, arm_ik(at, 0, &j));
    for (int i = 0; i < 100; i++) servo_task();                                  /* switched on: it finds its joints, and ignores older targets */
    target.pose = j; joint_target_publish(&target); COST("servo_task + simulated servos", 200, servo_task());
    COST("board_servo_write (sim only)", 200, board_servo_write(&j));
    pick_cmd_t c = { .id = 1, .at = at, .open_width = 0.05f, .force = 2.0f }; board_servo_read(&st); joint_state_publish(&st); pick_cmd_publish(&c);
    COST("pick_task", 40, pick_task());
    (void)sink; board_exit(); return 0;
}
