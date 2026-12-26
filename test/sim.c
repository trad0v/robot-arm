/* Simulated servos plus one 30 mm wide object standing at (0.25, 0.05, 0.02). */
#include "arm.h"
#include <math.h>
bool sim_stolen, sim_jammed, sim_invalid_force;                   /* for test/arm_test.c: take the object away, block the joints */
static joints_t pos = { .q = { 0.3f, 1.4f, -1.7f, -1.27f }, .grip = 0.01f };
static bool held, removed;
static float force;
bool sim_holding(void) { return held; }
void board_servo_write(const joints_t *c) {
    for (int i = 0; i < 4 && !sim_jammed; i++) pos.q[i] += 0.05f * (c->q[i] - pos.q[i]);
    vec3_t t = arm_fk(pos.q);
    bool near = fabsf(t.x - 0.25f) < 0.015f && fabsf(t.y - 0.05f) < 0.015f && fabsf(t.z - 0.02f) < 0.015f;
    float want = pos.grip + 0.05f * (c->grip - pos.grip);
    if (sim_stolen) removed = true;
    else if (pos.grip > 0.030f) removed = false;  /* restock only after reopening */
    held = ((!removed && near) || held) && !sim_stolen && want <= 0.030f && c->grip < 0.030f;
    pos.grip = held ? 0.030f : want;
    force = held ? fminf(8.0f, force + 0.02f) : 0.0f;
}
void board_servo_read(joint_state_t *n) { memcpy(n->q, pos.q, sizeof n->q); n->grip = pos.grip; n->grip_force = sim_invalid_force ? NAN : force; }
