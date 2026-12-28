/* Simulated servos plus one 30 mm wide object, and an emergency stop at (0.20, 0.12, 0.06):
   a hand that touches it takes servo power away for 5 ms. test/acceptance.py goes there, test/arm_test.c leaves it out. */
#include "arm.h"
#include <math.h>
vec3_t sim_object = { 0.25f, 0.05f, 0.02f };                      /* where it stands */
bool sim_button = true;                                           /* the emergency stop is there */
/* faults, for test/arm_test.c */
bool sim_stolen, sim_jammed, sim_stuck_fingers;                   /* the object is taken away; the joints are blocked; the fingers are */
bool sim_invalid_force, sim_zero_force;                           /* the force reads NaN; it reads 0 whatever the hand holds */
bool sim_invalid_grip, sim_zero_grip;                             /* the opening reads NaN; it reads 0 */
bool sim_touched;                                                 /* somebody touches a finger */
bool sim_unpowered, sim_flaky;                                    /* the servos neither move nor answer; fourteen samples in sixty are bad */
unsigned sim_cut;                                                 /* right after the next sample, servo power fails for this many ms. 1: no sample is missing */
unsigned sim_reads;                                               /* counts the samples meanwhile */
int sim_dead_encoder;                                             /* this joint reads 0: 1 is the yaw, 4 the wrist, 5 all of them */
float sim_signal;                                                 /* ... or its angle times this, while it fails slowly. May be NaN, too */
bool sim_hanging;                                                 /* the driver repeats its last sample */
unsigned sim_silence, sim_empty;                                  /* this many samples are missing, although the servos have power; are all zero */
float sim_grip_speed = 1.0f;                                      /* the fingers move by at most this much per ms [m] */
float sim_droop[4];                                               /* each joint settles this far below its command, as under gravity */
float sim_slow = 1.0f;                                            /* the shoulder turns by at most this much per ms [rad] */
unsigned sim_commands;                                            /* how many commands the servos were sent ... */
float sim_gap, sim_step;                                          /* ... how far one was from its joint, and from the one before it, at most [rad] */
float sim_grip_step;                                              /* ... and the same for the opening [m] */
static joints_t last;                                             /* the newest command */
static bool valid, moved;                                         /* it still counts; the servos have moved in this ms */
static bool lost;                                                 /* servo power has failed since the controller last asked */
static joints_t pos = { .q = { 0.3f, 1.4f, -1.7f, -1.27f }, .grip = 0.01f };
static bool held, removed;
static float force;
bool sim_holding(void) { return held; }
void sim_push(int joint, float by) { *(joint < 4 ? &pos.q[joint] : &pos.grip) += by; }        /* 4: the fingers */
void sim_load(void) { pos.grip = 0.030f; held = true; force = 8.0f; }   /* start with the object in the hand */
static bool at(vec3_t t, float x, float y, float z, float by) { return fabsf(t.x - x) < by && fabsf(t.y - y) < by && fabsf(t.z - z) < by; }
/* 1 ms on the way to the newest command */
static void move(void) {
    static bool pressed;
    moved = true;
    for (int i = 0; i < 4 && !sim_jammed; i++) {
        float by = 0.05f * (last.q[i] - sim_droop[i] - pos.q[i]);
        pos.q[i] += i == 1 ? fmaxf(-sim_slow, fminf(sim_slow, by)) : by;
    }
    vec3_t t = arm_fk(pos.q);
    bool near = at(t, sim_object.x, sim_object.y, sim_object.z, 0.015f), press = at(t, 0.20f, 0.12f, 0.06f, 0.001f);
    if (sim_button && press && !pressed) sim_cut = 5;
    pressed = press;
    float want = pos.grip + fmaxf(-sim_grip_speed, fminf(sim_grip_speed, 0.05f * (last.grip - pos.grip)));
    if (sim_stolen) removed = true;
    else if (pos.grip > 0.030f) removed = false;  /* restock only after reopening */
    held = ((!removed && near) || held) && !sim_stolen && want <= 0.030f && last.grip < 0.030f;
    if (!sim_stuck_fingers) pos.grip = held ? 0.030f : want;
    force = held ? fminf(8.0f, force + 0.02f) : 0.0f;
}
void board_servo_write(const joints_t *c) {
    sim_commands++;
    if (lost) return;                                             /* the controller cannot know yet that this command is void */
    for (int i = 0; i < 4; i++) {
        float gap = fabsf(c->q[i] - pos.q[i]);
        if (!(gap <= sim_gap)) sim_gap = isnan(gap) ? INFINITY : gap;
        if (sim_commands > 1u) sim_step = fmaxf(sim_step, fabsf(c->q[i] - last.q[i]));
    }
    if (sim_commands) sim_grip_step = fmaxf(sim_grip_step, fabsf(c->grip - last.grip));
    if (!isfinite(c->grip)) sim_gap = INFINITY;
    last = *c;
    valid = true;
    if (!sim_unpowered) move();
}
bool board_servo_power_lost(void) {
    bool since = lost || sim_unpowered;
    lost = false;
    return since;
}
bool board_servo_read(joint_state_t *n) {
    static joint_state_t before;
    static unsigned dark;                                         /* this many more samples are missing after a cut */
    bool power = !sim_unpowered && !dark;
    if (dark) dark--;
    if (!power) { valid = false; lost = true; }                   /* with power back, they wait for a new command */
    else if (valid && !moved) move();                             /* no command came in the last ms */
    if (sim_cut) { dark = sim_cut - 1u; sim_cut = 0; valid = false; lost = true; }
    moved = false;
    memcpy(n->q, pos.q, sizeof n->q);
    n->grip = sim_invalid_grip ? NAN : sim_zero_grip ? 0.0f : pos.grip;
    n->grip_force = sim_invalid_force ? NAN : sim_zero_force ? 0.0f : sim_touched ? 1.0f : force;
    for (int i = 0; i < 4; i++) {
        if (sim_dead_encoder == 5) n->q[i] *= sim_signal;
        if (sim_dead_encoder == i + 1) n->q[i] = fabsf(n->q[i]) > 0.15f ? n->q[i] * sim_signal : 1.0f;   /* 1 where 0 is about right */
    }
    if (sim_hanging) *n = before;
    before = *n;
    unsigned nth = sim_flaky ? ++sim_reads % 60u : 0u;
    if (nth >= 2u && nth <= 13u) n->q[sim_reads / 60u % 4u] = 0.0f;   /* one wrong reply, which a slow servo bus repeats */
    if (nth == 14u) n->grip = NAN;                                /* the driver has not noticed this one either */
    if (sim_empty) { sim_empty--; memset(n, 0, sizeof *n); }
    if (sim_silence) { sim_silence--; return false; }
    return power && nth != 15u;
}
