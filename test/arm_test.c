/* PC test of the arm's know-how against simulated servos. No ROS, no emulator: over a thousand picks in a few seconds. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "arm.h"
extern bool sim_stolen, sim_jammed, sim_invalid_force;
bool sim_holding(void);
static int bad;
static float sweep;                                            /* furthest the hand moved sideways while low, in the approach */
static float leap, lag;                                        /* a joint target's largest change in 10 ms, and largest lead over the real joint */
static void check(const char *name, bool ok) { printf("%s %s\n", ok ? "PASS" : "FAIL", name); bad += !ok; }

static void step(void) {                                       /* 10 ms, in the order the scheduler runs them */
    joint_target_t a, b;
    pick_status_t s0 = { 0 }, s1 = { 0 };
    joint_state_t now;
    bool had = joint_target_read(&a);
    pick_status_read(&s0);
    for (int i = 0; i < 10; i++) servo_task();
    pick_task();
    pick_status_read(&s1);
    if (!had || s0.id != s1.id || !joint_target_read(&b)) return;      /* a new job starts from where the arm really is */
    board_servo_read(&now);
    static vec3_t from;
    static uint32_t of;
    vec3_t hand = arm_fk(now.q);
    if (of != s1.id) { of = s1.id; from = hand; }
    if (s1.phase == PICK_APPROACH && hand.z < 0.08f) sweep = fmaxf(sweep, hypotf(hand.x - from.x, hand.y - from.y));
    for (int i = 0; i < 4; i++) { leap = fmaxf(leap, fabsf(b.pose.q[i] - a.pose.q[i])); lag = fmaxf(lag, fabsf(b.pose.q[i] - now.q[i])); }
}

/* Between independent fixtures, remove the virtual object and refresh feedback. */
static void unload(void) {
    sim_stolen = true;
    step();
    sim_stolen = false;
}

typedef enum { NOTHING, CANCEL, STEAL, JAM, INVALID_FORCE } trick_t;
static uint32_t id;
static pick_status_t pick(const char *object, vec3_t at, trick_t trick, pick_phase_t when) {
    pick_cmd_t job;
    pick_status_t st = { .phase = PICK_IDLE, .why = "refused" };
    if (!pick_plan(object, at, &job)) return st;
    job.id = ++id;
    pick_cmd_publish(&job);
    for (int i = 0; i < 7000; i++) {
        step();
        if (!pick_status_read(&st) || st.id != id) continue;
        if (st.phase >= PICK_DONE) return st;
        if (st.phase == when && trick == CANCEL) pick_cancel_publish(&id);
        if (st.phase == when && trick == STEAL) sim_stolen = true;
        if (st.phase == when && trick == INVALID_FORCE) sim_invalid_force = true;
        if (st.phase == when && trick == JAM) sim_jammed = true;
    }
    st.phase = PICK_IDLE; st.why = "never finished";
    return st;
}
static bool ended(pick_status_t st, pick_phase_t phase, const char *why) { return st.phase == phase && strcmp(st.why, why) == 0; }
static float rnd(float lo, float hi) { return lo + (hi - lo) * (float)rand() / (float)RAND_MAX; }

int main(void) {
    const vec3_t bolt = { 0.25f, 0.05f, 0.02f };
    joint_state_t before, after;

    check("missing sample prevents dispatch", !pick_ready());
    board_servo_read(&before);
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("power-up: the arm does not move", memcmp(&before, &after, sizeof before) == 0);

    pick_cmd_t candidate;
    check("empty hand permits dispatch", pick_ready());
    check("numeric IDs and unknown presets refused", !pick_plan("32", bolt, &candidate) &&
          !pick_plan("typo", bolt, &candidate) && !pick_plan("", bolt, &candidate));
    check("generic grip requires explicit selection", pick_plan("generic", bolt, &candidate) &&
          candidate.open_width == 0.060f && candidate.force == 3.0f);
    check("table plane bounds pick targets", !pick_plan("bolt", (vec3_t){0.25f, 0.05f, -0.01f}, &candidate) &&
          pick_plan("bolt", (vec3_t){0.25f, 0.05f, 0.0f}, &candidate));

    float worst = 0; int reached = 0; joints_t j;
    for (float x = -0.5f; x < 0.5f; x += 0.013f) for (float y = -0.5f; y < 0.5f; y += 0.013f) for (float z = -0.1f; z < 0.4f; z += 0.021f)
        if (arm_ik((vec3_t){ x, y, z }, 0, &j)) {
            vec3_t p = arm_fk(j.q);
            worst = fmaxf(worst, fmaxf(fabsf(p.x - x), fmaxf(fabsf(p.y - y), fabsf(p.z - z)))); reached++;
        }
    printf("     %d reachable points, worst position error %.4f mm\n", reached, worst * 1000.0f);
    check("forward and inverse kinematics agree", reached > 1000 && worst < 0.0001f);

    /* The target and its hover pose are reachable, but rising vertically
       from the starting radius would overextend the arm. */
    const vec3_t high = { 0.105f, 0.0f, 0.26f };
    check("unreachable vertical rise prevents a sideways approach",
          ended(pick("bolt", high, NOTHING, 0), PICK_FAILED, "path leaves the workspace"));
    board_servo_read(&before);
    for (int i = 0; i < 20; i++) step();
    board_servo_read(&after);
    check("blocked approach stays at the starting pose", memcmp(&before, &after, sizeof before) == 0);
    check("pick succeeds", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object") && sim_holding());
    check("load blocks admission", !pick_ready());
    check("task protects load even if admission is bypassed",
          ended(pick("cup", bolt, NOTHING, 0), PICK_FAILED, "gripper not empty or force unavailable"));
    for (int i = 0; i < 50; i++) step();
    check("rejected pick leaves load in place", sim_holding() && !pick_ready());
    unload();
    check("unloaded hand permits a new pick", pick_ready());
    check("empty spot", ended(pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NOTHING, 0), PICK_FAILED, "gripper closed on nothing"));
    sweep = 0;
    check("next pick rises first, then crosses", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object") && sweep < 0.005f);
    unload();
    static const char *const phase[] = { "", "approach", "descend", "grip", "lift" };
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) {
        char name[80];
        bool ok = ended(pick("bolt", bolt, CANCEL, p), PICK_CANCELED, "canceled");
        board_servo_read(&before);
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        for (int i = 0; i < 4; i++) ok = ok && fabsf(after.q[i] - before.q[i]) < 0.05f;
        snprintf(name, sizeof name, "cancel during %s: stops there%s", phase[p], p == PICK_LIFT ? ", still holding" : "");
        check(name, ok && (p != PICK_LIFT || (sim_holding() && !pick_ready())));
        unload();
    }
    check("object lost on the way up", ended(pick("bolt", bolt, STEAL, PICK_LIFT), PICK_FAILED, "object slipped")); sim_stolen = false;
    check("force loss aborts the lift", ended(pick("bolt", bolt, INVALID_FORCE, PICK_LIFT),
          PICK_FAILED, "invalid grip force") && !pick_ready());
    sim_invalid_force = false;
    unload();
    check("blocked joint", ended(pick("bolt", bolt, JAM, PICK_DESCEND), PICK_FAILED, "timed out")); sim_jammed = false;
    board_servo_read(&before);
    float travel = 0.0f;
    for (int i = 0; i < 500; i++) {
        servo_task();
        board_servo_read(&after);
        for (int j = 0; j < 4; j++) travel = fmaxf(travel, fabsf(after.q[j] - before.q[j]));
    }
    check("clearing a jam after timeout does not resume motion", travel < 1e-5f);
    check("works again after all that", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object"));

    unload();
    int n[3] = { 0 }; leap = lag = 0; srand(1);                /* anywhere to anywhere: every pick must end, no joint may leap */
    for (int i = 0; i < 1500; i++) {
        pick_status_t st = pick("cup", (vec3_t){ rnd(-0.45f, 0.45f), rnd(-0.45f, 0.45f), rnd(0.0f, 0.25f) }, NOTHING, 0);
        if (sim_holding()) unload();
        if (st.phase == PICK_IDLE && strcmp(st.why, "refused") != 0) bad++;
        n[st.phase == PICK_IDLE ? 0 : strcmp(st.why, "path leaves the workspace") == 0 ? 1 : 2]++;
    }
    printf("     random picks: %d refused, %d stopped at the edge of the workspace, %d carried out\n     joint targets: largest step %.3f rad in 10 ms, at most %.3f rad ahead of the arm\n", n[0], n[1], n[2], leap, lag);
    check("no joint ever leaps", leap < 0.12f && lag < 0.2f && n[2] > 200);
    printf(bad ? "%d FAILED\n" : "ALL PASSED\n", bad);
    return bad != 0;
}
