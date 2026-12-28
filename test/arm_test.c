/* PC test of the arm's know-how against simulated servos. No ROS, no emulator: over a thousand picks in a few seconds. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>
#include "arm.h"
extern bool sim_stolen, sim_jammed, sim_stuck_fingers, sim_invalid_force, sim_zero_force, sim_invalid_grip, sim_zero_grip, sim_unpowered, sim_flaky, sim_hanging, sim_touched, sim_button;
extern int sim_dead_encoder;
extern float sim_signal, sim_grip_speed;
extern unsigned sim_commands, sim_reads, sim_silence, sim_empty, sim_cut;
extern float sim_gap, sim_step, sim_droop[4];
bool sim_holding(void);
void sim_push(int joint, float by);
void sim_load(void);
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
    if (!had || s0.id != s1.id || !joint_target_read(&b) || b.mode == TARGET_HOLD) return;   /* a new job starts from where the arm really is */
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

typedef enum { NOTHING, CANCEL, STEAL, JAM, PUSH, INVALID_FORCE, POWER_CUT, DEAD_ENCODER, WRONG_REPLY, WRONG_AND_CUT, HANG, SILENCE, CUT, ZEROS, NO_OPENING, DEAD_OPENING, NEAR_COMMAND, NO_ANGLE, BLIND_CANCEL, BLIND_GOAL } trick_t;
static int which;                                              /* DEAD_ENCODER, WRONG_REPLY, WRONG_AND_CUT and NO_ANGLE: the joint, 1 to 4 */
static float off_by;                                           /* BLIND_GOAL: from the shoulder to the first target of the new job */
static bool limp;                                              /* WRONG_AND_CUT: no command until the angle is right again, and then the arm holds its pose */
static bool believed;                                          /* NEAR_COMMAND: servo_task has passed the wrong angle on */
static float falls;                                            /* DEAD_ENCODER: so fast its angle runs to 0 [rad per ms] */
static int offset, quiet;                                      /* SILENCE and CUT begin this many ms into a step, and last this many ms */
static int late;                                               /* CUT: pick_task is held up for this many ms */
static bool tapped;                                            /* BLIND_CANCEL: somebody taps the emergency stop as well */
static int later;                                              /* steps in the phase of the trick until the pick ended */
static uint32_t id;
static pick_status_t pick(const char *object, vec3_t at, trick_t trick, pick_phase_t when) {
    pick_cmd_t job;
    pick_status_t st = { .phase = PICK_IDLE, .why = "refused" };
    float pushed = 0.0f;
    int hung = 0;                                              /* steps since the trick began */
    if (!pick_plan(object, at, &job)) return st;
    job.id = ++id;
    pick_cmd_publish(&job);
    later = 0;
    for (int i = 0; i < 7000; i++) {
        step();
        if (!pick_status_read(&st) || st.id != id) continue;
        if (st.phase >= PICK_DONE) {
            if (trick == CANCEL) for (int k = 0; k < 5; k++) servo_task();               /* the opening is still wrong when the arm stops */
            sim_zero_grip = false;
            return st;
        }
        if (st.phase == when) later++;
        if (st.phase == when && trick == CANCEL) { sim_zero_grip = true; if (hung++ == 8) pick_cancel_publish(&id); }     /* 80 ms after the opening went wrong */
        if (trick == NO_OPENING) sim_zero_grip = st.phase == when && hung++ % 10 < 9;   /* 90 ms wrong, 10 ms right */
        if (st.phase == when && trick == DEAD_OPENING) { sim_zero_grip = true; if (hung++ % 6 == 0) sim_silence = 1; }   /* and some replies are lost */
        if (st.phase == when && trick == STEAL) sim_stolen = true;
        if (st.phase == when && trick == INVALID_FORCE) sim_invalid_force = true;
        if (st.phase == when && (trick == JAM || trick == PUSH)) sim_jammed = true;
        if (st.phase == when && trick == PUSH && pushed < 0.4f) { sim_push(1, 0.02f); pushed += 0.02f; }      /* 2 rad/s */
        if (st.phase == when && trick == POWER_CUT) sim_unpowered = true;
        if (st.phase == when && trick == PUSH) sim_dead_encoder = pushed > 0.4f && hung++ < 5;          /* and the yaw is wrong for 50 ms */
        joint_state_t good;
        if (st.phase == when && trick == DEAD_ENCODER && hung++ == 0 && joint_state_read(&good)) {
            sim_dead_encoder = which;
            sim_jammed = true;
            for (int k = 1; k <= 50; k++) {                    /* someone pushes another joint, and holds the arm there */
                sim_signal = fmaxf(0.0f, 1.0f - falls * (float)k / fabsf(good.q[which - 1]));
                sim_push(which % 4, 0.004f);
                servo_task();
            }
        }
        if (st.phase == when && (trick == WRONG_REPLY || trick == WRONG_AND_CUT) && hung++ == 10) {       /* in the middle of the motion */
            sim_dead_encoder = which;
            step(); step();
            if (trick == WRONG_AND_CUT) sim_cut = 15;          /* and in that time, servo power fails for a moment, and somebody pushes the next joint */
            else sim_silence = 5;                              /* or only some replies are lost */
            servo_task();
            for (int k = 0; k < (trick == WRONG_AND_CUT ? 14 : 4); k++) { if (trick == WRONG_AND_CUT) sim_push(which % 4, 0.007f); servo_task(); }
            unsigned sent = sim_commands;
            for (int k = 0; k < 4; k++) { if (trick == WRONG_AND_CUT) sim_push(which == 2 ? 2 : 1, -0.03f); step(); }       /* without commands, the arm falls */
            limp = sim_commands == sent;
            sim_dead_encoder = 0;
            sim_gap = 0.0f;
            servo_task();
            limp = limp && sim_commands == sent + 1 && sim_gap == 0.0f;
        }
        if (trick == HANG) sim_hanging = st.phase == when && hung++ / 10 == 3;           /* 0.1 s, in which the arm moves on */
        if (st.phase == when && trick == SILENCE && hung++ == 0) { for (int k = 0; k < offset; k++) servo_task(); sim_silence = quiet; }
        if (st.phase == when && trick == CUT && hung++ == (when == PICK_APPROACH ? 0 : 2 * offset)) {      /* an approach can be short */
            for (int k = 0; k < offset; k++) servo_task();
            sim_cut = quiet;
            servo_task();
            sim_gap = 0.0f;
            for (int k = 0; k < late; k++) servo_task();
        }
        if (st.phase == when && (trick == BLIND_CANCEL || trick == BLIND_GOAL) && hung++ == 0) {
            sim_dead_encoder = 1;
            sim_jammed = true;
            for (int k = 1; k <= 75; k++) {                    /* meanwhile somebody pushes the shoulder, and holds the arm there */
                sim_push(1, 0.004f);
                servo_task();
                if (k == 20) pick_cancel_publish(&id);
                if (k == 60 && tapped) sim_cut = 1;
                if (k == 61) sim_gap = 0.0f;
                if (k == 40 && trick == BLIND_GOAL) { pick_plan("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, &job); job.id = ++id; pick_cmd_publish(&job); }
                if (k % 10 == 0) pick_task();
            }
            sim_dead_encoder = 0;
            step();
            joint_target_t first;
            if (trick == BLIND_GOAL && joint_target_read(&first) && board_servo_read(&good)) { off_by = fabsf(first.pose.q[1] - good.q[1]); sim_jammed = false; }
        }
        if (st.phase == when && trick == ZEROS) sim_empty = 1000;
        if (st.phase == when && trick == NO_ANGLE) { sim_dead_encoder = which; sim_signal = NAN; }
        joint_state_t now;
        if (st.phase == when && trick == NEAR_COMMAND && hung == 0 && board_servo_read(&now) && fabsf(now.q[0]) < 0.1f) {
            hung = 1;
            sim_jammed = true;
            for (int k = 0; k < 15; k++) step();               /* the command goes on, and waits 0.1 rad ahead */
            sim_push(0, -0.09f);
            for (int k = 0; k < 5; k++) servo_task();          /* wrong for 5 ms: that is almost where the command is */
            joint_state_t told;
            believed = joint_state_read(&told) && fabsf(told.q[0] - now.q[0]) > 0.05f;
            sim_push(0, 0.09f);
            for (int k = 0; k < 15; k++) step();
            sim_jammed = false;
        }
    }
    st.phase = PICK_IDLE; st.why = "never finished";
    return st;
}
static bool ended(pick_status_t st, pick_phase_t phase, const char *why) { return st.phase == phase && strcmp(st.why, why) == 0; }
static float rnd(float lo, float hi) { return lo + (hi - lo) * (float)rand() / (float)RAND_MAX; }

int main(void) {
    const vec3_t bolt = { 0.25f, 0.05f, 0.02f };
    joint_state_t before, after;

    sim_button = false;
    fflush(stdout);
    if (fork() == 0) {                                         /* only a new process starts the controller afresh, as a reset does */
        sim_load();
        sim_push(0, -0.23f);                                   /* close to 0, which is what a bad sample says */
        sim_flaky = true;
        sim_invalid_force = true;                              /* the sensor needs a moment */
        for (int i = 0; i < 100; i++) step();
        sim_invalid_force = false;
        sim_reads = 1;                                         /* the next twelve samples are wrong */
        for (int i = 0; i < 100; i++) {
            sim_zero_force = i == 3;                           /* just when the arm starts */
            step();
        }
        _exit(sim_holding() && sim_gap < 0.05f ? 0 : 1);
    }
    int dropped = 1;
    wait(&dropped);
    check("reset with a loaded hand: still holding, no leap", dropped == 0);
    fflush(stdout);
    if (fork() == 0) {
        sim_zero_grip = true;
        for (int i = 0; i < 12; i++) { if (i % 6 == 0) sim_silence = 1; step(); }       /* a lost reply every 60 ms */
        _exit(sim_commands > 0 && sim_gap == 0.0f ? 0 : 1);    /* infinite if the gripper gets no real number */
    }
    int leapt = 1;
    wait(&leapt);
    check("reset with closed fingers, some replies are lost: ready after 0.1 s, no leap", leapt == 0);
    fflush(stdout);
    if (fork() == 0) {
        sim_push(4, -0.006f);                                  /* 4 mm are left */
        board_servo_read(&before);
        sim_zero_grip = true;
        for (int i = 0; i < 5; i++) step();
        sim_zero_grip = false;
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        _exit(sim_commands > 0 && fabsf(after.grip - before.grip) < 0.0001f ? 0 : 1);
    }
    int shut = 1;
    wait(&shut);
    check("reset with a slightly open hand whose first openings read 0: it stays open", shut == 0);
    fflush(stdout);
    if (fork() == 0) {
        sim_load();
        sim_zero_grip = true;
        for (int i = 0; i < 40; i++) step();
        sim_silence = 25;
        for (int i = 0; i < 100; i++) { sim_zero_grip = i < 2; step(); }
        _exit(sim_commands > 1000 && sim_holding() ? 0 : 1);
    }
    dropped = 1;
    wait(&dropped);
    check("reset with a loaded hand whose opening reads 0 until a power cut: still holding", dropped == 0);
    fflush(stdout);
    if (fork() == 0) {
        sim_load();
        servo_task();
        sim_unpowered = sim_zero_force = true;                 /* the power fails again at once, and somebody takes the object out */
        sim_push(4, 0.02f);
        for (int i = 0; i < 100; i++) step();
        sim_unpowered = false;
        board_servo_read(&before);
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        _exit(sim_commands > 0 && fabsf(after.grip - before.grip) < 0.0001f ? 0 : 1);
    }
    shut = 1;
    wait(&shut);
    check("reset with a loaded hand, a second power cut, and somebody takes the object out: the fingers stay apart", shut == 0);

    check("missing sample prevents dispatch", !pick_ready());
    sim_unpowered = true;
    for (int i = 0; i < 100; i++) step();
    check("power-up before the servos: no dispatch, no command", !pick_ready() && sim_commands == 0);
    sim_unpowered = false;
    sim_invalid_force = true;
    for (int i = 0; i < 100; i++) step();
    sim_invalid_force = false;
    sim_invalid_grip = true;
    for (int i = 0; i < 100; i++) step();
    check("power-up before the gripper's sensors: no dispatch, no command", !pick_ready() && sim_commands == 0);
    sim_invalid_grip = false;
    board_servo_read(&before);
    sim_empty = 3;                                             /* the driver answers before it has data */
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("power-up: the arm does not move", memcmp(&before, &after, sizeof before) == 0 && sim_commands > 0 && sim_gap == 0.0f);

    pick_cmd_t candidate;
    check("empty hand permits dispatch", pick_ready());
    check("numeric IDs and unknown presets refused", !pick_plan("32", bolt, &candidate) &&
          !pick_plan("typo", bolt, &candidate) && !pick_plan("", bolt, &candidate));
    check("generic grip requires explicit selection", pick_plan("generic", bolt, &candidate) &&
          candidate.open_width == 0.060f && candidate.force == 3.0f);
    check("table plane bounds pick targets", !pick_plan("bolt", (vec3_t){0.25f, 0.05f, -0.01f}, &candidate) &&
          pick_plan("bolt", (vec3_t){0.25f, 0.05f, 0.0f}, &candidate));

    float worst = 0, tilt = 0; int reached = 0; joints_t j;
    for (float x = -0.5f; x < 0.5f; x += 0.013f) for (float y = -0.5f; y < 0.5f; y += 0.013f) for (float z = -0.1f; z < 0.4f; z += 0.021f)
        if (arm_ik((vec3_t){ x, y, z }, 0, &j)) {
            vec3_t p = arm_fk(j.q);
            worst = fmaxf(worst, fmaxf(fabsf(p.x - x), fmaxf(fabsf(p.y - y), fabsf(p.z - z)))); reached++;
            tilt = fmaxf(tilt, fabsf(j.q[1] + j.q[2] + j.q[3] + 1.5707963f));
        }
    printf("     %d reachable points, worst position error %.4f mm\n", reached, worst * 1000.0f);
    check("forward and inverse kinematics agree", reached > 1000 && worst < 0.0001f);
    check("the tool points straight down", tilt < 0.0001f);

    /* The target and its hover pose are reachable, but rising vertically
       from the starting radius would overextend the arm. */
    const vec3_t high = { 0.105f, 0.0f, 0.26f };
    check("unreachable vertical rise prevents a sideways approach",
          ended(pick("bolt", high, NOTHING, 0), PICK_FAILED, "path leaves the workspace"));
    board_servo_read(&before);
    for (int i = 0; i < 20; i++) step();
    board_servo_read(&after);
    check("blocked approach stays at the starting pose", memcmp(&before, &after, sizeof before) == 0);
    sim_step = 0.0f;
    check("pick succeeds", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object") && sim_holding());
    check("no joint is sent faster than 2 rad/s", sim_step > 0.0f && sim_step < 0.0021f);
    check("load blocks admission", !pick_ready());
    check("task protects load even if admission is bypassed",
          ended(pick("cup", bolt, NOTHING, 0), PICK_FAILED, "gripper not empty or force unavailable"));
    for (int i = 0; i < 50; i++) step();
    check("rejected pick leaves load in place", sim_holding() && !pick_ready());
    unload();
    check("unloaded hand permits a new pick", pick_ready());
    check("empty spot", ended(pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NOTHING, 0), PICK_FAILED, "gripper closed on nothing"));
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("and the fingers stop pressing on each other", after.grip > 0.0004f);        /* pressing would bring them to 0 */
    sweep = 0;
    check("next pick rises first, then crosses", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object") && sweep < 0.005f);
    unload();
    static const char *const phase[] = { "", "approach", "descend", "grip", "lift" };
    pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NOTHING, 0); /* closes the fingers, so that the next pick begins by opening them */
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) {
        char name[80];
        bool ok = ended(pick("bolt", bolt, CANCEL, p), PICK_CANCELED, "canceled");
        board_servo_read(&before);
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        for (int i = 0; i < 4; i++) ok = ok && fabsf(after.q[i] - before.q[i]) < 0.05f;
        /* opening fingers turn back by 3 mm at most: by so much a guess stays below the command */
        ok = ok && fabsf(after.grip - before.grip) < 0.005f && (p == PICK_GRIP || after.grip > before.grip - (p == PICK_APPROACH ? 0.0031f : 0.0005f));
        snprintf(name, sizeof name, "cancel during %s, while the opening reads 0: stops there%s", phase[p], p == PICK_LIFT ? ", still holding" : "");
        check(name, ok && (p != PICK_LIFT || (sim_holding() && !pick_ready())));
        if (p == PICK_LIFT) {
            sim_zero_force = true; servo_task(); sim_zero_force = false;
            for (int i = 0; i < 100; i++) step();
            ok = sim_holding();
            sim_zero_force = true; sim_silence = 25;
            for (int i = 0; i < 10; i++) step();
            sim_zero_force = false;
            for (int i = 0; i < 100; i++) step();
            check("zero force samples after that, also after 25 ms without an answer: still holding", ok && sim_holding());
            for (int cuts = 1; cuts <= 2; cuts++) {
                sim_zero_grip = true;
                for (int i = 0; i < 20 * cuts; i++) { if (i == 20) sim_silence = 25; sim_zero_force = i % 20 > 14; step(); }   /* the last 50 ms, the force too */
                sim_zero_grip = sim_zero_force = false;
                sim_silence = 25;
                for (int i = 0; i < 100; i++) step();
                ok = ok && sim_holding();
            }
            check("the opening reads 0 for 0.2 s, and is right again after one or two power cuts: still holding", ok);
            unload();
            for (int slow = 0; slow < 2; slow++) {
                sim_grip_speed = slow ? 0.00025f : 1.0f;       /* 80 mm in 0.32 s */
                unload();
                pick("cup", bolt, DEAD_OPENING, PICK_GRIP);    /* "gripper closed on nothing", but then there is something */
                sim_zero_grip = true;
                for (int i = 0; i < 50; i++) step();
                sim_zero_grip = false;
                sim_silence = 25;
                for (int i = 0; i < 100; i++) step();
                ok = ok && sim_holding();
            }
            sim_grip_speed = 1.0f;
            check("it reads 0 from the moment the fingers begin to close, until a power cut: they hold what they have met", ok);
        }
        unload();
    }
    check("object lost on the way up", ended(pick("bolt", bolt, STEAL, PICK_LIFT), PICK_FAILED, "object slipped")); sim_stolen = false;
    check("force loss aborts the lift", ended(pick("bolt", bolt, INVALID_FORCE, PICK_LIFT),
          PICK_FAILED, "invalid grip force") && !pick_ready());
    sim_invalid_force = false;
    unload();
    for (trick_t t = JAM; t <= PUSH; t++) {
        check(t == JAM ? "blocked joint" : "arm pushed away and held there", ended(pick("bolt", bolt, t, PICK_DESCEND), PICK_FAILED, "timed out"));
        step();
        sim_jammed = false;
        board_servo_read(&before);
        float travel = 0.0f;
        for (int i = 0; i < 500; i++) {
            servo_task();
            board_servo_read(&after);
            for (int j = 0; j < 4; j++) travel = fmaxf(travel, fabsf(after.q[j] - before.q[j]));
        }
        check(t == JAM ? "clearing a jam after timeout does not resume motion" : "and let go after the timeout: it does not spring back", travel < 1e-5f);
    }
    check("works again after all that", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object"));
    unload();
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) {   /* an emergency stop cuts servo power, and the arm sags */
        char name[100];
        bool ok = ended(pick("bolt", bolt, POWER_CUT, p), PICK_FAILED, "joint feedback lost") && !pick_ready();
        sim_commands = 0;
        for (int i = 0; i < 100; i++) step();
        ok = ok && sim_commands == 0;
        sim_push(1, -0.2f);
        sim_gap = 0.0f;
        sim_unpowered = false;
        sim_invalid_force = sim_zero_grip = p == PICK_LIFT;    /* the worst case: loaded, and the arm cannot tell */
        board_servo_read(&before);
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        /* The first of 1000 answers is a jump, and 20 without one have to follow. In the lift, an opening of 0 has to last for 100. */
        ok = ok && sim_commands == (p == PICK_LIFT ? 901 : 980) && sim_gap == 0.0f && memcmp(before.q, after.q, sizeof before.q) == 0;
        snprintf(name, sizeof name, "servo power cut during %s: ends the pick, no leap when it returns%s", phase[p], p == PICK_LIFT ? ", still holding" : "");
        check(name, ok && (p != PICK_LIFT || sim_holding()));
        sim_invalid_force = sim_zero_grip = false;
        unload();
    }
    pick("cup", bolt, POWER_CUT, PICK_DESCEND);                /* the last command to the gripper was "open" */
    board_servo_read(&before);
    sim_touched = sim_zero_grip = true;
    for (int i = 0; i < 18; i++) { sim_unpowered = i / 6 == 1; step(); }                /* 60 ms with power, 60 without, 60 with */
    sim_zero_grip = false;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("servo power returns twice, the first openings read 0, and somebody touches the open hand: it stays open", after.grip > before.grip - 0.0001f);
    sim_touched = false;
    sim_zero_grip = true;
    for (int i = 0; i < 20; i++) step();                       /* so long that it counts */
    sim_silence = 25;
    for (int i = 0; i < 5; i++) step();
    sim_zero_grip = false;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("and the same if the opening read 0 before the power cut, too", after.grip > before.grip - 0.0001f);
    bool stay = true, told = true;
    for (int k = 0; k < 8; k++) {
        static const struct { float opening; int start; float end; } moved[] = {      /* by hand; ms until the first command; where it ends */
            { 0.040f, 20, 0.040f }, { 0.0005f, 100, 0.0005f },                        /* an opening of almost 0 has to last */
            { 0.030f, 51, 0.030f }, { 0.0005f, 100, 0.0005f },                        /* this 30 mm reads 0 at first */
            { 0.0045f, 20, 0.0005f }, { 0.0065f, 20, 0.0065f },                       /* a closed hand, opened by 4 and by 6 mm */
            { 0.0105f, 20, 0.0065f }, { 0.003f, 20, 0.003f }                          /* an open one, opened by 4 mm and closed */
        };
        float end = moved[k].end;
        sim_unpowered = true;
        for (int i = 0; i < 10; i++) step();
        board_servo_read(&before);
        sim_push(4, moved[k].opening - before.grip);
        sim_unpowered = false;
        sim_commands = 0;
        for (int i = 1; i <= moved[k].start; i++) {
            stay = stay && sim_commands == 0;
            sim_zero_grip = k == 2 && i <= 50;
            servo_task();
        }
        stay = stay && sim_commands == 1;
        for (int i = 0; i < 100; i++) step();
        sim_zero_grip = true;
        for (int i = 1; i <= 150; i++) {
            servo_task();
            told = told && joint_state_read(&after) && fabsf(after.grip - (i < 100 && end > 0.002f ? end : 0.0f)) < 0.0001f;
        }
        sim_zero_grip = false;
        for (int i = 0; i < 10; i++) step();
        board_servo_read(&after);
        stay = stay && fabsf(after.grip - end) < 0.0001f;
    }
    check("and without power somebody moved the fingers: they stay there. Only if they are up to 5 mm further apart, they go back", stay);
    check("an opening of more than 2 mm that leaps to 0: the last one counts for 0.1 s, then the 0", told);
    for (int k = 0; k < 3; k++) {
        static const float by_hand[] = { 0.060f, 0.0f, 0.030f };                      /* opened, pressed shut, and soon opened again */
        sim_unpowered = true;
        for (int i = 0; i < 10; i++) step();
        board_servo_read(&before);
        sim_push(4, by_hand[k] - before.grip);
        sim_unpowered = false;
        for (int i = 0; i < (k == 1 ? 13 : 100); i++) step();
    }
    board_servo_read(&after);
    check("without power, somebody presses an open hand shut, and opens it at the next power cut: it stays open", fabsf(after.grip - 0.030f) < 0.0001f);
    int survived = 0, noticed = 0, stood = 0;
    for (int k = 0; k < 5; k++) {
        which = k < 4 ? k + 1 : 3;
        falls = k < 4 ? 9.0f : 0.02f;                          /* behind a filter, an angle does not leap to 0 */
        sim_cut = 1;                                           /* a short cut long before that makes no difference */
        for (int i = 0; i < 10; i++) step();
        sim_step = 0.0f;
        survived += ended(pick("bolt", bolt, WRONG_REPLY, PICK_DESCEND), PICK_DONE, "holding object") && sim_step < 0.0021f;
        unload();
        stood += ended(pick("bolt", bolt, WRONG_AND_CUT, PICK_DESCEND), PICK_FAILED, "joint feedback lost");
        for (int i = 0; i < 20; i++) step();
        stood += limp && pick_ready() && ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object");
        unload();
        fflush(stdout);
        if (fork() == 0) {                                     /* the controller stops for good, so every joint gets a process of its own */
            sim_gap = 0.0f;
            bool ok = ended(pick("bolt", bolt, DEAD_ENCODER, PICK_DESCEND), PICK_FAILED, "joint feedback lost") && later < 8;
            sim_dead_encoder = 0; board_servo_read(&before); sim_dead_encoder = which;
            sim_jammed = false;
            sim_commands = 0;
            for (int i = 0; i < 100; i++) { sim_silence = 1; step(); }                  /* a lost reply now and then */
            ok = ok && sim_commands == 900 && sim_gap < 0.25f && !pick_ready();
            sim_dead_encoder = 0; board_servo_read(&after); sim_dead_encoder = which;
            for (int i = 0; i < 4; i++) ok = ok && fabsf(after.q[i] - before.q[i]) < (k < 4 ? 0.001f : 0.02f);   /* it was believed for a moment */
            sim_dead_encoder = 0;                              /* a loose contact: right again for a while */
            for (int i = 0; i < 100; i++) step();
            ok = ok && !pick_ready();
            sim_dead_encoder = which;
            if (k % 3 == 1) sim_cut = 1;                       /* emergency stop, short or long, or only no answer for a while */
            else if (k % 3 == 2) sim_silence = 25;
            else sim_unpowered = true;
            for (int i = 0; i < 100; i++) step();
            sim_unpowered = false;
            sim_commands = 0;
            for (int i = 0; i < 100; i++) step();
            sim_dead_encoder = 0;
            for (int i = 0; i < 100; i++) step();
            _exit(ok && sim_commands == 0 && !pick_ready() ? 0 : 1);
        }
        int status = 1;
        wait(&status);
        noticed += status == 0;
    }
    check("a joint reads wrong for 65 ms during descend, and 5 replies are missing: the pick goes on", survived == 5);
    check("the same, but servo power is gone for 15 ms, and somebody pushes another joint: ends the pick, no command until the angle is right again, and then the arm holds the pose it is in", stood == 10);
    check("an encoder dies during descend, at once or at 20 rad/s: ends the pick after 0.1 s, the arm lets go, no leap, and no command after an emergency stop or 25 ms without an answer", noticed == 5);
    bool undisturbed = true;
    for (float share = 0.002f; share < 0.05f; share *= 1.2f) {
        sim_dead_encoder = 5;
        sim_signal = 1.0f;
        for (int i = 0; i < 80; i++) { sim_signal *= 1.0f - share; servo_task(); }
        sim_dead_encoder = 0;
        for (int i = 0; i < 20; i++) step();
        undisturbed = undisturbed && pick_ready();
    }
    check("the supply of the encoders fails for 80 ms, and all angles sink by 0.2 to 5 % per ms: the arm goes on", undisturbed);
    int astray = 0;
    for (float share = 0.003f; share < 0.05f; share *= 1.2f) {
        fflush(stdout);
        if (fork() == 0) {
            board_servo_read(&before);
            sim_dead_encoder = 5;
            sim_signal = 1.0f;
            for (int i = 0; i < 1000; i++) { sim_signal *= 1.0f - share; servo_task(); }
            sim_dead_encoder = 0;
            board_servo_read(&after);
            bool ok = true;
            for (int i = 0; i < 4; i++) ok = ok && fabsf(after.q[i] - before.q[i]) < 0.21f;
            _exit(ok ? 0 : 1);
        }
        int status = 1;
        wait(&status);
        astray += status != 0;
    }
    check("the same, but it fails for good: no joint turns by more than 0.2 rad", astray == 0);
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) {
        char name[160];
        pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NOTHING, 0);                    /* start from somewhere else */
        bool ok = ended(pick("bolt", bolt, BLIND_CANCEL, p), PICK_CANCELED, "canceled");
        board_servo_read(&before);
        sim_jammed = false;
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        for (int i = 0; i < 4; i++) ok = ok && fabsf(after.q[i] - before.q[i]) < 1e-5f;
        snprintf(name, sizeof name, "cancel during %s, while the yaw reads wrong and somebody pushes the shoulder away: it does not spring back%s", phase[p], p == PICK_LIFT ? ", still holding" : "");
        check(name, ok && (p != PICK_LIFT || sim_holding()));
        unload();
    }
    tapped = true;
    bool voided = ended(pick("bolt", bolt, BLIND_CANCEL, PICK_DESCEND), PICK_CANCELED, "canceled") && sim_gap == 0.0f;
    tapped = sim_jammed = false;
    for (int i = 0; i < 10; i++) step();
    check("the same, and somebody taps the emergency stop as well: the old command does not come back", voided && pick_ready());
    check("the same, and a new goal comes before the yaw is right again: it begins where the arm is now",
          ended(pick("bolt", bolt, BLIND_GOAL, PICK_DESCEND), PICK_FAILED, "gripper closed on nothing") && off_by < 0.03f);
    pick("bolt", bolt, CANCEL, PICK_DESCEND);
    for (int i = 0; i < 100; i++) step();
    sim_zero_grip = false;
    joint_target_t halt = { .mode = TARGET_HOLD }, later_on = { .mode = TARGET_TRACK };
    for (int tap = 0; tap < 2; tap++) {                        /* the second time, somebody taps the emergency stop as well */
        board_servo_read(&before);
        memcpy(later_on.pose.q, before.q, sizeof before.q);
        later_on.pose.grip = before.grip;
        sim_dead_encoder = 1;
        sim_jammed = true;
        for (int k = 1; k <= 75; k++) {
            sim_push(1, 0.004f);
            servo_task();
            if (k == 20) joint_target_publish(&halt);
            if (k == 40) joint_target_publish(&later_on);
            if (k == 60 && tap) sim_cut = 1;
        }
        sim_dead_encoder = 0;
        servo_task();
        sim_jammed = false;
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        check(tap ? "and so it does after a tap on the emergency stop" : "a stop counts even if a newer target comes before the joints can be trusted again",
              fabsf(after.q[1] - before.q[1] - 0.3f) < 0.001f);
    }
    for (quiet = 1; quiet <= 5; quiet += 4) {
        int over = 0;
        for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) for (offset = 0; offset < 10; offset++) {
            bool ok = ended(pick("bolt", bolt, CUT, p), PICK_FAILED, "joint feedback lost");
            board_servo_read(&before);
            for (int i = 0; i < 100; i++) step();
            board_servo_read(&after);
            over += ok && sim_gap == 0.0f && memcmp(before.q, after.q, sizeof before.q) == 0 && (p != PICK_LIFT || sim_holding());
            unload();
        }
        sim_cut = quiet;                                       /* before the first step of the pick */
        over += ended(pick("bolt", bolt, NOTHING, 0), PICK_FAILED, "joint feedback lost");
        for (int i = 0; i < 10; i++) step();
        sim_cut = quiet;                                       /* while pick_task is working out a target */
        for (int i = 0; i <= quiet; i++) servo_task();
        board_servo_read(&before);
        joint_target_publish(&later_on);
        for (int i = 0; i < 100; i++) step();
        board_servo_read(&after);
        over += memcmp(before.q, after.q, sizeof before.q) == 0;
        check(quiet == 1 ? "an emergency stop shorter than 1 ms, so that no reply is missing: ends the pick whenever it comes, the arm stays, and a load too"
                         : "the same for 5 ms", over == 42);
    }
    late = 45;
    quiet = 1;
    offset = 0;
    check("the same, and pick_task hears of it only 55 ms later: the pick ends, too", ended(pick("bolt", bolt, CUT, PICK_DESCEND), PICK_FAILED, "joint feedback lost") && sim_gap == 0.0f);
    late = 0;
    for (int i = 0; i < 10; i++) step();
    int swung = 0;
    for (int i = 0; i < 16; i++) {                             /* each joint there and back, twice, and cuts of two lengths */
        sim_jammed = true;
        for (int k = 0; k < 150; k++) { sim_push(i / 4, i % 2 ? -0.004f : 0.004f); servo_task(); }        /* 0.6 rad away from its command */
        board_servo_read(&before);
        sim_dead_encoder = i / 4 + 1;
        sim_signal = i % 2 ? 0.0f : 1.0f - 0.3f / before.q[i / 4];                   /* 0, or half-way between the joint and its command */
        sim_cut = i % 4 < 2 ? 1 : 19;
        servo_task();
        sim_jammed = false;                                    /* let go */
        unsigned sent = sim_commands;
        for (int k = 0; k < 80; k++) { if (k == 40) sim_silence = 3; servo_task(); }
        swung += sim_commands != sent;
        sim_dead_encoder = 0;
        board_servo_read(&before);
        for (int k = 0; k < 10; k++) step();
        board_servo_read(&after);
        swung += memcmp(before.q, after.q, sizeof before.q) != 0;
        sim_gap = 0.0f;
        servo_task();
        swung += sim_gap != 0.0f || !pick_ready();
    }
    check("somebody has pushed a joint 0.6 rad away, taps the emergency stop and lets go, and just then this joint reads wrong for 80 ms: it does not swing back", swung == 0);
    sim_signal = 0.0f;
    int let_go = 0;
    sim_jammed = true;
    for (int i = 0; i < 16; i++) {                             /* each joint there and back, twice: the second time, the next encoder is wrong for 40 ms */
        for (int k = 0; k < 79; k++) {
            if (k % 60 == 0) sim_cut = 19;
            sim_dead_encoder = i % 4 > 1 && k < 40 ? (i / 4 + 1) % 4 + 1 : 0;
            servo_task();
            if (k == 60) sim_gap = 0.0f;
            sim_push(i / 4, i % 2 ? -0.0045f : 0.0045f);
        }
        servo_task();
        let_go += sim_gap == 0.0f;
        for (int k = 0; k < 8; k++) step();
        let_go += pick_ready();
    }
    sim_jammed = false;
    check("somebody pushes a joint at 4.5 rad/s, and hits the emergency stop for 19 ms at the beginning and at the end: the arm holds the pose it is in", let_go == 32);
    int gave_in = 0, went_on = 0;
    quiet = 5;
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) for (offset = 0; offset < 10; offset++) {
        went_on += ended(pick("bolt", bolt, SILENCE, p), PICK_DONE, "holding object");
        unload();
    }
    check("no answer for 5 ms, although the servos have power: the pick goes on, whatever its phase", went_on == 40);
    went_on = 0;
    for (offset = 0; offset < 10; offset++) {
        quiet = 25;
        gave_in += ended(pick("bolt", bolt, SILENCE, PICK_DESCEND), PICK_FAILED, "joint feedback lost");
        for (int i = 0; i < 10; i++) step();
        quiet = 15;
        went_on += ended(pick("bolt", bolt, SILENCE, PICK_DESCEND), PICK_DONE, "holding object");
        unload();
    }
    check("no answer for 25 ms: always ends the pick, whenever it begins", gave_in == 10);
    joint_state_t back, off_path;
    sim_jammed = true;
    for (int k = 0; k < 40; k++) { sim_push(1, 0.004f); servo_task(); }
    sim_jammed = false;                                        /* the shoulder moves back, faster than in any pick */
    sim_silence = 15;
    for (int k = 0; k < 16; k++) servo_task();
    joint_state_read(&back); board_servo_read(&after);
    for (int i = 0; i < 100; i++) step();
    joint_state_read(&before);
    sim_silence = 15;
    for (int k = 0; k < 15; k++) servo_task();
    sim_push(1, 0.1f);
    servo_task();
    sim_push(1, -0.1f);
    joint_state_read(&off_path);
    check("no answer for 15 ms: a joint may be as far on its way as it can turn in that time, but not beyond its command",
          fabsf(back.q[1] - after.q[1]) < 0.01f && fabsf(back.q[1] - before.q[1]) > 0.05f && fabsf(off_path.q[1] - before.q[1]) < 0.001f);
    check("no answer for 15 ms: the pick goes on", went_on == 10);
    bool on = true;
    for (pick_phase_t p = PICK_APPROACH; p <= PICK_LIFT; p++) { on = on && ended(pick("bolt", bolt, NO_OPENING, p), PICK_DONE, "holding object"); unload(); }
    check("the opening reads 0 for 90 ms, again and again: the pick goes on, whatever its phase", on);
    check("it reads 0 for good: that counts, and the pick does not go on", ended(pick("bolt", bolt, DEAD_OPENING, PICK_APPROACH), PICK_FAILED, "timed out"));
    pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, DEAD_OPENING, PICK_DESCEND);
    sim_zero_grip = true;
    for (int i = 0; i < 100; i++) step();
    sim_unpowered = true;
    sim_zero_grip = false;                                     /* a new start repairs the sensor */
    for (int i = 0; i < 10; i++) step();
    board_servo_read(&before);
    sim_push(4, 0.020f);
    sim_unpowered = false;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("such a 0 closes an open hand. If somebody opens it later, without power, it stays open", before.grip < 0.001f && fabsf(after.grip - before.grip - 0.020f) < 0.0001f);
    fflush(stdout);
    if (fork() == 0) {                                         /* the sensors die: every value reads 0, the opening too */
        bool ok = ended(pick("cup", bolt, ZEROS, PICK_DESCEND), PICK_FAILED, "joint feedback lost");
        for (int i = 0; i < 10; i++) step();
        sim_empty = 0;
        board_servo_read(&after);
        _exit(ok && after.grip > 0.078f ? 0 : 1);
    }
    int closed = 1;
    wait(&closed);
    check("every value reads 0 during descend: ends the pick, and the open hand stays open", closed == 0);
    sim_stuck_fingers = true;
    bool above = true;
    for (int k = 0; k < 2; k++) {
        above = above && ended(pick("cup", bolt, NO_OPENING, PICK_APPROACH), PICK_FAILED, "timed out") && later > 1400;
        board_servo_read(&before);
        sim_push(4, 0.062f - before.grip);                     /* and again, if they are almost open */
    }
    check("the fingers are blocked, and the opening reads 0 again and again: the hand stays above the object", above);
    bool blocked = ended(pick("cup", bolt, NOTHING, 0), PICK_FAILED, "timed out");
    step();
    board_servo_read(&before);
    sim_stuck_fingers = false;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("fingers blocked while opening: gives up, and they do not spring open later", blocked && fabsf(after.grip - before.grip) < 0.0001f);
    check("for 5 ms, a wrong angle between a blocked joint and its command: not believed, and the pick goes on",
          ended(pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NEAR_COMMAND, PICK_APPROACH), PICK_FAILED, "gripper closed on nothing") && !believed);
    /* from there it is a long way */
    check("old samples for 0.1 s on the way do not disturb a pick", ended(pick("bolt", bolt, HANG, PICK_APPROACH), PICK_DONE, "holding object"));
    unload();
    bool no_angle = ended(pick("bolt", bolt, NO_ANGLE, PICK_DESCEND), PICK_FAILED, "joint feedback lost");
    sim_gap = 0.0f;
    for (int i = 0; i < 20; i++) step();
    sim_dead_encoder = 0;
    sim_signal = 0.0f;
    for (int i = 0; i < 10; i++) step();
    check("a joint reads NaN for 0.2 s: ends the pick, the arm stays, and the next pick works",
          no_angle && sim_gap < 0.02f && ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object"));
    unload();
    sim_droop[1] = 0.02f;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&before);
    bool refused = true;
    for (int i = 0; i < 5; i++) refused = refused && ended(pick("bolt", high, NOTHING, 0), PICK_FAILED, "path leaves the workspace");
    board_servo_read(&after);
    check("goals that fail before the first move do not make a loaded arm sink", refused && fabsf(after.q[1] - before.q[1]) < 0.001f);
    sim_droop[1] = 0.0f;
    sim_droop[3] = 0.06f;                                      /* 3.4 degrees, which puts the fingertips 5 mm beside the object */
    check("a sagging wrist does not count as arrived", ended(pick("bolt", bolt, NOTHING, 0), PICK_FAILED, "timed out"));
    sim_droop[3] = 0.0f;
    unload();
    static const float forward[4] = { 0.0f, 1.2f, -1.2f, 0.0f };   /* put down with the hand stretched forward: the wrist has far to turn */
    sim_unpowered = true;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&before);
    for (int i = 0; i < 4; i++) sim_push(i, forward[i] - before.q[i]);
    sim_unpowered = false;
    for (int i = 0; i < 100; i++) step();
    sim_jammed = true; sim_gap = 0.0f;
    bool stuck = ended(pick("bolt", bolt, NOTHING, 0), PICK_FAILED, "timed out");
    step();
    board_servo_read(&before);
    sim_jammed = false;
    for (int i = 0; i < 100; i++) step();
    board_servo_read(&after);
    check("switched on with the hand stretched forward, joints blocked: no command runs far ahead",
          stuck && sim_gap < 0.21f && fabsf(after.q[3] - before.q[3]) < 0.001f);
    check("and free again: the pick works", ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object"));
    unload();
    board_servo_read(&before);
    joint_target_t beyond = { .pose.grip = before.grip, .mode = TARGET_TRACK };
    memcpy(beyond.pose.q, before.q, sizeof before.q);
    beyond.pose.q[0] += 1.0f;
    sim_jammed = true;
    for (int i = 0; i < 20; i++) { sim_push(0, 0.02f); step(); }
    joint_target_publish(&beyond);
    for (int i = 0; i < 100; i++) step();
    sim_jammed = false;
    for (int i = 0; i < 10; i++) step();
    board_servo_read(&after);
    check("somebody holds the resting arm 0.4 rad away while it is told to go beyond that, and lets go: it goes on, not back",
          after.q[0] > before.q[0] + 0.4f);
    sim_flaky = true;
    bool fine = true;
    for (int i = 0; i < 10; i++) {                             /* on the way, the true yaw angle passes the wrong one */
        fine = fine && ended(pick("cup", (vec3_t){ 0.20f, -0.10f, 0.03f }, NOTHING, 0), PICK_FAILED, "gripper closed on nothing") &&
               ended(pick("bolt", bolt, NOTHING, 0), PICK_DONE, "holding object");
        unload();
    }
    check("a bad sample now and then does not disturb a pick", fine);
    float leapt_by = 0.0f;
    for (unsigned i = 0; i < 60; i++) {
        sim_flaky = false;
        sim_jammed = true;
        sim_push(1, 0.3f);                                     /* until the power fails, an angle has been wrong for 40 ms */
        for (int k = 0; k < 4; k++) step();
        sim_push(1, -0.3f);
        sim_jammed = false;
        sim_flaky = sim_unpowered = true;
        sim_gap = 0.0f;
        for (int k = 0; k < 100; k++) step();
        if (i == 0) sim_push(4, 0.02f);                        /* with closed fingers the start takes longer */
        sim_push(0, i == 0 ? 0.07f - atan2f(bolt.y, bolt.x) : i % 2u ? -0.14f : 0.14f);   /* the wrong angle lies between the old pose and the new one */
        sim_unpowered = false;
        sim_reads = 180u + i;                                  /* each of the sixty samples is the first one once. In the next sixty the yaw is wrong */
        for (int k = 0; k < 10; k++) step();
        leapt_by = fmaxf(leapt_by, sim_gap);
    }
    sim_flaky = false;
    for (int k = 0; k < 10; k++) step();
    check("servo power returns, and some of the first samples are wrong: no leap", leapt_by < 0.05f && pick_ready());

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
