#include "arm.h"
#include <math.h>

TOPIC_STORAGE(pick_cmd); TOPIC_STORAGE(pick_cancel); TOPIC_STORAGE(pick_status);
TOPIC_STORAGE(joint_target); TOPIC_STORAGE(joint_state); TOPIC_STORAGE(joint_command); TOPIC_STORAGE(grip_fault);

/* ---- kinematics: yaw + 2-link + wrist, tool pointing straight down. The numbers of your own arm go into MY_ARM in the Makefile. ---- */
#if !defined BASE_H && !defined L1 && !defined L2 && !defined TOOL     /* the example arm. For another one, give all four and SPEED */
#define BASE_H 0.10f                                           /* shoulder axis above the table, metres */
#define L1     0.20f                                           /* shoulder to elbow */
#define L2     0.18f                                           /* elbow to wrist */
#define TOOL   0.08f                                           /* wrist to fingertips */
#ifndef SPEED
#define SPEED  1.0f                                            /* 1: joints up to 2 rad/s, and the hand is sent at up to 0.3 m/s; 0.25 is a quarter of that */
#endif
#endif
_Static_assert(SPEED > 0 && SPEED <= 1, "SPEED is a part of the full speed: above 0, at most 1");
/* Where a small step of the hand would make a joint leap: */
#ifndef R_MIN
#define R_MIN   0.08f                                          /* above the base axis, yaw would have to spin */
#endif
#define YAW_MAX 2.6f                                           /* behind the base, +180 and -180 degrees are a full turn apart */
#define BEND    0.95f                                          /* cosine of the elbow: fully stretched or folded, it would snap */
#define HALF_PI 1.5707963f

bool arm_ik(vec3_t p, float grip, joints_t *out) {
    float r = sqrtf(p.x * p.x + p.y * p.y), h = p.z + TOOL - BASE_H, yaw = atan2f(p.y, p.x);
    float c = (r * r + h * h - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    if (!(c >= -BEND && c <= BEND) || fabsf(yaw) > YAW_MAX) return false;   /* written so that NaN fails too */
    if (r < R_MIN - 1e-5f) return false;                       /* 0.01 mm of play: a path along this edge has rounding errors */
    float elbow = -acosf(c);
    float shoulder = atan2f(h, r) - atan2f(L2 * sinf(elbow), L1 + L2 * c);
    if (shoulder < 0.0f || shoulder > 2.6f) return false;
    *out = (joints_t){ .q = { yaw, shoulder, elbow, -HALF_PI - shoulder - elbow }, .grip = grip };
    return true;
}
vec3_t arm_fk(const float q[4]) {
    float fore = q[1] + q[2], tool = fore + q[3];              /* from the horizontal; -90 degrees when the tool points straight down */
    float r = L1 * cosf(q[1]) + L2 * cosf(fore) + TOOL * cosf(tool);
    return (vec3_t){ r * cosf(q[0]), r * sinf(q[0]), BASE_H + L1 * sinf(q[1]) + L2 * sinf(fore) + TOOL * sinf(tool) };
}

/* ---- servo task: fastest, never waits for anyone ---- */
#define JOINT_STEP (0.002f * SPEED)                            /* per 1 ms: 2 rad/s */
#define GRIP_STEP  (0.0002f * SPEED)                           /* per 1 ms: 0.2 m/s */
#define EMPTY_GRIP 0.001f                                      /* metres: closer than this, there is nothing between the fingers */
#define SILENT_MS  20u                                         /* no answer for this long: the servos may have been without power.
                                                                  Afterwards, the joints have to answer for this long without a jump */
#define WRONG_MS   100u                                        /* an impossible angle for this long: the encoder has failed.
                                                                  An opening that leaps to 0 has to last this long, too */
#define TELL_MS    60u                                         /* pick_task hears of a power cut for this long, even if it is late.
                                                                  Later than this, the watchdog resets the chip (PLAN.md, M1) */
#define APART      0.005f                                      /* metres: fingers that far further open than before a power cut were pulled apart */
#define JUMP       0.05f                                       /* radians: an angle this far from where the joint can be is impossible */
#define TURN       0.005f                                      /* radians per ms: no joint turns faster */
#define MAX_LAG    0.1f                                        /* radians: pick_task waits for a joint that is further behind */
#define MAX_AHEAD  0.2f                                        /* radians: no command runs further ahead of its joint than this */
static float towards(float from, float to, float step) { return from + fmaxf(-step, fminf(step, to - from)); }

static bool joints_known(const joint_state_t *now) {
    for (int i = 0; i < 4; i++) if (!isfinite(now->q[i])) return false;
    return isfinite(now->grip);
}

/* The simulator reports exactly zero when unloaded. A physical driver must
   normalize calibrated no-contact readings and flag unavailable data, e.g. NaN. */
static bool empty_hand(const joint_state_t *now) { return now->grip_force == 0.0f; }

/* Stop in this pose. A jam, or someone who pushes the arm away, leaves the command far from the joints: drop it, so that the
   arm lets go. Closing fingers keep their command, because they may hold something, unless they have met. */
static void hold(joints_t *cmd, const float q[4], float grip) {
    memcpy(cmd->q, q, sizeof cmd->q);
    if (grip < EMPTY_GRIP || grip < cmd->grip) cmd->grip = grip;
}

void servo_task(void) {
    static joints_t cmd = { .grip = INFINITY };                /* none yet: the first hold() sets all of it */
    static bool started, off = true;                           /* off: the joints may have moved without power, to anywhere */
    static float seen[4], opening = INFINITY;                  /* the last angle of each joint that can be true, and the last opening */
    static uint32_t silent;                                    /* ms since the last answer */
    static uint32_t steady;                                    /* answers without a jump since then */
    static uint32_t wrong;                                     /* ms with an impossible angle, at most WRONG_MS */
    static uint32_t zeros;                                     /* answers in a row that say the fingers have leapt shut, at most WRONG_MS */
    static uint32_t empty;                                     /* answers in a row since the hand was told to shut, and it feels nothing */
    static uint32_t stale;                                     /* targets up to this one are from before the last stop */
    static bool stop;                                          /* hold the next pose that can be trusted */
    static uint32_t blocked;                                   /* a pick stopped by the empty-hand interlock: never resume that ID */
    static uint32_t cut;                                       /* servo power has failed: ms for which pick_task still has to hear of it */
    static bool limp;                                          /* ... and the servos have had no command since */
    static const joint_state_t unknown = { { NAN, NAN, NAN, NAN }, NAN, NAN };
    joint_state_t now;
    joint_target_t target;
    bool failed = wrong == WRONG_MS;                           /* for good: only a reset helps */

    bool fresh = joint_target_count() != stale && joint_target_read(&target);
    if (fresh && target.pick_id && target.pick_id == blocked) fresh = false;
    if (fresh && target.mode == TARGET_HOLD) stop = true;      /* remember it: the sensors may be wrong right now, and a new goal may overwrite it */
    if (board_servo_power_lost()) { stop = limp = true; cut = TELL_MS; }              /* however briefly: the last command is void */
    if (cut) joint_state_publish(&unknown);                    /* ends the pick */
    if (!board_servo_read(&now) || !joints_known(&now) || !(started || isfinite(now.grip_force))) {
        /* Send nothing: servos that get their power back would leap to it. At power-up, wait for the force as well: the hand may
           hold something. */
        steady = 0;
        if (++silent >= SILENT_MS) { off = true; zeros = 0; }
        if (off) joint_state_publish(&unknown);                /* until then, readers keep the last good sample */
        return;
    }
    /* With power, a joint is on the way from its last angle to its command, and no further than it can have turned since the last
       possible pose. After a short power cut it has no command, and has to be about where it was: it can only have fallen or been pushed. */
    float since = TURN * (float)(silent + 1u), turn = since + TURN * (float)wrong, play = limp && !off ? JUMP + since : JUMP;
    bool here[4], possible = true;
    for (int i = 0; i < 4; i++) {
        float to = off || limp ? seen[i] : cmd.q[i];
        here[i] = now.q[i] > fminf(seen[i], to) - play && now.q[i] < fmaxf(seen[i], to) + play && fabsf(now.q[i] - seen[i]) < JUMP + turn;
        possible = possible && here[i];
    }
    for (int i = 0; i < 4; i++) {                              /* follow no faster than a joint can turn: an angle that runs away from there is wrong, too */
        if (off) seen[i] = now.q[i];
        else if (here[i]) seen[i] = towards(seen[i], now.q[i], possible ? turn : since);
    }
    silent = 0;
    /* Fingers do not leap shut. An opening that says so may be wrong, and believing it closes an open hand. So it has to last.
       Without power, somebody may even have opened a closed hand. */
    bool leap = now.grip < EMPTY_GRIP && (off || fmaxf(opening, cmd.grip) > 2.0f * EMPTY_GRIP);
    if (!leap) zeros = 0;
    else if (zeros < WRONG_MS) zeros++;
    bool doubt = leap && zeros < WRONG_MS;
    empty = !off && cmd.grip < EMPTY_GRIP && now.grip_force == 0.0f ? empty + 1 : 0;      /* without power, a hand feels nothing even if it holds something */
    if (off) {                                                 /* power-up, or the servos are back: start from the pose we are in, whatever it is */
        /* After a power cut the old command tells whether the hand was closed. After a reset only the force does, and one sample
           with a load is enough. Then keep hold of what we hold: at the measured opening the grip would relax. */
        if (!started && now.grip_force > 0.0f) {
            cmd.grip = 0.0f;
            if (!leap) opening = now.grip;
        }
        steady = possible ? steady + 1 : 0;
        if (failed || steady < SILENT_MS || doubt) return;     /* for all readers the state is still unknown */
        if (now.grip > opening + APART) cmd.grip = INFINITY;   /* pulled apart, perhaps to get something out: they stay like this */
        if (cmd.grip >= opening - EMPTY_GRIP) leap = false;    /* the hand was open, so it holds nothing: a 0 that has lasted this long is true */
        started = stop = true;
        off = false;
    }
    /* Fingers that were opening are further by now, but a guess does not count as open. A wrong 0 can last. It is true if a
       closed hand feels nothing either, for as long as slow fingers need to close. */
    if (doubt) now.grip = opening = fmaxf(opening, towards(opening, cmd.grip - 3.0f * EMPTY_GRIP, GRIP_STEP));
    else if (!leap || empty > 5u * WRONG_MS) opening = now.grip;
    /* Check the force in the task that actually sends the fingers their command, not just when pick_task plans one.
       Even a single bad force sample stops this job; the slower task may still publish another target for it.
       Also clamp the grip if an angle is wrong, before repeating the last command. A loaded hand must not relax. */
    if (fresh && !cut && !stop && target.require_empty && target.pick_id && !empty_hand(&now)) {
        blocked = target.pick_id;
        grip_fault_publish(&blocked);
        stop = true;
        if (!doubt) {
            float limit = now.grip;
            if (isfinite(now.grip_force) && now.grip_force > 0.0f) limit = fmaxf(0.0f, limit - GRIP_STEP);
            cmd.grip = fminf(cmd.grip, limit);
        }
    }
    if (failed || !possible) {
        /* Stand still: repeat the last command. After a power cut it is void, and then nothing is sent until a pose can be trusted:
           a guess would move a joint. Once an encoder has failed, that takes a reset. */
        if (failed) joint_state_publish(&unknown);
        else if (++wrong == WRONG_MS)                          /* any angle may be wrong: turn no joint far. The opening, too: leave the fingers */
            for (int i = 0; i < 4; i++) cmd.q[i] = towards(cmd.q[i], seen[i], MAX_AHEAD);
        if (!limp) board_servo_write(&cmd);
        return;
    }
    wrong = 0;
    if (!cut) joint_state_publish(&now);
    if (stop) {                                                /* once: a loaded arm hangs a little below its command, and would sink each time */
        hold(&cmd, now.q, now.grip);
        stop = limp = false;
        stale = joint_target_count();
    } else if (cut) {                                          /* pick_task may send one more target before it hears of the power cut */
        cut--;
        stale = joint_target_count();
    } else if (fresh) {
        for (int i = 0; i < 4; i++) {                          /* somebody may have pushed the arm further away than that: then, only closer */
            float next = towards(cmd.q[i], target.pose.q[i], JOINT_STEP), gap = fabsf(cmd.q[i] - now.q[i]);
            if (fabsf(next - now.q[i]) < fmaxf(gap, MAX_AHEAD)) cmd.q[i] = next;
        }
        cmd.grip = towards(cmd.grip, target.pose.grip, GRIP_STEP);
    }
    board_servo_write(&cmd);
    joint_command_publish(&cmd);
}

/* ---- pick task: the sequence the central computer does not need to know about ---- */
#define HOVER   0.08f                                          /* approach and lift height, metres */
#define CLEAR   0.01f                                          /* the hand rises by this much before it straightens up, metres */
#define RAISE_STEP (10.0f * JOINT_STEP)                        /* per 10 ms step: as fast as servo_task goes */

/* Simulator opening (m) and lift threshold (N). This is not force regulation. */
static const struct { const char *name; float open, force; } presets[] = {
    { "cup", 0.080f, 2.0f }, { "bolt", 0.045f, 6.0f }, { "generic", 0.060f, 3.0f }
};

bool pick_plan(const char *object, vec3_t at, pick_cmd_t *job) {
    joints_t unused;
    vec3_t above = { at.x, at.y, at.z + HOVER };
    /* The simulator defines the fingertip floor at z=0. Keep IK independent of the table. */
    if (object == NULL || at.z < 0.0f) return false;
    if (!arm_ik(at, 0.0f, &unused) || !arm_ik(above, 0.0f, &unused)) return false;
    for (unsigned i = 0; i < sizeof presets / sizeof presets[0]; i++) {
        if (strcmp(presets[i].name, object) != 0) continue;
        job->at = at;
        job->open_width = presets[i].open;
        job->force = presets[i].force;
        return true;
    }
    return false;
}

bool pick_ready(void) {
    joint_state_t now;
    return joint_state_read(&now) && empty_hand(&now);
}

static bool moving;                                            /* the job has sent the servos somewhere */
static uint32_t told;                                          /* how often servo_task had told the joints when pick_task last looked */
static void stop_at(const joint_state_t *now, pick_status_t *st, pick_phase_t phase, const char *why) {
    static const joint_target_t stop = { .mode = TARGET_HOLD };
    /* Not if the arm stands still already: it hangs a little below its command, and would sink by that much each time.
       Not if the joints are unknown either: servo_task then finds a pose to hold by itself. */
    if (moving && joints_known(now)) {
        joint_target_publish(&stop);
        told = joint_state_count();                            /* a new job begins where the arm is after the stop */
    }
    st->phase = phase;
    st->why = why;
    st->progress = 0.0f;
    pick_status_publish(st);
}

static float distance(vec3_t a, vec3_t b) { a.x -= b.x; a.y -= b.y; a.z -= b.z; return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z); }

/* Move `from` at most `step` metres towards `to`: up and down in a straight line, sideways around the base and not across it.
   Radius, yaw and height change in proportion. Seen that way the workspace has no dents, so between two points that the arm
   can reach it can reach the whole path. A straight line would often cut through the base, or pass behind it. */
static vec3_t towards_point(vec3_t from, vec3_t to, float step) {
    float r = hypotf(from.x, from.y), yaw = atan2f(from.y, from.x);
    float dr = hypotf(to.x, to.y) - r, dyaw = atan2f(to.y, to.x) - yaw, dz = to.z - from.z;
    float side = dyaw * r, left = sqrtf(dr * dr + side * side + dz * dz);
    if (left <= step) return to;
    float k = step / left;
    r = fmaxf(r + dr * k, R_MIN);                              /* along this edge, the rounding errors of many steps would add up */
    yaw += dyaw * k;
    return (vec3_t){ r * cosf(yaw), r * sinf(yaw), from.z + dz * k };
}

/* The hand high, close to the base and pointing straight down. If the shoulder goes up first and comes down last, the arm gets
   there without touching the table: tried from thousands of poses in which it could lie in front of the base, with 55 different arms. */
static joints_t ready_pose(const joints_t *from) {
    return (joints_t){ .q = { fmaxf(0.1f - YAW_MAX, fminf(YAW_MAX - 0.1f, from->q[0])), 1.4f, -1.7f, 0.3f - HALF_PI }, .grip = from->grip };
}

static float lowest(const float q[4]) {                        /* the height of the fingertips, or of the wrist if that is lower */
    return fminf(arm_fk(q).z, BASE_H + L1 * sinf(q[1]) + L2 * sinf(q[1] + q[2]));
}

static bool high_enough(vec3_t tip, float z) { return tip.z >= z - 0.001f; }
static bool way_up(vec3_t tip, float z) {                      /* can the hand go straight up to this height? */
    joints_t unused;
    return high_enough(tip, z) || arm_ik((vec3_t){ tip.x, tip.y, z }, 0.0f, &unused);
}

/* Is this about the pose in which a path would pass here? Not if the tool is tilted, for example, or the elbow hangs down.
   beside: how far each joint is from there. */
static bool path_pose(const float q[4], float beside[4]) {
    joints_t same;
    if (!arm_ik(arm_fk(q), 0.0f, &same)) return false;
    for (int i = 0; i < 4; i++) {
        beside[i] = q[i] - same.q[i];
        if (fabsf(beside[i]) > 0.1f) return false;
    }
    return true;
}

void pick_task(void) {
    static const float progress[] = { [PICK_APPROACH] = 0.1f, [PICK_DESCEND] = 0.4f, [PICK_GRIP] = 0.7f, [PICK_LIFT] = 0.9f,
                                      [PICK_DONE] = 1.0f, [PICK_FAILED] = 0.0f, [PICK_CANCELED] = 0.0f };
    static pick_cmd_t job;
    static pick_status_t st;
    static vec3_t tip;                                         /* moving set-point: where the hand should be by now */
    static uint32_t since;                                     /* steps in this phase */
    static joints_t ready;
    static bool raising;                                       /* on the way to the ready pose, before the path begins */
    static bool low;                                           /* ... with the shoulder alone, which takes the hand off the table */
    static joints_t start;                                     /* the pose in which the path begins */
    static float beside[4], rest;                              /* ... and the part of its distance from the path's pose that is left */
    static float bottom = -INFINITY;                           /* the approach never gets lower than this, unless something is wrong */
    static bool opening_requested;                                        /* the fingers have been told to open */
    pick_cmd_t cmd;
    joint_state_t now;
    joints_t out;
    joint_target_t prior;
    bool news = joint_state_count() != told;                   /* no news: servo_task doubts a sensor, and the arm may be elsewhere by now */
    told = joint_state_count();
    if (!joint_state_read(&now)) return;
    /* It also holds for the next picks, until one gets to its object or servo power fails: trying again must not push the arm deeper. */
    if (!joints_known(&now) || st.phase == PICK_DESCEND) bottom = -INFINITY;

    if (news && pick_cmd_read(&cmd) && cmd.id != job.id) {     /* new job */
        job = cmd;
        moving = opening_requested = false;
        st = (pick_status_t){ .id = job.id, .phase = PICK_APPROACH, .why = "" };
        since = 0;
        /* The path begins at the last command. A loaded arm hangs a little below that. If the path began there, it would sink by as
           much again. */
        joint_command_read(&start);
        /* Turning a tilted tool on the spot could push the fingertips into the table, and from far out there is no way up.
           In both cases raise the arm first. */
        tip = arm_fk(start.q);
        raising = !path_pose(start.q, beside) || !way_up(tip, job.at.z + HOVER);
        low = true;
        bottom = fmaxf(bottom, fminf(fminf(lowest(start.q), lowest(now.q)), 0.02f) - 0.003f);
        rest = raising || fabsf(start.q[1] + start.q[2] + start.q[3] + HALF_PI) < 0.002f ? 0.0f : 1.0f;     /* 0: the tool is upright already */
        ready = ready_pose(&start);
        if (raising) tip = arm_fk(ready.q);
    }
    if (st.phase == PICK_IDLE || st.phase >= PICK_DONE) return;

    uint32_t cancel_id;
    if (pick_cancel_read(&cancel_id) && cancel_id == job.id) { /* stop where we are, but keep hold of what we hold */
        stop_at(&now, &st, PICK_CANCELED, "canceled");
        return;
    }
    if (!joints_known(&now)) {                                 /* give up for good, so that restoring servo power never resumes a motion */
        stop_at(&now, &st, PICK_FAILED, "joint feedback lost");
        return;
    }
    uint32_t fault_id;
    if (grip_fault_read(&fault_id) && fault_id == job.id) {
        moving = false;                                       /* servo_task already holds, or will on its next trustworthy pose */
        stop_at(&now, &st, PICK_FAILED, "gripper not empty or force unavailable");
        return;
    }
    if (st.phase < PICK_GRIP && !empty_hand(&now)) {           /* also check before the first target is sent */
        stop_at(&now, &st, PICK_FAILED, "gripper not empty or force unavailable");
        return;
    }
    if (lowest(now.q) < bottom) {                              /* a joint gives way, is blocked or much slower than the others, or the hand lay behind the base */
        stop_at(&now, &st, PICK_FAILED, "arm sinks towards the table");
        return;
    }
    if (!moving && !way_up(tip, job.at.z + HOVER)) {
        stop_at(&now, &st, PICK_FAILED, "path leaves the workspace");
        return;
    }

    vec3_t goal = job.at;
    float speed = 0.0030f * SPEED, grip = job.open_width;      /* metres per 10 ms step */
    if (st.phase == PICK_APPROACH || st.phase == PICK_LIFT) goal.z += HOVER;
    if (st.phase == PICK_DESCEND) speed = 0.0010f * SPEED;
    if (st.phase >= PICK_GRIP) grip = 0.0f;                    /* close; the object stops the fingers */
    if (moving && joint_target_read(&prior))                   /* a joint fell behind: wait for it, so the hand stays on its line */
        for (int i = 0; i < 4; i++) if (fabsf(prior.pose.q[i] - now.q[i]) > MAX_LAG) speed = 0.0f;

    if (raising) {
        const float *from = moving ? prior.pose.q : start.q;
        /* The shoulder goes up first, and comes down after the elbow. It carries the hand; the others could push it into the table if they
           were faster. A shoulder that leans far back does not go further, because it may have a stop there. Its command has to get
           there as well: somebody may be holding the arm up, and let go. */
        low = low && fminf(now.q[1], from[1]) < fminf(start.q[1] + 0.2f, 2.0f);
        bool wait = from[1] > ready.q[1] && fabsf(now.q[2] - ready.q[2]) > 0.1f;
        memcpy(out.q, from, sizeof out.q);
        if (low) out.q[1] += RAISE_STEP;
        else for (int i = 0; i < 4; i++) if (i != 1 || !wait) out.q[i] = towards(from[i], ready.q[i], RAISE_STEP);
        float way = distance(arm_fk(from), arm_fk(out.q)), part = way > speed ? speed / way : 1.0f;
        raising = false;
        for (int i = 0; i < 4; i++) {
            out.q[i] = from[i] + part * (out.q[i] - from[i]);  /* stretched out, the hand would be too fast: turn less */
            if (fabsf(ready.q[i] - out.q[i]) > 0.001f) raising = true;
        }
        out.grip = ready.grip;                                 /* open the fingers later, clear of the table */
    } else {
        vec3_t next = goal;
        if (st.phase == PICK_APPROACH && !high_enough(tip, goal.z)) next = (vec3_t){ tip.x, tip.y, goal.z };   /* rise before crossing, not to sweep along the table */
        tip = towards_point(tip, next, speed);
        if (!arm_ik(tip, grip, &out)) {                        /* cannot happen: the path keeps to the workspace */
            stop_at(&now, &st, PICK_FAILED, "path leaves the workspace");
            return;
        }
        /* The joints do not all arrive at the same time, so a hand that straightens up can dip by some millimetres. It may have
           lain on the table: first it goes up as it is, with the fingers as they are. They open when servo_task has just said that
           the hand is still empty. While it doubts a sensor, the last force is an old one. */
        if (rest > 0.0f && (high_enough(tip, goal.z) || fminf(tip.z, arm_fk(now.q).z) > arm_fk(start.q).z + CLEAR)) rest = fmaxf(0.0f, rest - 0.05f * SPEED);
        for (int i = 0; i < 4; i++) out.q[i] += rest * beside[i];
        if (!opening_requested && (rest > 0.0f || !news)) out.grip = ready.grip;
        else opening_requested = true;
    }

    if (st.phase >= PICK_GRIP && !(now.grip_force >= 0.0f && isfinite(now.grip_force))) {
        stop_at(&now, &st, PICK_FAILED, "invalid grip force");
        return;
    }
    pick_phase_t before = st.phase;
    bool there = !raising && rest == 0.0f && distance(arm_fk(now.q), goal) < 0.003f;
    switch (st.phase) {
    case PICK_APPROACH: if (there && now.grip > job.open_width - 0.002f) st.phase = PICK_DESCEND; break;
    case PICK_DESCEND:  if (there) st.phase = PICK_GRIP; break;
    case PICK_GRIP:
        if (now.grip_force >= job.force) st.phase = PICK_LIFT;
        else if (now.grip < EMPTY_GRIP) { st.phase = PICK_FAILED; st.why = "gripper closed on nothing"; }
        break;
    case PICK_LIFT:
        if (now.grip_force < 0.5f * job.force) { st.phase = PICK_FAILED; st.why = "object slipped"; }
        else if (there) { st.phase = PICK_DONE; st.why = "holding object"; }
        break;
    default: break;
    }
    if (st.phase != before) since = 0;
    else if (++since > (uint32_t)(1500.0f / (SPEED))) { st.phase = PICK_FAILED; st.why = "timed out"; }   /* 15 s in one phase, more for a slower arm */
    if (st.phase == PICK_FAILED) {
        stop_at(&now, &st, PICK_FAILED, st.why);
        return;
    }
    joint_target_t target = { .pose = out, .mode = TARGET_TRACK, .pick_id = job.id,
                              .require_empty = before < PICK_GRIP };
    joint_target_publish(&target);
    moving = true;
    st.progress = progress[st.phase];
    pick_status_publish(&st);
}
