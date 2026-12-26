#include "arm.h"
#include <math.h>

TOPIC_STORAGE(pick_cmd); TOPIC_STORAGE(pick_cancel); TOPIC_STORAGE(pick_status);
TOPIC_STORAGE(joint_target); TOPIC_STORAGE(joint_state);

/* ---- kinematics: yaw + 2-link + wrist, tool pointing straight down. Measure these on your arm. ---- */
#define BASE_H 0.10f                                           /* shoulder axis above the table, metres */
#define L1     0.20f                                           /* shoulder to elbow */
#define L2     0.18f                                           /* elbow to wrist */
#define TOOL   0.08f                                           /* wrist to fingertips */
/* Where a small step of the hand would make a joint leap: */
#define R_MIN   0.08f                                          /* above the base axis, yaw would have to spin */
#define YAW_MAX 2.6f                                           /* behind the base, +180 and -180 degrees are a full turn apart */
#define BEND    0.95f                                          /* cosine of the elbow: fully stretched or folded, it would snap */
#define HALF_PI 1.5707963f

bool arm_ik(vec3_t p, float grip, joints_t *out) {
    float r = sqrtf(p.x * p.x + p.y * p.y), h = p.z + TOOL - BASE_H, yaw = atan2f(p.y, p.x);
    float c = (r * r + h * h - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    if (!(c >= -BEND && c <= BEND) || r < R_MIN || fabsf(yaw) > YAW_MAX) return false;   /* written so that NaN fails too */
    float elbow = -acosf(c);
    float shoulder = atan2f(h, r) - atan2f(L2 * sinf(elbow), L1 + L2 * c);
    if (shoulder < 0.0f || shoulder > 2.6f) return false;
    *out = (joints_t){ .q = { yaw, shoulder, elbow, -HALF_PI - shoulder - elbow }, .grip = grip };
    return true;
}
vec3_t arm_fk(const float q[4]) {
    float r = L1 * cosf(q[1]) + L2 * cosf(q[1] + q[2]);
    return (vec3_t){ r * cosf(q[0]), r * sinf(q[0]), BASE_H + L1 * sinf(q[1]) + L2 * sinf(q[1] + q[2]) - TOOL };
}

/* ---- servo task: fastest, never waits for anyone ---- */
#define JOINT_STEP 0.002f                                      /* per 1 ms: 2 rad/s */
#define GRIP_STEP  0.0002f                                     /* per 1 ms: 0.2 m/s */
static float towards(float from, float to, float step) { return from + fmaxf(-step, fminf(step, to - from)); }

void servo_task(void) {
    static joints_t cmd;
    static bool started;
    joint_state_t now;
    joint_target_t target;
    board_servo_read(&now);
    joint_state_publish(&now);
    if (!started) {                                            /* power-up: hold the pose we are in, whatever it is */
        memcpy(cmd.q, now.q, sizeof cmd.q);
        cmd.grip = now.grip;
        started = true;
    }
    if (joint_target_read(&target)) {
        if (target.mode == TARGET_HOLD) {
            /* A jam can leave cmd far ahead of the encoders. Discard that stored error. */
            memcpy(cmd.q, target.pose.q, sizeof cmd.q);
            if (now.grip_force == 0.0f) cmd.grip = target.pose.grip;
        } else {
            for (int i = 0; i < 4; i++) cmd.q[i] = towards(cmd.q[i], target.pose.q[i], JOINT_STEP);
            cmd.grip = towards(cmd.grip, target.pose.grip, GRIP_STEP);
        }
    }
    board_servo_write(&cmd);
}

/* ---- pick task: the sequence the central computer does not need to know about ---- */
#define HOVER   0.08f                                          /* approach and lift height, metres */
#define MAX_LAG 0.1f                                           /* radians */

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

/* The simulator reports exactly zero when unloaded. A physical driver must
   normalize calibrated no-contact readings and flag unavailable data, e.g. NaN. */
static bool empty_hand(const joint_state_t *now) { return now->grip_force == 0.0f; }

bool pick_ready(void) {
    joint_state_t now;
    return joint_state_read(&now) && empty_hand(&now);
}

static void stop_at(const joint_state_t *now, pick_status_t *st, pick_phase_t phase, const char *why) {
    joint_target_t hold = { .mode = TARGET_HOLD };
    memcpy(hold.pose.q, now->q, sizeof hold.pose.q);
    hold.pose.grip = now->grip;
    joint_target_publish(&hold);
    st->phase = phase;
    st->why = why;
    st->progress = 0.0f;
    pick_status_publish(st);
}

static float distance(vec3_t a, vec3_t b) { a.x -= b.x; a.y -= b.y; a.z -= b.z; return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z); }

void pick_task(void) {
    static const float progress[] = { [PICK_APPROACH] = 0.1f, [PICK_DESCEND] = 0.4f, [PICK_GRIP] = 0.7f, [PICK_LIFT] = 0.9f,
                                      [PICK_DONE] = 1.0f, [PICK_FAILED] = 0.0f, [PICK_CANCELED] = 0.0f };
    static pick_cmd_t job;
    static pick_status_t st;
    static vec3_t tip;                                         /* moving set-point for straight-line motion */
    static uint32_t since;                                     /* steps in this phase */
    pick_cmd_t cmd;
    joint_state_t now;
    joints_t out;
    joint_target_t prior;
    if (!joint_state_read(&now)) return;

    if (pick_cmd_read(&cmd) && cmd.id != job.id) {             /* new job */
        job = cmd;
        st = (pick_status_t){ .id = job.id, .phase = PICK_APPROACH, .why = "" };
        /* Recheck after admission, before opening the fingers. */
        if (!empty_hand(&now)) {
            stop_at(&now, &st, PICK_FAILED, "gripper not empty or force unavailable");
            return;
        }
        tip = arm_fk(now.q);
        since = 0;
    }
    if (st.phase == PICK_IDLE || st.phase >= PICK_DONE) return;

    uint32_t cancel_id;
    if (pick_cancel_read(&cancel_id) && cancel_id == job.id) { /* stop where we are, but keep hold of what we hold */
        stop_at(&now, &st, PICK_CANCELED, "canceled");
        return;
    }

    vec3_t goal = job.at;
    float speed = 0.0030f, grip = job.open_width;              /* metres per 10 ms step */
    if (st.phase == PICK_APPROACH || st.phase == PICK_LIFT) goal.z += HOVER;
    if (st.phase == PICK_DESCEND) speed = 0.0010f;
    if (st.phase >= PICK_GRIP) grip = 0.0f;                    /* close; the object stops the fingers */
    if (joint_target_read(&prior))                               /* a joint fell behind: wait for it, so the hand stays on its line */
        for (int i = 0; i < 4; i++) if (fabsf(prior.pose.q[i] - now.q[i]) > MAX_LAG) speed = 0.0f;

    vec3_t next = goal, up = { tip.x, tip.y, goal.z };         /* rise before crossing, not to sweep along the table */
    if (st.phase == PICK_APPROACH && tip.z < goal.z - 0.001f) {
        if (!arm_ik(up, grip, &out)) {
            stop_at(&now, &st, PICK_FAILED, "path leaves the workspace");
            return;
        }
        next = up;
    }
    float left = distance(next, tip), k = left > speed ? speed / left : 1.0f;
    tip = (vec3_t){ tip.x + (next.x - tip.x) * k, tip.y + (next.y - tip.y) * k, tip.z + (next.z - tip.z) * k };
    if (!arm_ik(tip, grip, &out)) {
        stop_at(&now, &st, PICK_FAILED, "path leaves the workspace");
        return;
    }

    if (st.phase >= PICK_GRIP && !(now.grip_force >= 0.0f && isfinite(now.grip_force))) {
        stop_at(&now, &st, PICK_FAILED, "invalid grip force");
        return;
    }
    pick_phase_t before = st.phase;
    bool there = distance(arm_fk(now.q), goal) < 0.003f;
    switch (st.phase) {
    case PICK_APPROACH: if (there && now.grip > job.open_width - 0.002f) st.phase = PICK_DESCEND; break;
    case PICK_DESCEND:  if (there) st.phase = PICK_GRIP; break;
    case PICK_GRIP:
        if (now.grip_force >= job.force) st.phase = PICK_LIFT;
        else if (now.grip < 0.001f) { st.phase = PICK_FAILED; st.why = "gripper closed on nothing"; }
        break;
    case PICK_LIFT:
        if (now.grip_force < 0.5f * job.force) { st.phase = PICK_FAILED; st.why = "object slipped"; }
        else if (there) { st.phase = PICK_DONE; st.why = "holding object"; }
        break;
    default: break;
    }
    if (st.phase != before) since = 0;
    else if (++since > 1500u) { st.phase = PICK_FAILED; st.why = "timed out"; }   /* 15 s in one phase */
    if (st.phase == PICK_FAILED) {
        stop_at(&now, &st, PICK_FAILED, st.why);
        return;
    }
    joint_target_t target = { .pose = out, .mode = TARGET_TRACK };
    joint_target_publish(&target);
    st.progress = progress[st.phase];
    pick_status_publish(&st);
}
