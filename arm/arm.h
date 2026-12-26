/* The arm's own know-how: kinematics, motion, and how to pick something up. No ROS in here. */
#ifndef ARM_H
#define ARM_H
#include "rt.h"

typedef struct { float x, y, z; } vec3_t;                     /* metres, arm base frame */
typedef struct { float q[4]; float grip; } joints_t;          /* yaw, shoulder, elbow, wrist [rad]; opening [m] */
typedef struct { float q[4]; float grip; float grip_force; } joint_state_t;
/* TRACK is rate limited. HOLD replaces the old trajectory with a measured stop pose. */
typedef enum { TARGET_TRACK, TARGET_HOLD } target_mode_t;
typedef struct { joints_t pose; target_mode_t mode; } joint_target_t;

typedef enum { PICK_IDLE, PICK_APPROACH, PICK_DESCEND, PICK_GRIP, PICK_LIFT, PICK_DONE, PICK_FAILED, PICK_CANCELED } pick_phase_t;
typedef struct { uint32_t id; vec3_t at; float open_width; float force; } pick_cmd_t;
typedef struct { uint32_t id; pick_phase_t phase; float progress; const char *why; } pick_status_t; /* why: string constant */

/* Turn "this object, here" into a job: reach check plus the grip that suits the object. false = cannot be done. */
bool pick_plan(const char *object, vec3_t at, pick_cmd_t *job);

/* An unloaded sensor sample is required before dispatch. */
bool pick_ready(void);

TOPIC(pick_cmd, pick_cmd_t)          /* ROS bridge -> pick task */
TOPIC(pick_cancel, uint32_t)         /* ROS bridge -> pick task: id to cancel */
TOPIC(pick_status, pick_status_t)    /* pick task -> ROS bridge */
TOPIC(joint_target, joint_target_t)        /* pick task -> servo task */
TOPIC(joint_state, joint_state_t)    /* servo task -> everyone */

bool arm_ik(vec3_t p, float grip, joints_t *out);             /* tool pointing down; false if unreachable */
vec3_t arm_fk(const float q[4]);
void servo_task(void);                                        /* 1 kHz */
void pick_task(void);                                         /* 100 Hz */
/* Provided by the board (or by the simulator) */
void board_servo_write(const joints_t *cmd);
void board_servo_read(joint_state_t *now);
#endif
