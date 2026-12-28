/* The arm's own know-how: kinematics, motion, and how to pick something up. No ROS in here. */
#ifndef ARM_H
#define ARM_H
#include "rt.h"

typedef struct { float x, y, z; } vec3_t;                     /* metres, arm base frame */
typedef struct { float q[4]; float grip; } joints_t;          /* yaw, shoulder, elbow, wrist [rad]; opening [m] */
typedef struct { float q[4]; float grip; float grip_force; } joint_state_t;
/* TRACK is rate limited. HOLD stops the arm where it is, and has no pose: servo_task takes its own next good sample, because the
   one that the sender knows may be old. Closed or closing fingers keep their command, opening ones stop. */
typedef enum { TARGET_TRACK, TARGET_HOLD } target_mode_t;
/* A pick target carries its job ID (nonzero), and requires an empty hand until the first closing target. */
typedef struct { joints_t pose; target_mode_t mode; uint32_t pick_id; bool require_empty; } joint_target_t;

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
TOPIC(grip_fault, uint32_t)          /* servo task -> pick task: job stopped by the empty-hand interlock */
TOPIC(joint_command, joints_t)       /* servo task -> pick task: where it has sent the servos. A loaded arm hangs a little below that */

bool arm_ik(vec3_t p, float grip, joints_t *out);             /* tool pointing down; false if unreachable */
vec3_t arm_fk(const float q[4]);
void servo_task(void);                                        /* 1 kHz */
void pick_task(void);                                         /* 100 Hz */
/* Provided by the board (or by the simulator).
   read: false while the driver cannot vouch for every joint: before the first reply, when a servo does not answer, or when
   it has no power. Replies count for up to 10 ms, but not those from before a loss of power. Never fill in an older one or
   the commanded value, because the arm may have sagged or been pushed. Ask each servo at least 200 times per second, and do
   not filter its angles: PLAN.md says why.
   grip_force: newtons, and exactly 0 while the hand is empty. Subtract the offset of the sensor and cut off its noise, also
   while the arm moves: with any other value the arm refuses goals and ends a pick before intentional closing, and above 0 it closes
   the hand after a reset. NaN while it is unknown. The arm does not start before the force has been valid for 20 ms. Without a
   sensor, return 0.
   write: not called after a false. That makes the last command void. The driver must not repeat it either, neither from the
   buffer of its bus transfers nor with a timer that goes on sending pulses: a servo that gets its power back waits for the
   next write.
   power_lost: true if the servos have been without power since the last call, however briefly. The driver has to remember it,
   for example with an interrupt on a second contact of the emergency stop: a short cut fits between two replies, and a missing
   reply says nothing about the power. Until the driver has told it, it drops all commands. The pick ends, and the arm stands
   still until a new goal comes. */
void board_servo_write(const joints_t *cmd);
bool board_servo_read(joint_state_t *now);
bool board_servo_power_lost(void);
#endif
