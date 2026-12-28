/* Export the desktop simulator traces used by the architecture diagrams.
   Compile against either revision with the commands in architecture.md. */
#include <stdio.h>
#include "arm.h"

extern bool sim_jammed;

int main(int argc, char **argv) {
    bool jam = argc == 2 && !strcmp(argv[1], "jam");
    if (argc != 1 && !jam) return 2;
    pick_cmd_t job;
    if (!pick_plan("bolt", (vec3_t){0.25f, 0.05f, 0.02f}, &job)) return 1;
    for (int i = 0; i < 100; i++) servo_task();                /* switched on: the controller finds its joints */
    job.id = 1;
    pick_cmd_publish(&job);
    puts("time_ms,phase,x_mm,y_mm,z_mm,opening_mm,force_n");
    int cleared = 0;
    for (int ms = 10; ms <= 30000; ms += 10) {
        for (int i = 0; i < 10; i++) servo_task();
        pick_task();
        pick_status_t st;
        joint_state_t now;
        if (!pick_status_read(&st) || !joint_state_read(&now)) return 1;
        vec3_t tip = arm_fk(now.q);
        if (!jam || st.phase == PICK_FAILED) {
            if (jam && !cleared) {
                if (!sim_jammed || strcmp(st.why, "timed out")) return 1;
                sim_jammed = false;
                cleared = ms;
            }
            printf("%d,%d,%.3f,%.3f,%.3f,%.3f,%.2f\n", ms - cleared, st.phase,
                   1000 * tip.x, 1000 * tip.y, 1000 * tip.z, 1000 * now.grip, now.grip_force);
        }
        if (jam && st.phase == PICK_DESCEND) sim_jammed = true;
        if (jam && cleared && ms - cleared == 300) return 0;
        if (!jam && st.phase == PICK_DONE) return 0;
        if (!jam && st.phase >= PICK_FAILED) return 1;
    }
    return 1;
}
