#include <stdio.h>
#include "arm.h"
extern bool sim_holding(void);
int main(){
 pick_cmd_t job;
 if(!pick_plan("bolt",(vec3_t){0.25f,.05f,.02f},&job))return 1;
 for(int i=0;i<100;i++)servo_task(); /* switched on: the controller finds its joints */
 job.id=1;pick_cmd_publish(&job);
 for(int ms=10;ms<=30000;ms+=10){
  for(int i=0;i<10;i++)servo_task();
  pick_task();
  pick_status_t st; joint_state_t state;
  if(!pick_status_read(&st)||!joint_state_read(&state))return 1;
  vec3_t tip=arm_fk(state.q);
  /* time (ms), phase, fingertips x y z (mm), opening (mm), force (N), yaw shoulder elbow wrist (rad), object held */
  printf("%d %d %.3f %.3f %.3f %.3f %.2f %.9g %.9g %.9g %.9g %d\n",ms,st.phase,1000*tip.x,1000*tip.y,1000*tip.z,1000*state.grip,state.grip_force,state.q[0],state.q[1],state.q[2],state.q[3],sim_holding());
  if(st.phase>=PICK_DONE)return st.phase!=PICK_DONE;
 }
 return 1;
}
