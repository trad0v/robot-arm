/* ROS 2 action server /arm/pick on top of Zenoh. Runs in the background loop only. */
#ifndef PICK_ACTION_H
#define PICK_ACTION_H
#include <stdbool.h>
bool pick_action_start(const char *locator);  /* connect to the router, announce the node; false = retry later */
bool pick_action_spin(void);                  /* call forever at the lowest priority; false = link lost, start again */
#endif
