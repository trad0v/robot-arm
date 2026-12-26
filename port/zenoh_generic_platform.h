/* zenoh-pico includes this when built with -DZENOH_GENERIC. */
#ifndef ZENOH_GENERIC_PLATFORM_H
#define ZENOH_GENERIC_PLATFORM_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct { uint32_t tv_sec, tv_nsec; } z_clock_t;
typedef z_clock_t z_time_t;
typedef void *_z_task_t, *z_task_attr_t, *_z_mutex_t, *_z_mutex_rec_t, *_z_condvar_t; /* unused: one thread */
typedef struct { int _fd; } _z_sys_net_socket_t;
typedef struct { int _ep; } _z_sys_net_endpoint_t;
#endif
