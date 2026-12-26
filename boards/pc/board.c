/* The same firmware as a normal PC program, built with memory-error checking. Good for debugging, not for timing.
   A 1 kHz timer signal plays the part of the interrupts: like them, it interrupts main() and runs to completion.
   Usage: arm.elf <unix socket>, which carries the bytes of the serial link. Replaces core/rt.c. */
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include "board.h"
#include "port.h"
#include "rt.h"
static const rt_task_t *tasks; static unsigned task_count; static int wire = -1;
static struct timespec t0;
uint32_t rt_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)((t.tv_sec - t0.tv_sec) * 1000 + (t.tv_nsec - t0.tv_nsec) / 1000000); }
static void tick(int sig) {
    (void)sig;
    static uint32_t done;
    uint8_t b[256];
    for (ssize_t n; wire >= 0 && (n = recv(wire, b, sizeof b, MSG_DONTWAIT)) > 0;) for (ssize_t i = 0; i < n; i++) port_rx_byte(b[i]);
    for (uint32_t now = rt_ms(); done < now;) {               /* a late timer catches up */
        done++;
        for (unsigned i = 0; i < task_count; i++) if (tasks[i].period_ms && done % tasks[i].period_ms == 0) tasks[i].run();
    }
}
void rt_start(const rt_task_t *t, unsigned count, uint32_t cpu_hz) {
    (void)cpu_hz; tasks = t; task_count = count;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    sigaction(SIGALRM, &(struct sigaction){ .sa_handler = tick, .sa_flags = SA_RESTART }, NULL);
    setitimer(ITIMER_REAL, &(struct itimerval){ { 0, 1000 }, { 0, 1000 } }, NULL);
}
void board_uart_open(uint32_t baud) { (void)baud; }
void board_uart_write(const uint8_t *p, size_t n) { while (n) { ssize_t k = send(wire, p, n, MSG_NOSIGNAL); if (k < 0) return; p += k; n -= (size_t)k; } }
uint32_t board_random(void) { return (uint32_t)random(); }
void board_log(const char *f, ...) { va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); }
void board_exit(void) { exit(0); }
__attribute__((constructor)) static void plug_in(int argc, char **argv) {   /* before main(): wait for the cable */
    if (argc != 2) { fprintf(stderr, "usage: %s <unix socket>\n", argv[0]); exit(2); }
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    snprintf(a.sun_path, sizeof a.sun_path, "%s", argv[1]);
    srandom((unsigned)time(NULL) ^ (unsigned)getpid());
    int s = socket(AF_UNIX, SOCK_STREAM, 0);
    unlink(a.sun_path);
    if (bind(s, (struct sockaddr *)&a, sizeof a) || listen(s, 1)) { perror(argv[1]); exit(2); }
    wire = accept(s, NULL, NULL);
}
