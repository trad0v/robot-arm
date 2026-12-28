/* PC test: our streaming serial framing against zenoh-pico's own, both directions, on random and awkward frames.
   Then the receive buffer with a real interrupt, the clock, and connecting to a router. */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>
#include "pick_action.h"
#include "port.c"
#include "zenoh-pico/protocol/codec/serial.h"
static uint8_t wire[4000]; static size_t wire_n; static uint32_t now;
void board_uart_open(uint32_t b) { (void)b; }
uint32_t board_random(void) { return (uint32_t)rand() * 2654435761u; }
uint32_t rt_ms(void) { return now++; }

/* The other end of the cable, while the arm connects: what a real router answered, and a last answer to choose. */
static const uint8_t init_ack[] = { 0xe1, 0x09, 0xf0, 0x9a, 0xbd, 0xcf, 0x1f, 0x20, 0x5f, 0x05, 0xa6, 0xdf, 0x13, 0xed, 0x93, 0x31, 0xb6, 0xff, 0x97, 0x0a,
    0xdc, 0x05, 0x31, 0x30, 0x1e, 0xaa, 0x65, 0x79, 0x70, 0x82, 0x38, 0xf5, 0xbe, 0xa4, 0xd9, 0x0e, 0x86, 0xa7, 0x3f, 0x0a, 0xaa, 0x76, 0x1b, 0xa9, 0x7a, 0x9e,
    0x31, 0xeb, 0x3a, 0x5a, 0x4f, 0xf5, 0x24, 0x45, 0xb9, 0x5e, 0x8b, 0x55, 0x93, 0x18, 0x0a, 0x34, 0xb6, 0xbf, 0x9c, 0x3a, 0x59, 0xe4, 0x63, 0x3c, 0x99, 0xc1, 0x27, 0x01 };
static const uint8_t open_ack[] = { 0x62, 0x02, 0x92, 0xdc, 0xa5, 0x77 }, keep_alive[] = { 0x04 };
static const uint8_t *last; static size_t last_n; static int heard;
static void answer(uint8_t kind, const uint8_t *p, size_t n) {
    static uint8_t msg[200], tmp[200]; size_t m = _z_serial_msg_serialize(msg, sizeof msg, p, n, kind, tmp, sizeof tmp);
    for (size_t i = 0; i < m; i++) port_rx_byte(msg[i]);
}
static bool connects(const uint8_t *p, size_t n) { last = p; last_n = n; heard = 0; return pick_action_start("serial/ros"); }

void board_uart_write(const uint8_t *p, size_t n) {
    memcpy(wire + wire_n, p, n); wire_n += n;
    if (!last || n != 1 || *p) return;                                                                       /* a message ends with a single 0 */
    wire_n = 0; heard++;
    if (heard == 1) answer(KIND_INIT | KIND_ACK, init_ack, 0);
    if (heard == 2) answer(KIND_DATA, init_ack, sizeof init_ack);
    if (heard == 3) answer(KIND_DATA, last, last_n);
}

/* The receive interrupt, as a signal: it refills the buffer to the last byte, with the frame in wire[] again and again.
   It starts the timer for the next one itself, so that the reader gets its turn even where a signal takes long, as in a debugger. */
static volatile uint32_t sent;
static void interrupt(int s) {
    (void)s; while (head - tail < RX_BYTES && sent < 60000u * wire_n) port_rx_byte(wire[sent++ % wire_n]);
    if (sent < 60000u * wire_n) setitimer(ITIMER_REAL, &(struct itimerval){ { 0, 0 }, { 0, 9 } }, NULL);
}

int main(void) {
    static uint8_t in[1500], out[1500], ref[4000], tmp[4000]; int bad = 0, n_cases = 0, caught = 0, damaged = 0;
    port_reset(); srand(1);
    for (int k = 0; k < 40000; k++, n_cases++) {
        size_t n = k < 1501 ? (size_t)k : (size_t)(rand() % 1501); int style = rand() % 4;     /* every length once, then random */
        for (size_t i = 0; i < n; i++) in[i] = style == 0 ? 0 : style == 1 ? 0xAA : style == 2 ? (uint8_t)(rand() % 3) : (uint8_t)rand();
        uint8_t kind = 9; wire_n = 0; send_frame(KIND_DATA, in, n);
        size_t r = _z_serial_msg_deserialize(wire, wire_n, out, sizeof out, &kind, tmp, sizeof tmp);          /* they read ours */
        if (r != n || kind != 0 || memcmp(in, out, n)) { if (!bad++) printf("they cannot read our frame: n=%zu style=%d got %zd\n", n, style, (ssize_t)r); }
        size_t m = _z_serial_msg_serialize(ref, sizeof ref, in, n, 0, tmp, sizeof tmp);
        memset(out, 7, sizeof out); for (size_t i = 0; i < m; i++) port_rx_byte(ref[i]);
        r = read_frame(&kind, out, sizeof out);                                                              /* we read theirs */
        if (r != n || memcmp(in, out, n)) { if (!bad++) printf("we cannot read their frame: n=%zu style=%d got %zd\n", n, style, (ssize_t)r); }
        ref[rand() % (m - 1)] ^= (uint8_t)(1 + rand() % 255); damaged++;                                      /* one damaged byte must be noticed */
        for (size_t i = 0; i < m; i++) port_rx_byte(ref[i]);
        if (read_frame(&kind, out, sizeof out) == SIZE_MAX) caught++; else if (memcmp(in, out, n) == 0) caught++;
        while (port_frame_ready()) read_frame(&kind, out, sizeof out);
    }
    printf("%d frames each way, %d wrong; %d of %d damaged frames caught\n", n_cases, bad, caught, damaged);
    z_clock_t a = { 1, 900000000u }, b = { 3, 100000000u };                                                  /* 1.9 s and 3.1 s */
    bool clock_ok = zp_clock_elapsed_ms_since(&b, &a) == 1200 && zp_clock_elapsed_ms_since(&a, &a) == 0 && zp_clock_elapsed_ms_since(&a, &b) == 0;
    printf("time left until a moment that has passed: %s\n", clock_ok ? "0" : "WRONG, a disturbed handshake would never end");

    size_t len = 120; uint8_t kind; int lost = 0;
    for (size_t i = 0; i < len; i++) in[i] = (uint8_t)(7 * i + 1);
    port_reset(); port_read_timeout(10000000u); wire_n = 0; send_frame(KIND_DATA, in, len);
    signal(SIGALRM, interrupt); interrupt(0);
    for (int k = 0; k < 60000 && lost < 100; k++) lost += read_frame(&kind, out, sizeof out) != len || memcmp(in, out, len);
    signal(SIGALRM, SIG_IGN);
    printf("60000 frames through a full receive buffer: %d lost\n", lost);

    if (setjmp(port_pool_full)) { puts("connecting: WRONG, the memory pool is full"); return 1; }
    bool right = connects(open_ack, sizeof open_ack), fooled = connects(keep_alive, sizeof keep_alive);
    printf("connecting: %s\n", !right ? "WRONG, it does not work" : fooled ? "WRONG, any last answer will do, and the arm would be visible but deaf" : "only with the right last answer");
    return bad != 0 || caught != damaged || !clock_ok || lost || !right || fooled;
}
