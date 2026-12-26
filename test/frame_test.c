/* PC test: our streaming serial framing against zenoh-pico's own, both directions, on random and awkward frames. */
#include <stdio.h>
#include <stdlib.h>
#include "port.c"
#include "zenoh-pico/protocol/codec/serial.h"
static uint8_t wire[4000]; static size_t wire_n; static uint32_t now;
void board_uart_open(uint32_t b) { (void)b; }
void board_uart_write(const uint8_t *p, size_t n) { memcpy(wire + wire_n, p, n); wire_n += n; }
uint32_t board_random(void) { return (uint32_t)rand() * 2654435761u; }
uint32_t rt_ms(void) { return now++; }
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
    return bad != 0 || caught != damaged;
}
