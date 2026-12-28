#include "port.h"
#include <string.h>
#include "board.h"
#include "rt.h"
#include "zenoh-pico/link/transport/serial_protocol.h"
#include "zenoh-pico/system/platform.h"

_Static_assert(_ZP_EXECUTOR_MAX_NUM_FUTURES == Z_RUNTIME_MAX_TASKS, "connecting to the router would never return");

#ifndef PORT_POOL_BYTES
#define PORT_POOL_BYTES 12288u
#endif
#define RX_BYTES 2048u /* power of two; a frame from the router can take 1516 bytes */
#ifndef LINK_BAUD
#define LINK_BAUD 921600u
#endif

/* ---- memory pool: only the ROS bridge uses it, so control code can never be starved by it ---- */
typedef struct block { struct block *next; size_t size; } block_t;
static _Alignas(8) uint8_t pool[PORT_POOL_BYTES];
static block_t *free_list;
static size_t used;
size_t port_pool_peak;
jmp_buf port_pool_full;

void *z_malloc(size_t n) {
    if (n > PORT_POOL_BYTES) longjmp(port_pool_full, 1);
    n = (n + sizeof(block_t) + 7u) & ~(size_t)7u;
    for (block_t **p = &free_list; *p; p = &(*p)->next) {
        block_t *b = *p;
        if (b->size < n) continue;
        if (b->size >= n + 16u) {
            block_t *rest = (block_t *)((uint8_t *)b + n);
            rest->size = b->size - n;
            rest->next = b->next;
            b->size = n;
            *p = rest;
        } else {
            *p = b->next;
        }
        used += b->size;
        if (used > port_pool_peak) port_pool_peak = used;
        return b + 1;
    }
    longjmp(port_pool_full, 1);
}

void z_free(void *ptr) {
    if (ptr == NULL) return;
    block_t *b = (block_t *)ptr - 1, *prev = NULL, *next = free_list;
    used -= b->size;
    while (next && next < b) { prev = next; next = next->next; } /* kept in address order so neighbours merge */
    b->next = next;
    if (next && (uint8_t *)b + b->size == (uint8_t *)next) { b->size += next->size; b->next = next->next; }
    if (prev && (uint8_t *)prev + prev->size == (uint8_t *)b) { prev->size += b->size; prev->next = b->next; }
    else if (prev) prev->next = b;
    else free_list = b;
}

void *z_realloc(void *ptr, size_t n) {
    if (ptr == NULL) return z_malloc(n);
    size_t old = ((block_t *)ptr - 1)->size - sizeof(block_t);
    if (n <= old) return ptr;
    void *q = z_malloc(n);
    memcpy(q, ptr, old);
    z_free(ptr);
    return q;
}

/* ---- serial link: the interrupt fills a ring, readers only ever see complete frames (a frame ends in 0) ---- */
static volatile uint8_t ring[RX_BYTES];
static volatile uint32_t head, frame_start, frames_in; /* written by the interrupt only */
static volatile uint32_t tail;                         /* everything below is written by the background only */
static uint32_t frames_out, read_timeout_ms;

void port_rx_byte(uint8_t b) {
    static bool drop;
    if (head - tail >= RX_BYTES) { drop = true; head = frame_start; } /* no room: lose this frame, not the next one */
    if (!drop) ring[head++ & (RX_BYTES - 1u)] = b;
    if (b == 0) { if (!drop) frames_in++; drop = false; frame_start = head; }
}
bool port_frame_ready(void) { return frames_in != frames_out; }
void port_read_timeout(uint32_t ms) { read_timeout_ms = ms; }

void port_reset(void) {
    free_list = (block_t *)pool;
    free_list->next = NULL;
    free_list->size = PORT_POOL_BYTES;
    used = 0;
    do {                                       /* skip the frames already here, keep one that is still arriving */
        frames_out = frames_in;
        tail = frame_start;
    } while (frames_out != frames_in);
}

static uint8_t ring_get(void) {
    uint8_t b = ring[tail & (RX_BYTES - 1u)];
    tail = tail + 1u;                          /* only now: the interrupt may use the place again at once */
    if (b == 0) frames_out++;
    return b;
}

/* ---- Zenoh's serial framing: COBS(kind, length, payload, CRC-32), then a 0 ----
   This replaces zenoh-pico's serial_protocol.c, which copies every frame through two 1.5 KB heap buffers.
   Here bytes are encoded and decoded one at a time, so no buffers are needed. */
enum { KIND_DATA = 0, KIND_INIT = 1, KIND_ACK = 2, KIND_RESET = 4 };

/* Not the usual CRC-32: Zenoh uses the constant 0x04C11DB7 with right shifts. CRC hardware and stock libraries give other values. */
static uint32_t crc_add(uint32_t c, uint8_t b) {
    static const uint32_t t[16] = { 0x00000000, 0x01A864DB, 0x0350C9B6, 0x02F8AD6D, 0x06A1936C, 0x0709F7B7, 0x05F15ADA, 0x04593E01,
                                    0x04C11DB7, 0x0569796C, 0x0791D401, 0x0639B0DA, 0x02608EDB, 0x03C8EA00, 0x0130476D, 0x009823B6 };
    c ^= b;
    c = (c >> 4) ^ t[c & 15u];
    return (c >> 4) ^ t[c & 15u];
}

static uint8_t run[255]; /* the current COBS run: run[0] = its length + 1, then up to 254 non-zero bytes */
static uint8_t run_len;
static void flush_run(void) { run[0] = (uint8_t)(run_len + 1u); board_uart_write(run, run_len + 1u); run_len = 0; }
static void put(uint8_t b) { if (b) run[++run_len] = b; if (b == 0 || run_len == 254) flush_run(); }

static void send_frame(uint8_t kind, const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    put(kind); put((uint8_t)n); put((uint8_t)(n >> 8));
    for (size_t i = 0; i < n; i++) { put(p[i]); c = crc_add(c, p[i]); }
    c = ~c;
    for (int i = 0; i < 4; i++) put((uint8_t)(c >> (8 * i)));
    flush_run();
    board_uart_write(&(const uint8_t){ 0 }, 1);
}

/* Returns the payload length, or SIZE_MAX for a timeout or a damaged frame. */
static size_t read_frame(uint8_t *kind, uint8_t *dst, size_t max) {
    uint32_t t0 = rt_ms();
    while (!port_frame_ready()) if (rt_ms() - t0 >= read_timeout_ms) return SIZE_MAX;
    uint32_t c = 0xFFFFFFFFu, sent_crc = 0;
    size_t i = 0, n = 0;                             /* i counts decoded bytes, n is the payload length */
    bool zero_due = false;
    for (uint8_t code = ring_get(); code != 0; ) {
        for (uint8_t left = (uint8_t)(code - 1u); left || zero_due; i++) {
            uint8_t b = 0;
            if (zero_due) zero_due = false;
            else { left--; b = ring_get(); if (b == 0) return SIZE_MAX; }
            if (i == 0) *kind = b;
            else if (i < 3) n |= (size_t)b << (8 * (i - 1));
            else if (i < 3 + n) { if (i - 3 < max) dst[i - 3] = b; c = crc_add(c, b); }
            else if (i < 7 + n) sent_crc |= (uint32_t)b << (8 * (i - 3 - n));
        }
        zero_due = code != 0xFFu;                    /* a short run stands for its bytes plus one 0 ... */
        code = ring_get();                           /* ... except at the end of the frame */
    }
    return (i == n + 7 && n <= max && sent_crc == ~c) ? n : SIZE_MAX;
}

z_result_t _z_serial_endpoint_valid(const _z_endpoint_t *e) { (void)e; return _Z_RES_OK; }
z_result_t _z_serial_protocol_listen(_z_serial_socket_t *s, const _z_endpoint_t *e) { (void)s; (void)e; return _Z_ERR_GENERIC; }
z_result_t _z_serial_protocol_open(_z_serial_socket_t *s, const _z_endpoint_t *e) { (void)e; board_uart_open(LINK_BAUD); return _z_connect_serial(s->_sock); }
void _z_serial_protocol_close(_z_serial_socket_t *s) { (void)s; }
void _z_socket_close(_z_sys_net_socket_t *s) { (void)s; }

z_result_t _z_connect_serial(const _z_sys_net_socket_t s) {
    (void)s;
    for (;;) {
        uint8_t kind = 0, none;
        send_frame(KIND_INIT, NULL, 0);
        if (read_frame(&kind, &none, 1) == SIZE_MAX) return _Z_ERR_TRANSPORT_RX_FAILED;
        if (kind == (KIND_INIT | KIND_ACK)) return _Z_RES_OK;
        if (kind != KIND_RESET) return _Z_ERR_TRANSPORT_RX_FAILED;
        z_sleep_ms(250);                             /* the router is still closing our last connection */
    }
}
size_t _z_send_serial(const _z_sys_net_socket_t s, const uint8_t *p, size_t n) { (void)s; send_frame(KIND_DATA, p, n); return n; }
size_t _z_read_serial(const _z_sys_net_socket_t s, uint8_t *p, size_t n) { (void)s; uint8_t kind; return read_frame(&kind, p, n); }
size_t _z_read_exact_serial(const _z_sys_net_socket_t s, uint8_t *p, size_t n) {
    size_t got = 0;
    while (got < n) { size_t r = _z_read_serial(s, p + got, n - got); if (r == SIZE_MAX) return SIZE_MAX; got += r; }
    return got;
}

/* ---- clock and random numbers ---- */
z_clock_t z_clock_now(void) { uint32_t t = rt_ms(); return (z_clock_t){ t / 1000u, (t % 1000u) * 1000000u }; }
unsigned long z_clock_elapsed_ms(z_clock_t *t) { return rt_ms() - (t->tv_sec * 1000u + t->tv_nsec / 1000000u); }
unsigned long z_clock_elapsed_us(z_clock_t *t) { return z_clock_elapsed_ms(t) * 1000u; }
unsigned long z_clock_elapsed_s(z_clock_t *t) { return z_clock_elapsed_ms(t) / 1000u; }
void z_clock_advance_ms(z_clock_t *c, unsigned long ms) { uint32_t t = c->tv_sec * 1000u + c->tv_nsec / 1000000u + ms; *c = (z_clock_t){ t / 1000u, (t % 1000u) * 1000000u }; }
/* 0 when t comes before epoch, as in zenoh-pico's own ports: the handshake gives up when no time is left, and only then. */
unsigned long zp_clock_elapsed_ms_since(z_clock_t *t, z_clock_t *epoch) {
    int32_t ms = (int32_t)((t->tv_sec - epoch->tv_sec) * 1000u + t->tv_nsec / 1000000u - epoch->tv_nsec / 1000000u);
    return ms > 0 ? (unsigned long)ms : 0;
}
z_result_t z_sleep_ms(size_t ms) { uint32_t t0 = rt_ms(); while (rt_ms() - t0 < ms) {} return _Z_RES_OK; }
uint8_t z_random_u8(void) { return (uint8_t)(board_random() >> 24); }
uint16_t z_random_u16(void) { return (uint16_t)(board_random() >> 16); }
uint32_t z_random_u32(void) { return board_random(); }
uint64_t z_random_u64(void) { return ((uint64_t)board_random() << 32) | board_random(); }
void z_random_fill(void *buf, size_t len) { uint8_t *p = buf; while (len--) *p++ = z_random_u8(); }
