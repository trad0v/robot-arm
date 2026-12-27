/* PC test of the action server without a link. The arm may only move for a goal whose client has been told "accepted". */
#include <stdio.h>
#include "picoros.h"
static z_result_t send_reply(const z_loaned_query_t *, const z_loaned_keyexpr_t *, z_moved_bytes_t *, const z_query_reply_options_t *);
static picoros_res_t send_message(picoros_publisher_t *p, uint8_t *data, size_t n) { (void)p; (void)data; (void)n; return PICOROS_OK; }
#define z_query_reply   send_reply
#define picoros_publish send_message
#include "../ros/pick_action.c"

void board_uart_open(uint32_t baud) { (void)baud; }
void board_uart_write(const uint8_t *p, size_t n) { (void)p; (void)n; }
uint32_t board_random(void) { return 4; }
uint32_t rt_ms(void) { return 0; }

static int bad;
static void check(const char *name, bool ok) { printf("%s %s\n", ok ? "PASS" : "FAIL", name); bad += !ok; }

static enum { WORKS, FAILS, POOL_FULL } sending;
static struct { unsigned replies; bool accepted; uint32_t jobs; } client;      /* what it heard, and how many jobs the arm had by then */
static z_result_t send_reply(const z_loaned_query_t *q, const z_loaned_keyexpr_t *k, z_moved_bytes_t *body, const z_query_reply_options_t *o) {
    (void)q; (void)k;
    if (sending == POOL_FULL) longjmp(port_pool_full, 1);                      /* what z_malloc() does */
    if (sending == WORKS) {
        uint8_t cdr[5];
        z_bytes_reader_t r = z_bytes_get_reader(z_bytes_loan(&body->_this));
        z_bytes_reader_read(&r, cdr, sizeof cdr);
        client.replies++; client.accepted = cdr[4]; client.jobs = pick_cmd_count();
    }
    z_bytes_drop(body); z_bytes_drop(o->attachment);
    return sending == WORKS ? Z_OK : _Z_ERR_TRANSPORT_TX_FAILED;
}

/* Leave "bolt" all over the unused stack: a name that the server never writes then reads as a good one.
   The address sanitizer would hide that. By default it gives every call a fresh frame of zeros. */
const char *__asan_default_options(void) { return "detect_stack_use_after_return=0"; }
__attribute__((noinline)) static void litter(void) {
    char s[2048];
    for (size_t i = 0; i < sizeof s; i++) s[i] = "bolt\0\0\0"[i % 8];
    __asm__ volatile("" :: "r"(s) : "memory");
}

/* A goal as it comes off the wire. NULL: a name of length 0, without even the final zero that a string always has. */
static void send_goal(const char *name, size_t attachment_bytes) {
    static const uint8_t header[4] = { 0, 1, 0, 0 }, id[16], attachment[33];
    static const double at[3] = { 0.25, 0.05, 0.02 };
    uint8_t cdr[96]; ucdrBuffer w;
    memcpy(cdr, header, 4);
    ucdr_init_buffer(&w, cdr + 4, sizeof cdr - 4);
    ucdr_serialize_array_uint8_t(&w, id, 16);
    if (name) ucdr_serialize_string(&w, name); else ucdr_serialize_uint32_t(&w, 0);
    ucdr_serialize_array_double(&w, at, 3);
    port_reset();
    z_owned_bytes_t body, extra;
    z_bytes_copy_from_buf(&body, cdr, ucdr_buffer_length(&w) + 4);
    z_bytes_copy_from_buf(&extra, attachment, attachment_bytes);
    _z_query_t query = _z_query_null();
    query._value.payload = body._val;
    query._attachment = extra._val;
    if (setjmp(port_pool_full)) return;
    litter();
    on_send_goal(&(z_loaned_query_t){ ._val = &query }, NULL);
}

int main(void) {
    for (int i = 0; i < 100; i++) servo_task();                                /* now the joints are known, and the hand is empty */
    sending = FAILS;     send_goal("bolt", 33); check("the answer cannot be sent: no job", pick_cmd_count() == 0);
    sending = POOL_FULL; send_goal("bolt", 33); check("the memory pool is full while answering: no job", pick_cmd_count() == 0);
    sending = WORKS;     send_goal("bolt", 0);  check("a request that cannot be answered: no job", pick_cmd_count() == 0 && client.replies == 0);
    send_goal("bolt", 33);
    check("the client hears \"accepted\" before the arm gets the job", client.replies == 1 && client.accepted && client.jobs == 0 && pick_cmd_count() == 1);
    send_goal("bolt", 33);
    check("busy: the next goal is refused", client.replies == 2 && !client.accepted && pick_cmd_count() == 1);
    active = false;                                                            /* the pick is over */
    send_goal(NULL, 33);
    check("a goal without a name is refused", client.replies == 3 && !client.accepted && pick_cmd_count() == 1);
    printf(bad ? "%d FAILED\n" : "ALL PASSED\n", bad);
    return bad != 0;
}
