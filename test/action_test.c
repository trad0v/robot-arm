/* PC test of the action server without a link. The arm may only move for a goal whose client has been told "accepted", and not a second
   time when that goal comes again. */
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

/* A goal as it comes off the wire. The length of the name counts its final zero: 5 for "bolt". */
static void send_goal(uint8_t number, const char *name, uint32_t length, size_t attachment_bytes) {
    static const uint8_t header[4] = { 0, 1, 0, 0 }, attachment[33];
    static const double at[3] = { 0.25, 0.05, 0.02 };
    const uint8_t id[16] = { [15] = number };
    uint8_t cdr[96]; ucdrBuffer w;
    memcpy(cdr, header, 4);
    ucdr_init_buffer(&w, cdr + 4, sizeof cdr - 4);
    ucdr_serialize_array_uint8_t(&w, id, 16);
    ucdr_serialize_sequence_char(&w, name, length);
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

static bool refused(uint8_t number, const char *name, uint32_t length) {       /* the client hears "no", and the arm gets no job */
    unsigned replies = client.replies; uint32_t jobs = pick_cmd_count();
    send_goal(number, name, length, 33);
    return client.replies == replies + 1 && !client.accepted && pick_cmd_count() == jobs;
}

int main(void) {
    for (int i = 0; i < 100; i++) servo_task();                                /* now the joints are known, and the hand is empty */
    /* The first ID is all zeros. The arm must not take that for the ID of its last goal: it has had none yet. */
    sending = FAILS;     send_goal(0, "bolt", 5, 33); check("the answer cannot be sent: no job", pick_cmd_count() == 0);
    sending = POOL_FULL; send_goal(0, "bolt", 5, 33); check("the memory pool is full while answering: no job", pick_cmd_count() == 0);
    sending = WORKS;     send_goal(0, "bolt", 5, 0);  check("a request that cannot be answered: no job", pick_cmd_count() == 0 && client.replies == 0);
    send_goal(0, "bolt", 5, 33);
    check("the client hears \"accepted\" before the arm gets the job", client.replies == 1 && client.accepted && client.jobs == 0 && pick_cmd_count() == 1);
    check("busy: the next goal is refused", refused(2, "bolt", 5));
    /* From here on the pick is over and the hand is empty, so only the goal itself can be wrong. */
    active = false; check("the same goal again is refused, not carried out twice", refused(0, "bolt", 5));
    active = false; check("a goal without a name is refused", refused(3, NULL, 0));
    active = false; check("a name without its final zero is refused", refused(4, "bolt", 4));
    active = false; check("a name with a zero too many is refused", refused(5, "bolt\0", 6));
    active = false; check("a name with a zero in the middle is refused", refused(6, "bolt\0cup", 9));
    active = false; check("a new goal with a proper name is accepted", !refused(7, "bolt", 5) && client.accepted);
    active = false; sending = FAILS; send_goal(8, "bolt", 5, 33); sending = WORKS;
    check("a goal whose answer could not be sent is accepted when it comes again", !refused(8, "bolt", 5) && client.accepted);
    printf(bad ? "%d FAILED\n" : "ALL PASSED\n", bad);
    return bad != 0;
}
