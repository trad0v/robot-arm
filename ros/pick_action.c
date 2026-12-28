#include "pick_action.h"
#include "arm.h"
#include "picoros.h"
#include "port.h"
#include "ucdr/microcdr.h"

/* A ROS 2 action is three services and two topics. */
#define ACT "arm_msgs::action::dds_::Pick_"
#define H_SEND     "9452a3862071da37eb41368f6a92c97b9cea6ba3137dad4aa6f841ff1519398c"
#define H_RESULT   "f231c3703f1bf3e31549fa33b3051d388cac58f421e0ba48058e3dd9e926fdf8"
#define H_FEEDBACK "90a5c0c3402dc0b94ca71472d2eb55e0e9b4dd5d0b11d7ad3a3c794ba154f63a"
#define H_CANCEL   "573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a"
#define H_STATUS   "6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e"

enum { ST_UNKNOWN = 0, ST_EXECUTING = 2, ST_SUCCEEDED = 4, ST_CANCELED = 5, ST_ABORTED = 6 };

static picoros_node_t node = { .name = "arm" };       /* service names get the "arm/" prefix from the node */
static picoros_srv_server_t srv_send, srv_cancel, srv_result;
static picoros_publisher_t pub_feedback, pub_status;
static picoros_interface_t link;

static uint8_t goal_id[16];
static uint32_t goal_seq;            /* 0 = no goal yet */
static bool active;
static int8_t final_status;
static const char *final_why = "";
static z_owned_query_t held;         /* the get_result request, answered when the arm is finished */
static bool holding;
static uint8_t buf[192];

static void open_writer(ucdrBuffer *w) { buf[0] = 0; buf[1] = 1; buf[2] = buf[3] = 0; ucdr_init_buffer(w, buf + 4, sizeof buf - 4); }

/* Copy a request into flat memory. Returns its length without the 4-byte CDR header, 0 if it does not fit. */
static size_t read_request(const z_loaned_query_t *q, uint8_t *out, size_t max, ucdrBuffer *r) {
    const z_loaned_bytes_t *b = z_query_payload(q);
    size_t n = b ? z_bytes_len(b) : 0;
    if (n < 4 || n > max) return 0;
    z_bytes_reader_t rd = z_bytes_get_reader(b);
    z_bytes_reader_read(&rd, out, n);
    ucdr_init_buffer(r, out + 4, n - 4);
    return n - 4;
}

/* rmw_zenoh matches a reply to its request by the sequence number and client id in the attachment.
   false = not sent. With a full memory pool it does not return at all: it jumps back to main(). */
static bool answer(const z_loaned_query_t *q, size_t len) {
    uint8_t att[33];
    const z_loaned_bytes_t *a = z_query_attachment(q);
    if (a == NULL || z_bytes_len(a) != sizeof att) return false;
    z_bytes_reader_t rd = z_bytes_get_reader(a);
    z_bytes_reader_read(&rd, att, sizeof att);
    int64_t t = (int64_t)rt_ms() * 1000000;
    memcpy(att + 8, &t, 8);
    z_owned_bytes_t body, extra;
    z_bytes_copy_from_buf(&body, buf, len + 4);
    z_bytes_copy_from_buf(&extra, att, sizeof att);
    z_query_reply_options_t opt;
    z_query_reply_options_default(&opt);
    opt.attachment = z_bytes_move(&extra);
    return z_query_reply(q, z_query_keyexpr(q), z_bytes_move(&body), &opt) == Z_OK;
}

static void answer_result(const z_loaned_query_t *q, int8_t status, const char *why) {
    ucdrBuffer w; open_writer(&w);
    ucdr_serialize_int8_t(&w, status);
    ucdr_serialize_bool(&w, status == ST_SUCCEEDED);
    ucdr_serialize_string(&w, why);
    answer(q, ucdr_buffer_length(&w));
}

static void publish_status(int8_t status) {
    ucdrBuffer w; open_writer(&w);
    ucdr_serialize_uint32_t(&w, 1);
    ucdr_serialize_array_uint8_t(&w, goal_id, 16);
    ucdr_serialize_int32_t(&w, 0); ucdr_serialize_uint32_t(&w, 0);
    ucdr_serialize_int8_t(&w, status);
    picoros_publish(&pub_status, buf, ucdr_buffer_length(&w) + 4);
}

static void on_send_goal(z_loaned_query_t *q, void *ctx) {
    (void)ctx;
    uint8_t in[128], id[16]; char object[32]; double p[3];
    uint32_t n = 0;                           /* length of the name on the wire, with its final zero */
    ucdrBuffer r;
    bool ok = read_request(q, in, sizeof in, &r) && ucdr_deserialize_array_uint8_t(&r, id, 16)
           && ucdr_deserialize_sequence_char(&r, object, sizeof object, &n)
           && n > 0 && memchr(object, 0, n) == object + n - 1             /* one zero, and that at the end */
           && ucdr_deserialize_array_double(&r, p, 3)
           && !(goal_seq && memcmp(id, goal_id, 16) == 0);                /* the goal we took last, sent again: do not carry it out twice */
    pick_cmd_t job;
    ok = ok && !active && pick_ready() && pick_plan(object, (vec3_t){ (float)p[0], (float)p[1], (float)p[2] }, &job);   /* busy or impossible: say no now */
    ucdrBuffer w; open_writer(&w);
    ucdr_serialize_bool(&w, ok);
    ucdr_serialize_int32_t(&w, (int32_t)(rt_ms() / 1000)); ucdr_serialize_uint32_t(&w, 0);
    if (!answer(q, ucdr_buffer_length(&w)) || !ok) return;     /* answer first: the arm must not move for a goal that nobody knows was accepted */
    memcpy(goal_id, id, 16);
    job.id = ++goal_seq;
    pick_cmd_publish(&job);
    active = true;
    publish_status(ST_EXECUTING);
}

static void on_get_result(z_loaned_query_t *q, void *ctx) {
    (void)ctx;
    uint8_t in[32]; ucdrBuffer r;
    bool mine = read_request(q, in, sizeof in, &r) >= 16 && goal_seq && memcmp(in + 4, goal_id, 16) == 0;
    if (mine && active) {                     /* not finished: keep the request open */
        if (holding) z_query_drop(z_query_move(&held));
        holding = z_query_take_from_loaned(&held, q) == Z_OK;
        return;
    }
    answer_result(q, mine ? final_status : ST_UNKNOWN, mine ? final_why : "unknown goal");
}

static void on_cancel(z_loaned_query_t *q, void *ctx) {
    (void)ctx;
    static const uint8_t any[16];
    uint8_t in[40]; ucdrBuffer r;
    bool ok = read_request(q, in, sizeof in, &r) >= 16 && active
           && (memcmp(in + 4, goal_id, 16) == 0 || memcmp(in + 4, any, 16) == 0);
    if (ok) pick_cancel_publish(&goal_seq);
    ucdrBuffer w; open_writer(&w);
    ucdr_serialize_int8_t(&w, ok ? 0 : 1);
    ucdr_serialize_uint32_t(&w, ok ? 1 : 0);
    if (ok) { ucdr_serialize_array_uint8_t(&w, goal_id, 16); ucdr_serialize_int32_t(&w, 0); ucdr_serialize_uint32_t(&w, 0); }
    answer(q, ucdr_buffer_length(&w));
}

static bool serve(picoros_srv_server_t *s, const char *name, const char *type, const char *hash, void (*fn)(z_loaned_query_t *, void *)) {
    s->topic = (rmw_topic_t){ .name = name, .type = type, .rihs_hash = hash };
    s->raw_handler = fn;
    return picoros_service_declare(&node, s) == PICOROS_OK;
}
static bool advertise(picoros_publisher_t *p, const char *name, const char *type, const char *hash) {
    p->topic = (rmw_topic_t){ .name = name, .type = type, .rihs_hash = hash };
    z_publisher_options_default(&p->opts);
    return picoros_publisher_declare(&node, p) == PICOROS_OK;
}

/* The link is down after this much silence. The router must talk more often: start it with a 2 s lease (see PLAN.md). */
#define LINK_SILENCE_MS 3000u
#define KEEP_ALIVE_MS 500u
static uint32_t heard_ms, spoke_ms;

bool pick_action_start(const char *locator) {
    port_reset();                             /* a restart begins with an empty pool: nothing can leak */
    memset(&srv_send, 0, sizeof srv_send); memset(&srv_cancel, 0, sizeof srv_cancel); memset(&srv_result, 0, sizeof srv_result);
    memset(&pub_feedback, 0, sizeof pub_feedback); memset(&pub_status, 0, sizeof pub_status);
    node = (picoros_node_t){ .name = "arm" };
    holding = false;
    link = (picoros_interface_t){ .mode = "client", .locator = (char *)locator };
    port_read_timeout(1000);
    if (picoros_interface_init(&link) != PICOROS_OK) return false;
    bool ok = picoros_node_init(&node) == PICOROS_OK
        && serve(&srv_send, "pick/_action/send_goal", ACT "SendGoal", H_SEND, on_send_goal)
        && serve(&srv_cancel, "pick/_action/cancel_goal", "action_msgs::srv::dds_::CancelGoal", H_CANCEL, on_cancel)
        && serve(&srv_result, "pick/_action/get_result", ACT "GetResult", H_RESULT, on_get_result)
        && advertise(&pub_feedback, "arm/pick/_action/feedback", ACT "FeedbackMessage", H_FEEDBACK)
        && advertise(&pub_status, "arm/pick/_action/status", "action_msgs::msg::dds_::GoalStatusArray", H_STATUS);
    port_read_timeout(0);
    heard_ms = spoke_ms = rt_ms();
    if (ok && goal_seq) publish_status(active ? ST_EXECUTING : final_status);     /* the last one may have gone into a dead cable */
    return ok;
}

/* Own read / keep-alive loop: the one in Pico-ROS only sends a keep-alive when a message happens to arrive. */
static bool service_link(void) {
    const z_loaned_session_t *s = picoros_session();
    if (port_frame_ready() && zp_read(s, NULL) == Z_OK) heard_ms = rt_ms();
    if (rt_ms() - spoke_ms >= KEEP_ALIVE_MS) { spoke_ms = rt_ms(); zp_send_keep_alive(s, NULL); }
    return rt_ms() - heard_ms < LINK_SILENCE_MS;
}

bool pick_action_spin(void) {
    static uint32_t seen; static pick_phase_t told;
    static const char *const names[] = { "", "approach", "descend", "grip", "lift" };
    if (!service_link()) return false;        /* the pick carries on without us */

    pick_status_t st;
    if (!active || pick_status_count() == seen) return true;
    seen = pick_status_count();
    if (!pick_status_read(&st) || st.id != goal_seq) return true;
    if (st.phase < PICK_DONE) {
        if (st.phase == told) return true;    /* one feedback message per phase */
        told = st.phase;
        ucdrBuffer w; open_writer(&w);
        ucdr_serialize_array_uint8_t(&w, goal_id, 16);
        ucdr_serialize_string(&w, names[st.phase]);
        ucdr_serialize_float(&w, st.progress);
        picoros_publish(&pub_feedback, buf, ucdr_buffer_length(&w) + 4);
        return true;
    }
    active = false; told = PICK_IDLE; final_why = st.why;
    final_status = st.phase == PICK_DONE ? ST_SUCCEEDED : st.phase == PICK_CANCELED ? ST_CANCELED : ST_ABORTED;
    publish_status(final_status);
    if (holding) {
        answer_result(z_query_loan(&held), final_status, final_why);
        z_query_drop(z_query_move(&held));    /* tells the client the reply is complete */
        holding = false;
    }
    return true;
}
