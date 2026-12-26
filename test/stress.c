/* Do typed topics stay consistent when a task interrupts another mid-copy? Compared with a plain shared variable and
   with passing a pointer to the sender's stack, which GCC warns about. Here it is done on purpose. */
#pragma GCC diagnostic ignored "-Wpragmas"
#pragma GCC diagnostic ignored "-Wdangling-pointer"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#include "rt.h"
#define READS 60000
#include "board.h"
typedef struct { uint32_t w[24]; } big_t; /* 96 bytes */
TOPIC(safe, big_t)
TOPIC_STORAGE(safe);
static big_t naive;                    /* shared global, no protection */
static const big_t *volatile by_ptr;   /* pointer to the sender's stack */
#define NOINLINE __attribute__((noinline))
static uint32_t n;
static NOINLINE void publish_all(void) {
    big_t m; n++; for (int i = 0; i < 24; i++) m.w[i] = n;
    safe_publish(&m); naive = m; by_ptr = &m; }
/* High-priority sensor: runs often enough to land inside the reader's copy. */
static void sensor(void) { publish_all(); }
static NOINLINE void scribble(void) { volatile uint32_t x[40]; for (int i = 0; i < 40; i++) x[i] = 0xDEAD0000u + i; }
static bool torn(const big_t *b) { for (int i = 1; i < 24; i++) if (b->w[i] != b->w[0]) return true; return false; }
static uint32_t bad_topic, bad_naive, bad_ptr, back, reads, last;
static void hi_reader(void) { big_t b; if (safe_read(&b) && torn(&b)) bad_topic++; } /* more urgent than the writer */
static const rt_task_t tasks[] = { { hi_reader, 5, 0, 0 }, { sensor, 6, 2, 0 } };

int main(void) {
    rt_start(tasks, 2, 25000000);

    /* Replace the 1 ms tick by one every few dozen instructions, at a changing phase. */
    extern volatile uint32_t g_fast; g_fast = 1; *(volatile uint32_t *)0xE000E014u = 20u; *(volatile uint32_t *)0xE000E018u = 0;
    for (reads = 0; reads < READS; reads++) {
        big_t b; if (!safe_read(&b)) continue;
        if (torn(&b)) bad_topic++;
        if (b.w[0] < last) back++;
        last = b.w[0];
        big_t c = naive; RT_BARRIER(); if (torn(&c)) bad_naive++;
        const big_t *p = by_ptr; scribble(); if (p) { big_t d = *p; RT_BARRIER(); if (torn(&d) || d.w[0] == 0 || d.w[0] > n) bad_ptr++; }
    }
    board_log("reads %lu, publishes %lu\n", (unsigned long)reads, (unsigned long)n);
    board_log("typed topic      : %lu corrupted, %lu went back in time\n", (unsigned long)bad_topic, (unsigned long)back);
    board_log("plain shared var : %lu corrupted\n", (unsigned long)bad_naive);
    board_log("stack pointer    : %lu corrupted\n", (unsigned long)bad_ptr);
    board_log(bad_topic || back || !bad_naive ? "FAILED\n" : "PASSED\n"); /* the plain variable must break, or the test is too gentle */
    return 0;
}
