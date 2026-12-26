/* The whole OS interface: periodic tasks and typed topics.
   A task is a function that runs to completion as an interrupt. More urgent tasks interrupt less urgent ones.
   All tasks share one stack. main() is the background: it runs whenever no task does. */
#ifndef RT_H
#define RT_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ---- topics: the newest value of one type. One writer, any number of readers, interrupts are never switched off ----
   TOPIC(name, type) in a header gives you name_publish(const type *), name_read(type *) and name_count().
   TOPIC_STORAGE(name) goes in exactly one .c file. The topic owns the memory and readers get a copy, so a message
   may live on the sender's stack; a pointer to it must never be stored.
   The writer fills the slot nobody is reading, then flips the index. A reader interrupted by two or more publishes
   copies again. */
#define RT_BARRIER() __asm__ volatile("" ::: "memory")
#define TOPIC(name, type)                                                      \
    typedef struct { volatile uint32_t seq; type slot[2]; } name##_topic_t;    \
    extern name##_topic_t name##_topic;                                        \
    static inline void name##_publish(const type *msg) {                       \
        uint32_t s = name##_topic.seq;                                         \
        name##_topic.slot[(s + 1u) & 1u] = *msg;                               \
        RT_BARRIER();                                                          \
        name##_topic.seq = s + 1u;                                             \
    }                                                                          \
    static inline bool name##_read(type *out) { /* false until published */    \
        uint32_t s;                                                            \
        do {                                                                   \
            s = name##_topic.seq;                                              \
            RT_BARRIER();                                                      \
            *out = name##_topic.slot[s & 1u];                                  \
            RT_BARRIER();                                                      \
        } while (name##_topic.seq - s > 1u);                                   \
        return s != 0u;                                                        \
    }                                                                          \
    static inline uint32_t name##_count(void) { return name##_topic.seq; }
#define TOPIC_STORAGE(name) name##_topic_t name##_topic

/* ---- tasks ---- */
typedef struct {
    void (*run)(void);
    uint8_t irq;        /* an interrupt line the board does not use */
    uint8_t priority;   /* 0 = most urgent; keep 1 free for the UART */
    uint16_t period_ms; /* 0 = only when rt_wake() is called */
} rt_task_t;

void rt_start(const rt_task_t *tasks, unsigned count, uint32_t cpu_hz); /* the array must stay valid */
void rt_wake(unsigned task_index);                                      /* from any task or interrupt */
uint32_t rt_ms(void);                                                   /* milliseconds since rt_start() */
void rt_dispatch(void);                                                 /* put this in the vector table for every task interrupt */
void rt_tick(void);                                                     /* once per millisecond; SysTick does it by default */
#endif
