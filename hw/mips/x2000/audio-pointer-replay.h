/* Explicit qtest read-view replay, not bus timing or an electrical model. */
#ifndef Q2_AUDIO_POINTER_REPLAY_H
#define Q2_AUDIO_POINTER_REPLAY_H
#include <stdint.h>
#include <stdbool.h>
struct Q2PointerReplay {
    uint32_t base, requests, completed, aborted, mismatches;
    unsigned state, next; /* 0 idle, 1 active, 2 complete, 3 aborted */
};
static inline bool q2_pointer_replay_arm(struct Q2PointerReplay *s,
                                       uint32_t base, bool qtest, bool idle)
{
    if (!qtest || !idle || s->state || (base & 3) ||
        base > UINT32_MAX - 14304 || s->requests == UINT32_MAX) {
        return false;
    }
    s->base = base;
    s->next = 0;
    s->state = 1;
    s->requests++;
    return true;
}
static inline void q2_pointer_replay_abort(struct Q2PointerReplay *s)
{
    if (s->state == 1) {
        s->state = 3;
        s->aborted++;
    }
}
static inline void q2_pointer_replay_clear(struct Q2PointerReplay *s)
{
    q2_pointer_replay_abort(s);
    s->state = s->next = 0; /* lifetime outcomes remain observable */
}
static inline bool q2_pointer_replay_read(struct Q2PointerReplay *s,
                                         uint64_t off, unsigned size,
                                         uint32_t *value)
{
    static const unsigned fifo_bytes[3] = {60, 64, 56};
    if (s->state != 1) {
        return false;
    }
    if (size != 4 || off != (s->next % 3 == 1 ? 0x100c : 0)) {
        s->mismatches++;
        q2_pointer_replay_abort(s);
        return false;
    }
    *value = s->next % 3 == 1 ? (fifo_bytes[s->next / 3] / 4) << 16 :
                              s->base + 14304;
    if (++s->next == 9) {
        s->state = 2;
        s->completed++;
    }
    return true;
}
#endif
