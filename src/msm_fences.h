#pragma once

#include "a740_sched.h"

/* A fence orders work only within its ring. Keep a separate slot for
 * implicit users known only by ASID, without replacing a ring dependency. */
typedef struct {
    uint32_t ring[A740_NR_RINGS];
    uint32_t implicit;
} MSM_BO_FENCES;

static inline void MsmTrackFence(MSM_BO_FENCES *set, uint32_t ring, uint32_t seq)
{
    uint32_t *last = ring < A740_NR_RINGS ? &set->ring[ring] : &set->implicit;
    if (seq && (!*last || (int32_t)(seq - *last) > 0)) *last = seq;
}

static inline uint32_t MsmPendingFence(const MSM_BO_FENCES *set, int (*done)(uint32_t))
{
    uint32_t extra = set->implicit;
    for (uint32_t r = 0; r < A740_NR_RINGS; ++r) {
        uint32_t seq = set->ring[r];
        if (seq && !done(seq)) return seq;
        if (seq == extra) extra = 0;
    }
    return extra && !done(extra) ? extra : 0;
}
