#pragma once

#include <stdint.h>

#define A740_VBLANK_PROBE_MS 150u
#define A740_VBLANK_WATCH_MS 100u

/* These are per-target states. FAILED keeps software running until the target
 * is stopped and started again by a power or topology transition. */
typedef enum {
    A740_VBLANK_OFF,
    A740_VBLANK_SOFTWARE,
    A740_VBLANK_PROBE,
    A740_VBLANK_HARDWARE,
    A740_VBLANK_FAILED
} A740_VBLANK_MODE;

typedef struct {
    A740_VBLANK_MODE mode;
    uint32_t frame;
    uint32_t proof;
    uint32_t repeated;
    uint64_t count;
    uint64_t deadline;
} A740_VBLANK;

static inline int A740VblankResourcePair(unsigned count, int exclusiveLevel, int reversed)
{
    return count >= 2u && exclusiveLevel && !reversed;
}

static inline uint32_t A740VblankPending(uint32_t status, uint32_t enabled, uint32_t owned)
{
    return status == UINT32_MAX || enabled == UINT32_MAX ? 0 : status & enabled & owned;
}

static inline void A740VblankStart(A740_VBLANK *v, int available,
                                   uint64_t now, uint64_t probeTicks)
{
    v->mode = available ? A740_VBLANK_PROBE : A740_VBLANK_SOFTWARE;
    v->proof = 0;
    v->repeated = 0;
    v->deadline = available ? now + probeTicks : 0;
}

static inline void A740VblankStop(A740_VBLANK *v)
{
    v->mode = A740_VBLANK_OFF;
    v->deadline = 0;
}

static inline int A740VblankFail(A740_VBLANK *v)
{
    if (v->mode != A740_VBLANK_PROBE && v->mode != A740_VBLANK_HARDWARE) {
        return 0;
    }
    v->mode = A740_VBLANK_FAILED;
    v->deadline = 0;
    return 1;
}

static inline int A740VblankExpire(A740_VBLANK *v, uint64_t now)
{
    return v->deadline != 0 && now >= v->deadline && A740VblankFail(v);
}

static inline int A740VblankPulse(A740_VBLANK *v, uint32_t frame,
                                  uint64_t now, uint64_t watchTicks)
{
    if (v->mode != A740_VBLANK_PROBE && v->mode != A740_VBLANK_HARDWARE) {
        return 0;
    }
    if (A740VblankExpire(v, now)) {
        return 0;
    }
    if (v->proof != 0 && frame == v->frame) {
        if (++v->repeated >= 3) {
            A740VblankFail(v);
        }
        return 0;
    }
    v->frame = frame;
    v->repeated = 0;
    ++v->count;
    if (v->mode == A740_VBLANK_PROBE) {
        if (++v->proof < 2) {
            return 0;
        }
        v->mode = A740_VBLANK_HARDWARE;
        v->deadline = now + watchTicks;
    }
    return 1;
}

/* A live IRQ with an undeliverable WDDM callback must also time out. */
static inline void A740VblankDelivered(A740_VBLANK *v, uint64_t now, uint64_t watchTicks)
{
    if (v->mode == A740_VBLANK_HARDWARE) {
        v->deadline = now + watchTicks;
    }
}

static inline int A740VblankUsesSoftware(A740_VBLANK_MODE mode)
{
    return mode == A740_VBLANK_SOFTWARE || mode == A740_VBLANK_PROBE ||
           mode == A740_VBLANK_FAILED;
}

static inline int A740VblankNeedsPrecision(A740_VBLANK_MODE first, A740_VBLANK_MODE second)
{
    return A740VblankUsesSoftware(first) || A740VblankUsesSoftware(second);
}
