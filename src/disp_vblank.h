#pragma once

#include <stdint.h>

#define A740_VBLANK_PROBE_MS 150u
#define A740_VBLANK_WATCH_MS 100u

/* Each target keeps its own producer. A timeout on a previously working
 * line permits one fresh probe while the software timer remains active. */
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
    uint32_t reprobed;
    uint32_t lastIrql;
    uint32_t lastMessage;
    uint32_t activeLines;
    uint32_t pendingAtExpiry;
    uint64_t count;
    uint64_t deadline;
    uint64_t started;
    uint64_t lastPulse;
    uint64_t lastDelivery;
    uint64_t firstFallback;
} A740_VBLANK;

static inline int A740VblankResourcePair(unsigned count, int exclusiveLevel, int reversed)
{
    return count >= 2u && exclusiveLevel && !reversed;
}

enum {
    A740_IRQ_UNKNOWN = 0u,
    A740_IRQ_KGSL = 1u,
    A740_IRQ_DPU = 2u
};

/* A higher-priority level can preempt a lower ISR. In that case both
 * sources can be active but only the higher line may be acknowledged.
 * Raw GSIs (rather than translated IRQLs) do not identify a priority. */
static inline unsigned A740InterruptLine(unsigned level, unsigned kgsl, unsigned dpu,
                                         unsigned active)
{
    int priorities = kgsl && dpu && kgsl <= 15u && dpu <= 15u;
    if (priorities) {
        if (level == kgsl && level < dpu) return A740_IRQ_KGSL;
        if (level == dpu && level < kgsl) return A740_IRQ_DPU;
    }
    if (active == A740_IRQ_KGSL || active == A740_IRQ_DPU) return active;
    if (priorities && active == (A740_IRQ_KGSL | A740_IRQ_DPU)) {
        if (level == dpu && dpu > kgsl) return A740_IRQ_DPU;
        if (level == kgsl && kgsl > dpu) return A740_IRQ_KGSL;
    }
    return A740_IRQ_UNKNOWN;
}

static inline uint32_t A740VblankPending(uint32_t status, uint32_t enabled, uint32_t owned)
{
    return status == UINT32_MAX || enabled == UINT32_MAX ? 0 : status & enabled & owned;
}

static inline void A740VblankStart(A740_VBLANK *v, int available,
                                   uint64_t now, uint64_t probeTicks)
{
    v->mode = available ? A740_VBLANK_PROBE : A740_VBLANK_SOFTWARE;
    v->started = now;
    v->lastIrql = 0;
    v->lastMessage = 0;
    v->activeLines = 0;
    v->pendingAtExpiry = 0;
    v->lastPulse = 0;
    v->lastDelivery = 0;
    v->firstFallback = 0;
    v->frame = 0;
    v->proof = 0;
    v->repeated = 0;
    v->reprobed = 0;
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
    v->lastPulse = now;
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
    if (v->mode == A740_VBLANK_HARDWARE && now >= v->started) {
        v->lastDelivery = now;
        v->deadline = now + watchTicks;
        /* A second, independent outage may occur long after a successful
         * repair. Keep the one-shot limit for a line that merely flaps. */
        if (v->reprobed && now - v->started >= 10u * watchTicks)
            v->reprobed = 0;
    }
}

/* A previously identified DPU line has stopped delivering while the panel
 * continues scanning. Never touch a shared line, an unproven source, or
 * a pulse whose WDDM notification is still outstanding. */
static inline int A740VblankLostLine(const A740_VBLANK *v, uint32_t bit,
                                     uint32_t enabled, uint32_t status, uint32_t frame)
{
    return v->mode == A740_VBLANK_FAILED && !v->reprobed &&
           (v->activeLines & A740_IRQ_DPU) && v->lastPulse &&
           v->lastDelivery >= v->lastPulse && enabled == bit &&
           A740VblankPending(status, enabled, bit) && frame != UINT32_MAX && frame != v->frame;
}

/* Only the first successful software callback after a fault wakes the
 * diagnostic worker. A completion from a previous power cycle is stale. */
static inline int A740VblankFallbackDelivered(A740_VBLANK *v, uint64_t now)
{
    if (v->mode != A740_VBLANK_FAILED || now < v->started || v->firstFallback != 0)
        return 0;
    v->firstFallback = now;
    return 1;
}

/* Called with the target locked after the first software notification.
 * An advancing frame counter proves the interface is still scanning. Never
 * re-arm a stuck level, an unproven interrupt or a failing WDDM callback. */
static inline int A740VblankReprobe(A740_VBLANK *v, int timedOut, uint32_t frame,
                                    uint64_t now, uint64_t probeTicks)
{
    if (v->mode != A740_VBLANK_FAILED || !timedOut || v->reprobed ||
        !v->firstFallback || now < v->firstFallback || !v->lastDelivery ||
        v->lastDelivery < v->lastPulse || frame == UINT32_MAX || frame == v->frame)
        return 0;
    A740VblankStart(v, 1, now, probeTicks);
    v->reprobed = 1;
    return 1;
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
