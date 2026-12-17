#ifndef A740_PREEMPT_H
#define A740_PREEMPT_H

#include <stdint.h>
#include "a740_sched.h"

#define A740_CP_RB_BASE_LO 0x0800u
#define A740_CP_RB_BASE_HI 0x0801u
#define A740_CP_RB_RPTR    0x0806u
#define A740_CP_RB_WPTR    0x0807u
#define A740_CP_IB1_REM_SIZE 0x092au
#define A740_SWITCH_CNTL   0x08a0u
#define A740_SWITCH_STOP   0x1u
#define A740_SWITCH_ERROR  0x2u
#define A740_SWITCH_BUSY   0x10u
#define A740_SWITCH_ACTIVE (A740_SWITCH_STOP | A740_SWITCH_BUSY)
#define A740_RING_SAMPLE_RETRIES 4u
#define A740_NO_RING       UINT32_MAX
#define A740_RBBM_INT_CLEAR  0x0037u
#define A740_RBBM_INT_MASK   0x0038u
#define A740_RBBM_INT_STATUS 0x0201u
#define A740_RBBM_INT_FENCE_BITS (1u << 20)

/* One protocol for an entire CP lifetime. A suspended ring must be
 * restored under the same policy even on a lower-priority switch. */
typedef enum {
    A740_SWITCH_BIN,
    A740_SWITCH_RING,
    A740_SWITCH_SINGLE
} A740_SWITCH_MODE;

static inline uint32_t A740SwitchControl(A740_SWITCH_MODE mode)
{
    if (mode == A740_SWITCH_BIN)
        return A7XX_CP_CTX_SW_CNTL_STOP | A7XX_CP_CTX_SW_CNTL_LEVEL_BIN |
               A7XX_CP_CTX_SW_CNTL_USES_GMEM | A7XX_CP_CTX_SW_CNTL_SKIP_SAVE_REST;
    return mode == A740_SWITCH_RING ? A7XX_CP_CTX_SW_CNTL_STOP : 0u;
}

static inline A740_SWITCH_MODE A740SwitchFallback(A740_SWITCH_MODE mode)
{
    return mode == A740_SWITCH_BIN ? A740_SWITCH_RING : A740_SWITCH_SINGLE;
}

/* BR writes this word only after installing the page table and pseudo
 * registers, then clears it after both threads leave the list. */
#define A740_IB_MARKER_DWORDS 4u
static inline void A740WriteIbMarker(volatile uint32_t *ring, uint32_t mask,
                                     uint32_t start, uint64_t address, uint32_t seq)
{
    ring[start & mask] = A740Pm4Type7(A740_CP_MEM_WRITE, 3u);
    ring[(start + 1u) & mask] = (uint32_t)address;
    ring[(start + 2u) & mask] = (uint32_t)(address >> 32);
    ring[(start + 3u) & mask] = seq;
}

/* A restored IB can render several tiles without consuming a ring dword.
 * Only accept forward IB progress within the same BR-marked submission.
 * This does not relax the BR/BV yield-crossing checks. */
static inline int A740ResumedIbAdvanced(uint32_t entry, uint32_t prior,
                                        uint32_t live, uint32_t remaining)
{
    return entry != 0u && entry == live && prior != UINT32_MAX &&
           remaining != 0u && remaining < prior;
}

/* Interrupt-synchronized. Measure from the first queued high-priority
 * packet to confirmed ownership, including deferrals before STOP. */
typedef struct {
    uint64_t total, peak;
    uint32_t count, over8ms, over16ms, over33ms, inFlight;
} A740_RING_WAITS;

static inline void A740RingWaitBegin(int64_t *queued, int64_t now)
{
    if (!*queued) *queued = now;
}

static inline void A740RingWaitEnd(A740_RING_WAITS *w, int64_t *queued,
                                   int64_t now, int64_t frequency, uint32_t activeIb)
{
    int64_t start = *queued;
    *queued = 0;
    if (start <= 0 || start > now || frequency <= 0) return;
    uint64_t dt = (uint64_t)(now - start);
    w->count++;
    if (activeIb) w->inFlight++;
    w->total += dt;
    if (dt > w->peak) w->peak = dt;
    if (dt > (uint64_t)frequency / 120u) w->over8ms++;
    if (dt > (uint64_t)frequency / 60u) w->over16ms++;
    if (dt > (uint64_t)frequency / 30u) w->over33ms++;
}

typedef struct {
    uint64_t base;
    uint32_t cntl;
    uint32_t cntl_before;
    int stable;
} A740_RING_SAMPLE;

typedef uint32_t (*A740_READ_REG)(void *ctx, uint32_t reg);
typedef void (*A740_WRITE_REG)(void *ctx, uint32_t reg, uint32_t value);
typedef void (*A740_MMIO_BARRIER)(void *ctx);

static inline uint32_t A740MaskAndClearRbbm(A740_READ_REG read, A740_WRITE_REG write,
                                            A740_MMIO_BARRIER barrier, void *ctx)
{
    write(ctx, A740_RBBM_INT_MASK, 0u);
    barrier(ctx);
    uint32_t mask = read(ctx, A740_RBBM_INT_MASK);
    write(ctx, A740_RBBM_INT_CLEAR, UINT32_MAX);
    barrier(ctx);
    (void)read(ctx, A740_RBBM_INT_STATUS);
    return mask;
}

static inline A740_RING_SAMPLE A740ReadRingSample(A740_READ_REG read, void *ctx)
{
    const uint32_t switch_bits = A740_SWITCH_ACTIVE | A740_SWITCH_ERROR;
    A740_RING_SAMPLE sample;
    for (unsigned attempt = 0; attempt <= A740_RING_SAMPLE_RETRIES; attempt++) {
        uint32_t before = read(ctx, A740_SWITCH_CNTL);
        uint32_t lo = read(ctx, A740_CP_RB_BASE_LO);
        uint32_t hi = read(ctx, A740_CP_RB_BASE_HI);
        uint32_t after_lo = read(ctx, A740_CP_RB_BASE_LO);
        uint32_t after_hi = read(ctx, A740_CP_RB_BASE_HI);
        uint32_t after = read(ctx, A740_SWITCH_CNTL);
        sample.base = ((uint64_t)after_hi << 32) | after_lo;
        sample.cntl_before = before;
        sample.cntl = after;
        /* SQE keeps bit 4 (BUSY) set after STOP clears until the switch epilogue finishes. */
        sample.stable = before != UINT32_MAX && after != UINT32_MAX &&
                        (before & switch_bits) == (after & switch_bits) &&
                        lo == after_lo && hi == after_hi && sample.base != UINT64_MAX;
        if (sample.stable) {
            break;
        }
    }
    return sample;
}

typedef enum {
    A740_SWITCH_WAIT,
    A740_SWITCH_ARMED,
    A740_SWITCH_COMPLETE,
    A740_SWITCH_FAULT
} A740_SWITCH_RESULT;

static inline int A740CanCheckSwitch(int state, int trigger_readback)
{
    /* An IRQ/poll can observe ARMING before the trigger has reached the device. */
    return state == A740_PREEMPT_TRIGGERED || state == A740_PREEMPT_VERIFY ||
           (state == A740_PREEMPT_START && trigger_readback);
}

static inline A740_SWITCH_RESULT A740CheckSwitch(
    A740_RING_SAMPLE sample, uint64_t expected_base, uint32_t record_error,
    uint32_t generation, uint32_t observed_generation, int completion_allowed)
{
    if (generation != observed_generation || !completion_allowed || !sample.stable) {
        return A740_SWITCH_WAIT;
    }
    if (record_error || (sample.cntl & A740_SWITCH_ERROR)) {
        return A740_SWITCH_FAULT;
    }
    if (sample.cntl & A740_SWITCH_ACTIVE) {
        return A740_SWITCH_ARMED;
    }
    return sample.base == expected_base ? A740_SWITCH_COMPLETE : A740_SWITCH_WAIT;
}

/* Hardware acknowledgement is sampled again after each STOP write. */
static inline int A740CanRepairStop(A740_RING_SAMPLE sample, uint64_t expected_base,
                                   uint32_t errors, uint64_t elapsed_ms,
                                   uint32_t rptr, uint32_t wptr, uint32_t rbbm)
{
    return sample.stable && sample.base == expected_base && expected_base != 0 &&
           (sample.cntl & (A740_SWITCH_ACTIVE | A740_SWITCH_ERROR)) == A740_SWITCH_STOP &&
           errors == 0 && elapsed_ms >= 2 && rptr != UINT32_MAX && rptr == wptr &&
           (rbbm & ~1u) == 0;
}

/* STOP can be reasserted only after the same source is observed inactive. */
static inline int A740CanRearmStop(A740_RING_SAMPLE sample, uint64_t source_base)
{
    return sample.stable && sample.base == source_base && source_base != 0 &&
           (sample.cntl & (A740_SWITCH_ACTIVE | A740_SWITCH_ERROR)) == 0;
}

static inline uint64_t A740FenceRingTag(uint32_t fence, uint32_t ring)
{
    return ((uint64_t)fence << 32) | ring;
}

static inline uint32_t A740FenceTaggedRing(uint64_t tag, uint32_t fence, uint32_t active_rings)
{
    uint32_t ring = (uint32_t)tag;
    return fence != 0 && (uint32_t)(tag >> 32) == fence && ring < active_rings
           ? ring : A740_NO_RING;
}

static inline int A740RingIsOwned(A740_RING_SAMPLE sample, uint64_t expected_base,
                                uint32_t owner, uint32_t ring, int switch_idle)
{
    return switch_idle && owner == ring && sample.stable && sample.base == expected_base &&
           (sample.cntl & (A740_SWITCH_ACTIVE | A740_SWITCH_ERROR)) == 0;
}

static inline int A740ContextStillOwned(uint32_t captured_gen, uint32_t current_gen,
                                       int verified_owner)
{
    return captured_gen == current_gen && verified_owner;
}

static inline int A740SyncSucceeded(int status_success, int callback_result)
{
    return status_success && callback_result;
}

typedef struct {
    uint32_t mask;
    uint32_t clear;
} A740_FENCE_IRQ_ACK;

static inline A740_FENCE_IRQ_ACK A740FenceIrqAck(uint32_t mask, uint32_t status)
{
    A740_FENCE_IRQ_ACK ack = {
        mask & ~A740_RBBM_INT_FENCE_BITS,
        status != UINT32_MAX ? status & A740_RBBM_INT_FENCE_BITS : 0u
    };
    return ack;
}

static inline uint32_t A740SmmuFaultBits(uint32_t fsr)
{
    /* ARM SMMUv2 CBn_FSR: MULTI, SS, UUT, ASF, TLBLKF, TLBMCF, EF, PF, AFF, TF. */
    return fsr & ((3u << 30) | 0x1feu);
}

#endif
