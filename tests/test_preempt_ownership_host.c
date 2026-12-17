#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "a740_preempt.h"

#define RING0 UINT64_C(0x0001ff8002000000)
#define RING2 UINT64_C(0x0001ff8002010000)
#define RING0_TAIL 0x0760u
#define RING2_TAIL 0x0effu

typedef struct {
    uint32_t reg;
    uint32_t value;
} RegRead;

typedef struct {
    const RegRead *reads;
    unsigned count;
    unsigned next;
    bool repeat;
} Mmio;

static uint32_t read_reg(void *context, uint32_t reg)
{
    Mmio *mmio = context;
    unsigned passes = mmio->repeat ? 1u + A740_RING_SAMPLE_RETRIES : 1u;
    assert(mmio->next < mmio->count * passes);
    const RegRead *read = &mmio->reads[mmio->next++ % mmio->count];
    assert(read->reg == reg);
    return read->value;
}

#define RING_READS(before, first, last, after) \
    { A740_SWITCH_CNTL, (before) }, \
    { A740_CP_RB_BASE_LO, (uint32_t)(first) }, \
    { A740_CP_RB_BASE_HI, (uint32_t)((first) >> 32) }, \
    { A740_CP_RB_BASE_LO, (uint32_t)(last) }, \
    { A740_CP_RB_BASE_HI, (uint32_t)((last) >> 32) }, \
    { A740_SWITCH_CNTL, (after) }

static A740_RING_SAMPLE sample(uint32_t before, uint64_t first_base,
                               uint64_t last_base, uint32_t after)
{
    const RegRead reads[] = { RING_READS(before, first_base, last_base, after) };
    Mmio mmio = { reads, sizeof(reads) / sizeof(reads[0]), 0u, true };
    A740_RING_SAMPLE result = A740ReadRingSample(read_reg, &mmio);
    unsigned passes = result.stable ? 1u : 1u + A740_RING_SAMPLE_RETRIES;
    assert(mmio.next == mmio.count * passes);
    return result;
}

typedef struct {
    uint32_t generation;
    uint32_t owner;
    uint32_t completions;
    uint32_t published_wptr;
    uint32_t submitted_fence;
    uint32_t fence_ring;
    uint32_t hardware_wptr;
    int state;
    bool pending;
} Queue;

static void complete(Queue *q, A740_RING_SAMPLE hw, uint32_t observed_generation,
                     bool trigger_readback, uint32_t error)
{
    bool allowed = A740CanCheckSwitch(q->state, trigger_readback);
    A740_SWITCH_RESULT result = A740CheckSwitch(hw, RING2, error, q->generation,
                                               observed_generation, allowed);
    switch (result) {
    case A740_SWITCH_COMPLETE:
        q->state = A740_PREEMPT_NONE;
        q->owner = 2u;
        q->completions++;
        break;
    case A740_SWITCH_ARMED:
        q->state = A740_PREEMPT_TRIGGERED;
        break;
    case A740_SWITCH_FAULT:
        q->state = A740_PREEMPT_FAULTED;
        break;
    case A740_SWITCH_WAIT:
        if (q->state == A740_PREEMPT_START && trigger_readback) {
            q->state = A740_PREEMPT_VERIFY;
        }
        break;
    }
}

static void publish(Queue *q, A740_RING_SAMPLE hw)
{
    if (q->pending && A740RingIsOwned(hw, RING2, q->owner, 2u,
                                    q->state == A740_PREEMPT_NONE)) {
        q->hardware_wptr = q->published_wptr;
        q->pending = false;
    }
}

static void test_write_before_reconcile_and_stale_irq(void)
{
    Queue q = { .generation = 41u, .owner = A740_NO_RING, .state = A740_PREEMPT_START,
                .published_wptr = RING2_TAIL, .hardware_wptr = RING0_TAIL, .pending = true };
    A740_RING_SAMPLE source = sample(0, RING0, RING0, 0);
    A740_RING_SAMPLE target = sample(0, RING2, RING2, 0);

    /* Submit has staged Ring 2 while the trigger has published START but not written STOP. */
    complete(&q, source, 41u, false, 0);
    complete(&q, target, 41u, false, 0);
    publish(&q, source);
    assert(q.state == A740_PREEMPT_START && q.owner == A740_NO_RING && q.completions == 0);
    assert(q.hardware_wptr == RING0_TAIL && q.pending);

    /* A failed/unlatched write and an old CP_SW cannot complete this generation. */
    complete(&q, source, 41u, true, 0);
    assert(q.state == A740_PREEMPT_VERIFY);
    complete(&q, source, 41u, false, 0);
    complete(&q, target, 40u, false, 0);
    assert(q.state == A740_PREEMPT_VERIFY && q.completions == 0);
    complete(&q, sample(1, RING0, RING0, 1), 41u, false, 0);
    assert(q.state == A740_PREEMPT_TRIGGERED);
    complete(&q, target, 41u, false, 0);
    complete(&q, target, 41u, false, 0);
    assert(q.state == A740_PREEMPT_NONE && q.owner == 2u && q.completions == 1);

    /* A cached owner is insufficient for the WPTR gate, even after a valid completion. */
    publish(&q, source);
    publish(&q, sample(1, RING2, RING2, 1));
    assert(q.hardware_wptr == RING0_TAIL && q.pending);
    publish(&q, target);
    assert(q.hardware_wptr == RING2_TAIL && !q.pending);
}

static void test_readback_and_base_ordering(void)
{
    Queue q = { .generation = 7u, .owner = A740_NO_RING, .state = A740_PREEMPT_START };
    A740_RING_SAMPLE target = sample(0, RING2, RING2, 0);
    complete(&q, target, 7u, true, 0);
    assert(q.owner == 2u && q.completions == 1);

    q = (Queue){ .generation = 8u, .owner = A740_NO_RING, .state = A740_PREEMPT_TRIGGERED };
    A740_RING_SAMPLE samples[] = {
        sample(1, RING0, RING2, 1),                       /* BASE changes before STOP clears */
        sample(1, RING2, RING2, 0),                       /* STOP changes between reads */
        sample(0, RING0, RING0, 0),                       /* STOP clears before BASE changes */
        sample(0, RING0, RING2, 0),                       /* BASE changes with STOP already clear */
        sample(0, RING2 ^ (UINT64_C(1) << 32), RING2, 0),  /* High dword changes */
        sample(UINT32_MAX, UINT64_MAX, UINT64_MAX, UINT32_MAX)
    };
    for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        complete(&q, samples[i], 8u, false, 0);
        assert(q.owner == A740_NO_RING && q.completions == 0);
    }
    complete(&q, sample(1, RING2, RING2, 1), 8u, false, 0);
    assert(q.state == A740_PREEMPT_TRIGGERED && q.completions == 0);
    complete(&q, target, 8u, false, 1u);
    assert(q.state == A740_PREEMPT_FAULTED && q.completions == 0);
    q.state = A740_PREEMPT_VERIFY;
    complete(&q, sample(2, RING2, RING2, 2), 8u, false, 0);
    assert(q.state == A740_PREEMPT_FAULTED && q.completions == 0);
    assert(!A740RingIsOwned(target, 0x02010000u, 2u, 2u, true));
    assert(!A740RingIsOwned(target, RING2, 2u, 2u, false));
}

static void test_bit4_busy_blocks_early_completion(void)
{
    Queue q = { .generation = 5338u, .owner = A740_NO_RING, .state = A740_PREEMPT_START,
                .published_wptr = RING2_TAIL, .hardware_wptr = RING0_TAIL, .pending = true };
    /* Trigger readback sees STOP|BUSY (0x11) on source ring. */
    complete(&q, sample(0x11u, RING0, RING0, 0x11u), 5338u, true, 0);
    assert(q.state == A740_PREEMPT_TRIGGERED && q.owner == A740_NO_RING && q.completions == 0u);

    /* Mid-switch poll sees STOP cleared and CP_RB_BASE already pointing at RING2,
     * but bit 4 (BUSY=0x10) is still asserted while SQE finishes its epilogue.
     * Completing here would allow an immediate reverse trigger while SQE is busy. */
    A740_RING_SAMPLE busy = sample(0x10u, RING2, RING2, 0x10u);
    assert(busy.stable);
    complete(&q, busy, 5338u, false, 0);
    assert(q.state == A740_PREEMPT_TRIGGERED && q.owner == A740_NO_RING && q.completions == 0u);
    assert(!A740RingIsOwned(busy, RING2, 2u, 2u, true));
    publish(&q, busy);
    assert(q.hardware_wptr == RING0_TAIL && q.pending);

    /* Tearing read across BUSY 0x10 -> 0x00 must be rejected as unstable. */
    A740_RING_SAMPLE tear = sample(0x10u, RING2, RING2, 0x0u);
    assert(!tear.stable);
    complete(&q, tear, 5338u, false, 0);
    assert(q.state == A740_PREEMPT_TRIGGERED && q.owner == A740_NO_RING && q.completions == 0u);

    /* Only once STOP and BUSY are both 0 (cntl == 0x00) may the switch complete. */
    A740_RING_SAMPLE done = sample(0x0u, RING2, RING2, 0x0u);
    assert(done.stable);
    complete(&q, done, 5338u, false, 0);
    assert(q.state == A740_PREEMPT_NONE && q.owner == 2u && q.completions == 1u);
    assert(A740RingIsOwned(done, RING2, q.owner, 2u, true));
    publish(&q, done);
    complete(&q, done, 5338u, false, 0); /* Late CP_SW after clean poll completion is a no-op. */
    assert(q.hardware_wptr == RING2_TAIL && !q.pending && q.completions == 1u);
}

static void test_sample_retries(void)
{
    const RegRead stop_reads[] = {
        RING_READS(0x11u, RING2, RING2, 0x10u),
        RING_READS(0x10u, RING2, RING2, 0u),
        RING_READS(0u, RING2, RING2, 0u)
    };
    const RegRead base_reads[] = {
        RING_READS(0u, RING0, RING2, 0u),
        RING_READS(0u, RING2, RING2, 0u)
    };
    const RegRead error_reads[] = {
        RING_READS(2u, RING2, RING2, 0u),
        RING_READS(0u, RING2, RING2, 0u)
    };
    Mmio scripts[] = {
        { stop_reads, sizeof(stop_reads) / sizeof(stop_reads[0]), 0u, false },
        { base_reads, sizeof(base_reads) / sizeof(base_reads[0]), 0u, false },
        { error_reads, sizeof(error_reads) / sizeof(error_reads[0]), 0u, false }
    };
    for (unsigned i = 0; i < sizeof(scripts) / sizeof(scripts[0]); i++) {
        A740_RING_SAMPLE hw = A740ReadRingSample(read_reg, &scripts[i]);
        assert(scripts[i].next == scripts[i].count);
        assert(hw.stable && A740RingIsOwned(hw, RING2, 2u, 2u, true));
    }
    assert(!sample(0u, RING0, RING2, 0u).stable);
}

static bool mock_synchronized_submit(Queue *q, bool nt_success, bool sync_ret)
{
    if (!A740SyncSucceeded(nt_success, sync_ret)) {
        return false;
    }
    q->published_wptr = RING2_TAIL;
    q->submitted_fence++;
    q->fence_ring = 2u;
    q->pending = true;
    return true;
}

static void test_sync_failure_and_context_revalidation(void)
{
    Queue q = { .published_wptr = 0x0e9du, .submitted_fence = 12190u,
                .fence_ring = 0u, .hardware_wptr = RING0_TAIL };
    assert(!mock_synchronized_submit(&q, false, false));
    assert(!mock_synchronized_submit(&q, false, true));
    assert(!mock_synchronized_submit(&q, true, false));
    assert(q.published_wptr == 0x0e9du && q.submitted_fence == 12190u && q.fence_ring == 0u);
    assert(q.hardware_wptr == RING0_TAIL && !q.pending);
    assert(mock_synchronized_submit(&q, true, true));
    assert(q.published_wptr == RING2_TAIL && q.submitted_fence == 12191u && q.fence_ring == 2u);
    assert(A740ContextStillOwned(55u, 55u, true));
    assert(!A740ContextStillOwned(55u, 56u, true));
    assert(!A740ContextStillOwned(55u, 55u, false));
}

static void test_irq_ack_and_smmu_format(void)
{
    uint32_t pending = 0x00100100u;
    A740_FENCE_IRQ_ACK ack = A740FenceIrqAck(0x11900302u, pending);
    assert(ack.mask == 0x11800302u && ack.clear == 0x00100000u);
    pending &= ~ack.clear; /* W1C */
    assert(pending == 0x100u);
    ack = A740FenceIrqAck(0x11900302u, 0x00900300u);
    assert(ack.clear == 0x00100000u && (0x00900300u & ~ack.clear) == 0x00800300u);
    assert(A740FenceIrqAck(0x11900302u, UINT32_MAX).clear == 0u);
    assert(A740SmmuFaultBits(0x400u) == 0u);
    assert(A740SmmuFaultBits(0x600u) == 0u);
    assert(A740SmmuFaultBits(0x402u) == 2u);
    assert(A740SmmuFaultBits(0xc00005feu) == 0xc00001feu);
}

typedef struct {
    uint32_t step;
    uint32_t mask;
    uint32_t status;
    bool mask_write_accepted;
} IrqMmio;

static void irq_write(void *context, uint32_t reg, uint32_t value)
{
    IrqMmio *mmio = context;
    switch (mmio->step++) {
    case 0u:
        assert(reg == A740_RBBM_INT_MASK && value == 0u);
        if (mmio->mask_write_accepted) mmio->mask = value;
        break;
    case 3u:
        assert(reg == A740_RBBM_INT_CLEAR && value == UINT32_MAX);
        mmio->status &= ~value;
        break;
    default:
        assert(false);
    }
}

static void irq_barrier(void *context)
{
    IrqMmio *mmio = context;
    assert(mmio->step == 1u || mmio->step == 4u);
    mmio->step++;
}

static uint32_t irq_read(void *context, uint32_t reg)
{
    IrqMmio *mmio = context;
    if (mmio->step++ == 2u) {
        assert(reg == A740_RBBM_INT_MASK);
        return mmio->mask;
    }
    assert(mmio->step == 6u && reg == A740_RBBM_INT_STATUS);
    return mmio->status;
}

static void test_irq_shutdown_order(void)
{
    IrqMmio mmio = { 0u, 0x11900302u, 0x00100100u, true };
    assert(A740MaskAndClearRbbm(irq_read, irq_write, irq_barrier, &mmio) == 0u);
    assert(mmio.step == 6u && mmio.mask == 0u && mmio.status == 0u);
    mmio = (IrqMmio){ 0u, 0x11900302u, 0x00100100u, false };
    assert(A740MaskAndClearRbbm(irq_read, irq_write, irq_barrier, &mmio) == 0x11900302u);
    assert(mmio.step == 6u && mmio.status == 0u);
}

static void test_stop_repair_and_ring_tags(void)
{
    A740_RING_SAMPLE parked = sample(A740_SWITCH_STOP, RING2, RING2, A740_SWITCH_STOP);
    assert(!A740CanRepairStop(parked, RING2, 0, 1, 9, 9, 1));
    assert(!A740CanRepairStop(parked, RING0, 0, 2, 9, 9, 1));
    assert(!A740CanRepairStop(parked, RING2, 1, 2, 9, 9, 1));
    assert(!A740CanRepairStop(parked, RING2, 0, 2, 10, 9, 1));
    assert(!A740CanRepairStop(parked, RING2, 0, 2, 9, 9, 5));
    assert(A740CanRepairStop(parked, RING2, 0, 2, 9, 9, 1));
    assert(!A740CanRearmStop(parked, RING2));
    assert(!A740CanRearmStop(sample(0, RING0, RING2, 0), RING0));
    assert(!A740CanRearmStop(sample(0, RING2, RING2, 0), RING0));
    assert(A740CanRearmStop(sample(0, RING0, RING0, 0), RING0));
    A740_RING_SAMPLE epilogue = sample(A740_SWITCH_BUSY, RING2, RING2, A740_SWITCH_BUSY);
    assert(!A740CanRepairStop(epilogue, RING2, 0, 2, 9, 9, 1));
    assert(A740CheckSwitch(epilogue, RING2, 0, 44, 44, true) == A740_SWITCH_ARMED);
    uint64_t tag = A740FenceRingTag(0xfffff002u, 3u);
    assert(A740FenceTaggedRing(tag, 0xfffff002u, 4u) == 3u);
    assert(A740FenceTaggedRing(tag, 2u, 4u) == A740_NO_RING);
    assert(A740FenceTaggedRing(tag, 0xfffff002u, 2u) == A740_NO_RING);
    assert(A740FenceTaggedRing(0, 0, 4u) == A740_NO_RING);
}

static void test_ring_wait_samples(void)
{
    int64_t queued = 0;
    A740_RING_WAITS w = {0};
    A740RingWaitEnd(&w, &queued, 200, 120000, 0u);
    assert(!w.count);
    A740RingWaitBegin(&queued, 1000);
    A740RingWaitBegin(&queued, 1450);
    A740RingWaitEnd(&w, &queued, 2000, 120000, 0u);
    assert(!queued && w.total == 1000 && !w.over8ms);
    A740RingWaitBegin(&queued, 3000);
    A740RingWaitEnd(&w, &queued, 5001, 120000, 99u);
    A740RingWaitBegin(&queued, 8000);
    A740RingWaitEnd(&w, &queued, 15000, 120000, 0u);
    assert(w.inFlight == 1u);
    assert(w.total == 10001 && w.peak == 7000 && w.count == 3);
    assert(w.over8ms == 2 && w.over16ms == 2 && w.over33ms == 1);
    A740RingWaitBegin(&queued, 16000);
    A740RingWaitEnd(&w, &queued, 100, 120000, 0u);
    assert(!queued && w.count == 3);
}

static void test_bin_preemption(void)
{
    A740_SWITCH_MODE mode = A740_SWITCH_BIN;
    assert(A740SwitchControl(mode) == 0x341u);
    assert(A740_PREEMPT_RECORD_SIZE >= 4192u * 1024u);
    assert(A740ResumedIbAdvanced(11u, 200u, 11u, 100u));
    assert(!A740ResumedIbAdvanced(0u, 200u, 0u, 100u));
    assert(!A740ResumedIbAdvanced(11u, 200u, 12u, 100u));
    assert(!A740ResumedIbAdvanced(11u, 200u, 11u, 200u));
    assert(!A740ResumedIbAdvanced(11u, 200u, 11u, 201u));
    assert(!A740ResumedIbAdvanced(11u, UINT32_MAX, 11u, 100u));
    assert(!A740ResumedIbAdvanced(11u, 200u, 11u, UINT32_MAX));
    assert(!A740ResumedIbAdvanced(11u, 200u, 11u, 0u));
    mode = A740SwitchFallback(mode);
    assert(mode == A740_SWITCH_RING && A740SwitchControl(mode) == 1u);
    mode = A740SwitchFallback(mode);
    assert(mode == A740_SWITCH_SINGLE && !A740SwitchControl(mode));
    assert(A740SwitchFallback(mode) == mode);
}

int main(void)
{
    test_bin_preemption();
    test_ring_wait_samples();
    test_stop_repair_and_ring_tags();
    test_write_before_reconcile_and_stale_irq();
    test_readback_and_base_ordering();
    test_bit4_busy_blocks_early_completion();
    test_sample_retries();
    test_sync_failure_and_context_revalidation();
    test_irq_ack_and_smmu_format();
    test_irq_shutdown_order();
    puts("OK: preempt ownership, MMIO retries, synchronization, IRQ mask/W1C and SMMU FSR");
    return 0;
}
