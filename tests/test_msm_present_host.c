#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "../src/msm_validate.h"
#include "../src/msm_present.h"
#include "../src/disp_flip_sync.h"

static __u64 clock100ns, physicalUntil, consumerUntil;
static unsigned sleeps, samples;
static int lost, recycled, vsync;
static __u64 eventAt;

static __u64 now(void) { return clock100ns; }

static void delay(void *ctx, __u64 slice)
{
    assert(ctx == &sleeps);
    assert(slice && slice <= (vsync ? 80000u : 10000u));
    ++sleeps;
    if (eventAt && eventAt <= clock100ns + slice) {
        clock100ns = eventAt;
        eventAt = 0;
    } else clock100ns += slice;
}

static __u32 sample(void *ctx, __u32 handle, __u64 *id, int *vsyncWake)
{
    assert(ctx == &sleeps);
    *vsyncWake = vsync;
    __u64 current = recycled && samples ? 2 : 1;
    ++samples;
    int valid = handle == 42 && (!*id || *id == current);
    *id = current;
    return MsmScanoutResult(lost, valid, now() < physicalUntil || now() < consumerUntil);
}

static void test_scanout(void)
{
    struct topazgpu_escape e = {0};
    struct topazgpu_wait_scanout_idle_v2 w = {0};
    assert(sizeof(w) == 32 && offsetof(struct topazgpu_wait_scanout_idle_v2, present_serial) == 24);
    w.reserved = 1;
    assert(MsmValidateScanoutV2(&w) == -22);
    w.reserved = 0;
    w.flags = 2;
    assert(MsmValidateScanoutV2(&w) == -22);
    w.present_serial = 7;
    assert(!MsmValidateScanoutV2(&w));
    w.flags |= TOPAZGPU_SCANOUT_F_POLL_ONLY;
    assert(!MsmValidateScanoutV2(&w));
    w.flags |= 4u;
    assert(MsmValidateScanoutV2(&w) == -22);
    w.flags = 0;
    assert(!MsmValidateScanoutV2(&w));
    e.magic = TOPAZGPU_ESC_MAGIC;
    e.nr = 0x1007;
    e.size = 31;
    assert(MsmValidateEscape(&e) == -22);
    e.size++;
    assert(!MsmValidateEscape(&e));
    e.nr = TOPAZGPU_NR_WAIT_SCANOUT_IDLE;
    e.size = 8;
    assert(!MsmValidateEscape(&e));

    assert(!MsmConsumerReleased(7, (7ULL << 32) | 22));
    assert(!MsmConsumerReleased(7, 8ULL << 32));
    assert(MsmConsumerReleased(7, (8ULL << 32) | 23));
    assert(MsmConsumerReleased(0xffffffffu, (1ULL << 32) | 24));
    w.present_serial = 0x100000001ULL;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_INVALID_ALLOC);
    w.handle = 42;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_RETIRED);
    physicalUntil = 170000;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_BUSY);
    w.timeout_ms = 25;
    w.flags = TOPAZGPU_SCANOUT_F_POLL_ONLY;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_BUSY && sleeps == 0 && samples == 4);
    lost = 1;
    w.flags = 0;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_DEVICE_LOST && sleeps == 0);
    lost = 0;

    /* Physical release at 17 ms leaves only 8 ms of a 25 ms request. */
    consumerUntil = 260000;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_TIMEOUT && now() == 250000);
    w.timeout_ms = 0;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_BUSY && now() == 250000);
    w.timeout_ms = 25;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_RETIRED && now() == 260000);
    assert(w.present_serial == 0x100000001ULL && !w.reason);
    /* The event beats the watchdog. Early VSync is only a hint and
     * cannot release a still-armed buffer or extend the original budget. */
    vsync = 1;
    physicalUntil = eventAt = now() + 1234;
    sleeps = 0;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_RETIRED && sleeps == 1 && now() == 261234);
    eventAt = now() + 5;
    physicalUntil = now() + 50000;
    w.timeout_ms = 2;
    sleeps = 0;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_TIMEOUT && sleeps == 2 && now() == 281234);
    assert(MsmScanoutSlice(123, 123, 1) == 0);
    assert(MsmScanoutSlice(0, 500000, 1) == 80000);
    assert(MsmScanoutSlice(0, 500000, 0) == 10000);
    samples = 0;
    recycled = 1;
    physicalUntil = 500000;
    MsmWaitScanoutV2(&w, now, sample, delay, &sleeps);
    assert(w.result == TOPAZGPU_SCANOUT_INVALID_ALLOC && samples == 2);
}

static void test_latches(void)
{
    A740_SCAN_SLOT panel = {0}, overlay = {0}, dp = {0};
    a740_scan_arm(&panel, 1, 0, 3);
    a740_scan_arm(&dp, 1, 0, 4);
    a740_scan_arm(&overlay, 2, 0, 8);
    assert(a740_scan_owns(&panel, 1) && a740_scan_owns(&overlay, 2));
    a740_scan_arm(&panel, 3, 0, 3);
    a740_scan_latch(&panel, 1);
    assert(a740_scan_owns(&panel, 1) && a740_scan_owns(&panel, 3));
    a740_scan_latch(&panel, 0);
    assert(!a740_scan_owns(&panel, 1) && a740_scan_owns(&dp, 1));
    a740_scan_arm(&panel, 4, 0, 3);
    a740_scan_arm(&panel, 5, 1, 3);
    assert(a740_scan_owns(&panel, 3) && a740_scan_owns(&panel, 4) && a740_scan_owns(&panel, 5));
    a740_scan_latch(&panel, 0);
    assert(!a740_scan_owns(&panel, 3) && !a740_scan_owns(&panel, 4) && a740_scan_owns(&panel, 5));
    a740_scan_arm(&dp, 0, 0, 4); /* clone -> staging */
    assert(a740_scan_owns(&dp, 1));
    a740_scan_latch(&dp, 0);
    assert(!a740_scan_owns(&dp, 1));
    a740_scan_arm(&overlay, 0, 0, 8);
    assert(a740_scan_owns(&overlay, 2));
    a740_scan_latch(&overlay, 0);
    assert(!a740_scan_owns(&overlay, 2));

    /* No wildcard for an unrelated BO after two ambiguous overwrites.
     * Repeated overwrites of the same candidate consume just one entry. */
    for (unsigned i = 0; i < 12; ++i) a740_scan_arm(&panel, 6 + i % 3, 3, 3);
    for (unsigned i = 5; i <= 8; ++i) assert(a740_scan_owns(&panel, i));
    assert(!a740_scan_owns(&panel, 99));
    for (unsigned i = 9; i <= 12; ++i) a740_scan_arm(&panel, i, 3, 3);
    assert(a740_scan_owns(&panel, 99)); /* conservative overflow */
    a740_scan_latch(&panel, 2);
    assert(a740_scan_owns(&panel, 99));
    a740_scan_latch(&panel, 0);
    assert(!a740_scan_owns(&panel, 99) && a740_scan_owns(&panel, 12));
}

static void test_fifo(void)
{
    const __u32 ring = 6; /* generation 1, ring 2 */
    assert(MsmQueuedFence(10, ring, ring, 11));
    assert(MsmInheritedTag(1, 10, ring, ring, 11) == ring);
    assert(!MsmInheritedTag(0, 10, ring, ring, 11));
    assert(!MsmInheritedTag(1, 10, ring, ring + 4, 11));
    assert(!MsmInheritedTag(1, 10, 0, ring, 11));
    assert(!MsmInheritedTag(1, 10, ring, ring, 9));
    assert(MsmInheritedTag(1, 0xffffffffu, ring, ring, 1) == ring);
    assert(!MsmQueuedFence(12, ring, ring, 11));
    assert(!MsmQueuedFence(10, 4, ring, 11));
    assert(!MsmQueuedFence(10, 0, ring, 11));
    assert(!MsmQueuedFence(10, ring, 10, 11)); /* reset */
    assert(!MsmQueuedFence(0, ring, ring, 11)); /* unresolved binary */
    A740_SYNC_PT pts[] = {{5, 13, ring}, {2, 11, ring}, {8, 16, 4}};
    struct drm_msm_gem_submit_syncobj in = {0};
    in.flags = MSM_SUBMIT_SYNCOBJ_RESET;
    assert(MsmSubmitInputOrdered(&in, 1, 10, ring, NULL, 0, ring, 13));
    assert(!MsmSubmitInputOrdered(&in, 0, 10, ring, NULL, 0, ring, 13)); /* foreign */
    assert(!MsmSubmitInputOrdered(&in, 1, 10, 4, NULL, 0, ring, 13));
    assert(!MsmSubmitInputOrdered(&in, 1, 0, ring, NULL, 0, ring, 13)); /* wait for submit */
    /* A mixed array waits only on the unresolved sibling. An empty
     * submit inheriting fence 10 cannot order a later local payload. */
    assert(MsmSubmitInputOrdered(&in, 1, 10, ring, NULL, 0, ring, 10));
    assert(!MsmSubmitInputOrdered(&in, 1, 11, ring, NULL, 0, ring, 10));
    assert(!MsmSubmitInputOrdered(&in, 1, 10, 4, NULL, 0, ring, 10));
    in.flags = 0;
    in.point = 5;
    assert(MsmSubmitInputOrdered(&in, 1, 11, 0, pts, 3, ring, 13));
    in.point = 8;
    assert(!MsmSubmitInputOrdered(&in, 1, 11, 0, pts, 3, ring, 16));
    assert(MsmTimelineOrdered(pts, 3, 5, ring, 13));
    assert(MsmTimelineOrdered(pts, 3, 4, ring, 13));
    assert(!MsmTimelineOrdered(pts, 3, 8, ring, 16));
    assert(!MsmTimelineOrdered(pts, 3, 9, ring, 16));
    pts[1].QueueTag = 4;
    assert(!MsmTimelineOrdered(pts, 3, 5, ring, 13)); /* earlier cross-ring point */
    pts[0].Fence = 0;
    assert(!MsmTimelineOrdered(pts, 3, 5, ring, 13)); /* CPU signal behind it */
}

static void test_producer(void)
{
    struct topazgpu_alloc a = {0};
    a.magic = TOPAZGPU_ALLOC_MAGIC;
    a.bo = 7;
    a.flags = TOPAZGPU_ALLOC_F_PRESENT;
    a.width = 1920; a.pitch = 7680; a.height = 1080;
    assert(MsmExplicitProducer(&a, 7, 8294400, 11, 0, 0));
    assert(!MsmExplicitProducer(&a, 7, 8294400, 0, 0, 0));
    assert(!MsmExplicitProducer(&a, 7, 8294400, 11, 0, 1));
    assert(!MsmExplicitProducer(&a, 7, 8294400, 11, 1, 0));
    assert(!MsmExplicitProducer(&a, 8, 8294400, 11, 0, 0));
    a.bo_offset = 0xfffff000;
    assert(!MsmExplicitProducer(&a, 7, 8294400, 11, 0, 0));
}

int main(void)
{
    test_scanout();
    test_latches();
    test_fifo();
    test_producer();
    puts("PASS: scanout V2, latch ownership, FIFO ordering, producer selection");
    return 0;
}
