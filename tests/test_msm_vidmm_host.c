#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "../src/msm_validate.h"
#include "../src/msm_vidmm.h"
#include "../src/msm_fences.h"

static void test_leaf_updates(void)
{
    assert(MSM_VIDMM_PFN_LIMIT == 0x1000000u);
    for (unsigned i = 0; i < A740_PT_ENTRIES; ++i) {
        assert(MsmVidMmPteIndex(1, i) == 0);
        assert(MsmVidMmPteIndex(0, i) == i);
    }
    /* One invalidation covers the tail of a BO, a hole, and a second BO. */
    __u64 first = 0;
    assert(MsmVidMmOverlap(0x10000, 0x5000, 0x13000, 6, &first) == 2 && first == 3);
    assert(MsmVidMmOverlap(0x16000, 0x4000, 0x13000, 6, &first) == 3 && first == 0);
    assert(!MsmVidMmOverlap(0x19000, 0x1000, 0x13000, 6, &first));
    assert(!MsmVidMmOverlap(0x10000, 0x3000, 0x13000, 6, &first));
    assert(!MsmVidMmOverlap(0x10000, 0x5000, 0x13000, 0, &first));
    assert(!MsmVidMmOverlap(0, 0x20000, 0, 512, &first));
    assert(!MsmVidMmOverlap(0x10000, 0x2000, 0x10001, 1, &first));
    assert(MsmVidMmOverlap(0x10000, 0x4000, 0, 512, &first) == 4 && first == 0);
    assert(MsmVidMmOverlap(~0xfffULL, 4096, ~0x1fffULL, 2, &first) == 1 && first == 0);
}

static int only_priority_ring_done(uint32_t fence)
{
    return fence == 102;
}

static int all_rings_done(uint32_t fence)
{
    return fence == 101 || fence == 102;
}

static void test_out_of_order_retirement(void)
{
    MSM_BO_FENCES set = { 0 };
    MsmTrackFence(&set, 3, 101);
    MsmTrackFence(&set, 0, 102);
    MsmTrackFence(&set, 3, 99);
    MsmTrackFence(&set, A740_NR_RINGS, 102);
    assert(MsmPendingFence(&set, only_priority_ring_done) == 101);
    assert(!MsmPendingFence(&set, all_rings_done));
    MsmTrackFence(&set, A740_NR_RINGS, 103);
    assert(MsmPendingFence(&set, all_rings_done) == 103);
    MsmTrackFence(&set, 2, UINT32_MAX);
    MsmTrackFence(&set, 2, 1);
    MsmTrackFence(&set, 2, 0);
    MsmTrackFence(&set, 2, UINT32_MAX);
    assert(MsmPendingFence(&set, all_rings_done) == 1);
}

int main(void)
{
    test_out_of_order_retirement();
    test_leaf_updates();
    const unsigned external = TOPAZGPU_GEM_F_EXTERNAL_WC | MSM_BO_WC;
    assert(MsmValidExternalWc(external));
    assert(MsmValidExternalWc(external | MSM_BO_GPU_READONLY));
    assert(!MsmValidExternalWc(TOPAZGPU_GEM_F_EXTERNAL_WC));
    assert(!MsmValidExternalWc(external | MSM_BO_CACHED));
    assert(!MsmValidExternalWc(external | MSM_BO_NO_SHARE));
    assert(!MsmValidExternalWc(external | MSM_BO_SCANOUT));
    assert(!MsmValidExternalWc(external | TOPAZGPU_GEM_F_VIDMM_SHELL));
    assert(!MsmCanUseVidMm(external | MSM_BO_NO_SHARE));
    const unsigned modes[] = {MSM_BO_WC, MSM_BO_CACHED, MSM_BO_CACHED_COHERENT};
    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i) {
        unsigned f = modes[i] | MSM_BO_GPU_READONLY;
        assert(!MsmCanUseVidMm(f));
        assert(MsmCanUseVidMm(f | MSM_BO_NO_SHARE));
        assert(!MsmCanUseVidMm(f | MSM_BO_SCANOUT | MSM_BO_NO_SHARE));
        assert(!MsmCanUseVidMm(f | MSM_BO_SCANOUT));
    }

    assert(MsmVidMmPageRange(0, 16384, 4));
    assert(MsmVidMmPageRange(8192, 16384, 2));
    assert(!MsmVidMmPageRange(8192, 16384, 3));
    assert(!MsmVidMmPageRange(0, 16384, 0));
    assert(!MsmVidMmPageRange(1, 16384, 1));
    assert(!MsmVidMmPageRange(~0ULL - 4095, 16384, 1));
    assert(!MsmVidMmPageRange(4096, 16384, ~0u));
    __u64 pfns[4] = {0}, n = 0;
    for (unsigned i = 0; i < 4; ++i) n = MsmVidMmSetPage(&pfns[i], i + 1, n);
    assert(n == 4);
    n = MsmVidMmSetPage(&pfns[1], 0, n);
    n = MsmVidMmSetPage(&pfns[1], 0, n);
    n = MsmVidMmSetPage(&pfns[3], 10, n);
    assert(n == 3 && pfns[0] == 1 && pfns[2] == 3 && pfns[3] == 10);
    n = MsmVidMmSetPage(&pfns[1], 42, n);
    assert(n == 4 && pfns[1] == 42);
    puts("PASS: private BO policy, out-of-order GPU fences and partial VidMm remapping");
    return 0;
}
