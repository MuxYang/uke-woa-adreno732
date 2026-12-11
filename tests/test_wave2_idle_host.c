#include <assert.h>
#include <stdio.h>

#include "a740_idle_wait.h"
#include "a740_sched.h"

static void test_dcvs_idle_and_wake(void)
{
    uint64_t idle_us = (uint64_t)A740_INACTIVE_PERIOD_MS * 1000;
    assert(!A740DcvsIdleDue(0, idle_us - 1, A740_INACTIVE_PERIOD_MS));
    assert(!A740DcvsIdleDue(1, idle_us, A740_INACTIVE_PERIOD_MS));
    assert(A740DcvsIdleDue(0, idle_us, A740_INACTIVE_PERIOD_MS));

    assert(A740DcvsNeedsSample(1, 1, 0, 0, 0, 0));  /* inactivity vote due/retry */
    assert(!A740DcvsNeedsSample(1, 1, 1, 0, 0, 0)); /* final fence, idle vote accepted */
    assert(A740DcvsNeedsSample(1, 1, 1, 1, 0, 0));  /* submit/fence on any ring */
    assert(A740DcvsShouldWakeBoost(1, 0, 0, A740_DEVFREQ_POLL_MS));
    assert(A740DcvsNeedsSample(1, 1, 1, 0, 1, 0));  /* preempt / recovery */
    assert(!A740DcvsNeedsSample(1, 0, 0, 0, 0, 0)); /* F2 */
    assert(A740DcvsNeedsSample(1, 1, 0, 0, 0, 0));  /* F0 resumes sampling */
    assert(!A740DcvsNeedsSample(0, 1, 0, 1, 1, 1)); /* stop/offline */

    A740_GPU_THERMAL_STATE thermal;
    uint32_t cooling;
    A740GpuThermalReset(&thermal);
    int hot = A740GpuThermalStep(&thermal, 91000, 1000, &cooling);
    assert(cooling > 0 && A740DcvsNeedsSample(1, 1, 1, 0, 0, hot));
    hot = A740GpuThermalStep(&thermal, 80000, 1250, &cooling);
    assert(cooling == 0 && !A740DcvsNeedsSample(1, 1, 1, 0, 0, hot));
}

static void test_dcvs_downscale_and_hot_trip(void)
{
    uint32_t streak = 0u;
    for (uint32_t i = 1u; i < A740_DCVS_DOWNSCALE_HOLD_TICKS; ++i) {
        assert(A740DcvsApplyDownscaleHold(6u, 0u, 8u, 199u, &streak) == 6u);
    }
    assert(A740DcvsApplyDownscaleHold(6u, 0u, 8u, 199u, &streak) == 5u);
    assert(A740DcvsShouldWakeBoost(0, A740_DCVS_ACTIVE_FLOOR_OPP, 50ULL, A740_DEVFREQ_POLL_MS) == 0);
    assert(A740DcvsApplyDownscaleHold(7u, 8u, 3u, 50u, &streak) == 3u);
    assert(streak == 0u);
    assert(A740DcvsApplyDownscaleHold(0u, 0u, 1u, 199u, &streak) == 1u);
    assert(A740DcvsApplyDownscaleHold(0u, 0u, 1u, 200u, &streak) == 0u);

    A740_GPU_THERMAL_STATE thermal;
    uint32_t cooling;
    A740GpuThermalReset(&thermal);
    assert(A740GpuThermalStep(&thermal, 85000, 1000, &cooling));
    assert(cooling == 1u);
    uint32_t nextStep = 1000u + A740_THERMAL_PASSIVE_POLL_MS;
    assert(A740GpuThermalStep(&thermal, 87000, nextStep - 1u, &cooling));
    assert(cooling == 1u);
    assert(A740GpuThermalStep(&thermal, 87000, nextStep, &cooling));
    assert(cooling == 2u);
    assert(A740GpuThermalStep(&thermal, 90000, nextStep + 1u, &cooling));
    assert(cooling == 3u);
    assert(A740GpuThermalStep(&thermal, 90000, nextStep + 1u + A740_THERMAL_HOT_POLL_MS, &cooling));
    assert(cooling == 4u);
}

static void test_shrinker_edges(void)
{
    uint64_t dn = 32ULL << 20;
    uint64_t live = 384ULL << 20;
    assert(!A740ShrinkPressure(dn, live + 1));
    assert(!A740ShrinkPressure(dn + 1, live));
    assert(A740ShrinkPressure(dn + 1, live + 1));
    assert(A740ShrinkShouldWake(0, 1, 0));  /* either threshold crossed */
    assert(!A740ShrinkShouldWake(1, 1, 0)); /* sweep with no new work */
    assert(A740ShrinkShouldWake(1, 1, 1));  /* an additional reclaimable BO */
    assert(!A740ShrinkShouldWake(1, 0, 1)); /* pressure cleared during purge */
}

static void test_log_deadline(void)
{
    int64_t now = 100000000;
    assert(A740LogFlushRemaining(0, now) == -1); /* wait without a deadline */
    int64_t deadline = A740LogMarkDirty(0, now);
    assert(A740LogFlushRemaining(deadline, now) == A740_LOG_FLUSH_100NS);
    assert(A740LogMarkDirty(deadline, now + 500000) == deadline);
    assert(A740LogFlushRemaining(deadline, deadline - 1) == 1);
    assert(A740LogFlushRemaining(deadline, deadline) == 0);
    assert(A740LogFlushRemaining(deadline, deadline + 1) == 0);
    assert(A740LogFlushRemaining(0, deadline + 1) == -1); /* flushed */
}

int main(void)
{
    test_dcvs_idle_and_wake();
    test_dcvs_downscale_and_hot_trip();
    test_shrinker_edges();
    test_log_deadline();
    puts("PASS: Wave 2 DCVS wait, shrinker triggers and logger deadline");
    return 0;
}
