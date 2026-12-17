#include <assert.h>
#include <stdio.h>

#include "disp_vblank.h"

static void test_legacy_and_owned_bits(void)
{
    A740_VBLANK panel = { 0 }, dp = { 0 };
    assert(!A740VblankResourcePair(1, 1, 0));
    assert(!A740VblankResourcePair(2, 0, 0));
    assert(!A740VblankResourcePair(2, 1, 1));
    assert(A740VblankResourcePair(3, 1, 0));
    assert(!A740VblankResourcePair(3, 0, 0));
    assert(!A740VblankResourcePair(3, 1, 1));
    assert(A740VblankResourcePair(2, 1, 0));
    A740VblankStart(&panel, A740VblankResourcePair(1, 1, 0), 0, A740_VBLANK_PROBE_MS);
    assert(panel.mode == A740_VBLANK_SOFTWARE && panel.deadline == 0);
    assert(!A740VblankPulse(&panel, 1, 1, A740_VBLANK_WATCH_MS));
    assert(A740VblankNeedsPrecision(panel.mode, dp.mode));

    uint32_t panel_bit = 1u << 27;
    uint32_t dp_bit = 1u << 25;
    uint32_t unrelated = 1u << 26;
    uint32_t both = panel_bit | dp_bit | unrelated;
    assert(A740VblankPending(both, both, panel_bit) == panel_bit);
    assert(A740VblankPending(both, panel_bit | unrelated, panel_bit | dp_bit) == panel_bit);
    assert(A740VblankPending(UINT32_MAX, both, both) == 0);
    assert(A740VblankPending(both, UINT32_MAX, both) == 0);
}

static void test_two_targets_and_fallback(void)
{
    A740_VBLANK panel = { 0 }, dp = { 0 };
    A740VblankStart(&panel, 1, 0, A740_VBLANK_PROBE_MS);
    A740VblankStart(&dp, 1, 0, A740_VBLANK_PROBE_MS);
    assert(!A740VblankPulse(&panel, UINT32_MAX, 8, A740_VBLANK_WATCH_MS));
    assert(!A740VblankPulse(&panel, UINT32_MAX, 9, A740_VBLANK_WATCH_MS)); /* duplicate */
    assert(A740VblankPulse(&panel, 0, 16, A740_VBLANK_WATCH_MS)); /* wrap */
    assert(panel.count == 2 && panel.mode == A740_VBLANK_HARDWARE);
    assert(A740VblankNeedsPrecision(panel.mode, dp.mode));
    assert(!A740VblankPulse(&dp, 20, 17, A740_VBLANK_WATCH_MS));
    assert(A740VblankPulse(&dp, 21, 34, A740_VBLANK_WATCH_MS));
    assert(!A740VblankNeedsPrecision(panel.mode, dp.mode));

    assert(A740VblankPulse(&panel, 1, 99, A740_VBLANK_WATCH_MS));
    A740VblankDelivered(&panel, 99, A740_VBLANK_WATCH_MS);
    assert(!A740VblankExpire(&dp, 133));
    assert(A740VblankExpire(&dp, 134)); /* no more DP IRQ or DWM delivery */
    assert(dp.mode == A740_VBLANK_FAILED && panel.mode == A740_VBLANK_HARDWARE);
    assert(A740VblankNeedsPrecision(panel.mode, dp.mode));
    assert(!A740VblankPulse(&dp, 22, 135, A740_VBLANK_WATCH_MS));
    A740VblankStop(&dp);
    assert(!A740VblankNeedsPrecision(panel.mode, dp.mode));
    A740VblankStart(&dp, 1, 135, A740_VBLANK_PROBE_MS); /* DP reconnect */
    assert(!A740VblankPulse(&dp, 0, 145, A740_VBLANK_WATCH_MS));
    assert(A740VblankPulse(&dp, 1, 162, A740_VBLANK_WATCH_MS));
    assert(dp.count == 4);
    A740VblankStop(&panel);
    A740VblankStop(&dp);
    assert(!A740VblankNeedsPrecision(panel.mode, dp.mode));
}

static void test_probe_and_storm(void)
{
    A740_VBLANK v = { 0 };
    A740VblankStart(&v, 1, 1000, A740_VBLANK_PROBE_MS);
    assert(!A740VblankPulse(&v, 42, 1100, A740_VBLANK_WATCH_MS));
    assert(!A740VblankExpire(&v, 1149));
    assert(!A740VblankPulse(&v, 43, 1150, A740_VBLANK_WATCH_MS)); /* proof too late */
    assert(v.mode == A740_VBLANK_FAILED);

    A740VblankStop(&v);
    A740VblankStart(&v, 1, 2000, A740_VBLANK_PROBE_MS); /* S0ix resume */
    assert(!A740VblankPulse(&v, 44, 2008, A740_VBLANK_WATCH_MS));
    assert(!A740VblankPulse(&v, 44, 2009, A740_VBLANK_WATCH_MS));
    assert(!A740VblankPulse(&v, 44, 2010, A740_VBLANK_WATCH_MS));
    assert(!A740VblankPulse(&v, 44, 2011, A740_VBLANK_WATCH_MS));
    assert(v.mode == A740_VBLANK_FAILED && v.repeated == 3);

    A740VblankStart(&v, 1, 3000, A740_VBLANK_PROBE_MS);
    assert(A740VblankFail(&v)); /* status stayed asserted after W1C */
    assert(v.deadline == 0 && A740VblankUsesSoftware(v.mode));
    A740VblankStart(&v, 1, 4000, A740_VBLANK_PROBE_MS);
    assert(!A740VblankPulse(&v, 1, 4008, A740_VBLANK_WATCH_MS));
    assert(A740VblankPulse(&v, 2, 4016, A740_VBLANK_WATCH_MS));
    assert(A740VblankPulse(&v, 3, 4056, A740_VBLANK_WATCH_MS));
    assert(A740VblankExpire(&v, 4116)); /* IRQs present but notification delivery failed */
    assert(v.lastPulse == 4056 && !v.lastDelivery && !v.firstFallback);
    assert(A740VblankFallbackDelivered(&v, 4117));
    assert(!A740VblankFallbackDelivered(&v, 4125) && v.firstFallback == 4117);

    A740VblankStop(&v);
    A740VblankStart(&v, 1, 5000, A740_VBLANK_PROBE_MS);
    assert(!v.lastPulse && !v.lastDelivery && !v.firstFallback && !v.frame);
    assert(!A740VblankPulse(&v, 70, 5008, A740_VBLANK_WATCH_MS));
    assert(A740VblankPulse(&v, 71, 5016, A740_VBLANK_WATCH_MS));
    A740VblankDelivered(&v, 4115, A740_VBLANK_WATCH_MS);
    assert(!v.lastDelivery && v.deadline == 5116);
    A740VblankDelivered(&v, 5020, A740_VBLANK_WATCH_MS);
    assert(v.lastDelivery == 5020 && v.deadline == 5120);
    assert(A740VblankExpire(&v, 5120));
    assert(!A740VblankFallbackDelivered(&v, 4117));
    assert(A740VblankFallbackDelivered(&v, 5121));
}

static void test_transient_irq_gap(void)
{
    A740_VBLANK v = { 0 };
    A740VblankStart(&v, 1, 0, 150);
    assert(!A740VblankPulse(&v, 30, 8, 100));
    assert(A740VblankPulse(&v, 31, 16, 100));
    A740VblankDelivered(&v, 17, 100);
    assert(A740VblankExpire(&v, 117));
    assert(!A740VblankReprobe(&v, 1, 44, 117, 150)); /* no software delivery */
    assert(A740VblankFallbackDelivered(&v, 118));
    assert(!A740VblankReprobe(&v, 0, 44, 118, 150)); /* sticky IRQ */
    assert(!A740VblankReprobe(&v, 1, UINT32_MAX, 118, 150));
    assert(!A740VblankReprobe(&v, 1, 31, 118, 150)); /* stalled counter */
    assert(!A740VblankReprobe(&v, 1, 44, 117, 150)); /* stale wake */
    assert(A740VblankReprobe(&v, 1, 44, 119, 150));
    assert(v.mode == A740_VBLANK_PROBE && v.deadline == 269 && v.count == 2);
    assert(!A740VblankPulse(&v, 45, 127, 100));
    assert(A740VblankUsesSoftware(v.mode));
    assert(A740VblankPulse(&v, 46, 135, 100));
    assert(!A740VblankUsesSoftware(v.mode) && v.count == 4);
    A740VblankDelivered(&v, 136, 100);
    assert(A740VblankExpire(&v, 236));
    assert(A740VblankFallbackDelivered(&v, 237));
    assert(!A740VblankReprobe(&v, 1, 60, 237, 150)); /* bounded per activation */
    A740VblankStop(&v);
    A740VblankStart(&v, 1, 300, 150);
    assert(!v.reprobed && !v.firstFallback);
    assert(!A740VblankPulse(&v, 70, 308, 100));
    assert(A740VblankPulse(&v, 71, 316, 100));
    A740VblankDelivered(&v, 317, 100);
    assert(A740VblankPulse(&v, 72, 324, 100));
    assert(A740VblankExpire(&v, 417));
    assert(A740VblankFallbackDelivered(&v, 418));
    assert(!A740VblankReprobe(&v, 1, 84, 418, 150)); /* callback stalled */
}

static void test_irq_routing(void)
{
    unsigned both = A740_IRQ_KGSL | A740_IRQ_DPU;
    assert(A740InterruptLine(8, 8, 11, 0) == A740_IRQ_KGSL);
    assert(A740InterruptLine(8, 8, 11, both) == A740_IRQ_KGSL);
    assert(A740InterruptLine(11, 8, 11, 0) == A740_IRQ_UNKNOWN);
    assert(A740InterruptLine(11, 8, 11, both) == A740_IRQ_DPU);
    assert(A740InterruptLine(11, 8, 11, A740_IRQ_KGSL) == A740_IRQ_KGSL);
    assert(A740InterruptLine(11, 8, 11, A740_IRQ_DPU) == A740_IRQ_DPU);
    assert(A740InterruptLine(8, 11, 8, 0) == A740_IRQ_DPU);
    assert(A740InterruptLine(11, 11, 8, both) == A740_IRQ_KGSL);
    assert(A740InterruptLine(11, 11, 11, both) == A740_IRQ_UNKNOWN);
    assert(A740InterruptLine(11, 11, 11, A740_IRQ_DPU) == A740_IRQ_DPU);
    assert(A740InterruptLine(8, 0x14c, 0x73, 0) == A740_IRQ_UNKNOWN);
    assert(A740InterruptLine(8, 8, 0x73, 0) == A740_IRQ_UNKNOWN);
}

static void test_panel_pending_while_scanning(void)
{
    const uint32_t panel = 1u << 27, dp = 1u << 25;
    A740_VBLANK v = { 0 };
    A740VblankStart(&v, 1, 100, 150);
    assert(!A740VblankPulse(&v, 7281, 108, 100));
    assert(A740VblankPulse(&v, 7282, 116, 100));
    v.activeLines = A740_IRQ_DPU;
    A740VblankDelivered(&v, 117, 100);
    assert(!A740VblankLostLine(&v, panel, panel, panel, 7295));
    assert(A740VblankExpire(&v, 217));
    assert(!A740VblankLostLine(&v, panel, panel | dp, panel, 7295));
    assert(!A740VblankLostLine(&v, panel, panel, dp, 7295));
    assert(!A740VblankLostLine(&v, panel, panel, UINT32_MAX, 7295));
    assert(!A740VblankLostLine(&v, panel, panel, panel, UINT32_MAX));
    assert(!A740VblankLostLine(&v, panel, panel, panel, 7282));
    v.activeLines = A740_IRQ_KGSL;
    assert(!A740VblankLostLine(&v, panel, panel, panel, 7295));
    v.activeLines = A740_IRQ_DPU;
    v.lastDelivery = 115;
    assert(!A740VblankLostLine(&v, panel, panel, panel, 7295));
    v.lastDelivery = 117;
    /* TOP0 can have latched, disabled bits from unrelated blocks. */
    assert(A740VblankLostLine(&v, panel, panel, 0x28000300u, 7295));
    v.pendingAtExpiry = 1;
    assert(A740VblankFallbackDelivered(&v, 218));
    assert(A740VblankReprobe(&v, 1, 7295, 218, 150));
    assert(v.reprobed && !v.pendingAtExpiry);
    assert(!A740VblankPulse(&v, 7296, 226, 100));
    assert(A740VblankPulse(&v, 7297, 234, 100));
    for (uint32_t t = 234; t <= 1218; t += 8) {
        if (t > 234) assert(A740VblankPulse(&v, 7297 + (t - 234) / 8, t, 100));
        A740VblankDelivered(&v, t, 100);
        assert(v.reprobed == (t < 1218));
    }
    v.pendingAtExpiry = 1;
    A740VblankStop(&v);
    A740VblankStart(&v, 1, 1240, 150);
    assert(!v.pendingAtExpiry && !v.activeLines && !v.reprobed);
}

int main(void)
{
    test_irq_routing();
    test_panel_pending_while_scanning();
    test_legacy_and_owned_bits();
    test_two_targets_and_fallback();
    test_probe_and_storm();
    test_transient_irq_gap();
    puts("PASS: Wave 2 WDDM IRQ resources, per-target VBlank, timer precision, watchdog and storms");
    return 0;
}
