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
}

int main(void)
{
    test_legacy_and_owned_bits();
    test_two_targets_and_fallback();
    test_probe_and_storm();
    puts("PASS: Wave 2 WDDM IRQ resources, per-target VBlank, timer precision, watchdog and storms");
    return 0;
}
