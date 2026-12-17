#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include "../src/disp_flip_sync.h"

static void test_panel_timing(void) {
    const uint32_t line = 572u, fast = 2310u * line, slow = 4620u * line;
    const uint32_t fetch = fast - 25u * line + 1u;
    uint32_t retimed = a740_dpu_retime_fetch(fetch, fast, slow);
    assert(retimed == slow - 25u * line + 1u);
    assert(a740_dpu_retime_fetch(retimed, slow, fast) == fetch);
    assert(!a740_dpu_retime_fetch(0, fast, slow));
    assert(!a740_dpu_retime_fetch(UINT32_MAX, fast, slow));
    assert(!a740_dpu_retime_fetch(1u, slow, fast));
    assert(a740_dpu_blank_line(109u, 2198u, 140u, 2172u));
    assert(!a740_dpu_blank_line(110u, 2198u, 140u, 2172u));
    assert(a740_dpu_blank_line(2173u, 2198u, 140u, 2172u));
    /* The same line can be active on a taller panel. */
    assert(!a740_dpu_blank_line(2173u, 2310u, 140u, 2276u));
    assert(a740_dpu_blank_line(2277u, 2310u, 140u, 2276u));
    assert(a740_dpu_blank_line(4619u, 4620u, 140u, 2276u));
    assert(!a740_dpu_blank_line(UINT32_MAX, 2310u, 140u, 2276u));
    assert(!a740_dpu_blank_line(0u, 2310u, 0u, 0u));
}

static void test_panel_arm_window(void) {
    const uint32_t fetch = 2200u * 627u, enabled = 1u << 31;
    assert(a740_mpo_retry_current(42, 42, 40));
    assert(!a740_mpo_retry_current(42, 44, 40));
    assert(!a740_mpo_retry_current(42, 42, 42));
    assert(!a740_mpo_retry_current(0, 0, 40));
    assert(!a740_mpo_retry_current(43, 43, 40));
    assert(a740_mpo_retry_current(42, 42, 0)); /* splash replaced the desktop */
    /* An unrelated pipe can proceed. A pending pipe cannot, even on the
     * last permitted attempt or with the frame counter advancing. */
    for (unsigned attempt = 0; attempt < 16; ++attempt) {
        assert(!a740_dpu_can_arm(3, 2, attempt, 2400, 627, fetch, enabled));
    }
    assert(a740_dpu_can_arm(1, 2, 2198, 2400, 627, fetch, enabled));
    assert(!a740_dpu_can_arm(0, 2, 2199, 2400, 627, fetch, enabled));
    assert(!a740_dpu_can_arm(0, 2, 2400, 2400, 627, fetch, enabled));
    assert(a740_dpu_can_arm(0, 2, 2238, 2400, 627, 0, 0));
    assert(!a740_dpu_can_arm(0, 2, 2239, 2400, 627, 0, 0));
    assert(!a740_dpu_can_arm(UINT32_MAX, 2, 0, 2400, 627, fetch, enabled));
    assert(!a740_dpu_can_arm(0, 2, 0, 2400, 0, fetch, enabled));
    assert(!a740_dpu_can_arm(0, 2, 0, 2400, 627, UINT32_MAX, enabled));
    assert(!a740_dpu_can_arm(0, 2, 0, 2400, 627, fetch, UINT32_MAX));
}

static void test_dpu_latch_confirmation(void) {
    const uint32_t mask = 0x3u; /* VIG0 + VIG1 */

    /* Early software VSync before real VBlank: CTL_FLUSH still armed AND frame counter unchanged -> NOT latched */
    assert(a740_dpu_is_flip_latched(mask, mask, 100u, 100u) == 0);

    /* Real VBlank occurred: CTL_FLUSH self-cleared by hardware -> LATCHED */
    assert(a740_dpu_is_flip_latched(0u, mask, 100u, 100u) == 1);

    /* Unrelated plane bits still set in CTL_FLUSH, our layer bits cleared -> LATCHED */
    assert(a740_dpu_is_flip_latched(0x1800u, mask, 101u, 100u) == 1);

    /* SM8550 DPU9 PROG_FETCH deadline miss: INTF_1 frame counter incremented (100->101)
     * BUT our CTL_FLUSH bits (0x3) are STILL armed -> hardware is STILL scanning the old
     * front buffer for frame 101 -> MUST return 0 (NOT latched!) */
    for (uint32_t frame = 101u; frame <= 103u; ++frame) {
        assert(a740_dpu_is_flip_latched(mask, mask, frame, 100u) == 0);
    }

    /* Without flush mask (active_flush_mask == 0), fall back to frame counter (including wraparound) */
    assert(a740_dpu_is_flip_latched(0u, 0u, 100u, 100u) == 0);
    assert(a740_dpu_is_flip_latched(0u, 0u, 101u, 100u) == 1);
    assert(a740_dpu_is_flip_latched(0u, 0u, 0u, 0xFFFFFFFFu) == 1);

    /* A powered-down display can return invalid register values. */
    assert(!a740_dpu_is_flip_latched(UINT32_MAX, mask, 101u, 100u));
    assert(!a740_dpu_is_flip_latched(UINT32_MAX, 0u, 101u, 100u));
    assert(!a740_dpu_is_flip_latched(0u, mask, UINT32_MAX, 100u));

    /* DP staging needs both events before the buffer is reusable. */
    assert(!a740_dp_staging_latched(0u, mask, 100u, 100u));
    assert(!a740_dp_staging_latched(mask, mask, 101u, 100u));
    assert(!a740_dp_staging_latched(0u, 0u, 101u, 100u));
    assert(a740_dp_staging_latched(0u, mask, 101u, 100u));

    printf("[PASS] test_dpu_latch_confirmation\n");
}

static void test_mpo3_single_plane_validation(void) {
    /* Valid full-screen 3048x2032 1:1 single-plane DWM flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 1);

    /* Reject 2 planes (prevents dropping overlay plane 1!) */
    assert(a740_mpo3_validate_single_plane(2, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject post-composition */
    assert(a740_mpo3_validate_single_plane(1, 1, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject scaling (src != dst) */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 1920, 1080, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject partial-screen / sub-rect (e.g. Task View card rect) */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 1524, 1016, 0, 0, 1524, 1016, 1, 0, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 10, 0, 3048, 2032, 10, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject rotation, alpha blend, H/V flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 2, 0, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 1, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 1, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 2, 3048, 2032) == 0);

    /* Allow StaticCheck bit (0x4) with no H/V flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 4, 3048, 2032) == 1);

    printf("[PASS] test_mpo3_single_plane_validation\n");
}

/* Simulate the 3-stage Pending -> Committed -> Latched lock-free protocol */
typedef struct {
    int64_t  pending_id;
    int64_t  committed_id;
    int64_t  latched_id;
    int32_t  seq_gen;
    int32_t  flush_pending_seq;
    uint32_t flush_frame_cnt;
    int      hw_check;
} SimMpoState;

static void sim_commit(SimMpoState *s, int64_t id, uint32_t frame_cnt, int hw_changed) {
    s->committed_id = id;
    if (hw_changed) {
        int32_t seq = ++s->seq_gen;
        if (seq == 0) seq = ++s->seq_gen;
        s->flush_frame_cnt = frame_cnt;
        s->hw_check = 1;
        s->flush_pending_seq = seq;
    } else if (s->flush_pending_seq == 0) {
        s->latched_id = id;
    }
}

static int64_t sim_vsync(SimMpoState *s, uint32_t ctl_flush, uint32_t mask, uint32_t cur_frame) {
    int32_t seq = s->flush_pending_seq;
    if (seq != 0) {
        int latched = s->hw_check
            ? a740_dpu_is_flip_latched(ctl_flush, mask, cur_frame, s->flush_frame_cnt)
            : 1;
        if (latched && s->flush_pending_seq == seq) {
            s->latched_id = s->committed_id;
            s->flush_pending_seq = 0;
        }
    }
    return s->latched_id;
}

static void test_three_stage_flip_protocol(void) {
    SimMpoState s = {0};
    const uint32_t mask = 0x3u;

    /* Frame 1: immediate flip at frame 10 -> VBlank advances to frame 11 */
    s.pending_id = 1;
    sim_commit(&s, 1, 10u, 1);
    /* Early software VSync before real VBlank: MUST still report 0 (not 1!) */
    for (unsigned tick = 0; tick < 8; ++tick) {
        assert(sim_vsync(&s, mask, mask, 10u) == 0);
    }
    /* Real VBlank: frame advances to 11 -> now reports 1 */
    assert(sim_vsync(&s, 0u, mask, 11u) == 1);

    /* Frame 2: GPU NOT done yet at DIRQL -> only pending_id updated, NOT committed! */
    s.pending_id = 2;
    /* VSync arrives while DispScanThread is still waiting on GPU fence: MUST keep reporting 1! */
    assert(sim_vsync(&s, 0u, mask, 12u) == 1);
    assert(sim_vsync(&s, 0u, mask, 13u) == 1);

    /* DispScanThread finishes waiting on GPU fence and writes DPU9 at frame 13 */
    sim_commit(&s, 2, 13u, 1);
    /* Early VSync before frame 14 -> MUST still report 1 so DWM doesn't overwrite frame 1! */
    assert(sim_vsync(&s, mask, mask, 13u) == 1);
    /* During blanking, even four software ticks cannot retire a pending
     * frame. Resume must wait for the matching hardware flush. */
    for (unsigned tick = 0; tick < 4; ++tick) {
        assert(sim_vsync(&s, mask, mask, 13u) == 1);
        assert(s.flush_pending_seq != 0);
    }
    /* Frame 14 VBlank -> now safely reports 2! */
    assert(sim_vsync(&s, 0u, mask, 14u) == 2);

    /* Frame 3: same physical buffer (no DPU flush) -> immediate latch */
    s.pending_id = 3;
    sim_commit(&s, 3, 14u, 0);
    assert(sim_vsync(&s, 0u, mask, 15u) == 3);

    printf("[PASS] test_three_stage_flip_protocol\n");
}

static void test_scanout_fence_retries(void) {
    A740_SCAN_WAIT wait = {0};
    /* All planes and replacements, including the second unresolved fence,
     * use the same unlocked wait. Never overwrite the last live kick. */
    for (uint32_t f = 1; f <= 8; ++f)
        assert(a740_scan_wait_next(&wait, f, 40) == A740_SCAN_WAIT_SLICE);
    assert(a740_scan_wait_next(&wait, 9, 40) == A740_SCAN_REQUEUE);

    wait = (A740_SCAN_WAIT){0};
    for (unsigned i = 0; i < 40; ++i)
        assert(a740_scan_wait_next(&wait, 42, 40) == A740_SCAN_WAIT_SLICE);
    A740_SCAN_WAIT replaced = wait;
    assert(a740_scan_wait_next(&wait, 42, 40) == A740_SCAN_TIMEOUT);
    assert(a740_scan_wait_next(&replaced, 43, 40) == A740_SCAN_REQUEUE);

    /* A second plane which used only part of the budget gets another turn. */
    wait = (A740_SCAN_WAIT){0};
    assert(a740_scan_wait_next(&wait, 99, 2) == A740_SCAN_WAIT_SLICE);
    assert(a740_scan_wait_next(&wait, 77, 2) == A740_SCAN_WAIT_SLICE);
    assert(a740_scan_wait_next(&wait, 77, 2) == A740_SCAN_REQUEUE);
    printf("[PASS] test_scanout_fence_retries\n");
}

static void test_target_aware_flip_wait_abort(void) {
    /* 1. Second-screen-only (Target 0 blanked, DP active & visible):
     *    Target 1 (DP) MUST NOT abort; Target 0 (internal panel) MUST abort! */
    assert(a740_disp_flip_wait_aborted(1, 1, 1, 1, 1) == 0);
    assert(a740_disp_flip_wait_aborted(1, 0, 1, 1, 1) == 1);

    /* 2. Extended / Clone (both active): neither aborts */
    assert(a740_disp_flip_wait_aborted(1, 0, 0, 1, 1) == 0);
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 1, 1) == 0);

    /* 3. DP inactive or blanked -> DP target aborts; Target 0 still runs */
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 0, 1) == 1);
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 1, 0) == 1);
    assert(a740_disp_flip_wait_aborted(1, 0, 0, 0, 0) == 0);

    /* 4. Display stopped -> both abort */
    assert(a740_disp_flip_wait_aborted(0, 0, 0, 1, 1) == 1);
    assert(a740_disp_flip_wait_aborted(0, 1, 0, 1, 1) == 1);

    printf("[PASS] test_target_aware_flip_wait_abort\n");
}

static void test_present_target_primary_guard(void) {
    /* 1. Second-screen-only (tgt0=-1, tgt1=0):
     *    Non-primary offscreen / CEF marquee surface (vidpn=0, primary=0, not active flip)
     *    MUST NEVER match Target 1 (external DP) or Target 0! */
    assert(a740_disp_present_matches_target(0, 0, -1, 0u) == 0);
    assert(a740_disp_present_matches_target(0, 0,  0, 0u) == 0);

    /* Real primary on vidpn=0 matches Target 1 only */
    assert(a740_disp_present_matches_target(0, 1, -1, 0u) == 0);
    assert(a740_disp_present_matches_target(0, 1,  0, 0u) == 1);

    /* 2. Clone mode (tgt0=0, tgt1=0):
     *    Non-primary surface rejected on BOTH targets; real primary matches BOTH targets
     *    (so Clone scaled blit via DispBlitScaledAspect keeps working). */
    assert(a740_disp_present_matches_target(0, 0, 0, 0u) == 0);
    assert(a740_disp_present_matches_target(0, 1, 0, 0u) == 1);

    /* 3. Extend mode (tgt0=0, tgt1=1):
     *    Each primary matches only its own target; non-primary rejected on both. */
    assert(a740_disp_present_matches_target(0, 1, 0, 0u) == 1);
    assert(a740_disp_present_matches_target(0, 1, 1, 0u) == 0);
    assert(a740_disp_present_matches_target(0, 1, 0, 1u) == 0);
    assert(a740_disp_present_matches_target(0, 1, 1, 1u) == 1);
    assert(a740_disp_present_matches_target(0, 0, 1, 1u) == 0);

    /* 4. Active flip allocation direct GDI update always matches its target */
    assert(a740_disp_present_matches_target(1, 0, -1, 0u) == 1);
    assert(a740_disp_present_matches_target(1, 0,  0, 0u) == 1);

    printf("[PASS] test_present_target_primary_guard\n");
}

static void test_bo_scan_wait_predicate(void) {
    /* V1: a staged replacement can span two hardware boundaries and
     * 25 ms of producer + CPU work. No extension for an idle queue. */
    for (uint32_t hz = 30; hz <= 120; hz *= 2) {
        uint32_t frame = (10000000u + hz - 1u) / hz;
        assert(a740_panel_latch_budget(hz) >= frame + 40000u);
        assert(a740_scanout_wait_budget(25, hz, 1) == 250000u + 2u * frame);
        assert(a740_scanout_wait_budget(25, hz, 0) == 250000u);
    }
    assert(a740_scanout_wait_budget(UINT32_MAX, 0, 1) < 1000000u);
    assert(a740_scanout_wait_budget(0, 144, 0) == 250000u);

    /* 1. BO not scanning or pending -> no wait */
    assert(a740_disp_bo_scan_wait_needed(0, 0, 0, 0, 0) == 0);
    assert(a740_disp_bo_scan_wait_needed(0, 0, 1, 1, 1) == 0);

    /* 2. BO armed in CTL_FLUSH / CTL2_FLUSH awaiting VBlank -> MUST wait */
    assert(a740_disp_bo_scan_wait_needed(1, 0, 0, 0, 0) == 1);
    assert(a740_disp_bo_scan_wait_needed(1, 0, 0, 0, 1) == 1);

    /* 3. Active BO with a DIFFERENT replacement BO armed -> return 2 (hasPend=TRUE) for both DWM and clients */
    assert(a740_disp_bo_scan_wait_needed(0, 1, 1, 0, 0) == 2);
    assert(a740_disp_bo_scan_wait_needed(0, 1, 1, 0, 1) == 2);

    /* 4. Active BO with flip queued in DispScanThread -> MUST wait */
    assert(a740_disp_bo_scan_wait_needed(0, 1, 0, 1, 0) == 1);
    assert(a740_disp_bo_scan_wait_needed(0, 1, 0, 1, 1) == 1);

    /* 5. Active BO with no replacement flip armed yet:
     *    - Non-compositor client (allow_no_flip_skip=0, e.g. osu!lazer / DirectComposition): MUST wait!
     *    - Compositor (allow_no_flip_skip=1, dwm.exe): return -1 (skip to prevent self-deadlock). */
    assert(a740_disp_bo_scan_wait_needed(0, 1, 0, 0, 0) == 1);
    assert(a740_disp_bo_scan_wait_needed(0, 1, 0, 0, 1) == -1);

    printf("[PASS] test_bo_scan_wait_predicate\n");
}

int main(void) {
    test_panel_timing();
    test_panel_arm_window();
    test_dpu_latch_confirmation();
    test_mpo3_single_plane_validation();
    test_three_stage_flip_protocol();
    test_scanout_fence_retries();
    test_target_aware_flip_wait_abort();
    test_present_target_primary_guard();
    test_bo_scan_wait_predicate();
    printf("ALL 9 disp_flip_sync HOST SUITES PASSED!\n");
    return 0;
}
