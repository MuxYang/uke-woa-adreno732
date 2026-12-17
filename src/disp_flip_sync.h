/*
 * disp_flip_sync.h - Pure portable C logic for DPU9 MPO3 flip latch confirmation
 * and honest single-plane MPO3 validation on Xiaomi Pad 6S Pro (SM8550, DPU 9.0).
 *
 * Shared between disp.c (WDDM 2.7 ARM64 KMD) and tests/test_disp_flip_sync_host.c
 * (macOS/Linux ASan+UBSan host unit tests).
 */
#ifndef A740_DISP_FLIP_SYNC_H
#define A740_DISP_FLIP_SYNC_H

#include <stdint.h>

/* Actual DMA ownership is independent of WDDM PresentId acknowledgements.
 * Zero denotes the fixed splash/staging buffer. Never promote on a synthetic
 * VSync timeout, only on observation of the corresponding cleared flush. */
typedef struct {
    uint64_t active, pending;
    /* An ambiguous register overwrite is different from replacing an
     * unprogrammed software snapshot. Only the former can still be live. */
    uint64_t superseded[4];
    uint32_t count, mask;
} A740_SCAN_SLOT;

static inline void a740_scan_latch(A740_SCAN_SLOT *s, uint32_t flush)
{
    if (s->mask && !(flush & s->mask)) {
        s->active = s->pending;
        s->pending = 0;
        s->count = 0;
        s->mask = 0;
    }
}

static inline void a740_scan_arm(A740_SCAN_SLOT *s, uint64_t id,
                                 uint32_t before, uint32_t written)
{
    a740_scan_latch(s, before);
    if (written) {
        /* The previous flush can latch between the read and the new
         * register write. Keep its BO until the replacement latches.
         * Multiple ambiguous overwrites require a conservative snapshot. */
        if (s->mask && s->pending && s->pending != id && s->pending != s->active) {
            uint32_t i, capacity = sizeof(s->superseded) / sizeof(s->superseded[0]);
            for (i = 0; i < s->count && i < capacity; ++i)
                if (s->superseded[i] == s->pending) break;
            if (i == s->count) {
                if (i < capacity) s->superseded[i] = s->pending;
                ++s->count; /* capacity + 1 means unknown until latch */
            }
        }
        s->pending = id;
        s->mask |= written;
    }
}

static inline int a740_scan_owns(const A740_SCAN_SLOT *s, uint64_t id)
{
    if (!id) return 0;
    if (s->active == id || s->pending == id ||
        s->count > sizeof(s->superseded) / sizeof(s->superseded[0])) return 1;
    for (uint32_t i = 0; i < s->count; ++i)
        if (s->superseded[i] == id) return 1;
    return 0;
}

/* An old wake must never resurrect a retired, superseded or already
 * committed snapshot. Odd sequence numbers mean a writer is active. */
static inline int a740_mpo_retry_current(int32_t retry, int32_t current, int32_t committed)
{
    return retry != 0 && !(retry & 1) && retry == current && retry != committed;
}

/* Interrupt-time units. Leave room for one complete refresh and a late
 * wake at low refresh rates. An invalid mode must still have a finite cap. */
static inline uint32_t a740_panel_frame_ticks(uint32_t hz)
{
    if (hz < 30u || hz > 144u) hz = 30u;
    return (10000000u + hz - 1u) / hz;
}

static inline uint32_t a740_panel_latch_budget(uint32_t hz)
{
    uint32_t ticks = a740_panel_frame_ticks(hz) + 40000u;
    return ticks < 240000u ? 240000u : ticks;
}

/* V1 has no retirement result. When an application has a replacement in
 * flight, allow a previous latch and a new latch around its producer/copy
 * budget. This is a single absolute bound, never renewed on a wake. */
static inline uint32_t a740_scanout_wait_budget(uint32_t ms, uint32_t hz, int replacing)
{
    if (!ms || ms > 40u) ms = 25u;
    return ms * 10000u + (replacing ? 2u * a740_panel_frame_ticks(hz) : 0u);
}

/* INTF counts pixels, with an inclusive last active pixel. Keep the last
 * 30 lines of back porch clear for the first fetch after an SMMU switch. */
static inline int a740_dpu_blank_line(uint32_t line, uint32_t vtotal,
                                      uint32_t first, uint32_t last)
{
    return first < last && last < vtotal && line < vtotal &&
           (line > last || (first > 30u && line < first - 30u));
}

/* Uke switches refresh rate by extending vertical front porch. Preserve
 * the boot-programmed fetch lead, including the sub-line pixel offset. */
static inline uint32_t a740_dpu_retime_fetch(uint32_t fetch, uint32_t old_period,
                                            uint32_t new_period)
{
    if (!fetch || fetch >= old_period || old_period - fetch >= new_period) return 0u;
    return new_period - (old_period - fetch);
}

/* Both immediate and worker submissions must respect the same fetch window.
 * An expired software wait cannot make a pending hardware flush safe. */
static inline int a740_dpu_can_arm(uint32_t flush, uint32_t mask, uint32_t line,
                                  uint32_t vtotal, uint32_t htotal,
                                  uint32_t fetch, uint32_t config)
{
    if (flush == UINT32_MAX || (flush & mask) != 0u ||
        htotal == 0u || htotal == UINT16_MAX || line >= vtotal ||
        fetch == UINT32_MAX || config == UINT32_MAX) return 0;
    uint32_t deadline = fetch / htotal;
    if (deadline < 2u || deadline >= vtotal || !(config & (1u << 31))) {
        deadline = vtotal > 160u ? vtotal - 160u : vtotal;
    }
    return line + 1u < deadline;
}

/* Reusing a DP staging slot requires both independent hardware observations. */
static inline int a740_dp_staging_latched(uint32_t flush, uint32_t mask,
                                          uint32_t frame, uint32_t before)
{
    return mask != 0 && flush != UINT32_MAX && frame != UINT32_MAX &&
           (flush & mask) == 0 && frame != before;
}

/* A live scanout can retire only after its flush bits clear. Frame advance
 * alone is insufficient when the flush misses the fetch deadline. */
static inline int a740_dpu_is_flip_latched(
    uint32_t ctl_flush_reg,
    uint32_t active_flush_mask,
    uint32_t cur_frame_cnt,
    uint32_t flip_frame_cnt
) {
    if (ctl_flush_reg == UINT32_MAX || cur_frame_cnt == UINT32_MAX) return 0;
    if (active_flush_mask != 0u) {
        return (ctl_flush_reg & active_flush_mask) == 0u;
    }
    return cur_frame_cnt != flip_frame_cnt;
}

/*
 * Honest single-plane MPO3 support check matching the DPU9 single-layer zero-copy
 * scanout pipeline (VIG0+VIG1 full-screen 1:1 scanout, no QSEED4/rotation/alpha).
 * Multi-plane, scaled, cropped, alpha-blended, or flipped configurations return 0
 * so DWM cleanly composites them on Adreno 740 instead of dropping overlay planes.
 */
static inline int a740_mpo3_validate_single_plane(
    uint32_t plane_count,
    uint32_t post_comp_count,
    int32_t  src_l,
    int32_t  src_t,
    int32_t  src_r,
    int32_t  src_b,
    int32_t  dst_l,
    int32_t  dst_t,
    int32_t  dst_r,
    int32_t  dst_b,
    uint32_t rotation,
    uint32_t alpha_blend,
    uint32_t flip_flags,
    uint32_t panel_w,
    uint32_t panel_h
) {
    int32_t src_w, src_h, dst_w, dst_h;
    if (plane_count != 1u || post_comp_count != 0u) {
        return 0;
    }
    if (rotation != 1u) { /* D3DDDI_ROTATION_IDENTITY == 1 */
        return 0;
    }
    if (alpha_blend != 0u) {
        return 0;
    }
    if ((flip_flags & 3u) != 0u) { /* VerticalFlip (0x1) | HorizontalFlip (0x2) */
        return 0;
    }
    if (src_l != 0 || src_t != 0 || dst_l != 0 || dst_t != 0) {
        return 0;
    }
    src_w = src_r - src_l;
    src_h = src_b - src_t;
    dst_w = dst_r - dst_l;
    dst_h = dst_b - dst_t;
    if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0) {
        return 0;
    }
    if (src_w != dst_w || src_h != dst_h) {
        return 0;
    }
    if (panel_w > 0u && (uint32_t)dst_w != panel_w) {
        return 0;
    }
    if (panel_h > 0u && (uint32_t)dst_h != panel_h) {
        return 0;
    }
    return 1;
}

/* One budget per worker dispatch, shared across planes and replacements.
 * Only a producer that used the entire budget may time out. Give a newer
 * producer a fresh dispatch instead of charging it for an older frame. */
typedef struct {
    uint32_t fence, producers, slices;
} A740_SCAN_WAIT;

enum { A740_SCAN_WAIT_SLICE, A740_SCAN_REQUEUE, A740_SCAN_TIMEOUT };

static inline int a740_scan_wait_next(A740_SCAN_WAIT *s, uint32_t fence, uint32_t max_slices)
{
    if (fence != s->fence) {
        s->fence = fence;
        ++s->producers;
    }
    if (s->slices >= max_slices)
        return s->producers == 1 ? A740_SCAN_TIMEOUT : A740_SCAN_REQUEUE;
    if (s->producers > 8u) return A740_SCAN_REQUEUE;
    ++s->slices;
    return A740_SCAN_WAIT_SLICE;
}

/* Target-aware abort predicate for scanout fence waits:
 * Target 0 (internal DSI) checks tgt0_blank; Target 1 (external DP) checks dp_active/dp_visible
 * and MUST NEVER abort when Target 0 is blanked in Second-screen-only mode! */
static inline int a740_disp_flip_wait_aborted(
    int disp_started,
    int is_dp_target,
    int tgt0_blank,
    int dp_active,
    int dp_visible
) {
    if (!disp_started) {
        return 1;
    }
    if (is_dp_target) {
        return (!dp_active || !dp_visible) ? 1 : 0;
    }
    return tgt0_blank ? 1 : 0;
}

/*
 * Determine whether a DxgkDdiPresent Blt/Fill destination allocation targets
 * a given display target (Target 0 internal DSI or Target 1 external DP).
 *
 * Non-primary offscreen / shadow / staging / GDI / UMD surfaces default to
 * Desc.vidpn == 0 without TOPAZGPU_ALLOC_F_PRIMARY. In Second-screen-only
 * (g_Tgt1SrcId == 0) or Clone mode, matching on vidpn alone without requiring
 * TOPAZGPU_ALLOC_F_PRIMARY would hijack g_DpFlipAlloc with a small offscreen
 * window surface (e.g. a 1071x76 CEF marquee strip) and stretch it fullscreen.
 */
static inline int a740_disp_present_matches_target(
    int is_current_flip_alloc,
    int is_primary_alloc,
    int32_t tgt_src_id,
    uint32_t dst_vidpn
) {
    if (is_current_flip_alloc) {
        return 1;
    }
    return (is_primary_alloc && tgt_src_id >= 0 && tgt_src_id == (int32_t)dst_vidpn) ? 1 : 0;
}

/*
 * Determine whether DispWaitBoNotScanning() must block a GPU submit from
 * overwriting a BO that a display target (Target 0 internal DSI or Target 1
 * external DP) is currently scanning or has armed in CTL_FLUSH.
 *
 * Returns:
 *   2 : active scanout BO with a DIFFERENT replacement armed (including a fixed CPU buffer)
 *       (wait for hardware VBlank latch; caller can use longer wake cap).
 *   1 : must wait (BO is armed as pending, or active with queued flip / non-compositor client).
 *  -1 : compositor (allow_no_flip_skip != 0) self-deadlock skip (no replacement flip in flight).
 *   0 : BO is not scanning on this target.
 */
static inline int a740_disp_bo_scan_wait_needed(
    int is_pending_bo,
    int is_active_bo,
    int has_other_pending_bo,
    int flip_queued,
    int allow_no_flip_skip
) {
    if (is_pending_bo) {
        return 1;
    }
    if (is_active_bo) {
        if (has_other_pending_bo) {
            return 2;
        }
        if (flip_queued) {
            return 1;
        }
        if (allow_no_flip_skip) {
            return -1;
        }
        return 1;
    }
    return 0;
}

#endif /* A740_DISP_FLIP_SYNC_H */
