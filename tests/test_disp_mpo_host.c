/*
 * test_disp_mpo_host.c - Exhaustive ASan+UBSan Host Unit Tests for SM8550 DPU 9.0
 *                        Multi-Plane Overlay (MPO3) & Dual-LM Source-Split Engine
 *
 * Verifies exact Linux mainline dpu1 register encodings (dpu_9_0_sm8550.h,
 * dpu_hw_ctl.c, dpu_hw_lm.c, dpu_hw_sspp.c, dpu_hw_util.c, dpu_crtc.c) and
 * WDDM 2.7 MPO3 + Independent Flip (iFlip) semantics across all edge cases.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "../src/disp_mpo.h"
#include "../src/disp_rotate.h"

static int g_Fail = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_Fail++; \
    } \
} while (0)

/* ============================================================================
 * Mock SM8550 MDP MMIO Register File (records every write + guards DP pipes!)
 * ========================================================================== */
#define MOCK_MAX_WRITES 2048U

typedef struct _MOCK_WRITE {
    uint32_t off;
    uint32_t val;
} MOCK_WRITE;

typedef struct _MOCK_MDP {
    uint32_t   write_cnt;
    MOCK_WRITE writes[MOCK_MAX_WRITES];
    int        dp_pipe_touched;
    int        dma_vig_only_touched;
} MOCK_MDP;

static uint32_t mock_rd32(void *ctx, uint32_t off)
{
    MOCK_MDP *m = (MOCK_MDP *)ctx;
    for (int i = (int)m->write_cnt - 1; i >= 0; i--) {
        if (m->writes[i].off == off) return m->writes[i].val;
    }
    return 0U;
}

static void mock_wr32(void *ctx, uint32_t off, uint32_t val)
{
    MOCK_MDP *m = (MOCK_MDP *)ctx;
    /* Guard: Target 0 MUST NEVER touch DP Target 1 VIG2 (0x8000), VIG3 (0xA000),
     * LM2 (0x46000), LM3 (0x47000), or CTL_2 (0x17000)! */
    if ((off >= 0x08000U && off < 0x0C000U) ||
        (off >= 0x46000U && off < 0x48000U) ||
        (off >= 0x17000U && off < 0x18000U)) {
        m->dp_pipe_touched = 1;
    }
#ifdef ADRENO_TARGET_UKE
    if ((off >= 0x24000U && off < 0x26000U) || (off >= 0x2E000U && off < 0x30000U)) {
        m->dp_pipe_touched = 1;
    }
#endif
    /* Guard: DMA0..5 SSPPs (0x24000..0x2FFFF) have len=0x344 (NO QSEED 0xA00 / CSC10 0x1A00!) */
    if (off >= 0x24000U && off < 0x30000U) {
        uint32_t rel = off & 0x1FFFU;
        if (rel >= 0x344U) {
            m->dma_vig_only_touched = 1;
        }
    }
    if (m->write_cnt >= MOCK_MAX_WRITES) {
        CHECK(m->write_cnt < MOCK_MAX_WRITES);
        return;
    }
    m->writes[m->write_cnt].off = off;
    m->writes[m->write_cnt].val = val;
    m->write_cnt++;
}

static int mock_find_last(const MOCK_MDP *m, uint32_t off, uint32_t *out_val)
{
    for (int i = (int)m->write_cnt - 1; i >= 0; i--) {
        if (m->writes[i].off == off) {
            if (out_val) *out_val = m->writes[i].val;
            return 1;
        }
    }
    return 0;
}

static uint32_t mock_count(const MOCK_MDP *m, uint32_t base, uint32_t bytes)
{
    uint32_t count = 0;
    for (uint32_t i = 0; i < m->write_cnt; ++i) {
        if (m->writes[i].off >= base && m->writes[i].off - base < bytes) ++count;
    }
    return count;
}

static void check_bilinear(MOCK_MDP *m, const A740_MPO_HW_PIPE *p, uint32_t op)
{
    uint32_t src = (p->src_h << 16) | p->src_w;
    uint32_t uv = p->is_yuv ? ((p->src_h / 2U) << 16) | (p->src_w / 2U) : src;
    uint32_t q = p->sspp_off + DPU9_MPO_VIG_QSEED_BASE;
    CHECK(p->scaler_en && !p->qseed_de_enabled && !p->qseed_lut_required);
    CHECK(mock_rd32(m, q + DPU9_MPO_QSEED_OP_MODE) == op);
    CHECK(mock_rd32(m, q + DPU9_MPO_QSEED_PRELOAD) == 0x02040204U);
    CHECK(mock_rd32(m, q + DPU9_MPO_QSEED_SRC_Y_RGB) == src);
    CHECK(mock_rd32(m, q + DPU9_MPO_QSEED_SRC_UV) == uv);
    for (uint32_t c = 0; c < 3; ++c) {
        uint32_t pe = p->sspp_off + 0x100U + c * 16;
        CHECK(mock_count(m, pe, 12) == 3);
        CHECK(!mock_rd32(m, pe) && !mock_rd32(m, pe + 4));
        CHECK(mock_rd32(m, pe + 8) == (c == 1 ? uv : src));
    }
    for (uint32_t i = 0; i < 4; ++i) {
        uint32_t val;
        CHECK(mock_find_last(m, q + 0x90U + 4 * i, &val) && val == 0);
    }
    CHECK(mock_count(m, q, 0x1000U) == 13);
    CHECK(!mock_count(m, q + 0x024U, 28) && !mock_count(m, q + 0x04CU, 0x44U));
    CHECK(!mock_count(m, q + 0x100U, 0x300U));
}

static A740_MPO_PLANE_IN make_rgb_plane(
    uint32_t layer, uint32_t fmt, uint32_t alpha,
    int32_t x, int32_t y, int32_t w, int32_t h, uint32_t iova)
{
    A740_MPO_PLANE_IN p;
    memset(&p, 0, sizeof(p));
    p.enabled     = 1U;
    p.layer_index = layer;
    p.format      = fmt;
    p.alpha_blend = alpha;
    p.rotation    = 1U; /* D3DDDI_ROTATION_IDENTITY */
    p.color_space = A740_CS_RGB_FULL_G22_P709;
    p.src_l       = 0;
    p.src_t       = 0;
    p.src_r       = w;
    p.src_b       = h;
    p.dst_l       = x;
    p.dst_t       = y;
    p.dst_r       = x + w;
    p.dst_b       = y + h;
    p.surf_w      = (uint32_t)w;
    p.surf_h      = (uint32_t)h;
    p.pitch_bytes = (uint32_t)w * 4U;
    p.bo_size     = (uint64_t)p.pitch_bytes * (uint64_t)h;
    p.iova_base   = iova;
    return p;
}

/* Uke fullscreen game buffer alternating with a fixed BGRA CPU buffer. */
static void test_cpu_stage_iflip(void)
{
    A740_MPO_PLANE_IN game = make_rgb_plane(0, A740_MPO_FMT_A8B8G8R8, 0, 0, 0, 3200, 2136, 0xecfb4000U);
    A740_MPO_FRAME_PLAN direct, stage;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    A740_MPO_COMMIT_RESULT res;
    uint32_t vig = DPU9_MPO_FLUSH_VIG0 | DPU9_MPO_FLUSH_VIG1;
    CHECK(a740_mpo_plan_frame(&game, 1, 3200, 2136, 1, 0, 0, 1, &direct, NULL));
    a740_mpo_build_single_plane_plan(3200, 2136, A740_MPO_FMT_X8R8G8B8, 12800, 0x90000000U, 1, 0, &stage);
    for (unsigned i = 0; i < 2; ++i) {
        const A740_MPO_FRAME_PLAN *next = i ? &direct : &stage;
        const A740_MPO_FRAME_PLAN *prev = i ? &stage : &direct;
        memset(&mdp, 0, sizeof(mdp));
        CHECK(a740_mpo_compute_write_flush_mask(next, prev) == vig);
        a740_mpo_commit_plan(&io, next, prev, 0, 0, &res);
        CHECK(res.fast_iflip && !res.full_reconfig && res.flush_written == vig);
        CHECK(mdp.write_cnt == 5 && res.layer_flushed_mask == 1);
        for (unsigned j = 0; j < 2; ++j) {
            uint32_t off = next->pipes[j].sspp_off;
            CHECK(mock_rd32(&mdp, off + DPU9_MPO_SSPP_SRC_UNPACK) ==
                  (i ? DPU9_MPO_UNPACK_RGBA : DPU9_MPO_UNPACK_BGRA));
            CHECK(mock_rd32(&mdp, off + DPU9_MPO_SSPP_SRC0_ADDR) == next->pipes[j].src0_addr);
        }
        CHECK(mdp.writes[4].off == DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FLUSH);
    }
    a740_mpo_build_single_plane_plan(3200, 2136, A740_MPO_FMT_X8R8G8B8, 13056, 0x90000000U, 1, 0, &stage);
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &stage, &direct, 0, 0, &res);
    CHECK(res.fast_iflip && res.flush_written == vig && mdp.write_cnt == 7);
    for (unsigned j = 0; j < 2; ++j) {
        CHECK(mock_rd32(&mdp, stage.pipes[j].sspp_off + DPU9_MPO_SSPP_SRC_YSTRIDE0) == 13056);
    }
    /* D0 replay and actual geometry changes must still program hardware. */
    stage.needs_reprogram = 1;
    CHECK(a740_mpo_compute_write_flush_mask(&direct, &stage) & DPU9_MPO_FLUSH_CTL);
    a740_mpo_build_single_plane_plan(3200, 2136, A740_MPO_FMT_X8R8G8B8, 12800, 0x90000000U, 0, 0, &stage);
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &stage, &direct, 0, 0, &res);
    CHECK(mock_count(&mdp, DPU9_MPO_SSPP_VIG1_OFF + DPU9_MPO_SSPP_SRC_XY, 4) == 1);
    CHECK(mock_rd32(&mdp, DPU9_MPO_SSPP_VIG1_OFF + DPU9_MPO_SSPP_SRC0_ADDR) == 0x90001900U);
    a740_mpo_build_single_plane_plan(3200, 2136, A740_MPO_FMT_X8R8G8B8, 12800, 0x90000000U, 1, 1, &stage);
    CHECK(stage.layer_visible_mask == 2 && stage.layer_flush_mask[1] == vig && !stage.layer_flush_mask[0]);
    CHECK(stage.pipes[0].layer_index == 1 && stage.pipes[1].layer_index == 1);
    CHECK(a740_mpo_compute_write_flush_mask(&direct, &stage) & DPU9_MPO_FLUSH_CTL);
}

/* ============================================================================
 * 1. Single-plane full-screen 3048x2032 Dual-LM (matches ABL boot config)
 * ========================================================================== */
static void test_single_plane_fullscreen(void)
{
    A740_MPO_PLANE_IN in = make_rgb_plane(0U, A740_MPO_FMT_X8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    A740_MPO_FRAME_PLAN plan;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    A740_MPO_COMMIT_RESULT res;
    uint32_t v = 0U;

    memset(&mdp, 0, sizeof(mdp));
    CHECK(a740_mpo_plan_frame(&in, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan, NULL) == 1);
    CHECK(plan.stage_count == 1U);
    CHECK(plan.pipe_count == 2U);
    CHECK(plan.pipes[0].pipe_id == A740_PIPE_VIG0);
    CHECK(plan.pipes[0].src_x == 0U && plan.pipes[0].src_w == 1524U);
    CHECK(plan.pipes[0].out_x == 0U && plan.pipes[0].out_w == 1524U);
    CHECK(plan.pipes[1].pipe_id == A740_PIPE_VIG1);
    CHECK(plan.pipes[1].src_x == 1524U && plan.pipes[1].src_w == 1524U);
    CHECK(plan.pipes[1].out_x == 1524U && plan.pipes[1].out_w == 1524U);
    CHECK(plan.fetch_pipe_active == ((1U << 16) | (1U << 17)));
    /* DPU_STAGE_0 -> mix=2 for VIG0(shift 0) & VIG1(shift 3) | BORDER_OUT(BIT 24) */
    CHECK(plan.ctl_layer[0] == (DPU9_MPO_CTL_BORDER_OUT | (2U << 0) | (2U << 3)));
    CHECK(plan.stage_blend_op[0] == DPU9_MPO_BLEND_OP_OPAQUE);
    CHECK(plan.lm_color3_mask == (1U << 1));

    a740_mpo_commit_plan(&io, &plan, NULL, 0U, (1U << 31), &res);
    for (uint32_t i = 0; i < 2; ++i) {
        uint32_t q = plan.pipes[i].sspp_off + DPU9_MPO_VIG_QSEED_BASE;
        CHECK(!plan.pipes[i].scaler_en);
        CHECK(mock_count(&mdp, q, 0x1000U) == 1);
        CHECK(mock_rd32(&mdp, q + DPU9_MPO_QSEED_OP_MODE) == 0x4000U);
    }
    CHECK(mdp.dp_pipe_touched == 0);
    CHECK(mdp.dma_vig_only_touched == 0);
    CHECK(res.full_reconfig == 1U && res.fast_iflip == 0U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_SSPP_SRC_FORMAT, &v) && v == DPU9_MPO_FMT_RGBX8888);
    CHECK(mock_find_last(&mdp, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE, &v) && v == (1U << 1));
    CHECK(mock_find_last(&mdp, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OP_MODE, &v) && v == ((1U << 31) | (1U << 1)));
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FLUSH, &v) &&
          v == (DPU9_MPO_FLUSH_VIG0 | DPU9_MPO_FLUSH_VIG1 | DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1 | DPU9_MPO_FLUSH_CTL));
}

/* ============================================================================
 * 2. 2-Plane Edge + DWM Alpha UI (WDDM Z-order inversion + Independent Flip!)
 * ========================================================================== */
#ifndef ADRENO_TARGET_UKE
static void test_two_plane_alpha_and_iflip(void)
{
    A740_MPO_PLANE_IN planes[2];
    A740_MPO_FRAME_PLAN plan1, plan2, plan3;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    A740_MPO_COMMIT_RESULT res;
    uint32_t v = 0U;

    /* Layer 0 (TOP-MOST): DWM UI with Premultiplied Alpha (full-screen 3048x2032, BGRA8) */
    planes[0] = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U, 0, 0, 3048, 2032, 0x42000000U);
    /* Layer 1 (BOTTOM): Edge SwapChain (opaque RGBA8, 3048x1936 above taskbar) */
    planes[1] = make_rgb_plane(1U, A740_MPO_FMT_A8B8G8R8, 0U, 0, 0, 3048, 1936, 0x44000000U);

    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan1, NULL) == 1);
    CHECK(plan1.stage_count == 2U);
    CHECK(plan1.pipe_count == 4U);
    /* Layer 1 (bottom) -> DPU_STAGE_0 (VIG0+VIG1, opaque, RGBA unpack 0x03010002) */
    CHECK(plan1.pipes[0].layer_index == 1U && plan1.pipes[0].stage_idx == 0U && plan1.pipes[0].pipe_id == A740_PIPE_VIG0);
    CHECK(plan1.pipes[0].src_unpack == DPU9_MPO_UNPACK_RGBA);
    CHECK(plan1.pipes[0].src_format == DPU9_MPO_FMT_RGBX8888); /* alpha_blend=0 -> opaque SRCC3_EN=0 */
    CHECK(plan1.stage_blend_op[0] == DPU9_MPO_BLEND_OP_OPAQUE);
    /* Layer 0 (top) -> DPU_STAGE_1 (DMA0+DMA1, Premultiplied Alpha 0x0600, BGRA SRCC3_EN=1!) */
    CHECK(plan1.pipes[2].layer_index == 0U && plan1.pipes[2].stage_idx == 1U && plan1.pipes[2].pipe_id == A740_PIPE_DMA0);
    CHECK(plan1.pipes[2].src_unpack == DPU9_MPO_UNPACK_BGRA);
    CHECK(plan1.pipes[2].src_format == DPU9_MPO_FMT_RGBA8888); /* SRCC3_EN=1! */
    CHECK(plan1.stage_blend_op[1] == DPU9_MPO_BLEND_OP_PREMULTI);
    /* CTL_LAYER: BORDER_OUT | VIG0@mix2 | VIG1@mix2 | DMA0@mix3(<<18) | DMA1@mix3(<<21) */
    CHECK(plan1.ctl_layer[0] == (DPU9_MPO_CTL_BORDER_OUT | (2U << 0) | (2U << 3) | (3U << 18) | (3U << 21)));
    CHECK(plan1.fetch_pipe_active == ((1U << 16) | (1U << 17) | (1U << 0) | (1U << 1)));
    CHECK(plan1.lm_color3_mask == ((1U << 1) | (1U << 2)));

    /* Commit Frame 1 (full atomic reconfig) */
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan1, NULL, 0U, (1U << 31), &res);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(res.full_reconfig == 1U && res.fast_iflip == 0U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_STAGE0_BASE + DPU9_MPO_LM_STAGE_STRIDE, &v) &&
          v == DPU9_MPO_BLEND_OP_PREMULTI);

    /* Frame 2: Independent Flip of ONLY Edge (Layer 1 -> new buffer 0x46000000), DWM UI unchanged! */
    planes[1].iova_base = 0x46000000U;
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan2, NULL) == 1);
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan2, &plan1, 0U, (1U << 31), &res);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(res.fast_iflip == 1U && res.full_reconfig == 0U);
    /* ONLY VIG0 & VIG1 SRC0_ADDR + YSTRIDE0 + CTL_FLUSH = 5 writes total! ZERO LM/DMA/CTL_LAYER writes! */
    CHECK(mdp.write_cnt == 5U);
    CHECK(res.flush_written == (DPU9_MPO_FLUSH_VIG0 | DPU9_MPO_FLUSH_VIG1));
    CHECK(res.layer_flushed_mask == (1U << 1)); /* ONLY Layer 1 flushed! */

    /* Frame 3: Teardown back to 1 plane -> must flush previously-active DMA0|DMA1 + LM + CTL! */
    CHECK(a740_mpo_plan_frame(&planes[0], 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan3, NULL) == 1);
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan3, &plan2, 0U, (1U << 31), &res);
    CHECK(res.full_reconfig == 1U);
    CHECK((res.flush_written & (DPU9_MPO_FLUSH_DMA0 | DPU9_MPO_FLUSH_DMA1)) == (DPU9_MPO_FLUSH_DMA0 | DPU9_MPO_FLUSH_DMA1));
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FETCH_PIPE_ACT, &v) && v == 0x30000U);
}

/* ============================================================================
 * 3. 4-Plane Composition (VIG0+1, DMA0+1, DMA2+3, DMA4+5 + CTL_LAYER_EXT2/EXT4)
 * ========================================================================== */
static void test_four_planes_all_pairs(void)
{
    A740_MPO_PLANE_IN planes[4];
    A740_MPO_FRAME_PLAN plan;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    uint32_t v = 0U;

    planes[0] = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U,  100,  100,  800,  600, 0x41000000U); /* pure left -> DMA4 */
    planes[1] = make_rgb_plane(1U, A740_MPO_FMT_A8R8G8B8, 1U, 1800,  200, 1000,  800, 0x42000000U); /* pure right -> DMA2 */
    planes[2] = make_rgb_plane(2U, A740_MPO_FMT_A8R8G8B8, 1U,  900,  300, 1200,  900, 0x43000000U); /* narrow cross-seam -> DMA0 */
    planes[3] = make_rgb_plane(3U, A740_MPO_FMT_X8R8G8B8, 0U,    0,    0, 3048, 2032, 0x44000000U); /* fullscreen -> VIG0+VIG1 */

    CHECK(a740_mpo_plan_frame(planes, 4U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan, NULL) == 1);
    CHECK(plan.stage_count == 4U);
    CHECK(plan.pipe_count == 5U); /* VIG0+VIG1 (stage 0) + DMA0 (stage 1) + DMA2 (stage 2) + DMA4 (stage 3) */
    /* Verify CTL_LAYER_EXT2 (DMA2 @ mix 4, shift 0) and CTL_LAYER_EXT4 (DMA4 @ mix 5, shift 0) */
    CHECK(plan.ctl_layer[2] == (4U << 0));
    CHECK(plan.ctl_layer[4] == (5U << 0));
    CHECK(plan.fetch_pipe_active == ((1U << 16) | (1U << 17) | (1U << 0) | (1U << 2) | (1U << 4)));
    /* Verify global Source-Split OUT_XY on pure-left, pure-right, and cross-seam pipes */
    CHECK(plan.pipes[2].out_x == 900U && plan.pipes[2].out_w == 1200U);   /* cross-seam single SSPP! */
    CHECK(plan.pipes[3].out_x == 1800U && plan.pipes[3].out_w == 1000U);  /* pure-right global x=1800 */
    CHECK(plan.pipes[4].out_x == 100U && plan.pipes[4].out_w == 800U);    /* pure-left global x=100 */

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan, NULL, 0U, (1U << 31), NULL);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT4_LM0, &v) && v == 5U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT4_LM1, &v) && v == 5U);
}

/* ============================================================================
 * 4. Offscreen Clipping, ClipRect Intersection & Wide Cross-Seam Split (x=1524)
 * ========================================================================== */
#endif
static void test_clipping_and_wide_cross_seam(void)
{
    A740_MPO_PLANE_IN p;
    A740_MPO_FRAME_PLAN plan;

    /* 2200px-wide window dragged partially off left edge: dst=[-200..2000), clipped to [0..2000) -> w=2000 > 1524 */
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, -200, -50, 2200, 1200, 0x40000000U);
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan, NULL) == 1);
    CHECK(plan.pipe_count == 2U);
    /* Left half: dst=[0..1524), src_x=200, src_y=50, w=1524, h=1150 */
    CHECK(plan.pipes[0].src_x == 200U && plan.pipes[0].src_y == 50U);
    CHECK(plan.pipes[0].src_w == 1524U && plan.pipes[0].src_h == 1150U);
    CHECK(plan.pipes[0].out_x == 0U && plan.pipes[0].out_y == 0U && plan.pipes[0].out_w == 1524U);
    /* Right half: dst=[1524..2000), src_x=1724, src_y=50, w=476, h=1150 */
    CHECK(plan.pipes[1].src_x == 1724U && plan.pipes[1].src_y == 50U);
    CHECK(plan.pipes[1].src_w == 476U && plan.pipes[1].src_h == 1150U);
    CHECK(plan.pipes[1].out_x == 1524U && plan.pipes[1].out_y == 0U && plan.pipes[1].out_w == 476U);

    /* ClipRect intersection: full-screen plane clipped to [1523..1525) (2px seam sliver!) */
    p = make_rgb_plane(0U, A740_MPO_FMT_X8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    p.has_clip_rect = 1U;
    p.clip_l = 1523; p.clip_t = 100; p.clip_r = 1525; p.clip_b = 200;
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan, NULL) == 1);
    CHECK(plan.pipe_count == 1U);
    CHECK(plan.pipes[0].src_x == 1523U && plan.pipes[0].src_w == 2U);
    CHECK(plan.pipes[0].out_x == 1523U && plan.pipes[0].out_w == 2U);
}

/* ============================================================================
 * 5. YUV NV12 + QSEED4 Scaling + CSC10 Assignment Strictly to VIG0+VIG1
 * ========================================================================== */
#ifndef ADRENO_TARGET_UKE
static void test_nv12_csc10_and_qseed4(void)
{
    A740_MPO_PLANE_IN planes[2];
    A740_MPO_FRAME_PLAN plan;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    uint32_t v = 0U;

    /* Layer 0 (top): DWM UI 3048x2032 Premultiplied Alpha (1:1 RGB -> DMA0+DMA1!) */
    planes[0] = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U, 0, 0, 3048, 2032, 0x42000000U);

    /* Layer 1 (bottom): 1920x1080 NV12 video scaled to full-screen 3048x2032 -> MUST get VIG0+VIG1! */
    memset(&planes[1], 0, sizeof(planes[1]));
    planes[1].enabled     = 1U;
    planes[1].layer_index = 1U;
    planes[1].format      = A740_MPO_FMT_NV12;
    planes[1].rotation    = 1U;
    planes[1].color_space = A740_CS_YCBCR_STUDIO_P709;
    planes[1].src_r       = 1920; planes[1].src_b = 1080;
    planes[1].dst_r       = 3048; planes[1].dst_b = 2032;
    planes[1].surf_w      = 1920U; planes[1].surf_h = 1080U;
    planes[1].pitch_bytes = 1920U;
    planes[1].uv_offset   = 1920U * 1080U;
    planes[1].uv_pitch    = 1920U;
    planes[1].bo_size     = 1920ULL * 1080ULL * 3ULL / 2ULL;
    planes[1].iova_base   = 0x48000000U;

    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan, NULL) == 1);
    CHECK(plan.pipes[0].pipe_id == A740_PIPE_VIG0 && plan.pipes[0].is_yuv == 1U && plan.pipes[0].scaler_en == 1U);
    CHECK(plan.pipes[0].src_format == DPU9_MPO_FMT_NV12);
    CHECK(plan.pipes[0].src_unpack == DPU9_MPO_UNPACK_NV12);
    CHECK(plan.pipes[0].src1_addr == 0x48000000U + 1920U * 1080U);
    CHECK(plan.pipes[0].ystride0 == ((1920U << 16) | 1920U));
    CHECK(plan.pipes[1].pipe_id == A740_PIPE_VIG1 && plan.pipes[1].src_x == 960U && plan.pipes[1].src_w == 960U);
    CHECK(plan.pipes[2].pipe_id == A740_PIPE_DMA0 && plan.pipes[3].pipe_id == A740_PIPE_DMA1);

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan, NULL, 0U, (1U << 31), NULL);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_VIG_CSC10_OP_MODE, &v) && v == 0x3U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_VIG_QSEED_BASE + DPU9_MPO_QSEED_OP_MODE, &v) &&
          (v & 1U) != 0U && (v & (1U << 12)) != 0U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_SSPP_PE_C1C2_REQ, &v) &&
          v == ((540U << 16) | 480U));

    for (uint32_t i = 0; i < 2; ++i) check_bilinear(&mdp, &plan.pipes[i], 0x83035001U);
    planes[1].src_r = 1918; /* 959px is not an even chroma boundary. */
    CHECK(!a740_mpo_plan_frame(&planes[1], 1, 3048, 2032, 1, 0, 0, 0, NULL, NULL));
    CHECK(!a740_mpo_plan_frame(&planes[1], 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    planes[1].src_r = 1920;

    /* 2nd scaled/YUV plane MUST be cleanly rejected (only 1 VIG pair on Target 0!) */
    planes[0].dst_r = 1524; /* Scale Layer 0 down 2x while Layer 1 is NV12 */
    {
        uint32_t fail = 99U;
        CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);
        CHECK(fail == 1U);
    }
}

/* ============================================================================
 * 6. Exhaustive Safety Rejections (Rotation, OPTIMAL, HDR, Scale Bounds, etc.)
 * ========================================================================== */
#endif
static void test_safety_rejections(void)
{
    A740_MPO_PLANE_IN p;
    uint32_t fail = 0U;

    /* OPTIMAL (UBWC/tiled) must be rejected */
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    p.is_optimal = 1U;
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);

    /* Rotated plane must be rejected */
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    p.rotation = 2U; /* ROTATE90 */
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);

    /* H/V mirror flip flags must be rejected */
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    p.flip_flags = 1U;
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);

    /* HDR format (FP16 = 113) and HDR color space (BT.2020 PQ = 12) must be rejected */
    p = make_rgb_plane(0U, 113U, 0U, 0, 0, 3048, 2032, 0x40000000U);
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    p.color_space = 12U;
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);

    /* Scale >8x or <0.25x must be rejected */
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 100, 100, 0x40000000U);
    p.dst_r = 900; /* 9x > 8x */
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);
    p = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 0U, 0, 0, 1000, 1000, 0x40000000U);
    p.dst_r = 200; /* 0.2x < 0.25x */
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 0U, 1U, NULL, &fail) == 0);

    /* Active panel rotation, LUT, or Clone mode must reject hardware MPO */
    p = make_rgb_plane(0U, A740_MPO_FMT_X8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 2U, 0U, 0U, 1U, NULL, &fail) == 0);
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 1U, 0U, 1U, NULL, &fail) == 0);
    CHECK(a740_mpo_plan_frame(&p, 1U, 3048U, 2032U, 1U, 0U, 1U, 1U, NULL, &fail) == 0);

    /* Single-plane revert builder sanity */
    {
        A740_MPO_FRAME_PLAN rev;
        a740_mpo_build_single_plane_plan(3048U, 2032U, A740_MPO_FMT_X8R8G8B8, 12192U, 0xB8000000U, 1U, 0U, &rev);
        CHECK(rev.valid == 1U && rev.stage_count == 1U && rev.pipe_count == 2U);
        CHECK(rev.pipes[0].src0_addr == 0xB8000000U && rev.pipes[1].src0_addr == 0xB8000000U);
        CHECK(rev.pipes[1].src_x == 1524U && rev.pipes[1].out_x == 1524U);
        CHECK(rev.fetch_pipe_active == 0x30000U);
    }
}

#ifdef ADRENO_TARGET_UKE
static void test_uke_pipe_budget_and_iflip(void)
{
    A740_MPO_PLANE_IN p[4] = {
        make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U, 100, 100, 500, 200, 0x40000000U),
        make_rgb_plane(1U, A740_MPO_FMT_A8R8G8B8, 1U, 1400, 200, 900, 400, 0x42000000U),
        make_rgb_plane(2U, A740_MPO_FMT_A8B8G8R8, 0U, 0, 0, 3200, 1000, 0x44000000U),
        make_rgb_plane(3U, A740_MPO_FMT_X8R8G8B8, 0U, 0, 0, 3200, 2136, 0x46000000U),
    };
    A740_MPO_FRAME_PLAN first, next;
    A740_MPO_PLANE_IN half = make_rgb_plane(0U, A740_MPO_FMT_X8R8G8B8,
                                            0U, 0, 0, 1600, 1068, 0x41000000U);
    half.dst_r = 3200;
    half.dst_b = 2136;
    half.restrict_wide_scaling = 1U;
    CHECK(!a740_mpo_plan_frame(&half, 1U, 3200U, 2136U, 1U, 0U, 0U, 1U, &first, NULL));
    half.restrict_wide_scaling = 0U;
    CHECK(a740_mpo_plan_frame(&half, 1U, 3200U, 2136U, 1U, 0U, 0U, 1U, &first, NULL));
    CHECK(first.pipe_count == 2U && first.pipes[0].scaler_en && first.pipes[1].scaler_en);
    CHECK(first.pipes[0].out_w == 1600U && first.pipes[1].out_x == 1600U);
    CHECK(first.pipes[0].phase_step_yh == first.pipes[1].phase_step_yh);
    CHECK(first.pipes[0].phase_step_yh == (1U << 20));
    A740_MPO_COMMIT_RESULT result;
    MOCK_MDP mdp = { 0 };
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    uint32_t value;

    CHECK(a740_mpo_plan_frame(p, 4U, 3200U, 2136U, 1U, 0U, 0U, 1U, &first, NULL));
    CHECK(first.stage_count == 4U && first.pipe_count == 6U);
    CHECK(first.pipes[0].out_w == 1600U && first.pipes[1].out_x == 1600U);
    CHECK(first.pipes[2].pipe_id == A740_PIPE_DMA1 && first.pipes[5].pipe_id == A740_PIPE_DMA4);
    CHECK(first.fetch_pipe_active == 0x3001eU);
    a740_mpo_commit_plan(&io, &first, NULL, 0U, (1U << 31), &result);
    CHECK(!mdp.dp_pipe_touched && !mdp.dma_vig_only_touched);
    CHECK((result.flush_written & (DPU9_MPO_FLUSH_DMA0 | DPU9_MPO_FLUSH_DMA5)) == 0U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT4_LM1, &value) && value == 5U);
    CHECK(mock_find_last(&mdp, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OUT_SIZE, &value) &&
          value == ((2136U << 16) | 1600U));

    /* The same four surfaces after S4 still need a full routing replay. */
    A740_MPO_FRAME_PLAN suspended = first;
    CHECK(a740_mpo_compute_write_flush_mask(&first, &suspended) == 0U);
    suspended.valid = 0;
    uint32_t replay = a740_mpo_compute_write_flush_mask(&first, &suspended);
    CHECK(replay == result.flush_written && (replay & DPU9_MPO_FLUSH_CTL) != 0U);
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &first, &suspended, 0U, (1U << 31), &result);
    CHECK(result.full_reconfig && result.flush_written == replay && !mdp.dp_pipe_touched);
    CHECK(mock_find_last(&mdp, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FLUSH, &value) && value == replay);

    p[0].iova_base += 0x100000U;
    CHECK(a740_mpo_plan_frame(p, 4U, 3200U, 2136U, 1U, 0U, 0U, 1U, &next, NULL));
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &next, &first, 0U, (1U << 31), &result);
    CHECK(result.fast_iflip && result.flush_written == DPU9_MPO_FLUSH_DMA4 && !mdp.dp_pipe_touched);

    p[1] = make_rgb_plane(1U, A740_MPO_FMT_A8R8G8B8, 1U, 0, 0, 2000, 400, 0x42000000U);
    CHECK(!a740_mpo_plan_frame(p, 4U, 3200U, 2136U, 1U, 0U, 0U, 0U, NULL, NULL));
    p[1].dst_r = 2500;
    p[1].restrict_wide_scaling = 1U;
    CHECK(!a740_mpo_plan_frame(&p[1], 1U, 3200U, 2136U, 1U, 0U, 0U, 0U, NULL, NULL));
}
#endif

/* ============================================================================
 * 7. Per-Pipe Partial Geometry Update (moving/scrolling overlay never flushes LM/CTL/other layer)
 * ========================================================================== */
static void test_per_pipe_partial_geometry_update(void)
{
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, NULL, mock_wr32, NULL };
    A740_MPO_PLANE_IN planes[2];
    A740_MPO_FRAME_PLAN plan1, plan2, plan3;
    A740_MPO_COMMIT_RESULT res;
    uint32_t v = 0U;

    /* Uke reserves DMA0 for DP0 even when no monitor is attached. */
#ifdef ADRENO_TARGET_UKE
    const uint32_t overlay_flush = DPU9_MPO_FLUSH_DMA1;
    const uint32_t overlay_base = DPU9_MPO_SSPP_DMA1_OFF;
#else
    const uint32_t overlay_flush = DPU9_MPO_FLUSH_DMA0;
    const uint32_t overlay_base = DPU9_MPO_SSPP_DMA0_OFF;
#endif
    /* Layer 1 = Full-screen webpage (VIG0+VIG1); Layer 0 = Moving/scrolling 800x600 overlay */
    planes[0] = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U, 100, 100, 900, 700, 0x42000000U);
    planes[1] = make_rgb_plane(1U, A740_MPO_FMT_X8R8G8B8, 0U,   0,   0, 3048, 2032, 0x44000000U);
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan1, NULL) == 1);
    CHECK(plan1.stage_count == 2U && plan1.pipe_count == 3U);

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan1, NULL, 0U, (1U << 31), &res);
    CHECK(res.full_reconfig == 1U);

    /* Move Layer 0 by (+32, +48) while Layer 1 (VIG0+VIG1) is untouched */
    planes[0].dst_l += 32; planes[0].dst_r += 32;
    planes[0].dst_t += 48; planes[0].dst_b += 48;
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan2, NULL) == 1);

    /* Predicted flush mask MUST be the overlay pipe only (zero collision with VIG0|VIG1!) */
    CHECK(a740_mpo_compute_write_flush_mask(&plan2, &plan1) == overlay_flush);

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan2, &plan1, 0U, (1U << 31), &res);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(res.fast_iflip == 1U && res.full_reconfig == 0U);
    CHECK(res.flush_written == overlay_flush);
    CHECK(res.layer_flushed_mask == (1U << 0));
    CHECK(mock_find_last(&mdp, overlay_base + DPU9_MPO_SSPP_OUT_XY, &v) &&
          v == ((148U << 16) | 132U));
    /* Layer 1's VIG0/VIG1 and LM/CTL must NOT have been touched */
    CHECK(!mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_SSPP_SRC0_ADDR, &v));
    CHECK(!mock_find_last(&mdp, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE, &v));

    /* Now flip Layer 1 (VIG0+VIG1) in the same VBlank: flush mask MUST be VIG0|VIG1 (disjoint from the overlay!) */
    planes[1].iova_base = 0x46000000U;
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan3, NULL) == 1);
    CHECK(a740_mpo_compute_write_flush_mask(&plan3, &plan2) == (DPU9_MPO_FLUSH_VIG0 | DPU9_MPO_FLUSH_VIG1));
    CHECK((a740_mpo_compute_write_flush_mask(&plan3, &plan2) & overlay_flush) == 0U);
}

static void test_scaled_desktop(void)
{
    A740_MPO_FRAME_PLAN plan;
    MOCK_MDP mdp = {0};
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32, NULL };
    for (uint32_t rot = 1; rot <= 4; ++rot) {
        A740_MPO_PLANE_IN p = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0,
                                              0, 0, 1920, 1080, 0x40000000);
        /* WDDM uses a pre-rotated primary. Verify the same mapping as the
         * raw portrait/landscape cursor test, including nonzero clip origins. */
        int swap = a740_rot_is_portrait(rot);
        A740_VIEWPORT v = a740_viewport(swap ? 1080 : 1920, swap ? 1920 : 1080, 3048, 2032, rot);
        A740_MPO_PLANE_IN independent = p;
        independent.dst_r = 3048;
        independent.dst_b = 2032;
        a740_mpo_fit_primary(&independent, 3048, 2032);
        CHECK(independent.dst_l == 0 && independent.dst_t == 158 &&
              independent.dst_r == 3048 && independent.dst_b == 1872);
        CHECK(a740_mpo_plan_frame(&independent, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
        CHECK(plan.pipes[0].out_y == 158 && plan.pipes[1].out_h == 1714);
        A740_MPO_PLANE_IN clip = p;
        clip.has_clip_rect = 1;
        clip.clip_l = 480; clip.clip_t = 540; clip.clip_r = 1920; clip.clip_b = 1080;
        CHECK(a740_mpo_map_to_panel(&clip, 1920, 1080, 3048, 2032));
        CHECK(clip.clip_l == 762 && clip.clip_t == 1015 && clip.clip_b == 1872);
        CHECK(a740_mpo_map_to_panel(&p, 1920, 1080, 3048, 2032));
        CHECK(a740_mpo_plan_frame(&p, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
        CHECK(plan.pipe_count == 2 && (plan.ctl_layer[0] & DPU9_MPO_CTL_BORDER_OUT));
        memset(&mdp, 0, sizeof(mdp));
        a740_mpo_commit_plan(&io, &plan, NULL, 0, 1u << 31, NULL);
        for (uint32_t j = 0; j < 2; ++j) {
            A740_MPO_HW_PIPE *pipe = &plan.pipes[j];
            uint32_t lm = j ? DPU9_MPO_LM1_OFF : DPU9_MPO_LM0_OFF;
            uint32_t val;
            CHECK(pipe->src_x == j * 960 && pipe->src_w == 960 && pipe->src_h == 1080);
            CHECK(pipe->out_x == j * 1524 && pipe->out_y == v.y);
            CHECK(pipe->out_w * 2 == v.w && pipe->out_h == v.h);
            CHECK(pipe->phase_step_yh == (960ULL << 21) / 1524);
            CHECK(pipe->phase_step_yv == (1080ULL << 21) / 1714);
            CHECK(mock_find_last(&mdp, lm + DPU9_MPO_LM_BORDER_COLOR_0, &val) && !val);
            CHECK(mock_find_last(&mdp, lm + DPU9_MPO_LM_BORDER_COLOR_1, &val) && !val);
            CHECK(mock_rd32(&mdp, pipe->sspp_off + DPU9_MPO_SSPP_OUT_XY) == ((158u << 16) | (j * 1524)));
            CHECK(mock_rd32(&mdp, pipe->sspp_off + DPU9_MPO_VIG_QSEED_BASE +
                            DPU9_MPO_QSEED_DST_SIZE) == ((1714u << 16) | 1524));
        }
    }
    const int modes[][2] = {{3048, 2032}, {2560, 1706}, {1920, 1280}};
    for (unsigned i = 0; i < 3; ++i) {
        A740_MPO_PLANE_IN full = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0,
                                                 0, 0, modes[i][0], modes[i][1], 0x40000000);
        CHECK(a740_mpo_map_to_panel(&full, full.surf_w, full.surf_h, 3048, 2032));
        CHECK(a740_mpo_plan_frame(&full, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
        CHECK(plan.pipes[0].out_y == 0 && plan.pipes[0].out_h == 2032);
        CHECK(plan.pipes[1].out_x == 1524 && plan.pipes[1].out_w == 1524);
    }
}

static void expect_write(const MOCK_MDP *m, uint32_t index, uint32_t off, uint32_t val)
{
    CHECK(index < m->write_cnt && m->writes[index].off == off && m->writes[index].val == val);
}

/* Check the bus trace against literal SM8550 offsets, independently of the
 * driver's register definitions. The first LUT word really is a write of 0. */
static void check_golden_vig(const MOCK_MDP *m, uint32_t vig, int cold)
{
    static const uint32_t lut[] = {
        0x00000000U, 0xFE000200U, 0xFC000400U, 0xFAFF0700U, 0xF9FE0AFFU, 0xF8FC0DFFU,
        0xF6FB10FFU, 0xF6F913FEU, 0xF4F717FEU, 0xF2F51BFEU, 0xF2F21FFDU, 0xF1EF23FDU,
        0xF1EC27FCU, 0xF0E92CFBU, 0xEFE630FBU, 0xEFE235FAU, 0xEEDE3AFAU, 0xEEDA3FF9U,
        0xEED644F8U, 0xEDD249F8U, 0xEECD4EF7U, 0xEDC953F7U, 0xEDC459F6U, 0xEEBF5EF5U,
        0xEDBB64F4U, 0xEDB56AF4U, 0xEEB06FF3U, 0xEEAB74F3U, 0xEEA67AF2U, 0xEEA180F1U,
        0xEF9B85F1U, 0xEF968BF0U, 0xF09090F0U
    };
    static const uint32_t de[] = {
        0x000C000CU, 0x00F48600U, 0x03FF0000U, 0x02000028U,
        0x3F800066U, 0x02004000U, 0x3FE00000U
    };
    const uint32_t base = vig ? 0x6000U : 0x4000U;
    const uint32_t q = base + 0xA00U;
    const uint32_t lr = vig ? 0x00000600U : 0x06000000U;
    const uint32_t init_h = vig ? 0x001A5068U : 0x001A5428U;
    const uint32_t preload = vig ? 0x020C020CU : 0x02060206U;
    uint32_t n = 0;
    while (n < m->write_cnt && m->writes[n].off != base) ++n;
    expect_write(m, n, base, 0x043803C0U);
    expect_write(m, n + 1, base + 8, vig ? 960U : 0U);
    expect_write(m, n + 2, base + 12, (1714U << 16) | 1524U);
    expect_write(m, n + 3, base + 16, (158U << 16) | (vig * 1524U));
    while (n < m->write_cnt && m->writes[n].off != base + 0x100U) ++n;
    for (uint32_t c = 0; c < 3; ++c) {
        uint32_t pe = base + 0x100U + c * 16;
        expect_write(m, n++, pe, lr);
        expect_write(m, n++, pe + 4, 0);
        expect_write(m, n++, pe + 8, 0x043803C6U);
    }
    expect_write(m, n++, base + 0x060U, 0xFFFFU);
    expect_write(m, n++, base + 0x064U, 0xFF00U);
    expect_write(m, n++, base + 0x074U, 0x44556666U);
    expect_write(m, n++, base + 0x078U, 0x00112233U);
    expect_write(m, n++, base + 0x06CU, 1);
#ifdef ADRENO_TARGET_UKE
    expect_write(m, n++, base + 0x134U, 9);
#else
    expect_write(m, n++, base + 0x134U, 15);
#endif
    for (uint32_t i = 0; i < 7; ++i) expect_write(m, n++, q + 0x024U + i * 4, de[i]);
    expect_write(m, n++, q + 0x060U, 0xD9U);
    if (cold) {
        for (uint32_t i = 0; i < 33; ++i) expect_write(m, n++, q + 0x100U + i * 4, lut[i]);
        expect_write(m, n++, q + 0x04CU, 1);
    }
    for (uint32_t i = 0; i < 2; ++i) {
        expect_write(m, n++, q + 0x090U + i * 8, init_h);
        expect_write(m, n++, q + 0x094U + i * 8, 0x001A54E8U);
    }
    for (uint32_t i = 0; i < 2; ++i) {
        expect_write(m, n++, q + 0x010U + i * 8, 0x00142850U);
        expect_write(m, n++, q + 0x014U + i * 8, 0x001429D1U);
    }
    expect_write(m, n++, q + 0x020U, preload);
    expect_write(m, n++, q + 0x040U, 0x043803C6U);
    expect_write(m, n++, q + 0x044U, 0x043803C6U);
    expect_write(m, n++, q + 0x048U, (1714U << 16) | 1524U);
    expect_write(m, n++, q + 0x004U, 0x80004111U);
    expect_write(m, n, base + 0x1A00U, 0);
    CHECK(mock_count(m, q, 0x1000U) == (cold ? 55U : 21U));
    CHECK(!mock_count(m, q + 0x064U, 4)); /* DE_LPF_BLEND */
    CHECK(!mock_count(m, q + 0x300U, 33 * 4));
    CHECK(!m->dp_pipe_touched && !m->dma_vig_only_touched);
}

static A740_MPO_PLANE_IN scaled_primary(int32_t w, int32_t h)
{
    A740_MPO_PLANE_IN in = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, w, h, 0x40000000U);
    CHECK(a740_mpo_map_to_panel(&in, in.surf_w, in.surf_h, 3048, 2032));
    return in;
}

static void test_qseed_golden_and_residency(void)
{
    A740_MPO_PLANE_IN in = scaled_primary(1920, 1080);
    A740_MPO_FRAME_PLAN plan, next;
    A740_MPO_LUT_CACHE cache;
    MOCK_MDP m = {0};
    A740_MPO_HW_IO io = { &m, mock_rd32, mock_wr32, &cache };
    A740_MPO_COMMIT_RESULT res;
    a740_mpo_invalidate_hw(&cache, NULL);
    CHECK(cache.index[0] == 0xFF && cache.index[1] == 0xFF);
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    a740_mpo_commit_plan(&io, &plan, NULL, 0, 0, &res);
    CHECK(res.full_reconfig && !res.fast_iflip);
    CHECK(cache.index[0] == 0 && cache.index[1] == 0);
    check_golden_vig(&m, 0, 1);
    check_golden_vig(&m, 1, 1);

    in.iova_base += 0x01000000U;
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &next, NULL));
    m.write_cnt = 0;
    a740_mpo_commit_plan(&io, &next, &plan, 0, 0, &res);
    CHECK(res.fast_iflip && !res.full_reconfig && m.write_cnt == 5);
    for (uint32_t i = 0; i < 2; ++i) {
        uint32_t base = next.pipes[i].sspp_off;
        expect_write(&m, 2 * i, base + 0x014U, in.iova_base);
        expect_write(&m, 2 * i + 1, base + 0x024U, in.pitch_bytes);
        CHECK(mock_count(&m, base + 0xA00U, 0x1000U) == 0);
    }
    expect_write(&m, 4, 0x15018U, 3);

    /* Force full programming with both LUTs resident, then only VIG0 resident. */
    for (int reload_right = 0; reload_right <= 1; ++reload_right) {
        plan = next;
        plan.pipes[1].qseed_de_adjust_c ^= 1U;
        if (reload_right) cache.index[1] = A740_MPO_LUT_COLD;
        m.write_cnt = 0;
        a740_mpo_commit_plan(&io, &next, &plan, 0, 0, &res);
        CHECK(res.full_reconfig && !res.fast_iflip);
        CHECK(res.flush_written == a740_mpo_compute_write_flush_mask(&next, &plan));
        check_golden_vig(&m, 0, 0);
        check_golden_vig(&m, 1, reload_right);
    }

    /* After power loss even an otherwise identical frame must reprogram both banks. */
    plan = next;
    a740_mpo_invalidate_hw(&cache, &plan);
    CHECK(cache.index[0] == 0xFF && cache.index[1] == 0xFF);
    m.write_cnt = 0;
    a740_mpo_commit_plan(&io, &next, &plan, 0, 0, &res);
    CHECK(res.full_reconfig && !res.fast_iflip);
    CHECK(res.flush_written == a740_mpo_compute_write_flush_mask(&next, &plan));
    check_golden_vig(&m, 0, 1);
    check_golden_vig(&m, 1, 1);
}

/* A scaled foreground layer puts VIG0/1 at plan indices 2/3. Residency
 * follows the hardware IDs even when the DMA background changes size. */
static void test_qseed_with_dma_background(void)
{
    A740_MPO_PLANE_IN layers[2];
    A740_MPO_FRAME_PLAN plan, next;
    A740_MPO_COMMIT_RESULT res;
    A740_MPO_LUT_CACHE cache;
    MOCK_MDP m = {0};
    A740_MPO_HW_IO io = { &m, mock_rd32, mock_wr32, &cache };
    layers[0] = scaled_primary(1920, 1080);
    layers[1] = make_rgb_plane(1, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, 3048, 2032, 0x42000000U);
    a740_mpo_invalidate_hw(&cache, NULL);
    CHECK(a740_mpo_plan_frame(layers, 2, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    CHECK(plan.pipe_count == 4 && plan.pipes[2].pipe_id == A740_PIPE_VIG0);
    a740_mpo_commit_plan(&io, &plan, NULL, 0, 0, &res);
    check_golden_vig(&m, 0, 1);
    check_golden_vig(&m, 1, 1);
    CHECK(cache.index[0] == 0 && cache.index[1] == 0);

    layers[1].src_r = layers[1].dst_r = 3000;
    CHECK(a740_mpo_plan_frame(layers, 2, 3048, 2032, 1, 0, 0, 1, &next, NULL));
    m.write_cnt = 0;
    a740_mpo_commit_plan(&io, &next, &plan, 0, 0, &res);
#ifdef ADRENO_TARGET_UKE
    CHECK(plan.pipes[1].pipe_id == A740_PIPE_DMA2);
    CHECK(res.flush_written == DPU9_MPO_FLUSH_DMA2);
#else
    CHECK(res.flush_written == DPU9_MPO_FLUSH_DMA1);
#endif
    CHECK(!mock_count(&m, 0x4000U, 0x8000U));
    CHECK(!m.dp_pipe_touched && !m.dma_vig_only_touched);
}

/* Change one field in the previous plan at a time. Prediction must include
 * CTL and the mixers even if the address and nominal geometry are unchanged. */
static void test_qseed_reconfig_fields(void)
{
    A740_MPO_PLANE_IN in = scaled_primary(1920, 1080);
    A740_MPO_FRAME_PLAN plan, prev;
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    prev = plan;
    uint32_t full = a740_mpo_compute_write_flush_mask(&plan, NULL);
    CHECK(full & DPU9_MPO_FLUSH_CTL);
#define CHECK_RECONFIG(field) do { \
    prev.pipes[1].field ^= 1U; \
    CHECK(a740_mpo_compute_write_flush_mask(&plan, &prev) == full); \
    prev.pipes[1].field ^= 1U; \
} while (0)
    CHECK_RECONFIG(pe_c0_lr);   CHECK_RECONFIG(pe_c0_tb);   CHECK_RECONFIG(pe_c0_req);
    CHECK_RECONFIG(pe_c1c2_lr); CHECK_RECONFIG(pe_c1c2_tb); CHECK_RECONFIG(pe_c1c2_req);
    CHECK_RECONFIG(pe_c3_lr);   CHECK_RECONFIG(pe_c3_tb);   CHECK_RECONFIG(pe_c3_req);
    CHECK_RECONFIG(phase_init_yh); CHECK_RECONFIG(phase_init_yv);
    CHECK_RECONFIG(phase_init_uh); CHECK_RECONFIG(phase_init_uv);
    CHECK_RECONFIG(phase_step_yh); CHECK_RECONFIG(phase_step_yv);
    CHECK_RECONFIG(phase_step_uh); CHECK_RECONFIG(phase_step_uv);
    CHECK_RECONFIG(qseed_src_y_wh); CHECK_RECONFIG(src_uv_wh);
    CHECK_RECONFIG(qseed_preload); CHECK_RECONFIG(qseed_dir_weight);
    CHECK_RECONFIG(qseed_lut_idx); CHECK_RECONFIG(qseed_lut_required);
    CHECK_RECONFIG(qseed_op_mode); CHECK_RECONFIG(qseed_de_enabled);
    CHECK_RECONFIG(qseed_de_sharpen); CHECK_RECONFIG(qseed_de_sharpen_ctl);
    CHECK_RECONFIG(qseed_de_shape_ctl); CHECK_RECONFIG(qseed_de_threshold);
    CHECK_RECONFIG(qseed_de_adjust_a); CHECK_RECONFIG(qseed_de_adjust_b); CHECK_RECONFIG(qseed_de_adjust_c);
#undef CHECK_RECONFIG
    CHECK(!a740_mpo_compute_write_flush_mask(&plan, &prev));
}

#define TEST_ONE 2097152LL

/* Recover the full Q21 sample from the programmed fetch origin, integer
 * preload and fractional phase. The horizontal/vertical origins are 12-5
 * and 4-1 respectively. Compare to a single unsplit sampling grid. */
static void check_rgb_grid(const A740_MPO_PLANE_IN *in, const A740_MPO_FRAME_PLAN *plan,
                           int crosshair)
{
    const int64_t sw = in->src_r - in->src_l, sh = in->src_b - in->src_t;
    const int64_t dw = in->dst_r - in->dst_l, dh = in->dst_b - in->dst_t;
    const int64_t dx = sw * TEST_ONE / dw, dy = sh * TEST_ONE / dh;
    const int64_t origin_x = in->src_l * TEST_ONE + 16384 - (TEST_ONE - dx + 1) / 2;
    const int64_t origin_y = in->src_t * TEST_ONE + 16384 - (TEST_ONE - dy + 1) / 2;
    int64_t column = 0, previous = origin_x - dx;
    uint32_t x_hits = 0, y_hits = 0;
    for (uint32_t i = 0; i < plan->pipe_count; ++i) {
        const A740_MPO_HW_PIPE *p = &plan->pipes[i];
        uint32_t left = (p->pe_c0_lr >> 8) & 255U, right = p->pe_c0_lr >> 24;
        uint32_t request = p->src_w + left + right;
        int64_t x0 = ((int64_t)p->src_x - left + (p->qseed_preload & 127U) - 7) * TEST_ONE + p->phase_init_yh;
        int64_t y0 = ((int64_t)p->src_y + ((p->qseed_preload >> 8) & 127U) - 3) * TEST_ONE + p->phase_init_yv;
        CHECK(p->scaler_en && p->qseed_lut_required && !p->qseed_lut_idx && p->qseed_de_enabled);
        CHECK(p->phase_step_yh == dx && p->phase_step_yv == dy);
        CHECK(p->phase_step_uh == dx && p->phase_step_uv == dy);
        CHECK(p->phase_init_yh == p->phase_init_uh && p->phase_init_yv == p->phase_init_uv);
        CHECK((p->pe_c0_lr & 0x00FF00FFU) == 0 && left <= 127 && right <= 127);
        CHECK(p->pe_c0_lr == p->pe_c1c2_lr && p->pe_c0_lr == p->pe_c3_lr);
        CHECK(!p->pe_c0_tb && !p->pe_c1c2_tb && !p->pe_c3_tb);
        CHECK((int64_t)p->src_x - left >= in->src_l && (int64_t)p->src_x + p->src_w + right <= in->src_r);
        CHECK(request <= in->surf_w && p->pe_c0_req == ((p->src_h << 16) | request));
        CHECK(p->pe_c1c2_req == p->pe_c0_req && p->pe_c3_req == p->pe_c0_req);
        CHECK(p->qseed_src_y_wh == p->pe_c0_req && p->src_uv_wh == p->pe_c0_req);
        CHECK(p->out_x == in->dst_l + column && p->out_h == dh);
        for (uint32_t x = 0; x < p->out_w; ++x, ++column) {
            int64_t sample = x0 + (int64_t)x * p->phase_step_yh;
            CHECK(sample == origin_x + column * dx);
            CHECK(sample - previous == dx); /* includes 1523 -> 1524 */
            previous = sample;
            int64_t pixel = (sample + TEST_ONE / 2) / TEST_ONE;
            if (pixel >= 957 && pixel <= 959) ++x_hits;
        }
        for (uint32_t y = 0; y < p->out_h; ++y) {
            int64_t sample = y0 + (int64_t)y * p->phase_step_yv;
            CHECK(sample == origin_y + y * dy);
            int64_t pixel = (sample + TEST_ONE / 2) / TEST_ONE;
            if (!i && pixel >= 537 && pixel <= 539) ++y_hits;
        }
    }
    CHECK(column == dw);
    if (crosshair) CHECK(x_hits == 5 && y_hits == 5);
}

static void test_qseed_phase_and_fetch(void)
{
    static const int32_t modes[][2] = {
        {1920, 1080}, {2560, 1440}, {2560, 1600}, {1920, 1280}, {1280, 720}, {1919, 1080},
        {3047, 2032} /* VIG1 nominally 1:1 still needs the global step. */
    };
    A740_MPO_FRAME_PLAN plan;
    for (uint32_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i) {
        A740_MPO_PLANE_IN in = scaled_primary(modes[i][0], modes[i][1]);
        CHECK(in.dst_l == 0 && in.dst_r == 3048);
        CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 0, NULL, NULL));
        CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
        CHECK(plan.pipe_count == 2);
        check_rgb_grid(&in, &plan, i == 0);
        if (in.surf_w == 1919) {
            CHECK(plan.pipes[0].src_w == 959 && plan.pipes[1].src_x == 959);
            CHECK(plan.pipes[0].pe_c0_lr == 0x06000000U && plan.pipes[1].pe_c0_lr == 0x00000500U);
            CHECK(plan.pipes[0].qseed_preload == 0x02060206U && plan.pipes[1].qseed_preload == 0x020C020CU);
        }
    }

    /* A crop inside a larger BO must never borrow pixels from outside the crop.
     * The two-pixel left half also bounds the right pipe's available history. */
    A740_MPO_PLANE_IN in = make_rgb_plane(0, A740_MPO_FMT_A8R8G8B8, 1, 0, 0, 2000, 1000, 0x40000000);
    in.src_l = 100; in.src_r = 864; in.src_t = 10; in.src_b = 510;
    in.dst_l = 1520; in.dst_r = 3048;
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    CHECK(plan.pipe_count == 2 && plan.pipes[1].pe_c0_lr == 0x200U);
    CHECK(plan.pipes[0].qseed_op_mode == 0xA0004511U);
    check_rgb_grid(&in, &plan, 0);
    in.dst_l = 1200; in.dst_r = 2400;
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    CHECK(plan.pipe_count == 1 && !plan.pipes[0].pe_c0_lr);
    check_rgb_grid(&in, &plan, 0);
}

static void test_qseed_fallback(void)
{
    MOCK_MDP m = {0};
    A740_MPO_LUT_CACHE cache;
    A740_MPO_HW_IO io = { &m, mock_rd32, mock_wr32, &cache };
    A740_MPO_FRAME_PLAN plan, prev;
    A740_MPO_COMMIT_RESULT res;
    A740_MPO_PLANE_IN in = scaled_primary(1920, 1080);
    a740_mpo_invalidate_hw(&cache, NULL);
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &prev, NULL));
    a740_mpo_commit_plan(&io, &prev, NULL, 0, 0, NULL);

    /* Transition from DE to bilinear, including mixed up/down scaling. */
    for (int32_t width = 3840; width >= 1920; width -= 1920) {
        in = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, width, 2160, 0x40000000);
        in.dst_r = 3048; in.dst_b = 2032;
        CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
        m.write_cnt = 0;
        a740_mpo_commit_plan(&io, &plan, &prev, 0, 0, &res);
        CHECK(res.full_reconfig && !res.fast_iflip);
        for (uint32_t i = 0; i < 2; ++i) check_bilinear(&m, &plan.pipes[i], 0x80034001U);
        CHECK(cache.index[0] == 0 && cache.index[1] == 0);
        prev = plan;
        --in.src_r;
        CHECK(!a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 0, NULL, NULL));
        CHECK(!a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    }
    in = scaled_primary(1920, 1080);
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &plan, NULL));
    m.write_cnt = 0;
    a740_mpo_commit_plan(&io, &plan, &prev, 0, 0, &res);
    CHECK(res.full_reconfig && !res.fast_iflip);
    check_golden_vig(&m, 0, 0);
    check_golden_vig(&m, 1, 0);
}

static void test_stretch_fill_and_sharp_de(void)
{
    /* 1. 1920x1080 stretched to 3048x2032: zero black bars + stronger QSEED4 DE (>=1.8x vertical) */
    A740_MPO_PLANE_IN in = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, 1920, 1080, 0x40000000U);
    CHECK(a740_mpo_map_to_panel_ex(&in, 1920, 1080, 3048, 2032, 1u));
    CHECK(in.dst_l == 0 && in.dst_t == 0 && in.dst_r == 3048 && in.dst_b == 2032);

    A740_MPO_FRAME_PLAN stretch_plan, fit_plan;
    CHECK(a740_mpo_plan_frame(&in, 1, 3048, 2032, 1, 0, 0, 1, &stretch_plan, NULL));
    CHECK(stretch_plan.pipe_count == 2);
    CHECK(stretch_plan.pipes[0].out_w == 1524 && stretch_plan.pipes[0].out_h == 2032 && stretch_plan.pipes[0].out_y == 0);
    CHECK(stretch_plan.pipes[1].out_w == 1524 && stretch_plan.pipes[1].out_h == 2032 && stretch_plan.pipes[1].out_y == 0);
    CHECK(stretch_plan.pipes[0].qseed_de_enabled && stretch_plan.pipes[0].qseed_de_sharpen == 0x00100010U);
    CHECK(stretch_plan.pipes[0].qseed_de_threshold == 0x02000020U);

    /* 2. Switching between stretched and aspect-fit must force a full QSEED4 reconfig */
    A740_MPO_PLANE_IN fit_in = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, 1920, 1080, 0x40000000U);
    CHECK(a740_mpo_map_to_panel_ex(&fit_in, 1920, 1080, 3048, 2032, 0u));
    CHECK(fit_in.dst_t == 158 && fit_in.dst_b == 1872);
    CHECK(a740_mpo_plan_frame(&fit_in, 1, 3048, 2032, 1, 0, 0, 1, &fit_plan, NULL));
    CHECK(fit_plan.pipes[0].qseed_de_sharpen == 0x000C000CU);

    MOCK_MDP m = {0};
    A740_MPO_LUT_CACHE cache;
    A740_MPO_HW_IO io = { &m, mock_rd32, mock_wr32, &cache };
    A740_MPO_COMMIT_RESULT res;
    a740_mpo_invalidate_hw(&cache, NULL);
    a740_mpo_commit_plan(&io, &fit_plan, NULL, 0, 0, &res);
    CHECK(res.full_reconfig);
    m.write_cnt = 0;
    a740_mpo_commit_plan(&io, &stretch_plan, &fit_plan, 0, 0, &res);
    CHECK(res.full_reconfig && !res.fast_iflip);

    /* 3. 4:3 (1440x1080) stretched to 3048x2032 eliminates left/right bars */
    A740_MPO_PLANE_IN p43 = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, 1440, 1080, 0x40000000U);
    CHECK(a740_mpo_map_to_panel_ex(&p43, 1440, 1080, 3048, 2032, 1u));
    CHECK(p43.dst_l == 0 && p43.dst_t == 0 && p43.dst_r == 3048 && p43.dst_b == 2032);
    CHECK(a740_mpo_plan_frame(&p43, 1, 3048, 2032, 1, 0, 0, 1, &stretch_plan, NULL));
    CHECK(stretch_plan.pipe_count == 2 && stretch_plan.pipes[0].qseed_de_sharpen == 0x00100010U);

    /* 4. a740_mpo_fit_primary_ex leaves full-panel dst intact when stretch_fill=1 */
    A740_MPO_PLANE_IN fs = make_rgb_plane(0, A740_MPO_FMT_X8R8G8B8, 0, 0, 0, 1920, 1080, 0x40000000U);
    fs.dst_r = 3048; fs.dst_b = 2032;
    a740_mpo_fit_primary_ex(&fs, 3048, 2032, 1u);
    CHECK(fs.dst_l == 0 && fs.dst_t == 0 && fs.dst_r == 3048 && fs.dst_b == 2032);
    a740_mpo_fit_primary_ex(&fs, 3048, 2032, 0u);
    CHECK(fs.dst_t == 158 && fs.dst_b == 1872);
}

int main(void)
{
    test_qseed_golden_and_residency();
    test_qseed_with_dma_background();
    test_qseed_reconfig_fields();
    test_qseed_phase_and_fetch();
    test_qseed_fallback();
    test_scaled_desktop();
    test_stretch_fill_and_sharp_de();
    test_single_plane_fullscreen();
    test_cpu_stage_iflip();
#ifdef ADRENO_TARGET_UKE
    CHECK(a740_mpo_primary_size(1669ULL * 4096, 1600, 1068));
    CHECK(a740_mpo_primary_size(6400ULL * 1088, 1600, 1068));
    CHECK(a740_mpo_primary_size(7680ULL * 1088, 1920, 1080));
    CHECK(a740_mpo_primary_size(10240ULL * 1728, 2560, 1706));
    CHECK(!a740_mpo_primary_size(1668ULL * 4096, 1600, 1068));
    CHECK(!a740_mpo_primary_size(8ULL * 1024 * 1024, 1600, 1068));
    CHECK(!a740_mpo_primary_size(0, 0, 1068));
    CHECK(!a740_mpo_primary_size(6840001, 1600, 1068));
    test_uke_pipe_budget_and_iflip();
#else
    test_two_plane_alpha_and_iflip();
    test_four_planes_all_pairs();
    test_nv12_csc10_and_qseed4();
#endif
    test_clipping_and_wide_cross_seam();
    test_safety_rejections();
    test_per_pipe_partial_geometry_update();

    if (g_Fail == 0) {
        printf("ALL DPU MPO3 HOST TESTS PASSED!\n");
        return 0;
    }
    fprintf(stderr, "DPU MPO3 HOST TESTS FAILED: %d failures\n", g_Fail);
    return 1;
}
