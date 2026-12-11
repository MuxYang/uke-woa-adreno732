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
#define MOCK_MAX_WRITES 512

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
    if (m->write_cnt < MOCK_MAX_WRITES) {
        m->writes[m->write_cnt].off = off;
        m->writes[m->write_cnt].val = val;
    }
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

/* ============================================================================
 * 1. Single-plane full-screen 3048x2032 Dual-LM (matches ABL boot config)
 * ========================================================================== */
static void test_single_plane_fullscreen(void)
{
    A740_MPO_PLANE_IN in = make_rgb_plane(0U, A740_MPO_FMT_X8R8G8B8, 0U, 0, 0, 3048, 2032, 0x40000000U);
    A740_MPO_FRAME_PLAN plan;
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32 };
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
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32 };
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
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32 };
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
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32 };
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
        a740_mpo_build_single_plane_plan(3048U, 2032U, A740_MPO_FMT_X8R8G8B8, 12192U, 0xB8000000U, 1U, &rev);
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
    A740_MPO_COMMIT_RESULT result;
    MOCK_MDP mdp = { 0 };
    A740_MPO_HW_IO io = { &mdp, mock_rd32, mock_wr32 };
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

    p[0].iova_base += 0x100000U;
    CHECK(a740_mpo_plan_frame(p, 4U, 3200U, 2136U, 1U, 0U, 0U, 1U, &next, NULL));
    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &next, &first, 0U, (1U << 31), &result);
    CHECK(result.fast_iflip && result.flush_written == DPU9_MPO_FLUSH_DMA4 && !mdp.dp_pipe_touched);

    p[1] = make_rgb_plane(1U, A740_MPO_FMT_A8R8G8B8, 1U, 0, 0, 2000, 400, 0x42000000U);
    CHECK(!a740_mpo_plan_frame(p, 4U, 3200U, 2136U, 1U, 0U, 0U, 0U, NULL, NULL));
    p[1].dst_r = 2500;
    CHECK(!a740_mpo_plan_frame(&p[1], 1U, 3200U, 2136U, 1U, 0U, 0U, 0U, NULL, NULL));
}
#endif

/* ============================================================================
 * 7. Per-Pipe Partial Geometry Update (moving/scrolling overlay never flushes LM/CTL/other layer)
 * ========================================================================== */
static void test_per_pipe_partial_geometry_update(void)
{
    MOCK_MDP mdp;
    A740_MPO_HW_IO io = { &mdp, NULL, mock_wr32 };
    A740_MPO_PLANE_IN planes[2];
    A740_MPO_FRAME_PLAN plan1, plan2, plan3;
    A740_MPO_COMMIT_RESULT res;
    uint32_t v = 0U;

    /* Layer 1 = Full-screen webpage (VIG0+VIG1); Layer 0 = Moving/scrolling 800x600 overlay (DMA0) */
    planes[0] = make_rgb_plane(0U, A740_MPO_FMT_A8R8G8B8, 1U, 100, 100, 900, 700, 0x42000000U);
    planes[1] = make_rgb_plane(1U, A740_MPO_FMT_X8R8G8B8, 0U,   0,   0, 3048, 2032, 0x44000000U);
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan1, NULL) == 1);
    CHECK(plan1.stage_count == 2U && plan1.pipe_count == 3U);

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan1, NULL, 0U, (1U << 31), &res);
    CHECK(res.full_reconfig == 1U);

    /* Move Layer 0 (DMA0) by (+32, +48) while Layer 1 (VIG0+VIG1) is untouched */
    planes[0].dst_l += 32; planes[0].dst_r += 32;
    planes[0].dst_t += 48; planes[0].dst_b += 48;
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan2, NULL) == 1);

    /* Predicted flush mask MUST be strictly DMA0 only (zero collision with VIG0|VIG1!) */
    CHECK(a740_mpo_compute_write_flush_mask(&plan2, &plan1) == DPU9_MPO_FLUSH_DMA0);

    memset(&mdp, 0, sizeof(mdp));
    a740_mpo_commit_plan(&io, &plan2, &plan1, 0U, (1U << 31), &res);
    CHECK(mdp.dp_pipe_touched == 0 && mdp.dma_vig_only_touched == 0);
    CHECK(res.fast_iflip == 1U && res.full_reconfig == 0U);
    CHECK(res.flush_written == DPU9_MPO_FLUSH_DMA0);
    CHECK(res.layer_flushed_mask == (1U << 0));
    CHECK(mock_find_last(&mdp, DPU9_MPO_SSPP_DMA0_OFF + DPU9_MPO_SSPP_OUT_XY, &v) &&
          v == ((148U << 16) | 132U));
    /* Layer 1's VIG0/VIG1 and LM/CTL must NOT have been touched */
    CHECK(!mock_find_last(&mdp, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_SSPP_SRC0_ADDR, &v));
    CHECK(!mock_find_last(&mdp, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE, &v));

    /* Now flip Layer 1 (VIG0+VIG1) in the same VBlank: flush mask MUST be VIG0|VIG1 (disjoint from DMA0!) */
    planes[1].iova_base = 0x46000000U;
    CHECK(a740_mpo_plan_frame(planes, 2U, 3048U, 2032U, 1U, 0U, 0U, 1U, &plan3, NULL) == 1);
    CHECK(a740_mpo_compute_write_flush_mask(&plan3, &plan2) == (DPU9_MPO_FLUSH_VIG0 | DPU9_MPO_FLUSH_VIG1));
    CHECK((a740_mpo_compute_write_flush_mask(&plan3, &plan2) & DPU9_MPO_FLUSH_DMA0) == 0U);
}

int main(void)
{
    test_single_plane_fullscreen();
#ifdef ADRENO_TARGET_UKE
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
