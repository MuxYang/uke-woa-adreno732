/*
 * disp_mpo.c - Mainline-Aligned SM8550 DPU 9.0 / SM7675 DPU 10.1 Multi-Plane Overlay (MPO3)
 *              & Dual-LM Source-Split Planner + Register Commit Engine
 *
 * 100% freestanding pure C: compiles identically under MSVC ARM64 KMD (/kernel /W3)
 * and host clang (-Wall -Wextra -Werror -fsanitize=address,undefined).
 */
#include "disp_mpo.h"

/* ============================================================================
 * Static SM8550 DPU 9.0 Pipe Descriptor Table (dpu_9_0_sm8550.h + dpu_hw_ctl.c)
 * Uke has VIG0/1 and DMA0..4; its DP0 uses DMA0.
 * ========================================================================== */
typedef struct _DPU9_PIPE_DESC {
    uint8_t  pipe_id;
    uint8_t  is_vig;
    uint8_t  ctl_reg_idx;    /* 0=CTL_LAYER, 2=EXT2, 4=EXT4 */
    uint8_t  ctl_shift;
    uint8_t  ctl_ext_shift;  /* Valid when ctl_reg_idx == 0 */
    uint8_t  fetch_bit;
    uint32_t sspp_off;
    uint32_t flush_bit;
} DPU9_PIPE_DESC;

static const DPU9_PIPE_DESC k_Dpu9Pipes[] = {
    /* Pair 0: VIG0 + VIG1 (RGB + NV12 CSC10 + QSEED4 scaling) */
    { A740_PIPE_VIG0, 1U, 0U,  0U,  0U, 16U, DPU9_MPO_SSPP_VIG0_OFF, DPU9_MPO_FLUSH_VIG0 },
    { A740_PIPE_VIG1, 1U, 0U,  3U,  2U, 17U, DPU9_MPO_SSPP_VIG1_OFF, DPU9_MPO_FLUSH_VIG1 },
    /* Pair 1: DMA0 + DMA1 (1:1 RGB/BGRA/RGBA + Alpha) */
    { A740_PIPE_DMA0, 0U, 0U, 18U, 16U,  0U, DPU9_MPO_SSPP_DMA0_OFF, DPU9_MPO_FLUSH_DMA0 },
    { A740_PIPE_DMA1, 0U, 0U, 21U, 18U,  1U, DPU9_MPO_SSPP_DMA1_OFF, DPU9_MPO_FLUSH_DMA1 },
    /* Pair 2: DMA2 + DMA3 (1:1 RGB/BGRA/RGBA + Alpha) */
    { A740_PIPE_DMA2, 0U, 2U,  0U,  0U,  2U, DPU9_MPO_SSPP_DMA2_OFF, DPU9_MPO_FLUSH_DMA2 },
    { A740_PIPE_DMA3, 0U, 2U,  4U,  0U,  3U, DPU9_MPO_SSPP_DMA3_OFF, DPU9_MPO_FLUSH_DMA3 },
    /* Pair 3: DMA4 + DMA5 (1:1 RGB/BGRA/RGBA + Alpha, CTL_LAYER_EXT4 on DPU >= 9.0) */
    { A740_PIPE_DMA4, 0U, 4U,  0U,  0U,  4U, DPU9_MPO_SSPP_DMA4_OFF, DPU9_MPO_FLUSH_DMA4 },
#ifndef ADRENO_TARGET_UKE
    { A740_PIPE_DMA5, 0U, 4U,  4U,  0U,  5U, DPU9_MPO_SSPP_DMA5_OFF, DPU9_MPO_FLUSH_DMA5 },
#endif
};

/* ============================================================================
 * 10-bit CSC Matrices (mainline dpu_hw_util.c: dpu_csc10_YUV2RGB_601L + 709L/709F)
 * ========================================================================== */
typedef struct _DPU9_CSC10_CFG {
    uint32_t mv[9];      /* S15.16 -> shifted right by 7 to S4.9 in hw */
    uint32_t pre_bv[3];  /* 10-bit signed pre-bias */
    uint32_t post_bv[3]; /* 10-bit signed post-bias */
    uint32_t pre_lv[6];  /* 10-bit unsigned pre-clamp [min, max] x 3 */
    uint32_t post_lv[6]; /* 10-bit unsigned post-clamp [min, max] x 3 */
} DPU9_CSC10_CFG;

static const DPU9_CSC10_CFG k_Csc10_601L = {
    {
        0x00012A00U, 0x00000000U, 0x00019880U,
        0x00012A00U, 0xFFFF9B80U, 0xFFFF3000U,
        0x00012A00U, 0x00020480U, 0x00000000U,
    },
    { 0xFFC0U, 0xFE00U, 0xFE00U },
    { 0x0000U, 0x0000U, 0x0000U },
    { 0x0040U, 0x03ACU, 0x0040U, 0x03C0U, 0x0040U, 0x03C0U },
    { 0x0000U, 0x03FFU, 0x0000U, 0x03FFU, 0x0000U, 0x03FFU },
};

static const DPU9_CSC10_CFG k_Csc10_709L = {
    {
        0x00012A00U, 0x00000000U, 0x0001CB00U,
        0x00012A00U, 0xFFFFC980U, 0xFFFF7780U,
        0x00012A00U, 0x00021D00U, 0x00000000U,
    },
    { 0xFFC0U, 0xFE00U, 0xFE00U },
    { 0x0000U, 0x0000U, 0x0000U },
    { 0x0040U, 0x03ACU, 0x0040U, 0x03C0U, 0x0040U, 0x03C0U },
    { 0x0000U, 0x03FFU, 0x0000U, 0x03FFU, 0x0000U, 0x03FFU },
};

static const DPU9_CSC10_CFG k_Csc10_709F = {
    {
        0x00010000U, 0x00000000U, 0x00019300U,
        0x00010000U, 0xFFFFD000U, 0xFFFF8800U,
        0x00010000U, 0x0001DB00U, 0x00000000U,
    },
    { 0x0000U, 0xFE00U, 0xFE00U },
    { 0x0000U, 0x0000U, 0x0000U },
    { 0x0000U, 0x03FFU, 0x0000U, 0x03FFU, 0x0000U, 0x03FFU },
    { 0x0000U, 0x03FFU, 0x0000U, 0x03FFU, 0x0000U, 0x03FFU },
};

/* ============================================================================
 * Portable Helpers
 * ========================================================================== */
static void mpo_zero_mem(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    for (size_t i = 0; i < n; i++) {
        b[i] = 0U;
    }
}

static void mpo_wr32(const A740_MPO_HW_IO *io, uint32_t off, uint32_t val)
{
    if (io && io->wr32) {
        io->wr32(io->ctx, off, val);
    }
}

int a740_mpo_is_yuv_format(uint32_t d3d_fmt)
{
    return (d3d_fmt == A740_MPO_FMT_NV12) ? 1 : 0;
}

int a740_mpo_is_supported_format(uint32_t d3d_fmt)
{
    switch (d3d_fmt) {
    case A740_MPO_FMT_UNKNOWN:
    case A740_MPO_FMT_A8R8G8B8:
    case A740_MPO_FMT_X8R8G8B8:
    case A740_MPO_FMT_A8B8G8R8:
    case A740_MPO_FMT_X8B8G8R8:
    case A740_MPO_FMT_NV12:
        return 1;
    default:
        return 0;
    }
}

static int mpo_format_has_alpha(uint32_t d3d_fmt)
{
    return (d3d_fmt == A740_MPO_FMT_A8R8G8B8 ||
            d3d_fmt == A740_MPO_FMT_A8B8G8R8 ||
            d3d_fmt == A740_MPO_FMT_UNKNOWN) ? 1 : 0;
}

static uint32_t mpo_format_unpack(uint32_t d3d_fmt)
{
    if (d3d_fmt == A740_MPO_FMT_NV12) {
        return DPU9_MPO_UNPACK_NV12;
    }
    if (d3d_fmt == A740_MPO_FMT_A8B8G8R8 || d3d_fmt == A740_MPO_FMT_X8B8G8R8) {
        return DPU9_MPO_UNPACK_RGBA;
    }
    return DPU9_MPO_UNPACK_BGRA;
}

int a740_mpo_is_supported_colorspace(uint32_t d3d_fmt, uint32_t cs)
{
    if (a740_mpo_is_yuv_format(d3d_fmt)) {
        switch (cs) {
        case A740_CS_YCBCR_STUDIO_P601:
        case A740_CS_YCBCR_FULL_P601:
        case A740_CS_YCBCR_STUDIO_P709:
        case A740_CS_YCBCR_FULL_P709:
        case A740_CS_YCBCR_STUDIO_TL_P709:
        case A740_CS_YCBCR_FULL_G22_NONE:
            return 1;
        default:
            return 0;
        }
    }
    return (cs == A740_CS_RGB_FULL_G22_P709 || cs == A740_CS_RGB_STUDIO_G22_P709) ? 1 : 0;
}

static uint8_t mpo_select_csc_mode(uint32_t cs)
{
    switch (cs) {
    case A740_CS_YCBCR_STUDIO_P601:
        return (uint8_t)A740_CSC_601L;
    case A740_CS_YCBCR_FULL_P709:
    case A740_CS_YCBCR_FULL_P601:
    case A740_CS_YCBCR_FULL_G22_NONE:
        return (uint8_t)A740_CSC_709F;
    case A740_CS_YCBCR_STUDIO_P709:
    case A740_CS_YCBCR_STUDIO_TL_P709:
    default:
        return (uint8_t)A740_CSC_709L;
    }
}

/* Stage an SSPP at DPU_STAGE_{stage_idx} (stage_idx 0..3 -> hw mix = stage_idx + 2)
 * matching mainline dpu_hw_ctl.c:dpu_hw_ctl_setup_blendstage(). */
static void mpo_ctl_stage_pipe(uint32_t ctl_layer[5], uint8_t pipe_id, uint8_t stage_idx)
{
    const DPU9_PIPE_DESC *pd = &k_Dpu9Pipes[pipe_id];
    uint32_t mix = (uint32_t)(stage_idx + 2U) & 0x7U;     /* DPU_STAGE_0(1)+1 = 2 .. STAGE_3(4)+1 = 5 */
    uint32_t mix_ext = (uint32_t)(stage_idx + 2U) & 0xFU;

    if (pd->ctl_reg_idx == 0U) {
        ctl_layer[0] |= (mix << pd->ctl_shift);
    } else if (pd->ctl_reg_idx < 5U) {
        ctl_layer[pd->ctl_reg_idx] |= (mix_ext << pd->ctl_shift);
    }
}

static void mpo_fill_hw_pipe(
    A740_MPO_HW_PIPE *hp,
    uint8_t pipe_id,
    uint8_t stage_idx,
    uint8_t layer_index,
    uint32_t format,
    uint32_t alpha_en,
    uint8_t csc_mode,
    uint32_t src_x, uint32_t src_y, uint32_t src_w, uint32_t src_h,
    uint32_t out_x, uint32_t out_y, uint32_t out_w, uint32_t out_h,
    uint32_t src0_addr, uint32_t src1_addr, uint32_t ystride0
)
{
    const DPU9_PIPE_DESC *pd = &k_Dpu9Pipes[pipe_id];
    uint8_t is_yuv = (uint8_t)a740_mpo_is_yuv_format(format);
    uint8_t scaled = (uint8_t)((src_w != out_w || src_h != out_h) ? 1U : 0U);
    uint8_t scaler_en = (uint8_t)((pd->is_vig && (scaled || is_yuv)) ? 1U : 0U);

    mpo_zero_mem(hp, sizeof(*hp));
    hp->pipe_id     = pipe_id;
    hp->is_vig      = pd->is_vig;
    hp->is_yuv      = is_yuv;
    hp->alpha_en    = (uint8_t)(alpha_en ? 1U : 0U);
    hp->stage_idx   = stage_idx;
    hp->layer_index = layer_index;
    hp->scaler_en   = scaler_en;
    hp->csc_mode    = is_yuv ? csc_mode : (uint8_t)A740_CSC_NONE;

    hp->sspp_off    = pd->sspp_off;
    hp->flush_bit   = pd->flush_bit;
    hp->fetch_bit   = (1U << pd->fetch_bit);

    hp->src_x       = src_x;
    hp->src_y       = src_y;
    hp->src_w       = src_w;
    hp->src_h       = src_h;
    hp->out_x       = out_x;
    hp->out_y       = out_y;
    hp->out_w       = out_w;
    hp->out_h       = out_h;

    hp->src0_addr   = src0_addr;
    hp->src1_addr   = is_yuv ? src1_addr : 0U;
    hp->ystride0    = ystride0;
    hp->src_unpack  = mpo_format_unpack(format);
    if (is_yuv) {
        hp->src_format = DPU9_MPO_FMT_NV12;
    } else {
        hp->src_format = alpha_en ? DPU9_MPO_FMT_RGBA8888 : DPU9_MPO_FMT_RGBX8888;
    }

    if (pd->is_vig) {
        /* Exact mainline dpu_hw_setup_scaler3() + _dpu_plane_setup_scaler3() for QSEED4 (v3.2) */
        uint32_t op_mode = (1U << 14); /* !MSM_FORMAT_IS_DX (8-bit RGB/NV12) */
        if (alpha_en) {
            op_mode |= (1U << 10) | (1U << 29); /* alpha_en | DPU_SCALE_ALPHA_BIL(1)<<29 */
        }
        if (scaler_en) {
            uint32_t hsub = is_yuv ? 2U : 1U;
            uint32_t vsub = is_yuv ? 2U : 1U;
            /* PHASE_STEP_SHIFT = 21 (mainline dpu_plane.c:38) */
            uint32_t step_yh = (uint32_t)((((uint64_t)src_w) << 21) / (uint64_t)out_w);
            uint32_t step_yv = (uint32_t)((((uint64_t)src_h) << 21) / (uint64_t)out_h);

            op_mode |= (1U << 0) | (3U << 16) | (1U << 31); /* enable | DPU_SCALE_BIL(3)<<16 | blend_cfg=1 */
            if (is_yuv) {
                op_mode |= (1U << 12) | (3U << 24); /* YUV | DPU_SCALE_BIL(3)<<24 */
            }
            hp->phase_step_yh = step_yh & 0xFFFFFFU;
            hp->phase_step_yv = step_yv & 0xFFFFFFU;
            hp->phase_step_uh = (step_yh / hsub) & 0xFFFFFFU;
            hp->phase_step_uv = (step_yv / vsub) & 0xFFFFFFU;
            hp->src_uv_wh     = (((src_h / vsub) & 0xFFFFU) << 16) | ((src_w / hsub) & 0xFFFFU);
        }
        hp->qseed_op_mode = op_mode;
    }
}

/* ============================================================================
 * Core MPO3 Validation & Dual-LM Source-Split Planner
 * ========================================================================== */
typedef struct _MPO_CLIPPED_PLANE {
    uint32_t orig_idx;
    uint32_t layer_index;
    uint32_t format;
    uint32_t alpha_en;
    uint32_t blend_op;
    uint8_t  is_yuv;
    uint8_t  needs_vig;
    uint8_t  csc_mode;
    uint8_t  left_pipe;
    uint8_t  right_pipe;       /* Assigned SSPP pair 0..3 */

    uint32_t src_x, src_y, src_w, src_h;
    uint32_t dst_x, dst_y, dst_w, dst_h;
    uint32_t src0_addr;
    uint32_t src1_addr;
    uint32_t ystride0;
} MPO_CLIPPED_PLANE;

int a740_mpo_plan_frame(
    const A740_MPO_PLANE_IN *planes,
    uint32_t plane_count,
    uint32_t panel_w,
    uint32_t panel_h,
    uint32_t active_rotation,
    uint32_t lut_active,
    uint32_t clone_mode,
    uint32_t require_iova,
    A740_MPO_FRAME_PLAN *out_plan,
    uint32_t *out_failing_plane
)
{
    MPO_CLIPPED_PLANE vis[DPU9_MPO_MAX_PLANES];
    uint32_t vis_cnt = 0U;
    uint32_t seen_layers = 0U;
    int vig_vis_idx = -1;
    uint32_t half_w;

    if (out_failing_plane) {
        *out_failing_plane = 0U;
    }
    if (out_plan) {
        mpo_zero_mem(out_plan, sizeof(*out_plan));
    }

    if (!planes || plane_count == 0U || plane_count > DPU9_MPO_MAX_PLANES) {
        return 0;
    }
    if (panel_w < 2U || panel_h < 2U || (panel_w & 1U) != 0U || panel_w > 5120U || panel_h > 4096U) {
        return 0;
    }
    /* Reject MPO hardware composition when rotated, gamma LUT active, or Clone mode active */
    if (active_rotation != 1U || lut_active != 0U || clone_mode != 0U) {
        return 0;
    }

    half_w = panel_w / 2U;

    for (uint32_t i = 0U; i < plane_count; i++) {
        const A740_MPO_PLANE_IN *p = &planes[i];
        int64_t src_w, src_h, dst_w, dst_h;
        int64_t cl, ct, cr, cb;
        int64_t csrc_l, csrc_t, csrc_r, csrc_b;
        uint32_t final_sw, final_sh, final_dw, final_dh;
        uint32_t is_yuv, scaled, needs_vig, alpha_en;
        uint32_t src0_addr = 0U, src1_addr = 0U, ystride0 = 0U;

        if (!p->enabled) {
            continue;
        }
        if (p->layer_index >= DPU9_MPO_MAX_PLANES || (seen_layers & (1U << p->layer_index)) != 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }
        seen_layers |= (1U << p->layer_index);

        /* Must be linear (reject UBWC/tiled OPTIMAL allocations) */
        if (p->is_optimal != 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }
        /* Reject rotated or mirrored planes */
        if (p->rotation != 1U || (p->flip_flags & 3U) != 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }
        if (!a740_mpo_is_supported_format(p->format) ||
            !a740_mpo_is_supported_colorspace(p->format, p->color_space)) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        is_yuv = (uint32_t)a740_mpo_is_yuv_format(p->format);
        if (is_yuv && p->alpha_blend != 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        /* Validate source & destination rects */
        src_w = (int64_t)p->src_r - (int64_t)p->src_l;
        src_h = (int64_t)p->src_b - (int64_t)p->src_t;
        dst_w = (int64_t)p->dst_r - (int64_t)p->dst_l;
        dst_h = (int64_t)p->dst_b - (int64_t)p->dst_t;
        if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0 ||
            p->src_l < 0 || p->src_t < 0) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }
        if (p->surf_w > 0U && ((uint64_t)p->src_r > (uint64_t)p->surf_w)) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }
        if (p->surf_h > 0U && ((uint64_t)p->src_b > (uint64_t)p->surf_h)) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        /* Intersect DstRect with ClipRect (if present) and panel [0..panel_w) x [0..panel_h) */
        cl = (int64_t)p->dst_l;
        ct = (int64_t)p->dst_t;
        cr = (int64_t)p->dst_r;
        cb = (int64_t)p->dst_b;
        if (p->has_clip_rect) {
            if (p->clip_l > cl) cl = (int64_t)p->clip_l;
            if (p->clip_t > ct) ct = (int64_t)p->clip_t;
            if (p->clip_r < cr) cr = (int64_t)p->clip_r;
            if (p->clip_b < cb) cb = (int64_t)p->clip_b;
        }
        if (cl < 0) cl = 0;
        if (ct < 0) ct = 0;
        if (cr > (int64_t)panel_w) cr = (int64_t)panel_w;
        if (cb > (int64_t)panel_h) cb = (int64_t)panel_h;

        if (cr <= cl || cb <= ct) {
            /* Fully clipped out: invisible plane */
            continue;
        }

        /* Proportionally clip SrcRect to match clipped DstRect */
        csrc_l = (int64_t)p->src_l + ((cl - (int64_t)p->dst_l) * src_w) / dst_w;
        csrc_t = (int64_t)p->src_t + ((ct - (int64_t)p->dst_t) * src_h) / dst_h;
        csrc_r = (int64_t)p->src_r - (((int64_t)p->dst_r - cr) * src_w) / dst_w;
        csrc_b = (int64_t)p->src_b - (((int64_t)p->dst_b - cb) * src_h) / dst_h;
        if (csrc_l < 0 || csrc_t < 0 || csrc_r <= csrc_l || csrc_b <= csrc_t) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        final_sw = (uint32_t)(csrc_r - csrc_l);
        final_sh = (uint32_t)(csrc_b - csrc_t);
        final_dw = (uint32_t)(cr - cl);
        final_dh = (uint32_t)(cb - ct);

        if (is_yuv) {
            /* NV12 4:2:0 requires even source coords and dimensions >= 2 */
            if (((uint32_t)csrc_l & 1U) != 0U || ((uint32_t)csrc_t & 1U) != 0U ||
                (final_sw & 1U) != 0U || (final_sh & 1U) != 0U ||
                final_sw < 2U || final_sh < 2U || final_dw < 2U || final_dh < 2U) {
                if (out_failing_plane) *out_failing_plane = i;
                return 0;
            }
        }

        scaled = (final_sw != final_dw || final_sh != final_dh) ? 1U : 0U;
        if (scaled) {
#ifdef ADRENO_TARGET_UKE
            /* Keep wide cross-seam scaled layers on DWM GPU composition on SM7675 DPU 10.1:
             * seamless dual-SSPP QSEED4 scaling across the LM0/LM1 seam requires synchronized
             * shared phase_step, signed 21-bit PHASE_INIT_{YH,UH}, QSEED_PRELOAD adjustment,
             * and SW Pixel Extension (PE_*_LR/REQ) seam overfetch, none of which are hardware-
             * verified on UKE yet (mpo_write_sspp currently writes PHASE_INIT=0 and PE_*_LR=0). */
            if (final_dw > half_w || final_sw > half_w) {
                if (out_failing_plane) *out_failing_plane = i;
                return 0;
            }
#endif
            /* QSEED4 safe limits: up to 8x upscale, down to 0.25x downscale, min 2px */
            if (final_sw < 2U || final_sh < 2U || final_dw < 2U || final_dh < 2U ||
                (uint64_t)final_dw > (uint64_t)final_sw * 8ULL ||
                (uint64_t)final_sw > (uint64_t)final_dw * 4ULL ||
                (uint64_t)final_dh > (uint64_t)final_sh * 8ULL ||
                (uint64_t)final_sh > (uint64_t)final_dh * 4ULL) {
                if (out_failing_plane) *out_failing_plane = i;
                return 0;
            }
            /* If wide scaled plane crosses seam, require left/right halves >= 2px */
            if (final_dw > half_w) {
                uint32_t left_dw = half_w - (uint32_t)cl;
                uint32_t right_dw = final_dw - left_dw;
                uint32_t left_sw = (uint32_t)(((uint64_t)final_sw * (uint64_t)left_dw) / (uint64_t)final_dw);
                if (is_yuv) {
                    left_sw &= ~1U;
                }
                if (left_dw < 2U || right_dw < 2U || left_sw < 2U || (final_sw - left_sw) < 2U) {
                    if (out_failing_plane) *out_failing_plane = i;
                    return 0;
                }
            }
        }

        needs_vig = (is_yuv || scaled) ? 1U : 0U;
        if (needs_vig) {
            if (vig_vis_idx >= 0) {
                /* Only Pair 0 (VIG0+VIG1) has CSC10/QSEED4; VIG2+VIG3 belong to DP Target 1 */
                if (out_failing_plane) *out_failing_plane = i;
                return 0;
            }
            vig_vis_idx = (int)vis_cnt;
        }

        if (is_yuv && final_dw > half_w && ((half_w - (uint32_t)cl) & 1U) != 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        /* Pitch & address validation */
        if (p->pitch_bytes > 0U) {
            uint32_t min_pitch = is_yuv ? (uint32_t)csrc_r : ((uint32_t)csrc_r * 4U);
            if (p->pitch_bytes < min_pitch || p->pitch_bytes > 65535U) {
                if (out_failing_plane) *out_failing_plane = i;
                return 0;
            }
            if (is_yuv) {
                uint32_t uv_p = p->uv_pitch ? p->uv_pitch : p->pitch_bytes;
                uint32_t uv_off = p->uv_offset ? p->uv_offset : (p->pitch_bytes * p->surf_h);
                if (uv_p < (uint32_t)csrc_r || uv_p > 65535U || uv_off == 0U ||
                    (uint64_t)p->iova_base + uv_off + (uint64_t)uv_p * (((uint64_t)csrc_b + 1ULL) / 2ULL) > (1ULL << 32)) {
                    if (out_failing_plane) *out_failing_plane = i;
                    return 0;
                }
                if (p->bo_size > 0ULL) {
                    uint64_t uv_end = (uint64_t)uv_off + (uint64_t)uv_p * (((uint64_t)csrc_b + 1ULL) / 2ULL);
                    if (uv_end > p->bo_size) {
                        if (out_failing_plane) *out_failing_plane = i;
                        return 0;
                    }
                }
                src0_addr = p->iova_base;
                src1_addr = p->iova_base + uv_off;
                ystride0  = (p->pitch_bytes & 0xFFFFU) | ((uv_p & 0xFFFFU) << 16);
            } else {
                uint64_t rgb_end = (uint64_t)p->pitch_bytes * (uint64_t)csrc_b;
                if ((p->bo_size > 0ULL && rgb_end > p->bo_size) ||
                    (uint64_t)p->iova_base + rgb_end > (1ULL << 32)) {
                    if (out_failing_plane) *out_failing_plane = i;
                    return 0;
                }
                src0_addr = p->iova_base;
                src1_addr = 0U;
                ystride0  = p->pitch_bytes & 0xFFFFU;
            }
        } else if (require_iova) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        if (require_iova && p->iova_base == 0U) {
            if (out_failing_plane) *out_failing_plane = i;
            return 0;
        }

        alpha_en = (p->alpha_blend != 0U && mpo_format_has_alpha(p->format)) ? 1U : 0U;

        vis[vis_cnt].orig_idx    = i;
        vis[vis_cnt].layer_index = p->layer_index;
        vis[vis_cnt].format      = p->format;
        vis[vis_cnt].alpha_en    = alpha_en;
        vis[vis_cnt].blend_op    = alpha_en ? DPU9_MPO_BLEND_OP_PREMULTI : DPU9_MPO_BLEND_OP_OPAQUE;
        vis[vis_cnt].is_yuv      = (uint8_t)is_yuv;
        vis[vis_cnt].needs_vig   = (uint8_t)needs_vig;
        vis[vis_cnt].csc_mode    = is_yuv ? mpo_select_csc_mode(p->color_space) : (uint8_t)A740_CSC_NONE;
        vis[vis_cnt].src_x       = (uint32_t)csrc_l;
        vis[vis_cnt].src_y       = (uint32_t)csrc_t;
        vis[vis_cnt].src_w       = final_sw;
        vis[vis_cnt].src_h       = final_sh;
        vis[vis_cnt].dst_x       = (uint32_t)cl;
        vis[vis_cnt].dst_y       = (uint32_t)ct;
        vis[vis_cnt].dst_w       = final_dw;
        vis[vis_cnt].dst_h       = final_dh;
        vis[vis_cnt].src0_addr   = src0_addr;
        vis[vis_cnt].src1_addr   = src1_addr;
        vis[vis_cnt].ystride0    = ystride0;
        vis_cnt++;
    }

    if (vis_cnt == 0U) {
        return 0;
    }

    /* Sort visible planes by DESCENDING WDDM LayerIndex:
     *   vis[0] = highest LayerIndex (BOTTOM-MOST) -> DPU_STAGE_0
     *   vis[vis_cnt-1] = lowest LayerIndex (TOP-MOST, e.g. LayerIndex 0) -> DPU_STAGE_{N-1} */
    for (uint32_t a = 0U; a + 1U < vis_cnt; a++) {
        for (uint32_t b = a + 1U; b < vis_cnt; b++) {
            if (vis[b].layer_index > vis[a].layer_index) {
                MPO_CLIPPED_PLANE tmp = vis[a];
                vis[a] = vis[b];
                vis[b] = tmp;
            }
        }
    }

    /* Reserve VIG for CSC/scaling first, otherwise put a wide RGB plane there. */
    uint32_t vig_stage = 0U;
    if (vig_vis_idx >= 0) {
        for (uint32_t s = 0U; s < vis_cnt; s++) {
            if (vis[s].needs_vig) {
                vig_stage = s;
                break;
            }
        }
    }
#ifdef ADRENO_TARGET_UKE
    else {
        for (uint32_t s = 0U; s < vis_cnt; s++) {
            if (vis[s].dst_w > half_w) {
                vig_stage = s;
                break;
            }
        }
    }
    vis[vig_stage].left_pipe = A740_PIPE_VIG0;
    vis[vig_stage].right_pipe = A740_PIPE_VIG1;
    uint8_t next_dma = A740_PIPE_DMA1; /* DMA0 is reserved for DP0, even when unplugged. */
    for (uint32_t s = 0U; s < vis_cnt; s++) {
        uint8_t count = vis[s].dst_w > half_w ? 2U : 1U;
        if (s == vig_stage) continue;
        if (next_dma + count > A740_PIPE_DMA5) {
            if (out_failing_plane) *out_failing_plane = vis[s].orig_idx;
            return 0;
        }
        vis[s].left_pipe = next_dma;
        vis[s].right_pipe = (uint8_t)(next_dma + count - 1U);
        next_dma += count;
    }
#else
    uint8_t next_dma = A740_PIPE_DMA0;
    for (uint32_t s = 0U; s < vis_cnt; s++) {
        vis[s].left_pipe = s == vig_stage ? A740_PIPE_VIG0 : next_dma;
        vis[s].right_pipe = (uint8_t)(vis[s].left_pipe + 1U);
        if (s != vig_stage) next_dma += 2U;
    }
#endif

    if (!out_plan) {
        return 1;
    }

    /* Populate A740_MPO_FRAME_PLAN */
    out_plan->valid       = 1U;
    out_plan->panel_w     = panel_w;
    out_plan->panel_h     = panel_h;
    out_plan->stage_count = vis_cnt;
    out_plan->ctl_layer[0] = DPU9_MPO_CTL_BORDER_OUT;

    for (uint32_t s = 0U; s < DPU9_MPO_MAX_PLANES; s++) {
        out_plan->stage_blend_op[s]    = DPU9_MPO_BLEND_OP_OPAQUE;
        out_plan->stage_const_alpha[s] = DPU9_MPO_BLEND_ALPHA_OPAQUE;
    }

    for (uint32_t s = 0U; s < vis_cnt; s++) {
        const MPO_CLIPPED_PLANE *vp = &vis[s];
        uint8_t left_pipe = vp->left_pipe;
        uint8_t right_pipe = vp->right_pipe;

        out_plan->stage_blend_op[s]    = vp->blend_op;
        out_plan->stage_const_alpha[s] = DPU9_MPO_BLEND_ALPHA_OPAQUE;
        out_plan->lm_color3_mask      |= (1U << (s + 1U)); /* BIT(DPU_STAGE_0 + s) */
        out_plan->layer_visible_mask  |= (1U << vp->layer_index);

        if (vp->dst_w <= half_w) {
            /* Single SSPP (<= 1524 px fits within 120 Hz single-pipe MDP_CLK).
             * Under SM8550 DPU9 Source Split (LM_1.OP_MODE BIT(31)=1), a single SSPP
             * staged on both LM_0 & LM_1 seamlessly handles pure-left, pure-right,
             * AND cross-seam (x < 1524 < x+w) positions with zero seam discontinuity! */
            A740_MPO_HW_PIPE *hp = &out_plan->pipes[out_plan->pipe_count++];
            mpo_fill_hw_pipe(
                hp, left_pipe, (uint8_t)s, (uint8_t)vp->layer_index,
                vp->format, vp->alpha_en, vp->csc_mode,
                vp->src_x, vp->src_y, vp->src_w, vp->src_h,
                vp->dst_x, vp->dst_y, vp->dst_w, vp->dst_h,
                vp->src0_addr, vp->src1_addr, vp->ystride0
            );
            mpo_ctl_stage_pipe(out_plan->ctl_layer, left_pipe, (uint8_t)s);
            out_plan->fetch_pipe_active |= hp->fetch_bit;
            out_plan->sspp_flush_mask   |= hp->flush_bit;
            out_plan->layer_flush_mask[vp->layer_index] |= hp->flush_bit;
        } else {
            /* Wide plane (> 1524 px, guaranteed dst_x < 1524 < dst_x + dst_w):
             * Split cleanly at x = half_w (1524) across both SSPPs of the assigned pair,
             * keeping both halves <= 1524 px for 120 Hz MDP clock headroom! */
            uint32_t left_dw  = half_w - vp->dst_x;
            uint32_t right_dw = vp->dst_w - left_dw;
            uint32_t left_sw, right_sw;
            A740_MPO_HW_PIPE *hl, *hr;

            if (vp->src_w == vp->dst_w) {
                left_sw  = left_dw;
                right_sw = right_dw;
            } else {
                left_sw = (uint32_t)(((uint64_t)vp->src_w * (uint64_t)left_dw) / (uint64_t)vp->dst_w);
                if (vp->is_yuv) {
                    left_sw &= ~1U;
                }
                right_sw = vp->src_w - left_sw;
            }

            hl = &out_plan->pipes[out_plan->pipe_count++];
            mpo_fill_hw_pipe(
                hl, left_pipe, (uint8_t)s, (uint8_t)vp->layer_index,
                vp->format, vp->alpha_en, vp->csc_mode,
                vp->src_x, vp->src_y, left_sw, vp->src_h,
                vp->dst_x, vp->dst_y, left_dw, vp->dst_h,
                vp->src0_addr, vp->src1_addr, vp->ystride0
            );
            mpo_ctl_stage_pipe(out_plan->ctl_layer, left_pipe, (uint8_t)s);
            out_plan->fetch_pipe_active |= hl->fetch_bit;
            out_plan->sspp_flush_mask   |= hl->flush_bit;
            out_plan->layer_flush_mask[vp->layer_index] |= hl->flush_bit;

            hr = &out_plan->pipes[out_plan->pipe_count++];
            mpo_fill_hw_pipe(
                hr, right_pipe, (uint8_t)s, (uint8_t)vp->layer_index,
                vp->format, vp->alpha_en, vp->csc_mode,
                vp->src_x + left_sw, vp->src_y, right_sw, vp->src_h,
                half_w, vp->dst_y, right_dw, vp->dst_h,
                vp->src0_addr, vp->src1_addr, vp->ystride0
            );
            mpo_ctl_stage_pipe(out_plan->ctl_layer, right_pipe, (uint8_t)s);
            out_plan->fetch_pipe_active |= hr->fetch_bit;
            out_plan->sspp_flush_mask   |= hr->flush_bit;
            out_plan->layer_flush_mask[vp->layer_index] |= hr->flush_bit;
        }
    }

    return 1;
}

void a740_mpo_build_single_plane_plan(
    uint32_t panel_w,
    uint32_t panel_h,
    uint32_t format,
    uint32_t pitch_bytes,
    uint32_t iova_base,
    uint32_t right_uses_src_xy,
    A740_MPO_FRAME_PLAN *out_plan
)
{
    uint32_t half_w;
    A740_MPO_HW_PIPE *hl, *hr;

    if (!out_plan || panel_w < 2U || panel_h < 2U) {
        return;
    }
    mpo_zero_mem(out_plan, sizeof(*out_plan));
    half_w = panel_w / 2U;

    out_plan->valid                = 1U;
    out_plan->panel_w              = panel_w;
    out_plan->panel_h              = panel_h;
    out_plan->stage_count          = 1U;
    out_plan->ctl_layer[0]         = DPU9_MPO_CTL_BORDER_OUT;
    out_plan->lm_color3_mask       = (1U << 1); /* DPU_STAGE_0 */
    out_plan->layer_visible_mask   = 1U;
    for (uint32_t s = 0U; s < DPU9_MPO_MAX_PLANES; s++) {
        out_plan->stage_blend_op[s]    = DPU9_MPO_BLEND_OP_OPAQUE;
        out_plan->stage_const_alpha[s] = DPU9_MPO_BLEND_ALPHA_OPAQUE;
    }

    hl = &out_plan->pipes[out_plan->pipe_count++];
    mpo_fill_hw_pipe(
        hl, A740_PIPE_VIG0, 0U, 0U,
        format, 0U, (uint8_t)A740_CSC_NONE,
        0U, 0U, half_w, panel_h,
        0U, 0U, half_w, panel_h,
        iova_base, 0U, pitch_bytes & 0xFFFFU
    );
    mpo_ctl_stage_pipe(out_plan->ctl_layer, A740_PIPE_VIG0, 0U);
    out_plan->fetch_pipe_active |= hl->fetch_bit;
    out_plan->sspp_flush_mask   |= hl->flush_bit;
    out_plan->layer_flush_mask[0] |= hl->flush_bit;

    hr = &out_plan->pipes[out_plan->pipe_count++];
    mpo_fill_hw_pipe(
        hr, A740_PIPE_VIG1, 0U, 0U,
        format, 0U, (uint8_t)A740_CSC_NONE,
        right_uses_src_xy ? half_w : 0U, 0U, panel_w - half_w, panel_h,
        half_w, 0U, panel_w - half_w, panel_h,
        right_uses_src_xy ? iova_base : (iova_base + half_w * 4U), 0U, pitch_bytes & 0xFFFFU
    );
    mpo_ctl_stage_pipe(out_plan->ctl_layer, A740_PIPE_VIG1, 0U);
    out_plan->fetch_pipe_active |= hr->fetch_bit;
    out_plan->sspp_flush_mask   |= hr->flush_bit;
    out_plan->layer_flush_mask[0] |= hr->flush_bit;
}

/* ============================================================================
 * Hardware Register Commit (Fast-Path iFlip vs Full Atomic Stage Commit)
 * ========================================================================== */
static void mpo_write_csc10(const A740_MPO_HW_IO *io, uint32_t sspp_off, uint8_t csc_mode)
{
    const DPU9_CSC10_CFG *cfg = NULL;
    uint32_t base = sspp_off + DPU9_MPO_VIG_CSC10_COEFF_OFF;

    if (csc_mode == (uint8_t)A740_CSC_NONE) {
        mpo_wr32(io, sspp_off + DPU9_MPO_VIG_CSC10_OP_MODE, 0U);
        return;
    }
    if (csc_mode == (uint8_t)A740_CSC_601L) {
        cfg = &k_Csc10_601L;
    } else if (csc_mode == (uint8_t)A740_CSC_709F) {
        cfg = &k_Csc10_709F;
    } else {
        cfg = &k_Csc10_709L;
    }

    /* Mainline dpu_hw_util.c:dpu_hw_csc_setup(..., csc10=true) */
    mpo_wr32(io, base + 0x00U, ((cfg->mv[0] >> 7) & 0x1FFFU) | (((cfg->mv[1] >> 7) & 0x1FFFU) << 16));
    mpo_wr32(io, base + 0x04U, ((cfg->mv[2] >> 7) & 0x1FFFU) | (((cfg->mv[3] >> 7) & 0x1FFFU) << 16));
    mpo_wr32(io, base + 0x08U, ((cfg->mv[4] >> 7) & 0x1FFFU) | (((cfg->mv[5] >> 7) & 0x1FFFU) << 16));
    mpo_wr32(io, base + 0x0CU, ((cfg->mv[6] >> 7) & 0x1FFFU) | (((cfg->mv[7] >> 7) & 0x1FFFU) << 16));
    mpo_wr32(io, base + 0x10U, ((cfg->mv[8] >> 7) & 0x1FFFU));

    mpo_wr32(io, base + 0x14U, (cfg->pre_lv[0] << 16) | cfg->pre_lv[1]);
    mpo_wr32(io, base + 0x18U, (cfg->pre_lv[2] << 16) | cfg->pre_lv[3]);
    mpo_wr32(io, base + 0x1CU, (cfg->pre_lv[4] << 16) | cfg->pre_lv[5]);

    mpo_wr32(io, base + 0x20U, (cfg->post_lv[0] << 16) | cfg->post_lv[1]);
    mpo_wr32(io, base + 0x24U, (cfg->post_lv[2] << 16) | cfg->post_lv[3]);
    mpo_wr32(io, base + 0x28U, (cfg->post_lv[4] << 16) | cfg->post_lv[5]);

    mpo_wr32(io, base + 0x2CU, cfg->pre_bv[0]);
    mpo_wr32(io, base + 0x30U, cfg->pre_bv[1]);
    mpo_wr32(io, base + 0x34U, cfg->pre_bv[2]);

    mpo_wr32(io, base + 0x38U, cfg->post_bv[0]);
    mpo_wr32(io, base + 0x3CU, cfg->post_bv[1]);
    mpo_wr32(io, base + 0x40U, cfg->post_bv[2]);

    /* Enable 10-bit CSC with YUV source data format (VIG_CSC_10_EN | VIG_CSC_10_SRC_DATAFMT) */
    mpo_wr32(io, sspp_off + DPU9_MPO_VIG_CSC10_OP_MODE, 0x3U);
}

static void mpo_program_sspp_full(const A740_MPO_HW_IO *io, const A740_MPO_HW_PIPE *hp)
{
    uint32_t off = hp->sspp_off;
    uint32_t src_wh = ((hp->src_h & 0xFFFFU) << 16) | (hp->src_w & 0xFFFFU);
    uint32_t src_xy = ((hp->src_y & 0xFFFFU) << 16) | (hp->src_x & 0xFFFFU);
    uint32_t out_wh = ((hp->out_h & 0xFFFFU) << 16) | (hp->out_w & 0xFFFFU);
    uint32_t out_xy = ((hp->out_y & 0xFFFFU) << 16) | (hp->out_x & 0xFFFFU);
    uint32_t uv_wh  = hp->is_yuv
                    ? (((hp->src_h / 2U) & 0xFFFFU) << 16) | ((hp->src_w / 2U) & 0xFFFFU)
                    : src_wh;

    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_SIZE,     src_wh);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_XY,       src_xy);
    mpo_wr32(io, off + DPU9_MPO_SSPP_OUT_SIZE,     out_wh);
    mpo_wr32(io, off + DPU9_MPO_SSPP_OUT_XY,       out_xy);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC0_ADDR,    hp->src0_addr);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC1_ADDR,    hp->src1_addr);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC2_ADDR,    0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC3_ADDR,    0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_YSTRIDE0, hp->ystride0);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_YSTRIDE1, 0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_FORMAT,   hp->src_format);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_UNPACK,   hp->src_unpack);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SRC_OP_MODE,  (1U << 31)); /* MDSS_MDP_OP_PE_OVERRIDE */
#ifdef ADRENO_TARGET_UKE
    mpo_wr32(io, off + DPU9_MPO_SSPP_EXCL_RECT,    0U);
#endif
    mpo_wr32(io, off + DPU9_MPO_SSPP_DECIMATION,   0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_MULTIRECT,    0U);

    /* Mandatory SW Pixel Extension (dpu_hw_sspp.c:dpu_hw_sspp_setup_pe_config) */
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C0_LR,     0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C0_TB,     0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C0_REQ,    src_wh);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C1C2_LR,   0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C1C2_TB,   0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C1C2_REQ,  uv_wh);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C3_LR,     0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C3_TB,     0U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_PE_C3_REQ,    src_wh);

    /* RT linear SSPP LUTs. Keep the ABL VBIF/MDP QoS and clocks in place. */
    mpo_wr32(io, off + DPU9_MPO_SSPP_DANGER_LUT,   0x0000FFFFU);
    mpo_wr32(io, off + DPU9_MPO_SSPP_SAFE_LUT,     0x0000FF00U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_CREQ_LUT_0,   0x44556666U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_CREQ_LUT_1,   0x00112233U);
    mpo_wr32(io, off + DPU9_MPO_SSPP_QOS_CTRL,     0x00000001U);
#ifdef ADRENO_TARGET_UKE
    mpo_wr32(io, off + DPU9_MPO_SSPP_CDP_CNTL,     0x00000009U); /* enable, 64-byte preload */
#else
    mpo_wr32(io, off + DPU9_MPO_SSPP_CDP_CNTL,     0x0000000FU);
#endif

    /* VIG-only QSEED4 scaler & CSC10 (NEVER touch on DMA pipes whose len == 0x344!) */
    if (hp->is_vig) {
        uint32_t qbase = off + DPU9_MPO_VIG_QSEED_BASE;
        if (hp->scaler_en) {
            /* Single-pipe scaling starts at phase 0; wide cross-seam scaling is rejected on UKE
             * until cross-seam PHASE_INIT_{YH,UH} + QSEED_PRELOAD + PE_*_LR overfetch are verified. */
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_INIT_YH, 0U);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_INIT_YV, 0U);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_INIT_UH, 0U);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_INIT_UV, 0U);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_STEP_YH, hp->phase_step_yh);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_STEP_YV, hp->phase_step_yv);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_STEP_UH, hp->phase_step_uh);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PHASE_STEP_UV, hp->phase_step_uv);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_PRELOAD,       0x02040204U); /* QSEED4 H=4, V=2 */
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_SRC_Y_RGB,     src_wh);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_SRC_UV,        hp->src_uv_wh);
            mpo_wr32(io, qbase + DPU9_MPO_QSEED_DST_SIZE,      out_wh);
        }
        mpo_wr32(io, qbase + DPU9_MPO_QSEED_OP_MODE, hp->qseed_op_mode);
        mpo_write_csc10(io, off, hp->csc_mode);
    }
}

static int mpo_plans_mixer_routing_equal(const A740_MPO_FRAME_PLAN *a, const A740_MPO_FRAME_PLAN *b)
{
    if (!a || !b || !a->valid || !b->valid) {
        return 0;
    }
    if (a->panel_w != b->panel_w || a->panel_h != b->panel_h ||
        a->stage_count != b->stage_count || a->pipe_count != b->pipe_count ||
        a->lm_color3_mask != b->lm_color3_mask ||
        a->fetch_pipe_active != b->fetch_pipe_active) {
        return 0;
    }
    for (uint32_t i = 0U; i < 5U; i++) {
        if (a->ctl_layer[i] != b->ctl_layer[i]) return 0;
    }
    for (uint32_t s = 0U; s < DPU9_MPO_MAX_PLANES; s++) {
        if (a->stage_blend_op[s] != b->stage_blend_op[s] ||
            a->stage_const_alpha[s] != b->stage_const_alpha[s]) {
            return 0;
        }
    }
    for (uint32_t p = 0U; p < a->pipe_count; p++) {
        const A740_MPO_HW_PIPE *pa = &a->pipes[p];
        const A740_MPO_HW_PIPE *pb = &b->pipes[p];
        if (pa->pipe_id != pb->pipe_id || pa->stage_idx != pb->stage_idx ||
            pa->layer_index != pb->layer_index) {
            return 0;
        }
    }
    return 1;
}

static int mpo_pipe_geometry_equal(const A740_MPO_HW_PIPE *pa, const A740_MPO_HW_PIPE *pb)
{
    return (pa->is_yuv == pb->is_yuv && pa->alpha_en == pb->alpha_en &&
            pa->scaler_en == pb->scaler_en && pa->csc_mode == pb->csc_mode &&
            pa->src_x == pb->src_x && pa->src_y == pb->src_y &&
            pa->src_w == pb->src_w && pa->src_h == pb->src_h &&
            pa->out_x == pb->out_x && pa->out_y == pb->out_y &&
            pa->out_w == pb->out_w && pa->out_h == pb->out_h &&
            pa->src_format == pb->src_format && pa->src_unpack == pb->src_unpack &&
            pa->qseed_op_mode == pb->qseed_op_mode &&
            pa->phase_step_yh == pb->phase_step_yh && pa->phase_step_yv == pb->phase_step_yv) ? 1 : 0;
}

static int mpo_pipe_addr_equal(const A740_MPO_HW_PIPE *pa, const A740_MPO_HW_PIPE *pb)
{
    return (pa->src0_addr == pb->src0_addr &&
            pa->src1_addr == pb->src1_addr &&
            pa->ystride0  == pb->ystride0) ? 1 : 0;
}

uint32_t a740_mpo_compute_write_flush_mask(
    const A740_MPO_FRAME_PLAN *plan,
    const A740_MPO_FRAME_PLAN *prev_plan
)
{
    if (!plan || !plan->valid) {
        return 0U;
    }
    if (mpo_plans_mixer_routing_equal(plan, prev_plan)) {
        uint32_t fm = 0U;
        for (uint32_t p = 0U; p < plan->pipe_count; p++) {
            const A740_MPO_HW_PIPE *np = &plan->pipes[p];
            const A740_MPO_HW_PIPE *op = &prev_plan->pipes[p];
            if (!mpo_pipe_geometry_equal(np, op) || !mpo_pipe_addr_equal(np, op)) {
                fm |= np->flush_bit;
            }
        }
        return fm;
    }
    {
        uint32_t prev_flush = (prev_plan && prev_plan->valid) ? prev_plan->sspp_flush_mask : 0U;
        return plan->sspp_flush_mask | prev_flush |
               DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1 | DPU9_MPO_FLUSH_CTL;
    }
}

void a740_mpo_commit_plan(
    const A740_MPO_HW_IO *io,
    const A740_MPO_FRAME_PLAN *plan,
    const A740_MPO_FRAME_PLAN *prev_plan,
    uint32_t orig_lm0_op,
    uint32_t orig_lm1_op,
    A740_MPO_COMMIT_RESULT *out_res
)
{
    A740_MPO_COMMIT_RESULT res;
    mpo_zero_mem(&res, sizeof(res));

    if (!io || !plan || !plan->valid) {
        if (out_res) *out_res = res;
        return;
    }

    /* Per-Pipe Partial Update / Independent Flip (iFlip):
     * When LM0/LM1 blend stages and CTL0 pipe routing are unchanged, EVERY per-plane
     * rect/position/format/scaler/address register lives strictly inside that pipe's SSPP!
     * Updating and flushing ONLY the changed SSPP(s) avoids touching untouched layers'
     * CTL_FLUSH bits (preventing 2-plane scroll/drag VBlank ping-pong collisions). */
    if (mpo_plans_mixer_routing_equal(plan, prev_plan)) {
        uint32_t flush_mask = 0U;
        for (uint32_t p = 0U; p < plan->pipe_count; p++) {
            const A740_MPO_HW_PIPE *np = &plan->pipes[p];
            const A740_MPO_HW_PIPE *op = &prev_plan->pipes[p];
            if (!mpo_pipe_geometry_equal(np, op)) {
                mpo_program_sspp_full(io, np);
                flush_mask |= np->flush_bit;
                res.layer_flushed_mask |= (1U << np->layer_index);
            } else if (!mpo_pipe_addr_equal(np, op)) {
                mpo_wr32(io, np->sspp_off + DPU9_MPO_SSPP_SRC0_ADDR, np->src0_addr);
                if (np->is_yuv) {
                    mpo_wr32(io, np->sspp_off + DPU9_MPO_SSPP_SRC1_ADDR, np->src1_addr);
                }
                mpo_wr32(io, np->sspp_off + DPU9_MPO_SSPP_SRC_YSTRIDE0, np->ystride0);
                flush_mask |= np->flush_bit;
                res.layer_flushed_mask |= (1U << np->layer_index);
            }
        }
        if (flush_mask != 0U) {
            mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FLUSH, flush_mask);
            res.flush_written = flush_mask;
        }
        res.fast_iflip = 1U;
        if (out_res) *out_res = res;
        return;
    }

    /* Full Atomic Composition Reconfig:
     * 1. Program all active SSPP pipes */
    for (uint32_t p = 0U; p < plan->pipe_count; p++) {
        mpo_program_sspp_full(io, &plan->pipes[p]);
        res.layer_flushed_mask |= (1U << plan->pipes[p].layer_index);
    }

    /* 2. Program LM_0 and LM_1 (identical blend stages, LM_0 bit31=0, LM_1 bit31=1 SPLIT_LEFT_RIGHT) */
    {
        uint32_t lm_wh = ((plan->panel_h & 0xFFFFU) << 16) | ((plan->panel_w / 2U) & 0xFFFFU);
        uint32_t lm0_op = (orig_lm0_op & (1U << 30)) | plan->lm_color3_mask;
        uint32_t lm1_op = (orig_lm1_op & (1U << 30)) | (1U << 31) | plan->lm_color3_mask;

        mpo_wr32(io, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OUT_SIZE,       lm_wh);
        mpo_wr32(io, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_BORDER_COLOR_0, 0U);
        mpo_wr32(io, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_BORDER_COLOR_1, 0U);

        mpo_wr32(io, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OUT_SIZE,       lm_wh);
        mpo_wr32(io, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_BORDER_COLOR_0, 0U);
        mpo_wr32(io, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_BORDER_COLOR_1, 0U);

        for (uint32_t s = 0U; s < DPU9_MPO_MAX_PLANES; s++) {
            uint32_t st_off = DPU9_MPO_LM_STAGE0_BASE + s * DPU9_MPO_LM_STAGE_STRIDE;
            mpo_wr32(io, DPU9_MPO_LM0_OFF + st_off + DPU9_MPO_LM_BLEND_ALPHA, plan->stage_const_alpha[s]);
            mpo_wr32(io, DPU9_MPO_LM0_OFF + st_off + DPU9_MPO_LM_BLEND_OP,    plan->stage_blend_op[s]);
            mpo_wr32(io, DPU9_MPO_LM1_OFF + st_off + DPU9_MPO_LM_BLEND_ALPHA, plan->stage_const_alpha[s]);
            mpo_wr32(io, DPU9_MPO_LM1_OFF + st_off + DPU9_MPO_LM_BLEND_OP,    plan->stage_blend_op[s]);
        }

        mpo_wr32(io, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE, lm0_op);
        mpo_wr32(io, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OP_MODE, lm1_op);
    }

    /* 3. Program CTL_0 blendstage routing (identical stage_cfg on LM_0 and LM_1 for Source Split)
     *    and CTL_FETCH_PIPE_ACTIVE, then trigger ONE atomic CTL_FLUSH! */
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_LM0,      plan->ctl_layer[0]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT_LM0,  plan->ctl_layer[1]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT2_LM0, plan->ctl_layer[2]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT3_LM0, plan->ctl_layer[3]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT4_LM0, plan->ctl_layer[4]);

    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_LM1,      plan->ctl_layer[0]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT_LM1,  plan->ctl_layer[1]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT2_LM1, plan->ctl_layer[2]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT3_LM1, plan->ctl_layer[3]);
    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_LAYER_EXT4_LM1, plan->ctl_layer[4]);

    mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FETCH_PIPE_ACT, plan->fetch_pipe_active);

    {
        uint32_t prev_flush = (prev_plan && prev_plan->valid) ? prev_plan->sspp_flush_mask : 0U;
        uint32_t flush_val = plan->sspp_flush_mask | prev_flush |
                             DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1 | DPU9_MPO_FLUSH_CTL;
        mpo_wr32(io, DPU9_MPO_CTL0_OFF + DPU9_MPO_CTL_FLUSH, flush_val);
        res.flush_written = flush_val;
        res.full_reconfig = 1U;
    }

    if (out_res) *out_res = res;
}
