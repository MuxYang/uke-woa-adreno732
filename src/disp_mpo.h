/*
 * disp_mpo.h - Mainline-Aligned SM8550 DPU 9.0 Multi-Plane Overlay (MPO3)
 *              & Dual-LM Source-Split Planner + Register Commit Engine
 *
 * 100% freestanding pure C (zero OS headers, zero CRT, zero float): compiles
 * identically inside Adreno740.sys (WDDM 2.7 ARM64 KMD) and macOS/Linux
 * ASan+UBSan host unit tests (tests/test_disp_mpo_host.c).
 *
 * Hardware target: Qualcomm SM8550 DPU 9.0 (drivers/gpu/drm/msm/disp/dpu1/)
 *   - Target 0 Dual-DSI 3048x2032 @ 120 Hz: LM_0 + LM_1 (Source Split) -> CTL_0
 *   - 4 SSPP pairs reserved for Target 0 (ZERO conflict with DP Target 1 VIG2/VIG3):
 *       Pair 0: VIG0 (0x04000) + VIG1 (0x06000) [RGB, YUV NV12 CSC10, QSEED4 0.25x..8x]
 *       Pair 1: DMA0 (0x24000) + DMA1 (0x26000) [1:1 RGB/BGRA/RGBA + Alpha + Clipping]
 *       Pair 2: DMA2 (0x28000) + DMA3 (0x2A000) [1:1 RGB/BGRA/RGBA + Alpha + Clipping]
 *       Pair 3: DMA4 (0x2C000) + DMA5 (0x2E000) [1:1 RGB/BGRA/RGBA + Alpha + Clipping]
 *   - Z-order mapping (WDDM MPO3 -> DPU9 LM Blend Stages):
 *       WDDM LayerIndex 0 = TOP-MOST -> highest active DPU_STAGE_{N-1}
 *       WDDM highest LayerIndex = BOTTOM-MOST -> DPU_STAGE_0 (over BORDER_OUT)
 */
#ifndef A740_DISP_MPO_H
#define A740_DISP_MPO_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * SM8550 DPU 9.0 Verified Hardware Constants (mainline dpu_9_0_sm8550.h)
 * ========================================================================== */
#define DPU9_MPO_MAX_PLANES          4U
#define DPU9_MPO_MAX_HW_PIPES        8U  /* 4 pairs x 2 pipes */

/* Match linear RGBA scanout allocations, including row pitch, tile-height
 * and allocation alignment. A scanout hint is required separately: an
 * offscreen render target of the same size must not consume low memory. */
static inline int a740_mpo_primary_size(uint64_t bytes, uint32_t w, uint32_t h)
{
    if (!w || !h || w > 8192u || h > 8192u || (bytes & 4095u)) return 0;
    const uint64_t minimum = (uint64_t)w * h * 4u;
    const uint64_t pitch = ((uint64_t)w * 4u + 255u) & ~255ULL;
    const uint64_t max_rows = (h + 31u) & ~31u;
    const uint64_t maximum = (pitch * max_rows + 65535u) & ~65535ULL;
    return bytes >= minimum && bytes <= maximum;
}

/* SSPP pipe indices in Target 0 pool (never includes VIG2/VIG3 owned by DP Target 1) */
typedef enum _A740_DPU9_PIPE_ID {
    A740_PIPE_VIG0 = 0,
    A740_PIPE_VIG1 = 1,
    A740_PIPE_DMA0 = 2,
    A740_PIPE_DMA1 = 3,
    A740_PIPE_DMA2 = 4,
    A740_PIPE_DMA3 = 5,
    A740_PIPE_DMA4 = 6,
    A740_PIPE_DMA5 = 7,
    A740_PIPE_COUNT = 8
} A740_DPU9_PIPE_ID;

/* MDP sub-block offsets relative to MDP_BASE_PA = 0x0AE01000 */
#define DPU9_MPO_CTL0_OFF            0x15000U
#define DPU9_MPO_LM0_OFF             0x44000U
#define DPU9_MPO_LM1_OFF             0x45000U

#define DPU9_MPO_SSPP_VIG0_OFF       0x04000U
#define DPU9_MPO_SSPP_VIG1_OFF       0x06000U
#define DPU9_MPO_SSPP_DMA0_OFF       0x24000U
#define DPU9_MPO_SSPP_DMA1_OFF       0x26000U
#define DPU9_MPO_SSPP_DMA2_OFF       0x28000U
#define DPU9_MPO_SSPP_DMA3_OFF       0x2A000U
#define DPU9_MPO_SSPP_DMA4_OFF       0x2C000U
#define DPU9_MPO_SSPP_DMA5_OFF       0x2E000U

/* CTL_0 register offsets (mainline dpu_hw_ctl.c) */
#define DPU9_MPO_CTL_LAYER_LM0       0x000U
#define DPU9_MPO_CTL_LAYER_LM1       0x004U
#define DPU9_MPO_CTL_FLUSH           0x018U
#define DPU9_MPO_CTL_LAYER_EXT_LM0   0x040U
#define DPU9_MPO_CTL_LAYER_EXT_LM1   0x044U
#define DPU9_MPO_CTL_LAYER_EXT2_LM0  0x070U
#define DPU9_MPO_CTL_LAYER_EXT2_LM1  0x074U
#define DPU9_MPO_CTL_LAYER_EXT3_LM0  0x0A0U
#define DPU9_MPO_CTL_LAYER_EXT3_LM1  0x0A4U
#define DPU9_MPO_CTL_LAYER_EXT4_LM0  0x0B8U
#define DPU9_MPO_CTL_LAYER_EXT4_LM1  0x0BCU
#define DPU9_MPO_CTL_FETCH_PIPE_ACT  0x0FCU

#define DPU9_MPO_CTL_BORDER_OUT      (1U << 24)
#define DPU9_MPO_FLUSH_VIG0          (1U << 0)
#define DPU9_MPO_FLUSH_VIG1          (1U << 1)
#define DPU9_MPO_FLUSH_LM0           (1U << 6)
#define DPU9_MPO_FLUSH_LM1           (1U << 7)
#define DPU9_MPO_FLUSH_DMA0          (1U << 11)
#define DPU9_MPO_FLUSH_DMA1          (1U << 12)
#define DPU9_MPO_FLUSH_DMA4          (1U << 13)
#define DPU9_MPO_FLUSH_DMA5          (1U << 14)
#define DPU9_MPO_FLUSH_CTL           (1U << 17)
#define DPU9_MPO_FLUSH_DMA2          (1U << 24)
#define DPU9_MPO_FLUSH_DMA3          (1U << 25)

/* LM register offsets (mainline dpu_hw_lm.c, sdm845_lm_sblk for DPU 9.0 < v12) */
#define DPU9_MPO_LM_OP_MODE          0x000U
#define DPU9_MPO_LM_OUT_SIZE         0x004U
#define DPU9_MPO_LM_BORDER_COLOR_0   0x008U
#define DPU9_MPO_LM_BORDER_COLOR_1   0x010U
#define DPU9_MPO_LM_STAGE0_BASE      0x020U
#define DPU9_MPO_LM_STAGE_STRIDE     0x018U /* 0x20, 0x38, 0x50, 0x68 */
#define DPU9_MPO_LM_BLEND_OP         0x000U
#define DPU9_MPO_LM_BLEND_ALPHA      0x004U

/* Blend equations (mainline dpu_hw_mdss.h + dpu_crtc.c:_dpu_crtc_setup_blend_cfg)
 * - Opaque: FG*1.0 + BG*0.0  -> FG_CONST(0<<0) | BG_CONST(1<<8) = 0x0100, alpha=0x00FF0000
 * - Premultiplied: FG*1.0 + BG*(1 - FG.a) -> FG_CONST(0<<0) | BG_FG_PIXEL(2<<8) | BG_INV(1<<10) = 0x0600, alpha=0x00FF0000 */
#define DPU9_MPO_BLEND_OP_OPAQUE     0x00000100U
#define DPU9_MPO_BLEND_OP_PREMULTI   0x00000600U
#define DPU9_MPO_BLEND_ALPHA_OPAQUE  0x00FF0000U

/* SSPP register offsets (mainline dpu_hw_sspp.c) */
#define DPU9_MPO_SSPP_SRC_SIZE       0x000U
#define DPU9_MPO_SSPP_SRC_XY         0x008U
#define DPU9_MPO_SSPP_OUT_SIZE       0x00CU
#define DPU9_MPO_SSPP_OUT_XY         0x010U
#define DPU9_MPO_SSPP_SRC0_ADDR      0x014U
#define DPU9_MPO_SSPP_SRC1_ADDR      0x018U
#define DPU9_MPO_SSPP_SRC2_ADDR      0x01CU
#define DPU9_MPO_SSPP_SRC3_ADDR      0x020U
#define DPU9_MPO_SSPP_SRC_YSTRIDE0   0x024U
#define DPU9_MPO_SSPP_SRC_YSTRIDE1   0x028U
#define DPU9_MPO_SSPP_SRC_FORMAT     0x030U
#define DPU9_MPO_SSPP_SRC_UNPACK     0x034U
#define DPU9_MPO_SSPP_SRC_OP_MODE    0x038U
#define DPU9_MPO_SSPP_EXCL_RECT      0x040U
#define DPU9_MPO_SSPP_DANGER_LUT     0x060U
#define DPU9_MPO_SSPP_SAFE_LUT       0x064U
#define DPU9_MPO_SSPP_QOS_CTRL       0x06CU
#define DPU9_MPO_SSPP_CREQ_LUT_0     0x074U
#define DPU9_MPO_SSPP_CREQ_LUT_1     0x078U
#define DPU9_MPO_SSPP_DECIMATION     0x0B4U
#define DPU9_MPO_SSPP_PE_C0_LR       0x100U
#define DPU9_MPO_SSPP_PE_C0_TB       0x104U
#define DPU9_MPO_SSPP_PE_C0_REQ      0x108U
#define DPU9_MPO_SSPP_PE_C1C2_LR     0x110U
#define DPU9_MPO_SSPP_PE_C1C2_TB     0x114U
#define DPU9_MPO_SSPP_PE_C1C2_REQ    0x118U
#define DPU9_MPO_SSPP_PE_C3_LR       0x120U
#define DPU9_MPO_SSPP_PE_C3_TB       0x124U
#define DPU9_MPO_SSPP_PE_C3_REQ      0x128U
#define DPU9_MPO_SSPP_CDP_CNTL       0x134U
#define DPU9_MPO_SSPP_MULTIRECT      0x170U

/* VIG-only QSEED4 (scaler_blk.base = 0x0A00) and CSC10 (csc_blk.base = 0x1A00) */
#define DPU9_MPO_VIG_QSEED_BASE      0x0A00U
#define DPU9_MPO_QSEED_HW_VERSION    0x000U
#define DPU9_MPO_QSEED_OP_MODE       0x004U
#define DPU9_MPO_QSEED_PHASE_STEP_YH 0x010U
#define DPU9_MPO_QSEED_PHASE_STEP_YV 0x014U
#define DPU9_MPO_QSEED_PHASE_STEP_UH 0x018U
#define DPU9_MPO_QSEED_PHASE_STEP_UV 0x01CU
#define DPU9_MPO_QSEED_PRELOAD       0x020U
#define DPU9_MPO_QSEED_DE_SHARPEN     0x024U
#define DPU9_MPO_QSEED_DE_SHARPEN_CTL 0x028U
#define DPU9_MPO_QSEED_DE_SHAPE_CTL   0x02CU
#define DPU9_MPO_QSEED_DE_THRESHOLD   0x030U
#define DPU9_MPO_QSEED_DE_ADJUST_A    0x034U
#define DPU9_MPO_QSEED_DE_ADJUST_B    0x038U
#define DPU9_MPO_QSEED_DE_ADJUST_C    0x03CU
#define DPU9_MPO_QSEED_SRC_Y_RGB     0x040U
#define DPU9_MPO_QSEED_SRC_UV        0x044U
#define DPU9_MPO_QSEED_DST_SIZE      0x048U
#define DPU9_MPO_QSEED_COEF_LUT_CTRL 0x04CU
#define DPU9_MPO_QSEED_DIR_WEIGHT    0x060U
#define DPU9_MPO_QSEED_PHASE_INIT_YH 0x090U
#define DPU9_MPO_QSEED_PHASE_INIT_YV 0x094U
#define DPU9_MPO_QSEED_PHASE_INIT_UH 0x098U
#define DPU9_MPO_QSEED_PHASE_INIT_UV 0x09CU
#define DPU9_MPO_QSEED_Y_SEP_LUT     0x100U
#define DPU9_MPO_QSEED_UV_SEP_LUT    0x300U

#define DPU9_MPO_VIG_CSC10_OP_MODE   0x1A00U
#define DPU9_MPO_VIG_CSC10_COEFF_OFF 0x1A04U /* csc_blk.base (0x1A00) + CSC_10BIT_OFFSET (4) */

/* Linear SSPP_SRC_FORMAT / SSPP_SRC_UNPACK_PATTERN (mainline dpu_hw_sspp.c + mdp_format.c) */
#define DPU9_MPO_FMT_RGBX8888        0x000236FFU /* 8bpc, 4bpp, tight, SRCC3_EN=0 */
#define DPU9_MPO_FMT_RGBA8888        0x000237FFU /* 8bpc, 4bpp, tight, SRCC3_EN=1 */
#define DPU9_MPO_FMT_NV12            0x0192923FU /* CHROMA_420(3)<<23 | PSEUDO_PLANAR(2)<<19 | TIGHT(1)<<17 | YUV(1)<<15 | (2-1)<<12 | (2-1)<<9 | 0x3F */

#define DPU9_MPO_UNPACK_BGRA         0x03020001U /* [B, G, R, A] */
#define DPU9_MPO_UNPACK_RGBA         0x03010002U /* [R, G, B, A] */
#define DPU9_MPO_UNPACK_NV12         0x00000201U /* [Cb, Cr] */

/* Portable D3DDDIFORMAT numeric constants */
#define A740_MPO_FMT_UNKNOWN         0U
#define A740_MPO_FMT_A8R8G8B8        21U
#define A740_MPO_FMT_X8R8G8B8        22U
#define A740_MPO_FMT_A8B8G8R8        32U
#define A740_MPO_FMT_X8B8G8R8        33U
#define A740_MPO_FMT_NV12            0x3231564EU

/* Portable D3DDDI_COLOR_SPACE_TYPE numeric constants (d3dukmdt.h) */
#define A740_CS_RGB_FULL_G22_P709    0U
#define A740_CS_RGB_STUDIO_G22_P709  1U
#define A740_CS_YCBCR_STUDIO_P601    6U
#define A740_CS_YCBCR_FULL_P601      7U
#define A740_CS_YCBCR_STUDIO_P709    8U
#define A740_CS_YCBCR_FULL_P709      9U
#define A740_CS_YCBCR_STUDIO_TL_P709 14U
#define A740_CS_YCBCR_FULL_G22_NONE  22U

/* CSC preset selector for VIG NV12 */
typedef enum _A740_DPU9_CSC_MODE {
    A740_CSC_NONE  = 0,
    A740_CSC_601L  = 1,
    A740_CSC_709L  = 2,
    A740_CSC_709F  = 3
} A740_DPU9_CSC_MODE;

/* Input descriptor for one WDDM MPO3 plane */
typedef struct _A740_MPO_PLANE_IN {
    uint32_t enabled;
    uint32_t layer_index;    /* WDDM 0 = top-most, higher = lower Z */
    uint32_t format;         /* D3DDDIFORMAT */
    uint32_t is_optimal;     /* 1 if A740_D11_ALLOC_TAG_OPTIMAL -> reject linear scanout */
    uint32_t alpha_blend;    /* DXGK_MULTIPLANE_OVERLAY_BLEND.AlphaBlend (1=Premultiplied) */
    uint32_t rotation;       /* D3DDDI_ROTATION (1 = IDENTITY) */
    uint32_t flip_flags;     /* DXGK_MULTIPLANE_OVERLAY_FLAGS (bit0=VFlip, bit1=HFlip) */
    uint32_t color_space;    /* D3DDDI_COLOR_SPACE_TYPE */

    int32_t  src_l, src_t, src_r, src_b;
    int32_t  dst_l, dst_t, dst_r, dst_b;
    int32_t  clip_l, clip_t, clip_r, clip_b;
    uint32_t has_clip_rect;  /* 1 if ClipRect is valid and should clip DstRect */

    uint32_t surf_w;
    uint32_t surf_h;
    uint32_t pitch_bytes;
    uint32_t uv_offset;      /* For NV12: byte offset of UV plane from BO base (0 -> pitch*surf_h) */
    uint32_t uv_pitch;       /* For NV12: UV row pitch in bytes (0 -> pitch_bytes) */
    uint64_t bo_size;        /* Total BO size for bounds check (0 = skip size check in CheckMPO3) */
    uint32_t iova_base;      /* 32-bit MDSS IOVA (0 allowed in CheckMPO3 validation-only mode) */
    uint32_t restrict_wide_scaling; /* Single-pipe scaling only on unverified panels. */
} A740_MPO_PLANE_IN;

void a740_mpo_fit_primary(A740_MPO_PLANE_IN *p, uint32_t W, uint32_t H);
void a740_mpo_fit_primary_ex(A740_MPO_PLANE_IN *p, uint32_t W, uint32_t H, uint32_t stretch_fill);
int a740_mpo_map_to_panel(A740_MPO_PLANE_IN *p, uint32_t sw, uint32_t sh,
                          uint32_t pw, uint32_t ph);
int a740_mpo_map_to_panel_ex(A740_MPO_PLANE_IN *p, uint32_t sw, uint32_t sh,
                             uint32_t pw, uint32_t ph, uint32_t stretch_fill);

/* Planned hardware register configuration for a single active SSPP */
typedef struct _A740_MPO_HW_PIPE {
    uint8_t  pipe_id;        /* A740_DPU9_PIPE_ID (0..7) */
    uint8_t  is_vig;         /* 1 for VIG0/VIG1, 0 for DMA0..5 */
    uint8_t  is_yuv;         /* 1 for NV12 */
    uint8_t  alpha_en;       /* 1 if SRCC3_EN set */
    uint8_t  stage_idx;      /* 0..3 -> DPU_STAGE_0..3 (mix = stage_idx + 2) */
    uint8_t  layer_index;    /* Originating WDDM LayerIndex (0..3) */
    uint8_t  scaler_en;      /* 1 if QSEED4 active (scaled or NV12) */
    uint8_t  csc_mode;       /* A740_DPU9_CSC_MODE */

    uint32_t sspp_off;
    uint32_t flush_bit;
    uint32_t fetch_bit;

    uint32_t src_x, src_y, src_w, src_h;
    uint32_t out_x, out_y, out_w, out_h;
    uint32_t src0_addr;
    uint32_t src1_addr;
    uint32_t ystride0;
    uint32_t src_format;
    uint32_t src_unpack;

    uint32_t pe_c0_lr, pe_c0_tb, pe_c0_req;
    uint32_t pe_c1c2_lr, pe_c1c2_tb, pe_c1c2_req;
    uint32_t pe_c3_lr, pe_c3_tb, pe_c3_req;

    /* QSEED4 fields (used only when is_vig != 0) */
    uint32_t qseed_op_mode;
    uint32_t phase_init_yh, phase_init_yv, phase_init_uh, phase_init_uv;
    uint32_t phase_step_yh;
    uint32_t phase_step_yv;
    uint32_t phase_step_uh;
    uint32_t phase_step_uv;
    uint32_t src_uv_wh;
    uint32_t qseed_preload, qseed_src_y_wh, qseed_dir_weight;
    uint32_t qseed_de_sharpen, qseed_de_sharpen_ctl, qseed_de_shape_ctl, qseed_de_threshold;
    uint32_t qseed_de_adjust_a, qseed_de_adjust_b, qseed_de_adjust_c;
    uint8_t  qseed_lut_idx, qseed_lut_required, qseed_de_enabled;
} A740_MPO_HW_PIPE;

/* Complete atomic DPU 9.0 frame plan for Target 0 (LM0 + LM1 -> CTL0) */
typedef struct _A740_MPO_FRAME_PLAN {
    uint32_t valid;
    uint32_t needs_reprogram; /* Retain previous routing/flush bits across power loss. */
    uint32_t panel_w;
    uint32_t panel_h;
    uint32_t stage_count;    /* Number of active LM blend stages (0..4) */
    uint32_t pipe_count;     /* Number of active SSPP pipes (0..8) */

    A740_MPO_HW_PIPE pipes[DPU9_MPO_MAX_HW_PIPES];

    /* Per-stage Layer Mixer blend config (indexed 0..3 for DPU_STAGE_0..3) */
    uint32_t stage_blend_op[DPU9_MPO_MAX_PLANES];
    uint32_t stage_const_alpha[DPU9_MPO_MAX_PLANES];
    uint32_t lm_color3_mask; /* BIT(1..4) for active DPU_STAGE_0..3 */

    /* Identical CTL_LAYER* values written to both LM_0 and LM_1 (Source Split!) */
    uint32_t ctl_layer[5];   /* [0]=CTL_LAYER, [1]=EXT, [2]=EXT2, [3]=EXT3, [4]=EXT4 */
    uint32_t fetch_pipe_active;
    uint32_t sspp_flush_mask;

    /* Per-WDDM-LayerIndex SSPP flush bits (for Independent Flip & VBlank latch tracking) */
    uint32_t layer_flush_mask[DPU9_MPO_MAX_PLANES];
    uint32_t layer_visible_mask; /* Bit (1<<layer_index) for each visible plane */
} A740_MPO_FRAME_PLAN;

/* Residency belongs to the physical VIGs, independent of the current frame. */
#define A740_MPO_LUT_COLD 0xFFU
typedef struct _A740_MPO_LUT_CACHE {
    uint8_t index[2];
} A740_MPO_LUT_CACHE;

/* Set both VIGs cold. Pass the active plan on reset to force the next
 * commit through full programming, or NULL when initializing the cache. */
void a740_mpo_invalidate_hw(A740_MPO_LUT_CACHE *cache, A740_MPO_FRAME_PLAN *active);

/* MMIO callback interface for freestanding hardware commit (KMD MMIO or mock test) */
typedef struct _A740_MPO_HW_IO {
    void     *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t mdp_off);
    void     (*wr32)(void *ctx, uint32_t mdp_off, uint32_t val);
    A740_MPO_LUT_CACHE *lut_cache; /* NULL means no residency guarantee. */
} A740_MPO_HW_IO;

typedef struct _A740_MPO_COMMIT_RESULT {
    uint32_t flush_written;  /* Value written to CTL0_FLUSH (0 if no-op) */
    uint32_t fast_iflip;     /* 1 for an independent SSPP update with unchanged mixer routing */
    uint32_t full_reconfig;  /* 1 if full CTL/LM/SSPP atomic reconfig was performed */
    uint32_t layer_flushed_mask; /* Bit (1<<layer_index) for layers whose regs changed */
} A740_MPO_COMMIT_RESULT;

/* Format/color-space helpers */
int a740_mpo_is_supported_format(uint32_t d3d_fmt);
int a740_mpo_is_yuv_format(uint32_t d3d_fmt);
int a740_mpo_is_supported_colorspace(uint32_t d3d_fmt, uint32_t cs);

/*
 * Validate & plan a Target 0 MPO3 frame (1..4 planes).
 *   - require_iova == 0: CheckMultiPlaneOverlaySupport3 validation mode (iova_base may be 0)
 *   - require_iova == 1: SetVidPnSourceAddressWithMultiPlaneOverlay3 commit mode (all visible planes need iova_base != 0)
 * Returns 1 if supported (and populates *out_plan), 0 if unsupported (sets *out_failing_plane).
 */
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
);

/* Build a single-plane full-screen VIG0+VIG1 revert plan (e.g. legacy flip / BSOD / splash) */
void a740_mpo_build_single_plane_plan(
    uint32_t panel_w,
    uint32_t panel_h,
    uint32_t format,
    uint32_t pitch_bytes,
    uint32_t iova_base,
    uint32_t right_uses_src_xy,
    uint32_t layer_index,
    A740_MPO_FRAME_PLAN *out_plan
);

/* Return the exact DPU9 CTL_FLUSH bitmask that a740_mpo_commit_plan() will write
 * when transitioning from *prev_plan to *plan (0 if no hardware registers change). */
uint32_t a740_mpo_compute_write_flush_mask(
    const A740_MPO_FRAME_PLAN *plan,
    const A740_MPO_FRAME_PLAN *prev_plan
);

/*
 * Commit *plan to SM8550 DPU 9.0 hardware via *io.
 * Compares against *prev_plan (may be NULL or invalid on first commit) to select
 * either per-pipe partial SSPP update/iFlip or full atomic LM+CTL stage commit.
 * If *out_res != NULL, records flush mask & path taken.
 */
void a740_mpo_commit_plan(
    const A740_MPO_HW_IO *io,
    const A740_MPO_FRAME_PLAN *plan,
    const A740_MPO_FRAME_PLAN *prev_plan,
    uint32_t orig_lm0_op,
    uint32_t orig_lm1_op,
    A740_MPO_COMMIT_RESULT *out_res
);

#ifdef __cplusplus
}
#endif

#endif /* A740_DISP_MPO_H */
