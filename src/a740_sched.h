/*
 * a740_sched.h - Adreno 740 Multi-Priority Ring Scheduler, Preemption State Machine,
 * Per-Process 39-bit GpuMmu Virtual Address Isolation & CP_SMMU_TABLE_UPDATE (0x53) PM4 Builder
 *
 * Follows Linux mainline drivers/gpu/drm/msm/adreno/a6xx_preempt.c, a6xx_gpu.c
 * (a6xx_set_pagetable for ADRENO_7XX_GEN1), msm_iommu.c, and Mesa Turnip semantics.
 * Pure C header/implementation so it is verified offline under ASan+UBSan AND linked
 * directly into the Windows ARM64 WDDM 2.7 KMD.
 */
#pragma once

#include <stdint.h>

#define A740_NR_RINGS            4u
#define A740_MAX_SUBMITQUEUES    1024u
#define A740_PREEMPT_MAGIC       0xAE399D6Eu /* Exact Linux A6XX_PREEMPT_RECORD_MAGIC */
/* Full Gen7 context record, including GMEM and the bin-resume state. */
#define A740_PREEMPT_RECORD_SIZE (4192u * 1024u)
#define A740_PREEMPT_SMMU_SIZE   4096u
#define A740_SMMU_INFO_MAGIC     0x241350D5u /* Exact Linux GEN7_CP_SMMU_INFO_MAGIC */
#define A740_RB_CNTL_DEFAULT     0x0000020Cu /* 32 KiB ring (8192 dwords), RPTR_WR_EN=1, BUFSZ=12 */

/* Per-call ring pressure budget, sampled only on a failed space probe.
 * Other submitters can now advance the ring between probes. A starved
 * caller times out, but only an unchanged ring warrants GPU recovery. */
typedef struct {
    uint64_t deadline;
    uint32_t submitted, rptr, tag;
} A740_RING_WAIT;

enum { A740_RING_RETRY, A740_RING_TIMEOUT, A740_RING_STALLED };

static inline int A740RingFull(A740_RING_WAIT *w, uint64_t now100ns,
                               uint32_t submitted, uint32_t rptr, uint32_t tag)
{
    if (!w->deadline) {
        w->deadline = now100ns + 20000000ULL;
        w->submitted = submitted;
        w->rptr = rptr;
        w->tag = tag;
    }
    if (now100ns < w->deadline) return A740_RING_RETRY;
    return w->submitted == submitted && w->rptr == rptr && w->tag == tag
         ? A740_RING_STALLED : A740_RING_TIMEOUT;
}

/* Adreno 740 KGSL-SMMU 39-bit IAS / 36-bit OAS / 4 KiB 3-level ARMv8 page tables */
#define A740_VA_BITS             39u
#define A740_OAS_BITS            36u
#define A740_PT_LEVELS           3u
#define A740_PT_ENTRIES          512u
#define A740_PT_PAGE_SIZE        4096ULL
#define A740_PT_PAGE_MASK        (A740_PT_PAGE_SIZE - 1ULL)
#define A740_VA_LIMIT            (1ULL << A740_VA_BITS)  /* 512 GiB per-process VA */
#define A740_PA_LIMIT            (1ULL << A740_OAS_BITS) /* 64 GiB SM8550 SMMU OAS */

/* ASID space: 0=invalid/global, 1=kernel CB0, 2=GMU CB2, 3=preemption test, 16..255=primary pool, 256..1279=extended pool */
#define A740_ASID_KERNEL_CB0     1u
#define A740_ASID_GMU_CB2        2u
#define A740_ASID_PREEMPT_TEST   3u
#define A740_ASID_MIN            16u
#define A740_ASID_MAX            255u
#define A740_ASID_SLOTS          (A740_ASID_MAX - A740_ASID_MIN + 1u)
#define A740_ASID_TABLE_SIZE     1280u /* Covers primary (0..255) + extended (256..1279) without aliasing */

/* ARMv8 64-bit SMMU descriptor bits (matching hw.c CB0 MAIR0=0xF404FF44 / TCR=39-bit 4KB) */
#define A740_PTE_VALID_TABLE     0x0000000000000003ULL /* L1/L2 table descriptor */
#define A740_PTE_ATTR_RW_WB      0x0060000000000F47ULL /* L3 leaf: RW+NX WBWA ISH (MAIR1=0xFF) */
#define A740_PTE_ATTR_RO_WB      0x0060000000000FC7ULL /* L3 leaf: RO+NX WBWA ISH (MAIR1=0xFF) */
#define A740_PTE_ATTR_RW_NC      0x0060000000000E43ULL /* L3 leaf: RW+NX NC OSH (MAIR0=0x44) */
#define A740_PTE_ATTR_RO_NC      0x0060000000000EC3ULL /* L3 leaf: RO+NX NC OSH (MAIR0=0x44) */
#define A740_PTE_UXN_PXN_MASK    0x0060000000000000ULL /* UXN (bit 54) | PXN (bit 53) */
#define A740_PTE_PA_MASK         0x0000FFFFFFFFF000ULL /* [47:12] physical page address */

/* Per-process VM range flags */
#define A740_VM_FLAG_READONLY    (1u << 0)
#define A740_VM_FLAG_NOEXECUTE   (1u << 1)
#define A740_VM_FLAG_COHERENT    (1u << 2)
#define A740_VM_FLAG_ZERO        (1u << 3)
#define A740_VM_MAX_RANGES       128u

/* Mainline Linux adreno_pm4.xml A7xx PM4 opcodes & fields for CP_SMMU_TABLE_UPDATE */
#define A740_CP_WAIT_FOR_ME              0x13u
#define A740_CP_WAIT_TIMESTAMP           0x14u
#define A740_CP_THREAD_CONTROL           0x17u
#define A740_CP_RESET_CONTEXT_STATE      0x1Fu
#define A740_CP_REG_RMW                  0x21u
#define A740_CP_WAIT_FOR_IDLE            0x26u
#define A740_CP_WAIT_REG_MEM             0x3Cu
#define A740_CP_MEM_WRITE                0x3Du
#define A740_CP_EVENT_WRITE              0x46u
#define A740_CP_SMMU_TABLE_UPDATE        0x53u
#define A740_CP_SET_AMBLE                0x55u
#define A740_CP_SET_PSEUDO_REG           0x56u
#define A740_CP_CONTEXT_SWITCH_YIELD     0x6Bu

/* CP_SET_PSEUDO_REG register IDs (exact adreno_pm4.xml) */
#define A740_PSEUDO_SMMU_INFO            0u
#define A740_PSEUDO_NON_SECURE_SAVE_ADDR 1u
#define A740_PSEUDO_SECURE_SAVE_ADDR     2u
#define A740_PSEUDO_NON_PRIV_SAVE_ADDR   3u
#define A740_PSEUDO_COUNTER              4u

/* CP_SET_AMBLE type field (exact adreno_pm4.xml: [21:20]) */
#define A740_AMBLE_TYPE_KMD              (3u << 20)

/* GMU Preemption keepalive (exact a6xx_gmu.xml) */
#define REG_A6XX_GMU_PWR_COL_PREEMPT_KEEPALIVE 0x1F8C4u

/* RBBM_INT_0_MASK bits (exact a6xx.xml) */
#define A740_RBBM_INT_CP_SW              (1u << 8)

#define A740_CP_THREAD_BR                1u
#define A740_CP_THREAD_BV                2u
#define A740_CP_THREAD_BOTH              3u
#define A740_CP_THREAD_SYNC              0x80000000u

#define A740_CP_RESET_CTX_ALL            0x0Fu /* CLEAR_ON_CHIP_TS|RESOURCE_TABLE|BV_BR_CNT|GLOBAL_LOCAL_TS */
#define A740_EVENT_LRZ_FLUSH_INVALIDATE  0x26u /* LRZ_FLUSH_INVALIDATE / LRZ_CACHE_FLUSH */
#define A740_EVENT_CACHE_INVALIDATE      0x31u /* UCHE CACHE_INVALIDATE */
#define A740_SMMU_SWITCH_MAX_DWORDS      40u

/* A740 CP Context Switch / Preemption register dword offsets (verified verbatim from mainline a6xx.xml) */
#define REG_A7XX_CP_CONTEXT_SWITCH_CNTL                          0x08A0u
#define REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO                  0x08A1u
#define REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI                  0x08A2u
#define REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO    0x08A3u
#define REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI    0x08A4u
#define REG_A7XX_CP_CONTEXT_SWITCH_PRIV_SECURE_RESTORE_LO        0x08A5u
#define REG_A7XX_CP_CONTEXT_SWITCH_PRIV_SECURE_RESTORE_HI        0x08A6u
#define REG_A7XX_CP_CONTEXT_SWITCH_NON_PRIV_RESTORE_LO           0x08A7u
#define REG_A7XX_CP_CONTEXT_SWITCH_NON_PRIV_RESTORE_HI           0x08A8u
#define REG_A7XX_CP_CONTEXT_SWITCH_LEVEL_STATUS                  0x08ABu
#define REG_A7XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE      0x8E50u
#define REG_A7XX_RBBM_PERFCTR_SRAM_INIT_CMD                      0x050Eu
#define REG_A7XX_RBBM_PERFCTR_SRAM_INIT_STATUS                   0x050Fu
#define REG_A7XX_UCHE_CLIENT_PF                                  0x0E19u

/* Mainline ARM SMMUv2 CB0 Split TTBR1 (Kernel) + TTBR0 (Per-Process) constants (arm-smmu-qcom.c) */
#define A740_TTBR1_BASE             0x0001FF8000000000ULL /* (~0ULL << 39) & GENMASK_ULL(48, 0) */
#define A740_SMMU_TCR_SPLIT_39B     0xB5193519u           /* TG1=4K,SH1=ISH,RGN1=WBWA,EPD1=0,A1=0,T1SZ=25 | T0=same */
#define A740_SMMU_TCR_LEGACY_39B    0x80803519u           /* EPD1=1 (TTBR0 only) */
#define A740_SMMU_TCR2_AARCH64_36B  0x00038011u           /* SEP=UPSTREAM(7), AS=16-bit(1), PASIZE=36-bit(1) */

/* CP_CONTEXT_SWITCH_CNTL bits (exact a6xx.xml a6xx_cp_context_switch_cntl) */
#define A7XX_CP_CTX_SW_CNTL_STOP            (1u << 0)
#define A7XX_CP_CTX_SW_CNTL_STATE_MASK      (3u << 0)
#define A7XX_CP_CTX_SW_CNTL_LEVEL_RING      (0u << 6)
#define A7XX_CP_CTX_SW_CNTL_LEVEL_BIN       (1u << 6)
#define A7XX_CP_CTX_SW_CNTL_LEVEL_DRAW      (2u << 6)
#define A7XX_CP_CTX_SW_CNTL_USES_GMEM       (1u << 8)
#define A7XX_CP_CTX_SW_CNTL_SKIP_SAVE_REST  (1u << 9)

/* GMU IFPC & Power Collapse register byte offsets (relative to PA_GMU_CORE 0x03D6A000) */
#define A740_GMU_PWR_COL_INTER_FRAME_HYST   0x14330u
#define A740_GMU_PWR_COL_SPTPRAC_HYST       0x14334u
#define A740_GMU_IFPC_HYST_1MS_TICKS        0x00004B00u /* ~1.0 ms @ 19.2 MHz XO */
#define A740_GMU_SPTPRAC_HYST_TICKS         0x00001000u

/* HFI Feature Control & ACD messages (exact mainline drivers/gpu/drm/msm/adreno/a6xx_hfi.h) */
#define A740_HFI_H2F_MSG_ACD                7u
#define A740_HFI_H2F_MSG_FEATURE_CTRL       11u
#define A740_HFI_FEATURE_IFPC               9u
#define A740_HFI_FEATURE_ACD                12u
#define A740_HFI_ACD_PAYLOAD_DWORDS         36u /* version, enable_by_level, stride, num_levels, data[32] */

/* Responsive 120 Hz DCVS tuning constants (shared between hw.c & host unit tests) */
#define A740_DEVFREQ_POLL_MS                20u
#define A740_DCVS_COOLDOWN_POLL_MS          500u
#define A740_DCVS_WAIT_INFINITE             0xFFFFFFFFu
#define A740_THERMAL_PASSIVE_POLL_MS        100u
#define A740_THERMAL_HOT_POLL_MS           100u
#define A740_DCVS_DOWNSCALE_HOLD_TICKS      12u
#define A740_DCVS_ACTIVE_FLOOR_MS           200u
#ifdef ADRENO_TARGET_UKE
#define A740_DCVS_ACTIVE_FLOOR_OPP          2u /* 500 MHz */
#else
#define A740_DCVS_ACTIVE_FLOOR_OPP          4u /* 475 MHz */
#endif
#define A740_GPU_TRIP0_MC                   85000
#define A740_GPU_TRIP1_MC                   90000
#define A740_GPU_TRIP_HYST_MC               2000
#define A740_GPU_TREND_DEADBAND_MC          1000
#ifdef ADRENO_TARGET_UKE
#define A740_GPU_TRIP0_MAX_COOL             6u   /* Hold >= 500 MHz (OPP2) floor below 90C hot trip (9 OPPs: 0..8) */
#define A740_GPU_MAX_COOL_STATE             8u   /* Full 255 MHz (OPP0) safety floor at >= 90C hot trip */
#else
#define A740_GPU_TRIP0_MAX_COOL             4u   /* Hold >= 401 MHz floor below 90C hot trip */
#define A740_GPU_MAX_COOL_STATE             7u   /* Full 220 MHz safety floor at >= 90C hot trip */
#endif
#define A740_INACTIVE_PERIOD_MS             600u
#define A740_DFSO_UPTHRESHOLD               28ULL
#define A740_DFSO_DOWNDIFFERENTIAL          10ULL
#ifdef ADRENO_TARGET_UKE
#define A740_DCVS_WAKE_BOOST_OPP_IDX        A740_DCVS_ACTIVE_FLOOR_OPP /* OPP2 = 500 MHz */
#else
#define A740_DCVS_WAKE_BOOST_OPP_IDX        4u   /* OPP4 = 475 MHz floor */
#endif
#define A740_DCVS_WAKE_BOOST_MS             120u /* 120 ms interactive gesture boost */

/* Exact Linux mainline drivers/gpu/drm/msm hangcheck & cross-ring sync constants */
#define A740_HANGCHECK_DEFAULT_PERIOD_MS    500u  /* DRM_MSM_HANGCHECK_DEFAULT_PERIOD */
#define A740_HANGCHECK_PROGRESS_RETRIES     3u    /* DRM_MSM_HANGCHECK_PROGRESS_RETRIES */
#define A740_CROSS_RING_SYNC_TIMEOUT_MS     2000u /* WDDM TdrDelay / 4x hangcheck_period; non-wedging */
#define A740_RBBM_INT_0_FAULT_MASK          ((1u << 1) | (1u << 4) | (1u << 9) | (1u << 11) | (1u << 23))
#define A740_RBBM_STATUS_SHADER_ACTIVE_MASK 0x00E70480u /* TSE|RAS|UCHE|TP|SP|VSC|CCU|RB */

/* Mainline include/soc/qcom/tcs.h BCM_TCS_CMD bitfields */
#define A740_BCM_TCS_COMMIT_BIT             (1u << 30)
#define A740_BCM_TCS_VALID_BIT              (1u << 29)
#define A740_BCM_TCS_VOTE_MASK              0x3FFFu
#define A740_BCM_TCS_VOTE_X_SHIFT           14u
#define A740_SM8550_ACV_PERFMODE_BIT        (1u << 3)
#define A740_SM8550_ACV_PERFMODE_BW_KBPS    16500000u

/* Exact Linux mainline struct a6xx_preempt_record (drivers/gpu/drm/msm/adreno/a6xx_gpu.h:199) */
typedef struct _A740_PREEMPT_RECORD {
    uint32_t magic;
    uint32_t info;
    uint32_t err_no;
    uint32_t data;
    uint32_t cntl;
    uint32_t rptr;
    uint32_t wptr;
    uint32_t _pad0;
    uint64_t rptr_addr;
    uint64_t rbase;
    uint64_t counter;
    uint64_t bv_rptr_addr;
} A740_PREEMPT_RECORD;

/* Exact Linux mainline struct a7xx_cp_smmu_info (drivers/gpu/drm/msm/adreno/a6xx_gpu.h:229) */
typedef struct _A740_CP_SMMU_INFO {
    uint32_t magic;
    uint32_t _pad4;
    uint64_t ttbr0;
    uint32_t asid;
    uint32_t context_idr;
    uint32_t context_bank;
} A740_CP_SMMU_INFO;

typedef enum _A740_PREEMPT_STATE {
    A740_PREEMPT_NONE      = 0,
    A740_PREEMPT_START     = 1,
    A740_PREEMPT_TRIGGERED = 2,
    A740_PREEMPT_PENDING   = 3,
    A740_PREEMPT_FAULTED   = 4,
    A740_PREEMPT_VERIFY    = 5
} A740_PREEMPT_STATE;

typedef struct _A740_RING_STATE {
    uint32_t ring_id;
    uint32_t submitted_fence;
    uint32_t completed_fence;
    uint32_t pending_count;
    uint32_t preempt_out_count;
    uint32_t preempt_in_count;
    uint64_t submit_total;
} A740_RING_STATE;

typedef struct _A740_SCHED_STATE {
    A740_RING_STATE    rings[A740_NR_RINGS];
    uint32_t           cur_ring;
    uint32_t           next_ring;
    A740_PREEMPT_STATE preempt_state;
    uint32_t           preempt_total;
    uint32_t           preempt_faults;
    uint32_t           active_fstate; /* 0=F0 Active(680MHz), 1=F1 IFPC(401MHz), 2=F2 Collapse(124.8MHz) */
    uint32_t           ifpc_transitions;
} A740_SCHED_STATE;

/* Map WDDM / D3D12 / MSM submitqueue priority to ring index [0..A740_NR_RINGS-1] */
uint32_t A740SchedClampPrio(uint32_t prio);

/* Initialize 4-ring scheduler state & per-ring preempt records */
void A740SchedInit(A740_SCHED_STATE *s);
void A740PreemptRecordInit(A740_PREEMPT_RECORD *rec,
                           uint64_t rbase_iova,
                           uint64_t rptr_iova,
                           uint64_t bv_rptr_iova,
                           uint64_t save_data_iova);
void A740PreemptSmmuInfoInit(A740_CP_SMMU_INFO *info,
                             uint64_t ttbr0_pa,
                             uint32_t context_idr);
uint32_t A740BuildPreemptPostamble(uint32_t *out_dw, uint32_t cap_dw);
uint32_t A740EmitSetPseudoReg(uint32_t *out_dw,
                              uint32_t cap_dw,
                              uint64_t preempt_rec_iova,
                              uint64_t postamble_iova,
                              uint32_t postamble_dwords);

/* Account a submission or completion on a given priority ring */
void A740SchedOnSubmit(A740_SCHED_STATE *s, uint32_t prio, uint32_t fence);
void A740SchedOnComplete(A740_SCHED_STATE *s, uint32_t prio, uint32_t fence);

/* Pick highest-priority runnable ring (0..3), returns current ring if none pending */
uint32_t A740SchedPickNextRing(const A740_SCHED_STATE *s);

/* Preemption state machine transitions (matches mainline a6xx_preempt_trigger / irq) */
int  A740SchedBeginPreempt(A740_SCHED_STATE *s, uint32_t target_ring);
int  A740SchedMarkPending(A740_SCHED_STATE *s);
int  A740SchedCompletePreempt(A740_SCHED_STATE *s);
void A740SchedFaultPreempt(A740_SCHED_STATE *s);

/* Guard against back-to-back A->B->A preemption before freshly restored ring B has
 * executed CP_SET_PSEUDO_REG (which arms SQE's NON_SECURE_SAVE_ADDR for ring B). */
#define A740_PREEMPT_MIN_DW_PLAIN 20u /* SYNC|BR (2) + CP_SET_PSEUDO_REG (13) + CP_SET_AMBLE (4) + 1 */
#define A740_PREEMPT_MIN_DW_SMMU  54u /* SYNC|BR (2) + CP_SMMU_TABLE_UPDATE (33) + pseudo/amble (17) + 2 */
int  A740PreemptCanSwitchCurRing(int need_progress,
                                 uint32_t entry_rptr,
                                 uint32_t entry_done,
                                 uint32_t cur_rptr,
                                 uint32_t cur_wptr,
                                 uint32_t cur_done,
                                 uint32_t min_dwords,
                                 uint32_t ring_mask);

/* Detect A740 BR/BV yield-crossing preemption hazard (prevents CP_OPCODE_ERROR_BV 0x2000):
 * returns 1 if writing CP_CONTEXT_SWITCH_CNTL.STOP=1 right now could split BV past a
 * non-terminal CP_CONTEXT_SWITCH_YIELD while BR yields out and switches CP_RB_BASE. */
int  A740PreemptIsBvYieldHazard(const volatile uint32_t *ring_dw,
                                uint32_t br_rptr,
                                uint32_t bv_rptr,
                                uint32_t hw_wptr,
                                uint32_t ring_mask);

/* Detect A740 SQE quirk where RB_BASE already switched to next_ring and next_ring
 * executed past rec[next]->rptr (or has been idle on next_ring >= 2 ms) while
 * CP_CONTEXT_SWITCH_CNTL.STOP remained latched at 1 with zero error. */
int  A740PreemptIsHwAlreadyOnNextRing(uint64_t hw_rbase,
                                      uint64_t next_rbase,
                                      uint32_t ctx_cntl,
                                      uint32_t rec_err,
                                      uint32_t hw_rptr,
                                      uint32_t hw_wptr,
                                      uint32_t rec_next_rptr,
                                      uint32_t rbbm_status,
                                      uint64_t elapsed_ms,
                                      uint32_t ring_mask);

/* Pick target GICD_IROUTER affinity when self-healing a wedged SM8550 GIC-600 SPI:
 * always anchor to boot CPU0 (MPIDR=0, never parked on SM8550 Windows ARM64 and matches
 * Windows HAL's static GSIV 0x14C interrupt affinity). */
uint64_t A740GicPickHealRouter(uint64_t cur_router, uint64_t cur_mpidr);

/* Map PoFx F-State (0..2) to GMU DCVS OPP level (9=680MHz, 5=401MHz, 1=124.8MHz) */
uint32_t A740SharedFState(const uint8_t votes[3]);
void A740IfpcFStateToOpp(uint32_t fstate, uint32_t *out_gpu_lvl, uint32_t *out_bw_lvl, uint64_t *out_freq_hz);

/* Validate MPO3 plane geometry & scaling against SM8550 DPU 9.0 QSEED4 limits */
int A740DpuValidateMpoPlane(int32_t src_w, int32_t src_h,
                            int32_t dst_w, int32_t dst_h,
                            uint32_t rotation,
                            uint32_t d3d_format);

/* ===== P4: Per-Process GpuMmu Virtual Address Isolation & CP_SMMU_TABLE_UPDATE ===== */

typedef struct _A740_ASID_POOL {
    uint64_t bitmap[4]; /* 256 bits covering ASID 0..255 */
    uint32_t active_count;
} A740_ASID_POOL;

typedef struct _A740_VM_RANGE {
    uint64_t va;
    uint64_t pa;
    uint64_t size;
    uint32_t flags;
    uint32_t valid;
} A740_VM_RANGE;

typedef struct _A740_VM_SPACE {
    uint16_t      asid;
    uint16_t      reserved0;
    uint32_t      tlb_generation;
    uint64_t      ttbr0_pa;
    uint32_t      range_count;
    uint32_t      switch_count;
    uint64_t      mapped_bytes;
    A740_VM_RANGE ranges[A740_VM_MAX_RANGES];
} A740_VM_SPACE;

typedef const uint64_t *(*A740_PT_PA_TO_PTR)(uint64_t pa, void *ctx);

/* ARMv8 39-bit 4KB 3-level index helpers */
static inline uint32_t A740PtL1Index(uint64_t gpu_va) { return (uint32_t)((gpu_va >> 30) & 0x1FFULL); }
static inline uint32_t A740PtL2Index(uint64_t gpu_va) { return (uint32_t)((gpu_va >> 21) & 0x1FFULL); }
static inline uint32_t A740PtL3Index(uint64_t gpu_va) { return (uint32_t)((gpu_va >> 12) & 0x1FFULL); }

/* Odd-parity PM4 Type-7 header matching mainline Linux adreno_gpu.h PM4_PARITY (0x9669) */
uint32_t A740Pm4Parity(uint32_t v);
uint32_t A740Pm4Type7(uint32_t opcode, uint32_t count);

/* Build ARMv8 64-bit SMMU CB0 descriptor (wddm_level: 0=leaf L3 page, 1=L2 table, 2=L1 root table) */
uint64_t A740BuildArm64Pte(uint64_t phys_addr,
                           uint32_t wddm_level,
                           int valid,
                           int zero_pte,
                           int read_only,
                           int no_execute,
                           int cache_coherent);

/* Emit mainline a6xx_set_pagetable() A7xx PM4 sequence (CP_SMMU_TABLE_UPDATE 0x53) */
uint32_t A740EmitSmmuTableUpdate(uint32_t *out_dw,
                                 uint32_t cap_dw,
                                 uint64_t ttbr0_pa,
                                 uint16_t asid,
                                 uint32_t context_bank,
                                 uint64_t fence_va,
                                 uint32_t prev_seqno,
                                 uint64_t memptr_ttbr0_va,
                                 uint32_t ctx_seqno);

/* Per-process ASID pool allocator (ASIDs 16..255) */
void     A740AsidPoolInit(A740_ASID_POOL *pool);
uint16_t A740AsidAlloc(A740_ASID_POOL *pool);
void     A740AsidFree(A740_ASID_POOL *pool, uint16_t asid);

/* Per-process 39-bit GPU VA->PA isolation tracker */
void A740VmInit(A740_VM_SPACE *vm, uint16_t asid, uint64_t ttbr0_pa);
int  A740VmMapRange(A740_VM_SPACE *vm, uint64_t va, uint64_t pa, uint64_t size, uint32_t flags);
int  A740VmUnmapRange(A740_VM_SPACE *vm, uint64_t va, uint64_t size);
int  A740VmResolveVa(const A740_VM_SPACE *vm, uint64_t va, uint64_t *out_pa, uint32_t *out_flags);
void A740VmFlushTlb(A740_VM_SPACE *vm);

/* 3-level ARMv8 4KB page-table walker (L1 -> L2 -> L3 -> PA) */
int A740PtWalk3Level(const uint64_t *root_l1,
                     uint64_t gpu_va,
                     A740_PT_PA_TO_PTR pa_to_ptr,
                     void *ctx,
                     uint64_t *out_pa,
                     uint64_t *out_pte);

/* Mainline ARM SMMU split TTBR0+TTBR1 TCR builder (arm-smmu-qcom.c) */
uint32_t A740BuildSplitSmmuTcr(uint32_t ias_bits, int coherent_walk);

/* Mainline A740 fault block decoder (a6xx_gpu.c: a6xx_fault_block / a6xx_uche_fault_block) */
const char *A740DecodeFaultBlock(uint32_t fsynr1_mid, uint32_t uche_client_pf);

/* Mainline msm_gpu_devfreq.c: msm_devfreq_active() wake-boost decision & 2x boost frequency */
int      A740DcvsShouldWakeBoost(int gpu_inactive, uint32_t cur_opp_idx,
                                 uint64_t idle_gap_ms, uint32_t poll_ms);
uint64_t A740DcvsWakeBoostMinHz(uint64_t base_opp_hz, uint64_t min_floor_hz);
uint32_t A740DcvsComputeWaitMs(int hw_ready, int hw_wedged, uint32_t active_fstate,
                               int gpu_inactive, uint32_t gpu_cool_state, int wake_boost_pending);

/* Mainline Linux msm_gpu.c hangcheck_handler() + a6xx_gpu.c a6xx_progress():
 * Returns 1 to grant one extra 500ms hangcheck window (up to A740_HANGCHECK_PROGRESS_RETRIES)
 * when GPU has zero fault bits and is demonstrably making forward CP or shader progress. */
int      A740HangcheckShouldExtend(uint32_t prev_done_fence, uint32_t cur_done_fence,
                                   uint32_t prev_rptr, uint32_t cur_rptr,
                                   uint64_t prev_ib1_base, uint64_t cur_ib1_base,
                                   uint32_t prev_ib1_rem, uint32_t cur_ib1_rem,
                                   uint64_t prev_busy_cycles, uint64_t cur_busy_cycles,
                                   uint32_t rbbm_status, uint32_t rbbm_int0, uint32_t cp_int,
                                   uint32_t retries_used);

/* O(1) Munmap hash bucket combiner (power-of-two mask, e.g. 1023) */
uint32_t A740MapHashBucket(uint64_t proc_key, uint64_t user_va, uint32_t bucket_mask);

/* Mainline Linux a6xx_gmu.c:1667-1714 A7xx BCM_TCS_CMD & SM8550 DDR BW table encoder */
uint32_t A740BcmTcsCmd(int commit, int valid, uint32_t vote_x, uint32_t vote_y);
uint32_t A740BcmComputeVote(uint32_t bw_kbps, uint32_t buswidth,
                            uint32_t bcm_unit, uint16_t bcm_width);
void     A740BuildDdrBwEntry(uint32_t bw_kbps,
                             uint32_t sh0_unit, uint16_t sh0_width, uint8_t sh0_vcd,
                             uint32_t mc0_unit, uint16_t mc0_width, uint8_t mc0_vcd,
                             uint8_t acv_vcd,
                             uint32_t out_cmds[3]);

/* Mainline Linux sm8550.dtsi + a6xx_gmu.c a6xx_gmu_acd_probe() HFI_H2F_MSG_ACD (msg 7) payload builder */
void     A740BuildSm8550AcdPayload(uint32_t out_pay[A740_HFI_ACD_PAYLOAD_DWORDS]);

/* Mainline SM8550 smooth two-tier GPU thermal governor (trip0=85C passive, trip1=90C hot,
 * 2C hysteresis, 0.5C ADC noise deadband, 100 ms passive poll cadence). Pure C & host-testable. */
typedef struct _A740_GPU_THERMAL_STATE {
    int32_t  prev_peak_mc;
    uint64_t last_step_ms;
    uint32_t cool_state;
    uint8_t  init;
    uint8_t  trip0_active;
    uint8_t  trip1_active;
    uint8_t  reserved0;
} A740_GPU_THERMAL_STATE;

void A740GpuThermalReset(A740_GPU_THERMAL_STATE *st);
int  A740GpuThermalStep(A740_GPU_THERMAL_STATE *st, int32_t peak_mc,
                        uint64_t now_ms, uint32_t *out_cool_state);

uint32_t A740DcvsApplyDownscaleHold(uint32_t current, uint32_t requested,
                                    uint32_t ceiling, uint64_t since_submit_ms,
                                    uint32_t *down_streak);
