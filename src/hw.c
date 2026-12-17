/*
 * hw.c - Xiaomi Pad 6S Pro (sheng / SM8550) Adreno 740 Hardware Engine
 *
 * Ports the live-verified SM8550 Stage 2/5B/6A/6B/6C bring-up from adreno740probe.c v1.0.0.7
 * plus dynamic 3-level 4 KiB SMMU CB0 page tables, reusable GPU VA allocator, Ring0 IB1
 * submission, fence completion, hang diagnostics, and clean StopDevice teardown.
 */
#include "adreno740.h"
#include "a740_llcc.h"
#include "a740_preempt.h"
#include "a740_busy.h"
#include "a740_idle_wait.h"
#include "a740_smc_policy.h"
#ifdef ADRENO_TARGET_UKE
#include "disp_vblank.h"
#endif

/* Physical MMIO & carveout bases */
#define PA_GCC            0x00100000ULL
#define SZ_GCC            0x001F5000UL
#define PA_KGSL           0x03D00000ULL
#define SZ_KGSL           0x00040000UL
#define PA_RSCC           0x03D50000ULL
#define SZ_RSCC           0x00010000UL
#define PA_GMU_CORE       0x03D6A000ULL
#define SZ_GMU_CORE       0x00026000UL
#define PA_GPUCC          0x03D90000ULL
#define SZ_GPUCC          0x0000A000UL
#define PA_CX_MISC        0x03D9E000ULL
#define SZ_CX_MISC        0x00001000UL
#define PA_KGSL_SMMU      0x03DA0000ULL
#define SZ_KGSL_SMMU      0x00040000UL
#define PA_GPU_QTB        0x03DE8000ULL
#define SZ_GPU_QTB        0x00001000UL
#define PA_GMU_PDC        0x0B280000ULL
#define SZ_GMU_PDC        0x00010000UL
#define PA_APPS_RSC_DRV2  0x17A20000ULL
#define SZ_APPS_RSC_DRV2  0x00002000UL
#define PA_CMD_DB         0x81C60000ULL
#define SZ_CMD_DB         0x00020000UL
#ifdef ADRENO_TARGET_UKE
#define PA_ZAP_REGION     UKE_PA_ZAP_REGION
#define SZ_ZAP_REGION     0x00002000UL
#define PA_TSENS2         UKE_PA_TSENS_GPU_TM
#define SZ_TSENS2         0x00001000UL
#else
#define PA_ZAP_REGION     0x9B09A000ULL
#define SZ_ZAP_REGION     0x00002000UL
#define PA_TSENS2         0x0C273000ULL
#define SZ_TSENS2         0x00001000UL
#endif
#define PA_GICD           0x17100000ULL /* GIC distributor on SM8550 and SM7675 */
#define SZ_GICD           0x00008000UL  /* Covers GICD_CTLR..GICD_IROUTER[1019] (0x6000..0x7FD8) */
#ifdef ADRENO_TARGET_UKE
#define A740_GIC_INTID_GPU  UKE_KGSL_GSI
#define A740_GIC_INTID_MDSS UKE_DPU_GSI
#else
#define A740_GIC_INTID_GPU  0x14Cu      /* GIC_SPI 300 -> INTID 332 */
#define A740_GIC_INTID_MDSS 0x073u      /* GIC_SPI 83  -> INTID 115 */
#endif

/* Qualcomm Adreno SMMU-500 hardware PRR (Partially Resident Resource) registers
 * Verified against mainline Linux drivers/iommu/arm/arm-smmu/arm-smmu.h + arm-smmu-qcom.c */
#define ARM_SMMU_GFX_PRR_CFG_LADDR 0x6008U
#define ARM_SMMU_GFX_PRR_CFG_UADDR 0x600CU
#define ARM_SMMU_CB_ACTLR_PRR      (1u << 5)

/* GCC / GPUCC / GMU / RSCC / PDC / KGSL register offsets */
#define GCC_GPLL0_MODE             0x00000U
#ifdef ADRENO_TARGET_UKE
#define GCC_APCS_CLK_BR_ENA_VOTE   0x52000U
#define GCC_APCS_GPLL_ENA_VOTE     0x52020U
#define GCC_GPU_BCR                0x71000U
#define GCC_GPU_CFG_AHB_CBCR       0x71004U
#define GCC_GPU_MEMNOC_GFX_CBCR    0x71010U
#define GCC_GPU_SNOC_DVM_GFX_CBCR  0x71018U
#define GCC_DDRSS_GPU_AXI_CBCR     0x7115CU
#else
#define GCC_APCS_CLK_BR_ENA_VOTE   0x52000U
#define GCC_APCS_GPLL_ENA_VOTE     0x52018U
#define GCC_GPU_BCR                0x71000U
#define GCC_GPU_CFG_AHB_CBCR       0x71004U
#define GCC_GPU_MEMNOC_GFX_CBCR    0x71010U
#define GCC_GPU_SNOC_DVM_GFX_CBCR  0x71018U
#define GCC_DDRSS_GPU_AXI_CBCR     0x71154U
#endif

#define GPUCC_PLL0_BASE            0x0000U
#define GPUCC_PLL1_BASE            0x1000U
#define PLL_OFF_MODE               0x00U
#define PLL_OFF_OPMODE             0x04U
#define PLL_OFF_L_VAL              0x10U
#define PLL_OFF_ALPHA_VAL          0x14U
#define PLL_OFF_USER_CTL           0x18U
#define PLL_OFF_USER_CTL_U         0x1CU
#define PLL_OFF_CONFIG_CTL         0x20U
#define PLL_OFF_CONFIG_CTL_U       0x24U
#define PLL_OFF_CONFIG_CTL_U1      0x28U
#define PLL_OFF_TEST_CTL_U         0x30U
#define PLL_OFF_TEST_CTL_U1        0x34U
#define PLL_OFF_TEST_CTL_U2        0x38U

#ifdef ADRENO_TARGET_UKE
#define GPUCC_HLOS1_VOTE_SMMU_CBCR 0x7000U
#define GPUCC_CXO_AON_CBCR         0x9004U
#define GPUCC_DEMET_CBCR           0x900CU
#define GPUCC_GX_BCR               0x9030U
#define GPUCC_GX_GDSCR             0x9034U
#define GPUCC_GX_CFG_GDSCR         0x9038U
#define GPUCC_CX_BCR               0x9088U
#define GPUCC_CX_GDSCR             0x908CU
#define GPUCC_AHB_CBCR             0x90C8U
#define GPUCC_CRC_AHB_CBCR         0x90CCU
#define GPUCC_CX_GMU_CBCR          0x90E4U
#define GPUCC_CXO_CBCR             0x90F0U
#define GPUCC_HUB_CX_INT_CBCR      0x90F4U
#define GPUCC_CX_FF_CBCR           0x90F8U
#define GPUCC_MEMNOC_GFX_CBCR      0x90FCU
#define GPUCC_GMU_RCG_CMD          0x9168U
#define GPUCC_HUB_AON_CBCR         0x9198U
#define GPUCC_HUB_RCG_CMD          0x919CU
#define GPUCC_FF_RCG_CMD           0x91B8U
#define GPUCC_CX_GDSC_HW_CTRL      0x90A0U
#else
#define GPUCC_HLOS1_VOTE_SMMU_CBCR 0x7000U
#define GPUCC_CXO_AON_CBCR         0x9004U
#define GPUCC_DEMET_CBCR           0x900CU
#define GPUCC_GX_BCR               0x9058U
#define GPUCC_GX_GDSCR             0x905CU
#define GPUCC_GX_CFG_GDSCR         0x9060U
#define GPUCC_CX_BCR               0x9104U
#define GPUCC_CX_GDSCR             0x9108U
#define GPUCC_AHB_CBCR             0x911CU
#define GPUCC_CRC_AHB_CBCR         0x9120U
#define GPUCC_CX_GMU_CBCR          0x913CU
#define GPUCC_CXO_CBCR             0x9144U
#define GPUCC_HUB_CX_INT_CBCR      0x9148U
#define GPUCC_CX_FF_CBCR           0x914CU
#define GPUCC_MEMNOC_GFX_CBCR      0x9150U
#define GPUCC_GMU_RCG_CMD          0x9318U
#define GPUCC_HUB_AON_CBCR         0x93E8U
#define GPUCC_HUB_RCG_CMD          0x93ECU
#define GPUCC_FF_RCG_CMD           0x9474U
#define GPUCC_CX_GDSC_HW_CTRL      0x953CU
#endif

#define GMU_ITCM_OFF               0x03000U
#define GMU_DTCM_OFF               0x07000U
#define GMU_DTCM_VERSION_OFF       0x0AFE0U
#define GMU_ICACHE_CONFIG          0x13000U
#define GMU_DCACHE_CONFIG          0x13004U
#define GMU_SYS_BUS_CONFIG         0x1303CU
#define GMU_CM3_SYSRESET           0x14000U
#define GMU_CM3_BOOT_CONFIG        0x14004U
#define GMU_GPU_BUSY_XO_LO          ((0x1F844u - 0x1A800u) * 4u)
#define GMU_CM3_FW_BUSY            0x14068U
#define GMU_CM3_FW_INIT_RESULT     0x14070U
#define GMU_CM3_CFG                0x140B4U
#define GMU_ALWAYS_ON_CNT_L        0x14220U
#define GMU_ALWAYS_ON_CNT_H        0x14224U
#define GMU_GFX_PWR_CLK_STATUS     0x14340U
#define GMU_RPMH_HYST_CTRL         0x143C0U
#define GMU_RPMH_CTRL              0x143C4U
#define GMU_HFI_CTRL_STATUS        0x14600U
#define GMU_HFI_QTBL_INFO          0x14610U
#define GMU_HFI_QTBL_ADDR          0x14614U
#define GMU_HFI_INIT               0x14618U
#define GMU_G2H_INTR_CLEAR         0x14644U
#define GMU_G2H_INTR_INFO          0x14648U
#define GMU_G2H_INTR_MASK          0x1464CU
#define GMU_H2G_SET                0x14650U
#define GMU_GENERAL_8              0x14734U
#define GMU_GENERAL_9              0x14738U
#define GMU_GENERAL_10             0x1473CU
#define GMU_AO_HOST_INTR_CLR       0x24C10U
#define GMU_AO_HOST_INTR_STATUS    0x24C14U
#define GMU_AO_HOST_INTR_MASK      0x24C18U
#define GMU_AO_AHB_FENCE_RANGE_0   0x24C44U
#define GMU_AO_AHB_FENCE_STATUS    0x24C4CU

#define CX_MISC_TCM_RET_CNTL       0x00E4U
#define RSCC_RSC_STATUS0_DRV0      0x0010U
#define RSCC_SEQ_BUSY_DRV0         0x0404U
#define RSCC_SEQ_MEM_0_DRV0        0x0550U
#define PDC_GPU_ENABLE_PDC         0x4500U
#define PDC_GPU_SEQ_START_ADDR     0x4520U

#define CB0_OFF                    0x20000U
#define CB2_OFF                    0x22000U
#define K_ATTR_PTE_NG              0x0000000000000800ULL /* ARM_LPAE_PTE_nG (ASID-tagged TTBR0 user PTEs) */
#define K_ATTR_SQE_RX              0x0000000000000EC3ULL /* RO+X NC OSH nG=1 */
#define K_ATTR_GPU_RW              0x0060000000000E43ULL /* RW+NX NC OSH nG=1 */
#define K_ATTR_GPU_RO              0x0060000000000EC3ULL /* RO+NX NC OSH nG=1 */
#define K_ATTR_GPU_RW_WB           0x0060000000000F47ULL /* RW+NX WBWA ISH nG=1 (MAIR1=0xFF) */
#define K_ATTR_GPU_RO_WB           0x0060000000000FC7ULL /* RO+NX WBWA ISH nG=1 (MAIR1=0xFF) */
#define K_ATTR_SQE_RX_GLOBAL       (K_ATTR_SQE_RX & ~K_ATTR_PTE_NG) /* TTBR1 global RO+X */
#define K_ATTR_GPU_RW_GLOBAL       (K_ATTR_GPU_RW & ~K_ATTR_PTE_NG) /* TTBR1 global RW+NX */

#define KGSL_RING_DWORDS           8192U
#define KGSL_RING_MASK             (KGSL_RING_DWORDS - 1U)
#define MEMPTRS_RING_DW            16U /* 64-byte stride per ring inside MEMPTRS page */
#define MEMPTRS_OFF_RPTR           0U  /* dword idx (+0x00) */
#define MEMPTRS_OFF_BV_RPTR        2U  /* (+0x08) */
#define MEMPTRS_OFF_FENCE_BR       4U  /* (+0x10) */
#define MEMPTRS_OFF_FENCE_BV       6U  /* (+0x18) */
#define MEMPTRS_OFF_TTBR0_LO       8U  /* (+0x20) [8]=TTBR0_LO [9]=TTBR0_HI [10]=CTX_SEQNO */
#define MEMPTRS_OFF_ACTIVE_IB      11U /* BR submission sequence between prologue and epilogue */
C_ASSERT(MEMPTRS_OFF_ACTIVE_IB < MEMPTRS_RING_DW);
C_ASSERT(A740_PREEMPT_RECORD_SIZE <= A740_PREEMPT_REC_STRIDE);
C_ASSERT(A740_PREEMPT_RECORD_SIZE % PAGE_SIZE == 0u);
#define MEMPTRS_RING(r)            ((r) * MEMPTRS_RING_DW)

/* Hardware globals guarded by g_HwLock (lock order: g_HwLock -> g_DcvsLock -> g_TlbLock) */
static KMUTEX g_HwLock;
static KMUTEX g_DcvsLock; /* Dedicated GMU HFI DCVS/thermal mutex (mainline msm_gpu_devfreq df->lock) */
static KMUTEX g_TlbLock;
static volatile BOOLEAN g_HwReady = FALSE;
static volatile BOOLEAN g_HwWedged = FALSE;
static volatile LONG g_HwStopping = 1;
static volatile LONG g_AdapterD3 = 0;
static BOOLEAN g_RestartAfterD3;
static NTSTATUS g_BootFailure;
static ULONG g_D3Collapses, g_D3Resumes;
static volatile LONG g_D3LastError;
static BOOLEAN g_ResumeNoDisk = FALSE;
static volatile LONG g_RuntimeOnline;

typedef enum _A740_FW_KIND {
    A740_FW_GMU = 0,
    A740_FW_SQE = 1,
    A740_FW_ZAP = 2,
    A740_FW_COUNT = 3
} A740_FW_KIND;

typedef struct _A740_FW_CACHE {
    PUCHAR Data;
    ULONG  Len;
} A740_FW_CACHE;

static A740_FW_CACHE g_FwCache[A740_FW_COUNT];
static volatile LONG g_RuntimeUsers;
static volatile LONG g_RbbmClosing;
static LONG g_KeepaliveRef;
static BOOLEAN g_Cb0Active = FALSE;
static BOOLEAN g_Cb2Active = FALSE;
static BOOLEAN g_OobHeld = FALSE;
static A740_ZAP_STATE g_ZapState = A740_ZAP_OFF;
static BOOLEAN g_CpHalted = FALSE;
static BOOLEAN g_Cb0SafeFree = TRUE;
static BOOLEAN g_SplitPagetables = TRUE;
static volatile LONG g_QueueGeneration;
static ULONG g_ActiveRings = 1u; /* 4 when split TTBR1 + preempt records active, else 1 */
/* Changed only while CP and its IRQ source are offline. Preserve a
 * downgrade through TDR and sleep for the lifetime of this driver. */
#ifdef ADRENO_TARGET_UKE
static A740_SWITCH_MODE g_SwitchMode = A740_SWITCH_BIN;
#else
static A740_SWITCH_MODE g_SwitchMode = A740_SWITCH_RING;
#endif
static BOOLEAN g_DisableHw3D = FALSE;

VOID HwSetDisableHw3D(BOOLEAN Disable) { g_DisableHw3D = Disable; }
BOOLEAN HwIsDisableHw3D(VOID) { return g_DisableHw3D; }
static ULONGLONG g_KernVaBase = A740_TTBR1_BASE;
static ULONGLONG g_ActiveTtbr0Pa = 0ULL;
static USHORT g_ActiveAsid = 0u;
static ULONG g_FaultCount = 0;
static volatile LONG g_SuspendCount = 0;
static A740_FAULT_INFO g_LastFaultInfo;
static ULONG g_RingWptr[A740_NR_RINGS];
static ULONGLONG g_RingIova[A740_NR_RINGS];
static BOOLEAN g_RingRestoreWptr[A740_NR_RINGS];
static ULONG g_RingSubmittedFence[A740_NR_RINGS];
static ULONGLONG g_RingTtbr0Pa[A740_NR_RINGS];
static USHORT g_RingAsid[A740_NR_RINGS];
static ULONG g_RingCtxSeqno[A740_NR_RINGS];
#define A740_FENCE_RING_MASK 4095u
static DECLSPEC_ALIGN(8) volatile LONG64 g_FenceRingTab[A740_FENCE_RING_MASK + 1u];
static ULONG g_RingContextGen[A740_NR_RINGS];
static ULONG g_RingEntryRptr, g_RingEntryDone, g_RingEntryDwords;
static ULONG g_CurRing = A740_NO_RING;
static volatile LONG g_PreemptState = A740_PREEMPT_NONE;
static volatile LONG g_PreemptRecoveryPending;
static volatile LONGLONG g_PreemptDeadlineQpc;
static struct {
    ULONG Gen;
    ULONG Src;
    ULONG Dst;
    ULONG RecWptr;
    ULONG EntryIb;
    ULONG EntryRemaining;
    BOOLEAN StopRepairTried;
    ULONG IdleRing;
    ULONG IdleWptr;
    LONGLONG IdleSince;
    LONGLONG Started;
    LONGLONG Ring0Queued;
    A740_RING_WAITS Ring0Waits;
} g_Preempt;
static LONGLONG g_QpcFrequency;
#define A740_PREEMPT_IDLE_TIMEOUT_MS 20u
#define A740_PREEMPT_BUSY_TIMEOUT_MS 500u

typedef enum {
    A740_TRACE_TRIGGER, A740_TRACE_READBACK, A740_TRACE_CP_SW, A740_TRACE_POLL,
    A740_TRACE_COMPLETE, A740_TRACE_TIMEOUT, A740_TRACE_SUBMIT_WPTR,
    A740_TRACE_RESTORE_WPTR, A740_TRACE_IDLE_WPTR, A740_TRACE_OWNERSHIP,
    A740_TRACE_YIELD_REARM
} A740_TRACE_SOURCE;

typedef struct {
    LONGLONG Qpc;
    ULONGLONG Base;
    ULONG Gen, Src, Dst, Event, Cntl, Owner, RecWptr, Ring, Wptr, Result;
    ULONG CntlBefore, Stable;
} A740_PREEMPT_TRACE;

#define A740_PREEMPT_TRACE_COUNT 32u
static A740_PREEMPT_TRACE g_PreemptTrace[A740_PREEMPT_TRACE_COUNT];
static ULONG g_PreemptTraceNext, g_PreemptTraceCount;
static volatile LONG g_PreemptCount = 0;
static volatile LONG g_PreemptFaults = 0;
static volatile LONG g_ErrIrqCount = 0;
static volatile ULONG g_PendingErrStatus = 0u;
static ULONG g_NextFence = 3;
static volatile LONG g_LastSubmittedFence = 0;

static volatile UCHAR * g_CmdDb = NULL;
static volatile UCHAR * g_Rsc = NULL;
static volatile UCHAR * g_Gcc = NULL;
static volatile UCHAR * g_Gpucc = NULL;
static volatile UCHAR * g_CxMisc = NULL;
static volatile UCHAR * g_Rscc = NULL;
static volatile UCHAR * g_Pdc = NULL;
static volatile UCHAR * g_Smmu = NULL;
static volatile UCHAR * g_Gmu = NULL;
static volatile UCHAR * g_Kgsl = NULL;
static volatile UCHAR * g_Tsens2 = NULL;
static volatile UCHAR * g_Gicd = NULL;
static volatile UCHAR * g_Llcc0 = NULL;
static volatile UCHAR * g_LlccBanks[SM7675_LLCC_MAX_BANKS] = { NULL, NULL, NULL, NULL };
static volatile UCHAR * g_LlccBcast = NULL;
static volatile UCHAR * g_LlccBcastAnd = NULL;
static BOOLEAN          g_LlccGpuActive = FALSE;
static BOOLEAN          g_LlccHtwActive = FALSE;

/* Persistent zero-filled 4 KiB PRR page (< 36-bit PA) for sparse NULL / unbacked tiles */
static PVOID            g_PrrPageVa = NULL;
static ULONGLONG        g_PrrPagePa = 0ULL;
static BOOLEAN          g_PrrHwActive = FALSE;

/* System GPU pools (<64 GB MmNonCached) */
static PVOID             g_GmuPoolVa = NULL;
static ULONGLONG         g_GmuPoolPa = 0;
static volatile ULONG *  g_SysPoolVa = NULL; /* 36 pages: 4x8 rings + memptrs + pwrup + scratch + postamble */
static ULONGLONG         g_SysPoolPa = 0;
static PVOID             g_SqePoolVa = NULL; /* 19 pages */
static ULONGLONG         g_SqePoolPa = 0;
static volatile ULONG *  g_RingVa[A740_NR_RINGS];
static volatile ULONG *  g_MemptrsVa = NULL;
static volatile ULONG *  g_PwrupVa = NULL;
static volatile ULONG *  g_PostambleVa = NULL;
static ULONG             g_PostambleLen = 0u;
static volatile ULONG *  g_HfiVa = NULL;
static A740_CP_SMMU_INFO *g_PreemptSmmuVa = NULL;
static ULONGLONG         g_PreemptSmmuPa = 0;
static PMDL              g_PreemptRecMdl[A740_NR_RINGS];
static A740_PREEMPT_RECORD *g_PreemptRecVa[A740_NR_RINGS];
static A740_SCHED_STATE  g_Sched;
static ULONG             g_HfiSeq = 8u;
static BOOLEAN           g_IfpcEnabled = FALSE;
static volatile LONG     g_CurrentFState = 0;
static volatile LONGLONG g_CurrentFreqHz = (LONGLONG)A740_MAX_FREQ_HZ;
#ifdef ADRENO_TARGET_UKE
static volatile LONG     g_DcvsOppIdx;
#endif
typedef struct _A740_FENCE_WAITER {
    LIST_ENTRY Link;
    KEVENT     Event;
    ULONG      TargetFence;
} A740_FENCE_WAITER;

static KSPIN_LOCK        g_FenceWaiterLock;
static LIST_ENTRY        g_FenceWaiterList;
static BOOLEAN           g_FenceEventInit = FALSE;
static KEVENT            g_DcvsStopEvent;
static KEVENT            g_DcvsWakeEvent;
static KDPC              g_DcvsWakeDpc;
static volatile LONG     g_DcvsSubmits = 0;
static volatile LONG     g_DcvsWakeBoostPending = 0;
static BOOLEAN           g_DcvsStopInit = FALSE;
static PETHREAD          g_DcvsThread = NULL;
static volatile LONG     g_IrqCount = 0;
static volatile LONG     g_IsrEntries = 0;
static volatile LONG     g_OuterIsrEntries, g_IsrReadyRejects, g_IsrOfflineHandled;
static volatile LONG     g_IsrZeroStatus, g_IsrInvalidStatus, g_IsrCpSw, g_IsrDrainExhaust;
static volatile LONG     g_SyncFailures;
static volatile LONG     g_LastIsrCpu;
static volatile LONGLONG g_LastIsrQpc;
static volatile LONG     g_FenceIrqCount = 0;
static volatile LONG     g_FenceWaiters = 0;
static volatile LONG     g_FenceIrqArmed = 0;
static volatile LONG     g_FenceIrqArmCount = 0;
static ULONG g_LastCheckedIrqCount;
static ULONG g_LastPendingIrqBits;
static LONGLONG g_PendingIrqQpc;
static ULONG g_IrqStallReports;
static volatile ULONG    g_LastRbbmFault = 0;

typedef struct {
    ULONG Status, Mask, Enabled, Pending, Active, Ctlr, Group, Priority, Config;
    ULONGLONG Router;
} A740_IRQ_SAMPLE;

typedef struct {
    BOOLEAN Valid;
    ULONG Seq, Entries, Irqs, LastCpu;
    LONGLONG Qpc, LastIsrQpc;
    A740_IRQ_SAMPLE Before, After;
} A740_IRQ_STALL;
static A740_IRQ_STALL g_FirstIrqStall;
static A740_IRQ_SAMPLE g_PendingIrqSample;

#ifdef ADRENO_TARGET_UKE
#define GMU_POOL_PAGES     UKE_GMU_POOL_PAGES
#else
#define GMU_POOL_PAGES     89u
#endif
#define SYS_POOL_PAGES     36u /* 32 (4 rings) + 1 memptrs + 1 pwrup + 1 scratch + 1 postamble */
#define SQE_POOL_PAGES     19u
#define PREEMPT_SMMU_PAGES A740_NR_RINGS
#define PREEMPT_REC_PAGES  (A740_PREEMPT_RECORD_SIZE / PAGE_SIZE) /* 1048 pages (4192 KiB) per ring */

/* Dynamic 3-level 4 KiB page tables for CB0:
 * - TTBR1 (Kernel global SQE/RING/MEMPTRS/PWRUP/SCRATCH/PREEMPT): 1 L1 + 1 L2 + 1 L3 = 12 KiB
 * - TTBR0 (Per-process isolated A740_AS): up to 64 GiB private VA per process, lazily allocated */
#define CB0_L1_SLOTS     64u
#define A740_AS_L1_SLOTS 64u

typedef struct _A740_L2_TABLE {
    volatile ULONGLONG *Va;
    ULONGLONG           Pa;
    volatile ULONGLONG *L3Va[512];
    ULONGLONG           L3Pa[512];
} A740_L2_TABLE;

/* Reusable GPU VA interval allocator */
typedef struct _VA_NODE {
    struct _VA_NODE *Next;
    ULONGLONG        Start;
    ULONGLONG        End;
} VA_NODE;

struct _A740_AS {
    volatile LONG        Refs;
    USHORT               Asid;
    BOOLEAN              OwnsAsid;
    UCHAR                Reserved0;
    ULONG                CtxSeqno;
    volatile ULONG       LastSubmitFence;
    ULONG                LastRingFence[A740_NR_RINGS];
    ULONG                SubmitEpoch;
    A740_AS              *RetiredNext;
    PVOID                ProcessTag;
    KMUTEX               Lock;
    volatile ULONGLONG  *L1Va;
    ULONGLONG            L1Pa;
    A740_L2_TABLE       *L2[A740_AS_L1_SLOTS];
    VA_NODE             *VaFreeHead;
    ULONGLONG            MappedBytes;
    ULONGLONG            VaEnd;
};

/* Unified 16-bit SMMU CB0 ASID allocator: prefers 16..255 (primary pool) and overflows into 256..1279 */
C_ASSERT(A740_ASID_PREEMPT_TEST > A740_ASID_GMU_CB2 &&
         A740_ASID_PREEMPT_TEST < A740_ASID_MIN);
#define A740_EXT_ASID_BASE  256u
#define A740_EXT_ASID_WORDS 16u /* 1024 extended 16-bit ASIDs (256..1279) */
static A740_ASID_POOL g_HwAsidPool;
static ULONGLONG      g_HwExtAsidBitmap[A740_EXT_ASID_WORDS];
static KSPIN_LOCK     g_HwAsidLock;
static BOOLEAN        g_HwAsidPoolInit = FALSE;
static volatile LONG  g_HwNextCtxSeqno = 0;

/* Kernel TTBR1 global page tables (SQE/RING/MEMPTRS/PWRUP/SCRATCH/PREEMPT at A740_TTBR1_BASE) */
static volatile ULONGLONG *g_Cb0KernL1Va = NULL;
static ULONGLONG           g_Cb0KernL1Pa = 0;
static A740_L2_TABLE      *g_Cb0KernL2 = NULL;

/* Default kernel/fallback TTBR0 address space (ASID 1) */
static A740_AS            *g_DefaultAs = NULL;
static KSPIN_LOCK g_RetiredAsLock;
static A740_AS *g_RetiredAs;
static volatile LONG g_RetiredAsCount;
static ULONG g_QuiescedHwEpoch;
static volatile ULONG g_HwEpoch;

static BOOLEAN HwKeepaliveVote(BOOLEAN On);
static NTSTATUS HwSynchronizeRuntime(PKSYNCHRONIZE_ROUTINE Routine, PVOID Context);

/* MMIO & timing helpers */
static __inline VOID DmbSy(VOID) { __dmb(_ARM64_BARRIER_SY); }
static __inline VOID DsbSy(VOID) { __dsb(_ARM64_BARRIER_SY); }

static __inline ULONG R32(volatile UCHAR * base, ULONG off)
{
    DmbSy();
    ULONG v = READ_REGISTER_ULONG((volatile ULONG *)(base + off));
    DmbSy();
    return v;
}

static __inline VOID W32(volatile UCHAR * base, ULONG off, ULONG v)
{
    DmbSy();
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), v);
    DmbSy();
}

static __inline ULONGLONG R64(volatile UCHAR * base, ULONG off)
{
    DmbSy();
    ULONGLONG v = READ_REGISTER_ULONG64((volatile ULONG64 *)(base + off));
    DmbSy();
    return v;
}

static __inline VOID W64(volatile UCHAR * base, ULONG off, ULONGLONG v)
{
    DmbSy();
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(base + off), v);
    DmbSy();
}

static __inline ULONG KgslR32(ULONG dw) { return R32(g_Kgsl, dw * 4u); }
static __inline VOID  KgslW32(ULONG dw, ULONG v) { W32(g_Kgsl, dw * 4u, v); }
static uint32_t HwReadKgslReg(void *Context, uint32_t Reg)
{
    UNREFERENCED_PARAMETER(Context);
    return KgslR32(Reg);
}

static VOID HwWriteKgslReg(void *Context, uint32_t Reg, uint32_t Value)
{
    UNREFERENCED_PARAMETER(Context);
    KgslW32(Reg, Value);
}

static VOID HwKgslBarrier(void *Context)
{
    UNREFERENCED_PARAMETER(Context);
    DsbSy();
}

static BOOLEAN HwMaskRbbmIrqs(VOID)
{
    return A740MaskAndClearRbbm(HwReadKgslReg, HwWriteKgslReg, HwKgslBarrier, NULL) == 0u;
}

static BOOLEAN HwEnterRuntime(VOID)
{
    InterlockedIncrement(&g_RuntimeUsers);
    if (InterlockedCompareExchange(&g_RuntimeOnline, 0, 0) != 0) {
        return TRUE;
    }
    InterlockedDecrement(&g_RuntimeUsers);
    return FALSE;
}

static VOID HwLeaveRuntime(VOID)
{
    InterlockedDecrement(&g_RuntimeUsers);
}
static __inline ULONG GmuDwR32Base(volatile UCHAR *gmu, ULONG dw) { return R32(gmu, (dw - 0x1A800u) * 4u); }
static __inline ULONG GmuDwR32(ULONG dw) { return GmuDwR32Base(g_Gmu, dw); }
static __inline VOID  GmuDwW32(ULONG dw, ULONG v) { W32(g_Gmu, (dw - 0x1A800u) * 4u, v); }

static VOID SleepMs(ULONG ms)
{
    LARGE_INTEGER li;
    if (ms == 0) return;
    li.QuadPart = -((LONGLONG)ms * 10000LL);
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

static VOID StallUs(ULONG us)
{
    while (us > 1000u) {
        KeStallExecutionProcessor(1000u);
        us -= 1000u;
    }
    if (us > 0u) {
        KeStallExecutionProcessor(us);
    }
}

static volatile UCHAR * MapIo(ULONGLONG pa, SIZE_T sz)
{
    PHYSICAL_ADDRESS a;
    a.QuadPart = (LONGLONG)pa;
    return (volatile UCHAR *)MmMapIoSpaceEx(a, sz, PAGE_READWRITE | PAGE_NOCACHE);
}

static VOID UnmapIo(volatile UCHAR **p, SIZE_T sz)
{
    if (*p != NULL) {
        MmUnmapIoSpace((PVOID)*p, sz);
        *p = NULL;
    }
}

static PVOID AllocContig36(SIZE_T bytes, PULONGLONG paOut)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID va;
    ULONGLONG pa;

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    va = MmAllocateContiguousMemorySpecifyCache(bytes, lo, hi, bound, MmNonCached);
    if (va == NULL) {
        return NULL;
    }
    pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    if ((pa & (PAGE_SIZE - 1)) != 0 || pa + bytes > (1ULL << 36)) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmNonCached);
        return NULL;
    }
    RtlZeroMemory(va, bytes);
    *paOut = pa;
    return va;
}

/* Coherent WBWA cached <36-bit page-table allocator for SM8550 SMMU CB0 (TCR=0xB5193519 ISH WBWA).
 * Eliminates uncached DRAM page-table writes during BO map/unmap & VM_BIND; callers issue DmbSy()
 * before publishing PTEs or issuing TLBI. */
static PVOID AllocContig36Cached(SIZE_T bytes, PULONGLONG paOut)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID va;
    ULONGLONG pa;

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    va = MmAllocateContiguousMemorySpecifyCache(bytes, lo, hi, bound, MmCached);
    if (va == NULL) {
        return NULL;
    }
    pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    if ((pa & (PAGE_SIZE - 1)) != 0 || pa + bytes > (1ULL << 36)) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmCached);
        return NULL;
    }
    RtlZeroMemory(va, bytes);
    *paOut = pa;
    return va;
}

static VOID FreeContig36Cached(PVOID va, SIZE_T bytes)
{
    if (va != NULL) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmCached);
    }
}

/* PM4 helpers */
static ULONG Pm4Parity(ULONG v)
{
    return (0x9669u >> (0xFu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^
            (v >> 16) ^ (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static ULONG Pm4Type4(ULONG reg, ULONG cnt)
{
    return 0x40000000u | (cnt & 0x7Fu) | (Pm4Parity(cnt) << 7) |
           ((reg & 0x3FFFFu) << 8) | (Pm4Parity(reg) << 27);
}

static ULONG Pm4Type7(ULONG op, ULONG cnt)
{
    return 0x70000000u | (cnt & 0x7FFFu) | (Pm4Parity(cnt) << 15) |
           ((op & 0x7Fu) << 16) | (Pm4Parity(op) << 23);
}

#ifdef ADRENO_TARGET_UKE
/* Written once by DriverEntry before the WDDM callbacks are registered. */
static ULONG g_SmcSkipFid1;
static ULONG g_SmcSkipFid2;

VOID HwSetSmcSkip(ULONG Fid1, ULONG Fid2)
{
    g_SmcSkipFid1 = A740ScmSkipAllowed(Fid1) ? Fid1 : 0u;
    g_SmcSkipFid2 = A740ScmSkipAllowed(Fid2) ? Fid2 : 0u;
    if (Fid1 != g_SmcSkipFid1) {
        LogPrint("DriverEntry: warning: ignoring unsupported SmcSkipFid=0x%08x\n", Fid1);
    }
    if (Fid2 != g_SmcSkipFid2) {
        LogPrint("DriverEntry: warning: ignoring unsupported SmcSkipFid2=0x%08x\n", Fid2);
    }
}
#endif

/* WPSS and ZAP use the same PAS backend on SM7675. The event is
 * auto-reset and lives only while a loader holds or waits for a handle. */
#ifdef ADRENO_TARGET_UKE
typedef struct {
    PKEVENT Ready;
    HANDLE Handle;
} A732_PAS_LOCK;

static BOOLEAN A732EnterPas(A732_PAS_LOCK *lock, ULONG function)
{
    UNICODE_STRING path;
    LARGE_INTEGER limit;
    RtlInitUnicodeString(&path, L"\\KernelObjects\\UkePasImage");
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    lock->Ready = IoCreateSynchronizationEvent(&path, &lock->Handle);
    if (!lock->Ready) return FALSE;
    limit.QuadPart = -2000LL * 10000LL;
    ULONGLONG counter;
    ULONGLONG begin = KeQueryInterruptTimePrecise(&counter);
    NTSTATUS status = KeWaitForSingleObject(lock->Ready, Executive, KernelMode, FALSE, &limit);
    if (status != STATUS_SUCCESS) {
        ZwClose(lock->Handle);
        LogPrint("hw: ZAP PAS wait failed 0x%08x\n", status);
        return FALSE;
    }
    LogPrint("hw: SCM %x acquired in %llu us\n", function, (KeQueryInterruptTimePrecise(&counter) - begin) / 10u);
    return TRUE;
}

static VOID A732LeavePas(A732_PAS_LOCK *lock)
{
    KeSetEvent(lock->Ready, IO_NO_INCREMENT, FALSE);
    ZwClose(lock->Handle);
}
#endif

/* SCM call with EBUSY/interrupted retry */
static BOOLEAN ScmCall64(ULONGLONG fid, ULONGLONG arginfo,
                         ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
                         PULONGLONG r0Out, PULONGLONG r1Out)
{
    ULONGLONG regs[8];
    ULONG busy = 0;
#ifdef ADRENO_TARGET_UKE
    ULONG wakeAcks = 0;
#endif

    regs[0] = fid; regs[1] = arginfo; regs[2] = a0; regs[3] = a1;
    regs[4] = a2;  regs[5] = a3;      regs[6] = 0;  regs[7] = 0;
    for (ULONG tries = 0; tries < 10000u; tries++) {
        A740SmcCall(regs);
        if (regs[0] == 1ULL) {
            /* Resume this invocation with the returned x6 session cookie. */
            regs[1] = arginfo; regs[2] = a0; regs[3] = a1;
            regs[4] = a2; regs[5] = a3; regs[7] = 0;
            continue;
        }
#ifdef ADRENO_TARGET_UKE
        if (A740PasWakeAck(regs, wakeAcks)) {
            ++wakeAcks;
            LogPrint("hw: SCM %llx WAITQ_WAKE acknowledged\n", fid);
            fid = regs[0];
            arginfo = regs[1];
            a0 = regs[2];
            a1 = a2 = a3 = 0;
            continue;
        }
#endif
        if (regs[0] == (ULONGLONG)(LONGLONG)-12 && busy < 20u) {
            busy++;
            SleepMs(30u);
            regs[0] = fid; regs[1] = arginfo; regs[2] = a0; regs[3] = a1;
            regs[4] = a2;  regs[5] = a3;      regs[6] = 0;  regs[7] = 0;
            continue;
        }
#ifdef ADRENO_TARGET_UKE
        if (wakeAcks && (LONGLONG)regs[0] == -12) {
            /* ACK never completed. The secure transaction is still pending. */
            LogPrint("hw: WAITQ_ACK busy limit reached\n");
            if (r0Out) *r0Out = regs[0];
            if (r1Out) *r1Out = regs[1];
            return FALSE;
        }
#endif
        if (r0Out) *r0Out = regs[0];
        if (r1Out) *r1Out = regs[1];
        return TRUE;
    }
    if (r0Out) *r0Out = regs[0];
    if (r1Out) *r1Out = regs[1];
    return FALSE;
}

/* Firmware file reader */
static BOOLEAN ReadFwPair(PCWSTR p1, PCWSTR p2, PUCHAR buf, ULONG cap, PULONG outLen)
{
    PCWSTR paths[2] = { p1, p2 };
    for (ULONG idx = 0; idx < 2; idx++) {
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        IO_STATUS_BLOCK iosb;
        HANDLE hf = NULL;
        ULONG total = 0;
        LARGE_INTEGER off;

        RtlInitUnicodeString(&u, paths[idx]);
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        if (!NT_SUCCESS(ZwCreateFile(&hf, FILE_GENERIC_READ, &oa, &iosb, NULL,
                                     FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                     FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
            continue;
        }
        off.QuadPart = 0;
        while (total < cap) {
            NTSTATUS st = ZwReadFile(hf, NULL, NULL, NULL, &iosb,
                                     buf + total, cap - total, &off, NULL);
            if (st == STATUS_END_OF_FILE || iosb.Information == 0) break;
            if (!NT_SUCCESS(st)) {
                total = 0;
                break;
            }
            total += (ULONG)iosb.Information;
            off.QuadPart = (LONGLONG)total;
        }
        ZwClose(hf);
        if (total >= 16u) {
            *outLen = total;
            return TRUE;
        }
    }
    return FALSE;
}

static VOID HwFwCacheStoreLocked(A740_FW_KIND Kind, const UCHAR *Data, ULONG Len)
{
    if (Kind >= A740_FW_COUNT || Data == NULL || Len < 16u) {
        return;
    }
    if (g_FwCache[Kind].Data != NULL && g_FwCache[Kind].Len == Len) {
        RtlCopyMemory(g_FwCache[Kind].Data, Data, Len);
        return;
    }
    PUCHAR copy = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, Len, A740_POOL_TAG);
    if (copy == NULL) {
        return;
    }
    RtlCopyMemory(copy, Data, Len);
    if (g_FwCache[Kind].Data != NULL) {
        ExFreePoolWithTag(g_FwCache[Kind].Data, A740_POOL_TAG);
    }
    g_FwCache[Kind].Data = copy;
    g_FwCache[Kind].Len = Len;
}

static VOID HwFreeFirmwareCacheLocked(VOID)
{
    for (ULONG i = 0u; i < (ULONG)A740_FW_COUNT; i++) {
        if (g_FwCache[i].Data != NULL) {
            ExFreePoolWithTag(g_FwCache[i].Data, A740_POOL_TAG);
            g_FwCache[i].Data = NULL;
            g_FwCache[i].Len = 0u;
        }
    }
}

static BOOLEAN HwLoadFwCachedLocked(A740_FW_KIND Kind, PCWSTR p1, PCWSTR p2,
                                    PUCHAR buf, ULONG cap, PULONG outLen, BOOLEAN AllowDisk)
{
    if (Kind < A740_FW_COUNT && g_FwCache[Kind].Data != NULL &&
        g_FwCache[Kind].Len >= 16u && g_FwCache[Kind].Len <= cap) {
        RtlCopyMemory(buf, g_FwCache[Kind].Data, g_FwCache[Kind].Len);
        *outLen = g_FwCache[Kind].Len;
        return TRUE;
    }
    if (!AllowDisk) {
        LogPrint("hw: firmware cache miss kind=%u during S4 resume (disk I/O blocked)\n", (ULONG)Kind);
        return FALSE;
    }
    if (!ReadFwPair(p1, p2, buf, cap, outLen)) {
        return FALSE;
    }
    HwFwCacheStoreLocked(Kind, buf, *outLen);
    return TRUE;
}

static __inline USHORT Le16(const UCHAR *p) { return (USHORT)(p[0] | ((USHORT)p[1] << 8)); }
static __inline ULONG  Le32(const UCHAR *p)
{
    return (ULONG)p[0] | ((ULONG)p[1] << 8) | ((ULONG)p[2] << 16) | ((ULONG)p[3] << 24);
}

/* CMD_DB & RPMh helpers */
#ifndef ADRENO_TARGET_UKE
typedef struct _CMD_DB_ARC {
    ULONG  Addr;
    USHORT Vlvls[16];
    ULONG  NumVlvls;
} CMD_DB_ARC;

static BOOLEAN CmdDbLookupArc(PCSTR name, CMD_DB_ARC *out)
{
    RtlZeroMemory(out, sizeof(*out));
    if (g_CmdDb == NULL || g_CmdDb[4] != 0xDB || g_CmdDb[5] != 0x30 ||
        g_CmdDb[6] != 0x03 || g_CmdDb[7] != 0x0C) {
        return FALSE;
    }
    SIZE_T nlen = strlen(name);
    if (nlen > 8) nlen = 8;
    for (ULONG i = 0; i < 8u; i++) {
        const volatile UCHAR *r = g_CmdDb + 8u + 16u * i;
        USHORT slv = *(const volatile USHORT *)(r + 0);
        USHORT hOff = *(const volatile USHORT *)(r + 2);
        USHORT dOff = *(const volatile USHORT *)(r + 4);
        USHORT cnt = *(const volatile USHORT *)(r + 6);
        if (slv == 0) break;
        if (144u + hOff + 24u * cnt > SZ_CMD_DB) continue;
        const volatile UCHAR *e = g_CmdDb + 144u + hOff;
        for (ULONG j = 0; j < cnt; j++, e += 24u) {
            BOOLEAN m = TRUE;
            for (ULONG k = 0; k < 8u; k++) {
                UCHAR c = (k < nlen) ? (UCHAR)name[k] : 0;
                if (e[k] != c) { m = FALSE; break; }
            }
            if (m) {
                out->Addr = *(const volatile ULONG *)(e + 16);
                USHORT alen = *(const volatile USHORT *)(e + 20);
                USHORT aoff = *(const volatile USHORT *)(e + 22);
                ULONG absOff = 144u + dOff + aoff;
                if (alen >= 2 && absOff + alen <= SZ_CMD_DB) {
                    ULONG max16 = alen >> 1;
                    const volatile USHORT *aux = (const volatile USHORT *)(g_CmdDb + absOff);
                    if (max16 > 16) max16 = 16;
                    for (ULONG idx = 0; idx < max16; idx++) {
                        out->Vlvls[idx] = aux[idx];
                        if (idx > 0 && out->Vlvls[idx - 1] != 0 && aux[idx] == 0) break;
                        out->NumVlvls = idx + 1;
                    }
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

typedef struct {
    ULONG  Addr;
    ULONG  Unit;
    USHORT Width;
    UCHAR  Vcd;
} CMD_DB_BCM;

/* Mainline drivers/soc/qcom/cmd-db.c + a6xx_gmu.c struct bcm_db lookup */
static BOOLEAN CmdDbLookupBcm(PCSTR name, CMD_DB_BCM *out)
{
    RtlZeroMemory(out, sizeof(*out));
    if (g_CmdDb == NULL || g_CmdDb[4] != 0xDB || g_CmdDb[5] != 0x30 ||
        g_CmdDb[6] != 0x03 || g_CmdDb[7] != 0x0C) {
        return FALSE;
    }
    SIZE_T nlen = strlen(name);
    if (nlen > 8) nlen = 8;
    for (ULONG i = 0; i < 8u; i++) {
        const volatile UCHAR *r = g_CmdDb + 8u + 16u * i;
        USHORT slv = *(const volatile USHORT *)(r + 0);
        USHORT hOff = *(const volatile USHORT *)(r + 2);
        USHORT dOff = *(const volatile USHORT *)(r + 4);
        USHORT cnt = *(const volatile USHORT *)(r + 6);
        if (slv == 0) break;
        if (144u + hOff + 24u * cnt > SZ_CMD_DB) continue;
        const volatile UCHAR *e = g_CmdDb + 144u + hOff;
        for (ULONG j = 0; j < cnt; j++, e += 24u) {
            BOOLEAN m = TRUE;
            for (ULONG k = 0; k < 8u; k++) {
                UCHAR c = (k < nlen) ? (UCHAR)name[k] : 0;
                if (e[k] != c) { m = FALSE; break; }
            }
            if (m) {
                out->Addr = *(const volatile ULONG *)(e + 16);
                USHORT alen = *(const volatile USHORT *)(e + 20);
                USHORT aoff = *(const volatile USHORT *)(e + 22);
                ULONG absOff = 144u + dOff + aoff;
                if (alen >= 8u && absOff + 8u <= SZ_CMD_DB) {
                    const volatile UCHAR *aux = g_CmdDb + absOff;
                    out->Unit  = *(const volatile ULONG *)(aux + 0);
                    out->Width = *(const volatile USHORT *)(aux + 4);
                    out->Vcd   = *(const volatile UCHAR *)(aux + 6);
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

static ULONG FindArcIdx(const CMD_DB_ARC *arc, USHORT minVlvl)
{
    for (ULONG i = 0; i < arc->NumVlvls; i++) {
        if (arc->Vlvls[i] >= minVlvl) return i;
    }
    for (LONG i = (LONG)arc->NumVlvls - 1; i >= 0; i--) {
        if (arc->Vlvls[i] != 0) return (ULONG)i;
    }
    return 0;
}

#else
/* Arbitrated RPMh client interface to uke-soc-arb.sys (ABI v1) so Adreno732 never races
 * uke-soc-arb on shared APPS RSC drv-2 (0x17A20000) TCS0/IRQ registers. */
#define A740_UKE_ARB_IF_VERSION 1u

typedef UINT32 A740_UKE_ARB_CLIENT;
typedef NTSTATUS (*PFN_A740_UKE_ARB_REGISTER_CLIENT)(
    PVOID Context, const GUID *ClientGuid, const char *ClientName,
    UINT32 RequestedVersion, A740_UKE_ARB_CLIENT *OutClient);
typedef NTSTATUS (*PFN_A740_UKE_ARB_UNREGISTER_CLIENT)(
    PVOID Context, A740_UKE_ARB_CLIENT Client, BOOLEAN DmaConfirmedStopped);
typedef NTSTATUS (*PFN_A740_UKE_ARB_VOTE_ARC)(
    PVOID Context, A740_UKE_ARB_CLIENT Client, const char *ArcName, UINT32 MinVlvl);

typedef struct _A740_UKE_ARB_INTERFACE {
    INTERFACE                         InterfaceHeader;
    PFN_A740_UKE_ARB_REGISTER_CLIENT  RegisterClient;
    PFN_A740_UKE_ARB_UNREGISTER_CLIENT UnregisterClient;
    PVOID                             VoteVrm;
    PFN_A740_UKE_ARB_VOTE_ARC         VoteArc;
    PVOID                             VoteBcm;
    PVOID                             CmdDbLookup;
    PVOID                             VoteVrmByAddr;
    PVOID                             VoteArcHlvlByAddr;
    PVOID                             VoteBcmByAddr;
    PVOID                             SmmuAcquire;
    PVOID                             SmmuBindExtraSid;
    PVOID                             SmmuRelease;
    PVOID                             SmmuTlbiSync;
    PVOID                             ClkVote;
    PVOID                             QmpSend;
    PVOID                             Tcsr3Lock;
    PVOID                             Tcsr3Unlock;
    PVOID                             GetStats;
} A740_UKE_ARB_INTERFACE;
C_ASSERT(sizeof(A740_UKE_ARB_INTERFACE) == 176);

static const GUID kGuidUkeDevIfSocArb = {
    0x554B4501u, 0x534Fu, 0x4341u, { 0x52u, 0x42u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u }
};
static const GUID kGuidUkeSocArbIf = {
    0x554B4501u, 0x534Fu, 0x4341u, { 0x52u, 0x42u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u }
};
static const GUID kGuidUkeClientAdreno = {
    0x554B4503u, 0x4144u, 0x5245u, { 0x4Eu, 0x4Fu, 0x37u, 0x33u, 0x32u, 0x00u, 0x00u, 0x01u }
};
static const GUID kGuidUkeClientMdss = {
    0x554B4503u, 0x4144u, 0x5245u, { 0x4Eu, 0x4Fu, 0x37u, 0x33u, 0x32u, 0x00u, 0x00u, 0x02u }
};

typedef struct _A740_UKE_ARB_CLIENT_CTX {
    PFILE_OBJECT           FileObj;
    PDEVICE_OBJECT         TargetDev;
    A740_UKE_ARB_INTERFACE If;
    A740_UKE_ARB_CLIENT    Client;
    BOOLEAN                Connected;
    BOOLEAN                Gmxc;
    ULONG                  Votes;
    ULONG                  GccVotes;
    BOOLEAN                ConfigClock;
    BOOLEAN                CxRequested;
    BOOLEAN                CxAccessible;
} A740_UKE_ARB_CLIENT_CTX;

static A740_UKE_ARB_CLIENT_CTX g_UkeArb = { 0 };
static A740_UKE_ARB_CLIENT_CTX g_DispArb = { 0 };
static KMUTEX g_DispArbLock;
static volatile LONG g_DispArbLockInit = 0;
static volatile LONG g_DispArbWanted = 0;

static NTSTATUS UkeArbQueryInterface(PDEVICE_OBJECT TargetDev, A740_UKE_ARB_INTERFACE *OutIf)
{
    KEVENT ev;
    IO_STATUS_BLOCK iosb;
    PIRP irp;
    PIO_STACK_LOCATION sp;
    NTSTATUS st;

    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    RtlZeroMemory(&iosb, sizeof(iosb));
    irp = IoBuildSynchronousFsdRequest(IRP_MJ_PNP, TargetDev, NULL, 0u, NULL, &ev, &iosb);
    if (irp == NULL) return STATUS_INSUFFICIENT_RESOURCES;

    irp->IoStatus.Status = STATUS_NOT_SUPPORTED;
    sp = IoGetNextIrpStackLocation(irp);
    sp->MajorFunction = IRP_MJ_PNP;
    sp->MinorFunction = IRP_MN_QUERY_INTERFACE;
    sp->Parameters.QueryInterface.InterfaceType = &kGuidUkeSocArbIf;
    sp->Parameters.QueryInterface.Size = (USHORT)sizeof(*OutIf);
    sp->Parameters.QueryInterface.Version = (USHORT)A740_UKE_ARB_IF_VERSION;
    sp->Parameters.QueryInterface.Interface = (PINTERFACE)OutIf;
    sp->Parameters.QueryInterface.InterfaceSpecificData = NULL;

    st = IoCallDriver(TargetDev, irp);
    if (st == STATUS_PENDING) {
        (void)KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
        st = iosb.Status;
    }
    return st;
}

static NTSTATUS UkeArbDisconnectLocked(VOID)
{
    NTSTATUS status = STATUS_SUCCESS;
    if (!g_UkeArb.Connected) return status;
    if (g_UkeArb.If.UnregisterClient != NULL && g_UkeArb.Client != 0u) {
        status = g_UkeArb.If.UnregisterClient(g_UkeArb.If.InterfaceHeader.Context, g_UkeArb.Client, TRUE);
    }
    if (!NT_SUCCESS(status)) return status;
    if (g_UkeArb.If.InterfaceHeader.InterfaceDereference != NULL) {
        g_UkeArb.If.InterfaceHeader.InterfaceDereference(g_UkeArb.If.InterfaceHeader.Context);
    }
    if (g_UkeArb.FileObj != NULL) {
        ObDereferenceObject(g_UkeArb.FileObj);
    }
    RtlZeroMemory(&g_UkeArb, sizeof(g_UkeArb));
    return status;
}

static NTSTATUS UkeArbConnectLocked(ULONG MaxWaitMs)
{
    ULONG waited = 0u;
    if (g_UkeArb.Connected) return STATUS_SUCCESS;
    for (;;) {
        PZZWSTR symList = NULL;
        NTSTATUS st = IoGetDeviceInterfaces(&kGuidUkeDevIfSocArb, NULL, 0u, &symList);
        if (NT_SUCCESS(st) && symList != NULL && symList[0] != L'\0') {
            UNICODE_STRING symName;
            PFILE_OBJECT fileObj = NULL;
            PDEVICE_OBJECT targetDev = NULL;
            RtlInitUnicodeString(&symName, symList);
            st = IoGetDeviceObjectPointer(&symName, FILE_READ_DATA | FILE_WRITE_DATA, &fileObj, &targetDev);
            ExFreePool(symList);
            if (NT_SUCCESS(st)) {
                A740_UKE_ARB_INTERFACE arbIf;
                RtlZeroMemory(&arbIf, sizeof(arbIf));
                st = UkeArbQueryInterface(targetDev, &arbIf);
                if (NT_SUCCESS(st)) {
                    if (!arbIf.RegisterClient || !arbIf.UnregisterClient || !arbIf.VoteArc ||
                        !arbIf.InterfaceHeader.InterfaceDereference) {
                        if (arbIf.InterfaceHeader.InterfaceDereference)
                            arbIf.InterfaceHeader.InterfaceDereference(arbIf.InterfaceHeader.Context);
                        ObDereferenceObject(fileObj);
                        return STATUS_INVALID_DEVICE_REQUEST;
                    }
                    A740_UKE_ARB_CLIENT cid = 0u;
                    st = arbIf.RegisterClient(arbIf.InterfaceHeader.Context, &kGuidUkeClientAdreno,
                                              "Adreno732", A740_UKE_ARB_IF_VERSION, &cid);
                    if (NT_SUCCESS(st) && cid != 0u) {
                        g_UkeArb.FileObj = fileObj;
                        g_UkeArb.TargetDev = targetDev;
                        g_UkeArb.If = arbIf;
                        g_UkeArb.Client = cid;
                        g_UkeArb.Connected = TRUE;
                        return STATUS_SUCCESS;
                    }
                    if (NT_SUCCESS(st)) st = STATUS_INVALID_HANDLE;
                    arbIf.InterfaceHeader.InterfaceDereference(arbIf.InterfaceHeader.Context);
                }
                ObDereferenceObject(fileObj);
                if (st != STATUS_DEVICE_NOT_READY && waited >= MaxWaitMs) return st;
            }
        } else {
            if (symList != NULL) ExFreePool(symList);
            if (!NT_SUCCESS(st)) return st;
        }
        if (waited >= MaxWaitMs) return STATUS_DEVICE_NOT_READY;
        SleepMs(10u);
        waited += 10u;
    }
}

static NTSTATUS UkeArbVoteArcLocked(const char *ArcName, ULONG MinVlvl)
{
    NTSTATUS st = STATUS_DEVICE_NOT_READY;
    if (!g_UkeArb.Connected || g_UkeArb.If.VoteArc == NULL) return STATUS_DEVICE_NOT_READY;
    for (ULONG waited = 0u; waited <= 500u; waited += 10u) {
        st = g_UkeArb.If.VoteArc(g_UkeArb.If.InterfaceHeader.Context, g_UkeArb.Client, ArcName, MinVlvl);
        if (st != STATUS_DEVICE_NOT_READY) break;
        SleepMs(10u);
    }
    return st;
}

/* The client owns one vote per resource. Remember the spelling accepted
 * by this command DB, including on a partial bring-up. Never write a
 * shared RPMh TCS directly on Uke. */
static NTSTATUS UkeArbRailsLocked(BOOLEAN Enable)
{
    static const char *const names[] = { "mx.lvl", "cx.lvl", "mxc.lvl", "gfx.lvl" };
    static BOOLEAN gfxAbsentLogged; /* g_HwLock, survives client reconnects */
    NTSTATUS result = STATUS_SUCCESS;
    for (ULONG n = 0; n < RTL_NUMBER_OF(names); ++n) {
        ULONG i = Enable ? n : (ULONG)RTL_NUMBER_OF(names) - 1u - n;
        if (!Enable && !(g_UkeArb.Votes & (1u << i))) continue;
        PCSTR name = i == 2u && g_UkeArb.Gmxc ? "gmxc.lvl" : names[i];
        ULONG level = Enable ? (i == 3u ? 0xc0u : 0x100u) : 0u;
        NTSTATUS st = UkeArbVoteArcLocked(name, level);
        if (Enable && st == STATUS_OBJECT_NAME_NOT_FOUND) {
            if (i == 3u) {
                /* SM7675 can expose gfx.lvl only to the GMU's RPMh DRV.
                 * There is no APPS vote to record or release in D3. */
                if (!gfxAbsentLogged) {
                    LogPrint("hw: gfx.lvl absent from uke-soc-arb, GMU owns GX voltage\n");
                    gfxAbsentLogged = TRUE;
                }
                continue;
            }
            if (i == 2u && !g_UkeArb.Gmxc) {
                name = "gmxc.lvl";
                st = UkeArbVoteArcLocked(name, level);
                if (NT_SUCCESS(st)) g_UkeArb.Gmxc = TRUE;
            }
        }
        if (!NT_SUCCESS(st)) {
            LogPrint("hw: ARC %s=%x failed %08x\n", name, level, st);
            if (Enable) return st;
            if (NT_SUCCESS(result)) result = st;
        } else if (Enable) {
            g_UkeArb.Votes |= 1u << i;
        } else {
            g_UkeArb.Votes &= ~(1u << i);
        }
    }
    return result;
}

static VOID DispArbEnsureLock(VOID)
{
    if (InterlockedCompareExchange(&g_DispArbLockInit, 1, 0) == 0) {
        KeInitializeMutex(&g_DispArbLock, 0);
        InterlockedExchange(&g_DispArbLockInit, 2);
    } else {
        while (InterlockedCompareExchange(&g_DispArbLockInit, 2, 2) != 2) {
            YieldProcessor();
        }
    }
}

static NTSTATUS DispArbConnectLocked(ULONG MaxWaitMs)
{
    ULONG waited = 0u;
    if (g_DispArb.Connected) return STATUS_SUCCESS;
    for (;;) {
        PZZWSTR symList = NULL;
        NTSTATUS st = IoGetDeviceInterfaces(&kGuidUkeDevIfSocArb, NULL, 0u, &symList);
        if (NT_SUCCESS(st) && symList != NULL && symList[0] != L'\0') {
            UNICODE_STRING symName;
            PFILE_OBJECT fileObj = NULL;
            PDEVICE_OBJECT targetDev = NULL;
            RtlInitUnicodeString(&symName, symList);
            st = IoGetDeviceObjectPointer(&symName, FILE_READ_DATA | FILE_WRITE_DATA, &fileObj, &targetDev);
            ExFreePool(symList);
            if (NT_SUCCESS(st)) {
                A740_UKE_ARB_INTERFACE arbIf;
                RtlZeroMemory(&arbIf, sizeof(arbIf));
                st = UkeArbQueryInterface(targetDev, &arbIf);
                if (NT_SUCCESS(st)) {
                    if (!arbIf.RegisterClient || !arbIf.UnregisterClient || !arbIf.VoteArc ||
                        !arbIf.InterfaceHeader.InterfaceDereference) {
                        if (arbIf.InterfaceHeader.InterfaceDereference)
                            arbIf.InterfaceHeader.InterfaceDereference(arbIf.InterfaceHeader.Context);
                        ObDereferenceObject(fileObj);
                        return STATUS_INVALID_DEVICE_REQUEST;
                    }
                    A740_UKE_ARB_CLIENT cid = 0u;
                    st = arbIf.RegisterClient(arbIf.InterfaceHeader.Context, &kGuidUkeClientMdss,
                                              "Adreno732Disp", A740_UKE_ARB_IF_VERSION, &cid);
                    if (NT_SUCCESS(st) && cid != 0u) {
                        g_DispArb.FileObj = fileObj;
                        g_DispArb.TargetDev = targetDev;
                        g_DispArb.If = arbIf;
                        g_DispArb.Client = cid;
                        g_DispArb.Connected = TRUE;
                        return STATUS_SUCCESS;
                    }
                    if (NT_SUCCESS(st)) st = STATUS_INVALID_HANDLE;
                    arbIf.InterfaceHeader.InterfaceDereference(arbIf.InterfaceHeader.Context);
                }
                ObDereferenceObject(fileObj);
                if (st != STATUS_DEVICE_NOT_READY && waited >= MaxWaitMs) return st;
            }
        } else {
            if (symList != NULL) ExFreePool(symList);
            if (!NT_SUCCESS(st)) return st;
        }
        if (waited >= MaxWaitMs) return STATUS_DEVICE_NOT_READY;
        SleepMs(10u);
        waited += 10u;
    }
}

static NTSTATUS DispArbDisconnectLocked(VOID)
{
    NTSTATUS status = STATUS_SUCCESS;
    if (!g_DispArb.Connected) return status;
    if (g_DispArb.If.UnregisterClient != NULL && g_DispArb.Client != 0u) {
        status = g_DispArb.If.UnregisterClient(g_DispArb.If.InterfaceHeader.Context, g_DispArb.Client, TRUE);
    }
    if (!NT_SUCCESS(status)) return status;
    if (g_DispArb.If.InterfaceHeader.InterfaceDereference != NULL) {
        g_DispArb.If.InterfaceHeader.InterfaceDereference(g_DispArb.If.InterfaceHeader.Context);
    }
    if (g_DispArb.FileObj != NULL) {
        ObDereferenceObject(g_DispArb.FileObj);
    }
    RtlZeroMemory(&g_DispArb, sizeof(g_DispArb));
    return status;
}

/* MDSS (DISP_CC / DPU9 / DSI) runs on SM7675 mmcx.lvl. Holding a dedicated
 * Display client vote prevents other multimedia clients (Iris VPU, Camera)
 * from collapsing mmcx out from under an active display when they idle to D3,
 * while still allowing full mmcx collapse when MDSS itself collapses in D3. */
NTSTATUS HwSetDisplayMmcx(BOOLEAN Enable)
{
    NTSTATUS st = STATUS_SUCCESS;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    DispArbEnsureLock();
    InterlockedExchange(&g_DispArbWanted, Enable ? 1 : 0);
    KeWaitForSingleObject(&g_DispArbLock, Executive, KernelMode, FALSE, NULL);
    if (Enable) {
        if (g_DispArb.Connected && g_DispArb.Votes != 0u) {
            KeReleaseMutex(&g_DispArbLock, FALSE);
            return STATUS_SUCCESS;
        }
        st = DispArbConnectLocked(1500u);
        if (NT_SUCCESS(st)) {
            for (ULONG waited = 0u; waited <= 500u; waited += 10u) {
                st = g_DispArb.If.VoteArc(g_DispArb.If.InterfaceHeader.Context,
                                          g_DispArb.Client, "mmcx.lvl", 0x100u);
                if (st != STATUS_DEVICE_NOT_READY) break;
                SleepMs(10u);
            }
            if (NT_SUCCESS(st)) {
                g_DispArb.Votes = 1u;
                LogPrint("disp: mmcx.lvl=0x100 voted via uke-soc-arb\n");
            } else {
                LogPrint("disp: mmcx.lvl=0x100 vote failed %08x\n", st);
            }
        } else {
            LogPrint("disp: uke-soc-arb connect for mmcx.lvl failed %08x\n", st);
        }
    } else {
        if (g_DispArb.Connected) {
            if (g_DispArb.Votes != 0u) {
                for (ULONG waited = 0u; waited <= 500u; waited += 10u) {
                    st = g_DispArb.If.VoteArc(g_DispArb.If.InterfaceHeader.Context,
                                              g_DispArb.Client, "mmcx.lvl", 0u);
                    if (st != STATUS_DEVICE_NOT_READY) break;
                    SleepMs(10u);
                }
                if (NT_SUCCESS(st)) {
                    g_DispArb.Votes = 0u;
                    LogPrint("disp: mmcx.lvl=0 released via uke-soc-arb\n");
                } else {
                    LogPrint("disp: mmcx.lvl=0 release failed %08x\n", st);
                }
            }
            NTSTATUS closeSt = DispArbDisconnectLocked();
            if (NT_SUCCESS(st)) st = closeSt;
        }
    }
    KeReleaseMutex(&g_DispArbLock, FALSE);
    return st;
}
#endif

#ifndef ADRENO_TARGET_UKE
#define RSC_TCS_OFF 0xD00U
static BOOLEAN WaitTcs(ULONG off, ULONG mask, ULONG want, ULONG maxMs)
{
    for (ULONG us = 0; us < 200u; us++) {
        if ((R32(g_Rsc, off) & mask) == want) return TRUE;
        KeStallExecutionProcessor(1u);
    }
    for (ULONG ms = 0; ms < maxMs; ms++) {
        SleepMs(1u);
        if ((R32(g_Rsc, off) & mask) == want) return TRUE;
    }
    return (R32(g_Rsc, off) & mask) == want;
}

static BOOLEAN RpmhWriteTcs0(ULONG addr, ULONG data)
{
    ULONG svIrqEn, svCmdEn, svMsg[4], svAddr[4], svData[4], en;
    BOOLEAN ok, idle;

    if (g_Rsc == NULL || addr == 0) return FALSE;
    if (!WaitTcs(RSC_TCS_OFF + 0x28u, 1u, 1u, 10u)) return FALSE;

    svIrqEn = R32(g_Rsc, RSC_TCS_OFF + 0x00u);
    svCmdEn = R32(g_Rsc, RSC_TCS_OFF + 0x2Cu);
    for (ULONG i = 0; i < 4u; i++) {
        svMsg[i]  = R32(g_Rsc, RSC_TCS_OFF + 0x34u + 24u * i);
        svAddr[i] = R32(g_Rsc, RSC_TCS_OFF + 0x38u + 24u * i);
        svData[i] = R32(g_Rsc, RSC_TCS_OFF + 0x3Cu + 24u * i);
    }
    W32(g_Rsc, RSC_TCS_OFF + 0x08u, 1u);
    if ((svIrqEn & 1u) == 0u) W32(g_Rsc, RSC_TCS_OFF + 0x00u, svIrqEn | 1u);
    W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 0u);
    W32(g_Rsc, RSC_TCS_OFF + 0x34u, 8u | 0x100u | 0x10000u);
    W32(g_Rsc, RSC_TCS_OFF + 0x38u, addr);
    W32(g_Rsc, RSC_TCS_OFF + 0x3Cu, data);
    W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 1u);

    en = R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en &= ~(1u << 24); W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en &= ~(1u << 16); W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en |= (1u << 16);  W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en |= (1u << 24);  W32(g_Rsc, RSC_TCS_OFF + 0x24u, en);

    ok = WaitTcs(RSC_TCS_OFF + 0x04u, 1u, 1u, 100u);
    idle = WaitTcs(RSC_TCS_OFF + 0x28u, 1u, 1u, 10u);
    if (idle) {
        W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 0u);
        for (ULONG i = 0; i < 4u; i++) {
            W32(g_Rsc, RSC_TCS_OFF + 0x34u + 24u * i, svMsg[i]);
            W32(g_Rsc, RSC_TCS_OFF + 0x38u + 24u * i, svAddr[i]);
            W32(g_Rsc, RSC_TCS_OFF + 0x3Cu + 24u * i, svData[i]);
        }
        W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, svCmdEn);
    }
    W32(g_Rsc, RSC_TCS_OFF + 0x08u, 1u);
    if (R32(g_Rsc, RSC_TCS_OFF + 0x00u) != svIrqEn) {
        W32(g_Rsc, RSC_TCS_OFF + 0x00u, svIrqEn);
    }
    return ok && idle;
}

#endif

/* Clock / PLL / RCG / Poll helpers */
static BOOLEAN PollReg(volatile UCHAR * base, ULONG off, ULONG mask, ULONG exp, ULONG timeoutUs)
{
    for (ULONG t = 0; t <= timeoutUs; t += 5u) {
        ULONG v = R32(base, off);
        if (v == 0xFFFFFFFFu) return FALSE;
        if ((v & mask) == exp) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN PollBit0Clear(volatile UCHAR * base, ULONG off, ULONG maxUs)
{
    for (ULONG t = 0; t <= maxUs; t += 5u) {
        ULONG v = R32(base, off);
        if (v != 0xFFFFFFFFu && (v & 1u) == 0u) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN EnableBranch(volatile UCHAR * base, ULONG off, BOOLEAN allowHwcg, BOOLEAN delayOnly)
{
    ULONG v = R32(base, off);
    if (v == 0xFFFFFFFFu) return FALSE;
    if ((v & 1u) == 0u) W32(base, off, v | 1u);
    if (delayOnly) {
        StallUs(15u);
        return R32(base, off) != 0xFFFFFFFFu;
    }
    for (ULONG t = 0; t <= 500u; t += 5u) {
        v = R32(base, off);
        if (v == 0xFFFFFFFFu) return FALSE;
        if ((v & 1u) && (((v & 0x80000000u) == 0u) || (allowHwcg && (v & 2u)))) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN ProgramRcg(volatile UCHAR * base, ULONG cmdOff, ULONG cfgVal)
{
    ULONG cmd = R32(base, cmdOff), cfg, newCfg;
    BOOLEAN forced = FALSE, ok;
    if (cmd == 0xFFFFFFFFu) return FALSE;
    if ((cmd & 2u) == 0u) {
        W32(base, cmdOff, cmd | 2u);
        forced = TRUE;
    }
    if (!PollReg(base, cmdOff, 0x80000000u, 0u, 500u)) {
        if (forced) W32(base, cmdOff, cmd);
        return FALSE;
    }
    cfg = R32(base, cmdOff + 4u);
    newCfg = (cfg & ~0x0010371Fu) | cfgVal;
    if (newCfg != cfg) W32(base, cmdOff + 4u, newCfg);
    cmd = R32(base, cmdOff);
    W32(base, cmdOff, cmd | 1u);
    ok = PollReg(base, cmdOff, 1u, 0u, 500u);
    if (forced) {
        cmd = R32(base, cmdOff);
        W32(base, cmdOff, cmd & ~2u);
    }
    return ok;
}

static ULONGLONG HwPll0RateHz(ULONG L, ULONG Alpha)
{
    /* Lucid OLE: L[31:16] is calibration on Cliffs, alpha is 16 bits. */
    return (19200000ULL * (((ULONGLONG)(L & 0xffffu) << 16) | (Alpha & 0xffffu))) >> 16;
}

static BOOLEAN ConfigLucidPll(ULONG pllOff, ULONG lVal, ULONG alphaVal, BOOLEAN lockRun)
{
    ULONG mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    ULONG op, curL, curA, user;
    if (mode == 0xFFFFFFFFu) return FALSE;
    if (lockRun) {
        op = R32(g_Gpucc, pllOff + PLL_OFF_OPMODE);
        curL = R32(g_Gpucc, pllOff + PLL_OFF_L_VAL);
        curA = R32(g_Gpucc, pllOff + PLL_OFF_ALPHA_VAL);
        user = R32(g_Gpucc, pllOff + PLL_OFF_USER_CTL);
        if ((mode & 0x80000005u) == 0x80000005u && op == 1u && (user & 1u) &&
            (curL & 0xFFFFu) == lVal && (curA & 0xFFFFu) == alphaVal) {
            return TRUE;
        }
        W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode & ~1u);
    } else {
        W32(g_Gpucc, pllOff + PLL_OFF_MODE, 0u);
    }
    W32(g_Gpucc, pllOff + PLL_OFF_OPMODE, 0u);
    if (!lockRun) W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL, 0u);
    StallUs(2u);

    W32(g_Gpucc, pllOff + PLL_OFF_L_VAL, 0x44440000u | lVal);
    W32(g_Gpucc, pllOff + PLL_OFF_ALPHA_VAL, alphaVal);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL, 0x20485699u);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL_U, 0x00182261u);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL_U1, 0x82AA299Cu);
    W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL_U, 0x00000005u);
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U, 0x00000003u);
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U1, 0x00009000u);
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U2, 0x00000034u);
    if (!lockRun) return TRUE;

    mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode | 4u);
    W32(g_Gpucc, pllOff + PLL_OFF_OPMODE, 1u);
    if (!PollReg(g_Gpucc, pllOff + PLL_OFF_MODE, 0x80000000u, 0x80000000u, 1500u)) return FALSE;
    user = R32(g_Gpucc, pllOff + PLL_OFF_USER_CTL);
    W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL, user | 1u);
    mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode | 1u);
    return (R32(g_Gpucc, pllOff + PLL_OFF_MODE) & 0x80000005u) == 0x80000005u;
}

static BOOLEAN CxAxiGateOpen(VOID)
{
    if (g_Gcc == NULL || g_Gpucc == NULL) return FALSE;
    ULONG bcr = R32(g_Gcc, GCC_GPU_BCR);
    ULONG cfg = R32(g_Gcc, GCC_GPU_CFG_AHB_CBCR);
    if ((bcr & 1u) != 0 || (cfg & 1u) == 0 || ((cfg & 0x80000000u) && (cfg & 2u) == 0)) return FALSE;
    ULONG cxBcr = R32(g_Gpucc, GPUCC_CX_BCR);
    ULONG cxGds = R32(g_Gpucc, GPUCC_CX_GDSCR);
    ULONG cxHw  = R32(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL);
    ULONG ahb   = R32(g_Gpucc, GPUCC_AHB_CBCR);
    if (cxBcr == 0xFFFFFFFFu || (cxBcr & 1u) != 0) return FALSE;
    if ((cxGds & 0x80000001u) != 0x80000000u || cxHw == 0xFFFFFFFFu || (cxHw & 0x80000000u) == 0) return FALSE;
    if ((ahb >> 28) != 0u && (ahb >> 28) != 2u) return FALSE;
    return ((R32(g_Gpucc, GPUCC_HUB_AON_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_HUB_CX_INT_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CX_FF_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CXO_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CX_GMU_CBCR) & 0x80000001u) == 1u);
}

static BOOLEAN GxAxiGateOpen(VOID)
{
    if (!CxAxiGateOpen()) return FALSE;
    ULONG gxBcr = R32(g_Gpucc, GPUCC_GX_BCR);
    ULONG gxGds = R32(g_Gpucc, GPUCC_GX_GDSCR);
    ULONG gxCfg = R32(g_Gpucc, GPUCC_GX_CFG_GDSCR);
    if (gxBcr == 0xFFFFFFFFu || (gxBcr & 1u) != 0) return FALSE;
    return ((gxGds & 0x80000001u) == 0x80000000u) && ((gxCfg & (1u << 15)) == 0u);
}

/* Per-address-space reusable GPU VA interval allocator (guarded by As->Lock) */
static VOID AsVaInitLocked(A740_AS *As, ULONGLONG VaEnd)
{
    while (As->VaFreeHead != NULL) {
        VA_NODE *n = As->VaFreeHead;
        As->VaFreeHead = n->Next;
        ExFreePoolWithTag(n, A740_POOL_TAG);
    }
    As->VaEnd = VaEnd;
    As->VaFreeHead = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
    if (As->VaFreeHead != NULL) {
        As->VaFreeHead->Next = NULL;
        As->VaFreeHead->Start = A740_VA_USER_START;
        As->VaFreeHead->End = VaEnd;
    }
}

static VOID AsVaDestroyLocked(A740_AS *As)
{
    while (As->VaFreeHead != NULL) {
        VA_NODE *n = As->VaFreeHead;
        As->VaFreeHead = n->Next;
        ExFreePoolWithTag(n, A740_POOL_TAG);
    }
}

static ULONGLONG AsVaAllocLocked(A740_AS *As, SIZE_T Bytes)
{
    ULONGLONG vaLimit = HwUserVaEnd();
    if (Bytes == 0 || (Bytes & (PAGE_SIZE - 1)) != 0) return 0;

    /* Pass 0: Prefer >= 512 MiB (0x20000000) so auto-allocated Gallium/WDDM BOs stay inside
     * proven L1 slot 0 [512 MiB..1 GiB) while keeping [0x02000000..0x20000000) (480 MiB) free
     * for Turnip bottom-up low-VA softpins; Pass 1 falls back to first-fit across [VA_START..vaLimit). */
    for (int pass = 0; pass < 2; pass++) {
        ULONGLONG minBase = (pass == 0) ? 0x20000000ULL : A740_VA_USER_START;
        VA_NODE **prev = &As->VaFreeHead;
        for (VA_NODE *cur = As->VaFreeHead; cur != NULL; prev = &cur->Next, cur = cur->Next) {
            ULONGLONG effEnd = (cur->End > vaLimit) ? vaLimit : cur->End;
            if (effEnd <= minBase || cur->Start >= effEnd) continue;
            ULONGLONG effStart = (cur->Start < minBase) ? minBase : cur->Start;
            ULONGLONG len = effEnd - effStart;
            ULONGLONG pad = (effStart == cur->Start && len >= (ULONGLONG)Bytes + 2ULL * PAGE_SIZE) ? PAGE_SIZE : 0ULL;
            ULONGLONG start = effStart + pad;
            if (len < pad + Bytes) continue;

            if (start > cur->Start) {
                VA_NODE *rem = NULL;
                if (start + Bytes < cur->End) {
                    rem = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
                    if (rem == NULL) return 0;
                    rem->Start = start + Bytes;
                    rem->End = cur->End;
                    rem->Next = cur->Next;
                    cur->Next = rem;
                }
                cur->End = start;
            } else if (start + Bytes == cur->End) {
                *prev = cur->Next;
                ExFreePoolWithTag(cur, A740_POOL_TAG);
            } else {
                cur->Start = start + Bytes;
            }
            return start;
        }
    }
    return 0;
}

static BOOLEAN AsVaReserveLocked(A740_AS *As, ULONGLONG Va, SIZE_T Bytes)
{
    VA_NODE **prev = &As->VaFreeHead;
    if (Bytes == 0 || (Va & (PAGE_SIZE - 1)) != 0 || (Bytes & (PAGE_SIZE - 1)) != 0) return FALSE;
    for (VA_NODE *cur = As->VaFreeHead; cur != NULL; prev = &cur->Next, cur = cur->Next) {
        if (Va >= cur->Start && Va + Bytes <= cur->End) {
            if (Va == cur->Start && Va + Bytes == cur->End) {
                *prev = cur->Next;
                ExFreePoolWithTag(cur, A740_POOL_TAG);
            } else if (Va == cur->Start) {
                cur->Start += Bytes;
            } else if (Va + Bytes == cur->End) {
                cur->End = Va;
            } else {
                VA_NODE *hi = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
                if (hi == NULL) return FALSE;
                hi->Start = Va + Bytes;
                hi->End = cur->End;
                hi->Next = cur->Next;
                cur->End = Va;
                cur->Next = hi;
            }
            return TRUE;
        }
    }
    return FALSE;
}

static VOID AsVaFreeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Bytes)
{
    VA_NODE **prev = &As->VaFreeHead;
    VA_NODE *cur, *node;
    ULONGLONG end = Va + Bytes;

    if (Va == 0 || Bytes == 0) return;
    while (*prev != NULL && (*prev)->Start < Va) {
        prev = &(*prev)->Next;
    }
    if (prev != &As->VaFreeHead) {
        VA_NODE *pnode = CONTAINING_RECORD(prev, VA_NODE, Next);
        if (pnode->End == Va) {
            pnode->End = end;
            if (pnode->Next != NULL && pnode->End == pnode->Next->Start) {
                VA_NODE *nx = pnode->Next;
                pnode->End = nx->End;
                pnode->Next = nx->Next;
                ExFreePoolWithTag(nx, A740_POOL_TAG);
            }
            return;
        }
    }
    cur = *prev;
    if (cur != NULL && end == cur->Start) {
        cur->Start = Va;
        return;
    }
    node = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
    if (node != NULL) {
        node->Start = Va;
        node->End = end;
        node->Next = cur;
        *prev = node;
    }
}

/* Targeted SMMU CB0 TLB invalidation (mainline arm-smmu-qcom.c flush_walk_prefer_tlbiasid).
 * Guarded by g_TlbLock so per-process unmaps never contend with g_HwLock ring submissions. */
static BOOLEAN Cb0TlbInvalidateAsid(USHORT Asid)
{
    BOOLEAN safe = TRUE;
    KeWaitForSingleObject(&g_TlbLock, Executive, KernelMode, FALSE, NULL);
    if (g_Cb0Active && g_Smmu != NULL) {
        DmbSy();
        if (g_SplitPagetables && Asid != 0u) {
            W32(g_Smmu, CB0_OFF + 0x610u, (ULONG)Asid); /* ARM_SMMU_CB_S1_TLBIASID */
        } else {
            W32(g_Smmu, CB0_OFF + 0x618u, 0u);          /* CB0_TLBIALL */
        }
        W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);     /* CB0_TLBSYNC */
        safe = PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u);
        DmbSy();
    }
    KeReleaseMutex(&g_TlbLock, FALSE);
    return safe;
}

static BOOLEAN AsUnmapRangeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Pages, BOOLEAN FlushTlb);

static BOOLEAN AsMapRangeLockedEx(A740_AS *As, ULONGLONG Va, const PFN_NUMBER *Pfns, ULONGLONG ContigPa,
                                  SIZE_T Pages, ULONGLONG Attr, BOOLEAN FlushTlb, PBOOLEAN OutNeedFlush)
{
    BOOLEAN overwrote = FALSE;
    SIZE_T newlyMapped = 0;
    if (As == NULL || As->L1Va == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = (Pfns != NULL) ? ((ULONGLONG)Pfns[p] << PAGE_SHIFT) : (ContigPa + (ULONGLONG)p * PAGE_SIZE);
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);

        if (l1i >= A740_AS_L1_SLOTS || pa + PAGE_SIZE > (1ULL << 36)) {
            if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
            return FALSE;
        }
        A740_L2_TABLE *t2 = As->L2[l1i];
        if (t2 == NULL) {
            t2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (t2 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            t2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &t2->Pa);
            if (t2->Va == NULL) {
                ExFreePoolWithTag(t2, A740_POOL_TAG);
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            As->L1Va[l1i] = t2->Pa | 3ULL;
            As->L2[l1i] = t2;
        }
        if (t2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            t2->Va[l2i] = l3Pa | 3ULL;
            t2->L3Va[l2i] = l3;
            t2->L3Pa[l2i] = l3Pa;
        }
        if (t2->L3Va[l2i][l3i] != 0ULL) {
            overwrote = TRUE;
        } else {
            newlyMapped++;
        }
        t2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy(); /* ARMv8 SMMU never caches invalid PTEs (mainline io-pgtable-arm.c:612 wmb()) */
    if (OutNeedFlush != NULL && overwrote) {
        *OutNeedFlush = TRUE;
    }
    if (FlushTlb && overwrote) {
        Cb0TlbInvalidateAsid(As->Asid);
    }
    As->MappedBytes += (ULONGLONG)newlyMapped * PAGE_SIZE;
    return TRUE;
}

static BOOLEAN AsMapRangeLocked(A740_AS *As, ULONGLONG Va, const PFN_NUMBER *Pfns, ULONGLONG ContigPa,
                                SIZE_T Pages, ULONGLONG Attr)
{
    return AsMapRangeLockedEx(As, Va, Pfns, ContigPa, Pages, Attr, TRUE, NULL);
}

/* Map a single repeated physical page (e.g. hardware PRR zero page) across [Va, Va + Pages*4K) */
static BOOLEAN AsMapRepeatPageLockedEx(A740_AS *As, ULONGLONG Va, ULONGLONG SinglePa,
                                       SIZE_T Pages, ULONGLONG Attr, BOOLEAN FlushTlb, PBOOLEAN OutNeedFlush)
{
    BOOLEAN overwrote = FALSE;
    SIZE_T newlyMapped = 0;
    if (As == NULL || As->L1Va == NULL || SinglePa == 0ULL || SinglePa + PAGE_SIZE > (1ULL << 36)) {
        return FALSE;
    }
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);

        if (l1i >= A740_AS_L1_SLOTS) {
            if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
            return FALSE;
        }
        A740_L2_TABLE *t2 = As->L2[l1i];
        if (t2 == NULL) {
            t2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (t2 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            t2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &t2->Pa);
            if (t2->Va == NULL) {
                ExFreePoolWithTag(t2, A740_POOL_TAG);
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            As->L1Va[l1i] = t2->Pa | 3ULL;
            As->L2[l1i] = t2;
        }
        if (t2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            t2->Va[l2i] = l3Pa | 3ULL;
            t2->L3Va[l2i] = l3;
            t2->L3Pa[l2i] = l3Pa;
        }
        if (t2->L3Va[l2i][l3i] != 0ULL) {
            overwrote = TRUE;
        } else {
            newlyMapped++;
        }
        t2->L3Va[l2i][l3i] = SinglePa | Attr;
    }
    DmbSy();
    if (OutNeedFlush != NULL && overwrote) {
        *OutNeedFlush = TRUE;
    }
    if (FlushTlb && overwrote) {
        Cb0TlbInvalidateAsid(As->Asid);
    }
    As->MappedBytes += (ULONGLONG)newlyMapped * PAGE_SIZE;
    return TRUE;
}

static BOOLEAN AsUnmapRangeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Pages, BOOLEAN FlushTlb)
{
    SIZE_T unmapped = 0;
    if (As == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i < A740_AS_L1_SLOTS && As->L2[l1i] != NULL && As->L2[l1i]->L3Va[l2i] != NULL) {
            if (As->L2[l1i]->L3Va[l2i][l3i] != 0ULL) {
                As->L2[l1i]->L3Va[l2i][l3i] = 0ULL;
                unmapped++;
            }
        }
    }
    if (As->MappedBytes >= (ULONGLONG)unmapped * PAGE_SIZE) {
        As->MappedBytes -= (ULONGLONG)unmapped * PAGE_SIZE;
    } else {
        As->MappedBytes = 0ULL;
    }
    if (FlushTlb && unmapped > 0) {
        Cb0TlbInvalidateAsid(As->Asid);
    } else {
        DmbSy();
    }
    return (unmapped > 0) ? TRUE : FALSE;
}

static VOID AsFreeTables(A740_AS *As)
{
    if (As == NULL) return;
    for (ULONG i = 0; i < A740_AS_L1_SLOTS; i++) {
        A740_L2_TABLE *t2 = As->L2[i];
        if (t2 == NULL) continue;
        for (ULONG j = 0; j < 512u; j++) {
            if (t2->L3Va[j] != NULL) {
                FreeContig36Cached((PVOID)t2->L3Va[j], PAGE_SIZE);
            }
        }
        if (t2->Va != NULL) {
            FreeContig36Cached((PVOID)t2->Va, PAGE_SIZE);
        }
        ExFreePoolWithTag(t2, A740_POOL_TAG);
        As->L2[i] = NULL;
    }
    if (As->L1Va != NULL) {
        FreeContig36Cached((PVOID)As->L1Va, PAGE_SIZE);
        As->L1Va = NULL;
        As->L1Pa = 0ULL;
    }
}

USHORT HwAsidAlloc(VOID)
{
    USHORT asid = 0u;
    KIRQL oldIrql;

    if (!g_HwAsidPoolInit) {
        return 0u;
    }
    KeAcquireSpinLock(&g_HwAsidLock, &oldIrql);
    asid = A740AsidAlloc(&g_HwAsidPool);
    if (asid == 0u) {
        for (ULONG w = 0u; w < A740_EXT_ASID_WORDS; w++) {
            if (g_HwExtAsidBitmap[w] != ~0ULL) {
                for (ULONG b = 0u; b < 64u; b++) {
                    ULONGLONG mask = 1ULL << b;
                    if ((g_HwExtAsidBitmap[w] & mask) == 0ULL) {
                        g_HwExtAsidBitmap[w] |= mask;
                        asid = (USHORT)(A740_EXT_ASID_BASE + w * 64u + b);
                        break;
                    }
                }
                break;
            }
        }
    }
    KeReleaseSpinLock(&g_HwAsidLock, oldIrql);
    return asid;
}

VOID HwAsidFree(USHORT Asid)
{
    KIRQL oldIrql;

    if (!g_HwAsidPoolInit || Asid < A740_ASID_MIN) {
        return;
    }
    KeAcquireSpinLock(&g_HwAsidLock, &oldIrql);
    if (Asid <= A740_ASID_MAX) {
        A740AsidFree(&g_HwAsidPool, Asid);
    } else if (Asid >= A740_EXT_ASID_BASE &&
               Asid < (A740_EXT_ASID_BASE + A740_EXT_ASID_WORDS * 64u)) {
        ULONG idx = (ULONG)(Asid - A740_EXT_ASID_BASE);
        g_HwExtAsidBitmap[idx >> 6] &= ~(1ULL << (idx & 63u));
    }
    KeReleaseSpinLock(&g_HwAsidLock, oldIrql);
}

ULONG HwNextCtxSeqno(VOID)
{
    return (ULONG)InterlockedIncrement(&g_HwNextCtxSeqno);
}

A740_AS *HwAsCreate(USHORT Asid, ULONG CtxSeqno)
{
    A740_AS *as = (A740_AS *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_AS), A740_POOL_TAG);
    if (as == NULL) return NULL;
    as->Refs = 1;
    as->Asid = (Asid != 0u) ? Asid : A740_ASID_KERNEL_CB0;
    as->OwnsAsid = as->Asid != A740_ASID_KERNEL_CB0;
    as->CtxSeqno = CtxSeqno;
    as->LastSubmitFence = 0u;
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        as->LastRingFence[r] = 0u;
    }
    as->ProcessTag = NULL;
    KeInitializeMutex(&as->Lock, 0);
    as->L1Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &as->L1Pa);
    if (as->L1Va == NULL) {
        ExFreePoolWithTag(as, A740_POOL_TAG);
        return NULL;
    }
    /* Always initialize VA allocator for the full 64 GiB split-TTBR0 window so early
     * processes created before HwStart() still see the same VA ceiling as MSM_PARAM_VA_SIZE.
     * AsVaAllocLocked() and MSM_INFO_SET_IOVA enforce HwUserVaEnd() dynamically. */
    AsVaInitLocked(as, A740_VA_USER_END_SPLIT);
    return as;
}

A740_AS *HwAsCreateDevice(PVOID ProcessTag)
{
    USHORT asid = HwAsidAlloc();
    if (asid == 0u) {
        return NULL;
    }
    ULONG seq = HwNextCtxSeqno();
    A740_AS *as = HwAsCreate(asid, seq);
    if (as == NULL) {
        HwAsidFree(asid);
        return NULL;
    }
    as->OwnsAsid = TRUE;
    as->ProcessTag = ProcessTag;
    return as;
}

VOID HwAsAddRef(A740_AS *As)
{
    if (As != NULL) {
        InterlockedIncrement(&As->Refs);
    }
}

static VOID HwFreeAs(A740_AS *As)
{
    AsVaDestroyLocked(As);
    AsFreeTables(As);
    if (As->OwnsAsid) HwAsidFree(As->Asid);
    ExFreePoolWithTag(As, A740_POOL_TAG);
}

VOID HwAsRelease(A740_AS *As)
{
    if (As == NULL || InterlockedDecrement(&As->Refs) != 0) return;
    if (!As->OwnsAsid || As->LastSubmitFence == 0u) {
        HwFreeAs(As);
        return;
    }
    /* The retirement queue owns the page tables and ASID until every ring is
     * done and no hardware or restore record can use them. The caller may hold
     * memory-manager locks, so it must not wait for a fence or take g_HwLock. */
    KIRQL irql;
    KeAcquireSpinLock(&g_RetiredAsLock, &irql);
    BOOLEAN quiesced = g_QuiescedHwEpoch != 0u &&
                       (LONG)(g_QuiescedHwEpoch - As->SubmitEpoch) >= 0;
    if (!quiesced) {
        As->RetiredNext = g_RetiredAs;
        g_RetiredAs = As;
        InterlockedIncrement(&g_RetiredAsCount);
    }
    KeReleaseSpinLock(&g_RetiredAsLock, irql);
    if (quiesced) HwFreeAs(As);
    else HwDcvsWake();
}

static BOOLEAN HwScrubRetiredAsSync(PVOID Context)
{
    const A740_AS *as = (const A740_AS *)Context;
    if (g_PreemptState != A740_PREEMPT_NONE || g_DefaultAs == NULL ||
        g_MemptrsVa == NULL || g_PreemptSmmuVa == NULL || g_Smmu == NULL) {
        return FALSE;
    }

    ULONGLONG active = R64(g_Smmu, CB0_OFF + 0x020u);
    if (active == 0ULL || active == ~0ULL ||
        (active & 0x0000FFFFFFFFFFFFULL) == as->L1Pa ||
        (USHORT)(active >> 48) == as->Asid) {
        return FALSE;
    }

    if (as->SubmitEpoch == g_HwEpoch) {
        for (ULONG ring = 0; ring < g_ActiveRings; ring++) {
            ULONG fence = as->LastRingFence[ring];
            ULONG done = g_MemptrsVa[MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BR];
            if (fence && (LONG)(done - fence) < 0) return FALSE;
        }
    }

    ULONGLONG def = g_DefaultAs->L1Pa | ((ULONGLONG)g_DefaultAs->Asid << 48);
    for (ULONG ring = 0; ring < g_ActiveRings; ring++) {
        ULONG slot = MEMPTRS_RING(ring) + MEMPTRS_OFF_TTBR0_LO;
        ULONGLONG mem = ((ULONGLONG)g_MemptrsVa[slot + 1u] << 32) | g_MemptrsVa[slot];
        A740_CP_SMMU_INFO *info = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)ring * PAGE_SIZE);

        if (g_RingTtbr0Pa[ring] == as->L1Pa || g_RingAsid[ring] == as->Asid) {
            g_RingTtbr0Pa[ring] = 0;
            g_RingAsid[ring] = 0;
            g_RingCtxSeqno[ring] = 0;
        }
        if ((mem & 0x0000FFFFFFFFFFFFULL) == as->L1Pa || (USHORT)(mem >> 48) == as->Asid) {
            g_MemptrsVa[slot] = (ULONG)def;
            g_MemptrsVa[slot + 1u] = (ULONG)(def >> 32);
            g_MemptrsVa[slot + 2u] = 0;
        }
        if ((info->ttbr0 & 0x0000FFFFFFFFFFFFULL) == as->L1Pa ||
            (USHORT)(info->ttbr0 >> 48) == as->Asid) {
            info->ttbr0 = def;
            info->context_idr = 0;
        }
    }
    if (g_ActiveTtbr0Pa == as->L1Pa || g_ActiveAsid == as->Asid) {
        g_ActiveTtbr0Pa = 0;
        g_ActiveAsid = 0;
    }
    DsbSy();
    return TRUE;
}

/* Called with g_HwLock. When active, the caller holds the GX keepalive vote. */
static VOID HwReapRetiredAsLocked(BOOLEAN Cb0Disabled)
{
    KIRQL irql;
    KeAcquireSpinLock(&g_RetiredAsLock, &irql);
    if (Cb0Disabled) g_QuiescedHwEpoch = g_HwEpoch;
    A740_AS *list = g_RetiredAs;
    g_RetiredAs = NULL;
    KeReleaseSpinLock(&g_RetiredAsLock, irql);
    while (list != NULL) {
        A740_AS *as = list;
        list = as->RetiredNext;
        if (Cb0Disabled || (NT_SUCCESS(HwSynchronizeRuntime(HwScrubRetiredAsSync, as)) &&
                            Cb0TlbInvalidateAsid(as->Asid))) {
            HwFreeAs(as);
            InterlockedDecrement(&g_RetiredAsCount);
        } else {
            KeAcquireSpinLock(&g_RetiredAsLock, &irql);
            as->RetiredNext = g_RetiredAs;
            g_RetiredAs = as;
            KeReleaseSpinLock(&g_RetiredAsLock, irql);
        }
    }
}

A740_AS *HwDefaultAs(VOID)
{
    return g_DefaultAs;
}

static volatile LONG g_AsidLastFence[A740_ASID_TABLE_SIZE] = {0};

ULONGLONG HwAsTtbr0Pa(const A740_AS *As)   { return (As != NULL) ? As->L1Pa : 0ULL; }
USHORT    HwAsId(const A740_AS *As)        { return (As != NULL) ? As->Asid : 0u; }
PVOID     HwAsProcessTag(const A740_AS *As){ return (As != NULL) ? As->ProcessTag : NULL; }
ULONG HwAsLastFence(const A740_AS *As)
{
    return As != NULL ? ReadULongAcquire(&As->LastSubmitFence) : 0u;
}
ULONG HwAsLastRingFence(const A740_AS *As, ULONG Ring)
{
    return As != NULL && Ring < A740_NR_RINGS ? ReadULongAcquire(&As->LastRingFence[Ring]) : 0u;
}
ULONG     HwAsidLastFence(USHORT Asid)     { return (Asid < A740_ASID_TABLE_SIZE) ? (ULONG)InterlockedCompareExchange(&g_AsidLastFence[Asid], 0, 0) : 0u; }

/* Kernel TTBR1 global 3-level table mapper (L1 slot 0 only, covers SQE/RING/MEMPTRS/PWRUP/PREEMPT) */
static BOOLEAN KernTtbr1MapLocked(ULONGLONG Off, ULONGLONG ContigPa, SIZE_T Pages, ULONGLONG Attr)
{
    if (g_Cb0KernL1Va == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Off + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = ContigPa + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i != 0u || pa + PAGE_SIZE > (1ULL << 36)) return FALSE;
        if (g_Cb0KernL2 == NULL) {
            g_Cb0KernL2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (g_Cb0KernL2 == NULL) return FALSE;
            g_Cb0KernL2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL2->Pa);
            if (g_Cb0KernL2->Va == NULL) {
                ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
                g_Cb0KernL2 = NULL;
                return FALSE;
            }
            DmbSy();
            g_Cb0KernL1Va[0] = g_Cb0KernL2->Pa | 3ULL;
        }
        if (g_Cb0KernL2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) return FALSE;
            DmbSy();
            g_Cb0KernL2->Va[l2i] = l3Pa | 3ULL;
            g_Cb0KernL2->L3Va[l2i] = l3;
            g_Cb0KernL2->L3Pa[l2i] = l3Pa;
        }
        g_Cb0KernL2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy();
    return TRUE;
}

static BOOLEAN KernTtbr1MapMdlLocked(ULONGLONG Off, PMDL Mdl, SIZE_T Pages, ULONGLONG Attr)
{
    PPFN_NUMBER pfns;
    if (g_Cb0KernL1Va == NULL || Mdl == NULL) return FALSE;
    pfns = MmGetMdlPfnArray(Mdl);
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Off + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = ((ULONGLONG)pfns[p]) << PAGE_SHIFT;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i != 0u || pa + PAGE_SIZE > (1ULL << 36)) return FALSE;
        if (g_Cb0KernL2 == NULL) {
            g_Cb0KernL2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (g_Cb0KernL2 == NULL) return FALSE;
            g_Cb0KernL2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL2->Pa);
            if (g_Cb0KernL2->Va == NULL) {
                ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
                g_Cb0KernL2 = NULL;
                return FALSE;
            }
            DmbSy();
            g_Cb0KernL1Va[0] = g_Cb0KernL2->Pa | 3ULL;
        }
        if (g_Cb0KernL2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) return FALSE;
            DmbSy();
            g_Cb0KernL2->Va[l2i] = l3Pa | 3ULL;
            g_Cb0KernL2->L3Va[l2i] = l3;
            g_Cb0KernL2->L3Pa[l2i] = l3Pa;
        }
        g_Cb0KernL2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy();
    return TRUE;
}

static VOID KernTtbr1FreeLocked(VOID)
{
    if (g_Cb0KernL2 != NULL) {
        for (ULONG j = 0; j < 512u; j++) {
            if (g_Cb0KernL2->L3Va[j] != NULL) {
                FreeContig36Cached((PVOID)g_Cb0KernL2->L3Va[j], PAGE_SIZE);
            }
        }
        if (g_Cb0KernL2->Va != NULL) {
            FreeContig36Cached((PVOID)g_Cb0KernL2->Va, PAGE_SIZE);
        }
        ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
        g_Cb0KernL2 = NULL;
    }
    if (g_Cb0KernL1Va != NULL) {
        FreeContig36Cached((PVOID)g_Cb0KernL1Va, PAGE_SIZE);
        g_Cb0KernL1Va = NULL;
        g_Cb0KernL1Pa = 0ULL;
    }
}

/* GMU HFI + RSCC + PDC boot (Stage 5B) */
typedef struct { ULONG Iova, Pages, Off; } GMU_EXT;
static const GMU_EXT kGmuExtents[8] = {
#ifdef ADRENO_TARGET_UKE
    { 0x00004000u, 20u,  0u }, { 0x00100000u, 27u, 20u },
    { 0x00200000u, 19u, 47u }, { 0x00300000u, 37u, 66u },
    { 0x60000000u,  1u, 103u }, { 0x60001000u,  1u, 104u },
    { 0x60002000u,  4u, 105u }, { 0x60006000u,  4u, 109u },
#else
    { 0x00004000u, 17u,  0u }, { 0x00100000u,  9u, 17u },
    { 0x00200000u, 19u, 26u }, { 0x00300000u, 28u, 45u },
    { 0x60000000u,  1u, 73u }, { 0x60001000u,  1u, 74u },
    { 0x60002000u,  4u, 75u }, { 0x60006000u,  4u, 79u },
#endif
};

static BOOLEAN HfiSendWait(volatile ULONG * hfiVa, ULONG seq, ULONG msgId,
                           const ULONG *pay, ULONG words, PCSTR label)
{
    volatile ULONG *qh0 = hfiVa + 6u, *qh1 = hfiVa + 18u;
    volatile ULONG *d0 = hfiVa + 1024u, *d1 = hfiVa + 2048u;
    ULONG r0, w0, count = words + 1u, padded = (count + 3u) & ~3u, hdr;

    DmbSy();
    r0 = qh0[10]; w0 = qh0[11];
    if (r0 >= 1024u || w0 >= 1024u || ((r0 - w0 - 1u) & 1023u) < padded) return FALSE;
    hdr = (seq << 20) | (count << 8) | (msgId & 0xFFu);
    d0[w0] = hdr;
    for (ULONG i = 0; i < words; i++) d0[(w0 + 1u + i) & 1023u] = pay[i];
    for (ULONG i = count; i < padded; i++) d0[(w0 + i) & 1023u] = 0xFAFAFAFAu;
    DmbSy();
    qh0[11] = (w0 + padded) & 1023u;
    DmbSy();
    W32(g_Gmu, GMU_H2G_SET, 1u);

    for (ULONG poll = 0; poll < 5000u; poll++) {
        DmbSy();
        ULONG r1 = qh1[10], w1 = qh1[11];
        if (r1 >= 1024u || w1 >= 1024u) return FALSE;
        if (r1 == w1) {
            qh1[8] = 1u;
            DmbSy();
            /* GMU typically ACKs in 20-80 us; fast-poll first 2 ms to minimize g_HwLock hold time */
            StallUs((poll < 100u) ? 20u : 200u);
            continue;
        }
        ULONG rhdr = d1[r1], rcnt = (rhdr >> 8) & 0xFFu, rpad = (rcnt + 3u) & ~3u;
        ULONG pkt[19];
        if (rcnt < 3u || rcnt > 19u || rpad > ((w1 - r1) & 1023u)) return FALSE;
        for (ULONG i = 0; i < rcnt; i++) pkt[i] = d1[(r1 + i) & 1023u];
        DmbSy();
        qh1[10] = (r1 + rpad) & 1023u;
        DmbSy();
        if ((rhdr & 0xFFu) == 100u || ((rhdr >> 16) & 0xFu) != 1u) return FALSE;
        if ((pkt[1] >> 20) != seq) continue;
        if (pkt[2] != 0u) {
            LogPrint("hw: HFI %s err=0x%08x\n", label, pkt[2]);
            return FALSE;
        }
        return TRUE;
    }
    LogPrint("hw: HFI %s timeout\n", label);
    return FALSE;
}

static BOOLEAN BootPowerAndGmuLocked(PUCHAR fwBuf)
{
#ifndef ADRENO_TARGET_UKE
    CMD_DB_ARC cx, mx, mxc, gfx;
#endif
    ULONG fwLen = 0, br, cxGds, off = 0, fwVer;
    volatile ULONGLONG *ptL1, *ptL2Lo, *ptL2Hi, *ptL3L0, *ptL3L1, *ptL3H;
    volatile UCHAR * dataVa;
    volatile ULONG * hfiVa;
    ULONG hfiMsg[160];

    g_CmdDb  = MapIo(PA_CMD_DB, SZ_CMD_DB);
#ifndef ADRENO_TARGET_UKE
    g_Rsc    = MapIo(PA_APPS_RSC_DRV2, SZ_APPS_RSC_DRV2);
#endif
    g_Gcc    = MapIo(PA_GCC, SZ_GCC);
    g_Gpucc  = MapIo(PA_GPUCC, SZ_GPUCC);
    if (!g_CmdDb || !g_Gcc || !g_Gpucc) return FALSE;

    if ((R32(g_Gcc, GCC_GPU_BCR) & 1u) != 0) {
        LogPrint("hw: GCC_GPU_BCR asserted!\n");
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    /* If DispStart ran before uke-soc-arb was ready, ensure Display's mmcx.lvl
     * vote is armed before GPU/VPU/Camera rail traffic begins. */
    if (InterlockedCompareExchange(&g_DispArbWanted, 0, 0) != 0) {
        (void)HwSetDisplayMmcx(TRUE);
    }
    NTSTATUS arbSt = UkeArbConnectLocked(500u);
    if (NT_SUCCESS(arbSt)) arbSt = UkeArbRailsLocked(TRUE);
    if (!NT_SUCCESS(arbSt)) {
        g_BootFailure = arbSt;
        LogPrint("hw: uke-soc-arb bring-up failed %08x\n", arbSt);
        return FALSE;
    }
    SleepMs(2u);
#else
    if (g_Rsc != NULL) {
        if (CmdDbLookupArc("cx.lvl", &cx) && cx.Addr)   (void)RpmhWriteTcs0(cx.Addr, FindArcIdx(&cx, 0x100u));
        if (CmdDbLookupArc("mx.lvl", &mx) && mx.Addr)   (void)RpmhWriteTcs0(mx.Addr, FindArcIdx(&mx, 0x100u));
        if (CmdDbLookupArc("mxc.lvl", &mxc) && mxc.Addr)(void)RpmhWriteTcs0(mxc.Addr, FindArcIdx(&mxc, 0x100u));
        if (CmdDbLookupArc("gfx.lvl", &gfx) && gfx.Addr)(void)RpmhWriteTcs0(gfx.Addr, FindArcIdx(&gfx, 0x0C0u));
        SleepMs(2u);
    }
#endif

#ifdef ADRENO_TARGET_UKE
    g_UkeArb.ConfigClock = TRUE;
#endif
    if (!EnableBranch(g_Gcc, GCC_GPU_CFG_AHB_CBCR, TRUE, FALSE)) {
        LogPrint("hw: GCC_GPU_CFG_AHB_CBCR enable failed\n");
        return FALSE;
    }
    if ((R32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE) & 1u) == 0u) {
        W32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE, R32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE) | 1u);
    }
    if (!PollReg(g_Gcc, GCC_GPLL0_MODE, 0x80000000u, 0x80000000u, 500u)) {
        LogPrint("hw: GCC_GPLL0_MODE lock failed\n");
        return FALSE;
    }
    br = R32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE);
#ifdef ADRENO_TARGET_UKE
    if (br == MAXULONG) return FALSE;
    g_UkeArb.GccVotes = ~br & 0x00018000u;
#endif
    if ((br & 0x00018000u) != 0x00018000u) {
        W32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE, br | 0x00018000u);
        StallUs(10u);
    }

    cxGds = R32(g_Gpucc, GPUCC_CX_GDSCR);
#ifdef ADRENO_TARGET_UKE
    if (cxGds == MAXULONG) return FALSE;
    g_UkeArb.CxRequested = TRUE;
#endif
    if (cxGds & 1u) {
        W32(g_Gpucc, GPUCC_CX_GDSCR, cxGds & ~1u);
        StallUs(2u);
    }
    if (!PollReg(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL, 0x80000000u, 0x80000000u, 1500u) &&
        !PollReg(g_Gpucc, GPUCC_CX_GDSCR, 0x80000000u, 0x80000000u, 1500u)) {
        LogPrint("hw: GPUCC_CX_GDSC timeout cxGds=0x%08x hwCtrl=0x%08x bcr=0x%08x\n",
                 R32(g_Gpucc, GPUCC_CX_GDSCR), R32(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL),
                 R32(g_Gpucc, GPUCC_CX_BCR));
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    g_UkeArb.CxAccessible = TRUE;
#endif
    /* HW-gated / vote-only branches can report CLK_OFF until consumer traffic
     * begins; preserve v2.19.4.8 tolerance and let CxAxiGateOpen() be the
     * authoritative readiness gate. */
    if (!EnableBranch(g_Gpucc, GPUCC_HLOS1_VOTE_SMMU_CBCR, FALSE, FALSE))
        LogPrint("hw: warn GPUCC_HLOS1_VOTE_SMMU_CBCR=%08x\n", R32(g_Gpucc, GPUCC_HLOS1_VOTE_SMMU_CBCR));
    if (!EnableBranch(g_Gcc, GCC_GPU_MEMNOC_GFX_CBCR, TRUE, FALSE))
        LogPrint("hw: warn GCC_GPU_MEMNOC_GFX_CBCR=%08x\n", R32(g_Gcc, GCC_GPU_MEMNOC_GFX_CBCR));
    (void)EnableBranch(g_Gcc, GCC_GPU_SNOC_DVM_GFX_CBCR, FALSE, TRUE);
    (void)EnableBranch(g_Gcc, GCC_DDRSS_GPU_AXI_CBCR, FALSE, TRUE);

    (void)ProgramRcg(g_Gpucc, GPUCC_HUB_RCG_CMD, (5u << 8) | 5u | 0x00100000u);
    (void)EnableBranch(g_Gpucc, GPUCC_HUB_AON_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_HUB_CX_INT_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CRC_AHB_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_AHB_CBCR, FALSE, TRUE);
    (void)ProgramRcg(g_Gpucc, GPUCC_FF_RCG_CMD, (5u << 8) | 5u | 0x00100000u);
    (void)EnableBranch(g_Gpucc, GPUCC_CX_FF_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR, FALSE, FALSE);

#ifdef ADRENO_TARGET_UKE
    (void)ConfigLucidPll(GPUCC_PLL0_BASE, 0x1Au, 0x9000u, FALSE);
#else
    (void)ConfigLucidPll(GPUCC_PLL0_BASE, 0x1Eu, 0xBAAAu, FALSE);
#endif
    if (ConfigLucidPll(GPUCC_PLL1_BASE, 0x16u, 0xEAAAu, TRUE)) {
        (void)ProgramRcg(g_Gpucc, GPUCC_GMU_RCG_CMD, (3u << 8) | 3u | 0x00100000u);
    } else {
        LogPrint("hw: warn GPUCC_PLL1 lock mode=%08x\n", R32(g_Gpucc, GPUCC_PLL1_BASE + PLL_OFF_MODE));
    }
    (void)EnableBranch(g_Gpucc, GPUCC_CXO_AON_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_DEMET_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CXO_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CX_GMU_CBCR, FALSE, FALSE);

    if ((R32(g_Gpucc, GPUCC_GX_GDSCR) & 1u) == 0u) {
        W32(g_Gpucc, GPUCC_GX_GDSCR, R32(g_Gpucc, GPUCC_GX_GDSCR) | 1u);
        (void)PollReg(g_Gpucc, GPUCC_GX_CFG_GDSCR, 1u << 15, 1u << 15, 3000u);
    }
    SleepMs(2u);
    if (!CxAxiGateOpen()) {
        LogPrint("hw: CX AXI gate failed (hub=%08x hubCx=%08x ff=%08x memnoc=%08x cxo=%08x gmu=%08x)\n",
                 R32(g_Gpucc, GPUCC_HUB_AON_CBCR), R32(g_Gpucc, GPUCC_HUB_CX_INT_CBCR),
                 R32(g_Gpucc, GPUCC_CX_FF_CBCR), R32(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR),
                 R32(g_Gpucc, GPUCC_CXO_CBCR), R32(g_Gpucc, GPUCC_CX_GMU_CBCR));
        return FALSE;
    }

    g_Gmu    = MapIo(PA_GMU_CORE, SZ_GMU_CORE);
    g_CxMisc = MapIo(PA_CX_MISC, SZ_CX_MISC);
    g_Rscc   = MapIo(PA_RSCC, SZ_RSCC);
    g_Pdc    = MapIo(PA_GMU_PDC, SZ_GMU_PDC);
    g_Smmu   = MapIo(PA_KGSL_SMMU, SZ_KGSL_SMMU);
    g_Tsens2 = MapIo(PA_TSENS2, SZ_TSENS2);
    if (!g_Gmu || !g_CxMisc || !g_Rscc || !g_Pdc || !g_Smmu || !g_Tsens2) return FALSE;
    if (R32(g_Gmu, GMU_CM3_SYSRESET) != 1u || (R32(g_Smmu, CB2_OFF) & 1u) != 0) {
        LogPrint("hw: GMU or CB2 not clean at start (rst=%x cb2=%x)\n",
                 R32(g_Gmu, GMU_CM3_SYSRESET), R32(g_Smmu, CB2_OFF));
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    if (!HwLoadFwCachedLocked(A740_FW_GMU,
                              L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_gmu.bin",
                              L"\\??\\C:\\Users\\Public\\gen71100_gmu.bin",
                              fwBuf, 131072u, &fwLen, (BOOLEAN)(!g_ResumeNoDisk))) {
        LogPrint("hw: missing gen71100_gmu.bin\n");
        return FALSE;
    }
#else
    if (!HwLoadFwCachedLocked(A740_FW_GMU,
                              L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\gmu_gen70200.bin",
                              L"\\??\\C:\\Users\\Public\\gmu_gen70200.bin",
                              fwBuf, 131072u, &fwLen, (BOOLEAN)(!g_ResumeNoDisk))) {
        LogPrint("hw: missing gmu_gen70200.bin\n");
        return FALSE;
    }
#endif

    g_GmuPoolVa = AllocContig36(GMU_POOL_PAGES * PAGE_SIZE, &g_GmuPoolPa);
    if (g_GmuPoolVa == NULL) return FALSE;

    ptL1   = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x0000u);
    ptL2Lo = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x1000u);
    ptL2Hi = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x2000u);
    ptL3L0 = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x3000u);
    ptL3L1 = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x4000u);
    ptL3H  = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x5000u);

    ptL1[0] = (g_GmuPoolPa + 0x1000ULL) | 3ULL;
    ptL1[1] = (g_GmuPoolPa + 0x2000ULL) | 3ULL;
    ptL2Lo[0] = (g_GmuPoolPa + 0x3000ULL) | 3ULL;
    ptL2Lo[1] = (g_GmuPoolPa + 0x4000ULL) | 3ULL;
    ptL2Hi[256] = (g_GmuPoolPa + 0x5000ULL) | 3ULL;

    for (ULONG e = 0; e < 8u; e++) {
        for (ULONG p = 0; p < kGmuExtents[e].Pages; p++) {
            ULONGLONG va = (ULONGLONG)kGmuExtents[e].Iova + (ULONGLONG)p * PAGE_SIZE;
            ULONGLONG pa = g_GmuPoolPa + (6ULL + kGmuExtents[e].Off + p) * PAGE_SIZE;
            volatile ULONGLONG * l3 = ((va >> 21) == 0ULL) ? ptL3L0 :
                                     ((va >> 21) == 1ULL) ? ptL3L1 : ptL3H;
            l3[(va >> 12) & 0x1FFu] = pa | 0x0000000000000E03ULL;
        }
    }
    DmbSy();

    dataVa = (volatile UCHAR *)g_GmuPoolVa + 0x6000u;
#ifdef ADRENO_TARGET_UKE
    hfiVa = (volatile ULONG *)(dataVa + UKE_GMU_HFI_DATA_OFF * PAGE_SIZE);
#else
    hfiVa = (volatile ULONG *)(dataVa + 79u * PAGE_SIZE);
#endif

    while (off + 16u <= fwLen) {
        ULONG addr = Le32(fwBuf + off), blen = Le32(fwBuf + off + 4u);
        off += 16u;
        if (blen > fwLen - off || (addr & 3u) || (blen & 3u)) return FALSE;
        if (blen > 0u) {
            if (addr + blen <= 0x00004000u) {
                for (ULONG w = 0; w < blen; w += 4u) W32(g_Gmu, GMU_ITCM_OFF + addr + w, Le32(fwBuf + off + w));
            } else if (addr >= 0x10004000u && (addr - 0x10004000u) + blen <= 0x00004000u) {
                ULONG db = addr - 0x10004000u;
                for (ULONG w = 0; w < blen; w += 4u) W32(g_Gmu, GMU_DTCM_OFF + db + w, Le32(fwBuf + off + w));
#ifdef ADRENO_TARGET_UKE
            } else if (addr >= 0x00004000u && addr + blen <= UKE_GMU_ICACHE_END) {
#else
            } else if (addr >= 0x00004000u && addr + blen <= 0x00015000u) {
#endif
                volatile ULONG * dst = (volatile ULONG *)(dataVa + (addr - 0x00004000u));
                for (ULONG w = 0; w < blen; w += 4u) dst[w >> 2] = Le32(fwBuf + off + w);
            } else {
                return FALSE;
            }
        }
        off += blen;
    }
    DmbSy();

    hfiVa[1] = 168u; hfiVa[2] = 6u; hfiVa[3] = 12u; hfiVa[4] = 3u; hfiVa[5] = 3u;
    for (ULONG q = 0; q < 3u; q++) {
        volatile ULONG * qh = hfiVa + 6u + 12u * q;
        qh[0] = 1u; qh[1] = 0x60006000u + (q + 1u) * PAGE_SIZE;
        qh[2] = 0xA00u | q; qh[3] = 1024u; qh[6] = 1u; qh[7] = 1u; qh[8] = 1u;
    }
    DmbSy();

    /* Program KGSL-SMMU CB2 for GMU (SID 5, ASID 2) */
    W32(g_Smmu, 0x0C08u, (R32(g_Smmu, 0x0C08u) & ~0x30000u) | 0x20000u);
    {
        ULONG nsacr = R32(g_Smmu, 0x0010u);
        if (nsacr & (1u << 26)) W32(g_Smmu, 0x0010u, nsacr & ~(1u << 26));
    }
    W32(g_Smmu, 0x0070u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, 0x0074u, 1000u)) return FALSE;
    W32(g_Smmu, 0x0000u, (R32(g_Smmu, 0x0000u) & ~0x00C0FC37u) | 0x00C00406u);

    W32(g_Smmu, CB2_OFF + 0x000u, 0u);
    W32(g_Smmu, CB2_OFF + 0x004u, 0x0000032Bu);
    W32(g_Smmu, CB2_OFF + 0x610u, 2u);
    W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, 0x1808u, 1u);
    W32(g_Smmu, 0x1008u, 0x0001F300u);
    W32(g_Smmu, CB2_OFF + 0x010u, 0x00038071u);
    W32(g_Smmu, CB2_OFF + 0x030u, 0x00803519u);
    W64(g_Smmu, CB2_OFF + 0x020u, g_GmuPoolPa | (2ULL << 48));
    W64(g_Smmu, CB2_OFF + 0x028u, (2ULL << 48));
    W32(g_Smmu, CB2_OFF + 0x038u, 0xF404FF44u);
    W32(g_Smmu, CB2_OFF + 0x03Cu, 0x0000EFE4u);
    W32(g_Smmu, CB2_OFF + 0x058u, R32(g_Smmu, CB2_OFF + 0x058u) & 0xC00001FEu);
    W32(g_Smmu, CB2_OFF + 0x610u, 2u);
    W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, CB2_OFF + 0x000u, 0x00C00067u);
    W32(g_Smmu, 0x0808u, 0x80000005u);
    W32(g_Smmu, 0x0C08u, 0x00000302u);
    g_Cb2Active = TRUE;

    W32(g_Gmu, GMU_G2H_INTR_MASK, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_AO_HOST_INTR_MASK, 0x7Fu);
    W32(g_Gmu, GMU_G2H_INTR_CLEAR, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_AO_HOST_INTR_CLR, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_RPMH_CTRL, 1u);
    W32(g_Gmu, GMU_RPMH_HYST_CTRL, 1u);
    W32(g_CxMisc, CX_MISC_TCM_RET_CNTL, 1u);
    W32(g_Gmu, GMU_AO_AHB_FENCE_RANGE_0, 0x80C808A0u);
    W32(g_Gmu, GMU_CM3_CFG, 0x4052u);
    W32(g_Gmu, GMU_GENERAL_9, 0u);
    W32(g_Gmu, GMU_GENERAL_10, A740_GMU_CHIP_ID);
    W32(g_Gmu, GMU_GENERAL_8, 0x60002003u);
    W32(g_Gmu, GMU_SYS_BUS_CONFIG, 1u);
    W32(g_Gmu, GMU_ICACHE_CONFIG, 1u);
    W32(g_Gmu, GMU_DCACHE_CONFIG, 1u);

#ifdef ADRENO_TARGET_UKE
    if (A740ScmShouldSkip(A740_SCM_GPU_INIT_REGS_FID, g_SmcSkipFid1, g_SmcSkipFid2)) {
        LogPrint("hw: GPU_INIT_REGS (0x42002801) explicitly skipped by service configuration\n");
    } else {
        ULONGLONG r0 = ~0ULL, r1 = 0ULL;
        A732_PAS_LOCK gpuInit;
        if (!A732EnterPas(&gpuInit, A740_SCM_GPU_INIT_REGS_FID)) return FALSE;
        BOOLEAN completed = ScmCall64(A740_SCM_GPU_INIT_REGS_FID, 1ULL,
                                      UKE_QCOM_SCM_GPU_ALWAYS_EN_REQ | UKE_QCOM_SCM_GPU_BCL_EN_REQ,
                                      0ULL, 0ULL, 0ULL, &r0, &r1);
        A732LeavePas(&gpuInit);
        LogPrint("hw: QCOM_SCM_SVC_GPU_INIT_REGS(3) r0=%llx r1=%llx\n", r0, r1);
        if (!completed || r0 != 0ULL) return FALSE;
    }
#endif

    fwVer = R32(g_Gmu, GMU_DTCM_VERSION_OFF);
    W32(g_Gmu, GMU_CM3_FW_INIT_RESULT, 0u);
    W32(g_Gmu, GMU_CM3_BOOT_CONFIG, 2u);
    W32(g_Gmu, GMU_HFI_QTBL_ADDR, 0x60006000u);
    W32(g_Gmu, GMU_HFI_QTBL_INFO, 1u);
    W32(g_Gmu, GMU_CM3_SYSRESET, 0u);

    {
        ULONG rmask = (fwVer <= 0x20010004u) ? 0xFFFFFFFFu : 0x1FFu;
        ULONG rwant = (fwVer <= 0x20010004u) ? 0xBABEFACEu : 0x100u;
        BOOLEAN ok = FALSE;
        for (ULONG ms = 0; ms < 500u; ms++) {
            if ((R32(g_Gmu, GMU_CM3_FW_INIT_RESULT) & rmask) == rwant) { ok = TRUE; break; }
            SleepMs(1u);
        }
        if (!ok) {
            LogPrint("hw: CM3 init timeout res=0x%08x\n", R32(g_Gmu, GMU_CM3_FW_INIT_RESULT));
            return FALSE;
        }
    }

    /* PDC + RSCC GEN7 ucode */
    W32(g_Pdc, PDC_GPU_SEQ_START_ADDR, 0u);
    W32(g_Pdc, PDC_GPU_ENABLE_PDC, 0x80000001u);
    W32(g_Rscc, RSCC_RSC_STATUS0_DRV0, 1u << 24);
    {
        static const ULONG kRscPairs[][2] = {
            { 0x002Cu, 1u }, { 0x0038u, 0u }, { 0x0034u, 0u }, { 0x0040u, 0u },
            { 0x003Cu, 0u }, { 0x0048u, 0x80000021u }, { 0x0044u, 0u }, { 0x0400u, 0u },
            { 0x0020u, 0x4520u }, { 0x0024u, 0x4510u }, { 0x0028u, 0x4514u },
        };
        static const ULONG kRscSeq[5] = {
            0xEAAAE5A0u, 0xE1A1EBABu, 0xA2E0A581u, 0xECAC82E2u, 0x0020EDADu
        };
        for (ULONG i = 0; i < RTL_NUMBER_OF(kRscPairs); i++) W32(g_Rscc, kRscPairs[i][0], kRscPairs[i][1]);
        for (ULONG i = 0; i < 5u; i++) W32(g_Rscc, RSCC_SEQ_MEM_0_DRV0 + i * 4u, kRscSeq[i]);
    }

    W32(g_Gmu, GMU_HFI_INIT, 1u);
    if (!PollReg(g_Gmu, GMU_HFI_CTRL_STATUS, 1u, 1u, 200000u)) {
        LogPrint("hw: HFI_INIT timeout\n");
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    /* SM7675 / Adreno 732 dynamic CMD-DB HFI tables + ACD */
    {
        UKE_CMDDB_RAW_ENTRY gfxRaw, gmxcRaw, cxRaw, mxRaw, cn0Raw;
        UKE_BCM_POLICY bcms[3];
        ULONG gxLvls[10], mvLvls[3], gv[10], mv[3];
        ULONG ddrWaitMask = 0u;
        if (!UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "gfx.lvl", &gfxRaw) ||
            !UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "cx.lvl", &cxRaw) ||
            !UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "mx.lvl", &mxRaw) ||
            !UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "CN0", &cn0Raw) || cn0Raw.Addr == 0u) {
            LogPrint("hw: UKE CMD-DB ARC/CN0 lookup failed\n");
            return FALSE;
        }
        if ((!UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "gmxc.lvl", &gmxcRaw) || gmxcRaw.AuxLen < 2u) &&
            (!UkeCmdDbLookupRaw(g_CmdDb, SZ_CMD_DB, "mxc.lvl", &gmxcRaw) || gmxcRaw.AuxLen < 2u)) {
            gmxcRaw = mxRaw;
        }
        for (ULONG i = 0; i < 10u; i++) gxLvls[i] = kUkeGpuOpps[i].Level;
        for (ULONG i = 0; i < 3u; i++)  mvLvls[i] = kUkeGmuOppLvl[i];
        if (!UkeComputeArcVotes(gxLvls, 10u, &gfxRaw, &gmxcRaw, gv) ||
            !UkeComputeArcVotes(mvLvls, 3u, &cxRaw, &mxRaw, mv)) {
            LogPrint("hw: UKE ARC vote compute failed\n");
            return FALSE;
        }
        if (!UkeBuildBcmPolicy(g_CmdDb, SZ_CMD_DB, "SH0", 16u, 0u, 0u, 0u, &bcms[0]) ||
            !UkeBuildBcmPolicy(g_CmdDb, SZ_CMD_DB, "MC0", 4u, 0u, 0u, 0u, &bcms[1]) ||
            !UkeBuildBcmPolicy(g_CmdDb, SZ_CMD_DB, "ACV", 0u, 1u, 8u, 16500000u, &bcms[2])) {
            LogPrint("hw: UKE CMD-DB BCM lookup failed\n");
            return FALSE;
        }
        for (ULONG j = 0; j < 3u; j++) {
            if (j + 1u == 3u || bcms[j].Vcd != bcms[j + 1u].Vcd) {
                ddrWaitMask |= (1u << j);
            }
        }

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = 10u; hfiMsg[1] = 3u;
        for (ULONG i = 0; i < 10u; i++) {
            hfiMsg[2u + 3u * i] = gv[i];
            hfiMsg[3u + 3u * i] = 0xFFFFFFFFu;
            hfiMsg[4u + 3u * i] = (ULONG)(kUkeGpuOpps[i].Hz / 1000ULL);
        }
        for (ULONG i = 0; i < 3u; i++) {
            hfiMsg[50u + 2u * i] = mv[i];
            hfiMsg[51u + 2u * i] = (ULONG)(kUkeGmuOppHz[i] / 1000ULL);
        }
        if (!HfiSendWait(hfiVa, 1u, 4u, hfiMsg, 58u, "PERF_TBL")) return FALSE;

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = 7u; hfiMsg[1] = 1u; hfiMsg[2] = 3u;
        hfiMsg[3] = 1u; hfiMsg[4] = ddrWaitMask;
        hfiMsg[5] = cn0Raw.Addr;
        hfiMsg[11] = 0x40000000u;
        hfiMsg[17] = 0x60000001u;
        for (ULONG j = 0; j < 3u; j++) hfiMsg[23u + j] = bcms[j].Address;
        for (ULONG i = 0; i < 7u; i++) {
            for (ULONG j = 0; j < 3u; j++) {
                BOOLEAN commit = (j + 1u == 3u || bcms[j].Vcd != bcms[j + 1u].Vcd);
                ULONG data = commit ? 0x40000000u : 0u;
                if (kUkeBwKbps[i] != 0u) {
                    data |= 0x20000000u;
                    if (bcms[j].Fixed) {
                        if (bcms[j].PerfModeKbps != 0u && kUkeBwKbps[i] >= bcms[j].PerfModeKbps) {
                            data |= bcms[j].PerfMode;
                        }
                    } else {
                        ULONGLONG peak = ((ULONGLONG)kUkeBwKbps[i] * bcms[j].Width) / bcms[j].BusWidth;
                        peak = (peak * 1000ULL) / bcms[j].Unit;
                        ULONG vote = (peak > 0x3FFFull) ? 0x3FFFu : (peak ? (ULONG)peak : 1u);
                        data |= (vote << 14) | vote;
                    }
                }
                hfiMsg[31u + 8u * i + j] = data;
            }
        }
        if (!HfiSendWait(hfiVa, 2u, 3u, hfiMsg, 159u, "BW_TBL")) return FALSE;

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = 12u; hfiMsg[1] = 1u; hfiMsg[2] = 0u;
        if (HfiSendWait(hfiVa, 3u, 11u, hfiMsg, 3u, "ACD_ENABLE")) {
            RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
            hfiMsg[0] = 1u; hfiMsg[1] = 0x3FEu; hfiMsg[2] = 1u; hfiMsg[3] = 9u;
            for (ULONG i = 1; i < 10u; i++) {
                hfiMsg[4u + (i - 1u)] = kUkeGpuOpps[i].AcdVal;
            }
            if (!HfiSendWait(hfiVa, 4u, 7u, hfiMsg, 36u, "ACD_TABLE")) {
                LogPrint("hw: UKE HFI ACD_TABLE declined by GMU, continuing without ACD\n");
            }
        } else {
            LogPrint("hw: UKE HFI ACD_ENABLE declined by GMU, continuing without ACD\n");
        }

        hfiMsg[0] = 0u;
        if (!HfiSendWait(hfiVa, 5u, 14u, hfiMsg, 1u, "CORE_START")) return FALSE;
        if (!HfiSendWait(hfiVa, 6u, 10u, hfiMsg, 0u, "START")) return FALSE;
        hfiMsg[0] = 1u; hfiMsg[1] = 1u; hfiMsg[2] = 1u;
        if (!HfiSendWait(hfiVa, 7u, 30u, hfiMsg, 3u, "DCVS_VOTE")) return FALSE;
        hfiMsg[0] = 1u; hfiMsg[1] = 9u; hfiMsg[2] = 6u;
        BOOLEAN turboOk = HfiSendWait(hfiVa, 8u, 30u, hfiMsg, 3u, "DCVS_VOTE_TURBO");
        if (!turboOk) {
            LogPrint("hw: DCVS_VOTE_TURBO(9,6) failed, keeping initial vote\n");
        }
        g_IfpcEnabled = FALSE;
        g_HfiVa = hfiVa;
        g_HfiSeq = 10u;
        InterlockedExchange(&g_CurrentFState, 0);
        InterlockedExchange(&g_DcvsOppIdx, turboOk ? (LONG)(A740_ACTIVE_OPP_COUNT - 1u) : 0L);
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)(turboOk ? kUkeGpuOpps[9].Hz : kUkeGpuOpps[1].Hz));
        LogPrint("hw: UKE GMU HFI/ACD ready gv1=%x gv9=%x sh0=%x mc0=%x acv=%x cn0=%x mask=%x PLL0 L=%x\n",
                 gv[1], gv[9], bcms[0].Address, bcms[1].Address, bcms[2].Address, cn0Raw.Addr,
                 ddrWaitMask, R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_L_VAL));
    }
#else
    /* HFI startup sequence (exact mainline a6xx_hfi.c: a6xx_hfi_start):
     * PERF_TBL -> BW_TBL -> ACD (FEATURE_CTRL + MSG_ACD) -> CORE_START -> START -> DCVS_VOTE */
    {
        static const ULONG kGv[10] = { 0u,3408385u,3408385u,3670530u,3932675u,4194820u,5243653u,8389382u,9438215u,12583944u };
        static const ULONG kGk[10] = { 0u,124800u,220000u,295000u,348000u,401000u,475000u,550000u,615000u,680000u };
        static const ULONG kMv[3]  = { 0u,4194818u,8389379u };
        /* Mainline sm8550.dtsi gmu_opp_table: {0, 200000, 500000} kHz */
        static const ULONG kMk[3]  = { 0u,200000u,500000u };
        /* Mainline sm8550.dtsi opp-peak-kBps + intermediate steps (kBps -> 14-bit BCM vote_x & vote_y) */
        static const ULONG kBwKbps[10] = {
            0u, 2136718u, 3000000u, 6074218u, 6671875u,
            8171875u, 10687500u, 12449218u, 14398437u, 16500000u
        };
        CMD_DB_BCM bcmSh0, bcmMc0, bcmAcv;
        ULONG sh0Addr = 327684u, mc0Addr = 327680u, acvAddr = 327784u;
        ULONG sh0Unit = 1050000u, mc0Unit = 1050000u;
        USHORT sh0Width = 16u, mc0Width = 4u;
        UCHAR sh0Vcd = 0u, mc0Vcd = 1u, acvVcd = 2u;
        ULONG ddrWaitMask = 0u;
        BOOLEAN acdEnabled = FALSE;

        if (CmdDbLookupBcm("SH0", &bcmSh0) && bcmSh0.Addr != 0u &&
            bcmSh0.Unit >= 1000u && bcmSh0.Width >= 1u && bcmSh0.Width <= 64u) {
            sh0Addr = bcmSh0.Addr; sh0Unit = bcmSh0.Unit; sh0Width = bcmSh0.Width; sh0Vcd = bcmSh0.Vcd;
        }
        if (CmdDbLookupBcm("MC0", &bcmMc0) && bcmMc0.Addr != 0u &&
            bcmMc0.Unit >= 1000u && bcmMc0.Width >= 1u && bcmMc0.Width <= 64u) {
            mc0Addr = bcmMc0.Addr; mc0Unit = bcmMc0.Unit; mc0Width = bcmMc0.Width; mc0Vcd = bcmMc0.Vcd;
        }
        if (CmdDbLookupBcm("ACV", &bcmAcv) && bcmAcv.Addr != 0u) {
            acvAddr = bcmAcv.Addr; acvVcd = bcmAcv.Vcd;
        }
        if (sh0Vcd != mc0Vcd) ddrWaitMask |= (1u << 0);
        if (mc0Vcd != acvVcd) ddrWaitMask |= (1u << 1);
        ddrWaitMask |= (1u << 2);

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = 10u; hfiMsg[1] = 3u;
        for (ULONG i = 0; i < 10u; i++) {
            hfiMsg[2u + 3u * i] = kGv[i]; hfiMsg[3u + 3u * i] = 0xFFFFFFFFu; hfiMsg[4u + 3u * i] = kGk[i];
        }
        for (ULONG i = 0; i < 3u; i++) { hfiMsg[50u + 2u * i] = kMv[i]; hfiMsg[51u + 2u * i] = kMk[i]; }
        if (!HfiSendWait(hfiVa, 1u, 4u, hfiMsg, 58u, "PERF_TBL")) return FALSE;

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = 10u; hfiMsg[1] = 1u; hfiMsg[2] = 3u; hfiMsg[3] = 1u; hfiMsg[4] = ddrWaitMask;
        hfiMsg[5] = 327736u; hfiMsg[11] = 1073741824u; hfiMsg[17] = 1610612737u;
        hfiMsg[23] = sh0Addr; hfiMsg[24] = mc0Addr; hfiMsg[25] = acvAddr;
        for (ULONG i = 0; i < 10u; i++) {
            uint32_t ddrCmds[3];
            A740BuildDdrBwEntry(kBwKbps[i],
                                sh0Unit, sh0Width, sh0Vcd,
                                mc0Unit, mc0Width, mc0Vcd,
                                acvVcd, ddrCmds);
            hfiMsg[31u + 8u * i + 0u] = ddrCmds[0];
            hfiMsg[31u + 8u * i + 1u] = ddrCmds[1];
            hfiMsg[31u + 8u * i + 2u] = ddrCmds[2];
        }
        if (!HfiSendWait(hfiVa, 2u, 3u, hfiMsg, 159u, "BW_TBL")) return FALSE;

        /* Mainline a6xx_hfi.c:866-889 a6xx_hfi_enable_acd():
         * 1. HFI_H2F_FEATURE_CTRL (msg 11) with HFI_FEATURE_ACD (12), enable=1, data=0
         * 2. HFI_H2F_MSG_ACD (msg 7) with 36-word a6xx_hfi_acd_table payload (sm8550.dtsi OPPs 2..9)
         * Non-fatal fallback if GMU firmware declines ACD on a host without AOSS QMP notification. */
        hfiMsg[0] = A740_HFI_FEATURE_ACD; hfiMsg[1] = 1u; hfiMsg[2] = 0u;
        if (HfiSendWait(hfiVa, 3u, A740_HFI_H2F_MSG_FEATURE_CTRL, hfiMsg, 3u, "FEATURE_ACD")) {
            uint32_t acdPay[A740_HFI_ACD_PAYLOAD_DWORDS];
            A740BuildSm8550AcdPayload(acdPay);
            for (ULONG i = 0u; i < A740_HFI_ACD_PAYLOAD_DWORDS; i++) {
                hfiMsg[i] = acdPay[i];
            }
            if (HfiSendWait(hfiVa, 4u, A740_HFI_H2F_MSG_ACD, hfiMsg, A740_HFI_ACD_PAYLOAD_DWORDS, "ACD_TBL")) {
                acdEnabled = TRUE;
            } else {
                LogPrint("hw: HFI ACD_TBL declined by GMU, continuing without ACD\n");
            }
        } else {
            LogPrint("hw: HFI FEATURE_ACD declined by GMU, continuing without ACD\n");
        }

        hfiMsg[0] = 0u;
        if (!HfiSendWait(hfiVa, 5u, 14u, hfiMsg, 1u, "CORE_START")) return FALSE;
        if (!HfiSendWait(hfiVa, 6u, 10u, hfiMsg, 0u, "START")) return FALSE;
        hfiMsg[0] = 1u; hfiMsg[1] = 1u; hfiMsg[2] = 1u;
        if (!HfiSendWait(hfiVa, 7u, 30u, hfiMsg, 3u, "DCVS_VOTE")) return FALSE;
        hfiMsg[0] = 1u; hfiMsg[1] = 9u; hfiMsg[2] = 9u;
        if (!HfiSendWait(hfiVa, 8u, 30u, hfiMsg, 3u, "DCVS_VOTE_TURBO")) {
            LogPrint("hw: DCVS_VOTE_TURBO(9,9) failed, keeping initial vote\n");
        }
        /* Mainline Linux a7xx_catalog.c (0x43050a01 Adreno 740): ADRENO_QUIRK_IFPC is NOT set.
         * Power savings use HWCG (a740_hwcg) + devfreq simple_ondemand (220..680 MHz) +
         * inactive idle drop (124.8 MHz / bw=1, ACV perfmode=0) + S0ix F2. */
        g_IfpcEnabled = FALSE;
        g_HfiVa = hfiVa;
        g_HfiSeq = 10u;
        InterlockedExchange(&g_CurrentFState, 0);
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)A740_MAX_FREQ_HZ);
        LogPrint("hw: GMU PLL0 mode=0x%08x op=0x%08x L=0x%08x alpha=0x%08x ifpc=%u acd=%u bcm(SH0=%u/%u/%u MC0=%u/%u/%u)\n",
                 R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_MODE),
                 R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_OPMODE),
                 R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_L_VAL),
                 R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_ALPHA_VAL),
                 g_IfpcEnabled ? 1u : 0u, acdEnabled ? 1u : 0u,
                 sh0Unit, (ULONG)sh0Width, (ULONG)sh0Vcd,
                 mc0Unit, (ULONG)mc0Width, (ULONG)mc0Vcd);
    }
#endif

    W32(g_Gmu, GMU_H2G_SET, 1u << 30);
    g_OobHeld = TRUE;
    if (!PollReg(g_Gmu, GMU_G2H_INTR_INFO, 1u << 31, 1u << 31, 20000u)) {
        LogPrint("hw: OOB_REQUEST timeout\n");
        return FALSE;
    }
    W32(g_Gmu, GMU_G2H_INTR_CLEAR, 1u << 31);
    if (!GxAxiGateOpen()) {
        LogPrint("hw: GX AXI gate failed to open after OOB\n");
        return FALSE;
    }
    g_Kgsl = MapIo(PA_KGSL, SZ_KGSL);
    if (g_Kgsl == NULL) return FALSE;
    /* First GX access after OOB: quiet any inherited RBBM state before CP bring-up. */
    ULONG bootMask = KgslR32(A740_RBBM_INT_MASK);
    ULONG bootStatus = KgslR32(A740_RBBM_INT_STATUS);
    BOOLEAN masked = HwMaskRbbmIrqs();
    LogPrint("hw: initial RBBM mask=0x%08x status=0x%08x masked=%u offlineIsr=%ld\n",
             bootMask, bootStatus, (ULONG)masked, InterlockedCompareExchange(&g_IsrOfflineHandled, 0, 0));
    return masked;
}

/* A740 HwInit register tables (pinned SM8550 values) */
static const ULONG kA740Gbif[5][2] = {
    {0x3C03u, 0x00071620u}, {0x3C04u, 0x00071620u},
    {0x3C05u, 0x00071620u}, {0x3C06u, 0x00071620u}, {0x0011u, 0x02120212u},
};
static const ULONG kA740AoHwcg[3][2] = {
    {0x23B09u, 0x00020202u}, {0x23B0Au, 0x00010111u}, {0x23B0Bu, 0x00005555u},
};
static const ULONG kA740Hwcg[54][2] = {
    {0x00B0u,0x02222222u},{0x00B4u,0x22022222u},{0x00BCu,0x003CF3CFu},{0x00B8u,0x00000080u},
    {0x00C0u,0x22222220u},{0x00C4u,0x22222222u},{0x00C8u,0x22222222u},{0x00CCu,0x00222222u},
    {0x00E0u,0x77777777u},{0x00E4u,0x77777777u},{0x00E8u,0x77777777u},{0x00ECu,0x00077777u},
    {0x00D0u,0x11111111u},{0x00D4u,0x11111111u},{0x00D8u,0x11111111u},{0x00DCu,0x00011111u},
    {0x010Bu,0x22222222u},{0x010Cu,0x00222222u},{0x0110u,0x00000444u},{0x010Fu,0x00000222u},
    {0x00F0u,0x22222222u},{0x00F4u,0x01002222u},{0x00F8u,0x00002220u},{0x0100u,0x44000F00u},
    {0x0104u,0x25222022u},{0x0105u,0x00555555u},{0x0106u,0x00000011u},{0x0107u,0x00440044u},
    {0x0108u,0x04222222u},{0x0286u,0x00000222u},{0x0285u,0x00222222u},{0x0114u,0x02222223u},
    {0x0111u,0x00222222u},{0x0288u,0x00222222u},{0x0287u,0x00002222u},{0x010Au,0x00000000u},
    {0x0116u,0x04104004u},{0x0113u,0x00000000u},{0x0109u,0x00000000u},{0x0115u,0x00000200u},
    {0x0112u,0x00000000u},{0x011Bu,0x00002222u},{0x011Cu,0x00000000u},{0x011Du,0x00000000u},
    {0x0284u,0x55555552u},{0x012Fu,0x00000000u},{0x0260u,0x00000222u},{0x00AEu,0x8AA8AA82u},
    {0x0533u,0x00000182u},{0x0044u,0x00000000u},{0x0042u,0x00000000u},{0x0118u,0x00000222u},
    {0x0119u,0x00000111u},{0x011Au,0x00000555u},
};
static const ULONG kA740Protect[45][2] = {
    {0x0850u,0x13FC0000u},{0x0851u,0x0160050Bu},{0x0852u,0x8000050Eu},
    {0x0853u,0x80000510u},{0x0854u,0x80000534u},{0x0855u,0x027405FBu},
    {0x0856u,0x87A40699u},{0x0857u,0x802008A0u},{0x0858u,0x809008ABu},
    {0x0859u,0x05C008D0u},{0x085Au,0x81340900u},{0x085Bu,0x82C8098Du},
    {0x085Cu,0x86F80A41u},{0x085Du,0x80040DF0u},{0x085Eu,0x80000E01u},
    {0x085Fu,0x80200E07u},{0x0860u,0x830C3C00u},{0x0861u,0x7FFC3CC4u},
    {0x0862u,0x873C8630u},{0x0863u,0x80008E00u},{0x0864u,0x80008E08u},
    {0x0865u,0x807C8E50u},{0x0866u,0x8A008E80u},{0x0867u,0x876C9624u},
    {0x0868u,0x80009E40u},{0x0869u,0x80349E64u},{0x086Au,0x861C9E78u},
    {0x086Bu,0x873CA630u},{0x086Cu,0x8000AE02u},{0x086Du,0x803CAE50u},
    {0x086Eu,0x800CAE66u},{0x086Fu,0x800CAE6Fu},{0x0870u,0x800CB604u},
    {0x0871u,0xBFFCEC00u},{0x0872u,0x7FFCFC00u},{0x0873u,0x814D8400u},
    {0x0874u,0x00118454u},{0x0875u,0xFFFD8459u},{0x0876u,0xFFFDA459u},
    {0x0877u,0xFFFDC459u},{0x0878u,0x910DF400u},{0x0879u,0x01EDF844u},
    {0x087Au,0x8001F860u},{0x087Bu,0x80A9F878u},{0x087Fu,0x8001F8C0u},
};
/* Mainline Linux a7xx_catalog.c:191-208 a7xx_pwrup_reglist_regs (16 static regs) */
static const ULONG kA740Preempt[16] = {
    0x0E09u,0x0E0Au,0x0E07u,0x0E08u,0x0E0Bu,0x0E0Cu,0x0E0Du,0x0E0Eu,
    0x0E17u,0x0E01u,0x8E08u,0x8E28u,0x8E50u,0x0E3Au,0x0E19u,0xB604u,
};

static uint32_t LlccRd0(void *ctx, uint32_t off)   { (void)ctx; return R32(g_Llcc0, off); }
static uint32_t LlccRdBc(void *ctx, uint32_t off)  { (void)ctx; return R32(g_LlccBcast, off); }
static void     LlccWrBc(void *ctx, uint32_t off, uint32_t v) { (void)ctx; W32(g_LlccBcast, off, v); }
static uint32_t LlccRdAnd(void *ctx, uint32_t off) { (void)ctx; return R32(g_LlccBcastAnd, off); }
static void     LlccStall(void *ctx, uint32_t us)  { (void)ctx; StallUs(us); }
#ifdef ADRENO_TARGET_UKE
static uint32_t LlccRdBank(void *ctx, uint32_t bank, uint32_t off)
{
    (void)ctx;
    if (bank >= SM7675_LLCC_MAX_BANKS || g_LlccBanks[bank] == NULL) {
        return 0u;
    }
    return R32(g_LlccBanks[bank], off);
}
#endif

static VOID HwLlcActivateLocked(VOID)
{
    A740_LLCC_OPS ops;
    A740_LLCC_STATE st;
    ULONG sc0 = 0u, sc1 = 0u;

    if (g_Llcc0 == NULL)        g_Llcc0        = MapIo(A740_PA_LLCC0, A740_SZ_LLCC_MMIO);
    if (g_LlccBcast == NULL)    g_LlccBcast    = MapIo(A740_PA_LLCC_BCAST, A740_SZ_LLCC_MMIO);
#ifdef ADRENO_TARGET_UKE
    g_LlccBanks[0] = g_Llcc0;
    if (g_Llcc0 == NULL || g_LlccBcast == NULL) {
        LogPrint("hw: SM7675 LLCC MMIO map failed (llcc0=%p bcast=%p)\n", g_Llcc0, g_LlccBcast);
        return;
    }
    {
        ULONG nb = (R32(g_Llcc0, LLCC_COMMON_STATUS0) >> LLCC_LB_CNT_SHIFT) & LLCC_LB_CNT_MASK;
        if (nb > SM7675_LLCC_MAX_BANKS) nb = SM7675_LLCC_MAX_BANKS;
        for (ULONG b = 1u; b < nb; b++) {
            if (g_LlccBanks[b] == NULL) {
                g_LlccBanks[b] = MapIo(A740_PA_LLCC0 + (ULONGLONG)b * SM7675_PA_LLCC_BANK_STRIDE,
                                       A740_SZ_LLCC_MMIO);
            }
            if (g_LlccBanks[b] == NULL) {
                LogPrint("hw: SM7675 LLCC bank%u MMIO map failed\n", b);
                return;
            }
        }
    }
#else
    if (g_LlccBcastAnd == NULL) g_LlccBcastAnd = MapIo(A740_PA_LLCC_BCAST_AND, A740_SZ_LLCC_MMIO);
    if (g_Llcc0 == NULL || g_LlccBcast == NULL) {
        LogPrint("hw: SM8550 LLCC MMIO map failed (llcc0=%p bcast=%p)\n", g_Llcc0, g_LlccBcast);
        return;
    }
#endif

    ops.Ctx          = NULL;
    ops.ReadLlcc0    = LlccRd0;
    ops.ReadBcast    = LlccRdBc;
    ops.WriteBcast   = LlccWrBc;
    ops.ReadBcastAnd = (g_LlccBcastAnd != NULL) ? LlccRdAnd : NULL;
    ops.StallUs      = LlccStall;
#ifdef ADRENO_TARGET_UKE
    ops.ReadBank     = LlccRdBank;
#else
    ops.ReadBank     = NULL;
#endif
    RtlZeroMemory(&st, sizeof(st));

    if (A740LlcInitAndActivate(&ops, &st)) {
        KgslW32(A740_REG_GBIF_SCACHE_CNTL1, A740LlcGbifCntl1(A740_LLCC_SLICE_GPU));
        KgslW32(A740_REG_GBIF_SCACHE_CNTL0, A740LlcGbifCntl0(A740_LLCC_SLICE_GPU));
        DsbSy();
        sc0 = KgslR32(A740_REG_GBIF_SCACHE_CNTL0);
        sc1 = KgslR32(A740_REG_GBIF_SCACHE_CNTL1);
        g_LlccGpuActive = TRUE;
        g_LlccHtwActive = (st.HtwActive != 0) ? TRUE : FALSE;
    } else {
        g_LlccGpuActive = FALSE;
        g_LlccHtwActive = FALSE;
    }

    LogPrint("hw: %s LLCC ver=0x%08x banks=%u gpu(a0=%x a1=%x a2=%x prog=%d st=%x->%x act=%d) "
             "htw(a1=%x prog=%d st=%x->%x act=%d) scache=0x%08x/0x%08x\n",
#ifdef ADRENO_TARGET_UKE
             "SM7675",
#else
             "SM8550",
#endif
             st.Version, st.NumBanks,
             st.GpuAttr0, st.GpuAttr1, st.GpuAttr2, st.GpuProgrammed,
             st.GpuStatusBefore, st.GpuStatusAfter, st.GpuActive,
             st.HtwAttr1, st.HtwProgrammed,
             st.HtwStatusBefore, st.HtwStatusAfter, st.HtwActive,
             sc0, sc1);
}

static BOOLEAN ProgramA740AndStartCpLocked(PUCHAR fwBuf)
{
    ULONG zapLen = 0;

    KgslW32(0x3C45u, 0u);
    KgslW32(0x0016u, 0u);
    KgslW32(0xF803u, 0u); KgslW32(0xF800u, 0u); KgslW32(0xF801u, 0u); KgslW32(0xF802u, 0u);

    for (ULONG i = 0; i < 3u; i++) GmuDwW32(kA740AoHwcg[i][0], kA740AoHwcg[i][1]);
    if (KgslR32(0x00AEu) != 0x8AA8AA82u) {
        for (ULONG i = 0; i < 54u; i++) KgslW32(kA740Hwcg[i][0], kA740Hwcg[i][1]);
        KgslW32(0x00AEu, 0x8AA8AA82u);
    }
    for (ULONG i = 0; i < 5u; i++) KgslW32(kA740Gbif[i][0], kA740Gbif[i][1]);
    HwLlcActivateLocked();

    KgslW32(0x0E3Au, 0x010240E0u); KgslW32(0x050Bu, 0xFFFFFFFFu);
    KgslW32(0x0E09u, 0xFFFFF000u); KgslW32(0x0E0Au, 0x0001FFFFu);
    KgslW32(0x0E07u, 0xFFFFF000u); KgslW32(0x0E08u, 0x0001FFFFu);
    KgslW32(0x0E0Bu, 0x01000000u); KgslW32(0x0E0Cu, 0u);
    KgslW32(0x0E0Du, (ULONG)(A740_GMEM_BASE + A740_GMEM_SIZE - 1ULL)); KgslW32(0x0E0Eu, 0u);
    KgslW32(0x0E17u, 0x00800000u); KgslW32(0x098Du, 1u);
    KgslW32(0x0500u, 1u);          KgslW32(0x001Fu, 0x40CFFFFFu); /* Mainline A740 REG_A6XX_RBBM_INTERFACE_HANG_INT_CNTL: (1<<30)|0xcfffff */
    KgslW32(0x0E19u, 0x00000081u); KgslW32(0x0E3Cu, 0x0006690Eu);

    KgslW32(0x084Fu, 0x0000000Bu);
    for (ULONG i = 0; i < 45u; i++) KgslW32(kA740Protect[i][0], kA740Protect[i][1]);

    KgslW32(0x0844u, 0x6Fu); KgslW32(0x0AD0u, 0x0Fu); KgslW32(0x0B31u, 0x0Fu);
    KgslW32(0x0841u, 1u);   KgslW32(0x0ADAu, 1u);   KgslW32(0x0B30u, 1u);
    KgslW32(0x8E28u, KgslR32(0x8E28u) | 0x800u);
    KgslW32(0x8E08u, 0x00000816u); KgslW32(0xB604u, 0x00000006u); KgslW32(0xAE02u, 0x00000026u);
    for (ULONG pipe = 1u; pipe <= 2u; pipe++) {
        KgslW32(0x0A00u, pipe << 12);
        KgslW32(0x8602u, 0x00000060u);
    }
    KgslW32(0x0A00u, 0u); KgslW32(0x0E01u, 0x00600000u); KgslW32(0x0534u, 1u);

    GmuDwW32(0x23B0Eu, 0xFF000000u);
    GmuDwW32(0x1F841u, (GmuDwR32(0x1F841u) & ~0xFFu) | 0x20u);
    GmuDwW32(0x1F842u, 4u);
    GmuDwW32(0x1F840u, 1u);
    /* CP_ME_INIT, ZAP and all four-ring self-tests are polled with the source masked. */
    if (!HwMaskRbbmIrqs()) return FALSE;

    RtlZeroMemory((PVOID)g_MemptrsVa, PAGE_SIZE);
    ULONGLONG initDefTtbr0 = ((g_DefaultAs != NULL) ? g_DefaultAs->L1Pa : 0ULL) |
                             ((ULONGLONG)((g_DefaultAs != NULL) ? g_DefaultAs->Asid : A740_ASID_KERNEL_CB0) << 48);
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        RtlZeroMemory((PVOID)g_RingVa[r], 8u * PAGE_SIZE);
        g_RingIova[r] = g_KernVaBase + A740_OFF_RING + (ULONGLONG)r * A740_RING_STRIDE_BYTES;
        g_RingWptr[r] = 0u;
        g_RingRestoreWptr[r] = FALSE;
        g_RingSubmittedFence[r] = 0u;
        g_RingTtbr0Pa[r] = (g_DefaultAs != NULL) ? g_DefaultAs->L1Pa : 0ULL;
        g_RingAsid[r] = (g_DefaultAs != NULL) ? g_DefaultAs->Asid : A740_ASID_KERNEL_CB0;
        g_RingCtxSeqno[r] = 0u;
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO]      = (ULONG)(initDefTtbr0 & 0xFFFFFFFFULL);
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO + 1u] = (ULONG)(initDefTtbr0 >> 32);
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO + 2u] = 0u;
    }
    InterlockedIncrement(&g_QueueGeneration);
    RtlZeroMemory((PVOID)g_FenceRingTab, sizeof(g_FenceRingTab));
    RtlZeroMemory(g_RingContextGen, sizeof(g_RingContextGen));
    g_RingEntryDwords = 0u;
    g_HwEpoch++;
    g_CurRing = A740_NO_RING;
    g_Preempt.Gen++;
    g_Preempt.Src = A740_NO_RING;
    g_Preempt.Dst = A740_NO_RING;
    g_Preempt.RecWptr = 0u;
    g_Preempt.EntryIb = 0u;
    g_Preempt.EntryRemaining = 0u;
    g_Preempt.Ring0Queued = 0;
    RtlZeroMemory(&g_Preempt.Ring0Waits, sizeof(g_Preempt.Ring0Waits));
    InterlockedExchange64(&g_PreemptDeadlineQpc, 0);
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
    /* Exact mainline a7xx_patch_pwrup_reglist() (a6xx_gpu.c:809-879):
     * ifpc_list_len=0, preemption_list_len=16, dynamic_list_len=2 (GRAS_NC_MODE_CNTL 0x8602 for BR & BV). */
    g_PwrupVa[0] = 0; g_PwrupVa[1] = 0; g_PwrupVa[2] = 0;
    g_PwrupVa[3] = (16u << 8) | (2u << 16);
    {
        ULONG idx = 4u;
        for (ULONG i = 0; i < 16u; i++) {
            g_PwrupVa[idx++] = kA740Preempt[i];
            g_PwrupVa[idx++] = KgslR32(kA740Preempt[i]);
        }
        for (ULONG pipe = 1u; pipe <= 2u; pipe++) {
            KgslW32(0x0A00u, pipe << 12);
            g_PwrupVa[idx++] = pipe << 12;
            g_PwrupVa[idx++] = 0x8602u;
            g_PwrupVa[idx++] = KgslR32(0x8602u);
        }
        KgslW32(0x0A00u, 0u);
    }
    g_PostambleLen = A740BuildPreemptPostamble((uint32_t *)g_PostambleVa, PAGE_SIZE / 4u);
    DmbSy();

    ULONGLONG vaSqe     = g_KernVaBase + A740_OFF_SQE;
    ULONGLONG vaRing    = g_KernVaBase + A740_OFF_RING;
    ULONGLONG vaMemptrs = g_KernVaBase + A740_OFF_MEMPTRS;
    ULONGLONG vaPwrup   = g_KernVaBase + A740_OFF_PWRUP;
    ULONGLONG vaBrFence = vaMemptrs + (MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;

    /* Mainline a6xx_preempt_hw_init(): clear SMMU_INFO and enable GMEM save/restore */
    KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, 0u);
    KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, 0u);
    KgslW32(REG_A7XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1u);

    KgslW32(0x0800u, (ULONG)vaRing);                KgslW32(0x0801u, (ULONG)(vaRing >> 32));
    KgslW32(0x0802u, A740_RB_CNTL_DEFAULT);
    KgslW32(0x0804u, (ULONG)vaMemptrs);             KgslW32(0x0805u, (ULONG)(vaMemptrs >> 32));
    KgslW32(0x0A98u, (ULONG)(vaMemptrs + 8ULL));    KgslW32(0x0A99u, (ULONG)((vaMemptrs + 8ULL) >> 32));
    KgslW32(0x0807u, 0u); KgslW32(0x0885u, 0u);
    KgslW32(0x0830u, (ULONG)vaSqe);                 KgslW32(0x0831u, (ULONG)(vaSqe >> 32));

    if (R32(g_Gmu, GMU_AO_AHB_FENCE_STATUS) != 0u || KgslR32(0x0806u) != 0u) {
        LogPrint("hw: pre-SQE check fail AHB=%x RPTR=%x\n",
                 R32(g_Gmu, GMU_AO_AHB_FENCE_STATUS), KgslR32(0x0806u));
        return FALSE;
    }

    KgslW32(0x0808u, 1u);
    DmbSy();

    /* CP_ME_INIT (mainline a6xx_gpu.c:944-958 mask = 0x0000014B) -> fence 1 */
    volatile ULONG *r0va = g_RingVa[0];
    r0va[0]  = Pm4Type7(0x17u, 1u); r0va[1]  = 1u << 27;
    r0va[2]  = Pm4Type7(0x48u, 7u); r0va[3]  = 0x0000014Bu;
    r0va[4]  = 3u;                  r0va[5]  = 0x20000000u;
    r0va[6]  = 2u;                  r0va[7]  = (ULONG)vaPwrup;
    r0va[8]  = (ULONG)(vaPwrup >> 32); r0va[9]  = 1u << 31;
    r0va[10] = Pm4Type4(0x0885u, 1u); r0va[11] = 1u;
    r0va[12] = Pm4Type7(0x46u, 4u); r0va[13] = 0x88000031u;
    r0va[14] = (ULONG)vaBrFence;
    r0va[15] = (ULONG)(vaBrFence >> 32); r0va[16] = 1u;
    DmbSy();
    KgslW32(0x0807u, 17u);
    for (ULONG i = 0; i < 5000u; i++) {
        DmbSy();
        if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] >= 1u) break;
        StallUs(100u);
    }
    if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] != 1u) {
        LogPrint("hw: CP_ME_INIT timeout f=%u rptr=%x status=%x\n",
                 g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR], KgslR32(0x0806u), KgslR32(0x0210u));
        return FALSE;
    }

    /* Security transition: APERTURE(CB0) + ZAP PAS13 + CP_SET_SECURE_MODE(0) */
#ifdef ADRENO_TARGET_UKE
    if (A740ScmShouldSkip(A740_SCM_CP_APERTURE_FID, g_SmcSkipFid1, g_SmcSkipFid2)) {
        LogPrint("hw: CP_SMMU_APERTURE(CB0) (0x42000C1B) explicitly skipped by service configuration\n");
    } else
#endif
    {
        ULONGLONG r0 = ~0ULL, r1 = 0ULL;
#ifdef ADRENO_TARGET_UKE
        A732_PAS_LOCK aperture;
        if (!A732EnterPas(&aperture, A740_SCM_CP_APERTURE_FID)) return FALSE;
#endif
        BOOLEAN completed = ScmCall64(A740_SCM_CP_APERTURE_FID, 4ULL, 0xFFFF0000ULL, 0xFFFFFFFFULL,
                                      0xFFFFFFFFULL, 0xFFFFFFFFULL, &r0, &r1);
#ifdef ADRENO_TARGET_UKE
        A732LeavePas(&aperture);
#endif
        A740_SCM_APERTURE_RESULT result = A740ScmApertureResult(completed, r0, r1);
        LogPrint("hw: CP_SMMU_APERTURE(CB0) r0=%llx r1=%llx\n", r0, r1);
        if (result == A740_SCM_APERTURE_FAILED) return FALSE;
        if (result == A740_SCM_APERTURE_UNSUPPORTED) {
            LogPrint("hw: CP_SMMU_APERTURE(CB0) returned SMCCC NOT_SUPPORTED - continuing\n");
        }
    }

    if (KgslR32(0xF400u) != 0u) {
#ifdef ADRENO_TARGET_UKE
        if (!HwLoadFwCachedLocked(A740_FW_ZAP,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_zap.mbn",
                                  L"\\??\\C:\\Users\\Public\\gen71100_zap.mbn",
                                  fwBuf, 131072u, &zapLen, (BOOLEAN)(!g_ResumeNoDisk)) || zapLen < 52u ||
            fwBuf[0] != 0x7F || fwBuf[1] != 'E' || fwBuf[2] != 'L' || fwBuf[3] != 'F') {
            LogPrint("hw: invalid/missing gen71100_zap.mbn\n");
            return FALSE;
        }
#else
        if (!HwLoadFwCachedLocked(A740_FW_ZAP,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\a740_zap.mbn",
                                  L"\\??\\C:\\Users\\Public\\a740_zap.mbn",
                                  fwBuf, 131072u, &zapLen, (BOOLEAN)(!g_ResumeNoDisk)) || zapLen < 52u ||
            fwBuf[0] != 0x7F || fwBuf[1] != 'E' || fwBuf[2] != 'L' || fwBuf[3] != 'F') {
            LogPrint("hw: invalid/missing a740_zap.mbn\n");
            return FALSE;
        }
#endif
        ULONG phoff = Le32(fwBuf + 28), phent = Le16(fwBuf + 42), phnum = Le16(fwBuf + 44);
        ULONG hashIdx = 0;
        if (phent != 32u || phnum < 2u || phnum > 16u || (ULONGLONG)phoff + phnum * 32ULL > zapLen) return FALSE;
        for (ULONG i = 1; i < phnum; i++) {
            if (((Le32(fwBuf + phoff + i * 32u + 24u) >> 24) & 7u) == 2u) { hashIdx = i; break; }
        }
        if (hashIdx == 0) return FALSE;
        ULONGLONG zlo = ~0ULL, zhi = 0;
        BOOLEAN reloc = FALSE;
        for (ULONG i = 0; i < phnum; i++) {
            ULONG pt = Le32(fwBuf + phoff + i * 32u + 0u), fl = Le32(fwBuf + phoff + i * 32u + 24u);
            ULONG ms = Le32(fwBuf + phoff + i * 32u + 20u), pa = Le32(fwBuf + phoff + i * 32u + 12u);
            if (pt != 1u || ((fl >> 24) & 7u) == 2u || ms == 0) continue;
            if (fl & (1u << 27)) reloc = TRUE;
            if (pa < zlo) zlo = pa;
            ULONGLONG e = ((ULONGLONG)pa + ms + 0xFFFULL) & ~0xFFFULL;
            if (e > zhi) zhi = e;
        }
        if (zlo >= zhi || (zhi - zlo) > SZ_ZAP_REGION) return FALSE;
        ULONG ehSz = Le32(fwBuf + phoff + 16u), hSz = Le32(fwBuf + phoff + hashIdx * 32u + 16u);
        ULONG hOff = Le32(fwBuf + phoff + hashIdx * 32u + 4u);
        ULONG metaPages = (ehSz + hSz + 0xFFFu) >> 12;
        if (g_ZapState != A740_ZAP_OFF) return FALSE;
        ULONGLONG metaPa = 0;
        PUCHAR metaVa = (PUCHAR)AllocContig36(metaPages * PAGE_SIZE, &metaPa);
        if (metaVa == NULL) return FALSE;
        RtlCopyMemory(metaVa, fwBuf, ehSz);
        RtlCopyMemory(metaVa + ehSz, fwBuf + hOff, hSz);
        DmbSy();

        ULONGLONG r0 = ~0ULL, r1 = 0;
#ifdef ADRENO_TARGET_UKE
        A732_PAS_LOCK pas;
        if (!A732EnterPas(&pas, 0x42000201u)) {
            MmFreeContiguousMemorySpecifyCache(metaVa, metaPages * PAGE_SIZE, MmNonCached);
            return FALSE;
        }
#endif
        BOOLEAN completed = ScmCall64(0x42000201ULL, 2ULL | (2ULL << 6), 13ULL, metaPa, 0ULL, 0ULL, &r0, &r1);
        LogPrint("hw: PAS_INIT_IMAGE(13) r0=%llx r1=%llx\n", r0, r1);
        if (completed && r0 == 0 && r1 == 0 && reloc) {
            completed = ScmCall64(0x42000202ULL, 3ULL, 13ULL, PA_ZAP_REGION, zhi - zlo, 0ULL, &r0, &r1);
            LogPrint("hw: PAS_MEM_SETUP(13) r0=%llx r1=%llx\n", r0, r1);
        }
        if (completed && r0 == 0 && r1 == 0) {
            volatile UCHAR * zreg = MapIo(PA_ZAP_REGION, SZ_ZAP_REGION);
            ULONGLONG zbase = reloc ? zlo : PA_ZAP_REGION;
            if (zreg == NULL) {
                r0 = ~0ULL;
                goto zap_done;
            }
            for (ULONG i = 0; i < phnum; i++) {
                ULONG pt = Le32(fwBuf + phoff + i * 32u + 0u), fl = Le32(fwBuf + phoff + i * 32u + 24u);
                ULONG ms = Le32(fwBuf + phoff + i * 32u + 20u);
                if (pt != 1u || ((fl >> 24) & 7u) == 2u || ms == 0) continue;
                ULONGLONG pa = Le32(fwBuf + phoff + i * 32u + 12u), at = pa - zbase;
                ULONG fs = Le32(fwBuf + phoff + i * 32u + 16u), fo = Le32(fwBuf + phoff + i * 32u + 4u);
                for (ULONG b = 0; b < fs; b++) zreg[at + b] = fwBuf[fo + b];
                for (ULONG b = fs; b < ms; b++) zreg[at + b] = 0;
            }
            DmbSy();
            MmUnmapIoSpace((PVOID)zreg, SZ_ZAP_REGION); /* MUST unmap BEFORE PAS_AUTH_RESET! */
            completed = ScmCall64(0x42000205ULL, 1ULL, 13ULL, 0ULL, 0ULL, 0ULL, &r0, &r1);
            LogPrint("hw: PAS_AUTH_RESET(13) r0=%llx r1=%llx\n", r0, r1);
        }
zap_done:
#ifdef ADRENO_TARGET_UKE
        A732LeavePas(&pas);
        if (!completed || A740PasPending(r0)) {
            /* Never hand pages assigned to a pending secure call back to
             * Windows. Quarantine this one allocation until a cold boot. */
            g_ZapState = A740_ZAP_PENDING;
            LogPrint("hw: PAS outstanding, quarantined ZAP metadata\n");
            return FALSE;
        }
#endif
        MmFreeContiguousMemorySpecifyCache(metaVa, metaPages * PAGE_SIZE, MmNonCached);
        if (!completed || r0 != 0 || r1 != 0) return FALSE;
        g_ZapState = A740_ZAP_RUNNING;
    }

    r0va[17] = Pm4Type7(0x66u, 1u); r0va[18] = 0u;
    r0va[19] = Pm4Type4(0x0885u, 1u); r0va[20] = 2u;
    r0va[21] = Pm4Type7(0x46u, 4u); r0va[22] = 0x88000031u;
    r0va[23] = (ULONG)vaBrFence;
    r0va[24] = (ULONG)(vaBrFence >> 32); r0va[25] = 2u;
    DmbSy();
    KgslW32(0x0807u, 26u);
    for (ULONG i = 0; i < 5000u; i++) {
        DmbSy();
        if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] >= 2u) break;
        StallUs(100u);
    }
    if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] != 2u || KgslR32(0xF400u) != 0u) {
        LogPrint("hw: SECVID non-sec transition fail f=%u trust=%x\n",
                 g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR], KgslR32(0xF400u));
        return FALSE;
    }

    ULONG r0Wptr = 26u;
    ULONG baseFence = 2u;
    if (g_ActiveRings > 1u && g_PreemptRecVa[0] != NULL && g_PreemptRecVa[1] != NULL &&
        g_PreemptRecVa[2] != NULL && g_PreemptSmmuVa != NULL) {
        /* Exact mainline a7xx_preempt_start() (a6xx_gpu.c:881-899):
         * Turn CP protection off, set RING[0] NON_SECURE_SAVE_ADDR + postamble, and yield the floor
         * so SQE initializes its preemption state machine before any cross-ring switch! */
        ULONGLONG rec0Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE;
        ULONGLONG rec1Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + 1ULL * A740_PREEMPT_REC_STRIDE;
        ULONGLONG rec2Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + 2ULL * A740_PREEMPT_REC_STRIDE;
        ULONGLONG smmu1Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + 1ULL * PAGE_SIZE;
        ULONGLONG smmu2Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + 2ULL * PAGE_SIZE;
        ULONGLONG postIova  = g_KernVaBase + A740_OFF_PREEMPT_POSTAMBLE;
        ULONGLONG scratchIova = g_KernVaBase + A740_OFF_SCRATCH;
        volatile ULONG *scratchVa = g_SysPoolVa + (34u * PAGE_SIZE) / 4u;
        uint32_t pseudoPkt[24];
        uint32_t pseudoDw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec0Iova, postIova, g_PostambleLen);

        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(SYNC | BOTH) */
        r0va[r0Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(0x5Fu, 1u); /* CP_SET_PROTECTED_MODE(0) */
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(BR) */
        r0va[r0Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudoDw; k++) {
            r0va[r0Wptr++] = pseudoPkt[k];
        }
        /* CRITICAL (mainline a6xx_gpu.c:624-632): MUST restore CP_THREAD_CONTROL(BOTH) BEFORE
         * CP_CONTEXT_SWITCH_YIELD! Otherwise BV skips YIELD and SQE stalls forever (cntl=0x11)! */
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(BOTH) */
        r0va[r0Wptr++] = A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = 1u;
        r0va[r0Wptr++] = 0u;
        DmbSy();
        KgslW32(0x0807u, r0Wptr);
        for (ULONG i = 0; i < 5000u; i++) {
            DmbSy();
            if ((KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) break;
            StallUs(100u);
        }
        if ((KgslR32(0x0806u) & KGSL_RING_MASK) != r0Wptr) {
            LogPrint("hw: a7xx_preempt_start timeout rptr=%x want=%x status=%x cpInt=%x prot=%x\n",
                     KgslR32(0x0806u), r0Wptr, KgslR32(0x0210u), KgslR32(0x0823u), KgslR32(0x0824u));
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        g_PreemptRecVa[0]->rptr = r0Wptr;
        g_PreemptRecVa[0]->wptr = r0Wptr;

        /* 20ms live hardware preemption self-test (RING[0] -> RING[2] -> RING[1] with real NOP IB1 -> RING[2]):
         * Verifies the selected CP_CONTEXT_SWITCH_CNTL + RING[1] protected IB1 execution on this silicon before
         * handing GPU to Windows; retry a coarser mode after reset on a failed switch. */
        volatile ULONG *r2va = g_RingVa[2];
        ULONG r2Wptr = 0u;
        ULONGLONG vaBrFence2 = vaMemptrs + (MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
        uint32_t pseudo2Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec2Iova, postIova, g_PostambleLen);
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(0x5Fu, 1u); r2va[r2Wptr++] = 0u;
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo2Dw; k++) {
            r2va[r2Wptr++] = pseudoPkt[k];
        }
        r2va[r2Wptr++] = Pm4Type4(0x0885u, 1u); r2va[r2Wptr++] = 3u;
        r2va[r2Wptr++] = Pm4Type7(0x46u, 4u);   r2va[r2Wptr++] = 0x88000031u;
        r2va[r2Wptr++] = (ULONG)vaBrFence2;     r2va[r2Wptr++] = (ULONG)(vaBrFence2 >> 32);
        r2va[r2Wptr++] = 3u;
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u);   r2va[r2Wptr++] = A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 1u; r2va[r2Wptr++] = 0u;

        A740_CP_SMMU_INFO *sinfo2 = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + 2u * PAGE_SIZE);
        /* Process address spaces survive S4 and recovery. Never tag the
         * default root with an ASID that a retained process can own. */
        const ULONGLONG testTtbr0 = g_DefaultAs->L1Pa | ((ULONGLONG)A740_ASID_PREEMPT_TEST << 48);
        sinfo2->ttbr0 = testTtbr0;
        sinfo2->context_idr = 0u;
        g_PreemptRecVa[2]->rptr = 0u;
        g_PreemptRecVa[2]->wptr = r2Wptr;
        DsbSy();

        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu2Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec2Iova >> 32));
        DmbSy();
        ULONG testCntl = A740SwitchControl(g_SwitchMode);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();

        ULONG waitUs = 0u;
        BOOLEAN swOk = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            ULONG cntlNow = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
            if ((cntlNow & A740_SWITCH_ACTIVE) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR] >= 3u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r2Wptr) {
                swOk = TRUE;
                waitUs = i * 100u;
                break;
            }
            StallUs(100u);
        }
        if (!swOk || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(0->2) FAILED (cntl=0x%x int0=0x%x rbbm=0x%x cpInt=0x%x hwFault=0x%x prot=0x%x rptr=0x%x f2=%u)\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u), KgslR32(0x0210u),
                     KgslR32(0x0823u), KgslR32(0x0821u), KgslR32(0x0824u), KgslR32(0x0806u),
                     g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        g_RingWptr[2] = r2Wptr;
        g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_RPTR] = r2Wptr;
        g_PreemptRecVa[2]->rptr = r2Wptr;
        g_PreemptRecVa[2]->wptr = r2Wptr;
        const ULONGLONG testReadback = R64(g_Smmu, CB0_OFF + 0x020u);
        sinfo2->ttbr0 = initDefTtbr0;
        DsbSy();

        /* Step 2: Live test RING[2] -> RING[1] with NOP IB1 on BOTH BR+BV, then RING[1] -> RING[2] */
        scratchVa[0] = Pm4Type7(0x10u, 1u); /* CP_NOP(1) */
        scratchVa[1] = 0u;
        volatile ULONG *r1va = g_RingVa[1];
        ULONG r1Wptr = 0u;
        ULONGLONG vaBrFence1 = vaMemptrs + (MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
        ULONGLONG vaBvFence1 = vaMemptrs + (MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BV) * 4ULL;
        uint32_t pseudo1Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec1Iova, postIova, g_PostambleLen);
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x5Fu, 1u); r1va[r1Wptr++] = 0u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo1Dw; k++) {
            r1va[r1Wptr++] = pseudoPkt[k];
        }
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x00000101u;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x0000000Du;
        r1va[r1Wptr++] = Pm4Type7(0x3Fu, 3u); r1va[r1Wptr++] = (ULONG)scratchIova;
        r1va[r1Wptr++] = (ULONG)(scratchIova >> 32); r1va[r1Wptr++] = 2u;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x0000000Eu;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BV;
        r1va[r1Wptr++] = Pm4Type7(0x46u, 4u); r1va[r1Wptr++] = 0x08000031u;
        r1va[r1Wptr++] = (ULONG)vaBvFence1;   r1va[r1Wptr++] = (ULONG)(vaBvFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BR;
        r1va[r1Wptr++] = Pm4Type7(0x14u, 4u); r1va[r1Wptr++] = 0u;
        r1va[r1Wptr++] = (ULONG)vaBvFence1;   r1va[r1Wptr++] = (ULONG)(vaBvFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x46u, 4u); r1va[r1Wptr++] = 0x88000031u;
        r1va[r1Wptr++] = (ULONG)vaBrFence1;   r1va[r1Wptr++] = (ULONG)(vaBrFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x00000100u;
        r1va[r1Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r1va[r1Wptr++] = 0u; r1va[r1Wptr++] = 0u; r1va[r1Wptr++] = 1u; r1va[r1Wptr++] = 0u;

        A740_CP_SMMU_INFO *sinfo1 = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + 1u * PAGE_SIZE);
        sinfo1->ttbr0 = initDefTtbr0;
        sinfo1->context_idr = 0u;
        g_PreemptRecVa[1]->rptr = 0u;
        g_PreemptRecVa[1]->wptr = r1Wptr;
        DmbSy();

        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu1Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu1Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec1Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec1Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();

        BOOLEAN sw1Ok = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            ULONG cntlNow = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
            if ((cntlNow & A740_SWITCH_ACTIVE) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR] >= 4u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r1Wptr) {
                sw1Ok = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!sw1Ok || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(2->1+IB1) FAILED (cntl=0x%x int0=0x%x rbbm=0x%x cpInt=0x%x prot=0x%x rptr=0x%x want=0x%x f1=%u)\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u), KgslR32(0x0210u),
                     KgslR32(0x0823u), KgslR32(0x0824u), KgslR32(0x0806u), r1Wptr,
                     g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        g_RingWptr[1] = r1Wptr;
        g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_RPTR] = r1Wptr;
        g_PreemptRecVa[1]->rptr = r1Wptr;
        g_PreemptRecVa[1]->wptr = r1Wptr;

        /* Switch back RING[1] -> RING[2] and re-arm RING[2] pseudo-reg + YIELD before testing 2 -> 0!
         * Restoring an already-empty ring (rptr==wptr) without re-executing CP_SET_PSEUDO_REG left
         * SQE's NON_SECURE_SAVE_ADDR uninitialized on the very next switch out of RING[2]. */
        pseudo2Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec2Iova, postIova, g_PostambleLen);
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo2Dw; k++) {
            r2va[r2Wptr++] = pseudoPkt[k];
        }
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 1u; r2va[r2Wptr++] = 0u;
        g_PreemptRecVa[2]->wptr = r2Wptr;
        DmbSy();
        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu2Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec2Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();
        BOOLEAN swBackOk = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            if ((KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL) & A740_SWITCH_ACTIVE) == 0u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r2Wptr) {
                swBackOk = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!swBackOk || KgslR32(0x0823u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(1->2) FAILED (cntl=0x%x cpInt=0x%x rptr=0x%x)\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0823u), KgslR32(0x0806u));
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        g_RingWptr[2] = r2Wptr;
        g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_RPTR] = r2Wptr;
        g_PreemptRecVa[2]->rptr = r2Wptr;
        g_PreemptRecVa[2]->wptr = r2Wptr;

        /* Step 3: Live test RING[2] -> RING[0] and re-arm RING[0] pseudo-reg + YIELD so
         * DWM's first REALTIME ring 0 submission executes immediately with zero boot fault! */
        ULONGLONG smmu0Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU;
        uint32_t pseudo0Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec0Iova, postIova, g_PostambleLen);
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); r0va[r0Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo0Dw; k++) {
            r0va[r0Wptr++] = pseudoPkt[k];
        }
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); r0va[r0Wptr++] = A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r0va[r0Wptr++] = 0u; r0va[r0Wptr++] = 0u; r0va[r0Wptr++] = 1u; r0va[r0Wptr++] = 0u;
        A740_CP_SMMU_INFO *sinfo0 = (A740_CP_SMMU_INFO *)g_PreemptSmmuVa;
        sinfo0->ttbr0 = initDefTtbr0;
        sinfo0->context_idr = 0u;
        g_PreemptRecVa[0]->wptr = r0Wptr;
        DmbSy();
        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu0Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu0Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec0Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec0Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();
        BOOLEAN sw0Ok = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            if ((KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL) & A740_SWITCH_ACTIVE) == 0u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) {
                sw0Ok = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!sw0Ok || KgslR32(0x0823u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(2->0) FAILED (cntl=0x%x cpInt=0x%x rptr=0x%x)\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0823u), KgslR32(0x0806u));
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        g_PreemptRecVa[0]->rptr = r0Wptr;
        g_PreemptRecVa[0]->wptr = r0Wptr;
        const ULONGLONG restored = R64(g_Smmu, CB0_OFF + 0x020u);
        if (testReadback != testTtbr0 || restored != initDefTtbr0 ||
            !Cb0TlbInvalidateAsid(A740_ASID_PREEMPT_TEST)) {
            LogPrint("hw: preemption TTBR0 verification failed (test=%u restore=%u)\n",
                     testReadback == testTtbr0 ? 1u : 0u, restored == initDefTtbr0 ? 1u : 0u);
            g_SwitchMode = A740SwitchFallback(g_SwitchMode);
            return FALSE;
        }
        LogPrint("hw: 4-ring HW preemption SELF-TEST PASSED (0->2->1+IB1->2->0 in %uus, cntl=0x%x, int0=0x%x, r0=%u r1=%u r2=%u smmuSwAsid=%u request=0x%x)\n",
                 waitUs, KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u),
                 r0Wptr, r1Wptr, r2Wptr, (ULONG)(testReadback >> 48), testCntl);
        baseFence = 4u;
    } else {
        /* Single-ring mode: disable ringbuffer protected mode ONCE at boot (mainline a7xx_preempt_start
         * parity; HW APRIV enforces CP_PROTECT inside IB1/IB2 automatically so submits never toggle 0x5F). */
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u);
        r0va[r0Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(0x5Fu, 1u);
        r0va[r0Wptr++] = 0u;
        DmbSy();
        KgslW32(0x0807u, r0Wptr);
        for (ULONG i = 0; i < 5000u; i++) {
            DmbSy();
            if ((KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) break;
            StallUs(100u);
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        if (g_PreemptRecVa[0] != NULL) {
            g_PreemptRecVa[0]->rptr = r0Wptr;
            g_PreemptRecVa[0]->wptr = r0Wptr;
        }
    }

    if (g_NextFence <= (baseFence + 1u)) {
        g_NextFence = baseFence + 1u;
    } else {
        /* Keep fence counter strictly monotonic across HwRecover() so pre-reset waiters
         * unblock immediately instead of cascading into repeated 5-second GPU resets. */
        g_NextFence += 16u;
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] = g_NextFence - 1u;
            g_RingSubmittedFence[r] = g_NextFence - 1u;
        }
        DmbSy();
    }
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        if (g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] < baseFence) {
            g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] = baseFence;
            g_RingSubmittedFence[r] = baseFence;
        } else if (g_RingSubmittedFence[r] < g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR]) {
            g_RingSubmittedFence[r] = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        }
    }
    DmbSy();
    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    if (!A740RingIsOwned(sample, g_RingIova[0], 0u, 0u, TRUE)) {
        LogPrint("hw: initial ring ownership failed base=0x%llx expected=0x%llx cntl=0x%x stable=%d\n",
                 sample.base, g_RingIova[0], sample.cntl, sample.stable);
        return FALSE;
    }
    g_CurRing = 0u;
    InterlockedExchange(&g_LastSubmittedFence, (LONG)g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR]);
    return TRUE;
}

static VOID HaltCpLocked(VOID)
{
    if (g_CpHalted || g_Kgsl == NULL) return;
    (void)HwMaskRbbmIrqs();
    KgslW32(0x0808u, 3u);
    DmbSy();
    KgslW32(0x3C45u, 1u);
    for (ULONG i = 0; i < 500u && (KgslR32(0x3C46u) & 1u) == 0u; i++) StallUs(100u);
    KgslW32(0x3C45u, 3u);
    for (ULONG i = 0; i < 500u && (KgslR32(0x3C46u) & 2u) == 0u; i++) StallUs(100u);
    KgslW32(0x3C45u, 0u);
    KgslW32(0x0043u, 1u);
    (void)KgslR32(0x0043u);
    StallUs(150u);
    KgslW32(0x0043u, 0u);
    (void)KgslR32(0x0043u);
    g_CpHalted = TRUE;
}

typedef struct {
    ULONG Mask, Status, CpInt;
    BOOLEAN Valid;
} A740_IRQ_SHUTDOWN;

static NTSTATUS HwSynchronizeInterrupt(PKSYNCHRONIZE_ROUTINE Routine, PVOID Context);

static VOID HwSnapshotIrqsBeforeClose(A740_IRQ_SHUTDOWN *Snapshot)
{
    if (Snapshot != NULL && !Snapshot->Valid) {
        Snapshot->Mask = KgslR32(A740_RBBM_INT_MASK);
        Snapshot->Status = KgslR32(A740_RBBM_INT_STATUS);
        Snapshot->CpInt = KgslR32(0x0823u);
        Snapshot->Valid = TRUE;
    }
}

static VOID HwCloseRuntimeGate(VOID)
{
    InterlockedExchange(&g_RuntimeOnline, 0);
    g_HwReady = FALSE;
}

static BOOLEAN HwCloseRuntimeIrqsSyncCb(PVOID Context)
{
    HwSnapshotIrqsBeforeClose((A740_IRQ_SHUTDOWN *)Context);
    if (!HwMaskRbbmIrqs()) return FALSE;
    HwCloseRuntimeGate();
    return TRUE;
}

static VOID HwWaitRuntimeUsersLocked(VOID)
{
    while (InterlockedCompareExchange(&g_RuntimeUsers, 0, 0) != 0) {
        SleepMs(1u);
    }
}

/* g_HwLock excludes submitters. The synchronized close masks the source before closing entry. */
static VOID HwQuiesceRuntimeLocked(A740_IRQ_SHUTDOWN *Snapshot)
{
    if (InterlockedCompareExchange(&g_RuntimeOnline, 0, 0) != 0) {
        NTSTATUS status = HwSynchronizeInterrupt(HwCloseRuntimeIrqsSyncCb, Snapshot);
        if (!NT_SUCCESS(status)) {
            /* DXGK can lose the interrupt connection during teardown. Exclude normal
             * IRQ work and mask writers in software while keeping entry open for ACKs. */
            InterlockedExchange(&g_RbbmClosing, 1);
            HwWaitRuntimeUsersLocked();
            HwSnapshotIrqsBeforeClose(Snapshot);
            if (!HwMaskRbbmIrqs()) {
                HaltCpLocked();
                if (!HwMaskRbbmIrqs()) {
                    LogPrint("hw: RBBM mask readback failed after CP halt\n");
                }
            }
            HwCloseRuntimeGate();
            LogPrint("hw: RBBM synchronized close st=0x%08x (drained mask writers)\n", status);
        }
    }
    EngInterruptTelemetry();
    HwWaitRuntimeUsersLocked();
    g_KeepaliveRef = 0;
}

static BOOLEAN DisableCb0Locked(VOID)
{
    BOOLEAN ok = TRUE;
    KeWaitForSingleObject(&g_TlbLock, Executive, KernelMode, FALSE, NULL);
    if (!g_Cb0Active || g_Smmu == NULL) {
        KeReleaseMutex(&g_TlbLock, FALSE);
        return g_Cb0SafeFree;
    }
    W32(g_Smmu, 0x0C00u, 0x00020000u);
#ifndef ADRENO_TARGET_UKE
    W32(g_Smmu, 0x0C04u, 0x00020000u);
#endif
    W32(g_Smmu, 0x0800u, 0u);
#ifndef ADRENO_TARGET_UKE
    W32(g_Smmu, 0x0804u, 0u);
#endif
    W32(g_Smmu, CB0_OFF + 0x000u, 0u);
    W32(g_Smmu, CB0_OFF + 0x618u, 0u);
    W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);
    (void)PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u);
    if ((g_Kgsl && KgslR32(0x0808u) != 0) || R32(g_Smmu, CB0_OFF) != 0 ||
        (R32(g_Smmu, CB0_OFF + 0x7F4u) & 1u) != 0) {
        ok = FALSE;
    }
    g_Cb0Active = !ok;
    g_Cb0SafeFree = ok;
    g_ActiveTtbr0Pa = 0ULL;
    g_ActiveAsid = 0u;
    KeReleaseMutex(&g_TlbLock, FALSE);
    return ok;
}

/* Protects lockless PASSIVE_LEVEL and non-DPC DISPATCH_LEVEL readers of
 * g_MemptrsVa (g_SysPoolVa) and MMIO (g_Gmu) against concurrent teardown in
 * HwStopLockedEx(). DxgkCbSynchronizeExecution + KeFlushQueuedDpcs() drain ISRs
 * and DPCs, but cannot wait for threads executing HwIsFenceDone / HwCompletedFence /
 * HwWakeFenceWaiters / HwTimestamp / HwReadGpuBusyCycles outside DPC context. */
static EX_RUNDOWN_REF    g_HwMemRundown;
static BOOLEAN           g_HwMemRundownInit  = FALSE;
static BOOLEAN           g_HwMemRundownArmed = FALSE;

static __inline BOOLEAN HwAcquireMemRef(VOID)
{
    NT_ASSERT(KeGetCurrentIrql() <= DISPATCH_LEVEL);
    return (g_HwMemRundownInit && ExAcquireRundownProtection(&g_HwMemRundown)) ? TRUE : FALSE;
}

static __inline VOID HwReleaseMemRef(VOID)
{
    ExReleaseRundownProtection(&g_HwMemRundown);
}

static BOOLEAN HwStopSyncNoopCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    return TRUE;
}
#ifdef ADRENO_TARGET_UKE
static BOOLEAN UkeDisableBranch(volatile UCHAR *Base, ULONG Offset)
{
    ULONG value = R32(Base, Offset);
    if (value == MAXULONG) return FALSE;
    if (value & 1u) W32(Base, Offset, value & ~1u);
    /* Shared and HW-gated clocks can remain running after our vote drops. */
    return PollReg(Base, Offset, 1u, 0u, 500u);
}

/* No CP, GMU, translation or interrupt references remain. Reverse the
 * dependency order in BootPowerAndGmuLocked, keeping GPUCC AHB/AON clocks
 * intact (they are CLK_IS_CRITICAL / AON on SM7675 cliffs and cutting them
 * before PLL or GDSCR accesses hangs the GPUCC AHB bus) and gating
 * GCC_GPU_CFG_AHB_CBCR only as the very last MMIO write. */
static NTSTATUS UkePowerOffLocked(VOID)
{
    static const ULONG branches[] = {
        GPUCC_CX_GMU_CBCR, GPUCC_CXO_CBCR, GPUCC_DEMET_CBCR,
        GPUCC_MEMNOC_GFX_CBCR, GPUCC_CX_FF_CBCR,
        GPUCC_CRC_AHB_CBCR, GPUCC_HUB_CX_INT_CBCR,
        GPUCC_HLOS1_VOTE_SMMU_CBCR
    };
    static const ULONG gcc[] = {
        GCC_DDRSS_GPU_AXI_CBCR, GCC_GPU_SNOC_DVM_GFX_CBCR, GCC_GPU_MEMNOC_GFX_CBCR
    };
    BOOLEAN ok = TRUE;
    if (g_UkeArb.CxAccessible) {
        ULONG gx = R32(g_Gpucc, GPUCC_GX_GDSCR);
        if (gx != MAXULONG) W32(g_Gpucc, GPUCC_GX_GDSCR, gx | 1u);
        if (!PollReg(g_Gpucc, GPUCC_GX_CFG_GDSCR, 1u << 15, 1u << 15, 3000u)) ok = FALSE;
        /* Disable PLLs while GPUCC AHB/AON clocks are still running. */
        for (ULONG i = 0; i < 2; ++i) {
            ULONG pll = i ? GPUCC_PLL1_BASE : GPUCC_PLL0_BASE;
            ULONG mode = R32(g_Gpucc, pll + PLL_OFF_MODE);
            if (mode == MAXULONG) {
                ok = FALSE;
                continue;
            }
            W32(g_Gpucc, pll + PLL_OFF_MODE, mode & ~1u);
            DsbSy();
            W32(g_Gpucc, pll + PLL_OFF_OPMODE, 0u);
            W32(g_Gpucc, pll + PLL_OFF_MODE, mode & ~5u);
            if (!PollReg(g_Gpucc, pll + PLL_OFF_MODE, 0x80000005u, 0u, 1500u)) ok = FALSE;
        }
        for (ULONG i = 0; i < RTL_NUMBER_OF(branches); ++i)
            if (!UkeDisableBranch(g_Gpucc, branches[i])) ok = FALSE;
        for (ULONG i = 0; i < RTL_NUMBER_OF(gcc); ++i)
            if (!UkeDisableBranch(g_Gcc, gcc[i])) ok = FALSE;
    }
    /* Do NOT SW-collapse GPUCC_CX_GDSCR (0x908C) after GMU has engaged
     * HW_CTRL (0x90A0 bit 1): with CM3 in SYSRESET, toggling SW_COLLAPSE
     * wedges the SM7675 CX GDSC FSM at 0x6822f800 (hwCtrl=0x2c000002) and
     * breaks D3->D0 resume (BugCheck 0x10E). With GX collapsed, PLL0/1 off,
     * all GPUCC/GCC branches gated, and mx/cx/mxc ARC votes released to 0,
     * GPU dynamic power is already zero and parent CX collapse handles rail
     * shutdown in deep standby. */
    if (g_UkeArb.GccVotes) {
        ULONG br = R32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE);
        if (br == MAXULONG) ok = FALSE;
        else {
            W32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE, br & ~g_UkeArb.GccVotes);
            if (!PollReg(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE, g_UkeArb.GccVotes, 0, 500u)) ok = FALSE;
        }
    }
    if (g_UkeArb.ConfigClock && !UkeDisableBranch(g_Gcc, GCC_GPU_CFG_AHB_CBCR)) ok = FALSE;
    DsbSy();
    NTSTATUS rails = UkeArbRailsLocked(FALSE);
    g_UkeArb.CxAccessible = FALSE;
    g_UkeArb.CxRequested = FALSE;
    g_UkeArb.GccVotes = 0;
    g_UkeArb.ConfigClock = FALSE;
    NTSTATUS close = UkeArbDisconnectLocked();
    if (!NT_SUCCESS(rails)) return rails;
    if (!NT_SUCCESS(close)) return close;
    return ok ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
}
#endif

static NTSTATUS HwStopLockedEx(BOOLEAN PreserveUserAs)
{
    NTSTATUS status = STATUS_SUCCESS;
    BOOLEAN safeFreeCb0 = TRUE, safeFreeGmu = TRUE;

    HwQuiesceRuntimeLocked(NULL);
    HaltCpLocked();
    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    /* Publish teardown state and clear sub-pointers BEFORE synchronizing ISR/DPCs,
     * draining PASSIVE/DISPATCH rundown readers, and freeing g_SysPoolVa / MMIO so
     * no concurrent ISR, DPC, or non-DPC reader can dereference unmapped memory
     * (fixes 0xD1 DRIVER_IRQL_NOT_LESS_OR_EQUAL / 0x50 PAGE_FAULT during HwRecover/HwStop). */
    g_HwReady = FALSE;
    g_ActiveRings = 1u;
    g_IfpcEnabled = FALSE;
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
    for (ULONG r = 0; r < A740_NR_RINGS; r++) g_RingVa[r] = NULL;
    g_MemptrsVa = NULL; g_PwrupVa = NULL; g_PostambleVa = NULL; g_HfiVa = NULL;
    DsbSy();
    (void)HwSynchronizeInterrupt(HwStopSyncNoopCb, NULL);
    KeFlushQueuedDpcs();
    if (g_HwMemRundownInit && g_HwMemRundownArmed) {
        ExWaitForRundownProtectionRelease(&g_HwMemRundown);
        g_HwMemRundownArmed = FALSE;
    }
    safeFreeCb0 = DisableCb0Locked();

    if (g_ZapState == A740_ZAP_RUNNING) {
        BOOLEAN completed = FALSE;
        ULONGLONG r0 = ~0ULL, r1 = 0;
#ifdef ADRENO_TARGET_UKE
        A732_PAS_LOCK pas;
        if (A732EnterPas(&pas, 0x42000206u)) {
#endif
            completed = ScmCall64(0x42000206ULL, 1ULL, 13ULL, 0ULL, 0ULL, 0ULL, &r0, &r1);
#ifdef ADRENO_TARGET_UKE
            A732LeavePas(&pas);
            if (!completed || A740PasPending(r0)) g_ZapState = A740_ZAP_PENDING;
        }
#endif
        LogPrint("hw: PAS_SHUTDOWN(13) r0=%llx r1=%llx\n", r0, r1);
        if (completed && r0 == 0 && r1 == 0) g_ZapState = A740_ZAP_OFF;
    }

    if (g_Gmu != NULL) {
        W32(g_Gmu, GMU_G2H_INTR_MASK, MAXULONG);
        W32(g_Gmu, GMU_AO_HOST_INTR_MASK, 0x7fu);
        if (g_OobHeld) {
            W32(g_Gmu, GMU_H2G_SET, 1u << 31);
            DsbSy();
            StallUs(200u);
            g_OobHeld = FALSE;
        }
        W32(g_Gmu, GMU_CM3_SYSRESET, 1u);
        (void)PollReg(g_Gmu, GMU_CM3_SYSRESET, 1u, 1u, 1000u);
        if (R32(g_Gmu, GMU_CM3_SYSRESET) != 1u) safeFreeGmu = FALSE;
        W32(g_Gmu, GMU_G2H_INTR_CLEAR, MAXULONG);
        W32(g_Gmu, GMU_AO_HOST_INTR_CLR, MAXULONG);
        DsbSy();
    }

    if (g_Cb2Active && g_Smmu != NULL) {
        W32(g_Smmu, 0x0C08u, 0x00020302u);
        W32(g_Smmu, CB2_OFF + 0x000u, 0u);
        W32(g_Smmu, CB2_OFF + 0x610u, 2u);
        W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
        (void)PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u);
        W32(g_Smmu, 0x0808u, 0u);
        W32(g_Smmu, 0x0C08u, 0x00020000u);
        if (R32(g_Smmu, CB2_OFF) != 0 || (R32(g_Smmu, CB2_OFF + 0x7F4u) & 1u) != 0) safeFreeGmu = FALSE;
        g_Cb2Active = !safeFreeGmu;
    }

    if (!safeFreeCb0 || !safeFreeGmu || g_ZapState != A740_ZAP_OFF)
        status = STATUS_DEVICE_HARDWARE_ERROR;
#ifdef ADRENO_TARGET_UKE
    if (safeFreeCb0 && safeFreeGmu) {
        NTSTATUS off = UkePowerOffLocked();
        if (!NT_SUCCESS(off)) status = off;
    }
#endif

    if (safeFreeCb0) {
        /* Ring, SQE and preemption pages are replaced at the next boot.
         * The legacy address space survives alongside client mappings. */
        if (!g_SplitPagetables && g_DefaultAs) {
            KeWaitForSingleObject(&g_DefaultAs->Lock, Executive, KernelMode, FALSE, NULL);
            (void)AsUnmapRangeLocked(g_DefaultAs, A740_OFF_SQE, SQE_POOL_PAGES, FALSE);
            (void)AsUnmapRangeLocked(g_DefaultAs, A740_OFF_RING, 32u, FALSE);
            (void)AsUnmapRangeLocked(g_DefaultAs, A740_OFF_MEMPTRS, 4u, FALSE);
            (void)AsUnmapRangeLocked(g_DefaultAs, A740_OFF_PREEMPT_SMMU, PREEMPT_SMMU_PAGES, FALSE);
            KeReleaseMutex(&g_DefaultAs->Lock, FALSE);
        }
        HwReapRetiredAsLocked(TRUE);
        KernTtbr1FreeLocked();
        if (!PreserveUserAs && g_DefaultAs != NULL) {
            A740_AS *def = g_DefaultAs;
            g_DefaultAs = NULL;
            HwAsRelease(def);
        }
        if (!PreserveUserAs && g_PrrPageVa != NULL) {
            MmFreeContiguousMemorySpecifyCache(g_PrrPageVa, PAGE_SIZE, MmNonCached);
            g_PrrPageVa = NULL;
            g_PrrPagePa = 0ULL;
            g_PrrHwActive = FALSE;
        }
        if (g_SqePoolVa != NULL) {
            MmFreeContiguousMemorySpecifyCache(g_SqePoolVa, SQE_POOL_PAGES * PAGE_SIZE, MmNonCached);
            g_SqePoolVa = NULL;
        }
        if (g_SysPoolVa != NULL) {
            MmFreeContiguousMemorySpecifyCache((PVOID)g_SysPoolVa, SYS_POOL_PAGES * PAGE_SIZE, MmNonCached);
            g_SysPoolVa = NULL;
        }
        if (g_PreemptSmmuVa != NULL) {
            MmFreeContiguousMemorySpecifyCache((PVOID)g_PreemptSmmuVa, PREEMPT_SMMU_PAGES * PAGE_SIZE, MmNonCached);
            g_PreemptSmmuVa = NULL;
            g_PreemptSmmuPa = 0;
        }
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            if (g_PreemptRecMdl[r] != NULL) {
                /* Must unmap system VA mapped by MmGetSystemAddressForMdlSafe before freeing pages! */
                if (g_PreemptRecVa[r] != NULL) {
                    MmUnmapLockedPages(g_PreemptRecVa[r], g_PreemptRecMdl[r]);
                    g_PreemptRecVa[r] = NULL;
                }
                MmFreePagesFromMdl(g_PreemptRecMdl[r]);
                ExFreePool(g_PreemptRecMdl[r]);
                g_PreemptRecMdl[r] = NULL;
            }
        }
    } else {
        LogPrint("hw: retaining CB0 pools for DMA safety\n");
    }
    if (safeFreeGmu && g_GmuPoolVa != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_GmuPoolVa, GMU_POOL_PAGES * PAGE_SIZE, MmNonCached);
        g_GmuPoolVa = NULL;
    }
    for (ULONG r = 0; r < A740_NR_RINGS; r++) g_RingVa[r] = NULL;
    g_MemptrsVa = NULL; g_PwrupVa = NULL; g_PostambleVa = NULL; g_HfiVa = NULL;
    g_ActiveRings = 1u;
    g_IfpcEnabled = FALSE;

    if (!safeFreeCb0 || !safeFreeGmu) {
        /* Keep the MMIO and the arbiter client for a shutdown retry. */
        g_HwWedged = TRUE;
        KeReleaseMutex(&g_DcvsLock, FALSE);
        return status;
    }
    UnmapIo(&g_Kgsl, SZ_KGSL);     UnmapIo(&g_Gmu, SZ_GMU_CORE);
    UnmapIo(&g_Smmu, SZ_KGSL_SMMU);UnmapIo(&g_Pdc, SZ_GMU_PDC);
    UnmapIo(&g_Rscc, SZ_RSCC);     UnmapIo(&g_CxMisc, SZ_CX_MISC);
    UnmapIo(&g_Gpucc, SZ_GPUCC);   UnmapIo(&g_Gcc, SZ_GCC);
    UnmapIo(&g_Rsc, SZ_APPS_RSC_DRV2); UnmapIo(&g_CmdDb, SZ_CMD_DB);
    UnmapIo(&g_Tsens2, SZ_TSENS2);     UnmapIo(&g_Gicd, SZ_GICD);
    UnmapIo(&g_Llcc0, A740_SZ_LLCC_MMIO);
    g_LlccBanks[0] = NULL;
    for (ULONG b = 1u; b < SM7675_LLCC_MAX_BANKS; b++) {
        UnmapIo(&g_LlccBanks[b], A740_SZ_LLCC_MMIO);
    }
    UnmapIo(&g_LlccBcast, A740_SZ_LLCC_MMIO);
    UnmapIo(&g_LlccBcastAnd, A740_SZ_LLCC_MMIO);
    g_LlccGpuActive = FALSE;
    g_LlccHtwActive = FALSE;
    g_HwWedged = !NT_SUCCESS(status);
    KeReleaseMutex(&g_DcvsLock, FALSE);
    return status;
}

static VOID HwStopLocked(VOID)
{
    NTSTATUS status = HwStopLockedEx(FALSE);
    if (!NT_SUCCESS(status)) LogPrint("hw: stop failed %08x\n", status);
}

static VOID HwDcvsResetStateLocked(VOID);

static BOOLEAN QtbEcatsVerifyLocked(ULONGLONG TestVa, ULONGLONG ExpPa, PULONGLONG OutPa)
{
    volatile UCHAR *qtb = MapIo(PA_GPU_QTB, SZ_GPU_QTB);
    BOOLEAN matched = TRUE;
    /* Under CB0_TCR2 SEP=UPSTREAM (mainline arm-smmu.h), GPU 49-bit TTBR1 addresses
     * (bit 48 = 1, e.g. 0x0001FF8000100000) are sign-extended across bits [63:49] by
     * the GPU->SMMU bridge; QTB ECATS accepts the 64-bit canonical VA directly. */
    ULONGLONG ecatsVa = (TestVa & (1ULL << 48)) ? (TestVa | 0xFFFE000000000000ULL) : TestVa;
    if (OutPa != NULL) *OutPa = 0ULL;
    if (qtb == NULL) return TRUE;
    ULONGLONG qReq = R64(qtb, 0x410u);
    if (qReq != ~0ULL && (qReq & 1ULL) == 0ULL && R64(qtb, 0x448u) == 0ULL) {
        ULONG saved = R32(g_Smmu, CB0_OFF);
        W64(qtb, 0x410u, qReq | 1ULL);
        BOOLEAN halt = FALSE;
        for (ULONG t = 0; t <= 200u; t += 5u) {
            if (R64(qtb, 0x418u) & 1ULL) { halt = TRUE; break; }
            StallUs(5u);
        }
        if (halt) {
            W32(g_Smmu, CB0_OFF, saved & ~0xC0u);
            W64(qtb, 0x430u, 0ULL); W64(qtb, 0x438u, 0x3408ULL);
            W64(qtb, 0x440u, ecatsVa); W64(qtb, 0x448u, 1ULL);
            ULONGLONG qOut = 0, qSt = 0;
            for (ULONG t = 0; t <= 200u; t += 5u) {
                qSt  = R64(qtb, 0x450u);
                qOut = R64(qtb, 0x458u);
                if ((qSt | qOut) & 1ULL) break;
                StallUs(5u);
            }
            W64(qtb, 0x448u, 0ULL);
            W32(g_Smmu, CB0_OFF, saved);
            W64(qtb, 0x410u, qReq);
            if (OutPa != NULL) *OutPa = qOut >> 12;
            matched = ((qOut >> 12) == ExpPa);
            if (!matched) {
                ULONG fsr = R32(g_Smmu, CB0_OFF + 0x058u);
                if (fsr != 0u) W32(g_Smmu, CB0_OFF + 0x058u, fsr);
                LogPrint("hw: QTB ECATS diag va=%llx qSt=%llx qOut=%llx fsr=0x%x\n",
                         ecatsVa, qSt, qOut, fsr);
            }
        } else {
            W64(qtb, 0x410u, qReq);
        }
    }
    UnmapIo(&qtb, SZ_GPU_QTB);
    return matched;
}

static BOOLEAN ProgramCb0Locked(BOOLEAN SplitMode)
{
    ULONG tcr = SplitMode ? A740_SMMU_TCR_SPLIT_39B : A740_SMMU_TCR_LEGACY_39B;
    ULONGLONG ttbr0 = g_DefaultAs->L1Pa | ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48);
    ULONGLONG ttbr1 = SplitMode ? (g_Cb0KernL1Pa | ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48))
                                : ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48);
#ifdef ADRENO_TARGET_UKE
    /* Mainline arm-smmu-qcom.c: PREFETCH_DEEP (3<<8) | CPRE (1<<1) | CMTLB (1<<0) = 0x303
     * Do not set bit 5 (PRR) on uke since PRR physical address registers are not programmed. */
    ULONG actlr = 0x00000303u;
#else
    /* Mainline arm-smmu-qcom.c: PREFETCH_DEEP (3<<8) | CPRE (1<<1) | CMTLB (1<<0) = 0x303 */
    ULONG actlr = 0x00000303u;
#endif

    g_PrrHwActive = FALSE;
#ifndef ADRENO_TARGET_UKE
    if (g_PrrPagePa != 0ULL) {
        W32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_LADDR, (ULONG)(g_PrrPagePa & 0xFFFFFFFFULL));
        W32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_UADDR, (ULONG)(g_PrrPagePa >> 32));
        ULONG prrLo = R32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_LADDR);
        ULONG prrHi = R32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_UADDR);
        if ((((ULONGLONG)prrHi << 32) | prrLo) == g_PrrPagePa) {
            actlr |= ARM_SMMU_CB_ACTLR_PRR;
            g_PrrHwActive = TRUE;
        }
        LogPrint("hw: SMMU PRR page=0x%llx hwActive=%u cfg=%08x:%08x actlr=0x%08x\n",
                 g_PrrPagePa, g_PrrHwActive ? 1u : 0u, prrHi, prrLo, actlr);
    }
#else
    LogPrint("hw: SMMU PRR skipped on uke (RO zero-page mode)\n");
#endif

    W32(g_Smmu, 0x0C00u, 0x00020000u);
#ifndef ADRENO_TARGET_UKE
    W32(g_Smmu, 0x0C04u, 0x00020000u);
#endif
    W32(g_Smmu, CB0_OFF + 0x000u, 0u);
    W32(g_Smmu, CB0_OFF + 0x004u, actlr);
    W32(g_Smmu, 0x1800u, 1u); W32(g_Smmu, 0x1000u, 0x0001F300u);
    W32(g_Smmu, CB0_OFF + 0x010u, A740_SMMU_TCR2_AARCH64_36B);
    W32(g_Smmu, CB0_OFF + 0x030u, tcr);
    W64(g_Smmu, CB0_OFF + 0x020u, ttbr0);
    W64(g_Smmu, CB0_OFF + 0x028u, ttbr1);
    W32(g_Smmu, CB0_OFF + 0x038u, 0x0000FF44u);
    W32(g_Smmu, CB0_OFF + 0x03Cu, 0u);
    W32(g_Smmu, CB0_OFF + 0x058u, R32(g_Smmu, CB0_OFF + 0x058u) & 0xC00001FEu);
    W32(g_Smmu, CB0_OFF + 0x618u, 0u);
    W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, CB0_OFF + 0x000u, 0x00001167u);
    W32(g_Smmu, 0x0C00u, 0u); W32(g_Smmu, 0x0800u, 0x80000000u);
#ifndef ADRENO_TARGET_UKE
    W32(g_Smmu, 0x0C04u, 0u); W32(g_Smmu, 0x0804u, 0x80000001u);
#endif
    g_Cb0Active = TRUE;
    g_ActiveTtbr0Pa = g_DefaultAs->L1Pa;
    g_ActiveAsid = A740_ASID_KERNEL_CB0;
    return TRUE;
}

static VOID HwReadGicSpiState(ULONG IntId, PULONG En, PULONG Pend, PULONG Act);
static VOID HwReadGicSpiDetail(ULONG IntId, PULONG Ctlr, PULONG Grp, PULONG Prio, PULONG Cfg, PULONGLONG Router);
static BOOLEAN HwOpenRuntimeIrqsSyncCb(PVOID Context);

#ifndef ADRENO_TARGET_UKE
static ULONG g_GicGpuSavedPrio = 0x50u;
#endif

static BOOLEAN HwStartAttemptLocked(VOID)
{
    PUCHAR fwBuf = NULL;
    ULONG sqeLen = 0, sqePayload;
    BOOLEAN ok = FALSE;
    ULONGLONG ecatsPa = 0ULL;

    if (g_HwReady) return TRUE;
    /* Never overwrite a pool retained after a failed DMA shutdown. */
    if ((!g_Cb0SafeFree || g_Gmu || g_GmuPoolVa || g_ZapState != A740_ZAP_OFF) &&
        !NT_SUCCESS(HwStopLockedEx(TRUE))) return FALSE;
    const BOOLEAN retained = g_DefaultAs != NULL;
    g_CpHalted = FALSE;
    g_Cb0SafeFree = TRUE;
    fwBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, 131072u, A740_POOL_TAG);
    if (fwBuf == NULL) return FALSE;

    if (!BootPowerAndGmuLocked(fwBuf)) goto fail;

#ifdef ADRENO_TARGET_UKE
    if (!HwLoadFwCachedLocked(A740_FW_SQE,
                              L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_sqe.fw",
                              L"\\??\\C:\\Users\\Public\\gen71100_sqe.fw",
                              fwBuf, 131072u, &sqeLen, (BOOLEAN)(!g_ResumeNoDisk)) || sqeLen < 8u || (sqeLen - 4u) > 0x13000u) {
        LogPrint("hw: missing/invalid gen71100_sqe.fw\n");
        goto fail;
    }
#else
    if (!HwLoadFwCachedLocked(A740_FW_SQE,
                              L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\a740_sqe.fw",
                              L"\\??\\C:\\Users\\Public\\a740_sqe.fw",
                              fwBuf, 131072u, &sqeLen, (BOOLEAN)(!g_ResumeNoDisk)) || sqeLen < 8u || (sqeLen - 4u) > 0x13000u) {
        LogPrint("hw: missing/invalid a740_sqe.fw\n");
        goto fail;
    }
#endif
    sqePayload = sqeLen - 4u;

    g_SqePoolVa     = AllocContig36(SQE_POOL_PAGES * PAGE_SIZE, &g_SqePoolPa);
    g_SysPoolVa     = (volatile ULONG *)AllocContig36(SYS_POOL_PAGES * PAGE_SIZE, &g_SysPoolPa);
    g_PreemptSmmuVa = (A740_CP_SMMU_INFO *)AllocContig36(PREEMPT_SMMU_PAGES * PAGE_SIZE, &g_PreemptSmmuPa);
    g_Cb0KernL1Va   = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL1Pa);
    if (g_PrrPageVa == NULL) {
        g_PrrPageVa = AllocContig36(PAGE_SIZE, &g_PrrPagePa);
        if (g_PrrPageVa != NULL) {
            RtlZeroMemory(g_PrrPageVa, PAGE_SIZE);
            DmbSy();
        }
    }
    if (g_Gicd == NULL) {
        g_Gicd = MapIo(PA_GICD, SZ_GICD);
    }
    if (g_DefaultAs == NULL) {
        g_DefaultAs = HwAsCreate(A740_ASID_KERNEL_CB0, 0u);
    }
    if (!g_SqePoolVa || !g_SysPoolVa || !g_PreemptSmmuVa || !g_Cb0KernL1Va || !g_DefaultAs) goto fail;

    RtlCopyMemory(g_SqePoolVa, fwBuf + 4, sqePayload);
    DmbSy();
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        g_RingVa[r] = g_SysPoolVa + ((SIZE_T)r * 8u * PAGE_SIZE) / 4u;
    }
    g_MemptrsVa   = g_SysPoolVa + (32u * PAGE_SIZE) / 4u;
    g_PwrupVa     = g_SysPoolVa + (33u * PAGE_SIZE) / 4u;
    g_PostambleVa = g_SysPoolVa + (35u * PAGE_SIZE) / 4u;

    /* The firmware saves per-ring state, including GMEM, in these MDLs. */
    BOOLEAN preemptAllocOk = TRUE;
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        PHYSICAL_ADDRESS lo = { 0 }, hi, skip = { 0 };
        hi.QuadPart = A740_SMMU_PA_LIMIT;
        g_PreemptRecMdl[r] = MmAllocatePagesForMdlEx(lo, hi, skip, A740_PREEMPT_RECORD_SIZE,
                                                     MmWriteCombined, MM_ALLOCATE_FULLY_REQUIRED);
        if (g_PreemptRecMdl[r] == NULL) {
            preemptAllocOk = FALSE;
            break;
        }
        g_PreemptRecVa[r] = (A740_PREEMPT_RECORD *)MmGetSystemAddressForMdlSafe(
            g_PreemptRecMdl[r], NormalPagePriority | MdlMappingNoExecute);
        if (g_PreemptRecVa[r] == NULL) {
            preemptAllocOk = FALSE;
            break;
        }
        RtlZeroMemory(g_PreemptRecVa[r], A740_PREEMPT_RECORD_SIZE);
    }

    /* Mainline arm-smmu-qcom.c: try Split TTBR1 (kernel global) + TTBR0 (per-process) first */
    g_SplitPagetables = TRUE;
    g_KernVaBase = A740_TTBR1_BASE;
    if (!KernTtbr1MapLocked(A740_OFF_SQE, g_SqePoolPa, SQE_POOL_PAGES, K_ATTR_SQE_RX_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_RING, g_SysPoolPa, 32u, K_ATTR_GPU_RW_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_MEMPTRS, g_SysPoolPa + 32ULL * PAGE_SIZE, 4u, K_ATTR_GPU_RW_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_PREEMPT_SMMU, g_PreemptSmmuPa, PREEMPT_SMMU_PAGES, K_ATTR_GPU_RW_GLOBAL)) {
        goto fail;
    }
    if (preemptAllocOk) {
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            if (!KernTtbr1MapMdlLocked(A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)r * A740_PREEMPT_REC_STRIDE,
                                       g_PreemptRecMdl[r], PREEMPT_REC_PAGES, K_ATTR_GPU_RW_GLOBAL)) {
                preemptAllocOk = FALSE;
                break;
            }
        }
    }

    if (!ProgramCb0Locked(TRUE)) goto fail;

    /* Hardware-verify TTBR1 translation via QTB ECATS; gracefully fall back to legacy TTBR0 if needed */
    if (QtbEcatsVerifyLocked(A740_TTBR1_BASE + A740_OFF_SQE, g_SqePoolPa, &ecatsPa)) {
        g_ActiveRings = (preemptAllocOk && g_SwitchMode != A740_SWITCH_SINGLE) ? A740_NR_RINGS : 1u;
        LogPrint("hw: QTB ECATS TTBR1 SPLIT MATCH PA=%llx (TCR=0x%08x, per-process TTBR0 active, hw_rings=%u)\n",
                 g_SqePoolPa, A740_SMMU_TCR_SPLIT_39B, g_ActiveRings);
    } else {
        LogPrint("hw: QTB ECATS TTBR1 mismatch (out=%llx exp=%llx), falling back to legacy single-TTBR0\n",
                 ecatsPa, g_SqePoolPa);
        if (!DisableCb0Locked()) goto fail;
        g_SplitPagetables = FALSE;
        g_KernVaBase = 0ULL;
        g_ActiveRings = 1u;
        KeWaitForSingleObject(&g_DefaultAs->Lock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN mapped =
            AsMapRangeLocked(g_DefaultAs, A740_OFF_SQE, NULL, g_SqePoolPa, SQE_POOL_PAGES, K_ATTR_SQE_RX) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_RING, NULL, g_SysPoolPa, 32u, K_ATTR_GPU_RW) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_MEMPTRS, NULL, g_SysPoolPa + 32ULL * PAGE_SIZE, 4u, K_ATTR_GPU_RW) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_PREEMPT_SMMU, NULL, g_PreemptSmmuPa, PREEMPT_SMMU_PAGES, K_ATTR_GPU_RW);
        KeReleaseMutex(&g_DefaultAs->Lock, FALSE);
        if (!mapped || !ProgramCb0Locked(FALSE)) goto fail;
        if (!QtbEcatsVerifyLocked(A740_OFF_SQE, g_SqePoolPa, &ecatsPa)) {
            LogPrint("hw: QTB ECATS legacy mismatch out=%llx exp=%llx\n", ecatsPa, g_SqePoolPa);
            goto fail;
        }
        LogPrint("hw: QTB ECATS legacy MATCH PA=%llx\n", g_SqePoolPa);
    }

    /* Initialize 4 per-ring A740 hardware preemption records + SMMU info blocks (exact mainline a6xx_preempt_hw_init) */
    A740SchedInit(&g_Sched);
    {
        ULONGLONG defTtbr0 = g_DefaultAs->L1Pa | ((ULONGLONG)g_DefaultAs->Asid << 48);
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            A740_CP_SMMU_INFO *sinfo = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)r * PAGE_SIZE);
            A740PreemptSmmuInfoInit(sinfo, defTtbr0, 0u);
            if (g_PreemptRecVa[r] != NULL) {
                A740PreemptRecordInit(g_PreemptRecVa[r],
                                      g_KernVaBase + A740_OFF_RING + (ULONGLONG)r * A740_RING_STRIDE_BYTES,
                                      g_KernVaBase + A740_OFF_MEMPTRS + (MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR) * 4ULL,
                                      g_KernVaBase + A740_OFF_MEMPTRS + (MEMPTRS_RING(r) + MEMPTRS_OFF_BV_RPTR) * 4ULL,
                                      0ULL);
            }
        }
    }
    DmbSy();

    if (!ProgramA740AndStartCpLocked(fwBuf)) goto fail;

    /* The old rings are quiesced. Reset the software stamps before
     * publishing readiness. A submit completing on the new rings must
     * never have its producer or scanout fence cleared by this reset. */
    if (retained) MsmResetSubmissionState();

    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    if (!g_HwMemRundownInit) {
        ExInitializeRundownProtection(&g_HwMemRundown);
        g_HwMemRundownInit = TRUE;
    } else if (!g_HwMemRundownArmed) {
        ExReInitializeRundownProtection(&g_HwMemRundown);
    }
    g_HwMemRundownArmed = TRUE;
    DsbSy();
    NTSTATUS irqStatus = HwSynchronizeInterrupt(HwOpenRuntimeIrqsSyncCb, NULL);
    if (!NT_SUCCESS(irqStatus)) {
        KeReleaseMutex(&g_DcvsLock, FALSE);
        LogPrint("hw: RBBM synchronized open failed st=0x%08x\n", irqStatus);
        goto fail;
    }
    HwDcvsResetStateLocked();
    KeReleaseMutex(&g_DcvsLock, FALSE);
    ok = TRUE;
    {
        ULONG g300En = 0, g300P = 0, g300A = 0, gCtlr = 0, gGrp = 0, gPrio = 0, gCfg = 0;
        ULONGLONG gRouter = 0ULL;
        HwReadGicSpiState(A740_GIC_INTID_GPU, &g300En, &g300P, &g300A);
        HwReadGicSpiDetail(A740_GIC_INTID_GPU, &gCtlr, &gGrp, &gPrio, &gCfg, &gRouter);
#ifndef ADRENO_TARGET_UKE
        if (gPrio > 0u && gPrio < 0xF0u) g_GicGpuSavedPrio = gPrio;
#endif
        LogPrint("hw: Adreno %llu READY (CHIP_ID=%llx CB0(%s)+CB2+GMU+SQE+ZAP hw_rings=%u preempt=%s prr=%u ifpc=%u llcc=%u/%u gic300=%u/%u/%u ctlr=0x%x grp=%u prio=0x%02x cfg=%u router=0x%llx)\n",
                 A740_GPU_ID, A740_CHIP_ID, g_SplitPagetables ? "split-TTBR0/TTBR1" : "legacy-TTBR0",
                 g_ActiveRings, (g_ActiveRings > 1u) ? "on" : "off",
                 g_PrrHwActive ? 1u : 0u, g_IfpcEnabled ? 1u : 0u,
                 g_LlccGpuActive ? 1u : 0u, g_LlccHtwActive ? 1u : 0u,
                 g300En, g300P, g300A, gCtlr, gGrp, gPrio, gCfg, gRouter);
    }

fail:
    if (!ok) {
        NTSTATUS status = HwStopLockedEx(retained);
        if (!NT_SUCCESS(status)) g_BootFailure = status;
    }
    ExFreePoolWithTag(fwBuf, A740_POOL_TAG);
    return ok;
}

static BOOLEAN HwStartLocked(VOID)
{
    /* A failed CP switch test downgrades exactly once per attempt. Never
     * retry other failures or restart with a live translation context. */
    for (;;) {
        g_BootFailure = STATUS_DEVICE_HARDWARE_ERROR;
        A740_SWITCH_MODE attempted = g_SwitchMode;
        if (HwStartAttemptLocked()) return TRUE;
        if (attempted == g_SwitchMode || !g_Cb0SafeFree) return FALSE;
        NT_ASSERT(g_SwitchMode == A740SwitchFallback(attempted));
        LogPrint("hw: preemption self-test fallback 0x%x -> 0x%x after reset\n",
                 A740SwitchControl(attempted), A740SwitchControl(g_SwitchMode));
    }
}

static DXGKRNL_INTERFACE g_DxgkSync;
static EX_RUNDOWN_REF g_DxgkSyncRundown;
static BOOLEAN g_DxgkSyncBound;
static BOOLEAN g_DxgkSyncDrained;

static A740_ADAPTER *g_RuntimeAdapter;
static VOID HwD3Stats(NTSTATUS Status);

VOID HwBindInterruptLock(A740_ADAPTER *Adapter)
{
    PDXGKRNL_INTERFACE Dxgk = Adapter ? &Adapter->Dxgk : NULL;
    g_RuntimeAdapter = Adapter;
    if (Dxgk != NULL) {
        if (g_DxgkSyncDrained) {
            ExReInitializeRundownProtection(&g_DxgkSyncRundown);
            g_DxgkSyncDrained = FALSE;
        }
        RtlCopyMemory(&g_DxgkSync, Dxgk, sizeof(g_DxgkSync));
        g_DxgkSyncBound = TRUE;
        InterlockedExchange(&g_HwStopping, 0);
        InterlockedExchange(&g_AdapterD3, 0);
        g_RestartAfterD3 = FALSE;
        g_ResumeNoDisk = FALSE;
        g_D3Collapses = g_D3Resumes = 0;
        InterlockedExchange(&g_D3LastError, 0);
        HwD3Stats(STATUS_SUCCESS);
    } else if (g_DxgkSyncBound) {
        ExWaitForRundownProtectionRelease(&g_DxgkSyncRundown);
        RtlZeroMemory(&g_DxgkSync, sizeof(g_DxgkSync));
        g_DxgkSyncBound = FALSE;
        g_DxgkSyncDrained = TRUE;
    }
}

static KDEFERRED_ROUTINE HwDcvsWakeDpc;
static VOID HwDcvsWakeDpc(PKDPC Dpc, PVOID Context, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);
    KeSetEvent(&g_DcvsWakeEvent, IO_NO_INCREMENT, FALSE);
}

VOID HwDcvsWake(VOID)
{
    if (g_DcvsStopInit) {
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            KeSetEvent(&g_DcvsWakeEvent, IO_NO_INCREMENT, FALSE);
        } else {
            KeInsertQueueDpc(&g_DcvsWakeDpc, NULL, NULL);
        }
    }
}

VOID HwBeginStop(VOID)
{
    InterlockedExchange(&g_HwStopping, 1);
    EngInterruptTelemetry();
    HwDcvsWake();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    KeReleaseMutex(&g_HwLock, FALSE);
}

typedef struct {
    PKSYNCHRONIZE_ROUTINE Routine;
    PVOID Context;
} A740_SYNC_CALL;

static BOOLEAN HwRuntimeSyncCb(PVOID Context)
{
    const A740_SYNC_CALL *call = (const A740_SYNC_CALL *)Context;
    if (!HwEnterRuntime()) {
        return FALSE;
    }
    BOOLEAN result = InterlockedCompareExchange(&g_RbbmClosing, 0, 0) == 0 &&
                     call->Routine(call->Context);
    HwLeaveRuntime();
    return result;
}

static NTSTATUS HwSynchronizeInterrupt(PKSYNCHRONIZE_ROUTINE Routine, PVOID Context)
{
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    BOOLEAN result = FALSE;
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL && ExAcquireRundownProtection(&g_DxgkSyncRundown)) {
        if (g_DxgkSync.DxgkCbSynchronizeExecution != NULL) {
            status = g_DxgkSync.DxgkCbSynchronizeExecution(
                g_DxgkSync.DeviceHandle, Routine, Context, 0u, &result);
        }
        ExReleaseRundownProtection(&g_DxgkSyncRundown);
    }
    if (A740SyncSucceeded(NT_SUCCESS(status), result)) {
        return STATUS_SUCCESS;
    }
    InterlockedIncrement(&g_SyncFailures);
    return NT_SUCCESS(status) ? STATUS_DEVICE_NOT_READY : status;
}

static NTSTATUS HwSynchronizeRuntime(PKSYNCHRONIZE_ROUTINE Routine, PVOID Context)
{
    A740_SYNC_CALL call = { Routine, Context };
    return HwSynchronizeInterrupt(HwRuntimeSyncCb, &call);
}

static BOOLEAN HwKeepaliveSyncCb(PVOID Context)
{
    BOOLEAN on = *(const BOOLEAN *)Context;
    if (g_Gmu == NULL) {
        return TRUE;
    }
    if (on) {
        if (++g_KeepaliveRef == 1) {
            GmuDwW32(0x1F8C3u, 1u);
            DmbSy();
        }
    } else {
        if (g_KeepaliveRef > 0 && --g_KeepaliveRef == 0) {
            GmuDwW32(0x1F8C3u, 0u);
            DmbSy();
        }
    }
    return TRUE;
}

static BOOLEAN HwKeepaliveRefUpdate(BOOLEAN On)
{
    return NT_SUCCESS(HwSynchronizeRuntime(HwKeepaliveSyncCb, &On));
}

/* Public API */
static VOID HwDcvsThreadStart(VOID);
static VOID HwDcvsThreadStop(VOID);

typedef struct _A740_FENCE_ACCT {
    ULONG   Fence;
    ULONG   Pid;
    ULONG   Weight;
    BOOLEAN Active;
} A740_FENCE_ACCT;

typedef struct _A740_PID_BUSY {
    ULONG    Pid;
    LONG     PendingBusyUs;
    LONGLONG FirstSubmitQpc;
    LONGLONG LastSubmitQpc;
    ULONG    LastFence;
} A740_PID_BUSY;

#define A740_PID_BUSY_SLOTS 32u
#define A740_FENCE_ACCT_SLOTS 128u

static KSPIN_LOCK       g_BusyAcctLock;
static BOOLEAN          g_BusyAcctInit = FALSE;
static A740_FENCE_ACCT  g_FenceAcct[A740_FENCE_ACCT_SLOTS];
static ULONG            g_FenceAcctIdx = 0u;
static A740_PID_BUSY    g_PidBusy[A740_PID_BUSY_SLOTS];
static ULONGLONG        g_AcctLastBusy = 0ULL;
static LONGLONG         g_AcctLastQpc = 0LL;
static ULONG            g_AcctLastSubmitPid = 0u;
static ULONG            g_AcctEpoch;
static BOOLEAN          g_AcctSampleValid;


VOID HwInit(VOID)
{
    LARGE_INTEGER frequency;
    (void)KeQueryPerformanceCounter(&frequency);
    g_QpcFrequency = frequency.QuadPart;
    ExInitializeRundownProtection(&g_DxgkSyncRundown);
    KeInitializeSpinLock(&g_RetiredAsLock);
    KeInitializeMutex(&g_HwLock, 0);
    KeInitializeMutex(&g_DcvsLock, 0);
    KeInitializeMutex(&g_TlbLock, 0);
    KeInitializeSpinLock(&g_HwAsidLock);
    A740AsidPoolInit(&g_HwAsidPool);
    RtlZeroMemory(g_HwExtAsidBitmap, sizeof(g_HwExtAsidBitmap));
    g_HwNextCtxSeqno = 0;
    g_HwAsidPoolInit = TRUE;
    KeInitializeSpinLock(&g_FenceWaiterLock);
    InitializeListHead(&g_FenceWaiterList);
    g_FenceEventInit = TRUE;
    ExInitializeRundownProtection(&g_HwMemRundown);
    ExWaitForRundownProtectionRelease(&g_HwMemRundown);
    g_HwMemRundownInit = TRUE;
    g_HwMemRundownArmed = FALSE;
    g_LastCheckedIrqCount = 0u;
    KeInitializeEvent(&g_DcvsStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&g_DcvsWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeDpc(&g_DcvsWakeDpc, HwDcvsWakeDpc, NULL);
    g_DcvsWakeBoostPending = 0;
    g_DcvsStopInit = TRUE;
    g_DcvsThread = NULL;
    g_HwReady = FALSE; g_HwWedged = FALSE; g_FaultCount = 0;
    g_SuspendCount = 0;
    RtlZeroMemory(&g_LastFaultInfo, sizeof(g_LastFaultInfo));
    g_Cb0Active = FALSE; g_Cb2Active = FALSE; g_OobHeld = FALSE;
    g_CpHalted = FALSE; g_Cb0SafeFree = TRUE;
    g_SplitPagetables = TRUE; g_KernVaBase = A740_TTBR1_BASE;
    g_ActiveTtbr0Pa = 0ULL; g_ActiveAsid = 0u;
    g_IrqCount = 0; g_IsrEntries = 0; g_FenceIrqCount = 0; g_FenceWaiters = 0; g_LastRbbmFault = 0;
    g_FenceIrqArmed = 0; g_FenceIrqArmCount = 0;
    g_KeepaliveRef = 0;
    KeInitializeSpinLock(&g_BusyAcctLock);
    RtlZeroMemory(g_FenceAcct, sizeof(g_FenceAcct));
    RtlZeroMemory(g_PidBusy, sizeof(g_PidBusy));
    g_FenceAcctIdx = 0u;
    g_AcctLastBusy = 0ULL;
    g_AcctLastQpc = 0LL;
    g_AcctLastSubmitPid = 0u;
    g_AcctEpoch = 0u;
    g_AcctSampleValid = FALSE;
    g_BusyAcctInit = TRUE;
}

/* Non-destructive GIC distributor samples. */
static VOID HwReadGicSpiState(ULONG IntId, PULONG En, PULONG Pend, PULONG Act)
{
    ULONG reg, bit;
    if (En)   *En = 0u;
    if (Pend) *Pend = 0u;
    if (Act)  *Act = 0u;
    if (g_Gicd == NULL || IntId >= 1020u) return;
    reg = IntId >> 5;
    bit = IntId & 31u;
    if (En)   *En   = (R32(g_Gicd, 0x0100u + reg * 4u) >> bit) & 1u; /* GICD_ISENABLER */
    if (Pend) *Pend = (R32(g_Gicd, 0x0200u + reg * 4u) >> bit) & 1u; /* GICD_ISPENDR   */
    if (Act)  *Act  = (R32(g_Gicd, 0x0300u + reg * 4u) >> bit) & 1u; /* GICD_ISACTIVER */
}

static VOID HwReadGicSpiDetail(ULONG IntId, PULONG Ctlr, PULONG Grp, PULONG Prio, PULONG Cfg, PULONGLONG Router)
{
    if (Ctlr)   *Ctlr = 0u;
    if (Grp)    *Grp = 0u;
    if (Prio)   *Prio = 0u;
    if (Cfg)    *Cfg = 0u;
    if (Router) *Router = 0ULL;
    if (g_Gicd == NULL || IntId >= 1020u) return;
    if (Ctlr)   *Ctlr = R32(g_Gicd, 0x0000u);
    if (Grp)    *Grp  = (R32(g_Gicd, 0x0080u + (IntId >> 5) * 4u) >> (IntId & 31u)) & 1u;
    if (Prio)   *Prio = (R32(g_Gicd, 0x0400u + (IntId & ~3u)) >> ((IntId & 3u) * 8u)) & 0xFFu;
    if (Cfg)    *Cfg  = (R32(g_Gicd, 0x0C00u + (IntId >> 4) * 4u) >> ((IntId & 15u) * 2u)) & 3u;
    if (Router && IntId >= 32u) {
        ULONG lo = R32(g_Gicd, 0x6000u + IntId * 8u);
        ULONG hi = R32(g_Gicd, 0x6000u + IntId * 8u + 4u);
        *Router = ((ULONGLONG)hi << 32) | (ULONGLONG)lo;
    }
}

#ifdef ADRENO_TARGET_UKE
/* SM7675 routes KGSL and MDSS as two exclusive level interrupts. Only
 * release a latched pending bit with the peripheral masked. Windows owns
 * the enable, active state, group, priority, trigger mode and affinity. */
#define UKE_GICD_ICPENDR 0x0280u
#define UKE_GICD_CTLR_RWP (1u << 31)

static BOOLEAN HwStalledSpi(const A740_IRQ_SAMPLE *Sample)
{
    return Sample->Enabled && Sample->Pending && !Sample->Active &&
           Sample->Group == 1u && Sample->Config == 0u &&
           !(Sample->Ctlr & UKE_GICD_CTLR_RWP);
}

static VOID HwSampleSpi(ULONG IntId, A740_IRQ_SAMPLE *Sample)
{
    HwReadGicSpiState(IntId, &Sample->Enabled, &Sample->Pending, &Sample->Active);
    HwReadGicSpiDetail(IntId, &Sample->Ctlr, &Sample->Group, &Sample->Priority,
                       &Sample->Config, &Sample->Router);
}

/* The owner has confirmed a lost IRQ, masked the source and flushed the
 * mask write. Re-sample after the mask, since an ISR or deassertion may
 * already have retired it. A level still asserted must remain pending. */
static NTSTATUS HwClearMaskedSpi(ULONG IntId)
{
    NT_ASSERT(IntId == A740_GIC_INTID_GPU || IntId == A740_GIC_INTID_MDSS);
    A740_IRQ_SAMPLE s;
    DsbSy();
    HwSampleSpi(IntId, &s);
    if (!HwStalledSpi(&s)) return STATUS_NOT_FOUND;
    W32(g_Gicd, UKE_GICD_ICPENDR + (IntId >> 5) * 4u, 1u << (IntId & 31u));
    DsbSy();
    HwReadGicSpiState(IntId, &s.Enabled, &s.Pending, &s.Active);
    return s.Enabled && !s.Pending && !s.Active ? STATUS_SUCCESS : STATUS_DEVICE_BUSY;
}

BOOLEAN HwDpuIrqPending(VOID)
{
    A740_IRQ_SAMPLE s;
    if (!HwEnterRuntime()) return FALSE;
    HwSampleSpi(A740_GIC_INTID_MDSS, &s);
    HwLeaveRuntime();
    return HwStalledSpi(&s);
}

NTSTATUS HwClearStaleDpuPending(VOID)
{
    if (!HwEnterRuntime()) return STATUS_DEVICE_NOT_READY;
    NTSTATUS st = HwClearMaskedSpi(A740_GIC_INTID_MDSS);
    HwLeaveRuntime();
    return st;
}

ULONG HwActiveLines(VOID)
{
    ULONG gpu, mdss;
    if (!HwEnterRuntime()) return A740_IRQ_UNKNOWN;
    HwReadGicSpiState(A740_GIC_INTID_MDSS, NULL, NULL, &mdss);
    HwReadGicSpiState(A740_GIC_INTID_GPU, NULL, NULL, &gpu);
    HwLeaveRuntime();
    return (gpu ? A740_IRQ_KGSL : 0u) | (mdss ? A740_IRQ_DPU : 0u);
}

/* Sample only on producer transitions, after releasing the display locks. */
VOID HwLogDpuIrqState(VOID)
{
    A740_IRQ_SAMPLE sample;
    if (!HwEnterRuntime()) return;
    if (g_Gicd == NULL) {
        HwLeaveRuntime();
        return;
    }
    HwSampleSpi(A740_GIC_INTID_MDSS, &sample);
    HwLeaveRuntime();
    LogPrint("disp: MDSS GIC en=%u pend=%u active=%u group=%u prio=0x%x cfg=%u router=0x%llx\n",
             sample.Enabled, sample.Pending, sample.Active, sample.Group, sample.Priority,
             sample.Config, sample.Router);
}
#endif

static VOID HwSampleIrqDirql(A740_IRQ_SAMPLE *Sample)
{
    Sample->Status = KgslR32(0x0201u);
    Sample->Mask = KgslR32(0x0038u);
    HwReadGicSpiState(A740_GIC_INTID_GPU, &Sample->Enabled, &Sample->Pending, &Sample->Active);
    HwReadGicSpiDetail(A740_GIC_INTID_GPU, &Sample->Ctlr, &Sample->Group, &Sample->Priority,
                       &Sample->Config, &Sample->Router);
}

/* Mainline Linux a6xx_irq() equivalent: GIC_SPI 300 (GSIV 0x14C) RBBM interrupt handler (DIRQL)
 * Register dword offsets verified against Linux mainline drivers/gpu/drm/msm/registers/adreno/a6xx.xml:
 *   REG_A6XX_RBBM_INT_CLEAR_CMD         = 0x0037
 *   REG_A6XX_RBBM_INT_0_MASK            = 0x0038
 *   REG_A6XX_RBBM_INT_0_STATUS          = 0x0201
 *   REG_A6XX_GMU_GMU_PWR_COL_KEEPALIVE  = 0x1F8C3
 *   REG_A6XX_GMU_AO_AHB_FENCE_CTRL      = 0x23B10
 */
#define A740_RBBM_INT_ERROR_BITS  ((1u << 1) | (1u << 9) | (1u << 23) | (1u << 24) | \
                                   (1u << 28) | (1u << 29))
#define A740_RBBM_INT_BASE_MASK   (A740_RBBM_INT_CP_SW | A740_RBBM_INT_ERROR_BITS)
#define A740_RBBM_INT_ACTIVE_MASK (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_BASE_MASK)

static BOOLEAN HwOpenRuntimeIrqsSyncCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    if (!HwMaskRbbmIrqs()) return FALSE;
    g_LastCheckedIrqCount = (ULONG)g_IrqCount;
    g_LastPendingIrqBits = 0;
    g_PendingIrqQpc = 0;
    g_IrqStallReports = 0;
    g_FirstIrqStall.Valid = FALSE;
    InterlockedExchange(&g_RbbmClosing, 0);
    InterlockedExchange(&g_FenceIrqArmed, 0);
    g_HwWedged = FALSE;
    g_HwReady = TRUE;
    InterlockedExchange(&g_RuntimeOnline, 1);
    /* Fence bit 20 stays masked until a waiter or another ring requests it.
     * Bit 29 (SWFUSEVIOLATION) is RAZ/WI on Adreno 732 (reads back 0x11800302). */
    KgslW32(A740_RBBM_INT_MASK, A740_RBBM_INT_BASE_MASK);
    DsbSy();
    {
        const ULONG requiredMask = A740_RBBM_INT_CP_SW | (1u << 1) | (1u << 9) |
                                   (1u << 23) | (1u << 24) | (1u << 28);
        ULONG readback = KgslR32(A740_RBBM_INT_MASK);
        return readback != MAXULONG &&
               (readback & requiredMask) == requiredMask &&
               (readback & A740_RBBM_INT_FENCE_BITS) == 0u;
    }
}

static VOID HwPreemptTriggerDirql(VOID);
static BOOLEAN HwAnyOtherRingPendingDirql(VOID);
static VOID HwRepairCurWptrDirql(VOID);

/* DIRQL-only one-shot arming of BIT(20) CP_CACHE_FLUSH_TS */
static VOID HwArmFenceIrqDirql(VOID)
{
    if (!g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return;
    }
    if (InterlockedCompareExchange(&g_FenceIrqArmed, 0, 0) == 0) {
        ULONG mask = KgslR32(0x0038u);
        if (mask == MAXULONG) {
            return;
        }
        if (!(mask & A740_RBBM_INT_FENCE_BITS)) {
            KgslW32(0x0037u, A740_RBBM_INT_FENCE_BITS);
            DsbSy();
            (void)KgslR32(0x0201u);
            KgslW32(0x0038u, mask | A740_RBBM_INT_FENCE_BITS);
            DsbSy();
            (void)KgslR32(0x0038u);
        }
        InterlockedExchange(&g_FenceIrqArmed, 1);
        InterlockedIncrement(&g_FenceIrqArmCount);
    }
}

/* DIRQL-serialized one-shot arming of BIT(20) CP_CACHE_FLUSH_TS for sleeping fence waiters
 * and stranded secondary rings (prevents 4-ring preemption + one-shot IRQ starvation). */
static BOOLEAN HwArmFenceIrqSyncCb(PVOID Context)
{
    if (!g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return FALSE;
    }
    if (g_ActiveRings > 1u) HwPreemptTriggerDirql();
    else HwRepairCurWptrDirql();
    BOOLEAN work = HwAnyOtherRingPendingDirql();
    if (work || *(const BOOLEAN *)Context) {
        HwArmFenceIrqDirql();
    }
    return TRUE;
}

NTSTATUS HwArmFenceIrq(BOOLEAN ForWaiter)
{
    if (!g_HwReady || g_HwWedged || KeGetCurrentIrql() > DISPATCH_LEVEL ||
        InterlockedCompareExchange(&g_HwStopping, 0, 0) != 0) {
        return STATUS_DEVICE_NOT_READY;
    }
    return HwSynchronizeRuntime(HwArmFenceIrqSyncCb, &ForWaiter);
}

/* Called in the interrupt synchronization domain. Report exhausted AHB retries. */
static BOOLEAN HwFencedWriteDirql(ULONG RegDw, ULONG Val, ULONG Mask)
{
    for (ULONG i = 0; i <= 64u; i++) {
        KgslW32(RegDw, Val);
        DsbSy();
        if (!g_IfpcEnabled || (GmuDwR32(0x23B13u) & Mask) == 0u) {
            return TRUE;
        }
        if (i < 64u) {
            KeStallExecutionProcessor(5u);
        }
    }
    return FALSE;
}

static VOID HwPreemptKeepaliveDirql(BOOLEAN On)
{
    if (g_Gmu != NULL && g_IfpcEnabled) {
        GmuDwW32(REG_A6XX_GMU_PWR_COL_PREEMPT_KEEPALIVE, On ? 1u : 0u);
        DmbSy();
        if (On) {
            for (ULONG t = 0; t < 200u; t++) {
                if (GmuDwR32(0x23B10u) == 0u) {
                    break;
                }
                KeStallExecutionProcessor(1u);
            }
        }
    }
}

static VOID HwTracePreemptDirql(A740_TRACE_SOURCE Source, A740_RING_SAMPLE Sample,
                               ULONG Ring, ULONG Wptr, ULONG Result)
{
    A740_PREEMPT_TRACE *entry = &g_PreemptTrace[g_PreemptTraceNext];
    *entry = (A740_PREEMPT_TRACE){
        KeQueryPerformanceCounter(NULL).QuadPart, Sample.base, g_Preempt.Gen,
        g_Preempt.Src, g_Preempt.Dst, (ULONG)Source, Sample.cntl, g_CurRing,
        g_Preempt.RecWptr, Ring, Wptr, Result, Sample.cntl_before, (ULONG)Sample.stable
    };
    g_PreemptTraceNext = (g_PreemptTraceNext + 1u) % A740_PREEMPT_TRACE_COUNT;
    if (g_PreemptTraceCount < A740_PREEMPT_TRACE_COUNT) {
        g_PreemptTraceCount++;
    }
}

static VOID HwFaultPreemptDirql(VOID)
{
    if (g_PreemptState != A740_PREEMPT_FAULTED) {
        g_CurRing = A740_NO_RING;
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_FAULTED);
        HwDcvsWake();
        InterlockedIncrement(&g_PreemptFaults);
        InterlockedOr((volatile LONG *)&g_PendingErrStatus, A740_RBBM_INT_CP_SW);
        InterlockedExchange(&g_PreemptRecoveryPending, 1);
        HwPreemptKeepaliveDirql(FALSE);
    }
}

static BOOLEAN HwOwnsRingDirql(ULONG Ring, A740_RING_SAMPLE Sample)
{
    return Ring < g_ActiveRings &&
           A740RingIsOwned(Sample, g_RingIova[Ring], g_CurRing, Ring,
                           g_PreemptState == A740_PREEMPT_NONE);
}

/* The sole runtime doorbell. g_RingWptr records a fully staged packet boundary. */
static BOOLEAN HwPublishWptrDirql(ULONG Ring, A740_TRACE_SOURCE Source)
{
    ULONG wptr = g_RingWptr[Ring];
    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    BOOLEAN accepted = FALSE;
    g_RingRestoreWptr[Ring] = TRUE;
    BOOLEAN parkedSource = Source == A740_TRACE_YIELD_REARM &&
        Ring == g_Preempt.Src && g_PreemptState == A740_PREEMPT_TRIGGERED &&
        A740CanRepairStop(sample, g_RingIova[Ring],
                         (KgslR32(A740_RBBM_INT_STATUS) | g_PendingErrStatus) & A740_RBBM_INT_ERROR_BITS,
                         2u, KgslR32(A740_CP_RB_RPTR), g_Preempt.IdleWptr, KgslR32(0x0210u)) &&
        KgslR32(A740_CP_RB_WPTR) == g_Preempt.IdleWptr;
    if (parkedSource || HwOwnsRingDirql(Ring, sample)) {
        accepted = HwFencedWriteDirql(A740_CP_RB_WPTR, wptr, 1u) &&
                   KgslR32(A740_CP_RB_WPTR) == wptr;
        if (accepted) {
            g_RingRestoreWptr[Ring] = FALSE;
        } else {
            HwFaultPreemptDirql();
        }
    } else if (Ring == g_CurRing && g_PreemptState == A740_PREEMPT_NONE) {
        /* Confirmed mismatch or exhausted MMIO retries. Leave the doorbell pending. */
        HwFaultPreemptDirql();
    }
    HwTracePreemptDirql(Source, sample, Ring, wptr, accepted);
    return accepted;
}

static VOID HwRepairCurWptrDirql(VOID)
{
    ULONG ring = g_CurRing;
    if (ring < g_ActiveRings && g_PreemptState == A740_PREEMPT_NONE &&
        KgslR32(A740_CP_RB_WPTR) != g_RingWptr[ring]) {
        (void)HwPublishWptrDirql(ring, A740_TRACE_IDLE_WPTR);
    }
}

static VOID HwSetRingEntryDirql(ULONG Ring, ULONG Rptr)
{
    g_RingEntryRptr = Rptr & KGSL_RING_MASK;
    g_RingEntryDone = g_MemptrsVa[MEMPTRS_RING(Ring) + MEMPTRS_OFF_FENCE_BR];
    g_Preempt.EntryIb = g_MemptrsVa[MEMPTRS_RING(Ring) + MEMPTRS_OFF_ACTIVE_IB];
    g_Preempt.EntryRemaining = g_Preempt.EntryIb ? KgslR32(A740_CP_IB1_REM_SIZE) : 0u;
    /* SYNC|BR (2) + optional SMMU update (33) + pseudo/amble (17)
     * plus one dword to ensure SQE moved past the complete prologue. */
    g_RingEntryDwords = g_RingVa[Ring][(Rptr + 2u) & KGSL_RING_MASK] ==
                        Pm4Type7(A740_CP_SET_PSEUDO_REG, 12u) ?
                        A740_PREEMPT_MIN_DW_PLAIN : A740_PREEMPT_MIN_DW_SMMU;
}

static BOOLEAN HwSafeYieldBoundaryDirql(ULONG Ring, BOOLEAN WaitBriefly)
{
    if (g_RingVa[Ring] == NULL) return FALSE;
    for (ULONG us = 0; ; us++) {
        ULONG br = KgslR32(A740_CP_RB_RPTR);
        ULONG bv = KgslR32(0x0A66u);
        ULONG wp = KgslR32(A740_CP_RB_WPTR);
        if (br != MAXULONG && bv != MAXULONG && wp != MAXULONG &&
            !A740PreemptIsBvYieldHazard((const volatile uint32_t *)g_RingVa[Ring], br, bv, wp, KGSL_RING_MASK)) {
            return TRUE;
        }
        if (!WaitBriefly || us == 8u) return FALSE;
        KeStallExecutionProcessor(1u);
    }
}

/* Caller verified the current ring immediately before using its live RPTR. */
static ULONG HwPickNextRingDirql(VOID)
{
    for (ULONG r = 0; r < g_ActiveRings; r++) {
        ULONG rptr = (r == g_CurRing)
                     ? (KgslR32(A740_CP_RB_RPTR) & KGSL_RING_MASK)
                     : (g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR] & KGSL_RING_MASK);
        BOOLEAN empty = (g_RingWptr[r] == rptr &&
                         !g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_ACTIVE_IB]);
        if (!empty && r == g_CurRing) {
            ULONG done = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
            empty = ((LONG)(done - g_RingSubmittedFence[r]) >= 0);
        }
        if (!empty) {
            return r;
        }
    }
    return g_CurRing;
}

static BOOLEAN HwCheckPreemptDirql(ULONG Generation, A740_TRACE_SOURCE Source)
{
    LONG state = g_PreemptState;
    BOOLEAN allowed = A740CanCheckSwitch(state, Source == A740_TRACE_READBACK) != 0;
    if (Generation != g_Preempt.Gen || !allowed) {
        if (Source == A740_TRACE_CP_SW) {
            A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
            HwTracePreemptDirql(Source, sample, A740_NO_RING, 0u, A740_SWITCH_WAIT);
        }
        return FALSE;
    }

    ULONG dst = g_Preempt.Dst;
    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    if (dst >= g_ActiveRings || g_Preempt.Src >= g_ActiveRings ||
        g_PreemptRecVa[dst] == NULL || g_PreemptRecVa[g_Preempt.Src] == NULL) {
        HwTracePreemptDirql(Source, sample, dst, 0u, A740_SWITCH_FAULT);
        HwFaultPreemptDirql();
        return FALSE;
    }
    ULONG error = g_PreemptRecVa[g_Preempt.Src]->err_no | g_PreemptRecVa[dst]->err_no;
    error |= (KgslR32(0x0201u) | g_PendingErrStatus) & A740_RBBM_INT_ERROR_BITS;
    A740_SWITCH_RESULT result = A740CheckSwitch(sample, g_RingIova[dst], error,
                                               g_Preempt.Gen, Generation, allowed);
    if (Source != A740_TRACE_POLL || result == A740_SWITCH_COMPLETE || result == A740_SWITCH_FAULT) {
        HwTracePreemptDirql(Source, sample, dst, 0u, (ULONG)result);
    }

    if (result == A740_SWITCH_COMPLETE) {
        if (dst == 0u && g_Preempt.Ring0Queued)
            A740RingWaitEnd(&g_Preempt.Ring0Waits, &g_Preempt.Ring0Queued,
                            KeQueryPerformanceCounter(NULL).QuadPart, g_QpcFrequency,
                            g_MemptrsVa[MEMPTRS_RING(g_Preempt.Src) + MEMPTRS_OFF_ACTIVE_IB]);
        HwSetRingEntryDirql(dst, g_PreemptRecVa[dst]->rptr);
        g_CurRing = dst;
        InterlockedExchange64(&g_PreemptDeadlineQpc, 0);
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
        HwDcvsWake();
        InterlockedIncrement(&g_PreemptCount);
        HwTracePreemptDirql(A740_TRACE_COMPLETE, sample, dst, 0u, (ULONG)Source);
        if (KgslR32(A740_CP_RB_WPTR) == g_RingWptr[dst]) {
            g_RingRestoreWptr[dst] = FALSE;
        } else {
            (void)HwPublishWptrDirql(dst, A740_TRACE_RESTORE_WPTR);
        }
        HwPreemptKeepaliveDirql(FALSE);
        return TRUE;
    }

    if (result == A740_SWITCH_FAULT) {
        HwFaultPreemptDirql();
        return FALSE;
    }
    if (result == A740_SWITCH_ARMED) {
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_TRIGGERED);
    } else if (state == A740_PREEMPT_START) {
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_VERIFY);
    }

    LONGLONG elapsed = KeQueryPerformanceCounter(NULL).QuadPart - g_Preempt.Started;
    if (g_QpcFrequency > 0 && elapsed >= g_QpcFrequency * A740_PREEMPT_IDLE_TIMEOUT_MS / 1000) {
        BOOLEAN busy = sample.stable && (sample.cntl & A740_SWITCH_BUSY) != 0u;
        BOOLEAN idle = sample.stable && !busy &&
                       ((sample.cntl & A740_SWITCH_STOP) == 0u ||
                        ((KgslR32(A740_CP_RB_RPTR) & KGSL_RING_MASK) ==
                         (KgslR32(A740_CP_RB_WPTR) & KGSL_RING_MASK) &&
                         (KgslR32(0x0210u) & ~1u) == 0u));
        if (idle || elapsed >= g_QpcFrequency * A740_PREEMPT_BUSY_TIMEOUT_MS / 1000) {
            HwTracePreemptDirql(A740_TRACE_TIMEOUT, sample, dst, 0u, (ULONG)result);
            HwFaultPreemptDirql();
        }
    }
    return FALSE;
}

static BOOLEAN HwClearSourceStopDirql(ULONG Src)
{
    if (!HwFencedWriteDirql(A740_SWITCH_CNTL, 0u, 2u)) {
        HwFaultPreemptDirql();
        return FALSE;
    }
    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    if (!sample.stable || (sample.cntl & A740_SWITCH_ERROR) != 0u) {
        HwFaultPreemptDirql();
        return FALSE;
    }
    return A740CanRearmStop(sample, g_RingIova[Src]) != 0;
}

static BOOLEAN HwSetStopAgainDirql(ULONG Src)
{
    if (!A740CanRearmStop(A740ReadRingSample(HwReadKgslReg, NULL), g_RingIova[Src])) return FALSE;
    if (HwFencedWriteDirql(A740_SWITCH_CNTL, A740SwitchControl(g_SwitchMode), 2u)) {
        return TRUE;
    }
    HwFaultPreemptDirql();
    return FALSE;
}

static BOOLEAN HwRestoredTtbr0MatchesDirql(ULONG Dst)
{
    if (g_Smmu == NULL || g_PreemptSmmuVa == NULL || g_MemptrsVa == NULL) return FALSE;
    const A740_CP_SMMU_INFO *info =
        (const A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)Dst * PAGE_SIZE);
    ULONG slot = MEMPTRS_RING(Dst) + MEMPTRS_OFF_TTBR0_LO;
    ULONGLONG saved = ((ULONGLONG)g_MemptrsVa[slot + 1u] << 32) | g_MemptrsVa[slot];
    ULONGLONG active = R64(g_Smmu, CB0_OFF + 0x020u);
    return active != 0 && active != ~0ULL && (active == info->ttbr0 || active == saved);
}

static VOID HwRepairPreemptStopDirql(VOID)
{
    if (g_PreemptState != A740_PREEMPT_TRIGGERED || g_Preempt.StopRepairTried ||
        g_QpcFrequency <= 0) return;

    LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
    LONGLONG ticks = now - g_Preempt.Started;
    LONGLONG idleTicks = g_QpcFrequency * 2 / 1000;
    if (ticks < idleTicks) return;

    ULONG src = g_Preempt.Src;
    ULONG dst = g_Preempt.Dst;
    if (src >= g_ActiveRings || dst >= g_ActiveRings ||
        g_PreemptRecVa[src] == NULL || g_PreemptRecVa[dst] == NULL) return;

    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    ULONG errors = g_PreemptRecVa[src]->err_no | g_PreemptRecVa[dst]->err_no |
                   ((KgslR32(A740_RBBM_INT_STATUS) | g_PendingErrStatus) & A740_RBBM_INT_ERROR_BITS);
    ULONG rp = KgslR32(A740_CP_RB_RPTR);
    ULONG wp = KgslR32(A740_CP_RB_WPTR);
    ULONG status = KgslR32(0x0210u);
    ULONG ring = sample.base == g_RingIova[dst] ? dst : src;
    BOOLEAN idle = A740CanRepairStop(sample, g_RingIova[ring], errors, 2, rp, wp, status) &&
                   wp <= KGSL_RING_MASK;
    if (!idle) {
        g_Preempt.IdleSince = 0;
        /* SQE may miss the edge while BR is still running. Retry once when
         * the switch itself is idle and the BR/BV packet boundary is safe. */
        if (ring == src && sample.stable && sample.base == g_RingIova[src] &&
            (sample.cntl & (A740_SWITCH_ACTIVE | A740_SWITCH_ERROR)) == A740_SWITCH_STOP &&
            ticks >= 2 * idleTicks && errors == 0u && status != MAXULONG &&
            (status & ~1u) != 0u && HwSafeYieldBoundaryDirql(src, FALSE)) {
            sample = A740ReadRingSample(HwReadKgslReg, NULL);
            if (sample.stable && sample.base == g_RingIova[src] &&
                (sample.cntl & (A740_SWITCH_ACTIVE | A740_SWITCH_ERROR)) == A740_SWITCH_STOP) {
                g_Preempt.StopRepairTried = TRUE;
                if (HwClearSourceStopDirql(src)) {
                    if (HwSafeYieldBoundaryDirql(src, FALSE)) (void)HwSetStopAgainDirql(src);
                    else HwFaultPreemptDirql();
                }
            }
        }
        return;
    }
    if (g_Preempt.IdleSince == 0 || g_Preempt.IdleRing != ring || g_Preempt.IdleWptr != wp) {
        g_Preempt.IdleRing = ring;
        g_Preempt.IdleWptr = wp;
        g_Preempt.IdleSince = now;
        return;
    }
    if (now - g_Preempt.IdleSince < idleTicks || !HwSafeYieldBoundaryDirql(ring, FALSE)) return;

    sample = A740ReadRingSample(HwReadKgslReg, NULL);
    if (!A740CanRepairStop(sample, g_RingIova[ring], errors, 2u,
                          KgslR32(A740_CP_RB_RPTR), wp, KgslR32(0x0210u)) ||
        KgslR32(A740_CP_RB_WPTR) != wp) return;
    if (ring == dst) {
        if (!HwRestoredTtbr0MatchesDirql(dst)) return;
        sample = A740ReadRingSample(HwReadKgslReg, NULL);
        if (!A740CanRepairStop(sample, g_RingIova[dst], errors, 2u, wp, wp, status)) return;
        g_Preempt.StopRepairTried = TRUE;
        if (!HwFencedWriteDirql(A740_SWITCH_CNTL, 0u, 2u)) HwFaultPreemptDirql();
        return;
    }
    if (g_RingVa[src] == NULL) return;
    BOOLEAN appendYield = g_RingWptr[src] == wp;

    /* Only the worker holding g_HwLock calls this helper. If a user batch
     * already owns this ring space, re-arm without changing WPTR. */
    g_Preempt.StopRepairTried = TRUE;
    if (!HwClearSourceStopDirql(src)) return;
    if (!appendYield) {
        (void)HwSetStopAgainDirql(src);
        return;
    }
    volatile ULONG *sourceRing = g_RingVa[src];
    static const ULONG yieldPayload[] = { 0u, 0u, 1u, 0u };
    sourceRing[wp & KGSL_RING_MASK] = Pm4Type7(0x17u, 1u);
    sourceRing[(wp + 1u) & KGSL_RING_MASK] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
    sourceRing[(wp + 2u) & KGSL_RING_MASK] = Pm4Type7(0x65u, 1u);
    sourceRing[(wp + 3u) & KGSL_RING_MASK] = 0x0Eu;
    sourceRing[(wp + 4u) & KGSL_RING_MASK] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
    for (ULONG i = 0; i < RTL_NUMBER_OF(yieldPayload); i++) {
        sourceRing[(wp + 5u + i) & KGSL_RING_MASK] = yieldPayload[i];
    }
    DsbSy();
    if (!HwSetStopAgainDirql(src)) return;
    g_RingWptr[src] = (wp + 9u) & KGSL_RING_MASK;
    if (!HwPublishWptrDirql(src, A740_TRACE_YIELD_REARM) && g_PreemptState != A740_PREEMPT_FAULTED) {
        /* If the source stopped being the hardware owner, discard the
         * unpublished synthetic packet. No user pointer/Fence was changed. */
        g_RingWptr[src] = wp;
        g_RingRestoreWptr[src] = FALSE;
    }
}

static VOID HwPreemptReconcileDirql(VOID)
{
    if (g_ActiveRings > 1u && g_PreemptState != A740_PREEMPT_NONE && !g_HwWedged) {
        (void)HwCheckPreemptDirql(g_Preempt.Gen, A740_TRACE_POLL);
    }
}

static VOID HwPreemptTriggerDirql(VOID)
{
    if (g_ActiveRings <= 1u || !g_HwReady || g_HwWedged || g_PreemptSmmuVa == NULL ||
        g_MemptrsVa == NULL || InterlockedCompareExchange(&g_HwStopping, 0, 0) != 0) {
        return;
    }
    HwPreemptReconcileDirql();
    if (g_PreemptState != A740_PREEMPT_NONE) {
        return;
    }

    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    if (!HwOwnsRingDirql(g_CurRing, sample)) {
        HwTracePreemptDirql(A740_TRACE_OWNERSHIP, sample, g_CurRing, 0u,
                            sample.stable ? A740_SWITCH_FAULT : A740_SWITCH_WAIT);
        /* An unstable sample reaches here only after all MMIO retries. */
        HwFaultPreemptDirql();
        return;
    }

    ULONG next = HwPickNextRingDirql();
    if (next == g_CurRing) {
        HwRepairCurWptrDirql();
        return;
    }

    ULONG rp = KgslR32(A740_CP_RB_RPTR);
    ULONG wp = KgslR32(A740_CP_RB_WPTR);
    ULONG done = g_MemptrsVa[MEMPTRS_RING(g_CurRing) + MEMPTRS_OFF_FENCE_BR];
    BOOLEAN unpublished = g_RingEntryDwords != 0u && rp == wp && wp != g_RingWptr[g_CurRing] &&
                          rp == g_RingEntryRptr && done == g_RingEntryDone;
    int progressed = A740PreemptCanSwitchCurRing(g_RingEntryDwords != 0u, g_RingEntryRptr,
                                                g_RingEntryDone, rp, wp, done,
                                                g_RingEntryDwords, KGSL_RING_MASK);
    if (!progressed && g_Preempt.EntryIb && rp == g_RingEntryRptr) {
        ULONG live = g_MemptrsVa[MEMPTRS_RING(g_CurRing) + MEMPTRS_OFF_ACTIVE_IB];
        progressed = A740ResumedIbAdvanced(g_Preempt.EntryIb, g_Preempt.EntryRemaining,
                                           live, KgslR32(A740_CP_IB1_REM_SIZE));
    }
    if (unpublished || !progressed) {
        HwRepairCurWptrDirql();
        HwArmFenceIrqDirql();
        return;
    }
    if (!HwSafeYieldBoundaryDirql(g_CurRing, TRUE)) {
        HwArmFenceIrqDirql();
        return;
    }

    A740_PREEMPT_RECORD *rec = g_PreemptRecVa[next];
    if (rec == NULL || g_PreemptRecVa[g_CurRing] == NULL) {
        HwFaultPreemptDirql();
        return;
    }
    ULONG gen = ++g_Preempt.Gen;
    g_Preempt.Src = g_CurRing;
    g_Preempt.Dst = next;
    g_Preempt.RecWptr = g_RingWptr[next];
    g_Preempt.StopRepairTried = FALSE;
    g_Preempt.IdleSince = 0;
    g_Preempt.Started = KeQueryPerformanceCounter(NULL).QuadPart;
    if (g_QpcFrequency > 0) {
        InterlockedExchange64(&g_PreemptDeadlineQpc,
                              g_Preempt.Started + g_QpcFrequency * A740_PREEMPT_BUSY_TIMEOUT_MS / 1000);
    }
    HwTracePreemptDirql(A740_TRACE_TRIGGER, sample, next, 0u, 0u);
    g_CurRing = A740_NO_RING;
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_START);
    HwDcvsWake();

    A740_CP_SMMU_INFO *sinfo = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)next * PAGE_SIZE);
    ULONG slot = MEMPTRS_RING(next) + MEMPTRS_OFF_TTBR0_LO;
    ULONGLONG ringTtbr0 = ((ULONGLONG)g_MemptrsVa[slot + 1u] << 32) | g_MemptrsVa[slot];
    if (ringTtbr0 == 0ULL) {
        ringTtbr0 = g_RingTtbr0Pa[next] | ((ULONGLONG)g_RingAsid[next] << 48);
    }
    sinfo->ttbr0 = ringTtbr0;
    sinfo->context_idr = g_MemptrsVa[slot + 2u];
    rec->wptr = g_Preempt.RecWptr;
    DsbSy();

    HwPreemptKeepaliveDirql(TRUE);
    ULONGLONG smmuIova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + (ULONGLONG)next * PAGE_SIZE;
    ULONGLONG recIova = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)next * A740_PREEMPT_REC_STRIDE;
    if (!HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmuIova, 2u) ||
        !HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmuIova >> 32), 2u) ||
        !HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)recIova, 2u) ||
        !HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(recIova >> 32), 2u)) {
        sample = A740ReadRingSample(HwReadKgslReg, NULL);
        HwTracePreemptDirql(A740_TRACE_READBACK, sample, next, 0u, A740_SWITCH_FAULT);
        HwFaultPreemptDirql();
        return;
    }
    /* A trigger is an edge. Verify a single write even if the transaction finishes before readback. */
    KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, A740SwitchControl(g_SwitchMode));
    DsbSy();
    (void)HwCheckPreemptDirql(gen, A740_TRACE_READBACK);
}

static BOOLEAN HwPreemptIrqDirql(VOID)
{
    return g_ActiveRings > 1u && !g_HwWedged &&
           HwCheckPreemptDirql(g_Preempt.Gen, A740_TRACE_CP_SW);
}

/* Fast zero-MMIO check: does any ring other than g_CurRing have pending work, or is a preempt active? */
static BOOLEAN HwAnyOtherRingPendingDirql(VOID)
{
    volatile ULONG *memptrs = g_MemptrsVa;
    ULONG activeRings = g_ActiveRings;
    if (activeRings > A740_NR_RINGS) {
        activeRings = A740_NR_RINGS;
    }
    if (!g_HwReady || activeRings <= 1u || memptrs == NULL) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_PreemptState, 0, 0) != A740_PREEMPT_NONE) {
        return TRUE;
    }
    if (g_CurRing >= g_ActiveRings || g_RingRestoreWptr[g_CurRing]) {
        return TRUE;
    }
    for (ULONG r = 0u; r < activeRings; r++) {
        if (r == g_CurRing) {
            continue;
        }
        ULONG rptr = memptrs[MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR] & KGSL_RING_MASK;
        if (g_RingWptr[r] != rptr || memptrs[MEMPTRS_RING(r) + MEMPTRS_OFF_ACTIVE_IB]) {
            return TRUE;
        }
    }
    return FALSE;
}

VOID HwRecordInterruptEntry(VOID)
{
    InterlockedIncrement(&g_OuterIsrEntries);
    InterlockedExchange(&g_LastIsrCpu, (LONG)KeGetCurrentProcessorNumberEx(NULL));
    InterlockedExchange64(&g_LastIsrQpc, KeQueryPerformanceCounter(NULL).QuadPart);
}

BOOLEAN HwIsr(PBOOLEAN QueueDpc, BOOLEAN RequirePending)
{
    ULONG status, mask;
    BOOLEAN handled = !RequirePending;

    if (QueueDpc != NULL) {
        *QueueDpc = FALSE;
    }
    if (!HwEnterRuntime()) {
        /* SPI 300 is exclusive. A pending GIC delivery can outlive a masked RBBM source. */
        InterlockedIncrement(&g_IsrReadyRejects);
        if (handled) {
            InterlockedIncrement(&g_IsrOfflineHandled);
        }
        return handled;
    }
    InterlockedIncrement(&g_IsrEntries);

    if (g_IfpcEnabled) {
        if (++g_KeepaliveRef == 1) {
            GmuDwW32(0x1F8C3u, 1u);
            DmbSy();
        }
        for (ULONG t = 0; t < 200u; t++) {
            if (GmuDwR32(0x23B10u) == 0u) {
                break;
            }
            KeStallExecutionProcessor(1u);
        }
    }

    if (InterlockedCompareExchange(&g_RbbmClosing, 0, 0) != 0) {
        (void)HwMaskRbbmIrqs();
        InterlockedIncrement(&g_IsrOfflineHandled);
        goto isr_done;
    }

    /* On-demand one-shot fence IRQ handler:
     * When BIT(20) CP_CACHE_FLUSH_TS fires, IMMEDIATELY mask BIT(20) back to BASE_MASK
     * BEFORE clearing RBBM_INT_CLEAR_CMD and returning to GICv3 EOI. This guarantees
     * SPI 300 is strictly LOW at EOI (eliminating back-to-back level-high interrupt storms
     * that trip Windows ARM64 HAL GICD_ICENABLER storm protection), while HwDpc wakes all
     * sleeping waiters so any still-pending waiter cleanly re-arms BIT(20) at PASSIVE_LEVEL. */
    mask = KgslR32(0x0038u);
    status = KgslR32(0x0201u); /* REG_A6XX_RBBM_INT_0_STATUS */
    if (status == 0u) {
        InterlockedIncrement(&g_IsrZeroStatus);
    } else if (status == MAXULONG) {
        InterlockedIncrement(&g_IsrInvalidStatus);
    }
    if (RequirePending && (status == MAXULONG || (status & mask) == 0u)) {
        goto isr_done;
    }
    handled = TRUE;
    if (RequirePending) {
        HwRecordInterruptEntry();
    }
    if (status != 0u && status != 0xFFFFFFFFu) {
        BOOLEAN sawFence = FALSE;
        ULONG pass;
        for (pass = 0u; pass < 8u && status != 0u && status != 0xFFFFFFFFu; pass++) {
            if (status & A740_RBBM_INT_FENCE_BITS) {
                sawFence = TRUE;
                /* One-shot disarm BIT(20) BEFORE clearing 0x0037 so a follow-up submit cannot
                 * re-assert SPI 300 while we are clearing/EOI-ing! */
                mask &= ~A740_RBBM_INT_FENCE_BITS;
                KgslW32(0x0038u, mask);
                InterlockedExchange(&g_FenceIrqArmed, 0);
            }
            KgslW32(0x0037u, status); /* REG_A6XX_RBBM_INT_CLEAR_CMD */
            DsbSy();

            if (pass == 0u) {
                InterlockedIncrement(&g_IrqCount);
            }
            if (status & A740_RBBM_INT_ERROR_BITS) {
                g_LastRbbmFault = status;
                InterlockedOr((volatile LONG *)&g_PendingErrStatus, status & A740_RBBM_INT_ERROR_BITS);
                InterlockedIncrement(&g_ErrIrqCount);
                if (QueueDpc != NULL) *QueueDpc = TRUE;
            }
            if (status & A740_RBBM_INT_CP_SW) {
                InterlockedIncrement(&g_IsrCpSw);
                if (HwPreemptIrqDirql()) {
                    HwPreemptTriggerDirql();
                }
            }
            if (status & A740_RBBM_INT_FENCE_BITS) {
                InterlockedIncrement(&g_FenceIrqCount);
                HwDcvsWake();
                if (HwAnyOtherRingPendingDirql()) {
                    HwPreemptTriggerDirql();
                }
            }
            /* Re-read AFTER preemption work to ensure all enabled bits are LOW before GIC EOI */
            status = KgslR32(0x0201u);
            if ((status & mask) == 0u) {
                break;
            }
        }
        if (pass == 8u && status != MAXULONG && (status & mask) != 0u) {
            InterlockedIncrement(&g_IsrDrainExhaust);
        }
        /* Mask noisy sticky error bits while keeping CP_SW active */
        if (status != 0xFFFFFFFFu &&
            ((status & mask) & ~(A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW)) != 0u) {
            mask &= (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW);
            KgslW32(0x0038u, mask);
            KgslW32(0x0037u, status);
            DsbSy();
            (void)KgslR32(0x0201u);
        }
        DmbSy();
        if (QueueDpc != NULL && (sawFence || InterlockedCompareExchange(&g_FenceWaiters, 0, 0) > 0)) {
            *QueueDpc = TRUE;
        }
    }

isr_done:
    if (g_IfpcEnabled && g_KeepaliveRef > 0 && --g_KeepaliveRef == 0) {
        GmuDwW32(0x1F8C3u, 0u);
        DsbSy();
    }
    HwLeaveRuntime();
    return handled;
}

static ULONG HwCompletedFenceOnline(const volatile ULONG *Memptrs, ULONG ActiveRings);

static BOOLEAN HwIsFenceDoneOnline(ULONG Fence)
{
    const volatile ULONG *memptrs = g_MemptrsVa;
    ULONG count = min(g_ActiveRings, A740_NR_RINGS);
    if (memptrs == NULL) return FALSE;
    DmbSy();
    if (count <= 1u) return (LONG)(memptrs[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] - Fence) >= 0;

    ULONGLONG tag = (ULONGLONG)InterlockedCompareExchange64(&g_FenceRingTab[Fence & A740_FENCE_RING_MASK], 0, 0);
    ULONG ring = A740FenceTaggedRing(tag, Fence, count);
    DmbSy();
    if (ring != A740_NO_RING) {
        return (LONG)(memptrs[MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BR] - Fence) >= 0;
    }
    return (LONG)(HwCompletedFenceOnline(memptrs, count) - Fence) >= 0;
}

static ULONG HwCompletedFenceWithMemptrs(volatile ULONG *memptrs, ULONG activeRings)
{
    if (activeRings <= 1u) {
        return memptrs[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR];
    }
    /* Return conservative global watermark: min completed across busy rings, or max across all if idle */
    BOOLEAN anyBusy = FALSE;
    ULONG minBusy = 0u;
    ULONG maxDone = memptrs[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR];
    for (ULONG r = 0; r < activeRings; r++) {
        ULONG done = memptrs[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        ULONG sub  = g_RingSubmittedFence[r];
        if ((LONG)(done - maxDone) > 0) maxDone = done;
        if ((LONG)(sub - done) > 0) {
            if (!anyBusy || (LONG)(done - minBusy) < 0) {
                minBusy = done;
                anyBusy = TRUE;
            }
        }
    }
    return anyBusy ? minBusy : maxDone;
}

static BOOLEAN HwIsFenceDone(ULONG Fence)
{
    if (Fence == 0u) return TRUE;

    /* A WDDM MMIO flip may run at DIRQL, where kernel rundown
     * protection is unavailable. The ISR gate also drains before ring teardown.
     * Both paths must use exactly the same tagged-ring completion test. */
    BOOLEAN deviceIrql = KeGetCurrentIrql() > DISPATCH_LEVEL;
    if (deviceIrql ? !HwEnterRuntime() : !HwAcquireMemRef()) return FALSE;
    BOOLEAN done = g_HwReady && HwIsFenceDoneOnline(Fence);
    if (deviceIrql) HwLeaveRuntime();
    else HwReleaseMemRef();
    return done;
}

/* Publish before arming the one-shot interrupt. Both kinds of waiters
 * recheck the fence after arming to cover an already-retired packet. */
static BOOLEAN HwRegisterFenceWaiter(A740_FENCE_WAITER *Waiter, ULONG Fence)
{
    KLOCK_QUEUE_HANDLE lq;
    KeInitializeEvent(&Waiter->Event, NotificationEvent, FALSE);
    Waiter->TargetFence = Fence;
    KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
    BOOLEAN pending = !HwIsFenceDone(Fence);
    if (pending) {
        InsertTailList(&g_FenceWaiterList, &Waiter->Link);
        InterlockedIncrement(&g_FenceWaiters);
    }
    KeReleaseInStackQueuedSpinLock(&lq);
    return pending;
}

static VOID HwUnregisterFenceWaiter(A740_FENCE_WAITER *Waiter)
{
    KLOCK_QUEUE_HANDLE lq;
    KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
    RemoveEntryList(&Waiter->Link);
    InterlockedDecrement(&g_FenceWaiters);
    KeReleaseInStackQueuedSpinLock(&lq);
}

static VOID HwWakeFenceWaiters(BOOLEAN WakeAll)
{
    KLOCK_QUEUE_HANDLE lq;
    BOOLEAN hasPending = FALSE;
    BOOLEAN needArm = FALSE;

    if (!g_FenceEventInit) {
        return;
    }
    KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
    for (PLIST_ENTRY e = g_FenceWaiterList.Flink; e != &g_FenceWaiterList; e = e->Flink) {
        A740_FENCE_WAITER *w = CONTAINING_RECORD(e, A740_FENCE_WAITER, Link);
        if (WakeAll || HwIsFenceDone(w->TargetFence)) {
            KeSetEvent(&w->Event, IO_VIDEO_INCREMENT, FALSE);
        } else {
            hasPending = TRUE;
        }
    }
    KeReleaseInStackQueuedSpinLock(&lq);

    needArm = hasPending;
    if (!WakeAll && !needArm && g_HwReady && HwAcquireMemRef()) {
        if (g_HwReady && g_ActiveRings > 1u && HwAnyOtherRingPendingDirql()) {
            needArm = TRUE;
        }
        HwReleaseMemRef();
    }

    if (!WakeAll && g_HwReady && needArm) {
        (void)HwArmFenceIrq(hasPending);
        /* Close the narrow window where a waiter's fence retired right before HwArmFenceIrq()
         * cleared stale BIT(20): re-scan satisfied waiters once after arming BIT(20). */
        if (hasPending) {
            KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
            for (PLIST_ENTRY e = g_FenceWaiterList.Flink; e != &g_FenceWaiterList; e = e->Flink) {
                A740_FENCE_WAITER *w = CONTAINING_RECORD(e, A740_FENCE_WAITER, Link);
                if (HwIsFenceDone(w->TargetFence)) {
                    KeSetEvent(&w->Event, IO_VIDEO_INCREMENT, FALSE);
                }
            }
            KeReleaseInStackQueuedSpinLock(&lq);
        }
    }
}

VOID HwDpc(VOID)
{
    /* Wake ONLY satisfied waiters (eliminating thundering-herd WakeAll storms); if unsatisfied
     * waiters or another pending ring remain, HwWakeFenceWaiters re-arms BIT(20) once cleanly. */
    if (HwEnterRuntime()) {
        HwWakeFenceWaiters(FALSE);
        MsmNotifyConsumerProgress();
        HwLeaveRuntime();
        HwAccountBusyCycles();
    }
}

ULONG HwIrqCount(VOID)
{
    return (ULONG)InterlockedCompareExchange(&g_IrqCount, 0, 0);
}

static BOOLEAN HwReadCounter64(volatile UCHAR *Base, ULONG Low, PULONGLONG Value)
{
    if (Base == NULL) return FALSE;
    for (ULONG attempt = 0; attempt < 4u; attempt++) {
        ULONG hi = R32(Base, Low + 4u);
        ULONG lo = R32(Base, Low);
        if (hi == R32(Base, Low + 4u) && (hi != MAXULONG || lo != MAXULONG)) {
            *Value = ((ULONGLONG)hi << 32) | lo;
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN HwTryReadGpuBusyCycles(PULONGLONG Value)
{
    if (InterlockedCompareExchange(&g_CurrentFState, 0, 0) > 0) return FALSE;
    if (!HwEnterRuntime()) return FALSE;
    BOOLEAN valid = FALSE;
    if (g_HwReady && HwAcquireMemRef()) {
        volatile UCHAR *gmu = g_Gmu;
        if (g_HwReady && gmu != NULL && InterlockedCompareExchange(&g_CurrentFState, 0, 0) == 0) {
            valid = HwReadCounter64(gmu, GMU_GPU_BUSY_XO_LO, Value);
        }
        HwReleaseMemRef();
    }
    HwLeaveRuntime();
    return valid;
}

ULONGLONG HwReadGpuBusyCycles(VOID)
{
    ULONGLONG cycles = 0ULL;
    (void)HwTryReadGpuBusyCycles(&cycles);
    return cycles;
}

static A740_PID_BUSY *HwFindOrAllocPidSlotLocked(ULONG Pid, LONGLONG NowQpc)
{
    A740_PID_BUSY *freeSlot = NULL;
    A740_PID_BUSY *lruSlot = &g_PidBusy[0];
    LONGLONG lruTs = 0x7FFFFFFFFFFFFFFFLL;

    if (Pid == 0u) return NULL;
    for (ULONG i = 0u; i < A740_PID_BUSY_SLOTS; i++) {
        if (g_PidBusy[i].Pid == Pid) {
            return &g_PidBusy[i];
        }
        if (g_PidBusy[i].Pid == 0u && freeSlot == NULL) {
            freeSlot = &g_PidBusy[i];
        }
        LONGLONG ts = g_PidBusy[i].LastSubmitQpc;
        if (ts < lruTs) {
            lruTs = ts;
            lruSlot = &g_PidBusy[i];
        }
    }
    A740_PID_BUSY *s = (freeSlot != NULL) ? freeSlot : lruSlot;
    RtlZeroMemory(s, sizeof(*s));
    s->Pid = Pid;
    s->FirstSubmitQpc = NowQpc;
    s->LastSubmitQpc = NowQpc;
    return s;
}

static VOID HwAddPidBusyLocked(ULONG Pid, LONG AddUs, LONGLONG NowQpc)
{
    if (Pid == 0u || AddUs <= 0) return;
    A740_PID_BUSY *s = HwFindOrAllocPidSlotLocked(Pid, NowQpc);
    if (s == NULL) return;
    s->PendingBusyUs = A740BusyAccumulateDebt(s->PendingBusyUs, AddUs);
}

static VOID HwResetBusyLocked(ULONG Epoch)
{
    RtlZeroMemory(g_PidBusy, sizeof(g_PidBusy));
    RtlZeroMemory(g_FenceAcct, sizeof(g_FenceAcct));
    g_FenceAcctIdx = 0u;
    g_AcctLastSubmitPid = 0u;
    g_AcctSampleValid = FALSE;
    g_AcctEpoch = Epoch;
}

/* Attribute global GMU busy deltas using the current hardware fence mix. */
static BOOLEAN HwAccountBusyCyclesLocked(LONGLONG NowQpc, LONGLONG Freq)
{
    if (HwIsAdapterInD3() || g_HwStopping || !HwEnterRuntime()) return FALSE;
    ULONG epoch = g_HwEpoch;
    ULONGLONG curBusy;
    if (!HwReadCounter64(g_Gmu, GMU_GPU_BUSY_XO_LO, &curBusy)) {
        g_AcctSampleValid = FALSE;
        HwLeaveRuntime();
        return FALSE;
    }
    if (g_AcctEpoch != epoch || (g_AcctSampleValid && curBusy < g_AcctLastBusy)) {
        HwResetBusyLocked(epoch);
    }
    ULONGLONG dUs = 0;
    if (g_AcctSampleValid && Freq > 0 && NowQpc > g_AcctLastQpc) {
        ULONGLONG elapsedUs = ((ULONGLONG)(NowQpc - g_AcctLastQpc) * 1000000ULL) / (ULONGLONG)Freq;
        dUs = A740BusyElapsedUs(curBusy - g_AcctLastBusy, elapsedUs);
    }
    if (!g_AcctSampleValid || NowQpc > g_AcctLastQpc) {
        g_AcctLastBusy = curBusy;
        g_AcctLastQpc = NowQpc;
        g_AcctSampleValid = TRUE;
    }

    ULONG donePids[16];
    ULONGLONG doneWeights[16];
    ULONG doneCount = 0u;
    ULONGLONG doneTotalW = 0ULL;

    ULONG livePids[16];
    ULONGLONG liveWeights[16];
    ULONG liveCount = 0u;
    ULONGLONG liveTotalW = 0ULL;

    for (ULONG i = 0u; i < A740_FENCE_ACCT_SLOTS; i++) {
        A740_FENCE_ACCT *e = &g_FenceAcct[i];
        if (!e->Active) continue;
        BOOLEAN isDone = HwIsFenceDoneOnline(e->Fence);
        if (isDone) {
            e->Active = FALSE;
            ULONG idx = doneCount;
            for (ULONG j = 0u; j < doneCount; j++) {
                if (donePids[j] == e->Pid) { idx = j; break; }
            }
            if (idx == doneCount && doneCount < 16u) {
                donePids[doneCount] = e->Pid;
                doneWeights[doneCount] = 0ULL;
                doneCount++;
            }
            if (idx < doneCount) {
                doneWeights[idx] += (ULONGLONG)e->Weight;
                doneTotalW += (ULONGLONG)e->Weight;
            }
        } else {
            ULONG idx = liveCount;
            for (ULONG j = 0u; j < liveCount; j++) {
                if (livePids[j] == e->Pid) { idx = j; break; }
            }
            if (idx == liveCount && liveCount < 16u) {
                livePids[liveCount] = e->Pid;
                liveWeights[liveCount] = 0ULL;
                liveCount++;
            }
            if (idx < liveCount) {
                liveWeights[idx] += (ULONGLONG)e->Weight;
                liveTotalW += (ULONGLONG)e->Weight;
            }
        }
    }

    HwLeaveRuntime();
    if (dUs == 0ULL) return TRUE;

    if (doneCount > 0u && doneTotalW > 0ULL) {
        ULONGLONG distributed = 0ULL;
        for (ULONG j = 0u; j < doneCount; j++) {
            ULONGLONG share = A740BusyShare(dUs, distributed, doneWeights[j], doneTotalW,
                                            j + 1u == doneCount);
            distributed += share;
            HwAddPidBusyLocked(donePids[j], (LONG)share, NowQpc);
        }
    } else if (liveCount > 0u && liveTotalW > 0ULL) {
        ULONGLONG distributed = 0ULL;
        for (ULONG j = 0u; j < liveCount; j++) {
            ULONGLONG share = A740BusyShare(dUs, distributed, liveWeights[j], liveTotalW,
                                            j + 1u == liveCount);
            distributed += share;
            HwAddPidBusyLocked(livePids[j], (LONG)share, NowQpc);
        }
    } else if (g_AcctLastSubmitPid != 0u) {
        HwAddPidBusyLocked(g_AcctLastSubmitPid, (LONG)dUs, NowQpc);
    }
    return TRUE;
}

VOID HwAccountBusyCycles(VOID)
{
    KIRQL irql;
    LARGE_INTEGER freq = { 0 }, now;
    if (!g_BusyAcctInit || !g_HwReady) return;
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    now = KeQueryPerformanceCounter(&freq);
    HwAccountBusyCyclesLocked(now.QuadPart, freq.QuadPart);
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
}

static VOID HwRecordFenceSubmit(ULONG Fence, ULONG Pid, ULONG TotalDwords)
{
    KIRQL irql;
    LARGE_INTEGER freq = { 0 }, now;
    if (!g_BusyAcctInit || Pid == 0u || Fence == 0u) return;
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    now = KeQueryPerformanceCounter(&freq);
    if (!HwAccountBusyCyclesLocked(now.QuadPart, freq.QuadPart)) {
        KeReleaseSpinLock(&g_BusyAcctLock, irql);
        return;
    }
    A740_FENCE_ACCT *e = &g_FenceAcct[g_FenceAcctIdx++ & (A740_FENCE_ACCT_SLOTS - 1u)];
    e->Fence = Fence;
    e->Pid = Pid;
    e->Weight = (TotalDwords >= 64u) ? (TotalDwords / 64u) : 1u;
    e->Active = TRUE;
    A740_PID_BUSY *s = HwFindOrAllocPidSlotLocked(Pid, now.QuadPart);
    if (s != NULL) {
        s->LastSubmitQpc = now.QuadPart;
        s->LastFence = Fence;
    }
    g_AcctLastSubmitPid = Pid;
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
}

/* Capture at Render, before the WDDM queue can fall behind the escape
 * stream. Never chase later submissions or trust a user-supplied PID. */
A740_TELEMETRY HwCaptureTelemetry(ULONG Pid)
{
    KIRQL irql;
    A740_TELEMETRY sample = { 0 };
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    if (g_AcctEpoch == g_HwEpoch && !HwIsAdapterInD3() && g_HwReady) {
        for (ULONG i = 0u; i < A740_PID_BUSY_SLOTS; i++) {
            const A740_PID_BUSY *s = &g_PidBusy[i];
            if (s->Pid == Pid && s->LastFence != 0u) {
                sample.Pid = Pid;
                sample.Fence = s->LastFence;
                sample.FirstSubmitQpc = s->FirstSubmitQpc;
                break;
            }
        }
    }
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
    return sample;
}

/* A counter restart, D3 or LRU eviction invalidates outstanding claims.
 * Stale completions must never recreate a slot or charge a different PID. */
static A740_PID_BUSY *HwTelemetrySlotLocked(A740_TELEMETRY Sample)
{
    if (g_AcctEpoch != g_HwEpoch || !g_HwReady || g_HwStopping ||
        g_HwWedged || HwIsAdapterInD3()) return NULL;
    for (ULONG i = 0u; i < A740_PID_BUSY_SLOTS; i++) {
        A740_PID_BUSY *s = &g_PidBusy[i];
        if (s->Pid == Sample.Pid && s->FirstSubmitQpc == Sample.FirstSubmitQpc)
            return s;
    }
    return NULL;
}

/* The escape has already submitted the work. Follow its fence on the
 * existing IRQ waiter list, without spinning, recovering or blocking a
 * display, paging, power or preemption request behind a long shader. */
ULONG HwClaimTelemetryUs(A740_TELEMETRY Sample, PKEVENT Interrupt)
{
    A740_FENCE_WAITER waiter;
    KIRQL irql;
    ULONG take = 0u;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL && Sample.Pid && Sample.Fence);
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    BOOLEAN valid = HwTelemetrySlotLocked(Sample) != NULL;
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
    if (!valid) return 0u;

    if (!KeReadStateEvent(Interrupt) && HwRegisterFenceWaiter(&waiter, Sample.Fence)) {
        if (!KeReadStateEvent(Interrupt) && NT_SUCCESS(HwArmFenceIrq(TRUE)) &&
            !HwIsFenceDone(Sample.Fence)) {
            PVOID objects[] = { Interrupt, &waiter.Event };
            LARGE_INTEGER timeout;
            /* Bound a lost interrupt to one accounting window. A timeout
             * here is never cause for GPU recovery. */
            timeout.QuadPart = -((LONGLONG)A740_PID_MAX_DEBT_US * 10LL);
            (void)KeWaitForMultipleObjects(RTL_NUMBER_OF(objects), objects, WaitAny,
                                           Executive, KernelMode, FALSE, &timeout, NULL);
        }
        HwUnregisterFenceWaiter(&waiter);
    }

    /* Include time up to the IRQ (or early wake). A long frame can span
     * many UMD ping periods. The worker subtracts time already observed
     * by VidSch before using any remaining GMU budget. */
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
    if (HwAccountBusyCyclesLocked(now.QuadPart, g_QpcFrequency)) {
        A740_PID_BUSY *s = HwTelemetrySlotLocked(Sample);
        if (s != NULL && s->PendingBusyUs > 0) {
            take = (ULONG)s->PendingBusyUs;
            s->PendingBusyUs = 0;
        }
    }
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
    return take;
}

VOID HwAdjustTelemetryUs(A740_TELEMETRY Sample, LONG DeltaUs)
{
    KIRQL irql;
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    A740_PID_BUSY *s = HwTelemetrySlotLocked(Sample);
    if (s != NULL) s->PendingBusyUs = A740BusyAccumulateDebt(s->PendingBusyUs, DeltaUs);
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
}

static BOOLEAN HwDcvsSendVoteLocked(ULONG GpuLvl, ULONG BwLvl, ULONGLONG FreqHz, PCSTR Label);

VOID HwPreloadFirmwareCache(VOID)
{
    PUCHAR fwBuf;
    ULONG gmuLen = 0u, sqeLen = 0u, zapLen = 0u;
    BOOLEAN hasGmu = FALSE, hasSqe = FALSE, hasZap = FALSE;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    fwBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, 131072u, A740_POOL_TAG);
    if (fwBuf == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
#ifdef ADRENO_TARGET_UKE
    hasGmu = HwLoadFwCachedLocked(A740_FW_GMU,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_gmu.bin",
                                  L"\\??\\C:\\Users\\Public\\gen71100_gmu.bin",
                                  fwBuf, 131072u, &gmuLen, TRUE);
    hasSqe = HwLoadFwCachedLocked(A740_FW_SQE,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_sqe.fw",
                                  L"\\??\\C:\\Users\\Public\\gen71100_sqe.fw",
                                  fwBuf, 131072u, &sqeLen, TRUE);
    hasZap = HwLoadFwCachedLocked(A740_FW_ZAP,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno732\\gen71100_zap.mbn",
                                  L"\\??\\C:\\Users\\Public\\gen71100_zap.mbn",
                                  fwBuf, 131072u, &zapLen, TRUE);
#else
    hasGmu = HwLoadFwCachedLocked(A740_FW_GMU,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\gmu_gen70200.bin",
                                  L"\\??\\C:\\Users\\Public\\gmu_gen70200.bin",
                                  fwBuf, 131072u, &gmuLen, TRUE);
    hasSqe = HwLoadFwCachedLocked(A740_FW_SQE,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\a740_sqe.fw",
                                  L"\\??\\C:\\Users\\Public\\a740_sqe.fw",
                                  fwBuf, 131072u, &sqeLen, TRUE);
    hasZap = HwLoadFwCachedLocked(A740_FW_ZAP,
                                  L"\\??\\C:\\Windows\\System32\\drivers\\adreno740\\a740_zap.mbn",
                                  L"\\??\\C:\\Users\\Public\\a740_zap.mbn",
                                  fwBuf, 131072u, &zapLen, TRUE);
#endif
    KeReleaseMutex(&g_HwLock, FALSE);
    ExFreePoolWithTag(fwBuf, A740_POOL_TAG);
    LogPrint("hw: firmware cache preloaded gmu=%u(%uB) sqe=%u(%uB) zap=%u(%uB)\n",
             hasGmu ? 1u : 0u, gmuLen, hasSqe ? 1u : 0u, sqeLen, hasZap ? 1u : 0u, zapLen);
}

BOOLEAN HwIsAdapterInD3(VOID)
{
    return (BOOLEAN)(InterlockedCompareExchange(&g_AdapterD3, 0, 0) != 0);
}

static VOID HwD3Stats(NTSTATUS Status)
{
    if (!NT_SUCCESS(Status)) InterlockedExchange(&g_D3LastError, Status);
    const A740_POWER_VALUE stats[] = {
        { L"GpuD3LastError", (ULONG)InterlockedCompareExchange(&g_D3LastError, 0, 0) },
        { L"GpuD3CollapseCount", g_D3Collapses },
        { L"GpuD3ResumeCount", g_D3Resumes },
        { L"GpuD3LastStatus", (ULONG)Status }
    };
    TgWritePowerStats(stats, RTL_NUMBER_OF(stats));
    LogPrint("hw: D3 collapse=%u resume=%u status=%08x\n", g_D3Collapses, g_D3Resumes, Status);
}

/* g_HwLock has excluded new doorbells. Keep preemption and fence IRQs
 * live until all priority queues have retired and the current CP is idle. */
static BOOLEAN HwD3IdleSync(PVOID Context)
{
    BOOLEAN *idle = Context;
    if (g_PreemptState == A740_PREEMPT_FAULTED || g_HwWedged || g_CurRing >= g_ActiveRings)
        return FALSE;
    if (g_ActiveRings > 1u) {
        HwRepairPreemptStopDirql();
        HwPreemptTriggerDirql();
        if (HwAnyOtherRingPendingDirql()) return TRUE;
    }
    DmbSy();
    for (ULONG r = 0; r < g_ActiveRings; ++r) {
        ULONG done = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        if ((LONG)(done - g_RingSubmittedFence[r]) < 0 ||
            g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_ACTIVE_IB]) return TRUE;
    }
    ULONG rp = KgslR32(A740_CP_RB_RPTR);
    *idle = rp == g_RingWptr[g_CurRing] && rp == KgslR32(A740_CP_RB_WPTR) &&
            (KgslR32(0x0210u) & ~1u) == 0;
    return TRUE;
}

static NTSTATUS HwDrainD3Locked(VOID)
{
    if (!HwKeepaliveVote(TRUE)) return STATUS_DEVICE_NOT_READY;
    NTSTATUS st;
    ULONGLONG deadline = KeQueryInterruptTime() + 5000000ULL;
    do {
        BOOLEAN idle = FALSE;
        st = HwSynchronizeRuntime(HwD3IdleSync, &idle);
        if (!NT_SUCCESS(st) || idle) break;
        st = STATUS_IO_TIMEOUT;
        SleepMs(1u);
    } while (KeQueryInterruptTime() < deadline);
    (void)HwKeepaliveVote(FALSE);
    return st;
}

NTSTATUS HwAdapterSuspend(BOOLEAN ColdPowerDown)
{
    BOOLEAN collapse = ColdPowerDown;
#ifdef ADRENO_TARGET_UKE
    collapse = collapse || g_GpuD3PowerCollapse;
#endif
    NTSTATUS status = STATUS_SUCCESS;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    /* A failed shutdown can leave MMIO and DMA pools, or just the ARC
     * client, pending release. A repeated Dx must retry that teardown. */
    BOOLEAN needsStop = g_HwReady || g_Cb0Active || g_Cb2Active || g_Gmu || g_Kgsl ||
                        g_ZapState != A740_ZAP_OFF;
#ifdef ADRENO_TARGET_UKE
    needsStop = needsStop || g_UkeArb.Connected;
#endif
    if (HwIsAdapterInD3() && (!collapse || !needsStop)) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_SUCCESS;
    }
    /* Serialize with TDR first. The DCVS mutex is a barrier against an
     * in-flight HFI transaction. The worker parks indefinitely on its
     * event in D3, so no thread join is needed under either mutex. */
    InterlockedExchange(&g_AdapterD3, 1);
    EngInterruptTelemetry();
    EngCancelPendingFState();
    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    KeReleaseMutex(&g_DcvsLock, FALSE);
    HwDcvsWake();

    if (g_HwReady) {
        status = HwDrainD3Locked();
        if (!NT_SUCCESS(status) && !ColdPowerDown) {
            InterlockedExchange(&g_AdapterD3, 0);
            KeReleaseMutex(&g_HwLock, FALSE);
            HwDcvsWake();
            HwD3Stats(status);
            return status;
        }
        if (!NT_SUCCESS(status)) LogPrint("hw: system shutdown forced CP stop %08x\n", status);
    }

    if (collapse && needsStop) {
        g_RestartAfterD3 = TRUE;
        InterlockedExchange64(&g_PreemptDeadlineQpc, 0);
        InterlockedExchange(&g_PreemptRecoveryPending, 0);
        status = HwStopLockedEx(TRUE);
        if (NT_SUCCESS(status)) {
            ++g_D3Collapses;
            InterlockedIncrement(&g_SuspendCount);
            InterlockedExchange(&g_CurrentFState, 2);
            InterlockedExchange64(&g_CurrentFreqHz, 0);
        }
    } else if (g_HwReady && g_HfiVa) {
        uint32_t gpu, bw;
        uint64_t hz;
        A740IfpcFStateToOpp(2, &gpu, &bw, &hz);
        KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
        if (g_Sched.active_fstate != 2u) {
            if (HwDcvsSendVoteLocked(gpu, bw, hz, "ADAPTER_D3")) {
                g_Sched.active_fstate = 2;
                InterlockedExchange(&g_CurrentFState, 2);
                InterlockedIncrement(&g_SuspendCount);
            } else {
                status = STATUS_IO_TIMEOUT;
            }
        }
        KeReleaseMutex(&g_DcvsLock, FALSE);
    }
    KIRQL irql;
    KeAcquireSpinLock(&g_BusyAcctLock, &irql);
    HwResetBusyLocked(g_HwEpoch);
    KeReleaseSpinLock(&g_BusyAcctLock, irql);
    KeReleaseMutex(&g_HwLock, FALSE);
    HwD3Stats(status);
    return status;
}

NTSTATUS HwAdapterResume(VOID)
{
    NTSTATUS status = STATUS_SUCCESS;
    BOOLEAN restarted = FALSE;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (!HwIsAdapterInD3()) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_SUCCESS;
    }
    if (g_HwStopping) status = STATUS_DEVICE_NOT_READY;
    else if (g_RestartAfterD3) {
        g_ResumeNoDisk = TRUE;
        if (!HwStartLocked()) status = g_BootFailure;
        g_ResumeNoDisk = FALSE;
        if (NT_SUCCESS(status)) {
            g_RestartAfterD3 = FALSE;
            restarted = TRUE;
            ++g_D3Resumes;
        }
    }
    if (NT_SUCCESS(status)) InterlockedExchange(&g_AdapterD3, 0);
    KeReleaseMutex(&g_HwLock, FALSE);
    if (restarted) {
        HwWakeFenceWaiters(TRUE);
        MsmNotifyScanout();
    }
    if (NT_SUCCESS(status)) {
        KIRQL irql;
        KeAcquireSpinLock(&g_RuntimeAdapter->PolicyLock, &irql);
        EngNotifyFState(A740SharedFState(g_RuntimeAdapter->EngineIdle));
        KeReleaseSpinLock(&g_RuntimeAdapter->PolicyLock, irql);
        HwDcvsWake();
    }
    HwD3Stats(status);
    return status;
}

BOOLEAN HwStart(VOID)
{
    BOOLEAN ok;
    if (g_DisableHw3D || InterlockedCompareExchange(&g_HwStopping, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_AdapterD3, 0, 0) != 0) return FALSE;
    if (g_HwReady && g_DcvsThread) return TRUE;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    ok = InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0 &&
         InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0 &&
         HwStartLocked();
    if (ok) {
        HwDcvsThreadStart();
        if (g_DcvsThread == NULL) {
            (void)HwStopLockedEx(TRUE);
            ok = FALSE;
        }
    }
    KeReleaseMutex(&g_HwLock, FALSE);
    return ok;
}

VOID HwHaltForCleanup(VOID)
{
    HwDcvsThreadStop();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (g_HwReady || g_Cb0Active) {
        HwQuiesceRuntimeLocked(NULL);
        HaltCpLocked();
        (void)DisableCb0Locked();
    }
    KeReleaseMutex(&g_HwLock, FALSE);
}

VOID HwStop(VOID)
{
    HwDcvsThreadStop();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    HwStopLocked();
    HwFreeFirmwareCacheLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
}

BOOLEAN   HwReady(VOID)           { return g_HwReady; }
BOOLEAN   HwWedged(VOID)          { return g_HwWedged; }
ULONG     HwFaultCount(VOID)      { return g_FaultCount; }
ULONG     HwSuspendCount(VOID)    { return (ULONG)InterlockedCompareExchange(&g_SuspendCount, 0, 0); }
BOOLEAN   HwSplitPagetables(VOID) { return g_SplitPagetables; }
ULONGLONG HwKernVaBase(VOID)      { return g_KernVaBase; }
ULONGLONG HwUserVaEnd(VOID)       { return g_SplitPagetables ? A740_VA_USER_END_SPLIT : A740_VA_USER_END_LEGACY; }

VOID HwGetLastFaultInfo(A740_FAULT_INFO *Out)
{
    if (Out == NULL) return;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    *Out = g_LastFaultInfo;
    KeReleaseMutex(&g_HwLock, FALSE);
}

/* Mainline a6xx_gpu_state_get() / devcoredump equivalent: captures full RBBM/CP/IB/GMU/SMMU/UCHE
 * state + all 4 rings + surrounding 64 PM4 ring dwords and writes to C:\Users\Public\adreno740_crash.log */
static VOID HwWriteCrashFile(PCSTR Text, ULONG Len)
{
    HANDLE hFile = NULL;
    OBJECT_ATTRIBUTES oa;
    UNICODE_STRING path;
    IO_STATUS_BLOCK iosb;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || Text == NULL || Len == 0u) return;
    RtlInitUnicodeString(&path, L"\\??\\C:\\Users\\Public\\adreno740_crash.log");
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateFile(&hFile, FILE_APPEND_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                FILE_OPEN_IF,
                                FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH,
                                NULL, 0))) {
        (void)ZwWriteFile(hFile, NULL, NULL, NULL, &iosb, (PVOID)Text, Len, NULL, NULL);
        (void)ZwFlushBuffersFile(hFile, &iosb);
        ZwClose(hFile);
    }
}

typedef struct {
    ULONG Fsr, Syn0, Syn1, Uche;
    ULONGLONG Address;
} A740_SMMU_FAULT;

static A740_SMMU_FAULT HwReadSmmuFaultLocked(VOID)
{
    A740_SMMU_FAULT fault = {0};
    fault.Fsr = R32(g_Smmu, CB0_OFF + 0x58u);
    if (A740SmmuFaultBits(fault.Fsr)) {
        fault.Address = ((ULONGLONG)R32(g_Smmu, CB0_OFF + 0x64u) << 32) |
                        R32(g_Smmu, CB0_OFF + 0x60u);
        fault.Syn0 = R32(g_Smmu, CB0_OFF + 0x68u);
        fault.Syn1 = R32(g_Smmu, CB0_OFF + 0x6Cu);
        fault.Uche = KgslR32(REG_A7XX_UCHE_CLIENT_PF);
    }
    return fault;
}

typedef struct {
    A740_PREEMPT_TRACE Trace[A740_PREEMPT_TRACE_COUNT];
    A740_IRQ_STALL Stall;
    A740_RING_SAMPLE LiveRing;
    ULONG Count, Owner, State, Gen;
} A740_FAULT_TRACE;

static VOID HwCopyFaultTrace(A740_FAULT_TRACE *out)
{
    out->LiveRing = A740ReadRingSample(HwReadKgslReg, NULL);
    out->Owner = g_CurRing;
    out->State = (ULONG)g_PreemptState;
    out->Gen = g_Preempt.Gen;
    out->Count = g_PreemptTraceCount;
    for (ULONG i = 0; i < out->Count; i++) {
        ULONG index = (g_PreemptTraceNext + A740_PREEMPT_TRACE_COUNT - out->Count + i) %
                      A740_PREEMPT_TRACE_COUNT;
        out->Trace[i] = g_PreemptTrace[index];
    }
    out->Stall = g_FirstIrqStall;
}

static BOOLEAN HwCaptureFaultTraceSyncCb(PVOID Context)
{
    HwCopyFaultTrace((A740_FAULT_TRACE *)Context);
    return TRUE;
}

static VOID HwAppendIrqSample(PCHAR *End, PSIZE_T Rem, PCSTR Tag, const A740_IRQ_SAMPLE *Sample)
{
    (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0,
        "IRQ_STALL_%s st=0x%08x mask=0x%08x gic300=%u/%u/%u ctlr=0x%x grp=%u prio=0x%x cfg=%u router=0x%llx\r\n",
        Tag, Sample->Status, Sample->Mask, Sample->Enabled, Sample->Pending, Sample->Active,
        Sample->Ctlr, Sample->Group, Sample->Priority, Sample->Config, Sample->Router);
}

static VOID HwAppendFaultTrace(PCHAR *End, PSIZE_T Rem, const A740_FAULT_TRACE *Trace)
{
    (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0,
        "IRQ outer=%ld readyReject=%ld offlineHandled=%ld isr=%ld valid=%ld zero=%ld invalid=%ld cpSw=%ld fence=%ld error=%ld drainExhaust=%ld syncFailed=%ld cpu=%ld qpc=%lld\r\n",
        InterlockedCompareExchange(&g_OuterIsrEntries, 0, 0), InterlockedCompareExchange(&g_IsrReadyRejects, 0, 0),
        InterlockedCompareExchange(&g_IsrOfflineHandled, 0, 0), InterlockedCompareExchange(&g_IsrEntries, 0, 0), InterlockedCompareExchange(&g_IrqCount, 0, 0),
        InterlockedCompareExchange(&g_IsrZeroStatus, 0, 0), InterlockedCompareExchange(&g_IsrInvalidStatus, 0, 0),
        InterlockedCompareExchange(&g_IsrCpSw, 0, 0), InterlockedCompareExchange(&g_FenceIrqCount, 0, 0),
        InterlockedCompareExchange(&g_ErrIrqCount, 0, 0), InterlockedCompareExchange(&g_IsrDrainExhaust, 0, 0),
        InterlockedCompareExchange(&g_SyncFailures, 0, 0), InterlockedCompareExchange(&g_LastIsrCpu, 0, 0),
        InterlockedCompareExchange64(&g_LastIsrQpc, 0, 0));
    if (Trace == NULL) {
        (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0, "PREEMPT_TRACE unavailable\r\n");
        return;
    }
    if (Trace->Stall.Valid) {
        const A740_IRQ_STALL *stall = &Trace->Stall;
        (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0,
            "IRQ_STALL seq=%u outer=%u irqs=%u qpc=%lld lastCpu=%u lastQpc=%lld\r\n",
            stall->Seq, stall->Entries, stall->Irqs, stall->Qpc, stall->LastCpu, stall->LastIsrQpc);
        HwAppendIrqSample(End, Rem, "BEFORE", &stall->Before);
        HwAppendIrqSample(End, Rem, "AFTER", &stall->After);
    }
    (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0,
        "PREEMPT gen=%u state=%u owner=%u base=0x%llx cntl=0x%x stable=%d (owner=4294967295 while unverified)\r\n",
        Trace->Gen, Trace->State, Trace->Owner, Trace->LiveRing.base, Trace->LiveRing.cntl, Trace->LiveRing.stable);
    static const char *const events[] = {
        "trigger", "readback", "cp-sw", "poll", "complete", "timeout",
        "submit-wptr", "restore-wptr", "idle-wptr", "ownership"
    };
    for (ULONG i = 0; i < Trace->Count && *Rem > 192u; i++) {
        const A740_PREEMPT_TRACE *e = &Trace->Trace[i];
        (void)RtlStringCbPrintfExA(*End, *Rem, End, Rem, 0,
            "PRE qpc=%lld gen=%u src=%u dst=%u event=%s cntl=%x base=%llx owner=%u recW=%x ring=%u wptr=%x result=%u cntlBefore=%x stable=%u\r\n",
            e->Qpc, e->Gen, e->Src, e->Dst, events[e->Event], e->Cntl, e->Base,
            e->Owner, e->RecWptr, e->Ring, e->Wptr, e->Result, e->CntlBefore, e->Stable);
    }
}

static VOID HwDumpFaultStateLocked(PCSTR Reason, ULONG ErrStatus, const A740_IRQ_SHUTDOWN *BeforeClose)
{
    if (g_Smmu == NULL || g_Kgsl == NULL) return;
    A740_SMMU_FAULT fault = HwReadSmmuFaultLocked();
    ULONG fsr = fault.Fsr;
    ULONG faultBits = A740SmmuFaultBits(fsr);
    ULONGLONG hwTtbr0Raw = ((ULONGLONG)R32(g_Smmu, CB0_OFF + 0x24u) << 32) | R32(g_Smmu, CB0_OFF + 0x20u);
    ULONGLONG hwTtbr0Pa = hwTtbr0Raw & 0x0000FFFFFFFFFFFFULL;
    USHORT hwAsid = (USHORT)(hwTtbr0Raw >> 48);
    ULONG rbbmSt = KgslR32(0x0210u);
    ULONG rbbmSt1 = KgslR32(0x0211u);
    ULONG rbbmSt2 = KgslR32(0x0212u);
    ULONG rbbmSt3 = KgslR32(0x0213u);
    ULONG rbbmInt = BeforeClose != NULL ? BeforeClose->Status : KgslR32(A740_RBBM_INT_STATUS);
    ULONG rbbmMask = BeforeClose != NULL ? BeforeClose->Mask : KgslR32(A740_RBBM_INT_MASK);
    ULONG lastFault = g_LastRbbmFault;
    ULONG effErr = (ErrStatus != 0u) ? ErrStatus : g_PendingErrStatus;
    ULONG cpRptr = KgslR32(0x0806u);
    ULONG cpWptr = KgslR32(0x0807u);
    ULONG cpInt = BeforeClose != NULL ? BeforeClose->CpInt : KgslR32(0x0823u);
    ULONG cpHwFault = KgslR32(0x0821u);
    ULONG cpProtSt = KgslR32(0x0824u);
    ULONG cpStat1 = KgslR32(0x0825u);
    ULONG cpCtxCntl = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
    ULONG cpCtxLvl = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_LEVEL_STATUS);
    ULONGLONG ib1Base = ((ULONGLONG)KgslR32(0x0929u) << 32) | KgslR32(0x0928u);
    ULONG ib1Rem = KgslR32(A740_CP_IB1_REM_SIZE);
    ULONGLONG ib2Base = ((ULONGLONG)KgslR32(0x092Cu) << 32) | KgslR32(0x092Bu);
    ULONG ib2Rem = KgslR32(0x092Du);
    /* A740 BV pipe diagnostics (exact offsets from mainline a6xx.xml) */
    ULONG bvProtSt = KgslR32(0x0A61u);
    ULONG bvHwFault = KgslR32(0x0A64u);
    ULONG bvRptr = KgslR32(0x0A66u);
    ULONGLONG bvIb1Base = ((ULONGLONG)KgslR32(0x0A6Eu) << 32) | KgslR32(0x0A6Du);
    ULONG bvIb1Rem = KgslR32(0x0A70u);
    ULONGLONG bvIb2Base = ((ULONGLONG)KgslR32(0x0A72u) << 32) | KgslR32(0x0A71u);
    ULONG bvIb2Rem = KgslR32(0x0A74u);
    ULONG gmuFence = g_Gmu ? GmuDwR32(0x23B10u) : 0u;
    const char *block = faultBits ? A740DecodeFaultBlock(fault.Syn1, fault.Uche) : "NONE";
    const char *type = (faultBits & (1u << 1)) ? "TRANSLATION" :
                       (faultBits & (1u << 3)) ? "PERMISSION"  :
                       (faultBits & (1u << 4)) ? "EXTERNAL"    : "OTHER";
    const char *dir = (fault.Syn0 & (1u << 4)) ? "WRITE" : "READ";

    g_LastFaultInfo.Count = g_FaultCount;
    g_LastFaultInfo.Fsr = fsr;
    g_LastFaultInfo.Far = fault.Address;
    g_LastFaultInfo.Fsynr0 = fault.Syn0;
    g_LastFaultInfo.Fsynr1 = fault.Syn1;
    g_LastFaultInfo.UcheClientPf = fault.Uche;
    g_LastFaultInfo.RbbmStatus = rbbmSt;
    g_LastFaultInfo.CpRptr = cpRptr;
    g_LastFaultInfo.ActiveAsid = hwAsid ? hwAsid : g_ActiveAsid;
    g_LastFaultInfo.ActiveTtbr0 = hwTtbr0Pa ? hwTtbr0Pa : g_ActiveTtbr0Pa;
    RtlStringCbCopyA(g_LastFaultInfo.BlockName, sizeof(g_LastFaultInfo.BlockName), block);

    if (faultBits) {
        W32(g_Smmu, CB0_OFF + 0x58u, faultBits);
        LogPrint("hw: SMMU fault iova=0x%llx %s %s %s fsr=0x%x fsynr0=0x%x fsynr1=0x%x uchePf=0x%x\n",
                 fault.Address, dir, type, block, fsr, fault.Syn0, fault.Syn1, fault.Uche);
    }
    LogPrint("hw: fault(%s) hwTtbr0=0x%llx hwAsid=%u errSt=0x%x lastRbbm=0x%x fsr=0x%x rbbm=0x%x rptr=0x%x\n",
             Reason, hwTtbr0Pa, (ULONG)hwAsid, effErr, lastFault, fsr, rbbmSt, cpRptr);

    /* Full mainline-style devcoredump written to C:\Users\Public\adreno740_crash.log */
    PCHAR dump = (PCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, 12288u, A740_POOL_TAG);
    if (dump != NULL) {
        SIZE_T pos = 0;
        CHAR *end = dump;
        SIZE_T rem = 12288u;
        A740_FAULT_TRACE *trace = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*trace), A740_POOL_TAG);
        BOOLEAN captured = FALSE;
        if (trace != NULL) {
            if (BeforeClose != NULL) {
                HwCopyFaultTrace(trace);
                captured = TRUE;
            } else {
                captured = NT_SUCCESS(HwSynchronizeRuntime(HwCaptureFaultTraceSyncCb, trace));
            }
        }
        A740_RING_SAMPLE liveRing = captured ? trace->LiveRing : A740ReadRingSample(HwReadKgslReg, NULL);
        ULONG hwRing = A740_NO_RING;
        for (ULONG r = 0; liveRing.stable && r < g_ActiveRings; r++) {
            if (liveRing.base == g_RingIova[r]) {
                hwRing = r;
                break;
            }
        }
        ULONGLONG swSmmuReg = ((ULONGLONG)KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI) << 32) |
                              KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO);
        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
            "=== Adreno %llu GPU Crash State (reason=%s, faults=%u, owner=%u, hwRing=%u, preempts=%ld, preemptFaults=%ld, errIrqs=%ld) ===\r\n"
            "RBBM: status=0x%08x st1=0x%08x st2=0x%08x st3=0x%08x int0=0x%08x mask0=0x%08x errSt=0x%08x lastRbbm=0x%08x\r\n"
            "CP:   rptr=0x%04x wptr=0x%04x cpInt=0x%08x hwFault=0x%08x protSt=0x%08x stat1=0x%08x ctxCntl=0x%08x ctxLvl=0x%08x smmuInfoReg=0x%016llx\r\n"
            "BV:   rptr=0x%04x hwFault=0x%08x protSt=0x%08x ib1=0x%016llx rem=0x%x | ib2=0x%016llx rem=0x%x\r\n"
            "IB:   ib1=0x%016llx rem=0x%x | ib2=0x%016llx rem=0x%x | gmuFence=0x%08x\r\n"
            "SMMU: hwTtbr0=0x%016llx hwAsid=%u swTtbr0=0x%016llx swAsid=%u fsr=0x%08x\r\n",
            A740_GPU_ID, Reason, g_FaultCount, captured ? trace->Owner : A740_NO_RING, hwRing, g_PreemptCount, g_PreemptFaults, g_ErrIrqCount,
            rbbmSt, rbbmSt1, rbbmSt2, rbbmSt3, rbbmInt, rbbmMask, effErr, lastFault,
            cpRptr, cpWptr, cpInt, cpHwFault, cpProtSt, cpStat1, cpCtxCntl, cpCtxLvl, swSmmuReg,
            bvRptr, bvHwFault, bvProtSt, bvIb1Base, bvIb1Rem, bvIb2Base, bvIb2Rem,
            ib1Base, ib1Rem, ib2Base, ib2Rem, gmuFence,
            hwTtbr0Pa, (ULONG)hwAsid, g_ActiveTtbr0Pa, (ULONG)g_ActiveAsid, fsr);
        if (faultBits) {
            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                "SMMU_FAULT: far=0x%016llx fsynr0=0x%08x fsynr1=0x%08x (%s %s %s) uchePf=0x%08x\r\n",
                fault.Address, fault.Syn0, fault.Syn1, dir, type, block, fault.Uche);
        }
        HwAppendFaultTrace(&end, &rem, captured ? trace : NULL);
        if (trace != NULL) {
            ExFreePoolWithTag(trace, A740_POOL_TAG);
        }
        for (ULONG r = 0; r < g_ActiveRings; r++) {
            ULONG rd = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] : 0u;
            ULONG bvDone = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BV] : 0u;
            ULONG rp = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR] : 0u;
            ULONG bvrp = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_BV_RPTR] : 0u;
            ULONGLONG memTt = g_MemptrsVa
                ? (((ULONGLONG)g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO + 1u] << 32) |
                   (ULONGLONG)g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO]) : 0ULL;
            A740_CP_SMMU_INFO *si = g_PreemptSmmuVa
                ? (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)r * PAGE_SIZE) : NULL;
            ULONGLONG siTt = si ? si->ttbr0 : 0ULL;
            ULONG recErr = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->err_no : 0u;
            ULONG recRp  = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->rptr : 0u;
            ULONG recWp  = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->wptr : 0u;
            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                "RING[%u]: rptr=0x%04x bvRptr=0x%04x wptr=0x%04x sub=%u done=%u bvDone=%u ttbr0=0x%llx asid=%u memTt=0x%llx sinfoTt=0x%llx rec[err=%u r=0x%x w=0x%x]\r\n",
                r, rp, bvrp, g_RingWptr[r], g_RingSubmittedFence[r], rd, bvDone, g_RingTtbr0Pa[r], (ULONG)g_RingAsid[r],
                memTt, siTt, recErr, recRp, recWp);
        }
        if (hwRing < A740_NR_RINGS && g_RingVa[hwRing] != NULL) {
            ULONG baseIdx = (cpRptr - 32u) & KGSL_RING_MASK;
            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "RING[%u] PM4 around rptr=0x%04x:\r\n", hwRing, cpRptr);
            for (ULONG i = 0; i < 64u && rem > 64u; i += 4u) {
                ULONG idx = (baseIdx + i) & KGSL_RING_MASK;
                (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                    "  [%04x] %08x %08x %08x %08x\r\n", idx,
                    g_RingVa[hwRing][idx],
                    g_RingVa[hwRing][(idx + 1u) & KGSL_RING_MASK],
                    g_RingVa[hwRing][(idx + 2u) & KGSL_RING_MASK],
                    g_RingVa[hwRing][(idx + 3u) & KGSL_RING_MASK]);
            }
        }
        if (ib1Base != 0ULL && KeGetCurrentIrql() == PASSIVE_LEVEL && hwRing < A740_NR_RINGS) {
            ULONG ibDw[16];
            ULONGLONG readTtbr0 = (hwTtbr0Pa != 0ULL) ? hwTtbr0Pa : g_RingTtbr0Pa[hwRing];
            ULONG got = MsmReadIovaDwords(readTtbr0, ib1Base, ibDw, 16u);
            if (got == 0u && readTtbr0 != g_RingTtbr0Pa[hwRing]) {
                got = MsmReadIovaDwords(g_RingTtbr0Pa[hwRing], ib1Base, ibDw, 16u);
            }
            if (got > 0u) {
                (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "IB1[0x%llx] first %u dwords:\r\n", ib1Base, got);
                for (ULONG i = 0; i < got && rem > 64u; i += 4u) {
                    (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                        "  [+%02x] %08x %08x %08x %08x\r\n", i,
                        ibDw[i], (i + 1u < got) ? ibDw[i + 1u] : 0u,
                        (i + 2u < got) ? ibDw[i + 2u] : 0u, (i + 3u < got) ? ibDw[i + 3u] : 0u);
                }
            }
            /* Also dump IB1 around current execution offset (size - rem, including tail when rem==0) and IB2 if active */
            if (g_RingVa[hwRing] != NULL) {
                ULONG ib1Total = 0u;
                ULONG scanBase = (cpRptr - 32u) & KGSL_RING_MASK;
                for (ULONG i = 0u; i < 48u; i++) {
                    ULONG idx = (scanBase + i) & KGSL_RING_MASK;
                    if ((g_RingVa[hwRing][idx] & 0xFFFF0000u) == 0x70BF0000u) {
                        ULONGLONG cand = ((ULONGLONG)g_RingVa[hwRing][(idx + 2u) & KGSL_RING_MASK] << 32) |
                                         (ULONGLONG)g_RingVa[hwRing][(idx + 1u) & KGSL_RING_MASK];
                        if (cand == ib1Base) {
                            ib1Total = g_RingVa[hwRing][(idx + 3u) & KGSL_RING_MASK];
                        }
                    }
                }
                if (ib1Total >= ib1Rem && ib1Total > 0u) {
                    ULONG curOff = ib1Total - ib1Rem;
                    ULONG startDw = (ib1Rem == 0u)
                                    ? ((ib1Total > 16u) ? (ib1Total - 16u) : 0u)
                                    : ((curOff >= 8u) ? (curOff - 8u) : 0u);
                    ULONG gotCur = MsmReadIovaDwords(readTtbr0, ib1Base + (ULONGLONG)startDw * 4ULL, ibDw, 16u);
                    if (gotCur > 0u) {
                        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                            "IB1[0x%llx] around cur=0x%x (total=0x%x rem=0x%x):\r\n",
                            ib1Base, curOff, ib1Total, ib1Rem);
                        for (ULONG i = 0; i < gotCur && rem > 64u; i += 4u) {
                            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                                "  [+%03x] %08x %08x %08x %08x\r\n", startDw + i,
                                ibDw[i], (i + 1u < gotCur) ? ibDw[i + 1u] : 0u,
                                (i + 2u < gotCur) ? ibDw[i + 2u] : 0u, (i + 3u < gotCur) ? ibDw[i + 3u] : 0u);
                        }
                    }
                }
            }
            if (ib2Base != 0ULL) {
                ULONG ib2Dw[24];
                ULONG got2 = MsmReadIovaDwords(readTtbr0, ib2Base, ib2Dw, 24u);
                if (got2 > 0u) {
                    (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "IB2[0x%llx] first %u dwords:\r\n", ib2Base, got2);
                    for (ULONG i = 0; i < got2 && rem > 64u; i += 4u) {
                        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                            "  [+%02x] %08x %08x %08x %08x\r\n", i,
                            ib2Dw[i], (i + 1u < got2) ? ib2Dw[i + 1u] : 0u,
                            (i + 2u < got2) ? ib2Dw[i + 2u] : 0u, (i + 3u < got2) ? ib2Dw[i + 3u] : 0u);
                    }
                }
            }
        }
        pos = (SIZE_T)(end - dump);
        HwWriteCrashFile(dump, (ULONG)pos);
        ExFreePoolWithTag(dump, A740_POOL_TAG);
    }
}

/* Mainline Linux a6xx_gpu_keepalive_vote() + irq_poll_fence() (a6xx_gpu.c:1875, a6xx_gmu.xml):
 *   REG_A6XX_GMU_GMU_PWR_COL_KEEPALIVE = 0x1F8C3 (dword)
 *   REG_A6XX_GMU_AO_AHB_FENCE_CTRL     = 0x23B10 (dword)
 *   REG_A6XX_GMU_AHB_FENCE_STATUS      = 0x23B13 (dword) */
static BOOLEAN HwKeepaliveVote(BOOLEAN On)
{
    if (g_Gmu == NULL || !g_IfpcEnabled) {
        return TRUE;
    }
    if (!On) {
        return HwKeepaliveRefUpdate(FALSE);
    }
    if (!HwKeepaliveRefUpdate(TRUE)) {
        return FALSE;
    }
    for (ULONG t = 0; t < 2000u; t++) {
        if (GmuDwR32(0x23B10u) == 0u) {
            return TRUE;
        }
        StallUs(1u);
    }
    (void)HwKeepaliveRefUpdate(FALSE);
    return FALSE;
}

static BOOLEAN HwPreemptRecoveryDue(VOID)
{
    LONGLONG deadline = InterlockedCompareExchange64(&g_PreemptDeadlineQpc, 0, 0);
    return InterlockedCompareExchange(&g_PreemptRecoveryPending, 0, 0) != 0 ||
           (deadline > 0 && KeQueryPerformanceCounter(NULL).QuadPart >= deadline);
}

static BOOLEAN HwRecoverInternal(BOOLEAN PreemptOnly, ULONG TimeoutFence, ULONG TimeoutMs)
{
    BOOLEAN ok;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_HwStopping, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_AdapterD3, 0, 0) != 0 ||
        (PreemptOnly && !HwPreemptRecoveryDue()) ||
        (TimeoutFence != 0u && HwIsFenceDone(TimeoutFence))) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return FALSE;
    }
    InterlockedExchange(&g_PreemptRecoveryPending, 0);
    if (PreemptOnly || TimeoutFence != 0u) {
        g_FaultCount++;
    }
    LogPrint("hw: attempting full GPU reset/recovery (mainline a6xx_recover)...\n");
    BOOLEAN capture = g_HwReady && InterlockedCompareExchange(&g_RuntimeOnline, 0, 0) != 0 &&
                      g_Kgsl != NULL && g_Gmu != NULL && HwKeepaliveVote(TRUE);
    A740_IRQ_SHUTDOWN beforeClose = {0};
    g_HwWedged = TRUE;
    HwQuiesceRuntimeLocked(capture ? &beforeClose : NULL);
    if (capture) {
        if (PreemptOnly && g_PreemptState != A740_PREEMPT_FAULTED) {
            A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
            HwTracePreemptDirql(A740_TRACE_TIMEOUT, sample, g_Preempt.Dst, 0u, A740_SWITCH_WAIT);
            InterlockedIncrement(&g_PreemptFaults);
        }
        ULONG err = InterlockedExchange((volatile LONG *)&g_PendingErrStatus, 0);
        if (TimeoutFence != 0u) {
            LogPrint("hw: WAIT_FENCE(%u) TIMEOUT (%ums) rptr=%x wptr=%x status=%x int=%x cpint=%x fsr=%x\n",
                     TimeoutFence, TimeoutMs, KgslR32(A740_CP_RB_RPTR), KgslR32(A740_CP_RB_WPTR),
                     KgslR32(0x0210u), beforeClose.Status, beforeClose.CpInt, R32(g_Smmu, CB0_OFF + 0x58u));
        }
        HwDumpFaultStateLocked(PreemptOnly ? "preempt_recover" : "recover", err, &beforeClose);
    }
    InterlockedExchange64(&g_PreemptDeadlineQpc, 0);
    InterlockedExchange(&g_PreemptRecoveryPending, 0);
    if (g_SwitchMode == A740_SWITCH_BIN && g_ActiveRings > 1u) {
        /* Recovery discards all suspended records. Never reinterpret a live
         * bin record as a ring-level save or loop on a failing bin restore. */
        g_SwitchMode = A740SwitchFallback(g_SwitchMode);
        LogPrint("hw: GPU recovery reverting to ring-level preemption\n");
    }
    /* Keep the GX vote through the dump. The following reset drops it. */
    NTSTATUS stopped = HwStopLockedEx(TRUE);
    ok = NT_SUCCESS(stopped) && InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0 &&
         InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0 &&
         HwStartLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
    if (ok) {
        HwWakeFenceWaiters(TRUE);
        MsmNotifyScanout();
    }
    LogFlush();
    return ok;
}

BOOLEAN HwRecover(VOID)
{
    return HwRecoverInternal(FALSE, 0u, 0u);
}

BOOLEAN HwReadGpuTimestamp(PULONGLONG Value)
{
    if (!HwEnterRuntime()) return FALSE;
    volatile UCHAR *gmu = g_Gmu;
    BOOLEAN valid = HwReadCounter64(gmu, GMU_ALWAYS_ON_CNT_L, Value);
    HwLeaveRuntime();
    return valid;
}

ULONGLONG HwTimestamp(VOID)
{
    if (g_HwReady && InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0) {
        /* Callers include both DIRQL VSync ISRs (serialized by DxgkCbSynchronizeExecution)
         * and PASSIVE_LEVEL queries (ddi.c/msm.c, guarded by g_HwMemRundown). */
        BOOLEAN acquired = FALSE;
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            acquired = HwAcquireMemRef();
            if (!acquired) {
                return (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
            }
        }
        volatile UCHAR *gmu = g_Gmu;
        if (g_HwReady && gmu != NULL) {
            ULONG hi0, lo, hi1;
            do {
                hi0 = R32(gmu, GMU_ALWAYS_ON_CNT_H);
                lo  = R32(gmu, GMU_ALWAYS_ON_CNT_L);
                hi1 = R32(gmu, GMU_ALWAYS_ON_CNT_H);
            } while (hi0 != hi1);
            if (acquired) HwReleaseMemRef();
            return ((ULONGLONG)hi0 << 32) | lo;
        }
        if (acquired) HwReleaseMemRef();
    }
    return (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
}

static ULONG HwCompletedFenceOnline(const volatile ULONG *Memptrs, ULONG ActiveRings)
{
    if (Memptrs == NULL) return 0;
    DmbSy();
    return HwCompletedFenceWithMemptrs((volatile ULONG *)Memptrs, ActiveRings);
}

ULONG HwCompletedFence(VOID)
{
    if (!HwEnterRuntime()) return 0u;
    ULONG completed = HwCompletedFenceOnline(g_MemptrsVa, min(g_ActiveRings, A740_NR_RINGS));
    HwLeaveRuntime();
    return completed;
}

ULONG HwLastSubmittedFence(VOID)
{
    return (ULONG)InterlockedCompareExchange(&g_LastSubmittedFence, 0, 0);
}

/* Low two bits identify the physical FIFO, even with preemption disabled.
 * A ring reset invalidates outstanding FIFO ordering proofs. */
ULONG HwQueueTag(ULONG Prio)
{
    ULONG gen = (ULONG)InterlockedCompareExchange(&g_QueueGeneration, 0, 0);
    ULONG ring = g_ActiveRings > 1u ? A740SchedClampPrio(Prio) : 0u;
    return (gen << 2) | ring;
}

ULONG HwRingLastSubmittedFence(ULONG Ring)
{
    ULONG r = (g_ActiveRings > 1u) ? A740SchedClampPrio(Ring) : 0u;
    return (ULONG)InterlockedCompareExchange((volatile LONG *)&g_RingSubmittedFence[r], 0, 0);
}

BOOLEAN HwIsFenceDonePublic(ULONG Fence)
{
    return HwIsFenceDone(Fence);
}

typedef struct {
    ULONG Done, Rptr, Ib1Rem, RbbmStatus, RbbmInt, CpInt, Epoch;
    ULONGLONG Ib1Base, BusyCycles;
} A740_GPU_PROGRESS;

static BOOLEAN HwSampleGpuProgress(A740_GPU_PROGRESS *Progress)
{
    if (!HwEnterRuntime()) return FALSE;
    BOOLEAN ok = g_Kgsl != NULL && HwKeepaliveVote(TRUE);
    if (ok) {
        Progress->Epoch = g_HwEpoch;
        Progress->Done = HwCompletedFence();
        Progress->Rptr = KgslR32(0x0806u);
        Progress->Ib1Base = ((ULONGLONG)KgslR32(0x0929u) << 32) | KgslR32(0x0928u);
        Progress->Ib1Rem = KgslR32(A740_CP_IB1_REM_SIZE);
        Progress->BusyCycles = HwReadGpuBusyCycles();
        Progress->RbbmStatus = KgslR32(0x0210u);
        Progress->RbbmInt = KgslR32(0x0201u);
        Progress->CpInt = KgslR32(0x0823u);
        (void)HwKeepaliveVote(FALSE);
        ok = Progress->Rptr != MAXULONG && Progress->RbbmStatus != MAXULONG;
    }
    HwLeaveRuntime();
    return ok;
}

BOOLEAN HwWaitFenceEx(ULONG Fence, ULONG TimeoutMs, BOOLEAN WedgeOnTimeout)
{
    LARGE_INTEGER freq = { 0 }, t0, now;

    if (Fence == 0 || HwIsFenceDone(Fence)) return TRUE;
    if (InterlockedCompareExchange(&g_HwStopping, 0, 0) != 0) return FALSE;
    if (TimeoutMs == 0u) {
        return HwIsFenceDone(Fence);
    }

    t0 = KeQueryPerformanceCounter(&freq);
    ULONGLONG limitTicks = (freq.QuadPart > 0) ? ((ULONGLONG)TimeoutMs * (ULONGLONG)freq.QuadPart) / 1000ULL : 0ULL;
    ULONGLONG extStepTicks = (freq.QuadPart > 0)
        ? ((ULONGLONG)A740_HANGCHECK_DEFAULT_PERIOD_MS * (ULONGLONG)freq.QuadPart) / 1000ULL
        : 0ULL;

    /* Fast-path adaptive micro-spin (up to 25 us): catches immediate sub-25 us GPU
     * completions without context-switch latency while cutting active CPU spin overhead
     * by ~4.8x on longer waits before handing off to the interrupt/event wait path. */
    if (freq.QuadPart > 0) {
        ULONGLONG spinLimit = ((ULONGLONG)freq.QuadPart * 25ULL) / 1000000ULL;
        if (limitTicks > 0ULL && spinLimit > limitTicks) {
            spinLimit = limitTicks;
        }
        while ((ULONGLONG)(KeQueryPerformanceCounter(NULL).QuadPart - t0.QuadPart) < spinLimit) {
            YieldProcessor();
            if (HwIsFenceDone(Fence)) {
                HwAccountBusyCycles();
                return TRUE;
            }
        }
    }

    /* Mainline Linux msm_gpu.c + a6xx_gpu.c (a6xx_progress): capture initial hardware progress
     * snapshot before blocking so long-running legitimate shaders (e.g. VolumeShaderBM) can
     * earn up to A740_HANGCHECK_PROGRESS_RETRIES (3 x 500 ms) extensions while truly frozen
     * or faulted GPUs trigger immediate HwRecover() with zero extra delay. */
    A740_GPU_PROGRESS previous = { 0 };
    BOOLEAN hasProgSnap = WedgeOnTimeout && HwSampleGpuProgress(&previous);
    ULONG progRetries = 0u;

    if (g_FenceEventInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        A740_FENCE_WAITER waiter;
        BOOLEAN done = FALSE;

        if (!HwRegisterFenceWaiter(&waiter, Fence)) return TRUE;

        while (InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0) {
            if (HwIsFenceDone(Fence)) {
                done = TRUE;
                break;
            }
            now = KeQueryPerformanceCounter(NULL);
            ULONGLONG elapsed = (ULONGLONG)(now.QuadPart - t0.QuadPart);
            if (limitTicks > 0ULL && elapsed >= limitTicks) {
                A740_GPU_PROGRESS current;
                if (hasProgSnap && extStepTicks > 0ULL &&
                    progRetries < A740_HANGCHECK_PROGRESS_RETRIES &&
                    HwSampleGpuProgress(&current) && current.Epoch == previous.Epoch &&
                    A740HangcheckShouldExtend(previous.Done, current.Done, previous.Rptr, current.Rptr,
                        previous.Ib1Base, current.Ib1Base, previous.Ib1Rem, current.Ib1Rem,
                        previous.BusyCycles, current.BusyCycles, current.RbbmStatus,
                        current.RbbmInt, current.CpInt, progRetries)) {
                    progRetries++;
                    LogPrint("hw: WAIT_FENCE(%u) progress retry %u/%u (done=%u->%u rptr=%x->%x)\n",
                             Fence, progRetries, A740_HANGCHECK_PROGRESS_RETRIES,
                             previous.Done, current.Done, previous.Rptr, current.Rptr);
                    previous = current;
                    limitTicks = elapsed + extStepTicks;
                    continue;
                }
                break;
            }
            /* Race-free on-demand one-shot IRQ arm sequence:
             * 1. Reset waiter event BEFORE arming BIT(20) so an ISR+DPC firing right after
             *    HwArmFenceIrq() leaves waiter.Event signaled.
             * 2. Arm BIT(20) at DIRQL (clears stale BIT(20), unmasks BIT(20)).
             * 3. Re-check HwIsFenceDone(Fence) BEFORE sleeping -> zero lost-wakeup window! */
            KeResetEvent(&waiter.Event);
            (void)HwArmFenceIrq(TRUE);
            if (HwIsFenceDone(Fence)) {
                done = TRUE;
                break;
            }
            LARGE_INTEGER waitTo;
            waitTo.QuadPart = -20000LL; /* 2 ms fallback; one-shot IRQ+DPC wakes in <10 us */
            (void)KeWaitForSingleObject(&waiter.Event, Executive, KernelMode, FALSE, &waitTo);
        }

        HwUnregisterFenceWaiter(&waiter);

        if (done || HwIsFenceDone(Fence)) {
            HwAccountBusyCycles();
            return TRUE;
        }
    } else {
        while (InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0) {
            if (HwIsFenceDone(Fence)) {
                return TRUE;
            }
            now = KeQueryPerformanceCounter(NULL);
            if (limitTicks > 0ULL && (ULONGLONG)(now.QuadPart - t0.QuadPart) >= limitTicks) {
                break;
            }
            SleepMs(1u);
        }
    }
    if (HwIsFenceDone(Fence)) {
        return TRUE;
    }
    if (WedgeOnTimeout && KeGetCurrentIrql() == PASSIVE_LEVEL &&
        InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0) {
        (void)HwRecoverInternal(FALSE, Fence, TimeoutMs);
    }
    return FALSE;
}

BOOLEAN HwWaitFence(ULONG Fence, ULONG TimeoutMs)
{
    return HwWaitFenceEx(Fence, TimeoutMs, TRUE);
}

/* Mainline Linux msm_gpu_devfreq.c + governor_simpleondemand.c + a6xx_gmu.c + sm8550.dtsi:
 *   - OPP 0..7 -> 220, 295, 348, 401, 475, 550, 615, 680 MHz (GMU PERF_TBL levels 2..9)
 *   - BW levels strictly match sm8550.dtsi opp-peak-kBps:
 *       2136718 -> kDdr[1], 6074218 -> kDdr[3], 10687500 -> kDdr[6],
 *       12449218 -> kDdr[7], 16500000 -> kDdr[9] (ACV perfmode BIT(3) ONLY on kDdr[9])
 *   - Responsive 120 Hz devfreq simple_ondemand (constants in a740_sched.h):
 *       polling_ms = 20, upthreshold = 28%, downdifferential = 10%,
 *       wake-boost floor = OPP4 (475 MHz) for 120 ms,
 *       inactive idle drop = 600 ms -> 124.8 MHz / bw=1 (ACV=0)
 *   - Thermal cooling: gpuss-thermal sensors (TSENS2) aggregated into
 *     A740GpuThermalStep (trip0=85C passive, trip1=90C hot, hyst=2C, 100 ms cadence,
 *     0.5C ADC deadband — prevents 10 ms noise ratcheting straight to min OPP). */

#ifdef ADRENO_TARGET_UKE
static const ULONG     g_Sm8550GpuOppLvl[A740_ACTIVE_OPP_COUNT] = { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u };
static const ULONG     g_Sm8550GpuBwLvl[A740_ACTIVE_OPP_COUNT]  = { 1u, 2u, 3u, 4u, 4u, 4u, 5u, 6u, 6u };
static const ULONGLONG g_Sm8550GpuOppHz[A740_ACTIVE_OPP_COUNT]  = {
    255000000ULL, 353000000ULL, 500000000ULL, 633000000ULL, 684000000ULL,
    736000000ULL, 835000000ULL, 900000000ULL, 950000000ULL
};
#define A740_TZ_COUNT         UKE_TSENS_GPU_COUNT
#define A740_TSENS_REG_OFF(z) (0x00A0u + (UKE_TSENS_GPU_FIRST_CH + (z)) * 4u)
#else
static const ULONG     g_Sm8550GpuOppLvl[8] = { 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u };
/* Keep active DDR bandwidth >= level 3 (6.07 GB/s, ACV=0) so 3048x2032@120Hz compositing never bandwidth-starves;
 * truly idle GPU still drops to 124.8 MHz / bw=1 after A740_INACTIVE_PERIOD_MS! */
static const ULONG     g_Sm8550GpuBwLvl[8]  = { 3u, 3u, 3u, 3u, 3u, 6u, 7u, 9u };
static const ULONGLONG g_Sm8550GpuOppHz[8]  = {
    220000000ULL, 295000000ULL, 348000000ULL, 401000000ULL,
    475000000ULL, 550000000ULL, 615000000ULL, 680000000ULL
};
#define A740_TZ_COUNT         8u
#define A740_TSENS_REG_OFF(z) (0x00A0u + ((z) + 1u) * 4u)
#endif

static volatile LONG          g_DcvsOppIdx = (LONG)(A740_ACTIVE_OPP_COUNT - 1u); /* initial_freq = gpu->fast_rate */
static ULONG                  g_IdleSavedOppIdx = 0u;
static volatile LONG          g_GpuInactive = 0;
static ULONGLONG              g_DcvsLastBusy = 0;
static LONGLONG               g_DcvsLastQpc = 0;
static volatile LONGLONG      g_LastSubmitQpc = 0;
static ULONGLONG              g_BoostMinHz = 0;
static LONGLONG               g_BoostEndQpc = 0;
static ULONG                  g_DcvsVotes = 0;
static ULONG                  g_DcvsThermalVotes;
static uint32_t               g_DcvsDownStreak;
static volatile LONG64        g_DcvsLastAcceptedQpc;
static ULONG                  g_IdleDrops = 0;
static ULONG                  g_GpuCoolState = 0; /* aggregated cooling state (0..7) */
static A740_GPU_THERMAL_STATE g_GpuThermState;

static VOID HwDcvsResetStateLocked(VOID)
{
    LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
#ifdef ADRENO_TARGET_UKE
    LONGLONG curHz = InterlockedCompareExchange64(&g_CurrentFreqHz, 0, 0);
    InterlockedExchange(&g_DcvsOppIdx,
                        (curHz == (LONGLONG)kUkeGpuOpps[1].Hz) ? 0L : (LONG)(A740_ACTIVE_OPP_COUNT - 1u));
#else
    InterlockedExchange(&g_DcvsOppIdx, (LONG)(A740_ACTIVE_OPP_COUNT - 1u));
#endif
    g_IdleSavedOppIdx = 0u;
    InterlockedExchange(&g_GpuInactive, 0);
    InterlockedExchange(&g_DcvsWakeBoostPending, 0);
    g_DcvsDownStreak = 0u;
    g_DcvsThermalVotes = 0u;
    InterlockedExchange64(&g_DcvsLastAcceptedQpc, 0);
    g_DcvsLastBusy = HwReadGpuBusyCycles();
    g_DcvsLastQpc = now.QuadPart;
    InterlockedExchange64(&g_LastSubmitQpc, now.QuadPart);
    g_BoostMinHz = 0;
    g_BoostEndQpc = 0;
    g_GpuCoolState = 0;
    A740GpuThermalReset(&g_GpuThermState);
}

static BOOLEAN HwDcvsSendVoteLocked(ULONG GpuLvl, ULONG BwLvl, ULONGLONG FreqHz, PCSTR Label)
{
    ULONG msg[3] = { 1u, GpuLvl, BwLvl };
    ULONG seq = g_HfiSeq++;
    if (seq == 0u || seq > 0x0FFFu) { g_HfiSeq = 8u; seq = 8u; }
    if (HfiSendWait(g_HfiVa, seq, 30u, msg, 3u, Label)) {
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)FreqHz);
        return TRUE;
    }
    return FALSE;
}

static ULONG HwFreqToOppIdx(ULONGLONG DesiredHz, ULONG MaxAllowedOpp)
{
    ULONG idx = 0u;
    for (ULONG i = 0u; i < A740_ACTIVE_OPP_COUNT; i++) {
        idx = i;
        if (g_Sm8550GpuOppHz[i] >= DesiredHz) {
            break;
        }
    }
    if (idx > MaxAllowedOpp) {
        idx = MaxAllowedOpp;
    }
    return idx;
}

/* Mainline gpuss thermal zones (TSENS2) -> A740GpuThermalStep */
static BOOLEAN HwUpdateGpuThermalLocked(PLONG OutPeakMc)
{
    LONG peak = 20000;
    BOOLEAN anyValid = FALSE;

    if (g_Tsens2 == NULL) {
        if (OutPeakMc) *OutPeakMc = peak;
        return FALSE;
    }

    for (ULONG z = 0u; z < A740_TZ_COUNT; z++) {
        ULONG r = R32(g_Tsens2, A740_TSENS_REG_OFF(z));
        if (r != MAXULONG && (r & (1u << 21)) != 0u) {
            ULONG f = r & 0x0FFFu;
            LONG deci = (f & 0x800u) ? ((LONG)f - 0x1000) : (LONG)f;
            LONG cur = deci * 100;
            if (cur > -40000 && cur < 130000) {
                if (!anyValid || cur > peak) peak = cur;
                anyValid = TRUE;
            }
        }
    }

    if (!anyValid) {
        if (OutPeakMc) *OutPeakMc = 20000;
        return FALSE;
    }

    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    uint64_t nowMs = (freq.QuadPart > 0)
        ? ((uint64_t)now.QuadPart * 1000ULL) / (uint64_t)freq.QuadPart
        : 0ULL;
    uint32_t cool = 0u;
    int passive = A740GpuThermalStep(&g_GpuThermState, (int32_t)peak, nowMs, &cool);
    g_GpuCoolState = (ULONG)cool;
    if (OutPeakMc) *OutPeakMc = peak;
    return passive ? TRUE : FALSE;
}

/* Lock-free submit hook (mainline msm_devfreq_active() + msm_devfreq_boost(gpu, 2)):
 * Never acquires g_DcvsLock or blocks HwSubmitPrioEx on GMU HFI polling; signals HwDcvsThread
 * immediately whenever waking from deep idle OR after an idle gap >= 50 ms at low OPP. */
static VOID HwDcvsOnSubmitFast(VOID)
{
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    LONGLONG prevQpc = InterlockedExchange64(&g_LastSubmitQpc, now.QuadPart);
    LONG inactive = InterlockedCompareExchange(&g_GpuInactive, 0, 0);
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    ULONGLONG idleGapMs = 0ULL;

    if (prevQpc > 0 && now.QuadPart > prevQpc && freq.QuadPart > 0) {
        idleGapMs = ((ULONGLONG)(now.QuadPart - prevQpc) * 1000ULL) / (ULONGLONG)freq.QuadPart;
    }
    if (A740DcvsShouldWakeBoost((int)inactive, curOpp, idleGapMs, A740_DEVFREQ_POLL_MS)) {
        InterlockedExchange(&g_DcvsWakeBoostPending, 1);
    }
    HwDcvsWake();
}

/* Executes under g_DcvsLock on HwDcvsThread (decoupled from g_HwLock submit mutex!) */
static VOID HwDcvsApplyWakeBoostLocked(VOID)
{
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    if (!g_HwReady || g_HwWedged || g_HfiVa == NULL || g_Sched.active_fstate != 0u) {
        return;
    }
    ULONG maxOpp = A740_ACTIVE_OPP_COUNT - 1u;
    ULONG maxAllowedOpp = (g_GpuCoolState < maxOpp) ? (maxOpp - g_GpuCoolState) : 0u;
    LONG wasInactive = InterlockedExchange(&g_GpuInactive, 0);
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    ULONG baseIdx = wasInactive ? g_IdleSavedOppIdx : curOpp;
    if (baseIdx > maxAllowedOpp) {
        baseIdx = maxAllowedOpp;
    }
    /* Mainline msm_devfreq_boost(gpu, 2) tuned for 120 Hz UI */
    g_BoostMinHz = A740DcvsWakeBoostMinHz(g_Sm8550GpuOppHz[baseIdx],
                                          g_Sm8550GpuOppHz[A740_DCVS_WAKE_BOOST_OPP_IDX]);
    if (freq.QuadPart > 0) {
        g_BoostEndQpc = now.QuadPart + ((freq.QuadPart * (LONGLONG)A740_DCVS_WAKE_BOOST_MS) / 1000LL);
    }
    ULONG targetIdx = HwFreqToOppIdx(g_BoostMinHz, maxAllowedOpp);
    g_DcvsDownStreak = 0u;
    if (wasInactive || targetIdx > curOpp) {
        if (HwDcvsSendVoteLocked(g_Sm8550GpuOppLvl[targetIdx], g_Sm8550GpuBwLvl[targetIdx],
                                 g_Sm8550GpuOppHz[targetIdx], "DCVS_WAKE")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)targetIdx);
        }
    }
    g_DcvsLastQpc = now.QuadPart;
    g_DcvsLastBusy = HwReadGpuBusyCycles();
}

/* g_LastSubmittedFence can retire before older work on another priority ring. */
static BOOLEAN HwDcvsHasWork(VOID)
{
    BOOLEAN pending = InterlockedCompareExchange(&g_DcvsSubmits, 0, 0) != 0;
    if (!pending && HwEnterRuntime()) {
        if (g_MemptrsVa != NULL) {
            DmbSy();
            for (ULONG ring = 0; ring < g_ActiveRings; ++ring) {
                LONG submitted = InterlockedCompareExchange((volatile LONG *)&g_RingSubmittedFence[ring], 0, 0);
                ULONG retired = g_MemptrsVa[MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BR];
                if ((LONG)((ULONG)submitted - retired) > 0) {
                    pending = TRUE;
                    break;
                }
            }
        }
        HwLeaveRuntime();
    }
    return pending;
}

/* Periodic mainline devfreq simple_ondemand (20 ms) + gpuss thermal (10 ms passive) + idle drop.
 * Guarded strictly by g_DcvsLock (mainline df->lock) — NEVER blocks g_HwLock ring submissions! */
static BOOLEAN HwDcvsTickLocked(VOID)
{
    LARGE_INTEGER freq = { 0 }, now;
    LONG peakMc = 20000;
    BOOLEAN passiveActive = FALSE;

    if (!g_HwReady || g_HwWedged || g_HfiVa == NULL || g_Gmu == NULL ||
        g_HwStopping || InterlockedCompareExchange(&g_AdapterD3, 0, 0) != 0) {
        return FALSE;
    }

    if (InterlockedExchange(&g_DcvsWakeBoostPending, 0) != 0 ||
        (g_GpuInactive != 0 && g_Sched.active_fstate == 0u && HwDcvsHasWork())) {
        HwDcvsApplyWakeBoostLocked();
    }

    passiveActive = HwUpdateGpuThermalLocked(&peakMc);
    if (g_Sched.active_fstate != 0u) {
        g_DcvsDownStreak = 0u;
        return passiveActive;
    }

    now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return passiveActive;
    }

    ULONG maxOpp = A740_ACTIVE_OPP_COUNT - 1u;
    ULONG maxAllowedOpp = (g_GpuCoolState < maxOpp) ? (maxOpp - g_GpuCoolState) : 0u;
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);

    /* Inactive idle drop -> min OPP / bw=1 (ACV=0) when GPU idle >= A740_INACTIVE_PERIOD_MS */
    if (InterlockedCompareExchange(&g_GpuInactive, 0, 0) == 0) {
        LONGLONG lastSubQpc = InterlockedCompareExchange64(&g_LastSubmitQpc, 0, 0);
        if (lastSubQpc > 0 && now.QuadPart > lastSubQpc) {
            ULONGLONG idleUs = ((ULONGLONG)(now.QuadPart - lastSubQpc) * 1000000ULL) / (ULONGLONG)freq.QuadPart;
            if (A740DcvsIdleDue(HwDcvsHasWork(), idleUs, A740_INACTIVE_PERIOD_MS)) {
                g_IdleSavedOppIdx = curOpp;
                g_DcvsDownStreak = 0u;
#ifdef ADRENO_TARGET_UKE
                if (HwDcvsSendVoteLocked(1u, 1u, 255000000ULL, "DCVS_IDLE")) {
#else
                if (HwDcvsSendVoteLocked(1u, 1u, 124800000ULL, "DCVS_IDLE")) {
#endif
                    InterlockedExchange(&g_GpuInactive, 1);
#ifdef ADRENO_TARGET_UKE
                    InterlockedExchange(&g_DcvsOppIdx, 0);
#endif
                    g_IdleDrops++;
                    if (g_IdleDrops <= 8u || (g_IdleDrops % 64u) == 0u) {
                        LogPrint("hw: GPU inactive (%llums) -> idle bw=1 Tgpu=%dC cool=%u drops=%u\n",
                                 idleUs / 1000ULL, (int)(peakMc / 1000), g_GpuCoolState, g_IdleDrops);
                    }
                }
                return passiveActive;
            }
        }
    } else {
        return passiveActive;
    }

    /* Thermal policy takes precedence over the governor. */
    if (curOpp > maxAllowedOpp) {
        g_DcvsDownStreak = 0u;
        if (HwDcvsSendVoteLocked(g_Sm8550GpuOppLvl[maxAllowedOpp], g_Sm8550GpuBwLvl[maxAllowedOpp],
                                 g_Sm8550GpuOppHz[maxAllowedOpp], "DCVS_THERM")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)maxAllowedOpp);
            curOpp = maxAllowedOpp;
            g_DcvsVotes++;
            if (++g_DcvsThermalVotes <= 8u || (g_DcvsThermalVotes % 64u) == 0u) {
                LogPrint("hw: thermal throttle Tgpu=%dC cool=%u -> opp=%u (%lluMHz)\n",
                         (int)(peakMc / 1000), g_GpuCoolState, maxAllowedOpp,
                         g_Sm8550GpuOppHz[maxAllowedOpp] / 1000000ULL);
            }
        } else {
            return passiveActive;
        }
    }

    ULONGLONG curBusy;
    if (!HwTryReadGpuBusyCycles(&curBusy)) {
        g_DcvsLastQpc = 0;
        g_DcvsDownStreak = 0u;
        return passiveActive;
    }
    if (g_DcvsLastQpc == 0 || now.QuadPart <= g_DcvsLastQpc || curBusy < g_DcvsLastBusy) {
        g_DcvsDownStreak = 0u;
        g_DcvsLastQpc = now.QuadPart;
        g_DcvsLastBusy = curBusy;
        return passiveActive;
    }
    ULONGLONG elapsedUs = ((ULONGLONG)(now.QuadPart - g_DcvsLastQpc) * 1000000ULL) / (ULONGLONG)freq.QuadPart;
    if (elapsedUs < ((ULONGLONG)A740_DEVFREQ_POLL_MS * 1000ULL)) {
        return passiveActive;
    }
    ULONGLONG dBusy = (curBusy >= g_DcvsLastBusy) ? (curBusy - g_DcvsLastBusy) : 0ULL;
    g_DcvsLastQpc = now.QuadPart;
    g_DcvsLastBusy = curBusy;

    ULONGLONG busyUs = (dBusy * 1000ULL) / 19200ULL; /* 19.2 MHz XO clock -> us */
    if (busyUs > elapsedUs) busyUs = elapsedUs;
    ULONGLONG curHz = g_Sm8550GpuOppHz[curOpp];
    ULONGLONG desiredHz;

    /* Exact mainline drivers/devfreq/governor_simpleondemand.c:57-83 */
    if (busyUs * 100ULL > elapsedUs * A740_DFSO_UPTHRESHOLD) {
        desiredHz = g_Sm8550GpuOppHz[maxOpp];
    } else if (busyUs * 100ULL > elapsedUs * (A740_DFSO_UPTHRESHOLD - A740_DFSO_DOWNDIFFERENTIAL)) {
        desiredHz = curHz;
    } else {
        ULONGLONG b = (busyUs * curHz) / elapsedUs;
        desiredHz = (b * 100ULL) / (A740_DFSO_UPTHRESHOLD - (A740_DFSO_DOWNDIFFERENTIAL / 2ULL));
    }

    if (g_BoostMinHz > 0ULL) {
        if (now.QuadPart >= g_BoostEndQpc) {
            g_BoostMinHz = 0ULL;
        } else if (desiredHz < g_BoostMinHz) {
            desiredHz = g_BoostMinHz;
        }
    }

    LONGLONG submitted = InterlockedCompareExchange64(&g_DcvsLastAcceptedQpc, 0, 0);
    ULONGLONG sinceSubmitMs = submitted == 0 ? A740_DCVS_ACTIVE_FLOOR_MS :
        now.QuadPart <= submitted ? 0ULL :
        ((ULONGLONG)(now.QuadPart - submitted) * 1000ULL) / (ULONGLONG)freq.QuadPart;
    ULONG targetIdx = A740DcvsApplyDownscaleHold(curOpp, HwFreqToOppIdx(desiredHz, maxAllowedOpp),
                                                maxAllowedOpp, sinceSubmitMs, &g_DcvsDownStreak);
    if (targetIdx != curOpp) {
        if (HwDcvsSendVoteLocked(g_Sm8550GpuOppLvl[targetIdx], g_Sm8550GpuBwLvl[targetIdx],
                                 g_Sm8550GpuOppHz[targetIdx], "DCVS_GOV")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)targetIdx);
            g_DcvsVotes++;
            if (g_DcvsVotes <= 16u || (g_DcvsVotes % 64u) == 0u) {
                ULONGLONG busyPct = (busyUs * 100ULL) / elapsedUs;
                ULONG pllL = (g_Gpucc != NULL) ? R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_L_VAL) : 0u;
                ULONG pllA = (g_Gpucc != NULL) ? R32(g_Gpucc, GPUCC_PLL0_BASE + PLL_OFF_ALPHA_VAL) : 0u;
                LogPrint("hw: devfreq simple_ondemand busy=%llu%% Tgpu=%dC cool=%u -> opp=%u (%lluMHz bw=%u PLL0=%lluHz L=0x%x alpha=0x%x) votes=%u\n",
                         busyPct, (int)(peakMc / 1000), g_GpuCoolState, targetIdx,
                         g_Sm8550GpuOppHz[targetIdx] / 1000000ULL, g_Sm8550GpuBwLvl[targetIdx],
                         HwPll0RateHz(pllL, pllA), pllL, pllA, g_DcvsVotes);
            }
        }
    }
    return passiveActive;
}

static BOOLEAN HwPreemptTriggerSyncCb(PVOID Context);
static KSTART_ROUTINE HwDcvsThread;
static VOID HwDcvsThread(PVOID Ctx)
{
    PVOID waits[2] = { &g_DcvsStopEvent, &g_DcvsWakeEvent };
    BOOLEAN resetSample = TRUE;
    LONGLONG nextSample = 0;
    LONGLONG samplePeriod = (LONGLONG)A740_DEVFREQ_POLL_MS * 10000LL;

    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        LONGLONG now = (LONGLONG)KeQueryInterruptTime();
        KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN ready = g_HwReady && !g_HwStopping &&
                        InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0;
        BOOLEAN sampled = ready && (resetSample || now >= nextSample || g_DcvsWakeBoostPending != 0);
        if (sampled) {
            if (resetSample) g_DcvsDownStreak = 0u;
            if (resetSample && ready && !g_HwWedged &&
                g_Sched.active_fstate == 0u) {
                g_DcvsLastQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                g_DcvsLastBusy = HwReadGpuBusyCycles();
            }
            (void)HwDcvsTickLocked();
            nextSample = now + samplePeriod;
        }
        BOOLEAN preempt = ready && g_PreemptState != A740_PREEMPT_NONE;
        ULONG coolState = g_GpuCoolState;
        if (g_GpuThermState.trip0_active || g_GpuThermState.trip1_active) coolState = max(coolState, 1u);
        ULONG waitMs = A740DcvsComputeWaitMs(ready, g_HwWedged, g_Sched.active_fstate,
                                            g_GpuInactive != 0 && !HwDcvsHasWork(), coolState,
                                            g_DcvsWakeBoostPending != 0);
        if (preempt && waitMs > 2u) waitMs = 2u;
        KeReleaseMutex(&g_DcvsLock, FALSE);

        if (ready && g_HwReady && !g_HwStopping &&
            InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0 &&
            g_PreemptState != A740_PREEMPT_NONE) {
            if (g_PreemptState != A740_PREEMPT_FAULTED) {
                LARGE_INTEGER noWait = { 0 };
                if (KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, &noWait) == STATUS_SUCCESS) {
                    if (g_HwReady && !g_HwStopping && !HwIsAdapterInD3()) {
                        BOOLEAN repair = TRUE;
                        (void)HwSynchronizeRuntime(HwPreemptTriggerSyncCb, &repair);
                    }
                    KeReleaseMutex(&g_HwLock, FALSE);
                }
            }
            if (HwPreemptRecoveryDue()) {
                (void)HwRecoverInternal(TRUE, 0u, 0u);
            }
        }
        if (ready && (sampled || waitMs == A740_DCVS_WAIT_INFINITE) && g_RetiredAsCount != 0 &&
            g_HwReady && !g_HwStopping &&
            InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0 &&
            HwCurrentFState() == 0u) {
            LARGE_INTEGER noWait = { 0 };
            if (KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, &noWait) == STATUS_SUCCESS) {
                if (g_HwReady && !g_HwStopping && !HwIsAdapterInD3() && HwKeepaliveVote(TRUE)) {
                    HwReapRetiredAsLocked(FALSE);
                    (void)HwKeepaliveVote(FALSE);
                }
                KeReleaseMutex(&g_HwLock, FALSE);
            }
        }
        /* Detach before sampling. A producer racing the snapshot will
         * either leave its own reference or see the one we put back. */
        if (InterlockedExchange(&g_RuntimeAdapter->SubmitReference, 0)) {
            /* A submit may have raced a D0 wake after the earlier sample.
             * Re-evaluate readiness after taking ownership of its reference. */
            BOOLEAN busy = g_HwReady && !g_HwStopping && !g_HwWedged &&
                           !HwIsAdapterInD3() && HwDcvsHasWork();
            if (!busy || InterlockedExchange(&g_RuntimeAdapter->SubmitReference, 1))
                TgIdle(g_RuntimeAdapter, A740_NODE_3D_VA);
            if (busy && waitMs > A740_DEVFREQ_POLL_MS) waitMs = A740_DEVFREQ_POLL_MS;
        }
        LARGE_INTEGER delay;
        LONGLONG remaining = (LONGLONG)waitMs * 10000LL;
        if (waitMs == A740_DEVFREQ_POLL_MS) {
            remaining = nextSample - (LONGLONG)KeQueryInterruptTime();
        }
        delay.QuadPart = remaining > 0 ? -remaining : 0;
        NTSTATUS wt = KeWaitForMultipleObjects(2, waits, WaitAny, Executive, KernelMode, FALSE,
                                               waitMs == A740_DCVS_WAIT_INFINITE ? NULL : &delay, NULL);
        if (wt == STATUS_WAIT_0) break;
        resetSample = waitMs == A740_DCVS_WAIT_INFINITE;
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID HwDcvsThreadStart(VOID)
{
    HANDLE hThread = NULL;
    PETHREAD thObj = NULL;
    if (!g_DcvsStopInit || g_DcvsThread != NULL) return;
    KeClearEvent(&g_DcvsStopEvent);
    if (NT_SUCCESS(PsCreateSystemThread(&hThread, THREAD_ALL_ACCESS, NULL, NULL, NULL, HwDcvsThread, NULL))) {
        if (NT_SUCCESS(ObReferenceObjectByHandle(hThread, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&thObj, NULL))) {
            g_DcvsThread = thObj;
        } else {
            KeSetEvent(&g_DcvsStopEvent, IO_NO_INCREMENT, FALSE);
            (void)ZwWaitForSingleObject(hThread, FALSE, NULL);
        }
        ZwClose(hThread);
    }
}

static VOID HwDcvsThreadStop(VOID)
{
    if (g_DcvsThread != NULL) {
        if (g_DcvsStopInit) {
            KeSetEvent(&g_DcvsStopEvent, IO_NO_INCREMENT, FALSE);
        }
        KeWaitForSingleObject(g_DcvsThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_DcvsThread);
        g_DcvsThread = NULL;
    }
}

static BOOLEAN HwRestoreBaseIrqMaskSyncCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    if (!g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return TRUE;
    }
    ULONG wantMask = (InterlockedCompareExchange(&g_FenceIrqArmed, 0, 0) != 0)
                     ? A740_RBBM_INT_ACTIVE_MASK : A740_RBBM_INT_BASE_MASK;
    if ((KgslR32(0x0038u) & A740_RBBM_INT_CP_SW) == 0u) {
        KgslW32(0x0038u, wantMask);
        DsbSy();
    }
    return TRUE;
}

NTSTATUS HwSetPowerFState(UINT FState)
{
    uint32_t gpuLvl = 9u, bwLvl = 9u;
    uint64_t freqHz = A740_MAX_FREQ_HZ;
    ULONG clamped = (FState > 2u) ? 2u : FState;
    BOOLEAN needResumeHw = (clamped == 0u);
    BOOLEAN transitioned = FALSE;

    A740IfpcFStateToOpp(clamped, &gpuLvl, &bwLvl, &freqHz);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_SUCCESS;
    }

    /* Strict lock hierarchy: g_HwLock -> g_DcvsLock (only F0 resume touches GX/IRQ under g_HwLock) */
    if (needResumeHw) {
        KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    }
    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_AdapterD3, 0, 0) != 0) {
        KeReleaseMutex(&g_DcvsLock, FALSE);
        if (needResumeHw) {
            KeReleaseMutex(&g_HwLock, FALSE);
        }
        return STATUS_SUCCESS;
    }
    if (clamped == 0u) {
        ULONG maxOpp = A740_ACTIVE_OPP_COUNT - 1u;
        ULONG maxAllowed = (g_GpuCoolState < maxOpp) ? (maxOpp - g_GpuCoolState) : 0u;
        ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
        ULONG opp = (curOpp <= maxAllowed) ? curOpp : maxAllowed;
        gpuLvl = g_Sm8550GpuOppLvl[opp];
        bwLvl  = g_Sm8550GpuBwLvl[opp];
        freqHz = g_Sm8550GpuOppHz[opp];
    }
    if (g_HwReady && !g_HwWedged && g_HfiVa != NULL) {
        if (g_Sched.active_fstate != clamped) {
            if (HwDcvsSendVoteLocked(gpuLvl, bwLvl, freqHz, "DCVS_FSTATE")) {
                g_Sched.active_fstate = clamped;
                g_Sched.ifpc_transitions++;
                transitioned = TRUE;
                if (clamped == 2u) {
                    InterlockedIncrement(&g_SuspendCount);
                }
                InterlockedExchange(&g_CurrentFState, (LONG)clamped);
                if (clamped == 0u) {
                    LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                    InterlockedExchange(&g_GpuInactive, 0);
                    g_DcvsLastQpc = nowQpc;
                    InterlockedExchange64(&g_LastSubmitQpc, nowQpc);
                    g_DcvsLastBusy = HwReadGpuBusyCycles();
                }
                if (g_Sched.ifpc_transitions <= 16u || (g_Sched.ifpc_transitions % 64u) == 0u) {
                    LogPrint("hw: PoFx F%u -> GMU DCVS(gpu=%u bw=%u freq=%lluMHz ifpc=%u count=%u)\n",
                             clamped, gpuLvl, bwLvl, freqHz / 1000000ULL,
                             g_IfpcEnabled ? 1u : 0u, g_Sched.ifpc_transitions);
                }
            }
        }
    } else {
        InterlockedExchange(&g_CurrentFState, (LONG)clamped);
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)freqHz);
    }
    KeReleaseMutex(&g_DcvsLock, FALSE);
    if (clamped == 0u && g_DcvsStopInit) {
        KeSetEvent(&g_DcvsWakeEvent, IO_VIDEO_INCREMENT, FALSE);
    }

    /* On S0ix resume (F2/F1 -> F0), ensure GX AHB fence is open and base RBBM IRQ mask is armed (DIRQL-synchronized) */
    if (needResumeHw) {
        if (transitioned && g_HwReady && !g_HwWedged && HwKeepaliveVote(TRUE)) {
            (void)GxAxiGateOpen();
            NTSTATUS irqStatus = HwSynchronizeRuntime(HwRestoreBaseIrqMaskSyncCb, NULL);
            if (!NT_SUCCESS(irqStatus)) {
                LogPrint("hw: F0 IRQ mask synchronization failed st=0x%08x\n", irqStatus);
            }
            (void)HwKeepaliveVote(FALSE);
        }
        KeReleaseMutex(&g_HwLock, FALSE);
    }
    HwDcvsWake();
    return STATUS_SUCCESS;
}

UINT HwCurrentFState(VOID)
{
    return (UINT)InterlockedCompareExchange(&g_CurrentFState, 0, 0);
}

ULONGLONG HwCurrentFreqHz(VOID)
{
    LONGLONG hz = InterlockedCompareExchange64(&g_CurrentFreqHz, 0, 0);
    return hz > 0 ? (ULONGLONG)hz : 0ULL;
}

BOOLEAN HwIfpcEnabled(VOID)
{
    return g_IfpcEnabled;
}

typedef struct {
    ULONG Ring;
    ULONG Rptr;
    ULONG Gen;
    BOOLEAN Owned;
    BOOLEAN ContextGenMatches;
} A740_SUBMIT_SNAPSHOT;

typedef struct {
    ULONG Ring, NewWptr, Seq, Gen;
    A740_AS *As;
    BOOLEAN UpdateSmmu, RequireOwner, ValidateOnly, RetryContext;
    BOOLEAN IrqStall;
    ULONG IrqStallCount;
    A740_IRQ_SAMPLE IrqSample;
    A740_RING_WAITS Ring0Waits;
#ifdef ADRENO_TARGET_UKE
    NTSTATUS IrqRecovery;
#endif
} A740_FLUSH_CTX;

static BOOLEAN HwSubmitAllowed(VOID)
{
    return g_HwReady && !g_HwWedged &&
           InterlockedCompareExchange(&g_AdapterD3, 0, 0) == 0 &&
           InterlockedCompareExchange(&g_HwStopping, 0, 0) == 0;
}

static BOOLEAN HwSubmitSnapshotSyncCb(PVOID Context)
{
    A740_SUBMIT_SNAPSHOT *snap = (A740_SUBMIT_SNAPSHOT *)Context;
    if (!HwSubmitAllowed()) {
        return FALSE;
    }
    HwPreemptReconcileDirql();
    if (g_PreemptState == A740_PREEMPT_FAULTED) {
        return FALSE;
    }
    A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
    snap->Gen = g_Preempt.Gen;
    snap->Owned = HwOwnsRingDirql(snap->Ring, sample);
    snap->ContextGenMatches = g_RingContextGen[snap->Ring] == g_Preempt.Gen;
    snap->Rptr = (snap->Owned ? KgslR32(A740_CP_RB_RPTR) :
                  g_MemptrsVa[MEMPTRS_RING(snap->Ring) + MEMPTRS_OFF_RPTR]) & KGSL_RING_MASK;
    return TRUE;
}

#ifndef ADRENO_TARGET_UKE
static VOID HwGicWaitRwpDirql(VOID)
{
    if (g_Gicd == NULL) return;
    for (ULONG i = 0u; i < 4096u; i++) {
        if ((R32(g_Gicd, 0x0000u) & (1u << 31)) == 0u) {
            break;
        }
    }
}

/* DIRQL-safe SM8550 GIC-600 SPI self-heal (matches SM8550Kit sm8550_gic_spi_heal_stuck).
 * Caller MUST mask & clear RBBM_INT_0 first so the physical SPI 300 wire is strictly LOW.
 * Safely disables SPI -> waits RWP -> verifies Group1 NS / Level-High / unmasked prio ->
 * clears stale latched pending/active bits -> refreshes GICD_IROUTER -> re-enables SPI. */
static VOID HwHealGicSpiDirql(ULONG IntId)
{
    if (g_Gicd == NULL || IntId < 32u || IntId >= 1020u) return;
    ULONG reg  = (IntId >> 5) * 4u;
    ULONG mask = 1u << (IntId & 31u);

    /* 1. Disable SPI and wait for GICD_CTLR.RWP to settle */
    W32(g_Gicd, 0x0180u + reg, mask); /* GICD_ICENABLER */
    HwGicWaitRwpDirql();

    /* 2. Ensure Group 1 Non-Secure */
    ULONG grp = R32(g_Gicd, 0x0080u + reg);
    if ((grp & mask) == 0u) {
        W32(g_Gicd, 0x0080u + reg, grp | mask);
    }

    /* 3. Ensure Level-sensitive (0b00) in GICD_ICFGR */
    ULONG creg = (IntId >> 4) * 4u;
    ULONG csh  = (IntId & 15u) * 2u;
    ULONG icfg = R32(g_Gicd, 0x0C00u + creg);
    if (((icfg >> csh) & 3u) != 0u) {
        W32(g_Gicd, 0x0C00u + creg, icfg & ~(3u << csh));
    }

    /* 4. Unmask priority if raised to >= 0xF0 */
    ULONG preg = (IntId & ~3u);
    ULONG psh  = (IntId & 3u) * 8u;
    ULONG prw  = R32(g_Gicd, 0x0400u + preg);
    ULONG curp = (prw >> psh) & 0xFFu;
    if (curp >= 0xF0u) {
        ULONG targetP = (g_GicGpuSavedPrio > 0u && g_GicGpuSavedPrio < 0xF0u) ? g_GicGpuSavedPrio : 0x50u;
        prw = (prw & ~(0xFFu << psh)) | (targetP << psh);
        W32(g_Gicd, 0x0400u + preg, prw);
    }

    /* 5. Clear stale Distributor pending latch (and stuck active bit if any) while line is LOW */
    W32(g_Gicd, 0x0280u + reg, mask); /* GICD_ICPENDR */
    if ((R32(g_Gicd, 0x0300u + reg) & mask) != 0u) {
        W32(g_Gicd, 0x0380u + reg, mask); /* GICD_ICACTIVER */
    }
    HwGicWaitRwpDirql();

    /* 6. Keep GICD_IROUTER[IntId] anchored to guaranteed-online boot CPU0 (MPIDR=0,
     *    matching Windows HAL's static GSIV 0x14C affinity). Only write IROUTER if it
     *    drifted away from CPU0, avoiding bouncing SPI 300 onto parkable worker cores. */
    ULONG roff = 0x6000u + IntId * 8u;
    ULONGLONG curRt = ((ULONGLONG)R32(g_Gicd, roff + 4u) << 32) | (ULONGLONG)R32(g_Gicd, roff);
    ULONGLONG targetRt = A740GicPickHealRouter(curRt, 0ULL);
    if (curRt != targetRt) {
        W32(g_Gicd, roff,      (ULONG)(targetRt & 0xFFFFFFFFULL));
        W32(g_Gicd, roff + 4u, (ULONG)(targetRt >> 32));
        HwGicWaitRwpDirql();
    }

    /* 7. Re-enable SPI */
    W32(g_Gicd, 0x0100u + reg, mask); /* GICD_ISENABLER */
    (void)R32(g_Gicd, 0x0100u + reg);
    DsbSy();
}

#endif

static VOID HwCheckSubmitIrqDirql(A740_FLUSH_CTX *Fc)
{
    ULONG mask = KgslR32(A740_RBBM_INT_MASK);
    ULONG status = KgslR32(A740_RBBM_INT_STATUS);
    ULONG irqs = (ULONG)InterlockedCompareExchange(&g_IrqCount, 0, 0);
    ULONG pending = mask == MAXULONG || status == MAXULONG ? 0u :
                    mask & status & (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW);
    LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;

    /* Only sources present in every sample since the baseline can inherit
     * its timestamp. An ISR ends that interval even if the bits match. */
    ULONG continuous = irqs == g_LastCheckedIrqCount ? pending & g_LastPendingIrqBits : 0u;
    if (continuous && g_QpcFrequency > 0 && now - g_PendingIrqQpc >= g_QpcFrequency / 1000) {
        HwSampleIrqDirql(&Fc->IrqSample);
        Fc->IrqStallCount = ++g_IrqStallReports;
        Fc->IrqStall = Fc->IrqStallCount <= 8u || (Fc->IrqStallCount % 64u) == 0u;
        if (!g_FirstIrqStall.Valid) {
            g_FirstIrqStall.Seq = Fc->Seq;
            g_FirstIrqStall.Entries = (ULONG)InterlockedCompareExchange(&g_OuterIsrEntries, 0, 0);
            g_FirstIrqStall.Irqs = irqs;
            g_FirstIrqStall.LastCpu = (ULONG)InterlockedCompareExchange(&g_LastIsrCpu, 0, 0);
            g_FirstIrqStall.LastIsrQpc = InterlockedCompareExchange64(&g_LastIsrQpc, 0, 0);
            g_FirstIrqStall.Qpc = now;
            g_FirstIrqStall.Before = g_PendingIrqSample;
            g_FirstIrqStall.After = Fc->IrqSample;
            g_FirstIrqStall.Valid = TRUE;
        }
#ifdef ADRENO_TARGET_UKE
        Fc->IrqRecovery = STATUS_NOT_FOUND;
        if (HwStalledSpi(&g_PendingIrqSample) && HwStalledSpi(&Fc->IrqSample) &&
            Fc->IrqSample.Mask == mask &&
            (Fc->IrqSample.Status & mask) == pending &&
            g_PendingIrqSample.Mask != MAXULONG && g_PendingIrqSample.Status != MAXULONG &&
            (g_PendingIrqSample.Status & g_PendingIrqSample.Mask & continuous)) {
            /* Serialized with the KGSL ISR by DxgkCbSynchronizeExecution.
             * Keep RBBM status latched so unmasking signals the same work. */
            KgslW32(A740_RBBM_INT_MASK, 0u);
            DsbSy();
            Fc->IrqRecovery = KgslR32(A740_RBBM_INT_MASK) == 0u ?
                              HwClearMaskedSpi(A740_GIC_INTID_GPU) : STATUS_DEVICE_BUSY;
            KgslW32(A740_RBBM_INT_MASK, mask);
            DsbSy();
        }
#else
        if (g_Gicd != NULL) {
            KgslW32(A740_RBBM_INT_MASK, 0u);
            DsbSy();
            HwHealGicSpiDirql(A740_GIC_INTID_GPU);
            KgslW32(A740_RBBM_INT_MASK, mask);
            DsbSy();
        }
#endif
        g_LastPendingIrqBits = 0u;
    } else if (!continuous) {
        if (pending) {
            g_PendingIrqQpc = now;
            /* The first-stall report owns a copy. Recovery needs a fresh
             * SPI and RBBM baseline for each subsequent observation pair. */
            HwSampleIrqDirql(&g_PendingIrqSample);
        }
        g_LastPendingIrqBits = pending;
    } else {
        g_LastPendingIrqBits = continuous;
    }
    g_LastCheckedIrqCount = irqs;
}

static BOOLEAN HwSubmitFlushSyncCb(PVOID Context)
{
    A740_FLUSH_CTX *fc = (A740_FLUSH_CTX *)Context;
    ULONG r = fc->Ring;
    if (!HwSubmitAllowed() || g_PreemptState == A740_PREEMPT_FAULTED) {
        return FALSE;
    }
    if (fc->RequireOwner) {
        A740_RING_SAMPLE sample = A740ReadRingSample(HwReadKgslReg, NULL);
        if (!A740ContextStillOwned(fc->Gen, g_Preempt.Gen, HwOwnsRingDirql(r, sample))) {
            fc->RetryContext = TRUE;
            return TRUE;
        }
    }
    if (fc->ValidateOnly) {
        return TRUE;
    }
    if ((fc->Seq & 15u) == 0u) {
        HwCheckSubmitIrqDirql(fc);
    }

    InterlockedExchange64(&g_FenceRingTab[fc->Seq & A740_FENCE_RING_MASK],
                          (LONG64)A740FenceRingTag(fc->Seq, r));
    if (fc->As != NULL) {
        if (fc->As->SubmitEpoch != g_HwEpoch) {
            for (ULONG i = 0; i < A740_NR_RINGS; ++i)
                WriteULongRelease(&fc->As->LastRingFence[i], 0u);
            fc->As->SubmitEpoch = g_HwEpoch;
        }
        WriteULongRelease(&fc->As->LastRingFence[r], fc->Seq);
        WriteULongRelease(&fc->As->LastSubmitFence, fc->Seq);
        if (fc->As->Asid < A740_ASID_TABLE_SIZE) {
            InterlockedExchange(&g_AsidLastFence[fc->As->Asid], (LONG)fc->Seq);
        }
        g_RingCtxSeqno[r] = fc->As->CtxSeqno;
        if (fc->UpdateSmmu) {
            g_RingTtbr0Pa[r] = fc->As->L1Pa;
            g_RingAsid[r] = fc->As->Asid;
            g_RingContextGen[r] = fc->Gen;
            g_ActiveTtbr0Pa = fc->As->L1Pa;
            g_ActiveAsid = fc->As->Asid;
        }
    }
    A740SchedOnSubmit(&g_Sched, r, fc->Seq);
    g_RingWptr[r] = fc->NewWptr;
    InterlockedExchange((volatile LONG *)&g_RingSubmittedFence[r], (LONG)fc->Seq);
    InterlockedExchange(&g_LastSubmittedFence, (LONG)fc->Seq);
    LONGLONG accepted = KeQueryPerformanceCounter(NULL).QuadPart;
    InterlockedExchange64(&g_DcvsLastAcceptedQpc, accepted);
    if (r == 0u && g_ActiveRings > 1u && g_CurRing != 0u)
        A740RingWaitBegin(&g_Preempt.Ring0Queued, accepted);
    if (g_Preempt.Ring0Waits.count >= 64u) {
        fc->Ring0Waits = g_Preempt.Ring0Waits;
        RtlZeroMemory(&g_Preempt.Ring0Waits, sizeof(g_Preempt.Ring0Waits));
    }
    g_RingRestoreWptr[r] = TRUE;
    DsbSy();

    HwPreemptReconcileDirql();
    if (g_PreemptState == A740_PREEMPT_NONE && g_CurRing == r && g_RingRestoreWptr[r] &&
        (g_ActiveRings == 1u || (HwOwnsRingDirql(r, A740ReadRingSample(HwReadKgslReg, NULL)) &&
                                HwPickNextRingDirql() == r))) {
        ULONG hwWp = KgslR32(A740_CP_RB_WPTR);
        if (g_ActiveRings > 1u && hwWp == KgslR32(A740_CP_RB_RPTR) && hwWp != MAXULONG) {
            HwSetRingEntryDirql(r, hwWp);
        }
        (void)HwPublishWptrDirql(r, A740_TRACE_SUBMIT_WPTR);
    }
    if (HwAnyOtherRingPendingDirql()) {
        HwPreemptTriggerDirql();
        HwArmFenceIrqDirql();
    }
    return TRUE;
}

static BOOLEAN HwPreemptTriggerSyncCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    if (!HwSubmitAllowed()) {
        return FALSE;
    }
    if (Context != NULL) HwRepairPreemptStopDirql();
    HwPreemptTriggerDirql();
    return TRUE;
}

VOID HwTriggerPreempt(ULONG TargetRing)
{
    UNREFERENCED_PARAMETER(TargetRing);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && HwSubmitAllowed() && g_ActiveRings > 1u) {
        (void)HwSynchronizeRuntime(HwPreemptTriggerSyncCb, NULL);
    }
}

static NTSTATUS HwSubmitPrioInternal(ULONG Prio, A740_AS *As, const ULONGLONG *IbIova, const ULONG *IbDwords,
                        const BOOLEAN *IbIsCtxRestore, ULONG Count, PULONG Fence, ULONG QueueTag,
                        A740_RING_WAIT *Space, A740_SUBMIT_TIMING *Timing)
{
    ULONG ring;
    uint32_t smmuPkt[A740_SMMU_SWITCH_MAX_DWORDS];
    uint32_t smmuDw = 0u;
    uint32_t pseudoPkt[24];
    uint32_t pseudoDw = 0u;
    A740_AS *targetAs = NULL;
    BOOLEAN sameCtx;
    BOOLEAN forceContext = FALSE;
    ULONG emitCount, need, wptr, seq;
    NTSTATUS status;
    A740_SUBMIT_SNAPSHOT snap;
    A740_FLUSH_CTX fc;
    ULONGLONG vaMemptrs, vaFenceBr, vaFenceBv, vaTtbr0Mem;

    if (Fence == NULL || Count == 0 || Count > 512u) return STATUS_INVALID_PARAMETER;
    if (!HwSubmitAllowed()) return STATUS_DEVICE_NOT_READY;

    /* Auto-boost from F1/F2 before taking the submit mutex. */
    if (InterlockedCompareExchange(&g_CurrentFState, 0, 0) != 0) {
        (void)HwSetPowerFState(0u);
    }
    HwDcvsOnSubmitFast();

    ULONGLONG lockStart = Timing ? A740Time100ns() : 0;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (Timing) Timing->HwLock += A740Time100ns() - lockStart;
    ring = (g_ActiveRings > 1u) ? A740SchedClampPrio(Prio) : 0u;
    snap.Ring = ring;
    vaMemptrs = g_KernVaBase + A740_OFF_MEMPTRS;
    vaFenceBr = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
    vaFenceBv = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BV) * 4ULL;
    vaTtbr0Mem = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_TTBR0_LO) * 4ULL;
    if (!HwSubmitAllowed() || (QueueTag && QueueTag != HwQueueTag(Prio)) || g_RingVa[ring] == NULL || g_Kgsl == NULL) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_DEVICE_NOT_READY;
    }
    if (!HwKeepaliveVote(TRUE)) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_DEVICE_NOT_READY;
    }

    /* Capture asynchronous RBBM errors at PASSIVE_LEVEL. */
    ULONG errSt = InterlockedExchange((volatile LONG *)&g_PendingErrStatus, 0);
    if (errSt != 0u) {
        HwDumpFaultStateLocked("rbbm_err_irq", errSt, NULL);
    }

    targetAs = (g_SplitPagetables && As != NULL && As->L1Pa != 0ULL) ? As : g_DefaultAs;
    wptr = g_RingWptr[ring];
    seq = g_NextFence;

retry_context:
    status = HwSynchronizeRuntime(HwSubmitSnapshotSyncCb, &snap);
    if (!NT_SUCCESS(status)) goto submit_failed;
    RtlZeroMemory(&fc, sizeof(fc));
    fc.Ring = ring;
    fc.Seq = seq;
    fc.As = targetAs;
    fc.Gen = snap.Gen;

    smmuDw = 0u;
    if (g_SplitPagetables && targetAs != NULL &&
        (forceContext || targetAs->L1Pa != g_RingTtbr0Pa[ring] ||
         targetAs->Asid != g_RingAsid[ring] ||
         targetAs->CtxSeqno != g_RingCtxSeqno[ring] ||
         (g_ActiveRings > 1u &&
          (!snap.Owned || !snap.ContextGenMatches || targetAs->L1Pa != g_ActiveTtbr0Pa || targetAs->Asid != g_ActiveAsid)))) {
        smmuDw = A740EmitSmmuTableUpdate(smmuPkt, A740_SMMU_SWITCH_MAX_DWORDS,
                                         targetAs->L1Pa, targetAs->Asid, 0u,
                                         vaFenceBr, g_RingSubmittedFence[ring],
                                         vaTtbr0Mem, targetAs->CtxSeqno);
        if (smmuDw == 0u) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto submit_failed;
        }
    }
    fc.UpdateSmmu = smmuDw != 0u;
    fc.RequireOwner = g_ActiveRings > 1u && !forceContext && !fc.UpdateSmmu;
    sameCtx = !forceContext && smmuDw == 0u && targetAs != NULL &&
              targetAs->CtxSeqno != 0u && targetAs->CtxSeqno == g_RingCtxSeqno[ring] &&
              (g_ActiveRings == 1u || snap.Owned);
    emitCount = 0u;
    for (ULONG i = 0u; i < Count; i++) {
        if (IbIsCtxRestore == NULL || !IbIsCtxRestore[i] || !sameCtx) {
            emitCount++;
        }
    }
    if (emitCount == 0u) {
        fc.ValidateOnly = TRUE;
        status = HwSynchronizeRuntime(HwSubmitFlushSyncCb, &fc);
        if (!NT_SUCCESS(status)) goto submit_failed;
        if (fc.RetryContext) {
            forceContext = TRUE;
            goto retry_context;
        }
        ULONG doneF = g_RingSubmittedFence[ring];
        *Fence = (doneF != 0u) ? doneF : HwCompletedFence();
        (void)HwKeepaliveVote(FALSE);
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_SUCCESS;
    }
    pseudoDw = 0u;
    if (g_ActiveRings > 1u) {
        ULONGLONG recIova = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)ring * A740_PREEMPT_REC_STRIDE;
        ULONGLONG postIova = g_KernVaBase + A740_OFF_PREEMPT_POSTAMBLE;
        pseudoDw = A740EmitSetPseudoReg(pseudoPkt, 24u, recIova, postIova, g_PostambleLen);
    }

    ULONGLONG ibMarker = 0;
    if (g_ActiveRings > 1u && g_SwitchMode == A740_SWITCH_BIN)
        ibMarker = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_ACTIVE_IB) * 4ULL;
    need = 64u + smmuDw + pseudoDw + 4u * emitCount + (ibMarker ? 2u * A740_IB_MARKER_DWORDS : 0u);
    if (need >= KGSL_RING_DWORDS) {
        status = STATUS_INVALID_PARAMETER;
        goto submit_failed;
    }
    if (((snap.Rptr - wptr - 1u) & KGSL_RING_MASK) < need) {
        int pressure = A740RingFull(Space, A740Time100ns(), g_RingSubmittedFence[ring],
                                    snap.Rptr, HwQueueTag(Prio));
        if (pressure == A740_RING_STALLED) g_HwWedged = TRUE;
        status = pressure == A740_RING_RETRY ? STATUS_RETRY : STATUS_IO_TIMEOUT;
        goto submit_failed;
    }

    volatile ULONG *rva = g_RingVa[ring];
    ULONG n = 0;
#define RW(v) do { rva[(wptr + n++) & KGSL_RING_MASK] = (ULONG)(v); } while (0)
    /* Exact mainline Linux a7xx_submit() (a6xx_gpu.c:499-633):
     * Never toggle CP_SET_PROTECTED_MODE (0x5F) per-submit in BOTH mode on A7xx!
     * HW APRIV (CP_APRIV_CNTL=0x6F / CP_BV_APRIV_CNTL=0x0F) keeps RB privileged and IB1/IB2 protected;
     * toggling 0x5F in BOTH mode raced BV against BR across IB1 boundaries and stalled CP (0x00800005). */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BR);
    if (smmuDw > 0u) {
        for (uint32_t k = 0u; k < smmuDw; k++) {
            RW(smmuPkt[k]);
        }
    }
    if (pseudoDw > 0u) {
        for (uint32_t k = 0u; k < pseudoDw; k++) {
            RW(pseudoPkt[k]);
        }
    }
    if (ibMarker) {
        A740WriteIbMarker((volatile uint32_t *)rva, KGSL_RING_MASK, wptr + n, ibMarker, seq);
        n += A740_IB_MARKER_DWORDS;
    }
    /* Sync BR+BV before entering user IB1 so BV never races BR's CACHE_INVALIDATE/WFI/pseudoReg! */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH);
    if (g_IfpcEnabled) {
        RW(Pm4Type7(0x65u, 1u)); RW(0x00000101u); /* CP_SET_MARKER: IFPC_DISABLE */
    }
    if (g_ActiveRings > 1u) {
        RW(Pm4Type7(0x65u, 1u)); RW(0x0000000Du); /* IB1LIST start */
    }
    for (ULONG i = 0; i < Count; i++) {
        if (IbIsCtxRestore != NULL && IbIsCtxRestore[i] && sameCtx) {
            continue;
        }
        RW(Pm4Type7(0x3Fu, 3u));
        RW((ULONG)IbIova[i]);
        RW((ULONG)(IbIova[i] >> 32));
        RW(IbDwords[i]);
    }
    if (g_ActiveRings > 1u) {
        /* CRITICAL: restore SYNC | BOTH BEFORE IB1LIST_END (0x0E)! If a user IB1
         * exited in BR-only thread mode, BV would skip 0x0E and stay trapped inside
         * IB1LIST_START (0x0D), causing SQE to ignore CP_CONTEXT_SWITCH_YIELD forever! */
        RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH);
        RW(Pm4Type7(0x65u, 1u)); RW(0x0000000Eu); /* IB1LIST end */
    }
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BR);
    if (ibMarker) {
        A740WriteIbMarker((volatile uint32_t *)rva, KGSL_RING_MASK, wptr + n, ibMarker, 0u);
        n += A740_IB_MARKER_DWORDS;
    }
    RW(Pm4Type4(0x0885u, 1u)); RW(seq);
    RW(Pm4Type7(0x46u, 1u)); RW(24u);         /* CCU_INVALIDATE_DEPTH */
    RW(Pm4Type7(0x46u, 1u)); RW(25u);         /* CCU_INVALIDATE_COLOR */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BV);
    RW(Pm4Type7(0x46u, 4u)); RW(0x08000031u);
    RW((ULONG)vaFenceBv); RW((ULONG)(vaFenceBv >> 32)); RW(seq);
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BR);
    RW(Pm4Type7(0x14u, 4u)); RW(0u);
    RW((ULONG)vaFenceBv); RW((ULONG)(vaFenceBv >> 32)); RW(seq);
    RW(Pm4Type7(0x46u, 4u)); RW(0x88000031u);
    RW((ULONG)vaFenceBr); RW((ULONG)(vaFenceBr >> 32)); RW(seq);
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH);
    if (g_IfpcEnabled) {
        RW(Pm4Type7(0x65u, 1u)); RW(0x00000100u); /* IFPC_ENABLE */
    }
    if (g_ActiveRings > 1u) {
        /* CP_CONTEXT_SWITCH_YIELD MUST be the absolute last packet in the ring:
         * emitting CP_SET_MARKER(IFPC_ENABLE) after YIELD leaves SQE parked outside
         * the yield point (causing preempts=0 STOP=1 hangs & RBBM 0x800000 faults). */
        RW(Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u));
        RW(0u); RW(0u); RW(1u); RW(0u);
    }
#undef RW

    NT_ASSERT(n <= need);
    fc.NewWptr = (wptr + n) & KGSL_RING_MASK;
    DsbSy();
    status = HwSynchronizeRuntime(HwSubmitFlushSyncCb, &fc);
    if (!NT_SUCCESS(status)) goto submit_failed;
    if (fc.RetryContext) {
        forceContext = TRUE;
        goto retry_context;
    }
    if (++g_NextFence == 0u) g_NextFence = 1u;
    ULONG submitPid = (ULONG)(ULONG_PTR)PsGetProcessId(PsGetCurrentProcess());
    ULONGLONG submittedDw = n;
    for (ULONG i = 0; i < Count; i++) {
        if (IbIsCtxRestore == NULL || !IbIsCtxRestore[i] || !sameCtx) submittedDw += IbDwords[i];
    }
    HwRecordFenceSubmit(seq, submitPid, (ULONG)min(submittedDw, (ULONGLONG)MAXULONG));
    (void)HwKeepaliveVote(FALSE);
    *Fence = seq;
    BOOLEAN doLog = (seq <= 8u || (seq % 4096u) == 0u);
    ULONG logIrqs = doLog ? HwIrqCount() : 0u;
    ULONGLONG logBusy = doLog ? HwReadGpuBusyCycles() : 0ULL;
    UINT logFState = doLog ? HwCurrentFState() : 0u;
    ULONG logIntSt = doLog ? KgslR32(0x0201u) : 0u;
    ULONG gEn = 0, gP = 0, gA = 0;
    if (doLog) {
        HwReadGicSpiState(A740_GIC_INTID_GPU, &gEn, &gP, &gA);
    }
    USHORT logAsid = (targetAs != NULL) ? targetAs->Asid : g_ActiveAsid;
    static ULONG s_SwitchLog = 0;
    BOOLEAN logSwitch = (smmuDw > 0u && ++s_SwitchLog <= 16u);
    ULONGLONG logTtbr0 = targetAs ? targetAs->L1Pa : 0ULL;
    KeReleaseMutex(&g_HwLock, FALSE);

    if (fc.Ring0Waits.count && g_QpcFrequency > 0) {
        const A740_RING_WAITS *w = &fc.Ring0Waits;
        LogPrint("hw: ring0-wait-us n=%u mean=%llu max=%llu missed120=%u missed60=%u missed30=%u inFlight=%u\n",
                 w->count, w->total * 1000000ULL / (ULONGLONG)g_QpcFrequency / w->count,
                 w->peak * 1000000ULL / (ULONGLONG)g_QpcFrequency,
                 w->over8ms, w->over16ms, w->over33ms, w->inFlight);
    }
    if (fc.IrqStall) {
        LogPrint("hw: pending SPI 300 seq=%u status=%x mask=%x gic=%u/%u/%u samples=%u\n",
                 seq, fc.IrqSample.Status, fc.IrqSample.Mask, fc.IrqSample.Enabled,
                 fc.IrqSample.Pending, fc.IrqSample.Active, fc.IrqStallCount);
#ifdef ADRENO_TARGET_UKE
        LogPrint("hw: KGSL masked rearm seq=%u status=0x%08x\n", seq, fc.IrqRecovery);
#endif
    }
    if (logSwitch) {
        LogPrint("hw: CP_SMMU_TABLE_UPDATE emitted (asid=%u ttbr0=0x%llx dw=%u seq=%u)\n",
                 (ULONG)logAsid, logTtbr0, smmuDw, seq);
    }
    if (doLog) {
        LogPrint("hw: submit seq=%u ring=%u asid=%u hwIrqs=%u arms=%ld preempts=%ld gic300=%u/%u/%u intSt=0x%x busyCycles=%llu fstate=F%u\n",
                 seq, ring, (ULONG)logAsid, logIrqs,
                 InterlockedCompareExchange(&g_FenceIrqArmCount, 0, 0),
                 InterlockedCompareExchange(&g_PreemptCount, 0, 0),
                 gEn, gP, gA, logIntSt, logBusy, logFState);
    }
    return STATUS_SUCCESS;

submit_failed:
    (void)HwKeepaliveVote(FALSE);
    KeReleaseMutex(&g_HwLock, FALSE);
    return status;
}

NTSTATUS HwSubmitPrioEx(ULONG Prio, A740_AS *As, const ULONGLONG *IbIova, const ULONG *IbDwords,
                       const BOOLEAN *IbIsCtxRestore, ULONG Count, PULONG Fence, ULONG QueueTag,
                       A740_RING_WAIT *Space, A740_SUBMIT_TIMING *Timing)
{
    InterlockedIncrement(&g_DcvsSubmits);
    NTSTATUS status = HwSubmitPrioInternal(Prio, As, IbIova, IbDwords, IbIsCtxRestore, Count, Fence, QueueTag, Space, Timing);
    InterlockedDecrement(&g_DcvsSubmits);
    HwDcvsWake();
    return status;
}

NTSTATUS HwSubmitPrio(ULONG Prio, const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence)
{
    A740_RING_WAIT space = {0};
    for (;;) {
        NTSTATUS st = HwSubmitPrioEx(Prio, g_DefaultAs, IbIova, IbDwords, NULL, Count, Fence, 0u, &space, NULL);
        if (st != STATUS_RETRY) return st;
        SleepMs(1u);
    }
}

NTSTATUS HwSubmit(const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence)
{
    return HwSubmitPrio(2u, IbIova, IbDwords, Count, Fence);
}

/* Fine-grained per-AS VA & SMMU page-table operations (take ONLY As->Lock, never g_HwLock!) */
ULONGLONG HwAsVaAlloc(A740_AS *As, SIZE_T Size)
{
    ULONGLONG va;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return 0ULL;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    va = AsVaAllocLocked(target, Size);
    KeReleaseMutex(&target->Lock, FALSE);
    return va;
}

BOOLEAN HwAsVaReserve(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN ok;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return FALSE;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsVaReserveLocked(target, Va, Size);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok;
}

VOID HwAsVaFree(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    AsVaFreeLocked(target, Va, Size);
    KeReleaseMutex(&target->Lock, FALSE);
}

NTSTATUS HwAsMapMdl(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Mdl == NULL || Size == 0) return STATUS_INVALID_PARAMETER;
    if (Coherent) {
        attr = ReadOnly ? K_ATTR_GPU_RO_WB : K_ATTR_GPU_RW_WB;
    } else {
        attr = ReadOnly ? K_ATTR_GPU_RO : K_ATTR_GPU_RW;
    }
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRangeLocked(target, Va, MmGetMdlPfnArray(Mdl), 0ULL, Size / PAGE_SIZE, attr);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

BOOLEAN HwPrrSupported(VOID)
{
    return (g_PrrPagePa != 0ULL) ? TRUE : FALSE;
}

BOOLEAN HwPrrHwActive(VOID)
{
    return g_PrrHwActive;
}

NTSTATUS HwAsMapMdlSubrangeNoFlush(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes,
                                   SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent, PBOOLEAN OutNeedFlush)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    SIZE_T mdlBytes;
    const PFN_NUMBER *pfns;

    if (target == NULL || Mdl == NULL || Size == 0 ||
        (Va & (PAGE_SIZE - 1u)) != 0 || (SrcOffsetBytes & (PAGE_SIZE - 1u)) != 0 ||
        (Size & (PAGE_SIZE - 1u)) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    mdlBytes = MmGetMdlByteCount(Mdl);
    if (SrcOffsetBytes > mdlBytes || Size > mdlBytes - SrcOffsetBytes) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Va < A740_VA_USER_START || Va > HwUserVaEnd() || Size > HwUserVaEnd() - Va) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Coherent) {
        attr = ReadOnly ? K_ATTR_GPU_RO_WB : K_ATTR_GPU_RW_WB;
    } else {
        attr = ReadOnly ? K_ATTR_GPU_RO : K_ATTR_GPU_RW;
    }
    pfns = MmGetMdlPfnArray(Mdl);
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRangeLockedEx(target, Va, pfns + (SrcOffsetBytes >> PAGE_SHIFT), 0ULL,
                            Size >> PAGE_SHIFT, attr, FALSE, OutNeedFlush);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

NTSTATUS HwAsMapMdlSubrange(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes,
                            SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent)
{
    BOOLEAN needFlush = FALSE;
    NTSTATUS st = HwAsMapMdlSubrangeNoFlush(As, Va, Mdl, SrcOffsetBytes, Size, ReadOnly, Coherent, &needFlush);
    if (NT_SUCCESS(st) && needFlush) {
        HwAsFlushTlb(As);
    }
    return st;
}

NTSTATUS HwAsMapNullNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size, PBOOLEAN OutNeedFlush)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;

    if (target == NULL || Size == 0 || g_PrrPagePa == 0ULL ||
        (Va & (PAGE_SIZE - 1u)) != 0 || (Size & (PAGE_SIZE - 1u)) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Va < A740_VA_USER_START || Va > HwUserVaEnd() || Size > HwUserVaEnd() - Va) {
        return STATUS_INVALID_PARAMETER;
    }
    /* When hardware SMMU PRR is active (CB_ACTLR.PRR=1 & PRR_CFG=g_PrrPagePa), map RW so
     * GPU sparse writes silently drop without permission faults while reads return 0 and
     * .rck instructions report non-resident; if PRR HW were inactive, map RO to protect the zero page. */
    attr = g_PrrHwActive ? K_ATTR_GPU_RW_WB : K_ATTR_GPU_RO_WB;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRepeatPageLockedEx(target, Va, g_PrrPagePa, Size >> PAGE_SHIFT, attr, FALSE, OutNeedFlush);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

NTSTATUS HwAsMapNull(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN needFlush = FALSE;
    NTSTATUS st = HwAsMapNullNoFlush(As, Va, Size, &needFlush);
    if (NT_SUCCESS(st) && needFlush) {
        HwAsFlushTlb(As);
    }
    return st;
}

BOOLEAN HwAsUnmapNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN unmapped = FALSE;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Va == 0ULL || Size == 0) return FALSE;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    unmapped = AsUnmapRangeLocked(target, Va, Size / PAGE_SIZE, FALSE);
    KeReleaseMutex(&target->Lock, FALSE);
    return unmapped;
}

VOID HwAsFlushTlb(A740_AS *As)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return;
    Cb0TlbInvalidateAsid(target->Asid);
}

VOID HwAsUnmap(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Va == 0ULL || Size == 0) return;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    (void)AsUnmapRangeLocked(target, Va, Size / PAGE_SIZE, TRUE);
    KeReleaseMutex(&target->Lock, FALSE);
}

ULONGLONG VaAlloc(SIZE_T Size)                  { return HwAsVaAlloc(g_DefaultAs, Size); }
BOOLEAN   VaReserve(ULONGLONG Va, SIZE_T Size)  { return HwAsVaReserve(g_DefaultAs, Va, Size); }
VOID      VaFree(ULONGLONG Va, SIZE_T Size)     { HwAsVaFree(g_DefaultAs, Va, Size); }
NTSTATUS  MmuMap(ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly)
{
    return HwAsMapMdl(g_DefaultAs, Va, Mdl, Size, ReadOnly, TRUE);
}
VOID MmuUnmap(ULONGLONG Va, SIZE_T Size)        { HwAsUnmap(g_DefaultAs, Va, Size); }

/* Lock-free physical page allocators (called OUTSIDE g_BoLock and g_HwLock for fine-grained locking!) */
PMDL TgAllocPhysicalMdl(SIZE_T Size, MEMORY_CACHING_TYPE CacheType)
{
    PHYSICAL_ADDRESS lo, hi, skip;
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pages = Size / PAGE_SIZE;

    /* MUST pass LowAddress == 0 so ntoskrnl MiAllocatePagesForMdl takes its O(1) free/zero-list
     * pop path (~1-3 ms for 24 MiB) instead of linearly scanning/trimming the PFN database
     * (which caused 35-880 ms freezes per texture allocation when LowAddress == 4 GiB).
     * MDSS SMMU Stage-1 uses scattered 4KB pages, so <4 GiB no longer needs to be reserved. */
    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    skip.QuadPart = 0;
    mdl = MmAllocatePagesForMdlEx(lo, hi, skip, Size, CacheType, MM_ALLOCATE_FULLY_REQUIRED);
    if (mdl == NULL) return NULL;

    pfns = MmGetMdlPfnArray(mdl);
    for (SIZE_T i = 0; i < pages; i++) {
        if ((ULONGLONG)pfns[i] >= (1ULL << 24)) {
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return NULL;
        }
    }
    return mdl;
}

PMDL TgAllocScatteredWcMdl(SIZE_T Size)
{
    if (Size == 0 || (Size & (PAGE_SIZE - 1u)) != 0 || Size > (64ULL * 1024ULL * 1024ULL)) {
        return NULL;
    }
    return TgAllocPhysicalMdl(Size, MmWriteCombined);
}

VOID TgFreePhysicalMdl(PMDL Mdl, PVOID KernelVa)
{
    if (Mdl == NULL) return;
    if (KernelVa != NULL) MmUnmapLockedPages(KernelVa, Mdl);
    MmFreePagesFromMdl(Mdl);
    ExFreePool(Mdl);
}

VOID TgContigPoolCleanup(VOID)
{
    /* No static contiguous pool needed when MDSS SMMU Stage-1 scatter IOVA is active (0 bytes overhead!) */
}

PMDL TgAllocContiguousMdl(SIZE_T Size, PVOID *KernelVa)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID kva = NULL;
    PMDL mdl;
    PPFN_NUMBER pfns;

    if (Size == 0 || (Size & (PAGE_SIZE - 1u)) != 0 || Size > (64ULL * 1024ULL * 1024ULL)) {
        return NULL;
    }
    lo.QuadPart = 0x80000000LL;
    hi.QuadPart = 0xFFFFFFFFLL;
    bound.QuadPart = 0;
    kva = MmAllocateContiguousMemorySpecifyCache(Size, lo, hi, bound, MmWriteCombined);
    if (kva == NULL) return NULL;
    mdl = IoAllocateMdl(kva, (ULONG)Size, FALSE, FALSE, NULL);
    if (mdl == NULL) {
        MmFreeContiguousMemorySpecifyCache(kva, Size, MmWriteCombined);
        return NULL;
    }
    MmBuildMdlForNonPagedPool(mdl);
    pfns = MmGetMdlPfnArray(mdl);
    if (pfns == NULL || (((ULONGLONG)pfns[0] << PAGE_SHIFT) + Size) > 0x100000000ULL) {
        IoFreeMdl(mdl);
        MmFreeContiguousMemorySpecifyCache(kva, Size, MmWriteCombined);
        return NULL;
    }
    RtlZeroMemory(kva, Size);
    if (KernelVa != NULL) *KernelVa = kva;
    return mdl;
}

VOID TgFreeContiguousMdl(PMDL Mdl, PVOID KernelVa, SIZE_T Size)
{
    if (Mdl != NULL) IoFreeMdl(Mdl);
    if (KernelVa != NULL) {
        MmFreeContiguousMemorySpecifyCache(KernelVa, Size, MmWriteCombined);
    }
}

PMDL TgAllocPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa)
{
    PMDL mdl = TgAllocPhysicalMdl(Size, MmCached);
    ULONGLONG va;
    if (mdl == NULL) return NULL;
    va = HwAsVaAlloc(g_DefaultAs, Size);
    if (va == 0ULL || !NT_SUCCESS(HwAsMapMdl(g_DefaultAs, va, mdl, Size, (Flags & MSM_BO_GPU_READONLY) != 0, TRUE))) {
        if (va != 0ULL) HwAsVaFree(g_DefaultAs, va, Size);
        TgFreePhysicalMdl(mdl, NULL);
        return NULL;
    }
    *Iova = va;
    *KernelVa = NULL;
    return mdl;
}

VOID TgFreePages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova)
{
    if (Mdl == NULL) return;
    if (Iova != 0ULL) {
        HwAsUnmap(g_DefaultAs, Iova, Size);
        HwAsVaFree(g_DefaultAs, Iova, Size);
    }
    TgFreePhysicalMdl(Mdl, KernelVa);
}

PMDL TgAllocContiguousPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa)
{
    PVOID kva = NULL;
    PMDL mdl = TgAllocContiguousMdl(Size, &kva);
    ULONGLONG va;
    if (mdl == NULL) return NULL;
    va = HwAsVaAlloc(g_DefaultAs, Size);
    if (va == 0ULL || !NT_SUCCESS(HwAsMapMdl(g_DefaultAs, va, mdl, Size, (Flags & MSM_BO_GPU_READONLY) != 0, FALSE))) {
        if (va != 0ULL) HwAsVaFree(g_DefaultAs, va, Size);
        TgFreeContiguousMdl(mdl, kva, Size);
        return NULL;
    }
    *Iova = va;
    *KernelVa = kva;
    return mdl;
}

VOID TgFreeContiguousPages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova)
{
    if (Mdl == NULL) return;
    if (Iova != 0ULL) {
        HwAsUnmap(g_DefaultAs, Iova, Size);
        HwAsVaFree(g_DefaultAs, Iova, Size);
    }
    TgFreeContiguousMdl(Mdl, KernelVa, Size);
}

ULONG HwReadTsens(VOID)
{
    if (!HwEnterRuntime()) return 0u;
    ULONG temperature = 0u;
    volatile UCHAR *tsens = g_Tsens2;
    for (ULONG i = 0; tsens != NULL && i < 25; i++) {
#ifdef ADRENO_TARGET_UKE
        ULONG status = R32(tsens, 0x0A0u + UKE_TSENS_GPU_FIRST_CH * 4u);
#else
        ULONG status = R32(tsens, 0x0A0u + 5u * 4u);
#endif
        if (status != 0xFFFFFFFFU && (status & (1u << 21))) {
            LONG raw = (LONG)(status & 0xFFFu);
            if (raw & 0x800) raw |= ~0xFFF;
            temperature = (ULONG)raw; /* deciCelsius */
            break;
        }
        StallUs(100u);
    }
    HwLeaveRuntime();
    return temperature;
}
