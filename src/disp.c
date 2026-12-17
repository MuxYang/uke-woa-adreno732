/*
 * disp.c - WDDM 2.4 Display & 120 Hz Dual-DSI Scanout Engine for Xiaomi Pad 6S Pro (Adreno 740)
 *
 * Owns VidPN Source 0 / Target 0 (3048x2032 @ 120 Hz Dual-DSI IPS panel via
 * MDP_VIG0+VIG1 zero-copy direct scanout + dual KTZ8866A/B I2C backlight).
 * Supports both Direct Flip (DxgkDdiSetVidPnSourceAddress -> DispScanoutWork) and
 * Blt/Dirty-Rect Present (DxgkDdiPresent -> EngThread Blt/Fill -> DispPresentRects),
 * plus a 120 Hz periodic VSync timer notifying DXGK_INTERRUPT_CRTC_VSYNC.
 */
#include "adreno740.h"
#include "dp.h"
#include "dp_hw_core.h"
#include "disp_flip_sync.h"
#include "disp_rotate.h"
#include "disp_vblank.h"
#include "a740_power_ioctl.h"

#include "disp_mpo.h"

#include "../mdp_scanout.h"
#ifdef ADRENO_TARGET_UKE
#include <ntddvdeo.h>
#define SHENG_FB_PA_DEFAULT   0xE3940000ULL
#define SHENG_FB_WIDTH        3200u
#define SHENG_FB_HEIGHT       2136u
#else
#define SHENG_FB_PA_DEFAULT   0xB8000000ULL
#define SHENG_FB_WIDTH        3048u
#define SHENG_FB_HEIGHT       2032u
#endif
#define SHENG_FB_PITCH        (SHENG_FB_WIDTH * 4u)

#define SHENG_PA_DISP_CC      0x0AF00000ULL
#define SHENG_SZ_DISP_CC      0x10000u
#define SHENG_CC_CORE_BCR     0x8000u
#define SHENG_CC_MDP_CBCR     0x800Cu
#define SHENG_CC_ESC0_CBCR    0x8038u
#define SHENG_CC_AHB_CBCR     0x80A4u
#define SHENG_CC_CORE_GDSCR   0x9000u
#define SHENG_CC_CFG_GDSCR    0x9004u

#define SHENG_DBV_MIN         0x0008u
#define SHENG_DBV_MAX         0x07FFu

static DXGKRNL_INTERFACE        g_DispDxgk;
static DXGK_DISPLAY_INFORMATION g_PostInfo;
static PVOID                    g_FbVa = NULL;
static PUCHAR                   g_ShadowVa = NULL;
static BOOLEAN                  g_ShadowDirty = TRUE;
static SIZE_T                   g_FbBytes = 0;
static KMUTEX                   g_ScanLock;
static BOOLEAN                  g_ScanLockInit = FALSE;
static KMUTEX                   g_BacklightLock;
static BOOLEAN                  g_BacklightLockInit = FALSE;
static KSPIN_LOCK               g_VsyncLock;
static KSPIN_LOCK               g_DirectFlipLock;
static BOOLEAN                  g_DispStarted = FALSE;
static BOOLEAN                  g_DispCleanupPending;
static volatile LONG            g_DispLowPower = 0;
#ifdef ADRENO_TARGET_UKE
#define DISP_SERVICE_PARAMETERS L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno732\\Parameters"
#else
#define DISP_SERVICE_PARAMETERS L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno740\\Parameters"
#endif
static volatile LONG            g_PanelStretchFill = 0;

ULONG DispGetPanelStretchFill(VOID)
{
    return (ULONG)InterlockedCompareExchange(&g_PanelStretchFill, 0, 0);
}

#ifdef ADRENO_TARGET_UKE
static BOOLEAN g_WideQseedEnabled;
typedef struct {
    BOOLEAN AdapterOff, TargetOff, PathOff, DpOff, DpPathOff, DpRouted, SystemDown, ConsoleOff;
} UKE_DISPLAY_REQUEST;
static struct {
    volatile UCHAR *Dsi[2];
    ULONG Timing[2], Video[2];
    BOOLEAN SleepEnabled, CollapseEnabled;
    KMUTEX PowerLock;
    UKE_DISPLAY_REQUEST Request;
    volatile LONG MmioUsers, MmioBlocked;
    BOOLEAN VideoStopped, OffIssued, SleepIssued, Asleep;
    volatile LONG Off;
    ULONG SleepCount, WakeCount, CollapseCount;
    NTSTATUS LastError;
} g_Panel;

static NTSTATUS UkeApplyPowerLocked(UKE_DISPLAY_REQUEST Request);
static NTSTATUS UkeTransitionLocked(UKE_DISPLAY_REQUEST Request);
static VOID UkeDisplayStats(NTSTATUS Status);
static BOOLEAN DispReadPowerFlag(HANDLE Key, PCWSTR Name, BOOLEAN Default)
{
    UNICODE_STRING value;
    ULONG bytes, buf[8];
    RtlInitUnicodeString(&value, Name);
    if (NT_SUCCESS(ZwQueryValueKey(Key, &value, KeyValuePartialInformation, buf, sizeof(buf), &bytes))) {
        const KEY_VALUE_PARTIAL_INFORMATION *v = (const KEY_VALUE_PARTIAL_INFORMATION *)buf;
        ULONG flag;
        if (v->Type == REG_DWORD && v->DataLength == sizeof(flag)) {
            RtlCopyMemory(&flag, v->Data, sizeof(flag));
            if (flag <= 1u) return flag != 0;
        }
    }
    return Default;
}
#endif

static VOID DispLoadPanelSettings(VOID)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + sizeof(ULONG)];
    ULONG retLen = 0u;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    RtlInitUnicodeString(&keyPath, DISP_SERVICE_PARAMETERS);
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa)) || hKey == NULL) return;
#ifdef ADRENO_TARGET_UKE
    g_Panel.SleepEnabled = DispReadPowerFlag(hKey, L"DispPanelSleep", TRUE);
    g_Panel.CollapseEnabled = DispReadPowerFlag(hKey, L"DispCollapseMdss", FALSE);
    RtlInitUnicodeString(&valName, L"WideQseedEnabled");
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &retLen))) {
        KEY_VALUE_PARTIAL_INFORMATION *kv = (KEY_VALUE_PARTIAL_INFORMATION *)buf;
        if (kv->Type == REG_DWORD && kv->DataLength == sizeof(ULONG)) {
            ULONG val;
            RtlCopyMemory(&val, kv->Data, sizeof(val));
            g_WideQseedEnabled = val == 1u;
        }
    }
#endif
    RtlInitUnicodeString(&valName, L"PanelStretchFill");
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &retLen))) {
        KEY_VALUE_PARTIAL_INFORMATION *kv = (KEY_VALUE_PARTIAL_INFORMATION *)buf;
        if (kv->Type == REG_DWORD && kv->DataLength >= sizeof(ULONG)) {
            ULONG val = 0u;
            RtlCopyMemory(&val, kv->Data, sizeof(ULONG));
            InterlockedExchange(&g_PanelStretchFill, val ? 1 : 0);
        }
    }
    ZwClose(hKey);
}

static NTSTATUS DispSavePanelStretchReg(ULONG StretchFill)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    ULONG disp = 0u;
    ULONG val = StretchFill ? 1u : 0u;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    RtlInitUnicodeString(&keyPath, DISP_SERVICE_PARAMETERS);
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateKey(&hKey, KEY_SET_VALUE, &oa, 0u, NULL, REG_OPTION_NON_VOLATILE, &disp);
    if (!NT_SUCCESS(st)) return st;
    RtlInitUnicodeString(&valName, L"PanelStretchFill");
    st = ZwSetValueKey(hKey, &valName, 0u, REG_DWORD, &val, sizeof(val));
    ZwClose(hKey);
    return st;
}
static volatile LONG            g_VsyncEnabled = 0;
static volatile LONG            g_TargetHz = 120;
static volatile LONG            g_BrightnessPct = 73; /* Matches mainline ktz8866.c DEFAULT_BRIGHTNESS=1500/2047 */
static BOOLEAN                  g_LutActive = FALSE;
static BOOLEAN                  g_LastScanRgba = FALSE;
static ULONG                    g_LutR[256];
static ULONG                    g_LutG[256];
static ULONG                    g_LutB[256];
static ULONG                    g_LutRowBuf[4096];
static ULONG                    g_RotTile[32][32];
static volatile LONG            g_ActiveRotation = (LONG)D3DKMDT_VPPR_IDENTITY;
static UINT                     g_HwPanelHz = 0;
static ULONG                    g_ScanCount = 0;
static ULONG                    g_ScanWinCount = 0;
static ULONGLONG                g_ScanUsSum = 0;
static ULONG                    g_ScanUsMax = 0;
static ULONGLONG                g_ScanRowsSum = 0;
static volatile LONG            g_FlipCount = 0;
static A740_ALLOCATION * volatile g_FlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_FlipAddr = {0};
static PHYSICAL_ADDRESS         g_CommittedFlipAddr = {0};
static PHYSICAL_ADDRESS         g_LatchedFlipAddr = {0};
static PEX_TIMER                g_VsyncTimer = NULL;
static PEX_TIMER                g_DpVsyncTimer = NULL;
static volatile LONG            g_DpVsyncEnabled = 0;
static volatile LONGLONG        g_LastVsyncQpc = 0;
static KEVENT                   g_BrightKick;
static KEVENT                   g_BrightStop;
static PKTHREAD                 g_BrightThread = NULL;
static volatile LONG            g_TargetDbv = -1;
static volatile LONG            g_AppliedDbv = -1;
#ifdef ADRENO_TARGET_UKE
static volatile LONG            g_UkeTargetPct = -1;
static volatile LONG            g_UkeAppliedPct = -1;
static volatile LONG            g_UkeSystemPowerDown;
#endif
static volatile LONG            g_ChildRelationsReady = 0;
static volatile LONG            g_DpResyncRequested = 0;
static KEVENT                   g_ScanKickEvent;
static KEVENT                   g_ScanStopEvent;
static PKTHREAD                 g_ScanThread = NULL;
static KEVENT                   g_CloneKickEvent;
static KEVENT                   g_CloneDoneEvent;
static KEVENT                   g_CloneStopEvent;
static PKTHREAD                 g_CloneThread = NULL;
static ULONG                    g_ScaleRowBuf2[4096];
static volatile LONG            g_ScanPending = 0;
static KDPC                     g_ScanDpc;
static volatile UCHAR          *g_MdpVa = NULL;
static volatile UCHAR          *g_DispCcVa = NULL;
#ifdef ADRENO_TARGET_UKE
static volatile UCHAR          *g_VbifRtVa = NULL;
#endif
static volatile UCHAR          *g_AppsSmmuVa = NULL;
static ULONG                    g_MdssSmmuCbOff = 0u;
static ULONG                    g_MdssSmmuSlotCnt = 0u;
static ULONG                    g_MdssSmmuSlots[8];
static ULONG                    g_MdssSmmuOrigS2cr[8];
static BOOLEAN                  g_MdssSmmuAllocatedSmr[8];
static BOOLEAN                  g_MdssSmmuAttempted = FALSE;
static BOOLEAN                  g_MdssSmmuActive = FALSE;
static volatile LONG            g_MdssSmmuStage1 = 0;
static BOOLEAN                  g_MdssNeedResumeSmmu = FALSE;
static volatile BOOLEAN         g_DpNeedResumeResync = FALSE;
static KMUTEX                   g_MdssIovaLock;
static BOOLEAN                  g_MdssIovaLockInit = FALSE;
static ULONGLONG               *g_MdssL1Va = NULL;
static ULONGLONG                g_MdssL1Pa = 0ULL;
static ULONGLONG               *g_MdssL2Va = NULL;
static ULONGLONG                g_MdssL2Pa = 0ULL;

#define MDSS_IOVA_BASE          0x40000000u
#define MDSS_IOVA_SLOTS         64u
#define MDSS_L2_TOTAL_ENTRIES   512u                    /* 512 x 2 MiB L2 entries = 1 GiB aperture 0x40000000..0x7FFFFFFF */
#define MDSS_L2_SHIFT           21u                     /* 2 MiB per L2 entry */
#define MDSS_IOVA_SLOT_BYTES    (32u << MDSS_L2_SHIFT)  /* Max 64 MiB per allocation */
#define MDSS_L2_PER_SLOT        32u                     /* Max 32 x 2 MiB L2 entries per allocation */
#define MDSS_PTE_L1_BLOCK_NC    0x0060000000000641ULL   /* 1 GiB Block: UXN|PXN AF=1 SH=OSH AP=RW MAIR0[0]=0x44(NC) */
#define MDSS_PTE_L3_PAGE_NC     0x0060000000000643ULL   /* 4 KiB Page:  UXN|PXN AF=1 SH=OSH AP=RW MAIR0[0]=0x44(NC) */
#define MDSS_PTE_L3_PAGE_WB     0x0060000000000747ULL   /* 4 KiB Page:  UXN|PXN AF=1 SH=ISH AP=RW MAIR0[1]=0xFF(WB) */
#define MDSS_SMMU_TCR_39B_NC    0x80802019u             /* EPD1=1, TG0=4K, SH0=OSH, ORGN0=NC, IRGN0=NC, T0SZ=25 (39b VA) */
#define MDSS_SMMU_TCR2_36B      0x00038011u             /* SEP=UPSTREAM, AS=16b, PASIZE=36b (64 GiB PA) */
#define MDSS_SMMU_SCTLR_S1      0x00001167u             /* ASIDPNE|HUPCF|CFIE|CFRE|AFE|TRE|M=1 (CFCFG=0 no stall) */

typedef struct _MDSS_IOVA_SLOT {
    BOOLEAN    InUse;
    ULONG      StartL2;
    ULONG      L3Count;
    ULONGLONG *L3Va[MDSS_L2_PER_SLOT];
} MDSS_IOVA_SLOT;

static MDSS_IOVA_SLOT           g_MdssSlots[MDSS_IOVA_SLOTS];
static UCHAR                    g_MdssL2Used[MDSS_L2_TOTAL_ENTRIES];
static ULONG                    g_DirectFlipCount = 0;
static ULONGLONG                g_LastDirectPa = 0;
static BOOLEAN                  g_ZeroCopyHwVerified = FALSE;

#define PA_APPS_SMMU            0x15000000ULL
#define SZ_APPS_SMMU            0x00100000u
static ULONG                    g_LeftSsppOff = DPU_SSPP_VIG0_OFFSET;
static ULONG                    g_RightSsppOff = DPU_SSPP_VIG1_OFFSET;
static ULONG                    g_OrigLeftUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_OrigRightUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_CurLeftUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_CurRightUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_OrigLm0Op = 0u;
static ULONG                    g_OrigLm1Op = (1u << 31);
static BOOLEAN                  g_MpoTopologyVerified = FALSE;
static ULONG                    g_ActiveCtlOff = DPU_CTL0_OFFSET;
static ULONG                    g_ActiveFlushMask = DPU_FLUSH_DUAL_VIG;
static BOOLEAN                  g_RightUsesSrcXy = FALSE;
static BOOLEAN                  g_IntfTimingValid = FALSE;
#ifdef ADRENO_TARGET_UKE
static ULONG                    g_IntfVtotal = 2310u;
#else
static ULONG                    g_IntfVtotal = 2198u;
#endif
static volatile LONG            g_DisplayBlank = 0;
static volatile LONG            g_Tgt0Visible = 1;
static volatile LONG            g_FreezeInFb = 0;
static volatile LONGLONG        g_ModeSwitchUntilQpc = 0;
static volatile LONG            g_DfpsHoldLogCnt = 0;
static ULONG                    g_LastDirectPitch = 0u;
/* The desktop and the stage have the same fixed native pitch and size.
 * Owned by the scanout worker under g_ScanLock until MDSS teardown. */
static struct {
    PMDL Mdl;
    PVOID Va;
    SIZE_T Bytes;
    ULONG Address;
    BOOLEAN Scattered;
    ULONG Flips;
} g_CpuStage;

static BOOLEAN DispIsSampledBlack(A740_ALLOCATION *Al)
{
    PUCHAR src;
    ULONG srcPitch, w, h;
    if (Al == NULL) {
        return TRUE;
    }
    src = AllocPixels(Al);
    if (src == NULL) {
        return FALSE; /* cannot inspect -> do not block */
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    w = g_PostInfo.Width;
    h = g_PostInfo.Height;
    if (Al->Desc.width != 0 && Al->Desc.width < w) w = Al->Desc.width;
    if (Al->Desc.height != 0 && Al->Desc.height < h) h = Al->Desc.height;
    if ((srcPitch / 4u) < w) w = srcPitch / 4u;
    if ((ULONG)(Al->Size / srcPitch) < h) h = (ULONG)(Al->Size / srcPitch);
    if (w < 16u || h < 16u) {
        return FALSE;
    }
    for (ULONG iy = 1u; iy <= 4u; iy++) {
        ULONG y = (h * iy) / 5u;
        const ULONG *row = (const ULONG *)(src + (SIZE_T)y * srcPitch);
        for (ULONG ix = 1u; ix <= 4u; ix++) {
            ULONG x = (w * ix) / 5u;
            if ((row[x] & 0x00FFFFFFu) != 0u) {
                return FALSE;
            }
        }
    }
    return TRUE;
}
static volatile LONG            g_MpoActive = 0;

/* Mainline Linux dpu_hw_intf.c & SM8550 DPU 9.0 / DSI 6G v2.7.0 verified register offsets */
#define DPU_TOP0_INTR_STATUS        0x014u
#define DPU_TOP0_INTF12_UDR_MASK    0x14000000u /* INTF1 bit 26 | INTF2 bit 28 */
#define DPU_INTF_TIMING_EN          0x000u
#define DPU_INTF_HSYNC_CTL          0x008u
#define DPU_INTF_VSYNC_PERIOD_F0    0x00Cu
#define DPU_INTF_VSYNC_PULSE_W_F0   0x014u
#define DPU_INTF_DISPLAY_V_START_F0 0x01Cu
#define DPU_INTF_DISPLAY_V_END_F0   0x024u
#define DPU_INTF_FRAME_LINE_CNT_EN  0x0A8u
#define DPU_INTF_FRAME_COUNT_REG    0x0ACu
#define DPU_INTF_LINE_COUNT_REG     0x0B0u
#define DPU_INTF_PROG_FETCH_START   0x170u
#define DPU_CTL_INTF_FLUSH          0x110u

#define PA_DSI0_BASE                0x0AE94000ULL
#define PA_DSI1_BASE                0x0AE96000ULL
#define SZ_DSI_CTRL                 0x400u
/* SM8550 DSI 6G v2.7.0 (HW_VERSION at 0x000, all other regs shifted +0x4 vs DSIv2) */
#define DSI6G_CTRL                  0x0004u
#define DSI6G_STATUS                0x0008u
#define DSI6G_FIFO_STATUS           0x000Cu
#define DSI6G_VID_TOTAL             0x002Cu
#define DSI6G_CMD_DMA_CTRL          0x003Cu
#define DSI6G_DMA_CMD_LENGTH        0x004Cu
#define DSI6G_TRIG_CTRL             0x0084u
#define DSI6G_CMD_DMA_SW_TRIGGER    0x0090u
#define DSI6G_DMA_SCHEDULE_CTRL     0x0100u
#define DSI6G_DMA_SCHEDULE_CTRL2    0x0104u
#define DSI6G_INT_CTRL              0x0110u
#define DSI6G_TPG_CTRL              0x015Cu
#define DSI6G_TPG_CMD_DMA_INIT_VAL  0x017Cu
#define DSI6G_TPG_DMA_FIFO_STATUS   0x01DCu
#define DSI6G_TIMING_FLUSH          0x01E4u
#define DSI6G_TIMING_DB_MODE        0x01E8u
#define DSI6G_TPG_DMA_FIFO_RESET    0x01ECu

#ifndef ADRENO_TARGET_UKE
static ULONG g_IntfBootHtotal = 752u;
#endif

static BOOLEAN DispHwSetRefreshHz(UINT Hz);
static VOID DispDpScanoutWork(VOID);
static BOOLEAN DispDpPipelineDisable(VOID);
static BOOLEAN DispDpEnsureStaging(UINT W, UINT H);
static BOOLEAN DispDpEnsureCloneBack(UINT W, UINT H);
static VOID DispDpFreeCloneBack(VOID);
static VOID DispDpResetCloneSwapState(VOID);
static BOOLEAN DispPanelCanArmFlush(ULONG Mask);
static BOOLEAN DispMpoPanelReady(VOID);
static VOID DispRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                    BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                    ULONG CtlFlushBefore, BOOLEAN HwCheck);
static BOOLEAN DispDpWaitCloneFlipLatch(VOID);
static BOOLEAN DispDpAcquireFlipForQuiesce(VOID);
static BOOLEAN DispDpFlipStaging(ULONG Slot, UINT Width, PHYSICAL_ADDRESS Address, ULONGLONG PresentId);
static VOID DispDpFreeStaging(VOID);
static BOOLEAN DispDpPipelineEnable(const A740_DP_TIMING *Timing);
static VOID DispDpMakeMdpIo(A740_DP_HW_IO *io);
static volatile LONG            g_MpoPlaneCount = 0;
static volatile ULONG           g_MpoLayerIds[4] = { 0, 1, 2, 3 };
static volatile LONG64          g_MpoPendingPresentId = 0;
static volatile LONG64          g_MpoCommittedPresentId = 0;
static volatile LONG64          g_MpoLatchedPresentId = 0;
static volatile LONG            g_MpoSeqGen = 0;
static volatile LONG            g_MpoFlushPendingSeq = 0;
static volatile LONG            g_MpoFlushFrameCount = 0;
static volatile LONG            g_MpoFlushNeedsHwCheck = 0;

/* Target 0 Hardware MPO3 + Independent Flip per-layer state (0..3, lock-free DIRQL-safe) */
typedef struct _A740_MPO_LAYER_STATE {
    BOOLEAN          Enabled;
    BOOLEAN          Touched;
    A740_ALLOCATION *Alloc;
    PHYSICAL_ADDRESS SegAddr;
    ULONGLONG        PresentId;
    RECT             SrcRect;
    RECT             DstRect;
    RECT             ClipRect;
    BOOLEAN          HasClipRect;
    ULONG            Rotation;
    ULONG            AlphaBlend;
    ULONG            FlipFlags;
    ULONG            ColorSpace;
    ULONG            InputFlags;
} A740_MPO_LAYER_STATE;

/* g_ScanLock protects allocation lifetimes across this passive pass. A
 * partial Independent Flip can change the overlay without changing the
 * selected bottom plane, so validate the entire generation. */
typedef struct _A740_PANEL_FLIP {
    A740_MPO_LAYER_STATE Layers[DPU9_MPO_MAX_PLANES];
    LONG Seq;
    BOOLEAN Mpo;
    ULONG Count;
    ULONG Layer;
    A740_ALLOCATION *Alloc;
    PHYSICAL_ADDRESS Addr;
    ULONGLONG PresentId;
} A740_PANEL_FLIP;

typedef struct _A740_MPO_LAYER_LATCH {
    volatile LONG    Active;
    volatile LONG64  CommittedPresentId;
    volatile LONG64  LatchedPresentId;
    volatile LONG    FlushPendingSeq;
    volatile LONG    FlushFrameCount;
    volatile LONG    FlushMask;
    volatile LONG    NeedsHwCheck;
    volatile LONG    MissedVblanks;
} A740_MPO_LAYER_LATCH;

static A740_MPO_LAYER_STATE     g_MpoLayers[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoLayerSeq = 0;      /* Seqlock: odd=writer active, even=stable */
static volatile LONG            g_MpoLastCommittedSeq = 0; /* Last g_MpoLayerSeq committed to DPU9 HW */
static A740_MPO_LAYER_LATCH     g_MpoLayerLatch[DPU9_MPO_MAX_PLANES];
static A740_BO * volatile       g_MpoActiveScanBo[DPU9_MPO_MAX_PLANES];  /* BO currently scanned out by DPU9 */
static A740_BO * volatile       g_MpoPendingScanBo[DPU9_MPO_MAX_PLANES]; /* BO armed in CTL_FLUSH awaiting VBlank */
static volatile LONG            g_MpoActiveScanOwnerAsid[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoPendingScanOwnerAsid[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoScanReleased = 0;
static volatile LONG            g_MpoScanWaitHits = 0;
static volatile LONG            g_MpoScanWaiters = 0;
static volatile LONG            g_MpoScanWaitSkipped = 0;
static volatile LONG            g_MpoScanWaitTimeouts = 0;
/* The scanout worker owns the wait. VBlank can wake it or request a
 * fresh snapshot by sequence, never by retaining a BO pointer. */
static struct {
    volatile LONG RetrySeq;
    LONG StageRetrySeq; /* g_ScanLock: one deferred attempt per CPU copy */
    LONG DroppedSeq;    /* g_DirectFlipLock: ID-only retirement, never a hardware commit */
    volatile LONG BusyWaits;
    volatile LONG ConflictWaits;
    volatile LONG LateLineWaits;
    volatile LONG DelayedLatches;
    KEVENT Event;
    BOOLEAN Initialized;
    PEX_TIMER Timer;
} g_MpoFlush;
static KEVENT                   g_MpoScanReleaseEvt;
static BOOLEAN                  g_MpoScanReleaseEvtInit = FALSE;
static PEX_TIMER                g_MpoScanWaitTimer = NULL;
static A740_MPO_FRAME_PLAN      g_ActiveMpoPlan;        /* Guarded by g_DirectFlipLock */
static A740_MPO_LUT_CACHE       g_QseedLutCache = {{ A740_MPO_LUT_COLD, A740_MPO_LUT_COLD }};
static volatile LONG            g_QseedResetPending = 0;
static ULONG                    g_MpoHwCommitCount = 0u;
static ULONG                    g_MpoFastIflipCount = 0u;
static ULONG                    g_MpoMultiPlaneCommitCount = 0u;
static BOOLEAN                  DispIsTarget0CloneMode(VOID);
static BOOLEAN                  DispIsTarget0ScaledMode(VOID);
static BOOLEAN                  DispTryQseed4ScaledScanout(A740_ALLOCATION *Al, ULONG SrcPitch, ULONG SrcW, ULONG SrcH,
                                                           const A740_PANEL_FLIP *Flip);
static BOOLEAN                  DispTryImmediateMpoCommit(LONG SnapSeq);
static BOOLEAN                  DispMpoSnapshotLayers(A740_MPO_LAYER_STATE Out[DPU9_MPO_MAX_PLANES], LONG *OutSeq);
static BOOLEAN                  DispCommitMpoSnapshotPassive(const A740_PANEL_FLIP *Flip, ULONG *OutWaitFence);

/* Active VidPN topology mapping: which VidPnSourceId drives each VidPnTargetId (-1 = inactive) */
static volatile LONG            g_Tgt0SrcId = 0;
static volatile LONG            g_Tgt1SrcId = -1;
static volatile LONG            g_SrcWidth[2] = { SHENG_FB_WIDTH, 0 };
static volatile LONG            g_SrcHeight[2] = { SHENG_FB_HEIGHT, 0 };
static volatile LONG            g_PostCommitDiag = 0;
static ULONG                    g_ScaleRowBuf[4096];
static ULONG                    g_ScaleSrcRowBuf[4096];
static ULONG                    g_ScaleSrcRowBufB[4096];
static ULONG                    g_ScaleXMap[4096];
static ULONG                    g_ScaleXMapDp[4096];
static ULONG                    g_ScaleBilinX0[4096];
static USHORT                   g_ScaleBilinWx[4096];
static ULONG                    g_CloneShadowW = 0u;
static ULONG                    g_CloneShadowH = 0u;
static BOOLEAN                  g_CloneLastLut = FALSE;
static ULONGLONG                g_CloneUsSum = 0ULL;
static ULONG                    g_CloneUsCount = 0u;
static ULONG                    g_DpCurUnpack = DPU9_UNPACK_BGRX;
static ULONG                    g_DpZeroCopyCount = 0u;

/* Independent Target 1 state (External DP on DPU 9.0 VIG2[+VIG3]->LM2[+LM3]->PP2[+PP3]->[MERGE3D_1]->INTF_0->CTL_2) */
static A740_ALLOCATION * volatile g_DpFlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_DpFlipAddr = { 0 };
static PHYSICAL_ADDRESS         g_DpCommittedAddr = { 0 };
static PHYSICAL_ADDRESS         g_DpLatchedAddr = { 0 };
static volatile LONG            g_DpActive = 0;
static volatile LONG            g_DpActiveDualLm = 0;
static volatile LONG            g_DpVisible = 1;
static volatile LONG            g_VsyncEnabledSrc[2] = { 0, 0 };
static volatile LONG            g_DpScanPending = 0;
static volatile LONG            g_DpMpoActive = 0;
static volatile LONG            g_DpMpoPlaneCount = 0;
static volatile LONG            g_DpMpoFlipCount = 0;
static volatile ULONGLONG       g_DpMpoPresentIds[4] = { 0, 0, 0, 0 };
static volatile ULONG           g_DpMpoLayerIds[4] = { 0, 1, 2, 3 };
static volatile LONG64          g_DpMpoPendingPresentId = 0;
static volatile LONG64          g_DpMpoCommittedPresentId = 0;
static volatile LONG64          g_DpMpoLatchedPresentId = 0;
static volatile LONG            g_DpMpoSeqGen = 0;
static volatile LONG            g_DpMpoFlushPendingSeq = 0;
static volatile LONG            g_DpMpoPendingTicks = 0;
static volatile LONG            g_DpMpoFlushFrameCount = 0;
static volatile LONG            g_DpMpoFlushNeedsHwCheck = 0;
static A740_BO * volatile       g_DpActiveScanBo = NULL;  /* BO currently scanned out by DPU9 VIG2/VIG3 (DP) */
static A740_BO * volatile       g_DpPendingScanBo = NULL; /* BO armed in CTL2_FLUSH awaiting DP INTF_0 VBlank */
static volatile LONG            g_DpActiveScanOwnerAsid = 0;
static volatile LONG            g_DpPendingScanOwnerAsid = 0;
static ULONG                    g_DpScanCount = 0;
static volatile LONG            g_DpDirectFlipBusy = 0;
static A740_DP_TIMING           g_DpCommitTiming;
static PMDL                     g_DpStagingMdl = NULL;
static PVOID                    g_DpStagingVa = NULL;
static ULONGLONG                g_DpStagingPa = 0ULL;
static SIZE_T                   g_DpStagingBytes = 0u;
static ULONG                    g_DpStagingPitch = 0u;
static BOOLEAN                  g_DpStagingScattered = FALSE;
/* Second DP staging buffer allocated lazily in Clone/scaled staging mode for tear-free
 * VSync-latched double-buffered ping-pong flips on DPU9 INTF_0 (0 B overhead otherwise). */
static PMDL                     g_DpCloneBackMdl = NULL;
static PVOID                    g_DpCloneBackVa = NULL;
static ULONGLONG                g_DpCloneBackPa = 0ULL;
static SIZE_T                   g_DpCloneBackBytes = 0u;
static ULONG                    g_DpCloneBackPitch = 0u;
static BOOLEAN                  g_DpCloneBackScattered = FALSE;
static ULONG                    g_DpCloneFrontIdx = 0u;
static BOOLEAN                  g_DpCloneSlotValid[2] = { FALSE, FALSE };
static volatile LONG           g_DpCloneFlipPending = 0;
static KEVENT                   g_DpCloneLatchEvent;
static volatile LONG           g_DpCloneRetry;
static ULONG                    g_DpCloneWaitFailures; /* g_ScanLock */
static ULONG                    g_DpCloneFlipFrame = 0u;
static ULONG                    g_DpClonePrevDirty[128]; /* 4096-row dirty bitmask from previous Clone frame */
static ULONGLONG                g_DpLastDirectPa = 0ULL;
static ULONG                    g_DpLastScaledSrcW = 0u;
static ULONG                    g_DpLastScaledSrcH = 0u;
static ULONG                    g_Tgt0LastScaledSrcW = 0u;
static ULONG                    g_Tgt0LastScaledSrcH = 0u;

static VOID DispExitLowPower(VOID);
#ifndef ADRENO_TARGET_UKE
static VOID DispEnterLowPower(VOID);
#endif

/* Mainline Linux ktz8866.c BACKLIGHT_SCALE_LINEAR mapping (100..2047):
 * Xiaomi Pad 6S Pro ABL already configures dual KTZ8866A/B in hardware exponential mode
 * (BL_CFG1 bit 3 BLED_MAP=0), so 11-bit DBV is perceptually linear — passing linear
 * 100..2047 prevents double-exponential collapse across the left half of the slider
 * (0% = 100 dim-readable, 50% = 1074, boot default 73% = 1521 ~ DEFAULT_BRIGHTNESS 1500, 100% = 2047). */
#ifndef ADRENO_TARGET_UKE
static const USHORT g_PctToDbv[101] = {
     100u,  119u,  139u,  158u,  178u,  197u,  217u,  236u,  256u,  275u,
     295u,  314u,  334u,  353u,  373u,  392u,  412u,  431u,  450u,  470u,
     489u,  509u,  528u,  548u,  567u,  587u,  606u,  626u,  645u,  665u,
     684u,  704u,  723u,  743u,  762u,  781u,  801u,  820u,  840u,  859u,
     879u,  898u,  918u,  937u,  957u,  976u,  996u, 1015u, 1035u, 1054u,
    1074u, 1093u, 1112u, 1132u, 1151u, 1171u, 1190u, 1210u, 1229u, 1249u,
    1268u, 1288u, 1307u, 1327u, 1346u, 1366u, 1385u, 1405u, 1424u, 1443u,
    1463u, 1482u, 1502u, 1521u, 1541u, 1560u, 1580u, 1599u, 1619u, 1638u,
    1658u, 1677u, 1697u, 1716u, 1736u, 1755u, 1774u, 1794u, 1813u, 1833u,
    1852u, 1872u, 1891u, 1911u, 1930u, 1950u, 1969u, 1989u, 2008u, 2028u,
    2047u
};
#endif

static __inline ULONG DispReadReg(volatile UCHAR *Base, ULONG Off)
{
    ULONG v;
    __dmb(_ARM64_BARRIER_SY);
    v = *(volatile ULONG *)(Base + Off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline VOID DispWriteReg(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
    __dmb(_ARM64_BARRIER_SY);
    *(volatile ULONG *)(Base + Off) = Val;
    __dmb(_ARM64_BARRIER_SY);
}

/* Scanline reads and software VBlank callbacks can run outside g_ScanLock
 * at elevated IRQL. Close admission before draining these short accesses.
 * The normal (retained MDSS) path needs no interlocked operations. */
static __inline ULONG MmioR32(volatile UCHAR *Base, ULONG Off)
{
#ifdef ADRENO_TARGET_UKE
    if (g_Panel.CollapseEnabled && Base == g_MdpVa) {
        InterlockedIncrement(&g_Panel.MmioUsers);
        ULONG v = g_Panel.MmioBlocked ? MAXULONG : DispReadReg(Base, Off);
        InterlockedDecrement(&g_Panel.MmioUsers);
        return v;
    }
#endif
    return DispReadReg(Base, Off);
}

static __inline VOID MmioW32(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
#ifdef ADRENO_TARGET_UKE
    if (g_Panel.CollapseEnabled && Base == g_MdpVa) {
        InterlockedIncrement(&g_Panel.MmioUsers);
        if (!g_Panel.MmioBlocked) DispWriteReg(Base, Off, Val);
        InterlockedDecrement(&g_Panel.MmioUsers);
        return;
    }
#endif
    DispWriteReg(Base, Off, Val);
}

static BOOLEAN IsG116GateOpen(volatile UCHAR *Cc, BOOLEAN RequireEsc0)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    if ((coreBcr & 1u) != 0u ||
        (mdpCbcr & 0x80000001u) != 1u ||
        (ahbCbcr & 0x80000001u) != 1u ||
        (gdscr & 0x80000007u) != 0x80000000u ||
        (cfgGdscr & 0x00018000u) != 0x00010000u) {
        LogPrint("disp: G116Gate CLOSED (bcr=%08x mdp=%08x ahb=%08x gdsc=%08x cfg=%08x)\n",
                 coreBcr, mdpCbcr, ahbCbcr, gdscr, cfgGdscr);
        return FALSE;
    }
    if (RequireEsc0) {
        ULONG escCbcr = MmioR32(Cc, SHENG_CC_ESC0_CBCR);
        if ((escCbcr & 0x80000001u) != 1u) {
            LogPrint("disp: ESC0 gate CLOSED (esc0=%08x)\n", escCbcr);
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN IsG116GateOpenQuiet(volatile UCHAR *Cc)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    return ((coreBcr & 1u) == 0u &&
            (mdpCbcr & 0x80000001u) == 1u &&
            (ahbCbcr & 0x80000001u) == 1u &&
            (gdscr & 0x80000007u) == 0x80000000u &&
            (cfgGdscr & 0x00018000u) == 0x00010000u) ? TRUE : FALSE;
}

static uint32_t DispMpoMmioRd32(void *ctx, uint32_t mdp_off)
{
    volatile UCHAR *mdp = (volatile UCHAR *)ctx;
    return (mdp != NULL) ? (uint32_t)MmioR32(mdp, mdp_off) : 0u;
}

static void DispMpoMmioWr32(void *ctx, uint32_t mdp_off, uint32_t val)
{
    volatile UCHAR *mdp = (volatile UCHAR *)ctx;
    if (mdp != NULL) {
        MmioW32(mdp, mdp_off, val);
    }
}

static VOID DispMpoMakeHwIo(A740_MPO_HW_IO *io)
{
    io->ctx  = (void *)g_MdpVa;
    io->rd32 = DispMpoMmioRd32;
    io->wr32 = DispMpoMmioWr32;
    io->lut_cache = &g_QseedLutCache;
}

/* Called under g_DirectFlipLock or during start/stop with flips quiesced. */
static VOID DispMpoResetPlanLocked(VOID)
{
    RtlZeroMemory(&g_ActiveMpoPlan, sizeof(g_ActiveMpoPlan));
    a740_mpo_invalidate_hw(&g_QseedLutCache, NULL);
}

static VOID DispMpoApplyResetLocked(VOID)
{
    if (g_QseedResetPending && InterlockedExchange(&g_QseedResetPending, 0)) {
        /* Keep the old SSPP mask for teardown and legacy splash restores. */
        a740_mpo_invalidate_hw(&g_QseedLutCache, &g_ActiveMpoPlan);
        InterlockedExchange(&g_MpoLastCommittedSeq, 0);
    }
}

/* Committers can run at PASSIVE_LEVEL or in a synchronized interrupt.
 * Never leave a preemptible thread owning a lock used for scanout teardown.
 * A higher-IRQL caller must defer instead of waiting for the interrupted owner. */
static BOOLEAN DispTryLockPanel(KIRQL *PreviousIrql)
{
    KIRQL irql = KeGetCurrentIrql();
    if (irql < DISPATCH_LEVEL) KeRaiseIrql(DISPATCH_LEVEL, &irql);
    if (KeTryToAcquireSpinLockAtDpcLevel(&g_DirectFlipLock)) {
        *PreviousIrql = irql;
        return TRUE;
    }
    if (irql < DISPATCH_LEVEL) KeLowerIrql(irql);
    return FALSE;
}

static VOID DispUnlockPanel(KIRQL PreviousIrql)
{
    KeReleaseSpinLockFromDpcLevel(&g_DirectFlipLock);
    if (PreviousIrql < DISPATCH_LEVEL) KeLowerIrql(PreviousIrql);
}

/* Power callbacks must never spin against an interrupted flip. If busy,
 * the next flip consumes the reset before predicting its CTL flush. */
static VOID DispInvalidateQseed(VOID)
{
    InterlockedExchange(&g_QseedResetPending, 1);
    KIRQL flipIrql;
    if (DispTryLockPanel(&flipIrql)) {
        DispMpoApplyResetLocked();
        DispUnlockPanel(flipIrql);
    }
}

/* Protected by the corresponding direct flip lock. Passive staging
 * changes also hold g_ScanLock. Keep DMA state across legacy/MPO switches,
 * visibility toggles and PresentId-only acknowledgements. */
static A740_SCAN_SLOT g_PanelScan[DPU9_MPO_MAX_PLANES], g_DpScan;


/* Only after loss of the hardware context or with scanout quiesced.
 * Discard both V1 and V2 ownership together. Keep the requested layers
 * and their PresentIds available for a real D0 replay. */
static VOID DispResetPanelOwnershipLocked(VOID)
{
    RtlZeroMemory(g_PanelScan, sizeof(g_PanelScan));
    InterlockedExchange(&g_MpoLastCommittedSeq, 0);
    InterlockedExchange(&g_MpoFlushPendingSeq, 0);
    InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
    g_MpoFlush.StageRetrySeq = 0;
    g_MpoFlush.DroppedSeq = 0;
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        InterlockedExchange(&g_MpoLayerLatch[l].FlushPendingSeq, 0);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
        InterlockedExchange(&g_MpoActiveScanOwnerAsid[l], 0);
        InterlockedExchange(&g_MpoPendingScanOwnerAsid[l], 0);
    }
}

static VOID DispNoteTarget(A740_ALLOCATION *Al)
{
    if (Al && Al->Bo) InterlockedExchange(&Al->Bo->DisplaySeen, 1);
}

/* A physical flip or synchronous staging copy resolves the redirected
 * path ambiguity. Any actual compositor fence remains independently live. */
static VOID DispNoteConsumer(A740_BO *Bo)
{
    if (Bo) InterlockedExchange(&Bo->PresentedDwmSubmitSeq, 0);
}

static VOID DispArmPrimary(A740_BO *Bo, ULONG Layer, ULONG Before, ULONG Written)
{
    DispNoteConsumer(Bo);
    if (Bo && Bo->IsCompositorBo && Written && !g_MpoActive) MsmNotifyCompositorFlip();
    for (ULONG l = 0; l < DPU9_MPO_MAX_PLANES; ++l)
        a740_scan_arm(&g_PanelScan[l], (l == Layer && Bo) ? Bo->ScanId : 0, Before, Written);
}

static VOID DispMpoRecordLayerCommit(ULONG LayerIdx, ULONGLONG PresentId, A740_BO *NewBo,
                                     BOOLEAN HwChanged, ULONG FrameBeforeFlush, ULONG FrameAfterFlush,
                                     ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck);

static BOOLEAN DispPanelFlipCurrent(const A740_PANEL_FLIP *Flip)
{
    if (Flip->Seq != InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) ||
        Flip->Mpo != (g_MpoActive != 0)) return FALSE;
    if (Flip->Mpo) return TRUE;
    return g_FlipAlloc == Flip->Alloc && g_FlipAddr.QuadPart == Flip->Addr.QuadPart &&
           (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0) == Flip->PresentId;
}

/* A single hardware source can complete several WDDM layers. Only the
 * actually fetched BO owns a slot. A CPU copy retires every previous BO
 * on the same flush, including disabled layers with a final PresentId. */
static VOID DispTrackPanelFlipLocked(const A740_PANEL_FLIP *Flip, A740_BO *Bo,
                                     ULONG FrameBefore, ULONG CtlBefore, ULONG Mask)
{
    ULONG layer = Flip ? Flip->Layer : 0u;
    ULONG frame = Mask && g_IntfTimingValid
                ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG) : FrameBefore;
    DispArmPrimary(Bo, layer, CtlBefore, Mask);
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        BOOLEAN touched = Flip && Flip->Mpo && Flip->Layers[l].Touched;
        if (touched || (Mask && (l == layer || g_MpoActiveScanBo[l] || g_MpoPendingScanBo[l]))) {
            ULONGLONG id = touched ? Flip->Layers[l].PresentId :
                (ULONGLONG)InterlockedCompareExchange64(&g_MpoLayerLatch[l].CommittedPresentId, 0, 0);
            DispMpoRecordLayerCommit(l, id, l == layer ? Bo : NULL, Mask != 0u,
                                     FrameBefore, frame, CtlBefore, Mask, g_IntfTimingValid);
        }
    }
    if (Flip) {
        DispRecordCommittedFlip(Flip->Addr, Flip->PresentId, Mask != 0u, frame, CtlBefore, g_IntfTimingValid);
        if (Flip->Mpo) {
            InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
            InterlockedExchange(&g_MpoLastCommittedSeq, Flip->Seq);
        }
    }
}

static BOOLEAN DispMpoNeedsSinglePlaneReconfig(ULONG Layer)
{
    DispMpoApplyResetLocked();
    if (!g_ActiveMpoPlan.valid) {
        return FALSE;
    }
    if (g_ActiveMpoPlan.needs_reprogram || g_ActiveMpoPlan.stage_count != 1u ||
        g_ActiveMpoPlan.layer_visible_mask != (1u << Layer) || g_ActiveMpoPlan.pipes[0].alpha_en ||
        g_ActiveMpoPlan.fetch_pipe_active != ((1u << 16) | (1u << 17)) ||
        g_ActiveMpoPlan.pipe_count != 2u) {
        return TRUE;
    }
    /* A 1:1 cropped or centered plane can have its scaler disabled.
     * Restore full geometry before taking the address-only path. */
    ULONG half = (g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH) / 2u;
    ULONG height = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    for (ULONG i = 0; i < 2; ++i) {
        const A740_MPO_HW_PIPE *p = &g_ActiveMpoPlan.pipes[i];
        if (p->out_x != i * half || p->out_y || p->out_w != half || p->out_h != height ||
            p->src_y || p->src_x != (g_RightUsesSrcXy ? i * half : 0u)) return TRUE;
    }
    if (g_ActiveMpoPlan.pipes[0].pipe_id != A740_PIPE_VIG0 ||
        g_ActiveMpoPlan.pipes[1].pipe_id != A740_PIPE_VIG1 ||
        g_ActiveMpoPlan.pipes[0].is_yuv || g_ActiveMpoPlan.pipes[1].is_yuv ||
        g_ActiveMpoPlan.pipes[0].scaler_en || g_ActiveMpoPlan.pipes[1].scaler_en) {
        return TRUE;
    }
    return FALSE;
}

/* Must be called with g_DirectFlipLock held (or at HIGH_LEVEL in BugCheck).
 * Atomically restores Target 0 to single-plane full-screen VIG0+VIG1 and unstages DMA0..5. */
static ULONG DispMpoRestoreSinglePlaneLocked(ULONG FbPa, ULONG Pitch, ULONG Format, ULONG Layer)
{
    ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    if (g_MdpVa == NULL) {
        return 0u;
    }
    /* A splash or legacy flip replaces the MPO hardware configuration.
     * Replaying the same desktop snapshot on D0 must program it again. */
    InterlockedExchange(&g_MpoLastCommittedSeq, 0);
    InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
    if (g_ActiveMpoPlan.valid) {
        A740_MPO_FRAME_PLAN spPlan;
        A740_MPO_HW_IO io;
        DispMpoMakeHwIo(&io);
        a740_mpo_build_single_plane_plan(panelW, panelH, Format, Pitch, FbPa,
                                         g_RightUsesSrcXy ? 1u : 0u, Layer, &spPlan);
        A740_MPO_COMMIT_RESULT result;
        a740_mpo_commit_plan(&io, &spPlan, &g_ActiveMpoPlan, g_OrigLm0Op, g_OrigLm1Op, &result);
        /* Keep the exact register image, independently of snapshot replay. */
        g_ActiveMpoPlan = spPlan;
        g_CurLeftUnpack = spPlan.pipes[0].src_unpack;
        g_CurRightUnpack = spPlan.pipes[1].src_unpack;
        return result.flush_written;
    }
    {
        ULONG rightPa = g_RightUsesSrcXy ? FbPa : (FbPa + mdp_compute_dual_dsi_right_offset(panelW, 4u));
        ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Format, g_OrigLeftUnpack);
        ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Format, g_OrigRightUnpack);
        if (g_CurLeftUnpack != wantLeftUnpack || g_CurRightUnpack != wantRightUnpack) {
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantLeftUnpack);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantRightUnpack);
            g_CurLeftUnpack = wantLeftUnpack;
            g_CurRightUnpack = wantRightUnpack;
        }
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, FbPa);
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, Pitch);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, rightPa);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, Pitch);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
        DispMpoResetPlanLocked();
        return g_ActiveFlushMask;
    }
}

static ULONG DispDirectFlushMaskLocked(VOID)
{
    DispMpoApplyResetLocked();
    ULONG mask = g_ActiveFlushMask;
    if (g_ActiveMpoPlan.valid) {
        mask |= g_ActiveMpoPlan.sspp_flush_mask | DPU9_MPO_FLUSH_CTL |
                DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1;
    }
    return mask;
}

static ULONG DispReadTop0UdrStatus(VOID)
{
    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return 0u;
    }
    return MmioR32(g_MdpVa, DPU_TOP0_INTR_STATUS) & DPU_TOP0_INTF12_UDR_MASK;
}

BOOLEAN DispMdssSmmuStage1Active(VOID);
static ULONG DispMdssMapMdl(PMDL Mdl, SIZE_T Size, BOOLEAN Coherent);
VOID DispMdssUnmapIova(ULONG Iova);

static VOID DispCpuStageFree(VOID)
{
    /* Called after restoring the splash framebuffer and dropping the MDSS
     * page tables. The current stage-1 flag no longer describes this MDL. */
    if (g_CpuStage.Mdl != NULL) {
        if (g_CpuStage.Scattered) {
            TgFreePhysicalMdl(g_CpuStage.Mdl, g_CpuStage.Va);
        } else {
            TgFreeContiguousMdl(g_CpuStage.Mdl, g_CpuStage.Va, g_CpuStage.Bytes);
        }
    }
    RtlZeroMemory(&g_CpuStage, sizeof(g_CpuStage));
}

static BOOLEAN DispCpuStageEnsure(SIZE_T Bytes)
{
    SIZE_T alignedBytes = ROUND_TO_PAGES(Bytes);
    if (!alignedBytes || !g_MdssSmmuActive || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    /* g_FbBytes is fixed from start to stop. Only try once per address
     * space, so low contiguous memory cannot stall every software frame. */
    if (g_CpuStage.Bytes) {
        NT_ASSERT(g_CpuStage.Bytes == alignedBytes);
        return g_CpuStage.Mdl != NULL && g_CpuStage.Bytes == alignedBytes;
    }
    g_CpuStage.Bytes = alignedBytes;
    PMDL mdl;
    PVOID va = NULL;
    ULONG address;
    BOOLEAN scatter = DispMdssSmmuStage1Active();
    if (scatter) {
        mdl = TgAllocScatteredWcMdl(alignedBytes);
        if (!mdl) return FALSE;
        va = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                           NormalPagePriority | MdlMappingNoExecute);
        address = va ? DispMdssMapMdl(mdl, alignedBytes, FALSE) : 0u;
        if (!address) {
            TgFreePhysicalMdl(mdl, va);
            return FALSE;
        }
        RtlZeroMemory(va, alignedBytes);
    } else {
        /* uke normally inherits ABL CB2 in identity mode. The contiguous
         * allocator zeroes the WC mapping and checks the entire 32-bit span. */
        mdl = TgAllocContiguousMdl(alignedBytes, &va);
        if (!mdl) return FALSE;
        address = (ULONG)((ULONGLONG)MmGetMdlPfnArray(mdl)[0] << PAGE_SHIFT);
    }
    KeMemoryBarrier();
    g_CpuStage.Mdl = mdl;
    g_CpuStage.Va = va;
    g_CpuStage.Address = address;
    g_CpuStage.Scattered = scatter;
    LogPrint("disp: tear-free CPU staging buffer mapped (%llu KB address=0x%x stage1=%u)\n",
             (ULONGLONG)alignedBytes / 1024ULL, address, (ULONG)scatter);
    return TRUE;
}

/* g_ScanLock serializes passive users of the panel event. An interrupt or
 * a newer flip wakes the worker. A bounded recheck also covers notification
 * disable, where CTL_FLUSH can still clear without an OS VBlank request. */
static BOOLEAN DispWaitPanelEventUntil(ULONGLONG Deadline)
{
    ULONGLONG now = A740Time100ns();
    if (now >= Deadline) return FALSE;
    LARGE_INTEGER timeout;
    timeout.QuadPart = -(LONGLONG)min(Deadline - now, 20000ULL);
    if (g_MpoFlush.Initialized) {
        (void)KeWaitForSingleObject(&g_MpoFlush.Event, Executive, KernelMode, FALSE, &timeout);
    } else {
        /* Stop drains the scanout thread and timers before unmapping MDSS. */
        (void)KeDelayExecutionThread(KernelMode, FALSE, &timeout);
    }
    return TRUE;
}

static ULONGLONG DispPanelLatchBudget(VOID)
{
    return a740_panel_latch_budget((ULONG)InterlockedCompareExchange(&g_TargetHz, 0, 0));
}

static BOOLEAN DispWaitPanelFlushPassive(ULONG Mask)
{
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    const ULONGLONG deadline = A740Time100ns() + DispPanelLatchBudget();
    for (;;) {
        if (g_MpoFlush.Initialized) KeClearEvent(&g_MpoFlush.Event);
        if (!g_MdpVa || !g_DispCcVa || !IsG116GateOpenQuiet(g_DispCcVa)) return FALSE;
        ULONG flush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
        if (flush == MAXULONG) return FALSE;
        if ((flush & Mask) == 0u) return TRUE;
        if (!DispWaitPanelEventUntil(deadline)) return FALSE;
    }
}

/* CPU copies run outside the commit lock. Do not overwrite a newer flip
 * that arrived during the copy, or switch to a buffer still being fetched. */
static BOOLEAN DispFlipCpuBuffer(const A740_PANEL_FLIP *Flip, ULONG StageAddress)
{
    const ULONGLONG deadline = A740Time100ns() + DispPanelLatchBudget();
    KIRQL flipIrql;
    KeMemoryBarrier(); /* Finish WC writes before publishing the new address or ID. */
    for (;;) {
        if (g_MpoFlush.Initialized) KeClearEvent(&g_MpoFlush.Event);
        KeAcquireSpinLock(&g_DirectFlipLock, &flipIrql);
        if (!DispPanelFlipCurrent(Flip) || !g_DispStarted || g_DisplayBlank || g_DispLowPower) {
            DispUnlockPanel(flipIrql);
            return FALSE;
        }
        if (!StageAddress && !g_LastDirectPa) {
            /* Software-only desktop or no spare contiguous staging buffer.
             * No register observation, so never promote a pending flush. */
            DispTrackPanelFlipLocked(Flip, NULL, 0u, MAXULONG, 0u);
            DispUnlockPanel(flipIrql);
            return TRUE;
        }
        if (!DispMpoPanelReady()) {
            DispUnlockPanel(flipIrql);
            return FALSE;
        }
        if (DispPanelCanArmFlush(DispDirectFlushMaskLocked())) break;
        DispUnlockPanel(flipIrql);
        /* A full-frame CPU copy can finish inside the fetch guard band. */
        if (!DispWaitPanelEventUntil(deadline)) return FALSE;
    }
    ULONG frame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    ULONG flush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
    ULONG pa = StageAddress ? StageAddress : (ULONG)g_PostInfo.PhysicAddress.QuadPart;
    ULONG mask = DispMpoRestoreSinglePlaneLocked(pa, g_PostInfo.Pitch, D3DDDIFMT_X8R8G8B8, Flip->Layer);
    g_LastDirectPa = StageAddress;
    g_LastDirectPitch = g_PostInfo.Pitch;
    DispTrackPanelFlipLocked(Flip, NULL, frame, flush, mask);
    DispUnlockPanel(flipIrql);
    if (++g_CpuStage.Flips <= 4u) {
        LogPrint("disp: CPU stage flip #%u back=%u frame=%u flush=0x%x\n",
                 g_CpuStage.Flips, StageAddress ? 1u : 0u, frame, mask);
    }
    return TRUE;
}

static VOID DispPanelUpdateLatchesLocked(BOOLEAN VBlank);

static VOID DispRevertToSplashFbEx(BOOLEAN WaitLatch, A740_ALLOCATION *ExpectedAlloc)
{
    ULONG waitMask = 0u;
#ifdef ADRENO_TARGET_UKE
    if (g_Panel.VideoStopped) return;
#endif
    if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        KIRQL flipIrql;
        KeAcquireSpinLock(&g_DirectFlipLock, &flipIrql);
        if (g_LastDirectPa != 0ULL &&
            (ExpectedAlloc == NULL ||
             InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL) == ExpectedAlloc)) {
            DispMpoApplyResetLocked();
            ULONG frame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
            ULONG flush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
            ULONG mask = DispMpoRestoreSinglePlaneLocked(fbPa, g_PostInfo.Pitch, D3DDDIFMT_X8R8G8B8, 0u);
            DispTrackPanelFlipLocked(NULL, NULL, frame, flush, mask);
            g_LastDirectPa = 0ULL;
            g_LastDirectPitch = g_PostInfo.Pitch;
            if (ExpectedAlloc == NULL) {
                /* Power/teardown restore: the DPU can lose this state before D0. */
                DispMpoResetPlanLocked();
                g_ShadowDirty = TRUE;
            }
            waitMask = mask;
        }
        /* An earlier stage can already have set g_LastDirectPa to zero
         * while DPU9 still fetches the old BO. Drain its real flush before
         * destroying the allocation, including a 30 Hz refresh interval. */
        if (WaitLatch) {
            for (ULONG l = 0; l < DPU9_MPO_MAX_PLANES; ++l) {
                if (g_MpoLayerLatch[l].FlushPendingSeq)
                    waitMask |= (ULONG)g_MpoLayerLatch[l].FlushMask;
            }
        }
        DispUnlockPanel(flipIrql);
        if (WaitLatch && waitMask && DispWaitPanelFlushPassive(waitMask)) {
            KeAcquireSpinLock(&g_DirectFlipLock, &flipIrql);
            DispPanelUpdateLatchesLocked(FALSE);
            DispUnlockPanel(flipIrql);
        }
    }
}

static VOID DispRevertToSplashFb(VOID)
{
    DispRevertToSplashFbEx(TRUE, NULL);
}

static VOID DispMdssFreePageTables(VOID)
{
    InterlockedExchange(&g_MdssSmmuStage1, 0);
    for (ULONG s = 0u; s < MDSS_IOVA_SLOTS; s++) {
        for (ULONG k = 0u; k < g_MdssSlots[s].L3Count && k < MDSS_L2_PER_SLOT; k++) {
            if (g_MdssSlots[s].L3Va[k] != NULL) {
                MmFreeContiguousMemorySpecifyCache(g_MdssSlots[s].L3Va[k], PAGE_SIZE, MmWriteCombined);
                g_MdssSlots[s].L3Va[k] = NULL;
            }
        }
        g_MdssSlots[s].InUse = FALSE;
        g_MdssSlots[s].StartL2 = 0u;
        g_MdssSlots[s].L3Count = 0u;
    }
    RtlZeroMemory(g_MdssL2Used, sizeof(g_MdssL2Used));
    if (g_MdssL2Va != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_MdssL2Va, PAGE_SIZE, MmWriteCombined);
        g_MdssL2Va = NULL;
        g_MdssL2Pa = 0ULL;
    }
    if (g_MdssL1Va != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_MdssL1Va, PAGE_SIZE, MmWriteCombined);
        g_MdssL1Va = NULL;
        g_MdssL1Pa = 0ULL;
    }
}

static VOID DispMdssCbTlbiAllLocked(VOID)
{
    if (g_AppsSmmuVa == NULL || g_MdssSmmuCbOff == 0u) return;
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x618u, 0u);          /* CB_S1_TLBIALL */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x7F0u, 0xFFFFFFFFu); /* CB_TLBSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x7F4u) & 1u) == 0u) break;
    }
}

BOOLEAN DispMdssSmmuStage1Active(VOID)
{
    return (BOOLEAN)(InterlockedCompareExchange(&g_MdssSmmuStage1, 0, 0) != 0);
}

static ULONG DispMdssMapMdl(PMDL Mdl, SIZE_T Size, BOOLEAN Coherent)
{
    PPFN_NUMBER pfns;
    SIZE_T pageCount;
    ULONG l3Count, slot = MDSS_IOVA_SLOTS;
    ULONGLONG *l3Vas[MDSS_L2_PER_SLOT];
    ULONGLONG  l3Pas[MDSS_L2_PER_SLOT];
    ULONGLONG  pteAttr = Coherent ? MDSS_PTE_L3_PAGE_WB : MDSS_PTE_L3_PAGE_NC;
    PHYSICAL_ADDRESS lo, hi, bound;

    if (!DispMdssSmmuStage1Active() || !g_MdssIovaLockInit || g_MdssL2Va == NULL ||
        Mdl == NULL || Size == 0u || Size > MDSS_IOVA_SLOT_BYTES ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0u;
    }
    pageCount = ROUND_TO_PAGES(Size) / PAGE_SIZE;
    l3Count = (ULONG)((pageCount + 511u) / 512u);
    if (pageCount == 0u || l3Count == 0u || l3Count > MDSS_L2_PER_SLOT) {
        return 0u;
    }
    pfns = MmGetMdlPfnArray(Mdl);
    if (pfns == NULL) {
        return 0u;
    }

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    RtlZeroMemory(l3Vas, sizeof(l3Vas));
    RtlZeroMemory(l3Pas, sizeof(l3Pas));

    for (ULONG k = 0u; k < l3Count; k++) {
        ULONGLONG *pt = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        if (pt == NULL) {
            for (ULONG j = 0u; j < k; j++) {
                MmFreeContiguousMemorySpecifyCache(l3Vas[j], PAGE_SIZE, MmWriteCombined);
            }
            return 0u;
        }
        PHYSICAL_ADDRESS ptPa = MmGetPhysicalAddress(pt);
        if (ptPa.QuadPart == 0 || (ULONGLONG)ptPa.QuadPart >= 0x1000000000ULL) {
            MmFreeContiguousMemorySpecifyCache(pt, PAGE_SIZE, MmWriteCombined);
            for (ULONG j = 0u; j < k; j++) {
                MmFreeContiguousMemorySpecifyCache(l3Vas[j], PAGE_SIZE, MmWriteCombined);
            }
            return 0u;
        }
        RtlZeroMemory(pt, PAGE_SIZE);
        SIZE_T basePage = (SIZE_T)k * 512u;
        SIZE_T endPage = basePage + 512u;
        if (endPage > pageCount) endPage = pageCount;
        for (SIZE_T p = basePage; p < endPage; p++) {
            pt[p - basePage] = (((ULONGLONG)pfns[p]) << PAGE_SHIFT) | pteAttr;
        }
        l3Vas[k] = pt;
        l3Pas[k] = (ULONGLONG)ptPa.QuadPart;
    }
    KeMemoryBarrier();

    ULONG startL2 = MDSS_L2_TOTAL_ENTRIES;
    KeWaitForSingleObject(&g_MdssIovaLock, Executive, KernelMode, FALSE, NULL);
    if (DispMdssSmmuStage1Active() && g_MdssL2Va != NULL) {
        for (ULONG s = 0u; s < MDSS_IOVA_SLOTS; s++) {
            if (!g_MdssSlots[s].InUse) {
                slot = s;
                break;
            }
        }
        if (slot < MDSS_IOVA_SLOTS) {
            /* First-fit contiguous run of l3Count 2-MiB L2 entries inside 1 GiB aperture */
            ULONG run = 0u;
            for (ULONG idx = 0u; idx < MDSS_L2_TOTAL_ENTRIES; idx++) {
                if (g_MdssL2Used[idx] == 0u) {
                    run++;
                    if (run == l3Count) {
                        startL2 = idx + 1u - l3Count;
                        break;
                    }
                } else {
                    run = 0u;
                }
            }
            if (startL2 < MDSS_L2_TOTAL_ENTRIES) {
                g_MdssSlots[slot].InUse = TRUE;
                g_MdssSlots[slot].StartL2 = startL2;
                g_MdssSlots[slot].L3Count = l3Count;
                for (ULONG k = 0u; k < l3Count; k++) {
                    g_MdssL2Used[startL2 + k] = 1u;
                    g_MdssSlots[slot].L3Va[k] = l3Vas[k];
                    g_MdssL2Va[startL2 + k] = l3Pas[k] | 0x3ULL;
                }
                KeMemoryBarrier();
                DispMdssCbTlbiAllLocked();
            } else {
                slot = MDSS_IOVA_SLOTS;
            }
        }
    }
    KeReleaseMutex(&g_MdssIovaLock, FALSE);

    if (slot >= MDSS_IOVA_SLOTS) {
        for (ULONG k = 0u; k < l3Count; k++) {
            MmFreeContiguousMemorySpecifyCache(l3Vas[k], PAGE_SIZE, MmWriteCombined);
        }
        return 0u;
    }
    return MDSS_IOVA_BASE + (startL2 << MDSS_L2_SHIFT);
}

VOID DispMdssUnmapIova(ULONG Iova)
{
    ULONGLONG *toFree[MDSS_L2_PER_SLOT];
    ULONG freeCount = 0u;

    if (Iova < MDSS_IOVA_BASE || !g_MdssIovaLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    ULONG offset = Iova - MDSS_IOVA_BASE;
    if ((offset & ((1u << MDSS_L2_SHIFT) - 1u)) != 0u) {
        return;
    }
    ULONG startL2 = offset >> MDSS_L2_SHIFT;
    if (startL2 >= MDSS_L2_TOTAL_ENTRIES) {
        return;
    }

    KeWaitForSingleObject(&g_MdssIovaLock, Executive, KernelMode, FALSE, NULL);
    for (ULONG slot = 0u; slot < MDSS_IOVA_SLOTS; slot++) {
        if (g_MdssSlots[slot].InUse && g_MdssSlots[slot].StartL2 == startL2) {
            freeCount = g_MdssSlots[slot].L3Count;
            if (freeCount > MDSS_L2_PER_SLOT) freeCount = MDSS_L2_PER_SLOT;
            for (ULONG k = 0u; k < freeCount; k++) {
                if (startL2 + k < MDSS_L2_TOTAL_ENTRIES) {
                    if (g_MdssL2Va != NULL) {
                        g_MdssL2Va[startL2 + k] = 0ULL;
                    }
                    g_MdssL2Used[startL2 + k] = 0u;
                }
                toFree[k] = g_MdssSlots[slot].L3Va[k];
                g_MdssSlots[slot].L3Va[k] = NULL;
            }
            g_MdssSlots[slot].InUse = FALSE;
            g_MdssSlots[slot].StartL2 = 0u;
            g_MdssSlots[slot].L3Count = 0u;
            KeMemoryBarrier();
            if (DispMdssSmmuStage1Active()) {
                DispMdssCbTlbiAllLocked();
            }
            break;
        }
    }
    KeReleaseMutex(&g_MdssIovaLock, FALSE);

    for (ULONG k = 0u; k < freeCount; k++) {
        if (toFree[k] != NULL) {
            MmFreeContiguousMemorySpecifyCache(toFree[k], PAGE_SIZE, MmWriteCombined);
        }
    }
}

static ULONG DispMdssEnsureBoIova(A740_BO *Bo)
{
    if (Bo == NULL || Bo->Mdl == NULL) return 0u;
    ULONG existing = (ULONG)InterlockedCompareExchange((LONG volatile *)&Bo->MdssIova, 0, 0);
    if (existing != 0u) return existing;
    if (!DispMdssSmmuStage1Active()) return 0u;
    ULONG mapped = DispMdssMapMdl(Bo->Mdl, Bo->Size, (BOOLEAN)(!BoIsWc(Bo)));
    if (mapped == 0u) return 0u;
    ULONG prev = (ULONG)InterlockedCompareExchange((LONG volatile *)&Bo->MdssIova, (LONG)mapped, 0);
    if (prev != 0u) {
        DispMdssUnmapIova(mapped);
        return prev;
    }
    return mapped;
}

/* The two panels use different active windows. Derive both boundaries from
 * the live timing generator before changing the SMMU stream context. */
static ULONG DispWaitVBlankWindow(VOID)
{
    ULONG ln = 0u;
    if (g_MdpVa == NULL || !g_IntfTimingValid || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return 0u;
    }
    ULONG vtot = g_IntfVtotal;
    ULONG htotal = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL) >> 16;
    if (htotal < 500u || htotal > 8000u) return MAXULONG;
    ULONG first = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISPLAY_V_START_F0) / htotal;
    ULONG last = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISPLAY_V_END_F0) / htotal + 1u;
    if (last >= vtot || first >= last) return MAXULONG;
    for (ULONG w = 0u; w < 4000u; w++) {
        ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (a740_dpu_blank_line(ln, vtot, first, last)) return ln;
        KeStallExecutionProcessor(5u);
    }
    return MAXULONG;
}

/* Quiesce Target 0 SSPP pixel fetches to a 1-frame solid-black border fill (~8.3 ms) before
 * performing a live ARM SMMU-500 S2CR stream-context swap + global TLBIALLNSNH.
 * Previously, switching S2CR at line=2173 collided with DPU9 PROG_FETCH_START=2173 while VIG0/VIG1
 * were actively fetching the boot splash FB, causing a 1-frame underrun/glitch at boot handover.
 * With CTL_LAYER=BORDER_OUT and CTL_FETCH_PIPE_ACT=0 latched for 1 frame, MDSS issues ZERO DDR/SMMU
 * reads during S2CR+TLBI without touching DSI clocks, PHY, PLL, or backlight. */
typedef struct _A740_SMMU_QUIESCE_STATE {
    BOOLEAN Quiesced;
    ULONG   OrigLm0;
    ULONG   OrigLm1;
    ULONG   OrigFetch;
    ULONG   FlushBits;
    ULONG   UdrBefore;
    ULONG   SwapLine;
} A740_SMMU_QUIESCE_STATE;

static VOID DispWaitActiveMidFrame(VOID)
{
    if (g_MdpVa == NULL || !g_IntfTimingValid || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return;
    }
    for (ULONG w = 0u; w < 5000u; w++) {
        ULONG ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (ln >= 200u && ln <= 1500u) {
            break;
        }
        KeStallExecutionProcessor(5u);
    }
}

static VOID DispWaitNextFrameActive(ULONG PrevFrame)
{
    if (g_MdpVa == NULL || !g_IntfTimingValid || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return;
    }
    for (ULONG w = 0u; w < 6000u; w++) {
        ULONG fc = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
        ULONG ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (fc != PrevFrame && ln >= 200u && ln <= 1500u) {
            break;
        }
        KeStallExecutionProcessor(5u);
    }
}

static VOID DispQuiescePipesForSmmuSwap(A740_SMMU_QUIESCE_STATE *Qs)
{
    RtlZeroMemory(Qs, sizeof(*Qs));
#ifdef ADRENO_TARGET_UKE
    if (g_Panel.VideoStopped) {
        Qs->Quiesced = TRUE;
        return;
    }
#endif
    if (!g_MpoTopologyVerified || g_MdpVa == NULL || g_ActiveCtlOff == 0u || !g_IntfTimingValid ||
        g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        Qs->SwapLine = DispWaitVBlankWindow();
        return;
    }
    Qs->UdrBefore = DispReadTop0UdrStatus();
    DispWaitActiveMidFrame();
    Qs->OrigLm0   = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM0);
    Qs->OrigLm1   = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM1);
    Qs->OrigFetch = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_FETCH_PIPE_ACT);
    Qs->FlushBits = g_ActiveFlushMask | DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1 | DPU9_MPO_FLUSH_CTL;

    ULONG f0 = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM0, DPU9_MPO_CTL_BORDER_OUT);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM1, DPU9_MPO_CTL_BORDER_OUT);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_FETCH_PIPE_ACT, 0u);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, Qs->FlushBits);
    DispWaitNextFrameActive(f0);
    Qs->SwapLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
    Qs->Quiesced = (BOOLEAN)((MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH) & Qs->FlushBits) == 0u);
}

static VOID DispResumePipesAfterSmmuSwap(const A740_SMMU_QUIESCE_STATE *Qs, BOOLEAN WaitLatched)
{
    /* Restore every staged border-fill write, even when the first flush
     * timed out. Otherwise a late latch blanks the panel indefinitely. */
    if (Qs->FlushBits == 0u || g_MdpVa == NULL || g_ActiveCtlOff == 0u) {
        return;
    }
    ULONG f1 = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM0, Qs->OrigLm0);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_LAYER_LM1, Qs->OrigLm1);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_FETCH_PIPE_ACT, Qs->OrigFetch);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, Qs->FlushBits);
    if (WaitLatched) {
        DispWaitNextFrameActive(f1);
    }
}

static VOID DispRestoreMdssSmmu(VOID)
{
    DispRevertToSplashFb();
    InterlockedExchange(&g_MdssSmmuStage1, 0);
    if (g_AppsSmmuVa != NULL && g_MdssSmmuSlotCnt > 0u) {
        A740_SMMU_QUIESCE_STATE qs;
        DispQuiescePipesForSmmuSwap(&qs);
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            ULONG slot = g_MdssSmmuSlots[i];
            if (g_MdssSmmuAllocatedSmr[i]) {
                MmioW32(g_AppsSmmuVa, 0x0800u + 4u * slot, 0u);
            }
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * slot, g_MdssSmmuOrigS2cr[i]);
        }
        if (g_MdssSmmuCbOff != 0u) {
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x000u, 0u);
        }
        MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
        MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
        for (ULONG n = 0u; n < 100000u; n++) {
            if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
        }
        DispResumePipesAfterSmmuSwap(&qs, FALSE);
        g_MdssSmmuSlotCnt = 0u;
        g_MdssSmmuCbOff = 0u;
    }
    if (g_AppsSmmuVa != NULL) {
        MmUnmapIoSpace((PVOID)g_AppsSmmuVa, SZ_APPS_SMMU);
        g_AppsSmmuVa = NULL;
    }
    DispMdssFreePageTables();
    DispCpuStageFree();
    g_MdssSmmuActive = FALSE;
}

/* Mainline sm8550.dtsi: mdss@ae00000 { iommus = <&apps_smmu 0x1c00 0x2>; }
 * Atomically switch MDSS SIDs (0x1c00/0x1c02) from ABL's splash-only CB (0xB8000000 only)
 * to a dedicated M=0 coherent identity bypass CB (same proven G735 profile as PCIe0/ADSP/CAMSS)
 * so 0xB8000000 stays 1:1 glitch-free AND DPU9 can zero-copy direct-scanout any <4GB primary BO. */
static BOOLEAN DispSetupMdssSmmuBypass(VOID)
{
    PHYSICAL_ADDRESS smmuPa;
    ULONG idr0, idr1, numSmr, numCb, pgSize, numPage, cbBase;
    ULONG cbUsedMask[4] = { 0, 0, 0, 0 };
    ULONG freeSlot = 0xFFFFFFFFu;
    ULONG cbIdx = 0xFFFFFFFFu;

    g_MdssSmmuSlotCnt = 0u;
    g_MdssSmmuCbOff = 0u;

    smmuPa.QuadPart = (LONGLONG)PA_APPS_SMMU;
    g_AppsSmmuVa = (volatile UCHAR *)MmMapIoSpaceEx(smmuPa, SZ_APPS_SMMU, PAGE_READWRITE | PAGE_NOCACHE);
    if (g_AppsSmmuVa == NULL) {
        LogPrint("disp: MDSS SMMU map 0x15000000 failed\n");
        return FALSE;
    }

    idr0 = MmioR32(g_AppsSmmuVa, 0x020u);
    idr1 = MmioR32(g_AppsSmmuVa, 0x024u);
    if (idr0 == 0u || idr0 == 0xFFFFFFFFu || (idr0 & (1u << 30)) == 0u) {
        LogPrint("disp: MDSS SMMU bad idr0=0x%x idr1=0x%x\n", idr0, idr1);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    numSmr  = idr0 & 0xFFu;
    numCb   = idr1 & 0xFFu;
    pgSize  = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
    numPage = 1u << (((idr1 >> 28) & 7u) + 1u);
    cbBase  = numPage * pgSize;
    if (numSmr == 0u || numSmr > 128u || numCb < 4u || numCb > 128u || cbBase + pgSize > SZ_APPS_SMMU) {
        LogPrint("disp: MDSS SMMU geom unsupported smr=%u cb=%u pg=0x%x\n", numSmr, numCb, pgSize);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    for (ULONG i = 0u; i < numSmr; i++) {
        ULONG smr  = MmioR32(g_AppsSmmuVa, 0x0800u + 4u * i);
        ULONG s2cr = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * i);
        if ((smr & 0x80000000u) != 0u) {
            ULONG id   = smr & 0x7FFFu;
            ULONG mask = (smr >> 16) & 0x7FFFu;
            if (((s2cr >> 16) & 3u) == 0u) {
                ULONG cb = s2cr & 0xFFu;
                if (cb < 128u) cbUsedMask[cb >> 5] |= (1u << (cb & 31u));
            }
            /* Match mainline sm8550.dtsi MDSS SID 0x1c00 mask 0x2 (0x1c00 / 0x1c02) */
            if (((0x1c00u ^ id) & ~(mask | 0x0002u)) == 0u || ((0x1c02u ^ id) & ~mask) == 0u) {
                LogPrint("disp: MDSS SMMU found ABL SMR[%u]=0x%08x S2CR=0x%08x (id=0x%x mask=0x%x)\n",
                         i, smr, s2cr, id, mask);
                if (g_MdssSmmuSlotCnt < 8u) {
                    g_MdssSmmuSlots[g_MdssSmmuSlotCnt] = i;
                    g_MdssSmmuOrigS2cr[g_MdssSmmuSlotCnt] = s2cr;
                    g_MdssSmmuAllocatedSmr[g_MdssSmmuSlotCnt] = FALSE;
                    g_MdssSmmuSlotCnt++;
                }
            }
        } else if (freeSlot == 0xFFFFFFFFu && smr == 0u) {
            freeSlot = i;
        }
    }

    /* Check & log ABL's existing MDSS CB first: if M=0 identity bypass is already active cleanly
     * (verified on uke bank 2: CBAR type=1, SCTLR=0xe0), reuse it directly without touching APPS_SMMU! */
    if (g_MdssSmmuSlotCnt > 0u) {
        ULONG ablCb = g_MdssSmmuOrigS2cr[0] & 0xFFu;
        ULONG ablOff = cbBase + ablCb * pgSize;
        if (ablOff + 0x60u <= SZ_APPS_SMMU) {
            ULONG ablSctlr = MmioR32(g_AppsSmmuVa, ablOff + 0x00u);
            ULONG ablFsr   = MmioR32(g_AppsSmmuVa, ablOff + 0x58u);
            LogPrint("disp: MDSS ABL CB%u cbar=0x%x cba2r=0x%x sctlr=0x%x actlr=0x%x fsr=0x%x\n",
                     ablCb,
                     MmioR32(g_AppsSmmuVa, pgSize + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * ablCb),
                     ablSctlr,
                     MmioR32(g_AppsSmmuVa, ablOff + 0x04u),
                     ablFsr);
            if ((ablSctlr & 1u) == 0u && (ablFsr & ~0x400u) == 0u) {
                g_MdssSmmuCbOff = ablOff;
                g_MdssSmmuSlotCnt = 0u; /* Do not disturb ABL's SMR/S2CR on stop */
                g_MdssSmmuActive = TRUE;
                LogPrint("disp: MDSS SMMU reusing existing M=0 identity bypass ABL CB%u (sctlr=0x%x fsr=0x%x)\n",
                         ablCb, ablSctlr, ablFsr);
                return TRUE;
            }
        }
    }

    /* Pick a clean inactive Context Bank (never touch hardware ACTLR == 3) */
    for (ULONG cb = 1u; cb < numCb; cb++) {
        if ((cbUsedMask[cb >> 5] & (1u << (cb & 31u))) != 0u) continue;
        if (cbBase + (cb + 1u) * pgSize > SZ_APPS_SMMU) break;
        ULONG off   = cbBase + cb * pgSize;
        ULONG sctlr = MmioR32(g_AppsSmmuVa, off + 0x00u);
        ULONG actlr = MmioR32(g_AppsSmmuVa, off + 0x04u);
        ULONG fsr   = MmioR32(g_AppsSmmuVa, off + 0x58u);
        ULONG cbar  = MmioR32(g_AppsSmmuVa, pgSize + 4u * cb);
        ULONG cba2r = MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cb);
        if ((sctlr & 0x61u) == 0u && actlr == 3u && (fsr & ~0x400u) == 0u && cbar == 0u && cba2r == 0u) {
            cbIdx = cb;
            break;
        }
    }
    if (cbIdx == 0xFFFFFFFFu || (g_MdssSmmuSlotCnt == 0u && freeSlot == 0xFFFFFFFFu)) {
        LogPrint("disp: MDSS SMMU no free CB/slot (cb=%u slots=%u free=%u)\n", cbIdx, g_MdssSmmuSlotCnt, freeSlot);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    /* Try AArch64 4KB Stage-1 translation on CB[cbIdx] first:
     * - L1[0,2,3]: 1 GiB NC identity blocks (keeps 0xB8000000 splash FB & <4 GiB 1:1 glitch-free)
     * - L1[1]:     1 GiB dynamic scatter IOVA aperture (0x40000000..0x7FFFFFFF) for ANY >4 GiB
     *              scattered MDL (eliminates <4 GiB contiguous fragmentation & hot-plug failures!).
     * Automatically falls back to proven M=0 identity bypass if Stage-1 reports any CB_FSR fault. */
    g_MdssSmmuCbOff = cbBase + cbIdx * pgSize;
    BOOLEAN wantStage1 = FALSE;
    {
        PHYSICAL_ADDRESS lo, hi, bound;
        lo.QuadPart = 0x80000000LL;
        hi.QuadPart = 0xFFFFFFFFLL;
        bound.QuadPart = 0;
        g_MdssL1Va = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        g_MdssL2Va = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        if (g_MdssL1Va != NULL && g_MdssL2Va != NULL) {
            PHYSICAL_ADDRESS l1Pa = MmGetPhysicalAddress(g_MdssL1Va);
            PHYSICAL_ADDRESS l2Pa = MmGetPhysicalAddress(g_MdssL2Va);
            if (l1Pa.QuadPart != 0 && l2Pa.QuadPart != 0 &&
                (ULONGLONG)l1Pa.QuadPart < 0x1000000000ULL &&
                (ULONGLONG)l2Pa.QuadPart < 0x1000000000ULL) {
                g_MdssL1Pa = (ULONGLONG)l1Pa.QuadPart;
                g_MdssL2Pa = (ULONGLONG)l2Pa.QuadPart;
                RtlZeroMemory(g_MdssL1Va, PAGE_SIZE);
                RtlZeroMemory(g_MdssL2Va, PAGE_SIZE);
                g_MdssL1Va[0] = 0x00000000ULL | MDSS_PTE_L1_BLOCK_NC;
                g_MdssL1Va[1] = g_MdssL2Pa    | 0x3ULL;
                g_MdssL1Va[2] = 0x80000000ULL | MDSS_PTE_L1_BLOCK_NC;
                g_MdssL1Va[3] = 0xC0000000ULL | MDSS_PTE_L1_BLOCK_NC;
                KeMemoryBarrier();
                wantStage1 = TRUE;
            }
        }
        if (!wantStage1) {
            DispMdssFreePageTables();
        }
    }

    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0u);               /* SCTLR = 0 */
    MmioW32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cbIdx, 1u);          /* CBA2R = AArch64 */
    MmioW32(g_AppsSmmuVa, pgSize + 4u * cbIdx, 0x0001F300u | (cbIdx & 0xFFu)); /* CBAR = S1+S2-bypass WB-RWA + VMID */
    if (wantStage1) {
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, MDSS_SMMU_TCR2_36B);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, (ULONG)(g_MdssL1Pa & 0xFFFFFFFFULL));
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, (ULONG)(g_MdssL1Pa >> 32));
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, MDSS_SMMU_TCR_39B_NC);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0x0000FF44u);  /* MAIR0: [0]=0x44 NC, [1]=0xFF WB-RWA */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);  /* clear stale CB_FSR */
        DispMdssCbTlbiAllLocked();
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, MDSS_SMMU_SCTLR_S1); /* M=1 Stage-1 active */
    } else {
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, 0x00000060u);  /* TCR2 = TBI1|TBI0 */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, 0x80A000A0u);  /* TCR = 4K walks disabled */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);  /* SCTLR = coherent M=0 identity */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);
    }
    KeMemoryBarrier();

    A740_SMMU_QUIESCE_STATE qs;
    DispQuiescePipesForSmmuSwap(&qs);
    if (g_MdssSmmuSlotCnt > 0u) {
        /* Atomically switch existing ABL MDSS S2CRs to our CB while SSPP fetch is quiesced (zero DMA) */
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * g_MdssSmmuSlots[i], cbIdx);
        }
    } else {
        g_MdssSmmuSlots[0] = freeSlot;
        g_MdssSmmuOrigS2cr[0] = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot);
        g_MdssSmmuAllocatedSmr[0] = TRUE;
        g_MdssSmmuSlotCnt = 1u;
        MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot, cbIdx);
        KeMemoryBarrier();
        MmioW32(g_AppsSmmuVa, 0x0800u + 4u * freeSlot, 0x80021C00u); /* VALID | mask 0x2 | SID 0x1c00 */
    }
    KeMemoryBarrier();

    /* Global TLB invalidate + sync while ZERO MDSS AXI reads are in flight */
    MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
    MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
    }
    DispResumePipesAfterSmmuSwap(&qs, wantStage1);
    {
        ULONG udrAfter = DispReadTop0UdrStatus();
        LogPrint("disp: MDSS SMMU S2CR switched quiesced=%u line=%u (vtot=%u top0Udr=0x%x->0x%x)\n",
                 qs.Quiesced ? 1u : 0u, qs.SwapLine, g_IntfVtotal, qs.UdrBefore, udrAfter);
    }

    if (wantStage1 && !qs.Quiesced) {
        KeStallExecutionProcessor(500u); /* let live DPU9 fetch splash FB through L1[2] Stage-1! */
    }
    {
        ULONG gfsr  = MmioR32(g_AppsSmmuVa, 0x048u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if (wantStage1 && (cbFsr & ~0x400u) != 0u) {
            ULONG farLo = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x60u);
            ULONG farHi = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x64u);
            LogPrint("disp: MDSS SMMU Stage-1 fault cb=%u cbFsr=0x%x far=0x%x:%08x -> fallback M=0 bypass\n",
                     cbIdx, cbFsr, farHi, farLo);
            /* Immediately switch CB[cbIdx] to proven M=0 identity bypass */
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);
            DispMdssCbTlbiAllLocked();
            DispMdssFreePageTables();
            wantStage1 = FALSE;
            cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        }
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            return FALSE;
        }
        if (wantStage1) {
            InterlockedExchange(&g_MdssSmmuStage1, 1);
            LogPrint("disp: MDSS SMMU Stage-1 ACTIVE cb=%u l1Pa=0x%llx slots=%u gfsr=0x%x cbFsr=0x%x (1 GiB scatter 0x40000000..0x7FFFFFFF)\n",
                     cbIdx, g_MdssL1Pa, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        } else {
            LogPrint("disp: MDSS SMMU identity bypass ACTIVE cb=%u slots=%u gfsr=0x%x cbFsr=0x%x\n",
                     cbIdx, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        }
    }
    g_MdssSmmuActive = TRUE;
    return TRUE;
}

#ifndef ADRENO_TARGET_UKE
static BOOLEAN ShengI2cWriteReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR Val, ULONG *OutStat)
{
    ULONG proto = (MmioR32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = MmioR32(Se, 0x0064u);
    ULONG st = 0;

    if (OutStat != NULL) *OutStat = 0;
    if (proto != 3u || (ifDis & 1u) != 0u) {
        if (OutStat != NULL) *OutStat = 0xDEAD0000u | (proto << 8) | (ifDis & 0xFFu);
        return FALSE;
    }
    if ((MmioR32(Se, 0x0048u) & 1u) == 0u) {
        MmioW32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (MmioR32(Se, 0x0278u) == 0u) {
        MmioW32(Se, 0x0278u, (5u << 20) | (11u << 10) | 22u);
    }
    /* Standard 2-byte I2C register write {Reg, Val} matching GeniI2c.c + mainline ktz8866.c */
    MmioW32(Se, 0x0258u, 0u);
    MmioW32(Se, 0x0260u, 0x0007F8FEu);
    MmioW32(Se, 0x0264u, 0x000FFEFEu);
    MmioW32(Se, 0x0254u, 0u);
    MmioW32(Se, 0x080Cu, 0u);
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x026Cu, 2u);
    MmioW32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9));
    MmioW32(Se, 0x0700u, (ULONG)Reg | ((ULONG)Val << 8));
    for (ULONG poll = 0; poll < 500u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if (OutStat != NULL) *OutStat = st;
    if ((st & 0x7E0Fu) == 0u) {
        MmioW32(Se, 0x0604u, (1u << 2)); /* CANCEL */
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    return ((st & 1u) != 0u && (st & 0x7E0Eu) == 0u) ? TRUE : FALSE;
}

#endif

#ifdef ADRENO_TARGET_UKE
static WCHAR kUkeBacklightPath[] = L"\\DosDevices\\UkeBacklight";
static const UNICODE_STRING kUkeBacklightName = {
    sizeof(kUkeBacklightPath) - sizeof(WCHAR), sizeof(kUkeBacklightPath), kUkeBacklightPath
};

static BOOLEAN UkeBacklightQueryPct(PUCHAR OutPct)
{
    DISPLAY_BRIGHTNESS db = { 0 };
    ULONG bytes;

    if (OutPct == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL || g_UkeSystemPowerDown) {
        return FALSE;
    }
    /* An intentional sleep level of zero must never replace the user's
     * brightness setting during an overlapping GetBrightness call. */
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    if (g_Panel.Off || g_DisplayBlank || g_UkeSystemPowerDown) {
        KeReleaseMutex(&g_BacklightLock, FALSE);
        return FALSE;
    }
    NTSTATUS st = A740BoundedIoctl(A740_IOCTL_BACKLIGHT, &kUkeBacklightName, FILE_READ_DATA,
                                  IOCTL_VIDEO_QUERY_DISPLAY_BRIGHTNESS, NULL, 0, &db, sizeof(db), &bytes);
    KeReleaseMutex(&g_BacklightLock, FALSE);
    if (!NT_SUCCESS(st) || bytes != sizeof(db)) {
        return FALSE;
    }
    *OutPct = (db.ucACBrightness > 100u) ? 100u : db.ucACBrightness;
    return TRUE;
}

static BOOLEAN UkeBacklightSetPct(UCHAR Pct)
{
    static volatile LONG s_SetLog;
    DISPLAY_BRIGHTNESS db = { 0 };

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || g_UkeSystemPowerDown) {
        return FALSE;
    }
    if (Pct > 100u) {
        Pct = 100u;
    }
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    if (g_UkeSystemPowerDown || (Pct && (g_Panel.Off || g_DisplayBlank))) {
        KeReleaseMutex(&g_BacklightLock, FALSE);
        return FALSE;
    }
    db.ucDisplayPolicy = DISPLAYPOLICY_BOTH;
    db.ucACBrightness = Pct;
    db.ucDCBrightness = Pct;
    NTSTATUS st = A740BoundedIoctl(A740_IOCTL_BACKLIGHT, &kUkeBacklightName, FILE_READ_DATA | FILE_WRITE_DATA,
                                  IOCTL_VIDEO_SET_DISPLAY_BRIGHTNESS, &db, sizeof(db), NULL, 0, NULL);
    KeReleaseMutex(&g_BacklightLock, FALSE);
    if (st != STATUS_IO_TIMEOUT && (!NT_SUCCESS(st) || InterlockedIncrement(&s_SetLog) <= 64)) {
        LogPrint("disp: uke backlight set pct=%u -> 0x%08x\n", (ULONG)Pct, st);
    }
    return NT_SUCCESS(st) ? TRUE : FALSE;
}
#endif

#ifndef ADRENO_TARGET_UKE
static BOOLEAN DispHwSetDbv(USHORT Dbv)
{
    /* Xiaomi Pad 6S Pro (sheng) dual KTZ8866A/B backlight ICs:
     *   - KTZ8866A @ 0x11 on i2c1     (QUP1 SE1, 0x00A84000)
     *   - KTZ8866B @ 0x11 on i2c_hub2 (QUP0 SE2, 0x00988000)
     * Matches mainline Linux drivers/video/backlight/ktz8866.c:
     *   reg 0x04 = BL_BRT_LSB (bits 2:0), reg 0x05 = BL_BRT_MSB (bits 10:3),
     *   reg 0x08 = BL_EN (bit 6 = BL_EN_BIT, bits 4:0 = 5 current sinks 0x1F). */
    static const ULONGLONG kSePa[2] = { 0x00A84000ULL, 0x00988000ULL };
    static const ULONG kHalt[8] = { 0x23294u, 0x23284u, 0x2327Cu, 0x23280u, 0x1813Cu, 0x23140u, 0x23144u, 0x1703Cu };
    const ULONG kVoteBits = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 23) | (1u << 7) | (1u << 8) | (1u << 12);
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    BOOLEAN ok = FALSE;
    ULONG stChip[2] = { 0, 0 };
    ULONG i, level = (Dbv > 2047u) ? 2047u : (ULONG)Dbv;
    UCHAR lsb = (UCHAR)(level & 0x07u);
    UCHAR msb = (UCHAR)((level >> 3) & 0xFFu);
    UCHAR blEn = (level > 0u) ? 0x5Fu : 0x1Fu;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);

    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        MmioW32(gcc, 0x52008u, MmioR32(gcc, 0x52008u) | kVoteBits);
        BOOLEAN clksOk = FALSE;
        for (ULONG t = 0; t < 500u && !clksOk; t++) {
            clksOk = TRUE;
            for (i = 0; i < 8u; i++) {
                ULONG v = MmioR32(gcc, kHalt[i]);
                if ((v & 0x80000000u) && !(v & 2u)) { clksOk = FALSE; break; }
            }
            if (!clksOk) KeStallExecutionProcessor(10u);
        }
        if (clksOk) {
            static BOOLEAN s_KtzInitDone = FALSE;
            ok = TRUE;
            for (i = 0; i < 2u; i++) {
                PHYSICAL_ADDRESS spa; spa.QuadPart = (LONGLONG)kSePa[i];
                volatile UCHAR *se = (volatile UCHAR *)MmMapIoSpaceEx(spa, 0x4000u, PAGE_READWRITE | PAGE_NOCACHE);
                if (se == NULL) { ok = FALSE; continue; }
                if (!s_KtzInitDone) {
                    /* Mainline sm8550-xiaomi-sheng.dts KTZ8866A/B init registers for smooth dimming */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x03u, 0xCDu, &stChip[i]); /* BL_CFG2 */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x14u, 0x44u, &stChip[i]); /* BL_DIMMING */
                }
                BOOLEAN w1, w2, w3;
                if (level == 0u) {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x04u, 0u, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x05u, 0u, &stChip[i]);
                } else {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x04u, lsb, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x05u, msb, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                }
                if (!(w1 && w2 && w3)) ok = FALSE;
                MmUnmapIoSpace((PVOID)se, 0x4000u);
            }
            if (ok) s_KtzInitDone = TRUE;
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }
    /* Publish in hardware write order. A partial dual-chip write is unknown. */
    InterlockedExchange(&g_AppliedDbv, ok ? (LONG)level : -1);
    KeReleaseMutex(&g_BacklightLock, FALSE);
    LogPrint("disp: sheng KTZ8866 backlight level=%u blEn=0x%02x ok=%u stA=0x%x stB=0x%x\n",
             level, (ULONG)blEn, ok ? 1u : 0u, stChip[0], stChip[1]);
    return ok;
}

static VOID DispApplyDbv(USHORT Dbv)
{
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && DispHwSetDbv(Dbv)) {
        return;
    }
    /* Defer elevated-IRQL writes or give a failed synchronous write one retry. */
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    }
}

static VOID DispRestoreDbv(BOOLEAN WasBlank)
{
    /* Blanking temporarily sets the target to zero. Keep an explicit zero on
     * an already active panel, even when its applied level is unknown. */
    if (!WasBlank && InterlockedCompareExchange(&g_TargetDbv, 0, 0) == 0) {
        return;
    }
    LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    USHORT dbv = g_PctToDbv[pct];
    InterlockedExchange(&g_TargetDbv, (LONG)dbv);
    DispApplyDbv(dbv);
}

static BOOLEAN ShengI2cReadReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR *OutVal)
{
    ULONG proto = (MmioR32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = MmioR32(Se, 0x0064u);
    ULONG st = 0;

    if (proto != 3u || (ifDis & 1u) != 0u || OutVal == NULL) {
        return FALSE;
    }
    if ((MmioR32(Se, 0x0048u) & 1u) == 0u) {
        MmioW32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (MmioR32(Se, 0x0278u) == 0u) {
        MmioW32(Se, 0x0278u, (5u << 20) | (11u << 10) | 22u);
    }
    MmioW32(Se, 0x0258u, 0u);
    MmioW32(Se, 0x0260u, 0x0007F8FEu);
    MmioW32(Se, 0x0264u, 0x000FFEFEu);
    MmioW32(Se, 0x0284u, 0x0007F8FEu);
    MmioW32(Se, 0x0288u, 0x000FFEFEu);
    MmioW32(Se, 0x0254u, 0u);
    MmioW32(Se, 0x080Cu, 0u);
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x026Cu, 1u);
    MmioW32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9) | (1u << 2));
    MmioW32(Se, 0x0700u, (ULONG)Reg);
    for (ULONG poll = 0; poll < 400u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        MmioW32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x0270u, 1u);
    MmioW32(Se, 0x0600u, (2u << 27) | ((ULONG)Addr << 9));
    st = 0;
    for (ULONG poll = 0; poll < 400u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        MmioW32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    if ((MmioR32(Se, 0x0804u) & 0x01FFFFFFu) == 0u) {
        return FALSE;
    }
    *OutVal = (UCHAR)(MmioR32(Se, 0x0780u) & 0xFFu);
    return TRUE;
}
#endif

static BOOLEAN DispI2cHub2Xfer(BOOLEAN IsWrite, UCHAR Addr, UCHAR Reg, UCHAR *Val)
{
#ifdef ADRENO_TARGET_UKE
    UNREFERENCED_PARAMETER(IsWrite);
    UNREFERENCED_PARAMETER(Addr);
    UNREFERENCED_PARAMETER(Reg);
    UNREFERENCED_PARAMETER(Val);
    return FALSE;
#else
    /* QUP0 SE2 / i2c_hub_2 (0x00988000): shared by KTZ8866B @ 0x11 and FSA4480 @ 0x42.
     * Serialized under g_BacklightLock with strict GCC clock-gate checks. */
    static const ULONG kHalt[3] = { 0x23140u, 0x23144u, 0x1703Cu };
    const ULONG kVoteBits = (1u << 7) | (1u << 8) | (1u << 12);
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    volatile UCHAR *se  = NULL;
    BOOLEAN ok = FALSE;

    if (Val == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL || !g_BacklightLockInit) {
        return FALSE;
    }
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        MmioW32(gcc, 0x52008u, MmioR32(gcc, 0x52008u) | kVoteBits);
        BOOLEAN clksOk = FALSE;
        for (ULONG t = 0; t < 500u && !clksOk; t++) {
            clksOk = TRUE;
            for (ULONG i = 0; i < 3u; i++) {
                ULONG v = MmioR32(gcc, kHalt[i]);
                if ((v & 0x80000000u) && !(v & 2u)) { clksOk = FALSE; break; }
            }
            if (!clksOk) KeStallExecutionProcessor(10u);
        }
        if (clksOk) {
            pa.QuadPart = 0x00988000LL;
            se = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x4000u, PAGE_READWRITE | PAGE_NOCACHE);
            if (se != NULL) {
                if (IsWrite) {
                    ok = ShengI2cWriteReg(se, Addr, Reg, *Val, NULL);
                } else {
                    ok = ShengI2cReadReg(se, Addr, Reg, Val);
                }
                MmUnmapIoSpace((PVOID)se, 0x4000u);
            }
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    return ok;
#endif
}

BOOLEAN DispI2cHub2ReadReg(UCHAR Addr, UCHAR Reg, UCHAR *OutVal)
{
    return DispI2cHub2Xfer(FALSE, Addr, Reg, OutVal);
}

BOOLEAN DispI2cHub2WriteReg(UCHAR Addr, UCHAR Reg, UCHAR Val)
{
    return DispI2cHub2Xfer(TRUE, Addr, Reg, &Val);
}

static KSTART_ROUTINE DispBrightThread;
static VOID DispBrightThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_BrightKick, &g_BrightStop };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        for (;;) {
#ifdef ADRENO_TARGET_UKE
            LONG target = InterlockedCompareExchange(&g_UkeTargetPct, 0, 0);
            LONG applied = InterlockedCompareExchange(&g_UkeAppliedPct, 0, 0);
            if (!g_DispStarted || target < 0 || target == applied) {
                break;
            }
            if (UkeBacklightSetPct((UCHAR)target)) {
                InterlockedExchange(&g_UkeAppliedPct, target);
            } else {
                break;
            }
#else
            LONG target = InterlockedCompareExchange(&g_TargetDbv, 0, 0);
            LONG applied = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
            if (!g_DispStarted || target < 0 || target == applied) {
                break;
            }
            if (!DispHwSetDbv((USHORT)target)) {
                break;
            }
#endif
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DispKickScanout(VOID)
{
    if (!g_DispStarted) {
        return;
    }
    InterlockedExchange(&g_ScanPending, 1);
    if (g_MpoFlush.Initialized) {
        KeSetEvent(&g_MpoFlush.Event, IO_NO_INCREMENT, FALSE);
    }
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanKickEvent, IO_VIDEO_INCREMENT, FALSE);
    } else {
        EngKickScanout();
    }
}

typedef struct _CLONE_SLICE_JOB {
    PUCHAR       Dst0;
    ULONG        Dst0W, Dst0H, Dst0Pitch;
    BOOLEAN      UseLut0;
    ULONG        Ox0, Oy0, Ow0, Oh0;
    PUCHAR       Dst1;
    ULONG        Dst1W, Dst1H, Dst1Pitch;
    ULONG        Ox1, Oy1, Ow1, Oh1;
    const UCHAR *Src;
    ULONG        SrcW, SrcH, SrcPitch;
    BOOLEAN      IsRgba;
    BOOLEAN      ForceAll0;
    BOOLEAN      ForceAll1;
    const ULONG *PrevDirtyBits;
    ULONG       *CurDirtyBits;
    ULONG        SyStart;
    ULONG        SyEnd;
    ULONG        OutDirtyRows;
    ULONG        OutDst1Rows;
} CLONE_SLICE_JOB;
static CLONE_SLICE_JOB          g_CloneSliceJob;

static VOID DispBlitCloneSlice(CLONE_SLICE_JOB *Job, ULONG *RowBuf);

static KSTART_ROUTINE DispCloneWorkerThread;
static VOID DispCloneWorkerThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_CloneKickEvent, &g_CloneStopEvent };
    NTSTATUS st;
    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        DispBlitCloneSlice(&g_CloneSliceJob, g_ScaleRowBuf2);
        KeSetEvent(&g_CloneDoneEvent, IO_VIDEO_INCREMENT, FALSE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KSTART_ROUTINE DispScanThread;
static VOID DispScanThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_ScanKickEvent, &g_ScanStopEvent };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
#ifndef ADRENO_TARGET_UKE
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
#endif
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        while (InterlockedCompareExchange(&g_ScanPending, 0, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispScanoutWork();
            if (InterlockedCompareExchange(&g_DpScanPending, 0, 0) != 0) {
                DispDpScanoutWork();
            }
        }
        while (InterlockedCompareExchange(&g_DpScanPending, 0, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispDpScanoutWork();
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KDEFERRED_ROUTINE ScanDpc;
static VOID ScanDpc(PKDPC Dpc, PVOID Ctx, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);

    if (g_DispStarted) {
        DispKickScanout();
    }
}

static VOID DispRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                    BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                    ULONG CtlFlushBefore, BOOLEAN HwCheck)
{
    /* Before recording a newer flip N+1, check if the previous pending flip N already
     * latched at hardware VBlank between the last software VSync tick and now.
     * Promoting N immediately prevents PresentId starvation during continuous 120 Hz
     * flips that arrive out-of-phase with the software VSync timer. */
    {
        LONG prevSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, g_ActiveFlushMask, FrameBeforeFlush, prevFrame)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
                PHYSICAL_ADDRESS prevCommAddr = g_CommittedFlipAddr;
                if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, prevSeq) == prevSeq) {
                    if (prevCommId != 0LL) {
                        InterlockedExchange64(&g_MpoLatchedPresentId, prevCommId);
                    }
                    g_LatchedFlipAddr = prevCommAddr;
                }
            }
        }
    }

    g_CommittedFlipAddr = PrimaryAddr;
    if (PresentId != 0ULL) {
        InterlockedExchange64(&g_MpoCommittedPresentId, (LONG64)PresentId);
    }
    if (HwAddrChanged) {
        LONG seq = InterlockedIncrement(&g_MpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_MpoSeqGen);
        }
        InterlockedExchange(&g_MpoFlushFrameCount, (LONG)FrameBeforeFlush);
        InterlockedExchange(&g_MpoFlushNeedsHwCheck, HwCheck ? 1 : 0);
        KeMemoryBarrier();
        InterlockedExchange(&g_MpoFlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0) == 0) {
        g_LatchedFlipAddr = PrimaryAddr;
        if (PresentId != 0ULL) {
            InterlockedExchange64(&g_MpoLatchedPresentId, (LONG64)PresentId);
        }
    }
}

static VOID DispMpoRecordLayerCommit(ULONG LayerIdx, ULONGLONG PresentId,
                                     A740_BO *NewBo,
                                     BOOLEAN HwChanged, ULONG FrameBeforeFlush,
                                     ULONG FrameAfterFlush,
                                     ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck)
{
    A740_MPO_LAYER_LATCH *st;
    if (LayerIdx >= DPU9_MPO_MAX_PLANES) {
        return;
    }
    st = &g_MpoLayerLatch[LayerIdx];
    {
        LONG prevSeq = InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&st->FlushFrameCount, 0, 0);
            ULONG prevMask = (ULONG)InterlockedCompareExchange(&st->FlushMask, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&st->NeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, prevMask ? prevMask : g_ActiveFlushMask,
                                         FrameBeforeFlush, prevFrame)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&st->CommittedPresentId, 0, 0);
                if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, prevSeq) == prevSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NULL);
                    LONG latchedAsid = InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoActiveScanBo[LayerIdx], latchedBo);
                    InterlockedExchange(&g_MpoActiveScanOwnerAsid[LayerIdx], latchedAsid);
                    InterlockedExchange64(&st->LatchedPresentId, prevCommId);
                    if (oldBo != latchedBo) {
                        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                        } else {
                            InterlockedExchange(&g_MpoScanReleased, 1);
                        }
                    }
                }
            }
        }
    }
    InterlockedExchange(&st->Active, 1);
    InterlockedExchange64(&st->CommittedPresentId, (LONG64)PresentId);
    if (HwChanged) {
        LONG seq = InterlockedIncrement(&g_MpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_MpoSeqGen);
        }
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NewBo);
        InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], NewBo ? (LONG)NewBo->OwnerAsid : 0);
        InterlockedExchange(&st->MissedVblanks, 0);
        InterlockedExchange(&st->FlushFrameCount, (LONG)FrameAfterFlush);
        InterlockedExchange(&st->FlushMask, (LONG)(FlushMask ? FlushMask : g_ActiveFlushMask));
        InterlockedExchange(&st->NeedsHwCheck, HwCheck ? 1 : 0);
        KeMemoryBarrier();
        InterlockedExchange(&st->FlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0) == 0) {
        A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
            (PVOID volatile *)&g_MpoActiveScanBo[LayerIdx], NewBo);
        InterlockedExchange(&g_MpoActiveScanOwnerAsid[LayerIdx], NewBo ? (LONG)NewBo->OwnerAsid : 0);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NULL);
        InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], 0);
        InterlockedExchange64(&st->LatchedPresentId, (LONG64)PresentId);
        if (oldBo != NewBo) {
            if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
            } else {
                InterlockedExchange(&g_MpoScanReleased, 1);
            }
        }
    }
    if (LayerIdx == 0u && HwChanged && NewBo != NULL && NewBo->IsCompositorBo) {
        MsmNotifyCompositorFlip();
    }
}

VOID DispLogMpoState(VOID)
{
    if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
        return;
    }
    LogPrint("disp: MPO3 state active=%ld commits=%u iflips=%u multi=%u stages=%u pipes=%u vsync0=%ld\n",
             InterlockedCompareExchange(&g_MpoActive, 0, 0),
             g_MpoHwCommitCount, g_MpoFastIflipCount, g_MpoMultiPlaneCommitCount,
             g_ActiveMpoPlan.stage_count, g_ActiveMpoPlan.pipe_count,
             InterlockedCompareExchange(&g_VsyncEnabledSrc[0], 0, 0));
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (g_MpoLayers[l].Touched || InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0) != 0) {
            LogPrint("disp:   L%u en=%u tch=%u pid=%llu latchAct=%ld comm=%lld latch=%lld pendSeq=%ld mask=0x%lx\n",
                     l, g_MpoLayers[l].Enabled ? 1u : 0u, g_MpoLayers[l].Touched ? 1u : 0u,
                     g_MpoLayers[l].PresentId,
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0),
                     InterlockedCompareExchange64(&g_MpoLayerLatch[l].CommittedPresentId, 0, 0),
                     InterlockedCompareExchange64(&g_MpoLayerLatch[l].LatchedPresentId, 0, 0),
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].FlushPendingSeq, 0, 0),
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].FlushMask, 0, 0));
        }
    }
}

static VOID DispPanelUpdateLatchesLocked(BOOLEAN VBlank)
{
    ULONG hwCtlFlush = 0u;
    ULONG hwCurFrame = 0u;
    BOOLEAN hwCanCheck = FALSE;
    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        IsG116GateOpenQuiet(g_DispCcVa)) {
        hwCtlFlush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
        hwCurFrame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
        hwCanCheck = TRUE;
    }

    /* Promote Committed -> Hardware-Latched ONLY after DPU9 VBlank actually latches
     * DPU_CTL_FLUSH (or INTF_1 frame counter advances), preventing DWM from overwriting
     * the active front buffer on an early software VSync timer tick or deferred fence wait. */
    LONG flushSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
    if (flushSeq != 0) {
        BOOLEAN latched = TRUE;

        if (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0) {
            ULONG flipFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            latched = hwCanCheck && a740_dpu_is_flip_latched(hwCtlFlush, g_ActiveFlushMask, hwCurFrame, flipFrame) ? TRUE : FALSE;
        }
        if (latched) {
            LONG64 commId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
            PHYSICAL_ADDRESS commAddr = g_CommittedFlipAddr;
            if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, flushSeq) == flushSeq) {
                InterlockedExchange64(&g_MpoLatchedPresentId, commId);
                g_LatchedFlipAddr = commAddr;
            }
        }
    }

    /* Per-layer MPO3 / Independent Flip hardware latch confirmation */
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        A740_MPO_LAYER_LATCH *st = &g_MpoLayerLatch[l];
        LONG lSeq = InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0);
        if (lSeq != 0) {
            BOOLEAN latched = TRUE;

            if (InterlockedCompareExchange(&st->NeedsHwCheck, 0, 0) != 0) {
                ULONG flipFrame = (ULONG)InterlockedCompareExchange(&st->FlushFrameCount, 0, 0);
                ULONG fMask = (ULONG)InterlockedCompareExchange(&st->FlushMask, 0, 0);
                latched = hwCanCheck && a740_dpu_is_flip_latched(hwCtlFlush, fMask ? fMask : g_ActiveFlushMask,
                                                   hwCurFrame, flipFrame) ? TRUE : FALSE;
                /* Count the fourth missed VBlank once. Never promote a pending
                 * BO on a software timer while CTL_FLUSH is still asserted. */
                if (VBlank && !latched && InterlockedIncrement(&st->MissedVblanks) == 4) {
                    InterlockedIncrement(&g_MpoFlush.DelayedLatches);
                }
            }
            if (latched) {
                LONG64 commId = InterlockedCompareExchange64(&st->CommittedPresentId, 0, 0);
                if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, lSeq) == lSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
                    LONG latchedAsid = InterlockedExchange(&g_MpoPendingScanOwnerAsid[l], 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoActiveScanBo[l], latchedBo);
                    InterlockedExchange(&g_MpoActiveScanOwnerAsid[l], latchedAsid);
                    if (oldBo != latchedBo) {
                        InterlockedExchange(&g_MpoScanReleased, 1);
                    }
                    InterlockedExchange64(&st->LatchedPresentId, commId);
                }
            }
        }
    }
    /* Re-snapshot in the worker. Never retain allocation pointers across a
     * deferred commit, and never wake a retry for a superseded frame. */
    if (VBlank && hwCanCheck && !g_DisplayBlank && !g_DispLowPower && g_MpoActive &&
        InterlockedCompareExchange(&g_MpoFlush.RetrySeq, 0, 0) != 0) {
        LONG retry = InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
        if (a740_mpo_retry_current(retry, InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0),
                                   InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0))) {
            InterlockedExchange(&g_ScanPending, 1);
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
}

static BOOLEAN VsyncNotifyRoutine(PVOID Ctx)
{
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 mpoInfo[4];
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || g_DispDxgk.DeviceHandle == NULL) {
        return FALSE;
    }
    LARGE_INTEGER qFreq = { 0 };
    LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
    InterlockedExchange64(&g_LastVsyncQpc, qNow.QuadPart);

    KIRQL flipIrql;
    if (DispTryLockPanel(&flipIrql)) {
        DispPanelUpdateLatchesLocked(TRUE);
        DispUnlockPanel(flipIrql);
    }

    BOOLEAN notified = FALSE;
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    BOOLEAN t0En = (BOOLEAN)(t0Src >= 0 && t0Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t0Src], 0, 0) != 0);

    if (t0En) {
        RtlZeroMemory(&d, sizeof(d));
        if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
            UINT outCnt = 0u;
            RtlZeroMemory(mpoInfo, sizeof(mpoInfo));
            for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
                if (InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0) != 0) {
                    ULONGLONG lId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoLayerLatch[l].LatchedPresentId, 0, 0);
                    mpoInfo[outCnt].LayerIndex = (DWORD)l;
                    mpoInfo[outCnt].PresentId = lId;
                    mpoInfo[outCnt].Flags.Value = 0u;
                    outCnt++;
                }
            }
            if (outCnt == 0u) {
                /* Fallback before first multi-plane commit completes */
                ULONGLONG latchedId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoLatchedPresentId, 0, 0);
                mpoInfo[0].LayerIndex = (DWORD)g_MpoLayerIds[0];
                mpoInfo[0].PresentId = latchedId;
                mpoInfo[0].Flags.Value = 0u;
                outCnt = 1u;
            }
            d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
            d.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0;
            d.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
            d.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = outCnt;
            d.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = mpoInfo;
            ULONGLONG gpuCounter;
            BOOLEAN gpuClock = HwReadGpuTimestamp(&gpuCounter);
            LARGE_INTEGER qpcFrequency = { 0 };
            if (!gpuClock) (void)KeQueryPerformanceCounter(&qpcFrequency);
            d.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = gpuClock ? 19200000ULL : (ULONGLONG)qpcFrequency.QuadPart;
            d.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = gpuClock ? gpuCounter : (ULONGLONG)g_LastVsyncQpc;
        } else {
            d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
            d.CrtcVsync.VidPnTargetId = 0;
            d.CrtcVsync.PhysicalAddress = (g_LatchedFlipAddr.QuadPart != 0) ? g_LatchedFlipAddr
                                        : ((g_CommittedFlipAddr.QuadPart != 0) ? g_CommittedFlipAddr : g_FlipAddr);
        }
        g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &d);
        notified = TRUE;
    }
    if (notified) {
        g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    }
    return notified;
}

static ULONG DispDpFlipMask(VOID)
{
#ifdef ADRENO_TARGET_UKE
    return DPU_FLUSH_DMA0;
#else
    return DPU_FLUSH_VIG2 | (g_DpActiveDualLm ? DPU_FLUSH_VIG3 : 0u);
#endif
}

static VOID DispDpRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                      BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                      ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck,
                                      A740_BO *NewBo, BOOLEAN UpdateScanBo)
{
    if (UpdateScanBo && HwCheck) {
        DispNoteConsumer(NewBo);
        a740_scan_arm(&g_DpScan, NewBo ? NewBo->ScanId : 0, CtlFlushBefore,
                      HwAddrChanged ? FlushMask : 0u);
    }
    /* Mirror Target 0 DispRecordCommittedFlip for Target 1 (External DP INTF_0 / CTL_2):
     * promote an already-latched prior flip N before recording N+1, then gate N+1 behind
     * hardware CTL2_FLUSH clear / INTF_0 frame-counter advance so DWM/clients never overwrite
     * an actively scanning DP front buffer (eliminates fullscreen/overlay flicker). */
    {
        LONG prevSeq = InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&g_DpMpoFlushFrameCount, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&g_DpMpoFlushNeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, FlushMask, FrameBeforeFlush, prevFrame)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&g_DpMpoCommittedPresentId, 0, 0);
                PHYSICAL_ADDRESS prevCommAddr = g_DpCommittedAddr;
                if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, prevSeq) == prevSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_DpPendingScanBo, NULL);
                    LONG latchedAsid = InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_DpActiveScanBo, latchedBo);
                    InterlockedExchange(&g_DpActiveScanOwnerAsid, latchedAsid);
                    if (prevCommId != 0LL) {
                        InterlockedExchange64(&g_DpMpoLatchedPresentId, prevCommId);
                    }
                    g_DpLatchedAddr = prevCommAddr;
                    InterlockedExchange(&g_DpMpoPendingTicks, 0);
                    if (oldBo != latchedBo) {
                        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                        } else {
                            InterlockedExchange(&g_MpoScanReleased, 1);
                        }
                    }
                }
            }
        }
    }

    g_DpCommittedAddr = PrimaryAddr;
    if (PresentId != 0ULL) {
        InterlockedExchange64(&g_DpMpoCommittedPresentId, (LONG64)PresentId);
    }
    if (HwAddrChanged) {
        LONG seq = InterlockedIncrement(&g_DpMpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_DpMpoSeqGen);
        }
        if (UpdateScanBo) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NewBo);
            InterlockedExchange(&g_DpPendingScanOwnerAsid, NewBo ? (LONG)NewBo->OwnerAsid : 0);
        }
        InterlockedExchange(&g_DpMpoFlushFrameCount, (LONG)FrameBeforeFlush);
        InterlockedExchange(&g_DpMpoFlushNeedsHwCheck, HwCheck ? 1 : 0);
        KeMemoryBarrier();
        InterlockedExchange(&g_DpMpoFlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0) == 0) {
        if (UpdateScanBo) {
            A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                (PVOID volatile *)&g_DpActiveScanBo, NewBo);
            InterlockedExchange(&g_DpActiveScanOwnerAsid, NewBo ? (LONG)NewBo->OwnerAsid : 0);
            InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
            InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
            if (oldBo != NewBo) {
                if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                    KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                } else {
                    InterlockedExchange(&g_MpoScanReleased, 1);
                }
            }
        }
        g_DpLatchedAddr = PrimaryAddr;
        if (PresentId != 0ULL) {
            InterlockedExchange64(&g_DpMpoLatchedPresentId, (LONG64)PresentId);
        }
    }
    if (UpdateScanBo && HwAddrChanged && NewBo != NULL && NewBo->IsCompositorBo) {
        MsmNotifyCompositorFlip();
    }
}

static BOOLEAN DpVsyncNotifyRoutine(PVOID Ctx)
{
    LARGE_INTEGER qFreq = { 0 };
    LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN t1En = (BOOLEAN)(t1Src >= 0 && t1Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t1Src], 0, 0) != 0);
    LONG dpFlushSeq;

    UNREFERENCED_PARAMETER(Ctx);
    if (!t1En || !g_DispStarted || g_DispDxgk.DxgkCbNotifyInterrupt == NULL) {
        return FALSE;
    }

    /* Promote Committed -> Hardware-Latched ONLY after DPU9 INTF_0 VBlank latches
     * CTL2_FLUSH (or INTF_0 frame counter advances), matching Target 0 VsyncNotifyRoutine. */
    dpFlushSeq = InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0);
    if (dpFlushSeq != 0) {
        BOOLEAN latched = TRUE;

        if (InterlockedCompareExchange(&g_DpMpoFlushNeedsHwCheck, 0, 0) != 0 &&
            InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_MdpVa != NULL && g_DispCcVa != NULL &&
            IsG116GateOpenQuiet(g_DispCcVa)) {
            ULONG dpFlushMask = DispDpFlipMask();
            ULONG ctlFlush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
            ULONG curFrame = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
            ULONG flipFrame = (ULONG)InterlockedCompareExchange(&g_DpMpoFlushFrameCount, 0, 0);
            latched = a740_dpu_is_flip_latched(ctlFlush, dpFlushMask, curFrame, flipFrame) ? TRUE : FALSE;
        }
        if (latched) {
            LONG64 commId = InterlockedCompareExchange64(&g_DpMpoCommittedPresentId, 0, 0);
            PHYSICAL_ADDRESS commAddr = g_DpCommittedAddr;
            if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, dpFlushSeq) == dpFlushSeq) {
                A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                    (PVOID volatile *)&g_DpPendingScanBo, NULL);
                LONG latchedAsid = InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
                A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                    (PVOID volatile *)&g_DpActiveScanBo, latchedBo);
                InterlockedExchange(&g_DpActiveScanOwnerAsid, latchedAsid);
                if (oldBo != latchedBo) {
                    InterlockedExchange(&g_MpoScanReleased, 1);
                }
                InterlockedExchange64(&g_DpMpoLatchedPresentId, commId);
                g_DpLatchedAddr = commAddr;
            }
        }
        InterlockedExchange(&g_DpDirectFlipBusy, 0);
    }

    DXGKARGCB_NOTIFY_INTERRUPT_DATA dpV;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 dpMpoInfo[4];
    RtlZeroMemory(&dpV, sizeof(dpV));
    if (InterlockedCompareExchange(&g_DpMpoActive, 0, 0) != 0) {
        LONG dcnt = InterlockedCompareExchange(&g_DpMpoPlaneCount, 0, 0);
        ULONGLONG dLatchId = (ULONGLONG)InterlockedCompareExchange64(&g_DpMpoLatchedPresentId, 0, 0);
        if (dcnt < 1) dcnt = 1;
        if (dcnt > 4) dcnt = 4;
        RtlZeroMemory(dpMpoInfo, sizeof(dpMpoInfo));
        for (LONG i = 0; i < dcnt; i++) {
            dpMpoInfo[i].LayerIndex = (DWORD)g_DpMpoLayerIds[i];
            dpMpoInfo[i].PresentId = (i == 0) ? dLatchId : g_DpMpoPresentIds[i];
            dpMpoInfo[i].Flags.Value = 0u;
        }
        dpV.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 1u;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = (UINT)dcnt;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = dpMpoInfo;
        ULONGLONG gpuCounter;
        BOOLEAN gpuClock = HwReadGpuTimestamp(&gpuCounter);
        LARGE_INTEGER qpcFrequency = { 0 };
        if (!gpuClock) (void)KeQueryPerformanceCounter(&qpcFrequency);
        dpV.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = gpuClock ? 19200000ULL : (ULONGLONG)qpcFrequency.QuadPart;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = gpuClock ? gpuCounter : (ULONGLONG)qNow.QuadPart;
    } else {
        dpV.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
        dpV.CrtcVsync.VidPnTargetId = 1u;
        dpV.CrtcVsync.PhysicalAddress = (g_DpLatchedAddr.QuadPart != 0) ? g_DpLatchedAddr
                                      : ((g_DpCommittedAddr.QuadPart != 0) ? g_DpCommittedAddr : g_DpFlipAddr);
    }
    g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &dpV);
    g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    return TRUE;
}

static LONGLONG DispComputeNextDpVsyncDelay100ns(BOOLEAN InitialSnap)
{
    UINT hTot = g_DpCommitTiming.h_active + g_DpCommitTiming.h_blank;
    UINT vTot = g_DpCommitTiming.v_active + g_DpCommitTiming.v_blank;
    UINT vAct = g_DpCommitTiming.v_active;
    UINT pclkKhz = g_DpCommitTiming.pixel_clk_khz;
    UINT dpHz = (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u)
              ? g_DpCommitTiming.refresh_hz : 60u;
    LONGLONG basePeriod = (hTot > 0u && vTot > 0u && pclkKhz > 0u)
                        ? (LONGLONG)(((ULONGLONG)hTot * (ULONGLONG)vTot * 10000ULL) / (ULONGLONG)pclkKhz)
                        : (10000000LL / (LONGLONG)dpHz);
    if (basePeriod < 25000LL) basePeriod = 25000LL;     /* <= 400 Hz cap */
    if (basePeriod > 500000LL) basePeriod = 500000LL;   /* >= 20 Hz floor */

    /* Phase-lock Target 1 VSync ~0.55 ms AFTER line 0 hardware VSync / CTL2_FLUSH latch.
     * On 1080p@144Hz (vTot=1125, 6.17 us/line), VBP alone (vStart-4 ~= 37 lines = 0.23 ms)
     * is narrower than Windows ExSetTimer jitter (+/-0.35-0.45 ms), so early wakeups fired
     * before line 0, found CTL2_FLUSH unlatched, and stalled dxgkrnl for 1-2 extra VBlanks.
     * Targeting max(vStart - 4, ~8% of vTot) (~line 90 = 0.55 ms on 1080p@144Hz) guarantees
     * curLine > 0 after hardware latch on every single VSync tick while leaving >91% of the
     * frame for DWM/app flips. */
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa) &&
        vAct > 0u && vTot > vAct && vTot <= 6000u) {
        ULONG curLine = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_LINE_COUNT);
        if (curLine < vTot) {
            UINT vStart = (g_DpCommitTiming.v_blank > g_DpCommitTiming.v_front_porch)
                        ? (g_DpCommitTiming.v_blank - g_DpCommitTiming.v_front_porch) : 0u;
            ULONG vbpLine = (vStart >= 8u) ? (vStart - 4u)
                          : ((vStart >= 2u) ? (vStart / 2u) : 1u);
            ULONG safeLine = (ULONG)(((ULONGLONG)vTot * 5500u + basePeriod - 1) / basePeriod);
            if (safeLine > (vTot / 4u)) safeLine = vTot / 4u;
            ULONG targetLine = (vbpLine > safeLine) ? vbpLine : safeLine;
            if (InitialSnap) {
                ULONG linesRem = (curLine < targetLine)
                               ? (targetLine - curLine)
                               : (vTot - curLine + targetLine);
                if (linesRem < (vTot / 4u)) {
                    linesRem += vTot;
                }
                return ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vTot;
            }
            LONG errLines = (LONG)curLine - (LONG)targetLine;
            LONG halfV = (LONG)(vTot / 2u);
            if (errLines > halfV) errLines -= (LONG)vTot;
            if (errLines < -halfV) errLines += (LONG)vTot;
            LONGLONG err100ns = ((LONGLONG)errLines * basePeriod) / (LONGLONG)vTot;
            LONGLONG corr = err100ns / 2LL;
            LONGLONG maxCorr = basePeriod / 12LL;
            if (corr > maxCorr) corr = maxCorr;
            if (corr < -maxCorr) corr = -maxCorr;
            return basePeriod - corr;
        }
    }
    return basePeriod;
}

static BOOLEAN DispSoftwareVsyncNotify0(PVOID Context);
static BOOLEAN DispSoftwareVsyncNotify1(PVOID Context);

static VOID DispDpCloneVblankWake(VOID)
{
    KeSetEvent(&g_DpCloneLatchEvent, IO_NO_INCREMENT, FALSE);
    if (InterlockedExchange(&g_DpCloneRetry, 0) != 0 && g_DispStarted && g_DpActive && g_DpVisible) {
        InterlockedExchange(&g_DpScanPending, 1);
        DispKickScanout();
    }
}

static EXT_CALLBACK DpVsyncTimerCb;
static VOID DpVsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_DpVsyncEnabled, 0, 0) == 0) {
        return;
    }
    DispDpCloneVblankWake();
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, DispSoftwareVsyncNotify1, NULL, 0, &ret);
    }
    MsmNotifyScanout();
    if (g_MpoScanReleaseEvtInit &&
        (InterlockedExchange(&g_MpoScanReleased, 0) != 0 ||
         InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0)) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_DpVsyncTimer != NULL && InterlockedCompareExchange(&g_DpVsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONGLONG delay100ns = DispComputeNextDpVsyncDelay100ns(FALSE);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_DpVsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static LONGLONG DispComputeNextVsyncDelay100ns(LONG Hz, BOOLEAN InitialSnap)
{
    /* Exact panel period: 144Hz (htotal=627 -> 143.92Hz = 69480), 120Hz (83333), 60Hz (166667) */
    LONGLONG basePeriod = (Hz >= 135) ? 69480LL : ((Hz >= 100) ? 83333LL : 166667LL);

    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG vtotal = g_IntfVtotal;
        ULONG vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        if (vtotal > vAct && vtotal <= 6000u) {
            ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (curLine < vtotal) {
                /* Lock software VSync to line 120 inside VBP (hardware VSync edge & CTL_FLUSH
                 * latch occur at line 0; active scanout starts at line 140). Firing ~0.40-0.45 ms
                 * after line 0 keeps curLine > 0 even under +/-0.35 ms OS timer jitter while
                 * still completing before active scanout, and the continuous signed phase loop
                 * eliminates the discontinuous vtotal/8 cliff stutter at 60/120/144 Hz. */
                const ULONG targetLine = 120u;
                if (InitialSnap) {
                    ULONG linesRem = (curLine < targetLine)
                                   ? (targetLine - curLine)
                                   : (vtotal - curLine + targetLine);
                    if (linesRem < (vtotal / 4u)) {
                        linesRem += vtotal;
                    }
                    return ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vtotal;
                }
                LONG errLines = (LONG)curLine - (LONG)targetLine;
                LONG halfV = (LONG)(vtotal / 2u);
                if (errLines > halfV) errLines -= (LONG)vtotal;
                if (errLines < -halfV) errLines += (LONG)vtotal;
                LONGLONG err100ns = ((LONGLONG)errLines * basePeriod) / (LONGLONG)vtotal;
                LONGLONG corr = err100ns / 2LL; /* smooth K=0.5 proportional phase lock */
                LONGLONG maxCorr = basePeriod / 12LL; /* +/-8.3% max slew */
                if (corr > maxCorr) corr = maxCorr;
                if (corr < -maxCorr) corr = -maxCorr;
                return basePeriod - corr;
            }
        }
    }
    return basePeriod;
}

static EXT_CALLBACK MpoScanWaitTimerCb;
static VOID MpoScanWaitTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
}

static EXT_CALLBACK MpoFlushTimerCb;
static VOID MpoFlushTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);
    if (g_MpoFlush.Initialized) {
        KeSetEvent(&g_MpoFlush.Event, IO_NO_INCREMENT, FALSE);
    }
}

static EXT_CALLBACK VsyncTimerCb;
static VOID VsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) == 0) {
        return;
    }
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, DispSoftwareVsyncNotify0, NULL, 0, &ret);
    }
    MsmNotifyScanout();
    if (g_MpoScanReleaseEvtInit &&
        (InterlockedExchange(&g_MpoScanReleased, 0) != 0 ||
         InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0)) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    if (g_MpoFlush.Initialized) {
        KeSetEvent(&g_MpoFlush.Event, IO_NO_INCREMENT, FALSE);
    }
    /* Re-arm one-shot high-res timer phase-locked to hardware DPU9 INTF_1 VBlank */
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
        LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, FALSE);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

#ifdef ADRENO_TARGET_UKE
/* Message 0 and the DPU line may have different interrupt locks and DIRQLs.
 * Hold this short lock at HIGH_LEVEL for IRQ MMIO and state only. The display
 * spin lock, WDDM callbacks, DPC delivery, and timer APIs run outside it. */
static volatile LONG g_WaveLock;
static volatile LONG g_WaveVblank;
static BOOLEAN g_WaveStopping; /* g_VsyncLock */
static A740_VBLANK g_WaveTarget[2];
static volatile LONG g_WaveMode[2];
static ULONG g_WaveReason[2];
static ULONG g_WaveEligible;
static volatile LONG g_WavePanelOff;
static ULONG g_WaveOwned;
static ULONG g_WaveDeferredMask;
static volatile LONG g_WaveNotifyMask;
static LONGLONG g_WaveLastNotify[2]; /* serialized by DxgkCbSynchronizeExecution(0) */
static BOOLEAN g_WaveLastWasHw[2];
static LONGLONG g_WaveQpcFrequency;
static KDPC g_WaveDpc;
static KDPC g_WaveWakeDpc;
static KEVENT g_WaveWake;
static KEVENT g_WaveStop;
static HANDLE g_WaveThread;

static const ULONG kWaveIrq[2] = { UKE_DPU_INTF1_VSYNC, UKE_DPU_INTF0_VSYNC };
static const ULONG kWaveFrame[2] = { DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG,
                                    DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT };
static const PCSTR kWaveModeName[] = { "off", "software", "probe", "hardware", "fallback" };
enum { WaveNoFailure, WaveTimeout, WaveStickyLevel, WaveRepeatedFrame, WaveRegisterUnavailable };
static const PCSTR kWaveReasonName[] = { "none", "timeout", "sticky-level", "repeated-frame", "register-unavailable" };

static KIRQL DispWaveLock(VOID)
{
    KIRQL oldIrql;
    KeRaiseIrql(HIGH_LEVEL, &oldIrql);
    while (InterlockedCompareExchange(&g_WaveLock, 1, 0) != 0) {
        YieldProcessor();
    }
    return oldIrql;
}

static VOID DispWaveUnlock(KIRQL OldIrql)
{
    InterlockedExchange(&g_WaveLock, 0);
    KeLowerIrql(OldIrql);
}

static BOOLEAN DispWaveMmioReady(VOID)
{
    return !g_Panel.MmioBlocked && g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa);
}

static VOID DispWaveReleaseIrqLocked(ULONG Mask, BOOLEAN MmioReady)
{
    ULONG owned = Mask & g_WaveOwned;
    g_WaveOwned &= ~owned;
    g_WaveDeferredMask |= owned;
    if (g_WaveDeferredMask != 0u && MmioReady) {
        ULONG enabled = MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
        if (enabled != MAXULONG) {
            if (enabled & g_WaveDeferredMask) {
                MmioW32(g_MdpVa, UKE_DPU_INTR_ENABLE, enabled & ~g_WaveDeferredMask);
                enabled = MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
            }
            if (enabled != MAXULONG && (enabled & g_WaveDeferredMask) == 0u) {
                MmioW32(g_MdpVa, UKE_DPU_INTR_CLEAR, g_WaveDeferredMask);
                (void)MmioR32(g_MdpVa, UKE_DPU_INTR_STATUS);
                g_WaveDeferredMask = 0;
            }
        }
    }
}

static VOID DispWavePublishLocked(ULONG Target, ULONG Reason)
{
    g_WaveReason[Target] = Reason;
    if (g_WaveTarget[Target].mode != A740_VBLANK_HARDWARE) {
        InterlockedAnd(&g_WaveNotifyMask, (LONG)~(1u << Target));
    }
    InterlockedExchange(&g_WaveMode[Target], (LONG)g_WaveTarget[Target].mode);
}

static BOOLEAN DispWaveDeliver(ULONG Target, BOOLEAN Hardware)
{
    A740_VBLANK_MODE mode = (A740_VBLANK_MODE)InterlockedCompareExchange(&g_WaveMode[Target], 0, 0);
    if (Hardware ? mode != A740_VBLANK_HARDWARE : !A740VblankUsesSoftware(mode)) {
        return FALSE;
    }

    LONGLONG now = KeQueryPerformanceCounter(NULL).QuadPart;
    ULONG hz = Target == 0 ? (ULONG)g_TargetHz : g_DpCommitTiming.refresh_hz;
    if (hz < 24u || hz > 360u) {
        hz = 60u;
    }
    /* Avoid publishing both the software tick and the hardware edge of the
     * same frame when changing producers. Both use the original notify path. */
    if (g_WaveLastNotify[Target] != 0 && g_WaveLastWasHw[Target] != Hardware &&
        now - g_WaveLastNotify[Target] < g_WaveQpcFrequency / (2u * hz)) {
        return FALSE;
    }
    BOOLEAN notified = Target == 0 ? VsyncNotifyRoutine(NULL) : DpVsyncNotifyRoutine(NULL);
    if (notified) {
        g_WaveLastNotify[Target] = now;
        g_WaveLastWasHw[Target] = Hardware;
        if (Hardware) {
            KIRQL irql = DispWaveLock();
            A740VblankDelivered(&g_WaveTarget[Target], (uint64_t)now,
                                (uint64_t)g_WaveQpcFrequency * A740_VBLANK_WATCH_MS / 1000u);
            DispWaveUnlock(irql);
        } else if (mode == A740_VBLANK_FAILED) {
            KIRQL irql = DispWaveLock();
            int first = A740VblankFallbackDelivered(&g_WaveTarget[Target], (uint64_t)now);
            DispWaveUnlock(irql);
            if (first) KeInsertQueueDpc(&g_WaveWakeDpc, NULL, NULL);
        }
    }
    return notified;
}

static BOOLEAN DispWaveNotifySync(PVOID Context)
{
    ULONG mask = (ULONG)InterlockedExchange(&g_WaveNotifyMask, 0);
    BOOLEAN notified = FALSE;
    UNREFERENCED_PARAMETER(Context);
    for (ULONG target = 0; target < RTL_NUMBER_OF(g_WaveTarget); ++target) {
        if (mask & (1u << target)) {
            notified |= DispWaveDeliver(target, TRUE);
        }
    }
    return notified;
}

static KDEFERRED_ROUTINE DispWaveDpc;
static VOID DispWaveDpc(PKDPC Dpc, PVOID Context, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);
    LONG notifyMask = InterlockedCompareExchange(&g_WaveNotifyMask, 0, 0);
    if (g_WaveVblank && notifyMask != 0) {
        if (notifyMask & (1u << 1)) DispDpCloneVblankWake();
        BOOLEAN notified;
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(g_DispDxgk.DeviceHandle,
                                                  DispWaveNotifySync, NULL, 0, &notified);
    }
    if (g_MpoScanReleaseEvtInit &&
        (InterlockedExchange(&g_MpoScanReleased, 0) != 0 ||
         InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0)) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    if (g_MpoFlush.Initialized && (notifyMask & 1) != 0) {
        KeSetEvent(&g_MpoFlush.Event, IO_NO_INCREMENT, FALSE);
    }
}

static KDEFERRED_ROUTINE DispWaveWakeDpc;

static VOID DispWaveWakeDpc(PKDPC Dpc, PVOID Context, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);
    KeSetEvent(&g_WaveWake, IO_NO_INCREMENT, FALSE);
}

BOOLEAN DispVblankIsr(ULONG Message, ULONG ActiveLines)
{
    if (!g_WaveVblank) {
        return FALSE;
    }
    uint64_t now = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
    KIRQL irql = DispWaveLock();
    ULONG pending = 0;
    BOOLEAN changed = FALSE;
    BOOLEAN notify = FALSE;
    if (g_WaveVblank && g_WaveOwned != 0u && DispWaveMmioReady()) {
        ULONG enabled = MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
        ULONG status = MmioR32(g_MdpVa, UKE_DPU_INTR_STATUS);
        pending = A740VblankPending(status, enabled, g_WaveOwned);
        ULONG sticky = 0;
        if (pending != 0u) {
            MmioW32(g_MdpVa, UKE_DPU_INTR_CLEAR, pending);
            ULONG after = MmioR32(g_MdpVa, UKE_DPU_INTR_STATUS);
            if (after != MAXULONG && (after & pending) != 0u) {
                MmioW32(g_MdpVa, UKE_DPU_INTR_CLEAR, after & pending);
                after = MmioR32(g_MdpVa, UKE_DPU_INTR_STATUS);
            }
            sticky = after & pending;
        }
        for (ULONG target = 0; target < RTL_NUMBER_OF(g_WaveTarget); ++target) {
            ULONG bit = kWaveIrq[target];
            if (!(pending & bit)) {
                continue;
            }
            A740_VBLANK *v = &g_WaveTarget[target];
            v->lastIrql = irql;
            v->lastMessage = Message;
            v->activeLines = ActiveLines;
            A740_VBLANK_MODE before = v->mode;
            ULONG reason = WaveNoFailure;
            if (sticky & bit) {
                (void)A740VblankFail(v);
                reason = WaveStickyLevel;
            } else {
                ULONG frame = MmioR32(g_MdpVa, kWaveFrame[target]);
                if (A740VblankPulse(v, frame, now, (uint64_t)g_WaveQpcFrequency * A740_VBLANK_WATCH_MS / 1000u)) {
                    InterlockedOr(&g_WaveNotifyMask, (LONG)(1u << target));
                    notify = TRUE;
                }
                if (v->mode == A740_VBLANK_FAILED) {
                    reason = v->repeated >= 3u ? WaveRepeatedFrame : WaveTimeout;
                }
            }
            if (v->mode == A740_VBLANK_FAILED) {
                DispWaveReleaseIrqLocked(bit, TRUE);
            }
            if (v->mode != before) {
                DispWavePublishLocked(target, reason);
                changed = TRUE;
            }
        }
    }
    DispWaveUnlock(irql);
    if (changed) {
        KeInsertQueueDpc(&g_WaveWakeDpc, NULL, NULL);
    }
    if (notify) {
        KeInsertQueueDpc(&g_WaveDpc, NULL, NULL);
    }
    return pending != 0u;
}

/* g_VsyncLock serializes timer cancellation/arming against the software
 * callbacks and against topology/power changes. The ISR only publishes modes. */
static VOID DispWaveApplyTimersLocked(BOOLEAN Rearm)
{
    PEX_TIMER timers[] = { g_VsyncTimer, g_DpVsyncTimer };
    volatile LONG *flags[] = { &g_VsyncEnabled, &g_DpVsyncEnabled };
    for (ULONG target = 0; target < RTL_NUMBER_OF(timers); ++target) {
        A740_VBLANK_MODE mode = (A740_VBLANK_MODE)InterlockedCompareExchange(&g_WaveMode[target], 0, 0);
        BOOLEAN software = A740VblankUsesSoftware(mode) != 0;
        LONG was = InterlockedExchange(flags[target], software ? 1 : 0);
        if (!software) {
            if (was) {
                (void)ExCancelTimer(timers[target], NULL);
            }
        } else if (!was || Rearm) {
            EXT_SET_PARAMETERS params;
            LONGLONG delay = mode == A740_VBLANK_FAILED ? 1 :
                (target == 0 ? DispComputeNextVsyncDelay100ns(g_TargetHz, TRUE) :
                               DispComputeNextDpVsyncDelay100ns(TRUE));
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(timers[target], -delay, 0, &params);
        }
    }
}

static VOID DispWaveArmIrqLocked(ULONG Target, ULONG Enabled)
{
    ULONG bit = kWaveIrq[Target];
    NT_ASSERT(!(Enabled & bit) && !(g_WaveDeferredMask & bit));
    g_WaveOwned |= bit;
    MmioW32(g_MdpVa, UKE_DPU_INTR_CLEAR, bit);
    MmioW32(g_MdpVa, UKE_DPU_INTR_ENABLE, Enabled | bit);
    (void)MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
}

static VOID DispWaveConfigureLocked(ULONG Requested, BOOLEAN Rearm)
{
    uint64_t now = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
    KIRQL irql = DispWaveLock();
    BOOLEAN ready = DispWaveMmioReady();
    ULONG eligible = (g_IntfTimingValid ? 1u : 0u) | (g_DpActive != 0 ? 2u : 0u);
    DispWaveReleaseIrqLocked(0, ready);
    for (ULONG target = 0; target < RTL_NUMBER_OF(g_WaveTarget); ++target) {
        ULONG mask = 1u << target;
        A740_VBLANK *v = &g_WaveTarget[target];
        ULONG reason = WaveNoFailure;
        if (!(Requested & mask)) {
            if (v->mode == A740_VBLANK_OFF) {
                continue;
            }
            DispWaveReleaseIrqLocked(kWaveIrq[target], ready);
            A740VblankStop(v);
        } else if (v->mode == A740_VBLANK_OFF || ((eligible ^ g_WaveEligible) & mask)) {
            DispWaveReleaseIrqLocked(kWaveIrq[target], ready);
            ULONG enabled = ready && (eligible & mask) ? MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE) : MAXULONG;
            BOOLEAN arm = !((enabled | g_WaveDeferredMask) & kWaveIrq[target]);
            A740VblankStart(v, arm, now, (uint64_t)g_WaveQpcFrequency * A740_VBLANK_PROBE_MS / 1000u);
            if (arm) {
                DispWaveArmIrqLocked(target, enabled);
            } else {
                reason = WaveRegisterUnavailable;
            }
        } else {
            continue;
        }
        DispWavePublishLocked(target, reason);
    }
    g_WaveEligible = eligible;
    DispWaveUnlock(irql);
    DispWaveApplyTimersLocked(Rearm);
    KeSetEvent(&g_WaveWake, IO_NO_INCREMENT, FALSE);
}

static KSTART_ROUTINE DispWaveThread;
static VOID DispWaveThread(PVOID Context)
{
    PVOID waits[] = { &g_WaveStop, &g_WaveWake };
    A740_VBLANK logged[2] = { 0 };
    UNREFERENCED_PARAMETER(Context);

    while (KeReadStateEvent(&g_WaveStop) == 0) {
        uint64_t deadline = 0;
        A740_VBLANK snapshot[2];
        ULONG reasons[2];
        ULONG enabledAtExpiry[2] = { 0 }, statusAtExpiry[2] = { 0 }, frameAtExpiry[2] = { 0 };
        BOOLEAN expired[2] = { FALSE };
        BOOLEAN checkedPending = FALSE;
        NTSTATUS pendingStatus = STATUS_NOT_FOUND;
        KIRQL vsIrql;
        KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
        uint64_t now = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
        KIRQL irql = DispWaveLock();
        BOOLEAN ready = DispWaveMmioReady();
        if (g_WaveDeferredMask != 0u && g_WaveVblank && !g_WaveStopping && !g_DispLowPower) {
            DispWaveReleaseIrqLocked(0, ready);
        }
        for (ULONG target = 0; target < RTL_NUMBER_OF(g_WaveTarget); ++target) {
            A740_VBLANK *v = &g_WaveTarget[target];
            if (A740VblankExpire(v, now)) {
                if (ready) {
                    expired[target] = TRUE;
                    enabledAtExpiry[target] = MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
                    statusAtExpiry[target] = MmioR32(g_MdpVa, UKE_DPU_INTR_STATUS);
                    frameAtExpiry[target] = MmioR32(g_MdpVa, kWaveFrame[target]);
                    v->pendingAtExpiry = target == 0u && !g_DpActive &&
                        g_WaveOwned == kWaveIrq[target] &&
                        A740VblankLostLine(v, kWaveIrq[target], enabledAtExpiry[target],
                                           statusAtExpiry[target], frameAtExpiry[target]) &&
                        HwDpuIrqPending();
                }
                DispWaveReleaseIrqLocked(kWaveIrq[target], ready);
                DispWavePublishLocked(target, WaveTimeout);
            }
            snapshot[target] = *v;
            reasons[target] = g_WaveReason[target];
            /* Only retry a lost line after software has delivered a VBlank.
             * Preserve the failed snapshot for diagnostics. The existing
             * timer runs until two distinct edges prove hardware is live. */
            if (v->mode == A740_VBLANK_FAILED && v->firstFallback && !v->reprobed &&
                ready && g_WaveVblank && !g_WaveStopping && !g_DispLowPower &&
                (g_WaveEligible & (1u << target)) &&
                (target == 0 ? !g_WavePanelOff && g_IntfTimingValid : g_DpActive != 0)) {
                ULONG enabled = MmioR32(g_MdpVa, UKE_DPU_INTR_ENABLE);
                if (!((enabled | g_WaveDeferredMask) & kWaveIrq[target]) &&
                    A740VblankReprobe(v, reasons[target] == WaveTimeout,
                                      MmioR32(g_MdpVa, kWaveFrame[target]), now,
                                      (uint64_t)g_WaveQpcFrequency * A740_VBLANK_PROBE_MS / 1000u)) {
                    /* The first software delivery separates the two samples.
                     * Only this panel may own MDSS and all sources must now
                     * be masked. Keep software timing until two new edges. */
                    if (snapshot[target].pendingAtExpiry && !g_DpActive &&
                        !enabled && !g_WaveOwned && !g_WaveDeferredMask) {
                        checkedPending = TRUE;
                        pendingStatus = HwClearStaleDpuPending();
                    }
                    DispWaveArmIrqLocked(target, enabled);
                    DispWavePublishLocked(target, WaveNoFailure);
                }
            }
            if (v->deadline != 0 && (deadline == 0 || v->deadline < deadline)) {
                deadline = v->deadline;
            }
        }
        DispWaveUnlock(irql);
        if (g_WaveVblank) {
            DispWaveApplyTimersLocked(FALSE);
        }
        KeReleaseSpinLock(&g_VsyncLock, vsIrql);

        if (checkedPending) {
            LogPrint("disp: MDSS masked rearm status=0x%08x\n", pendingStatus);
        }
        for (ULONG target = 0; target < RTL_NUMBER_OF(logged); ++target) {
            const A740_VBLANK *v = &snapshot[target];
            if (logged[target].mode != v->mode || logged[target].started != v->started ||
                logged[target].firstFallback != v->firstFallback) {
                LogPrint("disp: DPU VBlank target=%u mode=%s hw-count=%llu reason=%s "
                         "qpc=%llu freq=%lld start=%llu pulse=%llu delivered=%llu sw=%llu "
                         "frame=%u gate=%u blank=%ld low=%ld mpo=%ld committed=%ld retry=%ld\n",
                         target, kWaveModeName[v->mode], v->count, kWaveReasonName[reasons[target]],
                         now, g_WaveQpcFrequency, v->started, v->lastPulse, v->lastDelivery,
                         v->firstFallback, v->frame, ready ? 1u : 0u,
                         InterlockedCompareExchange(&g_DisplayBlank, 0, 0),
                         InterlockedCompareExchange(&g_DispLowPower, 0, 0),
                         InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0),
                         InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0),
                         InterlockedCompareExchange(&g_MpoFlush.RetrySeq, 0, 0));
                if (expired[target]) {
                    LogPrint("disp: MDSS before disarm target=%u enable=0x%x status=0x%x frame=%u\n",
                             target, enabledAtExpiry[target], statusAtExpiry[target], frameAtExpiry[target]);
                }
                if (logged[target].mode != v->mode &&
                    (v->mode == A740_VBLANK_HARDWARE || v->mode == A740_VBLANK_FAILED)) {
                    LogPrint("disp: MDSS last IRQ target=%u irql=%u msg=%u lines=0x%x\n",
                             target, v->lastIrql, v->lastMessage, v->activeLines);
                    HwLogDpuIrqState();
                }
                logged[target] = *v;
            }
        }
        LARGE_INTEGER timeout = { 0 };
        if (deadline != 0) {
            now = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
            if (deadline > now) {
                timeout.QuadPart = -(LONGLONG)((deadline - now) * 10000000ULL / (uint64_t)g_WaveQpcFrequency);
            }
        }
        (void)KeWaitForMultipleObjects(RTL_NUMBER_OF(waits), waits, WaitAny, Executive, KernelMode,
                                       FALSE, deadline != 0 ? &timeout : NULL, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DispWaveStart(BOOLEAN DpuLine)
{
    LARGE_INTEGER freq;
    OBJECT_ATTRIBUTES oa;
    if (!DpuLine || g_DispDxgk.DxgkCbSynchronizeExecution == NULL) {
        return;
    }
    (void)KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return;
    }
    g_WaveQpcFrequency = freq.QuadPart;
    g_WaveEligible = g_WaveOwned = g_WaveDeferredMask = 0;
    g_WavePanelOff = 0;
    g_WaveStopping = FALSE;
    g_WaveNotifyMask = 0;
    RtlZeroMemory(g_WaveTarget, sizeof(g_WaveTarget));
    RtlZeroMemory((PVOID)g_WaveMode, sizeof(g_WaveMode));
    RtlZeroMemory(g_WaveReason, sizeof(g_WaveReason));
    RtlZeroMemory(g_WaveLastNotify, sizeof(g_WaveLastNotify));
    KeInitializeDpc(&g_WaveDpc, DispWaveDpc, NULL);
    KeInitializeDpc(&g_WaveWakeDpc, DispWaveWakeDpc, NULL);
    KeInitializeEvent(&g_WaveWake, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_WaveStop, NotificationEvent, FALSE);
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS status = PsCreateSystemThread(&g_WaveThread, SYNCHRONIZE, &oa, NULL, NULL, DispWaveThread, NULL);
    if (NT_SUCCESS(status)) {
        InterlockedExchange(&g_WaveVblank, 1);
    }
    LogPrint("disp: DPU VBlank backend=%u worker-status=0x%08x\n", g_WaveVblank ? 1u : 0u, status);
}

static VOID DispWaveJoin(VOID)
{
    if (g_WaveThread != NULL) {
        KeSetEvent(&g_WaveStop, IO_NO_INCREMENT, FALSE);
        (void)ZwWaitForSingleObject(g_WaveThread, FALSE, NULL);
        ZwClose(g_WaveThread);
        g_WaveThread = NULL;
        LogPrint("disp: DPU VBlank final hw-count target0=%llu target1=%llu\n",
                 g_WaveTarget[0].count, g_WaveTarget[1].count);
    }
}
#endif

static BOOLEAN DispSoftwareVsyncNotify0(PVOID Context)
{
#ifdef ADRENO_TARGET_UKE
    if (g_WaveVblank) {
        return DispWaveDeliver(0, FALSE);
    }
#endif
    return VsyncNotifyRoutine(Context);
}

static BOOLEAN DispSoftwareVsyncNotify1(PVOID Context)
{
#ifdef ADRENO_TARGET_UKE
    if (g_WaveVblank) {
        return DispWaveDeliver(1, FALSE);
    }
#endif
    return DpVsyncNotifyRoutine(Context);
}

static PVOID g_DispPowerCbReg = NULL;
/* Shared internal-panel / external-DP state broadcast -> NovatekTouch (\Callback\WinShengPanelState):
 * bits [31:24] = 0x50 ('P') magic, bit 0 = internal panel ON, bit 1 = external DP active.
 * Enables NovatekTouch to switch seamlessly into 12.4" Windows Precision Touchpad mode during Second-screen-only! */
#define WINSHENG_PANEL_STATE_MAGIC  0x50u
#define WINSHENG_PANEL_STATE_PACK(_panelOn, _dpOn) \
    (((ULONG)WINSHENG_PANEL_STATE_MAGIC << 24) | ((_panelOn) ? 1u : 0u) | ((_dpOn) ? 2u : 0u))
static PCALLBACK_OBJECT g_PanelStateCbObj = NULL;
static PCALLBACK_OBJECT g_PanelStateReqObj = NULL;
static PVOID            g_PanelStateReqReg = NULL;
static volatile LONG    g_LastPanelStatePacked = 0;

static VOID DispPublishPanelState(BOOLEAN Force)
{
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN tgt0InTopo = (BOOLEAN)(t0Src >= 0);
    BOOLEAN dpLive     = (BOOLEAN)(t1Src >= 0 && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0);
    BOOLEAN panelOn    = (BOOLEAN)(tgt0InTopo && InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0);
    /* STRICT: bit 1 (Precision Touchpad trigger) is ONLY set in Second-screen-only (!tgt0InTopo && dpLive) —
     * NEVER in PC-only, Extend, Clone, or sleep! */
    BOOLEAN secondOnly = (BOOLEAN)(!tgt0InTopo && dpLive);
    ULONG packed = WINSHENG_PANEL_STATE_PACK(panelOn, secondOnly);
    LONG prev = InterlockedExchange(&g_LastPanelStatePacked, (LONG)packed);
    if ((Force || (ULONG)prev != packed) && g_PanelStateCbObj != NULL) {
        ExNotifyCallback(g_PanelStateCbObj, (PVOID)(ULONG_PTR)packed, NULL);
        LogPrint("disp: PanelState -> panelOn=%u secondOnly=%u (t0=%ld t1=%ld dpAct=%ld packed=0x%08x)\n",
                 panelOn ? 1u : 0u, secondOnly ? 1u : 0u, t0Src, t1Src,
                 InterlockedCompareExchange(&g_DpActive, 0, 0), packed);
    }
}

static VOID DispPanelStateReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2)
{
    UNREFERENCED_PARAMETER(CallbackContext);
    UNREFERENCED_PARAMETER(Argument1);
    UNREFERENCED_PARAMETER(Argument2);
    DispPublishPanelState(TRUE);
}
/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const GUID kDispGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};
static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context);

static BOOLEAN DispReleaseMappings(VOID);

NTSTATUS DispStart(PDXGKRNL_INTERFACE Dxgk, BOOLEAN DpuLine)
{
    NTSTATUS st;

    if (Dxgk == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (g_DispCleanupPending && !DispReleaseMappings()) {
        return STATUS_DEVICE_BUSY;
    }
    RtlCopyMemory(&g_DispDxgk, Dxgk, sizeof(g_DispDxgk));
    if (!g_ScanLockInit) {
        KeInitializeMutex(&g_ScanLock, 0);
        g_ScanLockInit = TRUE;
    }
    if (!g_BacklightLockInit) {
        KeInitializeMutex(&g_BacklightLock, 0);
        g_BacklightLockInit = TRUE;
    }
    KeInitializeSpinLock(&g_VsyncLock);
    KeInitializeSpinLock(&g_DirectFlipLock);
    DispMpoResetPlanLocked();
    InterlockedExchange(&g_QseedResetPending, 0);
    g_LutActive = FALSE;
    RtlZeroMemory(&g_PostInfo, sizeof(g_PostInfo));

    if (g_DispDxgk.DxgkCbAcquirePostDisplayOwnership != NULL) {
#ifdef ADRENO_TARGET_UKE
        /* Hold mmcx.lvl via uke-soc-arb for live MDSS/DPU9 so other multimedia
         * clients (Iris VPU, Camera) releasing mmcx.lvl never collapse display. */
        (void)HwSetDisplayMmcx(TRUE);
#endif
        st = g_DispDxgk.DxgkCbAcquirePostDisplayOwnership(g_DispDxgk.DeviceHandle, &g_PostInfo);
        LogPrint("disp: AcquirePostDisplayOwnership -> %08x (%ux%u pitch=%u pa=0x%llx fmt=%u)\n",
                 st, g_PostInfo.Width, g_PostInfo.Height, g_PostInfo.Pitch,
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_PostInfo.ColorFormat);
    }
    if (g_PostInfo.Width == 0 || g_PostInfo.Height == 0) {
        g_PostInfo.Width = SHENG_FB_WIDTH;
        g_PostInfo.Height = SHENG_FB_HEIGHT;
    }
    if (g_PostInfo.Pitch < g_PostInfo.Width * 4u) {
        g_PostInfo.Pitch = g_PostInfo.Width * 4u;
    }
    if (g_PostInfo.ColorFormat == D3DDDIFMT_UNKNOWN) {
        g_PostInfo.ColorFormat = D3DDDIFMT_X8R8G8B8;
    }
    if (g_PostInfo.PhysicAddress.QuadPart == 0) {
        g_PostInfo.PhysicAddress.QuadPart = (LONGLONG)SHENG_FB_PA_DEFAULT;
    }
    if (g_PostInfo.PhysicAddress.QuadPart != (LONGLONG)SHENG_FB_PA_DEFAULT) {
        LogPrint("disp: WARNING post FB pa=0x%llx != expected 0x%llx\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)SHENG_FB_PA_DEFAULT);
    }
    g_PostInfo.TargetId = 0;
    g_PostInfo.AcpiId = 0;

    g_FbBytes = (SIZE_T)g_PostInfo.Pitch * (SIZE_T)g_PostInfo.Height;
    g_FbVa = MmMapIoSpaceEx(g_PostInfo.PhysicAddress, g_FbBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (g_FbVa == NULL) {
        LogPrint("disp: MmMapIoSpaceEx(0x%llx, %llu) failed!\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)g_FbBytes);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    g_ShadowVa = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, g_FbBytes, A740_POOL_TAG);
    g_ShadowDirty = TRUE;
    {
        PHYSICAL_ADDRESS mdpPa, ccPa;
        mdpPa.QuadPart = (LONGLONG)MDP_BASE_PA;
        ccPa.QuadPart  = (LONGLONG)DISP_CC_BASE_PA;
        g_MdpVa    = (volatile UCHAR *)MmMapIoSpaceEx(mdpPa, MDP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DispCcVa = (volatile UCHAR *)MmMapIoSpaceEx(ccPa, DISP_CC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
#ifdef ADRENO_TARGET_UKE
        {
            RtlZeroMemory(&g_Panel, sizeof(g_Panel));
            KeInitializeMutex(&g_Panel.PowerLock, 0);
            g_Panel.SleepEnabled = TRUE;
            g_DpNeedResumeResync = FALSE;
            g_MdssNeedResumeSmmu = FALSE;
            InterlockedExchange(&g_DisplayBlank, 0);
            for (ULONG i = 0; i < 2; ++i) {
                PHYSICAL_ADDRESS pa;
                pa.QuadPart = i ? PA_DSI1_BASE : PA_DSI0_BASE;
                g_Panel.Dsi[i] = MmMapIoSpaceEx(pa, 0x2000u, PAGE_READWRITE | PAGE_NOCACHE);
            }
            PHYSICAL_ADDRESS vbifPa;
            vbifPa.QuadPart = (LONGLONG)DPU10_PA_VBIF_RT;
            g_VbifRtVa = (volatile UCHAR *)MmMapIoSpaceEx(vbifPa, DPU10_SZ_VBIF_RT, PAGE_READWRITE | PAGE_NOCACHE);
        }
#endif
        g_DirectFlipCount = 0;
        g_LastDirectPa = 0;
        g_LastDirectPitch = g_PostInfo.Pitch;
        g_ZeroCopyHwVerified = FALSE;
        g_MpoTopologyVerified = FALSE;
        /* Auto-discover exact active DPU 9.0 SSPP pipes & CTL_n carrying ABL splash FB
         * (mainline dpu_9_0_sm8550.h, dpu_hw_ctl.c CTL_FETCH_PIPE_ACTIVE=0x0FC,
         * dpu_hw_sspp.c SRC_SIZE=0x00, SRC_XY=0x08, SRC0_ADDR=0x14, MULTIRECT=0x170) */
        if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
            static const ULONG kPipeOff[] = {
                DPU_SSPP_VIG0_OFFSET, DPU_SSPP_VIG1_OFFSET,
#ifndef ADRENO_TARGET_UKE
                DPU9_SSPP_VIG2_OFFSET, DPU9_SSPP_VIG3_OFFSET, DPU_SSPP_DMA0_OFFSET,
#endif
                DPU9_MPO_SSPP_DMA1_OFF, DPU9_MPO_SSPP_DMA2_OFF, DPU9_MPO_SSPP_DMA3_OFF,
                DPU9_MPO_SSPP_DMA4_OFF
            };
            static const ULONG kPipeFlush[] = {
                DPU_FLUSH_VIG0, DPU_FLUSH_VIG1,
#ifndef ADRENO_TARGET_UKE
                DPU_FLUSH_VIG2, DPU_FLUSH_VIG3, DPU_FLUSH_DMA0,
#endif
                DPU_FLUSH_DMA1, DPU_FLUSH_DMA2, DPU_FLUSH_DMA3, DPU9_MPO_FLUSH_DMA4
            };
            ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
            ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
            ULONG leftOff = 0, rightOff = 0, flushMask = 0, ctlOff = 0, fetchAct = 0;
            BOOLEAN rightUsesSrcXy = FALSE;
            for (ULONG c = 0; c < DPU_CTL_COUNT; c++) {
                ULONG off = DPU_CTL0_OFFSET + c * DPU_CTL_STRIDE;
                if ((MmioR32(g_MdpVa, off + DPU_CTL_INTF_ACTIVE) & (1u << 1)) != 0u) {
                    ctlOff = off;
                    fetchAct = MmioR32(g_MdpVa, off + 0x0FCu); /* CTL_FETCH_PIPE_ACTIVE */
                    break;
                }
            }
            for (ULONG p = 0; p < RTL_NUMBER_OF(kPipeOff); p++) {
                ULONG a = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC0_ADDR);
                ULONG sz = MmioR32(g_MdpVa, kPipeOff[p] + 0x00u);   /* SSPP_SRC_SIZE */
                ULONG xy = MmioR32(g_MdpVa, kPipeOff[p] + 0x08u);   /* SSPP_SRC_XY */
                ULONG mr = MmioR32(g_MdpVa, kPipeOff[p] + 0x170u);  /* SSPP_MULTIRECT_OPMODE */
                if (a != 0u) {
                    LogPrint("disp: DPU9 pipe[%u]@0x%x src0=0x%x sz=0x%x xy=0x%x mr=0x%x\n",
                             p, kPipeOff[p], a, sz, xy, mr);
                }
                if (a == fbPa && leftOff == 0) {
                    leftOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == rightFbPa && rightOff == 0) {
                    rightOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == fbPa && leftOff != 0 && rightOff == 0) {
                    /* Dual-DSI right half using same base PA + SSPP_SRC_XY horizontal offset */
                    rightOff = kPipeOff[p];
                    rightUsesSrcXy = TRUE;
                    flushMask |= kPipeFlush[p];
                }
            }
            if (leftOff != 0 && rightOff != 0 && ctlOff != 0) {
                g_LeftSsppOff = leftOff;
                g_RightSsppOff = rightOff;
                g_OrigLeftUnpack = MmioR32(g_MdpVa, leftOff + DPU_SSPP_SRC_UNPACK_PATTERN);
                g_OrigRightUnpack = MmioR32(g_MdpVa, rightOff + DPU_SSPP_SRC_UNPACK_PATTERN);
                g_CurLeftUnpack = g_OrigLeftUnpack;
                g_CurRightUnpack = g_OrigRightUnpack;
                g_OrigLm0Op = MmioR32(g_MdpVa, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE);
                g_OrigLm1Op = MmioR32(g_MdpVa, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OP_MODE);
                g_ActiveCtlOff = ctlOff;
                g_ActiveFlushMask = flushMask;
                g_RightUsesSrcXy = rightUsesSrcXy;
                /* Keep ABL's MDSS SMMU CB intact during boot/splash; defer M=0 identity switch
                 * until the first contiguous <4GB GPU primary BO flip in DispTryZeroCopyDirectScanout. */
                g_ZeroCopyHwVerified = TRUE;
                g_MdssSmmuAttempted = FALSE;
                g_MdssSmmuActive = FALSE;
                {
                    ULONG ctlLm0 = MmioR32(g_MdpVa, ctlOff + DPU9_MPO_CTL_LAYER_LM0);
                    ULONG ctlLm1 = MmioR32(g_MdpVa, ctlOff + DPU9_MPO_CTL_LAYER_LM1);
                    ULONG lOutXy = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_OUT_XY);
                    ULONG rOutXy = MmioR32(g_MdpVa, rightOff + DPU9_MPO_SSPP_OUT_XY);
                    ULONG lFmt   = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SRC_FORMAT);
                    ULONG lm0Sz  = MmioR32(g_MdpVa, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OUT_SIZE);
                    ULONG lm1Sz  = MmioR32(g_MdpVa, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OUT_SIZE);
                    ULONG ablOp  = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SRC_OP_MODE);
                    ULONG ablDng = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_DANGER_LUT);
                    ULONG ablSaf = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SAFE_LUT);
                    ULONG ablCq0 = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CREQ_LUT_0);
                    ULONG ablCq1 = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CREQ_LUT_1);
                    ULONG ablQos = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_QOS_CTRL);
                    ULONG ablCdp = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CDP_CNTL);
                    ULONG lmSize = (g_PostInfo.Height << 16) | (g_PostInfo.Width / 2u);
                    g_MpoTopologyVerified = ctlOff == DPU9_MPO_CTL0_OFF &&
                        leftOff == DPU9_MPO_SSPP_VIG0_OFF && rightOff == DPU9_MPO_SSPP_VIG1_OFF &&
                        (g_PostInfo.Width & 1u) == 0u && lm0Sz == lmSize && lm1Sz == lmSize &&
                        fetchAct == ((1u << 16) | (1u << 17));
                    ULONG ablUfc = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU9_INTF_UNDERFLOW_COLOR);
                    ULONG ablUdr = DispReadTop0UdrStatus();
                    LogPrint("disp: DPU9 pipes discovered left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x unpack=0x%08x/0x%08x zeroCopy=deferred\n",
                             leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct,
                             g_OrigLeftUnpack, g_OrigRightUnpack);
                    LogPrint("disp: DPU9 ABL state ctlLm=0x%08x/0x%08x lmOp=0x%08x/0x%08x lmSz=0x%08x/0x%08x outXy=0x%08x/0x%08x fmt=0x%08x\n",
                             ctlLm0, ctlLm1, g_OrigLm0Op, g_OrigLm1Op, lm0Sz, lm1Sz, lOutXy, rOutXy, lFmt);
                    LogPrint("disp: DPU9 ABL qos op=0x%x dng=0x%x saf=0x%x cq=0x%x/0x%x qos=0x%x cdp=0x%x ufCol=0x%x top0Udr=0x%x mpo=%u\n",
                             ablOp, ablDng, ablSaf, ablCq0, ablCq1, ablQos, ablCdp, ablUfc, ablUdr, g_MpoTopologyVerified ? 1u : 0u);
                }
            } else {
                LogPrint("disp: DPU9 probe fb=0x%x/0x%x -> left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x (using safe copy)\n",
                         fbPa, rightFbPa, leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct);
            }
            /* Probe live DPU9 INTF_1 (DSI0) timing engine for hardware VSync PLL + 120Hz verification */
            {
                ULONG en = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
                ULONG hsync = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL);
                ULONG vper = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_VSYNC_PERIOD_F0);
                ULONG htotal = (hsync >> 16) & 0xFFFFu;
                ULONG vtotal = (htotal >= 500u && htotal <= 8000u) ? (vper / htotal) : 0u;
                if ((en & 1u) != 0u && vtotal > SHENG_FB_HEIGHT && vtotal <= 6000u) {
                    MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_LINE_CNT_EN, 1u);
                    ULONG lcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                    ULONG fcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
                    g_IntfVtotal = vtotal;
#ifndef ADRENO_TARGET_UKE
                    g_IntfBootHtotal = htotal;
#endif
                    g_IntfTimingValid = TRUE;
                    LogPrint("disp: DPU9 INTF1 LIVE en=%u htotal=%u vtotal=%u line=%u frame=%u (PLL active)\n",
                             en, htotal, vtotal, lcnt, fcnt);
#ifdef ADRENO_TARGET_UKE
                    if (vtotal >= 4450u && vtotal <= 4780u) {
#else
                    if (vtotal >= 4250u && vtotal <= 4550u) {
#endif
                        /* Panel booted at 60 Hz — switch immediately to native 120 Hz! */
                        DispHwSetRefreshHz(120u);
                    }
                } else {
                    g_IntfTimingValid = FALSE;
                    LogPrint("disp: DPU9 INTF1 probe en=%u hsync=0x%x vper=0x%x htotal=%u vtotal=%u\n",
                             en, hsync, vper, htotal, vtotal);
                }
            }
        }
        LogPrint("disp: zero-copy MDP direct scanout mapped mdp=%p cc=%p verified=%u\n",
                 g_MdpVa, g_DispCcVa, g_ZeroCopyHwVerified ? 1u : 0u);
    }

    g_FlipAlloc = NULL;
    g_FlipAddr.QuadPart = 0;
    g_CommittedFlipAddr.QuadPart = 0;
    g_LatchedFlipAddr.QuadPart = 0;
    g_MpoActive = 0;
    g_MpoPlaneCount = 0;
    g_MpoPendingPresentId = 0;
    g_MpoCommittedPresentId = 0;
    g_MpoLatchedPresentId = 0;
    g_MpoFlushFrameCount = 0;
    g_MpoFlushNeedsHwCheck = 0;
    g_VsyncEnabled = 0;
    g_DpVsyncEnabled = 0;
    g_TargetHz = 120;
    g_HwPanelHz = 0;
    g_ScanCount = 0;
    g_ScanWinCount = 0;
    g_ScanUsSum = 0;
    g_ScanUsMax = 0;
    g_ScanRowsSum = 0;
    g_FlipCount = 0;
    g_LastVsyncQpc = 0;
    g_TargetDbv = -1;
    g_AppliedDbv = -1;
#ifdef ADRENO_TARGET_UKE
    g_UkeTargetPct = -1;
    g_UkeAppliedPct = -1;
    InterlockedExchange(&g_UkeSystemPowerDown, 0);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        UCHAR initPct = 0;
        if (UkeBacklightQueryPct(&initPct)) {
            InterlockedExchange(&g_BrightnessPct, (LONG)initPct);
        }
    }
#endif
    InterlockedExchange(&g_Tgt0Visible, 1);
    DispResetPanelOwnershipLocked();
    RtlZeroMemory(&g_DpScan, sizeof(g_DpScan));
    g_ScanPending = 0;
    InterlockedExchange(&g_ActiveRotation, (LONG)A740_ROT_IDENTITY);

    g_VsyncTimer = ExAllocateTimer(VsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    g_DpVsyncTimer = ExAllocateTimer(DpVsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    if (g_VsyncTimer == NULL || g_DpVsyncTimer == NULL) {
        LogPrint("disp: ExAllocateTimer(EX_TIMER_HIGH_RESOLUTION) failed!\n");
        if (g_VsyncTimer != NULL) {
            (void)ExDeleteTimer(g_VsyncTimer, TRUE, TRUE, NULL);
            g_VsyncTimer = NULL;
        }
        if (g_DpVsyncTimer != NULL) {
            (void)ExDeleteTimer(g_DpVsyncTimer, TRUE, TRUE, NULL);
            g_DpVsyncTimer = NULL;
        }
        (void)DispReleaseMappings();
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    KeInitializeDpc(&g_ScanDpc, ScanDpc, NULL);
    KeInitializeEvent(&g_DpCloneLatchEvent, SynchronizationEvent, FALSE);
#ifdef ADRENO_TARGET_UKE
    DispWaveStart(DpuLine);
#else
    UNREFERENCED_PARAMETER(DpuLine);
#endif
    KeInitializeEvent(&g_MpoScanReleaseEvt, NotificationEvent, FALSE);
    g_MpoScanReleaseEvtInit = TRUE;
    g_MpoScanWaitTimer = ExAllocateTimer(MpoScanWaitTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    KeInitializeEvent(&g_MpoFlush.Event, NotificationEvent, FALSE);
    g_MpoFlush.Initialized = TRUE;
    g_MpoFlush.Timer = ExAllocateTimer(MpoFlushTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    InterlockedExchange(&g_MpoScanWaiters, 0);
    InterlockedExchange(&g_MpoScanWaitSkipped, 0);
    InterlockedExchange(&g_MpoScanWaitTimeouts, 0);
    InterlockedExchange(&g_MpoFlush.BusyWaits, 0);
    InterlockedExchange(&g_MpoFlush.ConflictWaits, 0);
    InterlockedExchange(&g_MpoFlush.LateLineWaits, 0);
    InterlockedExchange(&g_MpoFlush.DelayedLatches, 0);
    InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
    InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
    InterlockedExchange(&g_MpoScanReleased, 0);
    g_DispStarted = TRUE;

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_CloneKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_CloneDoneEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_CloneStopEvent, NotificationEvent, FALSE);
        /* Let the Windows scheduler place the work across the active SM7675
         * cores. The serial path also covers worker allocation failure. */
        if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) > 1u &&
            NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispCloneWorkerThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_CloneThread, NULL))) {
                g_CloneThread = NULL;
                KeSetEvent(&g_CloneStopEvent, IO_NO_INCREMENT, FALSE);
                (void)ZwWaitForSingleObject(th, FALSE, NULL);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_ScanKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_ScanStopEvent, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispScanThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_ScanThread, NULL))) {
                g_ScanThread = NULL;
                KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_BrightKick, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BrightStop, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispBrightThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_BrightThread, NULL))) {
                g_BrightThread = NULL;
                KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

#ifdef ADRENO_TARGET_UKE
    if (g_IntfTimingValid && g_IntfVtotal >= 4450u) {
        g_HwPanelHz = 60u;
    } else {
        g_HwPanelHz = 120u;
    }
#else
    /* Use the live vertical total because DispStart() above already
     * switched a 60 Hz boot panel to 120 Hz; leaving g_HwPanelHz=60 caused DispCommitVidPn(60)
     * to skip DispHwSetRefreshHz(60), desyncing 60 Hz software VSync against 120 Hz hardware! */
    if (g_IntfTimingValid && g_IntfBootHtotal >= 600u && g_IntfBootHtotal <= 660u && g_IntfVtotal < 4250u) {
        g_HwPanelHz = 144u;
    } else if (g_IntfTimingValid && g_IntfVtotal >= 4250u) {
        g_HwPanelHz = 60u;
    } else {
        g_HwPanelHz = 120u;
    }
#endif
    KeInitializeMutex(&g_MdssIovaLock, 0);
    g_MdssIovaLockInit = TRUE;
    RtlZeroMemory(g_MdssSlots, sizeof(g_MdssSlots));
    if (g_ZeroCopyHwVerified && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE) && !g_MdssSmmuAttempted) {
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
        }
    }
    DpInitAndProbe();

    InterlockedExchange(&g_DispLowPower, 0);
#ifdef ADRENO_TARGET_UKE
    g_WideQseedEnabled = TRUE;
#endif
    DispLoadPanelSettings();
#ifdef ADRENO_TARGET_UKE
    UkeDisplayStats(STATUS_SUCCESS);
    LogPrint("disp: wide QSEED4 enabled=%u stage1=%u topology=%u stretch=%u\n",
             (ULONG)g_WideQseedEnabled, (ULONG)DispMdssSmmuStage1Active(),
             (ULONG)g_MpoTopologyVerified, DispGetPanelStretchFill());
#endif
    if (g_DispPowerCbReg == NULL) {
        NTSTATUS pst = PoRegisterPowerSettingCallback(
            NULL, &kDispGuidConsoleDisplayState, DispConsoleDisplayCb, NULL, &g_DispPowerCbReg);
        LogPrint("disp: PoRegisterPowerSettingCallback(CONSOLE_DISPLAY_STATE) -> 0x%08x\n", pst);
    }
    if (g_PanelStateCbObj == NULL) {
        UNICODE_STRING pubName, reqName;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&pubName, L"\\Callback\\WinShengPanelState");
        InitializeObjectAttributes(&oa, &pubName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&g_PanelStateCbObj, &oa, TRUE, TRUE);
        RtlInitUnicodeString(&reqName, L"\\Callback\\WinShengPanelStateReq");
        InitializeObjectAttributes(&oa, &reqName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&g_PanelStateReqObj, &oa, TRUE, TRUE)) && g_PanelStateReqObj != NULL) {
            g_PanelStateReqReg = ExRegisterCallback(g_PanelStateReqObj, DispPanelStateReqCb, NULL);
        }
        DispPublishPanelState(TRUE);
    }

    LogPrint("disp: started %ux%u @ %uHz (fb=0x%llx->%p shadow=%p bytes=%llu hiResVsync=1 scanThread=%u brightAsync=1 dp=target1)\n",
             g_PostInfo.Width, g_PostInfo.Height,
             g_HwPanelHz ? g_HwPanelHz : 120u,
             (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_FbVa, g_ShadowVa, (ULONGLONG)g_FbBytes,
             (g_ScanThread != NULL) ? 1u : 0u);
    return STATUS_SUCCESS;
}

VOID DispStop(VOID)
{
    KIRQL irql;
    PEX_TIMER vt = NULL;
    PEX_TIMER dvt = NULL;

    if (!g_DispStarted) {
        if (g_DispCleanupPending) {
            (void)DispReleaseMappings();
        }
        return;
    }
    if (g_DispPowerCbReg != NULL) {
        (void)PoUnregisterPowerSettingCallback(g_DispPowerCbReg);
        g_DispPowerCbReg = NULL;
    }
#ifdef ADRENO_TARGET_UKE
    if (g_Panel.Off && !g_Panel.Request.SystemDown) {
        UKE_DISPLAY_REQUEST handoff = {0};
        handoff.DpOff = TRUE;
        KeWaitForSingleObject(&g_Panel.PowerLock, Executive, KernelMode, FALSE, NULL);
        InterlockedExchange(&g_Tgt0Visible, 1);
        NTSTATUS status = UkeApplyPowerLocked(handoff);
        KeReleaseMutex(&g_Panel.PowerLock, FALSE);
        if (!NT_SUCCESS(status)) LogPrint("disp: GOP handoff failed %08x\n", status);
    }
#endif
    if (g_PanelStateReqReg != NULL) {
        ExUnregisterCallback(g_PanelStateReqReg);
        g_PanelStateReqReg = NULL;
    }
    if (g_PanelStateReqObj != NULL) {
        ObDereferenceObject(g_PanelStateReqObj);
        g_PanelStateReqObj = NULL;
    }
    if (g_PanelStateCbObj != NULL) {
        ObDereferenceObject(g_PanelStateCbObj);
        g_PanelStateCbObj = NULL;
    }
#ifdef ADRENO_TARGET_UKE
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_WaveVblank) {
        g_WaveStopping = TRUE;
        DispWaveConfigureLocked(0, FALSE);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
#endif
    DpStop();
    PEX_TIMER swt = NULL;
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    g_DispStarted = FALSE;
#ifdef ADRENO_TARGET_UKE
    if (g_WaveVblank) {
        KIRQL irqIrql = DispWaveLock();
        InterlockedExchange(&g_WaveVblank, 0);
        DispWaveUnlock(irqIrql);
    }
#endif
    InterlockedExchange(&g_ChildRelationsReady, 0);
    InterlockedExchange(&g_DpResyncRequested, 0);
    InterlockedExchange(&g_ActiveRotation, (LONG)A740_ROT_IDENTITY);
    InterlockedExchange(&g_VsyncEnabledSrc[0], 0);
    InterlockedExchange(&g_VsyncEnabledSrc[1], 0);
    InterlockedExchange(&g_VsyncEnabled, 0);
    InterlockedExchange(&g_DpVsyncEnabled, 0);
    vt = g_VsyncTimer;
    g_VsyncTimer = NULL;
    dvt = g_DpVsyncTimer;
    g_DpVsyncTimer = NULL;
    swt = g_MpoScanWaitTimer;
    g_MpoScanWaitTimer = NULL;
    if (vt != NULL) {
        (void)ExCancelTimer(vt, NULL);
    }
    if (dvt != NULL) {
        (void)ExCancelTimer(dvt, NULL);
    }
    if (swt != NULL) {
        (void)ExCancelTimer(swt, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);

#ifdef ADRENO_TARGET_UKE
    DispWaveJoin();
#endif

    if (vt != NULL) {
        (void)ExDeleteTimer(vt, TRUE, TRUE, NULL);
    }
    if (dvt != NULL) {
        (void)ExDeleteTimer(dvt, TRUE, TRUE, NULL);
    }
    if (swt != NULL) {
        (void)ExDeleteTimer(swt, TRUE, TRUE, NULL);
    }
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }

    MsmNotifyScanout();
    KeFlushQueuedDpcs();

    if (g_MpoFlush.Initialized) {
        KeSetEvent(&g_MpoFlush.Event, IO_NO_INCREMENT, FALSE);
    }
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_ScanThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ScanThread);
        g_ScanThread = NULL;
    }
    if (g_MpoFlush.Timer != NULL) {
        (void)ExDeleteTimer(g_MpoFlush.Timer, TRUE, TRUE, NULL);
        g_MpoFlush.Timer = NULL;
    }
    g_MpoFlush.Initialized = FALSE;
    InterlockedExchange(&g_MpoFlush.RetrySeq, 0);

    if (g_CloneThread != NULL) {
        KeSetEvent(&g_CloneStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_CloneThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_CloneThread);
        g_CloneThread = NULL;
    }

    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_BrightThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_BrightThread);
        g_BrightThread = NULL;
    }

    /* Final DPC barrier after all display threads have exited so g_ScanDpc can never survive unload. */
    KeFlushQueuedDpcs();


    if (g_BacklightLockInit) {
        KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
        KeReleaseMutex(&g_BacklightLock, FALSE);
    }

    /* Drain any V1 waiter that observed g_DispStarted before stop and
     * is sampling panel registers under the flip lock. */
    KeAcquireSpinLock(&g_DirectFlipLock, &irql);
    DispUnlockPanel(irql);
    if (DispReleaseMappings()) {
#ifdef ADRENO_TARGET_UKE
        (void)HwSetDisplayMmcx(FALSE);
#endif
        LogPrint("disp: stopped\n");
    }
}

static BOOLEAN DispReleaseMappings(VOID)
{
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (!DispDpPipelineDisable()) {
        g_DispCleanupPending = TRUE;
        KeReleaseMutex(&g_ScanLock, FALSE);
        LogPrint("disp: retaining display mappings for an in-flight DP flip\n");
        return FALSE;
    }
    DispDpFreeStaging();
    g_DpFlipAlloc = NULL;
    g_FlipAlloc = NULL;
    /* Restore native single-plane GOP scanout BEFORE clearing g_ActiveMpoPlan or
     * restoring MDSS SMMU so DispMpoNeedsSinglePlaneReconfig() unstages any active
     * QSEED4 / DMA overlay pipes cleanly before page tables are freed. */
    DispRestoreMdssSmmu();
    RtlZeroMemory(g_MpoLayers, sizeof(g_MpoLayers));
    RtlZeroMemory(g_MpoLayerLatch, sizeof(g_MpoLayerLatch));
    DispResetPanelOwnershipLocked();
    InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
    InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    DispMpoResetPlanLocked();
    g_LutActive = FALSE;
    if (g_ShadowVa != NULL) {
        ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
        g_ShadowVa = NULL;
    }
    if (g_FbVa != NULL) {
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
    }
    if (g_MdpVa != NULL) {
        MmUnmapIoSpace((PVOID)g_MdpVa, MDP_SIZE);
        g_MdpVa = NULL;
    }
#ifdef ADRENO_TARGET_UKE
    for (ULONG i = 0; i < 2; ++i) {
        if (g_Panel.Dsi[i]) {
            MmUnmapIoSpace((PVOID)g_Panel.Dsi[i], 0x2000u);
            g_Panel.Dsi[i] = NULL;
        }
    }
    if (g_VbifRtVa != NULL) {
        MmUnmapIoSpace((PVOID)g_VbifRtVa, DPU10_SZ_VBIF_RT);
        g_VbifRtVa = NULL;
    }
#endif
    if (g_DispCcVa != NULL) {
        MmUnmapIoSpace((PVOID)g_DispCcVa, DISP_CC_SIZE);
        g_DispCcVa = NULL;
    }
    g_DispCleanupPending = FALSE;
    KeReleaseMutex(&g_ScanLock, FALSE);
    return TRUE;
}

VOID DispGetPostInfo(DXGK_DISPLAY_INFORMATION *Info)
{
    if (Info != NULL) {
        *Info = g_PostInfo;
    }
}

static BOOLEAN DispIsBoScanningWithFlipInFlight(const A740_BO *Bo, BOOLEAN AllowNoFlipSkip,
                                                BOOLEAN *OutHasPendingDiff, BOOLEAN *OutSkippedDeadlock,
                                                BOOLEAN *OutPanelReplacement);

VOID DispAllocDestroyed(A740_ALLOCATION *Al)
{
    BOOLEAN mpoHit = FALSE;
    BOOLEAN dpBoHit = FALSE;
    if (!g_DispStarted || Al == NULL) {
        return;
    }
    /* All target publication paths call DispNoteTarget first. A private
     * VidMm allocation that was never presented cannot own a plane or a
     * pending scan. Avoid serializing its destruction with the scan worker
     * and invalidating an unrelated MPO commit under VidMm teardown. */
    if (Al->Bo && Al->Bo->VidMmBacked && !ReadAcquire(&Al->Bo->DisplaySeen)) {
        return;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    /* Unrelated destruction must not fabricate a queued presentation. */
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (g_MpoLayers[l].Alloc == Al) {
            if (!mpoHit) {
                InterlockedIncrement(&g_MpoLayerSeq);
                mpoHit = TRUE;
            }
            g_MpoLayers[l].Enabled = FALSE;
            g_MpoLayers[l].Alloc = NULL;
        }
    }
    if (mpoHit) {
        InterlockedExchange(&g_MpoLastCommittedSeq, 0);
        InterlockedIncrement(&g_MpoLayerSeq);
    }
    if (Al->Bo != NULL) {
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL, Al->Bo) == Al->Bo) {
            dpBoHit = TRUE;
        }
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL, Al->Bo) == Al->Bo) {
            dpBoHit = TRUE;
        }
    }
    if (mpoHit || g_FlipAlloc == Al || DispIsBoScanningWithFlipInFlight(Al->Bo, FALSE, NULL, NULL, NULL)) {
        DispRevertToSplashFb();
    }
    if (g_FlipAlloc == Al) g_FlipAlloc = NULL;
    if (g_DpFlipAlloc == Al) {
        if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_DpStagingPa != 0ULL &&
            g_DpLastDirectPa != g_DpStagingPa &&
            g_DpLastDirectPa != g_DpCloneBackPa &&
            g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
            if (DispDpWaitCloneFlipLatch()) {
                (void)DispDpFlipStaging(0u, g_DpCommitTiming.h_active, (PHYSICAL_ADDRESS){ 0 }, 0u);
            }
        }
        g_DpFlipAlloc = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    if (mpoHit || dpBoHit) MsmNotifyScanout();
    if ((mpoHit || dpBoHit) && g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
}

/* V2 takes a nonblocking snapshot, including the software queue before
 * the thread has programmed a flush. A contended lock is not release proof.
 * g_ScanLock protects allocation lifetimes and covers CPU/clone copies. */
BOOLEAN DispScanoutBusy(const A740_BO *Bo, PBOOLEAN VsyncWake)
{
    LARGE_INTEGER zero = {0};
    BOOLEAN busy = TRUE;
    *VsyncWake = FALSE;
    if (!g_DispStarted || !Bo->DisplaySeen) return FALSE;
    if (KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, &zero) != STATUS_SUCCESS)
        return TRUE;
    KIRQL flipIrql;
    if (!g_DispStarted || !DispTryLockPanel(&flipIrql)) goto done;
    if (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0)) goto panel;

    LONG seq = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
    BOOLEAN canRead = g_MdpVa && g_DispCcVa && IsG116GateOpenQuiet(g_DispCcVa);
    ULONG flush = canRead ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH) : ~0u;
    BOOLEAN queued = (g_ScanPending || (g_MpoActive && a740_mpo_retry_current(
        g_MpoFlush.RetrySeq, seq, g_MpoLastCommittedSeq))) && !g_DisplayBlank && g_Tgt0SrcId >= 0;
    A740_ALLOCATION *al = g_FlipAlloc;
    busy = (BOOLEAN)((seq & 1) || (queued && al && al->Bo == Bo));
    for (ULONG l = 0; l < DPU9_MPO_MAX_PLANES; ++l) {
        a740_scan_latch(&g_PanelScan[l], flush);
        al = g_MpoLayers[l].Alloc;
        if (a740_scan_owns(&g_PanelScan[l], Bo->ScanId)) {
            busy = TRUE;
            if (canRead && g_VsyncEnabled) *VsyncWake = TRUE;
        }
        if (queued && g_MpoActive && g_MpoLayers[l].Enabled && al && al->Bo == Bo) busy = TRUE;
    }
    if (g_DpActive) {
        if (canRead) a740_scan_latch(&g_DpScan, MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH));
        al = g_DpFlipAlloc;
        if (a740_scan_owns(&g_DpScan, Bo->ScanId)) {
            busy = TRUE;
            if (canRead && g_DpVsyncEnabled) *VsyncWake = TRUE;
        }
        if (g_DpVisible && g_DpScanPending && al && al->Bo == Bo) busy = TRUE;
    }
    if (seq != InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0)) busy = TRUE;
    InterlockedExchange(&g_DpDirectFlipBusy, 0);
panel:
    DispUnlockPanel(flipIrql);
done:
    KeReleaseMutex(&g_ScanLock, FALSE);
    return busy;
}

static BOOLEAN DispIsBoScanningWithFlipInFlight(const A740_BO *Bo, BOOLEAN AllowNoFlipSkip,
                                                BOOLEAN *OutHasPendingDiff, BOOLEAN *OutSkippedDeadlock,
                                                BOOLEAN *OutPanelReplacement)
{
    if (OutHasPendingDiff) *OutHasPendingDiff = FALSE;
    if (OutSkippedDeadlock) *OutSkippedDeadlock = FALSE;
    if (OutPanelReplacement) *OutPanelReplacement = FALSE;
    if (!Bo || !g_DispStarted) return FALSE;

    /* Sample pending and active together: latch promotion moves the pointer
     * between slots. A CPU-stage replacement has a sequence but a NULL BO.
     * VSync can be early, disabled or delayed, so let a passive waiter also
     * confirm the actual hardware latch without counting a VBlank. */
    KIRQL irql;
    KeAcquireSpinLock(&g_DirectFlipLock, &irql);
    if (g_DispStarted && !g_DisplayBlank && g_MpoActive) {
        LONG seq = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
        BOOLEAN flipQueued = seq != g_MpoFlush.DroppedSeq &&
                             seq != InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0);
        if (OutPanelReplacement && !g_DispLowPower) {
            for (ULONG l = 0; l < DPU9_MPO_MAX_PLANES; ++l) {
                if (g_MpoLayerLatch[l].FlushPendingSeq &&
                    (g_MpoActiveScanBo[l] == Bo || g_MpoPendingScanBo[l] == Bo)) {
                    DispPanelUpdateLatchesLocked(FALSE);
                    break;
                }
            }
        }
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            BOOLEAN pending = g_MpoLayerLatch[l].FlushPendingSeq != 0;
            int res = a740_disp_bo_scan_wait_needed(
                g_MpoPendingScanBo[l] == Bo, g_MpoActiveScanBo[l] == Bo,
                pending && g_MpoPendingScanBo[l] != Bo, flipQueued, AllowNoFlipSkip);
            if (res > 0) {
                if (OutHasPendingDiff) *OutHasPendingDiff = (res == 2);
                if (OutPanelReplacement) *OutPanelReplacement = (res == 2 || flipQueued);
                DispUnlockPanel(irql);
                return TRUE;
            }
            if (res < 0 && OutSkippedDeadlock) *OutSkippedDeadlock = TRUE;
        }
    }
    DispUnlockPanel(irql);

    /* Target 1 (External DP INTF_0 / CTL_2) — independent of g_DisplayBlank so Second-screen-only
     * and Extend modes protect active DP zero-copy front buffers from mid-scanout GPU overwrites. */
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0) {
        A740_BO *dpPendBo = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL, NULL);
        A740_BO *dpActBo  = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL, NULL);
        BOOLEAN dpFlipQueued = (InterlockedCompareExchange(&g_DpScanPending, 0, 0) != 0);
        int res = a740_disp_bo_scan_wait_needed(
            dpPendBo == Bo, dpActBo == Bo,
            (dpPendBo != NULL && dpPendBo != Bo),
            dpFlipQueued, AllowNoFlipSkip);
        if (res == 2) {
            if (OutHasPendingDiff != NULL) *OutHasPendingDiff = TRUE;
            return TRUE;
        }
        if (res == 1) {
            return TRUE;
        }
        if (res < 0) {
            if (OutSkippedDeadlock != NULL) *OutSkippedDeadlock = TRUE;
        }
    }
    return FALSE;
}

/* Emulate dxgmms2 primary-scanout write lock for Turnip/DXVK swapchains that submit GPU
 * rendering via DxgkDdiEscape(DRM_MSM_GEM_SUBMIT): block recycling a BO that DPU9 is
 * actively scanning (or has armed in CTL_FLUSH) until VBlank latches the next plane buffer. */
VOID DispWaitBoNotScanning(A740_BO *Bo, ULONG TimeoutMs, BOOLEAN AllowNoFlipSkip)
{
    BOOLEAN hasPend, skippedDeadlock, replacing;
    if (!Bo || !g_MpoScanReleaseEvtInit || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (!DispIsBoScanningWithFlipInFlight(Bo, AllowNoFlipSkip, &hasPend, &skippedDeadlock, &replacing)) {
        if (skippedDeadlock) InterlockedIncrement(&g_MpoScanWaitSkipped);
        return;
    }
    InterlockedIncrement(&g_MpoScanWaitHits);
    InterlockedIncrement(&g_MpoScanWaiters);
    ULONG hz = (ULONG)InterlockedCompareExchange(&g_TargetHz, 0, 0);
    ULONGLONG start = A740Time100ns();
    BOOLEAN timedOut = FALSE;

    for (;;) {
        KeClearEvent(&g_MpoScanReleaseEvt);
        if (!DispIsBoScanningWithFlipInFlight(Bo, AllowNoFlipSkip, &hasPend, &skippedDeadlock, &replacing)) {
            if (skippedDeadlock) InterlockedIncrement(&g_MpoScanWaitSkipped);
            break;
        }
        ULONGLONG deadline = start + a740_scanout_wait_budget(TimeoutMs, hz, replacing && !AllowNoFlipSkip);
        ULONGLONG now = A740Time100ns();
        if (now >= deadline) {
            timedOut = TRUE;
            break;
        }
        LONGLONG rem100ns = (LONGLONG)(deadline - now);
        LONGLONG wake100ns = hasPend ? 80000LL : 15000LL;
        if (wake100ns > rem100ns) wake100ns = rem100ns;
        KIRQL irql;
        KeAcquireSpinLock(&g_VsyncLock, &irql);
        if (g_DispStarted && g_MpoScanWaitTimer != NULL) {
            EXT_SET_PARAMETERS params;
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_MpoScanWaitTimer, -wake100ns, 0, &params);
        }
        KeReleaseSpinLock(&g_VsyncLock, irql);
        LARGE_INTEGER cap;
        cap.QuadPart = -wake100ns;
        (void)KeWaitForSingleObject(&g_MpoScanReleaseEvt, Executive, KernelMode, FALSE, &cap);
    }
    InterlockedDecrement(&g_MpoScanWaiters);
    if (timedOut) {
        InterlockedIncrement(&g_MpoScanWaitTimeouts);
    }
}

BOOLEAN DispIsOwnerAsidScanning(USHORT OwnerAsid)
{
    if (OwnerAsid == 0u || !g_DispStarted) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            if (InterlockedCompareExchange(&g_MpoActiveScanOwnerAsid[l], 0, 0) == (LONG)OwnerAsid ||
                InterlockedCompareExchange(&g_MpoPendingScanOwnerAsid[l], 0, 0) == (LONG)OwnerAsid) {
                return TRUE;
            }
        }
    }
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0) {
        if (InterlockedCompareExchange(&g_DpActiveScanOwnerAsid, 0, 0) == (LONG)OwnerAsid ||
            InterlockedCompareExchange(&g_DpPendingScanOwnerAsid, 0, 0) == (LONG)OwnerAsid) {
            return TRUE;
        }
    }
    return FALSE;
}

VOID DispScanoutLock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
}

VOID DispScanoutUnlock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
}

static VOID DispVsyncRecomputeLocked(BOOLEAN RearmIfRunning)
{
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN t0En = (BOOLEAN)(t0Src >= 0 && t0Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t0Src], 0, 0) != 0);
    BOOLEAN t1En = (BOOLEAN)(t1Src >= 0 && t1Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t1Src], 0, 0) != 0);
#ifdef ADRENO_TARGET_UKE
    t0En = t0En && !g_Panel.Off && !g_DispLowPower;
    t1En = t1En && !g_DpNeedResumeResync && !g_DispLowPower;
    if (g_WaveVblank) {
        ULONG requested = 0;
        if (!g_DispLowPower && !g_WaveStopping) {
            requested = (t0En && !g_WavePanelOff ? 1u : 0u) | (t1En ? 2u : 0u);
        }
        DispWaveConfigureLocked(requested, RearmIfRunning);
        return;
    }
#endif
    LONG wasT0 = InterlockedExchange(&g_VsyncEnabled, t0En ? 1 : 0);
    LONG wasT1 = InterlockedExchange(&g_DpVsyncEnabled, t1En ? 1 : 0);

    if (g_DispStarted && g_VsyncTimer != NULL) {
        if (t0En && (!wasT0 || RearmIfRunning)) {
            EXT_SET_PARAMETERS params;
            LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
            LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, TRUE);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
        } else if (!t0En) {
            (void)ExCancelTimer(g_VsyncTimer, NULL);
        }
    }
    if (g_DispStarted && g_DpVsyncTimer != NULL) {
        if (t1En && (!wasT1 || RearmIfRunning)) {
            EXT_SET_PARAMETERS params;
            LONGLONG delay100ns = DispComputeNextDpVsyncDelay100ns(TRUE);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_DpVsyncTimer, -delay100ns, 0, &params);
        } else if (!t1En) {
            (void)ExCancelTimer(g_DpVsyncTimer, NULL);
        }
    }
}

#ifdef ADRENO_TARGET_UKE
static VOID DispWaveRefresh(VOID)
{
    KIRQL irql;
    if (g_WaveVblank) {
        KeAcquireSpinLock(&g_VsyncLock, &irql);
        if (g_WaveVblank) {
            DispVsyncRecomputeLocked(FALSE);
        }
        KeReleaseSpinLock(&g_VsyncLock, irql);
    }
}

static VOID DispWavePanelPower(BOOLEAN Off)
{
    if (g_WaveVblank && InterlockedExchange(&g_WavePanelOff, Off ? 1 : 0) != (Off ? 1 : 0)) {
        DispWaveRefresh();
    }
}
#endif

VOID DispVsyncEnableSource(UINT SrcId, BOOLEAN Enable)
{
    KIRQL irql;

    if (!g_DispStarted) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (SrcId < 2u) {
        InterlockedExchange(&g_VsyncEnabledSrc[SrcId], Enable ? 1 : 0);
    } else {
        InterlockedExchange(&g_VsyncEnabledSrc[0], Enable ? 1 : 0);
        InterlockedExchange(&g_VsyncEnabledSrc[1], Enable ? 1 : 0);
    }
    DispVsyncRecomputeLocked(Enable);
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

VOID DispVsyncEnable(BOOLEAN Enable)
{
    DispVsyncEnableSource(0xFFFFFFFFu, Enable);
}

static VOID CopyRowWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
    }
}

static VOID CopyRowRgbaToBgra(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
        Dst[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
        Dst[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
        Dst[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
    }
}

static VOID CopyRowRgbaWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
    }
}

static const struct { UINT w; UINT h; } kScaledInternal[] = {
    { 2560u, 1706u },
    { 2560u, 1600u },
    { 2560u, 1440u },
    { 2400u, 1600u },
    { 2160u, 1440u },
    { 1920u, 1280u },
    { 1920u, 1080u },
    { 1600u,  900u },
#ifdef ADRENO_TARGET_UKE
    { 1600u, 1068u },
#else
    { 1524u, 1016u },
#endif
    { 1440u,  960u },
    { 1280u,  720u },
    { 1024u,  768u },
    {  800u,  600u },
};

#ifdef ADRENO_TARGET_UKE
/* Uke can boot with ABL CB2 in identity mode. In that configuration VIG
 * cannot fetch scattered pages. A primary can be allocated before CommitVidPn,
 * so use the same source modes that are advertised to Windows. */
static BOOLEAN DispIsScaledPrimary(SIZE_T Bytes, BOOLEAN ScanoutHint)
{
    if (!g_WideQseedEnabled || !ScanoutHint || DispIsTarget0CloneMode()) return FALSE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kScaledInternal); ++i) {
        UINT w = kScaledInternal[i].w, h = kScaledInternal[i].h;
        if (a740_mpo_primary_size(Bytes, w, h) || a740_mpo_primary_size(Bytes, h, w))
            return TRUE;
    }
    return FALSE;
}
#endif

/* Only displayable primaries compete for contiguous memory below 4 GiB.
 * Clone sources keep cached backing for the shared software blit. */
BOOLEAN DispNeedsContiguousScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical)
{
    SIZE_T t0Min = ROUND_TO_PAGES((SIZE_T)SHENG_FB_WIDTH * (SIZE_T)SHENG_FB_HEIGHT * 4u);
#ifdef ADRENO_TARGET_UKE
    SIZE_T t0Max = 30ULL * 1024ULL * 1024ULL;
#else
    SIZE_T t0Max = 26ULL * 1024ULL * 1024ULL;
#endif
    BOOLEAN isNativeT0 = (BOOLEAN)(AlignedSize >= t0Min && AlignedSize <= t0Max);
    BOOLEAN allowed = SeenHint ? ScanoutHint : IsCritical;

#ifdef ADRENO_TARGET_UKE
    if (DispIsScaledPrimary(AlignedSize, ScanoutHint)) return TRUE;
#endif
    if (!DpIsConnected()) {
        return (BOOLEAN)(allowed && isNativeT0);
    }

    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN isClone = (BOOLEAN)(t0Src >= 0 && t1Src == t0Src);

    BOOLEAN isNativeT1 = FALSE;
    ULONG dpW = g_DpCommitTiming.h_active;
    ULONG dpH = g_DpCommitTiming.v_active;
    if (dpW == 0u || dpH == 0u) {
        A740_DP_TIMING pref;
        RtlZeroMemory(&pref, sizeof(pref));
        if (DpGetPreferredTiming(&pref)) {
            dpW = pref.h_active;
            dpH = pref.v_active;
        }
    }
    if (dpW > 0u && dpH > 0u) {
        SIZE_T dpBase = ROUND_TO_PAGES((SIZE_T)dpW * (SIZE_T)dpH * 4u);
        /* Allow up to +1 MiB linear stride alignment padding (e.g. 256B-aligned rowPitch) */
        if (AlignedSize >= dpBase && AlignedSize <= dpBase + (1024ULL * 1024ULL)) {
            isNativeT1 = TRUE;
        }
    }

    /* A remaining non-native surface is software composed. */
    if (!isNativeT0 && !isNativeT1) {
        return FALSE;
    }

    /* In Clone mode, if a source fits in g_ShadowVa (<=24.7 MiB, e.g. 1080p Clone on a 1080p monitor),
     * Target 0 still has to CPU-read it to scale to 3048x2032; keep it MmCached so fused-clone blit flies! */
    if (isClone && !isNativeT0 && g_FbBytes > 0u && AlignedSize <= g_FbBytes) {
        return FALSE;
    }

    return (BOOLEAN)(allowed && (isNativeT0 || isNativeT1));
}

/* Mainline-aligned WC scanout classifier for MDSS SMMU Stage-1 + MPO3:
 * SM8550 MDSS DPU9 (apps_smmu) is NON-COHERENT with Adreno 740 (kgsl_smmu) / CPU L2/LLCC caches
 * (sm8550.dtsi: &gpu is dma-coherent, &mdss is NOT). Every surface scanned directly by DPU9
 * (DWM primary 3048x2032, Edge DirectComposition 3048x1936, video overlays, sub-window MPO planes)
 * MUST be allocated as Write-Combined (GPU NC + MDSS NC) so GPU writes bypass cache directly to
 * DRAM and never leave stale/white tiles in cache. Because Stage-1 SMMU scatters 4KB WC pages
 * anywhere in 8..16 GB RAM, this consumes ZERO <4 GiB contiguous RAM! */
BOOLEAN DispNeedsWcScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical)
{
    if (!DispMdssSmmuStage1Active()) {
        return DispNeedsContiguousScanout(AlignedSize, ScanoutHint, SeenHint, IsCritical);
    }
    if (AlignedSize < PAGE_SIZE || AlignedSize > MDSS_IOVA_SLOT_BYTES) {
        return FALSE;
    }
    if (ScanoutHint) {
        if (DpIsConnected() && DispIsTarget0CloneMode()) {
            SIZE_T t0Min = ROUND_TO_PAGES((SIZE_T)SHENG_FB_WIDTH * (SIZE_T)SHENG_FB_HEIGHT * 4u);
#ifdef ADRENO_TARGET_UKE
            SIZE_T t0Max = 30ULL * 1024ULL * 1024ULL;
#else
            SIZE_T t0Max = 26ULL * 1024ULL * 1024ULL;
#endif
            BOOLEAN isNativeT0 = (BOOLEAN)(AlignedSize >= t0Min && AlignedSize <= t0Max);
            if (!isNativeT0 && g_FbBytes > 0u && AlignedSize <= g_FbBytes) {
                return FALSE; /* Clone mode: keep MmCached for fast CPU dual-target scaling */
            }
        }
        return TRUE;
    }
    if (!SeenHint) {
        return DispNeedsContiguousScanout(AlignedSize, ScanoutHint, SeenHint, IsCritical);
    }
    return FALSE;
}

static VOID DispScaleRow4x(ULONG *RowOut, const ULONG *SrcRow, const ULONG *XMap,
                           ULONG OutW, BOOLEAN IsRgba, BOOLEAN UseLut)
{
    ULONG x = 0u;
    if (!IsRgba && !UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            RowOut[x]      = SrcRow[XMap[x]];
            RowOut[x + 1u] = SrcRow[XMap[x + 1u]];
            RowOut[x + 2u] = SrcRow[XMap[x + 2u]];
            RowOut[x + 3u] = SrcRow[XMap[x + 3u]];
        }
        for (; x < OutW; x++) RowOut[x] = SrcRow[XMap[x]];
    } else if (IsRgba && !UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            RowOut[x + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            RowOut[x + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            RowOut[x + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
    } else if (!IsRgba && UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            RowOut[x + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            RowOut[x + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            RowOut[x + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
    } else {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            RowOut[x + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            RowOut[x + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            RowOut[x + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
    }
}

static VOID DispComputeAspectRect(ULONG SrcW, ULONG SrcH, ULONG DstW, ULONG DstH,
                                  ULONG *OutX, ULONG *OutY, ULONG *OutW, ULONG *OutH)
{
    A740_VIEWPORT v = a740_viewport(SrcW, SrcH, DstW, DstH, A740_ROT_IDENTITY);
    *OutX = v.x;
    *OutY = v.y;
    *OutW = v.w;
    *OutH = v.h;
}

static VOID DispComputePanelRect(ULONG SrcW, ULONG SrcH, ULONG DstW, ULONG DstH,
                                 ULONG *OutX, ULONG *OutY, ULONG *OutW, ULONG *OutH)
{
    A740_VIEWPORT v = a740_viewport_ex(SrcW, SrcH, DstW, DstH, A740_ROT_IDENTITY,
                                       DispGetPanelStretchFill());
    *OutX = v.x;
    *OutY = v.y;
    *OutW = v.w;
    *OutH = v.h;
}

/* Single-pass fused dirty-row Clone blit: reads each cached source row ONCE, skips unchanged rows
 * via g_ShadowVa (0 extra RAM!), and scales dirty rows to BOTH Target 0 and Target 1 in one pass! */
static VOID DispBlitCloneSlice(CLONE_SLICE_JOB *Job, ULONG *RowBuf)
{
    SIZE_T srcRowBytes = (SIZE_T)Job->SrcW * 4u;
    ULONG dirtyRows = 0u;
    ULONG dst1Rows = 0u;
    ULONG y0 = 0u, y1 = 0u;

    if (Job->SyStart > 0u) {
        if (Job->Oh0 > 0u) {
            y0 = (ULONG)(((ULONGLONG)Job->SyStart * (ULONGLONG)Job->Oh0 + (ULONGLONG)Job->SrcH - 1ULL) / (ULONGLONG)Job->SrcH);
            while (y0 > 0u && (ULONG)(((ULONGLONG)(y0 - 1u) * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) >= Job->SyStart) y0--;
            while (y0 < Job->Oh0 && (ULONG)(((ULONGLONG)y0 * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) < Job->SyStart) y0++;
        }
        if (Job->Oh1 > 0u) {
            y1 = (ULONG)(((ULONGLONG)Job->SyStart * (ULONGLONG)Job->Oh1 + (ULONGLONG)Job->SrcH - 1ULL) / (ULONGLONG)Job->SrcH);
            while (y1 > 0u && (ULONG)(((ULONGLONG)(y1 - 1u) * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) >= Job->SyStart) y1--;
            while (y1 < Job->Oh1 && (ULONG)(((ULONGLONG)y1 * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) < Job->SyStart) y1++;
        }
    }

    for (ULONG sy = Job->SyStart; sy < Job->SyEnd; sy++) {
        ULONG y0End = y0;
        ULONG y1End = y1;
        while (y0End < Job->Oh0 && (ULONG)(((ULONGLONG)y0End * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) == sy) y0End++;
        while (y1End < Job->Oh1 && (ULONG)(((ULONGLONG)y1End * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) == sy) y1End++;

        const UCHAR *srcRow = Job->Src + (SIZE_T)sy * Job->SrcPitch;
        PUCHAR shRow = g_ShadowVa + (SIZE_T)sy * srcRowBytes;
        BOOLEAN rowChanged = Job->ForceAll0 || (RtlCompareMemory(shRow, srcRow, srcRowBytes) != srcRowBytes);
        BOOLEAN prevChanged = (!Job->ForceAll1 && Job->PrevDirtyBits != NULL && sy < 4096u &&
                               ((Job->PrevDirtyBits[sy >> 5] & (1u << (sy & 31u))) != 0u));
        if (!rowChanged && !Job->ForceAll1 && !prevChanged) {
            y0 = y0End;
            y1 = y1End;
            continue;
        }
        if (rowChanged) {
            RtlCopyMemory(shRow, srcRow, srcRowBytes);
            if (sy < 4096u) {
                Job->CurDirtyBits[sy >> 5] |= (1u << (sy & 31u));
            }
            dirtyRows++;
        }
        const ULONG *sRow = (const ULONG *)shRow;

        if (rowChanged && y0 < y0End) {
            if (Job->Ox0 > 0u) RtlZeroMemory(RowBuf, (SIZE_T)Job->Ox0 * 4u);
            if (Job->Ox0 + Job->Ow0 < Job->Dst0W) RtlZeroMemory(&RowBuf[Job->Ox0 + Job->Ow0], (SIZE_T)(Job->Dst0W - (Job->Ox0 + Job->Ow0)) * 4u);
            DispScaleRow4x(&RowBuf[Job->Ox0], sRow, g_ScaleXMap, Job->Ow0, Job->IsRgba, Job->UseLut0);
            for (ULONG y = y0; y < y0End; y++) {
                RtlCopyMemory(Job->Dst0 + (SIZE_T)(Job->Oy0 + y) * Job->Dst0Pitch, RowBuf, (SIZE_T)Job->Dst0W * 4u);
            }
        }
        if (y1 < y1End) {
            dst1Rows++;
            if (Job->Ox1 == 0u && Job->Oy1 == 0u && Job->Ow1 == Job->SrcW && Job->Oh1 == Job->SrcH && !Job->IsRgba && (y1End - y1) == 1u) {
                RtlCopyMemory(Job->Dst1 + (SIZE_T)y1 * Job->Dst1Pitch, sRow, srcRowBytes);
            } else {
                if (Job->Ox1 > 0u) RtlZeroMemory(RowBuf, (SIZE_T)Job->Ox1 * 4u);
                if (Job->Ox1 + Job->Ow1 < Job->Dst1W) RtlZeroMemory(&RowBuf[Job->Ox1 + Job->Ow1], (SIZE_T)(Job->Dst1W - (Job->Ox1 + Job->Ow1)) * 4u);
                DispScaleRow4x(&RowBuf[Job->Ox1], sRow, g_ScaleXMapDp, Job->Ow1, Job->IsRgba, FALSE);
                for (ULONG y = y1; y < y1End; y++) {
                    RtlCopyMemory(Job->Dst1 + (SIZE_T)(Job->Oy1 + y) * Job->Dst1Pitch, RowBuf, (SIZE_T)Job->Dst1W * 4u);
                }
            }
        }
        y0 = y0End;
        y1 = y1End;
    }
    Job->OutDirtyRows = dirtyRows;
    Job->OutDst1Rows = dst1Rows;
}

static ULONG DispBlitCloneDualDirty(
    PUCHAR Dst0, ULONG Dst0W, ULONG Dst0H, ULONG Dst0Pitch, BOOLEAN UseLut0,
    PUCHAR Dst1, ULONG Dst1W, ULONG Dst1H, ULONG Dst1Pitch,
    const UCHAR *Src, ULONG SrcW, ULONG SrcH, ULONG SrcPitch,
    BOOLEAN IsRgba, BOOLEAN ForceAll0, BOOLEAN ForceAll1,
    ULONG *PrevDirtyBits, ULONG *OutDst1Rows)
{
    ULONG ox0, oy0, ow0, oh0;
    ULONG ox1, oy1, ow1, oh1;
    ULONG curDirtyBits[128];
    CLONE_SLICE_JOB topJob;

    RtlZeroMemory(curDirtyBits, sizeof(curDirtyBits));

    DispComputePanelRect(SrcW, SrcH, Dst0W, Dst0H, &ox0, &oy0, &ow0, &oh0);
    DispComputeAspectRect(SrcW, SrcH, Dst1W, Dst1H, &ox1, &oy1, &ow1, &oh1);

    for (ULONG x = 0u; x < ow0; x++) {
        ULONG sx = (ULONG)(((ULONGLONG)x * (ULONGLONG)SrcW) / (ULONGLONG)ow0);
        if (sx >= SrcW) sx = SrcW - 1u;
        g_ScaleXMap[x] = sx;
    }
    for (ULONG x = 0u; x < ow1; x++) {
        ULONG sx = (ULONG)(((ULONGLONG)x * (ULONGLONG)SrcW) / (ULONGLONG)ow1);
        if (sx >= SrcW) sx = SrcW - 1u;
        g_ScaleXMapDp[x] = sx;
    }

    if (ForceAll0) {
        for (ULONG y = 0u; y < oy0; y++) RtlZeroMemory(Dst0 + (SIZE_T)y * Dst0Pitch, (SIZE_T)Dst0W * 4u);
        for (ULONG y = oy0 + oh0; y < Dst0H; y++) RtlZeroMemory(Dst0 + (SIZE_T)y * Dst0Pitch, (SIZE_T)Dst0W * 4u);
    }
    if (ForceAll1) {
        for (ULONG y = 0u; y < oy1; y++) RtlZeroMemory(Dst1 + (SIZE_T)y * Dst1Pitch, (SIZE_T)Dst1W * 4u);
        for (ULONG y = oy1 + oh1; y < Dst1H; y++) RtlZeroMemory(Dst1 + (SIZE_T)y * Dst1Pitch, (SIZE_T)Dst1W * 4u);
    }

    topJob.Dst0 = Dst0; topJob.Dst0W = Dst0W; topJob.Dst0H = Dst0H; topJob.Dst0Pitch = Dst0Pitch; topJob.UseLut0 = UseLut0;
    topJob.Ox0 = ox0; topJob.Oy0 = oy0; topJob.Ow0 = ow0; topJob.Oh0 = oh0;
    topJob.Dst1 = Dst1; topJob.Dst1W = Dst1W; topJob.Dst1H = Dst1H; topJob.Dst1Pitch = Dst1Pitch;
    topJob.Ox1 = ox1; topJob.Oy1 = oy1; topJob.Ow1 = ow1; topJob.Oh1 = oh1;
    topJob.Src = Src; topJob.SrcW = SrcW; topJob.SrcH = SrcH; topJob.SrcPitch = SrcPitch;
    topJob.IsRgba = IsRgba; topJob.ForceAll0 = ForceAll0; topJob.ForceAll1 = ForceAll1;
    topJob.PrevDirtyBits = PrevDirtyBits; topJob.CurDirtyBits = curDirtyBits;
    topJob.OutDirtyRows = 0u; topJob.OutDst1Rows = 0u;

    ULONG midSy = (SrcH / 2u) & ~31u; /* 32-row aligned so curDirtyBits[] words never overlap between threads */
    if (g_CloneThread != NULL && midSy >= 64u && midSy < SrcH) {
        g_CloneSliceJob = topJob;
        g_CloneSliceJob.SyStart = midSy;
        g_CloneSliceJob.SyEnd = SrcH;
        KeMemoryBarrier();
        KeSetEvent(&g_CloneKickEvent, IO_VIDEO_INCREMENT, FALSE);

        topJob.SyStart = 0u;
        topJob.SyEnd = midSy;
        DispBlitCloneSlice(&topJob, g_ScaleRowBuf);

        KeWaitForSingleObject(&g_CloneDoneEvent, Executive, KernelMode, FALSE, NULL);
        topJob.OutDirtyRows += g_CloneSliceJob.OutDirtyRows;
        topJob.OutDst1Rows += g_CloneSliceJob.OutDst1Rows;
    } else {
        topJob.SyStart = 0u;
        topJob.SyEnd = SrcH;
        DispBlitCloneSlice(&topJob, g_ScaleRowBuf);
    }

    if (PrevDirtyBits != NULL) {
        RtlCopyMemory(PrevDirtyBits, curDirtyBits, sizeof(curDirtyBits));
    }
    if (OutDst1Rows != NULL) {
        *OutDst1Rows = topJob.OutDst1Rows;
    }
    return topJob.OutDirtyRows;
}

static __inline ULONG DispLerpBgra256(ULONG A, ULONG B, ULONG W)
{
    ULONG inv = 256u - W;
    ULONG rbA = A & 0x00FF00FFu;
    ULONG rbB = B & 0x00FF00FFu;
    ULONG gA  = (A >> 8) & 0x000000FFu;
    ULONG gB  = (B >> 8) & 0x000000FFu;
    ULONG rb  = (((rbA * inv + rbB * W) + 0x00800080u) >> 8) & 0x00FF00FFu;
    ULONG g   = ((gA * inv + gB * W + 128u) >> 8) & 0x000000FFu;
    return 0xFF000000u | rb | (g << 8);
}

static VOID DispLoadScaleSrcRow(ULONG *DstBuf, const UCHAR *Src, ULONG Sy, ULONG SrcW, ULONG SrcPitch, BOOLEAN IsRgba)
{
    const ULONG *srcRow = (const ULONG *)(Src + (SIZE_T)Sy * SrcPitch);
    /* Burst-copy once from potentially Write-Combined (WC) primary BO into L1-cached line buffer */
    RtlCopyMemory(DstBuf, srcRow, (SIZE_T)SrcW * 4u);
    if (IsRgba) {
        for (ULONG i = 0u; i < SrcW; i++) {
            ULONG p = DstBuf[i];
            DstBuf[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
    }
}

static VOID DispBlitScaledAspect(PUCHAR Dst, ULONG DstW, ULONG DstH, ULONG DstPitch,
                                 const UCHAR *Src, ULONG SrcW, ULONG SrcH, ULONG SrcPitch,
                                 BOOLEAN IsRgba, BOOLEAN UseLut, BOOLEAN ClearBorders,
                                 BOOLEAN StretchFill)
{
    ULONG outW, outH, outX, outY;

    if (Dst == NULL || Src == NULL || DstW == 0u || DstH == 0u || SrcW == 0u || SrcH == 0u ||
        DstW > 4096u || SrcW > 4096u || DstPitch < DstW * 4u || SrcPitch < SrcW * 4u) {
        return;
    }

    if (StretchFill) {
        outX = 0u; outY = 0u; outW = DstW; outH = DstH;
    } else {
        DispComputeAspectRect(SrcW, SrcH, DstW, DstH, &outX, &outY, &outW, &outH);
    }

    /* Half-pixel-centered fixed-point (8-bit, 0..256) horizontal bilinear lookup table */
    {
        LONGLONG maxU = ((LONGLONG)(SrcW - 1u)) * 256LL;
        for (ULONG x = 0u; x < outW; x++) {
            LONGLONG uFp = ((((LONGLONG)x * 2LL + 1LL) * (LONGLONG)SrcW * 256LL) / ((LONGLONG)outW * 2LL)) - 128LL;
            if (uFp < 0LL) uFp = 0LL;
            if (uFp > maxU) uFp = maxU;
            ULONG sx0 = (ULONG)(uFp >> 8);
            ULONG wx  = (ULONG)(uFp & 255LL);
            if (SrcW <= 1u) {
                sx0 = 0u;
                wx  = 0u;
            } else if (sx0 + 1u >= SrcW) {
                sx0 = SrcW - 2u;
                wx  = 256u;
            }
            g_ScaleBilinX0[x] = sx0;
            g_ScaleBilinWx[x] = (USHORT)wx;
        }
    }

    if (ClearBorders) {
        for (ULONG y = 0u; y < outY; y++) {
            RtlZeroMemory(Dst + (SIZE_T)y * DstPitch, (SIZE_T)DstW * 4u);
        }
        for (ULONG y = outY + outH; y < DstH; y++) {
            RtlZeroMemory(Dst + (SIZE_T)y * DstPitch, (SIZE_T)DstW * 4u);
        }
    }
    if (outX > 0u) {
        RtlZeroMemory(g_ScaleRowBuf, (SIZE_T)outX * 4u);
    }
    if (outX + outW < DstW) {
        RtlZeroMemory(&g_ScaleRowBuf[outX + outW], (SIZE_T)(DstW - (outX + outW)) * 4u);
    }

    ULONG *bufA = g_ScaleSrcRowBuf;
    ULONG *bufB = g_ScaleSrcRowBufB;
    ULONG cachedA = ~0u;
    ULONG cachedB = ~0u;
    LONGLONG maxV = ((LONGLONG)(SrcH - 1u)) * 256LL;

    for (ULONG y = 0u; y < outH; y++) {
        LONGLONG vFp = ((((LONGLONG)y * 2LL + 1LL) * (LONGLONG)SrcH * 256LL) / ((LONGLONG)outH * 2LL)) - 128LL;
        if (vFp < 0LL) vFp = 0LL;
        if (vFp > maxV) vFp = maxV;
        ULONG sy0 = (ULONG)(vFp >> 8);
        ULONG wy  = (ULONG)(vFp & 255LL);
        ULONG sy1;
        if (SrcH <= 1u) {
            sy0 = 0u;
            sy1 = 0u;
            wy  = 0u;
        } else if (sy0 + 1u >= SrcH) {
            sy0 = SrcH - 2u;
            sy1 = SrcH - 1u;
            wy  = 256u;
        } else {
            sy1 = sy0 + 1u;
        }

        if (sy0 == cachedB && sy1 != cachedA) {
            ULONG *tmp = bufA; bufA = bufB; bufB = tmp;
            ULONG tc = cachedA; cachedA = cachedB; cachedB = tc;
        }
        if (cachedA != sy0) {
            DispLoadScaleSrcRow(bufA, Src, sy0, SrcW, SrcPitch, IsRgba);
            cachedA = sy0;
        }
        if (sy1 != sy0 && cachedB != sy1) {
            DispLoadScaleSrcRow(bufB, Src, sy1, SrcW, SrcPitch, IsRgba);
            cachedB = sy1;
        }

        const ULONG *row0 = bufA;
        const ULONG *row1 = (sy1 == sy0) ? bufA : bufB;
        ULONG *rowOut = &g_ScaleRowBuf[outX];

        if (SrcW <= 1u) {
            ULONG p = (wy == 0u) ? row0[0] : DispLerpBgra256(row0[0], row1[0], wy);
            if (UseLut) {
                p = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
            }
            for (ULONG x = 0u; x < outW; x++) rowOut[x] = p;
        } else if (!UseLut) {
            if (wy == 0u) {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG sx0 = g_ScaleBilinX0[x];
                    rowOut[x] = DispLerpBgra256(row0[sx0], row0[sx0 + 1u], g_ScaleBilinWx[x]);
                }
            } else if (wy == 256u) {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG sx0 = g_ScaleBilinX0[x];
                    rowOut[x] = DispLerpBgra256(row1[sx0], row1[sx0 + 1u], g_ScaleBilinWx[x]);
                }
            } else {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG sx0 = g_ScaleBilinX0[x];
                    ULONG wx  = g_ScaleBilinWx[x];
                    ULONG top = DispLerpBgra256(row0[sx0], row0[sx0 + 1u], wx);
                    ULONG bot = DispLerpBgra256(row1[sx0], row1[sx0 + 1u], wx);
                    rowOut[x] = DispLerpBgra256(top, bot, wy);
                }
            }
        } else {
            for (ULONG x = 0u; x < outW; x++) {
                ULONG sx0 = g_ScaleBilinX0[x];
                ULONG wx  = g_ScaleBilinWx[x];
                ULONG top = DispLerpBgra256(row0[sx0], row0[sx0 + 1u], wx);
                ULONG bot = (wy == 0u) ? top : DispLerpBgra256(row1[sx0], row1[sx0 + 1u], wx);
                ULONG p   = (wy == 0u) ? top : DispLerpBgra256(top, bot, wy);
                rowOut[x] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
            }
        }
        RtlCopyMemory(Dst + (SIZE_T)(outY + y) * DstPitch, g_ScaleRowBuf, (SIZE_T)DstW * 4u);
    }
}

VOID DispPresentRects(A740_ALLOCATION *Dst, const UCHAR *DstPixels, const RECT *Rects, ULONG Count)
{
    ULONG i;
    ULONG dstPitch;
    A740_ALLOCATION *curTgt0, *curTgt1;
    BOOLEAN isPrimary, forTgt0, forTgt1;

    if (!g_DispStarted || g_FbVa == NULL || Dst == NULL || DstPixels == NULL || Rects == NULL || Count == 0) {
        return;
    }
    isPrimary = (BOOLEAN)((Dst->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u);
    curTgt0 = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL);
    curTgt1 = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL);
    forTgt0 = (BOOLEAN)(a740_disp_present_matches_target(
        Dst == curTgt0, isPrimary,
        (int32_t)InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0),
        (uint32_t)Dst->Desc.vidpn) != 0);
    forTgt1 = (BOOLEAN)(a740_disp_present_matches_target(
        Dst == curTgt1, isPrimary,
        (int32_t)InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0),
        (uint32_t)Dst->Desc.vidpn) != 0);
    if (forTgt0 || forTgt1) DispNoteTarget(Dst);
    if (forTgt1 && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        if (Dst != curTgt1) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, Dst);
        }
        InterlockedExchange(&g_DpScanPending, 1);
        DispKickScanout();
    }
    if (!forTgt0) {
        return;
    }
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_FbVa != NULL) {
        DispNoteConsumer(Dst->Bo);
        g_FlipAlloc = Dst;
        dstPitch = Dst->Desc.pitch ? Dst->Desc.pitch : g_PostInfo.Pitch;
        if (dstPitch >= 4u) {
            LONG maxW = (LONG)g_PostInfo.Width;
            LONG maxH = (LONG)g_PostInfo.Height;
            LONG pitchW = (LONG)(dstPitch / 4u);
            LONG sizeH = (LONG)(Dst->Size / dstPitch);
            if (Dst->Desc.width != 0 && (LONG)Dst->Desc.width < maxW) maxW = (LONG)Dst->Desc.width;
            if (Dst->Desc.height != 0 && (LONG)Dst->Desc.height < maxH) maxH = (LONG)Dst->Desc.height;
            if (pitchW < maxW) maxW = pitchW;
            if (sizeH < maxH) maxH = sizeH;

            ULONG fbW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
            ULONG fbH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
            ULONG rawW = Dst->Desc.width ? Dst->Desc.width : fbW;
            ULONG rawH = Dst->Desc.height ? Dst->Desc.height : fbH;
            ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
            ULONG swRot = a740_rot_needs_sw_transform(activeRot, rawW, rawH, fbW, fbH);
            if ((ULONG)pitchW < rawW) rawW = (ULONG)pitchW;
            if ((ULONG)sizeH < rawH) rawH = (ULONG)sizeH;
            /* Transformed damage (including software cursor updates) needs
             * the same full-frame sampling origin as an ordinary flip. */
            if (rawW && rawH && (swRot || rawW != fbW || rawH != fbH)) {
                BOOLEAN isRgba = (Dst->Desc.format == 32u);
                BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                g_Tgt0LastScaledSrcW = g_Tgt0LastScaledSrcH = 0u;
                if (swRot) {
                    a740_rot_blit_32x32_ex(swRot, DstPixels, rawW, rawH, dstPitch,
                        (uint8_t *)g_FbVa, NULL, fbW, fbH, g_PostInfo.Pitch, 1, isRgba, g_LutActive,
                        (const uint32_t *)g_LutR, (const uint32_t *)g_LutG, (const uint32_t *)g_LutB,
                        (uint32_t (*)[32])g_RotTile, DispGetPanelStretchFill());
                } else {
                    DispBlitScaledAspect((PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch,
                                         DstPixels, rawW, rawH, dstPitch, isRgba, g_LutActive, TRUE,
                                         DispGetPanelStretchFill() != 0u);
                }
                g_ShadowDirty = TRUE;
                if (needRevert) {
                    KeMemoryBarrier();
                    DispRevertToSplashFbEx(FALSE, Dst);
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
            g_Tgt0LastScaledSrcW = g_Tgt0LastScaledSrcH = 0u;
            for (i = 0; i < Count; i++) {
                RECT r = Rects[i];
                LONGLONG w;

                if (r.left < 0) r.left = 0;
                if (r.top < 0) r.top = 0;
                if (r.right > maxW) r.right = maxW;
                if (r.bottom > maxH) r.bottom = maxH;
                /* 64-bit: e.g. left = 1, right = INT32_MIN overflowed to a huge positive width */
                w = (LONGLONG)r.right - (LONGLONG)r.left;
                if (w <= 0 || r.bottom <= r.top) {
                    continue;
                }
                {
                    LONG y;
                    SIZE_T rectBytes = (SIZE_T)w * 4u;
                    BOOLEAN isRgba = (Dst->Desc.format == 32u);
                    if (isRgba != g_LastScanRgba) {
                        g_ShadowDirty = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    if (g_ShadowVa != NULL) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory(g_ShadowVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    }
                    if (isRgba) {
                        if (!g_LutActive) {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaToBgra((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                  (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                  (ULONG)w);
                            }
                        } else {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                   (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                   (ULONG)w);
                            }
                        }
                    } else if (!g_LutActive) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    } else {
                        for (y = r.top; y < r.bottom; y++) {
                            CopyRowWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                           (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                           (ULONG)w);
                        }
                    }
                }
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static BOOLEAN DispComputeDirectScanoutPa(ULONGLONG MdlBasePa, ULONGLONG BoSize, BOOLEAN HasBo,
                                          ULONG BoOffset, ULONG SrcPitch, ULONG CopyH,
                                          ULONGLONG *OutBasePa, ULONGLONG *OutEndOff)
{
    ULONGLONG boOff = (ULONGLONG)BoOffset;
    ULONGLONG copyBytes = (ULONGLONG)SrcPitch * (ULONGLONG)CopyH;
    ULONGLONG endOff = boOff + copyBytes;

    if (copyBytes == 0ULL || endOff < boOff) {
        return FALSE;
    }
    if (HasBo) {
        if (endOff > BoSize) {
            return FALSE;
        }
    } else if (boOff != 0ULL) {
        return FALSE;
    }
    if (MdlBasePa == 0ULL || MdlBasePa > 0xFFFFFFFFULL ||
        boOff > (0xFFFFFFFFULL - MdlBasePa)) {
        return FALSE;
    }
    if (copyBytes > (0xFFFFFFFFULL - (MdlBasePa + boOff))) {
        return FALSE;
    }
    *OutBasePa = MdlBasePa + boOff;
    if (OutEndOff != NULL) {
        *OutEndOff = endOff;
    }
    return TRUE;
}

static BOOLEAN DispMpoPanelReady(VOID)
{
    return g_DispStarted && !g_DisplayBlank && !g_DispLowPower &&
           g_IntfTimingValid && g_MdssSmmuActive && g_Tgt0SrcId >= 0 &&
           g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa);
}

/* CheckMPO3 cannot create mappings. Only stage 1 can supply a missing
 * IOVA for scattered backing later in the passive worker. */
static BOOLEAN DispMpoCanScanAlloc(const A740_ALLOCATION *Al)
{
    if (!Al || !Al->Bo || !Al->Bo->Mdl || !BoIsWc(Al->Bo) ||
        Al->Desc.bo_offset >= Al->Bo->Size) return FALSE;
    return Al->Bo->Contiguous ||
           InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0) != 0 ||
           (DispMdssSmmuStage1Active() && Al->Bo->Size <= MDSS_IOVA_SLOT_BYTES);
}

static BOOLEAN DispTryZeroCopyDirectScanout(const A740_PANEL_FLIP *Flip, ULONG SrcPitch, ULONG CopyW, ULONG CopyH)
{
    A740_ALLOCATION *Al = Flip->Alloc;
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pageCount, i;
    ULONGLONG basePa, rightPa, endOff;
    BOOLEAN knownContig = FALSE;
    ULONG flipNum;

    if (!g_ZeroCopyHwVerified || g_MdpVa == NULL || g_DispCcVa == NULL || g_LutActive || Al == NULL) {
        return FALSE;
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width ? Al->Desc.width : CopyW,
            Al->Desc.height ? Al->Desc.height : CopyH,
            g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT) != 0u) {
        return FALSE;
    }
    if (Al->Bo != NULL) {
        if (!DispMpoCanScanAlloc(Al)) return FALSE;
        mdl = Al->Bo->Mdl;
        knownContig = Al->Bo->Contiguous;
    } else {
        if (Al->Desc.bo_offset != 0u) {
            return FALSE;
        }
        mdl = Al->ApMdl;
    }
    if (mdl == NULL || CopyW < 2u || CopyH == 0u ||
        CopyW != g_PostInfo.Width || CopyH != g_PostInfo.Height || SrcPitch != g_PostInfo.Pitch) {
        return FALSE;
    }
    if (!IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }
    if (!g_MdssSmmuActive) {
        if (g_MdssSmmuAttempted) {
            return FALSE;
        }
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            return FALSE;
        }
    }
    ULONGLONG mdlBase = 0ULL;
    if (Al->Bo != NULL && !knownContig) {
        ULONG iova = DispMdssEnsureBoIova(Al->Bo);
        if (iova == 0u) {
            return FALSE;
        }
        mdlBase = (ULONGLONG)iova;
        knownContig = TRUE;
    } else {
        pfns = MmGetMdlPfnArray(mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(mdlBase,
                                    Al->Bo != NULL ? (ULONGLONG)Al->Bo->Size : 0ULL,
                                    (BOOLEAN)(Al->Bo != NULL),
                                    Al->Desc.bo_offset, SrcPitch, CopyH,
                                    &basePa, &endOff)) {
        return FALSE;
    }
    if (endOff > (ULONGLONG)MmGetMdlByteCount(mdl)) {
        return FALSE;
    }
    pageCount = ADDRESS_AND_SIZE_TO_SPAN_PAGES(MmGetMdlVirtualAddress(mdl), (SIZE_T)endOff);
    if (pageCount == 0u) {
        return FALSE;
    }
    if (!knownContig) {
        pfns = MmGetMdlPfnArray(mdl);
        for (i = 1u; i < pageCount; i++) {
            if (pfns[i] != pfns[i - 1u] + 1u) {
                return FALSE; /* non-contiguous pages: fall back safely to dirty-row copy */
            }
        }
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(CopyW, 4u));
    ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigLeftUnpack);
    ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigRightUnpack);
    if (!DispWaitPanelFlushPassive(g_ActiveFlushMask)) return FALSE;
    KIRQL flipIrql;
    if (!DispTryLockPanel(&flipIrql)) return FALSE;
    if (!DispPanelFlipCurrent(Flip) || !DispMpoPanelReady()) {
        DispUnlockPanel(flipIrql);
        return FALSE;
    }
    BOOLEAN reconfigure = DispMpoNeedsSinglePlaneReconfig(Flip->Layer);
    BOOLEAN fmtChanged = (BOOLEAN)(wantLeftUnpack != g_CurLeftUnpack || wantRightUnpack != g_CurRightUnpack);
    BOOLEAN addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || SrcPitch != g_LastDirectPitch || fmtChanged || reconfigure);
    ULONG frameBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                      : 0u;
    ULONG ctlFlushBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;
    ULONG mask = DispDirectFlushMaskLocked();
    if (addrChanged && !DispPanelCanArmFlush(mask)) {
        DispUnlockPanel(flipIrql);
        return FALSE;
    }
    mask = addrChanged ? DispMpoRestoreSinglePlaneLocked((ULONG)basePa, SrcPitch, Al->Desc.format, Flip->Layer) : 0u;
    DispTrackPanelFlipLocked(Flip, Al->Bo, frameBefore, ctlFlushBefore, mask);
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    g_LastDirectPitch = SrcPitch;
    DispUnlockPanel(flipIrql);

    if (flipNum == 1u && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: ZERO-COPY SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to 0x%x WC scanout\n",
                     cbFsr, (ULONG)g_PostInfo.PhysicAddress.QuadPart);
            return FALSE;
        }
    }
    if (flipNum == 1u || (flipNum % 241u) == 0u) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, CopyW, CopyH, SrcPitch);
    }
    return TRUE;
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DPU9 flip fast-path: eliminates the
 * 3-hop DIRQL->DPC->Thread->Mutex latency so 120 Hz DWM flips latch directly into MDP VIG0/VIG1! */
static BOOLEAN DispTryImmediateDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId)
{
    ULONG srcPitch, pitchW, sizeH, copyW, copyH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa, rightPa;
    ULONG flipNum;
    BOOLEAN addrChanged;
    ULONG frameBefore, ctlFlushBefore = 0u;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MpoTopologyVerified || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0 ||
        Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }
    ULONG boIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (!Al->Bo->Contiguous && boIova == 0u) {
        return FALSE; /* First flip of a scattered BO maps MDSS Stage-1 IOVA at PASSIVE_LEVEL */
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width, Al->Desc.height,
            g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT) != 0u) {
        return FALSE;
    }
    if (!BoIsWc(Al->Bo) || Al->Bo->SubmitPins > 0u) {
        return FALSE;
    }
    if (!MsmTryPresentReady(Al)) return FALSE;
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    copyW = g_PostInfo.Width;
    copyH = g_PostInfo.Height;
    if (Al->Desc.width != 0u && Al->Desc.height != 0u &&
        (Al->Desc.width != g_PostInfo.Width || Al->Desc.height != g_PostInfo.Height)) {
        /* Non-native scaled internal mode: try DIRQL zero-copy DPU9 QSEED4 hardware scaler! */
        ULONG sw = Al->Desc.width;
        ULONG sh = Al->Desc.height;
        if (pitchW < sw) sw = pitchW;
        if (sizeH < sh) sh = sizeH;
        if (DispTryQseed4ScaledScanout(Al, srcPitch, sw, sh, NULL)) {
            g_ScanCount++;
            g_ShadowDirty = TRUE;
            return TRUE;
        }
        return FALSE; /* Fallback to DispScanoutWork (maps IOVA on first flip, or CPU bilinear for Clone/LUT) */
    }
    if (pitchW < copyW) copyW = pitchW;
    if (sizeH < copyH) copyH = sizeH;
    if (copyW < 2u || copyH == 0u || copyW != g_PostInfo.Width || copyH != g_PostInfo.Height) {
        return FALSE;
    }
    ULONGLONG mdlBase = 0ULL;
    if (boIova != 0u) {
        mdlBase = (ULONGLONG)boIova;
    } else {
        pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(mdlBase,
                                    (ULONGLONG)Al->Bo->Size,
                                    TRUE,
                                    Al->Desc.bo_offset, srcPitch, copyH,
                                    &basePa, NULL)) {
        return FALSE;
    }
    ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigLeftUnpack);
    ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigRightUnpack);
    /* Non-blocking atomic try-lock: safe at DIRQL (never spins against lower-IRQL holder!) */
    KIRQL flipIrql;
    if (!DispTryLockPanel(&flipIrql)) {
        return FALSE;
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(copyW, 4u));
    BOOLEAN reconfigure = DispMpoNeedsSinglePlaneReconfig(0u);
    BOOLEAN fmtChanged = (BOOLEAN)(wantLeftUnpack != g_CurLeftUnpack || wantRightUnpack != g_CurRightUnpack);
    addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || srcPitch != g_LastDirectPitch || fmtChanged || reconfigure);
    ULONG mask = DispDirectFlushMaskLocked();
    if (g_MpoActive || g_FlipAlloc != Al || !DispMpoPanelReady() ||
        (addrChanged && !DispPanelCanArmFlush(mask))) {
        DispUnlockPanel(flipIrql);
        return FALSE;
    }
    frameBefore = g_IntfTimingValid
                ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                : 0u;
    ctlFlushBefore = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
    mask = addrChanged ? DispMpoRestoreSinglePlaneLocked((ULONG)basePa, srcPitch, Al->Desc.format, 0u) : 0u;
    DispTrackPanelFlipLocked(NULL, Al->Bo, frameBefore, ctlFlushBefore, mask);
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    g_LastDirectPitch = srcPitch;
    DispRecordCommittedFlip(PrimaryAddr, PresentId, mask != 0u, frameBefore, ctlFlushBefore, g_IntfTimingValid);
    g_ScanCount++;
    g_ShadowDirty = TRUE;
    DispUnlockPanel(flipIrql);

    if (KeGetCurrentIrql() == PASSIVE_LEVEL && (flipNum == 1u || (flipNum % 241u) == 0u)) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, copyW, copyH, srcPitch);
    }
    return TRUE;
}

static ULONG DispPanelScanoutLocked(VOID);
static ULONG DispDpScanoutLocked(VOID);

/* The worker can reproduce an entire linear RGB surface, never a cropped
 * window, a video plane or a transparent overlay by itself. WDDM assigns
 * the largest LayerIndex to the bottom of the stack. */
static BOOLEAN DispMpoOpaquePrimary(const A740_MPO_LAYER_STATE *Layer)
{
    const A740_ALLOCATION *al = Layer->Alloc;
    if (!al || Layer->AlphaBlend || Layer->Rotation != D3DDDI_ROTATION_IDENTITY ||
        (Layer->FlipFlags & 3u) || al->Desc.reserved[0] == 0xA740D111u ||
        !al->Desc.format || !a740_mpo_is_supported_format(al->Desc.format) ||
        a740_mpo_is_yuv_format(al->Desc.format)) return FALSE;
    ULONG pitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
    if (!al->Desc.width || !al->Desc.height || al->Desc.width > pitch / 4u ||
        (ULONGLONG)al->Desc.height * pitch > al->Size) return FALSE;
    return Layer->SrcRect.left == 0 && Layer->SrcRect.top == 0 &&
           Layer->SrcRect.right == (LONG)al->Desc.width && Layer->SrcRect.bottom == (LONG)al->Desc.height &&
           Layer->DstRect.left == 0 && Layer->DstRect.top == 0 &&
           Layer->DstRect.right == (LONG)g_PostInfo.Width && Layer->DstRect.bottom == (LONG)g_PostInfo.Height &&
           (!Layer->HasClipRect || (Layer->ClipRect.left <= 0 && Layer->ClipRect.top <= 0 &&
             Layer->ClipRect.right >= Layer->DstRect.right && Layer->ClipRect.bottom >= Layer->DstRect.bottom));
}

static BOOLEAN DispSnapshotPanelFlip(A740_PANEL_FLIP *Flip)
{
    if (!DispMpoSnapshotLayers(Flip->Layers, &Flip->Seq)) return FALSE;
    Flip->Count = 0u;
    Flip->Layer = 0u;
    Flip->Mpo = (BOOLEAN)(InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0);
    Flip->Addr = g_FlipAddr;
    Flip->PresentId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0);
    Flip->Alloc = g_FlipAlloc;
    if (Flip->Mpo) {
        Flip->Alloc = NULL;
        for (ULONG l = 0; l < DPU9_MPO_MAX_PLANES; ++l)
            if (Flip->Layers[l].Enabled) ++Flip->Count;
        for (ULONG l = DPU9_MPO_MAX_PLANES; l > 0u; --l) {
            const A740_MPO_LAYER_STATE *ls = &Flip->Layers[l - 1u];
            if (!ls->Enabled || (Flip->Count > 1u && !DispMpoOpaquePrimary(ls))) continue;
            Flip->Layer = l - 1u;
            Flip->Alloc = ls->Alloc;
            Flip->Addr = ls->SegAddr;
            Flip->PresentId = ls->PresentId;
            break;
        }
    }
    return DispPanelFlipCurrent(Flip);
}

/* A dropped presentation is an ID-only operation. Never manufacture a
 * hardware latch, clear a live owner or install the unscanned source.
 * A pending hardware commit carries the newer ID to its actual latch. */
static VOID DispAcknowledgePanelFlip(const A740_PANEL_FLIP *Flip)
{
    KIRQL irql;
    KeAcquireSpinLock(&g_DirectFlipLock, &irql);
    if (DispPanelFlipCurrent(Flip)) {
        if (Flip->Alloc || Flip->PresentId)
            DispRecordCommittedFlip(Flip->Addr, Flip->PresentId, FALSE, 0u, MAXULONG, TRUE);
        if (Flip->Mpo) {
            g_MpoFlush.DroppedSeq = Flip->Seq;
            InterlockedCompareExchange(&g_MpoFlush.RetrySeq, 0, Flip->Seq);
            for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; ++l) {
                A740_MPO_LAYER_LATCH *st = &g_MpoLayerLatch[l];
                if (!Flip->Layers[l].Touched) continue;
                LONG64 id = (LONG64)Flip->Layers[l].PresentId;
                InterlockedExchange64(&st->CommittedPresentId, id);
                if (!st->FlushPendingSeq) InterlockedExchange64(&st->LatchedPresentId, id);
                InterlockedExchange(&st->Active, 1);
            }
        }
    }
    DispUnlockPanel(irql);
}

/* A failed arm leaves the old hardware front live. On a transient
 * conflict give the worker one fresh VBlank attempt before dropping the
 * frame. Never queue a retry after acknowledging the copy. */
static VOID DispAbortPanelStage(const A740_PANEL_FLIP *Flip)
{
    g_ShadowDirty = TRUE;
    if (!DispPanelFlipCurrent(Flip)) return;
    if (Flip->Mpo && g_VsyncEnabled && DispMpoPanelReady() &&
        g_MpoFlush.StageRetrySeq != Flip->Seq) {
        g_MpoFlush.StageRetrySeq = Flip->Seq;
        InterlockedExchange(&g_MpoFlush.RetrySeq, Flip->Seq);
    } else {
        DispAcknowledgePanelFlip(Flip);
    }
}

/* Worker and EngThread fallback. The locked pass returns only an unresolved
 * producer fence, never a borrowed allocation, layer snapshot or mapping.
 * Consume a kick only immediately before rebuilding ALL live target state. */
static VOID DispRunScanout(BOOLEAN IsDpTarget)
{
    volatile LONG *pending = IsDpTarget ? &g_DpScanPending : &g_ScanPending;
    const ULONG sliceMs = 50u;
    A740_SCAN_WAIT wait = {0};

    for (;;) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        InterlockedExchange(pending, 0);
        if (!g_DispStarted) break;
        ULONG fence = IsDpTarget ? DispDpScanoutLocked() : DispPanelScanoutLocked();
        if (!fence) break;

        int action = a740_scan_wait_next(&wait, fence, A740_CROSS_RING_SYNC_TIMEOUT_MS / sliceMs);
        if (action == A740_SCAN_TIMEOUT) {
            /* Retire the live PresentId without programming unfinished pixels.
             * A racing kick belongs to the next pass. */
            if (g_DispStarted && !*pending) {
                if (IsDpTarget) {
                    ULONGLONG id = (ULONGLONG)InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
                    DispDpRecordCommittedFlip(g_DpFlipAddr, id, FALSE, 0u, 0u, 0u, FALSE, NULL, FALSE);
                } else {
                    A740_PANEL_FLIP flip;
                    if (DispSnapshotPanelFlip(&flip)) DispAcknowledgePanelFlip(&flip);
                }
            }
            break;
        }
        /* Keep the entire software queue visible to DispScanoutBusy (V2)
         * until the next locked pass, including on the last retry. */
        InterlockedExchange(pending, 1);
        if (action == A740_SCAN_REQUEUE) {
            if (KeGetCurrentThread() != g_ScanThread) DispKickScanout();
            break;
        }
        KeReleaseMutex(&g_ScanLock, FALSE);
        MsmNotifyScanout();
        if (!a740_disp_flip_wait_aborted(g_DispStarted, IsDpTarget, g_DisplayBlank,
                                         g_DpActive, g_DpVisible))
            (void)HwWaitFenceEx(fence, sliceMs, FALSE);
        /* Completion, timeout and supersession all require a fresh snapshot. */
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    MsmNotifyScanout();
}

VOID DispScanoutWork(VOID)
{
    if (g_DispStarted) DispRunScanout(FALSE);
}

static ULONG DispPanelScanoutLocked(VOID)
{
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    ULONGLONG pendingId;
    PUCHAR src = NULL;
    PMDL tmpMdl = NULL;
    ULONG srcPitch, copyW, copyH;

    if (g_FbVa == NULL || InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0)
        return 0u;
    A740_PANEL_FLIP flip;
    if (!DispSnapshotPanelFlip(&flip)) {
        DispKickScanout();
        return 0u;
    }
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        /* Keep Target 0 PresentId completion alive during a mode or Clone switch. */
        DispAcknowledgePanelFlip(&flip);
        return 0u;
    }

    /* During a DFPS refresh-rate switch, Windows/DWM briefly presents 1-2 cleared all-black
     * swapchain frames across SetVidPnSourceVisibility(0->1) cycles (both legacy and MPO3).
     * Stay frozen on the live desktop snapshot in g_FbVa until the first real non-black frame
     * arrives (or 500 ms cap), while acknowledging PresentId so dxgkrnl never stalls. */
    if (InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0) {
        A740_ALLOCATION *fAl = flip.Alloc;
        ULONGLONG fPid = flip.PresentId;
        LARGE_INTEGER nowQpc = KeQueryPerformanceCounter(NULL);
        LONGLONG untilQpc = InterlockedCompareExchange64(&g_ModeSwitchUntilQpc, 0, 0);
        if (fAl != NULL && fAl->Bo != NULL) {
            ULONG waitFence = MsmPresentFence(fAl);
            if (waitFence && !HwIsFenceDonePublic(waitFence)) return waitFence;
        }
        if (untilQpc != 0 && nowQpc.QuadPart < untilQpc && DispIsSampledBlack(fAl)) {
            if (InterlockedIncrement(&g_DfpsHoldLogCnt) <= 6) {
                LogPrint("disp: DFPS hold-black-flip id=%llu (staying frozen in g_FbVa)\n", fPid);
            }
            DispAcknowledgePanelFlip(&flip);
            return 0u;
        }
        InterlockedExchange(&g_FreezeInFb, 0);
        LogPrint("disp: DFPS unfreeze id=%llu (non-black or window ended)\n", fPid);
    }
    /* Try full hardware SM8550 DPU 9.0 Multi-Plane Overlay commit when MPO3 is active! */
    ULONG producer = 0u;
    if (flip.Mpo && DispCommitMpoSnapshotPassive(&flip, &producer)) return producer;
    al = flip.Alloc;
    addr = flip.Addr;
    pendingId = flip.PresentId;
    if (flip.Mpo && !al) {
        /* With no safe opaque primary, keep the previous image. An explicit
         * disable-all must actually unstage before its IDs can complete. */
        if (flip.Count) DispAcknowledgePanelFlip(&flip);
        else if (!DispFlipCpuBuffer(&flip, 0u)) goto stage_aborted;
        return 0u;
    }
    if (al != NULL && g_FbVa != NULL) {
        if (al->Bo != NULL) {
            ULONG waitFence = MsmPresentFence(al);
            if (waitFence && !HwIsFenceDonePublic(waitFence)) return waitFence;
        }
        if (!DispPanelFlipCurrent(&flip)) return 0u;
        srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
        if (srcPitch < 4u || al->Size < srcPitch) {
            DispAcknowledgePanelFlip(&flip);
            return 0u;
        }
        ULONG pitchW = srcPitch / 4u;
        ULONG sizeH = (ULONG)(al->Size / srcPitch);
        {
            ULONG srcW = al->Desc.width ? al->Desc.width : g_PostInfo.Width;
            ULONG srcH = al->Desc.height ? al->Desc.height : g_PostInfo.Height;
            if (pitchW < srcW) srcW = pitchW;
            if (sizeH < srcH) srcH = sizeH;
            BOOLEAN isNativeSize = (BOOLEAN)(srcW == g_PostInfo.Width && srcH == g_PostInfo.Height);
            if (isNativeSize ? DispTryZeroCopyDirectScanout(&flip, srcPitch, srcW, srcH)
                             : DispTryQseed4ScaledScanout(al, srcPitch, srcW, srcH, &flip)) {
                g_ScanCount++;
                g_ShadowDirty = TRUE;
                return 0u;
            }
        }
        src = AllocPixels(al);
        if (src == NULL && addr.QuadPart != 0) {
            src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
        }
        if (src != NULL) {
            DispNoteConsumer(al->Bo);
            if (al->Bo && al->Bo->IsCompositorBo && !g_MpoActive) MsmNotifyCompositorFlip();
            {
                ULONG fbW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
                ULONG fbH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
                ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
                ULONG rawW = al->Desc.width ? al->Desc.width : (a740_rot_is_portrait(activeRot) ? fbH : fbW);
                ULONG rawH = al->Desc.height ? al->Desc.height : (a740_rot_is_portrait(activeRot) ? fbW : fbH);
                ULONG swRot = a740_rot_needs_sw_transform(activeRot, rawW, rawH, fbW, fbH);
                if (pitchW < rawW) rawW = pitchW;
                if (sizeH < rawH) rawH = sizeH;

                if (swRot == 0u && rawW > 0u && rawH > 0u && (rawW != fbW || rawH != fbH)) {
                    /* Scaled / Clone mode: aspect-ratio-preserving centered blit into panel FB.
                     * When Clone mode is active on both Target 0 and Target 1, fuse both targets into a
                     * single-pass dirty-row cached blit (reusing g_ShadowVa, 0 extra RAM) -> 10x faster! */
                    BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                    BOOLEAN isRgba = (al->Desc.format == A740_MPO_FMT_A8B8G8R8 ||
                                      al->Desc.format == A740_MPO_FMT_X8B8G8R8);
                    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
                    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
                    ULONG dst1W = g_DpCommitTiming.h_active;
                    ULONG dst1H = g_DpCommitTiming.v_active;
                    BOOLEAN canFusedClone = (BOOLEAN)(
                        t0Src >= 0 && t1Src == t0Src &&
                        InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
                        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0 &&
                        dst1W > 0u && dst1W <= 4096u && dst1H > 0u && rawH <= 4096u &&
                        g_ShadowVa != NULL && rawW <= 4096u &&
                        ((SIZE_T)rawW * 4u * (SIZE_T)rawH) <= g_FbBytes &&
                        (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL) == al));
                    BOOLEAN fusedClone = FALSE;
                    if (canFusedClone && DispDpWaitCloneFlipLatch() && DispDpEnsureStaging(dst1W, dst1H) &&
                        DispDpEnsureCloneBack(dst1W, dst1H) &&
                        g_DpStagingVa != NULL && g_DpStagingPa != 0ULL &&
                        g_DpStagingPitch >= dst1W * 4u &&
                        g_DpStagingBytes >= (SIZE_T)dst1W * (SIZE_T)dst1H * 4u) {
                        fusedClone = TRUE;
                    }

                    if (fusedClone) {
                        LARGE_INTEGER freq = { 0 }, t0, t1;
                        ULONG backIdx = 1u - g_DpCloneFrontIdx;
                        PUCHAR dst1Va = backIdx ? (PUCHAR)g_DpCloneBackVa : (PUCHAR)g_DpStagingVa;
                        ULONG dst1Pitch = backIdx ? g_DpCloneBackPitch : g_DpStagingPitch;
                        BOOLEAN onCloneBuf = g_DpLastDirectPa == g_DpStagingPa ||
                                               g_DpLastDirectPa == g_DpCloneBackPa;
                        BOOLEAN forceAll0 = (BOOLEAN)(
                            g_ShadowDirty || needRevert || !onCloneBuf ||
                            g_CloneShadowW != rawW || g_CloneShadowH != rawH ||
                            g_Tgt0LastScaledSrcW != rawW || g_Tgt0LastScaledSrcH != rawH ||
                            g_DpLastScaledSrcW != rawW || g_DpLastScaledSrcH != rawH ||
                            isRgba != g_LastScanRgba || g_LutActive != g_CloneLastLut);
                        if (forceAll0) {
                            g_DpCloneSlotValid[0] = FALSE;
                            g_DpCloneSlotValid[1] = FALSE;
                            RtlZeroMemory(g_DpClonePrevDirty, sizeof(g_DpClonePrevDirty));
                        }
                        BOOLEAN forceAll1 = (BOOLEAN)(forceAll0 || !g_DpCloneSlotValid[backIdx]);
                        ULONG dst1Rows = 0u;

                        t0 = KeQueryPerformanceCounter(&freq);
                        ULONG dirtyRows = DispBlitCloneDualDirty(
                            (PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch, g_LutActive,
                            dst1Va, dst1W, dst1H, dst1Pitch,
                            src, rawW, rawH, srcPitch, isRgba, forceAll0, forceAll1,
                            g_DpClonePrevDirty, &dst1Rows);
                        t1 = KeQueryPerformanceCounter(NULL);
                        ULONG us = (freq.QuadPart > 0)
                                 ? (ULONG)(((t1.QuadPart - t0.QuadPart) * 1000000LL) / freq.QuadPart) : 0u;
                        g_CloneUsSum += us;
                        g_CloneUsCount++;
                        g_LastScanRgba = isRgba;
                        g_CloneLastLut = g_LutActive;
                        g_CloneShadowW = rawW;
                        g_CloneShadowH = rawH;
                        g_Tgt0LastScaledSrcW = rawW;
                        g_Tgt0LastScaledSrcH = rawH;
                        g_DpLastScaledSrcW = rawW;
                        g_DpLastScaledSrcH = rawH;
                        g_ShadowDirty = FALSE;
                        g_DpCloneSlotValid[backIdx] = TRUE;

                        KeMemoryBarrier();
                        BOOLEAN needFlip = !onCloneBuf || g_DpCurUnpack != DPU9_UNPACK_BGRX || dst1Rows > 0u;
                        PHYSICAL_ADDRESS dpAddr = g_DpFlipAddr;
                        ULONGLONG dpId = (ULONGLONG)InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
                        if (!needFlip || DispDpFlipStaging(backIdx, dst1W, dpAddr, dpId)) {
                            if (!needFlip) {
                                DispDpRecordCommittedFlip(dpAddr, dpId, FALSE, 0u, 0u, DispDpFlipMask(), TRUE, NULL, TRUE);
                            }
                            g_DpScanCount++;
                            InterlockedExchange(&g_DpScanPending, 0);
                        } else {
                            g_DpCloneSlotValid[backIdx] = FALSE;
                            g_ShadowDirty = TRUE;
                        }

                        if (!DispFlipCpuBuffer(&flip, 0u)) goto stage_aborted;
                        g_ScanCount++;
                        if (g_ScanCount <= 10u || (g_ScanCount % 120u) == 0u ||
                            InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                            if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                                InterlockedDecrement(&g_PostCommitDiag);
                            }
                            ULONG avgUs = g_CloneUsCount ? (ULONG)(g_CloneUsSum / g_CloneUsCount) : us;
                            LogPrint("disp: fused-clone scanout #%u (%ux%u->%ux%u+%ux%u dirty=%u/%u last=%u us avg=%u us contig=%u pid=%llu)\n",
                                     g_ScanCount, rawW, rawH, fbW, fbH, dst1W, dst1H, dirtyRows, rawH,
                                     us, avgUs,
                                     (al->Bo && al->Bo->Contiguous) ? 1u : 0u, pendingId);
                        }
                    } else {
                        BOOLEAN clearBorders = (BOOLEAN)(needRevert ||
                                                         g_Tgt0LastScaledSrcW != rawW || g_Tgt0LastScaledSrcH != rawH);
                        DispBlitScaledAspect((PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch,
                                             src, rawW, rawH, srcPitch, isRgba, g_LutActive, clearBorders,
                                             DispGetPanelStretchFill() != 0u);
                        g_Tgt0LastScaledSrcW = rawW;
                        g_Tgt0LastScaledSrcH = rawH;
                        g_CloneShadowW = 0u;
                        g_CloneShadowH = 0u;
                        g_ShadowDirty = TRUE;
                        if (!DispFlipCpuBuffer(&flip, 0u)) goto stage_aborted;
                        g_ScanCount++;
                        if (g_ScanCount <= 10u || (g_ScanCount % 120u) == 0u ||
                            InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                            if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                                InterlockedDecrement(&g_PostCommitDiag);
                            }
                            LogPrint("disp: scaled/clone scanout #%u (%ux%u->%ux%u pitch=%u pid=%llu)\n",
                                     g_ScanCount, rawW, rawH, fbW, fbH, srcPitch, pendingId);
                        }
                    }
                } else {
                    g_CloneShadowW = 0u;
                    g_CloneShadowH = 0u;
                    if (swRot != 0u) {
                        copyW = rawW;
                        copyH = rawH;
                    } else {
                        copyW = fbW;
                        copyH = fbH;
                        if (rawW < copyW) copyW = rawW;
                        if (rawH < copyH) copyH = rawH;
                    }
                    g_Tgt0LastScaledSrcW = 0u;
                    g_Tgt0LastScaledSrcH = 0u;
                    if (copyW > 0u && copyH > 0u) {
                        LARGE_INTEGER freq = {0}, t0, t1;
                        ULONG us = 0, row, dirtyRows = 0;
                        /* A direct front already leaves the fixed splash buffer
                         * available as a back buffer. Avoid another low-memory
                         * allocation and a full shadow copy on that transition. */
                        BOOLEAN canStage = (BOOLEAN)(swRot == 0u && copyW == fbW && copyH == fbH &&
                                                     g_ZeroCopyHwVerified && DispMpoPanelReady() &&
                                                     (g_LastDirectPa || DispCpuStageEnsure(g_FbBytes)));
                        BOOLEAN writeToStage = FALSE;
                        PUCHAR dstFb = (PUCHAR)g_FbVa;
                        if (canStage) {
                            /* Wait until prior VIG CTL_FLUSH latches so inactive buffer is 100% idle */
                            if (!DispWaitPanelFlushPassive(g_ActiveFlushMask) || !DispPanelFlipCurrent(&flip)) {
                                goto stage_aborted;
                            }
                            if (g_CpuStage.Mdl && g_LastDirectPa != (ULONGLONG)g_CpuStage.Address) {
                                writeToStage = TRUE;
                                dstFb = (PUCHAR)g_CpuStage.Va;
                            }
                        }
                        BOOLEAN needRevert = (BOOLEAN)(!writeToStage && g_LastDirectPa != 0ULL);
                        BOOLEAN forceAll = (BOOLEAN)(canStage || g_ShadowDirty || needRevert);
                        BOOLEAN isRgba = (al->Desc.format == A740_MPO_FMT_A8B8G8R8 ||
                                          al->Desc.format == A740_MPO_FMT_X8B8G8R8);
                        SIZE_T rowBytes = (SIZE_T)copyW * 4u;

                        if (isRgba != g_LastScanRgba) {
                            forceAll = TRUE;
                            g_LastScanRgba = isRgba;
                        }
                        g_ShadowDirty = canStage ? TRUE : FALSE;
                        t0 = KeQueryPerformanceCounter(&freq);
                        if (swRot != 0u) {
                            dirtyRows = a740_rot_blit_32x32_ex(
                                swRot, src, copyW, copyH, srcPitch,
                                (uint8_t *)g_FbVa, g_ShadowVa, fbW, fbH, g_PostInfo.Pitch,
                                forceAll ? 1 : 0, isRgba ? 1 : 0, g_LutActive ? 1 : 0,
                                (const uint32_t *)g_LutR, (const uint32_t *)g_LutG, (const uint32_t *)g_LutB,
                                (uint32_t (*)[32])g_RotTile, DispGetPanelStretchFill());
                        } else {
                            for (row = 0; row < copyH; row++) {
                                const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                                PUCHAR fbRow = dstFb + (SIZE_T)row * g_PostInfo.Pitch;
                                if (!canStage && g_ShadowVa != NULL) {
                                    PUCHAR shRow = g_ShadowVa + (SIZE_T)row * g_PostInfo.Pitch;
                                    if (!forceAll && RtlCompareMemory(shRow, srcRow, rowBytes) == rowBytes) {
                                        continue;
                                    }
                                    RtlCopyMemory(shRow, srcRow, rowBytes);
                                }
                                dirtyRows++;
                                if (isRgba) {
                                    if (!g_LutActive) {
                                        CopyRowRgbaToBgra((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                    } else {
                                        CopyRowRgbaWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                    }
                                } else if (!g_LutActive) {
                                    RtlCopyMemory(fbRow, srcRow, rowBytes);
                                } else {
                                    CopyRowWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                }
                            }
                        }
                        t1 = KeQueryPerformanceCounter(NULL);
                        if (!DispFlipCpuBuffer(&flip, writeToStage ? g_CpuStage.Address : 0u))
                            goto stage_aborted;
                        g_ScanCount++;
                        g_ScanWinCount++;
                        g_ScanRowsSum += dirtyRows;
                        if (freq.QuadPart > 0) {
                            us = (ULONG)(((ULONGLONG)(t1.QuadPart - t0.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart);
                            g_ScanUsSum += us;
                            if (us > g_ScanUsMax) {
                                g_ScanUsMax = us;
                            }
                        }
                        if (g_ScanCount == 1u || g_ScanCount == 10u ||
                            ((g_ScanCount % 120u) == 0u && g_ScanCount <= 3600u) ||
                            ((g_ScanCount % 600u) == 0u)) {
                            volatile ULONG *fb = (volatile ULONG *)dstFb;
                            SIZE_T stridePx = g_PostInfo.Pitch / 4u;
                            SIZE_T totalPx = g_FbBytes / 4u;
                            SIZE_T midIdx = (SIZE_T)(fbH / 2u) * stridePx + (SIZE_T)(fbW / 2u);
                            SIZE_T botIdx = (SIZE_T)(fbH > 8u ? (fbH - 8u) : 0u) * stridePx + (SIZE_T)(fbW / 2u);
                            ULONG p0 = (totalPx > 0u) ? fb[0] : 0u;
                            ULONG p1 = (midIdx < totalPx) ? fb[midIdx] : 0u;
                            ULONG p2 = (botIdx < totalPx) ? fb[botIdx] : 0u;
                            ULONG avg = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanUsSum / g_ScanWinCount) : us;
                            ULONG avgRows = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanRowsSum / g_ScanWinCount) : dirtyRows;
                            ULONG flips = (ULONG)InterlockedCompareExchange(&g_FlipCount, 0, 0);
                            LogPrint("disp: scanout #%u flips=%u last=%u us avg=%u us max=%u us rows=%u/%u (%ux%u rot=%u pitch=%u->%u bo=%u px=%08x/%08x/%08x)\n",
                                     g_ScanCount, flips, us, avg, g_ScanUsMax, avgRows, copyH, copyW, copyH, swRot,
                                     srcPitch, g_PostInfo.Pitch, (al->Bo != NULL) ? 1u : 0u, p0, p1, p2);
                            g_ScanWinCount = 0;
                            g_ScanUsSum = 0;
                            g_ScanUsMax = 0;
                            g_ScanRowsSum = 0;
                        }
                    }
                }
            }
        } else if (flip.Mpo) {
            DispAcknowledgePanelFlip(&flip);
        }
    }
    goto scanout_done;

stage_aborted:
    DispAbortPanelStage(&flip);
scanout_done:
    if (tmpMdl != NULL) GartUnmapVa(src, tmpMdl);
    return 0u;
}

VOID DispSystemDisplayEnable(VOID)
{
    /* Called at HIGH_LEVEL during Windows BugCheck (DxgkDdiSystemDisplayEnable) with other CPUs
     * halted: never block on any mutex/spinlock, and revert MDP VIG0/VIG1 from zero-copy direct
     * scanout back to the GOP splash framebuffer (0xb8000000) so the BSOD screen is visible! */
    g_ZeroCopyHwVerified = FALSE;
    InterlockedExchange(&g_DisplayBlank, 0);
    if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        DispMpoRestoreSinglePlaneLocked(fbPa, g_PostInfo.Pitch, D3DDDIFMT_X8R8G8B8, 0u);
        g_LastDirectPa = 0ULL;
        g_ShadowDirty = TRUE;
        KeMemoryBarrier();
    }
}

VOID DispSystemWrite(PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UINT row, copyW, copyH;

    if (g_FbVa == NULL || Src == NULL || X >= g_PostInfo.Width || Y >= g_PostInfo.Height) {
        return;
    }
    if (g_LastDirectPa != 0ULL) {
        DispSystemDisplayEnable();
    }
    g_ShadowDirty = TRUE;
    copyW = (X + W > g_PostInfo.Width) ? (g_PostInfo.Width - X) : W;
    copyH = (Y + H > g_PostInfo.Height) ? (g_PostInfo.Height - Y) : H;
    for (row = 0; row < copyH; row++) {
        RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)(Y + row) * g_PostInfo.Pitch + (SIZE_T)X * 4u,
                      (const UCHAR *)Src + (SIZE_T)row * Stride,
                      (SIZE_T)copyW * 4u);
    }
    KeMemoryBarrier();
}

/* ============================================================================
 * Target 1 / Source 1 External DisplayPort DPU 9.0 INTF_0 Pipeline
 * Independent hardware path: VIG2 -> LM2 -> PINGPONG_2 -> INTF_0 -> CTL_2
 * (ZERO overlap with Target 0's VIG0+VIG1 / LM0+LM1 / INTF_1+2 / CTL_0).
 * ========================================================================== */

static uint32_t DispMdpIoRd32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off)
{
    UNREFERENCED_PARAMETER(ctx);
    if (g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return 0U;
    }
#ifdef ADRENO_TARGET_UKE
    if (reg == A740_DP_MMIO_VBIF) {
        return (g_VbifRtVa != NULL && off + 4U <= DPU10_SZ_VBIF_RT) ? MmioR32(g_VbifRtVa, off) : 0U;
    }
#endif
    if (reg != A740_DP_MMIO_MDP || g_MdpVa == NULL || off >= MDP_SIZE) {
        return 0U;
    }
    return MmioR32(g_MdpVa, off);
}

static void DispMdpIoWr32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off, uint32_t val)
{
    UNREFERENCED_PARAMETER(ctx);
    if (g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return;
    }
#ifdef ADRENO_TARGET_UKE
    if (reg == A740_DP_MMIO_VBIF) {
        if (g_VbifRtVa != NULL && off + 4U <= DPU10_SZ_VBIF_RT) {
            MmioW32(g_VbifRtVa, off, val);
        }
        return;
    }
#endif
    if (reg != A740_DP_MMIO_MDP || g_MdpVa == NULL || off >= MDP_SIZE) {
        return;
    }
    MmioW32(g_MdpVa, off, val);
}

static void DispMdpIoUdelay(void *ctx, uint32_t us)
{
    UNREFERENCED_PARAMETER(ctx);
    if (us == 0U) return;
    if (us <= 500U || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        KeStallExecutionProcessor(us);
    } else {
        LARGE_INTEGER dt;
        dt.QuadPart = -(LONGLONG)us * 10LL;
        KeDelayExecutionThread(KernelMode, FALSE, &dt);
    }
}

static VOID DispDpMakeMdpIo(A740_DP_HW_IO *io)
{
    RtlZeroMemory(io, sizeof(*io));
    io->rd32 = DispMdpIoRd32;
    io->wr32 = DispMdpIoWr32;
    io->udelay = DispMdpIoUdelay;
}

static VOID DispDpResetCloneSwapState(VOID)
{
    g_DpCloneFrontIdx = 0u;
    g_DpCloneSlotValid[0] = FALSE;
    g_DpCloneSlotValid[1] = FALSE;
    InterlockedExchange(&g_DpCloneFlipPending, 0);
    InterlockedExchange(&g_DpCloneRetry, 0);
    g_DpCloneWaitFailures = 0;
    g_DpCloneFlipFrame = 0u;
    RtlZeroMemory(g_DpClonePrevDirty, sizeof(g_DpClonePrevDirty));
}

static BOOLEAN DispDpWaitCloneFlipLatch(VOID)
{
    if (!g_DpCloneFlipPending) return TRUE;
    if (!g_DpActive || g_MdpVa == NULL || g_DispCcVa == NULL ||
        !IsG116GateOpenQuiet(g_DispCcVa)) return FALSE;

    ULONG mask = DispDpFlipMask();
    ULONG hz = g_DpCommitTiming.refresh_hz;
    ULONG timeoutMs = hz ? min(100u, 2000u / hz + 2u) : 40u;
    ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeoutMs * 10000u;
    do {
        ULONG flush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG frame = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        if (a740_dp_staging_latched(flush, mask, frame, g_DpCloneFlipFrame)) {
            InterlockedExchange(&g_DpCloneFlipPending, 0);
            InterlockedExchange(&g_DpCloneRetry, 0);
            g_DpCloneWaitFailures = 0;
            return TRUE;
        }
        LARGE_INTEGER slice;
        slice.QuadPart = -5000LL;
        (void)KeWaitForSingleObject(&g_DpCloneLatchEvent, Executive, KernelMode, FALSE, &slice);
    } while (KeQueryInterruptTime() < deadline);
    /* Retry on a later vblank without handing the old front to the blitter. */
    if (g_DpCloneWaitFailures < 3u && g_DpVisible) {
        g_DpCloneWaitFailures++;
        InterlockedExchange(&g_DpCloneRetry, 1);
    }
    return FALSE;
}

static BOOLEAN DispDpFlipStaging(ULONG Slot, UINT Width, PHYSICAL_ADDRESS Address, ULONGLONG PresentId)
{
    if (!DispDpAcquireFlipForQuiesce()) return FALSE;
    BOOLEAN ok = g_DpActive && g_MdpVa != NULL && g_DispCcVa != NULL &&
                 IsG116GateOpenQuiet(g_DispCcVa);
    if (ok) {
        ULONG frame = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        ULONG flush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG mask = DispDpFlipMask();
        ok = frame != MAXULONG && (flush & mask) == 0u;
        if (ok) {
            ULONGLONG pa = Slot ? g_DpCloneBackPa : g_DpStagingPa;
            ULONG pitch = Slot ? g_DpCloneBackPitch : g_DpStagingPitch;
            A740_DP_HW_IO io;
            DispDpMakeMdpIo(&io);
            if (g_DpCurUnpack != DPU9_UNPACK_BGRX) {
#ifdef ADRENO_TARGET_UKE
                MmioW32(g_MdpVa, DPU9_SSPP_DMA0_OFFSET + 0x034u, DPU9_UNPACK_BGRX);
#else
                MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                if (g_DpActiveDualLm) {
                    MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                }
#endif
                g_DpCurUnpack = DPU9_UNPACK_BGRX;
            }
            a740_dpu9_dp_flip_dual(&io, (uint32_t)pa, pitch, Width, g_DpActiveDualLm != 0);
            g_DpCloneFlipFrame = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
            InterlockedExchange(&g_DpCloneFlipPending, 1);
            if (Address.QuadPart != 0 || PresentId != 0u) {
                DispDpRecordCommittedFlip(Address, PresentId, TRUE, frame, flush, mask, TRUE, NULL, TRUE);
            } else {
                /* Teardown and blanking also replace the old DMA owner. */
                a740_scan_arm(&g_DpScan, 0, flush, mask);
            }
            g_DpCloneFrontIdx = Slot;
            g_DpLastDirectPa = pa;
        }
    }
    InterlockedExchange(&g_DpDirectFlipBusy, 0);
    return ok;
}

static VOID DispDpFreeCloneBack(VOID)
{
    if (g_DpCloneBackMdl != NULL) {
        if (g_DpCloneBackScattered) {
            if (g_DpCloneBackPa != 0ULL) {
                DispMdssUnmapIova((ULONG)g_DpCloneBackPa);
            }
            TgFreePhysicalMdl(g_DpCloneBackMdl, g_DpCloneBackVa);
        } else {
            TgFreeContiguousMdl(g_DpCloneBackMdl, g_DpCloneBackVa, g_DpCloneBackBytes);
        }
        g_DpCloneBackMdl = NULL;
        g_DpCloneBackVa = NULL;
        g_DpCloneBackPa = 0ULL;
        g_DpCloneBackBytes = 0u;
        g_DpCloneBackPitch = 0u;
        g_DpCloneBackScattered = FALSE;
    }
    DispDpResetCloneSwapState();
}

static BOOLEAN DispDpEnsureCloneBack(UINT W, UINT H)
{
    ULONG pitch = W * 4u;
    SIZE_T bytes = ROUND_TO_PAGES((SIZE_T)pitch * (SIZE_T)H);
    PMDL mdl = NULL;
    PVOID va = NULL;
    ULONGLONG pa = 0ULL;
    BOOLEAN scattered = FALSE;

    if (W == 0u || H == 0u || bytes == 0u) {
        return FALSE;
    }
    if (g_DpCloneBackMdl != NULL && g_DpCloneBackBytes >= bytes && g_DpCloneBackVa != NULL && g_DpCloneBackPa != 0ULL) {
        if (g_DpCloneBackPitch != pitch) {
            if (g_DpActive) return FALSE;
            RtlZeroMemory(g_DpCloneBackVa, bytes);
            KeMemoryBarrier();
            g_DpCloneBackPitch = pitch;
            g_DpCloneSlotValid[1] = FALSE;
        }
        return TRUE;
    }
    if (g_DpCloneBackMdl != NULL) {
        if (g_DpActive) return FALSE;
        DispDpFreeCloneBack();
    }

    if (DispMdssSmmuStage1Active()) {
        mdl = TgAllocScatteredWcMdl(bytes);
        if (mdl != NULL) {
            va = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
            ULONG iova = (va != NULL) ? DispMdssMapMdl(mdl, bytes, FALSE) : 0u;
            if (va != NULL && iova != 0u) {
                pa = (ULONGLONG)iova;
                scattered = TRUE;
                LogPrint("disp: DP clone back-buffer scattered WC %ux%u (%llu KB) -> MDSS IOVA=0x%llx\n",
                         W, H, (ULONGLONG)bytes / 1024ULL, pa);
            } else {
                if (iova != 0u) DispMdssUnmapIova(iova);
                TgFreePhysicalMdl(mdl, va);
                mdl = NULL;
                va = NULL;
            }
        }
    }
    if (mdl == NULL) {
        mdl = TgAllocContiguousMdl(bytes, &va);
        if (mdl != NULL && va != NULL) {
            PPFN_NUMBER pfns = MmGetMdlPfnArray(mdl);
            pa = (pfns != NULL) ? (((ULONGLONG)pfns[0]) << PAGE_SHIFT) : 0ULL;
            if (pa == 0ULL || pa > 0xFFFFFFFFULL || (pa + bytes) > 0x100000000ULL) {
                TgFreeContiguousMdl(mdl, va, bytes);
                mdl = NULL;
                va = NULL;
                pa = 0ULL;
            }
        } else if (mdl != NULL) {
            TgFreeContiguousMdl(mdl, va, bytes);
            mdl = NULL;
            va = NULL;
        }
    }
    if (mdl == NULL || va == NULL || pa == 0ULL) {
        return FALSE;
    }
    RtlZeroMemory(va, bytes);
    KeMemoryBarrier();
    g_DpCloneBackMdl = mdl;
    g_DpCloneBackVa = va;
    g_DpCloneBackPa = pa;
    g_DpCloneBackBytes = bytes;
    g_DpCloneBackPitch = pitch;
    g_DpCloneBackScattered = scattered;
    g_DpCloneSlotValid[1] = FALSE;
    return TRUE;
}

static VOID DispDpFreeStaging(VOID)
{
    DispDpFreeCloneBack();
    if (g_DpStagingMdl != NULL) {
        if (g_DpStagingScattered) {
            if (g_DpStagingPa != 0ULL) {
                DispMdssUnmapIova((ULONG)g_DpStagingPa);
            }
            TgFreePhysicalMdl(g_DpStagingMdl, g_DpStagingVa);
        } else {
            TgFreeContiguousMdl(g_DpStagingMdl, g_DpStagingVa, g_DpStagingBytes);
        }
        g_DpStagingMdl = NULL;
        g_DpStagingVa = NULL;
        g_DpStagingPa = 0ULL;
        g_DpStagingBytes = 0u;
        g_DpStagingPitch = 0u;
        g_DpStagingScattered = FALSE;
    }
}

static BOOLEAN DispDpEnsureStaging(UINT W, UINT H)
{
    ULONG pitch = W * 4u;
    SIZE_T bytes = ROUND_TO_PAGES((SIZE_T)pitch * (SIZE_T)H);
    PMDL mdl = NULL;
    PVOID va = NULL;
    PPFN_NUMBER pfns;
    ULONGLONG pa = 0ULL;
    BOOLEAN scattered = FALSE;

    if (W == 0u || H == 0u || bytes == 0u) {
        return FALSE;
    }
    if (g_DpStagingMdl != NULL && g_DpStagingBytes >= bytes) {
        if (g_DpStagingPitch != pitch) {
            if (g_DpActive) return FALSE;
            RtlZeroMemory(g_DpStagingVa, bytes);
            KeMemoryBarrier();
            g_DpStagingPitch = pitch;
            DispDpFreeCloneBack();
        }
        return TRUE;
    }
    if (g_DpActive) return FALSE;
    DispDpFreeStaging();

    if (DispMdssSmmuStage1Active()) {
        /* MDSS SMMU Stage-1 active: allocate scattered 4KB MmWriteCombined pages anywhere in
         * 8..16 GB RAM -> NEVER fails on hot-plug or fragmented <4 GiB memory! */
        mdl = TgAllocScatteredWcMdl(bytes);
        if (mdl != NULL) {
            va = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
            ULONG iova = (va != NULL) ? DispMdssMapMdl(mdl, bytes, FALSE) : 0u;
            if (va != NULL && iova != 0u) {
                pa = (ULONGLONG)iova;
                scattered = TRUE;
                LogPrint("disp: DP staging scattered WC %ux%u (%llu KB) -> MDSS IOVA=0x%llx\n",
                         W, H, (ULONGLONG)bytes / 1024ULL, pa);
            } else {
                if (iova != 0u) DispMdssUnmapIova(iova);
                TgFreePhysicalMdl(mdl, va);
                mdl = NULL;
                va = NULL;
            }
        }
    }

    if (mdl == NULL) {
        mdl = TgAllocContiguousMdl(bytes, &va);
        if (mdl == NULL || va == NULL) {
            if (mdl != NULL) {
                TgFreeContiguousMdl(mdl, va, bytes);
                mdl = NULL;
                va = NULL;
            }
            SIZE_T target = (bytes * 4 > (128ULL * 1024ULL * 1024ULL))
                            ? (bytes * 4) : (128ULL * 1024ULL * 1024ULL);
            if (MsmShrinkPurge(target) > 0) {
                mdl = TgAllocContiguousMdl(bytes, &va);
            }
        }
        if (mdl == NULL || va == NULL) {
            if (mdl != NULL) TgFreeContiguousMdl(mdl, va, bytes);
            LogPrint("disp: DP staging contiguous alloc %ux%u (%llu B) failed\n", W, H, (ULONGLONG)bytes);
            return FALSE;
        }
        pfns = MmGetMdlPfnArray(mdl);
        pa = (pfns != NULL) ? (((ULONGLONG)pfns[0]) << PAGE_SHIFT) : 0ULL;
        if (pa == 0ULL || pa > 0xFFFFFFFFULL || (pa + bytes) > 0x100000000ULL) {
            TgFreeContiguousMdl(mdl, va, bytes);
            LogPrint("disp: DP staging PA 0x%llx outside 32-bit MDP range\n", pa);
            return FALSE;
        }
    }

    RtlZeroMemory(va, bytes);
    KeMemoryBarrier();
    g_DpStagingMdl = mdl;
    g_DpStagingVa = va;
    g_DpStagingPa = pa;
    g_DpStagingBytes = bytes;
    g_DpStagingPitch = pitch;
    g_DpStagingScattered = scattered;
    return TRUE;
}

static BOOLEAN DispDpAcquireFlipForQuiesce(VOID)
{
    LARGE_INTEGER frequency;
    LARGE_INTEGER now = KeQueryPerformanceCounter(&frequency);
    LONGLONG deadline = now.QuadPart + frequency.QuadPart / 4;
    do {
        if (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0) == 0) {
            return TRUE;
        }
        KeStallExecutionProcessor(1u);
    } while (KeQueryPerformanceCounter(NULL).QuadPart < deadline);
    LogPrint("disp: DP direct flip busy after 250 ms\n");
    return FALSE;
}

static BOOLEAN DispDpPipelineDisable(VOID)
{
    A740_DP_HW_IO io;
    if (InterlockedExchange(&g_DpActive, 0) != 0) {
        /* Keep new DIRQL flips out while waiting for the last writer. Clock
         * gating and teardown are unsafe if it still owns the registers. */
        if (!DispDpAcquireFlipForQuiesce()) {
            InterlockedExchange(&g_DpActive, 1);
            return FALSE;
        }
        g_DpLastDirectPa = 0ULL;
        InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
        InterlockedExchange(&g_DpDirectFlipBusy, 0);
#ifdef ADRENO_TARGET_UKE
        DispWaveRefresh();
#endif
        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
        }
        DispDpMakeMdpIo(&io);
        a740_dpu9_dp_disable(&io);
        RtlZeroMemory(&g_DpScan, sizeof(g_DpScan));
        DispDpResetCloneSwapState();
        LogPrint("disp: DPU9 INTF_0 (DP) pipeline disabled (intfSt=0x%x)\n",
                 (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                     ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) : 0u);
    }
    return TRUE;
}

/* Stop INTF_0 and let a full frame drain before gating DPTX0 clocks. */
BOOLEAN DispDpQuiescePipelineBeforeClockGate(VOID)
{
    if (!g_DispStarted || !g_ScanLockInit) {
        return TRUE;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    BOOLEAN wasActive = InterlockedCompareExchange(&g_DpActive, 0, 0) != 0;
    BOOLEAN quiesced = DispDpPipelineDisable();
    if (wasActive && quiesced) {
        LARGE_INTEGER dt;
        dt.QuadPart = -250000LL; /* 25 ms (> 1 full frame at 60 Hz) */
        KeDelayExecutionThread(KernelMode, FALSE, &dt);
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    if (wasActive && quiesced) {
        DispPublishPanelState(FALSE);
    }
    return quiesced;
}

static BOOLEAN DispDpPipelineEnable(const A740_DP_TIMING *Timing)
{
    A740_DP_HW_IO io;
    NTSTATUS st;

    if (Timing == NULL || Timing->h_active == 0u || Timing->v_active == 0u) {
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    if (g_DpNeedResumeResync || g_Panel.MmioBlocked) return FALSE;
#endif
    /* Ensure GPU/VSync are awake (e.g. if Target 0 entered D3 before Target 1 came up) */
    DispExitLowPower();

    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }

    /* CRITICAL: If INTF_0 is already running (mode/refresh change), quiesce INTF_0 and drain
     * 1 frame BEFORE DpStartVideoStream() reprograms DISP_CC DPTX0_PIXEL0_RCGR! */
    if (!DispDpQuiescePipelineBeforeClockGate()) {
        return FALSE;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
#ifdef ADRENO_TARGET_UKE
    if (g_DpNeedResumeResync || g_Panel.MmioBlocked) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return FALSE;
    }
#endif
    if (!g_MdssSmmuActive) {
        if (!g_MdssSmmuAttempted) {
            g_MdssSmmuAttempted = TRUE;
            (void)DispSetupMdssSmmuBypass();
        }
    }
    if (!DispDpEnsureStaging(Timing->h_active, Timing->v_active)) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return FALSE;
    }

#ifdef ADRENO_TARGET_UKE
    /* Keep INTF activation and the active flag in one scanout transaction.
     * A concurrent power-down must never see a running but unpublished INTF. */
    st = DpPrepareVideoStream(Timing);
    if (!NT_SUCCESS(st)) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        LogPrint("disp: DP PrepareVideoStream failed 0x%08x\n", st);
        return FALSE;
    }

    DispDpMakeMdpIo(&io);
    int dpuRc = a740_dpu9_dp_setup_pipeline(&io, Timing, (uint32_t)g_DpStagingPa, g_DpStagingPitch);
    if (dpuRc != 0) {
        LogPrint("disp: DPU10 INTF_0 setup_pipeline failed rc=%d\n", dpuRc);
        DpStopVideoStream();
        KeReleaseMutex(&g_ScanLock, FALSE);
        return FALSE;
    }
    g_DpCommitTiming = *Timing;
    g_DpLastDirectPa = g_DpStagingPa;
    DispDpResetCloneSwapState();

    st = DpCommitSendVideo();
    if (!NT_SUCCESS(st)) {
        DispDpMakeMdpIo(&io);
        a740_dpu9_dp_disable(&io);
        DpStopVideoStream();
        KeReleaseMutex(&g_ScanLock, FALSE);
        LogPrint("disp: DP CommitSendVideo failed 0x%08x\n", st);
        return FALSE;
    }

    g_DpCurUnpack = DPU9_UNPACK_BGRX;
    g_DpZeroCopyCount = 0u;
    g_DpLastScaledSrcW = 0u;
    g_DpLastScaledSrcH = 0u;
    g_DpScanCount = 0u;
    InterlockedExchange(&g_DpActiveDualLm, 0);
    InterlockedExchange(&g_DpMpoActive, 0);
    InterlockedExchange(&g_DpMpoFlipCount, 0);
    InterlockedExchange64(&g_DpMpoPendingPresentId, 0);
    InterlockedExchange64(&g_DpMpoCommittedPresentId, 0);
    InterlockedExchange(&g_DpVisible, 1);
    InterlockedExchange(&g_DpActive, 1);
    {
        ULONG fcnt = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        ULONG ctlFlush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        LogPrint("disp: DPU10 INTF_0 (DMA0->LM2->PP2->MERGE_3D1->CTL2) LIVE %ux%u@%uHz fbPa=0x%llx frame=%u flush=0x%08x\n",
                 Timing->h_active, Timing->v_active, Timing->refresh_hz, g_DpStagingPa, fcnt, ctlFlush);
    }
    {
        KIRQL vsIrql;
        KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
        DispVsyncRecomputeLocked(TRUE);
        KeReleaseSpinLock(&g_VsyncLock, vsIrql);
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    return TRUE;
#else
    KeReleaseMutex(&g_ScanLock, FALSE);
    st = DpStartVideoStream(Timing);
    if (!NT_SUCCESS(st)) {
        LogPrint("disp: DP StartVideoStream failed 0x%08x\n", st);
        return FALSE;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    DispDpMakeMdpIo(&io);
    if (a740_dpu9_dp_setup_pipeline(&io, Timing, (uint32_t)g_DpStagingPa, g_DpStagingPitch) == 0) {
        ULONG vig2Addr = MmioR32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR);
        ULONG vig3Addr = MmioR32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR);
        ULONG ctlFlush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG intfEn   = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN);
        ULONG m3dMode  = MmioR32(g_MdpVa, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE);
        int dualLm     = a740_dpu9_dp_needs_dual_lm(Timing);
        g_DpCommitTiming = *Timing;
        g_DpLastDirectPa = g_DpStagingPa;
        DispDpResetCloneSwapState();
        g_DpCurUnpack = DPU9_UNPACK_BGRX;
        g_DpZeroCopyCount = 0u;
        g_DpLastScaledSrcW = 0u;
        g_DpLastScaledSrcH = 0u;
        g_DpScanCount = 0u;
        InterlockedExchange(&g_DpActiveDualLm, dualLm ? 1 : 0);
        InterlockedExchange(&g_DpMpoActive, 0);
        InterlockedExchange(&g_DpMpoFlipCount, 0);
        InterlockedExchange64(&g_DpMpoPendingPresentId, 0);
        InterlockedExchange64(&g_DpMpoCommittedPresentId, 0);
        InterlockedExchange64(&g_DpMpoLatchedPresentId, 0);
        InterlockedExchange(&g_DpMpoFlushPendingSeq, 0);
        InterlockedExchange(&g_DpMpoFlushFrameCount, 0);
        InterlockedExchange(&g_DpMpoFlushNeedsHwCheck, 0);
        InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
        g_DpCommittedAddr.QuadPart = 0;
        g_DpLatchedAddr.QuadPart = 0;
        InterlockedExchange(&g_DpVisible, 1);
        InterlockedExchange(&g_DpActive, 1);
        ULONG mdpRcgr  = (g_DispCcVa != NULL) ? MmioR32(g_DispCcVa, 0x80DCu) : 0u;
        ULONG intfIntr = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + 0x2C4u) : 0u;
        LogPrint("disp: DPU9 INTF_0 (%s) LIVE %ux%u@%uHz fbPa=0x%llx vig2=0x%x vig3=0x%x m3d=0x%x intfEn=%u ctlFl=0x%x mdpCfg=0x%x intr=0x%x\n",
                 dualLm ? "DUAL-LM VIG2+3->LM2+3->M3D1->CTL2" : "VIG2->LM2->PP2->CTL2",
                 Timing->h_active, Timing->v_active, Timing->refresh_hz, g_DpStagingPa,
                 vig2Addr, vig3Addr, m3dMode, intfEn, ctlFlush, mdpRcgr, intfIntr);
        KeReleaseMutex(&g_ScanLock, FALSE);
        {
            KIRQL vsIrql;
            KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
            DispVsyncRecomputeLocked(TRUE);
            KeReleaseSpinLock(&g_VsyncLock, vsIrql);
        }
        return TRUE;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    return FALSE;
#endif
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DP flip fast-path on VIG2 (+VIG3):
 * eliminates DIRQL->DPC->Thread->g_ScanLock contention so 4K60 & 1080p240 latch in <5 us! */
static BOOLEAN DispTryImmediateDpDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId)
{
    ULONG dstW, dstH, srcPitch, pitchW, sizeH, srcW, srcH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa = 0ULL;
    A740_DP_HW_IO io;

    if (!g_DispStarted || !g_MdssSmmuActive || g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 ||
        InterlockedCompareExchange(&g_DpVisible, 0, 0) == 0 ||
        Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }
    ULONG dpBoIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (!Al->Bo->Contiguous && dpBoIova == 0u) {
        return FALSE; /* First flip maps MDSS Stage-1 IOVA at PASSIVE_LEVEL in DispDpScanoutWork */
    }
    if (!MsmTryPresentReady(Al)) return FALSE;
    dstW = g_DpCommitTiming.h_active;
    dstH = g_DpCommitTiming.v_active;
    if (dstW == 0u || dstH == 0u) {
        return FALSE;
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_DpStagingPitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    srcW = Al->Desc.width ? Al->Desc.width : dstW;
    srcH = Al->Desc.height ? Al->Desc.height : dstH;
    if (pitchW < srcW) srcW = pitchW;
    if (sizeH < srcH) srcH = sizeH;
    if (srcW != dstW || srcH != dstH) {
        return FALSE; /* Scaled/Clone mode -> must use DispDpScanoutWork scaler */
    }
    ULONGLONG dpMdlBase = 0ULL;
    if (dpBoIova != 0u) {
        dpMdlBase = (ULONGLONG)dpBoIova;
    } else {
        pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        dpMdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(dpMdlBase,
                                    (ULONGLONG)Al->Bo->Size, TRUE,
                                    Al->Desc.bo_offset, srcPitch, srcH, &basePa, NULL)) {
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        return FALSE;
    }
    ULONG wantUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, DPU9_UNPACK_BGRX);
    /* Non-blocking atomic try-lock: safe at DIRQL */
    if (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0) != 0) {
        return FALSE;
    }
    ULONG zcNum = 0u;
    if (g_DpCloneFlipPending) {
        InterlockedExchange(&g_DpDirectFlipBusy, 0);
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
        BOOLEAN fmtChanged = (BOOLEAN)(wantUnpack != g_DpCurUnpack);
        BOOLEAN addrChanged = (BOOLEAN)(basePa != g_DpLastDirectPa || fmtChanged);
        ULONG frameBefore = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        ULONG ctlFlushBefore = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG dpFlushMask = DispDpFlipMask();
        if (ctlFlushBefore == MAXULONG || (ctlFlushBefore & dpFlushMask) != 0u) {
            InterlockedExchange(&g_DpDirectFlipBusy, 0);
            return FALSE;
        }
        if (addrChanged) {
            if (fmtChanged) {
#ifdef ADRENO_TARGET_UKE
                (void)dualLm;
                MmioW32(g_MdpVa, DPU9_SSPP_DMA0_OFFSET + 0x034U, wantUnpack);
#else
                MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                if (dualLm) {
                    MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                }
#endif
                g_DpCurUnpack = wantUnpack;
            }
            DispDpMakeMdpIo(&io);
            a740_dpu9_dp_flip_dual(&io, (uint32_t)basePa, srcPitch, dstW, dualLm);
            g_DpLastDirectPa = basePa;
        }
        DispDpRecordCommittedFlip(PrimaryAddr, PresentId, addrChanged, frameBefore, ctlFlushBefore, dpFlushMask, TRUE, Al->Bo, TRUE);
        g_DpScanCount++;
        g_DpZeroCopyCount++;
        zcNum = g_DpZeroCopyCount;
    }
    InterlockedExchange(&g_DpDirectFlipBusy, 0);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && (zcNum == 1u || (zcNum % 300u) == 0u)) {
        LogPrint("disp: DP ZERO-COPY immediate flip #%u pa=0x%llx (%ux%u pitch=%u fmt=%u)\n",
                 zcNum, basePa, srcW, srcH, srcPitch, Al->Desc.format);
    }
    return TRUE;
}

static VOID DispDpScanoutWork(VOID)
{
    if (g_DispStarted) DispRunScanout(TRUE);
}

static ULONG DispDpScanoutLocked(VOID)
{
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    A740_DP_HW_IO io;

    if (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 ||
        InterlockedCompareExchange(&g_DpVisible, 0, 0) == 0) {
        /* Even while DP pipeline is quiesced/blanked (e.g. during unplug or mode-switch),
         * still retire pending PresentId/address so dxgkrnl never hits TDR 0x117 waiting on Target 1! */
        if (g_DispStarted) {
            LONG64 pendingId = InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
            DispDpRecordCommittedFlip(g_DpFlipAddr, (ULONGLONG)pendingId, FALSE, 0u, 0u, 0u, FALSE, NULL, TRUE);
        }
        return 0u;
    }

    if (!g_DpActive || !DispDpWaitCloneFlipLatch()) {
        return 0u;
    }
    LONG64 dpPendingId = InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
    al = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL);
    addr = g_DpFlipAddr;
    if (al != NULL && g_DpCommitTiming.h_active > 0u && g_DpCommitTiming.v_active > 0u) {
        ULONG dstW = g_DpCommitTiming.h_active;
        ULONG dstH = g_DpCommitTiming.v_active;
        ULONG srcPitch = al->Desc.pitch ? al->Desc.pitch : g_DpStagingPitch;
        ULONG srcW = al->Desc.width ? al->Desc.width : dstW;
        ULONG srcH = al->Desc.height ? al->Desc.height : dstH;
        if (al->Bo != NULL) {
            ULONG waitFence = MsmPresentFence(al);
            if (waitFence && !HwIsFenceDonePublic(waitFence)) return waitFence;
        }
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL) != al)
            return 0u;
        if (srcPitch >= 4u) {
            ULONG pitchW = srcPitch / 4u;
            ULONG sizeH = (ULONG)(al->Size / srcPitch);
            if (pitchW < srcW) srcW = pitchW;
            if (sizeH < srcH) srcH = sizeH;
        }
        DispDpMakeMdpIo(&io);

        /* Ensure MDSS SMMU bypass is active even in Second-screen-only mode before Target 0 ever scans out */
        if (!g_MdssSmmuActive && !g_MdssSmmuAttempted && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
            g_MdssSmmuAttempted = TRUE;
            if (!DispSetupMdssSmmuBypass()) {
                g_ZeroCopyHwVerified = FALSE;
            }
        }

        /* Fast path: 1:1 zero-copy direct scanout on VIG2 (+VIG3 for >2560px) via either
         * MDSS SMMU Stage-1 scattered WC IOVA (0x40000000+) or contiguous <4GB PA! */
        if (g_MdssSmmuActive && al->Bo != NULL && al->Bo->Mdl != NULL && BoIsWc(al->Bo) &&
            (al->Bo->Contiguous || DispMdssSmmuStage1Active()) &&
            srcW == dstW && srcH == dstH) {
            ULONGLONG dpMdlBase = 0ULL;
            if (!al->Bo->Contiguous) {
                ULONG iova = DispMdssEnsureBoIova(al->Bo);
                if (iova != 0u) dpMdlBase = (ULONGLONG)iova;
            } else {
                PPFN_NUMBER pfns = MmGetMdlPfnArray(al->Bo->Mdl);
                if (pfns != NULL) dpMdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
            }
            ULONGLONG basePa = 0ULL;
            if (dpMdlBase != 0ULL &&
                DispComputeDirectScanoutPa(dpMdlBase,
                                           (ULONGLONG)al->Bo->Size, TRUE,
                                           al->Desc.bo_offset, srcPitch, srcH, &basePa, NULL)) {
                ULONG wantUnpack = mdp_sspp_unpack_for_format(al->Desc.format, DPU9_UNPACK_BGRX);
                int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
                if (!DispDpAcquireFlipForQuiesce()) {
                    return 0u;
                }
                BOOLEAN fmtChanged = (BOOLEAN)(wantUnpack != g_DpCurUnpack);
                BOOLEAN addrChanged = (BOOLEAN)(basePa != g_DpLastDirectPa || fmtChanged);
                if (!g_DpActive || g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
                    InterlockedExchange(&g_DpDirectFlipBusy, 0);
                    return 0u;
                }
                ULONG frameBefore = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
                ULONG ctlFlushBefore = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
                ULONG dpFlushMask = DispDpFlipMask();
                if (frameBefore == MAXULONG || (ctlFlushBefore & dpFlushMask) != 0u) {
                    if (g_DpCloneWaitFailures < 3u) {
                        g_DpCloneWaitFailures++;
                        InterlockedExchange(&g_DpCloneRetry, 1);
                    }
                    InterlockedExchange(&g_DpDirectFlipBusy, 0);
                    return 0u;
                }
                g_DpCloneWaitFailures = 0u;
                if (addrChanged) {
                    if (fmtChanged && g_MdpVa != NULL) {
#ifdef ADRENO_TARGET_UKE
                        (void)dualLm;
                        MmioW32(g_MdpVa, DPU9_SSPP_DMA0_OFFSET + 0x034U, wantUnpack);
#else
                        MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                        if (dualLm) {
                            MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                        }
#endif
                        g_DpCurUnpack = wantUnpack;
                    }
                    a740_dpu9_dp_flip_dual(&io, (uint32_t)basePa, srcPitch, dstW, dualLm);
                    g_DpLastDirectPa = basePa;
                }
                DispDpRecordCommittedFlip(addr, (ULONGLONG)dpPendingId, addrChanged,
                                          frameBefore, ctlFlushBefore, dpFlushMask,
                                          (g_MdpVa != NULL) ? TRUE : FALSE, al->Bo, TRUE);
                g_DpScanCount++;
                g_DpZeroCopyCount++;
                InterlockedExchange(&g_DpDirectFlipBusy, 0);
                if (g_DpZeroCopyCount <= 10u || (g_DpZeroCopyCount % 300u) == 0u) {
                    ULONG fcnt = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                    ULONG intr = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + 0x2C4u) : 0u;
                    if (al->Bo->KernelVa != NULL) {
                        const volatile ULONG *pix = (const volatile ULONG *)((const UCHAR *)al->Bo->KernelVa + al->Desc.bo_offset);
                        ULONG p0 = pix[0];
                        ULONG pMid = pix[(SIZE_T)(srcH / 2u) * (srcPitch / 4u) + (srcW / 2u)];
                        LogPrint("disp: DP ZERO-COPY scanout #%u pa=0x%llx (%ux%u pitch=%u fmt=%u) pid=%llu px=%08x/%08x intf0Frame=%u intr=0x%x\n",
                                 g_DpZeroCopyCount, basePa, srcW, srcH, srcPitch, al->Desc.format,
                                 (ULONGLONG)dpPendingId, p0, pMid, fcnt, intr);
                    } else {
                        LogPrint("disp: DP ZERO-COPY scanout #%u pa=0x%llx (%ux%u pitch=%u fmt=%u) pid=%llu px=unmapped intf0Frame=%u intr=0x%x\n",
                                 g_DpZeroCopyCount, basePa, srcW, srcH, srcPitch, al->Desc.format,
                                 (ULONGLONG)dpPendingId, fcnt, intr);
                    }
                }
                return 0u;
            }
        }

        /* Safe fallback & scaled/Clone blit: double-buffered ping-pong on DP staging + VSync-latched flip */
        if (g_DpStagingVa != NULL && g_DpStagingPa != 0ULL && srcW > 0u && srcH > 0u) {
            PMDL tmpMdl = NULL;
            PUCHAR src = AllocPixels(al);
            if (src == NULL && addr.QuadPart != 0) {
                src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
            }
            if (src != NULL) {
                DispNoteConsumer(al->Bo);
                BOOLEAN isRgba = (al->Desc.format == 32u);
                if (!DispDpEnsureCloneBack(dstW, dstH)) {
                    /* Retain the displayed frame if there is no writable slot. */
                    if (tmpMdl != NULL) GartUnmapVa(src, tmpMdl);
                    return 0u;
                }
                ULONG bIdx = 1u - g_DpCloneFrontIdx;
                PUCHAR dstVa = bIdx ? (PUCHAR)g_DpCloneBackVa : (PUCHAR)g_DpStagingVa;
                ULONGLONG dstPa = bIdx ? g_DpCloneBackPa : g_DpStagingPa;
                ULONG dstPitch = bIdx ? g_DpCloneBackPitch : g_DpStagingPitch;
                if (srcW != dstW || srcH != dstH) {
                    BOOLEAN clearBorders = (BOOLEAN)(!g_DpCloneSlotValid[bIdx] || g_DpLastScaledSrcW != srcW || g_DpLastScaledSrcH != srcH);
                    DispBlitScaledAspect(dstVa, dstW, dstH, dstPitch,
                                         src, srcW, srcH, srcPitch, isRgba, FALSE, clearBorders, FALSE);
                    g_DpLastScaledSrcW = srcW;
                    g_DpLastScaledSrcH = srcH;
                    g_DpCloneSlotValid[bIdx] = TRUE;
                } else {
                    SIZE_T rowBytes = (SIZE_T)dstW * 4u;
                    g_DpLastScaledSrcW = 0u;
                    g_DpLastScaledSrcH = 0u;
                    for (ULONG y = 0u; y < dstH; y++) {
                        const UCHAR *srcRow = src + (SIZE_T)y * srcPitch;
                        PUCHAR dstRow = dstVa + (SIZE_T)y * dstPitch;
                        if (isRgba) {
                            CopyRowRgbaToBgra((PULONG)dstRow, (const ULONG *)srcRow, dstW);
                        } else {
                            RtlCopyMemory(dstRow, srcRow, rowBytes);
                        }
                    }
                }
                KeMemoryBarrier();
                if (!DispDpFlipStaging(bIdx, dstW, addr, (ULONGLONG)dpPendingId)) {
                    if (tmpMdl != NULL) GartUnmapVa(src, tmpMdl);
                    if (g_DpCloneWaitFailures < 3u) {
                        g_DpCloneWaitFailures++;
                        InterlockedExchange(&g_DpCloneRetry, 1);
                    }
                    return 0u;
                }
                g_DpCloneWaitFailures = 0u;
                /* The fused clone shadow tracks a different source history. */
                g_ShadowDirty = TRUE;
                g_DpScanCount++;
                if (g_DpScanCount <= 10u || (g_DpScanCount % 300u) == 0u) {
                    volatile ULONG *fb = (volatile ULONG *)dstVa;
                    ULONG p0 = fb[0];
                    ULONG pMid = fb[(SIZE_T)(dstH / 2u) * (dstPitch / 4u) + (dstW / 2u)];
                    ULONG fcnt = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                    LogPrint("disp: DP staging scanout #%u pa=0x%llx (%ux%u->%ux%u) pid=%llu px=%08x/%08x intf0Frame=%u\n",
                             g_DpScanCount, dstPa, srcW, srcH, dstW, dstH, (ULONGLONG)dpPendingId, p0, pMid, fcnt);
                }
                if (tmpMdl != NULL) {
                    GartUnmapVa(src, tmpMdl);
                }
            }
        }
    }
    return 0u;
}

VOID DispNotifyDpHotplug(BOOLEAN Connected)
{
    DXGK_CHILD_STATUS cs;

    if (!g_DispStarted) {
        return;
    }
    if (!Connected && KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        if (!DispDpPipelineDisable()) {
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        DispDpFreeStaging();
        g_DpFlipAlloc = NULL;
        g_CloneShadowW = 0u;
        g_CloneShadowH = 0u;
        KeReleaseMutex(&g_ScanLock, FALSE);
        DispPublishPanelState(FALSE);
    }
    if (InterlockedCompareExchange(&g_ChildRelationsReady, 0, 0) == 0) {
        LogPrint("disp: DxgkCbIndicateChildStatus deferred (target=1, connected=%u before QueryChildRelations)\n",
                 Connected ? 1u : 0u);
    } else if (g_DispDxgk.DxgkCbIndicateChildStatus != NULL && g_DispDxgk.DeviceHandle != NULL) {
        RtlZeroMemory(&cs, sizeof(cs));
        cs.Type = StatusConnection;
        cs.ChildUid = 1u;
        cs.HotPlug.Connected = Connected;
        NTSTATUS st = g_DispDxgk.DxgkCbIndicateChildStatus(g_DispDxgk.DeviceHandle, &cs);
        LogPrint("disp: DxgkCbIndicateChildStatus(target=1, connected=%u) -> 0x%08x\n",
                 Connected ? 1u : 0u, st);
    }
    /* If HPD bounced 0->1 while Target 1 was already committed in the active VidPN,
     * Windows may not re-issue CommitVidPn — re-enable DPU9 INTF_0 + DP video immediately! */
    if (Connected && KeGetCurrentIrql() == PASSIVE_LEVEL &&
        InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) >= 0 &&
        InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
        DpIsConnected()) {
        A740_DP_TIMING t;
        RtlZeroMemory(&t, sizeof(t));
        if (g_DpCommitTiming.h_active > 0u && g_DpCommitTiming.v_active > 0u && g_DpCommitTiming.pixel_clk_khz > 0u) {
            t = g_DpCommitTiming;
        } else {
            (void)DpGetPreferredTiming(&t);
        }
        if (t.h_active > 0u && t.v_active > 0u && DispDpPipelineEnable(&t)) {
            InterlockedExchange(&g_DpVisible, 1);
            InterlockedExchange(&g_DpScanPending, 1);
            DispKickScanout();
            DispPublishPanelState(FALSE);
        }
    }
}

NTSTATUS DispSetSourceAddress(const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    static ULONG flipLog = 0;
    BOOLEAN forTgt0, forTgt1;
    BOOLEAN needKick = FALSE;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        /* Fallback before first CommitVidPn */
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    DispNoteTarget((A740_ALLOCATION *)A->hAllocation);
    if (forTgt1) {
        InterlockedExchange(&g_DpMpoActive, 0);
        g_DpFlipAddr = A->PrimaryAddress;
        if (A->hAllocation != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, A->hAllocation);
            InterlockedExchange(&g_DpVisible, 1);
        }
        if (!DispTryImmediateDpDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, 0ULL)) {
            InterlockedExchange(&g_DpScanPending, 1);
            needKick = TRUE;
        }
    }
    if (forTgt0) {
        /* Legacy SetVidPnSourceAddress MUST clear g_MpoActive so VsyncNotifyRoutine delivers
         * DXGK_INTERRUPT_CRTC_VSYNC (not stale MPO2 with old PresentId) during Clone/mode switches! */
        InterlockedIncrement(&g_MpoLayerSeq);
        KeMemoryBarrier();
        InterlockedExchange(&g_MpoActive, 0);
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            g_MpoLayers[l].Enabled = FALSE;
            g_MpoLayers[l].Touched = FALSE;
            g_MpoLayers[l].Alloc = NULL;
            g_MpoLayers[l].PresentId = 0ULL;
            InterlockedExchange(&g_MpoLayerLatch[l].Active, 0);
        }
        InterlockedExchange(&g_MpoLastCommittedSeq, 0);
        InterlockedExchange64(&g_MpoPendingPresentId, 0);
        InterlockedIncrement(&g_FlipCount);
        g_FlipAddr = A->PrimaryAddress;
        if (A->hAllocation != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, A->hAllocation);
        }
        KeMemoryBarrier();
        InterlockedIncrement(&g_MpoLayerSeq);
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL &&
            (++flipLog <= 16 || InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0)) {
            if (flipLog > 16) InterlockedDecrement(&g_PostCommitDiag);
            LogPrint("disp: SetVidPnSourceAddress src=%u alloc=%p addr=0x%llx flags=0x%x irql=%u\n",
                     A->VidPnSourceId, A->hAllocation, (ULONGLONG)A->PrimaryAddress.QuadPart,
                     A->Flags.Value, KeGetCurrentIrql());
        }
        if (!DispTryImmediateDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, 0ULL)) {
            needKick = TRUE;
        }
    }
    if (needKick && g_DispStarted) {
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            InterlockedExchange(&g_ScanPending, 1);
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}

static volatile LONG g_VsyncSuspended = 0;

static VOID DispEnterLowPowerEx(BOOLEAN NotifyFState)
{
    KIRQL irql;
    if (InterlockedExchange(&g_DispLowPower, 1) != 0) {
        return;
    }
#ifdef ADRENO_TARGET_UKE
    /* Shared GMU OPP comes from all three engine votes, independent of
     * panel visibility. A DP-only or background workload may still run. */
    if (g_WaveVblank) {
        DispWaveRefresh();
        return;
    }
#endif
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    {
        LONG mask = (InterlockedCompareExchange(&g_VsyncEnabledSrc[0], 0, 0) ? 1 : 0) |
                    (InterlockedCompareExchange(&g_VsyncEnabledSrc[1], 0, 0) ? 2 : 0);
        if (mask != 0) {
            InterlockedExchange(&g_VsyncSuspended, mask);
        }
        InterlockedExchange(&g_VsyncEnabled, 0);
        InterlockedExchange(&g_DpVsyncEnabled, 0);
    }
    if (g_VsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_VsyncTimer, NULL);
    }
    if (g_DpVsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_DpVsyncTimer, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
#ifdef ADRENO_TARGET_UKE
    UNREFERENCED_PARAMETER(NotifyFState);
#else
    if (NotifyFState) {
        if (!HwIsAdapterInD3()) {
            EngNotifyFState(2u);
        }
    } else {
        EngCancelPendingFState();
    }
#endif
}

#ifndef ADRENO_TARGET_UKE
static VOID DispEnterLowPower(VOID)
{
    DispEnterLowPowerEx(TRUE);
}
#endif

BOOLEAN DispIsLowPower(VOID)
{
    return (InterlockedCompareExchange(&g_DispLowPower, 0, 0) != 0) ? TRUE : FALSE;
}

static VOID DispExitLowPower(VOID)
{
    LONG mask;
    if (InterlockedExchange(&g_DispLowPower, 0) == 0) {
        return;
    }
    MsmNotifyShrinkWake();
#ifndef ADRENO_TARGET_UKE
    EngNotifyFState(0u);
#else
    if (g_WaveVblank) {
        DispWaveRefresh();
        return;
    }
#endif
    /* No global ExSetTimerResolution(5000, TRUE) needed: EX_TIMER_HIGH_RESOLUTION handles VSync pacing directly. */
    LogPrint("disp: resuming VBlank delivery\n");
    mask = InterlockedExchange(&g_VsyncSuspended, 0);
    if (mask != 0) {
        KIRQL irql;
        KeAcquireSpinLock(&g_VsyncLock, &irql);
        if ((mask & 1) != 0) InterlockedExchange(&g_VsyncEnabledSrc[0], 1);
        if ((mask & 2) != 0) InterlockedExchange(&g_VsyncEnabledSrc[1], 1);
        DispVsyncRecomputeLocked(TRUE);
        KeReleaseSpinLock(&g_VsyncLock, irql);
    }
}

static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context)
{
    UNREFERENCED_PARAMETER(SettingGuid);
    UNREFERENCED_PARAMETER(Context);
    if (!g_DispStarted || Value == NULL || ValueLength < sizeof(ULONG)) {
        return STATUS_SUCCESS;
    }
    ULONG st = *(const ULONG *)Value;
#ifdef ADRENO_TARGET_UKE
    if (st > 2 || KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g_Panel.PowerLock, Executive, KernelMode, FALSE, NULL);
    UKE_DISPLAY_REQUEST next = g_Panel.Request;
    next.ConsoleOff = st == 0;
    NTSTATUS status = UkeTransitionLocked(next);
    KeReleaseMutex(&g_Panel.PowerLock, FALSE);
    DispPublishPanelState(FALSE);
    return status;
#else
    if (st == 0u) {
        DispInvalidateQseed();
        DispEnterLowPower();
    } else {
        DispExitLowPower();
    }
    return STATUS_SUCCESS;
#endif
}

static VOID DispSuspendMdssSmmuLocked(VOID)
{
    if (g_MdssIovaLockInit) {
        KeWaitForSingleObject(&g_MdssIovaLock, Executive, KernelMode, FALSE, NULL);
    }
    DispRestoreMdssSmmu();
    g_MdssSmmuAttempted = FALSE;
    g_MdssNeedResumeSmmu = TRUE;
    /* Even if the gate was already closed and no splash flip was possible,
     * hardware will not retain the pre-S4 overlay configuration. */
    InterlockedExchange(&g_MpoLastCommittedSeq, 0);
    InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
    if (g_MdssIovaLockInit) {
        KeReleaseMutex(&g_MdssIovaLock, FALSE);
    }
    LogPrint("disp: S4 MDSS SMMU torn down (active=0 stage1=0)\n");
}

VOID DispResumeMdssSmmu(VOID)
{
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DispStarted) {
        return;
    }
    if (!g_MdssNeedResumeSmmu && g_MdssSmmuActive) {
        return;
    }
    if (g_ScanLockInit) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
    if (g_MdssNeedResumeSmmu) {
        /* Worker excluded by g_ScanLock, immediate flips excluded by the
         * inactive SMMU. The restored DPU cannot use a pre-S4 delta plan. */
        KIRQL irql;
        KeAcquireSpinLock(&g_DirectFlipLock, &irql);
        DispMpoResetPlanLocked();
        DispResetPanelOwnershipLocked();
        DispUnlockPanel(irql);
        RtlZeroMemory(&g_DpScan, sizeof(g_DpScan));
        g_LastDirectPa = 0;
        g_LastDirectPitch = g_PostInfo.Pitch;
        g_CurLeftUnpack = g_OrigLeftUnpack;
        g_CurRightUnpack = g_OrigRightUnpack;
        g_MdssNeedResumeSmmu = FALSE;
    }
    if (!g_MdssSmmuActive && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        g_MdssSmmuAttempted = TRUE;
        BOOLEAN ok = DispSetupMdssSmmuBypass();
        LogPrint("disp: S4 MDSS SMMU rebuild ok=%u active=%u stage1=%ld\n",
                 ok ? 1u : 0u, g_MdssSmmuActive ? 1u : 0u,
                 InterlockedCompareExchange(&g_MdssSmmuStage1, 0, 0));
    }
    if (g_ScanLockInit) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
}

C_ASSERT((int)PowerActionHibernate == A740_POWER_HIBERNATE);
C_ASSERT((int)PowerActionShutdown == A740_POWER_SHUTDOWN);
C_ASSERT((int)PowerActionShutdownReset == A740_POWER_SHUTDOWN_RESET);
C_ASSERT((int)PowerActionShutdownOff == A740_POWER_SHUTDOWN_OFF);

#ifdef ADRENO_TARGET_UKE
/* Power transitions run at PASSIVE_LEVEL. Keep the scanout mutex across
 * commands, never the VBlank or direct-flip spin locks. The panel stays
 * biased in DCS sleep. A vendor 4F deep-standby would need a GPIO reset. */
static const ULONG kPanelIntf[] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET };

static VOID UkePanelDelay(ULONG Ms)
{
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)Ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static BOOLEAN UkeWaitBits(volatile UCHAR *Base, ULONG Offset, ULONG Mask, ULONG Wanted)
{
    ULONGLONG until = KeQueryInterruptTime() + 300000ULL;
    do {
        ULONG value = MmioR32(Base, Offset);
        if (value == MAXULONG) return FALSE;
        if ((value & Mask) == Wanted) return TRUE;
        UkePanelDelay(1);
    } while (KeQueryInterruptTime() < until);
    return FALSE;
}

#define UKE_DSI_IRQ_MASK 0x02220202u
#include "uke_mdss.h"

static VOID UkeDsiFifoReset(volatile UCHAR *Dsi)
{
    MmioW32(Dsi, DSI6G_TPG_CTRL, 0);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 1);
    KeStallExecutionProcessor(2);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 0);
}

/* DSI 6G embedded command FIFO, VC0. O82 uses short writes for OFF/IN
 * and single-byte long writes for OUT/ON. The FIFO consumes pairs of
 * words even when DMA_CMD_LENGTH is just four bytes. */
static NTSTATUS UkeDsiBroadcast(UCHAR Command, BOOLEAN LongWrite, ULONG DelayMs)
{
    static const ULONG regs[] = {
        DSI6G_TRIG_CTRL, DSI6G_DMA_SCHEDULE_CTRL, DSI6G_DMA_SCHEDULE_CTRL2,
        DSI6G_CMD_DMA_CTRL, DSI6G_DMA_CMD_LENGTH, DSI6G_TPG_CTRL
    };
    ULONG saved[2][RTL_NUMBER_OF(regs)], irq[2];
    for (ULONG i = 0; i < 2; ++i) {
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        if (!UkeWaitBits(dsi, DSI6G_STATUS, 3u, 0u)) return STATUS_DEVICE_BUSY;
        for (ULONG r = 0; r < RTL_NUMBER_OF(regs); ++r)
            saved[i][r] = MmioR32(dsi, regs[r]);
        /* Interrupt status is W1C. Only retain the enable bits. */
        irq[i] = MmioR32(dsi, DSI6G_INT_CTRL) & UKE_DSI_IRQ_MASK;
    }
    for (LONG i = 1; i >= 0; --i) {
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        UkeDsiFifoReset(dsi);
        MmioW32(dsi, DSI6G_TRIG_CTRL, (saved[i][0] & ~7u) | 4u);
        MmioW32(dsi, DSI6G_DMA_SCHEDULE_CTRL, 0);
        MmioW32(dsi, DSI6G_DMA_SCHEDULE_CTRL2, 0);
        MmioW32(dsi, DSI6G_INT_CTRL, (irq[i] & ~2u) | 1u);
        MmioW32(dsi, DSI6G_TPG_CTRL, (3u << 16) | 6u);
        MmioW32(dsi, DSI6G_TPG_CMD_DMA_INIT_VAL, LongWrite ? 0xc0390001u : 0x80050000u | Command);
        MmioW32(dsi, DSI6G_TPG_CMD_DMA_INIT_VAL, LongWrite ? 0xffffff00u | Command : 0u);
        ULONG dma = (saved[i][3] & ~0xf5000000u) | (1u << 31) | (1u << 28) | (1u << 26);
        if (i == 0) dma |= 1u << 30;
        MmioW32(dsi, DSI6G_CMD_DMA_CTRL, dma);
        MmioW32(dsi, DSI6G_DMA_CMD_LENGTH, LongWrite ? 8u : 4u);
    }
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Panel.Dsi[1], DSI6G_CMD_DMA_SW_TRIGGER, 1);
    MmioW32(g_Panel.Dsi[0], DSI6G_CMD_DMA_SW_TRIGGER, 1);
    NTSTATUS status = STATUS_SUCCESS;
    for (ULONG i = 0; i < 2; ++i) {
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        if (!UkeWaitBits(dsi, DSI6G_INT_CTRL, 1u, 1u) ||
            !UkeWaitBits(dsi, DSI6G_STATUS, 2u, 0u)) {
            LogPrint("disp: DSI%u DCS %02x timeout int=%x status=%x\n", i, Command,
                     MmioR32(dsi, DSI6G_INT_CTRL), MmioR32(dsi, DSI6G_STATUS));
            status = STATUS_IO_TIMEOUT;
        }
    }
    for (ULONG i = 0; i < 2; ++i) {
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        UkeDsiFifoReset(dsi);
        for (ULONG r = 0; r < RTL_NUMBER_OF(regs); ++r)
            MmioW32(dsi, regs[r], saved[i][r]);
        MmioW32(dsi, DSI6G_INT_CTRL, irq[i] | 1u);
    }
    /* One half may have accepted a timed-out command. Respect its delay
     * before any compensating command. */
    if (DelayMs) UkePanelDelay(DelayMs);
    return status;
}

static NTSTATUS UkePanelStartVideo(VOID)
{
    for (LONG i = 1; i >= 0; --i)
        MmioW32(g_Panel.Dsi[i], DSI6G_CTRL, g_Panel.Video[i]);
    ULONG ctl = g_ActiveCtlOff;
    ULONG frame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    ULONG interfaces = MmioR32(g_MdpVa, ctl + DPU_CTL_INTF_ACTIVE) & 6u;
    ULONG extra = 0;
    ULONG dsc = MmioR32(g_MdpVa, ctl + UKE_DSC_ACTIVE) & 3u;
    ULONG merge = MmioR32(g_MdpVa, ctl + DPU9_CTL_MERGE_3D_ACTIVE) & 1u;
    if (dsc) {
        MmioW32(g_MdpVa, ctl + UKE_DSC_FLUSH, dsc);
        extra |= 1u << 22;
    }
    if (merge) {
        MmioW32(g_MdpVa, ctl + DPU9_CTL_MERGE_3D_FLUSH, merge);
        extra |= 1u << 23;
    }
    MmioW32(g_MdpVa, ctl + DPU_CTL_INTF_FLUSH, interfaces);
    MmioW32(g_MdpVa, ctl + DPU_CTL_FLUSH, g_ActiveFlushMask | DPU9_MPO_FLUSH_CTL |
            DPU9_MPO_FLUSH_LM0 | DPU9_MPO_FLUSH_LM1 | extra | (1u << 31));
    __dsb(_ARM64_BARRIER_SY);
    for (LONG i = 1; i >= 0; --i)
        MmioW32(g_MdpVa, kPanelIntf[i] + DPU_INTF_TIMING_EN, g_Panel.Timing[i]);
    ULONGLONG until = KeQueryInterruptTime() + 500000ULL;
    do {
        ULONG now = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
        if (now != MAXULONG && now != frame && DispWaitPanelFlushPassive(g_ActiveFlushMask)) {
            for (ULONG i = 0; i < 2; ++i)
                if (MmioR32(g_MdpVa, kPanelIntf[i] + DPU_INTF_TIMING_EN) != g_Panel.Timing[i] ||
                    MmioR32(g_Panel.Dsi[i], DSI6G_CTRL) != g_Panel.Video[i]) return STATUS_DEVICE_NOT_READY;
            return STATUS_SUCCESS;
        }
        UkePanelDelay(1);
    } while (KeQueryInterruptTime() < until);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS UkeStopTimingLocked(VOID)
{
    for (ULONG i = 0; i < 2; ++i)
        MmioW32(g_MdpVa, kPanelIntf[i] + DPU_INTF_TIMING_EN, 0);
    __dsb(_ARM64_BARRIER_SY);
    g_Panel.VideoStopped = TRUE;
    /* TIMING_EN can read back zero before the active transaction drains.
     * Allow the final frame, then require stable frame counters. */
    ULONG periodMs = (1000u + g_HwPanelHz - 1u) / g_HwPanelHz + 1u;
    UkePanelDelay(periodMs);
    ULONG frames[2];
    for (ULONG i = 0; i < 2; ++i)
        frames[i] = MmioR32(g_MdpVa, kPanelIntf[i] + DPU_INTF_FRAME_COUNT_REG);
    UkePanelDelay(periodMs);
    for (ULONG i = 0; i < 2; ++i) {
        if (frames[i] == MAXULONG ||
            MmioR32(g_MdpVa, kPanelIntf[i] + DPU_INTF_FRAME_COUNT_REG) != frames[i] ||
            (MmioR32(g_MdpVa, kPanelIntf[i] + DPU_INTF_TIMING_EN) & 1u))
            return STATUS_IO_TIMEOUT;
    }
    for (LONG i = 1; i >= 0; --i)
        MmioW32(g_Panel.Dsi[i], DSI6G_CTRL, (g_Panel.Video[i] & ~2u) | 4u);
    __dsb(_ARM64_BARRIER_SY);
    for (ULONG i = 0; i < 2; ++i)
        if (!UkeWaitBits(g_Panel.Dsi[i], DSI6G_STATUS, 0x0fu, 0u)) return STATUS_IO_TIMEOUT;
    return STATUS_SUCCESS;
}

static NTSTATUS UkeDcsSleepLocked(VOID)
{
    g_Panel.OffIssued = TRUE;
    NTSTATUS status = UkeDsiBroadcast(0x28, FALSE, 20);
    if (!NT_SUCCESS(status)) return status;
    g_Panel.SleepIssued = TRUE;
    return UkeDsiBroadcast(0x10, FALSE, 100);
}

static NTSTATUS UkePanelWakeLocked(VOID)
{
    if (!g_Panel.VideoStopped) return STATUS_SUCCESS;
    if (!IsG116GateOpen(g_DispCcVa, TRUE)) return STATUS_DEVICE_NOT_READY;
    NTSTATUS status = STATUS_SUCCESS;
    if (g_Panel.SleepIssued) {
        status = UkeDsiBroadcast(0x11, TRUE, 120);
        if (!NT_SUCCESS(status)) {
            /* One DDIC may already be awake. Put both halves back in
             * sleep before a possible MDSS collapse or another D0. */
            if (g_Panel.Asleep && !NT_SUCCESS(UkeDcsSleepLocked())) g_Panel.Asleep = FALSE;
            return status;
        }
        g_Panel.SleepIssued = FALSE;
    }
    if (g_Panel.OffIssued) {
        status = UkeDsiBroadcast(0x29, TRUE, 0);
        if (NT_SUCCESS(status)) g_Panel.OffIssued = FALSE;
    }
    if (NT_SUCCESS(status)) {
        status = UkePanelStartVideo();
        if (NT_SUCCESS(status)) {
            g_Panel.VideoStopped = FALSE;
            if (g_Panel.Asleep) ++g_Panel.WakeCount;
            g_Panel.Asleep = FALSE;
            return status;
        }
        /* Timing was armed even if the first frame did not latch. Do not
         * let rollback gate a running INTF or issue a command in video mode. */
        if (!NT_SUCCESS(UkeStopTimingLocked())) {
            g_Panel.Asleep = FALSE;
            return status;
        }
    }
    if (g_Panel.Asleep && !NT_SUCCESS(UkeDcsSleepLocked())) g_Panel.Asleep = FALSE;
    return status;
}

static NTSTATUS UkePanelSleepLocked(VOID)
{
    if (g_Panel.Asleep || !g_Panel.SleepEnabled) return STATUS_SUCCESS;
    if (g_Panel.VideoStopped) return STATUS_DEVICE_NOT_READY;
    if (!g_Panel.Dsi[0] || !g_Panel.Dsi[1] || !g_MdpVa || !g_DispCcVa || !g_HwPanelHz ||
        !g_IntfTimingValid || !IsG116GateOpen(g_DispCcVa, TRUE) ||
        (MmioR32(g_DispCcVa, 0x803cu) & 0x80000001u) != 1u) return STATUS_DEVICE_NOT_READY;
    for (ULONG i = 0; i < 2; ++i) {
        g_Panel.Timing[i] = MmioR32(g_MdpVa, kPanelIntf[i] + DPU_INTF_TIMING_EN);
        g_Panel.Video[i] = MmioR32(g_Panel.Dsi[i], DSI6G_CTRL);
        if (g_Panel.Timing[i] == MAXULONG || g_Panel.Video[i] == MAXULONG ||
            (g_Panel.Video[i] & 3u) != 3u) return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    if (!(g_Panel.Timing[0] & 1u) || !DispWaitPanelFlushPassive(g_ActiveFlushMask))
        return STATUS_IO_TIMEOUT;
    if (DispWaitVBlankWindow() == MAXULONG) return STATUS_IO_TIMEOUT;
    NTSTATUS status = UkeStopTimingLocked();
    if (NT_SUCCESS(status)) status = UkeDcsSleepLocked();
    if (NT_SUCCESS(status)) {
        ++g_Panel.SleepCount;
        g_Panel.Asleep = TRUE;
    }
    return status;
}

static VOID UkeDisplayStats(NTSTATUS Status)
{
    if (!NT_SUCCESS(Status)) g_Panel.LastError = Status;
    const A740_POWER_VALUE stats[] = {
        { L"DispSleepCount", g_Panel.SleepCount },
        { L"DispWakeCount", g_Panel.WakeCount },
        { L"DispMdssCollapseCount", g_Panel.CollapseCount },
        { L"DispLastError", (ULONG)g_Panel.LastError }
    };
    TgWritePowerStats(stats, RTL_NUMBER_OF(stats));
    LogPrint("disp: sleep=%u wake=%u mdss=%u status=%08x\n",
             g_Panel.SleepCount, g_Panel.WakeCount, g_Panel.CollapseCount, Status);
}

static NTSTATUS UkePanelPower(BOOLEAN Off)
{
    if (Off && g_Panel.Off) {
        if (g_Panel.Asleep || !g_Panel.SleepEnabled) return STATUS_SUCCESS;
        if (g_Panel.VideoStopped) return STATUS_DEVICE_NOT_READY;
    }
    if (!Off && !g_Panel.Off && !g_Panel.VideoStopped) return STATUS_SUCCESS;
    if (Off) {
        InterlockedExchange(&g_Panel.Off, 1);
        InterlockedExchange(&g_DisplayBlank, 1);
        DispWavePanelPower(TRUE);
        InterlockedExchange(&g_UkeTargetPct, 0);
        /* Do this before setting the S4 I/O exclusion flag. */
        if (UkeBacklightSetPct(0)) InterlockedExchange(&g_UkeAppliedPct, 0);
        else g_Panel.LastError = STATUS_DEVICE_NOT_READY;
        DispInvalidateQseed();
        InterlockedExchange(&g_FreezeInFb, 0);
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status;
    if (Off) {
        /* Redirect to a stable identity-mapped buffer before userspace can
         * free its last primary. Keep the logical flip for replay on D0.
         * Allocation destruction clears it under this same mutex. */
        RtlZeroMemory(g_FbVa, g_FbBytes);
        KeMemoryBarrier();
        DispRevertToSplashFb();
        status = UkePanelSleepLocked();
        if (!NT_SUCCESS(status)) {
            NTSTATUS restore = UkePanelWakeLocked();
            if (!NT_SUCCESS(restore)) LogPrint("disp: sleep rollback failed %08x\n", restore);
            else Off = FALSE;
        }
    } else {
        status = UkePanelWakeLocked();
    }
    g_ShadowDirty = TRUE;
    KeReleaseMutex(&g_ScanLock, FALSE);
    if (!Off && !g_Panel.VideoStopped) {
        InterlockedExchange(&g_Panel.Off, 0);
        InterlockedExchange(&g_DisplayBlank, !g_Tgt0Visible);
        DispExitLowPower();
        DispWavePanelPower(FALSE);
        if (!g_Tgt0Visible) return status;
        DispKickScanout();
        LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
        InterlockedExchange(&g_UkeTargetPct, pct);
        if (UkeBacklightSetPct((UCHAR)pct)) InterlockedExchange(&g_UkeAppliedPct, pct);
        else {
            g_Panel.LastError = STATUS_DEVICE_NOT_READY;
            if (g_BrightThread) KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
        }
    }
    return status;
}

static NTSTATUS UkeDpPower(BOOLEAN Off)
{
    if (Off && !g_DpNeedResumeResync) {
        g_DpNeedResumeResync = TRUE;
        if (!DispDpQuiescePipelineBeforeClockGate()) {
            g_DpNeedResumeResync = FALSE;
            return STATUS_DEVICE_BUSY;
        }
        DpStopVideoStream();
        return DpSuspendForPowerDown();
    } else if (!Off && g_DpNeedResumeResync) {
        g_DpNeedResumeResync = FALSE;
        DpResumeFromPowerDown();
    }
    return STATUS_SUCCESS;
}

/* S4 can return through a new GOP boot. Its running timing engine must
 * be quiesced by the normal live SMMU swap, even if the hibernation image
 * says the PLLs and INTF were off. Keep public MMIO blocked until the
 * reserved splash, both video engines and frame progress are confirmed. */
static NTSTATUS UkeCheckFirmwarePanelLocked(VOID)
{
    if (!IsG116GateOpenQuiet(g_DispCcVa)) return STATUS_SUCCESS;
    ULONG en = DispReadReg(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
    if (!(en & 1u)) return STATUS_SUCCESS;
    if (en == MAXULONG || !IsG116GateOpen(g_DispCcVa, TRUE) ||
        (MmioR32(g_DispCcVa, 0x803cu) & 0x80000001u) != 1u ||
        !UkeSplashAddressesValid()) return STATUS_DEVICE_CONFIGURATION_ERROR;
    for (ULONG i = 0; i < 2; ++i) {
        ULONG ctrl = MmioR32(g_Panel.Dsi[i], DSI6G_CTRL);
        if (ctrl == MAXULONG || (ctrl & 3u) != 3u) return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    if (UkeBacklightSetPct(0)) InterlockedExchange(&g_UkeAppliedPct, 0);
    else g_Panel.LastError = STATUS_DEVICE_NOT_READY;
    DispWriteReg(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_LINE_CNT_EN, 1u);
    ULONG before = DispReadReg(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    UkePanelDelay(35);
    ULONG after = DispReadReg(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    if (after == before || before == MAXULONG || after == MAXULONG) return STATUS_IO_TIMEOUT;

    g_MdssImage.PoweredDown = FALSE;
    g_Panel.VideoStopped = g_Panel.SleepIssued = g_Panel.OffIssued = FALSE;
    if (g_Panel.Asleep) ++g_Panel.WakeCount;
    g_Panel.Asleep = FALSE;
    InterlockedExchange(&g_Panel.MmioBlocked, 0);
    if (!DispHwSetRefreshHz(g_HwPanelHz) || !DispWaitPanelFlushPassive(1u << 31))
        return STATUS_IO_TIMEOUT;
    return STATUS_SUCCESS;
}

/* PowerLock serializes VidPn and child/adapter requests. Only suspend
 * the shared island after the last consumer has released its pipeline. */
static NTSTATUS UkeApplyPowerLocked(UKE_DISPLAY_REQUEST Request)
{
    BOOLEAN panelOff = Request.ConsoleOff || Request.AdapterOff || Request.TargetOff || Request.PathOff;
    BOOLEAN dpOff = Request.ConsoleOff || Request.AdapterOff || Request.DpOff || Request.DpPathOff ||
                    (panelOff && !Request.DpRouted);
    BOOLEAN collapse = panelOff && dpOff && g_Panel.SleepEnabled && g_Panel.CollapseEnabled;
    NTSTATUS status;
    if (!Request.SystemDown) InterlockedExchange(&g_UkeSystemPowerDown, 0);
    if (!Request.AdapterOff && g_MdssNeedResumeSmmu && g_Panel.VideoStopped) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        status = UkeCheckFirmwarePanelLocked();
        KeReleaseMutex(&g_ScanLock, FALSE);
        if (!NT_SUCCESS(status)) return status;
    }
    if (!collapse && g_Panel.MmioBlocked) {
        status = HwSetDisplayMmcx(TRUE);
        if (!NT_SUCCESS(status)) return status;
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        status = UkeRestoreMdssLocked();
        KeReleaseMutex(&g_ScanLock, FALSE);
        if (!NT_SUCCESS(status)) return status;
    }
    if (!Request.AdapterOff && !g_Panel.MmioBlocked && g_MdssNeedResumeSmmu) {
        (void)HwSetDisplayMmcx(TRUE);
        DispResumeMdssSmmu();
        if (!g_MdssSmmuActive) {
            g_MdssNeedResumeSmmu = TRUE;
            return STATUS_DEVICE_NOT_READY;
        }
    }
    status = UkePanelPower(panelOff);
    if (!NT_SUCCESS(status)) return status;
    if (!dpOff && !Request.DpRouted && g_DpActive) {
        if (!DispDpQuiescePipelineBeforeClockGate()) return STATUS_DEVICE_BUSY;
        DpStopVideoStream();
        status = DpIdleUnroutedLink();
        if (!NT_SUCCESS(status)) return status;
    }
    if (!dpOff && !g_DpNeedResumeResync && Request.DpRouted &&
        !g_Panel.Request.DpRouted && DpIsConnected()) DpRequestAltModeResync();
    status = UkeDpPower(dpOff);
    if (!NT_SUCCESS(status)) return status;
    if (Request.SystemDown) {
        InterlockedExchange(&g_UkeSystemPowerDown, 1);
        if (!g_MdssNeedResumeSmmu) {
            KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
            DispDpFreeStaging();
            DispSuspendMdssSmmuLocked();
            KeReleaseMutex(&g_ScanLock, FALSE);
            MsmClearAllMdssIovas();
        }
    }
    if (panelOff && !g_DpActive) DispEnterLowPowerEx(FALSE);
    else DispExitLowPower();
    KIRQL irql;
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    DispVsyncRecomputeLocked(FALSE);
    KeReleaseSpinLock(&g_VsyncLock, irql);
    if (collapse) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        status = UkeCollapseMdssLocked();
        KeReleaseMutex(&g_ScanLock, FALSE);
        if (NT_SUCCESS(status)) {
            (void)HwSetDisplayMmcx(FALSE);
        }
    }
    return status;
}

static NTSTATUS UkeTransitionLocked(UKE_DISPLAY_REQUEST Request)
{
    UKE_DISPLAY_REQUEST old = g_Panel.Request;
    ULONG sleeps = g_Panel.SleepCount, wakes = g_Panel.WakeCount, gates = g_Panel.CollapseCount;
    NTSTATUS previousError = g_Panel.LastError;
    NTSTATUS status = UkeApplyPowerLocked(Request);
    if (NT_SUCCESS(status)) {
        g_Panel.Request = Request;
    } else {
        NTSTATUS rollback = UkeApplyPowerLocked(old);
        LogPrint("disp: power transition failed %08x rollback=%08x\n", status, rollback);
    }
    if (!NT_SUCCESS(status) || previousError != g_Panel.LastError ||
        sleeps != g_Panel.SleepCount || wakes != g_Panel.WakeCount || gates != g_Panel.CollapseCount)
        UkeDisplayStats(status);
    return status;
}

static NTSTATUS UkeDisplayPower(ULONG Uid, DEVICE_POWER_STATE Ps, POWER_ACTION Action)
{
    if (!g_DispStarted) return STATUS_SUCCESS;
    if (Uid != DISPLAY_ADAPTER_HW_ID && Uid > 1u) return STATUS_INVALID_PARAMETER;
    BOOLEAN off = Ps != PowerDeviceD0;
    KeWaitForSingleObject(&g_Panel.PowerLock, Executive, KernelMode, FALSE, NULL);
    UKE_DISPLAY_REQUEST next = g_Panel.Request;
    if (Uid == DISPLAY_ADAPTER_HW_ID) {
        next.AdapterOff = off;
        next.SystemDown = off && A740PowerIsSystemDown((unsigned)Action);
    } else if (Uid == 0) next.TargetOff = off;
    else next.DpOff = off;
    NTSTATUS status = UkeTransitionLocked(next);
    KeReleaseMutex(&g_Panel.PowerLock, FALSE);
    DispPublishPanelState(FALSE);
    return status;
}
#endif

NTSTATUS DispSetPowerState(ULONG Uid, DEVICE_POWER_STATE Ps, POWER_ACTION Action)
{
#ifdef ADRENO_TARGET_UKE
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    return UkeDisplayPower(Uid, Ps, Action);
#else
    BOOLEAN systemDown = A740PowerIsSystemDown((unsigned)Action) != 0;
    LogPrint("disp: SetPowerState uid=0x%x ps=%u action=%u (tgt0Src=%ld tgt1Src=%ld dpAct=%ld)\n",
             Uid, (ULONG)Ps, (ULONG)Action,
             InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0),
             InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0),
             InterlockedCompareExchange(&g_DpActive, 0, 0));
    if (Uid == 0u || Uid == DISPLAY_ADAPTER_HW_ID) {
        if (Ps != PowerDeviceD0) {
            InterlockedExchange(&g_DisplayBlank, 1);
            DispInvalidateQseed();
            InterlockedExchange(&g_FreezeInFb, 0);
            InterlockedExchange(&g_TargetDbv, 0);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (!systemDown) {
                    (VOID)DispHwSetDbv(0u);
                    InterlockedExchange(&g_AppliedDbv, 0);
                }
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    DispRevertToSplashFb();
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
            } else if (!systemDown && g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            if (Uid == DISPLAY_ADAPTER_HW_ID) {
                if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                    if (g_ScanLockInit && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
                        DispDpQuiescePipelineBeforeClockGate()) {
                        if (systemDown) {
                            DpSuspendForPowerDown();
                            g_DpNeedResumeResync = TRUE;
                        } else {
                            DpStopVideoStream();
                        }
                    } else if (systemDown) {
                        DpSuspendForPowerDown();
                        g_DpNeedResumeResync = TRUE;
                    }
                    if (systemDown) {
                        if (g_ScanLockInit) {
                            KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                            DispSuspendMdssSmmuLocked();
                            KeReleaseMutex(&g_ScanLock, FALSE);
                        } else {
                            DispSuspendMdssSmmuLocked();
                        }
                        MsmClearAllMdssIovas();
                    }
                }
                DispEnterLowPowerEx(FALSE);
            } else if (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
                       InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) < 0) {
                /* Only pause VSync / drop GPU to F2 when Target 1 (DP) is NOT active!
                 * In "Second screen only", Target 0 enters D3 while Target 1 needs live VSync + F0. */
                DispEnterLowPower();
            }
        } else {
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            if (Uid == DISPLAY_ADAPTER_HW_ID) {
                DispResumeMdssSmmu();
            }
            DispExitLowPower();
            InterlockedExchange(&g_DisplayBlank, 0);
            USHORT dbv = g_PctToDbv[pct];
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            g_ShadowDirty = TRUE;
            DispKickScanout();
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(dbv);
                InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            if (Uid == DISPLAY_ADAPTER_HW_ID && g_DpNeedResumeResync &&
                KeGetCurrentIrql() == PASSIVE_LEVEL) {
                g_DpNeedResumeResync = FALSE;
                DpResumeFromPowerDown();
            }
        }
    } else if (Uid == 1u) {
        if (Ps != PowerDeviceD0) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit &&
                DispDpQuiescePipelineBeforeClockGate()) {
                DpStopVideoStream();
            }
            if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 &&
                InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0) {
                DispEnterLowPower();
            }
        } else {
            DispExitLowPower();
            if (DpIsConnected() && g_DpCommitTiming.h_active > 0u &&
                InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
                KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (DispDpPipelineEnable(&g_DpCommitTiming)) {
                    InterlockedExchange(&g_DpScanPending, 1);
                    DispKickScanout();
                }
            }
        }
    }
    DispPublishPanelState(FALSE);
    return STATUS_SUCCESS;
#endif
}

UINT DispGetTargetHz(VOID)
{
    LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    return (hz >= 30 && hz <= 240) ? (UINT)hz : 120u;
}

UINT DispGetSourceRefreshHz(UINT SrcId)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1 = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    if (t0 >= 0 && t1 >= 0 && t0 == t1 && (LONG)SrcId == t0) {
        /* Clone mode: one VidPnSource drives both internal panel and external DP.
         * Report min(tgt0Hz, dpHz) (never 0/0, which dxgkrnl CheckDisplayMode rejects)
         * so DWM's Clone primary passes SetDisplayMode validation cleanly. */
        UINT hz0 = DispGetTargetHz();
        UINT hz1 = (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u)
                 ? g_DpCommitTiming.refresh_hz : 60u;
        return (hz0 < hz1) ? hz0 : hz1;
    }
    if ((LONG)SrcId == t1 && (LONG)SrcId != t0) {
        if (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u) {
            return g_DpCommitTiming.refresh_hz;
        }
        {
            A740_DP_TIMING t;
            DpGetPreferredTiming(&t);
            if (t.refresh_hz >= 24u && t.refresh_hz <= 360u) {
                return t.refresh_hz;
            }
        }
        return 60u;
    }
    return DispGetTargetHz();
}

D3DDDI_ROTATION DispGetSourceRotation(UINT SrcId)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    if (t0 >= 0 && (LONG)SrcId == t0) {
        ULONG norm = a740_rot_normalize((ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0));
        if (norm >= 1u && norm <= 4u) {
            return (D3DDDI_ROTATION)norm;
        }
    }
    return D3DDDI_ROTATION_IDENTITY;
}

NTSTATUS DispSetVisibility(const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    static LONG s_LastVis0 = -1;
    static LONG s_LastVis1 = -1;
    BOOLEAN forTgt0, forTgt1;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    if (forTgt1) {
        LONG v = A->Visible ? 1 : 0;
        if (InterlockedExchange(&s_LastVis1, v) != v) {
            LogPrint("disp: SetVidPnSourceVisibility(tgt1) src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
        }
        InterlockedExchange(&g_DpVisible, v);
        if (!A->Visible) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                if (g_DpActive && DispDpWaitCloneFlipLatch() &&
                    DispDpEnsureCloneBack(g_DpCommitTiming.h_active, g_DpCommitTiming.v_active)) {
                    ULONG slot = 1u - g_DpCloneFrontIdx;
                    if (slot) RtlZeroMemory(g_DpCloneBackVa, g_DpCloneBackBytes);
                    else RtlZeroMemory(g_DpStagingVa, g_DpStagingBytes);
                    KeMemoryBarrier();
                    (void)DispDpFlipStaging(slot, g_DpCommitTiming.h_active, (PHYSICAL_ADDRESS){ 0 }, 0u);
                    g_DpCloneSlotValid[slot] = FALSE;
                    g_ShadowDirty = TRUE;
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        } else {
            DispExitLowPower();
            if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
                InterlockedExchange(&g_DpScanPending, 1);
                DispKickScanout();
            }
        }
    }
    if (forTgt0) {
        LONG v = A->Visible ? 1 : 0;
        InterlockedExchange(&g_Tgt0Visible, v);
        if (InterlockedExchange(&s_LastVis0, v) != v) {
            LogPrint("disp: SetVidPnSourceVisibility(tgt0) src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
        }
        if (!A->Visible) {
            /* Do NOT power off KTZ8866 physical backlight or copy 24 MB from WC memory here:
             * DWM/dxgkrnl toggles SetVidPnSourceVisibility(0->1) repeatedly on ESC / fullscreen
             * transitions / UAC with no refresh-rate change! True panel power-off is handled by
             * DispCommitVidPn (!hasTgt0 / PathPoweredOff), DispSetPowerState, and ConsoleDisplayCb,
             * while DFPS freeze-frame snapshot is taken strictly in DispCommitVidPn when g_HwPanelHz != hz. */
            InterlockedExchange(&g_DisplayBlank, 1);
            DispInvalidateQseed();
            g_ShadowDirty = TRUE;
        } else {
#ifdef ADRENO_TARGET_UKE
            if (g_Panel.Off) return STATUS_SUCCESS;
#endif
            DispExitLowPower();
            LONG wasBlank = InterlockedExchange(&g_DisplayBlank, 0);
            g_ShadowDirty = TRUE;
            if (InterlockedCompareExchange(&g_FreezeInFb, 0, 0) == 0) {
                DispKickScanout();
            }
#ifdef ADRENO_TARGET_UKE
            if (wasBlank && !g_UkeSystemPowerDown && g_Tgt0SrcId >= 0 &&
                g_UkeAppliedPct <= 0 && g_BrightThread != NULL) {
                InterlockedExchange(&g_UkeTargetPct, InterlockedCompareExchange(&g_BrightnessPct, 0, 0));
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
#else
            if (InterlockedCompareExchange(&g_AppliedDbv, 0, 0) <= 0 &&
                InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) >= 0) {
                DispRestoreDbv((BOOLEAN)(wasBlank != 0));
            }
#endif
            /* Re-publish panelOn=1 so NovatekTouch leaves Suppressed mode after transient vis=0->CommitVidPn->vis=1 switches. */
            DispPublishPanelState(FALSE);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispApplyGammaRamp(const D3DKMDT_GAMMA_RAMP *Ramp, BOOLEAN Kick)
{
    static ULONG grLog = 0;
    NTSTATUS st = STATUS_SUCCESS;
    BOOLEAN prevActive = FALSE;
    BOOLEAN active = FALSE;
    ULONG r255 = 0xFFu, g255 = 0xFFu, b255 = 0xFFu;

    if (!g_ScanLockInit) {
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    prevActive = g_LutActive;
    if (Ramp == NULL || Ramp->Type == D3DDDI_GAMMARAMP_DEFAULT || Ramp->Type == D3DDDI_GAMMARAMP_UNINITIALIZED) {
        g_LutActive = FALSE;
        if (prevActive) {
            g_ShadowDirty = TRUE;
        }
    } else if (Ramp->Type == D3DDDI_GAMMARAMP_RGB256x3x16) {
        const D3DDDI_GAMMA_RAMP_RGB256x3x16 *tbl = Ramp->Data.pRgb256x3x16;
        if (tbl == NULL || Ramp->DataSize < sizeof(*tbl)) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG i;
            BOOLEAN isIdentity = TRUE;
            for (i = 0; i < 256u; i++) {
                ULONG r8 = (ULONG)(tbl->Red[i] >> 8);
                ULONG g8 = (ULONG)(tbl->Green[i] >> 8);
                ULONG b8 = (ULONG)(tbl->Blue[i] >> 8);
                g_LutR[i] = r8 << 16;
                g_LutG[i] = g8 << 8;
                g_LutB[i] = b8;
                if (r8 != i || g8 != i || b8 != i) {
                    isIdentity = FALSE;
                }
            }
            g_LutActive = !isIdentity;
            g_ShadowDirty = TRUE;
        }
    } else {
        st = STATUS_NOT_SUPPORTED;
    }
    active = g_LutActive;
    if (NT_SUCCESS(st) && (active || prevActive)) InterlockedExchange(&g_MpoLastCommittedSeq, 0);
    if (active) {
        r255 = g_LutR[255] >> 16;
        g255 = g_LutG[255] >> 8;
        b255 = g_LutB[255];
    }
    KeReleaseMutex(&g_ScanLock, FALSE);

    if (NT_SUCCESS(st) && ((active != prevActive) || grLog < 8u) && grLog < 64u) {
        grLog++;
        LogPrint("disp: GammaRamp type=%u active=%u r255=0x%02x g255=0x%02x b255=0x%02x\n",
                 Ramp ? (ULONG)Ramp->Type : 0u, active ? 1u : 0u,
                 r255, g255, b255);
    }
    if (NT_SUCCESS(st) && Kick && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

NTSTATUS DispUpdateActiveVidPnPresentPath(const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *A)
{
    NTSTATUS st = STATUS_SUCCESS;
    ULONG rawRot;
    BOOLEAN rotChanged = FALSE;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnPresentPathInfo.VidPnTargetId != 0u) {
        return STATUS_SUCCESS;
    }
    rawRot = (ULONG)A->VidPnPresentPathInfo.ContentTransformation.Rotation;
    if (a740_rot_is_pinned(rawRot)) {
        ULONG normRot = a740_rot_normalize(rawRot);
        LONG prev = InterlockedExchange(&g_ActiveRotation, (LONG)normRot);
        if ((ULONG)prev != normRot) {
            rotChanged = TRUE;
            DispInvalidateQseed();
            LogPrint("disp: UpdateActiveVidPnPresentPath rotation %ld -> %u (raw=%u)\n",
                     prev, normRot, rawRot);
            if (g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        }
    }
    if (A->VidPnPresentPathInfo.GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
        st = DispApplyGammaRamp(&A->VidPnPresentPathInfo.GammaRamp, !rotChanged);
    }
    if (rotChanged && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

static VOID DispInspectVidPnTopology(PDXGKRNL_INTERFACE Dxgk, D3DKMDT_HVIDPN VidPn,
                                     BOOLEAN *HasTarget0, LONG *Target0SrcId, UINT *Target0Hz, UINT *Target0Rot,
                                     BOOLEAN *HasTarget1, LONG *Target1SrcId, A740_DP_TIMING *Target1Timing,
                                     UINT SrcW[2], UINT SrcH[2])
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;

    *HasTarget0 = FALSE;
    *Target0SrcId = -1;
    *Target0Hz = 120u;
    if (Target0Rot != NULL) {
        *Target0Rot = A740_ROT_UNINITIALIZED;
    }
    *HasTarget1 = FALSE;
    *Target1SrcId = -1;
    SrcW[0] = 0u; SrcH[0] = 0u;
    SrcW[1] = 0u; SrcH[1] = 0u;
    DpGetPreferredTiming(Target1Timing);

    if (Dxgk == NULL || Dxgk->DxgkCbQueryVidPnInterface == NULL || VidPn == NULL) {
        return;
    }
    if (!NT_SUCCESS(Dxgk->DxgkCbQueryVidPnInterface(VidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf)) || vidpnIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(vidpnIf->pfnGetTopology(VidPn, &topo, &topoIf)) || topoIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(topoIf->pfnAcquireFirstPathInfo(topo, &path)) || path == NULL) {
        return;
    }

    while (path != NULL) {
        D3DKMDT_HVIDPNTARGETMODESET tset = NULL;
        const DXGK_VIDPNTARGETMODESET_INTERFACE *tsetIf = NULL;
        const D3DKMDT_VIDPN_TARGET_MODE *tmode = NULL;

        if (path->VidPnSourceId < 2u && SrcW[path->VidPnSourceId] == 0u) {
            D3DKMDT_HVIDPNSOURCEMODESET sset = NULL;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *ssetIf = NULL;
            const D3DKMDT_VIDPN_SOURCE_MODE *smode = NULL;
            if (NT_SUCCESS(vidpnIf->pfnAcquireSourceModeSet(VidPn, path->VidPnSourceId, &sset, &ssetIf)) && ssetIf != NULL) {
                if (NT_SUCCESS(ssetIf->pfnAcquirePinnedModeInfo(sset, &smode)) && smode != NULL) {
                    if (smode->Type == D3DKMDT_RMT_GRAPHICS) {
                        SrcW[path->VidPnSourceId] = smode->Format.Graphics.PrimSurfSize.cx;
                        SrcH[path->VidPnSourceId] = smode->Format.Graphics.PrimSurfSize.cy;
                    }
                    ssetIf->pfnReleaseModeInfo(sset, smode);
                }
                vidpnIf->pfnReleaseSourceModeSet(VidPn, sset);
            }
        }

        if (path->VidPnTargetId == 0u) {
            *HasTarget0 = TRUE;
            *Target0SrcId = (LONG)path->VidPnSourceId;
            if (Target0Rot != NULL && a740_rot_is_pinned((ULONG)path->ContentTransformation.Rotation)) {
                *Target0Rot = a740_rot_normalize((ULONG)path->ContentTransformation.Rotation);
            }
            if (path->GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
                (VOID)DispApplyGammaRamp(&path->GammaRamp, FALSE);
            }
            if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, 0u, &tset, &tsetIf)) && tsetIf != NULL) {
                if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
                    UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
                    UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
                    *Target0Hz = den ? (num / den) : 120u;
                    tsetIf->pfnReleaseModeInfo(tset, tmode);
                }
                vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
            }
        } else if (path->VidPnTargetId == 1u) {
            *HasTarget1 = TRUE;
            *Target1SrcId = (LONG)path->VidPnSourceId;
            if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, 1u, &tset, &tsetIf)) && tsetIf != NULL) {
                if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
                    UINT aw = tmode->VideoSignalInfo.ActiveSize.cx;
                    UINT ah = tmode->VideoSignalInfo.ActiveSize.cy;
                    UINT tw = tmode->VideoSignalInfo.TotalSize.cx;
                    UINT th = tmode->VideoSignalInfo.TotalSize.cy;
                    UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
                    UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
                    UINT hz = den ? ((num + den / 2u) / den) : 60u;
                    if (aw > 0u && ah > 0u) {
                        A740_DP_TIMING modes[A740_DP_MAX_MODES];
                        ULONG mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
                        BOOLEAN matched = FALSE;
                        for (ULONG mi = 0u; mi < mCnt; mi++) {
                            if (modes[mi].h_active == aw && modes[mi].v_active == ah &&
                                modes[mi].refresh_hz == hz) {
                                *Target1Timing = modes[mi];
                                matched = TRUE;
                                break;
                            }
                        }
                        if (!matched &&
                            (aw != Target1Timing->h_active || ah != Target1Timing->v_active ||
                             hz != Target1Timing->refresh_hz)) {
                            UINT hblank = (tw > aw) ? (tw - aw) : 160u;
                            UINT vblank = (th > ah) ? (th - ah) : 45u;
                            UINT pclk = (UINT)(((ULONGLONG)(aw + hblank) *
                                                (ULONGLONG)(ah + vblank) *
                                                (ULONGLONG)(hz ? hz : 60u)) / 1000ULL);
                            if (pclk <= A740_DP_MAX_PIXEL_CLK_KHZ) {
                                Target1Timing->h_active = aw;
                                Target1Timing->h_blank = hblank;
                                Target1Timing->h_front_porch = hblank / 4u;
                                Target1Timing->h_sync_width = hblank / 4u;
                                Target1Timing->v_active = ah;
                                Target1Timing->v_blank = vblank;
                                Target1Timing->v_front_porch = (vblank > 8u) ? 4u : 1u;
                                Target1Timing->v_sync_width = (vblank > 8u) ? 5u : 2u;
                                Target1Timing->refresh_hz = hz ? hz : 60u;
                                Target1Timing->pixel_clk_khz = pclk;
                            }
                        }
                    }
                    tsetIf->pfnReleaseModeInfo(tset, tmode);
                }
                vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
            }
        }

        nextPath = NULL;
        NTSTATUS st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || !NT_SUCCESS(st)) {
            break;
        }
        path = nextPath;
    }
}

#ifndef ADRENO_TARGET_UKE
static VOID DispDsiResetCmdFifo(volatile UCHAR *Dsi)
{
    MmioW32(Dsi, DSI6G_TPG_CTRL, 0u);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 1u);
    KeStallExecutionProcessor(2u);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 0u);
}

static VOID DispWaitActiveLine(ULONG MinLine, ULONG MaxLine)
{
    if (g_MdpVa == NULL || !g_IntfTimingValid) return;
    for (ULONG w = 0u; w < 4000u; w++) {
        ULONG line = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (line >= MinLine && line < MaxLine) break;
        KeStallExecutionProcessor(5u);
    }
}

/*
 * Send a batched HS-mode MIPI DCS packet sequence to Dual-DSI NT36532E via SM8550 DSI 6G v2.7.0
 * pure-MMIO TPG Command FIFO (matching Xiaomi SM8550 dsi_ctrl_hw_cmn_kickoff_fifo_command — zero SMMU/DMA).
 */
static BOOLEAN DispDsiSendBroadcastHsDcs(volatile UCHAR *Dsi0, volatile UCHAR *Dsi1,
                                         const ULONG *Pkt, ULONG DwordCount, ULONG SchedLine)
{
    volatile UCHAR *ctrls[2] = { Dsi1, Dsi0 }; /* slave first, master second */
    ULONG origInt0, origInt1, origTrig0, origTrig1;
    ULONG byteLen = DwordCount * 4u;
    BOOLEAN done = FALSE;

    origTrig0 = MmioR32(Dsi0, DSI6G_TRIG_CTRL);
    origTrig1 = MmioR32(Dsi1, DSI6G_TRIG_CTRL);
    origInt0  = MmioR32(Dsi0, DSI6G_INT_CTRL);
    origInt1  = MmioR32(Dsi1, DSI6G_INT_CTRL);

    /* Ensure SW DMA trigger (DMA_TRIGGER = 4) and clear stale CMD_DMA_DONE (bit 0) */
    MmioW32(Dsi0, DSI6G_TRIG_CTRL, (origTrig0 & ~7u) | 4u);
    MmioW32(Dsi1, DSI6G_TRIG_CTRL, (origTrig1 & ~7u) | 4u);
    MmioW32(Dsi0, DSI6G_INT_CTRL, (origInt0 & ~0x01110101u) | 1u);
    MmioW32(Dsi1, DSI6G_INT_CTRL, (origInt1 & ~0x01110101u) | 1u);

    /* Schedule HS DCS burst cleanly on VFP line 1 (vsw+vbp+vact+1 = 2173), matching SM8550 dsi_ctrl_hw_22_schedule_dma_cmd */
    for (ULONG c = 0u; c < 2u; c++) {
        volatile UCHAR *d = ctrls[c];
        BOOLEAN isMaster = (d == Dsi0);
        DispDsiResetCmdFifo(d);
        MmioW32(d, DSI6G_DMA_SCHEDULE_CTRL2, 0u);
        MmioW32(d, DSI6G_DMA_SCHEDULE_CTRL, (1u << 28) | (SchedLine & 0xFFFFu));
        /* CMD_DMA_TPG_EN (bit1) | TPG_DMA_FIFO_MODE (bit2) | CMD_DMA_PATTERN_SEL=3 (bits 17:16) */
        MmioW32(d, DSI6G_TPG_CTRL, (1u << 1) | (1u << 2) | (3u << 16));
        for (ULONG k = 0u; k < DwordCount; k++) {
            MmioW32(d, DSI6G_TPG_CMD_DMA_INIT_VAL, Pkt[k]);
        }
        if ((DwordCount & 1u) != 0u) {
            MmioW32(d, DSI6G_TPG_CMD_DMA_INIT_VAL, 0u);
        }
        ULONG dma = MmioR32(d, DSI6G_CMD_DMA_CTRL);
        dma |= (1u << 31);  /* BROADCAST_EN */
        if (isMaster) dma |= (1u << 30); else dma &= ~(1u << 30); /* IS_MASTER */
        dma &= ~(1u << 29); /* WC_SEL = 0 */
        dma |= (1u << 28);  /* EMBEDDED_MODE */
        dma &= ~(1u << 26); /* LOW_POWER = 0 -> HS mode */
        dma &= ~(1u << 24); /* PACKET_TYPE = 0 */
        MmioW32(d, DSI6G_CMD_DMA_CTRL, dma);
        MmioW32(d, DSI6G_DMA_CMD_LENGTH, byteLen);
    }

    /* Dual-DSI broadcast trigger order (Xiaomi SM8550 dsi_display_broadcast_cmd): slave (DSI1) first, then master (DSI0) */
    MmioW32(Dsi1, DSI6G_CMD_DMA_SW_TRIGGER, 1u);
    MmioW32(Dsi0, DSI6G_CMD_DMA_SW_TRIGGER, 1u);

    for (ULONG poll = 0u; poll < 5000u; poll++) {
        ULONG ic0 = MmioR32(Dsi0, DSI6G_INT_CTRL);
        ULONG ic1 = MmioR32(Dsi1, DSI6G_INT_CTRL);
        ULONG st0 = MmioR32(Dsi0, DSI6G_STATUS);
        ULONG st1 = MmioR32(Dsi1, DSI6G_STATUS);
        if ((ic0 & 1u) != 0u && (ic1 & 1u) != 0u && (st0 & 2u) == 0u && (st1 & 2u) == 0u) {
            done = TRUE;
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    LogPrint("disp: DSI_DCS done=%u len=%u sched=%u line=%u st=(0x%x,0x%x) int=(0x%x,0x%x) tpgFifo=(0x%x,0x%x)\n",
             done ? 1u : 0u, byteLen, SchedLine,
             MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG),
             MmioR32(Dsi0, DSI6G_STATUS), MmioR32(Dsi1, DSI6G_STATUS),
             MmioR32(Dsi0, DSI6G_INT_CTRL), MmioR32(Dsi1, DSI6G_INT_CTRL),
             MmioR32(Dsi0, DSI6G_TPG_DMA_FIFO_STATUS), MmioR32(Dsi1, DSI6G_TPG_DMA_FIFO_STATUS));

    MmioW32(Dsi0, DSI6G_DMA_SCHEDULE_CTRL, 0u);
    MmioW32(Dsi1, DSI6G_DMA_SCHEDULE_CTRL, 0u);
    MmioW32(Dsi0, DSI6G_INT_CTRL, (origInt0 & ~0x01110101u) | 1u);
    MmioW32(Dsi1, DSI6G_INT_CTRL, (origInt1 & ~0x01110101u) | 1u);
    DispDsiResetCmdFifo(Dsi0);
    DispDsiResetCmdFifo(Dsi1);
    return done;
}

#endif

/*
 * Seamless hardware 60Hz / 120Hz / 144Hz DFPS switching for Xiaomi Pad 6S Pro (N81A_PANEL_PA, NT36532E Dual-DSI 3:1 DSC).
 * Exact sequence matching Xiaomi SM8550 sde_encoder.c (N81A_PANEL_PA) + dtbo.img (identical ~198.4 MHz PLL):
 *   1. Wait for ACTIVE scanout region (line 150..1500) so double-buffered timing + VFP DCS land on the SAME VSync edge.
 *   2. When leaving 60 Hz for 144 Hz, send PEN_CLEAR (FF 10, FB 01, B2 80) and wait one frame, matching N81A_PANEL_PA.
 *   3. Program DSI0/DSI1 double-buffered timing (TIMING_DB_MODE=1, VID_TOTAL, TIMING_FLUSH=1)
 *      + DPU9 INTF1/INTF2 timing + two-level CTL flush (CTL_INTF_FLUSH + CTL_FLUSH bit 31).
 *   4. Immediately schedule HS-mode MIPI DCS timing-switch command on VFP line 1 (line 2173) via Dual-DSI broadcast.
 *   - 144 Hz: HFP=71  -> htotal=627, vtotal=2198 (VFP=26),   HS DCS: FF 10, B2 00, B3 00
 *   - 120 Hz: HFP=196 -> htotal=752, vtotal=2198 (VFP=26),   HS DCS: FF 10, B2 91, B3 40
 *   -  60 Hz: HFP=196 -> htotal=752, vtotal=4396 (VFP=2224), HS DCS: FF 10, B2 91, B3 40
 */
static BOOLEAN DispHwSetRefreshHz(UINT Hz)
{
#ifndef ADRENO_TARGET_UKE
    /* Official Xiaomi sheng dtbo.img qcom,mdss-dsi-timing-switch-video-command (dsi_hs_mode):
     * MSM embedded packet format: [WC_LSB, WC_MSB, DT=0x39, flags(0x40=LONG, 0xC0=LAST|LONG)], [cmd, val, 0xFF, 0xFF] */
    static const ULONG kCmd144[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF00B2u,
        0xC0390002u, 0xFFFF00B3u
    };
    static const ULONG kCmd120[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF91B2u,
        0xC0390002u, 0xFFFF40B3u
    };
    static const ULONG kCmdPenClear[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF01FBu,
        0xC0390002u, 0xFFFF80B2u
    };
#endif
    static const ULONG kIntfOff[2] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET };
#ifdef ADRENO_TARGET_UKE
    ULONG newVtotal = (Hz == 60u) ? 4620u : 2310u;
    ULONG activeCnt = 0u;
    ULONG periods[2] = {0u, 0u};
    ULONG fetches[2] = {0u, 0u};
    ULONG liveVtotal = 0u;

    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE) ||
        (Hz != 60u && Hz != 120u)) {
        return FALSE;
    }

    /* Validate both timing engines before writing either half. */
    for (ULONG i = 0u; i < RTL_NUMBER_OF(kIntfOff); i++) {
        ULONG base = kIntfOff[i];
        ULONG en = MmioR32(g_MdpVa, base + DPU_INTF_TIMING_EN);
        if ((en & 1u) == 0u) continue;
        ULONG hline = MmioR32(g_MdpVa, base + DPU_INTF_HSYNC_CTL);
        ULONG htotal = (hline >> 16) & 0xFFFFu;
        ULONG vper = MmioR32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0);
        if (htotal < 500u || htotal > 8000u) return FALSE;
        ULONG curVtotal = vper / htotal;
        BOOLEAN at120 = curVtotal >= 2200u && curVtotal <= 2420u;
        BOOLEAN at60 = curVtotal >= 4450u && curVtotal <= 4780u;
        if (!at120 && !at60) return FALSE;
        if (liveVtotal == 0u) liveVtotal = curVtotal;
        if ((Hz == 120u && at120) || (Hz == 60u && at60)) continue;
        periods[i] = newVtotal * htotal;
        if (MmioR32(g_MdpVa, base + DPU9_INTF_CONFIG) & (1u << 31)) {
            ULONG fetch = MmioR32(g_MdpVa, base + DPU_INTF_PROG_FETCH_START);
            fetches[i] = a740_dpu_retime_fetch(fetch, vper, periods[i]);
            if (fetches[i] == 0u) return FALSE;
        }
        activeCnt++;
    }

    if (!liveVtotal) return FALSE;
    if (!activeCnt) {
        g_IntfVtotal = liveVtotal;
        return TRUE;
    }
    for (ULONG i = 0u; i < RTL_NUMBER_OF(kIntfOff); ++i) {
        if (!periods[i]) continue;
        MmioW32(g_MdpVa, kIntfOff[i] + DPU_INTF_VSYNC_PERIOD_F0, periods[i]);
        if (fetches[i]) MmioW32(g_MdpVa, kIntfOff[i] + DPU_INTF_PROG_FETCH_START, fetches[i]);
    }
    ULONG intfAct = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE);
    if (intfAct == 0u) intfAct = (1u << 1) | (1u << 2);
    g_IntfVtotal = newVtotal;
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_FLUSH, intfAct);
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, (1u << 31));
    DispInvalidateQseed();
    LogPrint("disp: Uke HW DFPS switch -> %u Hz (vtotal=%u intf=%u fetch=%u/%u ctl=0x%x)\n",
             Hz, newVtotal, activeCnt, fetches[0], fetches[1], g_ActiveCtlOff);
    return TRUE;
#else
    ULONG newHtotal = (Hz == 144u) ? 627u : 752u;
    ULONG newVtotal = (Hz == 60u) ? 4396u : 2198u;
    ULONG activeCnt = 0u;
    PHYSICAL_ADDRESS dpa0, dpa1;
    volatile UCHAR *dsi0 = NULL, *dsi1 = NULL;
    BOOLEAN ok = FALSE;

    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE) ||
        (Hz != 60u && Hz != 120u && Hz != 144u)) {
        return FALSE;
    }

    dpa0.QuadPart = (LONGLONG)PA_DSI0_BASE;
    dpa1.QuadPart = (LONGLONG)PA_DSI1_BASE;
    dsi0 = (volatile UCHAR *)MmMapIoSpaceEx(dpa0, SZ_DSI_CTRL, PAGE_READWRITE | PAGE_NOCACHE);
    dsi1 = (volatile UCHAR *)MmMapIoSpaceEx(dpa1, SZ_DSI_CTRL, PAGE_READWRITE | PAGE_NOCACHE);

    /* Safety pre-check: refuse 144 Hz if DSI CMD engine is busy so we never desync DDIC vs DPU */
    if (Hz == 144u && (dsi0 == NULL || dsi1 == NULL ||
                       (MmioR32(dsi0, DSI6G_STATUS) & 3u) != 0u ||
                       (MmioR32(dsi1, DSI6G_STATUS) & 3u) != 0u)) {
        LogPrint("disp: ABORT 144Hz: DSI CMD engine busy st=(0x%x,0x%x)\n",
                 dsi0 ? MmioR32(dsi0, DSI6G_STATUS) : 0xDEADu,
                 dsi1 ? MmioR32(dsi1, DSI6G_STATUS) : 0xDEADu);
        if (dsi0 != NULL) MmUnmapIoSpace((PVOID)dsi0, SZ_DSI_CTRL);
        if (dsi1 != NULL) MmUnmapIoSpace((PVOID)dsi1, SZ_DSI_CTRL);
        return FALSE;
    }

    /* Step 1: Wait for ACTIVE scanout window (Xiaomi sde_encoder_vid_wait_for_active) */
    DispWaitActiveLine(150u, 1500u);

    /* Xiaomi N81A_PANEL_PA guard: send PEN_CLEAR before leaving 60 Hz for non-120 Hz (e.g. 60 -> 144 Hz) */
    if (g_HwPanelHz == 60u && Hz == 144u && dsi0 != NULL && dsi1 != NULL) {
        (void)DispDsiSendBroadcastHsDcs(dsi0, dsi1, kCmdPenClear, 6u, 2173u);
        DispWaitActiveLine(150u, 1500u);
    }

    /* Step 2: Arm double-buffered DSI0/DSI1 + DPU9 INTF1/INTF2 timing update for the upcoming VSync */
    if (dsi0 != NULL && dsi1 != NULL) {
        ULONG vidTotal = ((newVtotal - 1u) << 16) | (newHtotal - 1u);
        MmioW32(dsi0, DSI6G_TIMING_DB_MODE, 1u);
        MmioW32(dsi0, DSI6G_VID_TOTAL, vidTotal);
        MmioW32(dsi0, DSI6G_TIMING_FLUSH, 1u);

        MmioW32(dsi1, DSI6G_TIMING_DB_MODE, 1u);
        MmioW32(dsi1, DSI6G_VID_TOTAL, vidTotal);
        MmioW32(dsi1, DSI6G_TIMING_FLUSH, 1u);
    }

    for (ULONG i = 0u; i < 2u; i++) {
        ULONG base = kIntfOff[i];
        ULONG en = MmioR32(g_MdpVa, base + DPU_INTF_TIMING_EN);
        if ((en & 1u) == 0u) continue;
        ULONG hline = MmioR32(g_MdpVa, base + DPU_INTF_HSYNC_CTL);
        ULONG htotal = (hline >> 16) & 0xFFFFu;
        ULONG vper = MmioR32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0);
        if (htotal < 500u || htotal > 8000u) continue;
        ULONG curVtotal = vper / htotal;
        if ((curVtotal >= 2100u && curVtotal <= 2300u) || (curVtotal >= 4250u && curVtotal <= 4550u)) {
            ULONG hpw = hline & 0xFFFFu;
            /* Keep programmable fetch at (vtotal - 25) lines (~95 us before VSync at both 60 & 120 Hz).
             * Hardcoding 2173 at 60 Hz (vtotal=4396) latched CTL_FLUSH 8.43 ms early (mid-frame!),
             * halving DWM's 16.67 ms budget and causing 30 FPS judder during 60 Hz touch scrolling. */
            ULONG progFetchLine = (newVtotal > 2198u) ? (newVtotal - 25u) : 2173u;
            MmioW32(g_MdpVa, base + DPU_INTF_HSYNC_CTL, (newHtotal << 16) | hpw);
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0, newVtotal * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PULSE_W_F0, 2u * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_DISPLAY_V_START_F0, 140u * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_DISPLAY_V_END_F0, (2172u * newHtotal) - 1u);
            MmioW32(g_MdpVa, base + DPU_INTF_PROG_FETCH_START, (progFetchLine * newHtotal) + 1u);
            activeCnt++;
        }
    }

    if (activeCnt > 0u) {
        ULONG intfAct = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE);
        if (intfAct == 0u) intfAct = (1u << 1) | (1u << 2);
        g_IntfVtotal = newVtotal;
        /* SM8550 DPU 9.0 two-level CTL flush: CTL_INTF_FLUSH (0x110) then CTL_FLUSH bit 31 */
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_FLUSH, intfAct);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, (1u << 31));
        ok = TRUE;
    }

    /* Step 3: Immediately send HS-mode MIPI DCS timing-switch command scheduled on VFP line 1 (2173)
     * so NT36532E DDIC latches B2/B3 on the EXACT same VSync edge as DPU9 + DSI0/DSI1. */
    if (dsi0 != NULL && dsi1 != NULL) {
        const ULONG *pkt = (Hz == 144u) ? kCmd144 : kCmd120;
        (void)DispDsiSendBroadcastHsDcs(dsi0, dsi1, pkt, 6u, 2173u);
        /* Wait for Frame 1 VSync wrap (line < 150) so double-buffered DSI timing latches before clearing DB_MODE */
        DispWaitActiveLine(1u, 150u);
        MmioW32(dsi0, DSI6G_TIMING_DB_MODE, 0u);
        MmioW32(dsi1, DSI6G_TIMING_DB_MODE, 0u);
        /* Wait one full settled frame at the new timing so NT36532E DDIC TCON/gate driver finishes
         * locking onto the new HFP/VFP cleanly before resuming live flips. */
        DispWaitActiveLine(500u, 1500u);
        DispWaitActiveLine(1u, 150u);
    }

    if (ok) {
        ULONG rdHtot = (MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL) >> 16) & 0xFFFFu;
        ULONG rdDsiTot = (dsi0 != NULL) ? MmioR32(dsi0, DSI6G_VID_TOTAL) : 0u;
        ULONG fifo0 = (dsi0 != NULL) ? MmioR32(dsi0, DSI6G_FIFO_STATUS) : 0u;
        ULONG fifo1 = (dsi1 != NULL) ? MmioR32(dsi1, DSI6G_FIFO_STATUS) : 0u;
        DispInvalidateQseed();
        LogPrint("disp: HW DFPS switch -> %u Hz (htotal=%u vtotal=%u dsiTot=0x%x fifo=0x%x/0x%x intf=%u ctl=0x%x)\n",
                 Hz, rdHtot, newVtotal, rdDsiTot, fifo0, fifo1, activeCnt, g_ActiveCtlOff);
    }

    if (dsi0 != NULL) MmUnmapIoSpace((PVOID)dsi0, SZ_DSI_CTRL);
    if (dsi1 != NULL) MmUnmapIoSpace((PVOID)dsi1, SZ_DSI_CTRL);
    return ok;
#endif
}

NTSTATUS DispCommitVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_COMMITVIDPN *A)
{
    BOOLEAN hasTgt0 = FALSE, hasTgt1 = FALSE;
    LONG tgt0Src = -1, tgt1Src = -1;
    UINT hz = 120u;
    UINT tgt0Rot = A740_ROT_UNINITIALIZED;
    UINT srcW[2] = { 0u, 0u };
    UINT srcH[2] = { 0u, 0u };
    A740_DP_TIMING dpTiming;
    RtlZeroMemory(&dpTiming, sizeof(dpTiming));

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    DispInspectVidPnTopology(Dxgk, A->hFunctionalVidPn,
                             &hasTgt0, &tgt0Src, &hz, &tgt0Rot,
                             &hasTgt1, &tgt1Src, &dpTiming,
                             srcW, srcH);
#ifdef ADRENO_TARGET_UKE
    if (!g_DispStarted || KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    KeWaitForSingleObject(&g_Panel.PowerLock, Executive, KernelMode, FALSE, NULL);
    UKE_DISPLAY_REQUEST next = g_Panel.Request;
    BOOLEAN all = A->AffectedVidPnSourceId == D3DDDI_ID_ALL;
    if (!hasTgt0) next.PathOff = TRUE;
    else if (all || (LONG)A->AffectedVidPnSourceId == tgt0Src || g_Tgt0SrcId < 0)
        next.PathOff = A->Flags.PathPoweredOff != 0;
    next.DpRouted = hasTgt1;
    if (!hasTgt1) next.DpPathOff = FALSE;
    else if (all || (LONG)A->AffectedVidPnSourceId == tgt1Src || g_Tgt1SrcId < 0)
        next.DpPathOff = A->Flags.PathPoweredOff != 0;
    NTSTATUS power = UkeTransitionLocked(next);
    if (!NT_SUCCESS(power)) {
        KeReleaseMutex(&g_Panel.PowerLock, FALSE);
        return power;
    }
    BOOLEAN panelActive = hasTgt0 && !g_Panel.Off;
    if (panelActive && g_Tgt0Visible) {
        InterlockedExchange(&g_DisplayBlank, 0);
        if (g_UkeAppliedPct < 0 && g_BrightThread) {
            InterlockedExchange(&g_UkeTargetPct, InterlockedCompareExchange(&g_BrightnessPct, 0, 0));
            KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
        }
    }
    BOOLEAN dpActive = hasTgt1 && !g_DpNeedResumeResync;
#else
    BOOLEAN panelActive = hasTgt0;
    BOOLEAN dpActive = hasTgt1 && !A->Flags.PathPoweredOff;
#endif
    if (hasTgt0 && a740_rot_is_pinned(tgt0Rot)) {
        LONG prevRot = InterlockedExchange(&g_ActiveRotation, (LONG)tgt0Rot);
        if ((UINT)prevRot != tgt0Rot) {
            DispInvalidateQseed();
            LogPrint("disp: CommitVidPn rotation %ld -> %u\n", prevRot, tgt0Rot);
        }
    }
    /* Update live topology mapping (supports PC-only, Second-only, Extend, and Clone!) */
    InterlockedExchange(&g_PostCommitDiag, 10);
    LONG prevTgt0Src = InterlockedExchange(&g_Tgt0SrcId, hasTgt0 ? tgt0Src : -1);
    LONG prevTgt1Src = InterlockedExchange(&g_Tgt1SrcId, hasTgt1 ? tgt1Src : -1);
    if (prevTgt0Src != (hasTgt0 ? tgt0Src : -1) || prevTgt1Src != (hasTgt1 ? tgt1Src : -1)) {
        KIRQL vsIrql;
        KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
        DispVsyncRecomputeLocked(TRUE);
        KeReleaseSpinLock(&g_VsyncLock, vsIrql);
    }
    if (srcW[0] > 0u && srcH[0] > 0u) {
        InterlockedExchange(&g_SrcWidth[0], (LONG)srcW[0]);
        InterlockedExchange(&g_SrcHeight[0], (LONG)srcH[0]);
    }
    if (srcW[1] > 0u && srcH[1] > 0u) {
        InterlockedExchange(&g_SrcWidth[1], (LONG)srcW[1]);
        InterlockedExchange(&g_SrcHeight[1], (LONG)srcH[1]);
    }

    LogPrint("disp: CommitVidPn src=%u prim=%p pwr=(%u,%u) tgt0=%u(src=%ld hz=%u rot=%u) tgt1=%u(src=%ld %ux%u@%u) src0=%ux%u src1=%ux%u\n",
             A->AffectedVidPnSourceId, A->hPrimaryAllocation,
             A->Flags.PathPowerTransition, A->Flags.PathPoweredOff,
             hasTgt0 ? 1u : 0u, tgt0Src, hz, tgt0Rot,
             hasTgt1 ? 1u : 0u, tgt1Src, dpTiming.h_active, dpTiming.v_active, dpTiming.refresh_hz,
             srcW[0], srcH[0], srcW[1], srcH[1]);

    if (panelActive && (hz == 60u || hz == 120u || hz == 144u)) {
        BOOLEAN hzOk = TRUE;
        if (g_HwPanelHz != hz) {
            /* Snapshot live desktop into g_FbVa ONLY on actual DFPS refresh-rate switches
             * so 120<->144Hz mode switches stay zero-flash without stalling ESC/fullscreen vis=0! */
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                if (g_CpuStage.Address != 0u && g_CpuStage.Va != NULL && g_LastDirectPa == (ULONGLONG)g_CpuStage.Address) {
                    if (DispWaitPanelFlushPassive(g_ActiveFlushMask)) {
                        RtlCopyMemory(g_FbVa, g_CpuStage.Va, g_FbBytes);
                        KeMemoryBarrier();
                    }
                    DispRevertToSplashFb();
                } else if (g_LastDirectPa != 0ULL) {
                    A740_PANEL_FLIP flip;
                    A740_ALLOCATION *al = DispSnapshotPanelFlip(&flip) ? flip.Alloc : NULL;
                    if (al != NULL && InterlockedCompareExchange(&g_FreezeInFb, 0, 0) == 0) {
                        ULONG producer = MsmPresentFence(al);
                        if ((!producer || HwWaitFenceEx(producer, 50u, FALSE)) &&
                            DispPanelFlipCurrent(&flip) && !DispIsSampledBlack(al)) {
                            PUCHAR src = AllocPixels(al);
                            ULONG srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
                            if (src != NULL && srcPitch >= 4u) {
                                ULONG sw = al->Desc.width ? al->Desc.width : g_PostInfo.Width;
                                ULONG sh = al->Desc.height ? al->Desc.height : g_PostInfo.Height;
                                if (sw > srcPitch / 4u) sw = srcPitch / 4u;
                                if (sh > al->Size / srcPitch) sh = (ULONG)(al->Size / srcPitch);
                                DispBlitScaledAspect((PUCHAR)g_FbVa, g_PostInfo.Width, g_PostInfo.Height,
                                                     g_PostInfo.Pitch, src, sw, sh, srcPitch,
                                                     al->Desc.format == 32u, g_LutActive, TRUE,
                                                     DispGetPanelStretchFill() != 0u);
                                g_Tgt0LastScaledSrcW = g_Tgt0LastScaledSrcH = 0u;
                            }
                        }
                    }
                    DispRevertToSplashFb();
                }
                /* Always engage freeze protection across DFPS (even at boot when g_LastDirectPa == 0)
                 * so CPU scanout cannot overwrite the active framebuffer mid-timing-switch. */
                InterlockedExchange(&g_FreezeInFb, 1);
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
            if (DispHwSetRefreshHz(hz)) {
                g_HwPanelHz = hz;
            } else {
                hzOk = FALSE;
                InterlockedExchange(&g_FreezeInFb, 0);
                LogPrint("disp: HW DFPS switch -> %u Hz failed; keeping g_TargetHz=%u\n", hz, g_HwPanelHz);
            }
            if (hzOk) {
                LARGE_INTEGER qFreq = {0};
                LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
                if (qFreq.QuadPart > 0) {
                    InterlockedExchange64(&g_ModeSwitchUntilQpc, qNow.QuadPart + (qFreq.QuadPart / 2LL)); /* 500 ms */
                }
                InterlockedExchange(&g_DfpsHoldLogCnt, 0);
            }
        }
        if (hzOk) {
            LONG prev = InterlockedExchange(&g_TargetHz, (LONG)hz);
            if (prev != (LONG)hz && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
                KIRQL vsIrql;
                KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
                DispVsyncRecomputeLocked(TRUE);
                KeReleaseSpinLock(&g_VsyncLock, vsIrql);
            }
        }
    }
    /* Route committed primary allocation independently to Target 0 and/or Target 1 */
    {
        BOOLEAN matchTgt0 = (hasTgt0 && ((LONG)A->AffectedVidPnSourceId == tgt0Src ||
                             (A->AffectedVidPnSourceId == D3DDDI_ID_ALL && A->hPrimaryAllocation != NULL)));
        BOOLEAN matchTgt1 = (hasTgt1 && ((LONG)A->AffectedVidPnSourceId == tgt1Src ||
                             (A->AffectedVidPnSourceId == D3DDDI_ID_ALL && A->hPrimaryAllocation != NULL)));
        BOOLEAN kick = FALSE;
        if (matchTgt0 || matchTgt1) {
            KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
            if (matchTgt0) {
                /* Reset stale MPO state across mode/topology switches so Target 0 & Target 1
                 * start on identical VSync notification semantics (especially in Clone mode). */
                InterlockedExchange(&g_MpoActive, 0);
                InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
                InterlockedExchange(&g_MpoLastCommittedSeq, 0);
                InterlockedExchange(&g_MpoFlushPendingSeq, 0);
                InterlockedExchange64(&g_MpoPendingPresentId, 0);
                InterlockedExchange64(&g_MpoCommittedPresentId, 0);
                InterlockedExchange64(&g_MpoLatchedPresentId, 0);
                if (g_ScanCount > 0u && InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0) {
                    /* Keep frozen live desktop in g_FbVa across DFPS switch until first live flip */
                    g_FlipAlloc = NULL;
                    g_ShadowDirty = TRUE;
                } else {
                    DispNoteTarget((A740_ALLOCATION *)A->hPrimaryAllocation);
                    g_FlipAlloc = (A740_ALLOCATION *)A->hPrimaryAllocation;
                    g_ShadowDirty = TRUE;
                    if (A->hPrimaryAllocation != NULL) {
                        kick = TRUE;
                    }
                }
            }
            if (matchTgt1) {
                /* Mirror matchTgt0: reset stale DP MPO / latch state across mode or topology
                 * switches (even when g_DpActive stays 1 and DispDpPipelineEnable is skipped). */
                InterlockedExchange(&g_DpMpoActive, 0);
                InterlockedExchange(&g_DpMpoFlushPendingSeq, 0);
                InterlockedExchange64(&g_DpMpoPendingPresentId, 0);
                InterlockedExchange64(&g_DpMpoCommittedPresentId, 0);
                InterlockedExchange64(&g_DpMpoLatchedPresentId, 0);
                InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
                InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
                g_DpCommittedAddr.QuadPart = 0;
                g_DpLatchedAddr.QuadPart = 0;
                DispNoteTarget((A740_ALLOCATION *)A->hPrimaryAllocation);
                g_DpFlipAlloc = (A740_ALLOCATION *)A->hPrimaryAllocation;
                if (A->hPrimaryAllocation != NULL) {
                    InterlockedExchange(&g_DpVisible, 1);
                    InterlockedExchange(&g_DpScanPending, 1);
                    kick = TRUE;
                }
            }
            KeReleaseMutex(&g_ScanLock, FALSE);
        }
        if (kick) {
            DispKickScanout();
        }
    }

    /* Target 0 (Internal Dual-DSI Panel): blank framebuffer & power off KTZ8866 backlight when
     * removed from active topology (e.g. "Second screen only") or powered off; restore when back! */
#ifndef ADRENO_TARGET_UKE
    if (!hasTgt0 || A->Flags.PathPoweredOff) {
        DispInvalidateQseed();
        if (prevTgt0Src >= 0 || InterlockedCompareExchange(&g_AppliedDbv, 0, 0) != 0) {
            InterlockedExchange(&g_DisplayBlank, 1);
            InterlockedExchange(&g_TargetDbv, 0);
            DispApplyDbv(0u);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    g_FlipAlloc = NULL;
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    KeMemoryBarrier();
                    DispRevertToSplashFb();
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
                LogPrint("disp: CommitVidPn Target 0 OFF (hasTgt0=%u pwrOff=%u) -> FB blanked & target=0\n",
                         hasTgt0 ? 1u : 0u, A->Flags.PathPoweredOff);
            }
        }
        /* Second-screen-only active-stylus guard: NT36532E in-cell TDDI disables active-pen LHB
         * uplink scanning in 144 Hz timing (B2=00, B3=00). While the internal backlight is off,
         * drop Target 0 timing to 120 Hz (B2=91, B3=40) so Pen Tablet mode always works even if
         * the internal panel was at 144 Hz or 60 Hz; returning to the internal display restores
         * the user's chosen refresh rate cleanly in CommitVidPn (g_HwPanelHz != hz). */
        if (!hasTgt0 && hasTgt1 && !A->Flags.PathPoweredOff &&
            KeGetCurrentIrql() == PASSIVE_LEVEL && g_HwPanelHz != 120u) {
            if (DispHwSetRefreshHz(120u)) {
                g_HwPanelHz = 120u;
                InterlockedExchange(&g_TargetHz, 120);
                LogPrint("disp: Second-screen-only -> lowered internal NT36532E TDDI to 120Hz for active pen\n");
            }
        }
    } else if (A->Flags.PathPowerTransition &&
               InterlockedCompareExchange(&g_Tgt0Visible, 0, 0) == 0) {
        /* Power-on CommitVidPn while Windows still holds SetVidPnSourceVisibility(vis=0):
         * stay blanked with backlight off until SetVidPnSourceVisibility(vis=1) arrives so
         * the pre-sleep primary is not flashed before Lock Screen / LogonUI takes over. */
        LONG appliedDbv = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
        if (appliedDbv < 0) DispInvalidateQseed();
    } else {
        LONG wasBlank = InterlockedExchange(&g_DisplayBlank, 0);
        LONG appliedDbv = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
        /* Restart resets appliedDbv to -1 even if target 0 kept its source. */
        if (appliedDbv < 0) DispInvalidateQseed();
        if (prevTgt0Src < 0 || appliedDbv <= 0) {
            g_ShadowDirty = TRUE;
            DispRestoreDbv((BOOLEAN)(wasBlank != 0 || prevTgt0Src < 0));
            DispKickScanout();
        }
    }
#endif

    /* Target 1 (External DisplayPort): start/reconfigure or tear down DPU9 INTF_0 + DP video */
    if (dpActive) {
        if (DpIsConnected()) {
            BOOLEAN needEnable = (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0) ||
                                 (g_DpCommitTiming.h_active != dpTiming.h_active) ||
                                 (g_DpCommitTiming.v_active != dpTiming.v_active) ||
                                 (g_DpCommitTiming.pixel_clk_khz != dpTiming.pixel_clk_khz);
            if (needEnable) {
                if (DispDpPipelineEnable(&dpTiming)) {
                    InterlockedExchange(&g_DpScanPending, 1);
                    DispKickScanout();
                }
            }
        } else if (dpTiming.h_active > 0u && dpTiming.v_active > 0u && dpTiming.pixel_clk_khz > 0u) {
            g_DpCommitTiming = dpTiming;
        }
    }
#ifdef ADRENO_TARGET_UKE
    KeReleaseMutex(&g_Panel.PowerLock, FALSE);
#else
    else if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
             DispDpQuiescePipelineBeforeClockGate()) {
        DpStopVideoStream();
    }
#endif

    DispPublishPanelState(FALSE);
    return STATUS_SUCCESS;
}

UINT DispGetCurrentRefreshHz(VOID)
{
    LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    return (hz == 60 || hz == 120) ? (UINT)hz : 120u;
}

D3DDDI_ROTATION DispGetCurrentRotation(VOID)
{
    ULONG r = a740_rot_normalize((ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0));
    switch (r) {
    case A740_ROT_90:  return D3DDDI_ROTATION_90;
    case A740_ROT_180: return D3DDDI_ROTATION_180;
    case A740_ROT_270: return D3DDDI_ROTATION_270;
    default:           return D3DDDI_ROTATION_IDENTITY;
    }
}

static VOID FillVideoSignal(D3DKMDT_VIDEO_SIGNAL_INFO *V, UINT Hz)
{
    UINT w = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT h = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT hTotal = w + 120u;
    UINT vTotal = h + 60u;

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_OTHER;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = Hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = vTotal * Hz;
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)hTotal * (SIZE_T)vTotal * (SIZE_T)Hz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static VOID FillVideoSignalFromDpTiming(D3DKMDT_VIDEO_SIGNAL_INFO *V, const A740_DP_TIMING *T)
{
    UINT w = (T != NULL && T->h_active > 0u) ? T->h_active : 1920u;
    UINT h = (T != NULL && T->v_active > 0u) ? T->v_active : 1080u;
    UINT hTotal = (T != NULL && T->h_active > 0u) ? (T->h_active + T->h_blank) : 2200u;
    UINT vTotal = (T != NULL && T->v_active > 0u) ? (T->v_active + T->v_blank) : 1125u;
    UINT hz = (T != NULL && T->refresh_hz > 0u) ? T->refresh_hz : 60u;
    ULONGLONG pclkHz = (T != NULL && T->pixel_clk_khz > 0u)
                     ? ((ULONGLONG)T->pixel_clk_khz * 1000ULL)
                     : ((ULONGLONG)hTotal * (ULONGLONG)vTotal * (ULONGLONG)hz);

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_VESA_DMT;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = (hTotal > 0u) ? (UINT)(pclkHz / hTotal) : (vTotal * hz);
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)pclkHz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static NTSTATUS AddSourceModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                               UINT TargetMask,
                               D3DKMDT_VIDPN_PRESENT_PATH_ROTATION PathRot,
                               UINT FilterW, UINT FilterH)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
    NTSTATUS st;
    /* DXGI display-mode enumeration is per-format: GetDisplayModeList(R8G8B8A8_UNORM) only
     * returns modes whose WDDM source-mode pixel format is the RGBA byte order, while
     * B8G8R8A8_UNORM maps from A8R8G8B8/X8R8G8B8. 3DMark's DX12 workloads (and Futuremark
     * dxinfo) enumerate R8G8B8A8_UNORM and fail with "Display mode list not found for given
     * format" when only BGRA-order modes exist (seen on uke: R8G8B8A8 = 0 modes, B8G8R8A8 = 2).
     * Expose both byte orders so common DXGI formats see a non-empty mode list. */
    static const D3DDDIFORMAT kFmts[4] = {
        D3DDDIFMT_A8R8G8B8, D3DDDIFMT_X8R8G8B8,
        D3DDDIFMT_A8B8G8R8, D3DDDIFMT_X8B8G8R8,
    };
    UINT modeW[32], modeH[32], modeStride[32];
    ULONG modeCount = 0u;
    UINT panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT panelStride = g_PostInfo.Pitch ? g_PostInfo.Pitch : SHENG_FB_PITCH;
    A740_DP_TIMING dpModes[A740_DP_MAX_MODES];
    A740_DP_TIMING dpT;
    ULONG dpModeCnt = 0u;
    UINT maxDpW = 0u, maxDpH = 0u;

    st = VidPnIf->pfnAcquireSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);

    RtlZeroMemory(dpModes, sizeof(dpModes));
    RtlZeroMemory(&dpT, sizeof(dpT));

    /* Helper macro to append deduplicated (w, h, stride) source mode */
#define APPEND_SRC_MODE(_w, _h, _st) do { \
        BOOLEAN _dup = FALSE; \
        for (ULONG _k = 0u; _k < modeCount; _k++) { \
            if (modeW[_k] == (_w) && modeH[_k] == (_h)) { _dup = TRUE; break; } \
        } \
        if (!_dup && modeCount < 32u && (_w) > 0u && (_h) > 0u) { \
            modeW[modeCount] = (_w); \
            modeH[modeCount] = (_h); \
            modeStride[modeCount] = (_st); \
            modeCount++; \
        } \
    } while (0)

    if (TargetMask == (1u << 1) && FilterW > 0u && FilterH > 0u) {
        /* Dedicated DP/HDMI with Identity-only scaling and a pinned Target 1 mode:
         * expose the exact cofunctional source resolution first. */
        APPEND_SRC_MODE(FilterW, FilterH, FilterW * 4u);
    } else {
        if ((TargetMask & 1u) != 0u) {
            ULONG orientMask = a740_rot_source_mode_mask((uint32_t)PathRot);
            if ((orientMask & A740_SRC_MODE_LANDSCAPE) != 0u) {
                APPEND_SRC_MODE(panelW, panelH, panelStride);
                for (ULONG si = 0u; si < (ULONG)(sizeof(kScaledInternal) / sizeof(kScaledInternal[0])); si++) {
                    UINT sw = kScaledInternal[si].w;
                    UINT sh = kScaledInternal[si].h;
                    if (sw < panelW && sh <= panelH) {
                        APPEND_SRC_MODE(sw, sh, sw * 4u);
                    }
                }
            }
            if ((orientMask & A740_SRC_MODE_PORTRAIT) != 0u) {
                APPEND_SRC_MODE(panelH, panelW, panelH * 4u);
            }
        }
        if ((TargetMask & 2u) != 0u) {
            dpModeCnt = DpGetSupportedTimings(dpModes, A740_DP_MAX_MODES);
            for (ULONG di = 0u; di < dpModeCnt; di++) {
                UINT w = dpModes[di].h_active;
                UINT h = dpModes[di].v_active;
                if (w > 0u && h > 0u) {
                    if (w > maxDpW) maxDpW = w;
                    if (h > maxDpH) maxDpH = h;
                    APPEND_SRC_MODE(w, h, w * 4u);
                }
            }
            if (dpModeCnt == 0u) {
                UINT dpW = 1920u, dpH = 1080u;
                if (DpGetPreferredTiming(&dpT) && dpT.h_active > 0u && dpT.v_active > 0u) {
                    dpW = dpT.h_active;
                    dpH = dpT.v_active;
                }
                maxDpW = dpW;
                maxDpH = dpH;
                APPEND_SRC_MODE(dpW, dpH, dpW * 4u);
            }
        }
        if (modeCount == 0u) {
            APPEND_SRC_MODE(panelW, panelH, panelStride);
        }
        /* Common standard modes for Clone / scaled selection across mismatched aspect ratios */
        if ((TargetMask & 2u) != 0u) {
            if (maxDpW >= 2560u && maxDpH >= 1440u) {
                APPEND_SRC_MODE(2560u, 1440u, 2560u * 4u);
            }
            APPEND_SRC_MODE(1920u, 1080u, 1920u * 4u);
        }
    }
#undef APPEND_SRC_MODE

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (ULONG mIdx = 0u; mIdx < modeCount; mIdx++) {
        for (ULONG i = 0u; i < RTL_NUMBER_OF(kFmts); i++) {
            D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            m->Type = D3DKMDT_RMT_GRAPHICS;
            m->Format.Graphics.PrimSurfSize.cx = modeW[mIdx];
            m->Format.Graphics.PrimSurfSize.cy = modeH[mIdx];
            m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
            m->Format.Graphics.Stride = modeStride[mIdx];
            m->Format.Graphics.PixelFormat = kFmts[i];
            m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
            m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return st;
            }
        }
    }
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS AddTargetModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                               UINT FilterW, UINT FilterH)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
    NTSTATUS st;
#ifdef ADRENO_TARGET_UKE
    static const UINT kHz[] = { 120u, 60u };
#else
    static const UINT kHz[] = { 120u, 144u, 60u };
#endif
    ULONG i;

    st = VidPnIf->pfnAcquireTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    if (TgtId == 1u) {
        A740_DP_TIMING modes[A740_DP_MAX_MODES];
        ULONG mCnt;
        BOOLEAN useFilter = FALSE;
        ULONG added = 0u;
        RtlZeroMemory(modes, sizeof(modes));
        mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
        if (mCnt == 0u) {
            DpGetPreferredTiming(&modes[0]);
            mCnt = 1u;
        }
        if (FilterW > 0u && FilterH > 0u) {
            for (i = 0u; i < mCnt; i++) {
                if (modes[i].h_active == FilterW && modes[i].v_active == FilterH) {
                    useFilter = TRUE;
                    break;
                }
            }
        }
        for (i = 0u; i < mCnt; i++) {
            D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
            if (useFilter && (modes[i].h_active != FilterW || modes[i].v_active != FilterH)) {
                continue;
            }
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignalFromDpTiming(&m->VideoSignalInfo, &modes[i]);
            m->Preference = (added == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return st;
            }
            added++;
        }
    } else {
        for (i = 0; i < (ULONG)(sizeof(kHz) / sizeof(kHz[0])); i++) {
            D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
            m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return st;
            }
        }
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispEnumCofuncModality(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    UINT srcTgtMask[2] = { 0u, 0u };
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    st = Dxgk->DxgkCbQueryVidPnInterface(A->hConstrainingVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hConstrainingVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }

    /* Pass 1: collect target bitmask, pinned source/target sizes, & Target 0 rotation so
     * Clone and Extend topologies report strictly WDDM-cofunctional mode sets. */
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION srcRot[2] = { D3DKMDT_VPPR_UNPINNED, D3DKMDT_VPPR_UNPINNED };
    BOOLEAN hasPinnedSrc[2] = { FALSE, FALSE };
    UINT pinnedSrcW[2] = { 0u, 0u }, pinnedSrcH[2] = { 0u, 0u };
    BOOLEAN hasPinnedTgt1 = FALSE;
    UINT pinnedTgt1W = 0u, pinnedTgt1H = 0u;
    while (path != NULL) {
        if (path->VidPnSourceId < 2u && path->VidPnTargetId < 2u) {
            srcTgtMask[path->VidPnSourceId] |= (1u << path->VidPnTargetId);
            if (path->VidPnTargetId == 0u) {
                srcRot[path->VidPnSourceId] = path->ContentTransformation.Rotation;
            } else if (path->VidPnTargetId == 1u && !hasPinnedTgt1) {
                D3DKMDT_HVIDPNTARGETMODESET tSet = NULL;
                const DXGK_VIDPNTARGETMODESET_INTERFACE *tSetIf = NULL;
                const D3DKMDT_VIDPN_TARGET_MODE *tPinned = NULL;
                if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(A->hConstrainingVidPn, 1u, &tSet, &tSetIf)) &&
                    tSetIf != NULL) {
                    if (NT_SUCCESS(tSetIf->pfnAcquirePinnedModeInfo(tSet, &tPinned)) && tPinned != NULL) {
                        if (tPinned->VideoSignalInfo.ActiveSize.cx > 0u &&
                            tPinned->VideoSignalInfo.ActiveSize.cy > 0u) {
                            hasPinnedTgt1 = TRUE;
                            pinnedTgt1W = tPinned->VideoSignalInfo.ActiveSize.cx;
                            pinnedTgt1H = tPinned->VideoSignalInfo.ActiveSize.cy;
                        }
                        tSetIf->pfnReleaseModeInfo(tSet, tPinned);
                    }
                    vidpnIf->pfnReleaseTargetModeSet(A->hConstrainingVidPn, tSet);
                }
            }
            if (!hasPinnedSrc[path->VidPnSourceId]) {
                D3DKMDT_HVIDPNSOURCEMODESET sSet = NULL;
                const DXGK_VIDPNSOURCEMODESET_INTERFACE *sSetIf = NULL;
                const D3DKMDT_VIDPN_SOURCE_MODE *sPinned = NULL;
                if (NT_SUCCESS(vidpnIf->pfnAcquireSourceModeSet(A->hConstrainingVidPn, path->VidPnSourceId, &sSet, &sSetIf)) &&
                    sSetIf != NULL) {
                    if (NT_SUCCESS(sSetIf->pfnAcquirePinnedModeInfo(sSet, &sPinned)) && sPinned != NULL) {
                        if (sPinned->Type == D3DKMDT_RMT_GRAPHICS) {
                            hasPinnedSrc[path->VidPnSourceId] = TRUE;
                            pinnedSrcW[path->VidPnSourceId] = sPinned->Format.Graphics.PrimSurfSize.cx;
                            pinnedSrcH[path->VidPnSourceId] = sPinned->Format.Graphics.PrimSurfSize.cy;
                        }
                        sSetIf->pfnReleaseModeInfo(sSet, sPinned);
                    }
                    vidpnIf->pfnReleaseSourceModeSet(A->hConstrainingVidPn, sSet);
                }
            }
        }
        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }

    for (UINT srcId = 0u; srcId < 2u; srcId++) {
        if (srcTgtMask[srcId] != 0u &&
            (A->EnumPivotType != D3DKMDT_EPT_VIDPNSOURCE || A->EnumPivot.VidPnSourceId != srcId)) {
            UINT fW = (srcTgtMask[srcId] == (1u << 1) && hasPinnedTgt1) ? pinnedTgt1W : 0u;
            UINT fH = (srcTgtMask[srcId] == (1u << 1) && hasPinnedTgt1) ? pinnedTgt1H : 0u;
            st = AddSourceModes(vidpnIf, A->hConstrainingVidPn, srcId, srcTgtMask[srcId], srcRot[srcId], fW, fH);
            if (!NT_SUCCESS(st)) {
                return st;
            }
        }
    }

    /* Pass 2: target mode sets & path scaling/rotation support */
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }
    while (path != NULL) {
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNTARGET || A->EnumPivot.VidPnTargetId != path->VidPnTargetId) {
            BOOLEAN isDedicatedDpTgt = (BOOLEAN)(path->VidPnTargetId == 1u &&
                                                 path->VidPnSourceId < 2u &&
                                                 srcTgtMask[path->VidPnSourceId] == (1u << 1));
            UINT fW = (isDedicatedDpTgt && hasPinnedSrc[path->VidPnSourceId]) ? pinnedSrcW[path->VidPnSourceId] : 0u;
            UINT fH = (isDedicatedDpTgt && hasPinnedSrc[path->VidPnSourceId]) ? pinnedSrcH[path->VidPnSourceId] : 0u;
            st = AddTargetModes(vidpnIf, A->hConstrainingVidPn, path->VidPnTargetId, fW, fH);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        {
            D3DKMDT_VIDPN_PRESENT_PATH p = *path;
            BOOLEAN changed = FALSE;
            if ((A->EnumPivotType != D3DKMDT_EPT_SCALING ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
                BOOLEAN isDedicatedDp = (BOOLEAN)(path->VidPnTargetId == 1u &&
                                                  path->VidPnSourceId < 2u &&
                                                  srcTgtMask[path->VidPnSourceId] == (1u << 1));
                RtlZeroMemory(&p.ContentTransformation.ScalingSupport, sizeof(p.ContentTransformation.ScalingSupport));
                p.ContentTransformation.ScalingSupport.Identity = 1;
                if (!isDedicatedDp) {
                    /* Keep aspect-preserving scaling for Target 0 & Clone topologies; dedicated DP
                     * (Extend / Second-only) advertises Identity-only so Windows switches native DP
                     * signal timing (e.g. 1080p@240Hz / 1440p@144Hz zero-copy) instead of CPU-scaling to 4K! */
                    p.ContentTransformation.ScalingSupport.AspectRatioCenteredMax = 1;
                }
                changed = TRUE;
            }
            if ((A->EnumPivotType != D3DKMDT_EPT_ROTATION ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.RotationSupport, sizeof(p.ContentTransformation.RotationSupport));
                if (path->VidPnTargetId == 0u && path->VidPnSourceId < 2u) {
                    UINT sId = path->VidPnSourceId;
                    UINT supMask = a740_rot_support_mask(hasPinnedSrc[sId] ? 1 : 0, pinnedSrcW[sId], pinnedSrcH[sId]);
                    p.ContentTransformation.RotationSupport.Identity  = (supMask & A740_ROT_SUP_IDENTITY) ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate90  = (supMask & A740_ROT_SUP_90)       ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate180 = (supMask & A740_ROT_SUP_180)      ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate270 = (supMask & A740_ROT_SUP_270)      ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Offset0   = 1u;
                } else {
                    p.ContentTransformation.RotationSupport.Identity = 1u;
                    p.ContentTransformation.RotationSupport.Offset0  = 1u;
                }
                changed = TRUE;
            }
            if (changed) {
                st = topoIf->pfnUpdatePathSupportInfo(topo, &p);
                if (!NT_SUCCESS(st)) {
                    topoIf->pfnReleasePathInfo(topo, path);
                    return st;
                }
            }
        }

        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispAddTopologyPath(const DXGK_VIDPNTOPOLOGY_INTERFACE *TopoIf,
                                    D3DKMDT_HVIDPNTOPOLOGY Topo,
                                    D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                                    D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                                    D3DKMDT_VIDPN_PRESENT_PATH_IMPORTANCE Imp,
                                    BOOLEAN PinIdentity)
{
    D3DDDI_VIDEO_PRESENT_SOURCE_ID existingSrc = D3DDDI_ID_UNINITIALIZED;
    D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    NTSTATUS st;

    st = TopoIf->pfnGetPathSourceFromTarget(Topo, TgtId, &existingSrc);
    if (NT_SUCCESS(st)) {
        return STATUS_SUCCESS; /* Target already mapped in topology */
    }
    st = TopoIf->pfnCreateNewPathInfo(Topo, &path);
    if (!NT_SUCCESS(st) || path == NULL) {
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    path->VidPnSourceId = SrcId;
    path->VidPnTargetId = TgtId;
    path->ImportanceOrdinal = Imp;
    path->ContentTransformation.Scaling = PinIdentity ? D3DKMDT_VPPS_IDENTITY : D3DKMDT_VPPS_UNPINNED;
    RtlZeroMemory(&path->ContentTransformation.ScalingSupport, sizeof(path->ContentTransformation.ScalingSupport));
    path->ContentTransformation.ScalingSupport.Identity = 1u;
    if (TgtId == 0u) {
        path->ContentTransformation.ScalingSupport.AspectRatioCenteredMax = 1u;
    }
    path->ContentTransformation.Rotation = PinIdentity ? D3DKMDT_VPPR_IDENTITY : D3DKMDT_VPPR_UNPINNED;
    RtlZeroMemory(&path->ContentTransformation.RotationSupport, sizeof(path->ContentTransformation.RotationSupport));
    path->ContentTransformation.RotationSupport.Identity = 1u;
    path->ContentTransformation.RotationSupport.Offset0  = 1u;
    if (TgtId == 0u) {
        path->ContentTransformation.RotationSupport.Rotate90  = 1u;
        path->ContentTransformation.RotationSupport.Rotate180 = 1u;
        path->ContentTransformation.RotationSupport.Rotate270 = 1u;
    }
    path->Content = D3DKMDT_VPPC_GRAPHICS;
    path->CopyProtection.CopyProtectionType = D3DKMDT_VPPMT_NOPROTECTION;
    path->GammaRamp.Type = D3DDDI_GAMMARAMP_DEFAULT;

    st = TopoIf->pfnAddPath(Topo, path);
    if (!NT_SUCCESS(st)) {
        TopoIf->pfnReleasePathInfo(Topo, path);
        if (st == STATUS_GRAPHICS_PATH_ALREADY_IN_TOPOLOGY ||
            st == STATUS_GRAPHICS_TARGET_ALREADY_IN_SET) {
            return STATUS_SUCCESS;
        }
        return st;
    }
    return STATUS_SUCCESS;
}

/*
 * Always recommend EXTEND (Src 0 -> Tgt 0, Src 1 -> Tgt 1) for any newly plugged external
 * DP or HDMI display rather than declining and letting Windows Slate CCD default to Clone.
 */
NTSTATUS DispRecommendVidPnTopology(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDVIDPNTOPOLOGY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    BOOLEAN dpConn = DpIsConnected();
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL || A->hVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: RecommendVidPnTopology src=%u reason=%u dp=%u -> Extend\n",
             A->VidPnSourceId, (ULONG)A->RequestReason, dpConn ? 1u : 0u);

    st = Dxgk->DxgkCbQueryVidPnInterface(A->hVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }

    if (A->VidPnSourceId == 0u) {
        /* Source 0 ALWAYS drives internal panel Target 0 ONLY (never Clone Target 1 onto Source 0) */
        return DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, FALSE);
    }
    if (A->VidPnSourceId == 1u) {
        if (!dpConn) {
            return STATUS_GRAPHICS_NO_RECOMMENDED_VIDPN_TOPOLOGY;
        }
        return DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, FALSE);
    }
    if (A->VidPnSourceId == D3DDDI_ID_ALL) {
        st = DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, FALSE);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (dpConn) {
            st = DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, FALSE);
            if (!NT_SUCCESS(st)) {
                return st;
            }
        }
        return STATUS_SUCCESS;
    }
    return STATUS_GRAPHICS_NO_RECOMMENDED_VIDPN_TOPOLOGY;
}

static NTSTATUS DispCreateAndPinSourceMode(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                                           D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                                           UINT W, UINT H, UINT Stride)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
    D3DKMDT_VIDEO_PRESENT_SOURCE_MODE_ID modeId;
    NTSTATUS st;

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) return st;
    st = setIf->pfnCreateNewModeInfo(hSet, &m);
    if (!NT_SUCCESS(st) || m == NULL) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    m->Type = D3DKMDT_RMT_GRAPHICS;
    m->Format.Graphics.PrimSurfSize.cx = W;
    m->Format.Graphics.PrimSurfSize.cy = H;
    m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
    m->Format.Graphics.Stride = Stride;
    m->Format.Graphics.PixelFormat = D3DDDIFMT_A8R8G8B8;
    m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
    m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
    modeId = m->Id;
    st = setIf->pfnAddMode(hSet, m);
    if (!NT_SUCCESS(st)) {
        setIf->pfnReleaseModeInfo(hSet, m);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return st;
    }
    st = setIf->pfnPinMode(hSet, modeId);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return st;
    }
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS DispCreateAndPinTargetMode(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                                           D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                                           const A740_DP_TIMING *DpTiming)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
    D3DKMDT_VIDEO_PRESENT_TARGET_MODE_ID modeId;
    NTSTATUS st;

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) return st;
    st = setIf->pfnCreateNewModeInfo(hSet, &m);
    if (!NT_SUCCESS(st) || m == NULL) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    if (TgtId == 1u && DpTiming != NULL) {
        FillVideoSignalFromDpTiming(&m->VideoSignalInfo, DpTiming);
    } else {
        FillVideoSignal(&m->VideoSignalInfo, DispGetTargetHz());
    }
    m->Preference = D3DKMDT_MP_PREFERRED;
    modeId = m->Id;
    st = setIf->pfnAddMode(hSet, m);
    if (!NT_SUCCESS(st)) {
        setIf->pfnReleaseModeInfo(hSet, m);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return st;
    }
    st = setIf->pfnPinMode(hSet, modeId);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return st;
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispRecommendFunctionalVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDFUNCTIONALVIDPN *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    BOOLEAN dpConn = DpIsConnected();
    UINT panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT panelStride = g_PostInfo.Pitch ? g_PostInfo.Pitch : SHENG_FB_PITCH;
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL || A->hRecommendedFunctionalVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->RequestReason == DXGK_RFVR_HOTKEY) {
        return STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
    }
    LogPrint("disp: RecommendFunctionalVidPn reason=%u tgts=%u dp=%u -> %s\n",
             (ULONG)A->RequestReason, A->NumberOfVidPnTargets,
             dpConn ? 1u : 0u, dpConn ? "Extend" : "InternalOnly");

    st = Dxgk->DxgkCbQueryVidPnInterface(A->hRecommendedFunctionalVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hRecommendedFunctionalVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }

    st = DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, TRUE);
    if (!NT_SUCCESS(st)) return st;
    st = DispCreateAndPinSourceMode(vidpnIf, A->hRecommendedFunctionalVidPn, 0u, panelW, panelH, panelStride);
    if (!NT_SUCCESS(st)) return st;
    st = DispCreateAndPinTargetMode(vidpnIf, A->hRecommendedFunctionalVidPn, 0u, NULL);
    if (!NT_SUCCESS(st)) return st;

    if (dpConn) {
        A740_DP_TIMING dpModes[A740_DP_MAX_MODES];
        A740_DP_TIMING pref;
        RtlZeroMemory(dpModes, sizeof(dpModes));
        RtlZeroMemory(&pref, sizeof(pref));
        if (DpGetSupportedTimings(dpModes, A740_DP_MAX_MODES) > 0u) {
            pref = dpModes[0];
        } else {
            DpGetPreferredTiming(&pref);
        }
        if (pref.h_active == 0u || pref.v_active == 0u) {
            pref.h_active = 1920u; pref.h_blank = 280u;
            pref.v_active = 1080u; pref.v_blank = 45u;
            pref.pixel_clk_khz = 148500u; pref.refresh_hz = 60u;
        }
        st = DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, TRUE);
        if (!NT_SUCCESS(st)) return st;
        st = DispCreateAndPinSourceMode(vidpnIf, A->hRecommendedFunctionalVidPn, 1u,
                                        pref.h_active, pref.v_active, pref.h_active * 4u);
        if (!NT_SUCCESS(st)) return st;
        st = DispCreateAndPinTargetMode(vidpnIf, A->hRecommendedFunctionalVidPn, 1u, &pref);
        if (!NT_SUCCESS(st)) return st;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispRecommendMonitorModes(const DXGKARG_RECOMMENDMONITORMODES *A)
{
    const DXGK_MONITORSOURCEMODESET_INTERFACE *ifm;
#ifdef ADRENO_TARGET_UKE
    static const UINT kHz[] = { 120u, 60u };
#else
    static const UINT kHz[] = { 120u, 144u, 60u };
#endif
    ULONG i;
    NTSTATUS st;

    if (A == NULL || A->pMonitorSourceModeSetInterface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    ifm = A->pMonitorSourceModeSetInterface;
    if (A->VideoPresentTargetId == 1u) {
        A740_DP_TIMING modes[A740_DP_MAX_MODES];
        ULONG mCnt;
        RtlZeroMemory(modes, sizeof(modes));
        mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
        if (mCnt == 0u) {
            DpGetPreferredTiming(&modes[0]);
            mCnt = 1u;
        }
        for (i = 0u; i < mCnt; i++) {
            D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
            st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignalFromDpTiming(&m->VideoSignalInfo, &modes[i]);
            m->ColorBasis = D3DKMDT_CB_SRGB;
            m->ColorCoeffDynamicRanges.FirstChannel = 8;
            m->ColorCoeffDynamicRanges.SecondChannel = 8;
            m->ColorCoeffDynamicRanges.ThirdChannel = 8;
            m->ColorCoeffDynamicRanges.FourthChannel = 0;
            m->Origin = D3DKMDT_MCO_DRIVER;
            m->Preference = (i == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
                return st;
            }
        }
        return STATUS_SUCCESS;
    }
    for (i = 0; i < (ULONG)(sizeof(kHz) / sizeof(kHz[0])); i++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
        st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
        m->ColorBasis = D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel = 8;
        m->ColorCoeffDynamicRanges.SecondChannel = 8;
        m->ColorCoeffDynamicRanges.ThirdChannel = 8;
        m->ColorCoeffDynamicRanges.FourthChannel = 0;
        m->Origin = D3DKMDT_MCO_DRIVER;
        m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
            return st;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildRelations(PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    LogPrint("disp: QueryChildRelations rel=%p size=%u (need=%u)\n",
             Rel, Size, (ULONG)(3 * sizeof(DXGK_CHILD_DESCRIPTOR)));
    if (Rel == NULL || Size < 3 * sizeof(DXGK_CHILD_DESCRIPTOR)) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    RtlZeroMemory(Rel, Size);
    /* Child 0: Internal Dual-DSI Panel */
    Rel[0].ChildDeviceType = TypeVideoOutput;
    Rel[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    Rel[0].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[0].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    Rel[0].AcpiUid = 0;
    Rel[0].ChildUid = 0;

    /* Child 1: External USB-C DisplayPort Alt-Mode Output */
    Rel[1].ChildDeviceType = TypeVideoOutput;
    Rel[1].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_DISPLAYPORT_EXTERNAL;
    Rel[1].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[1].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[1].ChildCapabilities.HpdAwareness = HpdAwarenessInterruptible;
    Rel[1].AcpiUid = 1;
    Rel[1].ChildUid = 1;
    InterlockedExchange(&g_ChildRelationsReady, 1);
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildStatus(PDXGK_CHILD_STATUS St)
{
    if (St == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: QueryChildStatus uid=%u type=%u\n", St->ChildUid, St->Type);
    if (St->ChildUid > 1u) {
        return STATUS_INVALID_PARAMETER;
    }
    switch (St->Type) {
    case StatusConnection:
#ifdef ADRENO_TARGET_UKE
        if (St->ChildUid == 1u &&
            InterlockedCompareExchange(&g_DpResyncRequested, 1, 0) == 0) {
            DpRequestAltModeResync();
        }
#endif
        St->HotPlug.Connected = (St->ChildUid == 0u) ? TRUE : DpIsConnected();
        return STATUS_SUCCESS;
    case StatusRotation:
        St->Rotation.Angle = 0;
        return STATUS_SUCCESS;
    case StatusMiracastConnection:
        St->Miracast.Connected = FALSE;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Synthesize valid EDID 1.4 + DisplayID 1.2 (or 128-byte EDID 1.3) for internal panel, or live DP EDID */
NTSTATUS DispQueryDeviceDescriptor(ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UINT sum = 0, i;

    LogPrint("disp: QueryDeviceDescriptor uid=%u off=%u len=%u\n",
             Uid, Desc ? Desc->DescriptorOffset : 0, Desc ? Desc->DescriptorLength : 0);
    if (Uid > 1u || Desc == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Uid == 1u) {
        UCHAR fullEdid[512];
        ULONG dpLen = 0;
        if ((Desc->DescriptorOffset % 128u) != 0u || Desc->DescriptorOffset >= sizeof(fullEdid)) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        if (Desc->DescriptorBuffer == NULL || Desc->DescriptorLength < 128u) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (!DpGetEdid(fullEdid, sizeof(fullEdid), &dpLen) || dpLen < 128u) {
            return STATUS_MONITOR_NO_DESCRIPTOR;
        }
        if (Desc->DescriptorOffset >= dpLen) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        ULONG avail = dpLen - Desc->DescriptorOffset;
        ULONG copyLen = (avail < Desc->DescriptorLength) ? avail : Desc->DescriptorLength;
        RtlCopyMemory(Desc->DescriptorBuffer, fullEdid + Desc->DescriptorOffset, copyLen);
        return STATUS_SUCCESS;
    }
#ifdef ADRENO_TARGET_UKE
    {
        UCHAR edid256[256];
        UCHAR *edid = &edid256[0];
        UCHAR *ext = &edid256[128];
        UINT dispIdSum = 0, extSum = 0;
        ULONG avail, copyLen;

        if (Desc->DescriptorOffset >= sizeof(edid256) ||
            (Desc->DescriptorOffset != 0u && Desc->DescriptorOffset != 128u)) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        if (Desc->DescriptorBuffer == NULL || Desc->DescriptorLength < 128u) {
            return STATUS_BUFFER_TOO_SMALL;
        }

        RtlZeroMemory(edid256, sizeof(edid256));
        /* Header */
        edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
        edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
        /* Mfg "XMI" (0x61A9), Product 0x6700 (uke), Serial 1, Week 1, Year 2025 (35) */
        edid[8]  = 0x61; edid[9]  = 0xA9;
        edid[10] = 0x00; edid[11] = 0x67;
        edid[12] = 0x01; edid[16] = 0x01; edid[17] = 35;
        /* EDID 1.4, Digital 8-bit, 24x16 cm (11.2" 3:2), Gamma 2.20, RGB444 + Preferred DTD */
        edid[18] = 0x01; edid[19] = 0x04;
        edid[20] = 0xA0; edid[21] = 24; edid[22] = 16; edid[23] = 0x78; edid[24] = 0x0A;
        /* Standard sRGB chromaticity */
        edid[25] = 0xEE; edid[26] = 0x91; edid[27] = 0xA3; edid[28] = 0x54;
        edid[29] = 0x4C; edid[30] = 0x99; edid[31] = 0x26; edid[32] = 0x0F;
        edid[33] = 0x50; edid[34] = 0x54;

        /* DTD 1 (bytes 54..71): 3200x2136 @ 60.00 Hz (pclk = 437.44 MHz -> 43744 = 0xAAE0)
         * HActive=3200=0xC80, HBlank=120=0x078, VActive=2136=0x858, VBlank=60=0x03C, 237x158 mm = 0x0ED x 0x09E */
        edid[54] = 0xE0; edid[55] = 0xAA;
        edid[56] = 0x80; edid[57] = 0x78; edid[58] = 0xC0;
        edid[59] = 0x58; edid[60] = 0x3C; edid[61] = 0x80;
        edid[62] = 40;   edid[63] = 40;   edid[64] = (10 << 4) | 10; edid[65] = 0x00;
        edid[66] = 0xED; edid[67] = 0x9E; edid[68] = 0x00;
        edid[69] = 0;    edid[70] = 0;    edid[71] = 0x1E;

        /* Descriptor 2 (bytes 72..89): dummy descriptor */
        edid[75] = 0x10;

        /* Monitor Name Descriptor 3 (bytes 90..107): "Xiaomi Pad 7" */
        edid[93] = 0xFC;
        RtlCopyMemory(&edid[95], "Xiaomi Pad 7\n", 13);

        /* Descriptor 4 (bytes 108..125): dummy descriptor */
        edid[111] = 0x10;

        /* 1 extension block (DisplayID v1.2 for >655.35 MHz 3200x2136 @ 120 Hz) */
        edid[126] = 1;
        for (i = 0; i < 127; i++) {
            sum += edid[i];
        }
        edid[127] = (UCHAR)((256u - (sum & 0xFFu)) & 0xFFu);

        /* Block 1: DisplayID v1.2 Extension Block (tag 0x70) */
        ext[0] = 0x70;
        ext[1] = 0x12; /* DISPLAY_ID_STRUCTURE_VER_12 */
        ext[2] = 23;   /* 3-byte Type I header + 20-byte timing */
        ext[3] = 0x00; /* PRODUCT_TYPE_EXTENSION */
        ext[4] = 0x00; /* ext_count = 0 */
        ext[5] = 0x03; /* DATA_BLOCK_TYPE_1_DETAILED_TIMING */
        ext[6] = 0x00;
        ext[7] = 20;
        /* 3200x2136 @ 120.00 Hz (pclk = 874.89 MHz -> 87489 - 1 = 87488 = 0x0155C0) */
        ext[8]  = 0xC0; ext[9]  = 0x55; ext[10] = 0x01; ext[11] = 0x80;
        ext[12] = 0x7F; ext[13] = 0x0C; ext[14] = 0x77; ext[15] = 0x00;
        ext[16] = 0x27; ext[17] = 0x80; ext[18] = 0x27; ext[19] = 0x00;
        ext[20] = 0x57; ext[21] = 0x08; ext[22] = 0x3B; ext[23] = 0x00;
        ext[24] = 0x09; ext[25] = 0x80; ext[26] = 0x09; ext[27] = 0x00;
        for (i = 1; i <= 27; i++) {
            dispIdSum += ext[i];
        }
        ext[28] = (UCHAR)((256u - (dispIdSum & 0xFFu)) & 0xFFu);
        for (i = 0; i < 127; i++) {
            extSum += ext[i];
        }
        ext[127] = (UCHAR)((256u - (extSum & 0xFFu)) & 0xFFu);

        avail = sizeof(edid256) - Desc->DescriptorOffset;
        copyLen = (avail < Desc->DescriptorLength) ? avail : Desc->DescriptorLength;
        RtlCopyMemory(Desc->DescriptorBuffer, edid256 + Desc->DescriptorOffset, copyLen);
        return STATUS_SUCCESS;
    }
#else
    {
        UCHAR edid[128];
        if (Desc->DescriptorOffset != 0) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        if (Desc->DescriptorLength < sizeof(edid) || Desc->DescriptorBuffer == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }

        RtlZeroMemory(edid, sizeof(edid));
        /* Header */
        edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
        edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
        /* Mfg "XMI" (0x61A9), Product 0x6500 (sheng), Serial 1, Week 1, Year 2024 (34) */
        edid[8]  = 0x61; edid[9]  = 0xA9;
        edid[10] = 0x00; edid[11] = 0x65;
        edid[12] = 0x01; edid[16] = 0x01; edid[17] = 34;
        /* EDID 1.3, Digital 8-bit, 26x17 cm (12.4" 3:2), Gamma 2.20, RGB444 + Preferred DTD */
        edid[18] = 0x01; edid[19] = 0x03;
        edid[20] = 0x80; edid[21] = 26; edid[22] = 17; edid[23] = 0x78; edid[24] = 0x0A;
        /* Standard sRGB chromaticity */
        edid[25] = 0xEE; edid[26] = 0x91; edid[27] = 0xA3; edid[28] = 0x54;
        edid[29] = 0x4C; edid[30] = 0x99; edid[31] = 0x26; edid[32] = 0x0F;
        edid[33] = 0x50; edid[34] = 0x54;

        /* Detailed Timing Descriptor 1 (bytes 54..71): 3048x2032 @ 120.00 Hz (clamped 16-bit pclk 655.35 MHz max in EDID 1.3;
         * HActive=3048=0xBE8, HBlank=120=0x078, VActive=2032=0x7F0, VBlank=60=0x03C, 261x174 mm = 0x105 x 0x0AE) */
        edid[54] = 0xFF; edid[55] = 0xFF;
        edid[56] = 0xE8; edid[57] = 0x78; edid[58] = 0xB0;
        edid[59] = 0xF0; edid[60] = 0x3C; edid[61] = 0x70;
        edid[62] = 40;   edid[63] = 40;   edid[64] = (10 << 4) | 10; edid[65] = 0x00;
        edid[66] = 0x05; edid[67] = 0xAE; edid[68] = 0x10;
        edid[69] = 0;    edid[70] = 0;    edid[71] = 0x1E;

        /* Detailed Timing Descriptor 2 (bytes 72..89): 3048x2032 @ 60.00 Hz (pclk = 397.81 MHz -> 39781 = 0x9B65) */
        RtlCopyMemory(&edid[72], &edid[54], 18);
        edid[72] = 0x65; edid[73] = 0x9B;

        /* Monitor Name Descriptor (bytes 90..107): "Xiaomi Pad 6S" */
        edid[93] = 0xFC;
        RtlCopyMemory(&edid[95], "Xiaomi Pad 6S", 13);

        /* Unused descriptor 4 (bytes 108..125): dummy text */
        edid[111] = 0x10;

        for (i = 0; i < 127; i++) {
            sum += edid[i];
        }
        edid[127] = (UCHAR)((256u - (sum & 0xFFu)) & 0xFFu);

        RtlCopyMemory(Desc->DescriptorBuffer, edid, sizeof(edid));
        return STATUS_SUCCESS;
    }
#endif
}

NTSTATUS DispGetScanLine(DXGKARG_GETSCANLINE *A)
{
    LARGE_INTEGER freq = {0}, now;
    ULONGLONG tpf;
    LONG hz;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnTargetId == 1u) {
        UINT vAct = g_DpCommitTiming.v_active ? g_DpCommitTiming.v_active : 1080u;
        UINT vTot = g_DpCommitTiming.v_active
                  ? (g_DpCommitTiming.v_active + g_DpCommitTiming.v_blank)
                  : 1125u;
        if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
            ULONG curLine = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_LINE_COUNT);
            if (vTot > vAct && curLine < vTot) {
                UINT vStart = (g_DpCommitTiming.v_blank > g_DpCommitTiming.v_front_porch)
                            ? (g_DpCommitTiming.v_blank - g_DpCommitTiming.v_front_porch) : 0u;
                BOOLEAN inVb = (curLine < vStart || curLine >= (vStart + vAct)) ? TRUE : FALSE;
                A->InVerticalBlank = inVb;
                A->ScanLine = inVb ? 0u : (curLine - vStart);
                return STATUS_SUCCESS;
            }
        }
        hz = (g_DpCommitTiming.refresh_hz >= 24u) ? (LONG)g_DpCommitTiming.refresh_hz : 60;
        now = KeQueryPerformanceCounter(&freq);
        tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
        if (tpf > 0ULL) {
            UINT line = (UINT)((((ULONGLONG)now.QuadPart % tpf) * (ULONGLONG)vTot) / tpf);
            A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
            A->ScanLine = (line < vAct) ? line : 0u;
        } else {
            A->InVerticalBlank = FALSE;
            A->ScanLine = 0u;
        }
        return STATUS_SUCCESS;
    }
    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (curLine < g_IntfVtotal) {
            const ULONG vStart = 140u;
            BOOLEAN inVb = (curLine < vStart || curLine >= (vStart + vAct)) ? TRUE : FALSE;
            A->InVerticalBlank = inVb;
            A->ScanLine = inVb ? 0u : (curLine - vStart);
            return STATUS_SUCCESS;
        }
    }
    hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    if (hz < 30) {
        hz = 120;
    }
    now = KeQueryPerformanceCounter(&freq);
    tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
    if (tpf > 0ULL) {
        LONGLONG lastV = InterlockedCompareExchange64(&g_LastVsyncQpc, 0, 0);
        ULONGLONG elapsed = (lastV > 0 && now.QuadPart >= lastV)
                          ? (ULONGLONG)(now.QuadPart - lastV)
                          : (ULONGLONG)now.QuadPart;
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        UINT line = (UINT)(((elapsed % tpf) * (ULONGLONG)(vAct + 60u)) / tpf);
        A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
        A->ScanLine = (line < vAct) ? line : 0u;
    } else {
        A->InVerticalBlank = FALSE;
        A->ScanLine = 0;
    }
    return STATUS_SUCCESS;
}

static const GUID A740_GUID_BRIGHTNESS =
    { 0xFDE5BBA4u, 0xB3F9u, 0x46FBu, { 0xBDu, 0xAAu, 0x07u, 0x28u, 0xCEu, 0x31u, 0x00u, 0xB4u } };
static const GUID A740_GUID_BRIGHTNESS_2 =
    { 0x148A3C98u, 0x0ECDu, 0x465Au, { 0xB6u, 0x34u, 0xB0u, 0x5Fu, 0x19u, 0x5Fu, 0x77u, 0x39u } };

static BOOLEAN GuidEq(const GUID *A, const GUID *B)
{
    return (A != NULL && B != NULL && RtlCompareMemory(A, B, sizeof(*A)) == sizeof(*A)) ? TRUE : FALSE;
}

static VOID DispBrightnessRef(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static VOID DispBrightnessDeref(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static NTSTATUS DispGetPossibleBrightness(PVOID Context, ULONG BufferSize, PUCHAR LevelCount,
                                          PUCHAR BrightnessLevels)
{
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (LevelCount == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *LevelCount = 101u;
    if (BufferSize < 101u || BrightnessLevels == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    for (i = 0; i < 101u; i++) {
        BrightnessLevels[i] = (UCHAR)i;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightness(PVOID Context, UCHAR Brightness)
{
    static ULONG sbLog = 0;
#ifndef ADRENO_TARGET_UKE
    USHORT dbv;
#endif

    UNREFERENCED_PARAMETER(Context);
    if (Brightness > 100u) {
        Brightness = 100u;
    }
    InterlockedExchange(&g_BrightnessPct, (LONG)Brightness);
#ifdef ADRENO_TARGET_UKE
    if (++sbLog <= 64u) {
        LogPrint("disp: SetBrightness pct=%u\n", (ULONG)Brightness);
    }
    /* Do not wake backlight while display is blanked / powered off */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return STATUS_SUCCESS;
    }
    InterlockedExchange(&g_UkeTargetPct, (LONG)Brightness);
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    } else if (UkeBacklightSetPct(Brightness)) {
        InterlockedExchange(&g_UkeAppliedPct, (LONG)Brightness);
    }
#else
    dbv = g_PctToDbv[Brightness];
    if (++sbLog <= 64u) {
        LogPrint("disp: SetBrightness pct=%u -> dbv=0x%03x\n", (ULONG)Brightness, dbv);
    }
    /* Do not wake backlight while display is blanked / powered off */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return STATUS_SUCCESS;
    }
    InterlockedExchange(&g_TargetDbv, (LONG)dbv);
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    } else {
        DispApplyDbv(dbv);
    }
#endif
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightness(PVOID Context, PUCHAR Brightness)
{
    UNREFERENCED_PARAMETER(Context);
    if (Brightness == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
#ifdef ADRENO_TARGET_UKE
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        UCHAR pct = 0;
        if (UkeBacklightQueryPct(&pct)) {
            InterlockedExchange(&g_BrightnessPct, (LONG)pct);
            *Brightness = pct;
            return STATUS_SUCCESS;
        }
    }
#endif
    *Brightness = (UCHAR)InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightnessCaps(PVOID Context, DXGK_BRIGHTNESS_CAPS *BrightnessCaps)
{
    UNREFERENCED_PARAMETER(Context);
    if (BrightnessCaps == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    BrightnessCaps->Value = 0;
    BrightnessCaps->SmoothBrightness = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightnessState(PVOID Context, DXGK_BRIGHTNESS_STATE *BrightnessState)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(BrightnessState);
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBacklightOptimization(PVOID Context, DXGK_BACKLIGHT_OPTIMIZATION_LEVEL OptimizationLevel)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(OptimizationLevel);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBacklightReduction(PVOID Context, DXGK_BACKLIGHT_INFO *BacklightInfo)
{
    LONG pct;
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (BacklightInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    BacklightInfo->BacklightUsersetting = (USHORT)pct;
    BacklightInfo->BacklightEffective = (USHORT)pct;
    for (i = 0; i < 256u; i++) {
        USHORT v = (USHORT)((i * 65535u) / 255u);
        BacklightInfo->GammaRamp.Red[i] = v;
        BacklightInfo->GammaRamp.Green[i] = v;
        BacklightInfo->GammaRamp.Blue[i] = v;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryInterface(PVOID Ctx, PQUERY_INTERFACE Qi)
{
    if (Qi == NULL || Qi->InterfaceType == NULL || Qi->Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS_2)) {
        DXGK_BRIGHTNESS_INTERFACE_2 *b2 = (DXGK_BRIGHTNESS_INTERFACE_2 *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_2 || Qi->Size < sizeof(*b2)) {
            return STATUS_NOT_SUPPORTED;
        }
        b2->Size = sizeof(*b2);
        b2->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_2;
        b2->Context = Ctx;
        b2->InterfaceReference = DispBrightnessRef;
        b2->InterfaceDereference = DispBrightnessDeref;
        b2->GetPossibleBrightness = DispGetPossibleBrightness;
        b2->SetBrightness = DispSetBrightness;
        b2->GetBrightness = DispGetBrightness;
        b2->GetBrightnessCaps = DispGetBrightnessCaps;
        b2->SetBrightnessState = DispSetBrightnessState;
        b2->SetBacklightOptimization = DispSetBacklightOptimization;
        b2->GetBacklightReduction = DispGetBacklightReduction;
        LogPrint("disp: QueryInterface BRIGHTNESS_2 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS)) {
        DXGK_BRIGHTNESS_INTERFACE *b1 = (DXGK_BRIGHTNESS_INTERFACE *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_1 || Qi->Size < sizeof(*b1)) {
            return STATUS_NOT_SUPPORTED;
        }
        b1->Size = sizeof(*b1);
        b1->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_1;
        b1->Context = Ctx;
        b1->InterfaceReference = DispBrightnessRef;
        b1->InterfaceDereference = DispBrightnessDeref;
        b1->GetPossibleBrightness = DispGetPossibleBrightness;
        b1->SetBrightness = DispSetBrightness;
        b1->GetBrightness = DispGetBrightness;
        LogPrint("disp: QueryInterface BRIGHTNESS_1 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    LogPrint("disp: QueryInterface unsupported size=%u ver=%u uid=0x%x guid0=0x%08x\n",
             Qi->Size, Qi->Version, Qi->DeviceUid, Qi->InterfaceType->Data1);
    return STATUS_NOT_SUPPORTED;
}

/*
 * DPU 9.0 Multi-Plane Overlay (MPO3) + Independent Flip (iFlip) Support
 * SM8550 DPU 9.0 (drivers/gpu/drm/msm/disp/dpu1):
 *   - Target 0 Dual-DSI (3048x2032 @ 120 Hz): 4 SSPP pairs (VIG0+1 + DMA0..5) -> LM0+LM1 -> CTL_0
 *     * Pair 0 (VIG0+VIG1): RGB + YUV NV12 (CSC10) + QSEED4 scaling (0.25x..8x)
 *     * Pairs 1..3 (DMA0..5): 1:1 RGB/BGRA/RGBA + Premultiplied Alpha + clipping/cross-seam
 *   - Target 1 External DP: keeps dedicated VIG2+VIG3 -> LM2+LM3 -> CTL_2 (zero collision!)
 */
static volatile LONG g_MpoFlipCount = 0;

static BOOLEAN DispIsTarget0CloneMode(VOID)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1 = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    return (BOOLEAN)(t0 >= 0 && t1 == t0 &&
                     InterlockedCompareExchange(&g_DpActive, 0, 0) != 0);
}

static BOOLEAN DispIsTarget0ScaledMode(VOID)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    if (t0 < 0 || t0 > 1) {
        return FALSE;
    }
    ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    ULONG srcW = (ULONG)InterlockedCompareExchange(&g_SrcWidth[t0], 0, 0);
    ULONG srcH = (ULONG)InterlockedCompareExchange(&g_SrcHeight[t0], 0, 0);
    if (srcW == 0u || srcH == 0u) {
        return FALSE;
    }
    if ((srcW == panelW && srcH == panelH) || (srcW == panelH && srcH == panelW)) {
        return FALSE;
    }
    return TRUE;
}

/* Remap a single-plane Target 0 MPO3 descriptor from committed non-native source-mode
 * coordinates (e.g. 1920x1080 or 2560x1440) into aspect-preserving centered coordinates on
 * the physical 3048x2032 panel so DPU9 QSEED4 (VIG0+VIG1) scales zero-copy in hardware! */
static BOOLEAN DispRemapScaledMpoPlaneToPanel(A740_MPO_PLANE_IN *P, ULONG PanelW, ULONG PanelH)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    if (t0 < 0 || t0 > 1) return FALSE;
    ULONG sw = (ULONG)InterlockedCompareExchange(&g_SrcWidth[t0], 0, 0);
    ULONG sh = (ULONG)InterlockedCompareExchange(&g_SrcHeight[t0], 0, 0);
    return (BOOLEAN)a740_mpo_map_to_panel_ex(P, sw, sh, PanelW, PanelH, DispGetPanelStretchFill());
}

/* Check and both commit paths must agree on coordinate space. Only
 * identity planes in a pre-rotated primary can use the hardware scaler.
 * A raw portrait primary falls through to the tiled software rotator. */
static BOOLEAN DispPreparePanelPlanes(A740_MPO_PLANE_IN *Planes, ULONG Count, ULONG W, ULONG H)
{
    ULONG rot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
    if (rot != A740_ROT_IDENTITY &&
        (Count != 1u || a740_rot_needs_sw_transform(rot, Planes[0].surf_w,
                                                   Planes[0].surf_h, W, H))) return FALSE;
    if (DispIsTarget0ScaledMode()) {
        return Count == 1u && DispRemapScaledMpoPlaneToPanel(Planes, W, H);
    }
    if (Count == 1u) a740_mpo_fit_primary_ex(Planes, W, H, DispGetPanelStretchFill());
    return TRUE;
}

static BOOLEAN DispMpoResolveAllocIova(A740_ALLOCATION *Al, BOOLEAN AllowPassiveMap, ULONG *OutIova)
{
    ULONGLONG mdlBase = 0ULL;
    ULONGLONG finalAddr;

    if (OutIova != NULL) *OutIova = 0u;
    if (Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }

    if (!g_MdssSmmuActive) {
        if (!AllowPassiveMap || KeGetCurrentIrql() != PASSIVE_LEVEL || g_MdssSmmuAttempted) {
            return FALSE;
        }
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            return FALSE;
        }
    }

    ULONG boIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (boIova != 0u) {
        mdlBase = (ULONGLONG)boIova;
    } else if (Al->Bo->Contiguous) {
        PPFN_NUMBER pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) return FALSE;
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    } else if (AllowPassiveMap && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        if (!DispMdssSmmuStage1Active()) {
            return FALSE;
        }
        boIova = DispMdssEnsureBoIova(Al->Bo);
        if (boIova == 0u) {
            return FALSE;
        }
        mdlBase = (ULONGLONG)boIova;
    } else {
        return FALSE;
    }

    if (Al->Desc.bo_offset >= Al->Bo->Size) {
        return FALSE;
    }
    finalAddr = mdlBase + (ULONGLONG)Al->Desc.bo_offset;
    if (finalAddr == 0ULL || finalAddr >= 0x100000000ULL) {
        return FALSE;
    }
    if (OutIova != NULL) {
        *OutIova = (ULONG)finalAddr;
    }
    return TRUE;
}

static VOID DispMpoPopulatePlaneIn(
    ULONG LayerIdx,
    const A740_ALLOCATION *Al,
    const RECT *SrcRect,
    const RECT *DstRect,
    const RECT *ClipRect,
    BOOLEAN HasClipRect,
    ULONG Rotation,
    ULONG AlphaBlend,
    ULONG FlipFlags,
    ULONG ColorSpace,
    ULONG IovaBase,
    A740_MPO_PLANE_IN *Out
)
{
    RtlZeroMemory(Out, sizeof(*Out));
#ifdef ADRENO_TARGET_UKE
    Out->restrict_wide_scaling = !g_WideQseedEnabled;
#endif
    Out->enabled      = 1u;
    Out->layer_index  = LayerIdx;
    Out->alpha_blend  = AlphaBlend;
    Out->rotation     = Rotation;
    Out->flip_flags   = FlipFlags;
    Out->color_space  = ColorSpace;
    Out->src_l        = SrcRect->left;
    Out->src_t        = SrcRect->top;
    Out->src_r        = SrcRect->right;
    Out->src_b        = SrcRect->bottom;
    Out->dst_l        = DstRect->left;
    Out->dst_t        = DstRect->top;
    Out->dst_r        = DstRect->right;
    Out->dst_b        = DstRect->bottom;
    Out->clip_l       = ClipRect->left;
    Out->clip_t       = ClipRect->top;
    Out->clip_r       = ClipRect->right;
    Out->clip_b       = ClipRect->bottom;
    Out->has_clip_rect = HasClipRect ? 1u : 0u;
    Out->iova_base    = IovaBase;

    if (Al != NULL) {
        Out->format      = Al->Desc.format;
        Out->is_optimal  = (Al->Desc.reserved[0] == 0xA740D111u) ? 1u : 0u;
        Out->surf_w      = Al->Desc.width;
        Out->surf_h      = Al->Desc.height;
        Out->pitch_bytes = Al->Desc.pitch;
        if (Al->Desc.reserved[2] > Al->Desc.bo_offset) {
            Out->uv_offset = Al->Desc.reserved[2] - Al->Desc.bo_offset;
        } else {
            Out->uv_offset = Al->Desc.reserved[2];
        }
        Out->uv_pitch = Al->Desc.reserved[3];
        if (Al->Bo != NULL && Al->Bo->Size > Al->Desc.bo_offset) {
            Out->bo_size = (uint64_t)(Al->Bo->Size - Al->Desc.bo_offset);
        } else {
            Out->bo_size = (uint64_t)Al->Size;
        }
    }
}

static BOOLEAN DispMpoSnapshotLayers(A740_MPO_LAYER_STATE Out[DPU9_MPO_MAX_PLANES], LONG *OutSeq)
{
    for (ULONG tries = 0u; tries < 64u; tries++) {
        LONG s1 = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
        if ((s1 & 1) != 0) {
            KeStallExecutionProcessor(1u);
            continue;
        }
        KeMemoryBarrier();
        RtlCopyMemory(Out, g_MpoLayers, sizeof(g_MpoLayers));
        KeMemoryBarrier();
        LONG s2 = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
        if (s1 == s2) {
            if (OutSeq != NULL) *OutSeq = s1;
            return TRUE;
        }
    }
    return FALSE;
}

static VOID DispLogQseedReconfig(const A740_MPO_FRAME_PLAN *Plan)
{
    static LONG s_Count = 0;
    ULONG count, version;
    if (!Plan->pipe_count || !Plan->pipes[0].scaler_en || KeGetCurrentIrql() > DISPATCH_LEVEL) return;
    count = (ULONG)InterlockedIncrement(&s_Count);
    if (count > 8u && count % 120u != 0u) return;

    version = MmioR32(g_MdpVa, DPU9_MPO_SSPP_VIG0_OFF + DPU9_MPO_VIG_QSEED_BASE + DPU9_MPO_QSEED_HW_VERSION);
    for (ULONG i = 0; i < Plan->pipe_count; ++i) {
        const A740_MPO_HW_PIPE *p = &Plan->pipes[i];
        if (!p->is_vig) continue;
        LogPrint("disp: QSEED4 #%u hw=0x%x VIG%u src=%u,%u %ux%u pe_lr=%08x pe_req=%08x "
                 "init_h=%06x init_v=%06x preload=%08x op_mode=%08x lut=%u de=%u\n",
                 count, version, (ULONG)p->pipe_id, p->src_x, p->src_y, p->src_w, p->src_h,
                 p->pe_c0_lr, p->pe_c0_req, p->phase_init_yh, p->phase_init_yv, p->qseed_preload,
                 p->qseed_op_mode, p->qseed_lut_required ? (ULONG)p->qseed_lut_idx : A740_MPO_LUT_COLD,
                 (ULONG)p->qseed_de_enabled);
    }
}

static VOID DispMpoCommitPlanLocked(
    const A740_MPO_FRAME_PLAN *Plan,
    const A740_MPO_LAYER_STATE Layers[DPU9_MPO_MAX_PLANES],
    BOOLEAN IsPassive
)
{
    A740_MPO_HW_IO io;
    A740_MPO_COMMIT_RESULT cRes;
    ULONG frameBefore = g_IntfTimingValid
                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                      : 0u;
    ULONG ctlFlushBefore = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);

    DispMpoMakeHwIo(&io);
    a740_mpo_commit_plan(&io, Plan, &g_ActiveMpoPlan, g_OrigLm0Op, g_OrigLm1Op, &cRes);
    ULONG frameAfter = g_IntfTimingValid
                     ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                     : frameBefore;
    g_ActiveMpoPlan = *Plan;
    {
        ULONG leftUnpack = 0u, rightUnpack = 0u;
        for (ULONG p = 0u; p < Plan->pipe_count; p++) {
            if (Plan->pipes[p].pipe_id == A740_PIPE_VIG0) {
                leftUnpack = Plan->pipes[p].src_unpack;
            } else if (Plan->pipes[p].pipe_id == A740_PIPE_VIG1) {
                rightUnpack = Plan->pipes[p].src_unpack;
            }
        }
        g_CurLeftUnpack  = leftUnpack;
        g_CurRightUnpack = rightUnpack;
    }
    if (Plan->pipe_count > 0u) {
        g_LastDirectPa = (ULONGLONG)Plan->pipes[0].src0_addr;
        g_LastDirectPitch = Plan->pipes[0].ystride0;
    }

    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        A740_BO *bo = (Layers[l].Enabled && Layers[l].Alloc &&
                             (Plan->layer_visible_mask & (1u << l))) ? Layers[l].Alloc->Bo : NULL;
        ULONG written = cRes.full_reconfig ? cRes.flush_written :
                        (cRes.flush_written & Plan->layer_flush_mask[l]);
        DispNoteConsumer(bo);
        a740_scan_arm(&g_PanelScan[l], bo ? bo->ScanId : 0, ctlFlushBefore, written);
        if (Layers[l].Enabled && Layers[l].Alloc != NULL &&
            (Plan->layer_visible_mask & (1u << l)) != 0u) {
            BOOLEAN hwChg = (BOOLEAN)((cRes.flush_written != 0u) &&
                                      (cRes.full_reconfig != 0u ||
                                       (cRes.layer_flushed_mask & (1u << l)) != 0u));
            ULONG fMask = cRes.full_reconfig ? cRes.flush_written : Plan->layer_flush_mask[l];
            DispMpoRecordLayerCommit(l, Layers[l].PresentId, Layers[l].Alloc->Bo, hwChg,
                                     frameBefore, frameAfter, ctlFlushBefore, fMask, g_IntfTimingValid);
            if (l == 0u) {
                DispRecordCommittedFlip(Layers[0].SegAddr, Layers[0].PresentId,
                                        hwChg, frameAfter, ctlFlushBefore, g_IntfTimingValid);
            }
        } else if (Layers[l].Touched ||
                   (cRes.full_reconfig && (g_MpoActiveScanBo[l] || g_MpoPendingScanBo[l]))) {
            /* CRITICAL WDDM MPO3 RULE: When dxgkrnl disables a plane (Enabled=FALSE), it passes
             * a disable PresentId and waits for DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2
             * to report that LayerIndex + PresentId once hardware stops scanning the old buffer!
             * Never clear Active here or dxgkrnl stalls 2000ms and fires TDR 0x117! */
            BOOLEAN hwChg = (BOOLEAN)(cRes.flush_written != 0u && cRes.full_reconfig != 0u);
            ULONG fMask = cRes.flush_written;
            DispMpoRecordLayerCommit(l, Layers[l].PresentId, NULL, hwChg,
                                     frameBefore, frameAfter, ctlFlushBefore, fMask, g_IntfTimingValid);
        }
    }

    if (g_MpoScanReleaseEvtInit && InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0 &&
        KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }

    if (cRes.full_reconfig) DispLogQseedReconfig(Plan);
    g_MpoHwCommitCount++;
    if (cRes.fast_iflip && cRes.flush_written != 0u) {
        g_MpoFastIflipCount++;
    }
    if (Plan->stage_count >= 2u) {
        g_MpoMultiPlaneCommitCount++;
    }
    g_ScanCount++;
    g_ShadowDirty = TRUE;

    if (IsPassive &&
        (g_MpoHwCommitCount <= 12u ||
         (Plan->stage_count >= 2u && g_MpoMultiPlaneCommitCount <= 8u) ||
         (g_MpoHwCommitCount % 300u) == 0u ||
         InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0)) {
        if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
            InterlockedDecrement(&g_PostCommitDiag);
        }
        ULONG udrCnt = DispReadTop0UdrStatus();
        ULONG scEn = (Plan->pipe_count > 0u && Plan->pipes[0].scaler_en) ? 1u : 0u;
        LogPrint("disp: MPO3 HW commit #%u stages=%u pipes=%u sc=%u iflip=%u(tot=%u) reconfig=%u multiTot=%u fetch=0x%x flush=0x%x top0Udr=0x%x sw=%ld(sk=%ld to=%ld) bf=%ld(fc=%ld ll=%ld lf=%ld)\n",
                 g_MpoHwCommitCount, Plan->stage_count, Plan->pipe_count, scEn,
                 cRes.fast_iflip, g_MpoFastIflipCount, cRes.full_reconfig,
                 g_MpoMultiPlaneCommitCount, Plan->fetch_pipe_active, cRes.flush_written,
                 udrCnt, InterlockedCompareExchange(&g_MpoScanWaitHits, 0, 0),
                 InterlockedCompareExchange(&g_MpoScanWaitSkipped, 0, 0),
                 InterlockedCompareExchange(&g_MpoScanWaitTimeouts, 0, 0),
                 InterlockedCompareExchange(&g_MpoFlush.BusyWaits, 0, 0),
                 InterlockedCompareExchange(&g_MpoFlush.ConflictWaits, 0, 0),
                 InterlockedCompareExchange(&g_MpoFlush.LateLineWaits, 0, 0),
                 InterlockedCompareExchange(&g_MpoFlush.DelayedLatches, 0, 0));
    }
}

/* Zero-copy SM8550 DPU 9.0 QSEED4 (VIG0 + VIG1) hardware scaler for non-native internal panel modes
 * (2560x1600, 2560x1440, 2400x1600, 2160x1440, 1920x1280, 1920x1080, 1280x720, etc. -> 3048x2032).
 * Safe at both DIRQL (AllowPassiveMap=FALSE, try-lock) and PASSIVE_LEVEL (AllowPassiveMap=TRUE). */
static BOOLEAN DispTryQseed4ScaledScanout(
    A740_ALLOCATION *Al,
    ULONG SrcPitch,
    ULONG SrcW,
    ULONG SrcH,
    const A740_PANEL_FLIP *Flip
)
{
    BOOLEAN AllowPassiveMap = (Flip != NULL);
    static ULONG s_QseedFlipCount = 0u;
    ULONG panelW, panelH, outX, outY, outW, outH, iova = 0u;
    RECT srcR, dstR, emptyR = { 0, 0, 0, 0 };
    A740_MPO_PLANE_IN inPlane;
    A740_MPO_FRAME_PLAN plan;
    A740_MPO_HW_IO io;
    A740_MPO_COMMIT_RESULT cRes;
    ULONG frameBefore, ctlFlushBefore;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MpoTopologyVerified || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0 ||
        DispIsTarget0CloneMode()) {
        return FALSE;
    }
    if (Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL || !BoIsWc(Al->Bo)) {
        return FALSE;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    if (a740_rot_needs_sw_transform((ULONG)g_ActiveRotation, SrcW, SrcH, panelW, panelH) ||
        SrcW < 2u || SrcH < 2u || SrcW > SrcPitch / 4u || (SrcW == panelW && SrcH == panelH)) {
        return FALSE;
    }
    if (!DispMpoResolveAllocIova(Al, AllowPassiveMap, &iova)) {
        return FALSE;
    }

    DispComputePanelRect(SrcW, SrcH, panelW, panelH, &outX, &outY, &outW, &outH);
    srcR.left = 0; srcR.top = 0; srcR.right = (LONG)SrcW; srcR.bottom = (LONG)SrcH;
    dstR.left = (LONG)outX; dstR.top = (LONG)outY;
    dstR.right = (LONG)(outX + outW); dstR.bottom = (LONG)(outY + outH);

    DispMpoPopulatePlaneIn(Flip ? Flip->Layer : 0u, Al, &srcR, &dstR, &emptyR, FALSE,
                           (ULONG)D3DDDI_ROTATION_IDENTITY, 0u, 0u,
                           A740_CS_RGB_FULL_G22_P709, iova, &inPlane);
    if (inPlane.format == 0u) {
        inPlane.format = A740_MPO_FMT_X8R8G8B8;
    }
    inPlane.pitch_bytes = SrcPitch;
    if (inPlane.surf_w == 0u) inPlane.surf_w = SrcW;
    if (inPlane.surf_h == 0u) inPlane.surf_h = SrcH;

    if (!a740_mpo_plan_frame(&inPlane, 1u, panelW, panelH,
                             (uint32_t)D3DKMDT_VPPR_IDENTITY, 0u, 0u, 1u, &plan, NULL)) {
        return FALSE;
    }
    KIRQL flipIrql;
    if (!DispTryLockPanel(&flipIrql)) return FALSE;
    DispMpoApplyResetLocked();
    ULONG needMask = a740_mpo_compute_write_flush_mask(&plan, &g_ActiveMpoPlan);
    if (!DispMpoPanelReady() || (Flip ? !DispPanelFlipCurrent(Flip) : (g_MpoActive || g_FlipAlloc != Al)) ||
        (needMask != 0u && !DispPanelCanArmFlush(needMask))) {
        DispUnlockPanel(flipIrql);
        return FALSE;
    }

    frameBefore = g_IntfTimingValid
                ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                : 0u;
    ctlFlushBefore = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);

    DispMpoMakeHwIo(&io);
    a740_mpo_commit_plan(&io, &plan, &g_ActiveMpoPlan, g_OrigLm0Op, g_OrigLm1Op, &cRes);
    DispTrackPanelFlipLocked(Flip, Al->Bo, frameBefore, ctlFlushBefore, cRes.flush_written);
    if (!Flip) {
        DispRecordCommittedFlip(g_FlipAddr, 0ULL, cRes.flush_written != 0u, frameBefore, ctlFlushBefore, TRUE);
    }
    g_ActiveMpoPlan = plan;
    if (plan.pipe_count >= 2u) {
        g_CurLeftUnpack  = plan.pipes[0].src_unpack;
        g_CurRightUnpack = plan.pipes[1].src_unpack;
    }
    if (plan.pipe_count > 0u) {
        g_LastDirectPa = (ULONGLONG)plan.pipes[0].src0_addr;
        g_LastDirectPitch = plan.pipes[0].ystride0;
    }
    g_DirectFlipCount++;
    ULONG qCnt = ++s_QseedFlipCount;
    if (cRes.full_reconfig) DispLogQseedReconfig(&plan);
    DispUnlockPanel(flipIrql);

    if (AllowPassiveMap &&
        (qCnt <= 8u || (qCnt % 120u) == 0u || InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0)) {
        if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
            InterlockedDecrement(&g_PostCommitDiag);
        }
        ULONG udrCnt = DispReadTop0UdrStatus();
        LogPrint("disp: QSEED4 HW scaled flip #%u (%ux%u -> %u,%u %ux%u pitch=%u) iflip=%u reconfig=%u flush=0x%x top0Udr=0x%x\n",
                 qCnt, SrcW, SrcH, outX, outY, outW, outH, SrcPitch,
                 cRes.fast_iflip, cRes.full_reconfig, cRes.flush_written, udrCnt);
    }
    return TRUE;
}

/* The programmed fetch deadline is in INTF pixel-clock ticks (including wide bus).
 * HSYNC_CTL supplies the line period in that same clock domain. */
static BOOLEAN DispPanelCanArmFlushEx(ULONG Mask, BOOLEAN CountWait)
{
    /* All callers hold the flip lock and have checked DispMpoPanelReady. */
    ULONG flush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
    if (flush == MAXULONG || (flush & Mask) != 0u) {
        if (CountWait) InterlockedIncrement(&g_MpoFlush.ConflictWaits);
        return FALSE;
    }
    ULONG line = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
    ULONG htotal = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL) >> 16;
    ULONG fetch = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU9_INTF_PROG_FETCH_START);
    ULONG config = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU9_INTF_CONFIG);
    if (!a740_dpu_can_arm(flush, Mask, line, g_IntfVtotal, htotal, fetch, config)) {
        if (CountWait) InterlockedIncrement(&g_MpoFlush.LateLineWaits);
        return FALSE;
    }
    return TRUE;
}

static BOOLEAN DispPanelCanArmFlush(ULONG Mask)
{
    return DispPanelCanArmFlushEx(Mask, FALSE);
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate multi-plane DPU9 commit / Independent Flip */
static BOOLEAN DispTryImmediateMpoCommit(LONG SnapSeq)
{
    A740_MPO_LAYER_STATE snap[DPU9_MPO_MAX_PLANES];
    LONG observedSeq;
    A740_MPO_PLANE_IN inPlanes[DPU9_MPO_MAX_PLANES];
    A740_MPO_FRAME_PLAN plan;
    ULONG inCnt = 0u;
    ULONG panelW, panelH;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MpoTopologyVerified ||
        !g_IntfTimingValid || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0 ||
        DispIsTarget0CloneMode()) {
        return FALSE;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    if (!DispMpoSnapshotLayers(snap, &observedSeq) || observedSeq != SnapSeq) return FALSE;
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        const A740_MPO_LAYER_STATE *ls = &snap[l];
        ULONG iova = 0u;
        if (!ls->Enabled) continue;
        if (ls->Alloc == NULL || ls->Alloc->Bo == NULL || ls->Alloc->Bo->Mdl == NULL ||
            !BoIsWc(ls->Alloc->Bo) || ls->Alloc->Bo->SubmitPins > 0u) {
            return FALSE;
        }
        if (!MsmTryPresentReady(ls->Alloc)) return FALSE;
        if (!DispMpoResolveAllocIova(ls->Alloc, FALSE, &iova)) {
            return FALSE; /* First flip of a scattered BO needs PASSIVE_LEVEL MDSS IOVA mapping */
        }
        DispMpoPopulatePlaneIn(l, ls->Alloc,
                               &ls->SrcRect, &ls->DstRect, &ls->ClipRect, ls->HasClipRect,
                               ls->Rotation, ls->AlphaBlend, ls->FlipFlags, ls->ColorSpace,
                               iova, &inPlanes[inCnt++]);
    }
    if (inCnt == 0u) {
        return FALSE;
    }
    if (!DispPreparePanelPlanes(inPlanes, inCnt, panelW, panelH)) return FALSE;
    if (!a740_mpo_plan_frame(inPlanes, inCnt, panelW, panelH,
                             (uint32_t)D3DKMDT_VPPR_IDENTITY, 0u, 0u, 1u, &plan, NULL)) {
        return FALSE;
    }
    /* Non-blocking atomic try-lock: safe at DIRQL */
    KIRQL flipIrql;
    if (!DispTryLockPanel(&flipIrql)) {
        return FALSE;
    }
    DispMpoApplyResetLocked();
    ULONG needMask = a740_mpo_compute_write_flush_mask(&plan, &g_ActiveMpoPlan);
    if (!DispMpoPanelReady() || InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) != SnapSeq ||
        (needMask != 0u && !DispPanelCanArmFlush(needMask))) {
        DispUnlockPanel(flipIrql);
        return FALSE;
    }
    InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
    DispMpoCommitPlanLocked(&plan, snap, (BOOLEAN)(flipIrql == PASSIVE_LEVEL));
    InterlockedExchange(&g_MpoLastCommittedSeq, SnapSeq);
    DispUnlockPanel(flipIrql);
    return TRUE;
}

/* The worker owns one immutable snapshot per locked pass. A producer wait
 * unwinds the entire pass. A superseding DDI either commits immediately or
 * kicks a new pass, and the final generation check excludes stale writes. */
static BOOLEAN DispCommitMpoSnapshotPassive(const A740_PANEL_FLIP *Flip, ULONG *OutWaitFence)
{
    const A740_MPO_LAYER_STATE *snap = Flip->Layers;
    A740_MPO_PLANE_IN inPlanes[DPU9_MPO_MAX_PLANES];
    A740_MPO_FRAME_PLAN plan;
    LONG snapSeq = Flip->Seq;
    ULONG inCnt = 0u;
    ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    if (!g_QseedResetPending && snapSeq != 0 &&
        InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0) == snapSeq) return TRUE;
    if (!Flip->Count || !g_ZeroCopyHwVerified || !g_MpoTopologyVerified || !g_IntfTimingValid ||
        !g_MdpVa || !g_DispCcVa || g_LutActive || DispIsTarget0CloneMode()) return FALSE;

    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (snap[l].Enabled && !DispMpoCanScanAlloc(snap[l].Alloc)) return FALSE;
    }
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (!snap[l].Enabled) continue;
        ULONG fence = MsmPresentFence(snap[l].Alloc);
        if (fence && !HwIsFenceDonePublic(fence)) {
            *OutWaitFence = fence;
            return TRUE;
        }
    }

    /* Map MDSS Stage-1 IOVA for all enabled planes & validate geometry */
    if (!g_DispStarted || g_DisplayBlank || g_DispLowPower ||
        !IsG116GateOpenQuiet(g_DispCcVa)) {
        InterlockedExchange(&g_MpoFlush.RetrySeq, snapSeq);
        return TRUE;
    }
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        ULONG iova = 0u;
        if (!snap[l].Enabled) continue;
        if (!DispMpoResolveAllocIova(snap[l].Alloc, TRUE, &iova)) return FALSE;
        DispMpoPopulatePlaneIn(l, snap[l].Alloc,
                               &snap[l].SrcRect, &snap[l].DstRect, &snap[l].ClipRect, snap[l].HasClipRect,
                               snap[l].Rotation, snap[l].AlphaBlend, snap[l].FlipFlags, snap[l].ColorSpace,
                               iova, &inPlanes[inCnt++]);
    }
    if (!DispPreparePanelPlanes(inPlanes, inCnt, panelW, panelH)) return FALSE;
    if (!a740_mpo_plan_frame(inPlanes, inCnt, panelW, panelH,
                             (uint32_t)D3DKMDT_VPPR_IDENTITY, 0u, 0u, 1u, &plan, NULL)) {
        return FALSE;
    }

    /* Recheck power and the actual fetch deadline under the commit lock
     * after every wake. TRUE consumes this work item without letting the
     * single-plane fallback overwrite an outstanding MPO configuration. */
    const ULONGLONG deadline = A740Time100ns() + DispPanelLatchBudget();
    KIRQL flipIrql;
    for (ULONG attempt = 1u; ; ++attempt) {
        KeClearEvent(&g_MpoFlush.Event);
        if (DispTryLockPanel(&flipIrql)) {
            if (!DispPanelFlipCurrent(Flip) ||
                (!g_QseedResetPending && snapSeq != 0 &&
                 InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0) == snapSeq)) {
                DispUnlockPanel(flipIrql);
                return TRUE;
            }
            if (!DispMpoPanelReady()) {
                InterlockedExchange(&g_MpoFlush.RetrySeq, snapSeq);
                DispUnlockPanel(flipIrql);
                return TRUE;
            }
            DispMpoApplyResetLocked();
            ULONG mask = a740_mpo_compute_write_flush_mask(&plan, &g_ActiveMpoPlan);
            if (mask == 0u || DispPanelCanArmFlushEx(mask, attempt == 1u)) {
                InterlockedExchange(&g_MpoFlush.RetrySeq, 0);
                break;
            }
            DispUnlockPanel(flipIrql);
        }
        if (attempt == 1u) InterlockedIncrement(&g_MpoFlush.BusyWaits);
        ULONGLONG now = A740Time100ns();
        if (now >= deadline || attempt == 16u) {
            InterlockedExchange(&g_MpoFlush.RetrySeq, snapSeq);
            return TRUE;
        }
        LARGE_INTEGER cap;
        cap.QuadPart = -(LONGLONG)(deadline - now);
        if (g_MpoFlush.Timer != NULL) {
            EXT_SET_PARAMETERS params;
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            /* A panel DPC or a newer flip normally wakes us first. Bound
             * waits even when WDDM has disabled VSync notifications. */
            (void)ExSetTimer(g_MpoFlush.Timer, cap.QuadPart, 0, &params);
        }
        (void)KeWaitForSingleObject(&g_MpoFlush.Event, Executive, KernelMode, FALSE, &cap);
        if (g_MpoFlush.Timer != NULL) (void)ExCancelTimer(g_MpoFlush.Timer, NULL);
    }
    BOOLEAN firstHwCommit = (BOOLEAN)(g_MpoHwCommitCount == 0u && g_DirectFlipCount == 0u);
    DispMpoCommitPlanLocked(&plan, snap, TRUE);
    InterlockedExchange(&g_MpoLastCommittedSeq, snapSeq);
    DispUnlockPanel(flipIrql);
    if (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) != snapSeq) {
        /* A newer flip arrived while the worker held the commit lock. */
        DispKickScanout();
    }

    if (firstHwCommit && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: MPO3 SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to WC scanout\n", cbFsr);
            return FALSE;
        }
    }
    return TRUE;
}

NTSTATUS DispGetMultiPlaneOverlayCaps(DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    static ULONG mpoCapsLog = 0;
    BOOLEAN isDpOnly;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    isDpOnly = (BOOLEAN)((LONG)A->VidPnSourceId == InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) &&
                         (LONG)A->VidPnSourceId != InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0));

    A->OverlayCaps.Value = 0u;
    if (isDpOnly || !g_MpoTopologyVerified || !g_IntfTimingValid) {
        /* Single-plane fallback. honest single-plane caps (zero conflict with Target 0) */
        A->MaxPlanes = 1u;
        A->MaxRGBPlanes = 1u;
        A->MaxYUVPlanes = 0u;
        A->MaxStretchFactor = 1.0f;
        A->MaxShrinkFactor = 1.0f;
    } else {
        /* Target 0 (Internal 3K Dual-DSI on VIG0+VIG1 + DMA0..5): full 4-plane MPO3 + VSync iFlip.
         * Leave OverlayCaps.Immediate=0 because DPU9 Video-Mode DSI CTL_FLUSH latches strictly on VBlank! */
        A->MaxPlanes = DPU9_MPO_MAX_PLANES;
        A->MaxRGBPlanes = DPU9_MPO_MAX_PLANES;
        A->MaxYUVPlanes = 1u; /* VIG0+VIG1 NV12 CSC10 + QSEED4 */
        A->OverlayCaps.StretchRGB = 1u;
        A->OverlayCaps.StretchYUV = 1u;
        A->OverlayCaps.BilinearFilter = 1u;
        A->MaxStretchFactor = 8.0f;
        A->MaxShrinkFactor = 0.25f;
    }
    if (++mpoCapsLog <= 12u) {
        LogPrint("disp: GetMultiPlaneOverlayCaps src=%u dpOnly=%u -> MaxPlanes=%u RGB=%u YUV=%u caps=0x%x\n",
                 A->VidPnSourceId, isDpOnly ? 1u : 0u,
                 A->MaxPlanes, A->MaxRGBPlanes, A->MaxYUVPlanes, A->OverlayCaps.Value);
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispGetPostCompositionCaps(DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->MaxStretchFactor = 1.0f;
    A->MaxShrinkFactor = 1.0f;
    return STATUS_SUCCESS;
}

NTSTATUS DispCheckMultiPlaneOverlaySupport3(DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    A740_MPO_PLANE_IN t0In[DPU9_MPO_MAX_PLANES];
    ULONG t0OrigIdx[DPU9_MPO_MAX_PLANES];
    ULONG t0Cnt = 0u;
    ULONG dpSeen = 0u;
    UINT t0PanelW, t0PanelH;
    LONG t0Src, t1Src;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->Supported = FALSE;
    A->ReturnInfo.Value = 0u;
    if (A->PlaneCount == 0u || A->PlaneCount > 8u || A->ppPlanes == NULL || A->PostCompositionCount > 0u) {
        return STATUS_SUCCESS;
    }

    t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    t0PanelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    t0PanelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    for (ULONG i = 0u; i < A->PlaneCount; i++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p = A->ppPlanes[i];
        BOOLEAN isDpOnly;
        if (p == NULL || p->VidPnSourceId > 1u) {
            A->ReturnInfo.FailingPlane = i;
            return STATUS_SUCCESS;
        }
        isDpOnly = (BOOLEAN)((LONG)p->VidPnSourceId == t1Src && (LONG)p->VidPnSourceId != t0Src);
        if (isDpOnly) {
            UINT dpW, dpH;
            if (dpSeen != 0u) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
            dpSeen = 1u;
            dpW = (UINT)InterlockedCompareExchange(&g_SrcWidth[p->VidPnSourceId], 0, 0);
            dpH = (UINT)InterlockedCompareExchange(&g_SrcHeight[p->VidPnSourceId], 0, 0);
            if (dpW == 0u || dpH == 0u) {
                dpW = g_DpCommitTiming.h_active ? g_DpCommitTiming.h_active : 1920u;
                dpH = g_DpCommitTiming.v_active ? g_DpCommitTiming.v_active : 1080u;
            }
            if (!a740_mpo3_validate_single_plane(
                    1u, 0u,
                    p->PlaneAttributes.SrcRect.left, p->PlaneAttributes.SrcRect.top,
                    p->PlaneAttributes.SrcRect.right, p->PlaneAttributes.SrcRect.bottom,
                    p->PlaneAttributes.DstRect.left, p->PlaneAttributes.DstRect.top,
                    p->PlaneAttributes.DstRect.right, p->PlaneAttributes.DstRect.bottom,
                    (ULONG)p->PlaneAttributes.Rotation,
                    (ULONG)p->PlaneAttributes.Blend.AlphaBlend,
                    (ULONG)p->PlaneAttributes.Flags.Value,
                    dpW, dpH)) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
        } else {
            const A740_ALLOCATION *al = (const A740_ALLOCATION *)p->hAllocation;
            BOOLEAN hasClip;
            if (!g_MpoTopologyVerified || !g_IntfTimingValid || t0Cnt >= DPU9_MPO_MAX_PLANES) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
            hasClip = (BOOLEAN)(p->PlaneAttributes.ClipRect.right > p->PlaneAttributes.ClipRect.left &&
                                p->PlaneAttributes.ClipRect.bottom > p->PlaneAttributes.ClipRect.top);
            DispMpoPopulatePlaneIn(
                p->LayerIndex, al,
                &p->PlaneAttributes.SrcRect, &p->PlaneAttributes.DstRect,
                &p->PlaneAttributes.ClipRect, hasClip,
                (ULONG)p->PlaneAttributes.Rotation,
                (ULONG)p->PlaneAttributes.Blend.AlphaBlend,
                (ULONG)p->PlaneAttributes.Flags.Value,
                (ULONG)p->PlaneAttributes.ColorSpaceType,
                0u, &t0In[t0Cnt]);
            t0OrigIdx[t0Cnt] = i;
            t0Cnt++;
        }
    }

    if (t0Cnt > 0u) {
        ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
        uint32_t failSub = 0u;
        /* Only software composition uses the full-screen compatibility check.
         * Pre-rotated and scaled hardware planes use the same panel mapping as SetMPO3. */
        if (t0Cnt == 1u &&
            (a740_rot_needs_sw_transform(activeRot, t0In[0].surf_w, t0In[0].surf_h, t0PanelW, t0PanelH) ||
             g_LutActive || DispIsTarget0CloneMode())) {
            LONG t0Idx = (t0Src >= 0 && t0Src <= 1) ? t0Src : 0;
            UINT committedW = (UINT)InterlockedCompareExchange(&g_SrcWidth[t0Idx], 0, 0);
            UINT committedH = (UINT)InterlockedCompareExchange(&g_SrcHeight[t0Idx], 0, 0);
            UINT expectW = committedW ? committedW : t0PanelW;
            UINT expectH = committedH ? committedH : t0PanelH;
            const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p0 = A->ppPlanes[t0OrigIdx[0]];
            if (!a740_mpo3_validate_single_plane(
                    1u, 0u,
                    p0->PlaneAttributes.SrcRect.left, p0->PlaneAttributes.SrcRect.top,
                    p0->PlaneAttributes.SrcRect.right, p0->PlaneAttributes.SrcRect.bottom,
                    p0->PlaneAttributes.DstRect.left, p0->PlaneAttributes.DstRect.top,
                    p0->PlaneAttributes.DstRect.right, p0->PlaneAttributes.DstRect.bottom,
                    (ULONG)p0->PlaneAttributes.Rotation,
                    (ULONG)p0->PlaneAttributes.Blend.AlphaBlend,
                    (ULONG)p0->PlaneAttributes.Flags.Value,
                    expectW, expectH)) {
                A->ReturnInfo.FailingPlane = t0OrigIdx[0];
                return STATUS_SUCCESS;
            }
        } else {
            /* A sole desktop primary can use the software copy path. An
             * overlay promotion requires GPU-coherent, addressable backing
             * on every plane, including identity-bypass deployments. */
            if (t0Cnt >= 2u) {
                for (ULONG k = 0u; k < t0Cnt; k++) {
                    const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *pk = A->ppPlanes[t0OrigIdx[k]];
                    const A740_ALLOCATION *alk = (const A740_ALLOCATION *)pk->hAllocation;
                    if (!g_ZeroCopyHwVerified || !DispMpoCanScanAlloc(alk)) {
                        static LONG s_BackingRejLog = 0;
                        if (InterlockedIncrement(&s_BackingRejLog) <= 16) {
                            LogPrint("disp: CheckMPO3 REJECT backing cnt=%u L%u wc=%u contig=%u stage1=%u\n",
                                     t0Cnt, pk->LayerIndex, alk && BoIsWc(alk->Bo) ? 1u : 0u,
                                     alk && alk->Bo && alk->Bo->Contiguous ? 1u : 0u,
                                     (ULONG)DispMdssSmmuStage1Active());
                        }
                        A->ReturnInfo.FailingPlane = t0OrigIdx[k];
                        return STATUS_SUCCESS;
                    }
                }
            }
            if (!DispPreparePanelPlanes(t0In, t0Cnt, t0PanelW, t0PanelH) ||
                !a740_mpo_plan_frame(t0In, t0Cnt, t0PanelW, t0PanelH,
                                     (uint32_t)D3DKMDT_VPPR_IDENTITY, g_LutActive ? 1u : 0u,
                                     DispIsTarget0CloneMode() ? 1u : 0u,
                                     0u, NULL, &failSub)) {
                static LONG s_MpoRejLog = 0;
                ULONG failOrig = (failSub < t0Cnt) ? t0OrigIdx[failSub] : 0u;
                if (InterlockedIncrement(&s_MpoRejLog) <= 24) {
                    const A740_MPO_PLANE_IN *fp = (failSub < t0Cnt) ? &t0In[failSub] : &t0In[0];
                    LogPrint("disp: CheckMPO3 REJECT cnt=%u failL=%u fmt=0x%x opt=%u cs=%u src=(%d,%d,%d,%d) dst=(%d,%d,%d,%d) rot=%u alpha=%u fl=0x%x\n",
                             t0Cnt, fp->layer_index, fp->format, fp->is_optimal, fp->color_space,
                             fp->src_l, fp->src_t, fp->src_r, fp->src_b,
                             fp->dst_l, fp->dst_t, fp->dst_r, fp->dst_b,
                             fp->rotation, fp->alpha_blend, fp->flip_flags);
                }
                A->ReturnInfo.FailingPlane = failOrig;
                return STATUS_SUCCESS;
            }
            if (t0Cnt >= 2u) {
                static LONG s_MpoAccLog = 0;
                if (InterlockedIncrement(&s_MpoAccLog) <= 24) {
                    const A740_ALLOCATION *a0 = (const A740_ALLOCATION *)A->ppPlanes[t0OrigIdx[0]]->hAllocation;
                    const A740_ALLOCATION *a1 = (const A740_ALLOCATION *)A->ppPlanes[t0OrigIdx[1]]->hAllocation;
                    LogPrint("disp: CheckMPO3 ACCEPT multi-plane cnt=%u L0=(%d,%d,%d,%d fmt=0x%x a=%u wc=%u) L1=(%d,%d,%d,%d fmt=0x%x a=%u wc=%u)\n",
                             t0Cnt,
                             t0In[0].dst_l, t0In[0].dst_t, t0In[0].dst_r, t0In[0].dst_b, t0In[0].format, t0In[0].alpha_blend,
                             (a0 && a0->Bo && BoIsWc(a0->Bo)) ? 1u : 0u,
                             t0In[1].dst_l, t0In[1].dst_t, t0In[1].dst_r, t0In[1].dst_b, t0In[1].format, t0In[1].alpha_blend,
                             (a1 && a1->Bo && BoIsWc(a1->Bo)) ? 1u : 0u);
                }
            }
        }
    }

    A->Supported = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVidPnSourceAddressWithMultiPlaneOverlay3(DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    A740_ALLOCATION *primaryAlloc = NULL;
    PHYSICAL_ADDRESS primaryAddr = { 0 };
    ULONGLONG primaryPresentId = 0ULL;
    ULONG primaryLayerId = 0u;
    ULONG i, enabledCount = 0u;
    ULONG layerIds[4] = { 0, 1, 2, 3 };
    ULONGLONG presentIds[4] = { 0, 0, 0, 0 };
    BOOLEAN forTgt0, forTgt1, needKick = FALSE;

    if (A == NULL || A->ppPlanes == NULL || A->PlaneCount == 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    A->OutputFlags.Value = 0u;

    for (i = 0; i < A->PlaneCount; i++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
        if (p == NULL) continue;
        p->OutputFlags.Value = 0u;
        if (!p->InputFlags.Enabled) continue;
        if (enabledCount < 4u) {
            layerIds[enabledCount] = p->LayerIndex;
            presentIds[enabledCount] = p->PresentId;
        }
        enabledCount++;
        if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
            DispNoteTarget((A740_ALLOCATION *)p->ppContextData[0]->hAllocation);
            if (primaryAlloc == NULL || p->LayerIndex == 0u) {
                primaryAlloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                primaryAddr = p->ppContextData[0]->SegmentAddress;
                primaryPresentId = p->PresentId;
                primaryLayerId = p->LayerIndex;
            }
        }
    }

    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    /* Update Target 1 (DP) first so Clone mode never skips DP when Target 0 takes the immediate flip fast-path */
    if (forTgt1) {
        if (enabledCount > 0u) {
            ULONG cnt = (enabledCount > 4u) ? 4u : enabledCount;
            for (i = 0; i < cnt; i++) {
                g_DpMpoLayerIds[i] = layerIds[i];
                g_DpMpoPresentIds[i] = presentIds[i];
            }
            g_DpMpoLayerIds[0] = primaryLayerId;
            InterlockedExchange(&g_DpMpoPlaneCount, (LONG)cnt);
            InterlockedExchange(&g_DpMpoActive, 1);
        }
        if (primaryAlloc != NULL) {
            LONG dpFlips = InterlockedIncrement(&g_DpMpoFlipCount);
            g_DpFlipAddr = primaryAddr;
            InterlockedExchange64(&g_DpMpoPendingPresentId, (LONG64)primaryPresentId);
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, primaryAlloc);
            InterlockedExchange(&g_DpVisible, 1);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && (dpFlips <= 8 || (dpFlips % 300) == 0)) {
                LogPrint("disp: DP MPO3 flip #%ld src=%u planes=%u/%u alloc=%p addr=0x%llx pid=%llu\n",
                         dpFlips, A->VidPnSourceId, enabledCount, A->PlaneCount, primaryAlloc,
                         (ULONGLONG)primaryAddr.QuadPart, primaryPresentId);
            }
            if (!DispTryImmediateDpDirectFlip(primaryAlloc, primaryAddr, primaryPresentId)) {
                InterlockedExchange(&g_DpScanPending, 1);
                needKick = TRUE;
            }
        }
    }

    if (forTgt0) {
        ULONG activeTotal = 0u;
        /* Update per-layer Target 0 state under lock-free seqlock (DIRQL-safe!).
         * Supports BOTH full-snapshot multi-plane updates AND partial single-layer Independent Flips
         * (where dxgkrnl passes only the flipping LayerIndex while unchanged layers remain active). */
        InterlockedIncrement(&g_MpoLayerSeq); /* odd = writer active */
        KeMemoryBarrier();
        for (i = 0u; i < A->PlaneCount; i++) {
            DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
            if (p == NULL || p->LayerIndex >= DPU9_MPO_MAX_PLANES) continue;
            A740_MPO_LAYER_STATE *ls = &g_MpoLayers[p->LayerIndex];
            ls->Touched = TRUE;
            ls->PresentId = p->PresentId; /* Preserve disable PresentId too (required by WDDM MPO3!) */
            ls->InputFlags = p->InputFlags.Value;
            if (!p->InputFlags.Enabled) {
                ls->Enabled = FALSE;
                ls->Alloc = NULL;
            } else {
                ls->Enabled = TRUE;
                if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
                    if (p->ppContextData[0]->hAllocation != NULL) {
                        ls->Alloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                    }
                    ls->SegAddr = p->ppContextData[0]->SegmentAddress;
                }
                ls->SrcRect     = p->PlaneAttributes.SrcRect;
                ls->DstRect     = p->PlaneAttributes.DstRect;
                ls->ClipRect    = p->PlaneAttributes.ClipRect;
                ls->HasClipRect = (BOOLEAN)(p->PlaneAttributes.ClipRect.right > p->PlaneAttributes.ClipRect.left &&
                                            p->PlaneAttributes.ClipRect.bottom > p->PlaneAttributes.ClipRect.top);
                ls->Rotation    = (ULONG)p->PlaneAttributes.Rotation;
                ls->AlphaBlend  = (ULONG)p->PlaneAttributes.Blend.AlphaBlend;
                ls->FlipFlags   = (ULONG)p->PlaneAttributes.Flags.Value;
                ls->ColorSpace  = (ULONG)p->PlaneAttributes.ColorSpaceType;
            }
        }
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            if (g_MpoLayers[l].Enabled) activeTotal++;
        }
        InterlockedExchange(&g_MpoPlaneCount, (LONG)activeTotal);
        InterlockedExchange(&g_MpoActive, 1);
        if (primaryAlloc != NULL) {
            g_FlipAddr = primaryAddr;
            InterlockedExchange64(&g_MpoPendingPresentId, (LONG64)primaryPresentId);
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, primaryAlloc);
        }
        KeMemoryBarrier();
        LONG curSeq = InterlockedIncrement(&g_MpoLayerSeq); /* even = stable */
        if (activeTotal > 0u) {
            LONG mpoFlips = InterlockedIncrement(&g_MpoFlipCount);
            InterlockedIncrement(&g_FlipCount);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && (mpoFlips <= 12 || (mpoFlips % 300) == 0)) {
                LogPrint("disp: MPO3 flip #%ld src=%u in=%u active=%u alloc=%p pid=%llu\n",
                         mpoFlips, A->VidPnSourceId, A->PlaneCount, activeTotal, primaryAlloc, primaryPresentId);
            }
            if (!DispTryImmediateMpoCommit(curSeq)) {
                needKick = TRUE;
            }
        } else {
            /* The passive worker unstages the old planes before completing the disable IDs. */
            needKick = TRUE;
        }
    }

    if (needKick && g_DispStarted) {
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            InterlockedExchange(&g_ScanPending, 1);
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    /* Also covers a software-only replacement and DIRQL commits. */
    MsmNotifyScanout();
    return STATUS_SUCCESS;
}

NTSTATUS DispSetPanelStretchFill(ULONG StretchFill, BOOLEAN Persist)
{
    ULONG val = StretchFill ? 1u : 0u;
    if (Persist) {
        NTSTATUS st = DispSavePanelStretchReg(val);
        if (!NT_SUCCESS(st)) return st;
    }
    LONG prev = InterlockedExchange(&g_PanelStretchFill, (LONG)val);
    if (g_DispStarted && (ULONG)prev != val) {
        DispInvalidateQseed();
        g_Tgt0LastScaledSrcW = 0u;
        g_Tgt0LastScaledSrcH = 0u;
        g_ShadowDirty = TRUE;
        DispKickScanout();
        LogPrint("disp: PanelStretchFill -> %u (persist=%u)\n", val, Persist ? 1u : 0u);
    }
    return STATUS_SUCCESS;
}
