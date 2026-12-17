#!/usr/bin/env python3
"""Exercise the display commit lock and CPU scanout with simulated interrupts."""
from kernel_host import SRC, routine, run_host_test


MODEL = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define TRUE 1
#define FALSE 0
#define VOID void
#define PASSIVE_LEVEL 0
#define DISPATCH_LEVEL 2
#define MAXULONG UINT32_MAX
#define Executive 0
#define KernelMode 0
#define min(a,b) ((a)<(b)?(a):(b))
#include "disp_flip_sync.h"
#include "disp_mpo.c"
#include "../mdp_scanout.h"
#define InterlockedCompareExchange(p,a,b) __sync_val_compare_and_swap(p,b,a)
#define InterlockedCompareExchange64 InterlockedCompareExchange
#define InterlockedCompareExchangePointer InterlockedCompareExchange
#define InterlockedExchange(p,v) __atomic_exchange_n(p,v,__ATOMIC_SEQ_CST)
#define InterlockedExchange64 InterlockedExchange
#define InterlockedExchangePointer InterlockedExchange
#define InterlockedIncrement(p) __sync_add_and_fetch(p,1)
#define InterlockedDecrement(p) __sync_sub_and_fetch(p,1)
#define RtlCopyMemory memcpy
#define D3DDDI_ROTATION_IDENTITY 1
#define D3DKMDT_VPPR_IDENTITY 1
#define MDSS_IOVA_SLOT_BYTES (64u<<20)
#define SHENG_FB_WIDTH 3200
#define SHENG_FB_HEIGHT 2136
#define IO_NO_INCREMENT 0
#define KeStallExecutionProcessor(n) ((void)(n))
typedef unsigned int KIRQL, ULONG, BOOLEAN, UINT;
typedef int32_t LONG, NTSTATUS;
typedef int64_t LONG64;
typedef struct { LONG left,top,right,bottom; } RECT;
typedef struct {
    ULONG Contiguous,ScatteredWc,OwnerAsid,IsCompositorBo;
    ULONG MdssIova,PresentedDwmSubmitSeq;
    uint64_t Size,ScanId;
    void *Mdl;
} A740_BO;
typedef struct {
    A740_BO *Bo;
    struct { ULONG width,height,format,pitch,bo_offset,reserved[4]; } Desc;
    uint64_t Size;
} A740_ALLOCATION;
static int BoIsWc(const A740_BO *bo) {return bo && (bo->Contiguous || bo->ScatteredWc);}
static void MsmNotifyCompositorFlip(void) {assert(0);}
typedef uint64_t ULONGLONG;
typedef int64_t LONGLONG;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;

typedef void *PVOID;
typedef uintptr_t *PMDL;
typedef size_t SIZE_T;
#define PAGE_SHIFT 12
#define ROUND_TO_PAGES(b) (((b)+4095u)&~(SIZE_T)4095u)
#define MmGetMdlPfnArray(mdl) (mdl)
#define RtlZeroMemory(p,n) memset(p,0,n)
#define NT_ASSERT assert
#define KeMemoryBarrier() ((void)0)
static void LogPrint(const char *msg,...) {(void)msg;}
#define MmWriteCombined 1
#define NormalPagePriority 2
#define MdlMappingNoExecute 4
static KIRQL level;
static unsigned g_MdssSmmuActive=1, stage1, failStep, allocations, contiguousFrees, scatterFrees;
static uintptr_t pfn=0x90000;
static unsigned char pixels[8192];
static BOOLEAN DispMdssSmmuStage1Active(void) {return stage1;}
static PMDL TgAllocContiguousMdl(SIZE_T n,PVOID *va) {
    assert(!level && !stage1 && n==sizeof(pixels));
    ++allocations;
    if(failStep==1) return NULL;
    *va=memset(pixels,0,n);
    return &pfn;
}
static PMDL TgAllocScatteredWcMdl(SIZE_T n) {
    assert(!level && stage1 && n==sizeof(pixels));
    ++allocations;
    return failStep==1 ? NULL : &pfn;
}
static PVOID MmMapLockedPagesSpecifyCache(PMDL m,int mode,int wc,PVOID p,int bug,int flags) {
    assert(m==&pfn && !mode && wc==1 && !p && !bug && flags==6);
    return failStep==2 ? NULL : pixels;
}
static ULONG DispMdssMapMdl(PMDL m,SIZE_T n,int coherent) {
    assert(stage1 && m==&pfn && n==sizeof(pixels) && !coherent);
    return failStep==3 ? 0 : 0x41000000;
}
static void TgFreeContiguousMdl(PMDL m,PVOID va,SIZE_T n) {
    assert(m==&pfn && va==pixels && n==sizeof(pixels));
    ++contiguousFrees;
}
static void TgFreePhysicalMdl(PMDL m,PVOID va) {
    assert(m==&pfn && va==(failStep==2 ? NULL : pixels));
    ++scatterFrees;
}
static int g_DirectFlipLock,g_VsyncLock;
static unsigned owner, attempts, releases, rearmAt, replaceAt;
static KIRQL KeGetCurrentIrql(void) { return level; }
static void KeRaiseIrql(KIRQL next, KIRQL *prev) {
    assert(next>level);
    *prev=level;
    level=next;
}
static void KeLowerIrql(KIRQL before) {
    assert(level==DISPATCH_LEVEL && before<level);
    level=before;
}
static BOOLEAN KeTryToAcquireSpinLockAtDpcLevel(int *l) {
    assert(l==&g_DirectFlipLock && level>=DISPATCH_LEVEL);
    attempts++;
    if (*l) return FALSE;
    *l=1;
    owner=level;
    return TRUE;
}
static void KeReleaseSpinLockFromDpcLevel(int *l) {
    assert(*l && level==owner);
    *l=0;
    releases++;
}
static void KeAcquireSpinLock(int *l,KIRQL *prev) {
    assert(level==PASSIVE_LEVEL);
    KeRaiseIrql(DISPATCH_LEVEL,prev);
    if(l==&g_VsyncLock) {assert(!*l && !g_DirectFlipLock);*l=1;return;}
    assert(KeTryToAcquireSpinLockAtDpcLevel(l));
}
static void KeReleaseSpinLock(int *l,KIRQL prev) {
    assert(l==&g_VsyncLock && *l);
    *l=0;
    KeLowerIrql(prev);
}
static unsigned *g_MdpVa=&owner,*g_DispCcVa=&attempts;
static const unsigned g_ActiveCtlOff=DPU_CTL0_OFFSET,g_ActiveFlushMask=0x307;
enum { DPU_INTF_FRAME_COUNT_REG=DPU_INTF_FRAME_CNT,D3DDDIFMT_X8R8G8B8=22 };
static struct { int Initialized, Event; LONG RetrySeq,StageRetrySeq,DroppedSeq,DelayedLatches; } g_MpoFlush={.Initialized=1};
typedef LARGE_INTEGER PHYSICAL_ADDRESS;
static PHYSICAL_ADDRESS g_FlipAddr={123}, g_CommittedFlipAddr,g_LatchedFlipAddr;
static LONG g_MpoActive, g_TargetHz=120, g_MpoSeqGen, g_MpoFlushPendingSeq;
static LONG g_MpoFlushFrameCount,g_MpoFlushNeedsHwCheck,g_MpoScanReleased;
static LONG64 g_MpoCommittedPresentId,g_MpoLatchedPresentId;
static int g_IntfTimingValid=1,g_DispStarted=1,g_DisplayBlank,g_DispLowPower;
static int g_MpoScanReleaseEvtInit=1,g_MpoScanReleaseEvt,g_ScanDpc;
static LONG g_ScanPending,g_VsyncEnabled=1,g_ShadowDirty;
static LONG g_MpoScanWaitHits,g_MpoScanWaiters,g_MpoScanWaitSkipped,g_MpoScanWaitTimeouts;
static LONGLONG timerDue,*g_MpoScanWaitTimer=&timerDue;
typedef struct {int NoWakeTolerance;} EXT_SET_PARAMETERS;
#define ExInitializeSetTimerParameters(p) ((p)->NoWakeTolerance=1)
static void ExSetTimer(LONGLONG *timer,LONGLONG due,int period,EXT_SET_PARAMETERS *params) {
    assert(g_VsyncLock && !period && !params->NoWakeTolerance);
    *timer=due;
}
static int g_DpActive,g_DpVisible,g_DpScanPending;
static A740_BO *g_DpPendingScanBo,*g_DpActiveScanBo;
static A740_SCAN_SLOT g_PanelScan[DPU9_MPO_MAX_PLANES];
static void KeSetEvent(int *e,int boost,int wait) {assert(!boost&&!wait && level<=2);*e=1;}
static void KeInsertQueueDpc(int *dpc,void *a,void *b) {assert(!a && !b);++*dpc;}
static struct { ULONG Pitch; LARGE_INTEGER PhysicAddress; ULONG Width,Height; }
    g_PostInfo={12800,{0x80000000},3200,2136};
static uint64_t ticks,g_LastDirectPa;
static LONG64 g_MpoPendingPresentId;
static ULONG flush, waits, clearAt, g_LastDirectPitch, writes, lastPa;
static A740_ALLOCATION current;
static A740_ALLOCATION *g_FlipAlloc=&current;
static int ready=1, canArm=1, gate=1;
static ULONGLONG A740Time100ns(void) { return ticks; }
static int IsG116GateOpenQuiet(unsigned *base) {assert(base==g_DispCcVa);return gate;}
static ULONG MmioR32(unsigned *base,unsigned addr) {
    assert(base==g_MdpVa);
    if(addr==g_ActiveCtlOff+DPU_CTL_FLUSH) return flush;
    assert(addr==DPU_INTF1_OFFSET+DPU_INTF_FRAME_COUNT_REG);
    return 77;
}
static void KeClearEvent(int *e) { *e=0; }
static void scanWaitWake(void);
static int KeWaitForSingleObject(int *e,int reason,int mode,int alert,LARGE_INTEGER *to) {
    assert(!reason && !mode && !alert);
    assert(!level && !g_DirectFlipLock && !g_VsyncLock && to->QuadPart<0);
    if (e==&g_MpoScanReleaseEvt) {
        assert(g_MpoScanWaiters==1 && timerDue==to->QuadPart);
        /* Frequent unrelated wakes must not consume a fixed iteration budget. */
        ticks+=min((ULONGLONG)-timerDue,5000u);
        scanWaitWake();
        return 0;
    }
    assert(e==&g_MpoFlush.Event);
    ticks-=to->QuadPart;
    if(waits+1==rearmAt) canArm=1;
    if(waits+1==replaceAt) ++g_MpoPendingPresentId;
    if(++waits==clearAt) flush=0;
    return 0;
}
static int KeDelayExecutionThread(int mode,int alert,LARGE_INTEGER *to) {
    assert(!mode && !alert && !g_MpoFlush.Initialized && !level && to->QuadPart<0);
    ticks-=to->QuadPart;
    flush=0;
    return 0;
}
static int IsG116GateOpen(unsigned *base,int log) {assert(!log);return IsG116GateOpenQuiet(base);}
static int DispMpoPanelReady(void) {return ready;}
static int DispPanelCanArmFlush(ULONG mask) {
    assert(g_DirectFlipLock && (mask&g_ActiveFlushMask)==g_ActiveFlushMask);
    return canArm;
}
static LONG g_Tgt0SrcId,g_Tgt1SrcId=-1,g_ActiveRotation=1,g_SrcWidth[2],g_SrcHeight[2];
static int g_MpoTopologyVerified=1,g_ZeroCopyHwVerified=1,g_LutActive;
static struct { UINT h_active,v_active; } g_DpCommitTiming;
enum { STATUS_INVALID_PARAMETER=-1,STATUS_SUCCESS=0 };
typedef struct {
    UINT VidPnSourceId,LayerIndex;
    A740_ALLOCATION *hAllocation;
    struct {
        RECT SrcRect,DstRect,ClipRect;
        ULONG Rotation,ColorSpaceType;
        struct { ULONG AlphaBlend; } Blend;
        struct { ULONG Value; } Flags;
    } PlaneAttributes;
} DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2;
typedef struct {
    UINT Supported,PlaneCount,PostCompositionCount;
    DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 **ppPlanes;
    struct { ULONG Value,FailingPlane; } ReturnInfo;
} DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3;
#define DispIsTarget0CloneMode() FALSE
#define DispIsTarget0ScaledMode() FALSE
#define DispRemapScaledMpoPlaneToPanel(p,w,h) FALSE
#define DispGetPanelStretchFill() 0u
"""

RESTORE = r"""
static A740_MPO_FRAME_PLAN g_ActiveMpoPlan;
static A740_MPO_LUT_CACHE g_QseedLutCache;
static LONG g_QseedResetPending;
static ULONG g_RightUsesSrcXy=1,g_OrigLm0Op,g_OrigLm1Op;
static ULONG g_OrigLeftUnpack,g_OrigRightUnpack,g_CurLeftUnpack,g_CurRightUnpack;
static ULONG g_LeftSsppOff=DPU_SSPP_VIG0_OFFSET,g_RightSsppOff=DPU_SSPP_VIG1_OFFSET;
static ULONG regWrites,lastMask;
static void MmioW32(void *base,ULONG addr,ULONG value) {
    assert(g_DirectFlipLock && base==g_MdpVa);
    ++regWrites;
    if(addr==g_LeftSsppOff+DPU_SSPP_SRC0_ADDR) lastPa=value;
    if(addr==g_RightSsppOff+DPU_SSPP_SRC0_ADDR) assert(value==lastPa);
    if(addr==g_LeftSsppOff+DPU_SSPP_SRC_YSTRIDE0) assert(value==12800);
    if(addr==g_ActiveCtlOff+DPU_CTL_FLUSH) {
        ++writes;
        lastMask=value;
    }
}
static void DispMpoMakeHwIo(A740_MPO_HW_IO *io) {
    *io=(A740_MPO_HW_IO){g_MdpVa,NULL,MmioW32,&g_QseedLutCache};
}
"""

CASES = r"""
static ULONGLONG copyDone,latchAt;
static void scanWaitWake(void) {
    if(copyDone && ticks>=copyDone) {
        A740_PANEL_FLIP flip;
        assert(DispSnapshotPanelFlip(&flip) && DispFlipCpuBuffer(&flip,42));
        flush=3;
        copyDone=0;
    }
    if(ticks>=latchAt) flush=0;
}
static void waitCases(A740_BO *front) {
    KIRQL irql;
    A740_PANEL_FLIP flip;
    for(g_TargetHz=30;g_TargetHz<=120;g_TargetHz*=2) {
        g_MpoLayerSeq+=2;
        assert(DispSnapshotPanelFlip(&flip));
        KeAcquireSpinLock(&g_DirectFlipLock,&irql);
        DispTrackPanelFlipLocked(&flip,front,77,0,3);
        DispPanelUpdateLatchesLocked(TRUE);
        DispUnlockPanel(irql);
        assert(g_MpoActiveScanBo[1]==front);
        g_MpoLayerSeq+=2;
        g_MpoLayers[1].PresentId++;
        /* A producer wait and CPU copy, with two missed refresh boundaries. */
        copyDone=ticks+200000u;
        latchAt=copyDone+2u*a740_panel_frame_ticks(g_TargetHz);
        DispWaitBoNotScanning(front,25,FALSE);
        assert(ticks>=latchAt && !g_MpoScanWaitTimeouts && !g_MpoScanWaiters);
        assert(!g_MpoActiveScanBo[1] && !g_MpoLayerLatch[1].FlushPendingSeq);
        assert(g_MpoLayerLatch[1].LatchedPresentId==(LONG64)g_MpoLayers[1].PresentId);
    }
    assert(g_MpoScanWaitHits==3);
    g_TargetHz=120;
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip));
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispTrackPanelFlipLocked(&flip,front,77,0,3);
    DispPanelUpdateLatchesLocked(TRUE);
    DispUnlockPanel(irql);
    g_MpoLayerSeq+=2;
    copyDone=ticks+150000u;
    latchAt=UINT64_MAX;
    ULONGLONG start=ticks;
    DispWaitBoNotScanning(front,25,FALSE);
    assert(ticks-start==a740_scanout_wait_budget(25,120,1) && g_MpoScanWaitTimeouts==1);
    assert(g_MpoActiveScanBo[1]==front && g_MpoLayerLatch[1].FlushPendingSeq);
    assert(!g_MpoLayerLatch[1].MissedVblanks && !g_MpoScanWaiters);
    flush=0;
    DispWaitBoNotScanning(front,25,FALSE);
    assert(!g_MpoActiveScanBo[1] && g_MpoScanWaitHits==4);
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispTrackPanelFlipLocked(&flip,front,77,0,3);
    DispPanelUpdateLatchesLocked(TRUE);
    DispTrackPanelFlipLocked(&flip,front,77,0,3);
    assert(g_MpoActiveScanBo[1] && g_MpoPendingScanBo[1] && g_MpoLastCommittedSeq);
    DispResetPanelOwnershipLocked();
    DispUnlockPanel(irql);
    assert(!g_MpoActiveScanBo[1] && !g_MpoPendingScanBo[1] && !g_MpoLastCommittedSeq);
    assert(!g_MpoActiveScanOwnerAsid[1] && !g_MpoPendingScanOwnerAsid[1]);
    assert(!g_MpoLayerLatch[1].FlushPendingSeq && !a740_scan_owns(&g_PanelScan[1],front->ScanId));
    assert(!g_MpoFlushPendingSeq && !g_MpoFlush.DroppedSeq && !g_MpoFlush.StageRetrySeq);
    assert(DispSnapshotPanelFlip(&flip) && flip.Alloc->Bo==front);
    puts("PASS: V1 waits at 30/60/120 Hz, early wakes, NULL replacement and stuck flush");
}
static void allocationCases(void) {
    assert(!DispCpuStageEnsure(0));
    level=2;
    assert(!DispCpuStageEnsure(4097));
    level=0;
    g_MdssSmmuActive=0;
    assert(!DispCpuStageEnsure(4097) && !allocations);
    g_MdssSmmuActive=1;
    for(unsigned scatter=0;scatter<=1;scatter++) {
        stage1=scatter;
        for(failStep=1;failStep<=(scatter?3u:1u);failStep++) {
            unsigned before=allocations;
            assert(!DispCpuStageEnsure(4097));
            assert(!DispCpuStageEnsure(4097) && allocations==before+1);
            DispCpuStageFree();
            assert(!g_CpuStage.Mdl && !g_CpuStage.Bytes && !g_CpuStage.Va);
        }
        failStep=0;
        memset(pixels,123,sizeof(pixels));
        assert(DispCpuStageEnsure(4097) && g_CpuStage.Scattered==scatter);
        assert(g_CpuStage.Address==(scatter ? 0x41000000u : 0x90000000u));
        assert(g_CpuStage.Va==pixels && pixels[0]==0 && pixels[8191]==0);
        unsigned before=allocations;
        assert(DispCpuStageEnsure(4097) && before==allocations);
        stage1=0;
        DispCpuStageFree();
        DispCpuStageFree();
        assert(!g_CpuStage.Mdl && !g_CpuStage.Bytes && !g_CpuStage.Address);
    }
    assert(contiguousFrees==1 && scatterFrees==3);
}
static void mpoCases(void) {
    RECT full={0,0,3200,2136};
    A740_BO top={.Contiguous=1,.Mdl=&top,.Size=27340800,.ScanId=1,.OwnerAsid=7};
    A740_BO bottom={.ScatteredWc=1,.Mdl=&bottom,.Size=27340800,.ScanId=2,.OwnerAsid=8};
    A740_ALLOCATION ui={&top,{3200,2136,21,12800,0,{0}},27340800};
    A740_ALLOCATION game={&bottom,{3200,2136,32,12800,0,{0}},27340800};
    DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 overlay={
        .hAllocation=&ui,.PlaneAttributes={.SrcRect=full,.DstRect=full,.Rotation=1,.Blend={1}}};
    DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 primary={
        .LayerIndex=1,.hAllocation=&game,.PlaneAttributes={.SrcRect=full,.DstRect=full,.Rotation=1}};
    DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *planes[]={&overlay,&primary};
    DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 check={.PlaneCount=2,.ppPlanes=planes};
    stage1=0;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && !check.Supported && check.ReturnInfo.FailingPlane==1);
    planes[0]=&primary;
    planes[1]=&overlay;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && !check.Supported && check.ReturnInfo.FailingPlane==0);
    planes[0]=&overlay;
    planes[1]=&primary;
    bottom.MdssIova=0x41000000;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && check.Supported);
    bottom.MdssIova=0;
    stage1=1;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && check.Supported);
    bottom.ScatteredWc=0;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && !check.Supported);
    stage1=0;
    check.PlaneCount=1;
    check.ppPlanes=planes+1;
    assert(!DispCheckMultiPlaneOverlaySupport3(&check) && check.Supported);

    g_MpoActive=1;
    g_MpoLayerSeq=8;
    g_FlipAlloc=&ui;
    g_MpoLayers[0]=(A740_MPO_LAYER_STATE){.Enabled=1,.Touched=1,.Alloc=&ui,.SrcRect=full,
        .DstRect=full,.Rotation=1,.AlphaBlend=1,.PresentId=11};
    g_MpoLayers[1]=(A740_MPO_LAYER_STATE){.Enabled=1,.Touched=1,.Alloc=&game,.SrcRect=full,
        .DstRect=full,.Rotation=1,.PresentId=22,.SegAddr={456}};
    g_MpoLayers[3]=(A740_MPO_LAYER_STATE){.Touched=1,.PresentId=33};
    A740_PANEL_FLIP flip;
    assert(DispSnapshotPanelFlip(&flip) && flip.Alloc==&game && flip.Layer==1 && flip.Count==2);
    assert(flip.Addr.QuadPart==456 && flip.PresentId==22);
    g_MpoLayers[1].AlphaBlend=1;
    assert(DispSnapshotPanelFlip(&flip) && !flip.Alloc);
    g_MpoLayers[1].AlphaBlend=0;
    g_MpoLayers[1].HasClipRect=1;
    g_MpoLayers[1].ClipRect=(RECT){0,0,300,500};
    assert(DispSnapshotPanelFlip(&flip) && !flip.Alloc);
    g_MpoLayers[1].HasClipRect=0;
    assert(DispSnapshotPanelFlip(&flip));
    g_MpoLayerSeq+=2; /* overlay-only replacement, unchanged game pointer and ID */
    assert(!DispFlipCpuBuffer(&flip,42) && writes==2);
    DispAbortPanelStage(&flip);
    assert(g_ShadowDirty && !g_MpoFlush.RetrySeq && !g_MpoFlush.DroppedSeq);
    assert(DispSnapshotPanelFlip(&flip));

    KIRQL irql;
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispPanelUpdateLatchesLocked(TRUE);
    DispTrackPanelFlipLocked(&flip,&bottom,77,0,3);
    DispPanelUpdateLatchesLocked(TRUE);
    DispUnlockPanel(irql);
    assert(!g_MpoActiveScanBo[0] && g_MpoActiveScanBo[1]==&bottom);
    assert(g_MpoActiveScanOwnerAsid[1]==8 && g_MpoLayerLatch[3].LatchedPresentId==33);
    g_MpoLayerSeq+=2;
    g_MpoLayers[0].PresentId++;
    g_MpoLayers[1].PresentId++;
    g_MpoLayers[3].PresentId++;
    assert(DispSnapshotPanelFlip(&flip));
    assert(DispFlipCpuBuffer(&flip,42));
    assert(g_MpoLastCommittedSeq==12 && !g_MpoFlush.RetrySeq);
    assert(!g_MpoPendingScanBo[1] && g_MpoActiveScanBo[1]==&bottom);
    BOOLEAN diff,skip,replacing;
    flush=3;
    assert(DispIsBoScanningWithFlipInFlight(&bottom,1,&diff,&skip,&replacing));
    assert(diff && replacing && !skip && g_MpoLayerLatch[1].LatchedPresentId==22);
    assert(g_PanelScan[1].mask==0x307 && a740_scan_owns(&g_PanelScan[1],2));
    flush=0;
    assert(!DispIsBoScanningWithFlipInFlight(&bottom,0,&diff,&skip,&replacing));
    assert(!g_MpoActiveScanBo[1] && !g_MpoActiveScanOwnerAsid[1] && g_LatchedFlipAddr.QuadPart==456);
    assert(g_MpoLayerLatch[0].LatchedPresentId==12 && g_MpoLayerLatch[1].LatchedPresentId==23);
    assert(g_MpoLayerLatch[3].LatchedPresentId==34 && g_MpoLayerLatch[3].Active);

    /* A dropped copy acknowledges IDs without retiring the actual front. */
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispTrackPanelFlipLocked(&flip,&bottom,77,0,3);
    DispUnlockPanel(irql);
    g_MpoLayerSeq+=2;
    g_MpoLayers[0].PresentId=55;
    assert(DispSnapshotPanelFlip(&flip));
    flush=3;
    DispAbortPanelStage(&flip);
    assert(g_MpoFlush.RetrySeq==flip.Seq && !g_MpoFlush.DroppedSeq);
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispPanelUpdateLatchesLocked(TRUE);
    DispUnlockPanel(irql);
    assert(!g_MpoFlush.RetrySeq && g_ScanPending && g_ScanDpc==1);
    g_ScanPending=0;
    DispAbortPanelStage(&flip);
    assert(g_MpoFlush.DroppedSeq==flip.Seq && !g_MpoFlush.RetrySeq && g_MpoLastCommittedSeq==12);
    assert(g_MpoPendingScanBo[1]==&bottom && g_MpoLayerLatch[0].LatchedPresentId==12);
    flush=0;
    assert(DispIsBoScanningWithFlipInFlight(&bottom,0,&diff,&skip,&replacing));
    assert(g_MpoActiveScanBo[1]==&bottom && g_MpoLayerLatch[0].LatchedPresentId==55);
    assert(!replacing && !diff);
    DispWaitBoNotScanning(&bottom,25,TRUE);
    assert(g_MpoScanWaitSkipped==1 && !g_MpoScanWaitHits);
    DispAcknowledgePanelFlip(&flip);
    assert(!g_MpoActiveScanBo[0] && g_MpoActiveScanBo[1]==&bottom);
    g_MpoLayers[0].Enabled=0;
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip) && flip.Count==1 && flip.Alloc==&game);
    assert(DispFlipCpuBuffer(&flip,0) && g_MpoLastCommittedSeq==16);
    assert(!DispIsBoScanningWithFlipInFlight(&bottom,0,&diff,&skip,&replacing));
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip));
    unsigned before=writes;
    assert(DispFlipCpuBuffer(&flip,0) && writes==before && g_MpoLastCommittedSeq==18);
    assert(!g_MpoActiveScanBo[0] && !g_MpoActiveScanBo[1] && !g_MpoPendingScanBo[1]);
    waitCases(&bottom);

    /* The real restore must remember the VIG-only register image. Losing
     * this plan forces another full mixer commit on the next game frame. */
    a740_mpo_build_single_plane_plan(3200,2136,A740_MPO_FMT_A8B8G8R8,12800,0xecfb4000,1,1,&g_ActiveMpoPlan);
    g_LastDirectPa=0xecfb4000;
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip));
    KeAcquireSpinLock(&g_DirectFlipLock,&irql);
    DispTrackPanelFlipLocked(&flip,&bottom,77,0,3);
    DispPanelUpdateLatchesLocked(TRUE);
    DispUnlockPanel(irql);
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip));
    regWrites=0;
    assert(DispFlipCpuBuffer(&flip,0));
    assert(g_ActiveMpoPlan.valid && g_ActiveMpoPlan.layer_visible_mask==2);
    assert(regWrites==5 && lastMask==3 && lastPa==0x80000000 && !g_LastDirectPa);
    assert(g_CurLeftUnpack==DPU_SSPP_UNPACK_BGRA && g_CurRightUnpack==g_CurLeftUnpack);
    assert(g_MpoLayerLatch[1].FlushMask==3 && g_MpoLastCommittedSeq==flip.Seq);
    assert(g_MpoActiveScanBo[1]==&bottom && !g_MpoPendingScanBo[1]);
    flush=3;
    clearAt=waits+2;
    DispRevertToSplashFbEx(TRUE,NULL);
    assert(waits==clearAt && !g_MpoActiveScanBo[1] && !g_MpoLayerLatch[1].FlushPendingSeq);
    g_MpoLayerSeq+=2;
    assert(DispSnapshotPanelFlip(&flip));
    assert(DispFlipCpuBuffer(&flip,0x90000000) && g_MpoLastCommittedSeq==flip.Seq);
    DispRevertToSplashFbEx(TRUE,NULL);
    assert(!g_MpoLastCommittedSeq && !g_ActiveMpoPlan.valid && !g_LastDirectPa);
    puts("PASS: VIG-only staging, pending splash teardown and power replay invalidation");
    puts("PASS: CheckMPO3 backing, opaque selection, snapshot IDs, CPU-stage latch and dropped flips");
}
int main(void) {
    allocationCases();
    for (KIRQL caller=0;caller<=4;caller++) {
        KIRQL prev=10, failed=10;
        level=caller;
        assert(DispTryLockPanel(&prev));
        assert(prev==caller && level>=DISPATCH_LEVEL);
        KIRQL holder=level;
        unsigned before=attempts;
        level=6;
        assert(!DispTryLockPanel(&failed));
        assert(level==6 && failed==10 && attempts==before+1);
        level=holder;
        DispUnlockPanel(prev);
        assert(!g_DirectFlipLock && level==caller);
    }
    assert(releases==5);
    assert(!DispWaitPanelFlushPassive(g_ActiveFlushMask) && waits==0);
    level=0;
    g_DirectFlipLock=1;
    KIRQL old=11;
    assert(!DispTryLockPanel(&old) && level==0 && old==11);
    g_DirectFlipLock=0;
    flush=MAXULONG;
    assert(!DispWaitPanelFlushPassive(g_ActiveFlushMask) && waits==0);
    flush=2;
    assert(!DispWaitPanelFlushPassive(g_ActiveFlushMask) && ticks==240000 && waits==12);
    clearAt=waits+1;
    assert(DispWaitPanelFlushPassive(g_ActiveFlushMask) && waits==clearAt);
    gate=0;
    assert(!DispWaitPanelFlushPassive(g_ActiveFlushMask));
    gate=1;
    A740_ALLOCATION stale={0};
    A740_PANEL_FLIP flip={.Alloc=&stale,.Addr=g_FlipAddr};
    assert(!DispFlipCpuBuffer(&flip,42));
    flip.Alloc=&current;
    flip.PresentId=1;
    assert(!DispFlipCpuBuffer(&flip,42));
    flip.PresentId=0;
    ready=0;
    assert(!DispFlipCpuBuffer(&flip,42));
    ready=1;canArm=0;
    assert(!DispFlipCpuBuffer(&flip,42));
    assert(!writes && !g_MpoFlushPendingSeq && !g_PanelScan[0].mask && !level && !g_DirectFlipLock);
    assert(ticks==500000 && waits==25);
    replaceAt=waits+1;
    assert(!DispFlipCpuBuffer(&flip,42));
    assert(!writes && !g_MpoFlushPendingSeq && !g_PanelScan[0].mask && !level && !g_DirectFlipLock);
    assert(waits==replaceAt && g_MpoPendingPresentId==1);
    g_MpoPendingPresentId=0;
    rearmAt=waits+1;
    assert(DispFlipCpuBuffer(&flip,42) && waits==rearmAt);
    assert(lastPa==42 && g_LastDirectPa==42 && g_MpoFlushPendingSeq);
    assert(g_MpoLayerLatch[0].FlushMask==0x307 && g_PanelScan[0].mask==0x307);
    assert(g_CommittedFlipAddr.QuadPart==123 && g_MpoFlushFrameCount==77 && g_MpoFlushNeedsHwCheck);
    assert(DispFlipCpuBuffer(&flip,0));
    assert(lastPa==0x80000000 && g_LastDirectPa==0 && g_LastDirectPitch==12800);
    assert(writes==2 && g_MpoSeqGen==4 && g_MpoFlushPendingSeq==4 && g_PanelScan[0].mask==0x307 && !level && !g_DirectFlipLock);
    mpoCases();
    g_MpoFlush.Initialized=0;
    flush=0x300;
    assert(DispWaitPanelFlushPassive(0x307) && !flush);
    puts("PASS: panel DIRQL contention, bounded latch, supersession, identity and stage-1 double buffering");
}
"""

if __name__ == "__main__":
    source = (SRC / "disp.c").read_text()
    end = source.index("} g_CpuStage;") + len("} g_CpuStage;")
    code = MODEL + source[source.rindex("static struct {", 0, end):end] + "\n"
    code += source[source.index("typedef struct _A740_MPO_LAYER_STATE"):source.index("static volatile LONG            g_MpoScanReleased")]
    code += RESTORE
    for signature in ("static VOID DispCpuStageFree(", "static BOOLEAN DispCpuStageEnsure(",
                      "static BOOLEAN DispTryLockPanel(", "static VOID DispUnlockPanel(",
                      "static BOOLEAN DispWaitPanelEventUntil(",
                      "static ULONGLONG DispPanelLatchBudget(", "static BOOLEAN DispWaitPanelFlushPassive(",
                      "static VOID DispRecordCommittedFlip(", "static VOID DispMpoRecordLayerCommit(",
                      "static VOID DispResetPanelOwnershipLocked(", "static VOID DispMpoResetPlanLocked(",
                      "static VOID DispMpoApplyResetLocked(", "static ULONG DispDirectFlushMaskLocked(",
                      "static ULONG DispMpoRestoreSinglePlaneLocked(",
                      "static VOID DispNoteConsumer(", "static VOID DispArmPrimary(", "static VOID DispTrackPanelFlipLocked(",
                      "static BOOLEAN DispPanelFlipCurrent(", "static BOOLEAN DispFlipCpuBuffer(",
                      "static VOID DispPanelUpdateLatchesLocked(", "static BOOLEAN DispIsBoScanningWithFlipInFlight(",
                      "static VOID DispRevertToSplashFbEx(", "VOID DispWaitBoNotScanning(",
                      "static BOOLEAN DispMpoSnapshotLayers(", "static BOOLEAN DispMpoOpaquePrimary(",
                      "static BOOLEAN DispSnapshotPanelFlip(", "static VOID DispAcknowledgePanelFlip(",
                      "static VOID DispAbortPanelStage(",
                      "static BOOLEAN DispMpoCanScanAlloc(", "static VOID DispMpoPopulatePlaneIn(",
                      "static BOOLEAN DispPreparePanelPlanes(", "NTSTATUS DispCheckMultiPlaneOverlaySupport3("):
        code += routine(source, signature)
    run_host_test("panel", code + CASES)
