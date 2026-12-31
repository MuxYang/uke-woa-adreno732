/*
 * ddi.c - WDDM 2.7 Full Display (3048x2032 @ 120Hz Dual-DSI + DP) + 3D Adreno 740 DDI Layer
 *         with Per-Process 39-bit GpuMmu Virtual Address Isolation & WSL2 GPU-PV Support
 */
#define INITGUID
#include "adreno740.h"
#include "msm_vidmm.h"
#include "disp_vblank.h"
#include "a740_power_ioctl.h"

#include "disp_mpo.h"

/* Official WDK 10.0.26100 structs from d3dkmdt.h (DXGK_NODE_PERFDATA, DXGK_ADAPTER_PERFDATA,
 * DXGK_ADAPTER_PERFDATACAPS, DXGK_GPUVERSION) — zero hand-packed layout mismatches! */

typedef struct _NOTIFY_CTX {
    A740_ADAPTER *Adapter;
    ULONG           NodeOrdinal;
    ULONG           Fence;
    BOOLEAN         IsPreempt;
} NOTIFY_CTX;

#define GART_PAGES ((ULONG)(A740_APERTURE_SIZE / PAGE_SIZE))
static PPFN_NUMBER g_Gart = NULL;
static KMUTEX g_GartLock;
static BOOLEAN g_GartLockInit = FALSE;

static __inline BOOLEAN FenceIsNewer(ULONG Fence, ULONG LastFence)
{
    return (BOOLEAN)(Fence != 0u && ((LONG)(Fence - LastFence) > 0));
}

static BOOLEAN AdvanceFenceRoutine(PVOID Ctx)
{
    NOTIFY_CTX *n = (NOTIFY_CTX *)Ctx;
    ULONG node = (n->NodeOrdinal < A740_NUM_NODES) ? n->NodeOrdinal : 0u;

    if (FenceIsNewer(n->Fence, n->Adapter->LastCompletedFence[node])) {
        n->Adapter->LastCompletedFence[node] = n->Fence;
    }
    return TRUE;
}

static BOOLEAN NotifyRoutine(PVOID Ctx)
{
    NOTIFY_CTX *n = (NOTIFY_CTX *)Ctx;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    ULONG node = (n->NodeOrdinal < A740_NUM_NODES) ? n->NodeOrdinal : 0u;

    RtlZeroMemory(&d, sizeof(d));
    if (n->IsPreempt) {
        d.InterruptType = DXGK_INTERRUPT_DMA_PREEMPTED;
        d.DmaPreempted.PreemptionFenceId = n->Fence;
        d.DmaPreempted.NodeOrdinal = node;
        d.DmaPreempted.EngineOrdinal = 0;
        d.DmaPreempted.LastCompletedFenceId = n->Adapter->LastCompletedFence[node];
        n->Adapter->Dxgk.DxgkCbNotifyInterrupt(n->Adapter->Dxgk.DeviceHandle, &d);
        n->Adapter->Dxgk.DxgkCbQueueDpc(n->Adapter->Dxgk.DeviceHandle);
        return TRUE;
    }
    if (n->Fence != 0u) {
        if (!FenceIsNewer(n->Fence, n->Adapter->LastCompletedFence[node])) {
            /* Never report a duplicate or older SubmissionFenceId to dxgmms2
             * (doing so triggers BugCheck 0x119(1, INVALID_FENCE_ID_REPORTED)). */
            return FALSE;
        }
        d.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
        d.DmaCompleted.SubmissionFenceId = n->Fence;
        d.DmaCompleted.NodeOrdinal = node;
        d.DmaCompleted.EngineOrdinal = 0;
        n->Adapter->Dxgk.DxgkCbNotifyInterrupt(n->Adapter->Dxgk.DeviceHandle, &d);
        n->Adapter->LastCompletedFence[node] = n->Fence;
        n->Adapter->Dxgk.DxgkCbQueueDpc(n->Adapter->Dxgk.DeviceHandle);
    }
    return TRUE;
}

static VOID AdvanceAbortedFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG AbortedFence)
{
    NOTIFY_CTX n;
    BOOLEAN ret = FALSE;

    if (A == NULL || AbortedFence == 0u || A->Dxgk.DxgkCbSynchronizeExecution == NULL) {
        return;
    }
    n.Adapter = A;
    n.NodeOrdinal = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    n.Fence = AbortedFence;
    n.IsPreempt = FALSE;
    (void)A->Dxgk.DxgkCbSynchronizeExecution(A->Dxgk.DeviceHandle, AdvanceFenceRoutine, &n, 0, &ret);
}

static VOID CompleteFenceEx(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence, BOOLEAN IsPreempt)
{
    NOTIFY_CTX n;
    BOOLEAN ret = FALSE;
    NTSTATUS st;
    static volatile LONG errLog = 0;
    static volatile LONG dupLog = 0;

    n.Adapter = A;
    n.NodeOrdinal = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    n.Fence = Fence;
    n.IsPreempt = IsPreempt;
    st = A->Dxgk.DxgkCbSynchronizeExecution(A->Dxgk.DeviceHandle, NotifyRoutine, &n, 0, &ret);
    if (!NT_SUCCESS(st) && KeGetCurrentIrql() == PASSIVE_LEVEL &&
        InterlockedIncrement(&errLog) <= 10) {
        LogPrint("CompleteFence n=%u f=%u (preempt=%u): SynchronizeExecution -> %08x ret=%u\n",
                 n.NodeOrdinal, Fence, IsPreempt ? 1u : 0u, st, ret);
    } else if (NT_SUCCESS(st) && !ret && !IsPreempt && Fence != 0u &&
               KeGetCurrentIrql() == PASSIVE_LEVEL &&
               InterlockedIncrement(&dupLog) <= 16) {
        LogPrint("CompleteFence: suppressed non-monotonic fence n=%u f=0x%x last=0x%x\n",
                 n.NodeOrdinal, Fence, A->LastCompletedFence[n.NodeOrdinal]);
    }
}

static VOID CompleteFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence)
{
    CompleteFenceEx(A, NodeOrdinal, Fence, FALSE);
}

static VOID PreemptFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence)
{
    CompleteFenceEx(A, NodeOrdinal, Fence, TRUE);
}

static VOID FenceDone(PVOID Ctx, ULONG NodeOrdinal, ULONG Fence, BOOLEAN IsPreempt)
{
    CompleteFenceEx((A740_ADAPTER *)Ctx, NodeOrdinal, Fence, IsPreempt);
}

static BOOLEAN TgWideContainsAsciiI(const WCHAR *Buf, ULONG CharCount, const CHAR *Needle)
{
    ULONG nLen = 0u;
    if (Buf == NULL || Needle == NULL) return FALSE;
    while (Needle[nLen] != '\0') nLen++;
    if (nLen == 0u || CharCount < nLen) return FALSE;
    for (ULONG i = 0u; i + nLen <= CharCount; i++) {
        ULONG j = 0u;
        for (; j < nLen; j++) {
            WCHAR wc = Buf[i + j];
            CHAR nc = Needle[j];
            if (wc >= L'A' && wc <= L'Z') wc = (WCHAR)(wc + (L'a' - L'A'));
            if (nc >= 'A' && nc <= 'Z') nc = (CHAR)(nc + ('a' - 'A'));
            if (wc != (WCHAR)(UCHAR)nc) break;
        }
        if (j == nLen) return TRUE;
    }
    return FALSE;
}

static VOID TgSetRegValue(HANDLE hKey, const WCHAR *Name, ULONG Type, const VOID *Data, ULONG DataSize)
{
    UNICODE_STRING uName;
    RtlInitUnicodeString(&uName, Name);
    (void)ZwSetValueKey(hKey, &uName, 0, Type, (PVOID)Data, DataSize);
}

static VOID TgEnsureOpenGlDriver(HANDLE hKey, const WCHAR *Name, const WCHAR *Default, ULONG Bytes)
{
    ULONG buf[128], len;
    UNICODE_STRING value;
    RtlInitUnicodeString(&value, Name);
    NTSTATUS st = ZwQueryValueKey(hKey, &value, KeyValuePartialInformation, buf, sizeof(buf), &len);
    if (NT_SUCCESS(st)) {
        const KEY_VALUE_PARTIAL_INFORMATION *kv = (const KEY_VALUE_PARTIAL_INFORMATION *)buf;
        if ((kv->Type == REG_MULTI_SZ || kv->Type == REG_SZ || kv->Type == REG_EXPAND_SZ) &&
            TgWideContainsAsciiI((const WCHAR *)kv->Data, kv->DataLength / sizeof(WCHAR), "adreno740_ogl")) {
            return;
        }
    } else if (st != STATUS_OBJECT_NAME_NOT_FOUND) {
        /* Leave unreadable or oversized selections intact. */
        return;
    }
    TgSetRegValue(hKey, Name, REG_MULTI_SZ, Default, Bytes);
}

/* Self-healing migration for in-place upgrades from legacy d3d10umd -> Pure-DXVK adreno740_d3d11umd.dll:
 * runs inside DxgkDdiAddDevice BEFORE dxgkrnl / dwm.exe queries UserModeDriverName, so the login screen
 * binds adreno740_d3d11umd.dll immediately on first boot even before pnputil finishes re-binding the INF. */
static VOID TgMigrateLegacyUmdRegistry(PDEVICE_OBJECT Pdo)
{
    HANDLE hKey = NULL;
    ULONG qBuf[128];
    ULONG retLen = 0u;
    UNICODE_STRING valName;
    BOOLEAN needMigrate = FALSE;

    if (Pdo == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    if (!NT_SUCCESS(IoOpenDeviceRegistryKey(Pdo, PLUGPLAY_REGKEY_DRIVER, KEY_READ | KEY_WRITE, &hKey)) ||
        hKey == NULL) {
        return;
    }

    RtlInitUnicodeString(&valName, L"UserModeDriverName");
    RtlZeroMemory(qBuf, sizeof(qBuf));
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, qBuf, sizeof(qBuf), &retLen))) {
        const KEY_VALUE_PARTIAL_INFORMATION *kv = (const KEY_VALUE_PARTIAL_INFORMATION *)qBuf;
        const WCHAR *wdata = (const WCHAR *)kv->Data;
        ULONG wchars = kv->DataLength / sizeof(WCHAR);
        if (TgWideContainsAsciiI(wdata, wchars, "d3d10umd") ||
            !TgWideContainsAsciiI(wdata, wchars, "adreno740_d3d11umd")) {
            needMigrate = TRUE;
        }
    } else {
        needMigrate = TRUE;
    }

    if (needMigrate) {
        static const WCHAR kInst[]    = L"adreno740_d3d11umd\0adreno740_d3d12umd\0";
        static const WCHAR kInstWow[] = L"adreno740_d3d11umd_x86\0adreno740_d3d12umd_x86\0";
        static const WCHAR kUmd[]     = L"<>\0adreno740_d3d11umd.dll\0adreno740_d3d11umd.dll\0adreno740_d3d12umd.dll\0";
        static const WCHAR kUmdWow[]  = L"<>\0adreno740_d3d11umd_x86.dll\0adreno740_d3d11umd_x86.dll\0adreno740_d3d12umd_x86.dll\0";
        static const WCHAR kD12[]     = L"adreno740_d3d12umd.dll";
        static const WCHAR kD12Wow[]  = L"adreno740_d3d12umd_x86.dll";
        static const WCHAR kOgl[]     = L"adreno740_ogl.dll\0";
        static const WCHAR kOglWow[]  = L"adreno740_ogl_x86.dll\0";

        TgSetRegValue(hKey, L"InstalledDisplayDrivers",    REG_MULTI_SZ, kInst,    sizeof(kInst));
        TgSetRegValue(hKey, L"InstalledDisplayDriversWow", REG_MULTI_SZ, kInstWow, sizeof(kInstWow));
        TgSetRegValue(hKey, L"UserModeDriverName",         REG_MULTI_SZ, kUmd,     sizeof(kUmd));
        TgSetRegValue(hKey, L"UserModeDriverNameWow",      REG_MULTI_SZ, kUmdWow,  sizeof(kUmdWow));
        TgSetRegValue(hKey, L"UserModeDriverNameD3D12",    REG_SZ,       kD12,     sizeof(kD12));
        TgSetRegValue(hKey, L"UserModeDriverNameD3D12Wow", REG_SZ,       kD12Wow,  sizeof(kD12Wow));
        TgEnsureOpenGlDriver(hKey, L"OpenGLDriverName",    kOgl,    sizeof(kOgl));
        TgEnsureOpenGlDriver(hKey, L"OpenGLDriverNameWoW", kOglWow, sizeof(kOglWow));
        (void)ZwFlushKey(hKey);
        LogPrint("AddDevice: migrated legacy d3d10umd registry -> adreno740_d3d11umd.dll (Pure-DXVK v2.13)\n");
        LogFlush();
    }

    ZwClose(hKey);
}

static NTSTATUS TgAddDevice(const PDEVICE_OBJECT Pdo, PVOID *Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*a), A740_POOL_TAG);

    if (a == NULL) {
        return STATUS_NO_MEMORY;
    }
    a->Pdo = Pdo;
    KeInitializeSpinLock(&a->PolicyLock);
    a->PowerCount = A740_NUM_NODES;
    *Ctx = a;
    LogPrint("AddDevice pdo=%p\n", Pdo);
    if (!HwIsDisableHw3D()) {
        TgMigrateLegacyUmdRegistry(Pdo);
    }
    return STATUS_SUCCESS;
}

static BOOLEAN TgHasDpuLine(A740_ADAPTER *Adapter)
{
#ifdef ADRENO_TARGET_UKE
    PDXGKRNL_INTERFACE Dxgk = &Adapter->Dxgk;
    DXGK_DEVICE_INFO info = { 0 };
    ULONG count = 0;
    ULONG vectors[2] = { 0, 0 };
    ULONG levels[2] = { 0, 0 };
    BOOLEAN kgslExclLevel = FALSE;
    BOOLEAN dpuExclLevel = FALSE;
    BOOLEAN dpuMatched = FALSE;
    BOOLEAN reversed = FALSE;
    ULONG dpuIdx = 1u;

    if (Dxgk->DxgkCbGetDeviceInformation != NULL &&
        NT_SUCCESS(Dxgk->DxgkCbGetDeviceInformation(Dxgk->DeviceHandle, &info)) &&
        info.TranslatedResourceList != NULL) {
        const CM_FULL_RESOURCE_DESCRIPTOR *full = info.TranslatedResourceList->List;
        for (ULONG i = 0; i < info.TranslatedResourceList->Count; ++i) {
            const CM_PARTIAL_RESOURCE_LIST *list = &full->PartialResourceList;
            const CM_PARTIAL_RESOURCE_DESCRIPTOR *desc = list->PartialDescriptors;
            ULONG deviceBytes = 0;
            for (ULONG j = 0; j < list->Count; ++j, ++desc) {
                if (desc->Type == CmResourceTypeInterrupt) {
                    ULONG vec = desc->u.Interrupt.Vector;
                    ULONG lvl = desc->u.Interrupt.Level;
                    BOOLEAN isExclLevel =
                        (desc->Flags & (CM_RESOURCE_INTERRUPT_MESSAGE | CM_RESOURCE_INTERRUPT_LATCHED)) == 0 &&
                        (desc->ShareDisposition == CmResourceShareDeviceExclusive ||
                         desc->ShareDisposition == CmResourceShareDriverExclusive);
                    if (count == 0u) {
                        vectors[0] = vec;
                        levels[0] = lvl;
                        kgslExclLevel = isExclLevel;
                        if (vec == UKE_DPU_GSI || lvl == UKE_DPU_GSI) {
                            reversed = TRUE;
                        }
                    } else {
                        if (vec == UKE_KGSL_GSI || lvl == UKE_KGSL_GSI) {
                            reversed = TRUE;
                        }
                        if (vec == UKE_DPU_GSI || lvl == UKE_DPU_GSI) {
                            vectors[1] = vec;
                            levels[1] = lvl;
                            dpuExclLevel = isExclLevel;
                            dpuMatched = TRUE;
                            dpuIdx = count;
                        } else if (!dpuMatched && count == 1u) {
                            vectors[1] = vec;
                            levels[1] = lvl;
                            dpuExclLevel = isExclLevel;
                            dpuIdx = 1u;
                        }
                    }
                    ++count;
                } else if (desc->Type == CmResourceTypeDeviceSpecific) {
                    deviceBytes = desc->u.DeviceSpecificData.DataSize;
                }
            }
            full = (const CM_FULL_RESOURCE_DESCRIPTOR *)((const UCHAR *)desc + deviceBytes);
        }
    }

    /* HAL translation can replace GSI with a system vector and IRQL. Allow >= 2
     * _CRS interrupts (locating DPU by GSI or fallback index 1) as long as KGSL
     * and DPU descriptors are exclusive level-triggered and not reversed. */
    BOOLEAN exclusiveLevelPair = (count >= 2u) && kgslExclLevel && dpuExclLevel;
    BOOLEAN dpuLine = A740VblankResourcePair(count, exclusiveLevelPair, reversed) != 0;
    LogPrint("StartDevice: translated IRQs=%u dpuIdx=%u v0=0x%x/l0=0x%x vDpu=0x%x/lDpu=0x%x DPU=%u\n",
             count, dpuIdx, vectors[0], levels[0], vectors[1], levels[1], dpuLine ? 1u : 0u);
    Adapter->KgslLevel = levels[0];
    Adapter->DpuLevel = levels[1];
    return dpuLine;
#else
    UNREFERENCED_PARAMETER(Adapter);
    return FALSE;
#endif
}

#ifdef ADRENO_TARGET_UKE
static VOID A740IoctlReset(VOID);
static VOID A740IoctlShutdown(VOID);
#endif

static NTSTATUS TgStartDevice(const PVOID Ctx, PDXGK_START_INFO StartInfo, PDXGKRNL_INTERFACE Dxgk,
                              PULONG NumSources, PULONG NumChildren)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    NTSTATUS st;

    UNREFERENCED_PARAMETER(StartInfo);
#ifdef ADRENO_TARGET_UKE
    A740IoctlReset();
#endif
    MsmEnsureStarted();
    RtlCopyMemory(&a->Dxgk, Dxgk, sizeof(a->Dxgk));
    a->DpuLine = TgHasDpuLine(a);
    RtlZeroMemory(a->EngineIdle, sizeof(a->EngineIdle));
    InterlockedExchange(&a->SubmitReference, 0);
    HwBindInterruptLock(a);
    HwPreloadFirmwareCache();
    if (!g_GartLockInit) {
        KeInitializeMutex(&g_GartLock, 0);
        g_GartLockInit = TRUE;
    }
    if (g_Gart == NULL) {
        g_Gart = (PPFN_NUMBER)ExAllocatePool2(POOL_FLAG_NON_PAGED, (SIZE_T)GART_PAGES * sizeof(PFN_NUMBER), A740_POOL_TAG);
    }
    st = EngStart(FenceDone, a);
    if (!NT_SUCCESS(st)) {
        HwBeginStop();
        HwHaltForCleanup();
        HwBindInterruptLock(NULL);
        LogPrint("StartDevice: EngStart failed %08x\n", st);
        return st;
    }
    st = DispStart(&a->Dxgk, a->DpuLine);
    if (!NT_SUCCESS(st)) {
        LogPrint("StartDevice: DispStart failed %08x (falling back to NumSources=0)\n", st);
        *NumSources = 0;
        *NumChildren = 0;
    } else {
        *NumSources = 2;
        *NumChildren = 2;
    }
    a->PowerCount = A740_NUM_NODES + *NumChildren;
    a->Started = TRUE;
#ifdef ADRENO_TARGET_UKE
    LogPrint("StartDevice: Adreno 732 WDDM 2.7 Display+3D GpuMmu adapter ready (NumSources=%u NumChildren=%u disable3d=%u)\n",
             *NumSources, *NumChildren, HwIsDisableHw3D() ? 1u : 0u);
#else
    LogPrint("StartDevice: Adreno 740 WDDM 2.7 Full Display+3D GpuMmu adapter ready (NumSources=%u NumChildren=%u)\n",
             *NumSources, *NumChildren);
#endif
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS TgStopDevice(const PVOID Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;

    LogPrint("StopDevice\n");
    if (a != NULL) {
        a->Started = FALSE;
        InterlockedExchange(&a->RuntimeStarted, 0);
        InterlockedExchangePointer(&a->PoDeviceHandle, NULL);
    }
    HwBeginStop();
    DispStop();
#ifdef ADRENO_TARGET_UKE
    A740IoctlShutdown();
#endif
    EngStop();
    HwHaltForCleanup();
    MsmCleanup();
    TgContigPoolCleanup();
    HwStop();
    KeFlushQueuedDpcs();
    HwBindInterruptLock(NULL);
    if (g_GartLockInit) {
        KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
        if (g_Gart != NULL) {
            ExFreePoolWithTag(g_Gart, A740_POOL_TAG);
            g_Gart = NULL;
        }
        KeReleaseMutex(&g_GartLock, FALSE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS TgRemoveDevice(const PVOID Ctx)
{
    LogPrint("RemoveDevice\n");
    if (Ctx != NULL) {
        ExFreePoolWithTag(Ctx, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS TgDispatchIoRequest(const PVOID Ctx, ULONG Src, PVIDEO_REQUEST_PACKET Vrp)
{
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Src);
    UNREFERENCED_PARAMETER(Vrp);
    return STATUS_NOT_SUPPORTED;
}

static BOOLEAN TgInterruptRoutine(const PVOID Ctx, ULONG Msg)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    BOOLEAN queueDpc = FALSE;
    BOOLEAN requirePending = FALSE;

#ifdef ADRENO_TARGET_UKE
    /* Line interrupts both report message zero. The lower DIRQL cannot
     * belong to the higher line. At a common synchronization IRQL consult
     * the read-only active bits, never acknowledge the other device just
     * because its level happens to be pending. */
    if (a != NULL && a->DpuLine) {
        ULONG level = KeGetCurrentIrql();
        ULONG active = 0;
        ULONG route = A740InterruptLine(level, a->KgslLevel, a->DpuLevel, active);
        if (route == A740_IRQ_UNKNOWN) {
            active = HwActiveLines();
            route = A740InterruptLine(level, a->KgslLevel, a->DpuLevel, active);
        }
        if (route != A740_IRQ_KGSL) {
            BOOLEAN handled = DispVblankIsr(Msg, active);
            if (handled || route == A740_IRQ_DPU) {
                return handled;
            }
            requirePending = TRUE;
        }
    }
#else
    UNREFERENCED_PARAMETER(Msg);
#endif
    if (!requirePending) {
        HwRecordInterruptEntry();
    }
    if (!HwIsr(&queueDpc, requirePending)) {
        return FALSE;
    }
    if (queueDpc && a != NULL && a->Started && a->Dxgk.DxgkCbQueueDpc != NULL) {
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    return TRUE;
}

static VOID TgDpcRoutine(const PVOID Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    HwDpc();
    if (a != NULL && a->Started) {
        a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
    }
}

#ifdef ADRENO_TARGET_UKE
/* WDK 26100's ARM64 ntoskrnl.lib exports this routine. An exact IOSB match
 * prevents a timed-out request from canceling an unrelated operation. */
NTSYSAPI NTSTATUS NTAPI ZwCancelIoFileEx(HANDLE FileHandle, PIO_STATUS_BLOCK Request,
                                       PIO_STATUS_BLOCK Result);

typedef struct _A740_IOCTL_REQUEST A740_IOCTL_REQUEST;

typedef struct {
    KMUTEX InitLock;
    KEVENT Available;
    KEVENT WorkReady;
    KEVENT Stop;
    PETHREAD ThreadObj;
    A740_IOCTL_REQUEST * volatile PendingRequest;
    volatile LONG Stopping;
    volatile LONG Generation;
    volatile LONG WorkerActive;
    volatile LONG64 LastTimeout;
} A740_IOCTL_SLOT;

struct _A740_IOCTL_REQUEST {
    volatile LONG Owners;
    A740_IOCTL_SLOT *Slot;
    KEVENT Finished;
    KEVENT Abandoned;
    IO_STATUS_BLOCK IoStatus;
    IO_STATUS_BLOCK CancelStatus;
    UNICODE_STRING Name;
    ACCESS_MASK Access;
    NTSTATUS Status;
    ULONG Code;
    ULONG InputBytes;
    ULONG OutputBytes;
    UCHAR Data[ANYSIZE_ARRAY];
};

static A740_IOCTL_SLOT g_IoctlSlots[2];
static PDRIVER_OBJECT g_IoctlDriver;

static VOID A740IoctlRelease(A740_IOCTL_REQUEST *Request, LONG Owner)
{
    LONG previous = InterlockedAnd(&Request->Owners, ~Owner);
    if (A740IoctlLastOwner((unsigned)previous, (unsigned)Owner)) {
        ExFreePoolWithTag(Request, A740_POOL_TAG);
    }
}

/* An I/O-manager-owned event signals completion of the asynchronous request.
 * The persistent per-endpoint worker owns every address exposed to the lower
 * stack until that signal, reusing both the system thread and completion event. */
static NTSTATUS A740IoctlRun(A740_IOCTL_REQUEST *Request, HANDLE Completed, PKEVENT LowerDone)
{
    OBJECT_ATTRIBUTES oa;
    HANDLE file = NULL;
    NTSTATUS status;

    if (KeReadStateEvent(&Request->Abandoned) || KeReadStateEvent(&Request->Slot->Stop)) {
        return STATUS_CANCELLED;
    }
    if (Completed == NULL || LowerDone == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    InitializeObjectAttributes(&oa, &Request->Name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    status = ZwCreateFile(&file, Request->Access | SYNCHRONIZE, &oa, &Request->IoStatus, NULL,
                          FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN, 0, NULL, 0);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (KeReadStateEvent(&Request->Abandoned) || KeReadStateEvent(&Request->Slot->Stop)) {
        status = STATUS_CANCELLED;
    } else {
        KeResetEvent(LowerDone);
        status = ZwDeviceIoControlFile(file, Completed, NULL, NULL, &Request->IoStatus,
                                       Request->Code, Request->InputBytes ? Request->Data : NULL, Request->InputBytes,
                                       Request->OutputBytes ? Request->Data : NULL, Request->OutputBytes);
        if (status == STATUS_PENDING) {
            PVOID waits[] = { LowerDone, &Request->Abandoned, &Request->Slot->Stop };
            if (KeWaitForMultipleObjects(RTL_NUMBER_OF(waits), waits, WaitAny, Executive, KernelMode,
                                         FALSE, NULL, NULL) != STATUS_WAIT_0) {
                (void)ZwCancelIoFileEx(file, &Request->IoStatus, &Request->CancelStatus);
                (void)KeWaitForSingleObject(LowerDone, Executive, KernelMode, FALSE, NULL);
            }
            status = Request->IoStatus.Status;
        }
    }
    ZwClose(file);
    return status;
}

static KSTART_ROUTINE A740IoctlWorkerLoop;
static VOID A740IoctlWorkerLoop(PVOID Context)
{
    A740_IOCTL_SLOT *slot = (A740_IOCTL_SLOT *)Context;
    OBJECT_ATTRIBUTES oa;
    HANDLE completed = NULL;
    PKEVENT lowerDone = NULL;
    PVOID waits[2] = { &slot->WorkReady, &slot->Stop };

    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateEvent(&completed, EVENT_MODIFY_STATE | SYNCHRONIZE, &oa, NotificationEvent, FALSE))) {
        if (!NT_SUCCESS(ObReferenceObjectByHandle(completed, SYNCHRONIZE, *ExEventObjectType, KernelMode,
                                                  (PVOID *)&lowerDone, NULL))) {
            ZwClose(completed);
            completed = NULL;
            lowerDone = NULL;
        }
    }

    for (;;) {
        NTSTATUS w = KeWaitForMultipleObjects(RTL_NUMBER_OF(waits), waits, WaitAny,
                                              Executive, KernelMode, FALSE, NULL, NULL);
        A740_IOCTL_REQUEST *request =
            (A740_IOCTL_REQUEST *)InterlockedExchangePointer((PVOID volatile *)&slot->PendingRequest, NULL);
        if (request != NULL) {
            request->Status = A740IoctlRun(request, completed, lowerDone);
            KeSetEvent(&request->Finished, IO_NO_INCREMENT, FALSE);
            A740IoctlRelease(request, A740_IOCTL_WORKER);
            KeSetEvent(&slot->Available, IO_NO_INCREMENT, FALSE);
        }
        if (w == STATUS_WAIT_1) {
            break;
        }
    }

    if (lowerDone != NULL) {
        ObDereferenceObject(lowerDone);
    }
    if (completed != NULL) {
        ZwClose(completed);
    }
    /* No further slot access after this point, even on late completion. */
    InterlockedExchange(&slot->WorkerActive, 0);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS A740IoctlWait(PVOID Object, ULONGLONG Deadline);

static NTSTATUS A740IoctlQueue(A740_IOCTL_SLOT *Slot, A740_IOCTL_REQUEST *Request,
                                LONG Generation, ULONGLONG Deadline)
{
    NTSTATUS status = A740IoctlWait(&Slot->InitLock, Deadline);
    if (status != STATUS_SUCCESS) {
        return status;
    }
    if (!A740IoctlCanQueue((unsigned)Generation, (unsigned)Slot->Generation, Slot->Stopping,
                           Slot->ThreadObj != NULL, InterlockedCompareExchange(&Slot->WorkerActive, 0, 0))) {
        status = STATUS_DEVICE_NOT_READY;
    } else if (Slot->ThreadObj == NULL) {
        OBJECT_ATTRIBUTES oa;
        HANDLE thread = NULL;
        InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
        KeClearEvent(&Slot->Stop);
        InterlockedExchange(&Slot->WorkerActive, 1);
        status = IoCreateSystemThread(g_IoctlDriver, &thread, THREAD_ALL_ACCESS, &oa, NULL, NULL,
                                      A740IoctlWorkerLoop, Slot);
        if (NT_SUCCESS(status)) {
            PETHREAD threadObj = NULL;
            NTSTATUS refSt = ObReferenceObjectByHandle(thread, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                       (PVOID *)&threadObj, NULL);
            ZwClose(thread);
            if (NT_SUCCESS(refSt)) {
                Slot->ThreadObj = threadObj;
            } else {
                KeSetEvent(&Slot->Stop, IO_NO_INCREMENT, FALSE);
                status = refSt;
            }
        } else {
            InterlockedExchange(&Slot->WorkerActive, 0);
        }
    }
    /* Publish under InitLock so StopDevice cannot retire the worker between
     * thread creation and the work signal. */
    if (status == STATUS_SUCCESS) {
        InterlockedExchangePointer((PVOID volatile *)&Slot->PendingRequest, Request);
        KeSetEvent(&Slot->WorkReady, IO_NO_INCREMENT, FALSE);
    }
    KeReleaseMutex(&Slot->InitLock, FALSE);
    return status;
}

static VOID A740IoctlReset(VOID)
{
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_IoctlSlots); ++i) {
        A740_IOCTL_SLOT *slot = &g_IoctlSlots[i];
        KeWaitForSingleObject(&slot->InitLock, Executive, KernelMode, FALSE, NULL);
        InterlockedExchange(&slot->Stopping, 0);
        KeReleaseMutex(&slot->InitLock, FALSE);
    }
}

static ULONGLONG A740IoctlNow(VOID)
{
    ULONGLONG qpc;
    return KeQueryInterruptTimePrecise(&qpc);
}

static NTSTATUS A740IoctlWait(PVOID Object, ULONGLONG Deadline)
{
    ULONGLONG now = A740IoctlNow();
    LARGE_INTEGER delay;
    delay.QuadPart = Deadline > now ? -(LONGLONG)(Deadline - now) : 0;
    return KeWaitForSingleObject(Object, Executive, KernelMode, FALSE, &delay);
}

static VOID A740IoctlShutdown(VOID)
{
    PETHREAD workers[RTL_NUMBER_OF(g_IoctlSlots)] = { NULL };
    ULONGLONG deadline = A740IoctlNow() + 20000000ULL;
    /* Signal every endpoint before joining any worker. Slow endpoints share
     * a single two-second join budget; late workers retain their own slot. */
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_IoctlSlots); ++i) {
        A740_IOCTL_SLOT *slot = &g_IoctlSlots[i];
        KeWaitForSingleObject(&slot->InitLock, Executive, KernelMode, FALSE, NULL);
        InterlockedExchange(&slot->Stopping, 1);
        InterlockedIncrement(&slot->Generation);
        KeSetEvent(&slot->Stop, IO_NO_INCREMENT, FALSE);
        workers[i] = slot->ThreadObj;
        slot->ThreadObj = NULL;
        KeReleaseMutex(&slot->InitLock, FALSE);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(workers); ++i) {
        if (workers[i] != NULL) {
            (void)A740IoctlWait(workers[i], deadline);
            ObDereferenceObject(workers[i]);
        }
    }
}

NTSTATUS A740BoundedIoctl(A740_IOCTL_ENDPOINT Endpoint, PCUNICODE_STRING DeviceName,
                          ACCESS_MASK Access, ULONG Code, const VOID *Input, ULONG InputBytes,
                          PVOID Output, ULONG OutputBytes, PULONG BytesReturned)
{
    A740_IOCTL_SLOT *slot;
    LONG generation;
    ULONG timeoutMs = Endpoint == A740_IOCTL_BACKLIGHT ? 500u : 1000u;
    ULONGLONG deadline;
    NTSTATUS status;

    if (BytesReturned != NULL) {
        *BytesReturned = 0;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || METHOD_FROM_CTL_CODE(Code) != METHOD_BUFFERED) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if ((ULONG)Endpoint >= RTL_NUMBER_OF(g_IoctlSlots)) {
        return STATUS_INVALID_PARAMETER;
    }
    slot = &g_IoctlSlots[Endpoint];
    generation = InterlockedCompareExchange(&slot->Generation, 0, 0);
    if (InterlockedCompareExchange(&slot->Stopping, 0, 0) != 0) {
        return STATUS_DEVICE_NOT_READY;
    }
    deadline = A740IoctlNow() + (ULONGLONG)timeoutMs * 10000u;
    status = A740IoctlWait(&slot->Available, deadline);
    if (status == STATUS_SUCCESS) {
        SIZE_T dataBytes = max(InputBytes, OutputBytes);
        /* Align the copied Unicode path immediately after the buffered IOCTL payload. */
        SIZE_T nameOffset = (dataBytes + sizeof(WCHAR) - 1u) & ~(sizeof(WCHAR) - 1u);
        A740_IOCTL_REQUEST *request = ExAllocatePool2(POOL_FLAG_NON_PAGED,
            FIELD_OFFSET(A740_IOCTL_REQUEST, Data) + nameOffset + DeviceName->Length, A740_POOL_TAG);
        if (request == NULL) {
            KeSetEvent(&slot->Available, IO_NO_INCREMENT, FALSE);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        request->Owners = A740_IOCTL_OWNERS;
        request->Slot = slot;
        request->Name.Buffer = (PWCHAR)(request->Data + nameOffset);
        request->Name.Length = request->Name.MaximumLength = DeviceName->Length;
        RtlCopyMemory(request->Name.Buffer, DeviceName->Buffer, DeviceName->Length);
        request->Access = Access;
        request->Code = Code;
        request->InputBytes = InputBytes;
        request->OutputBytes = OutputBytes;
        if (InputBytes != 0) {
            RtlCopyMemory(request->Data, Input, InputBytes);
        }
        KeInitializeEvent(&request->Finished, NotificationEvent, FALSE);
        KeInitializeEvent(&request->Abandoned, NotificationEvent, FALSE);

        status = A740IoctlQueue(slot, request, generation, deadline);
        if (status == STATUS_SUCCESS) {
            status = A740IoctlWait(&request->Finished, deadline);
            if (status == STATUS_SUCCESS) {
                status = request->Status;
                if (NT_SUCCESS(status) && OutputBytes != 0) {
                    ULONG returned = (ULONG)min(OutputBytes, request->IoStatus.Information);
                    RtlCopyMemory(Output, request->Data, returned);
                    if (BytesReturned != NULL) {
                        *BytesReturned = returned;
                    }
                }
            } else {
                KeSetEvent(&request->Abandoned, IO_NO_INCREMENT, FALSE);
            }
        } else {
            KeSetEvent(&slot->Available, IO_NO_INCREMENT, FALSE);
            A740IoctlRelease(request, A740_IOCTL_WORKER);
        }
        A740IoctlRelease(request, A740_IOCTL_CALLER);
    }
    if (status == STATUS_TIMEOUT || status == STATUS_IO_TIMEOUT) {
        LONG64 now = (LONG64)A740IoctlNow();
        LONG64 last = InterlockedCompareExchange64(&slot->LastTimeout, 0, 0);
        if ((last == 0 || now - last >= 100000000LL) &&
            InterlockedCompareExchange64(&slot->LastTimeout, now, last) == last) {
            LogPrint("ioctl: endpoint=%u code=0x%x timeout budget=%u ms\n", (ULONG)Endpoint, Code, timeoutMs);
        }
        return STATUS_IO_TIMEOUT;
    }
    return status;
}
#endif

#ifdef ADRENO_TARGET_UKE
BOOLEAN g_GpuD3PowerCollapse = TRUE;
#endif

/* Volatile diagnostics do not dirty the system hive or force storage IO
 * during a power transition. Counters are per driver load. */
VOID TgWritePowerStats(const A740_POWER_VALUE *Stats, ULONG Count)
{
#ifdef ADRENO_TARGET_UKE
    UNICODE_STRING path;
    RtlInitUnicodeString(&path,
        L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno732\\Power");
    OBJECT_ATTRIBUTES oa;
    HANDLE key;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateKey(&key, KEY_SET_VALUE, &oa, 0, NULL, REG_OPTION_VOLATILE, NULL);
    if (NT_SUCCESS(st)) {
        for (ULONG i = 0; i < Count; ++i) {
            UNICODE_STRING name;
            RtlInitUnicodeString(&name, Stats[i].Name);
            st = ZwSetValueKey(key, &name, 0, REG_DWORD, (PVOID)&Stats[i].Value, sizeof(ULONG));
            if (!NT_SUCCESS(st)) break;
        }
        ZwClose(key);
    }
    if (!NT_SUCCESS(st)) LogPrint("power: registry diagnostics failed %08x\n", st);
#else
    UNREFERENCED_PARAMETER(Stats);
    UNREFERENCED_PARAMETER(Count);
#endif
}

static NTSTATUS TgSetPowerState(const PVOID Ctx, ULONG Uid, DEVICE_POWER_STATE Ps, POWER_ACTION Action)
{
    UNREFERENCED_PARAMETER(Ctx);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    if (Ps < PowerDeviceD0 || Ps > PowerDeviceD3) return STATUS_INVALID_PARAMETER;
    if (Uid == DISPLAY_ADAPTER_HW_ID && Ps == PowerDeviceD0) {
        BOOLEAN wasD3 = HwIsAdapterInD3();
        BOOLEAN wasCollapsed = wasD3 && !HwReady();
        NTSTATUS hardware = HwAdapterResume();
        if (!NT_SUCCESS(hardware)) return hardware;
        NTSTATUS display = DispSetPowerState(Uid, Ps, Action);
        if (!NT_SUCCESS(display) && wasD3) {
            /* The display transaction restored its previous request. Match
             * that state even for S4 with runtime collapse disabled. */
            NTSTATUS rollback = HwAdapterSuspend(wasCollapsed);
            LogPrint("power: D0 rollback cause=%08x gpu=%08x\n", display, rollback);
        }
        return display;
    }
    NTSTATUS status = DispSetPowerState(Uid, Ps, Action);
    if (Uid == DISPLAY_ADAPTER_HW_ID && NT_SUCCESS(status)) {
        BOOLEAN cold = A740PowerIsSystemDown((unsigned)Action) != 0;
        status = HwAdapterSuspend(cold);
        if (!NT_SUCCESS(status)) {
            NTSTATUS gpu = HwAdapterResume();
            NTSTATUS display = NT_SUCCESS(gpu) ?
                DispSetPowerState(Uid, PowerDeviceD0, PowerActionNone) : STATUS_DEVICE_NOT_READY;
            LogPrint("power: Dx rollback cause=%08x gpu=%08x display=%08x\n", status, gpu, display);
        }
    }
    return status;
}

static VOID TgResetDevice(const PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Ctx);
}

static VOID TgUnload(VOID)
{
    LogPrint("DriverUnload\n");
    HwBeginStop();
    DispStop();
#ifdef ADRENO_TARGET_UKE
    A740IoctlShutdown();
#endif
    EngStop();
    HwHaltForCleanup();
    MsmCleanup();
    TgContigPoolCleanup();
    HwStop();
    KeFlushQueuedDpcs();
    HwBindInterruptLock(NULL);
    LogClose();
}

static NTSTATUS TgQueryInterface(const PVOID Ctx, PQUERY_INTERFACE Qi)
{
    return DispQueryInterface(Ctx, Qi);
}

/* Dynamically compute UMA shared GPU CommitLimit = 56% of actual Windows usable physical RAM
 * (3968 MiB on 8 GB sheng, matching KMD MsmMaxBoBytes 58% ceiling minus 128 MiB DWM reserve). */
static SIZE_T ComputeSharedGpuCommitLimit(VOID)
{
    static SIZE_T s_CachedLimit = 0;
    if (s_CachedLimit != 0) {
        return s_CachedLimit;
    }
    ULONGLONG totalBytes = 0;
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (ranges != NULL) {
        for (ULONG i = 0; ranges[i].BaseAddress.QuadPart != 0 || ranges[i].NumberOfBytes.QuadPart != 0; i++) {
            totalBytes += (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        }
        ExFreePool(ranges);
    }
    ULONGLONG limitBytes = ((totalBytes * 56ULL) / 100ULL) & ~((64ULL * 1024ULL * 1024ULL) - 1ULL);
    if (limitBytes < (1536ULL * 1024ULL * 1024ULL)) {
        limitBytes = 1536ULL * 1024ULL * 1024ULL;
    }
    if (limitBytes > (16ULL * 1024ULL * 1024ULL * 1024ULL)) {
        limitBytes = 16ULL * 1024ULL * 1024ULL * 1024ULL;
    }
    s_CachedLimit = (SIZE_T)limitBytes;
    LogPrint("QueryAdapterInfo: usableRam=%llu MiB -> GPU CommitLimit=%llu MiB\n",
             totalBytes / (1024ULL * 1024ULL), limitBytes / (1024ULL * 1024ULL));
    return s_CachedLimit;
}

static NTSTATUS QueryAdapterInfoInner(const A740_ADAPTER *A, const DXGKARG_QUERYADAPTERINFO *Q)
{
    switch (Q->Type) {
    case DXGKQAITYPE_DRIVERCAPS: {
        DXGK_DRIVERCAPS *c = (DXGK_DRIVERCAPS *)Q->pOutputData;
        if ((SIZE_T)Q->OutputDataSize < RTL_SIZEOF_THROUGH_FIELD(
                DXGK_DRIVERCAPS, MaxQueuedMultiPlaneOverlayFlipVSync)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(c, Q->OutputDataSize);
        c->WDDMVersion = DXGKDDI_WDDMv2_7;
        c->HighestAcceptableAddress.QuadPart = A740_SMMU_PA_LIMIT;
        c->MaxAllocationListSlotId = 16;
        c->SchedulingCaps.MultiEngineAware = 1;
        c->SchedulingCaps.PreemptionAware = 1;
        c->SchedulingCaps.NoDmaPatching = 1; /* Required by WDDM 2.x D3D12Core pre-OpenAdapter12 gate; proven stable with DWM/D3D11 */
        c->SchedulingCaps.CancelCommandAware = 1;
        c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_PRIMITIVE_BOUNDARY;
        c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        c->SupportNonVGA = TRUE;
        c->SupportRuntimePowerManagement = TRUE;
        c->SupportSmoothRotation = TRUE;
        c->SupportPerEngineTDR = FALSE;
        c->SupportDirectFlip = TRUE;
        c->SupportMultiPlaneOverlay = TRUE;
        c->SupportMultiPlaneOverlayImmediateFlip = FALSE; /* DPU9 Video-Mode DSI CTL_FLUSH latches strictly on VBlank; FALSE prevents early front-buffer release */
        c->MaxOverlayPlanes = DPU9_MPO_MAX_PLANES;
        c->GpuEngineTopology.NbAsymetricProcessingNodes = A740_NUM_NODES;
        c->GammaRampCaps.Gamma_Rgb256x3x16 = 1;
        c->FlipCaps.FlipOnVSyncMmIo = 1;
        c->FlipCaps.FlipImmediateMmIo = 1;
        c->FlipCaps.FlipIndependent = 1;
        c->MaxQueuedFlipOnVSync = 1;
        c->MaxQueuedMultiPlaneOverlayFlipVSync = 1;
        c->MemoryManagementCaps.DedicatedPagingEngine = 0; /* MUST be 0 on WDDM 2.0+ or dxgkrnl rejects user CreateContextVirtual on Copy/Paging node! */
        c->MemoryManagementCaps.SectionBackedPrimary = 1;
        c->MemoryManagementCaps.CrossAdapterResource = 0;
        c->MemoryManagementCaps.VirtualAddressingSupported = 1;
        c->MemoryManagementCaps.GpuMmuSupported = 1;
        c->MemoryManagementCaps.IoMmuSupported = 0; /* SM8550 ACPI does not expose Windows HAL IOMMU for KGSL SMMU CB0 */
        c->MemoryManagementCaps.ParavirtualizationSupported = 1; /* WSL2 / GPU-PV ready */
        c->MemoryManagementCaps.PagingNode = A740_NODE_PAGING;
        c->PresentationCaps.NoScreenToScreenBlt = 1;
        c->PresentationCaps.NoOverlapScreenBlt = 1;
        c->PresentationCaps.AlignmentShift = 2;
        c->PresentationCaps.MaxTextureWidthShift = 2;
        c->PresentationCaps.MaxTextureHeightShift = 2;
        if ((SIZE_T)Q->OutputDataSize >= FIELD_OFFSET(DXGK_DRIVERCAPS, MiscCaps) + sizeof(c->MiscCaps)) {
            c->MiscCaps.IndependentVidPnVSyncControl = 1u;
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYSEGMENT3: {
        DXGK_QUERYSEGMENTOUT3 *s = (DXGK_QUERYSEGMENTOUT3 *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*s)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (s->pSegmentDescriptor == NULL) {
            s->NbSegment = 1;
        } else {
            DXGK_SEGMENTDESCRIPTOR3 *d = s->pSegmentDescriptor;
            RtlZeroMemory(&d[0], sizeof(d[0]));
            s->PagingBufferPrivateDataSize = 16 * sizeof(A740_CMD);
            s->PagingBufferSegmentId = 1;
            s->PagingBufferSize = 16 * PAGE_SIZE;
            d[0].BaseAddress.QuadPart = A740_APERTURE_BASE;
            d[0].Size = A740_APERTURE_SIZE;
            d[0].CommitLimit = ComputeSharedGpuCommitLimit();
            d[0].Flags.Aperture = TRUE;
            d[0].Flags.CacheCoherent = TRUE;
            d[0].Flags.DirectFlip = TRUE;
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYSEGMENT4: {
        DXGK_QUERYSEGMENTOUT4 *s = (DXGK_QUERYSEGMENTOUT4 *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*s)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        LogPrint("QueryAdapterInfo QUERYSEGMENT4 pDesc=%p inStride=%llu sizeof=%llu\n",
                 s->pSegmentDescriptor, (ULONGLONG)s->SegmentDescriptorStride,
                 (ULONGLONG)sizeof(DXGK_SEGMENTDESCRIPTOR4));
        s->NbSegment = 1;
        if (s->pSegmentDescriptor == NULL || s->SegmentDescriptorStride < sizeof(DXGK_SEGMENTDESCRIPTOR4)) {
            s->SegmentDescriptorStride = sizeof(DXGK_SEGMENTDESCRIPTOR4);
        }
        s->PagingBufferSegmentId = 0;
        s->PagingBufferSize = 16 * PAGE_SIZE;
        s->PagingBufferPrivateDataSize = 16 * sizeof(A740_CMD);
        if (s->pSegmentDescriptor != NULL) {
            DXGK_SEGMENTDESCRIPTOR4 *d = (DXGK_SEGMENTDESCRIPTOR4 *)s->pSegmentDescriptor;
            RtlZeroMemory(&d[0], sizeof(d[0]));
            d[0].BaseAddress.QuadPart = A740_APERTURE_BASE;
            d[0].Size = A740_APERTURE_SIZE;
            d[0].CommitLimit = ComputeSharedGpuCommitLimit();
            d[0].Flags.Aperture = TRUE;
            d[0].Flags.CacheCoherent = TRUE;
            d[0].Flags.DirectFlip = TRUE;
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_PHYSICALADAPTERCAPS: {
        DXGK_PHYSICALADAPTERCAPS *p = (DXGK_PHYSICALADAPTERCAPS *)Q->pOutputData;
        SIZE_T need = FIELD_OFFSET(DXGK_PHYSICALADAPTERCAPS, Flags) + sizeof(p->Flags);
        if (Q->OutputDataSize < need) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        HANDLE inHandle = p->DxgkPhysicalAdapterHandle;
        LogPrint("QueryAdapterInfo PHYSICALADAPTERCAPS inHandle=%p size=%u need=%u\n",
                 inHandle, Q->OutputDataSize, (ULONG)need);
        RtlZeroMemory(p, Q->OutputDataSize);
        p->DxgkPhysicalAdapterHandle = (inHandle != NULL) ? inHandle : (A != NULL ? A->Dxgk.DeviceHandle : NULL);
        p->NumExecutionNodes = A740_NUM_NODES;
        p->PagingNodeIndex = A740_NODE_PAGING;
        p->Flags.Value = 0;
        p->Flags.GpuMmuSupported = 1;
        /* VirtualCopyEngineSupported=0 and VPRPagingContextRequired=0: keep VPRPagingNode=0, VirtualCopyNodeIndex=0 */
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUMMUCAPS: {
        DXGK_GPUMMUCAPS *g = (DXGK_GPUMMUCAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*g)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(g, Q->OutputDataSize);
        g->ReadOnlyMemorySupported = 1;
        g->NoExecuteMemorySupported = 1;
        g->ZeroInPteSupported = 1;
        g->CacheCoherentMemorySupported = 1;
        g->ExplicitPageTableInvalidation = 1;
        g->InvalidTlbEntriesNotCached = 1;
        g->PageTableUpdateMode = DXGK_PAGETABLEUPDATE_CPU_VIRTUAL;
        g->VirtualAddressBitCount = A740_VA_BITS;
        g->LeafPageTableSizeFor64KPagesInBytes = 0;
        g->PageTableLevelCount = A740_PT_LEVELS;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_PAGETABLELEVELDESC: {
        const DXGK_QUERYPAGETABLELEVELDESCIN *in = (const DXGK_QUERYPAGETABLELEVELDESCIN *)Q->pInputData;
        DXGK_PAGE_TABLE_LEVEL_DESC *d = (DXGK_PAGE_TABLE_LEVEL_DESC *)Q->pOutputData;
        if (in == NULL || Q->InputDataSize < sizeof(*in) || in->LevelIndex >= 3u) {
            return STATUS_INVALID_PARAMETER;
        }
        if (Q->OutputDataSize < sizeof(*d)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(d, Q->OutputDataSize);
        d->PageTableIndexBitCount = 9;
        d->PageTableSegmentId = 0;
        d->PagingProcessPageTableSegmentId = 0;
        d->PageTableSizeInBytes = PAGE_SIZE;
        d->PageTableAlignmentInBytes = PAGE_SIZE;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYCOLORIMETRYOVERRIDES:
        if (Q->OutputDataSize < sizeof(DXGK_COLORIMETRY)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(Q->pOutputData, Q->OutputDataSize);
        return STATUS_SUCCESS;
    case DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION:
        if (Q->OutputDataSize < sizeof(DXGK_DISPLAY_DRIVERCAPS_EXTENSION)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(Q->pOutputData, Q->OutputDataSize);
        return STATUS_SUCCESS;
    case DXGKQAITYPE_NODEPERFDATA: {
        DXGK_NODE_PERFDATA *np = (DXGK_NODE_PERFDATA *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*np)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(np, Q->OutputDataSize);
        np->Frequency = HwCurrentFreqHz();
        np->MaxFrequency = A740_MAX_FREQ_HZ;
        np->MaxFrequencyOC = A740_MAX_FREQ_HZ;
        np->Voltage = (HwCurrentFState() == 0u) ? 850u : (HwCurrentFState() == 1u ? 720u : 600u);
        np->VoltageMax = 950u;
        np->VoltageMaxOC = 950u;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_ADAPTERPERFDATA: {
        DXGK_ADAPTER_PERFDATA *ap = (DXGK_ADAPTER_PERFDATA *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*ap)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(ap, Q->OutputDataSize);
        ap->MemoryFrequency = 3200000000ULL;
        ap->MaxMemoryFrequency = 3200000000ULL;
        ap->MaxMemoryFrequencyOC = 3200000000ULL;
        ap->Power = (HwCurrentFState() == 0u) ? 3500u : (HwCurrentFState() == 1u ? 800u : 150u);

        ULONG temp = HwReadTsens();
        if (temp > 0 && temp < 1500) {
            ap->Temperature = temp; /* 0.1C deci-Celsius */
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_ADAPTERPERFDATA_CAPS: {
        DXGK_ADAPTER_PERFDATACAPS *pc = (DXGK_ADAPTER_PERFDATACAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*pc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(pc, Q->OutputDataSize);
        pc->MaxMemoryBandwidth = 51200000000ULL; /* 51.2 GB/s LPDDR5X */
        pc->TemperatureMax = 1150u;              /* 115.0 C in deci-Celsius */
        pc->TemperatureWarning = 950u;           /* 95.0 C in deci-Celsius */
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUVERSION: {
        DXGK_GPUVERSION *gv = (DXGK_GPUVERSION *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*gv)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(gv, Q->OutputDataSize);
        RtlStringCbCopyW(gv->BiosVersion, sizeof(gv->BiosVersion), A740_BIOS_VERSION);
        RtlStringCbCopyW(gv->GpuArchitecture, sizeof(gv->GpuArchitecture), A740_ADAPTER_NAME);
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_DEVICE_TYPE_CAPS: {
        DXGK_DEVICE_TYPE_CAPS *dt = (DXGK_DEVICE_TYPE_CAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*dt)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(dt, Q->OutputDataSize);
        dt->Discrete = 0u;
        dt->Detachable = 0u;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_WDDMDEVICECAPS: {
        DXGK_WDDMDEVICECAPS *wdc = (DXGK_WDDMDEVICECAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*wdc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(wdc, Q->OutputDataSize);
        wdc->WDDMVersion = DXGKDDI_WDDMv2_7;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUPCAPS: {
        DXGK_GPUPCAPS *gp = (DXGK_GPUPCAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*gp)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(gp, Q->OutputDataSize);
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_SCANOUT_CAPS: {
        DXGK_QUERY_SCANOUT_CAPS_OUT *sc = (DXGK_QUERY_SCANOUT_CAPS_OUT *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*sc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(sc, Q->OutputDataSize);
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_NUMPOWERCOMPONENTS:
        if (Q->OutputDataSize < sizeof(UINT)) return STATUS_BUFFER_TOO_SMALL;
        *(UINT *)Q->pOutputData = A->PowerCount;
        return STATUS_SUCCESS;
    case DXGKQAITYPE_POWERCOMPONENTINFO: {
        static const char *const names[A740_POWER_COUNT] = { "3D", "PAGING", "3D_VA", "DSI_PANEL", "DP" };
        /* Stable per-component identities for PEP and tracing. */
        static const GUID component = {
            0xf1fbd1e7, 0x7420, 0x4c35, { 0xa5, 0xe2, 0x05, 0xbd, 0x63, 0xf8, 0x1d, 0 }
        };
        DXGK_POWER_RUNTIME_COMPONENT *pc = Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*pc)) return STATUS_BUFFER_TOO_SMALL;
        if (!Q->pInputData || Q->InputDataSize < sizeof(UINT)) return STATUS_INVALID_PARAMETER;
        UINT index = *(const UINT *)Q->pInputData;
        if (index >= A->PowerCount) return STATUS_INVALID_PARAMETER;
        RtlZeroMemory(pc, sizeof(*pc));
        pc->ComponentGuid = component;
        pc->ComponentGuid.Data4[7] = (UCHAR)index;
        pc->Flags.DriverCompletesFStateTransition = FALSE;
        if (index < A740_NUM_NODES) {
            /* Three logical votes on one GMU. F0 permits dynamic scaling.
             * F1/F2 request the light/deep idle OPP, never power removal. */
            pc->ComponentMapping.ComponentType = DXGK_POWER_COMPONENT_ENGINE;
            pc->ComponentMapping.EngineDesc.NodeIndex = index;
            pc->StateCount = 3;
            pc->States[0].NominalPower = 4500000;
            pc->States[1].NominalPower = 800000;
            pc->States[1].TransitionLatency = 1000;
            pc->States[1].ResidencyRequirement = 10000;
            pc->States[2].NominalPower = 150000;
            pc->States[2].TransitionLatency = 10000;
            pc->States[2].ResidencyRequirement = 100000;
        } else {
            /* Neither target supports autonomous self-refresh. Target Dx
             * owns blanking and link teardown. UMA has no switchable segment. */
            pc->ComponentMapping.ComponentType = DXGK_POWER_COMPONENT_MONITOR;
            pc->ComponentMapping.MonitorDesc.VidPnTargetID = index - A740_POWER_PANEL;
            pc->StateCount = 1;
            pc->States[0].NominalPower = index == A740_POWER_PANEL ? 1000000 : 250000;
        }
        return RtlStringCbCopyA((LPSTR)pc->ComponentName, sizeof(pc->ComponentName), names[index]);
    }
    case DXGKQAITYPE_HISTORYBUFFERPRECISION: {
        DXGKARG_HISTORYBUFFERPRECISION *h = (DXGKARG_HISTORYBUFFERPRECISION *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*h)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        h->PrecisionBits = 64;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_UMDRIVERPRIVATE:
        if (Q->OutputDataSize < sizeof(ULONG)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *(PULONG)Q->pOutputData = TOPAZGPU_ESC_MAGIC;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS APIENTRY TgQueryAdapterInfo(const HANDLE hAdapter, const DXGKARG_QUERYADAPTERINFO *Q)
{
    NTSTATUS st;
    static ULONG qaLog = 0;

    st = QueryAdapterInfoInner((const A740_ADAPTER *)hAdapter, Q);
    if ((Q->Type != 24u && Q->Type != 25u) || ++qaLog <= 40u) {
        LogPrint("QueryAdapterInfo type=%u in=%u out=%u -> %08x\n", Q->Type, Q->InputDataSize, Q->OutputDataSize, st);
    }
    return st;
}

/* Dxgkrnl owns the scheduled SubmitCommand[Virtual] references. The
 * private DRM submission path bypasses that scheduler. Its last reference
 * follows the rings to retirement on the passive DCVS worker. Never call
 * Activate from the F-state DDI, a submit DPC, or under a driver lock. */
static BOOLEAN TgActivate(A740_ADAPTER *a, UINT index)
{
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || index >= a->PowerCount ||
        !InterlockedCompareExchange(&a->RuntimeStarted, 0, 0)) return FALSE;
    a->Dxgk.DxgkCbSetPowerComponentActive(a->Dxgk.DeviceHandle, index);
    return TRUE;
}

VOID TgIdle(A740_ADAPTER *a, UINT index)
{
    if (InterlockedCompareExchange(&a->RuntimeStarted, 0, 0))
        a->Dxgk.DxgkCbSetPowerComponentIdle(a->Dxgk.DeviceHandle, index);
}

static NTSTATUS APIENTRY TgEscape(const HANDLE hAdapter, const DXGKARG_ESCAPE *E)
{
    A740_ADAPTER *a = hAdapter;
    if (E == NULL || E->PrivateDriverDataSize < sizeof(struct topazgpu_escape) ||
        E->pPrivateDriverData == NULL || ((ULONG_PTR)E->pPrivateDriverData & 7u) != 0)
        return STATUS_INVALID_PARAMETER;
    struct topazgpu_escape *esc = E->pPrivateDriverData;
    BOOLEAN submit = esc->nr == DRM_COMMAND_BASE + DRM_MSM_GEM_SUBMIT;
    BOOLEAN active = esc->nr != TOPAZGPU_NR_WAIT_SCANOUT_IDLE_V2 &&
                     esc->nr != TOPAZGPU_NR_WSI_PRESENT_READY &&
                     esc->nr != TOPAZGPU_NR_PANEL_SCALING && TgActivate(a, A740_NODE_3D_VA);
    NTSTATUS status = MsmEscape(esc, E->hDevice);
    if (active) {
        if (submit && NT_SUCCESS(status) && esc->ret == 0 &&
            !InterlockedExchange(&a->SubmitReference, 1)) {
            HwDcvsWake();
        } else {
            TgIdle(a, A740_NODE_3D_VA);
        }
    }
    return status;
}

static BOOLEAN WstrEndsWithI(const WCHAR *Buf, USHORT Chars, const WCHAR *Suffix)
{
    USHORT sufLen = 0u;
    while (Suffix[sufLen] != L'\0') {
        sufLen++;
    }
    if (Chars < sufLen) {
        return FALSE;
    }
    const WCHAR *tail = Buf + (Chars - sufLen);
    for (USHORT i = 0u; i < sufLen; i++) {
        WCHAR a = tail[i];
        WCHAR b = Suffix[i];
        if (a >= L'A' && a <= L'Z') a = (WCHAR)(a + (L'a' - L'A'));
        if (b >= L'A' && b <= L'Z') b = (WCHAR)(b + (L'a' - L'A'));
        if (a != b) {
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN DetectCriticalProcess(VOID)
{
    PUNICODE_STRING img = NULL;
    BOOLEAN crit = FALSE;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    if (NT_SUCCESS(SeLocateProcessImageName(PsGetCurrentProcess(), &img)) && img != NULL) {
        if (img->Buffer != NULL && img->Length >= sizeof(WCHAR)) {
            USHORT chars = (USHORT)(img->Length / sizeof(WCHAR));
            if (WstrEndsWithI(img->Buffer, chars, L"\\dwm.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\csrss.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\winlogon.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\logonui.exe")) {
                crit = TRUE;
            }
        }
        ExFreePool(img);
    }
    return crit;
}

static NTSTATUS APIENTRY TgCreateDevice(const HANDLE hAdapter, DXGKARG_CREATEDEVICE *A)
{
    A740_DEVICE *d = (A740_DEVICE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), A740_POOL_TAG);

    if (d == NULL) {
        return STATUS_NO_MEMORY;
    }
    d->Adapter = (A740_ADAPTER *)hAdapter;
    d->Process = (A740_PROCESS *)A->hKmdProcess;
    InitializeListHead(&d->OwnedBos);
    d->Pasid = A->Pasid;
    d->hRtDevice = A->hDevice;
    d->CtxRestoreDone = FALSE;
    if (d->Process != NULL && !d->Process->IsCritical && DetectCriticalProcess()) {
        d->Process->IsCritical = TRUE;
    }
    A->hDevice = d;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyDevice(const HANDLE hDevice)
{
    A740_DEVICE *dev = (A740_DEVICE *)hDevice;
    MsmReleaseOwner(hDevice);
    if (dev != NULL) {
        A740_AS *as = (A740_AS *)InterlockedExchangePointer((PVOID volatile *)&dev->MsmAs, NULL);
        if (as != NULL) {
            HwAsRelease(as);
        }
        ExFreePoolWithTag(dev, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCreateContext(const HANDLE hDevice, DXGKARG_CREATECONTEXT *A)
{
    static ULONG ctxLog = 0;
    A740_DEVICE *dev = (A740_DEVICE *)hDevice;
    A740_CONTEXT *c = (A740_CONTEXT *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*c), A740_POOL_TAG);

    if (c == NULL) {
        return STATUS_NO_MEMORY;
    }
    c->Device = dev;
    c->Process = (dev != NULL) ? dev->Process : NULL;
    c->NodeOrdinal = A->NodeOrdinal;
    c->OwnerPid = c->Process != NULL ? c->Process->OwnerPid :
        (ULONG)(ULONG_PTR)PsGetProcessId(PsGetCurrentProcess());
    c->VirtualAddressing = (BOOLEAN)(A->Flags.VirtualAddressing != 0u);
    A->hContext = c;
    RtlZeroMemory(&A->ContextInfo, sizeof(A->ContextInfo));
    if (A->Flags.VirtualAddressing) {
        /* Full GpuMmu virtual addressing context (supported on BOTH Node 0 3D and Node 1 Copy) */
        A->ContextInfo.DmaBufferSize = 0u;
        A->ContextInfo.DmaBufferPrivateDataSize = 4 * sizeof(A740_CMD);
        A->ContextInfo.DmaBufferSegmentSet = 0u;
        A->ContextInfo.AllocationListSize = 0u;
        A->ContextInfo.PatchLocationListSize = 0u;
        A->ContextInfo.Caps.NoPatchingRequired = 1u;
        A->ContextInfo.Caps.DriverManagesResidency = 1u;
        A->ContextInfo.PagingCompanionNodeId = A740_NODE_PAGING;
    } else {
        /* Physical/GDI/System/legacy CreateContextCb DMA context (DWM + D3D11 + DX12 compat) */
        A->ContextInfo.DmaBufferSize = 16 * PAGE_SIZE;
        A->ContextInfo.DmaBufferPrivateDataSize = 4 * sizeof(A740_CMD);
        A->ContextInfo.DmaBufferSegmentSet = 0u;
        A->ContextInfo.AllocationListSize = 64u;
        A->ContextInfo.PatchLocationListSize = 64u;
        A->ContextInfo.PagingCompanionNodeId = A740_NODE_PAGING;
    }
    if (++ctxLog <= 48u || A->Flags.VirtualAddressing) {
        LogPrint("CreateContext: node=%u aff=0x%x flags=0x%x va=%u noPatch=%u proc=%p asid=%u\n",
                 A->NodeOrdinal, A->EngineAffinity, A->Flags.Value,
                 A->Flags.VirtualAddressing, A->ContextInfo.Caps.NoPatchingRequired,
                 c->Process, c->Process ? (ULONG)c->Process->Asid : 0u);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyContext(const HANDLE hContext)
{
    if (hContext != NULL) {
        ExFreePoolWithTag(hContext, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

/* Aperture page table ("GART") serialized by g_GartLock */
static VOID GartMap(SIZE_T OffsetInPages, PMDL Mdl, ULONG MdlOffset, SIZE_T Pages)
{
    PPFN_NUMBER pfn;
    SIZE_T i;

    if (!g_GartLockInit || Mdl == NULL || OffsetInPages > GART_PAGES || Pages > GART_PAGES - OffsetInPages) {
        return;
    }
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart == NULL) {
        g_Gart = (PPFN_NUMBER)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                              (SIZE_T)GART_PAGES * sizeof(PFN_NUMBER),
                                              A740_POOL_TAG);
    }
    if (g_Gart != NULL) {
        pfn = MmGetMdlPfnArray(Mdl);
        for (i = 0; i < Pages; i++) {
            g_Gart[OffsetInPages + i] = pfn[MdlOffset + i];
        }
    }
    KeReleaseMutex(&g_GartLock, FALSE);
}

static VOID GartUnmap(SIZE_T OffsetInPages, SIZE_T Pages)
{
    if (!g_GartLockInit || OffsetInPages > GART_PAGES || Pages > GART_PAGES - OffsetInPages) {
        return;
    }
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart != NULL) {
        RtlZeroMemory(&g_Gart[OffsetInPages], Pages * sizeof(PFN_NUMBER));
    }
    KeReleaseMutex(&g_GartLock, FALSE);
}

PVOID GartMapVa(ULONGLONG Addr, SIZE_T Bytes, PMDL *Mdl)
{
    SIZE_T first, pages, i;
    PMDL m;
    PPFN_NUMBER pfn;
    PVOID va;
    BOOLEAN ok = TRUE;

    *Mdl = NULL;
    if (!g_GartLockInit || Addr < A740_APERTURE_BASE || (Addr & (PAGE_SIZE - 1)) != 0 ||
        Bytes == 0 || Bytes > A740_APERTURE_SIZE) {
        return NULL;
    }
    first = (SIZE_T)((Addr - A740_APERTURE_BASE) / PAGE_SIZE);
    pages = ROUND_TO_PAGES(Bytes) / PAGE_SIZE;
    if (first > GART_PAGES || pages > GART_PAGES - first) {
        return NULL;
    }
    m = (PMDL)ExAllocatePool2(POOL_FLAG_NON_PAGED, MmSizeOfMdl(NULL, pages * PAGE_SIZE), A740_POOL_TAG);
    if (m == NULL) {
        return NULL;
    }
    MmInitializeMdl(m, NULL, pages * PAGE_SIZE);
    pfn = MmGetMdlPfnArray(m);
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart == NULL) {
        ok = FALSE;
    } else {
        for (i = 0; i < pages; i++) {
            pfn[i] = g_Gart[first + i];
            if (pfn[i] == 0) {
                ok = FALSE;
                break;
            }
        }
    }
    KeReleaseMutex(&g_GartLock, FALSE);
    if (!ok) {
        ExFreePoolWithTag(m, A740_POOL_TAG);
        return NULL;
    }
    m->MdlFlags |= MDL_PAGES_LOCKED;
    va = MmMapLockedPagesSpecifyCache(m, KernelMode, MmCached, NULL, FALSE,
                                      NormalPagePriority | MdlMappingNoExecute);
    if (va == NULL) {
        ExFreePoolWithTag(m, A740_POOL_TAG);
        return NULL;
    }
    *Mdl = m;
    return va;
}

VOID GartUnmapVa(PVOID Va, PMDL Mdl)
{
    if (Va != NULL && Mdl != NULL) {
        MmUnmapLockedPages(Va, Mdl);
        ExFreePoolWithTag(Mdl, A740_POOL_TAG);
    }
}

PUCHAR AllocPixels(A740_ALLOCATION *Al)
{
    if (Al == NULL) {
        return NULL;
    }
    if (Al->Bo != NULL) {
        PVOID kva;
        if ((ULONGLONG)Al->Desc.bo_offset >= (ULONGLONG)Al->Bo->Size) {
            return NULL;
        }
        kva = MsmBoMapKernelVa(Al->Bo);
        return kva != NULL ? (PUCHAR)kva + Al->Desc.bo_offset : NULL;
    }
    if (Al->ApVa != NULL) {
        return (PUCHAR)Al->ApVa;
    }
    return (PUCHAR)Al->PtVa;
}

static VOID AllocUnmapPt(A740_ALLOCATION *Al)
{
    if (Al == NULL || (Al->PtVa == NULL && Al->PtMdl == NULL)) {
        return;
    }
    DispScanoutLock();
    if (Al->PtVa != NULL && Al->PtMdl != NULL) {
        MmUnmapLockedPages(Al->PtVa, Al->PtMdl);
        Al->PtVa = NULL;
    }
    if (Al->PtMdl != NULL) {
        IoFreeMdl(Al->PtMdl);
        Al->PtMdl = NULL;
    }
    Al->PtMappedPages = 0;
    DispScanoutUnlock();
}

static VOID AllocUnmapAperture(A740_ALLOCATION *Al)
{
    if (Al == NULL || Al->ApVa == NULL) {
        return;
    }
    DispScanoutLock();
    if (Al->ApVa != NULL) {
        MmUnmapLockedPages(Al->ApVa, Al->ApMdl);
        if (Al->ApPartial != NULL) {
            IoFreeMdl(Al->ApPartial);
        }
        Al->ApVa = NULL;
        Al->ApMdl = NULL;
        Al->ApPartial = NULL;
        Al->ApBytes = 0;
    }
    DispScanoutUnlock();
}

static VOID AllocMapAperture(A740_ALLOCATION *Al, PMDL Mdl, ULONG MdlOffset, SIZE_T Pages)
{
    PMDL m = Mdl;
    PVOID va;

    if (Al == NULL || Mdl == NULL || Al->Bo != NULL || Pages == 0u || Pages > (0x40000000ULL / PAGE_SIZE)) {
        return;
    }
    AllocUnmapAperture(Al);
    if (MdlOffset != 0u) {
        PUCHAR baseVa = (PUCHAR)MmGetMdlVirtualAddress(Mdl) + (SIZE_T)MdlOffset * PAGE_SIZE;
        m = IoAllocateMdl(baseVa, (ULONG)(Pages * PAGE_SIZE), FALSE, FALSE, NULL);
        if (m == NULL) {
            return;
        }
        IoBuildPartialMdl(Mdl, m, baseVa, (ULONG)(Pages * PAGE_SIZE));
        Al->ApPartial = m;
    }
    va = MmMapLockedPagesSpecifyCache(m, KernelMode, MmCached, NULL, FALSE,
                                      NormalPagePriority | MdlMappingNoExecute);
    if (va == NULL) {
        if (Al->ApPartial != NULL) {
            IoFreeMdl(Al->ApPartial);
            Al->ApPartial = NULL;
        }
        return;
    }
    Al->ApMdl = m;
    Al->ApVa = va;
    Al->ApBytes = Pages * PAGE_SIZE;
}

static VOID TgProcessRelease(A740_PROCESS *Process)
{
    if (InterlockedDecrement(&Process->Refs) == 0) {
        NT_ASSERT(IsListEmpty(&Process->VidMmAllocs));
        ExFreePoolWithTag(Process, A740_POOL_TAG);
    }
}

/* VmLock protects the list. Final release can have dropped Refs to zero
 * before acquiring the same lock to unlink the allocation. */
static BOOLEAN AllocTryReferenceLocked(A740_ALLOCATION *Al)
{
    LONG refs = ReadAcquire(&Al->Refs);
    while (refs > 0) {
        LONG prior = InterlockedCompareExchange(&Al->Refs, refs + 1, refs);
        if (prior == refs) return TRUE;
        refs = prior;
    }
    return FALSE;
}

static VOID AllocRelease(A740_ALLOCATION *Al)
{
    if (Al == NULL || InterlockedDecrement(&Al->Refs) != 0) {
        return;
    }
    A740_PROCESS *owner = (A740_PROCESS *)InterlockedExchangePointer(
        (PVOID volatile *)&Al->VidMmOwnerProcess, NULL);
    if (owner != NULL) {
        KIRQL oldIrql;
        KeAcquireSpinLock(&owner->VmLock, &oldIrql);
        RemoveEntryList(&Al->VidMmProcLink);
        KeReleaseSpinLock(&owner->VmLock, oldIrql);
        TgProcessRelease(owner);
    }
    /* Destroy quiesces the MDL. Failed multi-allocation creation also
     * reaches here, before the shell has ever received any pages. */
    if (Al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && Al->Bo != NULL)
        MsmBoDetachVidMmShell(Al->Bo, Al);
    AllocUnmapAperture(Al);
    AllocUnmapPt(Al);
    if (Al->Bo != NULL) {
        MsmBoRelease(Al->Bo, Al);
    }
    ExFreePoolWithTag(Al, A740_POOL_TAG);
}

static const struct topazgpu_alloc *FindAllocDesc(const VOID *Priv, UINT Size)
{
    const struct topazgpu_alloc *d = (const struct topazgpu_alloc *)Priv;
    return (d != NULL && Size >= sizeof(*d) && d->magic == TOPAZGPU_ALLOC_MAGIC) ? d : NULL;
}

static NTSTATUS APIENTRY TgCreateAllocation(const HANDLE hAdapter, DXGKARG_CREATEALLOCATION *A)
{
    ULONG i;
    static ULONG logCount = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    for (i = 0; i < A->NumAllocations; i++) {
        DXGK_ALLOCATIONINFO *ai = &A->pAllocationInfo[i];
        const struct topazgpu_alloc *d = FindAllocDesc(ai->pPrivateDriverData, ai->PrivateDriverDataSize);
        A740_ALLOCATION *al;

        if (d == NULL) {
            d = FindAllocDesc(A->pPrivateDriverData, A->PrivateDriverDataSize);
        }
        al = (A740_ALLOCATION *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*al), A740_POOL_TAG);
        if (al == NULL) {
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                A->pAllocationInfo[j].hAllocation = NULL;
            }
            return STATUS_NO_MEMORY;
        }
        al->Refs = 1;
        if (d != NULL) {
            al->Desc = *d;
        } else {
            al->Desc.magic = TOPAZGPU_ALLOC_MAGIC;
            al->Desc.size = PAGE_SIZE;
        }
        if (al->Desc.size == 0) {
            ULONGLONG prod = (ULONGLONG)al->Desc.pitch * (ULONGLONG)al->Desc.height;
            if (prod > 0x20000000ULL) {
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
            al->Desc.size = (ULONG)prod;
        }
        if (al->Desc.size > 0x20000000u) {
            ExFreePoolWithTag(al, A740_POOL_TAG);
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                A->pAllocationInfo[j].hAllocation = NULL;
            }
            return STATUS_INVALID_PARAMETER;
        }
        al->Size = ROUND_TO_PAGES(al->Desc.size != 0 ? al->Desc.size : PAGE_SIZE);

        /* GDI texture surfaces (window redirection) get a BO so DWM on the UMD can sample them.
         * Never fabricate a private BO for bo==0 standard PRIMARY allocations created by win32k/dxgkrnl:
         * dxgmms2 owns their backing pages, so a private zero-filled BO would scan out pure black. */
        if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO) {
            KeInitializeMutex(&al->VidMmLock, 0);
            if (al->Desc.bo && al->Desc.size && !al->Desc.bo_offset)
                al->Bo = MsmBoAcquireVidMmShell(al->Desc.bo, al->Size, al);
            if (al->Bo == NULL) {
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
        } else if (al->Desc.bo == 0 && al->Desc.kind == TOPAZGPU_ALLOC_GDI &&
            al->Desc.reserved[0] == D3DKMDT_GDISURFACE_TEXTURE &&
            d != NULL && ai->pPrivateDriverData != NULL &&
            ai->PrivateDriverDataSize >= sizeof(*d)) {
            al->Bo = MsmBoCreate(al->Size);
            if (al->Bo == NULL) {
                LogPrint("CreateAllocation: GDI texture MsmBoCreate(%llu) FAILED (%ux%u pitch=%u)\n",
                         (ULONGLONG)al->Size, al->Desc.width, al->Desc.height, al->Desc.pitch);
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_NO_MEMORY;
            }
            al->Desc.bo = al->Bo->Handle;
            al->Desc.bo_offset = 0;
            ((struct topazgpu_alloc *)ai->pPrivateDriverData)->bo = al->Desc.bo;
        } else if (al->Desc.bo != 0) {
            SIZE_T checkSize = al->Desc.size != 0 ? (SIZE_T)al->Desc.size : PAGE_SIZE;
            al->Bo = MsmBoAcquire(al);
            /* 64-bit sum: bo_offset and size are 32-bit values from the (user-mode) allocation private
             * data; a 32-bit sum can wrap and let AllocPixels() point far outside the BO. */
            if (al->Bo == NULL ||
                (ULONGLONG)al->Bo->Size < (ULONGLONG)al->Desc.bo_offset + (ULONGLONG)checkSize) {
                if (al->Bo != NULL) {
                    MsmBoRelease(al->Bo, al);
                }
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
        }
        ai->hAllocation = al;
        ai->Alignment = 0;
        ai->PitchAlignedSize = 0;
        ai->HintedBank.Value = 0;
        ai->MaximumRenamingListLength = 0;
        ai->AllocationPriority = D3DDDI_ALLOCATIONPRIORITY_NORMAL;
        ai->Flags.Value = 0;
        ai->Flags.CpuVisible = 1;
        if (al->Desc.kind == TOPAZGPU_ALLOC_SYSMEM) {
            /* Caller-provided ExistingSysMem (e.g. D3D12 CPU-visible texture pages wrapped via AllocateCb). */
            ai->Size = al->Size;
            ai->PreferredSegment.Value = 0;
            ai->SupportedReadSegmentSet = 0;
            ai->SupportedWriteSegmentSet = 0;
            ai->EvictionSegmentSet = 0;
            ai->Flags.ExistingSysMem = 1;
            ai->Flags.Cached = 1;
        } else if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO) {
            /* WDDM 2.7 VidMm-managed GPU BO: dxgmms2 owns demand-zero pageable system memory,
             * Task Manager per-process Shared GPU Memory accounting, and Evict/MakeResident paging. */
            ai->Size = al->Size;
            ai->PreferredSegment.Value = 0;
            ai->PreferredSegment.SegmentId0 = 1;
            ai->SupportedReadSegmentSet = 1;
            ai->SupportedWriteSegmentSet = 1;
            ai->EvictionSegmentSet = 1;
            ai->Flags.Cached = 1;
        } else {
            /* Avoid 2x RAM double-allocation in dxgmms2 for UMD-owned non-primary/non-present shared surfaces:
             * physical backing already lives in al->Bo (MsmBoCreate/GemNew) and AllocPixels/topaz_wddm
             * always access al->Bo directly, never dxgmms2's Aperture backing pages. Keep full al->Size
             * for PRIMARY, PRESENT (swapchain backbuffers), GDI, and bo==0 standard surfaces so
             * win32k/dxgkrnl BitBlt-present validation stays intact. */
            ai->Size = (al->Bo != NULL && al->Desc.kind == TOPAZGPU_ALLOC_UMD &&
                        (al->Desc.flags & (TOPAZGPU_ALLOC_F_PRIMARY | TOPAZGPU_ALLOC_F_PRESENT)) == 0)
                       ? PAGE_SIZE : al->Size;
            ai->PreferredSegment.Value = 0;
            ai->PreferredSegment.SegmentId0 = 1;
            ai->SupportedReadSegmentSet = 1;
            ai->SupportedWriteSegmentSet = 1;
            ai->EvictionSegmentSet = 1;
        }
        if (++logCount <= 30) {
            LogPrint("CreateAllocation %p: kind=%u %ux%u pitch=%u fmt=%u bo=%u sz=%u%s\n",
                     al, al->Desc.kind, al->Desc.width, al->Desc.height, al->Desc.pitch,
                     al->Desc.format, al->Desc.bo, (ULONG)al->Size,
                     (al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) ? " PRIMARY" : "");
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyAllocation(const HANDLE hAdapter, const DXGKARG_DESTROYALLOCATION *A)
{
    ULONG i;

    UNREFERENCED_PARAMETER(hAdapter);
    /* A failed fence wait must never leave the caller holding a list with
     * freed entries. Quiesce the entire batch before dropping any reference. */
    for (i = 0; i < A->NumAllocations; i++) {
        A740_ALLOCATION *al = (A740_ALLOCATION *)A->pAllocationList[i];
        if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && al->Bo) {
            KeWaitForSingleObject(&al->VidMmLock, Executive, KernelMode, FALSE, NULL);
            NTSTATUS st = MsmBoVidMmEvictPages(al->Bo, al);
            if (NT_SUCCESS(st)) al->VidMmDestroyed = TRUE;
            KeReleaseMutex(&al->VidMmLock, FALSE);
            if (!NT_SUCCESS(st)) {
                /* Earlier MDLs are still owned by their allocations. Let
                 * subsequent paging requests recommit them or retry teardown. */
                for (ULONG j = 0; j < i; ++j) {
                    A740_ALLOCATION *prev = (A740_ALLOCATION *)A->pAllocationList[j];
                    if (prev->Desc.kind != TOPAZGPU_ALLOC_VIDMM_BO || !prev->Bo) continue;
                    KeWaitForSingleObject(&prev->VidMmLock, Executive, KernelMode, FALSE, NULL);
                    prev->VidMmDestroyed = FALSE;
                    KeReleaseMutex(&prev->VidMmLock, FALSE);
                }
                return st;
            }
        }
    }
    for (i = 0; i < A->NumAllocations; i++) {
        A740_ALLOCATION *al = (A740_ALLOCATION *)A->pAllocationList[i];
        WriteULong64Release(&al->VidMmGpuVa, 0);
        DispAllocDestroyed(al);
        AllocRelease(al);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDescribeAllocation(const HANDLE hAdapter, DXGKARG_DESCRIBEALLOCATION *A)
{
    A740_ALLOCATION *al = (A740_ALLOCATION *)A->hAllocation;
    static ULONG descLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    A->Width = al->Desc.width;
    A->Height = al->Desc.height;
    A->Format = al->Desc.format != 0 ? (D3DDDIFORMAT)al->Desc.format : D3DDDIFMT_X8R8G8B8;
    A->MultisampleMethod.NumSamples = 0;
    A->MultisampleMethod.NumQualityLevels = 0;
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u &&
        al->Desc.reserved[2] != 0u && al->Desc.reserved[3] != 0u) {
        A->RefreshRate.Numerator = al->Desc.reserved[2];
        A->RefreshRate.Denominator = al->Desc.reserved[3];
    } else {
        UINT hz = DispGetSourceRefreshHz(al->Desc.vidpn);
        A->RefreshRate.Numerator = hz ? hz : 60u;
        A->RefreshRate.Denominator = 1u;
    }
    A->PrivateDriverFormatAttribute = 0;
    A->Rotation = D3DDDI_ROTATION_IDENTITY;
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u) {
        ULONG rot = (al->Desc.flags & TOPAZGPU_ALLOC_ROT_MASK) >> TOPAZGPU_ALLOC_ROT_SHIFT;
        if (rot >= 1u && rot <= 4u) {
            A->Rotation = (D3DDDI_ROTATION)rot;
        } else if (A->Flags.CheckDisplayMode) {
            A->Rotation = DispGetSourceRotation(al->Desc.vidpn);
        }
    }
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u &&
        (++descLog <= 20u || A->Rotation != D3DDDI_ROTATION_IDENTITY)) {
        LogPrint("DescribeAllocation src=%u %ux%u fmt=%u hz=%u/%u rot=%u kind=%u fl=0x%x\n",
                 al->Desc.vidpn, A->Width, A->Height, (ULONG)A->Format,
                 A->RefreshRate.Numerator, A->RefreshRate.Denominator,
                 (ULONG)A->Rotation, al->Desc.kind, A->Flags.Value);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetStandardAllocationDriverData(const HANDLE hAdapter,
                                                           DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA *A)
{
    struct topazgpu_alloc d;

    UNREFERENCED_PARAMETER(hAdapter);
    RtlZeroMemory(&d, sizeof(d));
    d.magic = TOPAZGPU_ALLOC_MAGIC;
    d.kind = A->StandardAllocationType;
    switch (A->StandardAllocationType) {
    case D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE:
        d.width = A->pCreateSharedPrimarySurfaceData->Width;
        d.height = A->pCreateSharedPrimarySurfaceData->Height;
        d.format = A->pCreateSharedPrimarySurfaceData->Format;
        d.vidpn = A->pCreateSharedPrimarySurfaceData->VidPnSourceId;
        d.flags = TOPAZGPU_ALLOC_F_PRIMARY;
        d.reserved[2] = A->pCreateSharedPrimarySurfaceData->RefreshRate.Numerator;
        d.reserved[3] = A->pCreateSharedPrimarySurfaceData->RefreshRate.Denominator;
        break;
    case D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE:
        d.width = A->pCreateShadowSurfaceData->Width;
        d.height = A->pCreateShadowSurfaceData->Height;
        d.format = A->pCreateShadowSurfaceData->Format;
        A->pCreateShadowSurfaceData->Pitch = d.width * 4;
        break;
    case D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE:
        d.width = A->pCreateStagingSurfaceData->Width;
        d.height = A->pCreateStagingSurfaceData->Height;
        d.format = D3DDDIFMT_X8R8G8B8;
        A->pCreateStagingSurfaceData->Pitch = d.width * 4;
        break;
    case D3DKMDT_STANDARDALLOCATION_GDISURFACE:
        d.width = A->pCreateGdiSurfaceData->Width;
        d.height = A->pCreateGdiSurfaceData->Height;
        d.format = A->pCreateGdiSurfaceData->Format;
        d.reserved[0] = A->pCreateGdiSurfaceData->Type;
        /* Adreno 740 / Turnip linear 2D textures require 256-byte row pitch alignment
         * (e.g. 3048x2032 -> pitch 12288, size 24,969,216 B; 1524x1016 -> pitch 6144).
         * Without alignment, DWM's OpenResource import of GDI redirection textures
         * (such as desktop wallpaper) fails with VK_ERROR_INVALID_EXTERNAL_HANDLE. */
        if (d.width <= 16384u &&
            (A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE ||
             A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE_CPUVISIBLE ||
             A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE_CROSSADAPTER)) {
            d.pitch = (d.width * 4u + 255u) & ~255u;
        } else {
            d.pitch = d.width * 4u;
        }
        A->pCreateGdiSurfaceData->Pitch = d.pitch;
        break;
    default:
        return STATUS_NOT_SUPPORTED;
    }
    if (d.width == 0u || d.height == 0u || d.width > 16384u || d.height > 16384u) {
        return STATUS_INVALID_PARAMETER;
    }
    if (d.pitch == 0u) {
        d.pitch = d.width * 4u;
    }
    {
        ULONGLONG sz64 = (ULONGLONG)d.pitch * (ULONGLONG)d.height;
        if (sz64 == 0ULL || sz64 > 0x20000000ULL) {
            return STATUS_INVALID_PARAMETER;
        }
        d.size = (unsigned)sz64;
    }
    if (A->pAllocationPrivateDriverData != NULL) {
        RtlCopyMemory(A->pAllocationPrivateDriverData, &d, sizeof(d));
    }
    A->AllocationPrivateDriverDataSize = sizeof(d);
    A->ResourcePrivateDriverDataSize = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgOpenAllocation(const HANDLE hDevice, const DXGKARG_OPENALLOCATION *A)
{
    ULONG i;
    A740_DEVICE *d = (A740_DEVICE *)hDevice;

    if (d == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    for (i = 0; i < A->NumAllocations; i++) {
        DXGKARGCB_GETHANDLEDATA g;
        A740_ALLOCATION *al = NULL;

        g.hObject = A->pOpenAllocation[i].hAllocation;
        g.Type = DXGK_HANDLE_ALLOCATION;
        g.Flags.Value = 0;
        /* WDDM 2.0+ forbids calling legacy DxgkCbGetHandleData (dxgkrnl logs
         * "WDDM2 driver calls WDDM1.x DDI!" and returns NULL, breaking all
         * TgPresent Blt src/dst handles). Use DxgkCbAcquireHandleData /
         * DxgkCbReleaseHandleData whenever available. */
        if (d->Adapter->Dxgk.DxgkCbAcquireHandleData != NULL &&
            d->Adapter->Dxgk.DxgkCbReleaseHandleData != NULL) {
            DXGKARG_RELEASE_HANDLE relHandle = NULL;
            al = (A740_ALLOCATION *)d->Adapter->Dxgk.DxgkCbAcquireHandleData(&g, &relHandle);
            if (al != NULL) {
                InterlockedIncrement(&al->Refs);
            }
            if (relHandle != NULL) {
                DXGKARGCB_RELEASEHANDLEDATA rel;
                rel.ReleaseHandle = relHandle;
                rel.Type = DXGK_HANDLE_ALLOCATION;
                d->Adapter->Dxgk.DxgkCbReleaseHandleData(rel);
            }
        } else {
            al = (A740_ALLOCATION *)d->Adapter->Dxgk.DxgkCbGetHandleData(&g);
            if (al != NULL) {
                InterlockedIncrement(&al->Refs);
            }
        }
        if (al == NULL) {
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pOpenAllocation[j].hDeviceSpecificAllocation);
                A->pOpenAllocation[j].hDeviceSpecificAllocation = NULL;
            }
            return STATUS_INVALID_HANDLE;
        }
        if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && A->Flags.Create && d->Process != NULL) {
            A740_PROCESS *proc = d->Process;
            KIRQL oldIrql;
            KeAcquireSpinLock(&proc->VmLock, &oldIrql);
            if (InterlockedCompareExchangePointer(
                    (PVOID volatile *)&al->VidMmOwnerProcess, proc, NULL) == NULL) {
                /* The open handle keeps al alive. Its list entry in turn
                 * keeps VmLock alive even after TgDestroyProcess. */
                InterlockedIncrement(&proc->Refs);
                InsertTailList(&proc->VidMmAllocs, &al->VidMmProcLink);
            }
            KeReleaseSpinLock(&proc->VmLock, oldIrql);
        }
        A->pOpenAllocation[i].hDeviceSpecificAllocation = al;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCloseAllocation(const HANDLE hDevice, const DXGKARG_CLOSEALLOCATION *A)
{
    ULONG i;

    UNREFERENCED_PARAMETER(hDevice);
    if (A != NULL && A->pOpenHandleList != NULL) {
        for (i = 0; i < A->NumAllocations; i++) {
            AllocRelease((A740_ALLOCATION *)A->pOpenHandleList[i]);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRender(const HANDLE hContext, DXGKARG_RENDER *A)
{
    A740_CONTEXT *ctx = (A740_CONTEXT *)hContext;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->pDmaBuffer == NULL || A->DmaSize < A->CommandLength) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    if (ctx != NULL && ctx->NodeOrdinal == A740_NODE_3D && ctx->OwnerPid != 0u &&
        A->pCommand != NULL && A->CommandLength == 8u &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSize >= sizeof(A740_CMD)) {
        ULONG magic = 0u;
        __try {
            ProbeForRead((PVOID)A->pCommand, 8u, 4u);
            magic = ((const ULONG *)A->pCommand)[0];
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            magic = 0u;
        }
        if (magic == A740_TELEM_MAGIC) {
            A740_CMD *tc = (A740_CMD *)A->pDmaBufferPrivateData;
            RtlZeroMemory(tc, sizeof(*tc));
            tc->Op = A740_CMD_TELEM;
            tc->Payload.Telemetry = HwCaptureTelemetry(ctx->OwnerPid);
            A->pDmaBufferPrivateData = tc + 1;
        }
    }
    A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + A->CommandLength;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPresent(const HANDLE hContext, DXGKARG_PRESENT *A)
{
    static ULONG presLog = 0;
    A740_CONTEXT *ctx = (A740_CONTEXT *)hContext;
    A740_CMD *c = (A740_CMD *)A->pDmaBufferPrivateData;
    const DXGK_ALLOCATIONLIST *src = A->pAllocationList ? &A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX] : NULL;
    const DXGK_ALLOCATIONLIST *dst = A->pAllocationList ? &A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX] : NULL;
    ULONG i;

    if (A->Flags.Flip || A->Flags.RedirectedFlip) {
        /* RedirectedFlip (client Flip-Model -> DWM composition):
         * Turnip/DXVK uses VM_BIND (MSM_SUBMIT_NO_IMPLICIT), so DWM's Ring 0 compositor
         * submit does not carry the client's BO in snapshot.bos[] and can preempt Ring 2
         * mid-frame before the client finishes drawing (e.g. missing top/bottom UI bars).
         * Wait on the source BO's in-flight producer GPU fence before releasing the buffer
         * to dxgkrnl/DWM; never block DWM's own direct Flip path. */
        if (A->Flags.RedirectedFlip && src != NULL && src->hDeviceSpecificAllocation != NULL) {
            A740_ALLOCATION *srcAl = (A740_ALLOCATION *)src->hDeviceSpecificAllocation;
            if (srcAl->Bo != NULL) {
                ULONG waitFence = KeGetCurrentIrql() == PASSIVE_LEVEL ? MsmPresentFence(srcAl) : 0u;
                if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
                    static ULONG s_RedirWaitLogs = 0u;
                    if (!HwWaitFenceEx(waitFence, 100u, FALSE))
                        return HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
                    if (++s_RedirWaitLogs <= 8u) {
                        LogPrint("ddi: RedirectedFlip synced producer fence=%u bo=%u (%ux%u)\n",
                                 waitFence, srcAl->Bo->Handle, srcAl->Desc.width, srcAl->Desc.height);
                    }
                }
                MsmMarkRedirected(srcAl->Bo);
            }
        }
        return STATUS_SUCCESS;
    }
    if (A->DmaSize < 8u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) || c == NULL || A->pDmaBuffer == NULL) {
        if (++presLog <= 32u) {
            LogPrint("TgPresent INSUF: fl=0x%x va=%u dma=%p/%u priv=%p/%u need=%u patch=%p/%u\n",
                     A->Flags.Value, ctx ? (ULONG)ctx->VirtualAddressing : 0u,
                     A->pDmaBuffer, A->DmaSize, A->pDmaBufferPrivateData,
                     A->DmaBufferPrivateDataSize, (ULONG)sizeof(A740_CMD),
                     A->pPatchLocationListOut, A->PatchLocationListOutSize);
        }
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    RtlZeroMemory(c, sizeof(*c));
    c->Op = A740_CMD_NOP;
    if ((A->Flags.Blt || A->Flags.ColorFill) && dst != NULL && dst->hDeviceSpecificAllocation != NULL) {
        c->Op = A->Flags.Blt ? A740_CMD_BLT : A740_CMD_FILL;
        c->Src = src ? (A740_ALLOCATION *)src->hDeviceSpecificAllocation : NULL;
        c->Dst = (A740_ALLOCATION *)dst->hDeviceSpecificAllocation;
        c->SrcRect = A->SrcRect;
        c->DstRect = A->DstRect;
        c->Color = A->Color;
        if (A->SubRectCnt > 0u && A->SubRectCnt <= A740_CMD_MAX_RECTS && A->pDstSubRects != NULL) {
            c->NumRects = A->SubRectCnt;
            for (i = 0; i < A->SubRectCnt; i++) {
                c->Payload.Rects[i] = A->pDstSubRects[i];
            }
        } else if (A->SubRectCnt > A740_CMD_MAX_RECTS && A->pDstSubRects != NULL) {
            ULONG maxSub = (A->SubRectCnt > 65536u) ? 65536u : A->SubRectCnt;
            RECT b = A->pDstSubRects[0];
            for (i = 1; i < maxSub; i++) {
                if (A->pDstSubRects[i].left < b.left)     b.left = A->pDstSubRects[i].left;
                if (A->pDstSubRects[i].top < b.top)       b.top = A->pDstSubRects[i].top;
                if (A->pDstSubRects[i].right > b.right)   b.right = A->pDstSubRects[i].right;
                if (A->pDstSubRects[i].bottom > b.bottom) b.bottom = A->pDstSubRects[i].bottom;
            }
            c->NumRects = 1u;
            c->Payload.Rects[0] = b;
        }
        if (c->Op == A740_CMD_BLT && c->Src == NULL) {
            c->Op = A740_CMD_NOP;
        }
        /* Legacy BitBlt swapchains (Composed: Copy with GPU GDI, e.g. Flutter/ANGLE/FlClash):
         * Wait for the source BO's in-flight producer GPU fence on the calling app's own thread
         * at PASSIVE_LEVEL before dxgkrnl submits A740_CMD_BLT onto Node 0, so a slow client
         * GPU frame never blocks EngThread (DWM Node 0 / Paging Node 1 / 3D-VA Node 2). */
        if (c->Op == A740_CMD_BLT && c->Src->Bo != NULL &&
            KeGetCurrentIrql() == PASSIVE_LEVEL) {
            ULONG waitFence = MsmPresentFence(c->Src);
            if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
                (void)HwWaitFenceEx(waitFence, 250u, FALSE);
            }
        }
    }
    if (c->Op != A740_CMD_NOP && A->pPatchLocationListOut != NULL && A->PatchLocationListOutSize >= 2u &&
        (ctx == NULL || !ctx->VirtualAddressing)) {
        D3DDDI_PATCHLOCATIONLIST *pl = A->pPatchLocationListOut;
        RtlZeroMemory(pl, 2u * sizeof(*pl));
        pl[0].AllocationIndex = (c->Op == A740_CMD_FILL) ? DXGK_PRESENT_DESTINATION_INDEX : DXGK_PRESENT_SOURCE_INDEX;
        pl[0].SlotId = 1u;
        pl[0].DriverId = 1u;
        pl[0].PatchOffset = 0u;
        if (c->Op == A740_CMD_FILL) {
            A->pPatchLocationListOut = pl + 1;
        } else {
            pl[1].AllocationIndex = DXGK_PRESENT_DESTINATION_INDEX;
            pl[1].SlotId = 2u;
            pl[1].DriverId = 2u;
            pl[1].PatchOffset = 4u;
            A->pPatchLocationListOut = pl + 2;
        }
    }
    ((PULONG)A->pDmaBuffer)[0] = c->Op;
    ((PULONG)A->pDmaBuffer)[1] = 0u;
    A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 8;
    A->pDmaBufferPrivateData = c + 1;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPatch(const HANDLE hAdapter, const DXGKARG_PATCH *A)
{
    ULONG off;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A->pDmaBufferPrivateData == NULL || A->pAllocationList == NULL) {
        return STATUS_SUCCESS;
    }
    for (off = A->DmaBufferPrivateDataSubmissionStartOffset;
         off + sizeof(A740_CMD) <= A->DmaBufferPrivateDataSubmissionEndOffset;
         off += (ULONG)sizeof(A740_CMD)) {
        A740_CMD *c = (A740_CMD *)((PUCHAR)A->pDmaBufferPrivateData + off);
        if (c->Op != A740_CMD_BLT && c->Op != A740_CMD_FILL) {
            continue;
        }
        if (A->AllocationListSize > DXGK_PRESENT_DESTINATION_INDEX) {
            c->SrcSeg = A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX].SegmentId;
            c->SrcAddr = (ULONGLONG)A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX].PhysicalAddress.QuadPart;
            c->DstSeg = A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX].SegmentId;
            c->DstAddr = (ULONGLONG)A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX].PhysicalAddress.QuadPart;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSubmitCommand(const HANDLE hAdapter, const DXGKARG_SUBMITCOMMAND *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    const UCHAR *cmds = NULL;
    ULONG bytes = 0;
    A740_TELEMETRY sample = { 0 };
    BOOLEAN isPaging = (BOOLEAN)(A->Flags.Paging || A->Flags.ContextSwitch ||
                                 A->Flags.NullRendering || A->Flags.Flip);

    if (!A->Flags.NullRendering &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSubmissionEndOffset > A->DmaBufferPrivateDataSubmissionStartOffset &&
        A->DmaBufferPrivateDataSubmissionEndOffset <= A->DmaBufferPrivateDataSize) {
        cmds = (const UCHAR *)A->pDmaBufferPrivateData + A->DmaBufferPrivateDataSubmissionStartOffset;
        bytes = A->DmaBufferPrivateDataSubmissionEndOffset - A->DmaBufferPrivateDataSubmissionStartOffset;
        if (!isPaging && A->NodeOrdinal == A740_NODE_3D && bytes == sizeof(A740_CMD)) {
            A740_CMD tc;
            RtlCopyMemory(&tc, cmds, sizeof(tc));
            if (tc.Op == A740_CMD_TELEM) {
                sample = tc.Payload.Telemetry;
                cmds = NULL;
                bytes = 0u;
            }
        }
    }
    ULONG prio = (A->Flags.Paging || A->Flags.ContextSwitch || A->Flags.Flip) ? 0u : 2u;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    if (A->SubmissionFenceId != 0u) {
        a->LastSubmittedFence[node] = A->SubmissionFenceId;
    }
    if (!NT_SUCCESS(EngSubmitNodePrioEx(node, cmds, bytes, A->SubmissionFenceId, isPaging, prio, sample))) {
        CompleteFence(a, node, A->SubmissionFenceId);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPreemptCommand(const HANDLE hAdapter, const DXGKARG_PREEMPTCOMMAND *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;

    if (!NT_SUCCESS(EngPreemptNode(node, A->PreemptionFenceId))) {
        EngPurgeNode(node);
        PreemptFence(a, node, A->PreemptionFenceId);
    }
    return STATUS_SUCCESS;
}

/* A page-table invalidation without hAllocation can start in a hole or
 * span several allocations. Pin the next overlapping entry before releasing
 * the current one. Neither the per-allocation mutex nor a GPU fence may be
 * waited on under the process list spinlock. */
static NTSTATUS VidMmInvalidateRange(A740_PROCESS *Proc, ULONG64 Va, UINT Count)
{
    A740_ALLOCATION *held = NULL;
    for (;;) {
        KIRQL irql;
        A740_ALLOCATION *next = NULL;
        ULONGLONG first;
        KeAcquireSpinLock(&Proc->VmLock, &irql);
        PLIST_ENTRY e = held ? held->VidMmProcLink.Flink : Proc->VidMmAllocs.Flink;
        for (; e != &Proc->VidMmAllocs; e = e->Flink) {
            A740_ALLOCATION *cand = CONTAINING_RECORD(e, A740_ALLOCATION, VidMmProcLink);
            ULONG64 base = ReadULong64Acquire(&cand->VidMmGpuVa);
            if (MsmVidMmOverlap(base, cand->Size, Va, Count, &first) &&
                AllocTryReferenceLocked(cand)) {
                next = cand;
                break;
            }
        }
        KeReleaseSpinLock(&Proc->VmLock, irql);
        AllocRelease(held);
        if (!next) return STATUS_SUCCESS;
        held = next;

        KeWaitForSingleObject(&held->VidMmLock, Executive, KernelMode, FALSE, NULL);
        NTSTATUS st = STATUS_SUCCESS;
        ULONG64 base = ReadULong64Acquire(&held->VidMmGpuVa);
        UINT pages = MsmVidMmOverlap(base, held->Size, Va, Count, &first);
        if (pages && !held->VidMmDestroyed && held->PtMdl && held->PtMappedPages) {
            st = MsmBoVidMmEvictPages(held->Bo, held);
            if (NT_SUCCESS(st)) {
                PPFN_NUMBER pfns = MmGetMdlPfnArray(held->PtMdl);
                for (UINT i = 0; i < pages; ++i)
                    held->PtMappedPages = MsmVidMmSetPage(&pfns[first + i], 0, held->PtMappedPages);
            }
        }
        KeReleaseMutex(&held->VidMmLock, FALSE);
        if (!NT_SUCCESS(st)) {
            AllocRelease(held);
            return st;
        }
    }
}

/* Called under VidMmLock. Detach the old MDL before replacing any PFN. */
static NTSTATUS VidMmUpdatePages(A740_ALLOCATION *Al, const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *U)
{
    const SIZE_T pages = Al->Size >> PAGE_SHIFT;
    ULONGLONG offset = U->AllocationOffsetInBytes;
    UINT count = U->NumPageTableEntries;
    if (Al->VidMmDestroyed) return STATUS_INVALID_HANDLE;
    if (!MsmVidMmPageRange(offset, Al->Size, count)) return STATUS_INVALID_PARAMETER;
    SIZE_T first = (SIZE_T)(offset >> PAGE_SHIFT);
    ULONG64 base = U->FirstPteVirtualAddress > offset ? U->FirstPteVirtualAddress - offset : 0;

    PPFN_NUMBER pfns = Al->PtMdl ? MmGetMdlPfnArray(Al->PtMdl) : NULL;
    BOOLEAN changed = FALSE;
    for (UINT i = 0; i < count; ++i) {
        const DXGK_PTE *pte = &U->pPageTableEntries[MsmVidMmPteIndex(U->Flags.Repeat, i)];
        ULONGLONG pfn = pte->Valid && !pte->Zero ? pte->PageAddress : 0;
        if (pfn >= MSM_VIDMM_PFN_LIMIT) return STATUS_INVALID_PARAMETER;
        if (pfn != (pfns ? pfns[first + i] : 0)) changed = TRUE;
    }
    if (changed) {
        if (!pfns) {
            Al->PtMdl = IoAllocateMdl(NULL, (ULONG)Al->Size, FALSE, FALSE, NULL);
            if (!Al->PtMdl) return STATUS_INSUFFICIENT_RESOURCES;
            Al->PtMdl->MdlFlags |= MDL_PAGES_LOCKED;
            pfns = MmGetMdlPfnArray(Al->PtMdl);
            RtlZeroMemory(pfns, pages * sizeof(*pfns));
        } else if (Al->PtMappedPages == pages) {
            NTSTATUS st = MsmBoVidMmEvictPages(Al->Bo, Al);
            if (!NT_SUCCESS(st)) return st;
        }
        for (UINT i = 0; i < count; ++i) {
            const DXGK_PTE *pte = &U->pPageTableEntries[MsmVidMmPteIndex(U->Flags.Repeat, i)];
            ULONGLONG pfn = pte->Valid && !pte->Zero ? pte->PageAddress : 0;
            Al->PtMappedPages = MsmVidMmSetPage(&pfns[first + i], pfn, Al->PtMappedPages);
        }
    }
    if (base) WriteULong64Release(&Al->VidMmGpuVa, base);
    if (Al->PtMappedPages == pages)
        return MsmBoVidMmCommitPages(Al->Bo, Al, Al->PtMdl);
    return STATUS_SUCCESS;
}

static NTSTATUS BuildPagingBuffer(const HANDLE hAdapter, DXGKARG_BUILDPAGINGBUFFER *A)
{
    A740_CMD *c;

    UNREFERENCED_PARAMETER(hAdapter);
    switch (A->Operation) {
    case DXGK_OPERATION_MAP_APERTURE_SEGMENT:
        GartMap(A->MapApertureSegment.OffsetInPages,
                A->MapApertureSegment.pMdl,
                A->MapApertureSegment.MdlOffset,
                A->MapApertureSegment.NumberOfPages);
        AllocMapAperture((A740_ALLOCATION *)A->MapApertureSegment.hAllocation,
                         A->MapApertureSegment.pMdl,
                         A->MapApertureSegment.MdlOffset,
                         A->MapApertureSegment.NumberOfPages);
        break;
    case DXGK_OPERATION_UNMAP_APERTURE_SEGMENT:
        GartUnmap(A->UnmapApertureSegment.OffsetInPages,
                  A->UnmapApertureSegment.NumberOfPages);
        AllocUnmapAperture((A740_ALLOCATION *)A->UnmapApertureSegment.hAllocation);
        break;
    case DXGK_OPERATION_FILL:
        if (A->Fill.hAllocation == NULL) {
            break;
        }
        if (A->DmaSize < 4u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) ||
            A->pDmaBuffer == NULL || A->pDmaBufferPrivateData == NULL) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        c = (A740_CMD *)A->pDmaBufferPrivateData;
        RtlZeroMemory(c, sizeof(*c));
        c->Op = A740_CMD_PG_FILL;
        c->Dst = (A740_ALLOCATION *)A->Fill.hAllocation;
        c->Bytes = A->Fill.FillSize;
        c->Color = A->Fill.FillPattern;
        *(PULONG)A->pDmaBuffer = c->Op;
        A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 4;
        A->pDmaBufferPrivateData = c + 1;
        break;
    case DXGK_OPERATION_VIRTUAL_FILL:
        if (A->FillVirtual.hAllocation == NULL) {
            break;
        }
        if (A->DmaSize < 4u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) ||
            A->pDmaBuffer == NULL || A->pDmaBufferPrivateData == NULL) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        c = (A740_CMD *)A->pDmaBufferPrivateData;
        RtlZeroMemory(c, sizeof(*c));
        c->Op = A740_CMD_PG_FILL;
        c->Dst = (A740_ALLOCATION *)A->FillVirtual.hAllocation;
        c->Bytes = (SIZE_T)A->FillVirtual.FillSizeInBytes;
        c->Color = A->FillVirtual.FillPattern;
        *(PULONG)A->pDmaBuffer = c->Op;
        A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 4;
        A->pDmaBufferPrivateData = c + 1;
        break;
    case DXGK_OPERATION_VIRTUAL_TRANSFER: {
        static ULONG tvLog = 0;
        const DXGK_BUILDPAGINGBUFFER_TRANSFERVIRTUAL *tv = &A->TransferVirtual;
        if (++tvLog <= 16u) {
            LogPrint("BuildPaging TRANSFER_VIRTUAL alloc=%p dir=%u sz=%llu srcVa=0x%llx dstVa=0x%llx\n",
                     tv->hAllocation, (ULONG)tv->TransferDirection, (ULONGLONG)tv->TransferSizeInBytes,
                     (ULONGLONG)tv->SourceVirtualAddress, (ULONGLONG)tv->DestinationVirtualAddress);
        }
        /* Aperture segment 1 is system-RAM-backed & cache-coherent: no device-local copy required */
        break;
    }
    case DXGK_OPERATION_UPDATE_PAGE_TABLE: {
        static ULONG uptLog = 0;
        const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *u = &A->UpdatePageTable;
        A740_PROCESS *proc = (A740_PROCESS *)u->hProcess;
        if (++uptLog <= 24u) {
            LogPrint("BuildPaging UPDATE_PT proc=%p asid=%u mode=%u lvl=%u start=%u num=%u va=%p firstVa=0x%llx\n",
                     proc, proc ? (ULONG)proc->Asid : 0u, u->UpdateMode, u->PageTableLevel,
                     u->StartIndex, u->NumPageTableEntries, u->PageTableAddress.CpuVirtual,
                     (ULONGLONG)u->FirstPteVirtualAddress);
        }
        if (u->UpdateMode == DXGK_PAGETABLEUPDATE_CPU_VIRTUAL &&
            u->PageTableAddress.CpuVirtual != NULL &&
            u->pPageTableEntries != NULL && u->NumPageTableEntries != 0u) {
            volatile ULONGLONG *pt = (volatile ULONGLONG *)u->PageTableAddress.CpuVirtual;
            if (u->StartIndex >= A740_PT_ENTRIES ||
                u->NumPageTableEntries > A740_PT_ENTRIES - u->StartIndex)
                return STATUS_INVALID_PARAMETER;
            A740_ALLOCATION *vidMmAl = NULL;
            if (u->PageTableLevel == 0u && u->hAllocation != NULL) {
                A740_ALLOCATION *cand = (A740_ALLOCATION *)u->hAllocation;
                if (cand->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && cand->Bo != NULL && cand->Bo->VidMmBacked) {
                    vidMmAl = cand;
                }
            }
            /* Resolve backing first. No CPU page-table entry may be
             * published if validation, eviction or SMMU mapping fails. */
            A740_PROCESS *owner = vidMmAl ? (A740_PROCESS *)ReadPointerAcquire(
                (PVOID volatile *)&vidMmAl->VidMmOwnerProcess) : NULL;
            if (vidMmAl && (!owner || proc == owner || !proc)) {
                KeWaitForSingleObject(&vidMmAl->VidMmLock, Executive, KernelMode, FALSE, NULL);
                NTSTATUS st = VidMmUpdatePages(vidMmAl, u);
                KeReleaseMutex(&vidMmAl->VidMmLock, FALSE);
                if (!NT_SUCCESS(st)) return st;
            } else if (!u->hAllocation && proc && u->PageTableLevel == 0u) {
                /* A mixed update may contain several separate invalid runs. */
                UINT first = 0;
                for (UINT i = 0; i <= u->NumPageTableEntries; ++i) {
                    if (i < u->NumPageTableEntries) {
                        const DXGK_PTE *pte = &u->pPageTableEntries[MsmVidMmPteIndex(u->Flags.Repeat, i)];
                        if (!pte->Valid || pte->Zero) continue;
                    }
                    if (i > first) {
                        ULONG64 va = u->FirstPteVirtualAddress + ((ULONG64)first << PAGE_SHIFT);
                        NTSTATUS st = VidMmInvalidateRange(proc, va, i - first);
                        if (!NT_SUCCESS(st)) return st;
                    }
                    first = i + 1u;
                }
            }
            for (UINT idx = 0; idx < u->NumPageTableEntries; idx++) {
                const DXGK_PTE *pte = &u->pPageTableEntries[MsmVidMmPteIndex(u->Flags.Repeat, idx)];
                ULONGLONG pfn = pte->PageAddress;
                ULONGLONG pa = pfn << PAGE_SHIFT;
                ULONGLONG desc = A740BuildArm64Pte(pa, u->PageTableLevel,
                                                  (int)pte->Valid, (int)pte->Zero,
                                                  (int)pte->ReadOnly, (int)pte->NoExecute,
                                                  (int)pte->CacheCoherent);
                pt[u->StartIndex + idx] = desc;

                /* Track leaf VA->PA mappings in the isolated per-process VM space (skip VidMm BOs
                 * whose PFNs are mapped directly into the hardware SMMU A740_AS page tables). */
                if (vidMmAl == NULL && u->PageTableLevel == 0u && proc != NULL && u->FirstPteVirtualAddress != 0ULL) {
                    ULONGLONG gpuVa = u->FirstPteVirtualAddress + ((ULONGLONG)idx << PAGE_SHIFT);
                    KIRQL oldIrql;
                    KeAcquireSpinLock(&proc->VmLock, &oldIrql);
                    if (desc != 0ULL) {
                        uint32_t vmFlags = 0u;
                        if (pte->ReadOnly)      vmFlags |= A740_VM_FLAG_READONLY;
                        if (pte->NoExecute)     vmFlags |= A740_VM_FLAG_NOEXECUTE;
                        if (pte->CacheCoherent) vmFlags |= A740_VM_FLAG_COHERENT;
                        (void)A740VmMapRange(&proc->Vm, gpuVa, pa, PAGE_SIZE, vmFlags);
                    } else {
                        (void)A740VmUnmapRange(&proc->Vm, gpuVa, PAGE_SIZE);
                    }
                    KeReleaseSpinLock(&proc->VmLock, oldIrql);
                }
            }
            if (!vidMmAl && u->PageTableLevel == 0u && u->hAllocation != NULL) {
                A740_ALLOCATION *ptAl = (A740_ALLOCATION *)u->hAllocation;
                if (ptAl->Bo == NULL && ptAl->Size >= PAGE_SIZE &&
                    ptAl->Size <= (64ULL * 1024ULL * 1024ULL) &&
                    ((ptAl->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0 ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_GDISURFACE)) {
                    SIZE_T totalPages = ptAl->Size >> PAGE_SHIFT;
                    SIZE_T startPage = (SIZE_T)(u->AllocationOffsetInBytes >> PAGE_SHIFT);
                    const DXGK_PTE *firstPte = &u->pPageTableEntries[0];
                    if (firstPte->Valid) {
                        if (ptAl->PtMdl == NULL) {
                            PMDL m = IoAllocateMdl(NULL, (ULONG)ptAl->Size, FALSE, FALSE, NULL);
                            if (m != NULL) {
                                m->MdlFlags |= MDL_PAGES_LOCKED;
                                RtlZeroMemory(MmGetMdlPfnArray(m), totalPages * sizeof(PFN_NUMBER));
                                ptAl->PtMdl = m;
                                ptAl->PtMappedPages = 0;
                            }
                        }
                        if (ptAl->PtMdl != NULL) {
                            PPFN_NUMBER pfns = MmGetMdlPfnArray(ptAl->PtMdl);
                            for (UINT idx = 0; idx < u->NumPageTableEntries; idx++) {
                                SIZE_T pg = startPage + (SIZE_T)idx;
                                if (pg >= totalPages) {
                                    break;
                                }
                                const DXGK_PTE *pte = &u->pPageTableEntries[MsmVidMmPteIndex(u->Flags.Repeat, idx)];
                                PFN_NUMBER pfn = pte->PageAddress;
                                if (pte->Valid && !pte->Zero && pfn != 0) {
                                    if (pfns[pg] == 0) {
                                        ptAl->PtMappedPages++;
                                    }
                                    pfns[pg] = pfn;
                                }
                            }
                            if (ptAl->PtVa == NULL && ptAl->PtMappedPages >= totalPages) {
                                PVOID va = MmMapLockedPagesSpecifyCache(
                                    ptAl->PtMdl, KernelMode, MmCached, NULL, FALSE,
                                    NormalPagePriority | MdlMappingNoExecute);
                                if (va != NULL) {
                                    static ULONG uptMapLog = 0;
                                    ptAl->PtVa = va;
                                    if (++uptMapLog <= 32u) {
                                        LogPrint("UpdatePT: mapped %p kind=%u (%llu pages) -> PtVa=%p\n",
                                                 ptAl, ptAl->Desc.kind, (ULONGLONG)totalPages, va);
                                    }
                                }
                            }
                        }
                    } else if (ptAl->PtVa != NULL) {
                        AllocUnmapPt(ptAl);
                    }
                }
            }
        }
        break;
    }
    case DXGK_OPERATION_FLUSH_TLB: {
        A740_PROCESS *proc = (A740_PROCESS *)A->FlushTlb.hProcess;
        if (proc != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&proc->VmLock, &oldIrql);
            A740VmFlushTlb(&proc->Vm);
            KeReleaseSpinLock(&proc->VmLock, oldIrql);
        }
        break;
    }
    case DXGK_OPERATION_NOTIFY_RESIDENCY: {
        A740_ALLOCATION *nrAl = (A740_ALLOCATION *)A->NotifyResidency.hAllocation;
        if (nrAl != NULL && nrAl->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO &&
            nrAl->Bo != NULL && nrAl->Bo->VidMmBacked &&
            !A->NotifyResidency.Resident) {
            KeWaitForSingleObject(&nrAl->VidMmLock, Executive, KernelMode, FALSE, NULL);
            NTSTATUS st = MsmBoVidMmEvictPages(nrAl->Bo, nrAl);
            if (NT_SUCCESS(st) && nrAl->PtMdl) {
                RtlZeroMemory(MmGetMdlPfnArray(nrAl->PtMdl), (nrAl->Size >> PAGE_SHIFT) * sizeof(PFN_NUMBER));
                nrAl->PtMappedPages = 0;
            }
            KeReleaseMutex(&nrAl->VidMmLock, FALSE);
            if (!NT_SUCCESS(st)) return st;
        }
        break;
    }
    case DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES:
    case DXGK_OPERATION_UPDATE_CONTEXT_ALLOCATION:
    case DXGK_OPERATION_SIGNAL_MONITORED_FENCE:
        break;
    default:
        break;
    }
    return STATUS_SUCCESS;
}

/* Anything but success or a full DMA buffer is fatal to dxgmms2 (0x10E, 0xB).
 * Put the reason on disk first; the minidump does not hold it. */
static NTSTATUS APIENTRY TgBuildPagingBuffer(const HANDLE hAdapter, DXGKARG_BUILDPAGINGBUFFER *A)
{
    NTSTATUS st = BuildPagingBuffer(hAdapter, A);
    if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER) {
        LogPrint("ddi: BuildPagingBuffer op=%u FAILED 0x%08x, bugcheck 0x10E follows\n",
                 (ULONG)A->Operation, st);
        LogFlush();
    }
    return st;
}


static NTSTATUS APIENTRY TgCreateProcess(const HANDLE hAdapter, DXGKARG_CREATEPROCESS *A)
{
    static ULONG cpLog = 0;
    A740_PROCESS *p;
    USHORT asid = 0u;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    p = (A740_PROCESS *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*p), A740_POOL_TAG);
    if (p == NULL) {
        return STATUS_NO_MEMORY;
    }
    if (!A->Flags.VirtualMachineWorkerProcess) {
        asid = HwAsidAlloc();
    }
    p->Refs = 1;
    p->hDxgkProcess = A->hDxgkProcess;
    p->hKmdVmWorkerProcess = A->hKmdVmWorkerProcess;
    p->Flags = A->Flags.Value;
    p->Asid = asid;
    p->CtxSeqno = HwNextCtxSeqno();
    p->OwnerPid = (ULONG)(ULONG_PTR)PsGetProcessId(PsGetCurrentProcess());
    p->As = (asid != 0u) ? HwAsCreate(asid, p->CtxSeqno) : NULL;
    p->Ttbr0Pa = (p->As != NULL) ? HwAsTtbr0Pa(p->As) : 0ULL;
    p->IsCritical = (BOOLEAN)(((A->Flags.Value & 0x3u) != 0u) || DetectCriticalProcess());
    p->IsVmProcess = (BOOLEAN)(A->Flags.VirtualMachineProcess != 0u);
    p->IsLinuxVm = FALSE;
    KeInitializeSpinLock(&p->VmLock);
    InitializeListHead(&p->VidMmAllocs);
    A740VmInit(&p->Vm, asid, p->Ttbr0Pa);
    A->hKmdProcess = p;
    if (++cpLog <= 32u || p->IsVmProcess || p->IsCritical) {
        LogPrint("CreateProcess: p=%p dxgk=%p asid=%u ttbr0=0x%llx seq=%u flags=0x%x crit=%u vm=%u worker=%u\n",
                 p, A->hDxgkProcess, (ULONG)asid, p->Ttbr0Pa, p->CtxSeqno, A->Flags.Value,
                 p->IsCritical ? 1u : 0u, A->Flags.VirtualMachineProcess,
                 A->Flags.VirtualMachineWorkerProcess);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyProcess(const HANDLE hAdapter, const HANDLE hKmdProcess)
{
    A740_PROCESS *p = (A740_PROCESS *)hKmdProcess;
    UNREFERENCED_PARAMETER(hAdapter);
    if (p != NULL) {
        if (p->As != NULL) {
            HwAsRelease(p->As);
            p->As = NULL; /* The address space owns the ASID through retirement. */
        } else if (p->Asid != 0u) {
            HwAsidFree(p->Asid);
        }
        TgProcessRelease(p);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetVirtualMachineData(const HANDLE hAdapter,
                                                 const DXGKARG_SETVIRTUALMACHINEDATA *Args)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (Args == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Args->hKmdVmWorkerProcess != NULL) {
        A740_PROCESS *p = (A740_PROCESS *)Args->hKmdVmWorkerProcess;
        p->IsVmProcess = TRUE;
        p->IsLinuxVm = (BOOLEAN)(Args->Flags.LinuxVirtualMachine != 0u);
        if (Args->pVmGuid != NULL) {
            p->VmGuid = *Args->pVmGuid;
        }
    }
    LogPrint("SetVirtualMachineData: worker=%p linux=%u secure=%u\n",
             Args->hKmdVmWorkerProcess, Args->Flags.LinuxVirtualMachine, Args->Flags.SecureVirtualMachine);
    return STATUS_SUCCESS;
}

static SIZE_T APIENTRY TgGetRootPageTableSize(const HANDLE hAdapter, DXGKARG_GETROOTPAGETABLESIZE *A)
{
    static ULONG rptLog = 0;
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        if (A->NumberOfPte == 0u || A->NumberOfPte > A740_PT_ENTRIES) {
            A->NumberOfPte = A740_PT_ENTRIES;
        }
    }
    if (++rptLog <= 16u) {
        LogPrint("GetRootPageTableSize: pte=%u -> 4096\n", A ? A->NumberOfPte : 0u);
    }
    return PAGE_SIZE;
}

static VOID APIENTRY TgSetRootPageTable(const HANDLE hAdapter, const DXGKARG_SETROOTPAGETABLE *A)
{
    static ULONG srptLog = 0;
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL && A->hContext != NULL) {
        A740_CONTEXT *c = (A740_CONTEXT *)A->hContext;
        c->RootPageTable = A->Address;
        c->NumRootEntries = A->NumEntries;
        if (c->Process != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&c->Process->VmLock, &oldIrql);
            c->Process->RootPageTable = A->Address;
            c->Process->NumRootEntries = A->NumEntries;
            c->Process->Ttbr0Pa = A->Address.SegmentOffset;
            c->Process->Vm.ttbr0_pa = A->Address.SegmentOffset;
            KeReleaseSpinLock(&c->Process->VmLock, oldIrql);
        }
    }
    if (++srptLog <= 24u) {
        A740_CONTEXT *c = (A != NULL) ? (A740_CONTEXT *)A->hContext : NULL;
        LogPrint("SetRootPageTable: ctx=%p proc=%p asid=%u seg=%u ttbr0=0x%llx entries=%u\n",
                 c, (c != NULL) ? c->Process : NULL,
                 (c != NULL && c->Process != NULL) ? (ULONG)c->Process->Asid : 0u,
                 A ? A->Address.SegmentId : 0u,
                 A ? (ULONGLONG)A->Address.SegmentOffset : 0ULL, A ? A->NumEntries : 0u);
    }
}

static NTSTATUS APIENTRY TgSubmitCommandVirtual(const HANDLE hAdapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *A)
{
    static ULONG scvLog = 0;
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    A740_CONTEXT *ctx = (A740_CONTEXT *)A->hContext;
    A740_PROCESS *proc = (ctx != NULL) ? ctx->Process : NULL;
    const UCHAR *cmds = NULL;
    ULONG bytes = 0;
    BOOLEAN isPaging = (BOOLEAN)(A->Flags.Paging || A->Flags.ContextSwitch ||
                                 A->Flags.NullRendering || A->Flags.Flip);
    uint32_t smmuPkt[A740_SMMU_SWITCH_MAX_DWORDS];
    uint32_t smmuDwords = 0u;
    ULONGLONG resolvedPa = 0ULL;

    /* Per-process TTBR0 / ASID switch preparation (mainline a6xx_set_pagetable CP_SMMU_TABLE_UPDATE 0x53) */
    if (proc != NULL && proc->Ttbr0Pa != 0ULL && proc->Asid != 0u) {
        if (ctx->LastTtbr0Pa != proc->Ttbr0Pa || ctx->LastAsid != proc->Asid) {
            smmuDwords = A740EmitSmmuTableUpdate(smmuPkt, A740_SMMU_SWITCH_MAX_DWORDS,
                                                 proc->Ttbr0Pa, proc->Asid, 0u,
                                                 A740_VA_MEMPTRS + 16ULL,
                                                 (A->SubmissionFenceId > 0u) ? (A->SubmissionFenceId - 1u) : 0u,
                                                 A740_VA_SCRATCH, proc->CtxSeqno);
            if (smmuDwords > 0u) {
                KIRQL oldIrql;
                ctx->LastTtbr0Pa = proc->Ttbr0Pa;
                ctx->LastAsid = proc->Asid;
                KeAcquireSpinLock(&proc->VmLock, &oldIrql);
                proc->Vm.switch_count++;
                KeReleaseSpinLock(&proc->VmLock, oldIrql);
            }
        }
        if (A->DmaBufferVirtualAddress != 0ULL) {
            KIRQL oldIrql;
            uint64_t paTmp = 0ULL;
            KeAcquireSpinLock(&proc->VmLock, &oldIrql);
            if (A740VmResolveVa(&proc->Vm, A->DmaBufferVirtualAddress, &paTmp, NULL) == 0) {
                resolvedPa = paTmp;
            }
            KeReleaseSpinLock(&proc->VmLock, oldIrql);
        }
    }

    if (++scvLog <= 32u || smmuDwords > 0u) {
        LogPrint("SubmitCommandVirtual: ctx=%p proc=%p asid=%u ttbr0=0x%llx smmuDw=%u fence=%u va=0x%llx->pa=0x%llx sz=%u priv=%u flags=0x%x node=%u\n",
                 ctx, proc, proc ? (ULONG)proc->Asid : 0u, proc ? proc->Ttbr0Pa : 0ULL,
                 smmuDwords, A->SubmissionFenceId, (ULONGLONG)A->DmaBufferVirtualAddress,
                 resolvedPa, A->DmaBufferSize, A->DmaBufferPrivateDataSize, A->Flags.Value, A->NodeOrdinal);
    }
    if (!A->Flags.NullRendering &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSize >= sizeof(A740_CMD)) {
        cmds = (const UCHAR *)A->pDmaBufferPrivateData;
        bytes = A->DmaBufferPrivateDataSize;
    }
    ULONG prio = (A->Flags.Paging || A->Flags.ContextSwitch || A->Flags.Flip) ? 0u : 2u;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    if (A->SubmissionFenceId != 0u) {
        a->LastSubmittedFence[node] = A->SubmissionFenceId;
    }
    if (!NT_SUCCESS(EngSubmitNodePrio(node, cmds, bytes, A->SubmissionFenceId, isPaging, prio))) {
        CompleteFence(a, node, A->SubmissionFenceId);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgResetFromTimeout(const HANDLE hAdapter)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    LogPrint("TDR: ResetFromTimeout invoked (wedged=%u done=%u last=%u)\n",
             HwWedged() ? 1u : 0u, HwCompletedFence(), HwLastSubmittedFence());
    EngPurgeNode(A740_NUM_NODES);
    if (a != NULL) {
        for (ULONG node = 0; node < A740_NUM_NODES; node++) {
            AdvanceAbortedFence(a, node, a->LastSubmittedFence[node]);
        }
    }
    if (HwReady() || HwWedged()) {
        (void)HwRecover();
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRestartFromTimeout(const HANDLE hAdapter)
{
    UNREFERENCED_PARAMETER(hAdapter);
    LogPrint("TDR: RestartFromTimeout invoked (ready=%u wedged=%u)\n",
             HwReady() ? 1u : 0u, HwWedged() ? 1u : 0u);
    if (!HwReady() || HwWedged()) {
        (void)HwRecover();
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCollectDbgInfo(const HANDLE hAdapter, const DXGKARG_COLLECTDBGINFO *A)
{
    A740_FAULT_INFO fi;
    ULONG boCount = 0;
    ULONGLONG boBytes = 0, dnBytes = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    HwGetLastFaultInfo(&fi);
    MsmGetMemoryStats(&boCount, &boBytes, &dnBytes);
    LogPrint("TDR: CollectDbgInfo reason=0x%x block=%s fsr=0x%x far=0x%llx asid=%u bo=%u/%lluKB dn=%lluKB\n",
             A ? A->Reason : 0u, fi.BlockName, fi.Fsr, fi.Far, (ULONG)fi.ActiveAsid,
             boCount, boBytes / 1024ULL, dnBytes / 1024ULL);
    DispLogMpoState();
    if (A != NULL && A->pBuffer != NULL && A->BufferSize > 0u) {
        CHAR summary[512];
        SIZE_T len = 0;
        RtlZeroMemory(summary, sizeof(summary));
        (void)RtlStringCbPrintfA(summary, sizeof(summary),
            "Adreno740 TDR: split=%u wedged=%u done=%u last=%u faults=%u block=%s fsr=0x%x far=0x%llx fsynr0=0x%x fsynr1=0x%x uche=0x%x rbbm=0x%x rptr=0x%x asid=%u ttbr0=0x%llx bos=%u liveKB=%llu dnKB=%llu\n",
            HwSplitPagetables() ? 1u : 0u, HwWedged() ? 1u : 0u,
            HwCompletedFence(), HwLastSubmittedFence(), fi.Count,
            fi.BlockName, fi.Fsr, fi.Far, fi.Fsynr0, fi.Fsynr1, fi.UcheClientPf,
            fi.RbbmStatus, fi.CpRptr, (ULONG)fi.ActiveAsid, fi.ActiveTtbr0,
            boCount, boBytes / 1024ULL, dnBytes / 1024ULL);
        if (NT_SUCCESS(RtlStringCbLengthA(summary, sizeof(summary), &len)) && len > 0) {
            SIZE_T copy = (len < A->BufferSize) ? len : A->BufferSize;
            RtlCopyMemory(A->pBuffer, summary, copy);
        }
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryCurrentFence(const HANDLE hAdapter, DXGKARG_QUERYCURRENTFENCE *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    A->CurrentFence = a->LastCompletedFence[node];
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt(const HANDLE hAdapter, const DXGK_INTERRUPT_TYPE Type, BOOLEAN Enable)
{
    static ULONG ctlLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++ctlLog <= 40 || Type != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt: type=%u enable=%u\n", Type, Enable);
    }
    if (Type == DXGK_INTERRUPT_CRTC_VSYNC) {
        DispVsyncEnable(Enable);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt2(const HANDLE hAdapter, const DXGKARG_CONTROLINTERRUPT2 A)
{
    static ULONG ctl2Log = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++ctl2Log <= 40u || A.InterruptType != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt2: type=%u state=%u\n",
                 (ULONG)A.InterruptType, (ULONG)A.CrtcVsyncState);
    }
    if (A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        DispVsyncEnable(A.CrtcVsyncState == DXGK_VSYNC_ENABLE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgValidateSubmitCommand(const HANDLE hAdapter, DXGKARG_VALIDATESUBMITCOMMAND *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryDiagnosticTypesSupport(
    IN_CONST_PVOID MiniportDeviceContext,
    INOUT_PDXGKARG_QUERYDIAGNOSTICTYPESSUPPORT A)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    if (A != NULL) {
        A->NoninvasiveTypes.Value = 0u;
        A->InvasiveTypes.Value = 0u;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlDiagnosticReporting(
    IN_CONST_PVOID MiniportDeviceContext,
    IN_PDXGKARG_CONTROLDIAGNOSTICREPORTING A)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCollectDiagnosticInfo(
    IN_CONST_PDEVICE_OBJECT PhysicalDeviceObject,
    INOUT_PDXGKARG_COLLECTDIAGNOSTICINFO A)
{
    UNREFERENCED_PARAMETER(PhysicalDeviceObject);
    if (A != NULL) {
        A->BufferSizeOut = 0u;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt3(const HANDLE hAdapter, const DXGKARG_CONTROLINTERRUPT3 *A)
{
    static ULONG ctl3Log = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (++ctl3Log <= 40u || A->InterruptType != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt3: type=%u state=%u src=%u\n",
                 (ULONG)A->InterruptType, (ULONG)A->CrtcVsyncState, (ULONG)A->VidPnSourceId);
    }
    if (A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        DispVsyncEnableSource(A->VidPnSourceId, A->CrtcVsyncState == DXGK_VSYNC_ENABLE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetNodeMetadata(const HANDLE hAdapter, UINT NodeOrdinalAndAdapterIndex, DXGKARG_GETNODEMETADATA *A)
{
    static ULONG nmLog = 0;
    UINT node = DXGKNODEMETADATA_GETNODEORDINAL(NodeOrdinalAndAdapterIndex);

    UNREFERENCED_PARAMETER(hAdapter);
    if (node >= A740_NUM_NODES) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(A, sizeof(*A));
    if (node == A740_NODE_3D) {
        A->EngineType = DXGK_ENGINE_TYPE_3D;
        A->GpuMmuSupported = FALSE; /* Physical/legacy 3D node for DWM (200% DPI + rounded corners), D3D11, DX12, OpenGL 4.6 */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"3D");
    } else if (node == A740_NODE_PAGING) {
        A->EngineType = DXGK_ENGINE_TYPE_COPY;
        A->GpuMmuSupported = TRUE;  /* Copy/Paging engine exposes WDDM 2.7 GpuMmu virtual addressing */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"Copy");
    } else {
        A->EngineType = DXGK_ENGINE_TYPE_3D;
        A->GpuMmuSupported = TRUE;  /* Full WDDM 2.7 3D Node GpuMmu Virtual Address Isolation + WSL2 GPU-PV */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"3D Virtual");
    }
    if (++nmLog <= 24u) {
        const char *tag = (node == A740_NODE_3D) ? "3D" : (node == A740_NODE_PAGING ? "Copy" : "3D-VA");
        LogPrint("GetNodeMetadata node=%u -> %s (GpuMmu=%u IoMmu=%u)\n",
                 node, tag,
                 (ULONG)A->GpuMmuSupported, (ULONG)A->IoMmuSupported);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCancelCommand(const HANDLE hAdapter, const DXGKARG_CANCELCOMMAND *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryEngineStatus(const HANDLE hAdapter, DXGKARG_QUERYENGINESTATUS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    A->EngineStatus.Responsive = HwWedged() ? 0u : 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgResetEngine(const HANDLE hAdapter, DXGKARG_RESETENGINE *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A != NULL && A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    ULONG aborted = (a != NULL) ? a->LastSubmittedFence[node] : 0u;
    LogPrint("TDR: ResetEngine node=%u wedged=%u done=%u aborted=0x%x\n",
             node, HwWedged() ? 1u : 0u, HwCompletedFence(), aborted);
    EngPurgeNode(node);
    AdvanceAbortedFence(a, node, aborted);
    if (HwWedged() && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        (void)HwRecover();
    }
    if (A != NULL) {
        A->LastAbortedFenceId = aborted;
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCalibrateGpuClock(const HANDLE hAdapter, UINT32 NodeOrdinal, UINT32 EngineOrdinal,
                                             DXGKARG_CALIBRATEGPUCLOCK *Clock)
{
    LARGE_INTEGER freq = {0}, cpu;

    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(NodeOrdinal);
    UNREFERENCED_PARAMETER(EngineOrdinal);
    if (Clock == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    cpu = KeQueryPerformanceCounter(&freq);
    ULONGLONG gpuTime;
    BOOLEAN gpuClock = HwReadGpuTimestamp(&gpuTime);
    Clock->GpuFrequency = gpuClock ? 19200000ULL : (ULONGLONG)(freq.QuadPart > 0 ? freq.QuadPart : 19200000LL);
    Clock->GpuClockCounter = gpuClock ? gpuTime : (ULONGLONG)cpu.QuadPart;
    Clock->CpuClockCounter = (ULONGLONG)cpu.QuadPart;
    return STATUS_SUCCESS;
}

static VOID APIENTRY TgSetStablePowerState(const HANDLE hAdapter,
                                           const DXGKARG_SETSTABLEPOWERSTATE *A)
{
    static ULONG spsLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++spsLog <= 16u) {
        LogPrint("SetStablePowerState enabled=%u\n", A ? (ULONG)A->Enabled : 0u);
    }
    if (A != NULL && A->Enabled) {
        EngNotifyFState(0u);
    }
}

static NTSTATUS APIENTRY TgSetPowerComponentFState(const HANDLE hAdapter, UINT ComponentIndex, UINT FState)
{
    A740_ADAPTER *a = hAdapter;
    if (!a || ComponentIndex >= a->PowerCount ||
        FState > (ComponentIndex < A740_NUM_NODES ? 2u : 0u))
        return STATUS_INVALID_PARAMETER;
    if (ComponentIndex < A740_NUM_NODES) {
        /* The component transition is the synchronous policy vote. Only
         * the shared OPP follows asynchronously. Submits raise F0 before
         * the doorbell. Serialize publication even across different nodes. */
        KIRQL irql;
        KeAcquireSpinLock(&a->PolicyLock, &irql);
        a->EngineIdle[ComponentIndex] = (UCHAR)FState;
        EngNotifyFState(A740SharedFState(a->EngineIdle));
        KeReleaseSpinLock(&a->PolicyLock, irql);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPowerRuntimeControlRequest(
    const HANDLE hAdapter, LPCGUID PowerControlCode,
    PVOID InBuffer, SIZE_T InBufferSize,
    PVOID OutBuffer, SIZE_T OutBufferSize, PSIZE_T BytesReturned)
{
    A740_ADAPTER *a = hAdapter;
    if (BytesReturned) *BytesReturned = 0;
    if (!a || !PowerControlCode || (!InBuffer && InBufferSize) || (!OutBuffer && OutBufferSize))
        return STATUS_INVALID_PARAMETER;
    if (IsEqualGUID(PowerControlCode, &GUID_DXGKDDI_POWER_MANAGEMENT_PREPARE_TO_START)) {
        if (!a->Dxgk.DxgkCbSetPowerComponentActive || !a->Dxgk.DxgkCbSetPowerComponentIdle)
            return STATUS_NOT_SUPPORTED;
    } else if (IsEqualGUID(PowerControlCode, &GUID_DXGKDDI_POWER_MANAGEMENT_STARTED)) {
        if (!a->Dxgk.DxgkCbSetPowerComponentActive || !a->Dxgk.DxgkCbSetPowerComponentIdle)
            return STATUS_NOT_SUPPORTED;
        InterlockedExchange(&a->RuntimeStarted, 1);
    } else if (IsEqualGUID(PowerControlCode, &GUID_DXGKDDI_POWER_MANAGEMENT_STOPPED)) {
        InterlockedExchange(&a->RuntimeStarted, 0);
        InterlockedExchange(&a->SubmitReference, 0);
        InterlockedExchangePointer(&a->PoDeviceHandle, NULL);
    } else {
        /* No private PEP voltage, clock or directed-power protocol. */
        return STATUS_NOT_SUPPORTED;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPowerRuntimeSetDeviceHandle(const HANDLE hAdapter, HANDLE PoDeviceHandle)
{
    A740_ADAPTER *a = hAdapter;
    if (!a) return STATUS_INVALID_PARAMETER;
    InterlockedExchangePointer(&a->PoDeviceHandle, PoDeviceHandle);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetMultiPlaneOverlayCaps(const HANDLE hAdapter, DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetMultiPlaneOverlayCaps(A);
}

static NTSTATUS APIENTRY TgGetPostCompositionCaps(const HANDLE hAdapter, DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetPostCompositionCaps(A);
}

static NTSTATUS APIENTRY TgCheckMultiPlaneOverlaySupport3(const HANDLE hAdapter,
                                                          DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispCheckMultiPlaneOverlaySupport3(A);
}

static NTSTATUS APIENTRY TgSetVidPnSourceAddressWithMultiPlaneOverlay3(
    const HANDLE hAdapter, DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetVidPnSourceAddressWithMultiPlaneOverlay3(A);
}

/* Display DDIs wired to disp.c (Xiaomi Pad 6S Pro 3048x2032 @ 120 Hz Dual-DSI + DP Alt-Mode) */
static NTSTATUS TgQueryChildRelations(const PVOID Ctx, PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    UNREFERENCED_PARAMETER(Ctx);
    return DispQueryChildRelations(Rel, Size);
}

static NTSTATUS TgQueryChildStatus(const PVOID Ctx, PDXGK_CHILD_STATUS St, BOOLEAN NonDestructive)
{
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(NonDestructive);
    return DispQueryChildStatus(St);
}

static NTSTATUS TgQueryDeviceDescriptor(const PVOID Ctx, ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UNREFERENCED_PARAMETER(Ctx);
    return DispQueryDeviceDescriptor(Uid, Desc);
}

static NTSTATUS APIENTRY TgIsSupportedVidPn(const HANDLE hAdapter, DXGKARG_ISSUPPORTEDVIDPN *A)
{
    static ULONG supLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    A->IsVidPnSupported = TRUE;
    if (++supLog <= 20) {
        LogPrint("IsSupportedVidPn %p -> TRUE\n", A->hDesiredVidPn);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRecommendFunctionalVidPn(const HANDLE hAdapter,
                                                    const DXGKARG_RECOMMENDFUNCTIONALVIDPN *const A)
{
    return DispRecommendFunctionalVidPn(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgRecommendVidPnTopology(const HANDLE hAdapter,
                                                  const DXGKARG_RECOMMENDVIDPNTOPOLOGY *const A)
{
    return DispRecommendVidPnTopology(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgRecommendMonitorModes(const HANDLE hAdapter,
                                                 const DXGKARG_RECOMMENDMONITORMODES *const A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    LogPrint("RecommendMonitorModes target=%u\n", A->VideoPresentTargetId);
    return DispRecommendMonitorModes(A);
}

static NTSTATUS APIENTRY TgEnumVidPnCofuncModality(const HANDLE hAdapter,
                                                   const DXGKARG_ENUMVIDPNCOFUNCMODALITY *const A)
{
    static ULONG enumLog = 0;

    if (++enumLog <= 20) {
        LogPrint("EnumVidPnCofuncModality pivot=%u\n", A->EnumPivotType);
    }
    return DispEnumCofuncModality(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgCommitVidPn(const HANDLE hAdapter, const DXGKARG_COMMITVIDPN *const A)
{
    A740_ADAPTER *a = hAdapter;
    BOOLEAN panel = TgActivate(a, A740_POWER_PANEL);
    BOOLEAN dp = TgActivate(a, A740_POWER_DP);
    NTSTATUS status = DispCommitVidPn(&a->Dxgk, A);
    if (dp) TgIdle(a, A740_POWER_DP);
    if (panel) TgIdle(a, A740_POWER_PANEL);
    return status;
}

static NTSTATUS APIENTRY TgSetVidPnSourceAddress(const HANDLE hAdapter,
                                                 const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetSourceAddress(A);
}

static NTSTATUS APIENTRY TgSetVidPnSourceVisibility(const HANDLE hAdapter,
                                                    const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetVisibility(A);
}

static NTSTATUS APIENTRY TgUpdateActiveVidPnPresentPath(const HANDLE hAdapter,
                                                        const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *const A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispUpdateActiveVidPnPresentPath(A);
}

static NTSTATUS APIENTRY TgGetScanLine(const HANDLE hAdapter, DXGKARG_GETSCANLINE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetScanLine(A);
}

static NTSTATUS APIENTRY TgStopCapture(const HANDLE hAdapter, const DXGKARG_STOPCAPTURE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetPalette(const HANDLE hAdapter, const DXGKARG_SETPALETTE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetPointerPosition(const HANDLE hAdapter, const DXGKARG_SETPOINTERPOSITION *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetPointerShape(const HANDLE hAdapter, const DXGKARG_SETPOINTERSHAPE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlModeBehavior(const HANDLE hAdapter, DXGKARG_CONTROLMODEBEHAVIOR *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        A->Satisfied.Value = 0;
        A->NotSatisfied.Value = A->Request.Value;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgUpdateMonitorLinkInfo(const HANDLE hAdapter, DXGKARG_UPDATEMONITORLINKINFO *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        RtlZeroMemory(&A->MonitorLinkInfo, sizeof(A->MonitorLinkInfo));
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDisplayDetectControl(const HANDLE hAdapter, const DXGKARG_DISPLAYDETECTCONTROL *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryConnectionChange(const HANDLE hAdapter, DXGKARG_QUERYCONNECTIONCHANGE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        RtlZeroMemory(A, sizeof(*A));
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryVidPnHWCapability(const HANDLE hAdapter, DXGKARG_QUERYVIDPNHWCAPABILITY *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    RtlZeroMemory(&A->VidPnHWCaps, sizeof(A->VidPnHWCaps));
    A->VidPnHWCaps.DriverRotation = 1u;
    A->VidPnHWCaps.DriverScaling  = 1u;
    A->VidPnHWCaps.DriverCloning  = 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS TgStopDeviceAndReleasePostDisplayOwnership(PVOID Ctx, D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
                                                           PDXGK_DISPLAY_INFORMATION Info)
{
    UNREFERENCED_PARAMETER(TargetId);
    LogPrint("StopDeviceAndReleasePostDisplayOwnership\n");
    DispGetPostInfo(Info);
    (void)TgStopDevice(Ctx);
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS TgSystemDisplayEnable(PVOID Ctx, D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
                                      PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS Flags, UINT *Width, UINT *Height,
                                      D3DDDIFORMAT *Format)
{
    DXGK_DISPLAY_INFORMATION i;

    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(TargetId);
    UNREFERENCED_PARAMETER(Flags);
    DispSystemDisplayEnable();
    DispGetPostInfo(&i);
    *Width = i.Width;
    *Height = i.Height;
    *Format = D3DDDIFMT_X8R8G8B8;
    return STATUS_SUCCESS;
}

static VOID TgSystemDisplayWrite(PVOID Ctx, PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UNREFERENCED_PARAMETER(Ctx);
    DispSystemWrite(Src, W, H, Stride, X, Y);
}

#ifdef ADRENO_TARGET_UKE
static BOOLEAN QueryServiceDword(HANDLE Key, PCWSTR Name, PULONG Value)
{
    union {
        KEY_VALUE_PARTIAL_INFORMATION Info;
        UCHAR Bytes[64];
    } query;
    const ULONG dataOffset = FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data);
    UNICODE_STRING name;
    ULONG retLen = 0u;

    RtlInitUnicodeString(&name, Name);
    if (!NT_SUCCESS(ZwQueryValueKey(Key, &name, KeyValuePartialInformation,
                                    query.Bytes, sizeof(query.Bytes), &retLen)) ||
        retLen < dataOffset + sizeof(*Value) || retLen > sizeof(query.Bytes) ||
        query.Info.Type != REG_DWORD || query.Info.DataLength != sizeof(*Value)) {
        return FALSE;
    }
    RtlCopyMemory(Value, query.Bytes + dataOffset, sizeof(*Value));
    return TRUE;
}
#endif

DRIVER_INITIALIZE DriverEntry;

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    DRIVER_INITIALIZATION_DATA d;
    NTSTATUS st;

    LogOpen();
#ifdef ADRENO_TARGET_UKE
    g_IoctlDriver = DriverObject;
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_IoctlSlots); ++i) {
        KeInitializeMutex(&g_IoctlSlots[i].InitLock, 0);
        KeInitializeEvent(&g_IoctlSlots[i].Available, SynchronizationEvent, TRUE);
        KeInitializeEvent(&g_IoctlSlots[i].WorkReady, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_IoctlSlots[i].Stop, NotificationEvent, FALSE);
        g_IoctlSlots[i].ThreadObj = NULL;
        g_IoctlSlots[i].PendingRequest = NULL;
        g_IoctlSlots[i].Stopping = 0;
    }
    LogPrint("==== Adreno 732 (SM7675 / uke) WDDM 2.7 KMD v2.19.4.13 (PoFx + GPU D3 + dual-DSI sleep + MDSS mmcx) ====\n");
    if (RegistryPath != NULL && RegistryPath->Buffer != NULL) {
        UNICODE_STRING subName;
        OBJECT_ATTRIBUTES oaSvc, oaParam;
        HANDLE hSvc = NULL, hParam = NULL;
        InitializeObjectAttributes(&oaSvc, RegistryPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        if (NT_SUCCESS(ZwOpenKey(&hSvc, KEY_QUERY_VALUE, &oaSvc)) && hSvc != NULL) {
            RtlInitUnicodeString(&subName, L"Parameters");
            InitializeObjectAttributes(&oaParam, &subName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, hSvc, NULL);
            st = ZwOpenKey(&hParam, KEY_QUERY_VALUE | KEY_SET_VALUE, &oaParam);
            BOOLEAN canSet = NT_SUCCESS(st);
            if (!canSet) {
                st = ZwOpenKey(&hParam, KEY_QUERY_VALUE, &oaParam);
            }
            if (NT_SUCCESS(st) && hParam != NULL) {
                ULONG disable, tryOnce, collapse;
                if (QueryServiceDword(hParam, L"GpuD3PowerCollapse", &collapse) && collapse <= 1u)
                    g_GpuD3PowerCollapse = collapse != 0;
                ULONG skip1 = 0u, skip2 = 0u;
                if (QueryServiceDword(hParam, L"DisableHw3D", &disable)) {
                    HwSetDisableHw3D(disable != 0u);
                    LogPrint("DriverEntry: Parameters\\DisableHw3D=%u\n", disable);
                }
                if (canSet && QueryServiceDword(hParam, L"TryHw3DOnce", &tryOnce) && tryOnce != 0u) {
                    UNICODE_STRING valName;
                    ULONG zero = 0u;
                    RtlInitUnicodeString(&valName, L"TryHw3DOnce");
                    (void)ZwSetValueKey(hParam, &valName, 0u, REG_DWORD, &zero, sizeof(zero));
                    (void)ZwFlushKey(hParam);
                    HwSetDisableHw3D(FALSE);
                    LogPrint("DriverEntry: TryHw3DOnce consumed -> Hw3D enabled for this load\n");
                }
                (void)QueryServiceDword(hParam, L"SmcSkipFid", &skip1);
                (void)QueryServiceDword(hParam, L"SmcSkipFid2", &skip2);
                HwSetSmcSkip(skip1, skip2);
                ZwClose(hParam);
            }
            ZwClose(hSvc);
        }
    }
#else
    LogPrint("==== Adreno 740 WDDM 2.7 KMD v2.19.4.0 (VidMm BO) ====\n");
#endif
    LogFlush();
    MsmInit();

    RtlZeroMemory(&d, sizeof(d));
    d.Version = DXGKDDI_INTERFACE_VERSION_WDDM2_7;
    d.DxgkDdiAddDevice = TgAddDevice;
    d.DxgkDdiStartDevice = TgStartDevice;
    d.DxgkDdiStopDevice = TgStopDevice;
    d.DxgkDdiRemoveDevice = TgRemoveDevice;
    d.DxgkDdiDispatchIoRequest = TgDispatchIoRequest;
    d.DxgkDdiInterruptRoutine = TgInterruptRoutine;
    d.DxgkDdiDpcRoutine = TgDpcRoutine;
    d.DxgkDdiQueryChildRelations = TgQueryChildRelations;
    d.DxgkDdiQueryChildStatus = TgQueryChildStatus;
    d.DxgkDdiQueryDeviceDescriptor = TgQueryDeviceDescriptor;
    d.DxgkDdiIsSupportedVidPn = TgIsSupportedVidPn;
    d.DxgkDdiRecommendFunctionalVidPn = TgRecommendFunctionalVidPn;
    d.DxgkDdiEnumVidPnCofuncModality = TgEnumVidPnCofuncModality;
    d.DxgkDdiSetVidPnSourceAddress = TgSetVidPnSourceAddress;
    d.DxgkDdiSetVidPnSourceVisibility = TgSetVidPnSourceVisibility;
    d.DxgkDdiCommitVidPn = TgCommitVidPn;
    d.DxgkDdiUpdateActiveVidPnPresentPath = TgUpdateActiveVidPnPresentPath;
    d.DxgkDdiRecommendMonitorModes = TgRecommendMonitorModes;
    d.DxgkDdiRecommendVidPnTopology = TgRecommendVidPnTopology;
    d.DxgkDdiGetScanLine = TgGetScanLine;
    d.DxgkDdiStopCapture = TgStopCapture;
    d.DxgkDdiSetPalette = TgSetPalette;
    d.DxgkDdiSetPointerPosition = TgSetPointerPosition;
    d.DxgkDdiSetPointerShape = TgSetPointerShape;
    d.DxgkDdiQueryVidPnHWCapability = TgQueryVidPnHWCapability;
    d.DxgkDdiStopDeviceAndReleasePostDisplayOwnership = TgStopDeviceAndReleasePostDisplayOwnership;
    d.DxgkDdiSystemDisplayEnable = TgSystemDisplayEnable;
    d.DxgkDdiSystemDisplayWrite = TgSystemDisplayWrite;
    d.DxgkDdiSetPowerState = TgSetPowerState;
    d.DxgkDdiResetDevice = TgResetDevice;
    d.DxgkDdiUnload = TgUnload;
    d.DxgkDdiQueryInterface = TgQueryInterface;
    d.DxgkDdiQueryAdapterInfo = TgQueryAdapterInfo;
    d.DxgkDdiEscape = TgEscape;
    d.DxgkDdiCreateDevice = TgCreateDevice;
    d.DxgkDdiDestroyDevice = TgDestroyDevice;
    d.DxgkDdiCreateContext = TgCreateContext;
    d.DxgkDdiDestroyContext = TgDestroyContext;
    d.DxgkDdiCreateAllocation = TgCreateAllocation;
    d.DxgkDdiDestroyAllocation = TgDestroyAllocation;
    d.DxgkDdiDescribeAllocation = TgDescribeAllocation;
    d.DxgkDdiGetStandardAllocationDriverData = TgGetStandardAllocationDriverData;
    d.DxgkDdiOpenAllocation = TgOpenAllocation;
    d.DxgkDdiCloseAllocation = TgCloseAllocation;
    d.DxgkDdiRender = TgRender;
    d.DxgkDdiPresent = TgPresent;
    d.DxgkDdiPatch = TgPatch;
    d.DxgkDdiSubmitCommand = TgSubmitCommand;
    d.DxgkDdiSubmitCommandVirtual = TgSubmitCommandVirtual;
    d.DxgkDdiCreateProcess = TgCreateProcess;
    d.DxgkDdiDestroyProcess = TgDestroyProcess;
    d.DxgkDdiGetRootPageTableSize = TgGetRootPageTableSize;
    d.DxgkDdiSetRootPageTable = TgSetRootPageTable;
    d.DxgkDdiPreemptCommand = TgPreemptCommand;
    d.DxgkDdiBuildPagingBuffer = TgBuildPagingBuffer;
    d.DxgkDdiResetFromTimeout = TgResetFromTimeout;
    d.DxgkDdiRestartFromTimeout = TgRestartFromTimeout;
    d.DxgkDdiCollectDbgInfo = TgCollectDbgInfo;
    d.DxgkDdiQueryCurrentFence = TgQueryCurrentFence;
    d.DxgkDdiControlInterrupt = TgControlInterrupt;
    /* WDDM 2.7 IndependentVidPnVSyncControl=1 -> expose ControlInterrupt3 alongside ControlInterrupt2 */
    d.DxgkDdiControlInterrupt2 = TgControlInterrupt2;
    d.DxgkDdiControlInterrupt3 = TgControlInterrupt3;
    d.DxgkDdiValidateSubmitCommand = TgValidateSubmitCommand;
    d.DxgkDdiGetNodeMetadata = TgGetNodeMetadata;
    d.DxgkDdiCancelCommand = TgCancelCommand;
    d.DxgkDdiQueryEngineStatus = TgQueryEngineStatus;
    d.DxgkDdiResetEngine = TgResetEngine;
    d.DxgkDdiCalibrateGpuClock = TgCalibrateGpuClock;
    d.DxgkDdiSetStablePowerState = TgSetStablePowerState;
    d.DxgkDdiSetVirtualMachineData = TgSetVirtualMachineData;
    d.DxgkDdiQueryDiagnosticTypesSupport = TgQueryDiagnosticTypesSupport;
    d.DxgkDdiControlDiagnosticReporting = TgControlDiagnosticReporting;
    d.DxgkDdiCollectDiagnosticInfo = TgCollectDiagnosticInfo;
    d.DxgkDdiControlModeBehavior = TgControlModeBehavior;
    d.DxgkDdiUpdateMonitorLinkInfo = TgUpdateMonitorLinkInfo;
    d.DxgkDdiDisplayDetectControl = TgDisplayDetectControl;
    d.DxgkDdiQueryConnectionChange = TgQueryConnectionChange;
    d.DxgkDdiSetPowerComponentFState = TgSetPowerComponentFState;
    d.DxgkDdiPowerRuntimeControlRequest = TgPowerRuntimeControlRequest;
    d.DxgkDdiPowerRuntimeSetDeviceHandle = TgPowerRuntimeSetDeviceHandle;
    d.DxgkDdiGetMultiPlaneOverlayCaps = TgGetMultiPlaneOverlayCaps;
    d.DxgkDdiGetPostCompositionCaps = TgGetPostCompositionCaps;
    d.DxgkDdiCheckMultiPlaneOverlaySupport3 = TgCheckMultiPlaneOverlaySupport3;
    d.DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3 = TgSetVidPnSourceAddressWithMultiPlaneOverlay3;

    st = DxgkInitialize(DriverObject, RegistryPath, &d);
    LogPrint("DxgkInitialize -> %08x\n", st);
    return st;
}
