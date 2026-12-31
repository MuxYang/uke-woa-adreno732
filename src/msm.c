/* Linux msm DRM ioctls over DxgkDdiEscape for SM8550 Adreno 740
 * Mainline parity: per-process TTBR0 address spaces + shared VMAs, msm_gem_shrinker
 * (MADVISE DONTNEED/WILLNEED + Windows LowMemoryCondition reclaim), and fine-grained locking. */
#include "adreno740.h"
#include "adreno740_dmabuf.h"
#include "msm_validate.h"
#include "msm_present.h"
#include "msm_fences.h"

#define MSM_VERSION_MINOR  12
#define BO_MAX             65536u
#define SYNCOBJ_MAX        4096u
#define SYNCOBJ_MAX_PTS    128u
#define MAP_HASH_BUCKETS   1024u
#define MAP_HASH_MASK      (MAP_HASH_BUCKETS - 1u)
#define SUBMIT_STACK_CMDS  16u
#define SUBMIT_STACK_BOS   24u
#define SUBMIT_SLAB_BYTES  (12u * 1024u) /* 256 BOs plus up to 90 commands */
#define SUBMIT_SLAB_SLOTS  2u

typedef struct _A740_SYNCOBJ {
    BOOLEAN      Active;
    PVOID        Owner;
    BOOLEAN      BinarySignaled;
    ULONG        BinaryQueueTag;
    ULONG        BinaryFence;      /* 0 = none/CPU-signaled, >0 = GPU hardware fence */
    ULONGLONG    TimelineSignaled; /* Highest CPU-signaled or retired timeline point */
    ULONGLONG    TimelineSubmitted;/* Highest submitted timeline point */
    ULONG        PtCount;
    A740_SYNC_PT Pts[SYNCOBJ_MAX_PTS];
} A740_SYNCOBJ;

typedef struct _BO_OWN {
    LIST_ENTRY Link;    /* global g_Owns list (for MsmCleanup) */
    LIST_ENTRY BoLink;  /* per-BO bo->Owners list (O(1) lookup/delete) */
    LIST_ENTRY DevLink; /* per-device dev->OwnedBos list (O(K) MsmReleaseOwner) */
    PVOID      Owner;
    ULONG      Handle;
    A740_BO   *Bo;
    PEPROCESS  Process;
} BO_OWN;

typedef struct _A740_SUBMITQUEUE {
    BOOLEAN Active;
    ULONG   Id;
    ULONG   Prio;
    ULONG   Flags;
    ULONG   Faults;
    ULONG   LastFence;
    ULONG   LastQueueTag;
    PVOID   Owner;
} A740_SUBMITQUEUE;

static KMUTEX           g_BoLock;
static KMUTEX           g_VmBindLock; /* Lock order: VidMmLock -> g_VmBindLock -> g_BoLock -> (drop g_BoLock) -> As->Lock */
static PETHREAD volatile g_VmBindLockOwner = NULL;
static KMUTEX           g_CrossRingSubmitLock;
static KSPIN_LOCK       g_SubmitSlabLock;
static UCHAR           *g_SubmitSlabs[SUBMIT_SLAB_SLOTS];
static ULONG            g_SubmitSlabCount;
static BOOLEAN          g_SubmitSlabsStopped;
static KMUTEX           g_SyncLock;
static KEVENT           g_SyncEvent;
static A740_SYNCOBJ    *g_SyncObjs = NULL;
static LIST_ENTRY       g_Bos;
static LIST_ENTRY       g_VmBinds;
static LIST_ENTRY       g_DontNeedLru;
static LIST_ENTRY       g_SharedBos;
static LIST_ENTRY       g_Owns;
static LIST_ENTRY       g_MapHash[MAP_HASH_BUCKETS];
static A740_BO         *g_BoTable[BO_MAX];
static A740_SUBMITQUEUE g_SubmitQueues[A740_MAX_SUBMITQUEUES + 1u];
static ULONG            g_NextHandle = 1;
static ULONGLONG        g_NextScanId; /* protected by g_BoLock */
static ULONG            g_BoCount = 0;
static ULONGLONG        g_BoBytes = 0;
static ULONGLONG        g_BoPendingBytes = 0;
static ULONGLONG        g_DontNeedBytes = 0;
static ULONGLONG        g_EvictedBytes = 0;
static ULONG            g_EvictedCount = 0;
static ULONGLONG        g_EvictTotalBytes = 0;
static ULONG            g_EvictTotalCount = 0;
static ULONG            g_RestoreTotalCount = 0;
static ULONG            g_VidMmBoCount = 0;
static ULONGLONG        g_VidMmResidentBytes = 0;
static ULONG            g_VidMmCommitCount = 0;
static ULONG            g_VidMmEvictCount = 0;
static ULONGLONG        g_AsidBoBytes[A740_ASID_TABLE_SIZE];
static PVOID            g_LastSubmitOwner = NULL;
static KEVENT           g_ShrinkStopEvent;
static KEVENT           g_ShrinkWakeEvent;
static BOOLEAN          g_ShrinkStopInit = FALSE;
static PETHREAD         g_ShrinkThread = NULL;
static PCALLBACK_OBJECT g_DmaBufCbObj = NULL;
static PVOID            g_DmaBufCbReg = NULL;
static KSPIN_LOCK       g_DwmComposeLock;
static KEVENT           g_DwmComposeEvent;
static KDPC             g_DwmComposeWakeDpc;
static volatile LONG    g_DwmComposeReady = 0;
static volatile LONG    g_DwmSubmitSeq = 1;
static volatile LONG    g_DwmLastFlipSubmitSeq = 1;
static volatile LONG    g_DwmLastRing0Fence = 0;
static volatile LONG64  g_DwmFlipSnapshot; /* high: submit sequence, low: fence at flip */
static volatile LONGLONG g_DwmLastSubmitQpc = 0;
static volatile LONGLONG g_DwmLastFlipQpc = 0;

/* Private notification events: one waiter cannot clear another's wake.
 * The list lock also drains any in-flight signal before the stack unwinds. */
typedef struct {
    LIST_ENTRY Link;
    KEVENT Wake;
    PEX_TIMER Timer;
    volatile LONG ConsumerFence;
    ULONGLONG PresentSerial;
    BOOLEAN DxgiReplaced, Reclaimed;
    BOOLEAN Registered;
    ULONG Physical, Transient, Consumer, Pinned, Redirected;
} MSM_SCANOUT_WAIT;

static KSPIN_LOCK g_ScanoutWaitLock;
static LIST_ENTRY g_ScanoutWaitList;
static volatile LONG g_ScanoutWaitCount;

static VOID MsmWakeScanoutWaiters(BOOLEAN ConsumerOnly)
{
    KIRQL irql;
    KeAcquireSpinLock(&g_ScanoutWaitLock, &irql);
    for (PLIST_ENTRY e = g_ScanoutWaitList.Flink; e != &g_ScanoutWaitList; e = e->Flink) {
        MSM_SCANOUT_WAIT *w = CONTAINING_RECORD(e, MSM_SCANOUT_WAIT, Link);
        if (!ConsumerOnly || InterlockedCompareExchange(&w->ConsumerFence, 0, 0))
            KeSetEvent(&w->Wake, IO_NO_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&g_ScanoutWaitLock, irql);
}

static KDPC g_ScanoutWakeDpc;

static VOID MsmScanoutDpc(PKDPC Dpc, PVOID Context, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);
    MsmWakeScanoutWaiters(FALSE);
}

VOID MsmNotifyConsumerProgress(VOID)
{
    if (InterlockedCompareExchange(&g_ScanoutWaitCount, 0, 0))
        MsmWakeScanoutWaiters(TRUE);
}

VOID MsmNotifyScanout(VOID)
{
    if (!InterlockedCompareExchange(&g_ScanoutWaitCount, 0, 0)) return;
    if (KeGetCurrentIrql() > DISPATCH_LEVEL)
        KeInsertQueueDpc(&g_ScanoutWakeDpc, NULL, NULL);
    else
        MsmWakeScanoutWaiters(FALSE);
}

static VOID MsmShrinkerStart(VOID);
static VOID MsmShrinkerStop(VOID);
static VOID MsmDmaBufInit(VOID);
static VOID MsmDmaBufCleanup(VOID);

static VOID MsmDwmComposeWakeDpcRoutine(
    PKDPC Dpc, PVOID DeferredContext, PVOID SystemArgument1, PVOID SystemArgument2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(DeferredContext);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);
    if (InterlockedCompareExchange(&g_DwmComposeReady, 0, 0) == 0) {
        return;
    }
    KeAcquireSpinLockAtDpcLevel(&g_DwmComposeLock);
    KeSetEvent(&g_DwmComposeEvent, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLockFromDpcLevel(&g_DwmComposeLock);
}

VOID MsmNotifyCompositorFlip(VOID)
{
    if (InterlockedCompareExchange(&g_DwmComposeReady, 0, 0) == 0) {
        return;
    }
    LONG subSeq = InterlockedCompareExchange(&g_DwmSubmitSeq, 0, 0);
    ULONG fence = (ULONG)InterlockedCompareExchange(&g_DwmLastRing0Fence, 0, 0);
    InterlockedExchange64(&g_DwmFlipSnapshot, (LONG64)(((ULONGLONG)(ULONG)subSeq << 32) | fence));
    InterlockedExchange(&g_DwmLastFlipSubmitSeq, subSeq);
    MsmNotifyScanout();
    LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
    InterlockedExchange64(&g_DwmLastFlipQpc, now.QuadPart);
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        KIRQL irql;
        KeAcquireSpinLock(&g_DwmComposeLock, &irql);
        KeSetEvent(&g_DwmComposeEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseSpinLock(&g_DwmComposeLock, irql);
    } else {
        KeInsertQueueDpc(&g_DwmComposeWakeDpc, NULL, NULL);
    }
}

static ULONG MsmWaitDwmComposeIdle(ULONG LastSeenSeq, ULONG TimeoutMs)
{
    ULONG curFlipSeq = (ULONG)InterlockedCompareExchange(&g_DwmLastFlipSubmitSeq, 0, 0);
    if (InterlockedCompareExchange(&g_DwmComposeReady, 0, 0) == 0 ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return curFlipSeq;
    }
    LARGE_INTEGER freq = { 0 };
    LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return curFlipSeq;
    }
    LONGLONG lastFlip = InterlockedCompareExchange64(&g_DwmLastFlipQpc, 0, 0);
    LONGLONG lastSub  = InterlockedCompareExchange64(&g_DwmLastSubmitQpc, 0, 0);
    LONGLONG activeWin = (freq.QuadPart * 150LL) / 1000LL;
    BOOLEAN dwmActive = (BOOLEAN)((lastFlip > 0 && (now.QuadPart - lastFlip) <= activeWin) ||
                                  (lastSub  > 0 && (now.QuadPart - lastSub)  <= activeWin));
    if (!dwmActive) {
        return curFlipSeq;
    }
    if (TimeoutMs < 80u) {
        TimeoutMs = 80u;
    } else if (TimeoutMs > 100u) {
        TimeoutMs = 100u;
    }
    if (LastSeenSeq != 0u) {
        LONGLONG maxTicks = (freq.QuadPart * (LONGLONG)TimeoutMs) / 1000LL;
        LONGLONG t0 = now.QuadPart;
        BOOLEAN waited = FALSE;
        BOOLEAN timedOut = FALSE;
        for (ULONG iter = 0u; iter < 16u; iter++) {
            KIRQL irql;
            KeAcquireSpinLock(&g_DwmComposeLock, &irql);
            curFlipSeq = (ULONG)InterlockedCompareExchange(&g_DwmLastFlipSubmitSeq, 0, 0);
            ULONG curSubSeq = (ULONG)InterlockedCompareExchange(&g_DwmSubmitSeq, 0, 0);
            /* Wait until DWM has completed at least one NEW Ring 0 submit + primary flip
             * strictly after LastSeenSeq, AND no newer Ring 0 submit is still mid-flight. */
            BOOLEAN needWait = ((LONG)(curFlipSeq - LastSeenSeq) <= 0) ||
                               ((LONG)(curSubSeq - curFlipSeq) > 0);
            if (needWait) {
                KeClearEvent(&g_DwmComposeEvent);
            }
            KeReleaseSpinLock(&g_DwmComposeLock, irql);
            if (!needWait) {
                break;
            }
            LARGE_INTEGER cur = KeQueryPerformanceCounter(NULL);
            LONGLONG remTicks = (t0 + maxTicks) - cur.QuadPart;
            if (remTicks <= 0LL) {
                timedOut = TRUE;
                break;
            }
            LONGLONG rem100ns = (remTicks * 10000000LL) / freq.QuadPart;
            if (rem100ns <= 0LL) {
                timedOut = TRUE;
                break;
            }
            LARGE_INTEGER due;
            due.QuadPart = -rem100ns;
            waited = TRUE;
            (void)KeWaitForSingleObject(&g_DwmComposeEvent, Executive, KernelMode, FALSE, &due);
        }
        curFlipSeq = (ULONG)InterlockedCompareExchange(&g_DwmLastFlipSubmitSeq, 0, 0);
        if (waited) {
            static LONG s_DwmWaitLogs = 0;
            if (timedOut || InterlockedIncrement(&s_DwmWaitLogs) <= 8) {
                LogPrint("msm: dwm-compose wait seq=%u->%u fence=%ld to=%u\n",
                         LastSeenSeq, curFlipSeq,
                         InterlockedCompareExchange(&g_DwmLastRing0Fence, 0, 0),
                         timedOut ? 1u : 0u);
            }
        }
    }
    ULONG dwmFence = (ULONG)InterlockedCompareExchange(&g_DwmLastRing0Fence, 0, 0);
    if (dwmFence != 0u && !HwIsFenceDonePublic(dwmFence)) {
        (void)HwWaitFenceEx(dwmFence, TimeoutMs, FALSE);
    }
    return curFlipSeq;
}

VOID MsmResetLastOwner(VOID)
{
    g_LastSubmitOwner = NULL;
}

static VOID MsmStartCompose(VOID)
{
    KeClearEvent(&g_DwmComposeEvent);
    InterlockedExchange(&g_DwmSubmitSeq, 1);
    InterlockedExchange(&g_DwmLastFlipSubmitSeq, 1);
    InterlockedExchange(&g_DwmLastRing0Fence, 0);
    InterlockedExchange64(&g_DwmFlipSnapshot, 0);
    InterlockedExchange64(&g_DwmLastSubmitQpc, 0);
    InterlockedExchange64(&g_DwmLastFlipQpc, 0);
    InterlockedExchange(&g_DwmComposeReady, 1);
}

VOID MsmInit(VOID)
{
    KeInitializeSpinLock(&g_ScanoutWaitLock);
    InitializeListHead(&g_ScanoutWaitList);
    KeInitializeDpc(&g_ScanoutWakeDpc, MsmScanoutDpc, NULL);
    KeInitializeMutex(&g_BoLock, 0);
    KeInitializeMutex(&g_VmBindLock, 0);
    InterlockedExchangePointer((PVOID volatile *)&g_VmBindLockOwner, NULL);
    KeInitializeMutex(&g_CrossRingSubmitLock, 0);
    KeInitializeSpinLock(&g_SubmitSlabLock);
    KeInitializeMutex(&g_SyncLock, 0);
    KeInitializeEvent(&g_SyncEvent, NotificationEvent, FALSE);
    g_SyncObjs = (A740_SYNCOBJ *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                 sizeof(A740_SYNCOBJ) * SYNCOBJ_MAX, A740_POOL_TAG);
    InitializeListHead(&g_Bos);
    InitializeListHead(&g_VmBinds);
    InitializeListHead(&g_DontNeedLru);
    InitializeListHead(&g_SharedBos);
    InitializeListHead(&g_Owns);
    for (ULONG bi = 0u; bi < MAP_HASH_BUCKETS; bi++) {
        InitializeListHead(&g_MapHash[bi]);
    }
    RtlZeroMemory(g_BoTable, sizeof(g_BoTable));
    RtlZeroMemory(g_SubmitQueues, sizeof(g_SubmitQueues));
    g_NextHandle = 1;
    g_BoCount = 0;
    g_BoBytes = 0;
    g_BoPendingBytes = 0;
    g_DontNeedBytes = 0;
    g_EvictedBytes = 0;
    g_EvictedCount = 0;
    g_EvictTotalBytes = 0;
    g_EvictTotalCount = 0;
    g_RestoreTotalCount = 0;
    g_VidMmBoCount = 0;
    g_VidMmResidentBytes = 0;
    g_VidMmCommitCount = 0;
    g_VidMmEvictCount = 0;
    RtlZeroMemory(g_AsidBoBytes, sizeof(g_AsidBoBytes));
    g_LastSubmitOwner = NULL;
    KeInitializeEvent(&g_ShrinkStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&g_ShrinkWakeEvent, SynchronizationEvent, FALSE);
    g_ShrinkStopInit = TRUE;
    g_ShrinkThread = NULL;
    KeInitializeSpinLock(&g_DwmComposeLock);
    KeInitializeEvent(&g_DwmComposeEvent, NotificationEvent, FALSE);
    KeInitializeDpc(&g_DwmComposeWakeDpc, MsmDwmComposeWakeDpcRoutine, NULL);
    MsmStartCompose();
    HwInit();
    MsmShrinkerStart();
    MsmDmaBufInit();
}

static ULONG MsmStrLen(const CHAR *S, ULONG MaxLen)
{
    ULONG n = 0u;
    while (n < MaxLen && S[n] != '\0') n++;
    return n;
}

static A740_BO *BoGet(ULONG Handle)
{
    return (Handle > 0 && Handle < BO_MAX) ? g_BoTable[Handle] : NULL;
}

static A740_AS *OwnerAsPeek(PVOID Owner)
{
    if (HwSplitPagetables() && Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            return devAs;
        }
        if (dev->Process != NULL && dev->Process->As != NULL) {
            return dev->Process->As;
        }
    }
    return HwDefaultAs();
}

/* Exact Linux mainline msm_open() / msm_file_private semantics: each A740_DEVICE
 * (each fd_wddm_open_kmt / D3DKMTCreateDevice / Turnip VkDevice) lazily owns an isolated
 * TTBR0 SMMU address space starting at 0x2000000 so multiple Vulkan/D3D11/D3D12/OpenGL
 * devices in the same process (e.g. DWM, Explorer, WinShengGpuVerify) NEVER collide on softpin! */
static A740_AS *OwnerAsEnsure(PVOID Owner)
{
    if (HwSplitPagetables() && Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            return devAs;
        }
        A740_AS *fresh = HwAsCreateDevice(dev->Process);
        if (fresh != NULL) {
            A740_AS *prev = (A740_AS *)InterlockedCompareExchangePointer(
                (PVOID volatile *)&dev->MsmAs, fresh, NULL);
            if (prev != NULL) {
                HwAsRelease(fresh);
                return prev;
            }
            return fresh;
        }
        if (dev->Process != NULL && dev->Process->As != NULL) {
            return dev->Process->As;
        }
    }
    return HwDefaultAs();
}

static USHORT OwnerProcessAsid(PVOID Owner)
{
    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        if (dev->Process != NULL && dev->Process->Asid != 0u) {
            return dev->Process->Asid;
        }
    }
    return A740_ASID_KERNEL_CB0;
}

static BOOLEAN OwnerIsCritical(PVOID Owner)
{
    if (Owner == NULL) {
        return TRUE; /* kernel-owned GDI / display scanout BO */
    }
    A740_DEVICE *dev = (A740_DEVICE *)Owner;
    return (dev->Process != NULL && dev->Process->IsCritical) ? TRUE : FALSE;
}

static VOID BoAccountAddLocked(USHORT Asid, SIZE_T Size)
{
    g_BoBytes += (ULONGLONG)Size;
    if (Asid < A740_ASID_TABLE_SIZE) {
        g_AsidBoBytes[Asid] += (ULONGLONG)Size;
    }
}

static VOID BoAccountSubLocked(USHORT Asid, SIZE_T Size)
{
    if (g_BoBytes >= (ULONGLONG)Size) g_BoBytes -= (ULONGLONG)Size;
    else g_BoBytes = 0ULL;
    if (Asid < A740_ASID_TABLE_SIZE) {
        if (g_AsidBoBytes[Asid] >= (ULONGLONG)Size) g_AsidBoBytes[Asid] -= (ULONGLONG)Size;
        else g_AsidBoBytes[Asid] = 0ULL;
    }
}

static VOID BoPendingRelease(SIZE_T Size)
{
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (g_BoPendingBytes >= (ULONGLONG)Size) g_BoPendingBytes -= (ULONGLONG)Size;
    else g_BoPendingBytes = 0ULL;
    KeReleaseMutex(&g_BoLock, FALSE);
}

static A740_BO_VMA *BoFindVmaLocked(A740_BO *Bo, A740_AS *As)
{
    PLIST_ENTRY e;
    for (e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As == As) {
            return v;
        }
    }
    return NULL;
}

static volatile LONG g_CleanupDummyOk = 0;
static volatile LONG g_CleanupDummyFail = 0;

/* Unmap a detached list of A740_MAP entries cleanly (safe to call OUTSIDE g_BoLock!) */
static VOID BoUnmapDetachedMaps(PLIST_ENTRY MapList, PMDL Mdl, SIZE_T Size, BOOLEAN ReplaceWithDummy)
{
    while (!IsListEmpty(MapList)) {
        PLIST_ENTRY e = RemoveHeadList(MapList);
        A740_MAP *m = CONTAINING_RECORD(e, A740_MAP, Link);
        if (Mdl != NULL && m->UserVa != NULL && m->Process != NULL) {
            BOOLEAN sameProc = (BOOLEAN)(m->Process == PsGetCurrentProcess());
            KAPC_STATE apc;
            if (!sameProc) {
                KeStackAttachProcess((PRKPROCESS)m->Process, &apc);
            }
            MmUnmapLockedPages(m->UserVa, Mdl);
            /* On forced adapter stop/restart (TgDestroyDevice/MsmCleanup while user process is still
             * alive), Turnip/DXVK threads (dwm.exe, Explorer, Edge, OneDrive, TextInputHost) may still
             * emit into already-mapped command-stream BOs before observing DXGI_ERROR_DEVICE_REMOVED.
             * Re-back the unmapped UserVa with a demand-zero PAGE_READWRITE dummy region (matching
             * WDDM VidMm dummy-page semantics) so stale writes never fault with 0xC0000005.
             * Normal vkDestroyDevice unmaps all BOs via TOPAZGPU_NR_MUNMAP before TgDestroyDevice,
             * so this path only triggers on forced live-process teardown. */
            if (ReplaceWithDummy && Size > 0 && Size <= (16ULL * 1024ULL * 1024ULL) &&
                PsGetProcessExitStatus(m->Process) == STATUS_PENDING) {
                PVOID baseAddr = m->UserVa;
                SIZE_T regionSize = (Size + (PAGE_SIZE - 1u)) & ~((SIZE_T)(PAGE_SIZE - 1u));
                NTSTATUS zst = ZwAllocateVirtualMemory(ZwCurrentProcess(), &baseAddr, 0, &regionSize,
                                                       MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
                if (NT_SUCCESS(zst)) {
                    InterlockedIncrement(&g_CleanupDummyOk);
                } else {
                    LONG fails = InterlockedIncrement(&g_CleanupDummyFail);
                    if (fails <= 16) {
                        LogPrint("msm: dummy VA replace failed va=%p sz=%llu st=0x%08x\n",
                                 m->UserVa, (ULONGLONG)regionSize, zst);
                    }
                }
            }
            if (!sameProc) {
                KeUnstackDetachProcess(&apc);
            }
        }
        if (m->Process != NULL) {
            ObDereferenceObject(m->Process);
        }
        ExFreePoolWithTag(m, A740_POOL_TAG);
    }
}

/* Unmap & free a detached list of A740_BO_VMA entries cleanly (safe to call OUTSIDE g_BoLock!) */
static VOID BoUnmapDetachedVmas(PLIST_ENTRY VmaList, SIZE_T Size)
{
    while (!IsListEmpty(VmaList)) {
        PLIST_ENTRY e = RemoveHeadList(VmaList);
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As != NULL) {
            if (v->Iova != 0ULL && Size > 0) {
                HwAsUnmap(v->As, v->Iova, Size);
                HwAsVaFree(v->As, v->Iova, Size);
            }
            HwAsRelease(v->As);
        }
        ExFreePoolWithTag(v, A740_POOL_TAG);
    }
}

static VOID VmBindLockAcquire(VOID)
{
    KeWaitForSingleObject(&g_VmBindLock, Executive, KernelMode, FALSE, NULL);
    InterlockedExchangePointer((PVOID volatile *)&g_VmBindLockOwner, KeGetCurrentThread());
}

static VOID VmBindLockRelease(VOID)
{
    InterlockedExchangePointer((PVOID volatile *)&g_VmBindLockOwner, NULL);
    KeReleaseMutex(&g_VmBindLock, FALSE);
}

static BOOLEAN VmBindLockHeldByCurrentThread(VOID)
{
    return (PETHREAD)InterlockedCompareExchangePointer((PVOID volatile *)&g_VmBindLockOwner, NULL, NULL) ==
           KeGetCurrentThread();
}

/* Free (and optionally unmap) detached A740_BO_VMBIND entries OUTSIDE g_BoLock.
 * Callers passing UnmapPtes=TRUE must hold g_VmBindLock so concurrent VM_BIND ops cannot
 * reuse the same IOVA range while PTEs are being unmapped. */
static VOID VmBindFreeDetached(PLIST_ENTRY Detached, BOOLEAN UnmapPtes)
{
    while (!IsListEmpty(Detached)) {
        PLIST_ENTRY e = RemoveHeadList(Detached);
        A740_BO_VMBIND *vb = CONTAINING_RECORD(e, A740_BO_VMBIND, Link);
        if (vb->As != NULL) {
            if (UnmapPtes && vb->PtesMapped && vb->Range > 0) {
                HwAsUnmap(vb->As, vb->Iova, vb->Range);
            }
            HwAsRelease(vb->As);
        }
        ExFreePoolWithTag(vb, A740_POOL_TAG);
    }
}

/* Detach every active VM_BIND entry belonging to Bo under g_VmBindLock + g_BoLock. */
static VOID BoDetachAllVmBindsLocked(A740_BO *Bo, PLIST_ENTRY OutList)
{
    InitializeListHead(OutList);
    while (!IsListEmpty(&Bo->VmBinds)) {
        PLIST_ENTRY e = RemoveHeadList(&Bo->VmBinds);
        A740_BO_VMBIND *vb = CONTAINING_RECORD(e, A740_BO_VMBIND, Link);
        RemoveEntryList(&vb->GlobalLink);
        InsertTailList(OutList, &vb->Link);
    }
    Bo->HasVmBind = FALSE;
}

/* Trim, split, or remove any tracked VM_BIND entries in As overlapping [Start, Start + Range).
 * Called with g_VmBindLock and g_BoLock HELD. Removed entries are returned in OutDetached
 * for release outside g_BoLock. */
static NTSTATUS VmBindTrimRangeLocked(A740_AS *As, ULONGLONG Start, SIZE_T Range, PLIST_ENTRY OutDetached)
{
    ULONGLONG u = Start;
    ULONGLONG v = Start + (ULONGLONG)Range;
    PLIST_ENTRY e, next;

    InitializeListHead(OutDetached);
    if (As == NULL || Range == 0 || v < u) {
        return STATUS_SUCCESS;
    }

    for (e = g_VmBinds.Flink; e != &g_VmBinds; e = next) {
        A740_BO_VMBIND *vb = CONTAINING_RECORD(e, A740_BO_VMBIND, GlobalLink);
        next = e->Flink;
        if (vb->As != As) {
            continue;
        }
        ULONGLONG a = vb->Iova;
        ULONGLONG b = vb->Iova + (ULONGLONG)vb->Range;
        if (v <= a || u >= b) {
            continue;
        }
        if (u <= a && v >= b) {
            RemoveEntryList(&vb->Link);
            RemoveEntryList(&vb->GlobalLink);
            InsertTailList(OutDetached, &vb->Link);
        } else if (u <= a && v < b) {
            SIZE_T delta = (SIZE_T)(v - a);
            vb->Iova = v;
            vb->ObjOffset += delta;
            vb->Range -= delta;
        } else if (u > a && v >= b) {
            vb->Range = (SIZE_T)(u - a);
        } else {
            A740_BO_VMBIND *tail = (A740_BO_VMBIND *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                                     sizeof(*tail), A740_POOL_TAG);
            if (tail == NULL) {
                return STATUS_NO_MEMORY;
            }
            HwAsAddRef(As);
            tail->As = As;
            tail->Iova = v;
            tail->ObjOffset = vb->ObjOffset + (SIZE_T)(v - a);
            tail->Range = (SIZE_T)(b - v);
            tail->ReadOnly = vb->ReadOnly;
            tail->PtesMapped = vb->PtesMapped;
            vb->Range = (SIZE_T)(u - a);
            InsertHeadList(&vb->Link, &tail->Link);
            InsertHeadList(&vb->GlobalLink, &tail->GlobalLink);
            next = tail->GlobalLink.Flink;
        }
    }
    return STATUS_SUCCESS;
}

/* Detach maps matching OnlyProcess (or all if NULL) into OutList while holding g_BoLock */
static VOID BoDetachMapsLocked(A740_BO *Bo, PEPROCESS OnlyProcess, PLIST_ENTRY OutList)
{
    PLIST_ENTRY e, next;
    InitializeListHead(OutList);
    for (e = Bo->Maps.Flink; e != &Bo->Maps; e = next) {
        A740_MAP *m = CONTAINING_RECORD(e, A740_MAP, Link);
        next = e->Flink;
        if (OnlyProcess != NULL && m->Process != OnlyProcess) {
            continue;
        }
        RemoveEntryList(&m->Link);
        RemoveEntryList(&m->HashLink);
        InsertTailList(OutList, &m->Link);
    }
}

/* The binding belongs to one DXGI allocation. A render mapping can
 * outlive that allocation, or be replaced while the allocation survives. */
static VOID BoClearWsiLocked(A740_BO *Bo)
{
    if (!Bo->WsiAllocation) return;
    InterlockedExchange64(&Bo->WsiAllocation->WsiReadySerial, 0);
    Bo->WsiAllocation->WsiProducerPid = NULL;
    Bo->WsiAllocation->WsiReadFence = 0;
    Bo->WsiAllocation->WsiRecycled = FALSE;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        v->WsiProducer = v->WsiCompositor = FALSE;
    }
}

/* A DXGI image may be published before DWM has imported it. At most
 * one mapping besides the producer's can participate in this handoff. */
static BOOLEAN BoHasExtraMappingsLocked(A740_BO *Bo)
{
    ULONG count = 0u;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink)
        if (++count > 2u) return TRUE;
    return FALSE;
}

static VOID BoUpdateSharedListLocked(A740_BO *Bo)
{
    A740_AS *firstAs = NULL;
    BOOLEAN shared = FALSE;
    if (Bo == NULL) {
        return;
    }
    if (Bo->WsiAllocation && BoHasExtraMappingsLocked(Bo)) BoClearWsiLocked(Bo);
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As == NULL) continue;
        if (firstAs == NULL) {
            firstAs = v->As;
        } else if (v->As != firstAs) {
            shared = TRUE;
            break;
        }
    }
    if (shared && !Bo->OnSharedList) {
        InsertTailList(&g_SharedBos, &Bo->SharedLink);
        Bo->OnSharedList = TRUE;
    } else if (!shared && Bo->OnSharedList) {
        RemoveEntryList(&Bo->SharedLink);
        Bo->OnSharedList = FALSE;
    }
}

static VOID BoDetachAllVmasLocked(A740_BO *Bo, PLIST_ENTRY OutList)
{
    BoClearWsiLocked(Bo);
    InitializeListHead(OutList);
    while (!IsListEmpty(&Bo->Vmas)) {
        PLIST_ENTRY e = RemoveHeadList(&Bo->Vmas);
        InsertTailList(OutList, e);
    }
    if (Bo->OnSharedList) {
        RemoveEntryList(&Bo->SharedLink);
        Bo->OnSharedList = FALSE;
    }
    Bo->Iova = 0ULL;
    Bo->PrimaryAs = NULL;
}

static VOID BoRemoveFromPurgeLruLocked(A740_BO *Bo)
{
    if (Bo->OnPurgeLru) {
        RemoveEntryList(&Bo->PurgeLink);
        Bo->OnPurgeLru = FALSE;
        if (g_DontNeedBytes >= Bo->Size) {
            g_DontNeedBytes -= Bo->Size;
        } else {
            g_DontNeedBytes = 0ULL;
        }
    }
}

/* Lock-free per-BO active device ASID tracker: records every per-device A740_AS ASID
 * that maps or submits this BO (including Turnip VM_BIND & SET_IOVA), so DIRQL-safe
 * MsmBoLastFenceFast() and PASSIVE BoMaxInFlightFenceLocked() NEVER miss in-flight GPU work
 * submitted on dev->MsmAs->Asid (which differs from dev->Process->Asid!). */
static VOID BoTrackAsid(A740_BO *Bo, USHORT Asid)
{
    if (Bo == NULL || Asid == 0u || Asid >= A740_ASID_TABLE_SIZE) {
        return;
    }
    for (ULONG i = 0u; i < A740_BO_MAX_ACTIVE_ASIDS; i++) {
        LONG cur = InterlockedCompareExchange(&Bo->ActiveAsids[i], 0, 0);
        if (cur == (LONG)Asid) {
            return;
        }
        if (cur == 0) {
            if (InterlockedCompareExchange(&Bo->ActiveAsids[i], (LONG)Asid, 0) == 0) {
                return;
            }
            if (InterlockedCompareExchange(&Bo->ActiveAsids[i], 0, 0) == (LONG)Asid) {
                return;
            }
        }
    }
    InterlockedExchange(&Bo->ActiveAsids[A740_BO_MAX_ACTIVE_ASIDS - 1u], (LONG)Asid);
}

/* A sequence hint for scanout and detached ASIDs. Never use the largest
 * sequence alone to decide if all GPU accesses have retired. Covers both
 * explicit submit->bos[] (Bo->LastFence) AND BDA / suballocator / global / VM_BIND buffers
 * mapped into any A740_AS (HwAsLastFence(v->As) + Bo->ActiveAsids[]). Called with g_BoLock HELD. */
static ULONG BoMaxInFlightFenceLocked(A740_BO *Bo)
{
    ULONG waitFence = Bo->LastFence;
    if (Bo->OwnerAsid != 0u) {
        ULONG oFence = HwAsidLastFence(Bo->OwnerAsid);
        if (oFence != 0u && (waitFence == 0u || (LONG)(oFence - waitFence) > 0)) {
            waitFence = oFence;
        }
    }
    for (ULONG i = 0u; i < A740_BO_MAX_ACTIVE_ASIDS; i++) {
        USHORT asid = (USHORT)InterlockedCompareExchange(&Bo->ActiveAsids[i], 0, 0);
        if (asid != 0u) {
            ULONG aFence = HwAsidLastFence(asid);
            if (aFence != 0u && (waitFence == 0u || (LONG)(aFence - waitFence) > 0)) {
                waitFence = aFence;
            }
        }
    }
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As != NULL) {
            ULONG asFence = HwAsLastFence(v->As);
            if (asFence != 0u && (waitFence == 0u || (LONG)(asFence - waitFence) > 0)) {
                waitFence = asFence;
            }
        }
    }
    return waitFence;
}

static int BoFenceDone(uint32_t Fence)
{
    return HwIsFenceDonePublic(Fence);
}

static VOID BoGatherAsFences(MSM_BO_FENCES *Set, const A740_AS *As)
{
    for (ULONG r = 0; r < A740_NR_RINGS; ++r)
        MsmTrackFence(Set, r, HwAsLastRingFence(As, r));
}

static MSM_BO_FENCES BoGatherFencesLocked(A740_BO *Bo, const A740_AS *As)
{
    MSM_BO_FENCES set = { 0 };
    MsmTrackFence(&set, Bo->LastRing, Bo->LastFence);
    if (As) {
        BoGatherAsFences(&set, As);
    } else {
        MsmTrackFence(&set, A740_NR_RINGS, BoMaxInFlightFenceLocked(Bo));
        for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
            A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
            if (v->As) BoGatherAsFences(&set, v->As);
        }
    }
    return set;
}

static BOOLEAN BoFencesIdleLocked(A740_BO *Bo)
{
    MSM_BO_FENCES set = BoGatherFencesLocked(Bo, NULL);
    return MsmPendingFence(&set, BoFenceDone) == 0u;
}

#define MSM_BO_IDLE_TICKS (2000ULL * 10000ULL)

/* Caller holds a reference. Register under the pin lock so a final unpin
 * between dropping the lock and entering the wait cannot be missed. */
static NTSTATUS BoDrainPinsLocked(A740_BO *Bo, ULONGLONG Deadline)
{
    while (Bo->SubmitPins) {
        ULONGLONG now = A740Time100ns();
        if (now >= Deadline) return STATUS_IO_TIMEOUT;
        LARGE_INTEGER timeout;
        timeout.QuadPart = -(LONGLONG)(Deadline - now);
        KeClearEvent(&Bo->PinsIdle);
        Bo->WakeOnUnpin = TRUE;
        KeReleaseMutex(&g_BoLock, FALSE);
        NTSTATUS st = KeWaitForSingleObject(&Bo->PinsIdle, Executive, KernelMode, FALSE, &timeout);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (st != STATUS_SUCCESS) return st == STATUS_TIMEOUT ? STATUS_IO_TIMEOUT : st;
    }
    return STATUS_SUCCESS;
}

/* The ring in the tag determines completion. Waiting for a newer tag on
 * a different ring does not retire this tag. The caller holds no BO lock. */
static NTSTATUS BoWaitFences(const MSM_BO_FENCES *Set, ULONG Fence, ULONGLONG Deadline,
                             BOOLEAN RecoverOnTimeout)
{
    while (Fence) {
        ULONGLONG now = A740Time100ns();
        if (now >= Deadline) return STATUS_IO_TIMEOUT;
        ULONG remainingMs = (ULONG)((Deadline - now + 9999u) / 10000u);
        if (!HwWaitFenceEx(Fence, remainingMs, RecoverOnTimeout))
            return HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
        Fence = MsmPendingFence(Set, BoFenceDone);
    }
    return STATUS_SUCCESS;
}

/* Snapshot after submit has published all stamps. Wait outside g_BoLock
 * against one deadline. New explicit users require a fresh snapshot. */
static NTSTATUS BoDrainAccessLocked(A740_BO *Bo, const A740_AS *As, ULONGLONG Deadline,
                                    BOOLEAN RecoverOnTimeout)
{
    for (;;) {
        NTSTATUS st = BoDrainPinsLocked(Bo, Deadline);
        if (!NT_SUCCESS(st)) return st;
        ULONG generation = Bo->PinGeneration;
        MSM_BO_FENCES set = BoGatherFencesLocked(Bo, As);
        ULONG fence = MsmPendingFence(&set, BoFenceDone);
        if (!fence) return STATUS_SUCCESS;
        KeReleaseMutex(&g_BoLock, FALSE);
        st = BoWaitFences(&set, fence, Deadline, RecoverOnTimeout);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (!NT_SUCCESS(st) || (!Bo->SubmitPins && Bo->PinGeneration == generation)) return st;
    }
}

static VOID MsmSleepUs(ULONG Us);

static NTSTATUS BoEnsureResidentLocked(A740_BO *Bo);
static NTSTATUS BoWaitEvictIdleLocked(A740_BO *Bo);
static VOID BoFreeEvictBacking(PVOID Section, PUCHAR Bitmap);

/* Free BO whose Refs reached 0. Called with g_BoLock HELD; temporarily releases g_BoLock
 * for fence wait, SMMU unmaps, user unmaps, and physical page free (fine-grained locking!). */
static VOID BoFreeLockedEx(A740_BO *Bo, BOOLEAN ForceCleanup, BOOLEAN ReplaceWithDummy)
{
    LIST_ENTRY localMaps, localVmas, localVmBinds;
    PMDL mdl;
    PVOID kva;
    PVOID evictSec;
    PUCHAR evictBmp;
    BOOLEAN wasEvicted;
    BOOLEAN vidMmBacked;
    BOOLEAN wasVidMmRes;
    BOOLEAN deferVmBindDetach = FALSE;
    SIZE_T size;
    BOOLEAN contig;

    InitializeListHead(&localVmBinds);

    if (!ForceCleanup) {
        NT_ASSERT(Bo->Refs == 0);
        Bo->Refs = 1;
        NTSTATUS st = BoDrainAccessLocked(Bo, NULL, A740Time100ns() + MSM_BO_IDLE_TICKS, TRUE);
        if (!NT_SUCCESS(st)) {
            /* Keep the final reference until the GPU has been quiesced. */
            LogPrint("msm: retain BO %u (GPU drain failed 0x%08x)\n", Bo->Handle, st);
            return;
        }
        if (--Bo->Refs != 0) return;
    }

    BoRemoveFromPurgeLruLocked(Bo);
    BoDetachMapsLocked(Bo, NULL, &localMaps);
    BoDetachAllVmasLocked(Bo, &localVmas);
    if (!IsListEmpty(&Bo->VmBinds)) {
        if (VmBindLockHeldByCurrentThread()) {
            BoDetachAllVmBindsLocked(Bo, &localVmBinds);
        } else {
            deferVmBindDetach = TRUE;
        }
    }
    while (!IsListEmpty(&Bo->Owners)) {
        BO_OWN *o = CONTAINING_RECORD(Bo->Owners.Flink, BO_OWN, BoLink);
        RemoveEntryList(&o->Link);
        RemoveEntryList(&o->BoLink);
        RemoveEntryList(&o->DevLink);
        ObDereferenceObject(o->Process);
        ExFreePoolWithTag(o, A740_POOL_TAG);
    }

    mdl = Bo->Mdl;
    kva = Bo->KernelVa;
    evictSec = Bo->EvictSection;
    evictBmp = Bo->EvictBitmap;
    wasEvicted = Bo->Evicted;
    vidMmBacked = Bo->VidMmBacked;
    wasVidMmRes = Bo->VidMmResident;
    Bo->EvictSection = NULL;
    Bo->EvictBitmap = NULL;
    Bo->EvictNonZeroPages = 0u;
    Bo->Evicted = FALSE;
    Bo->VidMmResident = FALSE;
    size = Bo->Size;
    contig = Bo->Contiguous;
    ULONG mdssIova = (ULONG)InterlockedExchange((LONG volatile *)&Bo->MdssIova, 0);

    g_BoTable[Bo->Handle] = NULL;
    RemoveEntryList(&Bo->Link);
    if (g_BoCount > 0u) g_BoCount--;
    if (mdl != NULL && !vidMmBacked) {
        BoAccountSubLocked(Bo->OwnerAsid, size);
    }
    if (vidMmBacked) {
        if (g_VidMmBoCount > 0u) g_VidMmBoCount--;
        if (wasVidMmRes) {
            if (g_VidMmResidentBytes >= (ULONGLONG)size) g_VidMmResidentBytes -= (ULONGLONG)size;
            else g_VidMmResidentBytes = 0ULL;
        }
    }
    if (wasEvicted) {
        if (g_EvictedBytes >= (ULONGLONG)size) g_EvictedBytes -= (ULONGLONG)size;
        else g_EvictedBytes = 0ULL;
        if (g_EvictedCount > 0u) g_EvictedCount--;
    }
    if (!deferVmBindDetach) {
        ExFreePoolWithTag(Bo, A740_POOL_TAG);
    }

    /* Perform all expensive unmap + physical free operations OUTSIDE g_BoLock.
     * ReplaceWithDummy is TRUE only for forced teardown (MsmReleaseOwner / MsmCleanup). */
    KeReleaseMutex(&g_BoLock, FALSE);
    if (deferVmBindDetach) {
        /* Preserve strict lock order g_VmBindLock -> g_BoLock -> As->Lock while Bo is
         * already unlisted from g_BoTable/g_Bos so no new VM_BIND can reference it. */
        VmBindLockAcquire();
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        BoDetachAllVmBindsLocked(Bo, &localVmBinds);
        KeReleaseMutex(&g_BoLock, FALSE);
        VmBindFreeDetached(&localVmBinds, TRUE);
        VmBindLockRelease();
        ExFreePoolWithTag(Bo, A740_POOL_TAG);
    } else if (!IsListEmpty(&localVmBinds)) {
        VmBindFreeDetached(&localVmBinds, TRUE);
    }
    if (mdssIova != 0u) {
        DispMdssUnmapIova(mdssIova);
    }
    BoUnmapDetachedMaps(&localMaps, mdl, size, ReplaceWithDummy);
    BoUnmapDetachedVmas(&localVmas, size);
    if (mdl != NULL) {
        if (vidMmBacked) {
            /* dxgmms2 / A740_ALLOCATION::PtMdl owns the physical pages & MDL; only unmap KernelVa if mapped */
            if (kva != NULL) {
                MmUnmapLockedPages(kva, mdl);
            }
        } else if (contig) {
            TgFreeContiguousMdl(mdl, kva, size);
        } else {
            TgFreePhysicalMdl(mdl, kva);
        }
    }
    BoFreeEvictBacking(evictSec, evictBmp);
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
}

static VOID BoFreeLocked(A740_BO *Bo, BOOLEAN ForceCleanup)
{
    BoFreeLockedEx(Bo, ForceCleanup, ForceCleanup);
}

static VOID BoInitEvents(A740_BO *Bo)
{
    KeInitializeEvent(&Bo->PinsIdle, NotificationEvent, TRUE);
    KeInitializeEvent(&Bo->EvictIdle, NotificationEvent, TRUE);
}

/* Protect an MDL while dropping g_BoLock for page table or ring work. */
static VOID BoPinLocked(A740_BO *Bo)
{
    WriteULongRelease(&Bo->SubmitPins, Bo->SubmitPins + 1u);
}

static VOID BoUnpinLocked(A740_BO *Bo)
{
    NT_ASSERT(Bo->SubmitPins != 0u);
    ULONG remaining = Bo->SubmitPins - 1u;
    if (!remaining) WriteULongRelease(&Bo->PinGeneration, Bo->PinGeneration + 1u);
    WriteULongRelease(&Bo->SubmitPins, remaining);
    if (!remaining && Bo->WakeOnUnpin) {
        Bo->WakeOnUnpin = FALSE;
        KeSetEvent(&Bo->PinsIdle, IO_NO_INCREMENT, FALSE);
    }
}

/* Ensure Bo is mapped into As (lazily creating a per-process VMA for FLINK/GEM_OPEN shared BOs).
 * Called with g_BoLock HELD; may briefly release g_BoLock while mapping under As->Lock. */
static NTSTATUS BoEnsureVmaLocked(A740_BO *Bo, A740_AS *As, PULONGLONG OutIova)
{
    A740_BO_VMA *v;
    PMDL mdl;
    SIZE_T size;
    BOOLEAN ro, coherent, mappedNow = FALSE;
    ULONGLONG iova;

    if (Bo == NULL || As == NULL) return STATUS_INVALID_PARAMETER;
    if (!Bo->VidMmBacked) {
        NTSTATUS rst = BoEnsureResidentLocked(Bo);
        if (!NT_SUCCESS(rst)) return rst;
        if (Bo->Mdl == NULL || Bo->Madv == __MSM_MADV_PURGED) return STATUS_NO_MEMORY;
    } else if (Bo->Madv == __MSM_MADV_PURGED) {
        return STATUS_NO_MEMORY;
    }

    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        if (Bo->Mdl != NULL && !v->PtesMapped) {
            ULONGLONG existIova = v->Iova;
            mdl = Bo->Mdl;
            size = Bo->Size;
            ro = (Bo->Flags & MSM_BO_GPU_READONLY) != 0;
            coherent = !BoIsWc(Bo);
            Bo->Refs++;
            HwAsAddRef(As);
            KeReleaseMutex(&g_BoLock, FALSE);
            NTSTATUS mst = HwAsMapMdl(As, existIova, mdl, size, ro, coherent);
            HwAsRelease(As);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(mst)) {
                A740_BO_VMA *v2 = BoFindVmaLocked(Bo, As);
                if (v2 != NULL && v2->Iova == existIova) v2->PtesMapped = TRUE;
            }
            if (--Bo->Refs == 0) {
                BoFreeLocked(Bo, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            if (!NT_SUCCESS(mst)) return mst;
            if (OutIova != NULL) *OutIova = existIova;
            return STATUS_SUCCESS;
        }
        if (OutIova != NULL) *OutIova = v->Iova;
        return STATUS_SUCCESS;
    }

    /* Hold temporary ref while allocating VA (& mapping into As if resident) OUTSIDE g_BoLock */
    Bo->Refs++;
    HwAsAddRef(As);
    mdl = Bo->Mdl;
    size = Bo->Size;
    ro = (Bo->Flags & MSM_BO_GPU_READONLY) != 0;
    coherent = !BoIsWc(Bo);
    KeReleaseMutex(&g_BoLock, FALSE);

    iova = HwAsVaAlloc(As, size);
    NTSTATUS st = (iova != 0ULL) ? STATUS_SUCCESS : STATUS_NO_MEMORY;
    if (NT_SUCCESS(st) && mdl != NULL) {
        st = HwAsMapMdl(As, iova, mdl, size, ro, coherent);
        if (NT_SUCCESS(st)) {
            mappedNow = TRUE;
        } else {
            HwAsVaFree(As, iova, size);
            iova = 0ULL;
        }
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (!NT_SUCCESS(st)) {
        HwAsRelease(As);
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        return st;
    }

    /* Check if another thread mapped the same AS concurrently */
    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        ULONGLONG dupIova = iova;
        if (OutIova != NULL) *OutIova = v->Iova;
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (mappedNow) HwAsUnmap(As, dupIova, size);
        HwAsVaFree(As, dupIova, size);
        HwAsRelease(As);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        return STATUS_SUCCESS;
    }

    v = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*v), A740_POOL_TAG);
    if (v == NULL) {
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (mappedNow) HwAsUnmap(As, iova, size);
        HwAsVaFree(As, iova, size);
        HwAsRelease(As);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        return STATUS_NO_MEMORY;
    }
    v->As = As; /* takes ownership of HwAsAddRef(As) */
    v->Iova = iova;
    v->Softpinned = FALSE;
    v->PtesMapped = mappedNow;
    InsertTailList(&Bo->Vmas, &v->Link);
    BoUpdateSharedListLocked(Bo);
    BoTrackAsid(Bo, HwAsId(As));
    if (Bo->Iova == 0ULL) {
        Bo->Iova = iova;
        Bo->PrimaryAs = As;
    }
    if (OutIova != NULL) *OutIova = iova;
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
    }
    return STATUS_SUCCESS;
}

static BOOLEAN OwnHasLocked(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;
    PEPROCESS cur = PsGetCurrentProcess();

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner && o->Process == cur) {
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnAdd(PVOID Owner, A740_BO *Bo)
{
    BO_OWN *o;
    A740_DEVICE *dev;

    if (Bo == NULL || Bo->Handle == 0u) {
        return FALSE;
    }
    if (Owner == NULL) {
        return TRUE;
    }
    o = (BO_OWN *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*o), A740_POOL_TAG);
    if (o == NULL) {
        return FALSE;
    }
    dev = (A740_DEVICE *)Owner;
    o->Process = PsGetCurrentProcess();
    ObReferenceObject(o->Process);
    o->Owner = Owner;
    o->Handle = Bo->Handle;
    o->Bo = Bo;
    InsertTailList(&g_Owns, &o->Link);
    InsertTailList(&Bo->Owners, &o->BoLink);
    InsertTailList(&dev->OwnedBos, &o->DevLink);
    return TRUE;
}

/* Publish owner, handle and BO together under g_BoLock. OwnAdd snapshots
 * the handle for crash teardown, so the BO needs its final number first. */
static BOOLEAN BoPublishLocked(A740_BO *Bo, PVOID Owner)
{
    ULONG h;
    for (h = g_NextHandle; h < BO_MAX && g_BoTable[h] != NULL; h++) {}
    if (h == BO_MAX) {
        for (h = 1; h < g_NextHandle && g_BoTable[h] != NULL; h++) {}
        if (h == g_NextHandle) return FALSE;
    }
    Bo->Handle = h;
    if (!OwnAdd(Owner, Bo)) {
        Bo->Handle = 0;
        return FALSE;
    }
    g_NextHandle = (h + 1 < BO_MAX) ? (h + 1) : 1;
    Bo->ScanId = ++g_NextScanId;
    g_BoTable[h] = Bo;
    InsertTailList(&g_Bos, &Bo->Link);
    g_BoCount++;
    return TRUE;
}

static BOOLEAN OwnDel(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;
    PEPROCESS cur = PsGetCurrentProcess();

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner && o->Process == cur) {
            RemoveEntryList(&o->Link);
            RemoveEntryList(&o->BoLink);
            RemoveEntryList(&o->DevLink);
            ObDereferenceObject(o->Process);
            ExFreePoolWithTag(o, A740_POOL_TAG);
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnHasAnyProcessLocked(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner) {
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnProcessStillHoldsLocked(PEPROCESS Proc, A740_BO *Bo)
{
    PLIST_ENTRY e;

    if (Proc == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Process == Proc) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID BoFreeLocked(A740_BO *Bo, BOOLEAN ForceCleanup);
static VOID BoFreeLockedEx(A740_BO *Bo, BOOLEAN ForceCleanup, BOOLEAN ReplaceWithDummy);

static VOID MsmSleepUs(ULONG Us)
{
    LARGE_INTEGER dt;
    dt.QuadPart = -(LONGLONG)Us * 10LL;
    KeDelayExecutionThread(KernelMode, FALSE, &dt);
}

/* A concurrent close may leave the wait itself holding the last reference. */
static NTSTATUS BoWaitUntilLocked(A740_BO *Bo, A740_AS *As, ULONGLONG Deadline,
                                  BOOLEAN RecoverOnTimeout)
{
    ++Bo->Refs;
    NTSTATUS st = BoDrainAccessLocked(Bo, As, Deadline, RecoverOnTimeout);
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
        return NT_SUCCESS(st) ? STATUS_INVALID_HANDLE : st;
    }
    return st;
}

static NTSTATUS BoWaitInFlightLocked(A740_BO *Bo, A740_AS *As)
{
    return BoWaitUntilLocked(Bo, As, A740Time100ns() + MSM_BO_IDLE_TICKS, TRUE);
}

static VOID BoDetachAsVmaLocked(A740_BO *Bo, A740_AS *As, PLIST_ENTRY OutList)
{
    A740_BO_VMA *v;
    InitializeListHead(OutList);
    if (Bo == NULL || As == NULL) {
        return;
    }
    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        if (v->WsiProducer || v->WsiCompositor) BoClearWsiLocked(Bo);
        RemoveEntryList(&v->Link);
        BoUpdateSharedListLocked(Bo);
        if (Bo->PrimaryAs == As) {
            Bo->Iova = 0ULL;
            Bo->PrimaryAs = NULL;
        }
        InsertTailList(OutList, &v->Link);
    }
}

VOID MsmReleaseOwner(PVOID Owner)
{
    ULONG n = 0, freed = 0;
    A740_AS *devAs = NULL;

    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        while (!IsListEmpty(&dev->OwnedBos)) {
            BO_OWN *found = CONTAINING_RECORD(dev->OwnedBos.Flink, BO_OWN, DevLink);
            RemoveEntryList(&found->Link);
            RemoveEntryList(&found->BoLink);
            RemoveEntryList(&found->DevLink);
            ULONG handle = found->Handle;
            PEPROCESS proc = found->Process;
            ExFreePoolWithTag(found, A740_POOL_TAG);

            A740_BO *bo = BoGet(handle);
            if (bo != NULL) {
                if (--bo->Refs == 0) {
                    BoFreeLockedEx(bo, FALSE, TRUE);
                    if (BoGet(handle) == NULL) {
                        freed++;
                    }
                } else {
                    LIST_ENTRY procMaps, devVmas;
                    PMDL mdl;
                    SIZE_T sz;
                    InitializeListHead(&procMaps);
                    InitializeListHead(&devVmas);
                    NTSTATUS idle = BoWaitEvictIdleLocked(bo);
                    if (!NT_SUCCESS(idle)) {
                        if (BoGet(handle) == NULL) {
                            freed++;
                        }
                        ObDereferenceObject(proc);
                        n++;
                        continue;
                    }
                    if (devAs != NULL && !OwnHasAnyProcessLocked(Owner, bo) &&
                        BoFindVmaLocked(bo, devAs) != NULL) {
                        if (!NT_SUCCESS(BoWaitInFlightLocked(bo, devAs))) {
                            if (BoGet(handle) == NULL) {
                                freed++;
                            }
                            ObDereferenceObject(proc);
                            n++;
                            continue;
                        }
                        BoDetachAsVmaLocked(bo, devAs, &devVmas);
                    }
                    if (!OwnProcessStillHoldsLocked(proc, bo)) {
                        BoDetachMapsLocked(bo, proc, &procMaps);
                    }
                    mdl = bo->Mdl;
                    sz = bo->Size;
                    if (!IsListEmpty(&procMaps) || !IsListEmpty(&devVmas)) {
                        bo->Refs++;
                        KeReleaseMutex(&g_BoLock, FALSE);
                        BoUnmapDetachedMaps(&procMaps, mdl, sz, TRUE);
                        BoUnmapDetachedVmas(&devVmas, sz);
                        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                        if (--bo->Refs == 0) {
                            BoFreeLockedEx(bo, FALSE, TRUE);
                            if (BoGet(handle) == NULL) {
                                freed++;
                            }
                        }
                    }
                }
            }
            ObDereferenceObject(proc);
            n++;
        }
    }
    /* Sweep any remaining VMAs pointing to this dying device AS so devAs->Refs drops cleanly to 1 */
    if (devAs != NULL) {
        for (;;) {
            A740_BO *hitBo = NULL;
            LIST_ENTRY strayVmas;
            SIZE_T hitSz = 0;
            InitializeListHead(&strayVmas);
            for (PLIST_ENTRY be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                if (BoFindVmaLocked(cand, devAs) != NULL) {
                    hitBo = cand;
                    break;
                }
            }
            if (hitBo == NULL) break;
            /* An evict or restore snapshot owns the IOVA until its last PTE
             * update. Draining submit pins alone cannot retire that snapshot. */
            NTSTATUS st = BoWaitEvictIdleLocked(hitBo);
            if (NT_SUCCESS(st)) st = BoWaitInFlightLocked(hitBo, devAs);
            if (st == STATUS_INVALID_HANDLE) continue;
            if (!NT_SUCCESS(st)) {
                /* Each retained VMA still owns a reference to the address space. */
                LogPrint("msm: defer device VMA teardown (GPU drain failed 0x%08x)\n", st);
                break;
            }
            hitSz = hitBo->Size;
            BoDetachAsVmaLocked(hitBo, devAs, &strayVmas);
            if (!IsListEmpty(&strayVmas)) {
                KeReleaseMutex(&g_BoLock, FALSE);
                BoUnmapDetachedVmas(&strayVmas, hitSz);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            }
        }
        /* Also sweep any remaining VM_BIND mappings referencing this dying device AS. */
        BOOLEAN hasStrayVmBind = FALSE;
        for (PLIST_ENTRY vbe = g_VmBinds.Flink; vbe != &g_VmBinds; vbe = vbe->Flink) {
            A740_BO_VMBIND *vb = CONTAINING_RECORD(vbe, A740_BO_VMBIND, GlobalLink);
            if (vb->As == devAs) {
                hasStrayVmBind = TRUE;
                break;
            }
        }
        if (hasStrayVmBind) {
            LIST_ENTRY strayVmBinds;
            InitializeListHead(&strayVmBinds);
            KeReleaseMutex(&g_BoLock, FALSE);
            {
                MSM_BO_FENCES set = { 0 };
                BoGatherAsFences(&set, devAs);
                NTSTATUS drainSt = BoWaitFences(&set, MsmPendingFence(&set, BoFenceDone),
                                                A740Time100ns() + MSM_BO_IDLE_TICKS, TRUE);
                if (NT_SUCCESS(drainSt)) {
                    VmBindLockAcquire();
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    for (PLIST_ENTRY vbe = g_VmBinds.Flink, nextVbe; vbe != &g_VmBinds; vbe = nextVbe) {
                        A740_BO_VMBIND *vb = CONTAINING_RECORD(vbe, A740_BO_VMBIND, GlobalLink);
                        nextVbe = vbe->Flink;
                        if (vb->As == devAs) {
                            RemoveEntryList(&vb->Link);
                            RemoveEntryList(&vb->GlobalLink);
                            InsertTailList(&strayVmBinds, &vb->Link);
                        }
                    }
                    KeReleaseMutex(&g_BoLock, FALSE);
                    VmBindFreeDetached(&strayVmBinds, TRUE);
                    VmBindLockRelease();
                } else {
                    LogPrint("msm: defer device VM_BIND teardown (GPU drain failed 0x%08x)\n", drainSt);
                }
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        }
    }
    if (g_LastSubmitOwner == Owner) {
        g_LastSubmitOwner = NULL;
    }
    for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
        if (g_SubmitQueues[qi].Active && g_SubmitQueues[qi].Owner == Owner) {
            RtlZeroMemory(&g_SubmitQueues[qi], sizeof(g_SubmitQueues[qi]));
        }
    }
    ULONG boCountSnap = g_BoCount;
    ULONGLONG boBytesSnap = g_BoBytes;
    ULONGLONG dnSnap = g_DontNeedBytes;
    KeReleaseMutex(&g_BoLock, FALSE);
    if (g_SyncObjs != NULL) {
        BOOLEAN woke = FALSE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs != NULL) {
            for (ULONG si = 1u; si < SYNCOBJ_MAX; si++) {
                if (g_SyncObjs[si].Active && g_SyncObjs[si].Owner == Owner) {
                    RtlZeroMemory(&g_SyncObjs[si], sizeof(g_SyncObjs[si]));
                    woke = TRUE;
                }
            }
            if (woke) {
                KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
            }
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    if (n != 0) {
        LogPrint("msm: device %p released (%u refs, %u freed, %u BOs / %llu KB live, %llu KB dontneed, dummyVa=%ld/%ld)\n",
                 Owner, n, freed, boCountSnap, boBytesSnap / 1024, dnSnap / 1024,
                 InterlockedCompareExchange(&g_CleanupDummyOk, 0, 0),
                 InterlockedCompareExchange(&g_CleanupDummyFail, 0, 0));
    }
}

/* Dynamic non-pageable GPU BO ceiling: 58% of usable RAM across all SKUs (~4118 MiB on 8 GB sheng
 * -> 3990 MiB app softCap + 128 MiB protected DWM headroom reserve, leaving ~3.0 GiB untouched for
 * Windows 11 OS; MmAllocatePagesForMdlEx also gracefully returns STATUS_NO_MEMORY under OS pressure),
 * bounded by VA window (-256 MiB headroom). */
static ULONGLONG MsmMaxBoBytes(VOID)
{
    static ULONGLONG s_MaxBoBytes = 0;
    if (s_MaxBoBytes != 0ULL) {
        return s_MaxBoBytes;
    }
    ULONGLONG totalBytes = 0;
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (ranges != NULL) {
        for (ULONG i = 0; ranges[i].BaseAddress.QuadPart != 0 || ranges[i].NumberOfBytes.QuadPart != 0; i++) {
            totalBytes += (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        }
        ExFreePool(ranges);
    }
    ULONGLONG cap = (totalBytes * 58ULL) / 100ULL;
    ULONGLONG vaMax = (HwUserVaEnd() - A740_VA_USER_START) - (256ULL * 1024ULL * 1024ULL);
    if (cap < (1536ULL * 1024ULL * 1024ULL)) {
        cap = 1536ULL * 1024ULL * 1024ULL;
    }
    if (cap > vaMax) {
        cap = vaMax;
    }
    s_MaxBoBytes = cap;
    return s_MaxBoBytes;
}

/* A scanout retry needs a low physical run large enough for the whole
 * image. Apply exactly the same lifetime and VAD rules as ordinary purge. */
static BOOLEAN BoCanPurgeLocked(A740_BO *Bo, SIZE_T MinContiguousBytes)
{
    if (MinContiguousBytes && (!Bo->Contiguous || Bo->Size < MinContiguousBytes)) return FALSE;
    return Bo->Madv == MSM_MADV_DONTNEED && !Bo->VidMmBacked &&
           !Bo->HasVmBind && IsListEmpty(&Bo->VmBinds) && Bo->Mdl != NULL &&
           Bo->Refs == 1 && Bo->SubmitPins == 0u && Bo->DmaBufPins == 0u &&
           IsListEmpty(&Bo->Maps) && BoFencesIdleLocked(Bo);
}

/* Mainline drivers/gpu/drm/msm/msm_gem_shrinker.c equivalent:
 * Purges idle MSM_MADV_DONTNEED BOs (including unreferenced contiguous 25 MB cache BOs) in LRU order,
 * returning physical RAM immediately to Windows! Active scanout primaries hold Refs>=2 so are never purged. */
static SIZE_T MsmPurgeIdle(SIZE_T TargetBytes, SIZE_T MinContiguousBytes)
{
    SIZE_T purgedBytes = 0;
    ULONG purgedCount = 0;

    if (TargetBytes == 0 || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    while (purgedBytes < TargetBytes && !IsListEmpty(&g_DontNeedLru)) {
        A740_BO *victim = NULL;
        for (PLIST_ENTRY e = g_DontNeedLru.Flink; e != &g_DontNeedLru; e = e->Flink) {
            A740_BO *cand = CONTAINING_RECORD(e, A740_BO, PurgeLink);
            /* CRITICAL (Windows VAD safety): Never purge a BO with an active UserMode CPU
             * mapping (!IsListEmpty(&cand->Maps)). Unlike Linux drm_vma_node_unmap() which
             * keeps the VMA reserved, Windows MmUnmapLockedPages() releases the UserVa back
             * to the process VAD allocator immediately; a subsequent new Mmap() can reuse
             * that exact UserVa and then Mesa's stale munmap(old_va) matches & unmaps the
             * NEW live BO out from under dwm.exe (0xC0000005 crash -> 1s black screen)! */
            if (BoCanPurgeLocked(cand, MinContiguousBytes)) {
                victim = cand;
                break;
            }
        }
        if (victim == NULL) {
            break;
        }

        LIST_ENTRY localMaps, localVmas;
        PMDL mdl = victim->Mdl;
        PVOID kva = victim->KernelVa;
        SIZE_T sz = victim->Size;
        BOOLEAN contig = victim->Contiguous;
        ULONG mdssIova = (ULONG)InterlockedExchange((LONG volatile *)&victim->MdssIova, 0);

        BoRemoveFromPurgeLruLocked(victim);
        BoDetachMapsLocked(victim, NULL, &localMaps);
        BoDetachAllVmasLocked(victim, &localVmas);
        victim->Mdl = NULL;
        victim->KernelVa = NULL;
        victim->Madv = __MSM_MADV_PURGED;
        BoAccountSubLocked(victim->OwnerAsid, sz);

        KeReleaseMutex(&g_BoLock, FALSE);
        if (mdssIova != 0u) {
            DispMdssUnmapIova(mdssIova);
        }
        BoUnmapDetachedMaps(&localMaps, mdl, sz, FALSE);
        BoUnmapDetachedVmas(&localVmas, sz);
        if (contig) {
            TgFreeContiguousMdl(mdl, kva, sz);
        } else {
            TgFreePhysicalMdl(mdl, kva);
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);

        purgedBytes += sz;
        purgedCount++;
    }
    ULONGLONG liveKb = g_BoBytes / 1024ULL;
    ULONGLONG dnKb = g_DontNeedBytes / 1024ULL;
    ULONGLONG contigKb = 0ULL;
    BOOLEAN wantLog = FALSE;
    if (purgedCount > 0u) {
        static ULONG s_ShrinkLogs = 0;
        if (++s_ShrinkLogs <= 32u || (s_ShrinkLogs % 32u) == 0u) {
            wantLog = TRUE;
            for (PLIST_ENTRY e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
                A740_BO *b = CONTAINING_RECORD(e, A740_BO, Link);
                if (b->Mdl != NULL && b->Contiguous) {
                    contigKb += b->Size / 1024ULL;
                }
            }
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (wantLog) {
        LogPrint("msm: shrinker purged %u idle BOs (%llu KB freed, %llu KB live, %llu KB contig, %llu KB dontneed)\n",
                 purgedCount, (ULONGLONG)purgedBytes / 1024ULL, liveKb, contigKb, dnKb);
    }
    return purgedBytes;
}

SIZE_T MsmShrinkPurge(SIZE_T TargetBytes)
{
    return MsmPurgeIdle(TargetBytes, 0);
}

/* ---- Linux mainline drivers/gpu/drm/msm/msm_gem_shrinker.c Phase 2: msm_gem_evict() ----
 * Evicts idle MSM_MADV_WILLNEED GPU-only BOs from non-pageable physical RAM into a compacted
 * pagefile-backed kernel section (the Windows kernel counterpart of Linux shmem/swap) while
 * keeping every GPU VMA IOVA reserved. All-zero pages consume 0 bytes of RAM and 0 bytes of
 * pagefile/commit. On the next GEM_SUBMIT / MMAP / GEM_OPEN / SET_IOVA, BoEnsureResidentLocked()
 * transparently re-allocates physical pages, restores non-zero pages, and re-maps SMMU PTEs
 * at the exact preserved IOVA. */
#define A740_EVICT_MAX_VMAS 8u

typedef struct _A740_EVICT_VMA_SNAP {
    A740_AS  *As;
    ULONGLONG Iova;
    ULONG     LastAsFence;
} A740_EVICT_VMA_SNAP;

static BOOLEAN BoPageIsNonZero(const UCHAR *Page)
{
    const ULONGLONG *q = (const ULONGLONG *)Page;
    for (ULONG i = 0u; i < (PAGE_SIZE / sizeof(ULONGLONG)); i += 4u) {
        if ((q[i] | q[i + 1u] | q[i + 2u] | q[i + 3u]) != 0ULL) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID BoFreeEvictBacking(PVOID Section, PUCHAR Bitmap)
{
    if (Section != NULL) {
        ObDereferenceObject(Section);
    }
    if (Bitmap != NULL) {
        ExFreePoolWithTag(Bitmap, A740_POOL_TAG);
    }
}

static BOOLEAN BoCanEvictLocked(A740_BO *Bo, ULONGLONG Now100ns, ULONGLONG MinIdle100ns)
{
    if (Bo == NULL) return FALSE;
    if (Bo->VidMmBacked) return FALSE; /* Windows dxgmms2 manages VidMm BO residency & eviction */
    if (Bo->Madv != MSM_MADV_WILLNEED) return FALSE;
    if (Bo->Mdl == NULL || Bo->KernelVa != NULL) return FALSE;
    if (Bo->Evicted || Bo->EvictBusy) return FALSE;
    if (Bo->Contiguous || Bo->ScatteredWc || Bo->IsCompositorBo || Bo->HasVmBind || !IsListEmpty(&Bo->VmBinds)) return FALSE;
    if ((Bo->Flags & MSM_BO_SCANOUT) != 0u || Bo->MdssIova != 0u) return FALSE;
    if (InterlockedCompareExchange(&Bo->DisplaySeen, 0, 0) != 0) return FALSE;
    if (InterlockedCompareExchange(&Bo->UntrackedAccess, 0, 0) != 0) return FALSE;
    if (Bo->Refs != 1 || Bo->SubmitPins != 0u || Bo->DmaBufPins != 0u) return FALSE;
    if (!IsListEmpty(&Bo->Maps)) return FALSE;
    if (Bo->Size < (256ULL * 1024ULL) || Bo->Size > (64ULL * 1024ULL * 1024ULL)) return FALSE;
    if (MinIdle100ns > 0ULL && Now100ns >= Bo->LastUsed100ns &&
        (Now100ns - Bo->LastUsed100ns) < MinIdle100ns) {
        return FALSE;
    }
    /* Skip this BO rather than aborting the entire reclaim pass. */
    ULONG mappings = 0;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        const A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As && v->Iova && ++mappings > A740_EVICT_MAX_VMAS) return FALSE;
    }
    return BoFencesIdleLocked(Bo);
}

/* g_BoLock serializes the snapshot and event transition. Take AS references
 * only after validating the entire list so overflow cannot leak a partial set. */
static NTSTATUS BoBeginEvictLocked(A740_BO *Bo, A740_EVICT_VMA_SNAP *Vmas, PULONG Count)
{
    NT_ASSERT(!Bo->EvictBusy);
    ULONG n = 0;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (!v->As || !v->Iova) continue;
        if (n == A740_EVICT_MAX_VMAS) return STATUS_INSUFFICIENT_RESOURCES;
        Vmas[n].As = v->As;
        Vmas[n].Iova = v->Iova;
        Vmas[n].LastAsFence = HwAsLastFence(v->As);
        ++n;
    }
    for (ULONG i = 0; i < n; ++i) HwAsAddRef(Vmas[i].As);
    *Count = n;
    KeClearEvent(&Bo->EvictIdle);
    Bo->EvictAbort = FALSE;
    Bo->EvictBusy = TRUE;
    return STATUS_SUCCESS;
}

static VOID BoFinishEvictLocked(A740_BO *Bo)
{
    NT_ASSERT(Bo->EvictBusy);
    Bo->EvictBusy = FALSE;
    Bo->EvictAbort = FALSE;
    KeSetEvent(&Bo->EvictIdle, IO_NO_INCREMENT, FALSE);
}

/* Called with g_BoLock held. Keep the event alive while unlocked, including
 * across a concurrent final close. A waiter can encounter a follow-up restore,
 * but all transitions share one deadline. Never detach a VMA on timeout. */
static NTSTATUS BoWaitEvictIdleLocked(A740_BO *Bo)
{
    if (!Bo->EvictBusy) return STATUS_SUCCESS;
    ULONGLONG deadline = A740Time100ns() + MSM_BO_IDLE_TICKS;
    NTSTATUS st = STATUS_SUCCESS;
    ++Bo->Refs;
    while (Bo->EvictBusy) {
        Bo->EvictAbort = TRUE;
        ULONGLONG now = A740Time100ns();
        if (now >= deadline) {
            st = STATUS_IO_TIMEOUT;
            break;
        }
        LARGE_INTEGER timeout;
        timeout.QuadPart = -(LONGLONG)(deadline - now);
        KeReleaseMutex(&g_BoLock, FALSE);
        st = KeWaitForSingleObject(&Bo->EvictIdle, Executive, KernelMode, FALSE, &timeout);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (st == STATUS_TIMEOUT) st = Bo->EvictBusy ? STATUS_IO_TIMEOUT : STATUS_SUCCESS;
        if (!NT_SUCCESS(st)) break;
    }
    if (!NT_SUCCESS(st)) {
        LogPrint("msm: BO %u eviction wait failed 0x%08x (restore=%u)\n",
                 Bo->Handle, st, Bo->Evicted);
    }
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
        return NT_SUCCESS(st) ? STATUS_INVALID_HANDLE : st;
    }
    return st;
}

/* Ensure Bo has resident physical pages and valid SMMU PTEs for all its VMAs.
 * Called with g_BoLock HELD at PASSIVE_LEVEL; may temporarily drop g_BoLock on slow path.
 * If Bo was closed by another thread while unlocked, frees Bo and returns STATUS_INVALID_HANDLE. */
static NTSTATUS BoEnsureResidentLocked(A740_BO *Bo)
{
    if (Bo == NULL) return STATUS_INVALID_HANDLE;
    if (Bo->Madv == __MSM_MADV_PURGED) return STATUS_NO_MEMORY;
    if (Bo->Mdl != NULL && !Bo->Evicted && !Bo->EvictBusy) {
        return STATUS_SUCCESS;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_NO_MEMORY;
    }

    NTSTATUS st = BoWaitEvictIdleLocked(Bo);
    if (!NT_SUCCESS(st)) return st;
    if (Bo->Madv == __MSM_MADV_PURGED) return STATUS_NO_MEMORY;
    if (!Bo->Evicted) {
        if (!Bo->Mdl) return STATUS_NO_MEMORY;
        Bo->LastUsed100ns = A740Time100ns();
        return STATUS_SUCCESS;
    }

    A740_EVICT_VMA_SNAP vmas[A740_EVICT_MAX_VMAS];
    ULONG vmaCnt;
    st = BoBeginEvictLocked(Bo, vmas, &vmaCnt);
    if (!NT_SUCCESS(st)) return st;
    /* A teardown already draining another ring can have dropped g_BoLock.
     * Make the restore visible to its generation check before replacing PTEs. */
    BoPinLocked(Bo);
    ++Bo->Refs;

    SIZE_T sz = Bo->Size;
    PVOID secObj = Bo->EvictSection;
    PUCHAR bitmap = Bo->EvictBitmap;
    ULONG nzPages = Bo->EvictNonZeroPages;
    ULONG totalPages = (ULONG)(sz / PAGE_SIZE);
    BOOLEAN ro = (Bo->Flags & MSM_BO_GPU_READONLY) != 0u;
    BOOLEAN coherent = !BoIsWc(Bo);
    ULONG boHandle = Bo->Handle;
    KeReleaseMutex(&g_BoLock, FALSE);

    PMDL newMdl = TgAllocPhysicalMdl(sz, MmCached);
    if (newMdl == NULL) {
        SIZE_T target = (sz * 2 > (64ULL * 1024ULL * 1024ULL)) ? (sz * 2) : (64ULL * 1024ULL * 1024ULL);
        if (MsmShrinkPurge(target) > 0) {
            newMdl = TgAllocPhysicalMdl(sz, MmCached);
        }
    }

    st = (newMdl != NULL) ? STATUS_SUCCESS : STATUS_NO_MEMORY;
    if (NT_SUCCESS(st) && secObj != NULL && bitmap != NULL && nzPages > 0u) {
        PVOID dstVa = MmMapLockedPagesSpecifyCache(newMdl, KernelMode, MmCached,
                                                   NULL, FALSE,
                                                   NormalPagePriority | MdlMappingNoExecute);
        if (dstVa == NULL) {
            st = STATUS_NO_MEMORY;
        } else {
            PVOID secVa = NULL;
            SIZE_T viewSz = (SIZE_T)nzPages * PAGE_SIZE;
            st = MmMapViewInSystemSpace(secObj, &secVa, &viewSz);
            if (NT_SUCCESS(st)) {
                if (viewSz < (SIZE_T)nzPages * PAGE_SIZE) {
                    st = STATUS_UNSUCCESSFUL;
                } else {
                    __try {
                        ULONG srcIdx = 0u;
                        for (ULONG p = 0u; p < totalPages && srcIdx < nzPages; p++) {
                            if ((bitmap[p >> 3] & (1u << (p & 7u))) != 0u) {
                                RtlCopyMemory((UCHAR *)dstVa + (SIZE_T)p * PAGE_SIZE,
                                              (const UCHAR *)secVa + (SIZE_T)srcIdx * PAGE_SIZE,
                                              PAGE_SIZE);
                                srcIdx++;
                            }
                        }
                    } __except (EXCEPTION_EXECUTE_HANDLER) {
                        st = GetExceptionCode();
                    }
                }
                MmUnmapViewInSystemSpace(secVa);
            }
            MmUnmapLockedPages(dstVa, newMdl);
        }
    }

    ULONG mappedCnt = 0u;
    if (NT_SUCCESS(st)) {
        for (ULONG k = 0u; k < vmaCnt; k++) {
            st = HwAsMapMdl(vmas[k].As, vmas[k].Iova, newMdl, sz, ro, coherent);
            if (!NT_SUCCESS(st)) {
                break;
            }
            mappedCnt++;
        }
        if (!NT_SUCCESS(st)) {
            for (ULONG k = 0u; k < mappedCnt; k++) {
                HwAsUnmap(vmas[k].As, vmas[k].Iova, sz);
            }
        }
    }
    if (!NT_SUCCESS(st) && newMdl != NULL) {
        TgFreePhysicalMdl(newMdl, NULL);
        newMdl = NULL;
    }
    for (ULONG k = 0u; k < vmaCnt; k++) {
        HwAsRelease(vmas[k].As);
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    BoUnpinLocked(Bo);
    if (NT_SUCCESS(st)) {
        Bo->Mdl = newMdl;
        Bo->Evicted = FALSE;
        Bo->EvictSection = NULL;
        Bo->EvictBitmap = NULL;
        Bo->EvictNonZeroPages = 0u;
        Bo->LastUsed100ns = A740Time100ns();
        BoAccountAddLocked(Bo->OwnerAsid, sz);
        if (g_EvictedBytes >= (ULONGLONG)sz) g_EvictedBytes -= (ULONGLONG)sz;
        else g_EvictedBytes = 0ULL;
        if (g_EvictedCount > 0u) g_EvictedCount--;
        BoFinishEvictLocked(Bo);
        ULONG restoreNo = ++g_RestoreTotalCount;
        ULONGLONG liveKb = g_BoBytes / 1024ULL;
        ULONGLONG evictKb = g_EvictedBytes / 1024ULL;
        /* Free old backing outside g_BoLock while our temporary Bo->Refs++ keeps Bo alive */
        KeReleaseMutex(&g_BoLock, FALSE);
        BoFreeEvictBacking(secObj, bitmap);
        if (restoreNo <= 24u || (restoreNo % 64u) == 0u) {
            LogPrint("msm: restored evicted BO h=%u (%llu KB, %u/%u non-zero pages, vmas=%u, live=%llu KB, evicted=%llu KB)\n",
                     boHandle, (ULONGLONG)sz / 1024ULL, nzPages, totalPages, vmaCnt, liveKb, evictKb);
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    } else {
        BoFinishEvictLocked(Bo);
        LogPrint("msm: restore evicted BO h=%u (%llu KB) failed st=%08x\n",
                 boHandle, (ULONGLONG)sz / 1024ULL, st);
    }
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
        return STATUS_INVALID_HANDLE;
    }
    return st;
}

SIZE_T MsmShrinkEvict(SIZE_T TargetBytes, ULONGLONG MinIdle100ns)
{
    SIZE_T evictedBytes = 0;
    ULONG evictedCount = 0u;
    ULONGLONG totalNzPages = 0ULL;

    if (TargetBytes == 0 || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    while (evictedBytes < TargetBytes) {
        ULONGLONG now = A740Time100ns();
        A740_BO *victim = NULL;
        for (PLIST_ENTRY e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
            A740_BO *cand = CONTAINING_RECORD(e, A740_BO, Link);
            if (!BoCanEvictLocked(cand, now, MinIdle100ns)) {
                continue;
            }
            if (victim == NULL ||
                cand->LastUsed100ns < victim->LastUsed100ns ||
                (cand->LastUsed100ns == victim->LastUsed100ns && cand->Size > victim->Size)) {
                victim = cand;
            }
        }
        if (victim == NULL) {
            break;
        }

        A740_EVICT_VMA_SNAP vmas[A740_EVICT_MAX_VMAS];
        ULONG vmaCnt;
        if (!NT_SUCCESS(BoBeginEvictLocked(victim, vmas, &vmaCnt))) break;
        PMDL mdl = victim->Mdl;
        SIZE_T sz = victim->Size;
        ULONG totalPages = (ULONG)(sz / PAGE_SIZE);
        victim->Refs++;
        KeReleaseMutex(&g_BoLock, FALSE);

        /* Step 1: Copy non-zero 4KB pages into a compacted pageable kernel section OUTSIDE g_BoLock */
        NTSTATUS st = STATUS_SUCCESS;
        PVOID secObj = NULL;
        PUCHAR bitmap = NULL;
        ULONG nzPages = 0u;

        PVOID srcVa = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmCached,
                                                   NULL, FALSE,
                                                   NormalPagePriority | MdlMappingNoExecute);
        if (srcVa == NULL) {
            st = STATUS_NO_MEMORY;
        } else {
            SIZE_T bmpBytes = ((SIZE_T)totalPages + 7u) / 8u;
            bitmap = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, bmpBytes, A740_POOL_TAG);
            if (bitmap == NULL) {
                st = STATUS_NO_MEMORY;
            } else {
                for (ULONG p = 0u; p < totalPages; p++) {
                    if (BoPageIsNonZero((const UCHAR *)srcVa + (SIZE_T)p * PAGE_SIZE)) {
                        bitmap[p >> 3] |= (UCHAR)(1u << (p & 7u));
                        nzPages++;
                    }
                }
                if (nzPages == 0u) {
                    /* All-zero BO: 0 bytes section, 0 bytes commit charge, 0 bytes bitmap! */
                    ExFreePoolWithTag(bitmap, A740_POOL_TAG);
                    bitmap = NULL;
                } else {
                    HANDLE hSec = NULL;
                    OBJECT_ATTRIBUTES oa;
                    LARGE_INTEGER secSize;
                    secSize.QuadPart = (LONGLONG)nzPages * PAGE_SIZE;
                    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
                    st = ZwCreateSection(&hSec, SECTION_ALL_ACCESS, &oa, &secSize,
                                         PAGE_READWRITE, SEC_COMMIT, NULL);
                    if (NT_SUCCESS(st)) {
                        st = ObReferenceObjectByHandle(hSec, SECTION_ALL_ACCESS, NULL,
                                                       KernelMode, &secObj, NULL);
                        ZwClose(hSec);
                    }
                    if (NT_SUCCESS(st)) {
                        PVOID secVa = NULL;
                        SIZE_T viewSz = (SIZE_T)nzPages * PAGE_SIZE;
                        st = MmMapViewInSystemSpace(secObj, &secVa, &viewSz);
                        if (NT_SUCCESS(st)) {
                            if (viewSz < (SIZE_T)nzPages * PAGE_SIZE) {
                                st = STATUS_UNSUCCESSFUL;
                            } else {
                                __try {
                                    ULONG dstIdx = 0u;
                                    for (ULONG p = 0u; p < totalPages && dstIdx < nzPages; p++) {
                                        if ((bitmap[p >> 3] & (1u << (p & 7u))) != 0u) {
                                            RtlCopyMemory((UCHAR *)secVa + (SIZE_T)dstIdx * PAGE_SIZE,
                                                          (const UCHAR *)srcVa + (SIZE_T)p * PAGE_SIZE,
                                                          PAGE_SIZE);
                                            dstIdx++;
                                        }
                                    }
                                } __except (EXCEPTION_EXECUTE_HANDLER) {
                                    st = GetExceptionCode();
                                }
                            }
                            MmUnmapViewInSystemSpace(secVa);
                        }
                    }
                }
            }
            MmUnmapLockedPages(srcVa, mdl);
        }

        /* Step 2: Reacquire g_BoLock and verify victim was not touched, shared, mapped, or closed */
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN commit = FALSE;
        if (NT_SUCCESS(st) &&
            !victim->EvictAbort &&
            victim->Refs == 2 &&
            victim->SubmitPins == 0u &&
            victim->Madv == MSM_MADV_WILLNEED &&
            victim->Mdl == mdl &&
            victim->KernelVa == NULL &&
            !victim->Evicted &&
            !victim->HasVmBind &&
            IsListEmpty(&victim->VmBinds) &&
            IsListEmpty(&victim->Maps) &&
            InterlockedCompareExchange(&victim->DisplaySeen, 0, 0) == 0 &&
            InterlockedCompareExchange(&victim->UntrackedAccess, 0, 0) == 0) {
            if (BoFencesIdleLocked(victim)) {
                ULONG curVmaCnt = 0u;
                BOOLEAN vmasMatch = TRUE;
                for (PLIST_ENTRY ve = victim->Vmas.Flink; ve != &victim->Vmas; ve = ve->Flink) {
                    A740_BO_VMA *v = CONTAINING_RECORD(ve, A740_BO_VMA, Link);
                    if (v->As != NULL && v->Iova != 0ULL) {
                        if (curVmaCnt >= vmaCnt || vmas[curVmaCnt].As != v->As ||
                            vmas[curVmaCnt].Iova != v->Iova ||
                            HwAsLastFence(v->As) != vmas[curVmaCnt].LastAsFence) {
                            vmasMatch = FALSE;
                            break;
                        }
                        curVmaCnt++;
                    }
                }
                if (vmasMatch && curVmaCnt == vmaCnt) {
                    commit = TRUE;
                }
            }
        }

        if (commit) {
            /* Commit eviction while keeping EvictBusy=TRUE until SMMU unmap + MDL free finish */
            victim->Mdl = NULL;
            victim->Evicted = TRUE;
            victim->EvictSection = secObj;
            victim->EvictBitmap = bitmap;
            victim->EvictNonZeroPages = nzPages;
            BoAccountSubLocked(victim->OwnerAsid, sz);
            g_EvictedBytes += (ULONGLONG)sz;
            g_EvictedCount++;
            g_EvictTotalBytes += (ULONGLONG)sz;
            g_EvictTotalCount++;
            KeReleaseMutex(&g_BoLock, FALSE);

            for (ULONG k = 0u; k < vmaCnt; k++) {
                HwAsUnmap(vmas[k].As, vmas[k].Iova, sz);
                HwAsRelease(vmas[k].As);
            }
            TgFreePhysicalMdl(mdl, NULL);

            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            BoFinishEvictLocked(victim);
            if (--victim->Refs == 0) {
                BoFreeLocked(victim, FALSE);
            }
            evictedBytes += sz;
            evictedCount++;
            totalNzPages += (ULONGLONG)nzPages;
        } else {
            BoFinishEvictLocked(victim);
            KeReleaseMutex(&g_BoLock, FALSE);

            BoFreeEvictBacking(secObj, bitmap);
            for (ULONG k = 0u; k < vmaCnt; k++) {
                HwAsRelease(vmas[k].As);
            }

            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (--victim->Refs == 0) {
                BoFreeLocked(victim, FALSE);
            }
            if (!NT_SUCCESS(st)) {
                break;
            }
        }
    }

    ULONGLONG liveKb = g_BoBytes / 1024ULL;
    ULONGLONG evictKb = g_EvictedBytes / 1024ULL;
    ULONG evictCntSnap = g_EvictedCount;
    KeReleaseMutex(&g_BoLock, FALSE);

    if (evictedCount > 0u) {
        static ULONG s_EvictLogs = 0;
        if (++s_EvictLogs <= 32u || (s_EvictLogs % 16u) == 0u) {
            LogPrint("msm: shrinker evicted %u idle BOs (%llu KB RAM freed, %llu KB compacted backing, %llu KB live, %llu KB evicted [%u BOs])\n",
                     evictedCount, (ULONGLONG)evictedBytes / 1024ULL,
                     (totalNzPages * PAGE_SIZE) / 1024ULL, liveKb, evictKb, evictCntSnap);
        }
    }
    return evictedBytes;
}

/* Windows kernel LowMemoryCondition shrinker thread (equivalent to Linux register_shrinker/kswapd) */
static KSTART_ROUTINE MsmShrinkerThread;
VOID MsmNotifyShrinkWake(VOID)
{
    if (g_ShrinkStopInit) {
        KeSetEvent(&g_ShrinkWakeEvent, IO_NO_INCREMENT, FALSE);
    }
}

static VOID MsmShrinkerThread(PVOID Ctx)
{
    UNICODE_STRING evName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hLowMem = NULL;
    PKEVENT lowMemEvent = NULL;
    PVOID waits[3];
    ULONG waitCount = 2u;
    LARGE_INTEGER timeout;

    UNREFERENCED_PARAMETER(Ctx);
    RtlInitUnicodeString(&evName, L"\\KernelObjects\\LowMemoryCondition");
    InitializeObjectAttributes(&oa, &evName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenEvent(&hLowMem, SYNCHRONIZE, &oa))) {
        if (!NT_SUCCESS(ObReferenceObjectByHandle(hLowMem, SYNCHRONIZE, *ExEventObjectType,
                                                  KernelMode, (PVOID *)&lowMemEvent, NULL))) {
            lowMemEvent = NULL;
        }
        ZwClose(hLowMem);
    }

    waits[0] = &g_ShrinkStopEvent;
    waits[1] = &g_ShrinkWakeEvent;
    if (lowMemEvent != NULL) {
        waits[2] = lowMemEvent;
        waitCount = 3u;
    }

    for (;;) {
        /* 0 Hz idle in display-off/S0ix standby (still wakes on LowMemoryCondition or stop). */
        BOOLEAN lowPwr = DispIsLowPower();
        timeout.QuadPart = -20000000LL; /* 2000 ms proactive trim while display is ON */
        NTSTATUS st = KeWaitForMultipleObjects(waitCount, waits, WaitAny, Executive, KernelMode, FALSE,
                                               lowPwr ? NULL : &timeout, NULL);
        if (st == STATUS_WAIT_0 || KeReadStateEvent(&g_ShrinkStopEvent) != 0) {
            break;
        }
        /* Drain any BOs whose final reference was deferred out of fault-dump under g_HwLock */
        if (g_Bos.Flink != NULL) {
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            for (;;) {
                A740_BO *defBo = NULL;
                for (PLIST_ENTRY de = g_Bos.Flink; de != &g_Bos; de = de->Flink) {
                    A740_BO *cand = CONTAINING_RECORD(de, A740_BO, Link);
                    if (cand->DeferredFree) {
                        defBo = cand;
                        break;
                    }
                }
                if (defBo == NULL) break;
                defBo->DeferredFree = FALSE;
                if (--defBo->Refs == 0) {
                    BoFreeLocked(defBo, FALSE);
                }
            }
            KeReleaseMutex(&g_BoLock, FALSE);
        }
        if (lowMemEvent != NULL && st == STATUS_WAIT_2) {
            /* Windows signaled LowMemoryCondition: Phase 1 purge DONTNEED, Phase 2 evict idle WILLNEED */
            SIZE_T freed = MsmShrinkPurge((SIZE_T)-1);
            freed += MsmShrinkEvict((SIZE_T)-1, 30000000ULL); /* 3s idle under low memory */
            /* Cool-down so we don't spin while level-triggered LowMemoryCondition remains set */
            LARGE_INTEGER cd;
            cd.QuadPart = (freed > 0) ? -5000000LL : -15000000LL; /* 500 ms if work done, 1500 ms if none */
            if (KeWaitForSingleObject(&g_ShrinkStopEvent, Executive, KernelMode, FALSE, &cd) == STATUS_WAIT_0) {
                break;
            }
        } else {
            /* Proactive periodic trim (mainline msm_gem_shrinker Phase 1 purge + Phase 2 evict):
             * reclaim idle DONTNEED BOs and evict idle unmapped WILLNEED BOs from background apps
             * once pinned live GPU RAM exceeds 384 MiB so 8 GB UMA tablets keep healthy headroom. */
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            ULONGLONG dnSnap = g_DontNeedBytes;
            ULONGLONG liveSnap = g_BoBytes;
            KeReleaseMutex(&g_BoLock, FALSE);
            if (dnSnap > (32ULL * 1024ULL * 1024ULL) && liveSnap > (384ULL * 1024ULL * 1024ULL)) {
                (void)MsmShrinkPurge((SIZE_T)dnSnap);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                liveSnap = g_BoBytes;
                KeReleaseMutex(&g_BoLock, FALSE);
            }
            if (liveSnap > (384ULL * 1024ULL * 1024ULL)) {
                (void)MsmShrinkEvict(64ULL * 1024ULL * 1024ULL, 150000000ULL); /* 15s idle, up to 64 MiB/tick */
            }
        }
    }

    if (lowMemEvent != NULL) {
        ObDereferenceObject(lowMemEvent);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID MsmShrinkerStart(VOID)
{
    HANDLE th = NULL;
    if (g_ShrinkThread != NULL) return;
    if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, MsmShrinkerThread, NULL))) {
        (void)ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&g_ShrinkThread, NULL);
        ZwClose(th);
    }
}

static VOID MsmShrinkerStop(VOID)
{
    if (g_ShrinkThread != NULL) {
        if (g_ShrinkStopInit) {
            KeSetEvent(&g_ShrinkStopEvent, 0, FALSE);
        }
        (void)KeWaitForSingleObject(g_ShrinkThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ShrinkThread);
        g_ShrinkThread = NULL;
    }
}

VOID MsmGetMemoryStats(PULONG OutBoCount, PULONGLONG OutBoBytes, PULONGLONG OutDontNeedBytes)
{
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (OutBoCount != NULL) *OutBoCount = g_BoCount;
    if (OutBoBytes != NULL) *OutBoBytes = g_BoBytes + g_VidMmResidentBytes;
    if (OutDontNeedBytes != NULL) *OutDontNeedBytes = g_DontNeedBytes;
    KeReleaseMutex(&g_BoLock, FALSE);
}

/* Diagnostic helper for HwDumpFaultStateLocked(): safely reads up to MaxDwords from a faulting IB1 BO */
ULONG MsmReadIovaDwords(ULONGLONG Ttbr0Pa, ULONGLONG Iova, PULONG OutDwords, ULONG MaxDwords)
{
    LARGE_INTEGER to;
    A740_BO *found = NULL;
    PMDL mdl = NULL;
    PVOID kva = NULL;
    BOOLEAN isWc = FALSE;
    SIZE_T boSize = 0;
    SIZE_T off = 0;
    ULONG count = 0;

    if (OutDwords == NULL || MaxDwords == 0u || Iova == 0ULL || (Iova & 3ULL) != 0ULL ||
        KeGetCurrentIrql() != PASSIVE_LEVEL || g_Bos.Flink == NULL) {
        return 0u;
    }
    to.QuadPart = -1000000LL; /* 100 ms bounded wait so crash dump can never deadlock */
    if (KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, &to) != STATUS_SUCCESS) {
        return 0u;
    }
    for (PLIST_ENTRY eb = g_Bos.Flink; eb != &g_Bos && found == NULL; eb = eb->Flink) {
        A740_BO *bo = CONTAINING_RECORD(eb, A740_BO, Link);
        if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED ||
            (bo->VidMmBacked && (bo->VidMmPaging || !bo->VidMmResident))) continue;
        for (PLIST_ENTRY ev = bo->Vmas.Flink; ev != &bo->Vmas; ev = ev->Flink) {
            A740_BO_VMA *v = CONTAINING_RECORD(ev, A740_BO_VMA, Link);
            if (v->As != NULL && (Ttbr0Pa == 0ULL || HwAsTtbr0Pa(v->As) == Ttbr0Pa) &&
                Iova >= v->Iova && (Iova - v->Iova) + 4ULL <= (ULONGLONG)bo->Size) {
                found = bo;
                off = (SIZE_T)(Iova - v->Iova);
                break;
            }
        }
        if (found == NULL) {
            for (PLIST_ENTRY evb = bo->VmBinds.Flink; evb != &bo->VmBinds; evb = evb->Flink) {
                A740_BO_VMBIND *vb = CONTAINING_RECORD(evb, A740_BO_VMBIND, Link);
                if (vb->PtesMapped && vb->As != NULL &&
                    (Ttbr0Pa == 0ULL || HwAsTtbr0Pa(vb->As) == Ttbr0Pa) &&
                    Iova >= vb->Iova && (Iova - vb->Iova) + 4ULL <= (ULONGLONG)vb->Range &&
                    (ULONGLONG)vb->ObjOffset + (Iova - vb->Iova) + 4ULL <= (ULONGLONG)bo->Size) {
                    found = bo;
                    off = vb->ObjOffset + (SIZE_T)(Iova - vb->Iova);
                    break;
                }
            }
        }
        if (found != NULL) {
            mdl = bo->Mdl;
            kva = bo->KernelVa;
            isWc = BoIsWc(bo);
            boSize = bo->Size;
            bo->Refs++;
            /* Keep PFNs pinned until the copy finishes. */
            BoPinLocked(bo);
            break;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (found != NULL) {
        PVOID tmpVa = NULL;
        PVOID readVa = kva;
        if (readVa == NULL && mdl != NULL) {
            tmpVa = MmMapLockedPagesSpecifyCache(mdl, KernelMode,
                                                 isWc ? MmWriteCombined : MmCached,
                                                 NULL, FALSE,
                                                 NormalPagePriority | MdlMappingNoExecute);
            readVa = tmpVa;
        }
        if (readVa != NULL && off < boSize) {
            ULONG avail = (ULONG)((boSize - off) / 4u);
            count = (avail < MaxDwords) ? avail : MaxDwords;
            RtlCopyMemory(OutDwords, (const UCHAR *)readVa + off, (SIZE_T)count * 4u);
        }
        if (tmpVa != NULL) {
            MmUnmapLockedPages(tmpVa, mdl);
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        BoUnpinLocked(found);
        if (found->Refs == 1) {
            /* Never call BoFreeLocked() while caller holds g_HwLock (would re-enter HwRecover). */
            found->DeferredFree = TRUE;
            KeSetEvent(&g_ShrinkWakeEvent, IO_NO_INCREMENT, FALSE);
        } else {
            found->Refs--;
        }
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    return count;
}

/* Diagnostic 1-line BO memory breakdown (called with g_BoLock HELD) to pinpoint any live BO growth */
static VOID MsmLogBoSummaryLocked(PCSTR Tag)
{
    ULONG totalBos = 0u, purgedStubs = 0u, big16Cnt = 0u;
    ULONGLONG willKb = 0ULL, dnKb = 0ULL, mappedKb = 0ULL, multiRefKb = 0ULL, big16Kb = 0ULL;
    ULONG topH[3] = { 0, 0, 0 };
    ULONGLONG topKb[3] = { 0, 0, 0 };
    ULONG topRefs[3] = { 0, 0, 0 };
    ULONG topMadv[3] = { 0, 0, 0 };
    ULONG topMaps[3] = { 0, 0, 0 };
    ULONG topAsid[3] = { 0, 0, 0 };
    PCSTR topName[3] = { "", "", "" };

    for (PLIST_ENTRY e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
        A740_BO *b = CONTAINING_RECORD(e, A740_BO, Link);
        totalBos++;
        if (b->Mdl == NULL || b->Madv == __MSM_MADV_PURGED) {
            purgedStubs++;
            continue;
        }
        ULONGLONG kb = (ULONGLONG)b->Size / 1024ULL;
        BOOLEAN hasMaps = !IsListEmpty(&b->Maps);
        if (b->Madv == MSM_MADV_DONTNEED) dnKb += kb;
        else willKb += kb;
        if (hasMaps) mappedKb += kb;
        if (b->Refs > 1) multiRefKb += kb;
        if (b->Size >= (16ULL * 1024ULL * 1024ULL)) {
            big16Cnt++;
            big16Kb += kb;
        }
        for (ULONG k = 0u; k < 3u; k++) {
            if (kb > topKb[k]) {
                for (ULONG j = 2u; j > k; j--) {
                    topH[j] = topH[j - 1u];
                    topKb[j] = topKb[j - 1u];
                    topRefs[j] = topRefs[j - 1u];
                    topMadv[j] = topMadv[j - 1u];
                    topMaps[j] = topMaps[j - 1u];
                    topAsid[j] = topAsid[j - 1u];
                    topName[j] = topName[j - 1u];
                }
                topH[k] = b->Handle;
                topKb[k] = kb;
                topRefs[k] = (ULONG)b->Refs;
                topMadv[k] = b->Madv;
                topMaps[k] = hasMaps ? 1u : 0u;
                topAsid[k] = (ULONG)b->OwnerAsid;
                topName[k] = (b->Name[0] != '\0') ? b->Name : "-";
                break;
            }
        }
    }
    LogPrint("msm: BO-SUM[%s] bos=%u(purged=%u,evict=%u/%lluMB,total=%u/%lluMB,vidmm=%u/%lluMB) live=%lluMB will=%lluMB dn=%lluMB mapped=%lluMB multiRef=%lluMB big16=%u(%lluMB) top=[h%u:%lluMB/a%u/r%u/m%u/u%u/%s h%u:%lluMB/a%u/r%u/m%u/u%u/%s h%u:%lluMB/a%u/r%u/m%u/u%u/%s]\n",
             Tag, totalBos, purgedStubs, g_EvictedCount, g_EvictedBytes / (1024ULL * 1024ULL),
             g_EvictTotalCount, g_EvictTotalBytes / (1024ULL * 1024ULL),
             g_VidMmBoCount, g_VidMmResidentBytes / (1024ULL * 1024ULL),
             g_BoBytes / (1024ULL * 1024ULL),
             willKb / 1024ULL, dnKb / 1024ULL, mappedKb / 1024ULL, multiRefKb / 1024ULL,
             big16Cnt, big16Kb / 1024ULL,
             topH[0], topKb[0] / 1024ULL, topAsid[0], topRefs[0], topMadv[0], topMaps[0], topName[0],
             topH[1], topKb[1] / 1024ULL, topAsid[1], topRefs[1], topMadv[1], topMaps[1], topName[1],
             topH[2], topKb[2] / 1024ULL, topAsid[2], topRefs[2], topMadv[2], topMaps[2], topName[2]);
}

/* Per-thread hint from D3D11 UMD: set strictly around is_primary && use_linear vkAllocateMemory
 * so ONLY true scanout primaries (never DWM offscreen/shared 4K RTs) claim <4 GiB contiguous slots! */
#define MSM_SCANOUT_HINT_SLOTS 4u
static volatile PVOID g_ScanoutHintTids[MSM_SCANOUT_HINT_SLOTS] = { NULL, NULL, NULL, NULL };
static volatile LONG  g_SeenScanoutHint = 0;

static BOOLEAN MsmHasScanoutHint(PVOID Tid)
{
    if (Tid == NULL) return FALSE;
    for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, NULL) == Tid) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID MsmSetScanoutHint(PVOID Tid, BOOLEAN Enable)
{
    if (Tid == NULL) return;
    if (Enable) {
        InterlockedExchange(&g_SeenScanoutHint, 1);
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, NULL) == Tid) {
                return;
            }
        }
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], Tid, NULL) == NULL) {
                return;
            }
        }
        InterlockedExchangePointer((PVOID volatile *)&g_ScanoutHintTids[0], Tid);
    } else {
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, Tid);
        }
    }
}

/* The general LRU can spend the entire budget on scattered pages, and
 * WILLNEED eviction excludes contiguous BOs. Try one eligible low run
 * first, then spend only the balance of the existing reclaim budget. */
static PMDL MsmAllocContiguousScanout(SIZE_T Size, PVOID *KernelVa)
{
    if (Size > (64ULL * 1024ULL * 1024ULL)) return NULL;
    PMDL mdl = TgAllocContiguousMdl(Size, KernelVa);
    if (mdl) return mdl;

    SIZE_T target = max(Size * 4, 128ULL * 1024ULL * 1024ULL);
    SIZE_T low = MsmPurgeIdle(Size, Size);
    if (low) {
        mdl = TgAllocContiguousMdl(Size, KernelVa);
        if (mdl || low >= target) return mdl;
        target -= low;
    }
    SIZE_T freed = MsmShrinkPurge(target);
    if (freed < target) freed += MsmShrinkEvict(target - freed, 10000000ULL);
    return freed ? TgAllocContiguousMdl(Size, KernelVa) : NULL;
}

/* Lock-free physical allocation + per-process TTBR0 mapping + shrink-on-pressure!
 * Called OUTSIDE g_BoLock; acquires g_BoLock only briefly to insert handle & update counters. */
static NTSTATUS GemNew(struct drm_msm_gem_new *A, PVOID Owner)
{
    A740_BO *bo = NULL;
    PMDL mdl = NULL;
    PVOID kva = NULL;
    BOOLEAN contig = FALSE;
    SIZE_T alignedSize;
    ULONG h;
    ULONGLONG maxBytes = MsmMaxBoBytes();
    BOOLEAN isCritical = OwnerIsCritical(Owner);
    USHORT ownerAsid;
    ULONGLONG effCap = maxBytes;
    ULONGLONG procLiveBytes = 0ULL;
    BOOLEAN reserved = FALSE;

    BOOLEAN externalWc = (A->flags & TOPAZGPU_GEM_F_EXTERNAL_WC) != 0u;
    if (A->size == 0 || A->size > 0x20000000ULL ||
        (externalWc && !MsmValidExternalWc(A->flags))) {
        return STATUS_INVALID_PARAMETER;
    }
    alignedSize = ROUND_TO_PAGES((SIZE_T)A->size);
    ownerAsid = OwnerProcessAsid(Owner);

    /* WDDM 2.7 VidMm shell BO fast path: UMD asks for a lazy VidMm shell BO backed by
     * dxgmms2 via D3DKMTCreateAllocation2(priv.bo = handle). Keep compositor,
     * shared and scanout surfaces on KMD backing, including cached Clone BOs. */
    if ((A->flags & TOPAZGPU_GEM_F_VIDMM_SHELL) != 0u) {
        ULONG cleanFlags = A->flags & ~TOPAZGPU_GEM_F_VIDMM_SHELL;
        if (!isCritical && !MsmHasScanoutHint(PsGetCurrentThreadId()) &&
            MsmCanUseVidMm(cleanFlags) && !MsmWantWcForVidMm(alignedSize, cleanFlags, isCritical)) {
            if (!HwStart()) {
                return STATUS_DEVICE_HARDWARE_ERROR;
            }
            bo = (A740_BO *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*bo), A740_POOL_TAG);
            if (bo == NULL) {
                return STATUS_NO_MEMORY;
            }
            InitializeListHead(&bo->Maps);
            InitializeListHead(&bo->Vmas);
            InitializeListHead(&bo->VmBinds);
            InitializeListHead(&bo->Owners);
            bo->Size = alignedSize;
            bo->Flags = cleanFlags;
            bo->Madv = MSM_MADV_WILLNEED;
            bo->Refs = 1;
            BoInitEvents(bo);
            bo->VidMmBacked = TRUE;
            bo->VidMmResident = FALSE;
            bo->Mdl = NULL;
            bo->IsCompositorBo = isCritical;
            bo->OwnerAsid = ownerAsid;
            bo->LastRing = 0xFFFFFFFFu;
            bo->LastUsed100ns = A740Time100ns();
            if (Owner != NULL) {
                A740_DEVICE *ownDev = (A740_DEVICE *)Owner;
                A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&ownDev->MsmAs, NULL, NULL);
                if (devAs != NULL) {
                    BoTrackAsid(bo, HwAsId(devAs));
                }
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (!BoPublishLocked(bo, Owner)) {
                KeReleaseMutex(&g_BoLock, FALSE);
                ExFreePoolWithTag(bo, A740_POOL_TAG);
                return STATUS_NO_MEMORY;
            }
            h = bo->Handle;
            g_VidMmBoCount++;
            KeReleaseMutex(&g_BoLock, FALSE);
            A->handle = h;
            return STATUS_SUCCESS;
        }
        /* Shared and scanout allocations follow the last GEM reference. */
        A->flags = cleanFlags;
    }

    /* Atomically enforce dynamic cap + protected DWM/system headroom reserve under g_BoLock,
     * reserving alignedSize in g_BoPendingBytes so concurrent threads cannot overshoot into the reserve. */
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
    effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
    if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
        g_BoPendingBytes += (ULONGLONG)alignedSize;
        reserved = TRUE;
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (!reserved) {
        /* Shrink idle DONTNEED BOs first, then evict idle WILLNEED BOs (mainline msm_gem_shrinker) */
        SIZE_T target = (alignedSize * 4 > (64ULL * 1024ULL * 1024ULL))
                        ? (alignedSize * 4) : (64ULL * 1024ULL * 1024ULL);
        SIZE_T freed = MsmShrinkPurge(target);
        if (freed < target) {
            (void)MsmShrinkEvict(target - freed, 10000000ULL); /* 1s idle on direct reclaim */
        }

        BOOLEAN needWait = FALSE;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
        effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
        if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
            g_BoPendingBytes += (ULONGLONG)alignedSize;
            reserved = TRUE;
        } else if (g_DontNeedBytes >= (ULONGLONG)alignedSize) {
            needWait = TRUE;
        }
        KeReleaseMutex(&g_BoLock, FALSE);

        /* If in-flight DONTNEED BOs could satisfy this alloc, wait briefly (15 ms) for GPU retirement and retry shrink */
        if (!reserved && needWait) {
            (void)HwWaitFenceEx(HwLastSubmittedFence(), 15u, FALSE);
            (void)MsmShrinkPurge(target);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
            effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
            if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
                g_BoPendingBytes += (ULONGLONG)alignedSize;
                reserved = TRUE;
            }
            KeReleaseMutex(&g_BoLock, FALSE);
        }

        if (!reserved) {
            static volatile LONG capLogs = 0;
            ULONG logNo = (ULONG)InterlockedIncrement(&capLogs);
            if (logNo <= 16u || (logNo % 128u) == 0u) {
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                ULONG boCountSnap = g_BoCount;
                ULONGLONG boBytesSnap = g_BoBytes;
                procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
                if (logNo <= 4u) {
                    MsmLogBoSummaryLocked("cap-hit");
                }
                KeReleaseMutex(&g_BoLock, FALSE);
                LogPrint("msm: GEM_NEW %llu KB hit dynamic cap after shrink (asid=%u crit=%u proc=%llu MB, %u BOs / %llu KB live, effCap %llu MB / max %llu MB)\n",
                         (ULONGLONG)alignedSize / 1024ULL, (ULONG)ownerAsid, isCritical ? 1u : 0u,
                         procLiveBytes / (1024ULL * 1024ULL), boCountSnap, boBytesSnap / 1024ULL,
                         effCap / (1024ULL * 1024ULL), maxBytes / (1024ULL * 1024ULL));
            }
            return STATUS_NO_MEMORY;
        }
    }

    /* Allocate physical pages OUTSIDE g_BoLock and OUTSIDE g_HwLock!
     * Allocate <4 GiB contiguous WC ONLY when explicitly requested via MSM_BO_SCANOUT
     * (D3D12 primaries / scanout BOs) OR when DispNeedsContiguousScanout() confirms this
     * allocation is a native-resolution scanout primary (never Clone scaled sources and never
     * DWM offscreen/shared 4K render targets). Regular app/game & Clone scaled buffers get
     * fast cached-coherent scattered pages (preferring >4 GiB RAM). */
    BOOLEAN scanoutHint = MsmHasScanoutHint(PsGetCurrentThreadId());
    BOOLEAN seenHint = (InterlockedCompareExchange(&g_SeenScanoutHint, 0, 0) != 0);
    BOOLEAN scatteredWc = FALSE;
    BOOLEAN wantWc = ((A->flags & MSM_BO_SCANOUT) != 0u) ||
                     DispNeedsWcScanout(alignedSize, scanoutHint, seenHint, isCritical);
    if (wantWc && !externalWc) {
        if (DispMdssSmmuStage1Active()) {
            /* MDSS SMMU Stage-1 active: allocate scattered 4KB MmWriteCombined pages anywhere in
             * 8..16 GB RAM for ALL displayable/MPO planes (DWM 3048x2032, Edge 3048x1936, video
             * overlays, DirectComposition swapchains) -> ZERO <4 GiB contiguous pressure AND 100%
             * GPU->DPU9 non-coherent DMA coherency (eliminates white/stale cacheline flashing!). */
            mdl = TgAllocScatteredWcMdl(alignedSize);
            if (mdl != NULL) {
                scatteredWc = TRUE;
            }
        }
        if (mdl == NULL &&
            (((A->flags & MSM_BO_SCANOUT) != 0u) ||
             DispNeedsContiguousScanout(alignedSize, scanoutHint, seenHint, isCritical))) {
            mdl = MsmAllocContiguousScanout(alignedSize, &kva);
            if (mdl != NULL) {
                contig = TRUE;
            } else {
                static ULONG contigFailLog = 0;
                if (++contigFailLog <= 12u) {
                    LogPrint("msm: GEM_NEW contiguous %llu KB failed (crit=%u hint=%u fl=0x%x) -> scattered fallback\n",
                             (ULONGLONG)alignedSize / 1024ULL, isCritical ? 1u : 0u, scanoutHint ? 1u : 0u, A->flags);
                }
            }
        }
    }
    if (mdl == NULL) {
        /* In identity mode a scattered primary is a CPU blit source. Keep
         * those reads cached. Only external Iris DMA requires WC here,
         * including on the physical allocation retry. */
        MEMORY_CACHING_TYPE cacheType = externalWc ? MmWriteCombined : MmCached;
        scatteredWc = externalWc;
        mdl = TgAllocPhysicalMdl(alignedSize, cacheType);
        if (mdl == NULL) {
            /* OS memory pressure: purge idle DONTNEED BOs + evict idle WILLNEED BOs and retry once! */
            SIZE_T target = (alignedSize * 4 > (128ULL * 1024ULL * 1024ULL))
                            ? (alignedSize * 4) : (128ULL * 1024ULL * 1024ULL);
            SIZE_T freed = MsmShrinkPurge(target);
            if (freed < target) freed += MsmShrinkEvict(target - freed, 10000000ULL);
            if (freed > 0) {
                mdl = TgAllocPhysicalMdl(alignedSize, cacheType);
            }
        }
    }
    if (mdl == NULL) {
        BoPendingRelease(alignedSize);
        LogPrint("msm: GEM_NEW %llu KB physical alloc failed (%u BOs / %llu KB live)\n",
                 (ULONGLONG)alignedSize / 1024, g_BoCount, g_BoBytes / 1024);
        return STATUS_NO_MEMORY;
    }

    /* Match Linux mainline msm_gem_new: defer GPU VMA allocation until MSM_INFO_SET_IOVA
     * (Turnip Vulkan/D3D12 softpin) or MSM_INFO_GET_IOVA / GEM_SUBMIT (Gallium D3D11/OpenGL).
     * This guarantees Turnip softpinned VAs never collide with eager dummy auto-allocations. */
    bo = (A740_BO *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*bo), A740_POOL_TAG);
    if (bo == NULL) {
        BoPendingRelease(alignedSize);
        if (contig) TgFreeContiguousMdl(mdl, kva, alignedSize);
        else TgFreePhysicalMdl(mdl, kva);
        return STATUS_NO_MEMORY;
    }

    InitializeListHead(&bo->Maps);
    InitializeListHead(&bo->Vmas);
    InitializeListHead(&bo->VmBinds);
    InitializeListHead(&bo->Owners);
    BoInitEvents(bo);
    bo->Size = alignedSize;
    bo->Flags = A->flags;
    bo->Madv = MSM_MADV_WILLNEED;
    bo->OnPurgeLru = FALSE;
    bo->Refs = 1;
    bo->Mdl = mdl;
    bo->KernelVa = kva;
    bo->Iova = 0ULL;
    bo->PrimaryAs = NULL;
    bo->Contiguous = contig;
    bo->ScatteredWc = scatteredWc;
    bo->IsCompositorBo = isCritical;
    bo->ScanoutHint = scanoutHint;
    bo->PresentedDwmSubmitSeq = 0u;
    bo->MdssIova = 0u;
    bo->OwnerAsid = ownerAsid;
    for (ULONG k = 0u; k < A740_BO_MAX_ACTIVE_ASIDS; k++) {
        bo->ActiveAsids[k] = 0;
    }
    if (Owner != NULL) {
        A740_DEVICE *ownDev = (A740_DEVICE *)Owner;
        A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&ownDev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            BoTrackAsid(bo, HwAsId(devAs));
        }
    }
    bo->LastFence = 0u;
    bo->LastRing = 0xFFFFFFFFu;
    bo->LastUsed100ns = A740Time100ns();

    /* Brief lock to register handle & owner, transferring pending reservation into live accounting */
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (g_BoPendingBytes >= (ULONGLONG)alignedSize) g_BoPendingBytes -= (ULONGLONG)alignedSize;
    else g_BoPendingBytes = 0ULL;
    if (!BoPublishLocked(bo, Owner)) {
        KeReleaseMutex(&g_BoLock, FALSE);
        ExFreePoolWithTag(bo, A740_POOL_TAG);
        if (contig) TgFreeContiguousMdl(mdl, kva, alignedSize);
        else TgFreePhysicalMdl(mdl, kva);
        return STATUS_NO_MEMORY;
    }
    h = bo->Handle;
    BoAccountAddLocked(bo->OwnerAsid, bo->Size);
    {
        static BOOLEAN s_Logged1G = FALSE, s_Logged2G = FALSE;
        if (!s_Logged1G && g_BoBytes >= (1024ULL * 1024ULL * 1024ULL)) {
            s_Logged1G = TRUE;
            MsmLogBoSummaryLocked("1GB");
        } else if (!s_Logged2G && g_BoBytes >= (2048ULL * 1024ULL * 1024ULL)) {
            s_Logged2G = TRUE;
            MsmLogBoSummaryLocked("2GB");
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    A->handle = h;
    return STATUS_SUCCESS;
}

static NTSTATUS GemInfo(struct drm_msm_gem_info *A, PVOID Owner)
{
    NTSTATUS st = STATUS_SUCCESS;
    A740_AS *as = (A->info == MSM_INFO_GET_IOVA || A->info == MSM_INFO_SET_IOVA)
                      ? OwnerAsEnsure(Owner)
                      : OwnerAsPeek(Owner);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    A740_BO *bo = BoGet(A->handle);
    if (bo == NULL) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_INVALID_HANDLE;
    }

    if (bo->VidMmBacked && bo->VidMmPaging &&
        (A->info == MSM_INFO_SET_IOVA || A->info == MSM_INFO_GET_IOVA)) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_RETRY;
    }
    switch (A->info) {
    case MSM_INFO_GET_OFFSET:
        A->value = (ULONGLONG)bo->Handle << PAGE_SHIFT;
        break;
    case MSM_INFO_GET_IOVA: {
        ULONGLONG iova = 0ULL;
        bo->Refs++;
        BoPinLocked(bo);
        st = BoEnsureVmaLocked(bo, as, &iova);
        BoUnpinLocked(bo);
        if (--bo->Refs == 0) BoFreeLocked(bo, FALSE);
        if (NT_SUCCESS(st)) {
            A->value = iova;
        }
        break;
    }
    case MSM_INFO_SET_IOVA: {
        ULONGLONG req = A->value;
        ULONGLONG vaEnd = HwUserVaEnd();
        static ULONG s_SetIovaLogs = 0;
        /* Match Linux mainline msm_gem_set_iova(..., 0): wait for any in-flight Submit()
         * pins and GPU work on this BO/AS, then clear/unmap the softpinned VMA cleanly
         * (without forcing an evicted BO back into physical RAM!). */
        if (req == 0ULL) {
            st = BoWaitEvictIdleLocked(bo);
            if (!NT_SUCCESS(st)) break;
            if (bo->Mdl == NULL && !bo->Evicted && !bo->VidMmBacked) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
            st = BoWaitInFlightLocked(bo, as);
            if (!NT_SUCCESS(st)) break;
            A740_BO_VMA *v = BoFindVmaLocked(bo, as);
            if (v != NULL) {
                ULONGLONG old = v->Iova;
                SIZE_T sz = bo->Size;
                if (v->WsiProducer || v->WsiCompositor) BoClearWsiLocked(bo);
                RemoveEntryList(&v->Link);
                BoUpdateSharedListLocked(bo);
                if (bo->PrimaryAs == as) {
                    bo->Iova = 0ULL;
                    bo->PrimaryAs = NULL;
                }
                InterlockedExchange(&bo->LastWriteFence, 0);
                bo->Softpinned = FALSE;
                bo->Refs++;
                KeReleaseMutex(&g_BoLock, FALSE);
                if (old != 0ULL && sz > 0) {
                    HwAsUnmap(as, old, sz);
                    HwAsVaFree(as, old, sz);
                }
                HwAsRelease(v->As);
                ExFreePoolWithTag(v, A740_POOL_TAG);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (--bo->Refs == 0) {
                    BoFreeLocked(bo, FALSE);
                }
            }
            st = STATUS_SUCCESS;
            break;
        }
        if ((req & (PAGE_SIZE - 1)) != 0 ||
            req < A740_VA_USER_START || req > vaEnd || bo->Size > vaEnd - req) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!bo->VidMmBacked) {
            st = BoEnsureResidentLocked(bo);
            if (!NT_SUCCESS(st)) {
                break;
            }
            if (bo->Mdl == NULL) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
        }
        bo->LastUsed100ns = A740Time100ns();
        A740_BO_VMA *v = BoFindVmaLocked(bo, as);
        if (v != NULL && req == v->Iova && (v->PtesMapped || bo->Mdl == NULL)) {
            v->Softpinned = TRUE;
            bo->Softpinned = TRUE;
            break;
        }
        /* Match Linux mainline msm_gem_set_iova(): mapping a shared BO into a NEW
         * per-device address space (v == NULL) never disturbs any other device's VMA,
         * so it MUST succeed even while another process's GPU fence (bo->LastFence) is
         * in-flight (e.g. dwm.exe OpenResource right after an app submits to a shared
         * surface). Only wait when relocating an EXISTING VMA in this same `as`. */
        if (v != NULL) {
            st = BoWaitInFlightLocked(bo, as);
            if (!NT_SUCCESS(st)) break;
            v = BoFindVmaLocked(bo, as);
            if (v != NULL && req == v->Iova && (v->PtesMapped || bo->Mdl == NULL)) {
                v->Softpinned = TRUE;
                bo->Softpinned = TRUE;
                break;
            }
        }
        /* A remapped IOVA needs fresh explicit write evidence. */
        if (v) {
            if (v->WsiProducer || v->WsiCompositor) BoClearWsiLocked(bo);
            InterlockedExchange(&bo->LastWriteFence, 0);
        }
        BOOLEAN hadOld = (v != NULL);
        BOOLEAN oldMapped = (hadOld && v->PtesMapped);
        ULONGLONG old = hadOld ? v->Iova : 0ULL;
        SIZE_T sz = bo->Size;
        PMDL mdl = bo->Mdl;
        BOOLEAN ro = (bo->Flags & MSM_BO_GPU_READONLY) != 0;
        BOOLEAN coherent = !BoIsWc(bo);
        BOOLEAN rollbackOk = TRUE;
        BOOLEAN mappedReq = FALSE;
        if (bo->VidMmPaging) {
            st = STATUS_RETRY;
            break;
        }
        BoPinLocked(bo);
        bo->Refs++;
        HwAsAddRef(as);
        KeReleaseMutex(&g_BoLock, FALSE);

        if (hadOld) {
            if (oldMapped) HwAsUnmap(as, old, sz);
            HwAsVaFree(as, old, sz); /* Free old BEFORE reserving req so overlapping ranges succeed! */
        }
        if (!HwAsVaReserve(as, req, sz)) {
            if (hadOld) {
                if (HwAsVaReserve(as, old, sz)) {
                    if (mdl != NULL && !NT_SUCCESS(HwAsMapMdl(as, old, mdl, sz, ro, coherent))) {
                        HwAsVaFree(as, old, sz);
                        rollbackOk = FALSE;
                    }
                } else {
                    rollbackOk = FALSE;
                }
            }
            st = STATUS_DEVICE_BUSY;
        } else if (mdl != NULL && !NT_SUCCESS(HwAsMapMdl(as, req, mdl, sz, ro, coherent))) {
            HwAsVaFree(as, req, sz);
            if (hadOld) {
                if (HwAsVaReserve(as, old, sz)) {
                    if (!NT_SUCCESS(HwAsMapMdl(as, old, mdl, sz, ro, coherent))) {
                        HwAsVaFree(as, old, sz);
                        rollbackOk = FALSE;
                    }
                } else {
                    rollbackOk = FALSE;
                }
            }
            st = STATUS_NO_MEMORY;
        } else {
            mappedReq = (mdl != NULL);
            st = STATUS_SUCCESS;
        }

        ULONGLONG staleIova = 0ULL;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN consumedAsRef = FALSE;
        if (NT_SUCCESS(st)) {
            A740_BO_VMA *v2 = BoFindVmaLocked(bo, as);
            if (v2 != NULL) {
                if (!hadOld && v2->Iova != 0ULL && v2->Iova != req) {
                    staleIova = v2->Iova;
                }
                v2->Iova = req;
                v2->Softpinned = TRUE;
                v2->PtesMapped = mappedReq;
            } else {
                v2 = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*v2), A740_POOL_TAG);
                if (v2 == NULL) {
                    KeReleaseMutex(&g_BoLock, FALSE);
                    if (mappedReq) HwAsUnmap(as, req, sz);
                    HwAsVaFree(as, req, sz);
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    st = STATUS_NO_MEMORY;
                } else {
                    v2->As = as; /* takes ownership of HwAsAddRef(as) */
                    v2->Iova = req;
                    v2->Softpinned = TRUE;
                    v2->PtesMapped = mappedReq;
                    InsertTailList(&bo->Vmas, &v2->Link);
                    BoUpdateSharedListLocked(bo);
                    consumedAsRef = TRUE;
                }
            }
            if (NT_SUCCESS(st)) {
                BoTrackAsid(bo, HwAsId(as));
                if (bo->Iova == 0ULL || bo->PrimaryAs == as) {
                    bo->Iova = req;
                    bo->PrimaryAs = as;
                }
                bo->Softpinned = TRUE;
                /* If dxgmms2 committed PFNs while we reserved req outside g_BoLock, map PTEs now */
                if (!mappedReq && bo->Mdl != NULL) {
                    PMDL lateMdl = bo->Mdl;
                    HwAsAddRef(as);
                    KeReleaseMutex(&g_BoLock, FALSE);
                    NTSTATUS lst = HwAsMapMdl(as, req, lateMdl, sz, ro, coherent);
                    HwAsRelease(as);
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    if (NT_SUCCESS(lst)) {
                        A740_BO_VMA *v3 = BoFindVmaLocked(bo, as);
                        if (v3 != NULL && v3->Iova == req) v3->PtesMapped = TRUE;
                    } else {
                        st = lst;
                    }
                }
            }
        } else if (hadOld && !rollbackOk) {
            A740_BO_VMA *v2 = BoFindVmaLocked(bo, as);
            if (v2 != NULL) {
                RemoveEntryList(&v2->Link);
                BoUpdateSharedListLocked(bo);
                if (bo->PrimaryAs == as) {
                    bo->Iova = 0ULL;
                    bo->PrimaryAs = NULL;
                }
                HwAsRelease(v2->As);
                ExFreePoolWithTag(v2, A740_POOL_TAG);
            }
        }
        if (staleIova != 0ULL) {
            KeReleaseMutex(&g_BoLock, FALSE);
            HwAsUnmap(as, staleIova, sz);
            HwAsVaFree(as, staleIova, sz);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        }
        USHORT logAsid = HwAsId(as);
        if (!consumedAsRef) {
            HwAsRelease(as);
        }
        BoUnpinLocked(bo);
        if (--bo->Refs == 0) {
            BoFreeLocked(bo, FALSE);
        }
        ULONG logIdx = InterlockedIncrement((volatile LONG *)&s_SetIovaLogs);
        if (logIdx <= 16u || !NT_SUCCESS(st)) {
            LogPrint("msm: SET_IOVA #%u h=%u asid=%u sz=%llu req=0x%llx hadOld=%u -> %08x\n",
                     logIdx, A->handle, (ULONG)logAsid, (ULONGLONG)sz, req, hadOld ? 1u : 0u, st);
            if (!NT_SUCCESS(st)) {
                KeReleaseMutex(&g_BoLock, FALSE);
                LogFlush();
                return st;
            }
        }
        break;
    }
    case MSM_INFO_GET_FLAGS:
        A->value = bo->Flags;
        break;
    case MSM_INFO_SET_NAME:
        if (A->value != 0ULL && A->len > 0u) {
            ULONG copyLen = (A->len < sizeof(bo->Name) - 1u) ? A->len : (ULONG)(sizeof(bo->Name) - 1u);
            CHAR tmp[32];
            RtlZeroMemory(tmp, sizeof(tmp));
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForRead((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory(tmp, (PVOID)(ULONG_PTR)A->value, copyLen);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(st) && BoGet(A->handle) == bo) {
                RtlCopyMemory(bo->Name, tmp, sizeof(bo->Name));
            }
        }
        break;
    case MSM_INFO_GET_NAME:
        if (A->value != 0ULL && A->len > 0u) {
            CHAR tmp[32];
            ULONG nameLen = MsmStrLen(bo->Name, (ULONG)(sizeof(bo->Name) - 1u));
            ULONG copyLen = (A->len < nameLen) ? A->len : nameLen;
            RtlCopyMemory(tmp, bo->Name, copyLen);
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory((PVOID)(ULONG_PTR)A->value, tmp, copyLen);
                A->len = nameLen;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        } else {
            A->len = MsmStrLen(bo->Name, (ULONG)(sizeof(bo->Name) - 1u));
        }
        break;
    case MSM_INFO_SET_METADATA:
        if (A->value != 0ULL && A->len > 0u && A->len <= sizeof(bo->Metadata)) {
            UCHAR tmp[256];
            ULONG copyLen = A->len;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForRead((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory(tmp, (PVOID)(ULONG_PTR)A->value, copyLen);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(st) && BoGet(A->handle) == bo) {
                RtlCopyMemory(bo->Metadata, tmp, copyLen);
                bo->MetadataLen = copyLen;
            }
        }
        break;
    case MSM_INFO_GET_METADATA:
        if (A->value != 0ULL && bo->MetadataLen > 0u) {
            UCHAR tmp[256];
            ULONG copyLen = (A->len < bo->MetadataLen) ? A->len : bo->MetadataLen;
            RtlCopyMemory(tmp, bo->Metadata, copyLen);
            ULONG metaLen = bo->MetadataLen;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory((PVOID)(ULONG_PTR)A->value, tmp, copyLen);
                A->len = metaLen;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        } else {
            A->len = bo->MetadataLen;
        }
        break;
    default:
        st = STATUS_NOT_SUPPORTED;
        break;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return st;
}

static NTSTATUS Mmap(struct topazgpu_mmap *A)
{
    ULONGLONG h = A->offset >> PAGE_SHIFT;
    A740_BO *bo;
    A740_MAP *m;
    PMDL mdl;
    BOOLEAN contig;
    PVOID va = NULL;

    if (h == 0 || h >= BO_MAX || (A->offset & (PAGE_SIZE - 1)) != 0) {
        return STATUS_INVALID_HANDLE;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    bo = BoGet((ULONG)h);
    if (bo == NULL) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_INVALID_HANDLE;
    }
    if (bo->VidMmBacked) {
        /* VidMm-backed allocations must be CPU-mapped via D3DKMTLock2 so dxgmms2 tracks residency. */
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_INVALID_PARAMETER;
    }
    {
        NTSTATUS rst = BoEnsureResidentLocked(bo);
        if (!NT_SUCCESS(rst)) {
            KeReleaseMutex(&g_BoLock, FALSE);
            return rst;
        }
    }
    if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_NO_MEMORY;
    }
    /* Pin BO out of purge LRU and hold a submit pin across MmMapLockedPagesSpecifyCache. */
    if (bo->Madv == MSM_MADV_DONTNEED) {
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
    }
    bo->LastUsed100ns = A740Time100ns();
    BoPinLocked(bo);
    bo->Refs++;
    mdl = bo->Mdl;
    contig = BoIsWc(bo);
    KeReleaseMutex(&g_BoLock, FALSE);

    m = (A740_MAP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*m), A740_POOL_TAG);
    if (m != NULL) {
        __try {
            va = MmMapLockedPagesSpecifyCache(mdl, UserMode,
                                              contig ? MmWriteCombined : MmCached,
                                              NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            va = NULL;
        }
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    BoUnpinLocked(bo);
    if (m == NULL || va == NULL) {
        if (m != NULL) ExFreePoolWithTag(m, A740_POOL_TAG);
        if (--bo->Refs == 0) {
            BoFreeLocked(bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_NO_MEMORY;
    }
    m->Process = PsGetCurrentProcess();
    ObReferenceObject(m->Process);
    m->UserVa = va;
    m->Bo = bo;
    InsertTailList(&bo->Maps, &m->Link);
    InsertTailList(&g_MapHash[A740MapHashBucket((ULONG_PTR)m->Process, (ULONG_PTR)m->UserVa, MAP_HASH_MASK)],
                   &m->HashLink);
    if (--bo->Refs == 0) {
        BoFreeLocked(bo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    A->addr = (ULONGLONG)(ULONG_PTR)va;
    return STATUS_SUCCESS;
}

static NTSTATUS Munmap(struct topazgpu_mmap *A)
{
    PLIST_ENTRY em;
    PEPROCESS cur = PsGetCurrentProcess();
    A740_MAP *foundMap = NULL;
    PMDL foundMdl = NULL;
    A740_BO *foundBo = NULL;
    ULONG bucket = A740MapHashBucket((ULONG_PTR)cur, (ULONG_PTR)A->addr, MAP_HASH_MASK);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (em = g_MapHash[bucket].Flink; em != &g_MapHash[bucket]; em = em->Flink) {
        A740_MAP *m = CONTAINING_RECORD(em, A740_MAP, HashLink);
        if (m->Process == cur && (ULONGLONG)(ULONG_PTR)m->UserVa == A->addr) {
            A740_BO *bo = m->Bo;
            RemoveEntryList(&m->Link);
            RemoveEntryList(&m->HashLink);
            foundMap = m;
            foundMdl = bo->Mdl;
            foundBo = bo;
            bo->Refs++;
            break;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (foundMap == NULL) {
        return STATUS_NOT_FOUND;
    }
    if (foundMdl != NULL) {
        MmUnmapLockedPages(foundMap->UserVa, foundMdl);
    }
    ObDereferenceObject(foundMap->Process);
    ExFreePoolWithTag(foundMap, A740_POOL_TAG);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    foundBo->LastUsed100ns = A740Time100ns();
    if (--foundBo->Refs == 0) {
        BoFreeLocked(foundBo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return STATUS_SUCCESS;
}

/* ---- Mainline Linux DRM Syncobj + Timeline Syncobj kernel engine (drivers/gpu/drm/drm_syncobj.c) ---- */
static VOID SyncobjRetireLocked(A740_SYNCOBJ *S)
{
    if (S->BinaryFence != 0u && HwIsFenceDonePublic(S->BinaryFence)) {
        S->BinaryFence = 0u;
        S->BinarySignaled = TRUE;
    }
    /* Strict contiguous timeline retirement (exact Linux dma_fence_chain / Vulkan timeline semantics):
     * NEVER allow TimelineSignaled to overtake an earlier pending point whose GPU fence is still in flight! */
    ULONGLONG minPendingPt = ~0ULL;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence != 0u && HwIsFenceDonePublic(S->Pts[i].Fence)) {
            S->Pts[i].Fence = 0u;
        }
        if (S->Pts[i].Fence != 0u && S->Pts[i].Point < minPendingPt) {
            minPendingPt = S->Pts[i].Point;
        }
    }
    ULONG keep = 0u;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence == 0u && S->Pts[i].Point < minPendingPt) {
            if (S->Pts[i].Point > S->TimelineSignaled) {
                S->TimelineSignaled = S->Pts[i].Point;
            }
        } else {
            S->Pts[keep++] = S->Pts[i];
        }
    }
    S->PtCount = keep;
}

static BOOLEAN SyncobjCheckPointLocked(A740_SYNCOBJ *S, ULONGLONG Point, ULONG Flags, PULONG OutFence)
{
    SyncobjRetireLocked(S);
    if (Point == 0ULL) {
        if (S->BinarySignaled) {
            if (OutFence) *OutFence = 0u;
            return TRUE;
        }
        if (S->BinaryFence != 0u) {
            if (OutFence) *OutFence = S->BinaryFence;
            return (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) != 0u;
        }
        if (OutFence) *OutFence = 0u;
        return FALSE;
    }
    if (S->TimelineSignaled >= Point) {
        if (OutFence) *OutFence = 0u;
        return TRUE;
    }
    if ((Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) && S->TimelineSubmitted >= Point) {
        if (OutFence) *OutFence = 0u;
        return TRUE;
    }
    /* First prefer any in-flight earlier point <= Point (blocking contiguous retirement),
     * otherwise pick the lowest pending point >= Point with an active GPU fence. */
    ULONG waitFence = 0u;
    ULONGLONG bestLePt = ~0ULL;
    ULONGLONG bestGePt = ~0ULL;
    ULONG geFence = 0u;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence == 0u) {
            continue;
        }
        if (S->Pts[i].Point <= Point) {
            if (S->Pts[i].Point < bestLePt) {
                bestLePt = S->Pts[i].Point;
                waitFence = S->Pts[i].Fence;
            }
        } else if (S->Pts[i].Point < bestGePt) {
            bestGePt = S->Pts[i].Point;
            geFence = S->Pts[i].Fence;
        }
    }
    if (waitFence == 0u) {
        waitFence = geFence;
    }
    if (OutFence) *OutFence = waitFence;
    return FALSE;
}

static VOID SyncobjSignalPointLocked(A740_SYNCOBJ *S, ULONGLONG Point, ULONG Fence, ULONG QueueTag)
{
    if (Point == 0ULL) {
        if (Fence == 0u || HwIsFenceDonePublic(Fence)) {
            S->BinaryFence = 0u;
            S->BinarySignaled = TRUE;
        } else {
            S->BinaryFence = Fence;
            S->BinaryQueueTag = QueueTag;
            S->BinarySignaled = FALSE;
        }
    } else {
        BOOLEAN fenceDone = (Fence == 0u || HwIsFenceDonePublic(Fence));
        BOOLEAN earlierPending = FALSE;
        if (Point > S->TimelineSubmitted) S->TimelineSubmitted = Point;
        SyncobjRetireLocked(S);
        for (ULONG i = 0u; i < S->PtCount; i++) {
            if (S->Pts[i].Point < Point && S->Pts[i].Fence != 0u) {
                earlierPending = TRUE;
                break;
            }
        }
        if (fenceDone && !earlierPending) {
            if (Point > S->TimelineSignaled) S->TimelineSignaled = Point;
        } else {
            ULONG storeFence = fenceDone ? 0u : Fence;
            if (S->PtCount < SYNCOBJ_MAX_PTS) {
                S->Pts[S->PtCount].Point = Point;
                S->Pts[S->PtCount].Fence = storeFence;
                S->Pts[S->PtCount].QueueTag = QueueTag;
                S->PtCount++;
            } else {
                /* Keep highest active fence in slot 0 so no in-flight GPU fence is ever dropped */
                ULONG keepF = S->Pts[0].Fence;
                if (storeFence != 0u && (keepF == 0u || (LONG)(storeFence - keepF) > 0)) {
                    keepF = storeFence;
                }
                if (Point > S->Pts[0].Point) {
                    S->Pts[0].Point = Point;
                }
                S->Pts[0].Fence = keepF;
                S->Pts[0].QueueTag = 0u; /* merged payload */
            }
        }
    }
}

static ULONG SyncobjTimeoutMs(__s64 AbsTimeoutNsec)
{
    if (AbsTimeoutNsec <= 0) return 0u;
    if (AbsTimeoutNsec >= 0x7FFFFFFFFFFFFFF0LL) return 5000u;
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) return 5000u;
    LONGLONG nowNs = (now.QuadPart / freq.QuadPart) * 1000000000LL +
                     ((now.QuadPart % freq.QuadPart) * 1000000000LL) / freq.QuadPart;
    LONGLONG diff = AbsTimeoutNsec - nowNs;
    if (diff <= 0) return 0u;
    LONGLONG ms = (diff + 999999LL) / 1000000LL;
    return (ms > 5000LL) ? 5000u : (ULONG)ms;
}

static NTSTATUS SyncobjWaitArray(const __u32 *Handles, const __u64 *Points, ULONG Count,
                                 __s64 AbsTimeoutNsec, ULONG Flags, __u32 *OutFirst,
                                 const struct drm_msm_gem_submit_syncobj *Inputs,
                                 PVOID Owner, ULONG QueueTag, ULONG InheritedFence,
                                 A740_SUBMIT_TIMING *Timing)
{
    if (g_SyncObjs == NULL) return STATUS_NO_MEMORY;
    if (Count == 0u) return STATUS_SUCCESS;
    if (Count > 64u) return STATUS_INVALID_PARAMETER;

    BOOLEAN waitAll = (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL) != 0u;
    BOOLEAN waitForSub = (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT) != 0u;
    ULONG maxMs = SyncobjTimeoutMs(AbsTimeoutNsec);
    LARGE_INTEGER freq = { 0 }, t0 = KeQueryPerformanceCounter(&freq);
    ULONGLONG limitTicks = (freq.QuadPart > 0) ? ((ULONGLONG)maxMs * (ULONGLONG)freq.QuadPart) / 1000ULL : 0ULL;

    for (;;) {
        if (Inputs && (HwWedged() || !HwReady())) return STATUS_DEVICE_HARDWARE_ERROR;
        BOOLEAN fifo = (BOOLEAN)(Inputs && QueueTag && waitAll);
        ULONG readyCount = 0u;
        if (Timing) Timing->FifoInputs = 0u;
        ULONG waitFence = 0u;
        BOOLEAN missingSubmit = FALSE;
        ULONG firstSig = 0u;
        BOOLEAN hasFirst = FALSE;

        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs == NULL) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_DEVICE_REMOVED;
        }
        /* Read after taking g_SyncLock: a producer can publish a new payload
         * between iterations or while waiting for this lock. */
        ULONG submitted = fifo ? (InheritedFence ? InheritedFence :
                                  HwRingLastSubmittedFence(QueueTag & 3u)) : 0;
        for (ULONG i = 0u; i < Count; i++) {
            ULONG h = Handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            ULONG f = 0u;
            ULONGLONG pt = Points ? Points[i] : 0ULL;
            if (SyncobjCheckPointLocked(&g_SyncObjs[h], pt, Flags, &f)) {
                readyCount++;
                if (!hasFirst) { firstSig = i; hasFirst = TRUE; }
            } else {
                A740_SYNCOBJ *obj = &g_SyncObjs[h];
                /* Only unresolved inputs belong in the CPU wait set. A
                 * foreign/missing sibling must not force a local FIFO drain.
                 * Revalidate every payload on every retry before RESET. */
                if (fifo && MsmSubmitInputOrdered(&Inputs[i], Owner && obj->Owner == Owner,
                        f, obj->BinaryQueueTag, obj->Pts, obj->PtCount, QueueTag, submitted)) {
                    readyCount++;
                    if (Timing) Timing->FifoInputs++;
                } else {
                    /* CPU wait causes across all passes: missing, no FIFO,
                     * foreign, timeline prefix, untagged binary, other tag. */
                    if (Timing) Timing->InputMiss |= !f ? 1u : !fifo ? 2u :
                        !Owner || obj->Owner != Owner ? 4u : pt ? 8u :
                        !obj->BinaryQueueTag ? 16u : 32u;
                    if (!f) missingSubmit = TRUE;
                    else if (!waitFence) waitFence = f;
                }
            }
        }
        if ((waitAll && readyCount == Count) || (!waitAll && readyCount > 0u)) {
            /* Consume binary payloads atomically with the all-input decision. */
            if (Inputs) {
                for (ULONG i = 0; i < Count; ++i) {
                    if (!Inputs[i].point && (Inputs[i].flags & MSM_SUBMIT_SYNCOBJ_RESET)) {
                        A740_SYNCOBJ *obj = &g_SyncObjs[Handles[i]];
                        obj->BinarySignaled = FALSE;
                        obj->BinaryFence = obj->BinaryQueueTag = 0u;
                    }
                }
            }
            KeReleaseMutex(&g_SyncLock, FALSE);
            if (OutFirst) *OutFirst = firstSig;
            return STATUS_SUCCESS;
        }
        if (missingSubmit && !waitForSub && waitFence == 0u) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_INVALID_PARAMETER;
        }
        KeResetEvent(&g_SyncEvent);
        KeReleaseMutex(&g_SyncLock, FALSE);

        if (maxMs == 0u) {
            return STATUS_TIMEOUT;
        }
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        ULONGLONG elapsed = (ULONGLONG)(now.QuadPart - t0.QuadPart);
        if (limitTicks > 0ULL && elapsed >= limitTicks) {
            return STATUS_TIMEOUT;
        }
        ULONG remMs = (freq.QuadPart > 0 && limitTicks > elapsed)
                      ? (ULONG)(((limitTicks - elapsed) * 1000ULL) / (ULONGLONG)freq.QuadPart) + 1u
                      : 1u;
        if (waitFence != 0u) {
            ULONG slice = (remMs < 10u) ? remMs : 10u;
            (void)HwWaitFenceEx(waitFence, slice, FALSE);
        } else {
            LARGE_INTEGER to;
            to.QuadPart = -10000LL * ((remMs < 5u) ? remMs : 5u);
            (void)KeWaitForSingleObject(&g_SyncEvent, Executive, KernelMode, FALSE, &to);
        }
    }
}

static NTSTATUS SyncobjHandleIoctl(ULONG Nr, PVOID Data, PVOID Owner)
{
    if (g_SyncObjs == NULL) return STATUS_NO_MEMORY;
    switch (Nr) {
    case TOPAZGPU_NR_SYNCOBJ_CREATE: {
        struct drm_syncobj_create *a = (struct drm_syncobj_create *)Data;
        ULONG slot = 0u;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 1u; i < SYNCOBJ_MAX; i++) {
            if (!g_SyncObjs[i].Active) { slot = i; break; }
        }
        if (slot == 0u) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_NO_MEMORY;
        }
        RtlZeroMemory(&g_SyncObjs[slot], sizeof(g_SyncObjs[slot]));
        g_SyncObjs[slot].Active = TRUE;
        g_SyncObjs[slot].Owner = Owner;
        g_SyncObjs[slot].BinarySignaled = (a->flags & DRM_SYNCOBJ_CREATE_SIGNALED) != 0u;
        a->handle = slot;
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_DESTROY: {
        const struct drm_syncobj_destroy *a = (const struct drm_syncobj_destroy *)Data;
        if (a->handle == 0u || a->handle >= SYNCOBJ_MAX) return STATUS_INVALID_HANDLE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        RtlZeroMemory(&g_SyncObjs[a->handle], sizeof(g_SyncObjs[a->handle]));
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_RESET:
    case TOPAZGPU_NR_SYNCOBJ_SIGNAL: {
        const struct drm_syncobj_array *a = (const struct drm_syncobj_array *)Data;
        __u32 handles[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || a->handles == 0ULL) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            if (Nr == TOPAZGPU_NR_SYNCOBJ_RESET) {
                g_SyncObjs[h].BinarySignaled = FALSE;
                g_SyncObjs[h].BinaryFence = 0u;
                g_SyncObjs[h].TimelineSignaled = 0ULL;
                g_SyncObjs[h].TimelineSubmitted = 0ULL;
                g_SyncObjs[h].PtCount = 0u;
            } else {
                SyncobjSignalPointLocked(&g_SyncObjs[h], 0ULL, 0u, 0u);
            }
        }
        if (Nr == TOPAZGPU_NR_SYNCOBJ_SIGNAL) KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL: {
        const struct drm_syncobj_timeline_array *a = (const struct drm_syncobj_timeline_array *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
            ProbeForRead((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory(points, (PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            SyncobjSignalPointLocked(&g_SyncObjs[h], points[i], 0u, 0u);
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_QUERY: {
        const struct drm_syncobj_timeline_array *a = (const struct drm_syncobj_timeline_array *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            SyncobjRetireLocked(&g_SyncObjs[h]);
            points[i] = (a->flags & DRM_SYNCOBJ_QUERY_FLAGS_LAST_SUBMITTED)
                        ? g_SyncObjs[h].TimelineSubmitted
                        : g_SyncObjs[h].TimelineSignaled;
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
        __try {
            ProbeForWrite((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory((PVOID)(ULONG_PTR)a->points, points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_TRANSFER: {
        const struct drm_syncobj_transfer *a = (const struct drm_syncobj_transfer *)Data;
        if (a->src_handle == 0u || a->src_handle >= SYNCOBJ_MAX ||
            a->dst_handle == 0u || a->dst_handle >= SYNCOBJ_MAX) return STATUS_INVALID_HANDLE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (!g_SyncObjs[a->src_handle].Active || !g_SyncObjs[a->dst_handle].Active) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_INVALID_HANDLE;
        }
        A740_SYNCOBJ *src = &g_SyncObjs[a->src_handle];
        A740_SYNCOBJ *dst = &g_SyncObjs[a->dst_handle];
        ULONGLONG srcPt = a->src_point;
        if (srcPt == 0ULL && !src->BinarySignaled && src->BinaryFence == 0u && src->TimelineSubmitted > 0ULL) {
            srcPt = src->TimelineSubmitted;
        }
        ULONG f = 0u;
        BOOLEAN sig = SyncobjCheckPointLocked(src, srcPt, 0u, &f);
        if (sig || f != 0u) {
            /* An exact local binary copy keeps its producer's proof.
             * A timeline prefix cannot be represented by this one tag. */
            ULONG tag = (!sig && !srcPt && Owner && src->Owner == Owner && dst->Owner == Owner)
                      ? src->BinaryQueueTag : 0u;
            SyncobjSignalPointLocked(dst, a->dst_point, sig ? 0u : f, tag);
        } else if (a->dst_point == 0ULL) {
            dst->BinarySignaled = FALSE;
            dst->BinaryFence = 0u;
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_WAIT: {
        struct drm_syncobj_wait *a = (struct drm_syncobj_wait *)Data;
        __u32 handles[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return SyncobjWaitArray(handles, NULL, a->count_handles, a->timeout_nsec, a->flags, &a->first_signaled, NULL, NULL, 0u, 0u, NULL);
    }
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT: {
        struct drm_syncobj_timeline_wait *a = (struct drm_syncobj_timeline_wait *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
            ProbeForRead((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory(points, (PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return SyncobjWaitArray(handles, points, a->count_handles, a->timeout_nsec, a->flags, &a->first_signaled, NULL, NULL, 0u, 0u, NULL);
    }
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Only idle slabs belong to the cache. Allocate, clear and free outside the lock. */
static UCHAR *SubmitSlabAcquire(SIZE_T Bytes, BOOLEAN *Cacheable)
{
    UCHAR *slab = NULL;
    KIRQL irql;
    *Cacheable = FALSE;
    if (Bytes <= SUBMIT_SLAB_BYTES) {
        KeAcquireSpinLock(&g_SubmitSlabLock, &irql);
        if (g_SubmitSlabCount != 0u) {
            slab = g_SubmitSlabs[--g_SubmitSlabCount];
            g_SubmitSlabs[g_SubmitSlabCount] = NULL;
        }
        KeReleaseSpinLock(&g_SubmitSlabLock, irql);
        if (slab != NULL) {
            RtlZeroMemory(slab, Bytes);
        } else {
            slab = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, SUBMIT_SLAB_BYTES, A740_POOL_TAG);
        }
        if (slab != NULL) {
            *Cacheable = TRUE;
            return slab;
        }
    }
    return (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, Bytes, A740_POOL_TAG);
}

static VOID SubmitSlabRelease(UCHAR *Slab, BOOLEAN Cacheable)
{
    if (Cacheable) {
        KIRQL irql;
        KeAcquireSpinLock(&g_SubmitSlabLock, &irql);
        if (!g_SubmitSlabsStopped && g_SubmitSlabCount < SUBMIT_SLAB_SLOTS) {
            g_SubmitSlabs[g_SubmitSlabCount++] = Slab;
            Slab = NULL;
        }
        KeReleaseSpinLock(&g_SubmitSlabLock, irql);
    }
    if (Slab != NULL) {
        ExFreePoolWithTag(Slab, A740_POOL_TAG);
    }
}

typedef struct _SUBMIT_DEPS {
    ULONG Wait[A740_NR_RINGS];
    ULONG Checked[A740_NR_RINGS];
    ULONG WsiImages;
    BOOLEAN Shared;
    BOOLEAN Pending;
} SUBMIT_DEPS;

static VOID SubmitCheckFence(SUBMIT_DEPS *Deps, ULONG Ring, ULONG Fence)
{
    if (Fence == 0u || Fence == Deps->Checked[Ring] || Fence == Deps->Wait[Ring]) {
        return;
    }
    Deps->Checked[Ring] = Fence;
    if (!HwIsFenceDonePublic(Fence)) {
        Deps->Pending = TRUE;
        if (Deps->Wait[Ring] == 0u || (LONG)(Fence - Deps->Wait[Ring]) > 0) {
            Deps->Wait[Ring] = Fence;
        }
    }
}

/* Turnip lists every resident BO as read/write on every submit. For an
 * explicitly synchronized swapchain that list does not identify the image
 * DWM samples. A dedicated mapping pair is ordered at Present and reacquire.
 * Do not relax implicit synchronization for a third importer or sparse VA. */
static BOOLEAN SubmitWsiPairLocked(A740_BO *Bo, A740_AS *Reader)
{
    if (!Bo->WsiAllocation || !Bo->OnSharedList || Bo->HasVmBind ||
        Bo->UntrackedAccess || Bo->DmaBufPins) return FALSE;
    BOOLEAN producer = FALSE, consumer = FALSE;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        const A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (!v->PtesMapped) return FALSE;
        if (!producer && v->WsiProducer && v->As != Reader) producer = TRUE;
        else if (!consumer && v->As == Reader && !v->WsiProducer) consumer = TRUE;
        else return FALSE;
    }
    return producer && consumer;
}

/* With a verified two-way WSI handoff, reacquire protects the specific
 * image the producer will write. Turnip still lists every other slot.
 * Only omit Ring 0 for the known compositor. Its other queues and any
 * non-WSI storage shared with the same process must still be checked. */
static BOOLEAN SubmitWsiWriterLocked(A740_BO *Bo, A740_AS *Writer)
{
    if (!Bo->WsiAllocation || !Bo->WsiAllocation->WsiRecycled ||
        Bo->WsiAllocation->WsiProducerPid != PsGetCurrentProcessId() ||
        Writer != Bo->PrimaryAs || !Writer) return FALSE;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->WsiCompositor && v->As != Writer)
            return SubmitWsiPairLocked(Bo, v->As);
    }
    return FALSE;
}

static VOID SubmitStampConsumerLocked(A740_BO *Bo, A740_AS *Reader, ULONG Fence, BOOLEAN Wsi)
{
    if (Bo->ConsumerFence && (LONG)(Fence - Bo->ConsumerFence) <= 0) return;
    Bo->ConsumerFence = Fence;
    LONG redirected = InterlockedExchange(&Bo->PresentedDwmSubmitSeq, 0);
    A740_ALLOCATION *al = Bo->WsiAllocation;
    if (!al) return;
    if (!Wsi) {
        al->WsiReadFence = 0u;
        al->WsiRecycled = FALSE;
        return;
    }
    A740_BO_VMA *v = BoFindVmaLocked(Bo, Reader);
    NT_ASSERT(v != NULL);
    v->WsiCompositor = TRUE;
    /* A resident-list stamp between publication and RedirectedFlip
     * cannot establish the lower bound for this image's consumer. */
    if (redirected && InterlockedCompareExchange64(&al->WsiReadySerial, 0, 0))
        al->WsiReadFence = Fence;
}

/* One uninterrupted g_BoLock pass, after any lazy VMA mapping dropped the lock.
 * Rebuild all observations on every retry, including previously idle peers. */
static VOID SubmitCollectDepsLocked(SUBMIT_DEPS *Deps, A740_BO **Bos, ULONG Count,
                                    A740_AS *SubmitAs, ULONG TargetRing, BOOLEAN ExplicitWsi)
{
    A740_AS *seen[8];
    ULONG seenCount = 0u;
    BOOLEAN reader = (BOOLEAN)(ExplicitWsi && TargetRing == 0u);
    BOOLEAN writer = (BOOLEAN)(ExplicitWsi && TargetRing != 0u);
    RtlZeroMemory(Deps, sizeof(*Deps));
    for (ULONG i = 0u; i < Count; i++) {
        A740_BO *bo = Bos[i];
        if (bo->LastRing < A740_NR_RINGS && bo->LastRing != TargetRing) {
            if (reader && SubmitWsiPairLocked(bo, SubmitAs)) continue;
            if (writer && bo->LastRing == 0u && SubmitWsiWriterLocked(bo, SubmitAs)) continue;
            SubmitCheckFence(Deps, bo->LastRing, bo->LastFence);
        }
    }
    Deps->Shared = Deps->Pending;
    /* SET_IOVA and external swapchain BOs may be absent from the submit array. */
    if (SubmitAs == NULL) return;
    for (PLIST_ENTRY se = g_SharedBos.Flink; se != &g_SharedBos; se = se->Flink) {
        A740_BO *bo = CONTAINING_RECORD(se, A740_BO, SharedLink);
        if (BoFindVmaLocked(bo, SubmitAs) == NULL) continue;
        Deps->Shared = TRUE;
        if (reader && SubmitWsiPairLocked(bo, SubmitAs)) {
            Deps->WsiImages++;
            continue;
        }
        BOOLEAN recycled = (BOOLEAN)(writer && SubmitWsiWriterLocked(bo, SubmitAs));
        if (recycled) Deps->WsiImages++;
        for (PLIST_ENTRY ve = bo->Vmas.Flink; ve != &bo->Vmas; ve = ve->Flink) {
            A740_AS *peer = CONTAINING_RECORD(ve, A740_BO_VMA, Link)->As;
            ULONG j = 0u;
            if (peer == NULL || peer == SubmitAs) continue;
            while (j < seenCount && seen[j] != peer) j++;
            if (j < seenCount) continue;
            /* Overflow costs another check, never a skipped dependency. */
            if (!recycled && seenCount < RTL_NUMBER_OF(seen)) seen[seenCount++] = peer;
            for (ULONG r = 0u; r < A740_NR_RINGS; r++) {
                if (r != TargetRing && !(recycled && r == 0u)) {
                    SubmitCheckFence(Deps, r, HwAsLastRingFence(peer, r));
                }
            }
        }
    }
}

static NTSTATUS SubmitWaitInputs(const struct drm_msm_gem_submit_syncobj *Inputs,
                                 ULONG Count, PVOID Owner, ULONG QueueTag, ULONG InheritedFence,
                                 A740_SUBMIT_TIMING *Timing)
{
    __u32 handles[64];
    __u64 points[64];
    for (ULONG i = 0; i < Count; ++i) {
        handles[i] = Inputs[i].handle;
        points[i] = Inputs[i].point;
    }
    NTSTATUS st = SyncobjWaitArray(handles, points, Count, 0x7FFFFFFFFFFFFFF0LL,
        DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL | DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT,
        NULL, Inputs, Owner, QueueTag, InheritedFence, Timing);
    return st == STATUS_TIMEOUT ? STATUS_IO_TIMEOUT : st;
}

/* Fine-grained lock Submit(): copies user arrays outside g_BoLock, pins BO refs & resolves
 * per-process TTBR0 VMAs under g_BoLock, RELEASES g_BoLock BEFORE HwSubmitPrioEx()! */
static VOID SubmitLock(PKMUTEX Lock, ULONGLONG *Elapsed)
{
    ULONGLONG start = Elapsed ? A740Time100ns() : 0;
    KeWaitForSingleObject(Lock, Executive, KernelMode, FALSE, NULL);
    if (Elapsed) *Elapsed += A740Time100ns() - start;
}

static NTSTATUS Submit(struct drm_msm_gem_submit *A, PVOID Owner, A740_SUBMIT_TIMING *Timing)
{
    struct drm_msm_gem_submit_bo *bos = NULL;
    struct drm_msm_gem_submit_cmd *cmds = NULL;
    struct drm_msm_gem_submit_syncobj inSyncs[64];
    struct drm_msm_gem_submit_syncobj outSyncs[64];
    UCHAR *submitSlab = NULL;
    BOOLEAN cacheableSlab = FALSE;
    ULONGLONG ibStack[SUBMIT_STACK_CMDS];
    ULONG dwStack[SUBMIT_STACK_CMDS];
    BOOLEAN ibCtxRestoreStack[SUBMIT_STACK_CMDS];
    struct drm_msm_gem_submit_cmd cmdsStack[SUBMIT_STACK_CMDS];
    struct drm_msm_gem_submit_bo bosStack[SUBMIT_STACK_BOS];
    A740_BO *pinnedBosStack[SUBMIT_STACK_BOS];
    ULONGLONG boIovasStack[SUBMIT_STACK_BOS];
    A740_BO **pinnedBos = NULL;
    ULONGLONG *boIovas = NULL;
    ULONGLONG *ib = NULL;
    ULONG *dw = NULL, i, n_ib = 0, pinnedCount = 0, fence = 0;
    BOOLEAN *ibCtxRestore = NULL;
    BOOLEAN pinsDropped = FALSE;
    NTSTATUS st = STATUS_SUCCESS;
    struct drm_msm_gem_submit snapshot = *A;
    __u64 boBytes = 0, cmdBytes = 0;
    int validation;
    A740_DEVICE *dev = (A740_DEVICE *)Owner;
    A740_AS *submitAs = OwnerAsEnsure(Owner);
    ULONG submitPrio = 2u;
    ULONG inheritedFence = 0u, inheritedTag = 0u;
    BOOLEAN queuesWork = FALSE;

    validation = MsmValidateSubmit(&snapshot, MM_USER_PROBE_ADDRESS, &boBytes, &cmdBytes);
    if (validation != 0) {
        LogPrint("msm: GEM_SUBMIT validate=%d flags=%x q=%u bos=%u cmds=%u in=%u out=%u\n",
                 validation, snapshot.flags, snapshot.queueid, snapshot.nr_bos, snapshot.nr_cmds,
                 snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs);
        return validation == -38 ? STATUS_NOT_SUPPORTED :
               validation == -14 ? STATUS_ACCESS_VIOLATION : STATUS_INVALID_PARAMETER;
    }

    if (snapshot.nr_in_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.in_syncobjs,
                         (SIZE_T)snapshot.nr_in_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
                RtlCopyMemory(&inSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.in_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(inSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_out_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.out_syncobjs,
                         (SIZE_T)snapshot.nr_out_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                RtlCopyMemory(&outSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.out_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(outSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }

    SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
    if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
        g_SubmitQueues[snapshot.queueid].Active) {
        A740_SUBMITQUEUE *queue = &g_SubmitQueues[snapshot.queueid];
        submitPrio = queue->Prio;
        if (!snapshot.nr_cmds) {
            inheritedFence = queue->LastFence;
            if (Owner && queue->Owner == Owner) inheritedTag = queue->LastQueueTag;
        }
    } else if (dev != NULL && dev->Process != NULL && (dev->Process->Flags & 0x1u) != 0u) {
        submitPrio = 0u; /* Compositor / system high-priority ring 0 */
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    ULONG queueTag = HwQueueTag(submitPrio);
    ULONG targetRing = queueTag & 3u;
    BOOLEAN compositor = (BOOLEAN)(targetRing == 0u && OwnerIsCritical(Owner));
    BOOLEAN explicitWsi = (BOOLEAN)((compositor || targetRing != 0u) &&
                                    (snapshot.flags & MSM_SUBMIT_NO_IMPLICIT));
    /* Escape work precedes any WDDM marker or flip. Release the engine
     * worker as soon as the compositor has real work to submit. */
    if (compositor && snapshot.nr_cmds) EngInterruptTelemetry();

    /* Syncobj-only submit (nr_cmds == 0, e.g. Vulkan empty vkQueueSubmit / DXVK Present timeline signal):
     * MUST inherit the queue's last submitted hardware fence (exact Vulkan FIFO queue ordering!),
     * NEVER signal with Fence=0u while earlier submits on the same queue are still mid-execution! */
    if (snapshot.nr_cmds == 0u) {
        ULONG qFence = inheritedFence;
        if (Timing) Timing->QueueTag = queueTag;
        ULONG tag = MsmInheritedTag(Owner != NULL, qFence, inheritedTag, queueTag,
                                    HwRingLastSubmittedFence(targetRing));
        if (snapshot.nr_in_syncobjs) {
            ULONGLONG start = Timing ? A740Time100ns() : 0;
            st = SubmitWaitInputs(inSyncs, snapshot.nr_in_syncobjs, Owner, tag, qFence, Timing);
            if (Timing) Timing->Inputs = A740Time100ns() - start;
            if (st != STATUS_SUCCESS) return st;
            /* A submit may have advanced this queue while waiting for a
             * previously missing input. Never regress the inherited fence. */
            SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
            if (snapshot.queueid && snapshot.queueid <= A740_MAX_SUBMITQUEUES) {
                A740_SUBMITQUEUE *q = &g_SubmitQueues[snapshot.queueid];
                if (q->Active && q->Owner == Owner && q->LastFence &&
                    (!qFence || (LONG)(q->LastFence - qFence) > 0) &&
                    (!tag || q->LastQueueTag == tag)) {
                    qFence = q->LastFence;
                    tag = MsmInheritedTag(Owner != NULL, qFence, q->LastQueueTag,
                                          queueTag, HwRingLastSubmittedFence(targetRing));
                }
            }
            KeReleaseMutex(&g_BoLock, FALSE);
        }
        if (tag && tag != HwQueueTag(submitPrio)) return STATUS_DEVICE_HARDWARE_ERROR;
        if (!qFence && Owner && submitAs) qFence = HwAsLastFence(submitAs);
        if (qFence != 0u && HwIsFenceDonePublic(qFence)) {
            qFence = 0u;
        }
        if (snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
            KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                ULONG h = outSyncs[i].handle;
                if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                    SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, qFence,
                                             g_SyncObjs[h].Owner == Owner ? tag : 0u);
                }
            }
            KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
            KeReleaseMutex(&g_SyncLock, FALSE);
        }
        A->fence = (qFence != 0u) ? qFence : HwCompletedFence();
        A->fence_fd = -1;
        return STATUS_SUCCESS;
    }

    if (snapshot.nr_cmds <= SUBMIT_STACK_CMDS && snapshot.nr_bos <= SUBMIT_STACK_BOS) {
        ib = ibStack;
        dw = dwStack;
        ibCtxRestore = ibCtxRestoreStack;
        cmds = cmdsStack;
        bos = bosStack;
        pinnedBos = pinnedBosStack;
        boIovas = boIovasStack;
    } else {
        SIZE_T szIb = sizeof(*ib) * snapshot.nr_cmds;
        SIZE_T szBoIovas = sizeof(*boIovas) * snapshot.nr_bos;
        SIZE_T szPinned = sizeof(*pinnedBos) * snapshot.nr_bos;
        SIZE_T szBos = ((SIZE_T)boBytes + 7u) & ~(SIZE_T)7u;
        SIZE_T szCmds = ((SIZE_T)cmdBytes + 7u) & ~(SIZE_T)7u;
        SIZE_T szDw = (sizeof(*dw) * snapshot.nr_cmds + 7u) & ~(SIZE_T)7u;
        SIZE_T szCtx = (sizeof(*ibCtxRestore) * snapshot.nr_cmds + 7u) & ~(SIZE_T)7u;
        SIZE_T totalSlab = szIb + szBoIovas + szPinned + szBos + szCmds + szDw + szCtx;
        if (totalSlab == 0 || totalSlab > (16ULL * 1024ULL * 1024ULL)) {
            st = STATUS_INVALID_PARAMETER;
            goto out;
        }
        submitSlab = SubmitSlabAcquire(totalSlab, &cacheableSlab);
        if (submitSlab == NULL) {
            st = STATUS_NO_MEMORY;
            goto out;
        }
        SIZE_T off = 0;
        ib = (ULONGLONG *)(submitSlab + off);                      off += szIb;
        boIovas = (ULONGLONG *)(submitSlab + off);                 off += szBoIovas;
        pinnedBos = (A740_BO **)(submitSlab + off);                off += szPinned;
        bos = (struct drm_msm_gem_submit_bo *)(submitSlab + off);  off += szBos;
        cmds = (struct drm_msm_gem_submit_cmd *)(submitSlab + off); off += szCmds;
        dw = (ULONG *)(submitSlab + off);                          off += szDw;
        ibCtxRestore = (BOOLEAN *)(submitSlab + off);
    }

    __try {
        ProbeForRead((PVOID)(ULONG_PTR)snapshot.bos, (SIZE_T)boBytes, 4);
        RtlCopyMemory(bos, (PVOID)(ULONG_PTR)snapshot.bos, (SIZE_T)boBytes);
        ProbeForRead((PVOID)(ULONG_PTR)snapshot.cmds, (SIZE_T)cmdBytes, 4);
        RtlCopyMemory(cmds, (PVOID)(ULONG_PTR)snapshot.cmds, (SIZE_T)cmdBytes);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        st = STATUS_ACCESS_VIOLATION;
        goto out;
    }

    if (snapshot.nr_in_syncobjs) {
        /* IB_TARGET-only submissions inherit a fence without queuing work.
         * They cannot order input payloads by executing on this FIFO. */
        for (i = 0; i < snapshot.nr_cmds; ++i) {
            if (cmds[i].type == MSM_SUBMIT_CMD_BUF) queuesWork = TRUE;
        }
        ULONGLONG start = Timing ? A740Time100ns() : 0;
        st = SubmitWaitInputs(inSyncs, snapshot.nr_in_syncobjs, Owner, queuesWork ? queueTag : 0u, 0u, Timing);
        if (Timing) Timing->Inputs = A740Time100ns() - start;
        if (st != STATUS_SUCCESS) goto out;
    }
    HwAsAddRef(submitAs);

    /* Phase 1 (under g_BoLock): validate handles, restore any evicted BOs, pin refs, resolve VMAs */
    SUBMIT_DEPS deps = { 0 };
    ULONGLONG submitNow = A740Time100ns();
    SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
    for (i = 0; i < snapshot.nr_bos; i++) {
        if (MsmValidateSubmitBo(&bos[i]) != 0) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        A740_BO *bo = BoGet(bos[i].handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
            break;
        }
        if (bo->VidMmBacked) {
            if (bo->VidMmPaging || !bo->VidMmResident || bo->Mdl == NULL) {
                if (++bo->VidMmMisses <= 3u || !(bo->VidMmMisses % 64u)) {
                    ULONG vmas = 0;
                    for (PLIST_ENTRY e = bo->Vmas.Flink; e != &bo->Vmas; e = e->Flink) vmas++;
                    LogPrint("msm: vidmm miss pid=%u asid=%u owner=%u h=%u bo=%u/%u refs=%ld vmas=%u flags=%x resident=%u mdl=%u retry=%u q=%u KB=%llu paging=%u backing=%u\n",
                             (ULONG)(ULONG_PTR)PsGetCurrentProcessId(), (ULONG)HwAsId(submitAs),
                             (ULONG)bo->OwnerAsid, bo->Handle, i, snapshot.nr_bos, bo->Refs, vmas,
                             bo->Flags, (ULONG)bo->VidMmResident, (ULONG)(bo->Mdl != NULL),
                             bo->VidMmMisses, snapshot.queueid, (ULONGLONG)bo->Size / 1024ULL,
                             (ULONG)bo->VidMmPaging, (ULONG)(bo->VidMmBackingAlloc != NULL));
                }
                st = STATUS_RETRY; /* -EAGAIN: UMD must call D3DKMTMakeResident and retry Submit */
                break;
            }
        } else if (bo->Mdl == NULL || bo->Evicted || bo->EvictBusy) {
            st = BoEnsureResidentLocked(bo);
            if (!NT_SUCCESS(st)) {
                break;
            }
        }
        if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
            st = STATUS_NO_MEMORY;
            break;
        }
        bo->LastUsed100ns = submitNow;
        bo->Refs++;
        BoPinLocked(bo);
        pinnedBos[pinnedCount++] = bo;
        st = BoEnsureVmaLocked(bo, submitAs, &boIovas[i]);
        if (!NT_SUCCESS(st)) {
            break;
        }
        BoTrackAsid(bo, HwAsId(submitAs));
    }
    if (NT_SUCCESS(st)) {
        SubmitCollectDepsLocked(&deps, pinnedBos, pinnedCount, submitAs, targetRing, explicitWsi);
        for (i = 0; i < snapshot.nr_cmds; i++) {
            if (cmds[i].submit_idx >= snapshot.nr_bos) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
            A740_BO *bo = pinnedBos[cmds[i].submit_idx];
            ULONGLONG iova = boIovas[cmds[i].submit_idx];
            validation = MsmValidateSubmitCmd(&cmds[i], snapshot.nr_bos, bo->Size, iova);
            if (validation != 0) {
                LogPrint("msm: GEM_SUBMIT cmd[%u] invalid val=%d type=%u relocs=%u sz=%u off=%u boSz=%llu\n",
                         i, validation, cmds[i].type, cmds[i].nr_relocs, cmds[i].size,
                         cmds[i].submit_offset, (ULONGLONG)bo->Size);
                st = validation == -38 ? STATUS_NOT_SUPPORTED : STATUS_INVALID_PARAMETER;
                break;
            }
            if (cmds[i].type == MSM_SUBMIT_CMD_IB_TARGET_BUF) {
                continue;
            }
            /* NEVER skip MSM_SUBMIT_CMD_CTX_RESTORE_BUF here under g_BoLock!
             * HwSubmitPrioEx() decides strictly under g_HwLock against g_RingCtxSeqno[ring]
             * so concurrent submits or HwRecover() can never omit CTX_RESTORE_BUF after
             * CP_RESET_CONTEXT_STATE(ALL). */
            if (cmds[i].type == MSM_SUBMIT_CMD_BUF) queuesWork = TRUE;
            ib[n_ib] = iova + cmds[i].submit_offset;
            dw[n_ib] = cmds[i].size / 4;
            ibCtxRestore[n_ib] = (cmds[i].type == MSM_SUBMIT_CMD_CTX_RESTORE_BUF) ? TRUE : FALSE;
            n_ib++;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (!NT_SUCCESS(st)) {
        goto unpin;
    }

    if (n_ib == 0) {
        ULONG qFence = 0u;
        SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
            g_SubmitQueues[snapshot.queueid].Active) {
            qFence = g_SubmitQueues[snapshot.queueid].LastFence;
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (qFence == 0u && submitAs != NULL) {
            qFence = HwAsLastFence(submitAs);
        }
        if (qFence != 0u && HwIsFenceDonePublic(qFence)) {
            qFence = 0u;
        }
        fence = qFence;
        A->fence = (qFence != 0u) ? qFence : HwCompletedFence();
        A->fence_fd = -1;
        st = STATUS_SUCCESS;
        goto signal_out;
    }

    /* Phase 2 (OUTSIDE g_BoLock!): recover if wedged, submit to ring with real CP_SMMU_TABLE_UPDATE! */
    if (HwWedged()) {
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES) {
            InterlockedIncrement((volatile LONG *)&g_SubmitQueues[snapshot.queueid].Faults);
        }
        if (snapshot.nr_in_syncobjs || !HwRecover()) {
            st = STATUS_DEVICE_HARDWARE_ERROR;
            goto unpin;
        }
        queueTag = HwQueueTag(submitPrio);
        targetRing = queueTag & 3u;
        compositor = (BOOLEAN)(targetRing == 0u && OwnerIsCritical(Owner));
        explicitWsi = (BOOLEAN)((compositor || targetRing != 0u) &&
                                (snapshot.flags & MSM_SUBMIT_NO_IMPLICIT));
        SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
        SubmitCollectDepsLocked(&deps, pinnedBos, pinnedCount, submitAs, targetRing, explicitWsi);
        g_LastSubmitOwner = NULL;
        KeReleaseMutex(&g_BoLock, FALSE);
    }

    if (Timing) Timing->QueueTag = queueTag;

    /* No fence or space wait may hold either submit lock. Rebuild the
     * shared dependencies under serialization before every enqueue attempt. */
    A740_RING_WAIT space = {0};
    ULONG retries = 0;
    for (;;) {
        BOOLEAN shared = deps.Shared;
        if (shared) {
            for (ULONG r = 0u; r < A740_NR_RINGS; r++) {
                if (!deps.Wait[r]) continue;
                ULONGLONG start = Timing ? A740Time100ns() : 0;
                if (!HwWaitFenceEx(deps.Wait[r], A740_CROSS_RING_SYNC_TIMEOUT_MS, FALSE)) {
                    st = (HwWedged() || !HwReady()) ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
                    goto unpin;
                }
                if (Timing) {
                    Timing->PeerMask |= 1u << r;
                    Timing->Peer += A740Time100ns() - start;
                }
            }
            SubmitLock(&g_CrossRingSubmitLock, Timing ? &Timing->CrossLock : NULL);
            SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
            SubmitCollectDepsLocked(&deps, pinnedBos, pinnedCount, submitAs, targetRing, explicitWsi);
            KeReleaseMutex(&g_BoLock, FALSE);
            if (deps.Pending) {
                KeReleaseMutex(&g_CrossRingSubmitLock, FALSE);
                if (++retries < 8u) continue;
                st = (HwWedged() || !HwReady()) ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_DEVICE_BUSY;
                goto unpin;
            }
        }
        if (Timing) Timing->WsiImages = deps.WsiImages;
        ULONGLONG start = Timing ? A740Time100ns() : 0;
        st = HwSubmitPrioEx(submitPrio, submitAs, ib, dw, ibCtxRestore, n_ib, &fence, queueTag, &space, Timing);
        if (shared) KeReleaseMutex(&g_CrossRingSubmitLock, FALSE);
        if (Timing) Timing->Hw += A740Time100ns() - start;
        if (st != STATUS_RETRY) break;
        if (Timing) start = A740Time100ns();
        MsmSleepUs(1000u);
        if (Timing) Timing->Space += A740Time100ns() - start;
        SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
        SubmitCollectDepsLocked(&deps, pinnedBos, pinnedCount, submitAs, targetRing, explicitWsi);
        KeReleaseMutex(&g_BoLock, FALSE);
    }

    if (snapshot.nr_in_syncobjs > 0u || snapshot.nr_out_syncobjs > 0u ||
        (snapshot.flags & MSM_SUBMIT_NO_IMPLICIT) != 0u) {
        static ULONG s_TuSubmitLogs = 0;
        ULONG idx = InterlockedIncrement((volatile LONG *)&s_TuSubmitLogs);
        if (idx <= 8u || st != STATUS_SUCCESS) {
            LogPrint("msm: turnip SUBMIT #%u q=%u prio=%u asid=%u bos=%u cmds=%u(ib=%u) in=%u out=%u ib0=0x%llx dw0=%u fence=%u -> %08x\n",
                     idx, snapshot.queueid, submitPrio, (ULONG)HwAsId(submitAs),
                     snapshot.nr_bos, snapshot.nr_cmds, n_ib,
                     snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs,
                     n_ib > 0 ? ib[0] : 0ULL, n_ib > 0 ? dw[0] : 0u, fence, st);
            if (st != STATUS_SUCCESS) {
                LogFlush();
            }
        }
    }

    /* Stamp LastFence monotonically AND release SubmitPins + non-final Refs in a single
     * g_BoLock acquisition BEFORE signaling out_syncobjs (cuts per-submit g_BoLock roundtrips
     * from 3 -> 2 while deferring any Refs==1->0 BoFreeLocked() until after out_syncobjs). */
    if (st == STATUS_SUCCESS && n_ib > 0) {
        ULONG deferredCount = 0u;
        SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
        /* A reset can overtake the completion between the hardware
         * enqueue and this lock. Do not publish an old FIFO into a new one. */
        if (queueTag != HwQueueTag(submitPrio)) {
            KeReleaseMutex(&g_BoLock, FALSE);
            st = STATUS_DEVICE_HARDWARE_ERROR;
            goto unpin;
        }
        /* Hardware submission and BO stamping use different locks. A delayed
         * submitter must not roll the published compositor fence backwards. */
        ULONG prevDwm = (ULONG)g_DwmLastRing0Fence;
        if (compositor && (!prevDwm || (LONG)(fence - prevDwm) > 0)) {
            InterlockedExchange(&g_DwmLastRing0Fence, (LONG)fence);
            if (!InterlockedIncrement(&g_DwmSubmitSeq)) InterlockedIncrement(&g_DwmSubmitSeq);
            InterlockedExchange64(&g_DwmLastSubmitQpc, KeQueryPerformanceCounter(NULL).QuadPart);
        }
        g_LastSubmitOwner = Owner;
        if (dev != NULL) {
            dev->CtxRestoreDone = TRUE;
        }
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
            g_SubmitQueues[snapshot.queueid].Active) {
            ULONG prevQf = g_SubmitQueues[snapshot.queueid].LastFence;
            if (prevQf == 0u || (LONG)(fence - prevQf) > 0) {
                g_SubmitQueues[snapshot.queueid].LastFence = fence;
                g_SubmitQueues[snapshot.queueid].LastQueueTag =
                    queuesWork && g_SubmitQueues[snapshot.queueid].Owner == Owner ? queueTag : 0u;
            }
        }
        for (i = 0; i < pinnedCount; i++) {
            A740_BO *bo = pinnedBos[i];
            if (bo->LastFence == 0u || (LONG)(fence - bo->LastFence) > 0) {
                bo->LastFence = fence;
                bo->LastRing = targetRing;
            }
            /* A read by DWM is a consumer, not a newer producer. Pins cover
             * the interval from validation until both stamps are published. */
            BOOLEAN wsiRead = (BOOLEAN)(compositor && explicitWsi && SubmitWsiPairLocked(bo, submitAs));
            if (compositor) SubmitStampConsumerLocked(bo, submitAs, fence, wsiRead);
            ULONG write = (ULONG)bo->LastWriteFence;
            if (!wsiRead && (bos[i].flags & MSM_SUBMIT_BO_WRITE) &&
                (!write || (LONG)(fence - write) > 0)) {
                InterlockedExchange(&bo->LastWriteFence, (LONG)fence);
            }
            BoUnpinLocked(bo);
            if (bo->Refs > 1) {
                bo->Refs--;
            } else {
                pinnedBos[deferredCount++] = bo;
            }
        }
        pinnedCount = deferredCount;
        pinsDropped = TRUE;
        A->fence = fence;
        A->fence_fd = -1;
        KeReleaseMutex(&g_BoLock, FALSE);
    }

signal_out:
    if (st == STATUS_SUCCESS && snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
            ULONG h = outSyncs[i].handle;
            if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                ULONG tag = (queuesWork && Owner && g_SyncObjs[h].Owner == Owner) ? queueTag : 0u;
                SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, fence, tag);
            }
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
    }

unpin:
    /* Phase 3 (skipped on normal fast path when pinnedCount == 0): drop remaining pins/refs */
    if (pinnedCount > 0u) {
        SubmitLock(&g_BoLock, Timing ? &Timing->BoLock : NULL);
        for (i = 0; i < pinnedCount; i++) {
            if (!pinsDropped) BoUnpinLocked(pinnedBos[i]);
            if (--pinnedBos[i]->Refs == 0) {
                BoFreeLocked(pinnedBos[i], FALSE);
            }
        }
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    HwAsRelease(submitAs);

out:
    if (submitSlab != NULL) {
        SubmitSlabRelease(submitSlab, cacheableSlab);
    }
    if (!NT_SUCCESS(st)) {
        LogPrint("msm: GEM_SUBMIT failed %08x (cmds %u)\n", st, snapshot.nr_cmds);
    }
    return st;
}

static NTSTATUS VmBind(struct drm_msm_vm_bind *A, PVOID Owner)
{
    struct drm_msm_vm_bind snapshot = *A;
    struct drm_msm_vm_bind_op *ops = NULL;
    struct drm_msm_gem_submit_syncobj inSyncs[64];
    struct drm_msm_gem_submit_syncobj outSyncs[64];
    __u64 opBytes = 0;
    int validation;
    NTSTATUS st = STATUS_SUCCESS;
    A740_AS *targetAs = OwnerAsEnsure(Owner);
    ULONG i;

    validation = MsmValidateVmBind(&snapshot, MM_USER_PROBE_ADDRESS, &opBytes);
    if (validation != 0) {
        LogPrint("msm: VM_BIND validate=%d ops=%u in=%u out=%u\n",
                 validation, snapshot.nr_ops, snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs);
        return validation == -14 ? STATUS_ACCESS_VIOLATION : STATUS_INVALID_PARAMETER;
    }
    if (targetAs == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    if (snapshot.nr_in_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.in_syncobjs,
                         (SIZE_T)snapshot.nr_in_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
                RtlCopyMemory(&inSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.in_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(inSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_out_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.out_syncobjs,
                         (SIZE_T)snapshot.nr_out_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                RtlCopyMemory(&outSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.out_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(outSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_ops > 0u) {
        ops = (struct drm_msm_vm_bind_op *)ExAllocatePool2(POOL_FLAG_NON_PAGED, (SIZE_T)opBytes, A740_POOL_TAG);
        if (ops == NULL) {
            return STATUS_NO_MEMORY;
        }
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.ops, (SIZE_T)opBytes, 4);
            RtlCopyMemory(ops, (PVOID)(ULONG_PTR)snapshot.ops, (SIZE_T)opBytes);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            ExFreePoolWithTag(ops, A740_POOL_TAG);
            return STATUS_ACCESS_VIOLATION;
        }
    }

    /* Wait on all IN syncobjs before mutating SMMU page tables */
    if (snapshot.nr_in_syncobjs > 0u && g_SyncObjs != NULL) {
        __u32 hIn[64];
        __u64 pIn[64];
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            hIn[i] = inSyncs[i].handle;
            pIn[i] = inSyncs[i].point;
        }
        st = SyncobjWaitArray(hIn, pIn, snapshot.nr_in_syncobjs, 0x7FFFFFFFFFFFFFF0LL,
                              DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL | DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT, NULL, NULL, NULL, 0u, 0u, NULL);
        if (st != STATUS_SUCCESS) {
            if (ops != NULL) ExFreePoolWithTag(ops, A740_POOL_TAG);
            return (st == STATUS_TIMEOUT) ? STATUS_IO_TIMEOUT : st;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            if ((inSyncs[i].flags & MSM_SUBMIT_SYNCOBJ_RESET) != 0u && inSyncs[i].point == 0ULL) {
                ULONG h = inSyncs[i].handle;
                if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                    g_SyncObjs[h].BinarySignaled = FALSE;
                    g_SyncObjs[h].BinaryFence = 0u;
                }
            }
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }

    HwAsAddRef(targetAs);
    ULONGLONG vaEnd = HwUserVaEnd();
    BOOLEAN needTlbFlush = FALSE;
    BOOLEAN waitedAsFence = FALSE;

    VmBindLockAcquire();
    for (i = 0u; i < snapshot.nr_ops; i++) {
        const struct drm_msm_vm_bind_op *op = &ops[i];
        if (op->range == 0ULL || (op->iova & (PAGE_SIZE - 1u)) != 0ULL ||
            (op->range & (PAGE_SIZE - 1u)) != 0ULL ||
            op->iova < A740_VA_USER_START || op->iova > vaEnd ||
            op->range > vaEnd - op->iova || op->range > (ULONGLONG)((SIZE_T)~0ULL)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!waitedAsFence &&
            (op->op == MSM_VM_BIND_OP_RELEASE || op->op == MSM_VM_BIND_OP_UNMAP)) {
            MSM_BO_FENCES set = { 0 };
            BoGatherAsFences(&set, targetAs);
            st = BoWaitFences(&set, MsmPendingFence(&set, BoFenceDone),
                              A740Time100ns() + MSM_BO_IDLE_TICKS, TRUE);
            if (!NT_SUCCESS(st)) break;
            waitedAsFence = TRUE;
        }
        switch (op->op) {
        case MSM_VM_BIND_OP_RESERVE:
            if (!HwAsVaReserve(targetAs, op->iova, (SIZE_T)op->range)) {
                st = STATUS_NO_MEMORY;
                break;
            }
            if ((op->flags & MSM_VM_BIND_FLAG_MAP_NULL) != 0u) {
                st = HwAsMapNullNoFlush(targetAs, op->iova, (SIZE_T)op->range, &needTlbFlush);
                if (!NT_SUCCESS(st)) {
                    HwAsVaFree(targetAs, op->iova, (SIZE_T)op->range);
                } else {
                    LIST_ENTRY detached;
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    st = VmBindTrimRangeLocked(targetAs, op->iova, (SIZE_T)op->range, &detached);
                    KeReleaseMutex(&g_BoLock, FALSE);
                    VmBindFreeDetached(&detached, FALSE);
                }
            }
            break;
        case MSM_VM_BIND_OP_RELEASE: {
            LIST_ENTRY detached;
            if (HwAsUnmapNoFlush(targetAs, op->iova, (SIZE_T)op->range)) {
                needTlbFlush = TRUE;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            st = VmBindTrimRangeLocked(targetAs, op->iova, (SIZE_T)op->range, &detached);
            KeReleaseMutex(&g_BoLock, FALSE);
            VmBindFreeDetached(&detached, FALSE);
            HwAsVaFree(targetAs, op->iova, (SIZE_T)op->range);
            break;
        }
        case MSM_VM_BIND_OP_MAP: {
            A740_BO *bo = NULL;
            A740_BO_VMBIND *newVb = NULL;
            PMDL mdl = NULL;
            BOOLEAN ro = FALSE, coherent = TRUE;
            LIST_ENTRY detached;
            InitializeListHead(&detached);
            if ((op->obj_offset & (PAGE_SIZE - 1u)) != 0ULL) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
            newVb = (A740_BO_VMBIND *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*newVb), A740_POOL_TAG);
            if (newVb == NULL) {
                st = STATUS_NO_MEMORY;
                break;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            bo = BoGet(op->handle);
            if (bo == NULL) {
                st = STATUS_INVALID_HANDLE;
            } else if (bo->VidMmPaging) {
                st = STATUS_RETRY;
            } else if (bo->VidMmBacked) {
                if (!bo->VidMmResident || bo->Mdl == NULL) {
                    st = STATUS_RETRY;
                } else {
                    st = STATUS_SUCCESS;
                }
            } else {
                st = BoEnsureResidentLocked(bo);
            }
            if (!NT_SUCCESS(st)) {
                /* st already set */
            } else if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
                st = STATUS_NO_MEMORY;
            } else if (op->obj_offset > (ULONGLONG)bo->Size || op->range > (ULONGLONG)bo->Size - op->obj_offset) {
                st = STATUS_INVALID_PARAMETER;
            } else {
                BoRemoveFromPurgeLruLocked(bo);
                bo->Madv = MSM_MADV_WILLNEED;
                BoClearWsiLocked(bo);
                bo->HasVmBind = TRUE;
                bo->LastUsed100ns = A740Time100ns();
                BoPinLocked(bo);
                bo->Refs++;
                mdl = bo->Mdl;
                ro = ((bo->Flags & MSM_BO_GPU_READONLY) != 0u) || ((op->flags & MSM_VM_BIND_FLAG_READONLY) != 0u);
                coherent = !BoIsWc(bo);
            }
            KeReleaseMutex(&g_BoLock, FALSE);
            if (!NT_SUCCESS(st)) {
                ExFreePoolWithTag(newVb, A740_POOL_TAG);
                break;
            }
            st = HwAsMapMdlSubrangeNoFlush(targetAs, op->iova, mdl, (SIZE_T)op->obj_offset,
                                           (SIZE_T)op->range, ro, coherent, &needTlbFlush);
            if (NT_SUCCESS(st)) {
                /* VM_BIND aliases can be written without a submit BO entry. */
                if (!ro) InterlockedExchange(&bo->UntrackedAccess, 1);
                BoTrackAsid(bo, HwAsId(targetAs));
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(st)) {
                NTSTATUS trimSt = VmBindTrimRangeLocked(targetAs, op->iova, (SIZE_T)op->range, &detached);
                if (NT_SUCCESS(trimSt)) {
                    HwAsAddRef(targetAs);
                    newVb->As = targetAs;
                    newVb->Iova = op->iova;
                    newVb->ObjOffset = (SIZE_T)op->obj_offset;
                    newVb->Range = (SIZE_T)op->range;
                    newVb->ReadOnly = ro;
                    newVb->PtesMapped = TRUE;
                    InsertTailList(&bo->VmBinds, &newVb->Link);
                    InsertTailList(&g_VmBinds, &newVb->GlobalLink);
                    newVb = NULL;
                } else {
                    st = trimSt;
                }
            }
            if (!NT_SUCCESS(st) && newVb != NULL) {
                /* Roll back any PTEs written if tracking allocation failed (e.g. middle-split OOM). */
                KeReleaseMutex(&g_BoLock, FALSE);
                if (HwAsUnmapNoFlush(targetAs, op->iova, (SIZE_T)op->range)) {
                    needTlbFlush = TRUE;
                }
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            }
            BoUnpinLocked(bo);
            if (--bo->Refs == 0) {
                BoFreeLocked(bo, FALSE);
            }
            KeReleaseMutex(&g_BoLock, FALSE);
            if (newVb != NULL) {
                ExFreePoolWithTag(newVb, A740_POOL_TAG);
            }
            VmBindFreeDetached(&detached, FALSE);
            break;
        }
        case MSM_VM_BIND_OP_MAP_NULL:
            st = HwAsMapNullNoFlush(targetAs, op->iova, (SIZE_T)op->range, &needTlbFlush);
            if (NT_SUCCESS(st)) {
                LIST_ENTRY detached;
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                st = VmBindTrimRangeLocked(targetAs, op->iova, (SIZE_T)op->range, &detached);
                KeReleaseMutex(&g_BoLock, FALSE);
                VmBindFreeDetached(&detached, FALSE);
            }
            break;
        case MSM_VM_BIND_OP_UNMAP: {
            LIST_ENTRY detached;
            if (HwAsUnmapNoFlush(targetAs, op->iova, (SIZE_T)op->range)) {
                needTlbFlush = TRUE;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            st = VmBindTrimRangeLocked(targetAs, op->iova, (SIZE_T)op->range, &detached);
            KeReleaseMutex(&g_BoLock, FALSE);
            VmBindFreeDetached(&detached, FALSE);
            break;
        }
        default:
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!NT_SUCCESS(st)) {
            LogPrint("msm: VM_BIND op[%u] kind=%u h=%u iova=0x%llx range=0x%llx off=0x%llx failed %08x\n",
                     i, op->op, op->handle, op->iova, op->range, op->obj_offset, st);
            break;
        }
    }

    /* Defer SMMU CB0 TLBIASID to once at the end of the VM_BIND op batch */
    if (needTlbFlush) {
        HwAsFlushTlb(targetAs);
    }
    VmBindLockRelease();

    HwAsRelease(targetAs);
    if (ops != NULL) {
        ExFreePoolWithTag(ops, A740_POOL_TAG);
    }

    if (NT_SUCCESS(st) && snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
            ULONG h = outSyncs[i].handle;
            if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, 0u, 0u);
            }
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    return st;
}

static NTSTATUS GetParam(struct drm_msm_param *A)
{
    switch (A->param) {
    case MSM_PARAM_GPU_ID:           A->value = A740_GPU_ID; break;
    case MSM_PARAM_GMEM_SIZE:        A->value = A740_GMEM_SIZE; break;
    case MSM_PARAM_CHIP_ID:          A->value = A740_CHIP_ID; break;
    case MSM_PARAM_MAX_FREQ:         A->value = A740_MAX_FREQ_HZ; break;
    case MSM_PARAM_TIMESTAMP:        A->value = HwTimestamp(); break;
    case MSM_PARAM_GMEM_BASE:        A->value = A740_GMEM_BASE; break;
    case MSM_PARAM_PRIORITIES:       A->value = A740_NR_RINGS; break;
    case MSM_PARAM_PP_PGTABLE:       A->value = HwSplitPagetables() ? 1ULL : 0ULL; break;
    case MSM_PARAM_FAULTS:           A->value = HwFaultCount(); break;
    case MSM_PARAM_SUSPENDS:         A->value = HwSuspendCount(); break;
    case MSM_PARAM_VA_START:         A->value = A740_VA_USER_START; break;
    case MSM_PARAM_VA_SIZE:          A->value = HwUserVaEnd() - A740_VA_USER_START; break;
    case MSM_PARAM_HIGHEST_BANK_BIT: A->value = A740_HBB; break;
    case MSM_PARAM_RAYTRACING:       A->value = 1ULL; break;
    case MSM_PARAM_UBWC_SWIZZLE:     A->value = 0x6ULL; break;
    case MSM_PARAM_MACROTILE_MODE:   A->value = 1ULL; break;
    case MSM_PARAM_UCHE_TRAP_BASE:   A->value = A740_UCHE_TRAP; break;
    case MSM_PARAM_VM_BIND:          A->value = HwPrrSupported() ? (HwPrrHwActive() ? 2ULL : 1ULL) : 0ULL; break;
    default:
        return STATUS_NOT_SUPPORTED;
    }
    return STATUS_SUCCESS;
}

static ULONG ComputeWaitMs(const struct drm_msm_timespec *Ts)
{
    LARGE_INTEGER freq, now;
    LONGLONG nowSec, nowNsec, dSec, dNs;

    if (Ts->tv_sec == 0 && Ts->tv_nsec == 0) {
        return 5000u;
    }
    if (Ts->tv_sec < 0) {
        return 0u;
    }
    freq.QuadPart = 0;
    now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return 5000u;
    }
    nowSec = now.QuadPart / freq.QuadPart;
    nowNsec = ((now.QuadPart % freq.QuadPart) * 1000000000LL) / freq.QuadPart;
    dSec = Ts->tv_sec - nowSec;
    if (dSec > 10LL) {
        return 5000u;
    }
    if (dSec < -10LL) {
        return 0u;
    }
    dNs = dSec * 1000000000LL + (Ts->tv_nsec - nowNsec);
    if (dNs <= 0) {
        return 0u;
    }
    {
        ULONGLONG ms = (ULONGLONG)(dNs + 999999LL) / 1000000ULL;
        return (ULONG)(ms > 5000ULL ? 5000ULL : ms);
    }
}

static int NtStatusToErrno(NTSTATUS St)
{
    switch (St) {
    case STATUS_SUCCESS:               return 0;
    case STATUS_INVALID_HANDLE:        return -2;
    case STATUS_NOT_FOUND:             return -2;
    case STATUS_NO_MEMORY:             return -12;
    case STATUS_ACCESS_VIOLATION:      return -14;
    case STATUS_DEVICE_BUSY:           return -16;
    case STATUS_RETRY:                 return -11;
    case STATUS_TIMEOUT:               return -62;
    case STATUS_IO_TIMEOUT:            return -62;
    case STATUS_DEVICE_HARDWARE_ERROR: return -5;
    case STATUS_NOT_SUPPORTED:         return -38;
    default:                           return -22;
    }
}

/* Redirected flips may be sampled through a GPU VA absent from bos[].
 * Arm a per-image fallback only for this handoff. An explicit compositor
 * reference replaces it with the actual consumer fence. */
VOID MsmMarkRedirected(A740_BO *Bo)
{
    InterlockedExchange(&Bo->PresentedDwmSubmitSeq, InterlockedCompareExchange(&g_DwmSubmitSeq, 0, 0));
}

static BOOLEAN MsmWsiSerialMatchesLocked(A740_BO *Bo, ULONGLONG Serial)
{
    A740_ALLOCATION *al = Bo->WsiAllocation;
    return (BOOLEAN)(al && Serial && al->WsiProducerPid == PsGetCurrentProcessId() &&
                     InterlockedCompareExchange64(&al->WsiReadySerial, 0, 0) == (LONG64)Serial &&
                     OwnProcessStillHoldsLocked(PsGetCurrentProcess(), Bo));
}

static BOOLEAN MsmConsumerBusyLocked(A740_BO *Bo, MSM_SCANOUT_WAIT *Wait)
{
    if (Bo->SubmitPins) {
        Wait->Pinned++;
        return TRUE;
    }
    LONG baseline = InterlockedCompareExchange(&Bo->PresentedDwmSubmitSeq, 0, 0);
    if (baseline) {
        ULONGLONG flip = (ULONGLONG)InterlockedCompareExchange64(&g_DwmFlipSnapshot, 0, 0);
        if (!MsmConsumerReleased((ULONG)baseline, flip)) {
            Wait->Redirected++;
            return TRUE;
        }
        /* Snapshot once. Subsequent unrelated compositor work cannot
         * extend this image's wait. */
        if (InterlockedCompareExchange(&Bo->PresentedDwmSubmitSeq, 0, baseline) != baseline)
            return TRUE;
        Bo->ConsumerFence = (ULONG)flip;
    }
    /* The resident list keeps advancing ConsumerFence even when DWM is
     * drawing a newer slot. Require a later displayed DXGI ID and a
     * completed Ring 0 submission after redirection. Never waive physical
     * scanout, a pending redirect or pins. Preserve all lifetime fences. */
    A740_ALLOCATION *al = Bo->WsiAllocation;
    if (!baseline && Wait->DxgiReplaced && al && al->WsiReadFence &&
        HwIsFenceDonePublic(al->WsiReadFence) &&
        MsmWsiSerialMatchesLocked(Bo, Wait->PresentSerial)) {
        Wait->Reclaimed = TRUE;
        return FALSE;
    }
    return Bo->ConsumerFence && !HwIsFenceDonePublic(Bo->ConsumerFence);
}

static EXT_CALLBACK MsmScanoutWake;
static VOID MsmScanoutWake(PEX_TIMER Timer, PVOID Context)
{
    UNREFERENCED_PARAMETER(Timer);
    KeSetEvent((PKEVENT)Context, IO_NO_INCREMENT, FALSE);
}

static VOID MsmWaitScanoutChange(void *Context, __u64 Slice)
{
    MSM_SCANOUT_WAIT *wait = (MSM_SCANOUT_WAIT *)Context;
    LARGE_INTEGER due;
    if (!wait->Registered) {
        KIRQL irql;
        KeInitializeEvent(&wait->Wake, NotificationEvent, FALSE);
        wait->Timer = ExAllocateTimer(MsmScanoutWake, &wait->Wake, EX_TIMER_HIGH_RESOLUTION);
        KeAcquireSpinLock(&g_ScanoutWaitLock, &irql);
        InsertTailList(&g_ScanoutWaitList, &wait->Link);
        InterlockedIncrement(&g_ScanoutWaitCount);
        KeReleaseSpinLock(&g_ScanoutWaitLock, irql);
        wait->Registered = TRUE;
        return; /* Re-sample after registration, including during timer allocation. */
    }
    if (wait->ConsumerFence) {
        (void)HwArmFenceIrq(TRUE);
        if (HwIsFenceDonePublic(wait->ConsumerFence)) return;
    }
    due.QuadPart = -(LONGLONG)Slice;
    if (wait->Timer) (void)ExSetTimer(wait->Timer, due.QuadPart, 0, NULL);
    (void)KeWaitForSingleObject(&wait->Wake, Executive, KernelMode, FALSE,
                                wait->Timer ? NULL : &due);
    if (wait->Timer) (void)ExCancelTimer(wait->Timer, NULL);
}

static VOID MsmEndScanoutWait(MSM_SCANOUT_WAIT *Wait)
{
    KIRQL irql;
    if (!Wait->Registered) return;
    KeAcquireSpinLock(&g_ScanoutWaitLock, &irql);
    RemoveEntryList(&Wait->Link);
    InterlockedDecrement(&g_ScanoutWaitCount);
    KeReleaseSpinLock(&g_ScanoutWaitLock, irql);
    if (Wait->Timer) (void)ExDeleteTimer(Wait->Timer, TRUE, TRUE, NULL);
}

C_ASSERT(sizeof(struct topazgpu_wsi_present_ready) == 16);

/* Win32 WSI owns the image and its binary fence until DXGI Present
 * returns. Verify completion without consuming the payload. Never carry
 * a syncobj pointer across locks, or publish across a GPU restart. */
static int MsmPublishWsiImage(PVOID Owner, const struct topazgpu_wsi_present_ready *Image)
{
    if (!Owner || !Image->handle || !Image->present_serial ||
        !Image->syncobj || Image->syncobj >= SYNCOBJ_MAX) return -22;
    ULONG tag = HwQueueTag(0u);
    KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
    A740_SYNCOBJ *sync = g_SyncObjs ? &g_SyncObjs[Image->syncobj] : NULL;
    int status = -22;
    if (sync && sync->Active && sync->Owner == Owner)
        status = SyncobjCheckPointLocked(sync, 0, 0, NULL) ? 0 : -11;
    KeReleaseMutex(&g_SyncLock, FALSE);
    if (status) return status;

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    A740_BO *bo = BoGet(Image->handle);
    if (!HwReady() || HwWedged() || HwIsAdapterInD3() || tag != HwQueueTag(0u)) {
        status = -19;
    } else if (!bo || !OwnHasLocked(Owner, bo) || bo->OwnerAsid != OwnerProcessAsid(Owner)) {
        status = -22;
    } else {
        A740_AS *as = OwnerAsPeek(Owner);
        A740_BO_VMA *v = BoFindVmaLocked(bo, as);
        if (!bo->WsiAllocation || bo->HasVmBind || bo->UntrackedAccess || bo->DmaBufPins ||
            !v || v->As != bo->PrimaryAs || !v->PtesMapped || BoHasExtraMappingsLocked(bo)) {
            /* Non-dedicated images retain the ordinary producer wait. */
            status = -38;
        } else {
            v->WsiProducer = TRUE;
            bo->WsiAllocation->WsiProducerPid = PsGetCurrentProcessId();
            bo->WsiAllocation->WsiReadFence = 0u;
            InterlockedExchange64(&bo->WsiAllocation->WsiReadySerial, (LONG64)Image->present_serial);
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return status;
}

static __u32 MsmSampleScanout(void *Context, __u32 Handle, __u64 *Id, int *VsyncWake)
{
    MSM_SCANOUT_WAIT *wait = (MSM_SCANOUT_WAIT *)Context;
    /* A signal racing this sample remains set until the next sample. */
    if (wait->Registered) {
        KeClearEvent(&wait->Wake);
        InterlockedExchange(&wait->ConsumerFence, 0);
    }
    LARGE_INTEGER zero = {0};
    BOOLEAN valid = Handle && Handle < BO_MAX;
    BOOLEAN busy = TRUE;
    /* Both mutex probes use zero timeout. Do not invoke HwStart, wait on
     * a fence, or drop a potentially final BO reference in a poll. */
    if (valid && KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, &zero) == STATUS_SUCCESS) {
        A740_BO *bo = BoGet(Handle);
        valid = bo && bo->Refs > 0 && bo->Mdl && bo->Madv != __MSM_MADV_PURGED &&
                (!*Id || *Id == bo->ScanId);
        if (valid) {
            *Id = bo->ScanId;
            BOOLEAN vsync = FALSE;
            busy = DispScanoutBusy(bo, &vsync);
            *VsyncWake = vsync;
            if (vsync) wait->Physical++;
            else if (busy) wait->Transient++;
            else if (MsmConsumerBusyLocked(bo, wait)) {
                busy = TRUE;
                wait->Consumer++;
                if (wait->Registered && !bo->SubmitPins && !bo->PresentedDwmSubmitSeq)
                    InterlockedExchange(&wait->ConsumerFence, (LONG)bo->ConsumerFence);
            } else if (wait->Reclaimed || MsmWsiSerialMatchesLocked(bo, wait->PresentSerial)) {
                /* Publish and retire both hold g_BoLock. A stale poll
                 * must not consume the next use of this allocation. */
                bo->WsiAllocation->WsiRecycled = wait->Reclaimed;
                InterlockedExchange64(&bo->WsiAllocation->WsiReadySerial, 0);
            }
        }
        KeReleaseMutex(&g_BoLock, FALSE);
    } else if (valid) {
        wait->Transient++;
    }
    return MsmScanoutResult(HwWedged() || !HwReady(), valid, busy);
}

NTSTATUS MsmEscape(struct topazgpu_escape *E, PVOID Owner)
{
    NTSTATUS st = STATUS_SUCCESS;
    PVOID d;
    A740_BO *bo;
    int validation;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || E == NULL || ((ULONG_PTR)E & 7u) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    validation = MsmValidateEscape(E);
    if (validation != 0) {
        E->ret = validation;
        return STATUS_SUCCESS;
    }
    d = E->data;
    if (E->nr == TOPAZGPU_NR_WSI_PRESENT_READY) {
        E->ret = MsmPublishWsiImage(Owner, (const struct topazgpu_wsi_present_ready *)d);
        return STATUS_SUCCESS;
    }
    /* HwStart can block or recover a wedge, neither is valid for V2. */
    if (E->nr == TOPAZGPU_NR_WAIT_SCANOUT_IDLE_V2) {
        struct topazgpu_wait_scanout_idle_v2 *w = (struct topazgpu_wait_scanout_idle_v2 *)d;
        E->ret = MsmValidateScanoutV2(w);
        if (!E->ret) {
            static volatile LONG waitCount;
            MSM_SCANOUT_WAIT wait = {0};
            wait.PresentSerial = w->present_serial;
            wait.DxgiReplaced = (BOOLEAN)((w->flags & TOPAZGPU_SCANOUT_F_DXGI_REPLACED) != 0u);
            BOOLEAN trace = !MsmPollOnly(w) && (ULONG)InterlockedIncrement(&waitCount) % 127u == 0;
            ULONGLONG start = trace ? A740Time100ns() : 0;
            MsmWaitScanoutV2(w, A740Time100ns, MsmSampleScanout, MsmWaitScanoutChange, &wait);
            MsmEndScanoutWait(&wait);
            if (trace)
                LogPrint("msm: scanout-us pid=%u bo=%u total=%llu physical=%u transient=%u consumer=%u result=%u dxgi=%u reclaimed=%u pinned=%u redirect=%u\n",
                         (ULONG)(ULONG_PTR)PsGetCurrentProcessId(), w->handle, (A740Time100ns() - start) / 10,
                         wait.Physical, wait.Transient, wait.Consumer, w->result, wait.DxgiReplaced,
                         wait.Reclaimed, wait.Pinned, wait.Redirected);
        }
        return STATUS_SUCCESS;
    }
    if (E->nr == TOPAZGPU_NR_PANEL_SCALING) {
        struct topazgpu_panel_scaling *ps = (struct topazgpu_panel_scaling *)d;
        if (ps->reserved || (ps->flags & ~TOPAZGPU_PANEL_SCALING_F_PERSIST) ||
            (ps->op == TOPAZGPU_PANEL_SCALING_GET && ps->flags) ||
            (ps->op == TOPAZGPU_PANEL_SCALING_SET && ps->stretch_fill > 1u)) {
            E->ret = -22;
            return STATUS_SUCCESS;
        }
        if (ps->op == TOPAZGPU_PANEL_SCALING_SET) {
            st = DispSetPanelStretchFill(ps->stretch_fill, (ps->flags & TOPAZGPU_PANEL_SCALING_F_PERSIST) != 0u);
            if (!NT_SUCCESS(st)) {
                E->ret = NtStatusToErrno(st);
                return st;
            }
            ps->stretch_fill = DispGetPanelStretchFill();
            E->ret = 0;
        } else if (ps->op == TOPAZGPU_PANEL_SCALING_GET) {
            ps->stretch_fill = DispGetPanelStretchFill();
            E->ret = 0;
        } else {
            E->ret = -22; /* -EINVAL */
        }
        return STATUS_SUCCESS;
    }
    if (!HwStart()) {
        E->ret = -19;
        return STATUS_SUCCESS;
    }

    /* Fast-path & fine-grained locked commands that manage their own locking */
    switch (E->nr) {
    case TOPAZGPU_NR_VERSION: {
        struct topazgpu_version *v = (struct topazgpu_version *)d;
        v->major = 1;
        v->minor = MSM_VERSION_MINOR;
        v->patch = 0;
        RtlStringCbCopyA(v->name, sizeof(v->name), "msm");
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SCANOUT_HINT: {
        ULONG en = *(const ULONG *)d;
        MsmSetScanoutHint(PsGetCurrentThreadId(), (BOOLEAN)(en != 0u));
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_WAIT_SCANOUT_IDLE: {
        const struct topazgpu_wait_scanout_idle *w = (const struct topazgpu_wait_scanout_idle *)d;
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        BOOLEAN isCrit = OwnerIsCritical(Owner);
        USHORT ownerAsid = OwnerProcessAsid(Owner);
        BOOLEAN sharedWithDwm = FALSE;
        ULONG lastSeenSeq = 0u;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        bo = BoGet(w->handle);
        if (bo != NULL) {
            bo->Refs++;
            if (!isCrit && dev != NULL) {
                sharedWithDwm = bo->OnSharedList;
                lastSeenSeq = dev->LastDwmComposeSeq;
                dev->LastWaitScanBoHandle = bo->Handle;
            }
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (bo != NULL) {
            DispWaitBoNotScanning(bo, w->timeout_ms, isCrit);
            if (!isCrit && sharedWithDwm && dev != NULL) {
                ULONG subSeq = (ULONG)InterlockedCompareExchange(&g_DwmSubmitSeq, 0, 0);
                ULONG flipSeq = (ULONG)InterlockedCompareExchange(&g_DwmLastFlipSubmitSeq, 0, 0);
                BOOLEAN dwmComposing = (BOOLEAN)(!DispIsOwnerAsidScanning(ownerAsid) ||
                                                 ((LONG)(subSeq - flipSeq) > 0));
                if (dwmComposing) {
                    ULONG newSeq = MsmWaitDwmComposeIdle(lastSeenSeq, w->timeout_ms);
                    dev->LastDwmComposeSeq = newSeq;
                } else {
                    dev->LastDwmComposeSeq = flipSeq;
                }
            }
            MsmBoRelease(bo, NULL);
        }
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_GET_MEM_STATS: {
        struct topazgpu_mem_stats *ms = (struct topazgpu_mem_stats *)d;
        ULONG boCount = 0u;
        ULONGLONG boBytes = 0ULL;
        ULONGLONG dnBytes = 0ULL;
        MsmGetMemoryStats(&boCount, &boBytes, &dnBytes);
        ms->bo_bytes = boBytes;
        ms->dontneed_bytes = dnBytes;
        ms->max_bo_bytes = MsmMaxBoBytes();
        ms->bo_count = boCount;
        ms->reserved = 0u;
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_GET_CAP: {
        struct drm_get_cap *cap = (struct drm_get_cap *)d;
        if (cap->capability == DRM_CAP_SYNCOBJ || cap->capability == DRM_CAP_SYNCOBJ_TIMELINE) {
            cap->value = 1ULL;
            E->ret = 0;
        } else {
            cap->value = 0ULL;
            E->ret = 0;
        }
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_CREATE:
    case TOPAZGPU_NR_SYNCOBJ_DESTROY:
    case TOPAZGPU_NR_SYNCOBJ_HANDLE_TO_FD:
    case TOPAZGPU_NR_SYNCOBJ_FD_TO_HANDLE:
    case TOPAZGPU_NR_SYNCOBJ_WAIT:
    case TOPAZGPU_NR_SYNCOBJ_RESET:
    case TOPAZGPU_NR_SYNCOBJ_SIGNAL:
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT:
    case TOPAZGPU_NR_SYNCOBJ_QUERY:
    case TOPAZGPU_NR_SYNCOBJ_TRANSFER:
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL:
        E->ret = NtStatusToErrno(SyncobjHandleIoctl(E->nr, d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GET_PARAM:
        E->ret = NtStatusToErrno(GetParam((struct drm_msm_param *)d));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_SET_PARAM: {
        struct drm_msm_param *sp = (struct drm_msm_param *)d;
        st = (sp->param == MSM_PARAM_COMM || sp->param == MSM_PARAM_CMDLINE)
             ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
        E->ret = NtStatusToErrno(st);
        return STATUS_SUCCESS;
    }
    case DRM_COMMAND_BASE + DRM_MSM_GEM_NEW:
        E->ret = NtStatusToErrno(GemNew((struct drm_msm_gem_new *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_INFO:
        E->ret = NtStatusToErrno(GemInfo((struct drm_msm_gem_info *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_FINI:
        E->ret = 0;
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_SUBMIT: {
        /* Sample per device, including empty submits. Hw includes HwLock. */
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        struct drm_msm_gem_submit *req = (struct drm_msm_gem_submit *)d;
        if (dev && (ULONG)InterlockedIncrement(&dev->SubmitCount) % 127u == 0) {
            A740_SUBMIT_TIMING t = {0};
            ULONGLONG start = A740Time100ns();
            E->ret = NtStatusToErrno(Submit(req, Owner, &t));
            LogPrint("msm: submit-us pid=%u q=%u cmds=%u bos=%u in=%u tag=%x fifo=%u miss=%x total=%llu input=%llu boLock=%llu crossLock=%llu peer=%llu mask=%x hw=%llu hwLock=%llu space=%llu ret=%d wsi=%u\n",
                     (ULONG)(ULONG_PTR)PsGetCurrentProcessId(), req->queueid, req->nr_cmds, req->nr_bos,
                     req->nr_in_syncobjs, t.QueueTag, t.FifoInputs, t.InputMiss,
                     (A740Time100ns() - start) / 10, t.Inputs / 10, t.BoLock / 10,
                     t.CrossLock / 10, t.Peer / 10, t.PeerMask, t.Hw / 10, t.HwLock / 10, t.Space / 10, E->ret, t.WsiImages);
        } else {
            E->ret = NtStatusToErrno(Submit(req, Owner, NULL));
        }
        return STATUS_SUCCESS;
    }
    case DRM_COMMAND_BASE + DRM_MSM_VM_BIND:
        E->ret = NtStatusToErrno(VmBind((struct drm_msm_vm_bind *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_WAIT_FENCE: {
        const struct drm_msm_wait_fence *w = (const struct drm_msm_wait_fence *)d;
        ULONG waitMs = ComputeWaitMs(&w->timeout);
        st = HwWaitFenceEx(w->fence, waitMs, waitMs >= 5000u) ? STATUS_SUCCESS
             : (HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_TIMEOUT);
        /* Mainline Linux msm_ioctl_wait_fence() returns -ETIMEDOUT (-110), NOT -ETIME (-62)!
         * Turnip tu_wait_fence() checks (ret == -ETIMEDOUT) for VK_TIMEOUT on zombie VMA polls. */
        E->ret = (st == STATUS_TIMEOUT) ? -110 : NtStatusToErrno(st);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_MMAP:
        E->ret = NtStatusToErrno(Mmap((struct topazgpu_mmap *)d));
        return STATUS_SUCCESS;
    case TOPAZGPU_NR_MUNMAP:
        E->ret = NtStatusToErrno(Munmap((struct topazgpu_mmap *)d));
        return STATUS_SUCCESS;
    default:
        break;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    switch (E->nr) {
    case DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_PREP: {
        struct drm_msm_gem_cpu_prep *p = (struct drm_msm_gem_cpu_prep *)d;
        bo = BoGet(p->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
        } else if (p->op & MSM_PREP_NOSYNC) {
            st = !bo->SubmitPins && BoFencesIdleLocked(bo) ? STATUS_SUCCESS : STATUS_DEVICE_BUSY;
        } else if (p->timeout.tv_nsec < 0 || p->timeout.tv_nsec >= 1000000000LL) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            /* Respect the original CPU_PREP budget across both pin and
             * per-ring waits. A short user deadline is not a GPU hang. */
            ULONG waitMs = ComputeWaitMs(&p->timeout);
            ULONGLONG deadline = A740Time100ns() + (ULONGLONG)waitMs * 10000ULL;
            st = BoWaitUntilLocked(bo, NULL, deadline, waitMs >= 5000u);
            KeReleaseMutex(&g_BoLock, FALSE);
            E->ret = st == STATUS_IO_TIMEOUT ? -110 : NtStatusToErrno(st);
            return STATUS_SUCCESS;
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_GEM_MADVISE: {
        struct drm_msm_gem_madvise *ma = (struct drm_msm_gem_madvise *)d;
        bo = BoGet(ma->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
            ma->retained = 0;
        } else if (bo->VidMmBacked) {
            /* Windows dxgmms2 owns paging/eviction for VidMm-backed BOs */
            bo->Madv = (ma->madv == MSM_MADV_DONTNEED) ? MSM_MADV_DONTNEED : MSM_MADV_WILLNEED;
            ma->retained = 1;
        } else if (ma->madv == MSM_MADV_DONTNEED) {
            st = BoWaitEvictIdleLocked(bo);
            if (!NT_SUCCESS(st)) {
                ma->retained = 0;
            } else if (bo->Madv == __MSM_MADV_PURGED || (bo->Mdl == NULL && !bo->Evicted)) {
                ma->retained = 0;
            } else if (bo->Evicted) {
                /* Already evicted BO marked DONTNEED: immediately drop pageable backing & mark purged */
                PVOID evSec = bo->EvictSection;
                PUCHAR evBmp = bo->EvictBitmap;
                SIZE_T evSz = bo->Size;
                bo->EvictSection = NULL;
                bo->EvictBitmap = NULL;
                bo->EvictNonZeroPages = 0u;
                bo->Evicted = FALSE;
                bo->Madv = __MSM_MADV_PURGED;
                if (g_EvictedBytes >= (ULONGLONG)evSz) g_EvictedBytes -= (ULONGLONG)evSz;
                else g_EvictedBytes = 0ULL;
                if (g_EvictedCount > 0u) g_EvictedCount--;
                bo->Refs++;
                KeReleaseMutex(&g_BoLock, FALSE);
                BoFreeEvictBacking(evSec, evBmp);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (--bo->Refs == 0) {
                    BoFreeLocked(bo, FALSE);
                }
                ma->retained = 1;
            } else {
                if (bo->Madv == MSM_MADV_WILLNEED && !bo->OnPurgeLru) {
                    bo->Madv = MSM_MADV_DONTNEED;
                    InsertTailList(&g_DontNeedLru, &bo->PurgeLink);
                    bo->OnPurgeLru = TRUE;
                    g_DontNeedBytes += bo->Size;
                }
                ma->retained = 1;
            }
        } else if (ma->madv == MSM_MADV_WILLNEED) {
            if (bo->Madv == __MSM_MADV_PURGED) {
                ma->retained = 0;
            } else if (bo->Evicted || bo->EvictBusy) {
                NTSTATUS rst = BoEnsureResidentLocked(bo);
                if (NT_SUCCESS(rst) && bo->Mdl != NULL) {
                    BoRemoveFromPurgeLruLocked(bo);
                    bo->Madv = MSM_MADV_WILLNEED;
                    bo->LastUsed100ns = A740Time100ns();
                    ma->retained = 1;
                } else {
                    if (rst != STATUS_NO_MEMORY) st = rst;
                    ma->retained = 0;
                }
            } else if (bo->Mdl == NULL) {
                ma->retained = 0;
            } else {
                BoRemoveFromPurgeLruLocked(bo);
                bo->Madv = MSM_MADV_WILLNEED;
                bo->LastUsed100ns = A740Time100ns();
                ma->retained = 1;
            }
        } else {
            st = STATUS_INVALID_PARAMETER;
            ma->retained = 0;
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_NEW: {
        struct drm_msm_submitqueue *sq = (struct drm_msm_submitqueue *)d;
        ULONG slot = 0;
        if (sq->prio >= A740_NR_RINGS) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
            if (!g_SubmitQueues[qi].Active) {
                slot = qi;
                break;
            }
        }
        if (slot == 0u) {
            st = STATUS_NO_MEMORY;
            break;
        }
        g_SubmitQueues[slot].Active = TRUE;
        g_SubmitQueues[slot].Id = slot;
        g_SubmitQueues[slot].Prio = A740SchedClampPrio(sq->prio);
        g_SubmitQueues[slot].Flags = sq->flags;
        g_SubmitQueues[slot].Faults = 0u;
        g_SubmitQueues[slot].LastFence = 0u;
        g_SubmitQueues[slot].LastQueueTag = 0u;
        g_SubmitQueues[slot].Owner = Owner;
        sq->id = slot;
        if (g_SubmitQueues[slot].Prio != 2u) {
            static volatile LONG s_PrioSqLogs = 0;
            if (InterlockedIncrement(&s_PrioSqLogs) <= 12) {
                LogPrint("msm: SUBMITQUEUE_NEW id=%u prio=%u (req=%u)\n",
                         slot, g_SubmitQueues[slot].Prio, sq->prio);
            }
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_CLOSE: {
        ULONG qid = *(__u32 *)d;
        if (qid >= 1u && qid <= A740_MAX_SUBMITQUEUES && g_SubmitQueues[qid].Active) {
            RtlZeroMemory(&g_SubmitQueues[qid], sizeof(g_SubmitQueues[qid]));
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_QUERY: {
        struct drm_msm_submitqueue_query *sqq = (struct drm_msm_submitqueue_query *)d;
        if (sqq->id >= 1u && sqq->id <= A740_MAX_SUBMITQUEUES && g_SubmitQueues[sqq->id].Active &&
            sqq->param == 0u /* MSM_SUBMITQUEUE_PARAM_FAULTS */ &&
            sqq->data != 0ULL && sqq->len >= sizeof(__u32)) {
            __u32 faults = g_SubmitQueues[sqq->id].Faults;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)sqq->data, sizeof(faults), 4);
                *(__u32 *)(ULONG_PTR)sqq->data = faults;
                sqq->len = sizeof(faults);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            E->ret = NtStatusToErrno(st);
            return STATUS_SUCCESS;
        } else {
            sqq->len = 0;
        }
        break;
    }
    case TOPAZGPU_NR_GEM_CLOSE:
        bo = BoGet(((struct drm_gem_close *)d)->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
        } else if (Owner != NULL && !OwnDel(Owner, bo)) {
            /* Guard against duplicate GEM_CLOSE after idempotent GEM_OPEN: never underflow bo->Refs
             * or free a BO still referenced by another owner / WDDM A740_ALLOCATION! */
            st = STATUS_INVALID_HANDLE;
        } else {
            if (--bo->Refs == 0) {
                BoFreeLocked(bo, FALSE);
            } else {
                LIST_ENTRY procMaps, devVmas;
                PMDL mdl;
                SIZE_T sz;
                PEPROCESS curProc = PsGetCurrentProcess();
                A740_AS *devAs = (Owner != NULL)
                    ? (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&((A740_DEVICE *)Owner)->MsmAs, NULL, NULL)
                    : NULL;
                InitializeListHead(&procMaps);
                InitializeListHead(&devVmas);
                st = BoWaitEvictIdleLocked(bo);
                if (st == STATUS_INVALID_HANDLE) {
                    st = STATUS_SUCCESS; /* final close completed during the wait */
                    break;
                }
                if (!NT_SUCCESS(st)) break;
                if (devAs != NULL && !OwnHasAnyProcessLocked(Owner, bo) &&
                    BoFindVmaLocked(bo, devAs) != NULL) {
                    st = BoWaitInFlightLocked(bo, devAs);
                    if (!NT_SUCCESS(st)) break;
                    BoDetachAsVmaLocked(bo, devAs, &devVmas);
                }
                if (!OwnProcessStillHoldsLocked(curProc, bo)) {
                    BoDetachMapsLocked(bo, curProc, &procMaps);
                }
                mdl = bo->Mdl;
                sz = bo->Size;
                if (!IsListEmpty(&procMaps) || !IsListEmpty(&devVmas)) {
                    bo->Refs++;
                    KeReleaseMutex(&g_BoLock, FALSE);
                    BoUnmapDetachedMaps(&procMaps, mdl, sz, FALSE);
                    BoUnmapDetachedVmas(&devVmas, sz);
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    if (--bo->Refs == 0) {
                        BoFreeLocked(bo, FALSE);
                    }
                }
            }
        }
        break;
    case TOPAZGPU_NR_GEM_FLINK: {
        struct drm_gem_flink *f = (struct drm_gem_flink *)d;
        bo = BoGet(f->handle);
        st = (bo != NULL && !bo->VidMmBacked) ? STATUS_SUCCESS : STATUS_INVALID_HANDLE;
        f->name = NT_SUCCESS(st) ? f->handle : 0;
        break;
    }
    case TOPAZGPU_NR_GEM_OPEN: {
        struct drm_gem_open *o = (struct drm_gem_open *)d;
        bo = BoGet(o->name);
        if (bo == NULL || bo->VidMmBacked) {
            st = STATUS_INVALID_HANDLE;
        } else if (!NT_SUCCESS(st = BoEnsureResidentLocked(bo))) {
            /* st set by BoEnsureResidentLocked */
        } else if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
            st = STATUS_NO_MEMORY;
        } else if (OwnHasLocked(Owner, bo)) {
            /* Match Linux DRM per-fd idempotent handle table: Mesa fd_bo_from_name()
             * reuses its existing handle_table entry and only issues one GEM_CLOSE,
             * so re-opening an already-owned handle must NOT leak a duplicate Refs++. */
            BoRemoveFromPurgeLruLocked(bo);
            bo->Madv = MSM_MADV_WILLNEED;
            bo->LastUsed100ns = A740Time100ns();
            o->handle = bo->Handle;
            o->size = bo->Size;
        } else if (!OwnAdd(Owner, bo)) {
            st = STATUS_NO_MEMORY;
        } else {
            /* Shared BOs are unpurgeable while shared across owners */
            BoRemoveFromPurgeLruLocked(bo);
            bo->Madv = MSM_MADV_WILLNEED;
            bo->LastUsed100ns = A740Time100ns();
            bo->Refs++;
            o->handle = bo->Handle;
            o->size = bo->Size;
        }
        if (!NT_SUCCESS(st) && Owner != NULL && ++((A740_DEVICE *)Owner)->GemOpenFailures <= 32u) {
            /* Restore may have dropped the last reference while waiting.
             * Look up the current slot under g_BoLock before logging it. */
            A740_BO *now = BoGet(o->name);
            LogPrint("msm: GEM_OPEN failed pid=%u name=%u st=%08x vidmm=%u res=%u paging=%u mdl=%u backing=%u refs=%ld\n",
                     (ULONG)(ULONG_PTR)PsGetCurrentProcessId(), o->name, st,
                     (ULONG)(now && now->VidMmBacked), (ULONG)(now && now->VidMmResident),
                     (ULONG)(now && now->VidMmPaging), (ULONG)(now && now->Mdl),
                     (ULONG)(now && now->VidMmBackingAlloc), now ? now->Refs : 0L);
        }
        break;
    }
    case TOPAZGPU_NR_GEM_BY_IOVA: {
        struct topazgpu_gem_by_iova *q = (struct topazgpu_gem_by_iova *)d;
        A740_AS *callerAs = OwnerAsPeek(Owner);
        PVOID callerProc = (Owner != NULL) ? ((A740_DEVICE *)Owner)->Process : NULL;
        PLIST_ENTRY be;
        q->handle = 0;
        q->offset = 0;
        st = STATUS_NOT_FOUND;
        if (q->iova != 0ULL && callerAs != NULL) {
            for (be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                A740_BO_VMA *v;
                if ((cand->Mdl == NULL && !cand->Evicted) || cand->Madv == __MSM_MADV_PURGED) {
                    continue;
                }
                v = BoFindVmaLocked(cand, callerAs);
                if (v != NULL && q->iova >= v->Iova && (q->iova - v->Iova) < (ULONGLONG)cand->Size) {
                    ULONG candHandle = cand->Handle;
                    unsigned candOff = (unsigned)(q->iova - v->Iova);
                    st = BoEnsureResidentLocked(cand);
                    if (NT_SUCCESS(st)) {
                        BoRemoveFromPurgeLruLocked(cand);
                        cand->Madv = MSM_MADV_WILLNEED;
                        cand->LastUsed100ns = A740Time100ns();
                        q->handle = candHandle;
                        q->offset = candOff;
                    }
                    break;
                }
            }
        }
        /* Cross-device same-process fallback (WDDM D3D12 device resolving vkd3d-proton Turnip IOVA) */
        if (st == STATUS_NOT_FOUND && q->iova != 0ULL && callerProc != NULL) {
            for (be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                PLIST_ENTRY ve;
                if ((cand->Mdl == NULL && !cand->Evicted) || cand->Madv == __MSM_MADV_PURGED) {
                    continue;
                }
                for (ve = cand->Vmas.Flink; ve != &cand->Vmas; ve = ve->Flink) {
                    A740_BO_VMA *v = CONTAINING_RECORD(ve, A740_BO_VMA, Link);
                    if (v->As != NULL && HwAsProcessTag(v->As) == callerProc &&
                        q->iova >= v->Iova && (q->iova - v->Iova) < (ULONGLONG)cand->Size) {
                        ULONG candHandle = cand->Handle;
                        unsigned candOff = (unsigned)(q->iova - v->Iova);
                        st = BoEnsureResidentLocked(cand);
                        if (NT_SUCCESS(st)) {
                            BoRemoveFromPurgeLruLocked(cand);
                            cand->Madv = MSM_MADV_WILLNEED;
                            cand->LastUsed100ns = A740Time100ns();
                            q->handle = candHandle;
                            q->offset = candOff;
                        }
                        break;
                    }
                }
                if (st != STATUS_NOT_FOUND) break;
            }
        }
        break;
    }
    default:
        st = STATUS_NOT_SUPPORTED;
        break;
    }

    KeReleaseMutex(&g_BoLock, FALSE);
    E->ret = NtStatusToErrno(st);
    return STATUS_SUCCESS;
}

VOID MsmEnsureStarted(VOID)
{
    KIRQL irql;
    /* MsmCleanup disarms compositor notifications on adapter stop. */
    if (!g_DwmComposeReady) MsmStartCompose();
    KeAcquireSpinLock(&g_SubmitSlabLock, &irql);
    g_SubmitSlabsStopped = FALSE;
    KeReleaseSpinLock(&g_SubmitSlabLock, irql);
    if (g_SyncObjs == NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs == NULL) {
            g_SyncObjs = (A740_SYNCOBJ *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                         sizeof(A740_SYNCOBJ) * SYNCOBJ_MAX, A740_POOL_TAG);
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    if (g_ShrinkStopInit && g_ShrinkThread == NULL) {
        KeClearEvent(&g_ShrinkStopEvent);
        MsmShrinkerStart();
    }
    MsmDmaBufInit();
}

/* Cross-driver kernel DMA-BUF callback (\Callback\Adreno740GemDmaBuf):
 * Allows QcomIris VPU (or other SM8550 engines) to pin an Adreno 740 GEM BO's physical
 * pages (PMDL) directly into their own SMMU for true hardware zero-copy DMA. */
static VOID MsmDmaBufCallback(PVOID CallbackContext, PVOID Argument1, PVOID Argument2)
{
    UNREFERENCED_PARAMETER(CallbackContext);
    UNREFERENCED_PARAMETER(Argument2);

    A740_DMABUF_REQ *req = (A740_DMABUF_REQ *)Argument1;
    if (req == NULL || req->Magic != A740_DMABUF_MAGIC || req->Version != A740_DMABUF_VERSION) {
        return;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || g_Bos.Flink == NULL) {
        req->OutStatus = (int)STATUS_INVALID_DEVICE_STATE;
        return;
    }

    if (req->Op == A740_DMABUF_OP_PIN) {
        req->OutMdl = NULL;
        req->OutSize = 0ULL;
        req->OutFlags = 0u;
        req->Cookie = NULL;

        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        A740_BO *bo = BoGet(req->GemHandle);
        NTSTATUS status = STATUS_NOT_FOUND;
        if (bo != NULL) {
            /* A VidMm shell borrows its MDL from dxgmms2. A GEM reference
             * alone cannot pin that mapping across a paging transition. */
            status = bo->VidMmBacked ? STATUS_NOT_SUPPORTED : BoEnsureResidentLocked(bo);
            if (NT_SUCCESS(status) && req->OwnerProcess != NULL &&
                !OwnProcessStillHoldsLocked((PEPROCESS)req->OwnerProcess, bo)) {
                status = STATUS_ACCESS_DENIED;
            }
        }
        if (!NT_SUCCESS(status)) {
            KeReleaseMutex(&g_BoLock, FALSE);
            req->OutStatus = status;
            return;
        }
        NT_ASSERT(bo != NULL && bo->Mdl != NULL && bo->Size != 0);
        /* Pin against shrinker purge & lifetime free while external engine holds SMMU mapping */
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
        bo->Refs++;
        BoClearWsiLocked(bo);
        bo->DmaBufPins++;
        req->OutMdl    = bo->Mdl;
        req->OutSize   = (unsigned long long)bo->Size;
        /* The original GEM hint can differ from the actual backing, e.g.
         * cached Clone images. Export exactly the attribute used by the GPU. */
        req->OutFlags  = BoIsWc(bo) ? A740_DMABUF_FLAG_WC : A740_DMABUF_FLAG_CACHED;
        req->Cookie    = bo;
        req->OutStatus = (int)STATUS_SUCCESS;
        KeReleaseMutex(&g_BoLock, FALSE);
        return;
    }

    if (req->Op == A740_DMABUF_OP_UNPIN) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        A740_BO *bo = BoGet(req->GemHandle);
        if (bo == NULL || (PVOID)bo != req->Cookie || bo->DmaBufPins == 0u) {
            KeReleaseMutex(&g_BoLock, FALSE);
            req->OutStatus = (int)STATUS_NOT_FOUND;
            return;
        }
        NT_ASSERT(bo->Refs > 0);
        bo->DmaBufPins--;
        if (--bo->Refs == 0) {
            BoFreeLockedEx(bo, FALSE, TRUE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        req->OutStatus = (int)STATUS_SUCCESS;
        return;
    }

    req->OutStatus = (int)STATUS_INVALID_PARAMETER;
}

static VOID MsmDmaBufInit(VOID)
{
    if (g_DmaBufCbReg != NULL) {
        return;
    }
    UNICODE_STRING cbName;
    OBJECT_ATTRIBUTES oa;
    RtlInitUnicodeString(&cbName, A740_DMABUF_CALLBACK_NAME);
    InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
    NTSTATUS st = ExCreateCallback(&g_DmaBufCbObj, &oa, TRUE, TRUE);
    if (NT_SUCCESS(st) && g_DmaBufCbObj != NULL) {
        g_DmaBufCbReg = ExRegisterCallback(g_DmaBufCbObj, MsmDmaBufCallback, NULL);
        LogPrint("msm: DMA-BUF kernel export callback ready (%wZ reg=%p)\n", &cbName, g_DmaBufCbReg);
    } else {
        LogPrint("msm: DMA-BUF ExCreateCallback failed st=0x%08x\n", st);
    }
}

static VOID MsmDmaBufCleanup(VOID)
{
    if (g_DmaBufCbReg != NULL) {
        ExUnregisterCallback(g_DmaBufCbReg);
        g_DmaBufCbReg = NULL;
    }
    if (g_DmaBufCbObj != NULL) {
        ObDereferenceObject(g_DmaBufCbObj);
        g_DmaBufCbObj = NULL;
    }
}

VOID MsmCleanup(VOID)
{
    PLIST_ENTRY e, next;
    UCHAR *slabs[SUBMIT_SLAB_SLOTS];
    KIRQL slabIrql;

    KeAcquireSpinLock(&g_SubmitSlabLock, &slabIrql);
    g_SubmitSlabsStopped = TRUE;
    RtlCopyMemory(slabs, g_SubmitSlabs, sizeof(slabs));
    RtlZeroMemory(g_SubmitSlabs, sizeof(g_SubmitSlabs));
    g_SubmitSlabCount = 0u;
    KeReleaseSpinLock(&g_SubmitSlabLock, slabIrql);
    for (ULONG i = 0u; i < SUBMIT_SLAB_SLOTS; i++) {
        if (slabs[i] != NULL) {
            ExFreePoolWithTag(slabs[i], A740_POOL_TAG);
        }
    }

    if (InterlockedExchange(&g_DwmComposeReady, 0) != 0) {
        KIRQL irql;
        KeAcquireSpinLock(&g_DwmComposeLock, &irql);
        KeSetEvent(&g_DwmComposeEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseSpinLock(&g_DwmComposeLock, irql);
        KeFlushQueuedDpcs();
    }
    MsmNotifyScanout();
    MsmDmaBufCleanup();
    MsmShrinkerStop();
    if (g_Bos.Flink != NULL) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        for (e = g_Owns.Flink; e != &g_Owns; e = next) {
            BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, Link);
            next = e->Flink;
            RemoveEntryList(&o->Link);
            RemoveEntryList(&o->BoLink);
            RemoveEntryList(&o->DevLink);
            ObDereferenceObject(o->Process);
            ExFreePoolWithTag(o, A740_POOL_TAG);
        }
        while (!IsListEmpty(&g_Bos)) {
            A740_BO *bo = CONTAINING_RECORD(g_Bos.Flink, A740_BO, Link);
            bo->Refs = 0;
            BoFreeLocked(bo, TRUE);
        }
        g_BoPendingBytes = 0ULL;
        RtlZeroMemory(g_AsidBoBytes, sizeof(g_AsidBoBytes));
        g_LastSubmitOwner = NULL;
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    if (g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs != NULL) {
            ExFreePoolWithTag(g_SyncObjs, A740_POOL_TAG);
            g_SyncObjs = NULL;
            KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
}

A740_BO *MsmBoAcquire(A740_ALLOCATION *Allocation)
{
    A740_BO *bo;

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    bo = BoGet(Allocation->Desc.bo);
    if (bo != NULL && !bo->VidMmBacked && NT_SUCCESS(BoEnsureResidentLocked(bo)) &&
        bo->Mdl != NULL && bo->Madv != __MSM_MADV_PURGED) {
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
        bo->LastUsed100ns = A740Time100ns();
        bo->Refs++;
        if (bo->ScanoutHint && !bo->IsCompositorBo && !bo->WsiAllocation &&
            Allocation->Desc.kind == TOPAZGPU_ALLOC_UMD &&
            MsmPresentImage(&Allocation->Desc, bo->Handle, bo->Size))
            bo->WsiAllocation = Allocation;
    } else {
        bo = NULL;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return bo;
}

VOID MsmBoRelease(A740_BO *Bo, A740_ALLOCATION *Allocation)
{
    if (Bo == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (Allocation && Bo->WsiAllocation == Allocation) {
        BoClearWsiLocked(Bo);
        Bo->WsiAllocation = NULL;
    }
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
}

static ULONG MsmBoLastFenceFast(A740_BO *Bo);

static ULONG MsmReadPresentFence(A740_ALLOCATION *Al, BOOLEAN Locked)
{
    ULONG fence;
    A740_BO *Bo = Al->Bo;
    if (!Bo) return 0u;
    /* Only validated presentation allocations may narrow the wait. Never
     * use this shortcut for freeing, unmapping, reclaim or sparse writes. */
    BOOLEAN pinned = (BOOLEAN)(Bo->SubmitPins != 0u);
    if (!pinned && !Bo->UntrackedAccess &&
        InterlockedCompareExchange64(&Al->WsiReadySerial, 0, 0) != 0)
        return 0u;
    fence = (ULONG)InterlockedCompareExchange(&Bo->LastWriteFence, 0, 0);
    if (!MsmExplicitProducer(&Al->Desc, Bo->Handle, Bo->Size, fence, pinned, Bo->UntrackedAccess)) {
        fence = Locked ? BoMaxInFlightFenceLocked(Bo) : MsmBoLastFenceFast(Bo);
    }
    return fence;
}

ULONG MsmPresentFence(A740_ALLOCATION *Al)
{
    BOOLEAN passive = (BOOLEAN)(KeGetCurrentIrql() == PASSIVE_LEVEL);
    if (passive) KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    ULONG fence = MsmReadPresentFence(Al, passive);
    if (passive) KeReleaseMutex(&g_BoLock, FALSE);
    return fence;
}

/* The immediate DDI must also be nonblocking when called at PASSIVE_LEVEL.
 * Defer contention and unpublished producer stamps to the scan worker. */
BOOLEAN MsmTryPresentReady(A740_ALLOCATION *Al)
{
    BOOLEAN passive = (BOOLEAN)(KeGetCurrentIrql() == PASSIVE_LEVEL);
    LARGE_INTEGER zero = {0};
    if (passive && KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, &zero) != STATUS_SUCCESS)
        return FALSE;
    A740_BO *bo = Al->Bo;
    /* A producer can both pin and unpin between two lockless reads of
     * SubmitPins. Reject a snapshot spanning that publication as well. */
    ULONG generation = bo && !passive ? ReadULongAcquire(&bo->PinGeneration) : 0u;
    BOOLEAN stable = !bo || !ReadULongAcquire(&bo->SubmitPins);
    ULONG fence = stable ? MsmReadPresentFence(Al, passive) : 0u;
    if (passive) {
        KeReleaseMutex(&g_BoLock, FALSE);
    } else if (bo && stable) {
        KeMemoryBarrier();
        stable = !ReadULongAcquire(&bo->SubmitPins) &&
                 generation == ReadULongAcquire(&bo->PinGeneration);
    }
    return stable && (!fence || HwIsFenceDonePublic(fence));
}

static ULONG MsmBoLastFenceFast(A740_BO *Bo)
{
    ULONG fence;
    if (Bo == NULL) {
        return 0u;
    }
    fence = Bo->LastFence;
    if (Bo->OwnerAsid != 0u) {
        ULONG asFence = HwAsidLastFence(Bo->OwnerAsid);
        if (asFence != 0u && (fence == 0u || (LONG)(asFence - fence) > 0)) {
            fence = asFence;
        }
    }
    for (ULONG i = 0u; i < A740_BO_MAX_ACTIVE_ASIDS; i++) {
        USHORT asid = (USHORT)InterlockedCompareExchange(&Bo->ActiveAsids[i], 0, 0);
        if (asid != 0u) {
            ULONG asFence = HwAsidLastFence(asid);
            if (asFence != 0u && (fence == 0u || (LONG)(asFence - fence) > 0)) {
                fence = asFence;
            }
        }
    }
    return fence;
}

/* Lazy KernelVa mapping for WDDM scanout/Blt BOs only (avoids burning 1.4+ GB of Kernel System PTEs
 * on pure-GPU textures/shaders/buffers that the kernel never accesses via CPU).
 * VidMm-backed BOs must use MsmBoPinKernelVa()/MsmBoUnpinKernelVa() so dxgmms2 eviction waits
 * until CPU access finishes before unmapping KernelVa. */
PVOID MsmBoMapKernelVa(A740_BO *Bo)
{
    PVOID kva;
    if (Bo == NULL) {
        return NULL;
    }
    if (Bo->VidMmBacked) {
        return NULL;
    }
    kva = InterlockedCompareExchangePointer((PVOID volatile *)&Bo->KernelVa, NULL, NULL);
    if (kva != NULL) {
        return kva;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return NULL;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (Bo->Evicted || Bo->EvictBusy) {
        if (!NT_SUCCESS(BoEnsureResidentLocked(Bo))) {
            KeReleaseMutex(&g_BoLock, FALSE);
            return NULL;
        }
    }
    kva = Bo->KernelVa;
    if (kva == NULL && Bo->Mdl != NULL) {
        kva = MmMapLockedPagesSpecifyCache(Bo->Mdl, KernelMode,
                                           BoIsWc(Bo) ? MmWriteCombined : MmCached,
                                           NULL, FALSE,
                                           NormalPagePriority | MdlMappingNoExecute);
        if (kva != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&Bo->KernelVa, kva);
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return kva;
}

PVOID MsmBoPinKernelVa(A740_BO *Bo)
{
    PVOID kva = NULL;
    if (Bo == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return NULL;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (Bo->VidMmBacked) {
        if (Bo->VidMmPaging || !Bo->VidMmResident || Bo->Mdl == NULL) {
            KeReleaseMutex(&g_BoLock, FALSE);
            return NULL;
        }
    } else if (Bo->Evicted || Bo->EvictBusy) {
        if (!NT_SUCCESS(BoEnsureResidentLocked(Bo))) {
            KeReleaseMutex(&g_BoLock, FALSE);
            return NULL;
        }
    }
    kva = Bo->KernelVa;
    if (kva == NULL && Bo->Mdl != NULL) {
        kva = MmMapLockedPagesSpecifyCache(Bo->Mdl, KernelMode,
                                           BoIsWc(Bo) ? MmWriteCombined : MmCached,
                                           NULL, FALSE,
                                           NormalPagePriority | MdlMappingNoExecute);
        if (kva != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&Bo->KernelVa, kva);
        }
    }
    if (kva != NULL) {
        BoPinLocked(Bo);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return kva;
}

VOID MsmBoUnpinKernelVa(A740_BO *Bo)
{
    if (Bo == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    BoUnpinLocked(Bo);
    KeReleaseMutex(&g_BoLock, FALSE);
}

A740_BO *MsmBoCreate(SIZE_T Size)
{
    struct drm_msm_gem_new n;
    A740_BO *bo = NULL;

    if (!HwStart()) {
        return NULL;
    }
    RtlZeroMemory(&n, sizeof(n));
    n.size = Size;
    n.flags = MSM_BO_WC;
    if (NT_SUCCESS(GemNew(&n, NULL))) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        bo = BoGet(n.handle);
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    return bo;
}

A740_BO *MsmBoCreateContiguous(SIZE_T Size)
{
    A740_BO *bo;
    A740_BO_VMA *vma;
    A740_AS *as;
    PMDL mdl;
    PVOID kva = NULL;
    ULONGLONG iova;
    SIZE_T sz = ROUND_TO_PAGES(Size);

    if (!HwStart() || sz == 0 || sz > (64ULL * 1024ULL * 1024ULL)) {
        return MsmBoCreate(Size);
    }
    as = HwDefaultAs();
    if (as == NULL) return NULL;

    mdl = TgAllocContiguousMdl(sz, &kva);
    if (mdl == NULL) {
        return MsmBoCreate(Size); /* graceful fallback when <4GB RAM is fragmented */
    }
    HwAsAddRef(as);
    iova = HwAsVaAlloc(as, sz);
    if (iova == 0ULL || !NT_SUCCESS(HwAsMapMdl(as, iova, mdl, sz, FALSE, FALSE))) {
        if (iova != 0ULL) HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return MsmBoCreate(Size);
    }

    bo = (A740_BO *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*bo), A740_POOL_TAG);
    vma = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*vma), A740_POOL_TAG);
    if (bo == NULL || vma == NULL) {
        if (bo != NULL) ExFreePoolWithTag(bo, A740_POOL_TAG);
        if (vma != NULL) ExFreePoolWithTag(vma, A740_POOL_TAG);
        HwAsUnmap(as, iova, sz);
        HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return NULL;
    }

    InitializeListHead(&bo->Maps);
    InitializeListHead(&bo->Vmas);
    InitializeListHead(&bo->VmBinds);
    InitializeListHead(&bo->Owners);
    BoInitEvents(bo);
    bo->Size = sz;
    bo->Flags = MSM_BO_WC;
    bo->Madv = MSM_MADV_WILLNEED;
    bo->Refs = 1;
    bo->Contiguous = TRUE;
    bo->OwnerAsid = HwAsId(as);
    bo->Mdl = mdl;
    bo->KernelVa = kva;
    bo->Iova = iova;
    bo->PrimaryAs = as;
    bo->LastUsed100ns = A740Time100ns();
    vma->As = as;
    vma->Iova = iova;
    vma->Softpinned = FALSE;
    vma->PtesMapped = TRUE;
    InsertTailList(&bo->Vmas, &vma->Link);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (!BoPublishLocked(bo, NULL)) {
        KeReleaseMutex(&g_BoLock, FALSE);
        ExFreePoolWithTag(vma, A740_POOL_TAG);
        ExFreePoolWithTag(bo, A740_POOL_TAG);
        HwAsUnmap(as, iova, sz);
        HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return NULL;
    }
    BoAccountAddLocked(bo->OwnerAsid, bo->Size);
    KeReleaseMutex(&g_BoLock, FALSE);
    return bo;
}

VOID MsmResetSubmissionState(VOID)
{
    PLIST_ENTRY e;
    ULONG cleared = 0;

    /* g_HwLock -> g_BoLock, before opening the runtime gate. Submission
     * and fence waits release g_BoLock before taking g_HwLock. The GPU
     * address spaces and their page tables survive S4 and recovery. */
    NT_ASSERT(!HwReady());
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
        A740_BO *bo = CONTAINING_RECORD(e, A740_BO, Link);
        BoClearWsiLocked(bo);
        bo->LastFence = bo->ConsumerFence = bo->PresentedDwmSubmitSeq = 0u;
        bo->LastRing = ~0u;
        InterlockedExchange(&bo->LastWriteFence, 0);
        cleared++;
    }
    for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
        g_SubmitQueues[qi].LastFence = 0u;
        g_SubmitQueues[qi].LastQueueTag = 0u;
    }
    g_LastSubmitOwner = NULL;
    KeReleaseMutex(&g_BoLock, FALSE);
    LogPrint("msm: post-recovery BO state refreshed (bos=%u, TTBR0 pagetables preserved)\n", cleared);
}

VOID MsmClearAllMdssIovas(VOID)
{
    PLIST_ENTRY e;
    ULONG cleared = 0u;

    if (g_Bos.Flink == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
        A740_BO *bo = CONTAINING_RECORD(e, A740_BO, Link);
        if (InterlockedExchange((LONG volatile *)&bo->MdssIova, 0) != 0) {
            cleared++;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    if (cleared > 0u) {
        LogPrint("msm: cleared %u cached MDSS Stage-1 IOVAs for S4 power-down\n", cleared);
    }
}

/* ---- WDDM 2.7 VidMm (dxgmms2) BO lifecycle bridge ---- */
BOOLEAN MsmWantWcForVidMm(SIZE_T AlignedSize, ULONG GemFlags, BOOLEAN IsCritical)
{
    BOOLEAN scanoutHint = MsmHasScanoutHint(PsGetCurrentThreadId());
    BOOLEAN seenHint = (InterlockedCompareExchange(&g_SeenScanoutHint, 0, 0) != 0);
    return (BOOLEAN)(((GemFlags & MSM_BO_SCANOUT) != 0u) ||
                     DispNeedsWcScanout(AlignedSize, scanoutHint, seenHint, IsCritical));
}

A740_BO *MsmBoAcquireVidMmShell(ULONG Handle, SIZE_T ExpectedSize, A740_ALLOCATION *Backing)
{
    A740_BO *bo = NULL;

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    bo = BoGet(Handle);
    if (bo != NULL && bo->VidMmBacked && !bo->VidMmBackingAlloc && bo->Mdl == NULL &&
        Backing != NULL && Backing->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO &&
        bo->Madv != __MSM_MADV_PURGED && bo->Size == ExpectedSize) {
        bo->VidMmBackingAlloc = Backing;
        bo->Refs++;
    } else {
        bo = NULL;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return bo;
}

VOID MsmBoDetachVidMmShell(A740_BO *Bo, A740_ALLOCATION *Backing)
{
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    NT_ASSERT(Bo->VidMmBackingAlloc == Backing);
    if (Bo->VidMmBackingAlloc == Backing) {
        NT_ASSERT(!Bo->VidMmPaging && !Bo->VidMmResident && Bo->Mdl == NULL);
        Bo->VidMmBackingAlloc = NULL;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
}

/* The allocation holds its BO reference until the last callback completes.
 * VidMmLock serializes page changes. Exclude new users under g_BoLock and
 * wait outside it so Submit can publish its fence and release its last pin. */
/* BuildPagingBuffer has no legal way to report a busy GPU: dxgmms2 answers any
 * such status with bugcheck 0x10E(0xB). A timed-out drain has usually just
 * reset the GPU, which retires every old fence, yet still reports the timeout.
 * Drain again until the BO is proven idle. VidMmPaging stays set in between so
 * no new user gets in. Never unmap a BO that is not idle: when the limit is
 * reached the error is returned as before. */
#define MSM_VIDMM_DRAIN_TRIES 40u
#define MSM_VIDMM_DRAIN_TICKS (20000ULL * 10000ULL)
static NTSTATUS VidMmBeginPagingLocked(A740_BO *Bo)
{
    NT_ASSERT(!Bo->VidMmPaging);
    Bo->VidMmPaging = TRUE;
    ULONGLONG start = A740Time100ns();
    NTSTATUS st;
    for (ULONG tries = 1;; ++tries) {
        ULONGLONG deadline = A740Time100ns() + MSM_BO_IDLE_TICKS;
        st = Bo->VidMmResident ? BoDrainAccessLocked(Bo, NULL, deadline, TRUE) :
                                 BoDrainPinsLocked(Bo, deadline);
        ULONGLONG spent = A740Time100ns() - start;
        if (NT_SUCCESS(st)) {
            if (tries > 1u)
                LogPrint("msm: vidmm drain h=%u idle after %u tries (%llu ms)\n",
                         Bo->Handle, tries, spent / 10000ULL);
            break;
        }
        LogPrint("msm: vidmm drain h=%u try %u failed 0x%08x (%llu ms, pins=%u)\n",
                 Bo->Handle, tries, st, spent / 10000ULL, Bo->SubmitPins);
        if (tries >= MSM_VIDMM_DRAIN_TRIES || spent >= MSM_VIDMM_DRAIN_TICKS) break;
        /* The first retry is immediate; later ones let a reset or power
         * transition on another thread finish. */
        if (tries > 1u) {
            KeReleaseMutex(&g_BoLock, FALSE);
            MsmSleepUs(100000u);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        }
    }
    if (!NT_SUCCESS(st)) Bo->VidMmPaging = FALSE;
    return st;
}

/* All new VMA and VM_BIND users check VidMmPaging. Callers hold g_VmBindLock
 * outside g_BoLock so VM_BIND lists remain stable across lock drops, and hold
 * a pin so GEM_CLOSE/teardown cannot detach or reuse an IOVA. Publish PTE state
 * only under g_BoLock. */
static NTSTATUS VidMmSetMappingsLocked(A740_BO *Bo, PMDL Mdl, ULONG *Changed)
{
    A740_BO_VMA *batch[32];
    A740_BO_VMBIND *vbBatch[32];
    PLIST_ENTRY next = Bo->Vmas.Flink;
    PLIST_ENTRY vbNext = Bo->VmBinds.Flink;
    BOOLEAN map = (Mdl != NULL);
    BOOLEAN ro = (Bo->Flags & MSM_BO_GPU_READONLY) != 0u;
    BOOLEAN coherent = !BoIsWc(Bo);
    NTSTATUS st = STATUS_SUCCESS;
    NT_ASSERT(Bo->VidMmPaging && Bo->SubmitPins);
    *Changed = 0;
    while (next != &Bo->Vmas) {
        ULONG count = 0, done = 0;
        while (next != &Bo->Vmas && count < RTL_NUMBER_OF(batch)) {
            A740_BO_VMA *v = CONTAINING_RECORD(next, A740_BO_VMA, Link);
            next = next->Flink;
            if (v->PtesMapped != map) batch[count++] = v;
        }
        if (!count) continue;
        KeReleaseMutex(&g_BoLock, FALSE);
        for (; done < count; ++done) {
            A740_BO_VMA *v = batch[done];
            if (map) {
                st = HwAsMapMdl(v->As, v->Iova, Mdl, Bo->Size, ro, coherent);
                if (!NT_SUCCESS(st)) break;
            } else {
                HwAsUnmap(v->As, v->Iova, Bo->Size);
            }
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0; i < done; ++i) batch[i]->PtesMapped = map;
        *Changed += done;
        if (!NT_SUCCESS(st)) return st;
    }
    while (vbNext != &Bo->VmBinds) {
        ULONG count = 0, done = 0;
        while (vbNext != &Bo->VmBinds && count < RTL_NUMBER_OF(vbBatch)) {
            A740_BO_VMBIND *vb = CONTAINING_RECORD(vbNext, A740_BO_VMBIND, Link);
            vbNext = vbNext->Flink;
            if (vb->PtesMapped != map) vbBatch[count++] = vb;
        }
        if (!count) continue;
        KeReleaseMutex(&g_BoLock, FALSE);
        for (; done < count; ++done) {
            A740_BO_VMBIND *vb = vbBatch[done];
            if (map) {
                st = HwAsMapMdlSubrange(vb->As, vb->Iova, Mdl, vb->ObjOffset, vb->Range,
                                       vb->ReadOnly, coherent);
                if (!NT_SUCCESS(st)) break;
            } else {
                HwAsUnmap(vb->As, vb->Iova, vb->Range);
            }
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0; i < done; ++i) vbBatch[i]->PtesMapped = map;
        *Changed += done;
        if (!NT_SUCCESS(st)) break;
    }
    return st;
}

NTSTATUS MsmBoVidMmCommitPages(A740_BO *Bo, A740_ALLOCATION *Backing, PMDL Mdl)
{
    NTSTATUS st;
    ULONG mapped;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);
    VmBindLockAcquire();
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (!Backing || Bo->VidMmBackingAlloc != Backing) {
        st = STATUS_INVALID_HANDLE;
        goto out;
    }
    if (!Mdl || (Bo->VidMmResident && Bo->Mdl != Mdl)) {
        st = STATUS_INVALID_PARAMETER;
        goto out;
    }
    if (Bo->VidMmResident) {
        st = STATUS_SUCCESS;
        goto out;
    }
    st = VidMmBeginPagingLocked(Bo);
    if (!NT_SUCCESS(st)) goto out;

    BoPinLocked(Bo);
    st = VidMmSetMappingsLocked(Bo, Mdl, &mapped);
    if (!NT_SUCCESS(st)) {
        /* Undo every completed batch, including the partial last batch. */
        ULONG undone;
        (void)VidMmSetMappingsLocked(Bo, NULL, &undone);
        NT_ASSERT(undone == mapped);
        Bo->VidMmPaging = FALSE;
        BoUnpinLocked(Bo);
        goto out;
    }
    Bo->Mdl = Mdl;
    Bo->VidMmResident = TRUE;
    Bo->VidMmPaging = FALSE;
    BoUnpinLocked(Bo);
    Bo->LastUsed100ns = A740Time100ns();
    g_VidMmResidentBytes += Bo->Size;
    if (++g_VidMmCommitCount <= 24u || (g_VidMmCommitCount % 128u) == 0u)
        LogPrint("msm: vidmm commit #%u h=%u (%llu KB, vmas=%u, vidmmRes=%llu KB)\n",
                 g_VidMmCommitCount, Bo->Handle, (ULONGLONG)Bo->Size / 1024ULL, mapped,
                 g_VidMmResidentBytes / 1024ULL);
out:
    KeReleaseMutex(&g_BoLock, FALSE);
    VmBindLockRelease();
    return st;
}

NTSTATUS MsmBoVidMmEvictPages(A740_BO *Bo, A740_ALLOCATION *Backing)
{
    NTSTATUS st = STATUS_SUCCESS;
    ULONG unmapped;
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);
    VmBindLockAcquire();
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (!Backing || Bo->VidMmBackingAlloc != Backing) {
        st = STATUS_INVALID_HANDLE;
        goto out;
    }
    if (!Bo->VidMmResident) goto out;
    st = VidMmBeginPagingLocked(Bo);
    if (!NT_SUCCESS(st)) goto out;
    BoPinLocked(Bo);
    (void)VidMmSetMappingsLocked(Bo, NULL, &unmapped);
    if (Bo->KernelVa) MmUnmapLockedPages(Bo->KernelVa, Bo->Mdl);
    Bo->KernelVa = NULL;
    Bo->Mdl = NULL;
    Bo->VidMmResident = FALSE;
    Bo->VidMmPaging = FALSE;
    BoUnpinLocked(Bo);
    NT_ASSERT(g_VidMmResidentBytes >= Bo->Size);
    g_VidMmResidentBytes -= Bo->Size;
    if (++g_VidMmEvictCount <= 24u || (g_VidMmEvictCount % 128u) == 0u)
        LogPrint("msm: vidmm evict #%u h=%u (%llu KB, vidmmRes=%llu KB)\n",
                 g_VidMmEvictCount, Bo->Handle, (ULONGLONG)Bo->Size / 1024ULL,
                 g_VidMmResidentBytes / 1024ULL);
out:
    KeReleaseMutex(&g_BoLock, FALSE);
    VmBindLockRelease();
    return st;
}
