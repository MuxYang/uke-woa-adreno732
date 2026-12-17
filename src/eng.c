/*
 * eng.c - Async WDDM 2.4 Paging, Blt/Fill & 120 Hz Scanout Worker Engine (Adreno 740 KMD)
 */
#include "adreno740.h"
#include "a740_busy.h"
#include "eng_blt_fast.h"

typedef struct _ENG_ITEM {
    LIST_ENTRY    Link;
    LARGE_INTEGER SubmitQpc;
    ULONG         NodeOrdinal;
    ULONG         Fence;
    ULONG         Bytes;
    ULONG         Prio;
    BOOLEAN       IsPaging;
    BOOLEAN       IsPreempt;
    BOOLEAN       IsStatic;
    A740_TELEMETRY Telemetry;
    UCHAR         Cmds[1];
} ENG_ITEM;

C_ASSERT(FIELD_OFFSET(ENG_ITEM, Cmds) % TYPE_ALIGNMENT(A740_CMD) == 0);

static LIST_ENTRY       g_NodeQueues[A740_NUM_NODES];
static ULONG            g_NodeHighPrioCount[A740_NUM_NODES];
static KSPIN_LOCK       g_QueueLock;
static KEVENT           g_Kick;
static KEVENT           g_Stop;
static KEVENT           g_PerfWake;
static PKTHREAD         g_Thread = NULL;

#define ENG_BLT_HELPERS 3u
typedef struct _ENG_BLT_JOB {
    PUCHAR       DstBase;
    const UCHAR *SrcBase;
    ULONG        DstPitch;
    ULONG        SrcPitch;
    ULONG        TotalBands;
    LONGLONG     Left;
    LONGLONG     Dx;
    LONGLONG     Dy;
    LONGLONG     Width;
    LONGLONG     Top;
    LONGLONG     Bottom;
    BOOLEAN      SwapRb;
    BOOLEAN      ForceOpaque;
} ENG_BLT_JOB;
static KEVENT           g_BltStop;
static KEVENT           g_BltKick[ENG_BLT_HELPERS];
static KEVENT           g_BltDone[ENG_BLT_HELPERS];
static PKTHREAD         g_BltWorkers[ENG_BLT_HELPERS];
static ULONG            g_BltWorkerCount = 0u;
static ENG_BLT_JOB      g_BltJob;

static A740_FENCE_DONE  g_Done = NULL;
static PVOID            g_DoneCtx = NULL;
static volatile LONG    g_ScanKick = 0;
static volatile LONG    g_FStatePending = -1;
static ENG_ITEM         g_PreemptSlots[8];
static ENG_ITEM         g_RenderSlots[32];

static ENG_ITEM *DequeueHighestPrioLocked(VOID)
{
    ULONG bestNode = A740_NUM_NODES;
    ULONG bestPrio = 0xFFFFFFFFu;

    /* Schedule across WDDM nodes by priority while strictly preserving FIFO
     * submission order WITHIN each NodeOrdinal. WDDM dxgmms2 requires
     * SubmissionFenceId completions on a given node to be strictly monotonic;
     * executing a high-priority Flip/ContextSwitch packet ahead of an earlier
     * 3D packet on the same node causes BugCheck 0x119 (1, INVALID_FENCE_ID).
     * Priority inheritance boosts a node whose queue contains any Prio==0 or
     * Preempt item so its FIFO head drains ahead of lower-priority nodes. */
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (IsListEmpty(&g_NodeQueues[n])) {
            continue;
        }
        ENG_ITEM *head = CONTAINING_RECORD(g_NodeQueues[n].Flink, ENG_ITEM, Link);
        ULONG effPrio;
        if (head->IsPreempt) {
            effPrio = 0u;
        } else if (g_NodeHighPrioCount[n] > 0u) {
            effPrio = 1u;
        } else {
            effPrio = head->Prio + 2u;
        }
        if (effPrio < bestPrio) {
            bestPrio = effPrio;
            bestNode = n;
        }
    }
    if (bestNode >= A740_NUM_NODES) {
        return NULL;
    }
    ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[bestNode]), ENG_ITEM, Link);
    if ((it->IsPreempt || it->Prio == 0u) && g_NodeHighPrioCount[bestNode] > 0u) {
        g_NodeHighPrioCount[bestNode]--;
    }
    return it;
}

static BOOLEAN AllQueuesEmptyLocked(VOID)
{
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (!IsListEmpty(&g_NodeQueues[n])) {
            return FALSE;
        }
    }
    return TRUE;
}

static VOID PurgeNodeNonPreemptLocked(ULONG Node, PLIST_ENTRY ToFree)
{
    PLIST_ENTRY cur = g_NodeQueues[Node].Flink;
    while (cur != &g_NodeQueues[Node]) {
        PLIST_ENTRY next = cur->Flink;
        ENG_ITEM *q = CONTAINING_RECORD(cur, ENG_ITEM, Link);
        if (!q->IsPreempt) {
            RemoveEntryList(cur);
            if (q->Prio == 0u && g_NodeHighPrioCount[Node] > 0u) {
                g_NodeHighPrioCount[Node]--;
            }
            if (q->IsStatic) {
                q->IsStatic = FALSE;
            } else {
                InsertTailList(ToFree, &q->Link);
            }
        }
        cur = next;
    }
}

static VOID FreePurgedList(PLIST_ENTRY ToFree)
{
    while (!IsListEmpty(ToFree)) {
        ENG_ITEM *q = CONTAINING_RECORD(RemoveHeadList(ToFree), ENG_ITEM, Link);
        ExFreePoolWithTag(q, A740_POOL_TAG);
    }
}

static PUCHAR View(A740_ALLOCATION *Al, ULONG Seg, ULONGLONG Addr, PMDL *Tmp)
{
    PUCHAR p = AllocPixels(Al);

    *Tmp = NULL;
    if (p == NULL && Al != NULL && Seg == 1u) {
        p = (PUCHAR)GartMapVa(Addr, Al->Size, Tmp);
    }
    return p;
}

static BOOLEAN IsRgba32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == D3DDDIFMT_A8B8G8R8 || Fmt == D3DDDIFMT_X8B8G8R8);
}

static BOOLEAN IsBgra32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == 0u || Fmt == D3DDDIFMT_A8R8G8B8 || Fmt == D3DDDIFMT_X8R8G8B8);
}

static VOID EngBltCopyBand(const ENG_BLT_JOB *Job, LONGLONG Y0, LONGLONG Y1)
{
    for (LONGLONG y = Y0; y < Y1; y++) {
        PUCHAR dstRow = Job->DstBase + (SIZE_T)y * Job->DstPitch + (SIZE_T)Job->Left * 4u;
        const UCHAR *srcRow = Job->SrcBase + (SIZE_T)(y + Job->Dy) * Job->SrcPitch + (SIZE_T)(Job->Left + Job->Dx) * 4u;
        a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                          Job->Width, Job->SwapRb ? 1 : 0, Job->ForceOpaque ? 1 : 0);
    }
}

static KSTART_ROUTINE EngBltWorkerThread;
static VOID EngBltWorkerThread(PVOID Ctx)
{
    ULONG idx = (ULONG)(ULONG_PTR)Ctx;
    PVOID objs[2] = { &g_BltKick[idx], &g_BltStop };
    NTSTATUS st;

    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        int64_t y0 = 0, y1 = 0;
        a740_blt_band_range(g_BltJob.Top, g_BltJob.Bottom, idx + 1u, g_BltJob.TotalBands, &y0, &y1);
        EngBltCopyBand(&g_BltJob, (LONGLONG)y0, (LONGLONG)y1);
        KeSetEvent(&g_BltDone[idx], IO_VIDEO_INCREMENT, FALSE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID Blt(const A740_CMD *C)
{
    PMDL ms = NULL, md = NULL;
    PUCHAR s, d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;
    LONGLONG dx = (LONGLONG)C->SrcRect.left - (LONGLONG)C->DstRect.left;
    LONGLONG dy = (LONGLONG)C->SrcRect.top - (LONGLONG)C->DstRect.top;
    BOOLEAN swapRb;
    BOOLEAN forceOpaque;
    BOOLEAN sameAlloc;

    if (C->Src == NULL || C->Dst == NULL) {
        return;
    }
    if (C->Src->Bo != NULL) {
        ULONG waitFence = MsmPresentFence(C->Src);
        if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
            (void)HwWaitFenceEx(waitFence, 250u, FALSE);
        }
    }
    s = View(C->Src, C->SrcSeg, C->SrcAddr, &ms);
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (s == NULL || d == NULL || C->Src->Desc.pitch < 4u || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(s, ms);
        GartUnmapVa(d, md);
        return;
    }
    swapRb = (BOOLEAN)((IsRgba32Format(C->Src->Desc.format) && IsBgra32Format(C->Dst->Desc.format)) ||
                       (IsBgra32Format(C->Src->Desc.format) && IsRgba32Format(C->Dst->Desc.format)));
    forceOpaque = (BOOLEAN)(C->Dst->Desc.format == D3DDDIFMT_X8R8G8B8 ||
                            C->Dst->Desc.format == D3DDDIFMT_X8B8G8R8);
    sameAlloc = (BOOLEAN)(C->Src == C->Dst ||
                          (C->Src->Bo != NULL && C->Src->Bo == C->Dst->Bo));
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG srcMaxW = (LONG)C->Src->Desc.width;
        LONG srcMaxH = (LONG)C->Src->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG srcPitchW = (LONG)(C->Src->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        LONG srcSizeH = (LONG)(C->Src->Size / C->Src->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (srcPitchW < srcMaxW) srcMaxW = srcPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;
        if (srcSizeH < srcMaxH) srcMaxH = srcSizeH;

        for (i = 0; i < n; i++) {
            const RECT *rr = C->NumRects ? &C->Payload.Rects[i] : &C->DstRect;
            LONGLONG left = rr->left, top = rr->top, right = rr->right, bottom = rr->bottom;
            LONGLONG w, h;

            if (left < 0) left = 0;
            if (top < 0) top = 0;
            if (right > dstMaxW) right = dstMaxW;
            if (bottom > dstMaxH) bottom = dstMaxH;
            if (left + dx < 0) left = -dx;
            if (top + dy < 0) top = -dy;
            if (right + dx > srcMaxW) right = srcMaxW - dx;
            if (bottom + dy > srcMaxH) bottom = srcMaxH - dy;
            w = right - left;
            h = bottom - top;
            if (w <= 0 || h <= 0) {
                continue;
            }
            if (sameAlloc && dx == 0 && dy == 0 && !swapRb && !forceOpaque) {
                continue;
            }
            if (!sameAlloc && g_BltWorkerCount > 0u &&
                h >= A740_BLT_PARALLEL_MIN_ROWS &&
                w * h >= A740_BLT_PARALLEL_MIN_PIXELS) {
                PVOID doneObjs[ENG_BLT_HELPERS];
                ULONG k;
                int64_t y0 = 0, y1 = 0;

                g_BltJob.DstBase = d;
                g_BltJob.SrcBase = s;
                g_BltJob.DstPitch = C->Dst->Desc.pitch;
                g_BltJob.SrcPitch = C->Src->Desc.pitch;
                g_BltJob.TotalBands = g_BltWorkerCount + 1u;
                g_BltJob.Left = left;
                g_BltJob.Dx = dx;
                g_BltJob.Dy = dy;
                g_BltJob.Width = w;
                g_BltJob.Top = top;
                g_BltJob.Bottom = bottom;
                g_BltJob.SwapRb = swapRb;
                g_BltJob.ForceOpaque = forceOpaque;
                KeMemoryBarrier();
                for (k = 0u; k < g_BltWorkerCount; k++) {
                    doneObjs[k] = &g_BltDone[k];
                    KeResetEvent(&g_BltDone[k]);
                    KeSetEvent(&g_BltKick[k], IO_VIDEO_INCREMENT, FALSE);
                }
                a740_blt_band_range(top, bottom, 0u, g_BltWorkerCount + 1u, &y0, &y1);
                EngBltCopyBand(&g_BltJob, (LONGLONG)y0, (LONGLONG)y1);
                (void)KeWaitForMultipleObjects(g_BltWorkerCount, doneObjs, WaitAll,
                                               Executive, KernelMode, FALSE, NULL, NULL);
            } else if (sameAlloc && dy < 0) {
                for (LONGLONG y = bottom - 1; y >= top; y--) {
                    PUCHAR dstRow = d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u;
                    const UCHAR *srcRow = s + (SIZE_T)(y + dy) * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u;
                    a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                                      w, swapRb ? 1 : 0, forceOpaque ? 1 : 0);
                }
            } else if (sameAlloc && dy == 0 && dx < 0) {
                const ULONG or32 = forceOpaque ? 0xFF000000u : 0u;
                for (LONGLONG y = top; y < bottom; y++) {
                    PULONG dstRow = (PULONG)(d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u);
                    const ULONG *srcRow = (const ULONG *)(s + (SIZE_T)y * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u);
                    for (LONGLONG x = w - 1; x >= 0; x--) {
                        dstRow[x] = a740_blt_swizzle_px(srcRow[x], swapRb ? 1 : 0, or32);
                    }
                }
            } else {
                for (LONGLONG y = top; y < bottom; y++) {
                    PUCHAR dstRow = d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u;
                    const UCHAR *srcRow = s + (SIZE_T)(y + dy) * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u;
                    a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                                      w, swapRb ? 1 : 0, forceOpaque ? 1 : 0);
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Payload.Rects : &C->DstRect, n);
    GartUnmapVa(s, ms);
    GartUnmapVa(d, md);
}

static VOID Fill(const A740_CMD *C)
{
    PMDL md = NULL;
    PUCHAR d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;

    if (C->Dst == NULL) {
        return;
    }
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (d == NULL || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(d, md);
        return;
    }
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;

        for (i = 0; i < n; i++) {
            RECT r = C->NumRects ? C->Payload.Rects[i] : C->DstRect;
            if (r.left < 0) r.left = 0;
            if (r.top < 0) r.top = 0;
            if (r.right > dstMaxW) r.right = dstMaxW;
            if (r.bottom > dstMaxH) r.bottom = dstMaxH;
            for (LONG y = r.top; y < r.bottom; y++) {
                PULONG row = (PULONG)(d + (SIZE_T)y * C->Dst->Desc.pitch);
                for (LONG x = r.left; x < r.right; x++) {
                    row[x] = C->Color;
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Payload.Rects : &C->DstRect, n);
    GartUnmapVa(d, md);
}

static VOID PagingFill(const A740_CMD *C)
{
    A740_BO *pinnedBo = NULL;
    PULONG d = NULL;
    SIZE_T i, n = C->Bytes / 4u;

    if (C->Dst == NULL) {
        return;
    }
    if (C->Dst->Bo != NULL) {
        if ((ULONGLONG)C->Dst->Desc.bo_offset >= (ULONGLONG)C->Dst->Bo->Size) {
            return;
        }
        PVOID kva = MsmBoPinKernelVa(C->Dst->Bo);
        if (kva == NULL) {
            return;
        }
        pinnedBo = C->Dst->Bo;
        d = (PULONG)((PUCHAR)kva + C->Dst->Desc.bo_offset);
    } else {
        d = (PULONG)AllocPixels(C->Dst);
        if (d == NULL) {
            return;
        }
    }
    if (n * 4u > C->Dst->Size) {
        n = C->Dst->Size / 4u;
    }
    for (i = 0; i < n; i++) {
        d[i] = C->Color;
    }
    if (pinnedBo != NULL) {
        MsmBoUnpinKernelVa(pinnedBo);
    }
}

static VOID Execute(const ENG_ITEM *It)
{
    ULONG off;

    for (off = 0; off + sizeof(A740_CMD) <= It->Bytes; off += (ULONG)sizeof(A740_CMD)) {
        const A740_CMD *c = (const A740_CMD *)(It->Cmds + off);
        switch (c->Op) {
        case A740_CMD_BLT:
            Blt(c);
            break;
        case A740_CMD_FILL:
            Fill(c);
            break;
        case A740_CMD_PG_FILL:
            PagingFill(c);
            break;
        default:
            break;
        }
    }
}

/* A TELM packet covers work submitted through the private GEM escape.
 * Count the time already visible on Node 0, including any live fence
 * wait. Only the measured, unreported part needs a timer. */
static VOID EngReportTelemetry(const ENG_ITEM *Item, LONGLONG LastDoneQpc, PEX_TIMER Timer)
{
    ULONG budget = HwClaimTelemetryUs(Item->Telemetry, &g_PerfWake);
    if (budget == 0u) return;

    LARGE_INTEGER freq;
    LONGLONG now = KeQueryPerformanceCounter(&freq).QuadPart;
    LONGLONG start = max(LastDoneQpc, Item->SubmitQpc.QuadPart);
    ULONGLONG counted = (ULONGLONG)(now - start) * 1000000ULL / (ULONGLONG)freq.QuadPart;
    ULONG remaining = A740BusyUnusedUs(budget, counted);
    if (remaining == 0u) return;

    LONG adjustment = (LONG)remaining;
    if (remaining >= A740_TELEMETRY_MIN_TIMER_US && !KeReadStateEvent(&g_PerfWake) &&
        !KeReadStateEvent(&g_Kick)) {
        /* Wait on the timer itself. No stale callback can signal the
         * next packet after a concurrent flip cancels this one. */
        PVOID objects[] = { &g_PerfWake, &g_Kick, Timer };
        ExSetTimer(Timer, -((LONGLONG)remaining * 10LL), 0LL, NULL);
        (void)KeWaitForMultipleObjects(RTL_NUMBER_OF(objects), objects, WaitAny,
                                       Executive, KernelMode, FALSE, NULL, NULL);
        (void)ExCancelTimer(Timer, NULL);
        LONGLONG end = KeQueryPerformanceCounter(NULL).QuadPart;
        ULONGLONG spent = (ULONGLONG)(end - now) * 1000000ULL / (ULONGLONG)freq.QuadPart;
        adjustment -= (LONG)min(spent, (ULONGLONG)remaining + A740_PID_MAX_ADVANCE_US);
    }
    if (adjustment != 0) HwAdjustTelemetryUs(Item->Telemetry, adjustment);
}

/* The sole consumer resets the wake events under the queue lock before
 * checking work. Producers either win this check or signal the armed wait.
 * The worker always drains all queues and handles scanout and power before
 * returning to its outer wait, including when the timer consumes a kick. */
static BOOLEAN EngArmTelemetryLocked(const ENG_ITEM *Item)
{
    if (Item->IsPreempt || Item->Prio == 0u ||
        !A740IsTelemetry(Item->NodeOrdinal, Item->Bytes, Item->IsPaging, Item->Telemetry.Pid))
        return FALSE;
    KeResetEvent(&g_PerfWake);
    KeResetEvent(&g_Kick);
    return AllQueuesEmptyLocked() && !KeReadStateEvent(&g_Stop) &&
           InterlockedCompareExchange(&g_ScanKick, 0, 0) == 0 &&
           InterlockedCompareExchange(&g_FStatePending, 0, 0) < 0;
}

static KSTART_ROUTINE EngThread;
static VOID EngThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_Kick, &g_Stop };
    PEX_TIMER timer = (PEX_TIMER)Ctx;
    LONGLONG lastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    KIRQL irql;
    NTSTATUS st;

    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        for (;;) {
            ENG_ITEM *it = NULL;
            KeAcquireSpinLock(&g_QueueLock, &irql);
            it = DequeueHighestPrioLocked();
            BOOLEAN report = it != NULL && EngArmTelemetryLocked(it);
            KeReleaseSpinLock(&g_QueueLock, irql);
            if (it == NULL) {
                break;
            }
            if (it->IsPreempt) {
                HwTriggerPreempt(0u);
            } else if (report) {
                EngReportTelemetry(it, lastDoneQpc, timer);
            } else {
                Execute(it);
            }
            g_Done(g_DoneCtx, it->NodeOrdinal, it->Fence, it->IsPreempt);
            if (it->NodeOrdinal == A740_NODE_3D) {
                lastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
            }
            if (it->IsStatic) {
                KeAcquireSpinLock(&g_QueueLock, &irql);
                it->IsStatic = FALSE;
                KeReleaseSpinLock(&g_QueueLock, irql);
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        if (InterlockedExchange(&g_ScanKick, 0)) {
            DispScanoutWork();
        }
        {
            LONG targetF = InterlockedExchange(&g_FStatePending, -1);
            if (targetF >= 0) {
                (void)HwSetPowerFState((UINT)targetF);
            }
        }
        if (st == STATUS_WAIT_1) {
            break;
        }
    }
    ExDeleteTimer(timer, TRUE, TRUE, NULL);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS EngStart(A740_FENCE_DONE Done, PVOID Ctx)
{
    HANDLE th = NULL;
    NTSTATUS st;

    if (g_Thread != NULL) {
        return STATUS_SUCCESS;
    }
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        InitializeListHead(&g_NodeQueues[n]);
        g_NodeHighPrioCount[n] = 0u;
    }
    KeInitializeSpinLock(&g_QueueLock);
    KeInitializeEvent(&g_Kick, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_Stop, NotificationEvent, FALSE);
    KeInitializeEvent(&g_PerfWake, NotificationEvent, FALSE);
    PEX_TIMER timer = ExAllocateTimer(NULL, NULL, EX_TIMER_HIGH_RESOLUTION);
    if (timer == NULL) return STATUS_INSUFFICIENT_RESOURCES;
    g_Done = Done;
    g_DoneCtx = Ctx;
    g_ScanKick = 0;
    g_FStatePending = -1;
    RtlZeroMemory(g_PreemptSlots, sizeof(g_PreemptSlots));
    RtlZeroMemory(g_RenderSlots, sizeof(g_RenderSlots));
    KeInitializeEvent(&g_BltStop, NotificationEvent, FALSE);
    g_BltWorkerCount = 0u;
    for (ULONG k = 0u; k < ENG_BLT_HELPERS; k++) {
        HANDLE wth = NULL;
        PKTHREAD wobj = NULL;
        g_BltWorkers[k] = NULL;
        KeInitializeEvent(&g_BltKick[k], SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BltDone[k], SynchronizationEvent, FALSE);
        if (!NT_SUCCESS(PsCreateSystemThread(&wth, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                             EngBltWorkerThread, (PVOID)(ULONG_PTR)k))) {
            break;
        }
        if (NT_SUCCESS(ObReferenceObjectByHandle(wth, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                 (PVOID *)&wobj, NULL))) {
            g_BltWorkers[k] = wobj;
            g_BltWorkerCount = k + 1u;
        }
        ZwClose(wth);
        if (g_BltWorkers[k] == NULL) {
            break;
        }
    }
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, EngThread, timer);
    if (NT_SUCCESS(st)) {
        st = ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&g_Thread, NULL);
        if (!NT_SUCCESS(st)) {
            KeSetEvent(&g_Stop, IO_NO_INCREMENT, FALSE);
            (void)ZwWaitForSingleObject(th, FALSE, NULL);
            g_Thread = NULL;
        }
        ZwClose(th);
    } else {
        ExDeleteTimer(timer, TRUE, TRUE, NULL);
    }
    if (!NT_SUCCESS(st)) {
        KeSetEvent(&g_BltStop, IO_NO_INCREMENT, FALSE);
        for (ULONG k = 0u; k < g_BltWorkerCount; k++) {
            if (g_BltWorkers[k] != NULL) {
                KeWaitForSingleObject(g_BltWorkers[k], Executive, KernelMode, FALSE, NULL);
                ObDereferenceObject(g_BltWorkers[k]);
                g_BltWorkers[k] = NULL;
            }
        }
        g_BltWorkerCount = 0u;
    }
    return st;
}

VOID EngStop(VOID)
{
    if (g_Thread == NULL) {
        return;
    }
    KeSetEvent(&g_Stop, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeWaitForSingleObject(g_Thread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(g_Thread);
    g_Thread = NULL;
    /* EngThread has exited so no further Blt jobs can be dispatched; now stop Blt helpers cleanly. */
    KeSetEvent(&g_BltStop, IO_NO_INCREMENT, FALSE);
    for (ULONG k = 0u; k < g_BltWorkerCount; k++) {
        if (g_BltWorkers[k] != NULL) {
            KeWaitForSingleObject(g_BltWorkers[k], Executive, KernelMode, FALSE, NULL);
            ObDereferenceObject(g_BltWorkers[k]);
            g_BltWorkers[k] = NULL;
        }
    }
    g_BltWorkerCount = 0u;
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        while (!IsListEmpty(&g_NodeQueues[n])) {
            ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[n]), ENG_ITEM, Link);
            if (it->IsStatic) {
                it->IsStatic = FALSE;
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        g_NodeHighPrioCount[n] = 0u;
    }
    g_FStatePending = -1;
}

static VOID EngEnqueueLocked(ENG_ITEM *Item, ULONG Node, ULONG Bytes, ULONG Fence,
                             BOOLEAN IsPaging, ULONG Ring, A740_TELEMETRY Sample)
{
    Item->SubmitQpc = KeQueryPerformanceCounter(NULL);
    Item->NodeOrdinal = Node;
    Item->Fence = Fence;
    Item->Telemetry = Sample;
    Item->Bytes = Bytes;
    Item->Prio = Ring;
    Item->IsPaging = IsPaging;
    Item->IsPreempt = FALSE;
    InsertTailList(&g_NodeQueues[Node], &Item->Link);
    if (Ring == 0u) g_NodeHighPrioCount[Node]++;
    /* A concurrent TELM (e.g. DWM) cancels timer catch-up, but must not
     * truncate the running shader's fence. All real packets interrupt both. */
    if (Ring == 0u || !A740IsTelemetry(Node, Bytes, IsPaging, Sample.Pid))
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
}

NTSTATUS EngSubmitNodePrioEx(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence,
                             BOOLEAN IsPaging, ULONG Prio, A740_TELEMETRY Sample)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    ULONG ring = A740SchedClampPrio(IsPaging ? 0u : Prio);

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (Bytes == 0u) {
        KeAcquireSpinLock(&g_QueueLock, &irql);
        for (ULONG i = 0; i < RTL_NUMBER_OF(g_RenderSlots); i++) {
            if (!g_RenderSlots[i].IsStatic) {
                it = &g_RenderSlots[i];
                it->IsStatic = TRUE;
                EngEnqueueLocked(it, node, Bytes, Fence, IsPaging, ring, Sample);
                break;
            }
        }
        KeReleaseSpinLock(&g_QueueLock, irql);
    }
    if (it == NULL) {
        it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                         sizeof(*it) + (SIZE_T)Bytes,
                                         A740_POOL_TAG);
        if (it == NULL) return STATUS_NO_MEMORY;
        if (Bytes != 0u) RtlCopyMemory(it->Cmds, Cmds, Bytes);
        KeAcquireSpinLock(&g_QueueLock, &irql);
        EngEnqueueLocked(it, node, Bytes, Fence, IsPaging, ring, Sample);
        KeReleaseSpinLock(&g_QueueLock, irql);
    }
    return STATUS_SUCCESS;
}

NTSTATUS EngSubmitNodePrio(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging, ULONG Prio)
{
    A740_TELEMETRY empty = { 0 };
    return EngSubmitNodePrioEx(NodeOrdinal, Cmds, Bytes, Fence, IsPaging, Prio, empty);
}

NTSTATUS EngSubmit(const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging)
{
    return EngSubmitNodePrio(IsPaging ? A740_NODE_PAGING : A740_NODE_3D, Cmds, Bytes, Fence, IsPaging, IsPaging ? 0u : 2u);
}

NTSTATUS EngPreemptNode(ULONG NodeOrdinal, ULONG PreemptFence)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    InitializeListHead(&toFree);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_PreemptSlots); i++) {
        if (!g_PreemptSlots[i].IsStatic) {
            it = &g_PreemptSlots[i];
            it->IsStatic = TRUE;
            break;
        }
    }
    if (it != NULL) {
        /* WDDM preemption cancels all unstarted DMA packets on this node prior to
         * signaling DXGK_INTERRUPT_DMA_PREEMPTED(LastCompletedFenceId). Leaving
         * older queued packets behind would later report DMA_COMPLETED for fences
         * dxgmms2 already preempted/re-submitted -> BugCheck 0x119(1). */
        PurgeNodeNonPreemptLocked(node, &toFree);
        it->NodeOrdinal = node;
        it->Fence = PreemptFence;
        it->Bytes = 0;
        it->Prio = 0u;
        it->IsPaging = TRUE;
        it->IsPreempt = TRUE;
        InsertTailList(&g_NodeQueues[node], &it->Link);
        g_NodeHighPrioCount[node]++;
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeReleaseSpinLock(&g_QueueLock, irql);
        FreePurgedList(&toFree);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
        return STATUS_SUCCESS;
    }
    KeReleaseSpinLock(&g_QueueLock, irql);

    it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*it), A740_POOL_TAG);
    if (it == NULL) {
        return STATUS_NO_MEMORY;
    }
    it->NodeOrdinal = node;
    it->Fence = PreemptFence;
    it->Bytes = 0;
    it->Prio = 0u;
    it->IsPaging = TRUE;
    it->IsPreempt = TRUE;
    it->IsStatic = FALSE;
    KeAcquireSpinLock(&g_QueueLock, &irql);
    PurgeNodeNonPreemptLocked(node, &toFree);
    InsertTailList(&g_NodeQueues[node], &it->Link);
    g_NodeHighPrioCount[node]++;
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

VOID EngPurgeNode(ULONG NodeOrdinal)
{
    KIRQL irql;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return;
    }
    InitializeListHead(&toFree);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    if (NodeOrdinal < A740_NUM_NODES) {
        PurgeNodeNonPreemptLocked(NodeOrdinal, &toFree);
    } else {
        for (ULONG n = 0; n < A740_NUM_NODES; n++) {
            PurgeNodeNonPreemptLocked(n, &toFree);
        }
    }
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
}

VOID EngInterruptTelemetry(VOID)
{
    if (g_Thread != NULL) KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
}

VOID EngKickScanout(VOID)
{
    if (g_Thread != NULL) {
        InterlockedExchange(&g_ScanKick, 1);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}

VOID EngNotifyFState(UINT FState)
{
    if (HwIsAdapterInD3()) {
        return;
    }
    if (g_Thread != NULL) {
        InterlockedExchange(&g_FStatePending, (LONG)FState);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}

VOID EngCancelPendingFState(VOID)
{
    InterlockedExchange(&g_FStatePending, -1);
}
