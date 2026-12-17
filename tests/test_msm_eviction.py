#!/usr/bin/env python3
"""Run the KMD eviction transaction with modeled dispatcher and AS lifetimes."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    source = (SRC / "msm.c").read_text()
    code = PRELUDE
    for define in ("MSM_BO_IDLE_TICKS", "A740_EVICT_MAX_VMAS"):
        code += next(line for line in source.splitlines() if line.startswith(f"#define {define} ")) + "\n"
    code += source[source.index("typedef struct _A740_EVICT_VMA_SNAP"):source.index("static BOOLEAN BoPageIsNonZero(")]
    for signature in ("static BOOLEAN BoCanPurgeLocked(", "static PMDL MsmAllocContiguousScanout(",
                      "static VOID BoInitEvents(", "static BOOLEAN BoCanEvictLocked(",
                      "static NTSTATUS BoBeginEvictLocked(", "static VOID BoFinishEvictLocked(",
                      "static NTSTATUS BoWaitEvictIdleLocked("):
        code += routine(source, signature)
    run_host_test("msm-eviction", code + CASES)


PRELUDE = r"""
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#define NT_ASSERT assert
#define NT_SUCCESS(s) ((s) >= 0)
#define CONTAINING_RECORD(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define IsListEmpty(p) ((p)->Flink == (p))
#define LogPrint(...) (++errors)
typedef int BOOLEAN, NTSTATUS;
typedef size_t SIZE_T;
typedef void *PMDL, *PVOID;
#define max(a,b) ((a) > (b) ? (a) : (b))
typedef void VOID;
typedef uint32_t ULONG, *PULONG;
typedef int64_t LONGLONG;
typedef uint64_t ULONGLONG;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
typedef struct entry { struct entry *Flink; } LIST_ENTRY, *PLIST_ENTRY;
typedef struct { ULONG refs, lastFence; } A740_AS;
typedef struct { LIST_ENTRY Link; A740_AS *As; ULONGLONG Iova; } A740_BO_VMA;
typedef struct {
    int PinsIdle, EvictIdle, EvictBusy, EvictAbort, Evicted;
    int VidMmBacked, Contiguous, ScatteredWc, IsCompositorBo, HasVmBind;
    ULONG Flags, MdssIova, DisplaySeen, UntrackedAccess, Refs, SubmitPins, DmaBufPins, Madv;
    ULONGLONG LastUsed100ns, Size;
    void *Mdl, *KernelVa;
    LIST_ENTRY Vmas, VmBinds, Maps;
} A740_BO;
enum { FALSE, TRUE, NotificationEvent, KernelMode, Executive, IO_NO_INCREMENT = 0,
       STATUS_SUCCESS = 0, STATUS_TIMEOUT = 258, STATUS_IO_TIMEOUT = -2,
       STATUS_INSUFFICIENT_RESOURCES = -3, STATUS_INVALID_HANDLE = -4,
       MSM_MADV_WILLNEED = 0, MSM_MADV_DONTNEED = 1, MSM_BO_SCANOUT = 1 };
static A740_BO bo;
static int g_BoLock, freed, errors, signaled, waits;
static ULONGLONG ticks;
static ULONG InterlockedCompareExchange(ULONG *p, ULONG val, ULONG old)
{
    ULONG before = *p;
    if (before == old) *p = val;
    return before;
}
static int busyFence;
static int BoFencesIdleLocked(A740_BO *b) { assert(g_BoLock && b == &bo); return !busyFence; }

static const SIZE_T image=27340800, budget=128ULL<<20;
static unsigned attempts, succeedAt, targeted, general, evictions;
static SIZE_T lowBytes, otherBytes;
static PMDL TgAllocContiguousMdl(SIZE_T size, PVOID *va)
{
    assert(!g_BoLock && size==image && va && !*va);
    if (++attempts!=succeedAt) return NULL;
    *va=&bo;
    return &bo;
}
static SIZE_T MsmPurgeIdle(SIZE_T bytes, SIZE_T minimum)
{
    assert(!g_BoLock && bytes==image && minimum==image && attempts==1);
    ++targeted;
    return lowBytes;
}
static SIZE_T MsmShrinkPurge(SIZE_T bytes)
{
    assert(!g_BoLock && bytes==budget-lowBytes);
    ++general;
    return otherBytes;
}
static SIZE_T MsmShrinkEvict(SIZE_T bytes, ULONGLONG idle)
{
    assert(!g_BoLock && bytes==budget-lowBytes-otherBytes && idle==10000000ULL);
    ++evictions;
    return 0;
}
static void HwAsAddRef(A740_AS *as) { assert(g_BoLock); ++as->refs; }
static ULONG HwAsLastFence(const A740_AS *as) { return as ? as->lastFence : 0u; }
static ULONGLONG A740Time100ns(void) { return ticks; }
static void KeInitializeEvent(int *obj, int kind, int initial)
{
    assert(kind == NotificationEvent && initial);
    *obj = initial;
}
static void KeClearEvent(int *obj) { assert(g_BoLock); *obj = 0; }
static void KeSetEvent(int *obj, int boost, int wait)
{
    assert(g_BoLock && !boost && !wait && !bo.EvictBusy && !bo.EvictAbort);
    assert(obj == &bo.EvictIdle && !*obj);
    *obj = 1;
    ++signaled;
}
static void KeReleaseMutex(int *obj, int wait)
{
    assert(g_BoLock && obj == &g_BoLock && !wait);
    g_BoLock = 0;
}
static void BoFreeLocked(A740_BO *b, int force)
{
    assert(g_BoLock && b == &bo && !force && !b->Refs && !b->EvictBusy);
    ++freed;
}
static int KeWaitForSingleObject(int *, int, int, int, LARGE_INTEGER *);
"""

CASES = r"""
enum scenario { COMPLETE, CLOSE, STUCK, NEW_RESTORE, SIGNAL_AT_LIMIT, WAIT_ERROR };
static enum scenario action;
static A740_EVICT_VMA_SNAP vmas[A740_EVICT_MAX_VMAS];
static ULONG count;
static void begin(void)
{
    assert(BoBeginEvictLocked(&bo, vmas, &count) == STATUS_SUCCESS);
    assert(!bo.EvictIdle && bo.EvictBusy && !bo.EvictAbort);
}
static int KeWaitForSingleObject(int *obj, int reason, int mode, int alert, LARGE_INTEGER *time)
{
    assert(!g_BoLock && reason == Executive && mode == KernelMode && !alert);
    if (obj == &g_BoLock) {
        assert(!time);
        g_BoLock = 1;
        return STATUS_SUCCESS;
    }
    assert(obj == &bo.EvictIdle && !*obj && bo.EvictAbort && bo.Refs == 2);
    assert(time && time->QuadPart == -(LONGLONG)(MSM_BO_IDLE_TICKS - ticks));
    ++waits;
    if (action == WAIT_ERROR) return -99;
    if (action == STUCK) { ticks = MSM_BO_IDLE_TICKS; return STATUS_TIMEOUT; }
    g_BoLock = 1;
    BoFinishEvictLocked(&bo);
    if (action == NEW_RESTORE && waits == 1) {
        ticks += MSM_BO_IDLE_TICKS / 2;
        begin();
    }
    if (action == CLOSE) --bo.Refs;
    g_BoLock = 0;
    return action == SIGNAL_AT_LIMIT ? STATUS_TIMEOUT : STATUS_SUCCESS;
}
static void setup(enum scenario test)
{
    bo = (A740_BO){.Refs=1, .Mdl=&bo, .Size=256*1024, .LastUsed100ns=1};
    bo.Vmas.Flink = &bo.Vmas;
    bo.VmBinds.Flink = &bo.VmBinds;
    bo.Maps.Flink = &bo.Maps;
    BoInitEvents(&bo);
    g_BoLock = 1;
    assert(bo.PinsIdle && bo.EvictIdle && BoWaitEvictIdleLocked(&bo) == STATUS_SUCCESS);
    signaled = errors = waits = freed = ticks = 0;
    action = test;
}
static void scanoutReclaim(void)
{
    PVOID va=NULL;
    assert(!MsmAllocContiguousScanout((64ULL<<20)+4096,&va) && !attempts);
    succeedAt=1;
    assert(MsmAllocContiguousScanout(image,&va)==&bo && va==&bo && !targeted && !general);
    attempts=0; va=NULL; lowBytes=image; succeedAt=2;
    assert(MsmAllocContiguousScanout(image,&va)==&bo && attempts==2 && targeted==1 && !general);
    attempts=0; va=NULL; otherBytes=image; succeedAt=3;
    assert(MsmAllocContiguousScanout(image,&va)==&bo && attempts==3 && general==1 && evictions==1);
    attempts=0; va=NULL; lowBytes=otherBytes=0;
    assert(!MsmAllocContiguousScanout(image,&va) && attempts==1 && general==2 && evictions==2);

    setup(COMPLETE);
    bo.Size=image;
    bo.Contiguous=1;
    assert(!BoCanPurgeLocked(&bo,image));
    bo.Madv=MSM_MADV_DONTNEED;
    assert(BoCanPurgeLocked(&bo,image) && !BoCanPurgeLocked(&bo,image+4096));
    bo.Contiguous=0;
    assert(BoCanPurgeLocked(&bo,0) && !BoCanPurgeLocked(&bo,image));
    bo.Contiguous=1;
    bo.VidMmBacked=1; assert(!BoCanPurgeLocked(&bo,image)); bo.VidMmBacked=0;
    bo.DmaBufPins=1; assert(!BoCanPurgeLocked(&bo,image)); bo.DmaBufPins=0;
    bo.SubmitPins=1; assert(!BoCanPurgeLocked(&bo,image)); bo.SubmitPins=0;
    bo.Refs=2; assert(!BoCanPurgeLocked(&bo,image)); bo.Refs=1;
    busyFence=1; assert(!BoCanPurgeLocked(&bo,image)); busyFence=0;
    bo.Maps.Flink=&bo.Vmas; assert(!BoCanPurgeLocked(&bo,image));
    puts("PASS: targeted contiguous reclaim, bounded retry and purge exclusions");
}
int main(void)
{
    scanoutReclaim();
    setup(COMPLETE);
    assert(BoCanEvictLocked(&bo, 31, 30));
    assert(!BoCanEvictLocked(&bo, 30, 30));
    bo.DmaBufPins = 1;
    assert(!BoCanEvictLocked(&bo, 31, 30));
    bo.DmaBufPins = 0;
    bo.VidMmBacked = 1;
    assert(!BoCanEvictLocked(&bo, 31, 30));
    bo.VidMmBacked = 0;
    bo.DisplaySeen = 1;
    assert(!BoCanEvictLocked(&bo, 31, 30));
    bo.DisplaySeen = 0;
    A740_AS as = {0};
    A740_BO_VMA list[A740_EVICT_MAX_VMAS+1];
    for (ULONG i = 0; i <= A740_EVICT_MAX_VMAS; ++i) {
        list[i] = (A740_BO_VMA){bo.Vmas, &as, (i+1)*4096};
        bo.Vmas.Flink = &list[i].Link;
    }
    assert(!BoCanEvictLocked(&bo, 31, 30));
    assert(BoBeginEvictLocked(&bo, vmas, &count) == STATUS_INSUFFICIENT_RESOURCES);
    assert(!as.refs && !bo.EvictBusy && bo.EvictIdle);
    bo.Vmas.Flink = bo.Vmas.Flink->Flink;
    assert(BoCanEvictLocked(&bo, 31, 30));
    begin();
    assert(count == A740_EVICT_MAX_VMAS && as.refs == count);
    assert(!BoCanEvictLocked(&bo, 31, 30));
    assert(BoWaitEvictIdleLocked(&bo) == STATUS_SUCCESS && bo.EvictIdle && !errors);
    assert(waits == 1 && signaled == 1 && bo.Refs == 1);
    setup(STUCK); begin();
    assert(BoWaitEvictIdleLocked(&bo) == STATUS_IO_TIMEOUT);
    assert(waits == 1 && errors == 1 && !freed && bo.Refs == 1 && bo.EvictAbort);
    BoFinishEvictLocked(&bo);
    setup(NEW_RESTORE); begin();
    assert(BoWaitEvictIdleLocked(&bo) == STATUS_SUCCESS && waits == 2 && signaled == 2);
    setup(SIGNAL_AT_LIMIT); begin();
    assert(BoWaitEvictIdleLocked(&bo) == STATUS_SUCCESS && !errors && bo.Refs == 1);
    setup(WAIT_ERROR); begin();
    assert(BoWaitEvictIdleLocked(&bo) == -99 && errors == 1 && bo.EvictBusy);
    BoFinishEvictLocked(&bo);
    setup(CLOSE); begin();
    assert(BoWaitEvictIdleLocked(&bo) == STATUS_INVALID_HANDLE && freed == 1 && g_BoLock);
    puts("PASS: eviction lifetime, VMA overflow, event handoff, deadline and final close");
    return 0;
}
"""

if __name__ == "__main__":
    main()
