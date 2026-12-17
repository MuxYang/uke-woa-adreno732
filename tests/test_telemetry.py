#!/usr/bin/env python3
"""Exercise the actual TELM worker and GMU accounting with simulated fences."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    hw = (SRC / "hw.c").read_text()
    eng = (SRC / "eng.c").read_text()
    header = (SRC / "adreno740.h").read_text()
    code = PRELUDE
    for source, name in ((header, "A740_TELEMETRY"), (hw, "A740_FENCE_WAITER"), (eng, "ENG_ITEM")):
        start = source.index(f"typedef struct _{name} {{")
        end = source.index(f"}} {name};", start)
        code += source[start:end] + f"}} {name};\n"
    code += hw[hw.index("typedef struct _A740_FENCE_ACCT"):hw.index("VOID HwInit(VOID)")]
    code += MODEL
    for signature in ("static BOOLEAN HwRegisterFenceWaiter(", "static VOID HwUnregisterFenceWaiter("):
        code += routine(hw, signature)
    code += hw[hw.index("static A740_PID_BUSY *HwFindOrAllocPidSlotLocked("):
               hw.index("static BOOLEAN HwDcvsSendVoteLocked(", hw.index("VOID HwAdjustTelemetryUs("))]
    for signature in ("static BOOLEAN AllQueuesEmptyLocked(", "static BOOLEAN EngArmTelemetryLocked(",
                      "static VOID EngReportTelemetry(", "static VOID EngEnqueueLocked(",
                      "VOID EngInterruptTelemetry(", "VOID EngKickScanout(", "VOID EngNotifyFState("):
        code += routine(eng, signature)
    run_host_test("telemetry", code + CASES)


PRELUDE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "a740_busy.h"

typedef int32_t LONG;
typedef uint32_t ULONG, BOOLEAN, KIRQL, KSPIN_LOCK, KLOCK_QUEUE_HANDLE;
typedef unsigned char UCHAR;
typedef uint64_t ULONGLONG;
typedef int64_t LONGLONG;
typedef unsigned UINT;
typedef void VOID, *PVOID;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
typedef struct { int signaled; } KEVENT, *PKEVENT;
typedef struct { ULONG us; } EX_TIMER, *PEX_TIMER;
typedef struct { int active; } LIST_ENTRY;
enum { FALSE, TRUE, WaitAny, Executive, KernelMode, NotificationEvent, IO_NO_INCREMENT };
#define NT_ASSERT assert
#define NT_SUCCESS(s) ((s) >= 0)
#define PASSIVE_LEVEL 0
#define KeGetCurrentIrql() 0
#define RTL_NUMBER_OF(a) (sizeof(a) / sizeof((a)[0]))
#define RtlZeroMemory(p,n) memset((p), 0, (n))
#define InterlockedIncrement(x) (++*(x))
#define InterlockedDecrement(x) (--*(x))
#define InterlockedExchange(x,v) (*(x) = (v))
#define InterlockedCompareExchange(x,a,b) (*(x))
#define min(a,b) ((a) < (b) ? (a) : (b))
#define max(a,b) ((a) > (b) ? (a) : (b))
#define A740_NUM_NODES 3
#define GMU_GPU_BUSY_XO_LO 0x14110u
"""

MODEL = r"""
static LIST_ENTRY g_NodeQueues[A740_NUM_NODES], g_FenceWaiterList;
static ULONG g_NodeHighPrioCount[A740_NUM_NODES], g_FenceWaiterLock, g_FenceWaiters;
static KEVENT g_Stop, g_Kick, g_PerfWake;
static void *g_Thread = &g_Stop;
static int g_ScanKick, g_FStatePending = -1;
static int g_HwReady = 1, g_HwStopping, g_HwWedged, d3, refs;
static ULONG g_HwEpoch = 1, completed, armed, g_Gmu[1];
static ULONGLONG ticks;
static const LONGLONG g_QpcFrequency = 1000000;
static LONGLONG now = 1;
static ULONG irqUs, timerUs, timerCount, irqCount;
static int finishOnArm, armFailed, expired, concurrent;
static void (*interrupt)(void);
static void marker(void);
static LIST_ENTRY *linked;
static int HwIsAdapterInD3(void) { return d3; }
static int HwEnterRuntime(void) { if (g_HwReady) ++refs; return g_HwReady; }
static void HwLeaveRuntime(void) { assert(refs == 1); --refs; }
static int HwReadCounter64(ULONG *base, ULONG off, ULONGLONG *out)
{
    assert(refs && base == g_Gmu && off == GMU_GPU_BUSY_XO_LO);
    *out = ticks;
    return TRUE;
}
static int HwIsFenceDone(ULONG fence) {return (LONG)(completed - fence) >= 0;}
static int HwIsFenceDoneOnline(ULONG fence) {assert(refs); return HwIsFenceDone(fence);}
static LARGE_INTEGER KeQueryPerformanceCounter(LARGE_INTEGER *freq)
{
    if (freq) freq->QuadPart = g_QpcFrequency;
    return (LARGE_INTEGER){now};
}
static void advance(ULONG elapsed, ULONG busy)
{
    assert(busy <= elapsed && busy % 5 == 0);
    now += elapsed;
    ticks += busy * 96ULL / 5;
}
static void KeAcquireSpinLock(KSPIN_LOCK *lock, KIRQL *irql)
{
    assert(!*lock && !g_FenceWaiterLock && !g_BusyAcctLock);
    *lock = 1;
    *irql = 0;
}
static void KeReleaseSpinLock(KSPIN_LOCK *lock, KIRQL irql)
{
    assert(*lock && !irql);
    *lock = 0;
}
#define KeAcquireInStackQueuedSpinLock KeAcquireSpinLock
#define KeReleaseInStackQueuedSpinLock(lq) KeReleaseSpinLock(&g_FenceWaiterLock, *(lq))
#define IsListEmpty(l) (!(l)->active)
static void InsertTailList(LIST_ENTRY *head, LIST_ENTRY *item)
{
    assert(!head->active);
    head->active = 1;
    if (head == &g_FenceWaiterList) {
        assert(g_FenceWaiterLock && !linked);
        linked = item;
    }
}
static void RemoveEntryList(LIST_ENTRY *item)
{
    assert(g_FenceWaiterLock && linked == item && g_FenceWaiterList.active);
    linked = NULL;
    g_FenceWaiterList.active = 0;
}
#define KeInitializeEvent(e,type,state) ((e)->signaled = (state))
#define KeResetEvent(e) ((e)->signaled = 0)
#define KeReadStateEvent(e) ((e)->signaled)
#define KeSetEvent(e,boost,wait) ((e)->signaled = 1)
static int HwArmFenceIrq(int forWaiter)
{
    assert(forWaiter && !g_FenceWaiterLock && !g_BusyAcctLock && linked && g_FenceWaiters == 1);
    armed = ((A740_FENCE_WAITER *)linked)->TargetFence;
    if (finishOnArm) completed = armed;
    return armFailed ? -1 : 0;
}
static void ExSetTimer(PEX_TIMER timer, LONGLONG due, LONGLONG period, void *args)
{
    assert(!timer->us && due < 0 && !period && !args);
    timer->us = (ULONG)(-due / 10);
}
static void ExCancelTimer(PEX_TIMER timer, void *args) { assert(!args); timer->us = 0; }
static int KeWaitForMultipleObjects(ULONG n, void **objects, int type, int reason,
                                    int mode, int alert, LARGE_INTEGER *timeout, void *blocks)
{
    assert(objects[0] == &g_PerfWake && !g_PerfWake.signaled);
    assert(type == WaitAny && reason == Executive && mode == KernelMode && !alert && !blocks);
    assert(!g_FenceWaiterLock && !g_BusyAcctLock && !refs);
    if (timeout) {
        assert(n == 2 && linked && objects[1] == &((A740_FENCE_WAITER *)linked)->Event);
        assert(timeout->QuadPart == -600000);
        ++irqCount;
        if (expired) {advance(60000, 0); return 258;}
        assert(irqUs <= 60000);
        if (concurrent) {
            advance(1000, 1000);
            marker();
            assert(!g_PerfWake.signaled);
            advance(irqUs - 1000, irqUs - 1000);
        } else {
            advance(irqUs, irqUs);
        }
        if (!interrupt) completed = armed;
    } else {
        assert(n == 3 && objects[1] == &g_Kick && !g_Kick.signaled && !linked && !g_FenceWaiters);
        ++timerCount;
        PEX_TIMER timer = objects[2];
        advance(timerUs ? timerUs : timer->us, 0);
    }
    if (interrupt) interrupt();
    return interrupt ? 0 : 1;
}
"""

CASES = r"""
static ENG_ITEM submit(ULONG pid, ULONG fence)
{
    HwRecordFenceSubmit(fence, pid, 64);
    ENG_ITEM item = { .Prio = 2, .SubmitQpc = {now}, .Telemetry = HwCaptureTelemetry(pid) };
    assert(item.Telemetry.Fence == fence && item.Telemetry.Pid == pid);
    return item;
}
static ULONG report(ENG_ITEM *item, LONGLONG last)
{
    EX_TIMER timer = {0};
    LONGLONG before = now;
    assert(EngArmTelemetryLocked(item));
    EngReportTelemetry(item, last, &timer);
    assert(!linked && !g_FenceWaiters && !timer.us && !refs);
    return (ULONG)(now - before);
}
static void reset(void)
{
    HwResetBusyLocked(++g_HwEpoch);
    irqUs = timerUs = timerCount = irqCount = armed = completed = 0;
    armFailed = expired = concurrent = finishOnArm = d3 = g_ScanKick = g_Stop.signaled = 0;
    g_FStatePending = -1;
    interrupt = NULL;
    ++now;
}
static void flip(void)
{
    ENG_ITEM it = {0};
    A740_TELEMETRY empty = {0};
    EngEnqueueLocked(&it, 0, 0, 1, TRUE, 0, empty);
    assert(g_PerfWake.signaled && g_NodeHighPrioCount[0] == 1);
    g_NodeQueues[0].active = g_NodeHighPrioCount[0] = 0;
}
static void marker(void)
{
    ENG_ITEM it = {0};
    A740_TELEMETRY other = { .Pid = 202, .Fence = 11, .FirstSubmitQpc = now };
    EngEnqueueLocked(&it, 0, 0, 2, FALSE, 2, other);
    assert(g_Kick.signaled && !g_PerfWake.signaled && g_NodeQueues[0].active);
    g_NodeQueues[0].active = 0;
}
static void power(void) { EngNotifyFState(2); }
static void suspend(void) { d3 = 1; EngInterruptTelemetry(); HwResetBusyLocked(g_HwEpoch); }

int main(void)
{
    g_BusyAcctInit = TRUE;
    reset();
    /* Low-FPS shader, one escape and TELM per frame. No artificial timer
       is needed when the whole interval is already visible to VidSch. */
    irqUs = 59000;
    concurrent = 1;
    ULONG visible = 0;
    for (ULONG i = 1; i <= 17; ++i) {
        ENG_ITEM item = submit(101, i);
        visible += report(&item, now);
    }
    assert(visible == 1003000 && irqCount == 17 && !timerCount);
    assert(g_PidBusy[0].PendingBusyUs == 0);
    printf("17 long frames: %u us visible, no replay\n", visible);

    reset();
    /* Four short submits per 32 ms ping. Hardware finished before TELM. */
    ENG_ITEM item;
    for (ULONG i = 1; i <= 4; ++i) {
        item = submit(102, i);
        advance(8000, 8000);
        completed = i;
    }
    item.SubmitQpc.QuadPart = now;
    assert(report(&item, now) == 32000 && timerCount == 1 && !irqCount);
    assert(report(&item, now) == 0 && timerCount == 1);
    assert(HwCaptureTelemetry(103).Pid == 0);

    reset();
    item = submit(101, 1);
    advance(32000, 8000);
    completed = 1;
    interrupt = marker;
    timerUs = 3000;
    assert(report(&item, now) == 3000 && g_PidBusy[0].PendingBusyUs == 5000);
    interrupt = NULL;
    timerUs = 0;
    assert(report(&item, now) == 5000 && !g_PidBusy[0].PendingBusyUs);

    reset();
    item = submit(101, 1);
    advance(17000, 8000);
    completed = 1;
    item.SubmitQpc.QuadPart = now;
    interrupt = flip;
    timerUs = 2000;
    assert(report(&item, now) == 2000 && g_PidBusy[0].PendingBusyUs == 6000);
    timerUs = 6750;
    interrupt = NULL;
    assert(report(&item, now) == 6750 && g_PidBusy[0].PendingBusyUs == -750);
    advance(1000, 250);
    HwAccountBusyCycles();
    assert(g_PidBusy[0].PendingBusyUs == -500);
    advance(1000, 500);
    assert(report(&item, now) == 0 && g_PidBusy[0].PendingBusyUs == 0);

    /* Do not charge one process's completed work to the next caller. */
    reset();
    ENG_ITEM first = submit(101, 10);
    advance(5000, 5000);
    completed = 10;
    ENG_ITEM second = submit(102, 11);
    advance(1000000, 1000);
    completed = 11;
    assert(report(&second, now) == 1000);
    assert(report(&first, now) == 5000);
    assert(report(&second, now) == 0);

    reset();
    item = submit(101, 7);
    advance(5000, 5000);
    (void)submit(101, 8);
    irqUs = 27000;
    assert(report(&item, now) == 32000 && armed == 7 && completed == 7);
    assert(irqCount == 1 && timerCount == 1);
    assert(g_PidBusy[0].PendingBusyUs == 0);

    reset();
    item = submit(101, 17);
    finishOnArm = 1;
    assert(report(&item, now) == 0 && !irqCount && armed == 17);
    finishOnArm = 0;
    item = submit(101, 18);
    armFailed = 1;
    assert(report(&item, now) == 0 && !irqCount);
    armFailed = 0;
    expired = 1;
    assert(report(&item, now) == 60000 && irqCount == 1 && !timerCount);

    void (*actions[])(void) = { flip, EngKickScanout, power, EngInterruptTelemetry, suspend };
    for (unsigned i = 0; i < RTL_NUMBER_OF(actions); ++i) {
        reset();
        item = submit(101, 13);
        interrupt = actions[i];
        irqUs = 1000;
        assert(report(&item, now) == 1000 && g_PerfWake.signaled && !timerCount);
    }
    d3 = 0;
    ++now;
    (void)submit(101, 14);
    HwAdjustTelemetryUs(item.Telemetry, 50000);
    assert(!g_PidBusy[0].PendingBusyUs && report(&item, now) == 0);

    reset();
    item = submit(101, 13);
    ++g_HwEpoch;
    assert(report(&item, now) == 0 && !irqCount);
    ++now;
    item = submit(101, 14);
    ticks = 0;
    ++now;
    HwAccountBusyCycles();
    assert(report(&item, now) == 0 && !irqCount);

    reset();
    item = submit(101, 11);
    item.Telemetry.Pid = 0;
    assert(!EngArmTelemetryLocked(&item));
    item.Telemetry.Pid = 101;
    item.IsPreempt = TRUE;
    assert(!EngArmTelemetryLocked(&item));
    item.IsPreempt = FALSE;
    g_NodeQueues[1].active = 1;
    assert(!EngArmTelemetryLocked(&item));
    g_NodeQueues[1].active = 0;
    EngKickScanout();
    assert(!EngArmTelemetryLocked(&item));
    g_ScanKick = 0;
    EngNotifyFState(1);
    assert(!EngArmTelemetryLocked(&item));
    g_FStatePending = -1;
    g_Stop.signaled = 1;
    assert(!EngArmTelemetryLocked(&item));
    puts("PASS: TELM IRQ, timer, signed credit, PID ownership, queue, D3, reset and stop");
    return 0;
}
"""

if __name__ == "__main__":
    main()
