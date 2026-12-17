#!/usr/bin/env python3
"""Exercise the driver's actual flip and BO wait code against simulated IRQLs and events."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    hw = (SRC / "hw.c").read_text()
    msm = (SRC / "msm.c").read_text()
    code = PRELUDE
    for signature in ("static BOOLEAN HwEnterRuntime(", "static VOID HwLeaveRuntime(",
                      "static BOOLEAN HwIsFenceDone(", "BOOLEAN HwIsFenceDonePublic("):
        code += routine(hw, signature)
    for signature in ("static int BoFenceDone(", "static BOOLEAN BoFencesIdleLocked(",
                      "static NTSTATUS BoDrainPinsLocked(", "static NTSTATUS BoWaitFences(",
                      "static NTSTATUS BoDrainAccessLocked(", "static VOID BoPinLocked(",
                      "static VOID BoUnpinLocked(", "static NTSTATUS BoWaitUntilLocked(",
                      "BOOLEAN MsmTryPresentReady("):
        code += routine(msm, signature)
    run_host_test("msm-lifecycle", code + CASES)


PRELUDE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "msm_fences.h"

typedef uint32_t ULONG;
typedef uint64_t ULONGLONG;
typedef int64_t LONGLONG;
typedef int NTSTATUS;
typedef int BOOLEAN;
typedef void VOID;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
typedef struct {
    ULONG SubmitPins, PinGeneration, Refs, LastWriteFence;
    int PinsIdle, WakeOnUnpin;
    MSM_BO_FENCES fences;
} A740_BO;
typedef struct { A740_BO *Bo; } A740_ALLOCATION;
typedef struct { unsigned id; } A740_AS;
enum { FALSE, TRUE, DISPATCH_LEVEL, DIRQL = 11, PASSIVE_LEVEL = 0,
       Executive, KernelMode, IO_NO_INCREMENT = 0, STATUS_SUCCESS = 0,
       STATUS_TIMEOUT = 258, STATUS_IO_TIMEOUT = -1, STATUS_DEVICE_HARDWARE_ERROR = -2,
       STATUS_INVALID_HANDLE = -3 };
#define NT_SUCCESS(s) ((s) >= 0)
#define NT_ASSERT assert
#define KeMemoryBarrier() ((void)0)
#define WriteULongRelease(p,v) (*(p) = (v))
#define ReadULongAcquire(p) (*(p))
#define InterlockedIncrement(p) (++*(p))
#define InterlockedDecrement(p) (--*(p))
#define InterlockedCompareExchange(p,a,b) (*(p))

static int irql, g_RuntimeUsers, g_RuntimeOnline, g_HwReady, g_BoLock, refs, notified;
static int retire_on_wait, change_on_read, change_on_wait, unpin_on_wait;
static ULONG completed, present_reads, waits, wait_ms;
static ULONGLONG ticks;
static A740_BO bo;
static int KeGetCurrentIrql(void) { return irql; }
static int HwAcquireMemRef(void) {
    assert(irql <= DISPATCH_LEVEL);
    if (!g_RuntimeOnline) return FALSE;
    ++refs;
    return TRUE;
}
static void HwReleaseMemRef(void) { assert(--refs == 0); }
static int HwIsFenceDoneOnline(ULONG f) {
    assert(irql > DISPATCH_LEVEL ? g_RuntimeUsers == 1 : refs == 1);
    return (completed & (1u << f)) != 0;
}
static void KeClearEvent(int *event) { *event = 0; }
static void KeSetEvent(int *event, int boost, int wait) {
    assert(g_BoLock && !wait && !boost);
    ++notified;
    *event = 1;
}
static void KeReleaseMutex(int *lock, int wait) {
    assert(lock == &g_BoLock && *lock && !wait);
    *lock = 0;
}
static void BoUnpinLocked(A740_BO *);
static void BoPinLocked(A740_BO *);
static int KeWaitForSingleObject(int *obj, int reason, int mode, int alert, LARGE_INTEGER *delay) {
    assert(irql == PASSIVE_LEVEL && reason == Executive && mode == KernelMode && !alert);
    if (obj == &g_BoLock) {
        if (g_BoLock) {
            assert(delay && !delay->QuadPart);
            return STATUS_TIMEOUT;
        }
        g_BoLock = 1;
        return STATUS_SUCCESS;
    }
    assert(!g_BoLock && obj == &bo.PinsIdle && !*obj && bo.WakeOnUnpin && bo.Refs == 2);
    assert(delay && delay->QuadPart < 0);
    if (!unpin_on_wait) {
        ticks += (ULONGLONG)-delay->QuadPart;
        return STATUS_TIMEOUT;
    }
    g_BoLock = 1;
    BoUnpinLocked(&bo);
    g_BoLock = 0;
    ticks += 20000;
    assert(*obj);
    return STATUS_SUCCESS;
}
static int HwWedged(void) { return 0; }
static ULONGLONG A740Time100ns(void) { return ticks; }
static void BoFreeLocked(A740_BO *b, int force) { (void)b; (void)force; abort(); }
static MSM_BO_FENCES BoGatherFencesLocked(A740_BO *b, const A740_AS *as) {
    assert(!as && g_BoLock);
    return b->fences;
}
static int HwWaitFenceEx(ULONG f, ULONG ms, int recover) {
    assert(!g_BoLock && bo.Refs == 2 && !bo.SubmitPins && !recover);
    wait_ms = ms;
    ++waits;
    ticks += 10000;
    if (change_on_wait) {
        g_BoLock = 1;
        BoPinLocked(&bo);
        bo.fences.ring[3] = 6;
        BoUnpinLocked(&bo);
        g_BoLock = 0;
        change_on_wait = 0;
    }
    if (retire_on_wait) completed |= 1u << f;
    return retire_on_wait;
}
static ULONG MsmReadPresentFence(A740_ALLOCATION *a, int passive) {
    assert(!!g_BoLock == !!passive);
    ++present_reads;
    ULONG old = a->Bo->LastWriteFence;
    if (change_on_read) {
        g_BoLock = 1;
        BoPinLocked(a->Bo);
        a->Bo->LastWriteFence = 4;
        BoUnpinLocked(a->Bo);
        g_BoLock = 0;
    }
    return old;
}
"""

CASES = r"""
int main(void) {
    A740_ALLOCATION al = {&bo};
    bo.Refs = 1;
    bo.LastWriteFence = 3;
    completed = 1u << 3;
    irql = DIRQL;
    assert(!MsmTryPresentReady(&al));
    assert(!g_RuntimeUsers && !refs);
    g_RuntimeOnline = g_HwReady = TRUE;
    assert(MsmTryPresentReady(&al));
    assert(!g_RuntimeUsers && !refs);
    change_on_read = TRUE;
    assert(!MsmTryPresentReady(&al)); /* A whole pin/unpin during the read. */
    change_on_read = FALSE;
    assert(!MsmTryPresentReady(&al));
    irql = DISPATCH_LEVEL;
    completed |= 1u << 4;
    assert(MsmTryPresentReady(&al) && !refs);
    irql = PASSIVE_LEVEL;
    g_BoLock = 1;
    assert(!MsmTryPresentReady(&al) && g_BoLock);
    BoPinLocked(&bo);
    ULONG reads = present_reads;
    g_BoLock = 0;
    assert(!MsmTryPresentReady(&al) && !g_BoLock && reads == present_reads);

    g_BoLock = 1;
    bo.fences.ring[0] = 4;
    bo.fences.ring[3] = 2;
    assert(!BoFencesIdleLocked(&bo)); /* Higher fence completed on another ring. */
    assert(BoWaitUntilLocked(&bo, NULL, 40000, FALSE) == STATUS_IO_TIMEOUT);
    assert(ticks == 40000 && !waits && bo.Refs == 1 && g_BoLock);
    assert(bo.SubmitPins == 1 && !notified);
    unpin_on_wait = TRUE;
    assert(BoWaitUntilLocked(&bo, NULL, 100000, FALSE) == STATUS_IO_TIMEOUT);
    assert(notified == 1 && waits == 1 && wait_ms == 4 && !bo.SubmitPins);
    assert(ticks == 70000 && bo.Refs == 1 && g_BoLock && !BoFencesIdleLocked(&bo));
    retire_on_wait = change_on_wait = TRUE;
    assert(BoWaitUntilLocked(&bo, NULL, 100000, FALSE) == STATUS_SUCCESS);
    assert(waits == 3 && wait_ms == 2 && ticks == 90000 && g_BoLock);
    assert(bo.Refs == 1 && BoFencesIdleLocked(&bo) && !g_RuntimeUsers && !refs);
    puts("PASS: DIRQL flip, runtime close, producer publication and bounded cross-ring drain");
    return 0;
}
"""

if __name__ == "__main__":
    main()
