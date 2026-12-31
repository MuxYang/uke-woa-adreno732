#!/usr/bin/env python3
"""Exercise actual BO publication, VidMm mapping and allocation destruction paths."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    msm = (SRC / "msm.c").read_text()
    ddi = (SRC / "ddi.c").read_text()
    code = msm[msm.index("typedef struct _BO_OWN"):msm.index("} BO_OWN;") + 9]
    for name in ("static A740_BO *BoGet", "static BOOLEAN OwnAdd", "static BOOLEAN OwnDel",
                 "static BOOLEAN BoPublishLocked", "static VOID BoPinLocked", "static VOID BoUnpinLocked",
                 "static VOID VmBindLockAcquire", "static VOID VmBindLockRelease",
                 "static NTSTATUS VmBindTrimRangeLocked",
                 "A740_BO *MsmBoAcquireVidMmShell", "VOID MsmBoDetachVidMmShell",
                 "static NTSTATUS VidMmBeginPagingLocked", "static NTSTATUS VidMmSetMappingsLocked",
                 "NTSTATUS MsmBoVidMmCommitPages", "NTSTATUS MsmBoVidMmEvictPages"):
        code += routine(msm, name + "(")
    for name in ("static VOID TgProcessRelease", "static BOOLEAN AllocTryReferenceLocked",
                 "static VOID AllocRelease", "static NTSTATUS APIENTRY TgDestroyAllocation"):
        code += routine(ddi, name + "(")
    run_host_test("vidmm-ownership", MODEL.replace("/* production */", code))


MODEL = r"""
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "msm_validate.h"
#define TRUE 1
#define FALSE 0
#define NT_ASSERT assert
#define RTL_NUMBER_OF(a) (sizeof(a) / sizeof(*(a)))
#define CONTAINING_RECORD(p, type, field) ((type *)((char *)(p) - offsetof(type, field)))
#define STATUS_SUCCESS 0
#define STATUS_INVALID_HANDLE (-1)
#define STATUS_INVALID_PARAMETER (-2)
#define STATUS_IO_TIMEOUT (-3)
#define STATUS_NO_MEMORY (-4)
#define NT_SUCCESS(s) ((s) >= 0)
#define KeGetCurrentIrql() 0
#define PASSIVE_LEVEL 0
#define APIENTRY
#define BO_MAX 4
#define MSM_BO_IDLE_TICKS 20000000u
#define LogPrint(...) ((void)0)
#define MSM_VIDMM_DRAIN_TRIES 40u
#define MSM_VIDMM_DRAIN_TICKS 200000000u
#define MsmSleepUs(u) do { assert(!g_BoLock && shell.VidMmPaging); ++sleeps; } while (0)
#define A740Time100ns() 100u
#define UNREFERENCED_PARAMETER(x) (void)(x)
#define WriteULongRelease(p, x) (*(p) = (x))
#define WriteULong64Release(p, x) (*(p) = (x))
#define ReadAcquire(p) (*(p))
#define InterlockedDecrement(p) (--*(p))
#define InterlockedCompareExchange(p, n, o) __sync_val_compare_and_swap(p, o, n)
#define InterlockedExchangePointer(p, n) __atomic_exchange_n(p, n, __ATOMIC_SEQ_CST)
#define KeSetEvent(p, b, w) (*(p) = 1)
#define KeAcquireSpinLock(p, q) do { assert(!*(p)); *(p) = 1; *(q) = 0; } while (0)
#define KeReleaseSpinLock(p, q) do { assert(*(p) && !(q)); *(p) = 0; } while (0)
#define KeWaitForSingleObject(p, r, m, a, t) do { assert(!*(p)); *(p) = 1; } while (0)
#define KeReleaseMutex(p, w) do { assert(*(p)); *(p) = 0; } while (0)
#define KeGetCurrentThread() ((PVOID)(uintptr_t)1)
#define PsGetCurrentProcess() (&process_refs)
#define ObReferenceObject(p) (++*(p))
#define ObDereferenceObject(p) (--*(p))
#define ExAllocatePool2(t, n, tag) (fail_alloc ? NULL : calloc(1, n))
#define ExFreePoolWithTag(p, tag) free(p)
#define BoIsWc(b) 0
#define MmUnmapLockedPages(k, m) assert((k) == (m))
#define DispAllocDestroyed(a) assert(!(a)->VidMmLock)
#define AllocUnmapAperture(a) ((void)0)
#define AllocUnmapPt(a) ((void)0)
#define MsmBoRelease(b, a) do { assert((a)->Bo == (b)); assert(--(b)->Refs >= 1); } while (0)
typedef void VOID, *PVOID, *PMDL, *HANDLE;
typedef int NTSTATUS, LONG, BOOLEAN, KIRQL, *PEPROCESS;
typedef unsigned ULONG;
typedef size_t SIZE_T;
typedef uint64_t ULONGLONG;
typedef unsigned A740_AS;
typedef struct list { struct list *Flink, *Blink; } LIST_ENTRY, *PLIST_ENTRY;
static void init(PLIST_ENTRY l) { l->Flink = l->Blink = l; }
static void InitializeListHead(PLIST_ENTRY l) { init(l); }
static void InsertHeadList(PLIST_ENTRY l, PLIST_ENTRY n)
{
    n->Flink = l->Flink;
    n->Blink = l;
    l->Flink->Blink = n;
    l->Flink = n;
}
static void InsertTailList(PLIST_ENTRY l, PLIST_ENTRY n)
{
    n->Flink = l;
    n->Blink = l->Blink;
    l->Blink->Flink = n;
    l->Blink = n;
}
static void RemoveEntryList(PLIST_ENTRY n)
{
    n->Flink->Blink = n->Blink;
    n->Blink->Flink = n->Flink;
}
#define IsListEmpty(l) ((l)->Flink == (l))
typedef struct { LIST_ENTRY OwnedBos; } A740_DEVICE;
typedef struct { LONG Refs; LIST_ENTRY VidMmAllocs; int VmLock; } A740_PROCESS;
typedef struct { LIST_ENTRY Link; A740_AS *As; ULONGLONG Iova; int PtesMapped; } A740_BO_VMA;
typedef struct {
    LIST_ENTRY Link, GlobalLink;
    A740_AS *As;
    ULONGLONG Iova;
    SIZE_T ObjOffset, Range;
    BOOLEAN ReadOnly, PtesMapped;
} A740_BO_VMBIND;
typedef struct _AL A740_ALLOCATION;
typedef struct {
    LIST_ENTRY Link, Vmas, VmBinds, Owners;
    ULONG Handle, ScanId, Flags, Madv, SubmitPins, PinGeneration;
    BOOLEAN VidMmPaging, VidMmResident, VidMmBacked, WakeOnUnpin, PinsIdle;
    PMDL Mdl;
    PVOID KernelVa;
    A740_ALLOCATION *VidMmBackingAlloc;
    LONG Refs;
    SIZE_T Size;
    ULONGLONG LastUsed100ns;
} A740_BO;
struct _AL {
    LONG Refs;
    struct topazgpu_alloc Desc;
    A740_BO *Bo;
    A740_PROCESS *VidMmOwnerProcess;
    LIST_ENTRY VidMmProcLink;
    int VidMmLock, VidMmDestroyed;
    ULONGLONG VidMmGpuVa;
};
typedef struct { ULONG NumAllocations; A740_ALLOCATION **pAllocationList; } DXGKARG_DESTROYALLOCATION;
static int g_BoLock, g_VmBindLock, fail_alloc, process_refs, timeout, sleeps, drains, recovering, fail_vma, fail_vb;
static PVOID volatile g_VmBindLockOwner;
static ULONG g_NextHandle = 3, g_NextScanId, g_BoCount, g_VidMmCommitCount, g_VidMmEvictCount;
static ULONGLONG g_VidMmResidentBytes;
static A740_BO *g_BoTable[BO_MAX], shell;
static LIST_ENTRY g_Owns, g_Bos, g_VmBinds;
static A740_AS as_pool[75];
static unsigned active[75], vb_active[4], as_refs[75];
static void HwAsAddRef(A740_AS *as) { ++as_refs[*as]; }
static NTSTATUS BoDrainPinsLocked(A740_BO *b, ULONGLONG deadline)
{
    assert(g_BoLock && b->VidMmPaging && !b->SubmitPins && deadline == 100u + MSM_BO_IDLE_TICKS);
    ++drains;
    if (timeout > 1) { --timeout; return STATUS_IO_TIMEOUT; } /* the GPU reset retired the fences: idle later */
    return timeout == 1 && !recovering ? STATUS_IO_TIMEOUT : STATUS_SUCCESS;
}
#define BoDrainAccessLocked(b, a, d, r) BoDrainPinsLocked(b, d)
static NTSTATUS HwAsMapMdl(A740_AS *as, ULONGLONG va, PMDL mdl, SIZE_T size, int ro, int coherent)
{
    unsigned id = *as;
    assert(!g_BoLock && g_VmBindLock && shell.SubmitPins == 1 && shell.VidMmPaging);
    assert(!shell.Mdl && !shell.VidMmResident && id == va && ro && coherent);
    assert(mdl == &shell && size == 4096 && !active[id]);
    if ((int)id == fail_vma) return STATUS_NO_MEMORY;
    active[id] = 1;
    return STATUS_SUCCESS;
}
static NTSTATUS HwAsMapMdlSubrange(A740_AS *as, ULONGLONG va, PMDL mdl, SIZE_T off, SIZE_T size, int ro, int coherent)
{
    unsigned slot = (unsigned)(va - 0x10000ULL) / 4096u;
    assert(!g_BoLock && g_VmBindLock && shell.SubmitPins == 1 && shell.VidMmPaging);
    assert(!shell.Mdl && !shell.VidMmResident && as == &as_pool[71] && mdl == &shell && coherent);
    assert(slot < 4 && off == 0 && size == 4096 && !vb_active[slot]);
    (void)ro;
    if (fail_vb && (int)(slot + 1) == fail_vb) return STATUS_NO_MEMORY;
    vb_active[slot] = 1;
    return STATUS_SUCCESS;
}
static void HwAsUnmap(A740_AS *as, ULONGLONG va, SIZE_T size)
{
    assert(!g_BoLock && g_VmBindLock && shell.SubmitPins == 1 && shell.VidMmPaging);
    if (va >= 0x10000ULL) {
        unsigned slot = (unsigned)(va - 0x10000ULL) / 4096u;
        assert(as == &as_pool[71] && size == 4096 && slot < 4 && vb_active[slot]);
        vb_active[slot] = 0;
        return;
    }
    unsigned id = *as;
    assert(size == 4096 && id == va && active[id]);
    active[id] = 0;
}
/* production */
static A740_ALLOCATION *allocation(unsigned kind)
{
    A740_ALLOCATION *a = calloc(1, sizeof(*a));
    assert(a);
    a->Desc.kind = kind;
    a->Refs = 1;
    return a;
}
int main(void)
{
    A740_DEVICE dev;
    init(&dev.OwnedBos);
    init(&g_Owns);
    init(&g_Bos);
    init(&g_VmBinds);
    init(&shell.Owners);
    init(&shell.Vmas);
    init(&shell.VmBinds);
    for (unsigned i = 0; i < 75; ++i) as_pool[i] = i;
    shell.Refs = 1;
    shell.Size = 4096;
    shell.Flags = MSM_BO_GPU_READONLY;
    shell.VidMmBacked = TRUE;
    assert(!OwnAdd(&dev, &shell));
    fail_alloc = 1;
    assert(!BoPublishLocked(&shell, &dev));
    assert(!shell.Handle && !process_refs && !g_BoCount && g_NextHandle == 3);
    fail_alloc = 0;
    assert(BoPublishLocked(&shell, &dev));
    BO_OWN *o = CONTAINING_RECORD(dev.OwnedBos.Flink, BO_OWN, DevLink);
    assert(o->Handle == 3 && BoGet(o->Handle) == &shell && process_refs == 1);
    assert(g_NextHandle == 1 && g_BoCount == 1);
    A740_BO others[3] = {0};
    assert(BoPublishLocked(&others[0], NULL) && others[0].Handle == 1);
    assert(BoPublishLocked(&others[1], NULL) && others[1].Handle == 2);
    assert(!BoPublishLocked(&others[2], NULL) && g_BoCount == 3);
    A740_ALLOCATION *a = allocation(TOPAZGPU_ALLOC_VIDMM_BO);
    A740_ALLOCATION *w = allocation(TOPAZGPU_ALLOC_UMD);
    assert(!MsmBoAcquireVidMmShell(3, 4096, w));
    assert(!MsmBoAcquireVidMmShell(3, 8192, a));
    a->Bo = MsmBoAcquireVidMmShell(3, 4096, a);
    assert(a->Bo == &shell && shell.Refs == 2);
    assert(!MsmBoAcquireVidMmShell(3, 4096, a));
    assert(MsmBoVidMmCommitPages(&shell, w, &shell) == STATUS_INVALID_HANDLE);
    A740_BO_VMA v[70] = {0};
    for (unsigned i = 0; i < 70; ++i) {
        v[i].As = &as_pool[i + 1];
        v[i].Iova = i + 1;
        InsertTailList(&shell.Vmas, &v[i].Link);
    }
    A740_BO_VMBIND vbs[3] = {0};
    for (unsigned i = 0; i < 3; ++i) {
        vbs[i].As = &as_pool[71];
        vbs[i].Iova = 0x10000ULL + (ULONGLONG)i * 4096ULL;
        vbs[i].ObjOffset = 0;
        vbs[i].Range = 4096;
        vbs[i].ReadOnly = FALSE;
        vbs[i].PtesMapped = FALSE;
        InsertTailList(&shell.VmBinds, &vbs[i].Link);
        InsertTailList(&g_VmBinds, &vbs[i].GlobalLink);
    }
    timeout = 1;
    assert(MsmBoVidMmCommitPages(&shell, a, &shell) == STATUS_IO_TIMEOUT);
    assert(drains == 40 && sleeps == 38);                    /* a dead GPU still ends */
    assert(!shell.VidMmPaging && !shell.SubmitPins);
    timeout = 0;
    for (fail_vma = 1; fail_vma <= 70; ++fail_vma) {
        assert(MsmBoVidMmCommitPages(&shell, a, &shell) == STATUS_NO_MEMORY);
        assert(!shell.VidMmPaging && !shell.SubmitPins && !shell.VidMmResident && !shell.Mdl);
        for (unsigned i = 0; i < 70; ++i) assert(!v[i].PtesMapped && !active[i + 1]);
        for (unsigned i = 0; i < 3; ++i) assert(!vbs[i].PtesMapped && !vb_active[i]);
    }
    fail_vma = 0;
    for (fail_vb = 1; fail_vb <= 3; ++fail_vb) {
        assert(MsmBoVidMmCommitPages(&shell, a, &shell) == STATUS_NO_MEMORY);
        assert(!shell.VidMmPaging && !shell.SubmitPins && !shell.VidMmResident && !shell.Mdl);
        for (unsigned i = 0; i < 70; ++i) assert(!v[i].PtesMapped && !active[i + 1]);
        for (unsigned i = 0; i < 3; ++i) assert(!vbs[i].PtesMapped && !vb_active[i]);
    }
    fail_vb = 0;
    shell.WakeOnUnpin = TRUE;
    assert(NT_SUCCESS(MsmBoVidMmCommitPages(&shell, a, &shell)));
    assert(NT_SUCCESS(MsmBoVidMmCommitPages(&shell, a, &shell)));
    assert(shell.PinsIdle && shell.VidMmResident && g_VidMmResidentBytes == 4096);
    assert(g_VidMmCommitCount == 1 && !shell.SubmitPins && !shell.VidMmPaging);
    for (unsigned i = 0; i < 3; ++i) assert(vbs[i].PtesMapped && vb_active[i]);
    assert(MsmBoVidMmEvictPages(&shell, w) == STATUS_INVALID_HANDLE);
    w->Bo = &shell;
    ++shell.Refs;
    DXGKARG_DESTROYALLOCATION req = {1, &w};
    assert(NT_SUCCESS(TgDestroyAllocation(NULL, &req)) && shell.Refs == 2);
    assert(shell.VidMmBackingAlloc == a && shell.Mdl == &shell && shell.VidMmResident);
    for (unsigned i = 0; i < 70; ++i) assert(v[i].PtesMapped && active[i + 1]);
    for (unsigned i = 0; i < 3; ++i) assert(vbs[i].PtesMapped && vb_active[i]);
    req.pAllocationList = &a;
    timeout = 1;
    assert(TgDestroyAllocation(NULL, &req) == STATUS_IO_TIMEOUT && !a->VidMmDestroyed);
    assert(shell.VidMmResident && !shell.VidMmPaging && !shell.SubmitPins);
    /* One failed drain (GPU reset) must not reach the caller: eviction succeeds
     * on the immediate second look; several failures only cost sleeps. */
    for (int n = 2; n <= 5; ++n) {
        recovering = 1; timeout = n; drains = sleeps = 0;
        assert(NT_SUCCESS(MsmBoVidMmEvictPages(&shell, a)));
        assert(drains == n && sleeps == n - 2 && !shell.VidMmPaging && !shell.SubmitPins);
        assert(!shell.VidMmResident && !shell.Mdl && !g_VidMmResidentBytes);
        for (unsigned i = 0; i < 70; ++i) assert(!v[i].PtesMapped && !active[i + 1]);
        recovering = timeout = 0;
        assert(NT_SUCCESS(MsmBoVidMmCommitPages(&shell, a, &shell)) && shell.VidMmResident);
    }
    timeout = 0;
    A740_PROCESS *owner = calloc(1, sizeof(*owner));
    assert(owner);
    init(&owner->VidMmAllocs);
    owner->Refs = 2;
    a->VidMmOwnerProcess = owner;
    InsertTailList(&owner->VidMmAllocs, &a->VidMmProcLink);
    assert(AllocTryReferenceLocked(a));
    TgProcessRelease(owner);
    assert(owner->Refs == 1);
    assert(NT_SUCCESS(TgDestroyAllocation(NULL, &req)));
    assert(a->VidMmDestroyed && a->Refs == 1 && !shell.Mdl && !g_VidMmResidentBytes);
    assert(!MsmBoAcquireVidMmShell(3, 4096, a));
    for (unsigned i = 0; i < 70; ++i) assert(!v[i].PtesMapped && !active[i + 1]);
    for (unsigned i = 0; i < 3; ++i) assert(!vbs[i].PtesMapped && !vb_active[i]);

    /* Verify VmBindTrimRangeLocked middle-split, left-trim, right-trim, and full removal. */
    {
        LIST_ENTRY detached;
        A740_BO_VMBIND *big = calloc(1, sizeof(*big));
        assert(big);
        big->As = &as_pool[72];
        big->Iova = 0x20000ULL;
        big->ObjOffset = 0x1000;
        big->Range = 0x4000;
        big->PtesMapped = TRUE;
        InsertTailList(&shell.VmBinds, &big->Link);
        InsertTailList(&g_VmBinds, &big->GlobalLink);
        /* Punch middle 4KB hole at 0x21000 -> [0x20000, 0x21000) and [0x22000, 0x24000) */
        assert(NT_SUCCESS(VmBindTrimRangeLocked(&as_pool[72], 0x21000ULL, 0x1000, &detached)));
        assert(IsListEmpty(&detached));
        assert(big->Iova == 0x20000ULL && big->Range == 0x1000 && big->ObjOffset == 0x1000);
        A740_BO_VMBIND *tail = CONTAINING_RECORD(big->Link.Flink, A740_BO_VMBIND, Link);
        assert(tail->Iova == 0x22000ULL && tail->Range == 0x2000 && tail->ObjOffset == 0x3000);
        assert(as_refs[72] == 1);
        /* Left-trim tail at [0x22000, 0x23000) -> [0x23000, 0x24000) */
        assert(NT_SUCCESS(VmBindTrimRangeLocked(&as_pool[72], 0x22000ULL, 0x1000, &detached)));
        assert(IsListEmpty(&detached) && tail->Iova == 0x23000ULL && tail->Range == 0x1000 && tail->ObjOffset == 0x4000);
        /* Full cover removes both big and tail */
        assert(NT_SUCCESS(VmBindTrimRangeLocked(&as_pool[72], 0x20000ULL, 0x4000, &detached)));
        unsigned removed = 0;
        while (!IsListEmpty(&detached)) {
            PLIST_ENTRY de = detached.Flink;
            RemoveEntryList(de);
            free(CONTAINING_RECORD(de, A740_BO_VMBIND, Link));
            ++removed;
        }
        assert(removed == 2);
    }
    AllocRelease(a);
    assert(!shell.VidMmBackingAlloc && !shell.SubmitPins && shell.Refs == 1);
    a = allocation(TOPAZGPU_ALLOC_VIDMM_BO);
    a->Bo = MsmBoAcquireVidMmShell(3, 4096, a);
    assert(a->Bo == &shell);
    AllocRelease(a);
    assert(!shell.VidMmBackingAlloc && shell.Refs == 1);
    assert(OwnDel(&dev, &shell) && IsListEmpty(&dev.OwnedBos) && !process_refs);
    puts("PASS: GEM owner, UMD wrapper, 70 VMA rollbacks and late process release");
    return 0;
}
"""

if __name__ == "__main__":
    main()
