#!/usr/bin/env python3
"""Exercise KMD DMA-BUF ownership, MDL cache reporting and pin lifetimes."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    source = (SRC / "msm.c").read_text()
    header = (SRC / "adreno740.h").read_text()
    code = MODEL + routine(header, "static __inline BOOLEAN BoIsWc(")
    code += routine(source, "static VOID MsmDmaBufCallback(")
    run_host_test("dmabuf", code + CASES)


MODEL = r"""
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "adreno740_dmabuf.h"
#include "msm_validate.h"
#define UNREFERENCED_PARAMETER(x) (void)(x)
#define NT_ASSERT assert
#define NT_SUCCESS(s) ((s) >= 0)
#define STATUS_SUCCESS 0
#define STATUS_NOT_FOUND (-1)
#define STATUS_INVALID_DEVICE_STATE (-2)
#define STATUS_INVALID_PARAMETER (-3)
#define STATUS_ACCESS_DENIED (-4)
#define STATUS_NOT_SUPPORTED (-5)
#define STATUS_NO_MEMORY (-6)
#define PASSIVE_LEVEL 0
#define FALSE 0
#define TRUE 1
#define MSM_MADV_WILLNEED 0
#define KeGetCurrentIrql() irql
#define KeWaitForSingleObject(p, a, b, c, d) do { assert(!*(p)); *(p) = 1; } while (0)
#define KeReleaseMutex(p, b) do { assert(*(p)); *(p) = 0; } while (0)
typedef void VOID, *PVOID, *PEPROCESS;
typedef int NTSTATUS, BOOLEAN;
typedef struct {
    int Contiguous, ScatteredWc, VidMmBacked, Madv, Refs;
    unsigned Flags, DmaBufPins;
    size_t Size;
    void *Mdl;
} A740_BO;
static int g_BoLock, irql, residentStatus, released, cleared;
static struct { void *Flink; } g_Bos = { &g_BoLock };
static A740_BO bo;
static A740_BO *BoGet(unsigned h) { assert(g_BoLock); return h == 7 ? &bo : NULL; }
static int OwnProcessStillHoldsLocked(void *p, A740_BO *b) {
    assert(g_BoLock && b == &bo);
    return p == &bo;
}
static int BoEnsureResidentLocked(A740_BO *b) {
    assert(g_BoLock && b == &bo && !b->VidMmBacked);
    return residentStatus;
}
static void BoRemoveFromPurgeLruLocked(A740_BO *b) { assert(g_BoLock && b == &bo); }
static void BoClearWsiLocked(A740_BO *b) { assert(g_BoLock && b == &bo); ++cleared; }
static void BoFreeLockedEx(A740_BO *b, int force, int replace) {
    assert(g_BoLock && b == &bo && !force && replace && !b->DmaBufPins && !b->Refs);
    ++released;
}
"""

CASES = r"""
static void invoke(A740_DMABUF_REQ *r, unsigned op, int status) {
    r->Op = op;
    r->OutStatus = -99;
    MsmDmaBufCallback(NULL, r, NULL);
    assert(!g_BoLock && r->OutStatus == status);
}
int main(void) {
    A740_DMABUF_REQ req = {.Magic=A740_DMABUF_MAGIC, .Version=A740_DMABUF_VERSION,
                           .GemHandle=7, .OwnerProcess=&bo};
    bo = (A740_BO){.Refs=1, .Mdl=&released, .Size=24576, .Flags=MSM_BO_WC, .Madv=1};
    irql = 2;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_INVALID_DEVICE_STATE);
    irql = 0;
    bo.VidMmBacked = 1;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_NOT_SUPPORTED);
    bo.VidMmBacked = 0;
    residentStatus = STATUS_NO_MEMORY;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_NO_MEMORY);
    residentStatus = 0;
    req.OwnerProcess = &irql;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_ACCESS_DENIED);
    assert(!req.OutMdl && !req.Cookie && bo.Refs == 1 && !bo.DmaBufPins);
    assert(!cleared);
    req.OwnerProcess = &bo;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_SUCCESS);
    assert(cleared == 1);
    assert(req.OutFlags == A740_DMABUF_FLAG_CACHED && !bo.Madv);
    assert(req.OutMdl == bo.Mdl && req.OutSize == 24576 && req.Cookie == &bo);
    req.Cookie = NULL;
    invoke(&req, A740_DMABUF_OP_UNPIN, STATUS_NOT_FOUND);
    assert(bo.DmaBufPins == 1 && bo.Refs == 2);
    req.Cookie = &bo;
    invoke(&req, A740_DMABUF_OP_UNPIN, STATUS_SUCCESS);
    invoke(&req, A740_DMABUF_OP_UNPIN, STATUS_NOT_FOUND);
    assert(!bo.DmaBufPins && bo.Refs == 1 && !released);
    bo.Flags = MSM_BO_WC | TOPAZGPU_GEM_F_EXTERNAL_WC;
    bo.ScatteredWc = 1;
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_SUCCESS);
    assert(req.OutFlags == A740_DMABUF_FLAG_WC);
    invoke(&req, A740_DMABUF_OP_PIN, STATUS_SUCCESS);
    assert(bo.DmaBufPins == 2 && bo.Refs == 3);
    --bo.Refs; /* The GEM client closes before both importers. */
    invoke(&req, A740_DMABUF_OP_UNPIN, STATUS_SUCCESS);
    assert(!released && bo.Refs == 1 && bo.DmaBufPins == 1);
    invoke(&req, A740_DMABUF_OP_UNPIN, STATUS_SUCCESS);
    assert(released == 1);
    puts("PASS: DMA-BUF cache attributes, ownership, late unpin and paging exclusion");
    return 0;
}
"""

if __name__ == "__main__":
    main()
