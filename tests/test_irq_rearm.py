#!/usr/bin/env python3
"""Verify actual SM7675 interrupt recovery with a distributor register model."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    source = (SRC / "hw.c").read_text()
    sample_end = source.index("} A740_IRQ_SAMPLE;")
    sample_start = source.rindex("typedef struct {", 0, sample_end)
    platform = (SRC / "uke_a732_cfg.h").read_text().splitlines(keepends=True)
    lines = "".join(line for line in platform if line.startswith(("#define UKE_KGSL_GSI ", "#define UKE_DPU_GSI ")))
    code = PRELUDE + lines + source[sample_start:sample_end] + "} A740_IRQ_SAMPLE;\n"
    stall_end = source.index("static A740_IRQ_SAMPLE g_PendingIrqSample;")
    code += source[sample_end + len("} A740_IRQ_SAMPLE;"):stall_end]
    code += SUBMISSION
    for header in ("a740_preempt.h", "a740_sched.h"):
        code += "".join(line for line in (SRC / header).read_text().splitlines(keepends=True)
                        if line.startswith(("#define A740_RBBM_INT_MASK ", "#define A740_RBBM_INT_STATUS ",
                                            "#define A740_RBBM_INT_FENCE_BITS ", "#define A740_RBBM_INT_CP_SW ")))
    code += MMIO
    code += source[source.index("#define UKE_GICD_ICPENDR"):source.index("static BOOLEAN HwStalledSpi(")]
    for signature in ("static VOID HwReadGicSpiState(", "static VOID HwReadGicSpiDetail(",
                      "static BOOLEAN HwStalledSpi(", "static VOID HwSampleSpi(",
                      "static NTSTATUS HwClearMaskedSpi(", "BOOLEAN HwDpuIrqPending(",
                      "NTSTATUS HwClearStaleDpuPending(", "static VOID HwSampleIrqDirql(",
                      "static VOID HwCheckSubmitIrqDirql("):
        code += routine(source, signature)
    run_host_test("irq-rearm", code + CASES)


PRELUDE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define ADRENO_TARGET_UKE 1
#define A740_GIC_INTID_GPU UKE_KGSL_GSI
#define A740_GIC_INTID_MDSS UKE_DPU_GSI
#define NT_ASSERT assert
#define FALSE 0
#define TRUE 1
#define MAXULONG UINT32_MAX
typedef int64_t LONGLONG;
enum { STATUS_SUCCESS, STATUS_NOT_FOUND, STATUS_DEVICE_BUSY, STATUS_DEVICE_NOT_READY };
typedef int BOOLEAN, NTSTATUS;
typedef void VOID;
typedef uint32_t ULONG, *PULONG;
typedef uint64_t ULONGLONG, *PULONGLONG;
static ULONG regs[0x8000 / 4], *g_Gicd = regs;
static unsigned online = 1, refs, writes, stuck, target, barriers;
static BOOLEAN HwEnterRuntime(void) { refs += online; return online; }
static VOID HwLeaveRuntime(void) { assert(refs == 1); --refs; }
static VOID DsbSy(void) { ++barriers; }
static ULONG R32(const ULONG *base, ULONG offset)
{
    assert(base == regs && offset % 4 == 0 && offset < sizeof regs);
    return base[offset / 4];
}
static VOID W32(ULONG *base, ULONG offset, ULONG value)
{
    assert(base == regs && barriers && offset == 0x280 + 4 * (target / 32));
    assert(value == (1u << (target % 32)));
    ++writes;
    if (!stuck) base[(offset - 0x80) / 4] &= ~value;
}
"""

SUBMISSION = r"""
static A740_IRQ_SAMPLE g_PendingIrqSample;
typedef struct {
    ULONG Seq, IrqStallCount;
    BOOLEAN IrqStall;
    A740_IRQ_SAMPLE IrqSample;
    NTSTATUS IrqRecovery;
} A740_FLUSH_CTX;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
static ULONG g_IrqCount, g_OuterIsrEntries, g_LastIsrCpu, g_IrqStallReports;
static ULONG g_LastPendingIrqBits, g_LastCheckedIrqCount;
static LONGLONG g_PendingIrqQpc, g_LastIsrQpc, tick;
static const LONGLONG g_QpcFrequency = 1000000;
#define InterlockedCompareExchange(p, a, b) (*(p))
#define InterlockedCompareExchange64(p, a, b) (*(p))
static LARGE_INTEGER KeQueryPerformanceCounter(void *ignore)
{
    assert(!ignore);
    return (LARGE_INTEGER){tick};
}
"""

MMIO = r"""
static ULONG rbbmMask, rbbmStatus, maskWrites;
static ULONG KgslR32(ULONG reg)
{
    assert(reg == A740_RBBM_INT_MASK || reg == A740_RBBM_INT_STATUS);
    return reg == A740_RBBM_INT_MASK ? rbbmMask : rbbmStatus;
}
static VOID KgslW32(ULONG reg, ULONG value)
{
    assert(reg == A740_RBBM_INT_MASK && ((value == 0) != (rbbmMask == 0)));
    rbbmMask = value;
    ++maskWrites;
}
"""

CASES = r"""
static void setup(unsigned id)
{
    memset(regs, 0, sizeof regs);
    regs[0] = 0xd2;
    target = id;
    writes = barriers = stuck = 0;
    const unsigned word = id / 32, bit = 1u << (id % 32);
    regs[0x080 / 4 + word] = bit;
    regs[0x100 / 4 + word] = bit;
    regs[0x200 / 4 + word] = bit | (bit >> 1);
}

static A740_FLUSH_CTX observe(ULONG event, unsigned us, unsigned pending)
{
    A740_FLUSH_CTX fc = {0};
    tick += us;
    fc.Seq = (ULONG)tick;
    ULONG bit = 1u << (target % 32);
    regs[0x200 / 4 + target / 32] = pending ? bit : 0;
    rbbmStatus = event;
    HwCheckSubmitIrqDirql(&fc);
    assert(rbbmStatus == event && rbbmMask == (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW));
    return fc;
}

static void stale_positive(void)
{
    const ULONG fence = A740_RBBM_INT_FENCE_BITS;
    setup(UKE_KGSL_GSI);
    rbbmMask = fence | A740_RBBM_INT_CP_SW;
    assert(!observe(fence, 1, 1).IrqStall);
    assert(observe(fence, 1000, 1).IrqRecovery == STATUS_SUCCESS);
    /* The second interval lacks a pending SPI at its start. */
    assert(!observe(fence, 1, 0).IrqStall);
    assert(observe(fence, 1000, 1).IrqRecovery == STATUS_NOT_FOUND);
    assert(writes == 1 && maskWrites == 2 && g_FirstIrqStall.Before.Pending);
}

static void repeated_stalls(void)
{
    const ULONG fence = A740_RBBM_INT_FENCE_BITS, cp = A740_RBBM_INT_CP_SW;
    setup(UKE_KGSL_GSI);
    /* Fresh runtime after S4. */
    maskWrites = g_IrqStallReports = g_LastPendingIrqBits = 0;
    g_FirstIrqStall.Valid = FALSE;
    rbbmMask = fence | cp;
    /* Preserve the first report even though the SPI did not qualify. */
    assert(!observe(cp, 10, 0).IrqStall);
    assert(observe(cp, 1000, 1).IrqRecovery == STATUS_NOT_FOUND);
    assert(!writes && !maskWrites && g_FirstIrqStall.Valid);
    ULONG first = g_FirstIrqStall.Seq;
    assert(!g_FirstIrqStall.Before.Pending && g_FirstIrqStall.After.Pending);
    /* A new source must qualify on its own pair of observations. */
    assert(!observe(fence, 1, 1).IrqStall);
    assert(observe(fence, 1000, 1).IrqRecovery == STATUS_SUCCESS);
    assert(writes == 1 && maskWrites == 2);
    assert(g_FirstIrqStall.Seq == first && g_FirstIrqStall.Before.Status == cp);
    /* A single pending indication cannot borrow a previous good sample. */
    assert(!observe(fence, 1, 0).IrqStall);
    assert(observe(fence, 1000, 1).IrqRecovery == STATUS_NOT_FOUND);
    assert(writes == 1 && maskWrites == 2);
    assert(!observe(cp, 1, 1).IrqStall);
    ++g_IrqCount;
    assert(!observe(cp, 1000, 1).IrqStall);
    assert(!observe(cp | fence, 750, 1).IrqStall);
    /* The fence appeared later and cannot inherit the CP timestamp. */
    assert(!observe(fence, 250, 1).IrqStall);
    assert(!observe(fence, 999, 1).IrqStall);
    assert(observe(fence, 1, 1).IrqRecovery == STATUS_SUCCESS);
    assert(writes == 2 && maskWrites == 4);
    /* A concurrent fault must be handled by the ISR, never by the probe. */
    rbbmMask |= 2u;
    A740_FLUSH_CTX fc = {0};
    rbbmStatus = cp | 2u;
    regs[0x200 / 4 + target / 32] = 1u << (target % 32);
    HwCheckSubmitIrqDirql(&fc);
    tick += 1000;
    HwCheckSubmitIrqDirql(&fc);
    assert(fc.IrqRecovery == STATUS_NOT_FOUND && writes == 2 && maskWrites == 4);
}

int main(void)
{
    unsigned word = UKE_DPU_GSI / 32, bit = 1u << (UKE_DPU_GSI % 32);
    setup(UKE_DPU_GSI);
    assert(HwDpuIrqPending());
    assert(HwClearStaleDpuPending() == STATUS_SUCCESS);
    assert(writes == 1 && barriers == 2 && regs[0x200 / 4 + word] == (bit >> 1));
    assert(!HwDpuIrqPending() && !refs);
    assert(HwClearStaleDpuPending() == STATUS_NOT_FOUND && writes == 1);
    for (unsigned i = 0; i < 7; ++i) {
        setup(UKE_DPU_GSI);
        assert(HwDpuIrqPending());
        switch (i) {
            case 0: regs[0x300 / 4 + word] |= bit; break;
            case 1: regs[0x100 / 4 + word] = 0; break;
            case 2: regs[0x200 / 4 + word] = 0; break;
            case 3: regs[0x080 / 4 + word] = 0; break;
            case 4: regs[0xc00 / 4 + target / 16] = 2u << (2 * (target % 16)); break;
            case 5: regs[0] |= 1u << 31; break;
            case 6: g_Gicd = NULL; break;
        }
        assert(HwClearStaleDpuPending() == STATUS_NOT_FOUND);
        assert(!writes && !refs && !HwDpuIrqPending());
        g_Gicd = regs;
    }
    setup(UKE_DPU_GSI);
    online = 0;
    assert(!HwDpuIrqPending() && HwClearStaleDpuPending() == STATUS_DEVICE_NOT_READY);
    assert(!refs && !writes && !barriers);
    online = 1;
    stuck = 1;
    assert(HwClearStaleDpuPending() == STATUS_DEVICE_BUSY);
    assert(writes == 1 && !refs);
    setup(UKE_KGSL_GSI);
    assert(HwClearMaskedSpi(UKE_KGSL_GSI) == STATUS_SUCCESS && writes == 1);
    stale_positive();
    repeated_stalls();
    puts("PASS: isolated KGSL/MDSS clear, repeated stalls, source changes, ISR and S4 gates");
    return 0;
}
"""


if __name__ == "__main__":
    main()
