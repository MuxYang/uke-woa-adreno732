#pragma once

#include "msm_drm_k.h"
#include "a740_sched.h"

/* The hardware SMMU consumes 4 KiB leaf pages with 36-bit addresses.
 * A zero PFN in the synthetic MDL denotes a page still absent from VidMm. */
#define MSM_VIDMM_PAGE_SHIFT 12u
#define MSM_VIDMM_PFN_LIMIT (A740_PA_LIMIT >> MSM_VIDMM_PAGE_SHIFT)

/* DXGK_UPDATEPAGETABLEFLAGS.Repeat replicates a single PTE verbatim. */
static __inline __u32 MsmVidMmPteIndex(int repeat, __u32 index)
{
    return repeat ? 0 : index;
}

/* Intersect a leaf invalidation with one allocation in page units. This
 * also handles updates starting in the gap before the first allocation. */
static __inline __u32 MsmVidMmOverlap(__u64 base, __u64 bytes, __u64 va,
                                     __u32 count, __u64 *first)
{
    if (!base || ((base | bytes | va) & A740_PT_PAGE_MASK)) return 0;
    __u64 begin = base >> MSM_VIDMM_PAGE_SHIFT;
    __u64 end = begin + (bytes >> MSM_VIDMM_PAGE_SHIFT);
    __u64 low = va >> MSM_VIDMM_PAGE_SHIFT;
    __u64 high = low + count;
    if (low < begin) low = begin;
    if (high > end) high = end;
    if (low >= high) return 0;
    *first = low - begin;
    return (__u32)(high - low);
}

static __inline int MsmVidMmPageRange(__u64 offset, __u64 bytes, __u32 count)
{
    return (offset & ((1u << MSM_VIDMM_PAGE_SHIFT) - 1u)) == 0 &&
           offset < bytes && count && count <= ((bytes - offset) >> MSM_VIDMM_PAGE_SHIFT);
}

static __inline __u64 MsmVidMmSetPage(__u64 *slot, __u64 pfn, __u64 mapped)
{
    if (!*slot && pfn) ++mapped;
    if (*slot && !pfn) --mapped;
    *slot = pfn;
    return mapped;
}
