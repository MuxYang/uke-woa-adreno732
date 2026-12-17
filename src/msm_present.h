/* Portable presentation and FIFO dependency decisions shared with host tests. */
#pragma once
#include "msm_drm_k.h"
#include "adreno740_escape.h"

typedef struct _A740_SYNC_PT {
    __u64 Point;
    __u32 Fence;
    __u32 QueueTag; /* zero unless backed by a proven local FIFO */
} A740_SYNC_PT;

static inline int MsmQueuedFence(__u32 fence, __u32 tag, __u32 target, __u32 submitted)
{
    return fence && target && tag == target && submitted && (__s32)(submitted - fence) >= 0;
}

/* An empty submit executes no packet. Its inherited fence can only order
 * inputs at or before that exact fence, on the same queue generation. */
static inline __u32 MsmInheritedTag(int local, __u32 fence, __u32 tag,
                                    __u32 target, __u32 submitted)
{
    return local && MsmQueuedFence(fence, tag, target, submitted) ? target : 0;
}

/* A later signal covers a missing point, but cannot bypass any earlier
 * unretired fence. A point with Fence==0 may itself be waiting on that prefix. */
static inline int MsmTimelineOrdered(const A740_SYNC_PT *pts, __u32 count, __u64 point,
                                     __u32 target, __u32 submitted)
{
    __u64 cover = 0;
    for (__u32 i = 0; i < count; ++i)
        if (pts[i].Point >= point && (!cover || pts[i].Point < cover)) cover = pts[i].Point;
    if (!cover) return 0;
    for (__u32 i = 0; i < count; ++i)
        if (pts[i].Point <= cover && pts[i].Fence &&
            !MsmQueuedFence(pts[i].Fence, pts[i].QueueTag, target, submitted)) return 0;
    return 1;
}

/* Called only for an unsignaled input under the syncobj lock. */
static inline int MsmSubmitInputOrdered(const struct drm_msm_gem_submit_syncobj *in,
        int local, __u32 fence, __u32 binaryTag, const A740_SYNC_PT *pts,
        __u32 count, __u32 target, __u32 submitted)
{
    if (!local || !fence || (in->flags & ~MSM_SUBMIT_SYNCOBJ_RESET)) return 0;
    return in->point ? MsmTimelineOrdered(pts, count, in->point, target, submitted)
                     : MsmQueuedFence(fence, binaryTag, target, submitted);
}

/* Used only for redirected images with no explicit consumer reference. */
static inline int MsmConsumerReleased(__u32 baseline, __u64 flip)
{
    return (__u32)flip && (__s32)((__u32)(flip >> 32) - baseline) > 0;
}

static inline int MsmPollOnly(const struct topazgpu_wait_scanout_idle_v2 *w)
{
    return !w->timeout_ms || (w->flags & TOPAZGPU_SCANOUT_F_POLL_ONLY);
}

/* Units are 100 ns. All phases share this absolute interrupt-time deadline. */
static inline __u64 MsmScanoutSlice(__u64 now, __u64 deadline, int vsyncWake)
{
    if (now >= deadline) return 0;
    /* A confirmed physical owner has a VSync wake source. Keep a watchdog
     * for disabled/early VSync and shorter retries for transient lock misses. */
    __u64 cap = vsyncWake ? 80000ULL : 10000ULL;
    return deadline - now < cap ? deadline - now : cap;
}

typedef __u64 (*MSM_CLOCK)(void);
typedef __u32 (*MSM_SCANOUT_SAMPLE)(void *ctx, __u32 handle, __u64 *id, int *vsyncWake);
typedef void (*MSM_DELAY)(void *ctx, __u64 slice);

/* Sample both physical and consumer state after each wake. The ID survives
 * sleeps without retaining a BO reference or allowing handle reuse. */
static inline void MsmWaitScanoutV2(struct topazgpu_wait_scanout_idle_v2 *w,
                                    MSM_CLOCK now, MSM_SCANOUT_SAMPLE sample, MSM_DELAY delay, void *ctx)
{
    __u64 id = 0;
    __u64 deadline = now() + (__u64)w->timeout_ms * 10000ULL;
    w->reason = 0; /* present_serial is an opaque caller cookie */
    for (;;) {
        int vsyncWake = 0;
        w->result = sample(ctx, w->handle, &id, &vsyncWake);
        if (w->result != TOPAZGPU_SCANOUT_BUSY || MsmPollOnly(w)) return;
        __u64 slice = MsmScanoutSlice(now(), deadline, vsyncWake);
        if (!slice) {
            w->result = TOPAZGPU_SCANOUT_TIMEOUT;
            return;
        }
        delay(ctx, slice);
    }
}

static inline __u32 MsmScanoutResult(int lost, int valid, int busy)
{
    if (lost) return TOPAZGPU_SCANOUT_DEVICE_LOST;
    if (!valid) return TOPAZGPU_SCANOUT_INVALID_ALLOC;
    return busy ? TOPAZGPU_SCANOUT_BUSY : TOPAZGPU_SCANOUT_RETIRED;
}

static inline int MsmPresentImage(const struct topazgpu_alloc *a, __u32 handle, __u64 size)
{
    return a->magic == TOPAZGPU_ALLOC_MAGIC &&
           a->bo == handle && (a->flags & (TOPAZGPU_ALLOC_F_PRIMARY | TOPAZGPU_ALLOC_F_PRESENT)) &&
           a->width && a->height && a->pitch &&
           (__u64)a->bo_offset + (__u64)a->pitch * a->height <= size;
}

/* A hint alone does not prove the write targets this allocation. */
static inline int MsmExplicitProducer(const struct topazgpu_alloc *a, __u32 handle,
                                      __u64 size, __u32 write, int pinned, int untracked)
{
    return write && !pinned && !untracked && MsmPresentImage(a, handle, size);
}
