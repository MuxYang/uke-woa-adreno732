#!/usr/bin/env python3
"""Exercise compositor dependency collection and image handoff with real KMD routines."""
from kernel_host import SRC, routine, run_host_test


def main() -> None:
    msm = (SRC / "msm.c").read_text()
    code = MODEL
    code += msm[msm.index("typedef struct _SUBMIT_DEPS"):msm.index("static NTSTATUS SubmitWaitInputs(")]
    for signature in ("static VOID BoClearWsiLocked(", "static BOOLEAN BoHasExtraMappingsLocked(",
                      "static VOID BoUpdateSharedListLocked(", "static int MsmPublishWsiImage(",
                      "static BOOLEAN MsmWsiSerialMatchesLocked(", "static BOOLEAN MsmConsumerBusyLocked(",
                      "static ULONG MsmReadPresentFence(", "static __u32 MsmSampleScanout(",
                      "VOID MsmBoRelease("):
        code += routine(msm, signature)
    run_host_test("wsi-handoff", code + CASES)


MODEL = r"""
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "msm_validate.h"
#include "msm_present.h"
typedef unsigned ULONG;
typedef int32_t LONG;
typedef int64_t LONG64;
typedef void VOID, *PVOID;
typedef int BOOLEAN;
typedef struct { LONG64 QuadPart; } LARGE_INTEGER;
enum { FALSE, TRUE, STATUS_SUCCESS = 0, A740_NR_RINGS = 4, SYNCOBJ_MAX = 8, BO_MAX = 256 };
typedef struct link { struct link *Flink; } LIST_ENTRY, *PLIST_ENTRY;
#define CONTAINING_RECORD(e,t,f) ((t *)((char *)(e) - offsetof(t,f)))
#define RTL_NUMBER_OF(a) (sizeof(a) / sizeof((a)[0]))
#define NT_ASSERT assert
#define RtlZeroMemory(d,n) memset(d,0,n)
#define InterlockedExchange(p,v) __atomic_exchange_n(p,v,__ATOMIC_SEQ_CST)
#define InterlockedExchange64 InterlockedExchange
#define InterlockedCompareExchange(p,a,b) __sync_val_compare_and_swap(p,b,a)
#define InterlockedCompareExchange64 InterlockedCompareExchange
#define KeClearEvent(e) (*(e)=0)
#define InsertTailList(head,entry) assert(0)
#define RemoveEntryList(entry) assert(0)
#define KeWaitForSingleObject(p,a,b,c,d) lock(p,d)
#define KeReleaseMutex(p,w) do {assert(*(p)); *(p)=0;} while (0)
static int g_BoLock, g_SyncLock, reset, physical, d3, held=1;
static LONG64 g_DwmFlipSnapshot;
typedef uint64_t ULONGLONG;
static void *pid=&held;
#define PsGetCurrentProcessId() pid
#define PsGetCurrentProcess() pid
static int lock(int *p, LARGE_INTEGER *timeout) {
    if (*p && timeout) return 1;
    assert(!g_BoLock && !g_SyncLock);
    *p = 1;
    return 0;
}
typedef struct { ULONG ring[4]; } A740_AS;
typedef struct { LIST_ENTRY Link; A740_AS *As; int PtesMapped, WsiProducer, WsiCompositor; } A740_BO_VMA;
typedef struct alloc {
    struct topazgpu_alloc Desc;
    struct bo *Bo;
    LONG64 WsiReadySerial;
    void *WsiProducerPid;
    ULONG WsiReadFence;
    int WsiRecycled;
} A740_ALLOCATION;
typedef struct bo {
    LIST_ENTRY Vmas, SharedLink;
    A740_AS *PrimaryAs;
    A740_ALLOCATION *WsiAllocation;
    ULONG Handle, LastRing, LastFence, SubmitPins, Size, OwnerAsid, Madv, ConsumerFence;
    LONG LastWriteFence;
    int Refs, Mdl, PresentedDwmSubmitSeq, UntrackedAccess, HasVmBind, OnSharedList, DmaBufPins;
    __u64 ScanId;
} A740_BO;
typedef struct { int Active; PVOID Owner; ULONG fence; } A740_SYNCOBJ;
typedef struct {
    int Registered, Wake, ConsumerFence, Physical, Consumer, Transient;
    int DxgiReplaced, Reclaimed, Pinned, Redirected;
    __u64 PresentSerial;
} MSM_SCANOUT_WAIT;
static LIST_ENTRY g_SharedBos;
static A740_AS app, dwm, third;
static A740_BO image;
static A740_SYNCOBJ objs[SYNCOBJ_MAX], *g_SyncObjs=objs;
static ULONG generation=4;
static A740_BO *BoGet(ULONG h) {assert(g_BoLock); return h==image.Handle ? &image : NULL;}
static void BoFreeLocked(A740_BO *b,int force) {assert(!force && !b->Refs && !b->WsiAllocation);}
static int OwnHasLocked(PVOID o,A740_BO *b) {return o==&app && b==&image;}
static ULONG OwnerProcessAsid(PVOID o) {assert(o==&app); return 7;}
static A740_AS *OwnerAsPeek(PVOID o) {return o;}
static ULONG HwQueueTag(ULONG r) {return generation|r;}
static int HwReady(void) {return 1;}
static int HwWedged(void) {return 0;}
static int HwIsAdapterInD3(void) {return d3;}
static int HwIsFenceDonePublic(ULONG f) {return f<=10;}
static ULONG HwAsLastRingFence(A740_AS *as,ULONG r) {return as->ring[r];}
static int SyncobjCheckPointLocked(A740_SYNCOBJ *s,ULONG pt,ULONG flags,ULONG *out) {
    assert(g_SyncLock && !pt && !flags && !out);
    if (reset) generation+=4;
    return HwIsFenceDonePublic(s->fence);
}
static A740_BO_VMA *BoFindVmaLocked(A740_BO *b,A740_AS *as) {
    for(PLIST_ENTRY l=b->Vmas.Flink; l!=&b->Vmas; l=l->Flink) {
        A740_BO_VMA *v=CONTAINING_RECORD(l,A740_BO_VMA,Link);
        if(v->As==as) return v;
    }
    return NULL;
}
static int DispScanoutBusy(A740_BO *b,int *v) {assert(b==&image);return *v=physical;}
static int OwnProcessStillHoldsLocked(void *proc,A740_BO *b) {assert(b==&image && proc==pid);return held;}
static ULONG BoMaxInFlightFenceLocked(A740_BO *b) {return b->LastFence;}
static ULONG MsmBoLastFenceFast(A740_BO *b) {return b->LastFence;}
"""

CASES = r"""
int main(void) {
    struct topazgpu_escape packet={.magic=TOPAZGPU_ESC_MAGIC,.nr=0x1009,.size=16};
    assert(!MsmValidateEscape(&packet) && sizeof(struct topazgpu_wsi_present_ready)==16);
    packet.size=15;
    assert(MsmValidateEscape(&packet)==-22);
    packet.size=17;
    assert(MsmValidateEscape(&packet)==-22);
    A740_BO_VMA p={.As=&app,.PtesMapped=1}, c={.As=&dwm,.PtesMapped=1}, x={.As=&third,.PtesMapped=1};
    A740_ALLOCATION al={.Desc={.magic=TOPAZGPU_ALLOC_MAGIC,.bo=42,.width=32,.height=32,
                         .pitch=128,.flags=TOPAZGPU_ALLOC_F_PRESENT},.Bo=&image};
    image=(A740_BO){.WsiAllocation=&al,.Handle=42,.OwnerAsid=7,.Refs=1,.Mdl=1,.ScanId=600,
        .Size=4096,.PrimaryAs=&app,.LastRing=2,.LastWriteFence=13,.LastFence=13,.OnSharedList=1};
    image.Vmas.Flink=&p.Link; p.Link.Flink=&c.Link; c.Link.Flink=&image.Vmas;
    g_SharedBos.Flink=&image.SharedLink; image.SharedLink.Flink=&g_SharedBos;
    app.ring[2]=13;
    A740_BO *list[]={&image};
    SUBMIT_DEPS deps;
    SubmitCollectDepsLocked(&deps,list,1,&dwm,0,TRUE);
    assert(deps.Pending && deps.Wait[2]==13 && !deps.WsiImages);

    /* The completed image is frame 10. The renderer has queued 11..13. */
    struct topazgpu_wsi_present_ready req={42,2,0x100000001ULL};
    objs[2]=(A740_SYNCOBJ){1,&app,11};
    assert(MsmPublishWsiImage(&app,&req)==-11);
    assert(MsmPublishWsiImage(&dwm,&req)==-22);
    assert(!p.WsiProducer && !al.WsiReadySerial);
    objs[2].fence=10;
    d3=1;
    assert(MsmPublishWsiImage(&app,&req)==-19);
    d3=0; reset=1;
    assert(MsmPublishWsiImage(&app,&req)==-19);
    reset=0;
    image.HasVmBind=1;
    assert(MsmPublishWsiImage(&app,&req)==-38);
    image.HasVmBind=0;
    assert(!MsmPublishWsiImage(&app,&req) && p.WsiProducer);
    assert(!MsmReadPresentFence(&al,FALSE) && !MsmReadPresentFence(&al,TRUE));
    assert(image.LastFence==13 && image.LastWriteFence==13);
    image.SubmitPins=1;
    assert(MsmReadPresentFence(&al,FALSE)==13);
    image.SubmitPins=0;
    SubmitCollectDepsLocked(&deps,list,1,&dwm,0,TRUE);
    assert(!deps.Pending && deps.Shared && deps.WsiImages==1);
    SubmitCollectDepsLocked(&deps,NULL,0,&dwm,0,TRUE);
    assert(!deps.Pending && deps.WsiImages==1);
    SubmitCollectDepsLocked(&deps,list,1,&dwm,0,FALSE);
    assert(deps.Wait[2]==13);
    c.Link.Flink=&x.Link; x.Link.Flink=&image.Vmas; third.ring[1]=14;
    BoUpdateSharedListLocked(&image);
    assert(!p.WsiProducer && !al.WsiReadySerial && MsmReadPresentFence(&al,FALSE)==13);
    assert(MsmPublishWsiImage(&app,&req)==-38);
    SubmitCollectDepsLocked(&deps,list,1,&dwm,0,TRUE);
    assert(deps.Wait[2]==13 && deps.Wait[1]==14);
    c.Link.Flink=&image.Vmas;
    image.DmaBufPins=1;
    assert(MsmPublishWsiImage(&app,&req)==-38);
    SubmitCollectDepsLocked(&deps,NULL,0,&dwm,0,TRUE);
    assert(deps.Wait[2]==13);
    image.DmaBufPins=0;
    assert(!MsmPublishWsiImage(&app,&req));
    /* Normal shared storage in the same two address spaces still orders work. */
    A740_BO other=image;
    A740_BO_VMA a={.As=&app,.PtesMapped=1}, b={.As=&dwm,.PtesMapped=1};
    other.WsiAllocation=NULL;
    other.Vmas.Flink=&a.Link; a.Link.Flink=&b.Link; b.Link.Flink=&other.Vmas;
    image.SharedLink.Flink=&other.SharedLink;
    SubmitCollectDepsLocked(&deps,list,1,&dwm,0,TRUE);
    assert(deps.Wait[2]==13 && deps.WsiImages==1);
    image.SharedLink.Flink=&g_SharedBos;

    MSM_SCANOUT_WAIT w={.PresentSerial=req.present_serial};
    __u64 id=0;
    int vsync=0;
    physical=1;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    physical=0; image.ConsumerFence=14;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    assert(al.WsiReadySerial && w.Physical==1 && w.Consumer==1);
    image.ConsumerFence=10; w.PresentSerial=1;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_RETIRED && al.WsiReadySerial);
    w.PresentSerial=req.present_serial;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_RETIRED && !al.WsiReadySerial);
    assert(MsmReadPresentFence(&al,FALSE)==13);
    assert(SubmitWsiPairLocked(&image,&dwm));
    assert(!MsmPublishWsiImage(&app,&req));
    /* The resident list also stamps unrelated reads 14 and 15. */
    image.LastRing=0; image.LastFence=dwm.ring[0]=15;
    image.ConsumerFence=0;
    SubmitStampConsumerLocked(&image,&dwm,9,TRUE);
    assert(!al.WsiReadFence);
    image.PresentedDwmSubmitSeq=2;
    SubmitStampConsumerLocked(&image,&dwm,10,TRUE);
    SubmitStampConsumerLocked(&image,&dwm,15,TRUE);
    SubmitStampConsumerLocked(&image,&dwm,14,TRUE);
    assert(al.WsiReadFence==10 && c.WsiCompositor);
    SubmitCollectDepsLocked(&deps,list,1,&app,2,TRUE);
    assert(deps.Wait[0]==15);
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    w.DxgiReplaced=1;
    w.PresentSerial=1;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    w.PresentSerial=req.present_serial;
    pid=&third;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    pid=&held; held=0;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    held=1; physical=1;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY);
    physical=0; image.SubmitPins=1;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY && w.Pinned==1);
    image.SubmitPins=0; image.PresentedDwmSubmitSeq=4;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY && w.Redirected==1);
    image.PresentedDwmSubmitSeq=0; al.WsiReadFence=12;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_BUSY && !w.Reclaimed);
    al.WsiReadFence=10;
    assert(MsmSampleScanout(&w,42,&id,&vsync)==TOPAZGPU_SCANOUT_RETIRED && w.Reclaimed);
    assert(!al.WsiReadySerial && al.WsiRecycled && image.ConsumerFence==15 && image.LastFence==15);
    SubmitCollectDepsLocked(&deps,list,1,&app,2,TRUE);
    assert(!deps.Pending && deps.WsiImages==1);
    SubmitCollectDepsLocked(&deps,list,1,&app,2,FALSE);
    assert(deps.Wait[0]==15);
    dwm.ring[1]=16;
    SubmitCollectDepsLocked(&deps,list,1,&app,2,TRUE);
    assert(deps.Wait[1]==16 && !deps.Wait[0]);
    image.SharedLink.Flink=&other.SharedLink;
    SubmitCollectDepsLocked(&deps,list,1,&app,2,TRUE);
    assert(deps.Wait[0]==15 && deps.Wait[1]==16);
    image.SharedLink.Flink=&g_SharedBos;
    SubmitStampConsumerLocked(&image,&dwm,16,FALSE);
    assert(!al.WsiRecycled && !al.WsiReadFence && image.ConsumerFence==16);
    assert(!MsmPublishWsiImage(&app,&req) && !al.WsiReadFence);
    BoClearWsiLocked(&image);
    assert(!al.WsiReadySerial && !p.WsiProducer && !c.WsiCompositor && !al.WsiRecycled);
    assert(!MsmPublishWsiImage(&app,&req));
    MsmBoRelease(&image,&al);
    assert(!image.WsiAllocation && !al.WsiReadySerial && !p.WsiProducer);
    assert(!g_BoLock && !g_SyncLock);
    puts("PASS: WSI producer, compositor, delayed retirement, shared dependencies, reset and teardown");
    return 0;
}
"""

if __name__ == "__main__":
    main()
