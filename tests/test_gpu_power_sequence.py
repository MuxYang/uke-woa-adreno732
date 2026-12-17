"""Model Cliffs clock ownership and inject pending work at each D3 drain gate."""
from kernel_host import SRC, routine, run_host_test

MODEL = r"""
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define VOID void
#define TRUE 1
#define FALSE 0
#define ADRENO_TARGET_UKE 1
#define NT_SUCCESS(x) ((x)>=0)
#define MAXULONG UINT32_MAX
#define STATUS_SUCCESS 0
#define STATUS_IO_TIMEOUT (-2)
#define STATUS_DEVICE_NOT_READY (-3)
#define STATUS_OBJECT_NAME_NOT_FOUND ((NTSTATUS)0xc0000034u)
#define LogPrint(...) ((void)0)
#define RTL_NUMBER_OF(a) (sizeof(a)/sizeof(*(a)))
#define DsbSy() ((void)0)
#define DmbSy() ((void)0)
#define StallUs(t) ((void)(t))
typedef uint32_t ULONG,BOOLEAN;
typedef uint64_t ULONGLONG;
typedef int32_t LONG,NTSTATUS;
typedef void *PVOID;
typedef uint8_t UCHAR;
typedef const char *PCSTR;
"""
HW = r"""
static _Alignas(4) UCHAR g_Gcc[0x80000],g_Gpucc[0x10000];
#define REG(base,off) (*(volatile ULONG*)((base)+(off)))
#define R32(b,o) REG(b,o)
static struct {BOOLEAN CxAccessible,CxRequested,ConfigClock,Gmxc; ULONG GccVotes,Votes;} g_UkeArb;
static unsigned gx, masks, rails, closed, fault, acquired, missing;
static void W32(volatile UCHAR *base,ULONG off,ULONG v) {
    assert(!rails && !closed);
    if(base==g_Gpucc) {
        if(off==GPUCC_GX_GDSCR) {
            assert(v&1);
            gx=1;
            if(fault!=1) REG(base,GPUCC_GX_CFG_GDSCR)=1<<15;
        } else if(off==GPUCC_CX_GDSCR) {
            /* SW-collapsing CX GDSC while GMU HW_CTRL is latched wedges resume. */
            assert(0 && "GPUCC_CX_GDSCR must not be SW-collapsed in UkePowerOffLocked");
        } else if(off==GPUCC_PLL0_BASE||off==GPUCC_PLL1_BASE) {
            assert(gx&&!(v&1));
            if(!(v&4)) {
                assert(!REG(base,off+PLL_OFF_OPMODE));
                masks|=off?2:1;
                if(fault!=2)v&=0x7fffffff;
            }
        } else if(off==PLL_OFF_OPMODE||off==GPUCC_PLL1_BASE+PLL_OFF_OPMODE) {
            assert(!(REG(base,off-4)&1)&&!v);
        } else {
            /* Critical/AON GPUCC clocks must never be gated in UkePowerOffLocked,
             * and consumer branches must only be disabled after both PLLs. */
            assert(off!=GPUCC_AHB_CBCR && off!=GPUCC_HUB_AON_CBCR && off!=GPUCC_CXO_AON_CBCR);
            assert(gx&&masks==3&&!(v&1));
            if(fault==3&&off==GPUCC_CX_GMU_CBCR)return;
        }
    } else if(off==GCC_APCS_CLK_BR_ENA_VOTE) {
        assert(gx && masks==3 && v==0x44);
    } else if(off==GCC_GPU_CFG_AHB_CBCR) {
        assert(REG(g_Gcc,GCC_APCS_CLK_BR_ENA_VOTE)==0x44);
    }
    REG(base,off)=v;
}
static NTSTATUS UkeArbVoteArcLocked(PCSTR name,ULONG level) {
    static const char *const names[]={"mx.lvl","cx.lvl","mxc.lvl","gfx.lvl"};
    assert(!closed);
    if(level){
        assert(acquired<4 && !rails);
        if(!strcmp(name,"gmxc.lvl")){
            assert(missing==3 && acquired==2);
            return STATUS_OBJECT_NAME_NOT_FOUND;
        }
        assert(!strcmp(name,names[acquired]));
        assert(level==(acquired==3?192u:256u));
        if(missing==acquired+1)return STATUS_OBJECT_NAME_NOT_FOUND;
        ++acquired;
        return STATUS_SUCCESS;
    }
    assert(rails<acquired && !strcmp(name,names[acquired-1-rails]));
    assert(!(REG(g_Gcc,GCC_GPU_CFG_AHB_CBCR)&1));
    ++rails;
    return fault==4 && rails==1?-4:0;
}
static NTSTATUS UkeArbDisconnectLocked(void) {
    assert(rails==acquired&&!closed++);
    assert(g_UkeArb.Votes==(fault==4 ? 1u<<(acquired-1) : 0u));
    if(fault!=5)g_UkeArb.Votes=0;
    return fault==5?-5:0;
}
#define A740_PREEMPT_FAULTED 9
#define A740_CP_RB_RPTR 0
#define A740_CP_RB_WPTR 1
#define MEMPTRS_RING(r) (16u*(r))
#define MEMPTRS_OFF_FENCE_BR 4
#define MEMPTRS_OFF_ACTIVE_IB 11
static ULONG g_PreemptState,g_HwWedged,g_CurRing,g_ActiveRings=4,g_MemptrsVa[64];
static ULONG g_RingSubmittedFence[4],g_RingWptr[4],other,reg[0x211],keep,now;
static void HwRepairPreemptStopDirql(void){assert(keep);}
static void HwPreemptTriggerDirql(void){assert(keep);}
static int HwAnyOtherRingPendingDirql(void){return other;}
#define KgslR32(o) reg[o]
static int HwKeepaliveVote(BOOLEAN v){assert(v!=keep);keep=v;return 1;}
#define KeQueryInterruptTime() (now*10000ULL)
static NTSTATUS HwSynchronizeRuntime(BOOLEAN (*fn)(void *),void *ctx){return fn(ctx)?0:-3;}
static void SleepMs(unsigned ms){
    now+=ms;
    if(now==12) g_MemptrsVa[3*16+4]=5;
}
"""
CASES = r"""
int main(void) {
    /* A failed boot takes the same power-off path before enabling CFG AHB. */
    for(missing=1;missing<=3;++missing) {
        acquired=rails=closed=0;
        assert(UkeArbRailsLocked(TRUE)==STATUS_OBJECT_NAME_NOT_FOUND);
        assert(acquired==missing-1 && g_UkeArb.Votes==(1u<<acquired)-1);
        assert(!UkePowerOffLocked() && closed==1 && rails==acquired && !g_UkeArb.Votes);
    }
    for(missing=0;missing<=4;missing+=4) for(fault=0;fault<=5;fault++) {
        gx=masks=rails=closed=acquired=0;
        assert(!UkeArbRailsLocked(TRUE));
        assert(acquired==(missing?3u:4u) && g_UkeArb.Votes==(1u<<acquired)-1);
        memset(g_Gpucc,1,sizeof(g_Gpucc));
        memset(g_Gcc,1,sizeof(g_Gcc));
        REG(g_Gpucc,GPUCC_GX_CFG_GDSCR)=0;
        REG(g_Gpucc,GPUCC_PLL0_BASE)=REG(g_Gpucc,GPUCC_PLL1_BASE)=0x80000005;
        REG(g_Gcc,GCC_APCS_CLK_BR_ENA_VOTE)=0x18044;
        g_UkeArb.ConfigClock=g_UkeArb.CxRequested=g_UkeArb.CxAccessible=1;
        g_UkeArb.GccVotes=0x18000;
        int status=UkePowerOffLocked();
        assert(status==(fault==0?0:fault==4?-4:fault==5?-5:STATUS_IO_TIMEOUT));
        assert(masks==3&&rails==acquired&&closed==1&&!g_UkeArb.GccVotes);
    }
    g_RingSubmittedFence[3]=5;
    assert(!HwDrainD3Locked()&&now==12&&!keep);
    for(int i=0;i<4;i++) {
        g_MemptrsVa[16*i+11]=1;
        assert(HwDrainD3Locked()==STATUS_IO_TIMEOUT&&!keep);
        g_MemptrsVa[16*i+11]=0;
    }
    other=1;
    assert(HwDrainD3Locked()==STATUS_IO_TIMEOUT&&!keep);
    other=0;
    reg[0]=reg[1]=g_RingWptr[0]=7;
    reg[0x210]=2;
    assert(HwDrainD3Locked()==STATUS_IO_TIMEOUT&&!keep);
    reg[0x210]=0;
    assert(!HwDrainD3Locked()&&!keep);
    g_PreemptState=A740_PREEMPT_FAULTED;
    assert(HwDrainD3Locked()==STATUS_DEVICE_NOT_READY&&!keep);
    puts("PASS: GPUCC/GCC ordering, three/four ARC votes, partial boot unwind, four-ring fence and CP drain");
}
"""
if __name__ == "__main__":
    source = (SRC / "hw.c").read_text()
    constants = source[source.index("#define GCC_GPLL0_MODE"):source.index("#define GMU_CM3_SYSRESET")]
    code = MODEL + constants + HW
    for signature in ("static NTSTATUS UkeArbRailsLocked(", "static BOOLEAN PollReg(", "static BOOLEAN UkeDisableBranch(",
                      "static NTSTATUS UkePowerOffLocked(", "static BOOLEAN HwD3IdleSync(",
                      "static NTSTATUS HwDrainD3Locked("):
        code += routine(source, signature)
    run_host_test("gpu_power_sequence", code + CASES)
