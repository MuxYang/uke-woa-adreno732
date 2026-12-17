"""Exercise the actual Uke panel, power callbacks and cold MDSS register image."""
import re

from kernel_host import SRC, run_host_test

display = (SRC / "disp.c").read_text()
registers = "\n".join(
    line for name in ("disp.c", "disp_mpo.h", "dp_hw_core.h", "../mdp_scanout.h")
    for line in (SRC / name).read_text().splitlines()
    if re.match(r"^#define (DSI6G_|SHENG_CC_|UKE_DSI_IRQ_MASK|DPU_INTF|DPU_CTL|DPU9_MPO_CTL_FETCH_PIPE_ACT|DPU9_MPO_FLUSH|DPU9_SSPP_SRC0|DPU9_CTL_MERGE|DPU9_MPO_LM[01]_OFF)", line)
)
panel = display[display.index("typedef struct {\n    BOOLEAN AdapterOff"):display.index("static NTSTATUS UkeApplyPowerLocked")]
model = r"""
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
typedef uint8_t UCHAR, BOOLEAN;
typedef uint16_t USHORT;
typedef int32_t LONG, NTSTATUS, KIRQL, KMUTEX;
typedef uint32_t ULONG;
typedef uint64_t ULONGLONG;
typedef int64_t LONGLONG;
typedef struct { LONGLONG QuadPart; } LARGE_INTEGER;
typedef struct { const void *name; ULONG value; } A740_POWER_VALUE;
#define VOID void
#define TRUE 1
#define FALSE 0
#define MAXULONG UINT32_MAX
#define RTL_NUMBER_OF(x) (sizeof(x)/sizeof(*(x)))
#define STATUS_SUCCESS 0
#define STATUS_IO_TIMEOUT -1
#define STATUS_DEVICE_NOT_READY -2
#define STATUS_DEVICE_BUSY -3
#define STATUS_DEVICE_CONFIGURATION_ERROR -4
#define STATUS_INVALID_PARAMETER -5
#define NT_SUCCESS(s) ((s)>=0)
#define LogPrint(...) do{ if(0)printf(__VA_ARGS__); }while(0)
#define __dsb(x) ((void)0)
#define KeMemoryBarrier() ((void)0)
#define KeStallExecutionProcessor(x) ((void)0)
#define InterlockedExchange(p,v) __atomic_exchange_n(p,v,__ATOMIC_SEQ_CST)
#define InterlockedCompareExchange(p,x,y) (*(p))
#define KeWaitForSingleObject(p,a,b,c,d) do{ assert(!*(p)); *(p)=1; }while(0)
#define KeReleaseMutex(p,f) do{ assert(*(p)); *(p)=0; }while(0)
#define KeAcquireSpinLock(p,i) do{assert(!*(p)); *(p)=1; *(i)=0;}while(0)
#define KeReleaseSpinLock(p,i) do{assert(*(p)&&!(i));*(p)=0;}while(0)
#define RtlZeroMemory(p,n) memset(p,0,n)
#define KeQueryInterruptTime() (now*10000ULL)
#define DEVICE_POWER_STATE int
#define POWER_ACTION int
#define DISPLAY_ADAPTER_HW_ID MAXULONG
#define PowerDeviceD0 1
#define A740PowerIsSystemDown(x) ((x)==3)
#define mdp_compute_dual_dsi_right_offset(w,b) ((w)*(b)/2)
#define MM(b,o) (*(volatile ULONG*)((b)+(o)))
static _Alignas(4) UCHAR mdp[0x90000],cc[0x10000],dsi[2][0x2000], fb[8];
static volatile UCHAR *g_MdpVa=mdp,*g_DispCcVa=cc;
static const ULONG g_LeftSsppOff=0x4000,g_RightSsppOff=0x6000,g_ActiveCtlOff=0x15000,g_ActiveFlushMask=3;
static struct {struct {ULONGLONG QuadPart;} PhysicAddress; ULONG Width;} g_PostInfo={{0xe3940000},3200};
static ULONG now, g_HwPanelHz=120, dma[2][2],words[2], fired, cmds, cmd[512], stamp[512];
static int g_ZeroCopyHwVerified=1,g_MpoTopologyVerified=1,g_IntfTimingValid=1,g_DispStarted=1;
static int g_DpActive,g_DpNeedResumeResync,g_WaveOwned,g_WaveDeferredMask,dpSuspend,g_MdssNeedResumeSmmu;
static int g_Tgt0Visible=1,g_UkeSystemPowerDown,g_MdssSmmuActive=1,g_DisplayBlank,g_ShadowDirty,g_ScanLock,g_VsyncLock;
static int g_UkeTargetPct,g_UkeAppliedPct=51,g_BrightnessPct=51,g_FreezeInFb,backlight=51;
static int g_BrightKick,g_BrightThread=1,failPll,failDma,failDp,failGate,stallFrame,blocked,low;
#define g_FbVa fb
#define g_FbBytes sizeof(fb)
static void KeDelayExecutionThread(int mode,int flag,LARGE_INTEGER *time) {
    assert(!mode&&!flag&&!g_VsyncLock);
    now-=(int)(time->QuadPart/10000);
    for(unsigned i=0;i<2;++i)
        if(!stallFrame && MM(mdp, kPanelIntf[i]))++MM(mdp,kPanelIntf[i]+0xac);
}
#define KernelMode 0
static ULONG DispReadReg(volatile UCHAR *b,ULONG o) {
    assert(!blocked || b==cc);
    return MM(b,o);
}
static void DispWriteReg(volatile UCHAR *b,ULONG o,ULONG v) {
    assert(!blocked || b==cc);
    if(b==cc) {
        if (o==0x9000) {
            if ((v&1)&&!failGate) {
                assert(!backlight && low && dpSuspend && g_Panel.MmioBlocked);
                assert(!MM(dsi[0],0x103c)&&!MM(dsi[1],0x1024));
                blocked=1;
                memset(mdp,0,sizeof(mdp));
                memset(dsi,0,sizeof(dsi));
                MM(cc,0x9004)=0x8000;
            } else {
                blocked=0;
                v=0x80000000;
                MM(cc,0x9004)=0x10000;
            }
        } else if (o>=0x8004 && o<=0x80a4) {
            v=(v&1)?1:0x80000000;
        }
    }
    for(unsigned i=0;i<2;++i) {
        if(b==dsi[i]+0x1000 && o==0x24)MM(b,0x140)=v!=0;
        if(b==dsi[i]+0x1000 && o==0x3c) {
            assert(!v||i==0);
            MM(dsi[i],0x16b0)=v&&!failPll;
        }
        if(b!=dsi[i])continue;
        if(o==DSI6G_TPG_DMA_FIFO_RESET&&v)words[i]=0;
        if(o==DSI6G_INT_CTRL) v=(v&UKE_DSI_IRQ_MASK)|((MM(b,o)&1)&~v);
        if(o==DSI6G_TPG_CMD_DMA_INIT_VAL) {
            assert(words[i]<2);
            dma[i][words[i]++]=v;
        }
        if(o==DSI6G_CMD_DMA_SW_TRIGGER) {
            assert(!backlight&&!MM(mdp,0x35000)&&!MM(mdp,0x36000));
            assert((MM(b,DSI6G_CTRL)&7)==5 && (MM(b,DSI6G_TRIG_CTRL)&7)==4);
            assert(MM(b,DSI6G_CMD_DMA_CTRL)==(i?0x94000000u:0xd4000000u));
            assert(words[i]==2 && i==1-fired);
            if(i==1) fired=1;
            else {
                assert(!memcmp(dma[0],dma[1],sizeof(dma[0])));
                fired=0;
                int longpkt=dma[i][0]==0xc0390001;
                assert(MM(b,DSI6G_DMA_CMD_LENGTH)==(longpkt?8:4));
                assert(longpkt ? (dma[i][1]&0xffffff00)==0xffffff00 : (dma[i][0]>>16)==0x8005);
                cmd[cmds]=dma[i][longpkt]&255;
                stamp[cmds++]=now;
                MM(dsi[0],DSI6G_INT_CTRL)|=1;
                if(!failDma)MM(dsi[1],DSI6G_INT_CTRL)|=1;
                failDma=0;
            }
        }
    }
    MM(b,o)=v;
}
#define MmioR32 DispReadReg
#define MmioW32 DispWriteReg
static int IsG116GateOpen(volatile UCHAR *b,int esc){return !blocked&&(!esc||MM(b,0x8038)==1);}
static int IsG116GateOpenQuiet(volatile UCHAR *b){return IsG116GateOpen(b,0);}
static int retime, handoffs;
static int DispHwSetRefreshHz(ULONG hz){
    assert(hz==g_HwPanelHz && !backlight && !g_Panel.VideoStopped && !g_Panel.MmioBlocked);
    assert(g_Panel.PowerLock && g_ScanLock && !retime);
    ++handoffs;
    retime=1;
    return 1;
}
static int DispWaitPanelFlushPassive(ULONG m){
    assert(m==(retime?1u<<31:3u));
    retime=0;
    return 1;
}
static ULONG DispWaitVBlankWindow(void){return 1;}
static int UkeBacklightSetPct(int p){assert(!p||MM(mdp,0x35000));backlight=p;return 1;}
static void DispRevertToSplashFb(void){assert(g_ScanLock&&!backlight);}
static void DispWavePanelPower(int off){assert(off==g_Panel.Off);}
static NTSTATUS HwSetDisplayMmcx(BOOLEAN en){
    if(!en) assert(g_Panel.MmioBlocked);
    return 0;
}
static void DispInvalidateQseed(void){}
static void DispKickScanout(void){}
static void DispExitLowPower(void){low=0;}
static void DispEnterLowPowerEx(int n){assert(!n);low=1;}
static int DispDpQuiescePipelineBeforeClockGate(void){if(failDp)return 0;g_DpActive=0;return 1;}
static void DpStopVideoStream(void){assert(!g_DpActive);}
static int DpIdleUnroutedLink(void){return 0;}
static void DispDpFreeStaging(void){assert(!g_DpActive);}
static int DpSuspendForPowerDown(void){assert(!dpSuspend);dpSuspend=1;return 0;}
static void DpResumeFromPowerDown(void){assert(dpSuspend&&!blocked);dpSuspend=0;}
static int DpIsConnected(void){return 0;}
static void DpRequestAltModeResync(void){}
static void DispResumeMdssSmmu(void){assert(!blocked);g_MdssNeedResumeSmmu=0;g_MdssSmmuActive=1;}
static void DispSuspendMdssSmmuLocked(void){assert(g_ScanLock);g_MdssNeedResumeSmmu=1;g_MdssSmmuActive=0;}
static void MsmClearAllMdssIovas(void){}
static void DispVsyncRecomputeLocked(int b){assert(!b&&g_VsyncLock);}
static void DispPublishPanelState(int f){assert(!f&&!g_Panel.PowerLock);}
#define KeSetEvent(p,a,b) ((void)(p))
static void TgWritePowerStats(const A740_POWER_VALUE *p,unsigned n){assert(n==4&&p[0].value==g_Panel.SleepCount);}
"""
cases = r"""
int main(void) {
    assert(UkeDisplayPower(2,4,0)==STATUS_INVALID_PARAMETER);
    MM(cc,0x9000)=0x80000000;
    MM(cc,0x9004)=0x10000;
    for(unsigned i=0;i<RTL_NUMBER_OF(kMdssCore);i++) MM(cc,kMdssCore[i])=1;
    for(unsigned i=0;i<RTL_NUMBER_OF(kMdssLink);i++) MM(cc,kMdssLink[i])=1;
    MM(mdp,0x150fc)=3u<<16; MM(mdp,0x150f4)=6; MM(mdp,0x150e8)=3; MM(mdp,0x80148)=0x6382;
    MM(mdp,0x4014)=MM(mdp,0x6014)=g_PostInfo.PhysicAddress.QuadPart;
    g_Panel.SleepEnabled=1;
    for(unsigned i=0;i<2;i++) {
        g_Panel.Dsi[i]=dsi[i];
        MM(dsi[i],4)=3; MM(dsi[i],0x110)=0x20002; MM(dsi[i],0x84)=0x17;
        MM(dsi[i],0x1014)=0x20; MM(dsi[i],0x1024)=0xff; MM(dsi[i],0x10a0)=0x1f;
        MM(dsi[i],0x1140)=1; MM(dsi[i],0x103c)=!i; MM(dsi[i],0x16b0)=!i;
        MM(dsi[i],0x15cc)=192; MM(dsi[i],0x2c)=0x523413;
        MM(mdp,kPanelIntf[i])=1;
    }
    for(unsigned n=0;n<100;n++) {
        g_HwPanelHz=n%2?120:60;
        g_Panel.CollapseEnabled=n>=50;
        assert(!UkeDisplayPower(0,4,0)&&!backlight&&low&&dpSuspend);
        assert(blocked==g_Panel.CollapseEnabled);
        assert(!UkeDisplayPower(MAXULONG,4,0)&&!UkeDisplayPower(MAXULONG,4,3));
        assert(!g_MdssSmmuActive);
        assert(!UkeDisplayPower(MAXULONG,1,0)&&!backlight);
        assert(!UkeDisplayPower(0,1,0)&&backlight==51&&!dpSuspend&&!low);
        assert(g_ShadowDirty && !blocked && g_MdssSmmuActive && MM(mdp,0x80148)==0x6382);
        assert(cmds==4*(n+1));
        assert(cmd[cmds-4]==0x28 && cmd[cmds-3]==0x10 && cmd[cmds-2]==0x11 && cmd[cmds-1]==0x29);
        assert(stamp[cmds-3]-stamp[cmds-4]>=20&&stamp[cmds-2]-stamp[cmds-3]>=100);
        assert(stamp[cmds-1]-stamp[cmds-2]>=120);
        for(unsigned i=0;i<2;i++) {
            assert(MM(dsi[i],4)==3 && MM(dsi[i],0x110)==0x20002 && MM(dsi[i],0x84)==0x17);
            assert(MM(dsi[i],0x15cc)==192 && MM(dsi[i],0x2c)==0x523413);
        }
    }
    assert(g_Panel.SleepCount==100&&g_Panel.WakeCount==100&&g_Panel.CollapseCount==50);
    failDma=1;
    assert(UkeDisplayPower(0,4,0)==STATUS_IO_TIMEOUT && backlight==51&&!blocked);
    assert(!g_Panel.Request.TargetOff&&cmd[cmds-1]==0x29);
    failDp=1;
    assert(UkeDisplayPower(0,4,0)==STATUS_DEVICE_BUSY&&backlight==51&&!dpSuspend);
    failDp=0;failGate=1;
    assert(UkeDisplayPower(0,4,0)==STATUS_IO_TIMEOUT&&backlight==51&&!g_Panel.MmioBlocked);
    failGate=0;
    assert(!UkeDisplayPower(0,4,0)&&blocked);
    failPll=1;
    assert(UkeDisplayPower(0,1,0)==STATUS_IO_TIMEOUT&&!backlight&&blocked&&g_Panel.MmioBlocked);
    failPll=0;
    assert(!UkeDisplayPower(0,1,0)&&backlight==51&&!g_Panel.MmioBlocked);
    g_Panel.Request.DpRouted=1;g_DpActive=1;
    assert(!UkeDisplayPower(0,4,0)&&!blocked&&g_DpActive&&!dpSuspend&&!low);
    assert(!UkeDisplayPower(1,4,0)&&blocked&&!g_DpActive&&dpSuspend);
    assert(!UkeDisplayPower(1,1,0)&&!blocked&&!dpSuspend&&!backlight);
    assert(!UkeDisplayPower(0,1,0)&&backlight==51);
    assert(!UkeDisplayPower(0,4,0));
    stallFrame=1;
    assert(UkeDisplayPower(0,1,0)==STATUS_IO_TIMEOUT&&!backlight&&!MM(mdp,0x35000));
    stallFrame=0;
    assert(!UkeDisplayPower(0,1,0)&&backlight==51);
    /* Restore a live firmware splash independent of the retained KMD image.
     * Do not reset its PHYs or issue DCS commands in video mode. */
    static UCHAR bootMdp[sizeof(mdp)],bootDsi[sizeof(dsi)],bootCc[sizeof(cc)];
    memcpy(bootMdp,mdp,sizeof(mdp));
    memcpy(bootDsi,dsi,sizeof(dsi));
    memcpy(bootCc,cc,sizeof(cc));
    for(unsigned cold=0;cold<2;++cold){
        g_Panel.CollapseEnabled=cold;
        assert(!UkeDisplayPower(MAXULONG,4,3)&&blocked==(int)cold);
        unsigned asleepCmds=cmds;
        memcpy(mdp,bootMdp,sizeof(mdp));
        memcpy(dsi,bootDsi,sizeof(dsi));
        memcpy(cc,bootCc,sizeof(cc));
        blocked=0;
        backlight=80;
        MM(mdp,0x4014)=0;
        assert(UkeDisplayPower(MAXULONG,1,0)==STATUS_DEVICE_CONFIGURATION_ERROR);
        assert(!g_MdssSmmuActive && g_Panel.VideoStopped && cmds==asleepCmds);
        MM(mdp,0x4014)=g_PostInfo.PhysicAddress.QuadPart;
        assert(!UkeDisplayPower(MAXULONG,1,0)&&!g_Panel.MmioBlocked);
        assert(g_MdssSmmuActive&&!g_Panel.VideoStopped&&cmds==asleepCmds&&backlight==51);
        assert(handoffs==(int)cold+1&&!retime);
    }
    g_Panel.SleepEnabled=0;
    assert(!UkeDisplayPower(MAXULONG,4,0)&&!blocked&&!backlight&&!g_Panel.VideoStopped);
    assert(!UkeDisplayPower(MAXULONG,1,0)&&backlight==51);
    puts("Uke dual DSI, MDSS state loss, DP isolation, S4, failures and retry passed");
}
"""
start = display.index("static const ULONG kPanelIntf[]")
split = display.index("static VOID UkePanelDelay", start)
end = display.index("#endif\n\nNTSTATUS DispSetPowerState", split)
code = display[split:end].replace('#define UKE_DSI_IRQ_MASK 0x02220202u', '')
run_host_test("display_power", model[:model.index("static ULONG now")] +
              registers + "\n" + panel + display[start:split] +
              model[model.index("static ULONG now"):] + code + cases)
