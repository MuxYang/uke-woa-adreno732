"""Exercise WDDM's logical node votes, private submission and lifecycle callbacks."""
from kernel_host import SRC, routine, run_host_test

MODEL = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "a740_sched.c"
typedef unsigned int UINT, KIRQL, BOOLEAN, GUID;
typedef unsigned char UCHAR;
typedef int NTSTATUS;
typedef void VOID, *HANDLE, *PVOID;
typedef size_t SIZE_T, *PSIZE_T;
typedef const GUID *LPCGUID;
#define APIENTRY
#define PASSIVE_LEVEL 0
#define TRUE 1
#define FALSE 0
#define STATUS_SUCCESS 0
#define STATUS_INVALID_PARAMETER (-1)
#define STATUS_NOT_SUPPORTED (-2)
#define NT_SUCCESS(s) ((s)>=0)
#define A740_NUM_NODES 3
#define A740_NODE_3D_VA 2
#define InterlockedExchange(p,v) __atomic_exchange_n(p,v,__ATOMIC_SEQ_CST)
#define InterlockedExchangePointer InterlockedExchange
#define InterlockedCompareExchange(p,v,c) __sync_val_compare_and_swap(p,c,v)
#define IsEqualGUID(a,b) (*(a)==*(b))
#define KeAcquireSpinLock(p,i) do {assert(!*(p)); *(i)=0; *(p)=1;} while(0)
#define KeReleaseSpinLock(p,i) do {assert(*(p) && !(i)); *(p)=0;} while(0)
static unsigned level, policy, refs, wakes;
#define KeGetCurrentIrql() level
static const GUID GUID_DXGKDDI_POWER_MANAGEMENT_PREPARE_TO_START=1,
 GUID_DXGKDDI_POWER_MANAGEMENT_STARTED=2,GUID_DXGKDDI_POWER_MANAGEMENT_STOPPED=3;
typedef struct {
    struct { HANDLE DeviceHandle; void (*DxgkCbSetPowerComponentActive)(HANDLE,UINT);
             void (*DxgkCbSetPowerComponentIdle)(HANDLE,UINT); } Dxgk;
    HANDLE PoDeviceHandle;
    int RuntimeStarted, SubmitReference, PolicyLock;
    UCHAR EngineIdle[3];
    UINT PowerCount;
} A740_ADAPTER;
static void EngNotifyFState(UINT state) { policy=state; }
static void active(HANDLE h,UINT i) {assert(h && i==2 && !level); ++refs;}
static void idle(HANDLE h,UINT i) {assert(h && i==2 && !level && refs); --refs;}
static void HwDcvsWake(void) {++wakes;}
#define ULONG_PTR uintptr_t
#define DRM_COMMAND_BASE 64
#define DRM_MSM_GEM_SUBMIT 6
#define TOPAZGPU_NR_WAIT_SCANOUT_IDLE_V2 400
#define TOPAZGPU_NR_WSI_PRESENT_READY 401
#define TOPAZGPU_NR_PANEL_SCALING 402
struct topazgpu_escape {int nr, ret;};
typedef struct { PVOID pPrivateDriverData; SIZE_T PrivateDriverDataSize; HANDLE hDevice; } DXGKARG_ESCAPE;
static int MsmEscape(struct topazgpu_escape *e, HANDLE h) {assert(h && refs);return e->ret;}
"""
CASES = r"""
int main(void) {
    A740_ADAPTER a={.PowerCount=5,.Dxgk={&a,active,idle}};
    assert(!TgActivate(&a,2));
    assert(!TgPowerRuntimeSetDeviceHandle(&a,&a) && a.PoDeviceHandle==&a);
    for (GUID code=1;code<=2;++code)
        assert(!TgPowerRuntimeControlRequest(&a,&code,NULL,0,NULL,0,NULL));
    GUID bad=90;
    SIZE_T bytes=99;
    assert(TgPowerRuntimeControlRequest(&a,&bad,NULL,0,NULL,0,&bytes)==STATUS_NOT_SUPPORTED && !bytes);
    level=2;
    assert(!TgActivate(&a,2));
    for(UINT i=0;i!=3;++i) for(UINT j=0;j!=3;++j) for(UINT k=0;k!=3;++k) {
        assert(!TgSetPowerComponentFState(&a,0,i));
        assert(!TgSetPowerComponentFState(&a,1,j));
        assert(!TgSetPowerComponentFState(&a,2,k));
        assert(policy<=i && policy<=j && policy<=k && (policy==i || policy==j || policy==k));
    }
    assert(TgSetPowerComponentFState(&a,2,3)==STATUS_INVALID_PARAMETER);
    assert(TgSetPowerComponentFState(&a,3,1)==STATUS_INVALID_PARAMETER);
    assert(TgSetPowerComponentFState(&a,5,0)==STATUS_INVALID_PARAMETER);
    level=0;
    _Alignas(8) struct topazgpu_escape e={70,-1};
    DXGKARG_ESCAPE arg={&e,sizeof(e),&a};
    assert(TgEscape(&a,&arg)==-1 && !refs);
    e.ret=0;
    for(unsigned i=0;i<100;++i) assert(!TgEscape(&a,&arg) && refs==1);
    assert(wakes==1 && a.SubmitReference);
    a.SubmitReference=0;
    TgIdle(&a,2);
    assert(!refs);
    assert(!TgPowerRuntimeControlRequest(&a,&GUID_DXGKDDI_POWER_MANAGEMENT_STOPPED,NULL,0,NULL,0,NULL));
    assert(!a.PoDeviceHandle && !TgActivate(&a,2));
    puts("PASS: runtime notifications, 27 engine combinations, submission references");
}
"""
if __name__ == "__main__":
    source = (SRC / "ddi.c").read_text()
    code = MODEL
    for fn in ("static BOOLEAN TgActivate(", "VOID TgIdle(", "static NTSTATUS APIENTRY TgEscape(",
               "static NTSTATUS APIENTRY TgSetPowerComponentFState(",
               "static NTSTATUS APIENTRY TgPowerRuntimeControlRequest(",
               "static NTSTATUS APIENTRY TgPowerRuntimeSetDeviceHandle("):
        code += routine(source, fn)
    run_host_test("runtime", code + CASES)
