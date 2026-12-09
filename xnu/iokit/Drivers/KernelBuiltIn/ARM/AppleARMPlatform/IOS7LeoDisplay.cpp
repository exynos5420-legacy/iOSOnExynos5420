#if defined(BOARD_CONFIG_QSD8250_LEO) || defined(BOARD_CONFIG_S5L8740_N31)
/* Leo adaptation of proven original iOS7 CPU surface/discovery wire. */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <libkern/OSAtomic.h>
#include <libkern/c++/OSUnserialize.h>
#include "IOS7LabSurfaceGeometry.h"
#include "IOS7LeoDisplayBackend.h"
#include "IOS7LeoDisplayObservation.h"
#include "IOS7LeoGraphicsState.h"
#include <mach/vm_param.h>
#include <mach/thread_policy.h>
extern "C" {
#include <pexpert/pexpert.h>
#include <arm/ios7_compat.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/thread.h>
extern kern_return_t thread_policy_set(thread_t thread, thread_policy_flavor_t flavor,
                                       thread_policy_t policy_info, mach_msg_type_number_t count);
#if defined(BOARD_CONFIG_S5L8740_N31)
extern void n31_mbx_flush_inflight(void);
extern void n31_mbx_dcache_clean_inv_all(void);
extern uint32_t n31_lcd_remaining_us(void);
extern void n31_lcd_wait_idle(void);
volatile uint32_t gN31DetectedIOSMajor = 4;
#endif
extern void task_reference(task_t);
extern void task_deallocate(task_t);
extern unsigned int vm_page_free_count,vm_page_inactive_count,vm_page_free_reserved,vm_page_free_target;
/* Exact naked-send-right API: osfmk/ipc/ipc_port.h442 / ipc_port.c1107.
 * mach/port.h makes mach_port_t and ipc_port_t the same kernel pointer type. */
extern ipc_port_t ipc_port_copy_send(ipc_port_t);
extern void *get_bsdtask_info(task_t);
struct proc;
extern int proc_pid(struct proc *);
}

struct LeoGraphicsCall {
    uint64_t transaction;
    uint32_t surface,reason,mismatch;
    bool backend;
};
enum { LEO_VSYNC_PORT=1,LEO_VSYNC_CALLBACK=2,LEO_VSYNC_EMIT=3,LEO_VSYNC_CLOSE=4 };
struct LeoVsyncAction {
    uint32_t operation;
    mach_port_t port;
    UInt32 type;
    io_user_reference_t refcon,callback;
    IOTimerEventSource *sender;
};
static volatile UInt32 leo_graphics_guard,leo_graphics_losses,leo_graphics_unknown;
static volatile UInt32 leo_graphics_client_ids;
static LeoGraphicsState leo_graphics_state;
static LeoGraphicsEvent leo_graphics_events[LEO_GRAPHICS_EVENT_CAPACITY];
static void leo_graphics_inc(uint32_t *value){if(*value!=UINT32_MAX)++*value;}
static void leo_graphics_drop(void)
{
    for(unsigned i=0;i<4;i++){
        UInt32 old=leo_graphics_losses;
        if(old==UINT32_MAX)return;
        if(OSCompareAndSwap(old,old+1U,&leo_graphics_losses))return;
    }
    (void)OSCompareAndSwap(0U,1U,&leo_graphics_unknown);
}
static bool leo_graphics_try(void)
{
    if(OSCompareAndSwap(0U,1U,&leo_graphics_guard))return true;
    leo_graphics_drop();return false;
}
static void leo_graphics_unlock(void){OSMemoryBarrier();leo_graphics_guard=0;}
static void leo_graphics_attempt(uint32_t selector)
{
    if(!leo_graphics_try())return;
    uint32_t *counter=selector==4?&leo_graphics_state.selector4_calls:
        selector==5?&leo_graphics_state.selector5_calls:
        selector==6?&leo_graphics_state.selector6_calls:&leo_graphics_state.selector9_calls;
    leo_graphics_inc(counter);leo_graphics_unlock();
}
static void leo_graphics_open(uint32_t client,uint32_t pid)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.clients);
    leo_graphics_state.latest_open_client=client;
    leo_graphics_state.latest_open_pid=pid;
    leo_graphics_unlock();
}
static void leo_graphics_prereq_attempt(uint32_t client,uint32_t pid,uint32_t selector)
{
    if(!leo_graphics_try())return;
    uint32_t *counter=selector==3?&leo_graphics_state.selector3_calls:
        selector==8?&leo_graphics_state.selector8_calls:
        &leo_graphics_state.selector18_calls;
    leo_graphics_inc(counter);
    leo_graphics_state.prereq_last_client=client;
    leo_graphics_state.prereq_last_pid=pid;
    leo_graphics_state.prereq_last_selector=selector;
    leo_graphics_state.prereq_last_result=UINT32_MAX;
    leo_graphics_unlock();
}
static void leo_graphics_prereq_result(uint32_t client,uint32_t pid,uint32_t selector,
    IOReturn result)
{
    if(!leo_graphics_try())return;
    if(result==kIOReturnSuccess){
        uint32_t *counter=selector==3?&leo_graphics_state.selector3_successes:
            selector==8?&leo_graphics_state.selector8_successes:
            &leo_graphics_state.selector18_successes;
        leo_graphics_inc(counter);
    }
    leo_graphics_state.prereq_last_client=client;
    leo_graphics_state.prereq_last_pid=pid;
    leo_graphics_state.prereq_last_selector=selector;
    leo_graphics_state.prereq_last_result=(uint32_t)result;
    leo_graphics_unlock();
}
static void leo_graphics_port_entry(uint32_t client,uint32_t pid,UInt32 type,bool valid)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.port_entries);
    leo_graphics_state.port_entry_client=client;
    leo_graphics_state.port_entry_pid=pid;
    leo_graphics_state.port_entry_type=type;
    leo_graphics_state.port_entry_valid=valid?1U:0U;
    leo_graphics_state.port_last_return=UINT32_MAX;
    leo_graphics_unlock();
}
static void leo_graphics_port_preflight(IOReturn result)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.port_preflight_rejects);
    leo_graphics_inc(&leo_graphics_state.port_returns);
    leo_graphics_state.port_last_return=(uint32_t)result;
    leo_graphics_unlock();
}
static void leo_graphics_port_gate_entry(void)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.port_gate_entries);
    leo_graphics_unlock();
}
static void leo_graphics_port_return(IOReturn result)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.port_returns);
    leo_graphics_state.port_last_return=(uint32_t)result;
    leo_graphics_unlock();
}
static void leo_graphics_note(const LeoGraphicsEvent &event,bool backend,bool published)
{
    if(!leo_graphics_try())return;
    LeoGraphicsState &s=leo_graphics_state;
    s.last_client=event.client;s.owner_pid=event.owner_pid;
    s.requested=event.requested;s.enabled=event.enabled;s.closed=event.closed;
    s.port_present=event.port_present;s.callback_present=event.callback_present;
    s.generation_lo=event.generation_lo;s.generation_hi=event.generation_hi;
    if(event.kind==LEO_GRAPHICS_EVENT_METHOD){
        s.last_selector=event.selector;s.last_result=event.result;s.last_reason=event.reason;
        if(event.selector==4){s.selector4_result=event.result;s.selector4_reason=event.reason;if(event.result)leo_graphics_inc(&s.selector4_rejects);}
        if(event.selector==5){s.selector5_result=event.result;s.selector5_reason=event.reason;if(event.result)leo_graphics_inc(&s.selector5_rejects);
            s.last_transaction_lo=event.transaction_lo;s.last_transaction_hi=event.transaction_hi;s.last_surface=event.surface;s.last_mismatch=event.mismatch;
            if(backend){leo_graphics_inc(&s.selector5_backend_calls);}
            if(backend&&!event.result){leo_graphics_inc(&s.selector5_completed);}
        }
        if(event.selector==6){s.selector6_result=event.result;s.selector6_reason=event.reason;if(event.result)leo_graphics_inc(&s.selector6_rejects);s.last_wait_lo=event.transaction_lo;s.last_wait_hi=event.transaction_hi;}
        if(event.selector==9){s.selector9_result=event.result;s.selector9_reason=event.reason;if(event.result)leo_graphics_inc(&s.selector9_rejects);}
    }else if(event.kind==LEO_GRAPHICS_EVENT_PORT){
        leo_graphics_inc(&s.port_calls);if(event.result)leo_graphics_inc(&s.port_rejects);
    }else if(event.kind==LEO_GRAPHICS_EVENT_SEND_FAILURE){
        s.last_send_status=event.result;
    }else if(event.kind==LEO_GRAPHICS_EVENT_STALE_SEND){leo_graphics_inc(&s.stale_completions);
    }else if(event.kind==LEO_GRAPHICS_EVENT_COPY_SEND_FAILURE){leo_graphics_inc(&s.copy_send_failures);}
    if(published){
        if(s.events_published<LEO_GRAPHICS_EVENT_CAPACITY){
            LeoGraphicsEvent copy=event;copy.sequence=s.events_published+1U;
            leo_graphics_events[s.events_published++]=copy;
        }else leo_graphics_drop();
    }
    leo_graphics_unlock();
}
static void leo_graphics_send_attempt(void)
{
    if(!leo_graphics_try())return;
    leo_graphics_inc(&leo_graphics_state.send_calls);leo_graphics_unlock();
}
static void leo_graphics_send_result(uint32_t result)
{
    if(!leo_graphics_try())return;
    leo_graphics_state.last_send_status=result;
    if(!result)leo_graphics_inc(&leo_graphics_state.send_success);
    else leo_graphics_inc(&leo_graphics_state.send_failures);
    leo_graphics_unlock();
}
extern "C" uint32_t ios7leo_graphics_snapshot(LeoGraphicsState *out)
{
    if(!out||!leo_graphics_try())return 0;
    *out=leo_graphics_state;out->version=LEO_GRAPHICS_STATE_VERSION;out->known=1;
    out->loss=leo_graphics_losses;out->unknown=leo_graphics_unknown;leo_graphics_unlock();return 1;
}
extern "C" uint32_t ios7leo_graphics_event_take(LeoGraphicsEvent *out,uint32_t *lost)
{
    if(!out||!lost||!leo_graphics_try())return 0;
    *lost=leo_graphics_losses;
    if(leo_graphics_state.events_taken==leo_graphics_state.events_published){leo_graphics_unlock();return 0;}
    *out=leo_graphics_events[leo_graphics_state.events_taken++];leo_graphics_unlock();return 1;
}

#if defined(BOARD_CONFIG_QSD8250_LEO) || defined(BOARD_CONFIG_S5L8740_N31)
static IOLock *primaryLock;
static IOMemoryDescriptor *primaryPixels;
static IOBufferMemoryDescriptor *primaryControl;
static uint32_t primaryBytes;
static uint32_t primaryScanoutPhysical;
static IOMemoryMap *primaryKernelPixels;
static uint64_t scanoutSequence;
static uint32_t displayBudget;
#if defined(BOARD_CONFIG_S5L8740_N31)
static uint32_t leoWidth = 320, leoHeight = 576, leoRow = 1280;
static uint32_t leoPrimaryFmt = 0x42475241U, leoPrimaryBpe = 4U;
static uint32_t offscreenPixelBytes = 320 * 576 * 4U;
#else
static const uint32_t leoWidth=480,leoHeight=800,leoRow=1920;
static const uint32_t offscreenPixelBytes = leoWidth * leoHeight * 4U;
#endif
static const uint32_t primarySurfaceID = 1;
static uint32_t activeScanoutSurfaceID = primarySurfaceID;
#if defined(BOARD_CONFIG_S5L8740_N31)
enum { IOS7LAB_MAX_OFFSCREEN = 256 };
#else
enum { IOS7LAB_MAX_OFFSCREEN = 64 };
#endif

struct IOS7LabOffscreenSurface {
    uint32_t id;
    uint32_t references;
    uint32_t width, height, rowBytes, allocationSize, pixelFormat, bytesPerElement, scanoutPhysical, chargedBytes;
    bool preparedUserBuffer;
    bool readOnlyUserBuffer;
    IOMemoryDescriptor *pixels;
    IOMemoryDescriptor *control;
    IOMemoryMap *kernelPixels;
    IOMemoryMap *kernelControl;
};

static IOS7LabOffscreenSurface offscreenSurfaces[IOS7LAB_MAX_OFFSCREEN];
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* iOS 10 IOSurface values (set 9 / get 10 / remove 11). The client caches IOSurfaceCopyAllValues
 * against the shared info page: +0x10 values seed, +0x18 serialized size (0 = no values -> NULL,
 * which CoreVideo's CVPixelBufferCreateWithIOSurface does not survive). */
struct ExySurfValues { uint32_t id; uint32_t seed; OSDictionary *dict; };
static ExySurfValues gExySurfValues[IOS7LAB_MAX_OFFSCREEN + 1];
static ExySurfValues *exy_values_slot(uint32_t id, bool create)
{
    ExySurfValues *freeSlot = 0;
    for (unsigned i = 0; i <= IOS7LAB_MAX_OFFSCREEN; ++i) {
        if (gExySurfValues[i].id == id) return &gExySurfValues[i];
        if (!gExySurfValues[i].id && !freeSlot) freeSlot = &gExySurfValues[i];
    }
    if (!create || !freeSlot) return 0;
    freeSlot->id = id; freeSlot->seed = 1; freeSlot->dict = OSDictionary::withCapacity(4);
    if (!freeSlot->dict) { freeSlot->id = 0; return 0; }
    return freeSlot;
}
static void exy_values_drop(uint32_t id)
{
    ExySurfValues *v = id ? exy_values_slot(id, false) : 0;
    if (!v) return;
    if (v->dict) v->dict->release();
    bzero(v, sizeof(*v));
}
#endif
static uint32_t nextOffscreenSurfaceID = 1;
static uint32_t offscreenHeapBytes;
#if defined(BOARD_CONFIG_S5L8740_N31)
/* Pre-reserved physically-contiguous 240x432x4 scanout pool for iOS 6+ swapchains.
 * Allocated at boot before DRAM fragments so backboardd's double-buffered BGRA
 * swapchain ALWAYS hits true hardware zero-copy scanout (N31DISP-ZC) with zero
 * 414 KiB CPU memcpy and zero L1/L2 D-cache wipe per frame. */
struct N31ZcPoolSlot {
    IOBufferMemoryDescriptor *buf;
    IOMemoryMap *kmap;
    uint32_t phys;
    uint32_t size;
    bool inUse;
};
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#define N31_ZC_SLOTS 3
#else
#define N31_ZC_SLOTS 2
#endif
static N31ZcPoolSlot gN31ZcPool[N31_ZC_SLOTS];

static void n31_zc_pool_init(void)
{
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    /* chagallte: full-screen 2560x1600 BGRA scanout buffers, FIMD scans them out directly */
    const uint32_t sz = (leoRow * leoHeight + 4095U) & ~4095U;
#else
    if (leoWidth != 240U || leoHeight != 432U || ios7_compat_ios_ver() < 5)
        return;
    const uint32_t sz = (240U * 432U * 4U + 4095U) & ~4095U; /* 417,792 B (102 pages) */
#endif
    for (unsigned s = 0; s < N31_ZC_SLOTS; ++s) {
        if (gN31ZcPool[s].buf) continue;
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::withOptions(
            kIODirectionInOut | kIOMemoryKernelUserShared | kIOMemoryPhysicallyContiguous,
            sz, 4096);
        if (!b) break;
        IOByteCount segLen = 0;
        IOPhysicalAddress segPhys = b->getPhysicalSegment(0, &segLen);
        IOMemoryMap *km = b->map(kIOMapCopybackCache);
        if (!segPhys || segLen < sz || !km || !km->getAddress()) {
            if (km) km->release();
            b->release();
            break;
        }
        bzero((void *)km->getAddress(), sz);
        gN31ZcPool[s].buf = b;
        gN31ZcPool[s].kmap = km;
        gN31ZcPool[s].phys = (uint32_t)segPhys;
        gN31ZcPool[s].size = sz;
        gN31ZcPool[s].inUse = false;
        IOLog("N31 ZC-POOL[%u]: reserved 240x432 BGRA phys=0x%08x bytes=%u (ZERO-COPY)\n",
              s, (unsigned)segPhys, sz);
    }
}

static void n31_zc_pool_release_locked(IOMemoryDescriptor *pixels)
{
    if (!pixels) return;
    for (unsigned s = 0; s < N31_ZC_SLOTS; ++s) {
        if (gN31ZcPool[s].buf == pixels) {
            gN31ZcPool[s].inUse = false;
            return;
        }
    }
}
#endif
/* Ordinary worker only; observes the actual default CPU surface, never an
 * arbitrary client/offscreen address. The TRYLOCK retains backing identity. */
extern "C" void ios7leo_primary_observe(LeoDisplayObservation *out)
{
 if(!out || out->version!=1 || !primaryLock)return;
 if(!IOLockTryLock(primaryLock)){out->known|=LEO_OBS_PRIMARY_LOCK_BUSY;return;}
 if(primaryKernelPixels && primaryPixels && primaryControl && primaryBytes==offscreenPixelBytes &&
    primaryKernelPixels->getAddress() && primaryKernelPixels->getLength()>=primaryBytes &&
    primaryControl->getBytesNoCopy()){
  volatile const uint32_t *pixels=(volatile const uint32_t *)primaryKernelPixels->getAddress();
  volatile const uint32_t *control=(volatile const uint32_t *)primaryControl->getBytesNoCopy();
  out->primary_bytes=primaryBytes;out->primary_seed_before=control[2];out->active_surface=activeScanoutSurfaceID;
  uint32_t hash=2166136261U,rgb=0,alpha=0;
  for(unsigned y=0;y<32;y++)for(unsigned x=0;x<32;x++){
   unsigned index=((y*(leoHeight-1U))/31U)*leoWidth+(x*(leoWidth-1U))/31U;
   uint32_t value=pixels[index];hash=(hash^value)*16777619U;
   if(value&0x00ffffffU)++rgb;if(value&0xff000000U)++alpha;
  }
  out->primary_seed_after=control[2];out->primary_sample_hash=hash;
  out->primary_nonzero_rgb=rgb;out->primary_nonzero_alpha=alpha;out->primary_samples=1024;
  out->known|=LEO_OBS_PRIMARY_SAMPLES;
 }
 IOLockUnlock(primaryLock);
}

extern "C" bool ios7leo_lookup_iosurface(uint32_t iosurfaceID,
                                         IOMemoryDescriptor **outPixels,
                                         IOMemoryMap **outKernelMap,
                                         uint32_t *outBytes)
{
 if (!primaryLock || !iosurfaceID) return false;
 bool found = false;
 IOLockLock(primaryLock);
 if (iosurfaceID == primarySurfaceID && primaryPixels) {
  if (outPixels) *outPixels = primaryPixels;
  if (outKernelMap) *outKernelMap = primaryKernelPixels;
  if (outBytes) *outBytes = primaryBytes;
  found = true;
 } else {
  for (int i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
   if (offscreenSurfaces[i].id == iosurfaceID && offscreenSurfaces[i].pixels) {
    if (outPixels) *outPixels = offscreenSurfaces[i].pixels;
    if (outKernelMap) *outKernelMap = offscreenSurfaces[i].kernelPixels;
    if (outBytes) *outBytes = offscreenSurfaces[i].allocationSize;
    found = true;
    break;
   }
  }
 }
 IOLockUnlock(primaryLock);
 return found;
}
static bool ios7leo_memory_room(uint32_t additional)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
 uint64_t total=(uint64_t)primaryBytes+4096U+offscreenHeapBytes+additional+65536U;
 uint64_t avail=(uint64_t)vm_page_free_count+(uint64_t)vm_page_inactive_count;
 uint64_t need=((uint64_t)additional+4095U)>>12;
 return total<=displayBudget && avail>=need+128U;
#else
 uint64_t managed=sane_size>>12,freePages=vm_page_free_count;
 uint64_t guard=(managed>>2)+(uint64_t)vm_page_free_reserved+vm_page_free_target;
 uint64_t pages=((uint64_t)primaryBytes+4096U+offscreenHeapBytes+additional+65536U+4095U)>>12;
 return managed && pages<=(managed>>3) && freePages>=guard &&
  ((uint64_t)additional+4095U)/4096U<=(freePages-guard)/2U;
#endif
}

#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" int n31_debug_enabled(void);
static const char ios7lab_fullscreen_surface_request[] =
    "<dict><key>IOSurfaceWidth</key><integer size=\"32\">0x140</integer>"
    "<key>IOSurfaceMemoryRegion</key><string>PurpleGfxMem</string>"
    "<key>IOSurfaceIsGlobal</key><true/>"
    "<key>IOSurfaceBytesPerRow</key><integer size=\"32\">0x500</integer>"
    "<key>IOSurfacePixelFormat</key><integer size=\"32\">0x42475241</integer>"
    "<key>IOSurfaceBytesPerElement</key><integer size=\"32\">0x4</integer>"
    "<key>IOSurfaceCacheMode</key><integer size=\"32\">0x400</integer>"
    "<key>IOSurfaceAllocSize</key><integer size=\"32\">0xb4000</integer>"
    "<key>IOSurfaceHeight</key><integer size=\"32\">0x240</integer></dict>";
#else
static const char ios7lab_fullscreen_surface_request[] =
    "<dict><key>IOSurfaceWidth</key><integer size=\"32\">0x1e0</integer>"
    "<key>IOSurfaceMemoryRegion</key><string>PurpleGfxMem</string>"
    "<key>IOSurfaceIsGlobal</key><true/>"
    "<key>IOSurfaceBytesPerRow</key><integer size=\"32\">0x780</integer>"
    "<key>IOSurfacePixelFormat</key><integer size=\"32\">0x42475241</integer>"
    "<key>IOSurfaceBytesPerElement</key><integer size=\"32\">0x4</integer>"
    "<key>IOSurfaceCacheMode</key><integer size=\"32\">0x400</integer>"
    "<key>IOSurfaceAllocSize</key><integer size=\"32\">0x177000</integer>"
    "<key>IOSurfaceHeight</key><integer size=\"32\">0x320</integer></dict>";
#endif

enum {
    IOS7LabSwapMetaTransaction = 3, IOS7LabSwapMetaSurfaceZero = 4,
    IOS7LabSwapMetaMask = 5, IOS7LabSwapMetaLayout = 6,
    IOS7LabSwapMetaPrimaryReady = 7, IOS7LabSwapMetaBackend = 8,
    IOS7LabSwapMetaCompleted = 9
};

static bool ios7lab_fullframe_scanout_layout(const uint32_t *words, uint32_t surfaceID,
    uint32_t *metadataReason, uint32_t *metadataMismatch)
{
    /* Match the original single full-frame layout. The caller separately
     * resolves the ID to owned backing; transforms/crops remain unsupported. */
    if (!surfaceID) { *metadataReason = IOS7LabSwapMetaSurfaceZero; return false; }
    /* Original SwapEnd uses the initialization mask once, then the observed
     * steady-state mask on unchanged full-frame primary geometry. */
    if (!((words[67] == 0x80000007U && words[68] == 0x80000007U) ||
          (words[67] == 1U && (words[68] == 1U || words[68] == 0U)))) {
        *metadataReason = IOS7LabSwapMetaMask;
        return false;
    }
    uint32_t expected[0x138 / 4];
    bzero(expected, sizeof(expected));
    memcpy(expected, words, 6 * sizeof(uint32_t)); /* Three original UInt64 timestamp pairs, not a synthetic physical-vblank event. */
    expected[6] = words[6];                       /* Separately validated transaction. */
    expected[7] = surfaceID;
#if defined(BOARD_CONFIG_S5L8740_N31)
    expected[13] = expected[29] = expected[53] = leoWidth;
    expected[14] = expected[30] = expected[54] = leoHeight;
#else
    expected[13] = expected[29] = expected[53] = (uint32_t)PE_state.video.v_width;
    expected[14] = expected[30] = expected[54] = (uint32_t)PE_state.video.v_height;
#endif
    expected[43] = 1;
    expected[67] = words[67];
    expected[68] = words[68];
    expected[69] = 0xff000000U;
    bool originalResult = memcmp(expected, words, sizeof(expected)) == 0;
    if (!originalResult) {
        *metadataReason = IOS7LabSwapMetaLayout;
        /* Index only, no new payload dump; compare the SAME existing operands. */
        for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i)
            if (expected[i] != words[i]) { *metadataMismatch = i; break; }
    }
    return originalResult;
}

#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" void n31_display_set_scale_stage(void *virt, uint32_t phys);
#endif

static bool ios7lab_primary_ready(void)
{
    if (!primaryLock) return false;
    IOLockLock(primaryLock);
    if (primaryPixels && primaryControl) {
        IOLockUnlock(primaryLock);
        return true;
    }
    if (!ios7leo_display_ready() || !ios7leo_memory_room(offscreenPixelBytes+8192U)) {
        IOLockUnlock(primaryLock);return false;
    }
    IOBufferMemoryDescriptor *pixels = 0;
    uint32_t physAddr = 0;
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (leoWidth == 240U && leoHeight == 432U) {
        /* Allocate physically contiguous native 240x432 primary surface for ZERO-COPY LCD scanout! */
        pixels = IOBufferMemoryDescriptor::withOptions(
            kIODirectionInOut | kIOMemoryKernelUserShared | kIOMemoryPhysicallyContiguous,
            offscreenPixelBytes, 4096);
        if (pixels) {
            IOByteCount segLen = 0;
            IOPhysicalAddress segPhys = pixels->getPhysicalSegment(0, &segLen);
            if (segPhys && segLen >= offscreenPixelBytes) {
                physAddr = (uint32_t)segPhys;
            }
        }
    } else
#if !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    {
        /* Scaled mode: allocate one cached physically-contiguous 240x432 staging FB so SWAR
         * downscale writes to L1 write-back RAM (~2 ms) instead of uncached Device MMIO (~27 ms)! */
        static IOBufferMemoryDescriptor *sScaleStage = 0;
        if (!sScaleStage) {
            const uint32_t stageBytes = 240U * 432U * 4U;
            sScaleStage = IOBufferMemoryDescriptor::withOptions(
                kIODirectionInOut | kIOMemoryPhysicallyContiguous, stageBytes, 4096);
            if (sScaleStage) {
                IOByteCount segLen = 0;
                IOPhysicalAddress segPhys = sScaleStage->getPhysicalSegment(0, &segLen);
                void *virt = sScaleStage->getBytesNoCopy();
                if (virt && segPhys && segLen >= stageBytes) {
                    bzero(virt, stageBytes);
                    n31_display_set_scale_stage(virt, (uint32_t)segPhys);
                    IOLog("Leo cached 240x432 scale stage phys=0x%08x\n", (uint32_t)segPhys);
                }
            }
        }
    }
#else
    { /* chagallte: native mode, the backend copies the primary into the FIMD buffer */ }
#endif
#endif
    if (!pixels) {
        pixels = IOBufferMemoryDescriptor::withOptions(
            kIODirectionInOut | kIOMemoryKernelUserShared, offscreenPixelBytes, 4096);
    }
    IOBufferMemoryDescriptor *control = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryKernelUserShared,4096,4096);
    IOMemoryMap *kernel = pixels ? pixels->map(kIOMapCopybackCache) : 0;
    if (!pixels || !control || !kernel || !kernel->getAddress() || !control->getBytesNoCopy() ||
        (uint64_t)vm_page_free_count < (sane_size>>14)+(uint64_t)vm_page_free_reserved+vm_page_free_target) {
        if(kernel)kernel->release();if(pixels)pixels->release();if(control)control->release();
        IOLockUnlock(primaryLock);return false;
    }
    bzero((void *)kernel->getAddress(),offscreenPixelBytes);
    primaryKernelPixels=kernel;
    primaryScanoutPhysical = physAddr;

    bzero(control->getBytesNoCopy(), 4096);
    ((uint32_t *)control->getBytesNoCopy())[1] = 1; /* iOS 10 seed @ +4 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    if (ios7_compat_ios_ver() >= 10) { ((uint32_t *)control->getBytesNoCopy())[0x18 / 4] = 0x100; ((uint32_t *)control->getBytesNoCopy())[0x10 / 4] = 1; }
#endif
    ((uint32_t *)control->getBytesNoCopy())[2] = 1; /* iOS 3-9 seed @ +8 */
    primaryPixels = pixels;
    primaryControl = control;
    primaryBytes = offscreenPixelBytes;
    IOLog("Leo primary BGRA surface id=1 %ux%u row=%u bytes=%u phys=0x%08x (%s)\n",
          leoWidth, leoHeight, leoRow, primaryBytes, primaryScanoutPhysical,
          primaryScanoutPhysical ? "ZERO-COPY" : "buffered");
    IOLockUnlock(primaryLock);
    return true;
}

#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" void n31_display_set_power(int on);
static uint64_t gN31LastSwapEndNs = 0;
#endif

/* Software vsync period in us. chagallte: CPU-rendered 2560x1600, default 30 Hz (boot-arg exy_hz). */
static uint32_t exy_vsync_us(void)
{
    static uint32_t us;
    if (!us) {
        uint32_t hz = 60;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        hz = 30;
        uint32_t a = 0;
        if (PE_parse_boot_argn("exy_hz", &a, sizeof(a)) && a >= 5 && a <= 60) hz = a;
#endif
        us = 1000000U / hz;
    }
    return us;
}

static IOReturn ios7lab_present_owned_scanout(uint32_t id)
{
    IOReturn result=kIOReturnNotFound;
    IOS7LabOffscreenSurface retired;bzero(&retired,sizeof(retired));
    IOLockLock(primaryLock);
    const uint8_t *bytes=0;uint32_t length=0,row=0,format=0,phys=0;
    int pinnedIdx = -1;
#if defined(BOARD_CONFIG_S5L8740_N31)
    if(id==primarySurfaceID && primaryKernelPixels){bytes=(const uint8_t *)primaryKernelPixels->getAddress();length=primaryBytes;row=leoRow;format=leoPrimaryFmt;phys=primaryScanoutPhysical;}
#else
    if(id==primarySurfaceID && primaryKernelPixels){bytes=(const uint8_t *)primaryKernelPixels->getAddress();length=primaryBytes;row=leoRow;format=0x42475241U;phys=primaryScanoutPhysical;}
#endif
    else for(unsigned i=0;i<IOS7LAB_MAX_OFFSCREEN;i++){
        IOS7LabOffscreenSurface *v=&offscreenSurfaces[i];
        if(v->id==id && (v->references||id==activeScanoutSurfaceID) && v->kernelPixels && v->width==leoWidth && v->height==leoHeight){
            bytes=(const uint8_t *)v->kernelPixels->getAddress();length=v->allocationSize;row=v->rowBytes;format=v->pixelFormat;phys=v->scanoutPhysical;
            v->references++;
            pinnedIdx = (int)i;
            break;
        }
    }
    IOLockUnlock(primaryLock);

    uint64_t completed=0;
    if(bytes)result=ios7leo_display_present_phys(phys,bytes,length,row,format,&completed)?kIOReturnSuccess:kIOReturnIOError;

    IOLockLock(primaryLock);
    if(pinnedIdx >= 0 && offscreenSurfaces[pinnedIdx].id == id && offscreenSurfaces[pinnedIdx].references > 0)
        offscreenSurfaces[pinnedIdx].references--;
    if(result==kIOReturnSuccess){
        uint32_t previous=activeScanoutSurfaceID;activeScanoutSurfaceID=id;scanoutSequence=completed;
        if(previous!=id)for(unsigned i=0;i<IOS7LAB_MAX_OFFSCREEN;i++){
            IOS7LabOffscreenSurface *v=&offscreenSurfaces[i];
            if(v->id==previous&&!v->references){retired=*v;if(!v->scanoutPhysical)offscreenHeapBytes-=v->chargedBytes;
#if defined(BOARD_CONFIG_S5L8740_N31)
                n31_zc_pool_release_locked(v->pixels);
#endif
                bzero(v,sizeof(*v));break;}
        }
    } else if(pinnedIdx >= 0 && offscreenSurfaces[pinnedIdx].id == id &&
              !offscreenSurfaces[pinnedIdx].references && id != activeScanoutSurfaceID) {
        IOS7LabOffscreenSurface *v = &offscreenSurfaces[pinnedIdx];
        retired = *v; if(!v->scanoutPhysical) offscreenHeapBytes -= v->chargedBytes;
#if defined(BOARD_CONFIG_S5L8740_N31)
        n31_zc_pool_release_locked(v->pixels);
#endif
        bzero(v, sizeof(*v));
    }
    IOLockUnlock(primaryLock);
    if(retired.kernelPixels){
#if defined(BOARD_CONFIG_S5L8740_N31)
        n31_mbx_flush_inflight();
#endif
        ios7leo_display_retire_fb_va((const uint8_t *)retired.kernelPixels->getAddress());
        retired.kernelPixels->release();
    }
    if(retired.kernelControl)retired.kernelControl->release();
    if(retired.pixels){if(retired.preparedUserBuffer)retired.pixels->complete(kIODirectionInOut);retired.pixels->release();}
    if(retired.control)retired.control->release();
    return result;
}
#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" uint32_t n31_ios1_active_scanout_id(void)
{
    return activeScanoutSurfaceID ? activeScanoutSurfaceID : primarySurfaceID;
}
extern "C" int n31_ios1_has_swapped(void)
{
    return gN31LastSwapEndNs != 0ULL ? 1 : 0;
}
extern "C" void n31_ios1_present_active(void)
{
    uint32_t id = activeScanoutSurfaceID ? activeScanoutSurfaceID : primarySurfaceID;
    if (id) (void)ios7lab_present_owned_scanout(id);
}
#endif
static IOReturn ios7lab_wait_owned_scanout(uint32_t id,unsigned maximumPolls=100)
{
    (void)maximumPolls;IOLockLock(primaryLock);
    /* Pixel copy is complete and retained frame lives in real scanout. A later
     * presentation need not retain the old source buffer to satisfy its fence. */
    IOReturn result=id && scanoutSequence && ios7leo_display_completed(scanoutSequence)?kIOReturnSuccess:kIOReturnNotReady;
    IOLockUnlock(primaryLock);return result;
}

class IOS7LabSurfaceClient : public IOUserClient {
    OSDeclareDefaultStructors(IOS7LabSurfaceClient);
    task_t ownerTask;
    IOLock *mappingLock;
    IOMemoryMap *pixelsMap;
    IOMemoryMap *controlMap;
    struct ClientOffscreenMap {
        uint32_t id;
        IOMemoryMap *pixels;
        IOMemoryMap *control;
    } offscreenMaps[IOS7LAB_MAX_OFFSCREEN];
    IOReturn describe(IOExternalMethodArguments *args);
    IOReturn describeOffscreen(uint32_t id, IOExternalMethodArguments *args, bool acquireReference);
    IOReturn createOffscreen(IOExternalMethodArguments *args);
    IOReturn createSimple(IOExternalMethodArguments *args);
    IOReturn createSurface(const IOS7LabSimpleSurfaceRequest *geometry, IOExternalMethodArguments *args);
    void releaseOffscreen(unsigned index);
    void releaseMaps(void);
public:
    task_t getOwnerTask(void) const { return ownerTask; }
    IOReturn lookupFromSendRight(uint32_t id, IOExternalMethodArguments *args);
    virtual IOService *getService(void) { return getProvider(); }
    virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties);
    virtual bool start(IOService *provider);
    virtual void stop(IOService *provider);
    virtual void free(void);
    virtual IOReturn clientClose(void);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
        IOExternalMethodDispatch *dispatch = 0, OSObject *target = 0, void *reference = 0);
};

class IOS7LabSurfaceSendRight : public IOUserClient {
    OSDeclareDefaultStructors(IOS7LabSurfaceSendRight);
    uint32_t boundSurfaceID;
    bool holdsSurfaceRef;
    void releaseSurfaceRef(void);
public:
    virtual IOService *getService(void) { return getProvider(); }
    virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties);
    virtual void free(void);
    virtual IOReturn clientClose(void);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
        IOExternalMethodDispatch *dispatch = 0, OSObject *target = 0, void *reference = 0);
};

class IOSurfaceRoot : public IOService {
    OSDeclareDefaultStructors(IOSurfaceRoot);
public:
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
        OSDictionary *properties, IOUserClient **handler);
};

/* Original iOS7 user client discovery still uses this earlier class name. */
class IOCoreSurfaceRoot : public IOSurfaceRoot {
    OSDeclareDefaultStructors(IOCoreSurfaceRoot);
};

OSDefineMetaClassAndStructors(IOS7LabSurfaceClient, IOUserClient);
OSDefineMetaClassAndStructors(IOS7LabSurfaceSendRight, IOUserClient);
OSDefineMetaClassAndStructors(IOSurfaceRoot, IOService);
OSDefineMetaClassAndStructors(IOCoreSurfaceRoot, IOSurfaceRoot);

enum { IOS7LAB_MAX_SURFACE_CLIENTS = 64 };
static IOS7LabSurfaceClient *surfaceClients[IOS7LAB_MAX_SURFACE_CLIENTS];

static void ios7lab_register_surface_client(IOS7LabSurfaceClient *client)
{
    if (!client || !primaryLock) return;
    IOLockLock(primaryLock);
    for (unsigned i = 0; i < IOS7LAB_MAX_SURFACE_CLIENTS; ++i) {
        if (surfaceClients[i] == client) { IOLockUnlock(primaryLock); return; }
    }
    for (unsigned i = 0; i < IOS7LAB_MAX_SURFACE_CLIENTS; ++i) {
        if (!surfaceClients[i]) { surfaceClients[i] = client; break; }
    }
    IOLockUnlock(primaryLock);
}

static void ios7lab_unregister_surface_client(IOS7LabSurfaceClient *client)
{
    if (!client || !primaryLock) return;
    IOLockLock(primaryLock);
    for (unsigned i = 0; i < IOS7LAB_MAX_SURFACE_CLIENTS; ++i) {
        if (surfaceClients[i] == client) surfaceClients[i] = 0;
    }
    IOLockUnlock(primaryLock);
}

static IOS7LabSurfaceClient *ios7lab_retain_surface_client_for_task(task_t task)
{
    if (!task || !primaryLock) return 0;
    IOS7LabSurfaceClient *found = 0;
    IOLockLock(primaryLock);
    for (unsigned i = 0; i < IOS7LAB_MAX_SURFACE_CLIENTS; ++i) {
        if (surfaceClients[i] && surfaceClients[i]->getOwnerTask() == task) {
            found = surfaceClients[i];
            found->retain();
            break;
        }
    }
    IOLockUnlock(primaryLock);
    return found;
}

static void ios7lab_drop_offscreen_ref(uint32_t id)
{
    if (!id || !primaryLock) return;
    IOMemoryDescriptor *pixels = 0;
    IOMemoryDescriptor *control = 0;
    IOMemoryMap *kernelPixels = 0;
    IOMemoryMap *kernelControl = 0;
    bool preparedUserBuffer = false;
    bool readOnlyUserBuffer = false;
    IOLockLock(primaryLock);
    for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
        IOS7LabOffscreenSurface *surface = &offscreenSurfaces[i];
        if (surface->id != id) continue;
        if (surface->references) --surface->references;
        if (!surface->references && id != activeScanoutSurfaceID) {
            pixels = surface->pixels;
            control = surface->control;
            kernelPixels = surface->kernelPixels;
            kernelControl = surface->kernelControl;
            preparedUserBuffer = surface->preparedUserBuffer;
            readOnlyUserBuffer = surface->readOnlyUserBuffer;
            if (!surface->scanoutPhysical) offscreenHeapBytes -= surface->chargedBytes;
#if defined(BOARD_CONFIG_S5L8740_N31)
            n31_zc_pool_release_locked(surface->pixels);
#endif
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
            exy_values_drop(id);
#endif
            bzero(surface, sizeof(*surface));
        }
        break;
    }
    IOLockUnlock(primaryLock);
    if (kernelPixels) {
        ios7leo_display_retire_fb_va((const uint8_t *)kernelPixels->getAddress());
        kernelPixels->release();
    }
    if (kernelControl) kernelControl->release();
    if (pixels) {
        if (preparedUserBuffer) pixels->complete(readOnlyUserBuffer ? kIODirectionOut : kIODirectionInOut);
        pixels->release();
    }
    if (control) control->release();
}

bool IOS7LabSurfaceClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties)
{
    ownerTask = 0;
    mappingLock = 0;
    pixelsMap = controlMap = 0;
    bzero(offscreenMaps, sizeof(offscreenMaps));
    if (!task || !IOUserClient::initWithTask(task, security, type, properties)) return false;
    mappingLock = IOLockAlloc();
    if (!mappingLock) return false;
    task_reference(task);
    ownerTask = task;
    return true;
}

bool IOS7LabSurfaceClient::start(IOService *provider)
{
    if (!IOUserClient::start(provider)) return false;
    ios7lab_register_surface_client(this);
    return true;
}

void IOS7LabSurfaceClient::stop(IOService *provider)
{
    ios7lab_unregister_surface_client(this);
    IOUserClient::stop(provider);
}

void IOS7LabSurfaceClient::releaseMaps(void)
{
    if (pixelsMap) { pixelsMap->release(); pixelsMap = 0; }
    if (controlMap) { controlMap->release(); controlMap = 0; }
}

void IOS7LabSurfaceClient::releaseOffscreen(unsigned index)
{
    if (index >= IOS7LAB_MAX_OFFSCREEN || !offscreenMaps[index].id) return;
    uint32_t id = offscreenMaps[index].id;
    if (offscreenMaps[index].pixels) offscreenMaps[index].pixels->release();
    if (offscreenMaps[index].control) offscreenMaps[index].control->release();
    bzero(&offscreenMaps[index], sizeof(offscreenMaps[index]));
    ios7lab_drop_offscreen_ref(id);
}

IOReturn IOS7LabSurfaceClient::lookupFromSendRight(uint32_t id, IOExternalMethodArguments *args)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (!id || !args || !args->structureOutput || args->structureOutputSize < 0x3c8U ||
        args->scalarOutputCount)
        return kIOReturnBadArgument;
#else
    if (!id || !args || !args->structureOutput || args->structureOutputSize < 0x548 ||
        args->scalarOutputCount)
        return kIOReturnBadArgument;
#endif
    IOLockLock(mappingLock);
    bool alreadyMapped = (id == primarySurfaceID && pixelsMap != 0);
    for (unsigned i = 0; !alreadyMapped && i < IOS7LAB_MAX_OFFSCREEN; ++i)
        if (offscreenMaps[i].id == id && offscreenMaps[i].pixels != 0)
            alreadyMapped = true;
    IOReturn result;
    if (alreadyMapped) {
        /* Dedup path expected by iOS 4.2.1 _IOSurfaceClientLookupFromMachPort:
         * pixelsVA == 0 signals the surface is already mapped in current_task(),
         * so IOSurface.framework looks up surfaceID in its local client table. */
#if defined(BOARD_CONFIG_S5L8740_N31)
        uint32_t outSize = (args->structureOutputSize >= 0x548) ? 0x548U :
                           (args->structureOutputSize >= 0x540) ? 0x540U :
                           (args->structureOutputSize >= 0x4bc) ? 0x4bcU :
                           (args->structureOutputSize >= 0x4b8) ? 0x4b8U : 0x3c8U;
        bzero(args->structureOutput, outSize);
        uint32_t *w = (uint32_t *)args->structureOutput;
        if (outSize == 0x548U || outSize == 0x3c8U) w[4] = id;
        else if (outSize == 0x540U) w[2] = id;
        else w[1] = id;
        args->structureOutputSize = outSize;
#else
        bzero(args->structureOutput, 0x548);
        ((uint32_t *)args->structureOutput)[4] = id;
        args->structureOutputSize = 0x548;
#endif
        result = kIOReturnSuccess;
    } else {
        result = (id == primarySurfaceID) ? describe(args) : describeOffscreen(id, args, true);
    }
    IOLockUnlock(mappingLock);
    return result;
}

#if defined(BOARD_CONFIG_S5L8740_N31)
static bool ios7lab_fill_surface_info(IOExternalMethodArguments *args,
    uint32_t pixelsVA, uint32_t controlVA, uint32_t id, uint32_t allocSize,
    uint32_t width, uint32_t height, uint32_t bytesPerRow,
    uint32_t pixelFormat, uint32_t seed, uint32_t bpe = 4)
{
    if (!args || !args->structureOutput) return false;
    if (!bpe) bpe = 4;
    if (args->structureOutputSize >= 0x548) {
        uint32_t info[0x548 / 4];
        bzero(info, sizeof(info));
        info[0] = pixelsVA;
        info[2] = controlVA;
        info[4] = id;
        info[5] = allocSize;
        info[6] = width;
        info[7] = height;
        info[8] = bytesPerRow;
        info[10] = pixelFormat;
        info[14] = 0x01010000U | (bpe & 0xffffU); /* uint16 bytes=bpe, uint8 elementWidth=1, uint8 elementHeight=1 */
        info[15] = 1;
        info[16] = seed;
        memcpy(args->structureOutput, info, sizeof(info));
        args->structureOutputSize = sizeof(info);
        return true;
    }
    if (args->structureOutputSize >= 0x540) {
        /* Darwin 11 / iOS 5.1.1 (0x540 = 1344B) IOSurfaceLockResult. */
        uint32_t info[0x540 / 4];
        bzero(info, sizeof(info));
        info[0] = pixelsVA;      /* client + 0x08 (64-bit padded) */
        info[2] = id;            /* client + 0x10 */
        info[3] = allocSize;     /* client + 0x14 */
        info[4] = width;         /* client + 0x18 */
        info[5] = height;        /* client + 0x1c */
        info[6] = bytesPerRow;   /* client + 0x20 */
        info[7] = 0;             /* client + 0x24: base offset */
        info[8] = pixelFormat;   /* client + 0x28 */
        info[10] = 0;            /* client + 0x30: planeCount */
        info[12] = 0x01010000U | (bpe & 0xffffU); /* client + 0x38: bpe, ew=1, eh=1 */
        info[13] = seed;         /* client + 0x3c: cached seed */
        info[14] = controlVA;    /* client + 0x40: control page VA ([+8]=seed) */
        memcpy(args->structureOutput, info, sizeof(info));
        args->structureOutputSize = sizeof(info);
        return true;
    }
    if (args->structureOutputSize >= 0x4b8) {
        /* Darwin 10 / iOS 3.1.3 (0x4b8) & iOS 4.2.1 (0x4bc) IOSurfaceLockResult. */
        uint32_t outSize = (args->structureOutputSize >= 0x4bc) ? 0x4bcU : 0x4b8U;
        if (outSize == 0x4b8U && gN31DetectedIOSMajor > 3U) {
            gN31DetectedIOSMajor = 3U;
            IOLog("N31: auto-detected iOS 3.x ABI (IOCoreSurfaceRoot 0x4b8)\n");
        }
        uint32_t info[0x4bc / 4];
        bzero(info, sizeof(info));
        info[0] = pixelsVA;      /* client + 0x08 */
        info[1] = id;            /* client + 0x0c */
        info[2] = allocSize;     /* client + 0x10 */
        info[3] = width;         /* client + 0x14 */
        info[4] = height;        /* client + 0x18 */
        info[5] = bytesPerRow;   /* client + 0x1c */
        info[6] = 0;             /* client + 0x20: base offset */
        info[7] = pixelFormat;   /* client + 0x24 */
        info[9] = 0;             /* client + 0x2c: planeCount */
        info[11] = 0x01010000U | (bpe & 0xffffU);  /* client + 0x34: bpe, ew=1, eh=1 */
        info[12] = seed;         /* client + 0x38: cached seed */
        info[13] = controlVA;    /* client + 0x3c: control page VA ([+8]=seed) */
        memcpy(args->structureOutput, info, outSize);
        args->structureOutputSize = outSize;
        return true;
    }
    if (args->structureOutputSize >= 0x3c8U) {
        /* Darwin 16 / iOS 10.3.4 (0x3c8 = 968B) IOSurfaceLockResult (max 32 planes).
         * Verified from iOS 10 IOSurfaceClientGet*: exact same leading offsets as 0x548. */
        uint32_t info[0x3c8 / 4];
        bzero(info, sizeof(info));
        info[0] = pixelsVA;
        info[2] = controlVA;
        info[4] = id;
        info[5] = allocSize;
        info[6] = width;
        info[7] = height;
        info[8] = bytesPerRow;
        info[10] = pixelFormat;
        info[14] = 0x01010000U | (bpe & 0xffffU);
        info[15] = 1;
        info[16] = seed;
        memcpy(args->structureOutput, info, sizeof(info));
        args->structureOutputSize = sizeof(info);
        return true;
    }
    if (args->structureOutputSize >= 424U) {
        /* iPhone OS 2.2.1 CoreSurfaceClientBuffer lock payload (424 bytes -> client + 0x08). */
        if (gN31DetectedIOSMajor > 2U) {
            gN31DetectedIOSMajor = 2U;
            IOLog("N31: auto-detected iPhone OS 2.x ABI (IOCoreSurfaceRoot 424B)\n");
        }
        uint32_t info[424 / 4];
        bzero(info, sizeof(info));
        info[0] = pixelsVA;      /* client + 0x08: baseAddress */
        info[1] = allocSize;     /* client + 0x0c: allocSize */
        info[2] = width;         /* client + 0x10: width */
        info[3] = height;        /* client + 0x14: height */
        info[4] = bytesPerRow;   /* client + 0x18: bytesPerRow */
        info[5] = 0;             /* client + 0x1c: offset */
        info[6] = pixelFormat;   /* client + 0x20: pixelFormatType */
        info[7] = allocSize;     /* client + 0x24: mappedSize */
        info[8] = 0;             /* client + 0x28: planeCount */
        memcpy(args->structureOutput, info, sizeof(info));
        args->structureOutputSize = sizeof(info);
        return true;
    }
    return false;
}

static uint32_t ios7lab_infer_bpe(uint32_t fmt)
{
    if (fmt == 0x4c353635U || fmt == 0x3536354cU || /* 'L565' / '565L' */
        fmt == 0x73353635U || fmt == 0x73353531U || /* 's565' / 's551' */
        fmt == 0x4c353535U || fmt == 0x3535354cU || /* 'L555' / '555L' */
        fmt == 0x34343434U || fmt == 0x35353531U || /* '4444' / '5551' */
        fmt == 0x32767579U || fmt == 0x79757673U)   /* '2vuy' / 'yuvs' */
        return 2U;
    if (fmt == 0x41382020U || fmt == 0x4c382020U || fmt == 0x4c303038U) /* 'A8  ' / 'L8  ' / 'L008' */
        return 1U;
    return 4U;
}
#endif

IOReturn IOS7LabSurfaceClient::describeOffscreen(uint32_t id,
    IOExternalMethodArguments *args, bool acquireReference)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (!id || !args->structureOutput || args->structureOutputSize < 424U ||
        args->scalarOutputCount) return kIOReturnBadArgument;
#else
    if (!id || !args->structureOutput || args->structureOutputSize < 0x548 ||
        args->scalarOutputCount) return kIOReturnBadArgument;
#endif

    int mapIndex = -1;
    for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
        if (offscreenMaps[i].id == id) { mapIndex = (int)i; acquireReference = false; break; }
        if (mapIndex < 0 && !offscreenMaps[i].id) mapIndex = (int)i;
    }
    if (mapIndex < 0) return kIOReturnNoMemory;

    IOMemoryDescriptor *pixels = 0;
    IOMemoryDescriptor *control = 0;
    IOMemoryMap *kernelControl = 0;
    bool isReadOnly = false;
    IOS7LabSimpleSurfaceRequest geometry;
    bzero(&geometry, sizeof(geometry));
    IOLockLock(primaryLock);
    for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
        if (offscreenSurfaces[i].id != id) continue;
        pixels = offscreenSurfaces[i].pixels;
        control = offscreenSurfaces[i].control;
        kernelControl = offscreenSurfaces[i].kernelControl;
        isReadOnly = offscreenSurfaces[i].readOnlyUserBuffer;
        geometry.width = offscreenSurfaces[i].width;
        geometry.height = offscreenSurfaces[i].height;
        geometry.bytesPerRow = offscreenSurfaces[i].rowBytes;
        geometry.allocationSize = offscreenSurfaces[i].allocationSize;
        geometry.pixelFormat = offscreenSurfaces[i].pixelFormat;
        geometry.bytesPerElement = offscreenSurfaces[i].bytesPerElement ? offscreenSurfaces[i].bytesPerElement : 4U;
        if (acquireReference) ++offscreenSurfaces[i].references;
        break;
    }
    IOLockUnlock(primaryLock);
    if (!pixels || !control || !kernelControl || !kernelControl->getAddress())
        return kIOReturnNotFound;

    ClientOffscreenMap *mapping = &offscreenMaps[mapIndex];
    if (!mapping->id) mapping->id = id;
    if (!mapping->pixels)
        mapping->pixels = pixels->createMappingInTask(ownerTask, 0,
            kIOMapAnywhere | kIOMapCopybackCache | (isReadOnly ? kIOMapReadOnly : 0));
    if (!mapping->control)
        mapping->control = control->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!mapping->pixels || !mapping->control || !mapping->pixels->getAddress() ||
        !mapping->control->getAddress() ||
        (uint64_t)mapping->pixels->getAddress() + geometry.allocationSize > 0x40000000ULL ||
        (uint64_t)mapping->control->getAddress() + 4096 > 0x40000000ULL) {
        releaseOffscreen((unsigned)mapIndex);
        return kIOReturnNoMemory;
    }

#if defined(BOARD_CONFIG_S5L8740_N31)
    uint32_t pixelsVA = (uint32_t)mapping->pixels->getAddress();
    uint32_t controlVA = (uint32_t)mapping->control->getAddress();
    uint32_t seed = ((uint32_t *)kernelControl->getAddress())[2];
    if (!ios7lab_fill_surface_info(args, pixelsVA, controlVA, id,
            geometry.allocationSize, geometry.width, geometry.height,
            geometry.bytesPerRow, geometry.pixelFormat, seed, geometry.bytesPerElement))
        return kIOReturnBadArgument;
    static unsigned int mapLogs;
    if (mapLogs++ < 32)
        IOLog("IOS7LAB offscreen surface id=%u mapped-pixels=%08x mapped-control=%08x bytes=%u out=%u\n",
              id, pixelsVA, controlVA, geometry.allocationSize, (unsigned)args->structureOutputSize);
#else
    uint32_t info[0x548 / 4];
    bzero(info, sizeof(info));
    info[0] = (uint32_t)mapping->pixels->getAddress();
    info[2] = (uint32_t)mapping->control->getAddress();
    info[4] = id;
    info[5] = geometry.allocationSize;
    info[6] = geometry.width;
    info[7] = geometry.height;
    info[8] = geometry.bytesPerRow;
    info[10] = geometry.pixelFormat;
    info[14] = 0x01010004U; /* uint16 bytes=4, uint8 elementWidth=1, uint8 elementHeight=1 */
    info[15] = 1;
    info[16] = ((uint32_t *)kernelControl->getAddress())[2];
    memcpy(args->structureOutput, info, sizeof(info));
    args->structureOutputSize = sizeof(info);
    static unsigned int mapLogs;
    if (mapLogs++ < 32)
        IOLog("IOS7LAB offscreen surface id=%u mapped-pixels=%08x mapped-control=%08x bytes=%u\n",
              id, info[0], info[2], info[5]);
#endif
    return kIOReturnSuccess;
}

#if defined(BOARD_CONFIG_S5L8740_N31)
IOReturn IOS7LabSurfaceClient::createOffscreen(IOExternalMethodArguments *args)
{
    if (args->scalarInputCount || !args->structureInput || !args->structureInputSize ||
        !args->structureOutput || (args->structureOutputSize != 4U && args->structureOutputSize < 0x3c8U) ||
        args->scalarOutputCount) return kIOReturnUnsupported;

    OSObject *obj = OSUnserializeXMLWithSize((const char *)args->structureInput, args->structureInputSize);
    OSDictionary *dict = OSDynamicCast(OSDictionary, obj);
    if (!dict) {
        if (obj) obj->release();
        return kIOReturnUnsupported;
    }
    OSNumber *nW = OSDynamicCast(OSNumber, dict->getObject("IOSurfaceWidth"));
    if (!nW) nW = OSDynamicCast(OSNumber, dict->getObject("IOCSBufferWidth"));
    OSNumber *nH = OSDynamicCast(OSNumber, dict->getObject("IOSurfaceHeight"));
    if (!nH) nH = OSDynamicCast(OSNumber, dict->getObject("IOCSBufferHeight"));
    OSNumber *nRow = OSDynamicCast(OSNumber, dict->getObject("IOSurfaceBytesPerRow"));
    if (!nRow) nRow = OSDynamicCast(OSNumber, dict->getObject("IOCSBufferPitch"));
    OSNumber *nBpe = OSDynamicCast(OSNumber, dict->getObject("IOSurfaceBytesPerElement"));
    OSNumber *nFmt = OSDynamicCast(OSNumber, dict->getObject("IOSurfacePixelFormat"));
    if (!nFmt) nFmt = OSDynamicCast(OSNumber, dict->getObject("IOCSBufferPixelFormat"));
    OSNumber *nAlloc = OSDynamicCast(OSNumber, dict->getObject("IOSurfaceAllocSize"));
    if (!nAlloc) nAlloc = OSDynamicCast(OSNumber, dict->getObject("IOCSBufferAllocSize"));
    IOS7LabSimpleSurfaceRequest req;
    bzero(&req, sizeof(req));
    req.width = nW ? nW->unsigned32BitValue() : leoWidth;
    req.height = nH ? nH->unsigned32BitValue() : leoHeight;
    req.pixelFormat = nFmt ? nFmt->unsigned32BitValue() : 0x42475241U;
    req.bytesPerElement = nBpe ? nBpe->unsigned32BitValue() : ios7lab_infer_bpe(req.pixelFormat);
    req.bytesPerRow = nRow ? nRow->unsigned32BitValue() : 0;
    req.allocationSize = nAlloc ? nAlloc->unsigned32BitValue() : 0;
    if (req.bytesPerRow && (req.bytesPerRow & 31U)) {
        /* PowerVR MBX Lite (MBXGLEngine_hw) requires 32-byte aligned rowBytes. */
        req.bytesPerRow = (req.bytesPerRow + 31U) & ~31U;
        req.allocationSize = 0;
    }
    obj->release();

    IOS7LabSimpleSurfaceRequest geometry;
    if (!ios7lab_surface_geometry(&req, &geometry)) return kIOReturnUnsupported;
    return createSurface(&geometry, args);
}
#else
IOReturn IOS7LabSurfaceClient::createOffscreen(IOExternalMethodArguments *args)
{
    if (args->scalarInputCount || !args->structureInput ||
        args->structureInputSize != sizeof(ios7lab_fullscreen_surface_request) ||
        memcmp(args->structureInput, ios7lab_fullscreen_surface_request,
               sizeof(ios7lab_fullscreen_surface_request)) != 0 ||
        !args->structureOutput || args->structureOutputSize < 0x548 ||
        args->scalarOutputCount) return kIOReturnUnsupported;

    IOS7LabSimpleSurfaceRequest geometry = {0, 0, leoWidth, leoHeight, 0x42475241U, 4, leoRow, offscreenPixelBytes};
    return createSurface(&geometry, args);
}
#endif

IOReturn IOS7LabSurfaceClient::createSimple(IOExternalMethodArguments *args)
{
    IOS7LabSimpleSurfaceRequest input, geometry;
    bzero(&input, sizeof(input));
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (args->scalarInputCount || !args->structureInput ||
        !args->structureOutput || args->structureOutputSize < 0x3c8U ||
        args->scalarOutputCount) return kIOReturnBadArgument;
    if (args->structureInputSize == 28U) {
        /* Darwin 10 / iOS 4.2.1 32-bit IOSurfaceFastCreateArgs (28 bytes), verified from live SpringBoard:
         * [width, height, pixelFormat, bytesPerElement, bytesPerRow, allocSize, address32]. */
        const uint32_t *w = (const uint32_t *)args->structureInput;
        input.width = w[0];
        input.height = w[1];
        input.pixelFormat = w[2];
        input.bytesPerElement = w[3];
        input.bytesPerRow = w[4];
        input.allocationSize = w[5];
        input.memoryAddressLow = w[6];
        input.memoryAddressHigh = 0;
    } else if (args->structureInputSize == sizeof(IOS7LabSimpleSurfaceRequest)) {
        memcpy(&input, args->structureInput, sizeof(input));
    } else {
        return kIOReturnBadArgument;
    }
#else
    if (args->scalarInputCount || !args->structureInput ||
        args->structureInputSize != sizeof(IOS7LabSimpleSurfaceRequest) ||
        !args->structureOutput || args->structureOutputSize < 0x548 ||
        args->scalarOutputCount) return kIOReturnBadArgument;
    memcpy(&input, args->structureInput, sizeof(input));
#endif
    static unsigned logs;
    if (logs++ < 12)
        IOLog("IOS7LAB simple surface request(%uB) addr=%08x:%08x %ux%u fmt=%x bpe=%u row=%u alloc=%u\n",
              (unsigned)args->structureInputSize,
              input.memoryAddressHigh, input.memoryAddressLow, input.width, input.height, input.pixelFormat,
              input.bytesPerElement, input.bytesPerRow, input.allocationSize);
    if (!ios7lab_surface_geometry(&input, &geometry)) return kIOReturnUnsupported;
    return createSurface(&geometry, args);
}

IOReturn IOS7LabSurfaceClient::createSurface(const IOS7LabSimpleSurfaceRequest *inGeometry,
                                           IOExternalMethodArguments *args)
{
    uint32_t id = 0;
    IOS7LabSimpleSurfaceRequest alignedGeom = *inGeometry;
    const IOS7LabSimpleSurfaceRequest *geometry = &alignedGeom;
    bool userBuffer = inGeometry->memoryAddressLow != 0;

    /* For client-wrapped user buffers, prepare/wire OUTSIDE primaryLock so lazy mmap'd
     * read-only icon/artwork pages can safely fault in or fall back to copyin(). */
    IOMemoryDescriptor *pixels = 0;
    IOMemoryMap *kernelPixels = 0;
    bool preparedUserBuffer = false;
    bool readOnlyUserBuffer = false;
    bool copiedUserBuffer = false;
    uint32_t srcRow = inGeometry->bytesPerRow;
    uint32_t srcAlloc = inGeometry->allocationSize;
#if defined(BOARD_CONFIG_S5L8740_N31)
    bool needsRowPad = ((srcRow & 31U) != 0U);
    /* PowerVR MBX Lite TSP texture base address is 128-byte aligned (bits [24:7]).
     * Copy sub-128B-aligned client buffers into a page-aligned IOBufferMemoryDescriptor
     * so MBX never truncates the low 7 address bits and wraps pixels horizontally. */
    bool needsBaseAlign = (userBuffer && ((inGeometry->memoryAddressLow & 127U) != 0U));
    if (!userBuffer && needsRowPad) {
        alignedGeom.bytesPerRow = (srcRow + 31U) & ~31U;
        alignedGeom.allocationSize = (alignedGeom.bytesPerRow * alignedGeom.height + 4095U) & ~4095U;
    }
#else
    bool needsRowPad = false;
    bool needsBaseAlign = false;
#endif

    if (userBuffer) {
        if (!needsRowPad && !needsBaseAlign) {
            pixels = IOMemoryDescriptor::withAddressRange(
                (mach_vm_address_t)inGeometry->memoryAddressLow, srcAlloc,
                kIODirectionInOut, ownerTask);
            IOReturn prep_rc = pixels ? pixels->prepare(kIODirectionInOut) : kIOReturnNoMemory;
            if (pixels && prep_rc == kIOReturnSuccess) {
                kernelPixels = pixels->map(kIOMapCopybackCache);
                if (kernelPixels && kernelPixels->getAddress()) {
                    preparedUserBuffer = true;
                } else {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                    static unsigned mapFailLogs;
                    if (mapFailLogs++ < 16) IOLog("IOS7LAB wrap: kernel map failed %ux%u bytes=%u\n", inGeometry->width, inGeometry->height, srcAlloc);
#endif
                    if (kernelPixels) { kernelPixels->release(); kernelPixels = 0; }
                    pixels->complete(kIODirectionInOut);
                    pixels->release();
                    pixels = 0;
                }
            } else {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                static unsigned prepFailLogs;
                if (prepFailLogs++ < 16) IOLog("IOS7LAB wrap: prepare(InOut) rc=%x %ux%u bytes=%u\n", prep_rc, inGeometry->width, inGeometry->height, srcAlloc);
#endif
                if (pixels) { pixels->release(); pixels = 0; }
            }
            if (!preparedUserBuffer) {
                /* Read-only mmap'd textures (icon caches, CgBI artwork): wire read-only
                 * zero-copy (saves 16 KiB/icon and eliminates copyin overhead!). */
                pixels = IOMemoryDescriptor::withAddressRange(
                    (mach_vm_address_t)inGeometry->memoryAddressLow, srcAlloc,
                    kIODirectionOut, ownerTask);
                IOReturn prep2 = pixels ? pixels->prepare(kIODirectionOut) : kIOReturnNoMemory;
                if (pixels && prep2 == kIOReturnSuccess) {
                    #if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                    kernelPixels = pixels->map(kIOMapReadOnly);   /* RO-wired client pages; a cache mode would force WRITE (IOMemoryDescriptor doMap) */
#else
                    kernelPixels = pixels->map(kIOMapCopybackCache);
#endif
                    if (kernelPixels && kernelPixels->getAddress()) {
                        preparedUserBuffer = true;
                        readOnlyUserBuffer = true;
                    } else {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                        static unsigned map2FailLogs;
                        if (map2FailLogs++ < 16) IOLog("IOS7LAB wrap: RO kernel map failed bytes=%u\n", srcAlloc);
#endif
                        if (kernelPixels) { kernelPixels->release(); kernelPixels = 0; }
                        pixels->complete(kIODirectionOut);
                        pixels->release();
                        pixels = 0;
                    }
                } else {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                    static unsigned prep2FailLogs;
                    if (prep2FailLogs++ < 16) IOLog("IOS7LAB wrap: prepare(Out) rc=%x bytes=%u\n", prep2, srcAlloc);
#endif
                    if (pixels) { pixels->release(); pixels = 0; }
                }
            }
        }
        if (!preparedUserBuffer) {
            /* Either read-only/lazy-paged mmap'd artwork OR unaligned rowBytes (<32B-aligned,
             * e.g. iOS 5.1.1 1x62 row=16 gradients or icon labels rejected by MBXGLEngine_hw):
             * allocate a kernel IOBufferMemoryDescriptor with 32-byte aligned rowBytes and
             * copyin() directly from ownerTask. */
            uint32_t dstRow = needsRowPad ? ((srcRow + 31U) & ~31U) : srcRow;
            uint32_t dstAlloc = needsRowPad ? (dstRow * inGeometry->height) : srcAlloc;
            uint32_t bufSize = (dstAlloc + 4095U) & ~4095U;
            IOBufferMemoryDescriptor *copyBuf = IOBufferMemoryDescriptor::withOptions(
                kIODirectionInOut | kIOMemoryKernelUserShared, bufSize, 4096);
            if (!copyBuf) return kIOReturnNoMemory;
            void *kva = copyBuf->getBytesNoCopy();
            if (!kva) {
                copyBuf->release();
                return kIOReturnNoMemory;
            }
            if (needsRowPad) {
                bzero(kva, bufSize);
                uint32_t bpe = inGeometry->bytesPerElement ? inGeometry->bytesPerElement : 4U;
                uint32_t minRow = inGeometry->width * bpe;
                for (uint32_t y = 0; y < inGeometry->height; ++y) {
                    uint32_t srcOff = y * srcRow;
                    if (srcOff >= srcAlloc) break;
                    uint32_t rem = srcAlloc - srcOff;
                    uint32_t copyLen = (minRow <= srcRow) ? minRow : srcRow;
                    if (copyLen > rem) copyLen = rem;
                    uint8_t *dstLine = (uint8_t *)kva + (y * dstRow);
                    if (copyin((user_addr_t)inGeometry->memoryAddressLow + (user_addr_t)srcOff,
                               dstLine, copyLen) != 0) {
                        copyBuf->release();
                        return kIOReturnVMError;
                    }
                    /* Replicate rightmost valid pixel into x=width so GL_LINEAR at u=1.0
                     * (especially on 1xH gradient strips) clamps cleanly without bleeding
                     * uninitialized padding or zero alpha. */
                    if (copyLen >= bpe && copyLen + bpe <= dstRow) {
                        memcpy(dstLine + copyLen, dstLine + copyLen - bpe, bpe);
                    }
                }
                alignedGeom.bytesPerRow = dstRow;
                alignedGeom.allocationSize = bufSize;
            } else {
                if (copyin((user_addr_t)inGeometry->memoryAddressLow, kva, srcAlloc) != 0) {
                    copyBuf->release();
                    return kIOReturnVMError;
                }
                if (bufSize > srcAlloc) bzero((uint8_t *)kva + srcAlloc, bufSize - srcAlloc);
            }
            kernelPixels = copyBuf->map(kIOMapCopybackCache);
            if (!kernelPixels || !kernelPixels->getAddress()) {
                if (kernelPixels) kernelPixels->release();
                copyBuf->release();
                return kIOReturnNoMemory;
            }
            pixels = copyBuf;
            copiedUserBuffer = true;
            readOnlyUserBuffer = !needsRowPad;
        }
    }

    IOLockLock(primaryLock);
    uint32_t physical = 0;
    uint64_t covered=(uint64_t)(userBuffer?(geometry->memoryAddressLow&4095U):0U)+geometry->allocationSize;
    uint32_t charge = (userBuffer && !copiedUserBuffer) ? 4096U : (uint32_t)((covered+4095U)&~4095ULL)+4096U;
    uint64_t total=(uint64_t)primaryBytes+4096U+offscreenHeapBytes+charge+65536U;
    if (!userBuffer && (total > displayBudget || !ios7leo_memory_room(charge))) {
        IOLockUnlock(primaryLock);
        return kIOReturnNoMemory;
    }
    for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
        if (offscreenSurfaces[i].id) continue;
        if (!userBuffer) {
#if defined(BOARD_CONFIG_S5L8740_N31)
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
            if (geometry->width == leoWidth && geometry->height == leoHeight &&
                geometry->bytesPerRow == leoRow) {
#else
            if (leoWidth == 240U && leoHeight == 432U &&
                geometry->width == 240U && geometry->height == 432U &&
                (geometry->bytesPerRow == 960U || geometry->bytesPerRow == 480U)) {
#endif
                /* First try pre-reserved physically-contiguous zero-copy scanout pool */
                for (unsigned s = 0; s < N31_ZC_SLOTS; ++s) {
                    if (gN31ZcPool[s].buf && !gN31ZcPool[s].inUse &&
                        geometry->allocationSize <= gN31ZcPool[s].size) {
                        gN31ZcPool[s].inUse = true;
                        pixels = gN31ZcPool[s].buf;
                        pixels->retain();
                        kernelPixels = gN31ZcPool[s].kmap;
                        kernelPixels->retain();
                        physical = gN31ZcPool[s].phys;
                        break;
                    }
                }
                if (!pixels) {
                    /* Fallback: allocate physically contiguous on demand */
                    pixels = IOBufferMemoryDescriptor::withOptions(
                        kIODirectionInOut | kIOMemoryKernelUserShared | kIOMemoryPhysicallyContiguous,
                        geometry->allocationSize, 4096);
                    if (pixels) {
                        IOByteCount segLen = 0;
                        IOPhysicalAddress segPhys = pixels->getPhysicalSegment(0, &segLen);
                        if (segPhys && segLen >= geometry->allocationSize) {
                            physical = (uint32_t)segPhys;
                        }
                    }
                }
            }
#endif
            if (!pixels) {
                pixels = IOBufferMemoryDescriptor::withOptions(
                    kIODirectionInOut | kIOMemoryKernelUserShared,
                    geometry->allocationSize, 4096);
            }
            if (!kernelPixels)
                kernelPixels = pixels ? pixels->map(kIOMapCopybackCache) : 0;
        }
        IOMemoryDescriptor *control = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared, 4096, 4096);
        IOMemoryMap *kernelControl = control ? control->map(kIOMapCopybackCache) : 0;
        if (!pixels || !control || !kernelPixels || !kernelControl ||
            !kernelPixels->getAddress() || !kernelControl->getAddress()
#if !defined(BOARD_CONFIG_S5L8740_N31)
            || (uint64_t)vm_page_free_count < (sane_size>>14)+(uint64_t)vm_page_free_reserved+vm_page_free_target
#endif
            ) {
            if (kernelControl) kernelControl->release();
            if (control) control->release();
            if (!userBuffer) {
#if defined(BOARD_CONFIG_S5L8740_N31)
                n31_zc_pool_release_locked(pixels);
#endif
                if (kernelPixels) { kernelPixels->release(); kernelPixels = 0; }
                if (pixels) { pixels->release(); pixels = 0; }
            }
            break;
        }
        if (!userBuffer) bzero((void *)kernelPixels->getAddress(), geometry->allocationSize);
        bzero((void *)kernelControl->getAddress(), 4096);
        ((uint32_t *)kernelControl->getAddress())[1] = 1;
        ((uint32_t *)kernelControl->getAddress())[2] = 1;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        if (ios7_compat_ios_ver() >= 10) { ((uint32_t *)kernelControl->getAddress())[0x18 / 4] = 0x100; ((uint32_t *)kernelControl->getAddress())[0x10 / 4] = 1; }
#endif
        do { ++nextOffscreenSurfaceID; } while (nextOffscreenSurfaceID <= primarySurfaceID);
        id = nextOffscreenSurfaceID;
        offscreenSurfaces[i].id = id;
        offscreenSurfaces[i].references = 1;
        offscreenSurfaces[i].width = geometry->width;
        offscreenSurfaces[i].height = geometry->height;
        offscreenSurfaces[i].rowBytes = geometry->bytesPerRow;
        offscreenSurfaces[i].allocationSize = geometry->allocationSize;
        offscreenSurfaces[i].chargedBytes = charge;
        offscreenSurfaces[i].pixelFormat = geometry->pixelFormat;
        offscreenSurfaces[i].bytesPerElement = geometry->bytesPerElement ? geometry->bytesPerElement : 4U;
        offscreenSurfaces[i].scanoutPhysical = physical;
        offscreenSurfaces[i].preparedUserBuffer = preparedUserBuffer;
        offscreenSurfaces[i].readOnlyUserBuffer = readOnlyUserBuffer;
        offscreenSurfaces[i].pixels = pixels;
        offscreenSurfaces[i].control = control;
        offscreenSurfaces[i].kernelPixels = kernelPixels;
        offscreenSurfaces[i].kernelControl = kernelControl;
        if (!physical) offscreenHeapBytes += charge;
        static unsigned wrapLogs, weirdFmtLogs;
        if (userBuffer && wrapLogs++ < 8)
            IOLog("IOS7LAB surface wraps client image id=%u %ux%u row=%u bytes=%u fmt=%x bpe=%u copy=%u\n",
                  id, geometry->width, geometry->height, geometry->bytesPerRow, geometry->allocationSize,
                  geometry->pixelFormat, geometry->bytesPerElement, (unsigned)copiedUserBuffer);
        if ((geometry->bytesPerElement != 4U || (geometry->pixelFormat != 0x42475241U && geometry->pixelFormat != 0x52474241U)) &&
            weirdFmtLogs++ < 16)
            IOLog("IOS7LAB non-BGRA surface id=%u %ux%u row=%u fmt=0x%08x bpe=%u user=%u copy=%u\n",
                  id, geometry->width, geometry->height, geometry->bytesPerRow,
                  geometry->pixelFormat, geometry->bytesPerElement,
                  (unsigned)userBuffer, (unsigned)copiedUserBuffer);
        pixels = 0;
        kernelPixels = 0;
        break;
    }
    IOLockUnlock(primaryLock);
    if (kernelPixels) {
        ios7leo_display_retire_fb_va((const uint8_t *)kernelPixels->getAddress());
        kernelPixels->release();
    }
    if (pixels) {
        if (preparedUserBuffer) pixels->complete(readOnlyUserBuffer ? kIODirectionOut : kIODirectionInOut);
        pixels->release();
    }
    if (!id) {
        return kIOReturnNoResources;
    }
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (args->structureOutput && args->structureOutputSize == 4U && !args->scalarOutputCount) {
        /* iPhone OS 2.2.1 IOCoreSurfaceRoot Create / WrapClient*: returns 4-byte surfaceID;
         * client maps pixels lazily on Lock (sel=2). Reserve an offscreenMaps slot so Release
         * (sel=1) always drops the reference cleanly even if never locked. */
        if (gN31DetectedIOSMajor > 2U) {
            gN31DetectedIOSMajor = 2U;
            IOLog("N31: auto-detected iPhone OS 2.x ABI (IOCoreSurfaceRoot 4B create)\n");
        }
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
            if (!offscreenMaps[i].id) {
                offscreenMaps[i].id = id;
                break;
            }
        }
        *(uint32_t *)args->structureOutput = id;
        args->structureOutputSize = 4U;
        return kIOReturnSuccess;
    }
#endif
    IOReturn result = describeOffscreen(id, args, false);
    if (result != kIOReturnSuccess) {
        bool dropped = false;
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
            if (offscreenMaps[i].id == id) { releaseOffscreen(i); dropped = true; break; }
        if (!dropped) ios7lab_drop_offscreen_ref(id);
    }
    return result;
}

void IOS7LabSurfaceClient::free(void)
{
    ios7lab_unregister_surface_client(this);
    if (mappingLock) {
        IOLockLock(mappingLock);
        releaseMaps();
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
            releaseOffscreen(i);
        IOLockUnlock(mappingLock);
        IOLockFree(mappingLock);
        mappingLock = 0;
    } else {
        releaseMaps();
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
            releaseOffscreen(i);
    }
    if (ownerTask) { task_deallocate(ownerTask); ownerTask = 0; }
    IOUserClient::free();
}

IOReturn IOS7LabSurfaceClient::clientClose(void)
{
    ios7lab_unregister_surface_client(this);
    if (mappingLock) {
        IOLockLock(mappingLock);
        releaseMaps();
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
            releaseOffscreen(i);
        IOLockUnlock(mappingLock);
    }
    terminate();
    return kIOReturnSuccess;
}

IOReturn IOS7LabSurfaceClient::describe(IOExternalMethodArguments *args)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (!args->structureOutput || args->structureOutputSize < 424U || args->scalarOutputCount)
        return kIOReturnBadArgument;
#else
    if (!args->structureOutput || args->structureOutputSize < 0x548 || args->scalarOutputCount)
        return kIOReturnBadArgument;
#endif
    if (!ios7lab_primary_ready()) return kIOReturnNoMemory;
    if (!pixelsMap) pixelsMap = primaryPixels->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!controlMap) controlMap = primaryControl->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!pixelsMap || !controlMap || !pixelsMap->getAddress() || !controlMap->getAddress() ||
        (uint64_t)pixelsMap->getAddress() + primaryBytes > 0x40000000ULL ||
        (uint64_t)controlMap->getAddress() + 4096 > 0x40000000ULL) {
        releaseMaps();
        IOLog("IOS7LAB primary surface could not map into client task\n");
        return kIOReturnNoMemory;
    }
    /* Original client object has an 8-byte local prefix before this wire data.
     * Slots are verified by original GetBaseAddress/ID/AllocSize/geometry/seed
     * getters. One linear BGRA plane uses planeCount0, no optional planes.
     */
#if defined(BOARD_CONFIG_S5L8740_N31)
    uint32_t pixelsVA = (uint32_t)pixelsMap->getAddress();
    uint32_t controlVA = (uint32_t)controlMap->getAddress();
    uint32_t seed = ((uint32_t *)primaryControl->getBytesNoCopy())[2];
    if (!ios7lab_fill_surface_info(args, pixelsVA, controlVA, primarySurfaceID,
            primaryBytes, leoWidth, leoHeight, leoRow, leoPrimaryFmt, seed, leoPrimaryBpe))
        return kIOReturnBadArgument;
    static unsigned int map_logs;
    if (map_logs++ < 32)
        IOLog("IOS7LAB surface lookup id=1 mapped-pixels=%08x mapped-control=%08x bytes=%u out=%u\n",
              pixelsVA, controlVA, primaryBytes, (unsigned)args->structureOutputSize);
#else
    uint32_t info[0x548 / 4];
    bzero(info, sizeof(info));
    info[0] = (uint32_t)pixelsMap->getAddress();
    /* Unobserved companion/high pointer words stay zero for ARM32 maps. */
    info[2] = (uint32_t)controlMap->getAddress();
    info[4] = primarySurfaceID;
    info[5] = primaryBytes;
    info[6] = (uint32_t)PE_state.video.v_width;
    info[7] = (uint32_t)PE_state.video.v_height;
    info[8] = leoRow;
    info[10] = 0x42475241U; /* BGRA */
    info[14] = 0x01010004U; /* uint16 bytes=4, uint8 elementWidth=1, uint8 elementHeight=1 */
    info[15] = 1;           /* Preserve existing adjacent descriptor word; not elementHeight. */
    info[16] = ((uint32_t *)primaryControl->getBytesNoCopy())[2];
    memcpy(args->structureOutput, info, sizeof(info));
    args->structureOutputSize = sizeof(info);
    static unsigned int map_logs;
    if (map_logs++ < 32)
        IOLog("IOS7LAB surface lookup id=1 mapped-pixels=%08x mapped-control=%08x bytes=%u\n", info[0], info[2], primaryBytes);
#endif
    return kIOReturnSuccess;
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
static volatile uint32_t *exy_surface_info(uint32_t id)
{
    if (id == primarySurfaceID && primaryControl) return (volatile uint32_t *)primaryControl->getBytesNoCopy();
    for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
        if (offscreenSurfaces[i].id == id && offscreenSurfaces[i].kernelControl)
            return (volatile uint32_t *)offscreenSurfaces[i].kernelControl->getAddress();
    return 0;
}

static uint32_t exy_values_serialized_size(OSDictionary *d)
{
    if (!d || !d->getCount()) return 0;
    OSSerialize *ser = OSSerialize::withCapacity(4096);
    if (!ser) return 0;
    uint32_t n = d->serialize(ser) ? ser->getLength() + 8U : 0;
    ser->release();
    return n;
}

static IOReturn exyValuesMethod(uint32_t selector, IOExternalMethodArguments *args)
{
    static unsigned logs;
    const uint8_t *in = (const uint8_t *)args->structureInput;
    uint32_t inSize = args->structureInputSize;
    uint32_t id = *(const uint32_t *)in;
    IOReturn r = kIOReturnSuccess;

    IOLockLock(primaryLock);
    volatile uint32_t *info = exy_surface_info(id);
    if (!info) { IOLockUnlock(primaryLock); return kIOReturnNotFound; }
    ExySurfValues *v = exy_values_slot(id, selector == 9);
    bool changed = false;

    if (selector == 9) {                       /* set: {id, pad, serialized [value, key, ...] or dict} */
        OSString *err = 0;
        OSObject *obj = v ? OSUnserializeXMLWithSize((const char *)in + 8, inSize - 8, &err) : 0;
        if (err) err->release();
        OSArray *arr = OSDynamicCast(OSArray, obj);
        OSDictionary *dict = OSDynamicCast(OSDictionary, obj);
        if (arr) {
            for (unsigned i = 0; i < arr->getCount(); ++i) {
                OSDictionary *d = OSDynamicCast(OSDictionary, arr->getObject(i));
                if (d) { v->dict->merge(d); changed = true; }
            }
            if (logs < 12 && arr->getCount() >= 2)
                IOLog("EXY surf values: arr n=%u [0]=%s [1]=%s\n", arr->getCount(),
                      arr->getObject(0)->getMetaClass()->getClassName(), arr->getObject(1)->getMetaClass()->getClassName());
            for (unsigned i = 0; i + 1 < arr->getCount(); i += 2) {
                OSString *k = OSDynamicCast(OSString, arr->getObject(i + 1));
                OSSymbol *sk = OSDynamicCast(OSSymbol, arr->getObject(i + 1));
                if (sk) { v->dict->setObject(sk, arr->getObject(i)); changed = true; }
                else if (k) { v->dict->setObject(k, arr->getObject(i)); changed = true; }
            }
        } else if (dict) {
            v->dict->merge(dict); changed = true;
        } else {
            r = kIOReturnBadArgument;
        }
        if (logs++ < 12)
            IOLog("EXY surf values: set id=%u type=%s n=%u r=%x\n", id,
                  obj ? obj->getMetaClass()->getClassName() : "null", v && v->dict ? v->dict->getCount() : 0, r);
        if (obj) obj->release();
        if (args->structureOutput && args->structureOutputSize == 4U) *(uint32_t *)args->structureOutput = 1U;
    } else if (selector == 11) {               /* remove: {id, pad, key} */
        if (v && v->dict) {
            char key[128]; uint32_t n = inSize - 8 < sizeof(key) - 1 ? inSize - 8 : sizeof(key) - 1;
            memcpy(key, in + 8, n); key[n] = 0;
            if (v->dict->getObject(key)) { v->dict->removeObject(key); changed = true; }
        }
        if (args->structureOutput && args->structureOutputSize == 4U) *(uint32_t *)args->structureOutput = 1U;
    } else {                                   /* get: {id, pad, key or ""} -> {8B hdr, serialized} */
        OSObject *what = 0;
        char key[128]; uint32_t n = inSize - 8 < sizeof(key) - 1 ? inSize - 8 : sizeof(key) - 1;
        memcpy(key, in + 8, n); key[n] = 0;
        if (!v && !key[0]) {                   /* every surface has CreationProperties on iOS */
            v = exy_values_slot(id, true);
            OSDictionary *cp = v ? OSDictionary::withCapacity(1) : 0;
            if (cp) { v->dict->setObject("CreationProperties", cp); cp->release(); }
        }
        if (v && v->dict) what = key[0] ? v->dict->getObject(key) : (OSObject *)v->dict;
        uint32_t cap = args->structureOutputSize;
        args->structureOutputSize = 0;
        if (what && args->structureOutput && cap >= 8U) {
            OSSerialize *ser = OSSerialize::withCapacity(4096);
            if (ser && what->serialize(ser)) {
                uint32_t len = ser->getLength();
                if (len + 8U > cap) {
                    r = kIOReturnNoSpace;
                } else {
                    bzero(args->structureOutput, 8);
                    memcpy((uint8_t *)args->structureOutput + 8, ser->text(), len);
                    args->structureOutputSize = len + 8U;
                }
            }
            if (ser) ser->release();
        }
        if (logs++ < 12)
            IOLog("EXY surf values: get id=%u key='%s' found=%d out=%u r=%x\n", id, key, what != 0,
                  (unsigned)args->structureOutputSize, r);
    }
    if (changed && v) {
        v->seed++;
        info[0x10 / 4] = v->seed;
        info[0x18 / 4] = exy_values_serialized_size(v->dict);
    }
    IOLockUnlock(primaryLock);
    return r;
}

/* Large in/out (> 4 KiB) arrives as memory descriptors: bounce through kernel buffers. */
static IOReturn exyValuesMethodDesc(uint32_t selector, IOExternalMethodArguments *args)
{
    IOExternalMethodArguments a = *args;
    void *inBuf = 0, *outBuf = 0;
    uint32_t inLen = 0, outCap = 0;
    IOReturn r;
    if (args->structureInputDescriptor) {
        inLen = (uint32_t)args->structureInputDescriptor->getLength();
        if (inLen < 8 || inLen > (1U << 20) || !(inBuf = IOMalloc(inLen))) return kIOReturnNoMemory;
        if (args->structureInputDescriptor->prepare(kIODirectionOut) != kIOReturnSuccess) {
            IOFree(inBuf, inLen);
            return kIOReturnVMError;
        }
        args->structureInputDescriptor->readBytes(0, inBuf, inLen);
        args->structureInputDescriptor->complete(kIODirectionOut);
        a.structureInput = inBuf; a.structureInputSize = inLen; a.structureInputDescriptor = 0;
    }
    if (args->structureOutputDescriptor) {
        outCap = (uint32_t)args->structureOutputDescriptor->getLength();
        if (outCap > (1U << 20) || !(outBuf = IOMalloc(outCap ? outCap : 1))) {
            if (inBuf) IOFree(inBuf, inLen);
            return kIOReturnNoMemory;
        }
        a.structureOutput = outBuf; a.structureOutputSize = outCap; a.structureOutputDescriptor = 0;
    }
    if (!a.structureInput || a.structureInputSize < 8) r = kIOReturnBadArgument;
    else r = exyValuesMethod(selector, &a);
    if (outBuf) {
        if (r == kIOReturnSuccess && a.structureOutputSize) {
            IOMemoryDescriptor *od = args->structureOutputDescriptor;
            if (od->prepare(kIODirectionIn) == kIOReturnSuccess) {
                od->writeBytes(0, outBuf, a.structureOutputSize);
                od->complete(kIODirectionIn);
            } else {
                r = kIOReturnVMError;
            }
        }
        args->structureOutputDescriptorSize = a.structureOutputSize;
        IOFree(outBuf, outCap ? outCap : 1);
    } else {
        args->structureOutputSize = a.structureOutputSize;
    }
    if (inBuf) IOFree(inBuf, inLen);
    return r;
}
#endif

IOReturn IOS7LabSurfaceClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *, OSObject *, void *)
{
    static unsigned int logs;
    if (!args) return kIOReturnBadArgument;
    if (n31_debug_enabled() && logs++ < 96)
        IOLog("IOS7LAB surface method=%u scalar-in=%u struct-in=%u scalar-out=%u struct-out=%u\n",
              selector, args->scalarInputCount, args->structureInputSize, args->scalarOutputCount, args->structureOutputSize);
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    if (selector >= 9 && selector <= 11 && ios7_compat_ios_ver() >= 10 && !args->scalarInputCount &&
        (args->structureInputDescriptor || args->structureOutputDescriptor))
        return exyValuesMethodDesc(selector, args);
#endif
    if (args->structureInputDescriptor || args->structureOutputDescriptor) return kIOReturnUnsupported;
    IOReturn result = kIOReturnUnsupported;
    IOLockLock(mappingLock);
    if (selector == 0) {
        result = createOffscreen(args);
#if defined(BOARD_CONFIG_S5L8740_N31)
    } else if (selector == 8 && args->scalarInputCount == 1 && args->scalarInput &&
               !args->structureInputSize && args->scalarOutputCount == 1 &&
               args->scalarOutput && !args->structureOutputSize) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferGetYCbCrMatrix (sel=8) */
        args->scalarOutput[0] = 0;
        result = kIOReturnSuccess;
#endif
    } else if (selector == 8) {
        result = createSimple(args);
#if defined(BOARD_CONFIG_S5L8740_N31)
    } else if (selector == 6 && !args->scalarInputCount && args->structureInput &&
               (args->structureInputSize == sizeof(IOS7LabSimpleSurfaceRequest) ||
                args->structureInputSize == 28U) && !args->scalarOutputCount &&
               args->structureOutput && args->structureOutputSize >= 0x3c8U) {
        /* iOS 10 IOSurfaceClientWrapClientImage / CreateFast (sel=6, 32B -> 0x3c8B) */
        result = createSimple(args);
    } else if (selector == 4 && args->scalarInputCount == 1 && args->scalarInput &&
               !args->structureInputSize && !args->scalarOutputCount &&
               args->structureOutput && args->structureOutputSize >= 0x3c8U) {
        /* iOS 10 IOSurfaceClientLookup (sel=4, scalar id -> 0x3c8B) */
        uint32_t id = (uint32_t)args->scalarInput[0];
        result = (id == primarySurfaceID) ? describe(args) : describeOffscreen(id, args, true);
    } else if (selector == 4 && args->scalarInputCount == 1 && args->scalarInput &&
               !args->structureInputSize && !args->scalarOutputCount && !args->structureOutputSize) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferLookup (sel=4): validate ID & retain ref */
        if (gN31DetectedIOSMajor > 2U) {
            gN31DetectedIOSMajor = 2U;
            IOLog("N31: auto-detected iPhone OS 2.x ABI (IOCoreSurfaceRoot sel=4 Lookup)\n");
        }
        uint32_t id = (uint32_t)args->scalarInput[0];
        if (id == primarySurfaceID) {
            result = ios7lab_primary_ready() ? kIOReturnSuccess : kIOReturnNotFound;
        } else {
            bool alreadyMapped = false;
            int freeSlot = -1;
            for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
                if (offscreenMaps[i].id == id) { alreadyMapped = true; break; }
                if (freeSlot < 0 && !offscreenMaps[i].id) freeSlot = (int)i;
            }
            bool found = false;
            IOLockLock(primaryLock);
            for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
                if (offscreenSurfaces[i].id == id) {
                    if (!alreadyMapped && freeSlot >= 0) {
                        ++offscreenSurfaces[i].references;
                    }
                    found = true;
                    break;
                }
            }
            IOLockUnlock(primaryLock);
            if (found && !alreadyMapped && freeSlot >= 0) {
                offscreenMaps[freeSlot].id = id;
            }
            result = found ? kIOReturnSuccess : kIOReturnNotFound;
        }
    } else if (selector == 2 && !args->scalarInputCount && args->structureInput &&
               args->structureInputSize == 8U && !args->scalarOutputCount &&
               args->structureOutput && args->structureOutputSize >= 424U) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferLock (sel=2, 8B {id, flags} -> 424B) */
        uint32_t req2[2];
        memcpy(req2, args->structureInput, sizeof(req2));
        __sync_synchronize();
        result = (req2[0] == primarySurfaceID) ? describe(args) :
            describeOffscreen(req2[0], args, false);
    } else if (selector == 3 && args->scalarInputCount == 2 && args->scalarInput &&
               !args->structureInputSize && !args->scalarOutputCount && !args->structureOutputSize) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferUnlock (sel=3, scalar {id, flags}) */
        uint32_t id = (uint32_t)args->scalarInput[0];
        uint32_t flags = (uint32_t)args->scalarInput[1];
        __sync_synchronize();
        bool shouldPresent = false;
        if (!(flags & 1U)) {
            IOLockLock(primaryLock);
            if (activeScanoutSurfaceID != 0 && id == activeScanoutSurfaceID) {
                uint64_t now = mach_absolute_time();
                if (now - gN31LastSwapEndNs > 120000000ULL) shouldPresent = true;
            }
            IOLockUnlock(primaryLock);
        }
        if (shouldPresent) {
            IOLockUnlock(mappingLock);
            (void)ios7lab_present_owned_scanout(id);
            IOLockLock(mappingLock);
        }
        result = kIOReturnSuccess;
    } else if (selector == 5 && args->scalarInputCount == 2 && !args->structureInputSize &&
               !args->scalarOutputCount && !args->structureOutputSize) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferSetYCbCrMatrix (sel=5) */
        result = kIOReturnSuccess;
    } else if (selector == 6 && !args->scalarInputCount && args->structureInput &&
               args->structureInputSize == 24U && !args->scalarOutputCount &&
               args->structureOutput && args->structureOutputSize == 4U) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferWrapClientImage (sel=6, 24B -> 4B id):
         * [width, height, pixelFormat, bytesPerRow, allocSize, address32] */
        const uint32_t *w = (const uint32_t *)args->structureInput;
        IOS7LabSimpleSurfaceRequest input, geometry;
        bzero(&input, sizeof(input));
        input.width = w[0];
        input.height = w[1];
        input.pixelFormat = w[2];
        input.bytesPerElement = ios7lab_infer_bpe(w[2]);
        if (w[0] > 0 && w[3] > 0 && w[3] < w[0] * input.bytesPerElement) {
            uint32_t q = w[3] / w[0];
            if (q == 1U || q == 2U) input.bytesPerElement = q;
        }
        input.bytesPerRow = w[3];
        input.allocationSize = w[4] ? w[4] : (w[3] * w[1]);
        input.memoryAddressLow = w[5];
        static unsigned wrap2Logs;
        if (wrap2Logs++ < 8)
            IOLog("IOS7LAB v2 WrapClientImage %ux%u fmt=%08x row=%u alloc=%u addr=%08x\n",
                  w[0], w[1], w[2], w[3], w[4], w[5]);
        if (ios7lab_surface_geometry(&input, &geometry))
            result = createSurface(&geometry, args);
    } else if (selector == 7 && !args->scalarInputCount && args->structureInput &&
               args->structureInputSize == 8U && !args->scalarOutputCount &&
               args->structureOutput && args->structureOutputSize == 4U) {
        /* iPhone OS 2.2.1 CoreSurfaceBufferWrapClientMemory (sel=7, 8B {addr, size} -> 4B id) */
        const uint32_t *w = (const uint32_t *)args->structureInput;
        IOS7LabSimpleSurfaceRequest input, geometry;
        bzero(&input, sizeof(input));
        input.memoryAddressLow = w[0];
        input.width = w[1];
        input.height = 1;
        input.bytesPerRow = w[1];
        input.pixelFormat = 0x41382020U;
        input.bytesPerElement = 1;
        input.allocationSize = w[1];
        if (ios7lab_surface_geometry(&input, &geometry))
            result = createSurface(&geometry, args);
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    } else if (selector >= 9 && selector <= 11 && ios7_compat_ios_ver() >= 10 &&
               !args->scalarInputCount && args->structureInput && args->structureInputSize >= 8) {
        result = exyValuesMethod(selector, args);
#endif
    } else if ((selector == 9 || selector == 11) && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize >= 4 &&
               !args->scalarOutputCount && !args->structureOutputSize) {
        /* iPhone OS 2.2.1 SetProperty (9) / RemoveProperty (11) */
        result = kIOReturnSuccess;
    } else if (selector == 10 && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize >= 4 &&
               !args->scalarOutputCount) {
        /* iPhone OS 2.2.1 CopyProperty (10) */
        args->structureOutputSize = 0;
        result = kIOReturnSuccess;
#endif
    } else if ((selector == 16 || selector == 13) && !args->scalarInputCount && !args->structureInputSize &&
               !args->scalarOutputCount && args->structureOutput &&
               args->structureOutputSize >= sizeof(IOS7LabSurfaceCapabilities)) {
        IOS7LabSurfaceCapabilities capabilities = ios7lab_surface_capabilities();
        memcpy(args->structureOutput, &capabilities, sizeof(capabilities));
        args->structureOutputSize = sizeof(capabilities);
        result = kIOReturnSuccess;
        static unsigned int capabilityLogs;
        if (capabilityLogs++ < 4)
            IOLog("IOS7LAB native surface capabilities row-align=%u offset-align=%u max-row=%u max-width=%u max-height=%u\n",
                capabilities.rowAlignmentMask + 1, capabilities.offsetAlignmentMask + 1,
                capabilities.maximumRowBytes, capabilities.maximumWidth, capabilities.maximumHeight);
#if defined(BOARD_CONFIG_S5L8740_N31)
    } else if ((selector == 9 || selector == 11) && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize >= 4 &&
               !args->scalarOutputCount && args->structureOutputSize <= 4U) {
        /* iOS 10 set-value (9) / remove-value (11), optional 4B seed out */
        if (args->structureOutput && args->structureOutputSize == 4U) {
            *(uint32_t *)args->structureOutput = 1U;
        }
        result = kIOReturnSuccess;
    } else if ((selector == 11 || selector == 13) && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize >= 4 &&
               !args->scalarOutputCount && !args->structureOutputSize) {
        /* Selectors 11 / 13: IOSurface metadata property store/remove */
        result = kIOReturnSuccess;
    } else if (selector == 12 && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize >= 4 &&
               !args->scalarOutputCount) {
        /* Selector 12: IOSurface metadata lookup (0-byte reply signals absent key). */
        args->structureOutputSize = 0;
        result = kIOReturnSuccess;
    } else if ((selector == 14 || selector == 15 || selector == 17 || selector == 18) &&
               args->scalarInputCount == 1 && args->scalarInput && !args->structureInputSize &&
               !args->scalarOutputCount && !args->structureOutputSize) {
        /* Selectors 14/15 (iOS 10) and 17/18 (iOS 3-9): IOSurface use-count retain/release */
        result = kIOReturnSuccess;
#endif
    } else if ((selector == 25 || selector == 22) && args->scalarInputCount == 1 && args->scalarInput &&
               !args->structureInputSize && args->scalarOutputCount == 1 &&
               args->scalarOutput && !args->structureOutputSize) {
        /* Native IOSurfaceClientIsTiled (25 on iOS 3-9, 22 on iOS 10); every mapped CPU surface is linear. */
        uint64_t id = args->scalarInput[0];
        bool owned = id == primarySurfaceID && pixelsMap;
        for (unsigned i = 0; !owned && i < IOS7LAB_MAX_OFFSCREEN; ++i)
            owned = offscreenMaps[i].id == id && offscreenMaps[i].pixels;
        result = owned ? kIOReturnSuccess : kIOReturnNotFound;
        if (owned) args->scalarOutput[0] = 0;
    } else if ((selector == 6 || selector == 1) && args->scalarInputCount == 1 &&
               args->scalarInput && !args->structureInputSize) {
        uint32_t id = (uint32_t)args->scalarInput[0];
        if (selector == 6) {
            result = id == primarySurfaceID ? describe(args) : describeOffscreen(id, args, true);
        } else if (!args->scalarOutputCount && !args->structureOutputSize) {
            if (id == primarySurfaceID) { releaseMaps(); result = kIOReturnSuccess; }
            else {
                result = kIOReturnNotFound;
                for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
                    if (offscreenMaps[i].id != id) continue;
                    releaseOffscreen(i);
                    result = kIOReturnSuccess;
                    break;
                }
            }
        }
    } else if ((selector == 2 || selector == 3) && !args->scalarInputCount &&
               args->structureInput && args->structureInputSize == 12 && !args->scalarOutputCount) {
        uint32_t request[3];
        memcpy(request, args->structureInput, sizeof(request));
        if (request[1] & ~3U) result = kIOReturnUnsupported;
        else if (selector == 2) {
#if defined(BOARD_CONFIG_S5L8740_N31)
            /* Ensure GPU DMA into this IOSurface has completed and invalidate stale
             * Cortex-A5 L1 D-cache lines before CPU readback (screenshots, snapshots). */
            if ((request[1] & 1U) || (activeScanoutSurfaceID != 0 && request[0] == activeScanoutSurfaceID)) {
                n31_mbx_flush_inflight();
                n31_mbx_dcache_clean_inv_all();
            }
#endif
            __sync_synchronize();
            result = request[0] == primarySurfaceID ? describe(args) :
                describeOffscreen(request[0], args, false);
        } else if (args->structureOutput && args->structureOutputSize >= 4) {
            __sync_synchronize();
            IOLockLock(primaryLock);
            void *controlBytes = 0;
            if (request[0] == primarySurfaceID && primaryControl)
                controlBytes = primaryControl->getBytesNoCopy();
            else for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i)
                if (offscreenSurfaces[i].id == request[0] && offscreenSurfaces[i].kernelControl) {
                    controlBytes = (void *)offscreenSurfaces[i].kernelControl->getAddress();
                    break;
                }
            bool shouldPresent = false;
            if (controlBytes) {
                uint32_t *state = (uint32_t *)controlBytes;
                if (!(request[1] & 1U)) {
                    ++state[2];
                    state[1] = state[2];
#if defined(BOARD_CONFIG_S5L8740_N31)
                    /* Only present on IOSurfaceUnlock when SwapEnd has been idle >120 ms,
                     * avoiding triple-present overhead on every animation frame. */
                    if (activeScanoutSurfaceID != 0 && request[0] == activeScanoutSurfaceID) {
                        uint64_t now = mach_absolute_time();
                        if (now - gN31LastSwapEndNs > 120000000ULL)
                            shouldPresent = true;
                    }
#endif
                }
                memcpy(args->structureOutput, &state[2], 4);
                args->structureOutputSize = 4;
                result = kIOReturnSuccess;
            } else result = kIOReturnNotFound;
            IOLockUnlock(primaryLock);
#if defined(BOARD_CONFIG_S5L8740_N31)
            if (shouldPresent)
                (void)ios7lab_present_owned_scanout(request[0]);
#endif
        }
    }
    IOLockUnlock(mappingLock);
    /* Report actual unsupported native calls even after routine traffic has
     * exhausted its log budget. These are ordinary driver errors, bounded. */
    static unsigned int failures[32];
    if (result != kIOReturnSuccess && selector < 32 && failures[selector]++ < 4)
        IOLog("IOS7LAB surface failure selector=%u result=%x scalar-in=%u struct-in=%u scalar-out=%u struct-out=%u\n",
            selector, result, args->scalarInputCount, args->structureInputSize,
            args->scalarOutputCount, args->structureOutputSize);
    return result;
}

bool IOS7LabSurfaceSendRight::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties)
{
    boundSurfaceID = 0;
    holdsSurfaceRef = false;
    if (!task || !type || !IOUserClient::initWithTask(task, security, type, properties))
        return false;
    if (!primaryLock) return false;

    bool found = false;
    bool offscreenRef = false;
    if (type == primarySurfaceID) {
        found = ios7lab_primary_ready();
    } else {
        IOLockLock(primaryLock);
        for (unsigned i = 0; i < IOS7LAB_MAX_OFFSCREEN; ++i) {
            if (offscreenSurfaces[i].id == type) {
                ++offscreenSurfaces[i].references;
                found = true;
                offscreenRef = true;
                break;
            }
        }
        IOLockUnlock(primaryLock);
    }
    if (!found) return false;
    boundSurfaceID = type;
    holdsSurfaceRef = offscreenRef;
    return true;
}

void IOS7LabSurfaceSendRight::releaseSurfaceRef(void)
{
    uint32_t idToDrop = 0;
    if (primaryLock) {
        IOLockLock(primaryLock);
        if (holdsSurfaceRef) {
            holdsSurfaceRef = false;
            idToDrop = boundSurfaceID;
        }
        IOLockUnlock(primaryLock);
    }
    if (idToDrop) ios7lab_drop_offscreen_ref(idToDrop);
}

void IOS7LabSurfaceSendRight::free(void)
{
    releaseSurfaceRef();
    IOUserClient::free();
}

IOReturn IOS7LabSurfaceSendRight::clientClose(void)
{
    releaseSurfaceRef();
    terminate();
    return kIOReturnSuccess;
}

IOReturn IOS7LabSurfaceSendRight::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *, OSObject *, void *)
{
    if (!args) return kIOReturnBadArgument;
    if (selector != 0 || args->scalarInputCount || args->structureInputSize ||
        args->scalarOutputCount || !args->structureOutput ||
        args->structureInputDescriptor || args->structureOutputDescriptor)
        return kIOReturnUnsupported;
    if (!boundSurfaceID) return kIOReturnNotFound;

    IOS7LabSurfaceClient *dst = ios7lab_retain_surface_client_for_task(current_task());
    if (!dst) {
        static unsigned int noClientLogs;
        if (noClientLogs++ < 8)
            IOLog("IOS7LAB sendRight lookup id=%u failed: caller task has no surface client\n", boundSurfaceID);
        return kIOReturnNotOpen;
    }
    IOReturn result = dst->lookupFromSendRight(boundSurfaceID, args);
    dst->release();

    static unsigned int lookupLogs;
    if (lookupLogs++ < 16 || result != kIOReturnSuccess)
        IOLog("IOS7LAB sendRight lookup id=%u -> r=%x out=%u\n",
              boundSurfaceID, result, (unsigned)args->structureOutputSize);
    return result;
}

IOReturn IOSurfaceRoot::newUserClient(task_t task, void *security, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
    static unsigned int openLogs;
    if (openLogs++ < 32 || n31_debug_enabled())
        IOLog("IOS7LAB surface open type=%u\n", (unsigned int)type);
    if (!handler) return kIOReturnBadArgument;
    *handler = 0;
    if (type != 0) {
        /* IOSurfaceCreateMachPort(surface): type == surfaceID */
        IOS7LabSurfaceSendRight *sr = new IOS7LabSurfaceSendRight;
        if (!sr) return kIOReturnNoMemory;
        if (!sr->initWithTask(task, security, type, properties)) { sr->release(); return kIOReturnNotFound; }
        if (!sr->attach(this)) { sr->release(); return kIOReturnError; }
        if (!sr->start(this)) { sr->detach(this); sr->release(); return kIOReturnError; }
        *handler = sr;
        return kIOReturnSuccess;
    }
    IOS7LabSurfaceClient *client = new IOS7LabSurfaceClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type, properties)) { client->release(); return kIOReturnNoMemory; }
    if (!client->attach(this)) { client->release(); return kIOReturnError; }
    if (!client->start(this)) { client->detach(this); client->release(); return kIOReturnError; }
    *handler = client;
    return kIOReturnSuccess;
}

class IOS7LabFramebufferClient : public IOUserClient {
    OSDeclareDefaultStructors(IOS7LabFramebufferClient);
    IOLock *transactionLock;
    uint32_t nextTransaction;
    uint32_t activeTransaction;
    /* Private diagnostic state only: no exported/wire/vtable ABI change. */
    struct SwapMetadataState {
        uint64_t sampleInterval, lastSample, lastCompleted;
        uint32_t preCount, postCount;
        bool physicalSeen;
    } swapMetadata;
    struct WaitMetadataState {
        uint64_t lastSample;
        uint32_t preCount, postCount;
    } waitMetadata;
    void noteWaitMetadata(uint32_t reason, uint32_t known,
        uint64_t transaction, uint64_t options, uint64_t timeout,
        uint32_t observedTransaction, uint32_t observedSurface, bool observedComplete,
        uint64_t begin, uint64_t backendBegin, uint64_t end, IOReturn result);
    void noteSwapMetadata(uint32_t reason, uint32_t known, uint32_t mismatch, const uint32_t *words,
        const IOExternalMethodArguments *args, uint64_t begin, uint64_t backendBegin,
        uint64_t end, IOReturn result);
    struct ScanoutCompletion {
        uint32_t transaction, surface;
        bool completed;
    } completions[32];
#if defined(BOARD_CONFIG_S5L8740_N31)
    uint32_t onscreenTx;
    uint32_t lastPresentedTx;
    uint32_t latestQueuedTx;
    uint32_t presentCond;
    UInt32   clientType;
    bool     isCompositor;
#endif
    IOWorkLoop *vsyncWorkLoop;
    IOTimerEventSource *vsyncTimer;
    mach_port_t vsyncPort;
    io_user_reference_t vsyncCallback;
    io_user_reference_t vsyncRefcon;
    bool vsyncEnabled;
    bool vsyncRequested,vsyncClosed;
    uint64_t vsyncCount;
    uint64_t vsyncGeneration;
    uint64_t vsyncNextDeadline;
    uint64_t vsyncLastReportedTs;
    uint32_t graphicsClient,graphicsOwnerPID;
    LeoGraphicsEvent graphicsEvent(uint32_t kind,uint32_t selector,IOReturn result,
        const LeoGraphicsCall &note);
    void noteGraphics(uint32_t kind,uint32_t selector,IOReturn result,
        const LeoGraphicsCall &note,bool published=true);
    IOReturn applyVsyncTimer(bool enabled,uint64_t generation);
    static IOReturn vsyncWorkAction(OSObject *,void *,void *,void *,void *);
    IOReturn registerNotificationPortGated(mach_port_t,UInt32,io_user_reference_t);
    IOReturn setVsyncCallbackGated(io_user_reference_t,io_user_reference_t);
    void emitVsyncGated(IOTimerEventSource *);
    void stopVsyncGated(void);
    IOReturn performExternalMethod(uint32_t selector,IOExternalMethodArguments *args,
        LeoGraphicsCall *note);
    static void vsyncTimerFired(OSObject *owner, IOTimerEventSource *sender);
    void emitVsync(IOTimerEventSource *sender);
    void stopVsync(void);
public:
#if defined(BOARD_CONFIG_S5L8740_N31)
    void completeAsyncPresent(uint32_t tx, uint32_t surf);
#endif
    virtual IOService *getService(void) { return getProvider(); }
    virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties);
    virtual void free(void);
    virtual IOReturn clientClose(void);
    virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type,
        io_user_reference_t refCon);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
        IOExternalMethodDispatch *dispatch = 0, OSObject *target = 0, void *reference = 0);
};

class IOMobileFramebuffer : public IOService {
    OSDeclareDefaultStructors(IOMobileFramebuffer);
public:
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
        OSDictionary *properties, IOUserClient **handler);
};

/* Original CreateDisplayList uses IOServiceMatching("AppleCLCD") first.
 * iOS 4.2.1 (iPod2,1) display service lookup matches "AppleM2CLCD". */
class AppleCLCD : public IOMobileFramebuffer {
    OSDeclareDefaultStructors(AppleCLCD);
};
class AppleM2CLCD : public AppleCLCD {
    OSDeclareDefaultStructors(AppleM2CLCD);
};
/* iPhone OS 1.x (S5L8900 / iPod1,1) LayerKit matches "AppleH1CLCD". */
class AppleH1CLCD : public AppleCLCD {
    OSDeclareDefaultStructors(AppleH1CLCD);
};

OSDefineMetaClassAndStructors(IOS7LabFramebufferClient, IOUserClient);
OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);
OSDefineMetaClassAndStructors(AppleCLCD, IOMobileFramebuffer);
OSDefineMetaClassAndStructors(AppleM2CLCD, AppleCLCD);
OSDefineMetaClassAndStructors(AppleH1CLCD, AppleCLCD);

#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" void proc_selfname(char *buf, int size);
#endif

bool IOS7LabFramebufferClient::initWithTask(task_t task, void *security,
    UInt32 type, OSDictionary *properties)
{
    transactionLock = 0;
    nextTransaction = activeTransaction = 0;
    bzero(&swapMetadata, sizeof(swapMetadata));
    bzero(&waitMetadata, sizeof(waitMetadata));
    AbsoluteTime metadataInterval;
    clock_interval_to_absolutetime_interval(5, NSEC_PER_SEC, &metadataInterval);
    swapMetadata.sampleInterval = __OSAbsoluteTime(metadataInterval);
    bzero(completions, sizeof(completions));
#if defined(BOARD_CONFIG_S5L8740_N31)
    onscreenTx = lastPresentedTx = latestQueuedTx = presentCond = 0;
    clientType = type;
    if (ios7_compat_ios_ver() >= 6) {
        char pname[32];
        pname[0] = '\0';
        proc_selfname(pname, sizeof(pname));
        isCompositor = (strncmp(pname, "backboardd", 10) == 0);
    } else {
        isCompositor = (type == 0U);
    }
#endif
    vsyncWorkLoop = 0;
    vsyncTimer = 0;
    vsyncPort = MACH_PORT_NULL;
    vsyncCallback = vsyncRefcon = 0;
    vsyncEnabled = false;
    vsyncRequested=vsyncClosed=false;
    vsyncCount = 0;
    vsyncGeneration=1;vsyncNextDeadline=0;vsyncLastReportedTs=0;graphicsClient=graphicsOwnerPID=0;
    if (!IOUserClient::initWithTask(task, security, type, properties))
        return false;
    transactionLock = IOLockAlloc();
    vsyncWorkLoop = IOWorkLoop::workLoop();
    vsyncTimer = IOTimerEventSource::timerEventSource(this,
        &IOS7LabFramebufferClient::vsyncTimerFired);
    if (!transactionLock || !vsyncWorkLoop || !vsyncTimer ||
        vsyncWorkLoop->addEventSource(vsyncTimer) != kIOReturnSuccess)
        return false;
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (vsyncWorkLoop->getThread()) {
        /* Genuine RT Time-Constraint policy (tight 1.0ms constraint) so 60 Hz VSync
         * fires with <30us jitter even while SpringBoard RenderServer is active. */
        AbsoluteTime p_abs, c_abs, x_abs;
        nanoseconds_to_absolutetime((uint64_t)exy_vsync_us() * 1000ULL, &p_abs);
        nanoseconds_to_absolutetime(250000ULL, &c_abs);
        nanoseconds_to_absolutetime(500000ULL, &x_abs);
        uint64_t p64 = 0, c64 = 0, x64 = 0;
        memcpy(&p64, &p_abs, sizeof(p64));
        memcpy(&c64, &c_abs, sizeof(c64));
        memcpy(&x64, &x_abs, sizeof(x64));
        thread_time_constraint_policy_data_t vrt = {
            (uint32_t)p64, (uint32_t)c64, (uint32_t)x64, TRUE
        };
        (void)thread_policy_set(vsyncWorkLoop->getThread(), THREAD_TIME_CONSTRAINT_POLICY,
                                (thread_policy_t)&vrt, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
    }
#endif
    graphicsClient=(uint32_t)OSIncrementAtomic((volatile SInt32 *)&leo_graphics_client_ids)+1U;
    void *process=task?get_bsdtask_info(task):0;
    int pid=process?proc_pid((struct proc *)process):0;
    graphicsOwnerPID=pid>0?(uint32_t)pid:0;
    leo_graphics_open(graphicsClient,graphicsOwnerPID);
    return true;
}

/* Caller holds transactionLock. Flat values only; no port or user dereference. */
LeoGraphicsEvent IOS7LabFramebufferClient::graphicsEvent(uint32_t kind,
    uint32_t selector,IOReturn result,const LeoGraphicsCall &note)
{
    LeoGraphicsEvent event;bzero(&event,sizeof(event));
    event.kind=kind;event.client=graphicsClient;event.owner_pid=graphicsOwnerPID;
    event.selector=selector;event.result=(uint32_t)result;event.reason=note.reason;
    event.transaction_lo=(uint32_t)note.transaction;event.transaction_hi=(uint32_t)(note.transaction>>32);
    event.surface=note.surface;event.mismatch=note.mismatch;
    event.generation_lo=(uint32_t)vsyncGeneration;event.generation_hi=(uint32_t)(vsyncGeneration>>32);
    event.requested=vsyncRequested;event.enabled=vsyncEnabled;event.closed=vsyncClosed;
    event.port_present=IPC_PORT_VALID(vsyncPort);event.callback_present=vsyncCallback!=0;
    event.send_count_lo=(uint32_t)vsyncCount;event.send_count_hi=(uint32_t)(vsyncCount>>32);
    return event;
}
void IOS7LabFramebufferClient::noteGraphics(uint32_t kind,uint32_t selector,
    IOReturn result,const LeoGraphicsCall &note,bool published)
{
    IOLockLock(transactionLock);LeoGraphicsEvent event=graphicsEvent(kind,selector,result,note);
    IOLockUnlock(transactionLock);leo_graphics_note(event,note.backend,published);
}
/* Workloop gate serializes config writers with timer callbacks. Timer APIs
 * never execute while transactionLock is held (the callback needs that lock). */
#if defined(BOARD_CONFIG_S5L8740_N31)
static volatile uint64_t gN31VsyncEpoch = 0;
extern "C" int n31_display_is_on(void);
#endif

IOReturn IOS7LabFramebufferClient::applyVsyncTimer(bool enabled,uint64_t generation)
{
    IOReturn result=kIOReturnSuccess;
    if(enabled){
        AbsoluteTime intervalTime;
        clock_interval_to_absolutetime_interval(exy_vsync_us(), NSEC_PER_USEC, &intervalTime);
        uint64_t interval = __OSAbsoluteTime(intervalTime);
        uint64_t now = mach_absolute_time();
#if defined(BOARD_CONFIG_S5L8740_N31)
        if (!n31_display_is_on()) {
            /* Keep a slow 4 Hz VSync tick while display is off so in-flight backboardd/CA
             * commits finish and disable VSync cleanly instead of deadlocking SpringBoard. */
            AbsoluteTime sleepDelay;
            clock_interval_to_absolutetime_interval(250000, NSEC_PER_USEC, &sleepDelay);
            vsyncNextDeadline = now + __OSAbsoluteTime(sleepDelay);
        } else {
        /* Global phase-locked 60.000 Hz VSync grid shared by ALL clients:
         * - Apps (GSHeartbeat / CADisplayLink / UIScrollView): fires at phase +0.0 ms
         * - Compositor (backboardd on iOS 6+, SpringBoard type=0 on iOS <=5): phase +3.7 ms
         * Gives apps ~3.7ms for cell layout/commit + ~13.0ms for RenderServer+MBX ISP
         * on the SAME 16.67ms frame (eliminating 1-frame pipeline latency while keeping
         * 8-10ms GPU ISP scenes safely inside the 16.67ms 60 FPS deadline)! */
        uint64_t epoch = gN31VsyncEpoch;
        if (!epoch) {
            gN31VsyncEpoch = now;
            epoch = now;
        }
        uint64_t phaseOffset = isCompositor ? ((interval * 22ULL) / 100ULL) : 0ULL;
        uint64_t origin = epoch + phaseOffset;
        uint64_t target;
        if (now < origin) {
            target = origin;
        } else {
            uint64_t k = ((now - origin) / interval) + 1ULL;
            target = origin + k * interval;
        }
        if (vsyncNextDeadline && target <= vsyncNextDeadline)
            target = vsyncNextDeadline + interval;
        /* Only push to next slot if <0.5 ms away (never skip a whole 16.67 ms frame!) */
        if (target - now < (interval >> 5))
            target += interval;
        vsyncNextDeadline = target;
        }
#else
        if (vsyncNextDeadline == 0 || vsyncNextDeadline + interval <= now) {
            vsyncNextDeadline = now + interval;
        } else {
            vsyncNextDeadline += interval;
            if (vsyncNextDeadline <= now)
                vsyncNextDeadline = now + (interval >> 1);
        }
#endif
        AbsoluteTime wakeAbs;
        memcpy(&wakeAbs, &vsyncNextDeadline, sizeof(wakeAbs));
        result = vsyncTimer->wakeAtTime(wakeAbs);
    } else {
        vsyncNextDeadline = 0;
        vsyncLastReportedTs = 0;
        vsyncTimer->cancelTimeout();
    }
    IOLockLock(transactionLock);
    bool current=vsyncGeneration==generation;
    if(current && result!=kIOReturnSuccess)vsyncEnabled=false;
    LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_TIMER,UINT32_MAX,false};
    LeoGraphicsEvent event=graphicsEvent(LEO_GRAPHICS_EVENT_TIMER_FAILURE,9,result,note);
    IOLockUnlock(transactionLock);
    if(current){
        if(leo_graphics_try()){leo_graphics_state.last_timer_status=(uint32_t)result;leo_graphics_unlock();}
        leo_graphics_note(event,false,result!=kIOReturnSuccess);
    }
    return result;
}

IOReturn IOS7LabFramebufferClient::vsyncWorkAction(OSObject *target,void *arg0,
    void *,void *,void *)
{
    if(!target || !arg0)return kIOReturnBadArgument;
    IOS7LabFramebufferClient *client=static_cast<IOS7LabFramebufferClient *>(target);
    LeoVsyncAction *action=static_cast<LeoVsyncAction *>(arg0);
    switch(action->operation){
        case LEO_VSYNC_PORT:return client->registerNotificationPortGated(action->port,action->type,action->refcon);
        case LEO_VSYNC_CALLBACK:return client->setVsyncCallbackGated(action->callback,action->refcon);
        case LEO_VSYNC_EMIT:client->emitVsyncGated(action->sender);return kIOReturnSuccess;
        case LEO_VSYNC_CLOSE:client->stopVsyncGated();return kIOReturnSuccess;
        default:return kIOReturnBadArgument;
    }
}

void IOS7LabFramebufferClient::stopVsync(void)
{
    if(!transactionLock)return;
    if(!vsyncWorkLoop){stopVsyncGated();return;} /* unpublished partial init */
    LeoVsyncAction action={LEO_VSYNC_CLOSE,MACH_PORT_NULL,0,0,0,0};
    (void)vsyncWorkLoop->runAction(&IOS7LabFramebufferClient::vsyncWorkAction,this,&action);
}

void IOS7LabFramebufferClient::stopVsyncGated(void)
{
    if (!transactionLock) return;
    IOLockLock(transactionLock);
    vsyncClosed=true;vsyncRequested=false;vsyncEnabled=false;
    if(!++vsyncGeneration)++vsyncGeneration;
    LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_CLOSED,UINT32_MAX,false};
    LeoGraphicsEvent event=graphicsEvent(LEO_GRAPHICS_EVENT_CLOSE,9,kIOReturnSuccess,note);
    IOLockUnlock(transactionLock);
    if(vsyncTimer)vsyncTimer->cancelTimeout();
    leo_graphics_note(event,false,true);
}

void IOS7LabFramebufferClient::vsyncTimerFired(OSObject *owner,
    IOTimerEventSource *sender)
{
    IOS7LabFramebufferClient *client = OSDynamicCast(IOS7LabFramebufferClient, owner);
    if (client) client->emitVsync(sender);
}

void IOS7LabFramebufferClient::emitVsync(IOTimerEventSource *sender)
{
    if(!sender || sender!=vsyncTimer || !vsyncWorkLoop || !transactionLock)return;
    LeoVsyncAction action={LEO_VSYNC_EMIT,MACH_PORT_NULL,0,0,0,sender};
    (void)vsyncWorkLoop->runAction(&IOS7LabFramebufferClient::vsyncWorkAction,this,&action);
}

void IOS7LabFramebufferClient::emitVsyncGated(IOTimerEventSource *sender)
{
    OSAsyncReference64 reference;
    uint64_t now = mach_absolute_time();
    AbsoluteTime intervalTime;
    clock_interval_to_absolutetime_interval(exy_vsync_us(), NSEC_PER_USEC, &intervalTime);
    uint64_t interval = __OSAbsoluteTime(intervalTime);
    /* Guarantee reported VSync timestamp advances by >= interval (60.000 Hz) even if
     * Timer B's 1 ms tick fires 1..999 us early; otherwise QuartzCore display server
     * compares target_time = (ts + interval) < next_update and drops every other frame to 30 FPS! */
    uint64_t ts = now;
    if (vsyncLastReportedTs && ts < vsyncLastReportedTs + interval) {
        ts = vsyncLastReportedTs + interval;
    }
    vsyncLastReportedTs = ts;
    io_user_reference_t values[6] = {
        (uint32_t)ts, (uint32_t)(ts >> 32),
        (uint32_t)ts, (uint32_t)(ts >> 32),
        (uint32_t)interval, (uint32_t)(interval >> 32)
    };
    /* Public runAction recursively serializes this action with workloop timers.
     * IOTimerEventSource also invokes timer actions under this same gate.
     * Driver transactionLock is never held across IPC or timer APIs. */
    IOLockLock(transactionLock);
    if(vsyncClosed || !vsyncRequested || !vsyncEnabled ||
       !IPC_PORT_VALID(vsyncPort) || !vsyncCallback){
        IOLockUnlock(transactionLock);return;
    }
    mach_port_t port=vsyncPort;
    io_user_reference_t callback=vsyncCallback,refcon=vsyncRefcon;
    uint64_t generation=vsyncGeneration;
    IOLockUnlock(transactionLock);
    /* A real additional naked SEND right, not merely an object reference.
     * The workloop gate keeps the stored right stable until this copy exists. */
    mach_port_t heldPort=ipc_port_copy_send(port);
    if(!IPC_PORT_VALID(heldPort)){
        IOLockLock(transactionLock);
        bool current=vsyncGeneration==generation;
        if(current)vsyncEnabled=false;
        LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_PORT_COPY,UINT32_MAX,false};
        LeoGraphicsEvent event=graphicsEvent(LEO_GRAPHICS_EVENT_COPY_SEND_FAILURE,9,kIOReturnNotReady,note);
        IOLockUnlock(transactionLock);if(current)vsyncTimer->cancelTimeout();
        leo_graphics_note(event,false,true);return;
    }
    bzero(reference,sizeof(reference));
    setAsyncReference64(reference,heldPort,callback,refcon);
    IOLockLock(transactionLock);uint64_t emittedCount=++vsyncCount;
    IOLockUnlock(transactionLock);
    retain();sender->retain();
    leo_graphics_send_attempt();
    IOReturn result=sendAsyncResult64(reference,kIOReturnSuccess,values,6);
    releaseNotificationPort(heldPort);
    leo_graphics_send_result((uint32_t)result);
    static unsigned int logs;
    if(logs++<6 || (n31_debug_enabled() && logs<24))
        IOLog("Leo software-pacing notification count=%llu result=%x now=%llu interval=%llu\n",
              (unsigned long long)emittedCount,result,(unsigned long long)now,
              (unsigned long long)interval);
    if(result!=kIOReturnSuccess){
        static volatile unsigned int failureRecords;
        unsigned int slot=failureRecords;
        if(slot<8 && __sync_bool_compare_and_swap(&failureRecords,slot,slot+1))
            IOLog("IOS7LAB vsync-send failure record=%u count=%llu result=%x now=%llu interval=%llu\n",
                  slot+1,(unsigned long long)emittedCount,result,
                  (unsigned long long)now,(unsigned long long)interval);
    }
    IOLockLock(transactionLock);
    bool current=vsyncGeneration==generation;
    bool rearm=current && !vsyncClosed && vsyncRequested && vsyncEnabled &&
               IPC_PORT_VALID(vsyncPort) && vsyncCallback && result==kIOReturnSuccess;
    if(current && result!=kIOReturnSuccess)vsyncEnabled=false;
    LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_NONE,UINT32_MAX,false};
    LeoGraphicsEvent event=graphicsEvent(current?LEO_GRAPHICS_EVENT_SEND_FAILURE:
        LEO_GRAPHICS_EVENT_STALE_SEND,9,result,note);
    IOLockUnlock(transactionLock);
    if(current)(void)applyVsyncTimer(rearm,generation);
    if(!current || result!=kIOReturnSuccess)leo_graphics_note(event,false,true);
    sender->release();release();
}

IOReturn IOS7LabFramebufferClient::registerNotificationPort(mach_port_t port,
    UInt32 type,io_user_reference_t refCon)
{
    leo_graphics_port_entry(graphicsClient,graphicsOwnerPID,type,IPC_PORT_VALID(port));
    if(!transactionLock || !vsyncWorkLoop || !vsyncTimer){
        leo_graphics_port_preflight(kIOReturnNotReady);return kIOReturnNotReady;
    }
    LeoVsyncAction action={LEO_VSYNC_PORT,port,type,refCon,0,0};
    IOReturn result=vsyncWorkLoop->runAction(&IOS7LabFramebufferClient::vsyncWorkAction,this,&action);
    leo_graphics_port_return(result);return result;
}

IOReturn IOS7LabFramebufferClient::registerNotificationPortGated(mach_port_t port,
    UInt32 type, io_user_reference_t refCon)
{
    leo_graphics_port_gate_entry();
    LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_NONE,UINT32_MAX,false};
    if(type!=0){
        note.reason=LEO_GRAPHICS_REASON_ARGUMENT;
        noteGraphics(LEO_GRAPHICS_EVENT_PORT,UINT32_MAX,kIOReturnUnsupported,note);
        return kIOReturnUnsupported;
    }
    IOLockLock(transactionLock);
    if(vsyncClosed){
        note.reason=LEO_GRAPHICS_REASON_CLOSED;
        LeoGraphicsEvent event=graphicsEvent(LEO_GRAPHICS_EVENT_PORT,UINT32_MAX,kIOReturnNotOpen,note);
        IOLockUnlock(transactionLock);
        leo_graphics_note(event,false,true);return kIOReturnNotOpen;
    }
    mach_port_t oldPort=vsyncPort;
    vsyncPort=port;
    if(!++vsyncGeneration)++vsyncGeneration;
    uint64_t generation=vsyncGeneration;
    vsyncEnabled=vsyncRequested && IPC_PORT_VALID(vsyncPort) && vsyncCallback;
    bool enabled=vsyncEnabled;
    IOLockUnlock(transactionLock);
    IOReturn timerResult=applyVsyncTimer(enabled,generation);
    if(timerResult!=kIOReturnSuccess)note.reason=LEO_GRAPHICS_REASON_TIMER;
    noteGraphics(LEO_GRAPHICS_EVENT_PORT,UINT32_MAX,kIOReturnSuccess,note);
    if(IPC_PORT_VALID(oldPort))releaseNotificationPort(oldPort);
    IOLog("IOS7LAB framebuffer notification-port type=0 port=%x refcon=%llx\n",
          port, refCon);
    return kIOReturnSuccess;
}

IOReturn IOS7LabFramebufferClient::setVsyncCallbackGated(io_user_reference_t callback,
    io_user_reference_t refcon)
{
    IOLockLock(transactionLock);
    if(vsyncClosed){IOLockUnlock(transactionLock);return kIOReturnNotOpen;}
    vsyncCallback=callback;vsyncRefcon=refcon;vsyncRequested=callback!=0;
    if(!++vsyncGeneration)++vsyncGeneration;
    uint64_t generation=vsyncGeneration;
    vsyncEnabled=vsyncRequested && IPC_PORT_VALID(vsyncPort);
    bool enable=vsyncEnabled;
    IOLockUnlock(transactionLock);
    IOReturn result=applyVsyncTimer(enable,generation);
    static unsigned int vsyncLogs;
    if (vsyncLogs++ < 24)
        IOLog("IOS7LAB framebuffer vsync %s callback=%llx refcon=%llx\n",
              enable && result==kIOReturnSuccess?"enabled":"disabled",callback,refcon);
    return result;
}

void IOS7LabFramebufferClient::free(void)
{
    stopVsync();
    if (vsyncWorkLoop && vsyncTimer) vsyncWorkLoop->removeEventSource(vsyncTimer);
    if (vsyncTimer) { vsyncTimer->release(); vsyncTimer = 0; }
    if (vsyncWorkLoop) { vsyncWorkLoop->release(); vsyncWorkLoop = 0; }
    if (vsyncPort) { releaseNotificationPort(vsyncPort); vsyncPort = MACH_PORT_NULL; }
    if (transactionLock) {
        IOLockFree(transactionLock);
        transactionLock = 0;
    }
    IOUserClient::free();
}

#if defined(BOARD_CONFIG_S5L8740_N31)
static IOLock *gPresentLock = 0;
static IOS7LabFramebufferClient *gPresentClient = 0;
static uint32_t gPresentTx = 0;
static uint32_t gPresentSurf = 0;
static bool gPresentPending = false;
static uint32_t gPresentWorkCond = 0;
static uint32_t gPresentFreeCond = 0;

void IOS7LabFramebufferClient::completeAsyncPresent(uint32_t tx, uint32_t surf)
{
    if (!transactionLock) return;
    IOLockLock(transactionLock);
    if (onscreenTx != 0 && onscreenTx != tx) {
        ScanoutCompletion *prev = &completions[onscreenTx % 32];
        if (prev->transaction == onscreenTx)
            prev->completed = true;
    }
    onscreenTx = tx;
    lastPresentedTx = tx;
    ScanoutCompletion *cur = &completions[tx % 32];
    if (cur->transaction == tx) {
        cur->surface = surf;
        if (ios7_compat_ios_ver() >= 8)
            cur->completed = true;
    }
    IOLockWakeup(transactionLock, &presentCond, false);
    IOLockUnlock(transactionLock);
}

static void n31_present_thread(void *param __unused, wait_result_t wr __unused)
{
    for (;;) {
        IOLockLock(gPresentLock);
        while (!gPresentPending)
            IOLockSleep(gPresentLock, &gPresentWorkCond, THREAD_UNINT);
        IOS7LabFramebufferClient *cli = gPresentClient;
        uint32_t tx = gPresentTx;
        uint32_t surf = gPresentSurf;
        gPresentClient = 0;
        gPresentPending = false;
        IOLockWakeup(gPresentLock, &gPresentFreeCond, true);
        IOLockUnlock(gPresentLock);

        /* Wait for in-flight async MBX ISP render to finish BEFORE MIPI-DSI reads surf!
         * With true double-buffering (id=1 <-> id=2), CPU + MBX overlap the OTHER buffer
         * while MIPI-DSI scans this completed buffer -> ZERO tearing/glitches + 60 FPS! */
        n31_mbx_flush_inflight();
        /* Sleep cleanly at 0% CPU while the previous MIPI-DSI command-mode frame scans out
         * (instead of spinning in n31_lcd_present_fmt and starving app launches on 1-core CPU!). */
        static uint32_t gDsiSleepCond = 0;
        uint32_t rem_us = n31_lcd_remaining_us();
        if (rem_us > 1200u) {
            AbsoluteTime dl;
            clock_interval_to_deadline(rem_us - 600u, kMicrosecondScale, &dl);
            IOLockLock(gPresentLock);
            IOLockSleepDeadline(gPresentLock, &gDsiSleepCond, dl, THREAD_UNINT);
            IOLockUnlock(gPresentLock);
        }
        IOReturn displayed = ios7lab_present_owned_scanout(surf);
        if (displayed != kIOReturnSuccess && surf != primarySurfaceID) {
            static unsigned int missLogs = 0;
            if (missLogs++ < 8)
                IOLog("N31 async-present surf=%u not found/sized (err=%x), fallback primary\n", surf, displayed);
            surf = primarySurfaceID;
            displayed = ios7lab_present_owned_scanout(surf);
        }
        if (displayed == kIOReturnSuccess)
            n31_display_set_power(1);
        if (cli) {
            cli->completeAsyncPresent(tx, surf);
            cli->release();
        }
    }
}
#endif

IOReturn IOS7LabFramebufferClient::clientClose(void)
{
    stopVsync();
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (transactionLock) {
        IOLockLock(transactionLock);
        IOLockWakeup(transactionLock, &presentCond, false);
        IOLockUnlock(transactionLock);
    }
#endif
    terminate();
    return kIOReturnSuccess;
}


void IOS7LabFramebufferClient::noteSwapMetadata(uint32_t reason, uint32_t known, uint32_t mismatch,
    const uint32_t *words, const IOExternalMethodArguments *args,
    uint64_t begin, uint64_t backendBegin, uint64_t end, IOReturn result)
{
    bool emit = false;
    uint32_t phase, sequence = 0;
    uint64_t previousCompletion;
    IOLockLock(transactionLock);
    previousCompletion = swapMetadata.lastCompleted;
    if (reason == IOS7LabSwapMetaCompleted && result == kIOReturnSuccess) {
        /* Called only AFTER real presentation and original ledger completion. */
        swapMetadata.physicalSeen = true;
        swapMetadata.lastCompleted = end;
    }
    phase = swapMetadata.physicalSeen ? 1U : 0U;
    if (!phase) {
        if (swapMetadata.preCount < 2) {
            sequence = ++swapMetadata.preCount;
            emit = true;
        }
    } else if (swapMetadata.postCount < 64 &&
               (swapMetadata.postCount < 4 ||
                (swapMetadata.sampleInterval && end >= swapMetadata.lastSample &&
                 end - swapMetadata.lastSample >= swapMetadata.sampleInterval))) {
        sequence = ++swapMetadata.postCount;
        swapMetadata.lastSample = end;
        emit = true;
    }
    IOLockUnlock(transactionLock);
    if (!emit) return;
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (!n31_debug_enabled()) return;
#endif
    /* Reached only after exact wire validation and local copy. Early args,
     * descriptor and wire-shape returns remain byte-exact and uninstrumented. */
    IOLog("IOS7LAB swapmeta phase=%u seq=%u reason=%u known=%x result=%x header=%u,%u,%u,%u payload=%u transaction=%u surface=%u masks=%x,%x source=%ux%u middle=%ux%u output=%ux%u mismatch=%u begin=%llu backend-begin=%llu end=%llu previous-complete=%llu\n",
        phase, sequence, reason, known, result, args->scalarInputCount, args->structureInputSize,
        args->scalarOutputCount, args->structureOutputSize, words ? 1U : 0U,
        words ? words[6] : 0U, words ? words[7] : 0U,
        words ? words[67] : 0U, words ? words[68] : 0U,
        words ? words[13] : 0U, words ? words[14] : 0U,
        words ? words[29] : 0U, words ? words[30] : 0U,
        words ? words[53] : 0U, words ? words[54] : 0U, mismatch,
        (unsigned long long)begin, (unsigned long long)backendBegin, (unsigned long long)end,
        (unsigned long long)previousCompletion);
}

void IOS7LabFramebufferClient::noteWaitMetadata(uint32_t reason, uint32_t known,
    uint64_t transaction, uint64_t options, uint64_t timeout,
    uint32_t observedTransaction, uint32_t observedSurface, bool observedComplete,
    uint64_t begin, uint64_t backendBegin, uint64_t end, IOReturn result)
{
    bool emit = false;
    uint32_t phase, sequence = 0;
    IOLockLock(transactionLock);
    phase = swapMetadata.physicalSeen ? 1U : 0U;
    if (!phase) {
        if (waitMetadata.preCount < 2) { sequence = ++waitMetadata.preCount; emit = true; }
    } else if (waitMetadata.postCount < 64 &&
               (waitMetadata.postCount < 4 ||
                (swapMetadata.sampleInterval && end >= waitMetadata.lastSample &&
                 end - waitMetadata.lastSample >= swapMetadata.sampleInterval))) {
        sequence = ++waitMetadata.postCount;
        waitMetadata.lastSample = end;
        emit = true;
    }
    IOLockUnlock(transactionLock);
    if (!emit) return;
#if defined(BOARD_CONFIG_S5L8740_N31)
    if (!n31_debug_enabled()) return;
#endif
    IOLog("IOS7LAB waitmeta phase=%u seq=%u reason=%u known=%x result=%x requested=%llu options=%llx timeout=%llu observed=%u surface=%u completed=%u begin=%llu backend-begin=%llu end=%llu\n",
        phase, sequence, reason, known, result,
        (unsigned long long)transaction, (unsigned long long)options, (unsigned long long)timeout,
        observedTransaction, observedSurface, observedComplete ? 1U : 0U,
        (unsigned long long)begin, (unsigned long long)backendBegin, (unsigned long long)end);
}

IOReturn IOS7LabFramebufferClient::externalMethod(uint32_t selector,
    IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *)
{
    bool watched=selector==4 || selector==5 || selector==6 || selector==9;
    bool prerequisite=selector==3 || selector==8 || selector==18;
    if(watched)leo_graphics_attempt(selector);
    if(prerequisite)leo_graphics_prereq_attempt(graphicsClient,graphicsOwnerPID,selector);
    LeoGraphicsCall note={0,0,LEO_GRAPHICS_REASON_ARGUMENT,UINT32_MAX,false};
    IOReturn result=performExternalMethod(selector,args,&note);
    if(prerequisite)leo_graphics_prereq_result(graphicsClient,graphicsOwnerPID,selector,result);
    if(watched)noteGraphics(LEO_GRAPHICS_EVENT_METHOD,selector,result,note);
    return result;
}

IOReturn IOS7LabFramebufferClient::performExternalMethod(uint32_t selector,
    IOExternalMethodArguments *args,LeoGraphicsCall *note)
{
    static unsigned int logs;
    if (!args)
        return kIOReturnBadArgument;
    if (n31_debug_enabled() && logs++ < 128)
        IOLog("IOS7LAB framebuffer method=%u scalar-in=%u struct-in=%u scalar-out=%u struct-out=%u\n",
              selector, args->scalarInputCount, args->structureInputSize,
              args->scalarOutputCount, args->structureOutputSize);
    if (args->structureInputDescriptor || args->structureOutputDescriptor) {
        note->reason=LEO_GRAPHICS_REASON_DESCRIPTOR;return kIOReturnUnsupported;
    }
    if (selector == 5) {
#if defined(BOARD_CONFIG_S5L8740_N31)
        /* iPhone OS 1.1.5 submits 0x80 (128) bytes;
         * iOS 2/3/4.2.1 (iPod2,1) SwapEnd submits 0x8c (140) bytes (2 layers);
         * iOS 4.3.5 (iPod3,1) SwapEnd submits 0xd8 (216) bytes (3 layers);
         * iOS 8.4.1 (iPod5,1) SwapEnd submits 0x14c (332) bytes (w[6]=tx, w[7]=layer0 surf);
         * iOS 9.3.5 (iPod5,1) SwapEnd submits 0x220 (544) bytes (w[6]=tx, w[7]=layer0 surf);
         * iOS 10.3.4 (iPhone5,2) SwapEnd submits 0x254 (596) bytes (w[6]=tx, w[7]=layer0 surf).
         * All 0x80/0x8c/0xd8 have w4[0]=tx, w4[1]=layer0 surf. */
        if (!args->scalarInputCount && args->structureInput &&
            (args->structureInputSize == 0x80U || args->structureInputSize == 0x8cU ||
             args->structureInputSize == 0xd8U || args->structureInputSize == 0x138U ||
             args->structureInputSize == 0x14cU || args->structureInputSize == 0x220U ||
             args->structureInputSize == 0x254U) &&
            !args->scalarOutputCount && !args->structureOutputSize) {
            uint32_t w4[152];
            static unsigned int cap4 = 0;
            size_t csz = args->structureInputSize < sizeof(w4) ? args->structureInputSize : sizeof(w4);
            memset(w4, 0, sizeof(w4));
            memcpy(w4, args->structureInput, csz);
            bool is_ios10_swap = (args->structureInputSize == 0x254U);
            bool is_ios8_swap = (args->structureInputSize == 0x138U ||
                                 args->structureInputSize == 0x14cU ||
                                 args->structureInputSize == 0x220U);
            uint32_t req_tx = is_ios10_swap ? w4[14] : (is_ios8_swap ? w4[6] : w4[0]);
            uint32_t surf = is_ios10_swap ? w4[15] : (is_ios8_swap ? w4[7] : w4[1]);
            if (is_ios10_swap && !surf) {
                if (w4[16]) surf = w4[16];
                else if (w4[17]) surf = w4[17];
            } else if (is_ios8_swap && !surf) {
                if (w4[10]) surf = w4[10];
                else if (w4[8]) surf = w4[8];
                else if (w4[9]) surf = w4[9];
            }
            if (n31_debug_enabled() && cap4++ < 8) {
                IOLog("N31 SwapEnd(0x%x) #%u tx=%u surf=%u l0=%u l1=%u l2=%u l3=%u\n",
                      (unsigned)args->structureInputSize, cap4, req_tx, surf,
                      is_ios10_swap ? w4[15] : (is_ios8_swap ? w4[7] : w4[1]),
                      is_ios10_swap ? w4[16] : (is_ios8_swap ? w4[8] : w4[19]),
                      is_ios10_swap ? w4[17] : (is_ios8_swap ? w4[9] : w4[37]),
                      is_ios10_swap ? w4[18] : (is_ios8_swap ? w4[10] : 0U));
            }
            uint32_t tx = 0;
            IOLockLock(transactionLock);
            tx = activeTransaction;
            activeTransaction = 0;
            IOLockUnlock(transactionLock);
            if (surf == 0) {
                /* Blank/null swap (screen turning off or layer teardown): drain prior queued swap */
                if (gPresentLock) {
                    IOLockLock(gPresentLock);
                    while (gPresentPending)
                        IOLockSleep(gPresentLock, &gPresentFreeCond, THREAD_UNINT);
                    IOLockUnlock(gPresentLock);
                }
                IOLockLock(transactionLock);
                if (onscreenTx != 0) {
                    ScanoutCompletion *prev = &completions[onscreenTx % 32];
                    if (prev->transaction == onscreenTx)
                        prev->completed = true;
                    onscreenTx = 0;
                }
                ScanoutCompletion *completion = &completions[tx % 32];
                completion->transaction = tx;
                completion->surface = 0;
                completion->completed = true;
                lastPresentedTx = tx;
                latestQueuedTx = tx;
                IOLockWakeup(transactionLock, &presentCond, false);
                IOLockUnlock(transactionLock);
                return kIOReturnSuccess;
            }
            gN31LastSwapEndNs = mach_absolute_time();
            if (gPresentLock) {
                /* Async RT presenter + true double-buffering (id=1 <-> id=2):
                 * record tx as in-flight (completed=false until the NEXT frame replaces it),
                 * enqueue to n31_present_thread, and return in <20 us! */
                IOLockLock(transactionLock);
                ScanoutCompletion *completion = &completions[tx % 32];
                completion->transaction = tx;
                completion->surface = surf;
                completion->completed = false;
                latestQueuedTx = tx;
                IOLockUnlock(transactionLock);

                IOLockLock(gPresentLock);
                while (gPresentPending)
                    IOLockSleep(gPresentLock, &gPresentFreeCond, THREAD_UNINT);
                retain();
                gPresentClient = this;
                gPresentTx = tx;
                gPresentSurf = surf;
                gPresentPending = true;
                IOLockWakeup(gPresentLock, &gPresentWorkCond, true);
                IOLockUnlock(gPresentLock);
                return kIOReturnSuccess;
            }
            /* Fallback synchronous path if presenter thread failed to start */
            n31_mbx_flush_inflight();
            IOReturn displayed = ios7lab_present_owned_scanout(surf);
            if (displayed != kIOReturnSuccess && surf != primarySurfaceID) {
                static unsigned int missLogs = 0;
                if (missLogs++ < 8)
                    IOLog("N31 iOS4 SwapEnd surf=%u not found/sized (err=%x), fallback primary\n", surf, displayed);
                surf = primarySurfaceID;
                displayed = ios7lab_present_owned_scanout(surf);
            }
            if (displayed == kIOReturnSuccess) {
                n31_display_set_power(1);
                IOLockLock(transactionLock);
                ScanoutCompletion *completion = &completions[tx % 32];
                completion->transaction = tx;
                completion->surface = surf;
                completion->completed = true;
                IOLockUnlock(transactionLock);
            }
            return displayed;
        }
#endif
        /* Original SwapEnd submits 0x138 bytes beginning at handle+0x10;
         * SwapBegin's ID at handle+0x28 therefore occupies offset0x18.
         * Accept only a full-size frame in a currently owned surface.
         */
        uint32_t words[0x138 / 4];
        static unsigned int captures;
        if (args->scalarInputCount || !args->structureInput ||
            args->structureInputSize != sizeof(words) ||
            args->scalarOutputCount || args->structureOutputSize) {
#if defined(BOARD_CONFIG_S5L8740_N31)
            static unsigned int badSwapLogs;
            if (badSwapLogs++ < 8) {
                IOLog("N31 SwapEnd bad size=%u sin=%u sout=%u stout=%u\n",
                      (unsigned)args->structureInputSize, (unsigned)args->scalarInputCount,
                      (unsigned)args->scalarOutputCount, (unsigned)args->structureOutputSize);
                if (args->structureInput && args->structureInputSize >= 64) {
                    const uint32_t *bw = (const uint32_t *)args->structureInput;
                    unsigned nw = args->structureInputSize / 4;
                    if (nw > 20) nw = 20;
                    IOLog("N31 SwapEnd words:");
                    for (unsigned bi = 0; bi < nw; bi++)
                        IOLog(" [%u]=%x", bi, bw[bi]);
                    IOLog("\n");
                }
            }
#endif
            return kIOReturnBadArgument;
        }
        memcpy(words, args->structureInput, sizeof(words));
        note->transaction=words[6];note->surface=words[7];
        uint64_t metadataBegin = mach_absolute_time();
        IOLockLock(transactionLock);
        bool valid = activeTransaction && words[6] == activeTransaction;
        if (valid) activeTransaction = 0;
        IOLockUnlock(transactionLock);
        static bool capturedOffscreen;
        bool captureOffscreen = words[7] > primarySurfaceID && !capturedOffscreen;
        if (captureOffscreen) capturedOffscreen = true;
        if (captures++ < 4 || captureOffscreen) {
            IOLog("IOS7LAB framebuffer swap-payload valid-transaction=%u words=", (unsigned)valid);
            for (unsigned i = 0; i < sizeof(words) / sizeof(words[0]); ++i)
                IOLog("%08x%s", words[i], i + 1 == sizeof(words) / sizeof(words[0]) ? "\n" : ",");
        }
        if (!valid) {
            note->reason=IOS7LabSwapMetaTransaction;
            noteSwapMetadata(IOS7LabSwapMetaTransaction, 0x3U, 0xffffffffU, words, args,
                metadataBegin, 0, mach_absolute_time(), kIOReturnBadArgument);
            return kIOReturnBadArgument;
        }
#if defined(BOARD_CONFIG_S5L8740_N31)
        if (n31_debug_enabled()) {
            static unsigned int n31SwapLogs;
            if (n31SwapLogs++ < 40) {
                uint32_t nz1 = 0, nz2 = 0;
                IOLockLock(primaryLock);
                if (primaryKernelPixels && primaryBytes >= 64) {
                    const uint32_t *p1 = (const uint32_t *)primaryKernelPixels->getAddress();
                    for (uint32_t k = 0; k < primaryBytes / 4; k += 16)
                        if (p1[k] != 0 && p1[k] != 0xff000000U) nz1++;
                }
                if (offscreenSurfaces[0].kernelPixels && offscreenSurfaces[0].allocationSize >= 64) {
                    const uint32_t *p2 = (const uint32_t *)offscreenSurfaces[0].kernelPixels->getAddress();
                    for (uint32_t k = 0; k < offscreenSurfaces[0].allocationSize / 4; k += 16)
                        if (p2[k] != 0 && p2[k] != 0xff000000U) nz2++;
                }
                IOLockUnlock(primaryLock);
                IOLog("N31 SWAP tx=%u surf=%u src=%ux%u mid=%ux%u dst=%ux%u m=%x,%x nz1=%u nz2=%u\n",
                      words[6], words[7], words[13], words[14], words[29], words[30],
                      words[53], words[54], words[67], words[68], nz1, nz2);
            }
        }
        if (words[7] == 0 && words[29] == leoWidth && words[30] == leoHeight) {
            IOLockLock(transactionLock);
            ScanoutCompletion *completion = &completions[words[6] % 32];
            completion->transaction = words[6];
            completion->surface = 0;
            completion->completed = true;
            IOLockUnlock(transactionLock);
            return kIOReturnSuccess;
        }
#endif
        uint32_t metadataReason = 0, metadataMismatch = 0xffffffffU;
        bool originalLayout = ios7lab_fullframe_scanout_layout(words, words[7],
            &metadataReason, &metadataMismatch);
        if (!originalLayout || !ios7lab_primary_ready()) {
            if (originalLayout) metadataReason = IOS7LabSwapMetaPrimaryReady;
            note->reason=metadataReason;note->mismatch=metadataMismatch;
            static unsigned int rejected;
            if (rejected++ < 12)
                IOLog("IOS7LAB framebuffer unsupported transaction=%u surface=%u masks=%x,%x source=%ux%u output=%ux%u\n",
                      words[6], words[7], words[67], words[68], words[13], words[14], words[53], words[54]);
            noteSwapMetadata(metadataReason, originalLayout ? 0xfU : 0x7U, metadataMismatch, words, args,
                metadataBegin, 0, mach_absolute_time(), kIOReturnUnsupported);
            return kIOReturnUnsupported;
        }
        uint64_t metadataBackendBegin = mach_absolute_time();
        note->backend=true;
        IOReturn displayed = ios7lab_present_owned_scanout(words[7]);
        uint64_t metadataEnd = mach_absolute_time();
        if (displayed != kIOReturnSuccess) {
            note->reason=IOS7LabSwapMetaBackend;
            noteSwapMetadata(IOS7LabSwapMetaBackend, 0x3fU, 0xffffffffU, words, args,
                metadataBegin, metadataBackendBegin, metadataEnd, displayed);
            return displayed;
        }
        IOLockLock(transactionLock);
        ScanoutCompletion *completion = &completions[words[6] % 32];
        completion->transaction = words[6];
        completion->surface = words[7];
        completion->completed = true; /* CPUconversion + new realMDP31 DMA_P_DONE, not physicalVSYNC. */
        IOLockUnlock(transactionLock);
        static unsigned int presented;
        if (presented++ < 24)
            IOLog("IOS7LAB framebuffer presented transaction=%u surface=%u actualCPU-conversion-MDP31-DMA-done %s\n",
                  words[6], words[7], "BGRA-to-realRGB565-conversion");
        noteSwapMetadata(IOS7LabSwapMetaCompleted, 0x7fU, 0xffffffffU, words, args,
            metadataBegin, metadataBackendBegin, metadataEnd, kIOReturnSuccess);
        note->reason=IOS7LabSwapMetaCompleted;
        return kIOReturnSuccess;
    }
    if (selector == 6 && args->scalarInput &&
        (args->scalarInputCount == 3 || args->scalarInputCount == 2) &&
        !args->structureInputSize && !args->scalarOutputCount && !args->structureOutputSize) {
        /* Original kern_SwapWait passes uint32 transaction, uint32 options,
         * uint64 timeout (iPhone OS 1.x passes only 2 args: tx, options). */
        static unsigned int waitLogs;
        uint64_t transaction = args->scalarInput[0];
        note->transaction=transaction;note->reason=LEO_GRAPHICS_REASON_WAIT;
        uint64_t options = args->scalarInput[1];
        uint64_t timeout = (args->scalarInputCount >= 3) ? args->scalarInput[2] : 0ULL;
        uint64_t metadataWaitBegin = mach_absolute_time();
        if (waitLogs++ < 24)
            IOLog("IOS7LAB framebuffer swap-wait transaction=%llu options=%llu timeout=%llu\n",
                (unsigned long long)transaction, (unsigned long long)options,
                (unsigned long long)timeout);
        /* Original virtual SwapWait compares its completed counter with the
         * requested counter; the initial fence0 is already complete. Only
         * acknowledge this observed initial form while our engine is empty. */
        if (!transaction && options == 0x80000003ULL && !timeout) {
#if defined(BOARD_CONFIG_S5L8740_N31)
            if (gPresentLock) {
                IOLockLock(gPresentLock);
                while (gPresentPending)
                    IOLockSleep(gPresentLock, &gPresentFreeCond, THREAD_UNINT);
                IOLockUnlock(gPresentLock);
            }
            IOLockLock(transactionLock);
            bool idle = !activeTransaction;
            IOLockUnlock(transactionLock);
#else
            IOLockLock(transactionLock);
            bool idle = !nextTransaction && !activeTransaction;
            IOLockUnlock(transactionLock);
#endif
            static unsigned int initialLogs;
            if (initialLogs++ < 4)
                IOLog("IOS7LAB framebuffer initial-fence no-submission=%u result=%x\n",
                    (unsigned)idle, idle ? kIOReturnSuccess : kIOReturnNotReady);
            note->reason=10;
            noteWaitMetadata(10, 0x1U, transaction, options, timeout, 0, 0, false,
                metadataWaitBegin, 0, mach_absolute_time(), idle ? kIOReturnSuccess : kIOReturnNotReady);
            return idle ? kIOReturnSuccess : kIOReturnNotReady;
        }
#if defined(BOARD_CONFIG_S5L8740_N31)
        if (!transaction && options == 2ULL) {
            /* iOS 8+ SwapWait(0, 2, 0): drain in-flight present queue */
            if (gPresentLock) {
                IOLockLock(gPresentLock);
                while (gPresentPending)
                    IOLockSleep(gPresentLock, &gPresentFreeCond, THREAD_UNINT);
                IOLockUnlock(gPresentLock);
            }
            return kIOReturnSuccess;
        }
#endif
        if (!transaction || transaction > 0xffffffffULL) {
            note->reason=11;
            noteWaitMetadata(11, 0x1U, transaction, options, timeout, 0, 0, false,
                metadataWaitBegin, 0, mach_absolute_time(), kIOReturnBadArgument);
            return kIOReturnBadArgument;
        }
        /* Current native compositor uses the recorded high-bit wait option
         * and timeout1000. Unsupported option/deadline forms stay rejected. */
        if (options != 0 && options != 1 && options != 0x80000000ULL) {
            note->reason=12;
            noteWaitMetadata(12, 0x1U, transaction, options, timeout, 0, 0, false,
                metadataWaitBegin, 0, mach_absolute_time(), kIOReturnUnsupported);
            return kIOReturnUnsupported;
        }
        if (timeout != 0 && timeout != 1000) {
            note->reason=13;
            noteWaitMetadata(13, 0x1U, transaction, options, timeout, 0, 0, false,
                metadataWaitBegin, 0, mach_absolute_time(), kIOReturnUnsupported);
            return kIOReturnUnsupported;
        }
        IOLockLock(transactionLock);
        ScanoutCompletion snapshot = completions[(uint32_t)transaction % 32];
#if defined(BOARD_CONFIG_S5L8740_N31)
        if (gPresentLock) {
            if (snapshot.transaction != transaction) {
                IOLockUnlock(transactionLock);
                note->surface = snapshot.surface;
                note->reason = 14;
                return kIOReturnNotFound;
            }
            if (snapshot.completed) {
                IOLockUnlock(transactionLock);
                note->surface = snapshot.surface;
                note->reason = 15;
                return kIOReturnSuccess;
            }
            if (options == 0x80000000ULL) {
                /* Surface is still queued or on-screen: returning kIOReturnNotReady tells
                 * QuartzCore IOMFBDisplay to ping-pong to a 2nd double-buffer surface! */
                IOLockUnlock(transactionLock);
                note->surface = snapshot.surface;
                note->reason = 16;
                return kIOReturnNotReady;
            }
            /* Blocking wait (options == 0): wait until replaced (if a newer tx is queued)
             * or until presented (if this is the latest/flush tx). */
            AbsoluteTime dl;
            clock_interval_to_deadline(500, kMillisecondScale, &dl);
            while (!vsyncClosed) {
                ScanoutCompletion *cur = &completions[(uint32_t)transaction % 32];
                if (cur->transaction != transaction || cur->completed)
                    break;
                if (transaction == latestQueuedTx && lastPresentedTx >= transaction)
                    break;
                if (IOLockSleepDeadline(transactionLock, &presentCond, dl, THREAD_UNINT) == THREAD_TIMED_OUT)
                    break;
            }
            bool waitLatestDsi = (ios7_compat_ios_ver() == 1 && transaction == latestQueuedTx);
            IOLockUnlock(transactionLock);
            if (waitLatestDsi) {
                n31_lcd_wait_idle();
            }
            note->surface = snapshot.surface;
            note->reason = 16;
            return kIOReturnSuccess;
        }
#endif
        IOLockUnlock(transactionLock);
        note->surface=snapshot.surface;
        if (snapshot.transaction != transaction) {
            note->reason=14;
            noteWaitMetadata(14, 0x3U, transaction, options, timeout,
                snapshot.transaction, snapshot.surface, snapshot.completed,
                metadataWaitBegin, 0, mach_absolute_time(), kIOReturnNotFound);
            return kIOReturnNotFound;
        }
        if (snapshot.completed) {
            note->reason=15;
            noteWaitMetadata(15, 0x7U, transaction, options, timeout,
                snapshot.transaction, snapshot.surface, snapshot.completed,
                metadataWaitBegin, 0, mach_absolute_time(), kIOReturnSuccess);
            return kIOReturnSuccess;
        }
        uint64_t metadataWaitBackendBegin = mach_absolute_time();
        IOReturn waited = ios7lab_wait_owned_scanout(snapshot.surface, 1000);
        uint64_t metadataWaitEnd = mach_absolute_time();
        if (waited == kIOReturnSuccess) {
            IOLockLock(transactionLock);
            ScanoutCompletion *completion = &completions[(uint32_t)transaction % 32];
            if (completion->transaction == transaction) completion->completed = true;
            IOLockUnlock(transactionLock);
        }
        static unsigned int resultLogs;
        if (resultLogs++ < 24)
            IOLog("IOS7LAB framebuffer swap-wait recorded DMA-completion transaction=%llu result=%x\n",
                (unsigned long long)transaction, waited);
        note->reason=16;
        noteWaitMetadata(16, 0xfU, transaction, options, timeout,
            snapshot.transaction, snapshot.surface, snapshot.completed,
            metadataWaitBegin, metadataWaitBackendBegin, metadataWaitEnd, waited);
        return waited;
    }
    if (selector == 9 && args->scalarInput && args->scalarInputCount == 2 &&
        !args->structureInputSize && !args->scalarOutputCount && !args->structureOutputSize) {
        LeoVsyncAction action={LEO_VSYNC_CALLBACK,MACH_PORT_NULL,0,
            (io_user_reference_t)args->scalarInput[1],(io_user_reference_t)args->scalarInput[0],0};
        IOReturn result=vsyncWorkLoop->runAction(&IOS7LabFramebufferClient::vsyncWorkAction,this,&action);
        note->reason=result==kIOReturnNotOpen?LEO_GRAPHICS_REASON_CLOSED:
            result==kIOReturnSuccess?LEO_GRAPHICS_REASON_NONE:LEO_GRAPHICS_REASON_TIMER;
        return result;
    }
#if defined(BOARD_CONFIG_S5L8740_N31)
    /* iOS 4.2.1 (iPod2,1) IOMobileFramebuffer control selectors. */
    if (selector == 7 && !args->scalarInputCount && !args->structureInputSize &&
        args->scalarOutput && args->scalarOutputCount == 1 && !args->structureOutputSize) {
        args->scalarOutput[0] = 1; /* GetID */
        return kIOReturnSuccess;
    }
    if ((selector == 12 || (selector == 14 && ios7_compat_ios_ver() <= 3)) &&
        args->scalarInputCount == 1 && !args->structureInputSize &&
        !args->scalarOutputCount && !args->structureOutputSize) {
        n31_display_set_power(args->scalarInput[0] != 0 ? 1 : 0);
        return kIOReturnSuccess; /* RequestPowerChange (sel=12 iOS 4+, sel=14 iOS 1-3) */
    }
    if (selector == 15 && args->scalarInputCount == 2 && !args->structureInputSize &&
        args->scalarOutput && args->scalarOutputCount == 1 && !args->structureOutputSize) {
        args->scalarOutput[0] = 0; /* SetDebugFlags */
        return kIOReturnSuccess;
    }
    if ((selector == 19 || selector == 22 || selector == 30 || selector == 33) &&
        args->scalarInputCount == 1 && !args->structureInputSize &&
        !args->scalarOutputCount && !args->structureOutputSize) {
        return kIOReturnSuccess; /* SetWhiteOnBlackMode / SetDisplayDevice / Dithering / VideoPowerSavings */
    }
    if (selector == 27 && !args->scalarInputCount && !args->structureInputSize &&
        !args->scalarOutputCount && args->structureOutput && args->structureOutputSize >= 3072) {
        /* GetGammaTable: identity 256-entry RGB table (or zeroed 3072B). */
        uint32_t *g = (uint32_t *)args->structureOutput;
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t v = (i << 8) | i;
            g[i] = v;
            g[256 + i] = v;
            g[512 + i] = v;
        }
        args->structureOutputSize = 3072;
        return kIOReturnSuccess;
    }
    if (selector == 28 && !args->scalarInputCount && !args->structureInputSize &&
        args->scalarOutput && args->scalarOutputCount == 1 && !args->structureOutputSize) {
        /* IOMobileFramebufferGetDotPitch: 163 DPI (1x non-Retina) for 240x432 Nano 7G LCD */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        args->scalarOutput[0] = 288;   /* 2560x1600 on 10.5" */
#else
        args->scalarOutput[0] = 163;
#endif
        return kIOReturnSuccess;
    }
    if (selector == 3 && args->scalarInputCount == 2 && !args->structureInputSize &&
        args->scalarOutput && args->scalarOutputCount == 1 && !args->structureOutputSize) {
        /* iOS 8+ GetLayerDefaultSurface(layer, flags) -> live scanout surface if active */
        if (ios7_compat_ios_ver() >= 5 && activeScanoutSurfaceID > primarySurfaceID) {
            args->scalarOutput[0] = activeScanoutSurfaceID;
            return kIOReturnSuccess;
        }
        if (!ios7lab_primary_ready()) return kIOReturnNoMemory;
        args->scalarOutput[0] = primarySurfaceID;
        return kIOReturnSuccess;
    }
    if (selector == 50 && args->scalarInputCount == 1 && !args->structureInputSize &&
        !args->scalarOutputCount && !args->structureOutputSize) {
        return kIOReturnSuccess;
    }
#endif
    if (args->scalarInputCount || args->structureInputSize || args->structureOutputSize) {
#if defined(BOARD_CONFIG_S5L8740_N31)
        static unsigned int unsupEarlyLogs;
        if (unsupEarlyLogs++ < 24)
            IOLog("IOS7LAB framebuffer unsupported(in) sel=%u sin=%u stin=%u sout=%u stout=%u\n",
                  (unsigned)selector, (unsigned)args->scalarInputCount,
                  (unsigned)args->structureInputSize, (unsigned)args->scalarOutputCount,
                  (unsigned)args->structureOutputSize);
#endif
        return kIOReturnUnsupported;
    }
    if (selector == 4 && args->scalarOutput && args->scalarOutputCount == 1) {
        IOLockLock(transactionLock);
        if (activeTransaction) {
            IOLockUnlock(transactionLock);note->reason=LEO_GRAPHICS_REASON_BUSY;
            return kIOReturnBusy;
        }
        if (!++nextTransaction) ++nextTransaction;
        activeTransaction = nextTransaction;
        args->scalarOutput[0] = activeTransaction;
        note->transaction=activeTransaction;note->reason=LEO_GRAPHICS_REASON_NONE;
        IOLockUnlock(transactionLock);
        return kIOReturnSuccess;
    }
    if (selector == 3 && args->scalarOutput && args->scalarOutputCount == 1) {
#if defined(BOARD_CONFIG_S5L8740_N31)
        if (ios7_compat_ios_ver() >= 5 && activeScanoutSurfaceID > primarySurfaceID) {
            args->scalarOutput[0] = activeScanoutSurfaceID;
            return kIOReturnSuccess;
        }
#endif
        if (!ios7lab_primary_ready()) return kIOReturnNoMemory;
        args->scalarOutput[0] = primarySurfaceID;
        return kIOReturnSuccess;
    }
    /* Original 7.1.2 GetDisplaySize: two uint64 output values. */
    if (selector == 8 && args->scalarOutput && args->scalarOutputCount == 2) {
#if defined(BOARD_CONFIG_S5L8740_N31)
        args->scalarOutput[0] = leoWidth;
        args->scalarOutput[1] = leoHeight;
#else
        args->scalarOutput[0] = PE_state.video.v_width;
        args->scalarOutput[1] = PE_state.video.v_height;
#endif
        return kIOReturnSuccess;
    }
    /* Original GetMainDisplay filters selector18 for the primary display. */
    if (selector == 18 && args->scalarOutput && args->scalarOutputCount == 1) {
        args->scalarOutput[0] = 1;
        return kIOReturnSuccess;
    }
    /* No fabricated surface/connection IDs or dummy successful rendering. */
#if defined(BOARD_CONFIG_S5L8740_N31)
    {
        static unsigned int unsupLogs;
        if (unsupLogs++ < 16)
            IOLog("IOS7LAB framebuffer unsupported sel=%u sin=%u stin=%u sout=%u stout=%u\n",
                  (unsigned)selector, (unsigned)args->scalarInputCount,
                  (unsigned)args->structureInputSize, (unsigned)args->scalarOutputCount,
                  (unsigned)args->structureOutputSize);
    }
#endif
    note->reason=LEO_GRAPHICS_REASON_UNSUPPORTED;
    return kIOReturnUnsupported;
}

IOReturn IOMobileFramebuffer::newUserClient(task_t task, void *security, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
    static unsigned int logs;
    if (logs++ < 24)
        IOLog("IOS7LAB framebuffer open type=%u\n", (unsigned int)type);
#if defined(BOARD_CONFIG_S5L8740_N31)
    /* iPhone OS 2.x / iOS 3.x GSHeartbeat opens type=1 for VSync notifications;
     * iOS 4.x WindowServer opens type=0. */
    if ((type != 0 && type != 1) || !handler)
        return kIOReturnBadArgument;
#else
    if (type != 0 || !handler)
        return kIOReturnBadArgument;
#endif
    *handler = 0;
    IOS7LabFramebufferClient *client = new IOS7LabFramebufferClient;
    if (!client)
        return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type, properties)) {
        client->release();
        return kIOReturnNoMemory;
    }
    if (!client->attach(this)) {
        client->release();
        return kIOReturnError;
    }
    if (!client->start(this)) {
        client->detach(this);
        client->release();
        return kIOReturnError;
    }
    *handler = client;
    return kIOReturnSuccess;
}

void ios7leo_register_display(IOService *platform)
{
    if (!ios7leo_display_ready())return;
    if (!PE_state.video.v_baseAddr || !PE_state.video.v_width || !PE_state.video.v_height)
        return;
#if defined(BOARD_CONFIG_S5L8740_N31)
    {
        int native_res = 0, use_565 = 0;
        if (PE_parse_boot_argn("n31_native", &native_res, sizeof(native_res)) && native_res != 0) {
            PE_parse_boot_argn("n31_primary_565", &use_565, sizeof(use_565));
            leoWidth = 240;
            leoHeight = 432;
            leoPrimaryFmt = use_565 ? 0x4c353635U : 0x42475241U;
            leoPrimaryBpe = use_565 ? 2U : 4U;
            leoRow = leoWidth * leoPrimaryBpe;
            offscreenPixelBytes = leoWidth * leoHeight * leoPrimaryBpe;
        }
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        /* chagallte: native landscape FIMD1 panel mode (2560x1600 BGRA, display-scale 2 =
         * 1280x800 points), as the iOS 9 port. No rotation, no borders. */
        leoWidth = (uint32_t)PE_state.video.v_width;
        leoHeight = (uint32_t)PE_state.video.v_height;
        leoPrimaryFmt = 0x42475241U;
        leoPrimaryBpe = 4U;
        leoRow = (uint32_t)PE_state.video.v_rowBytes;
        offscreenPixelBytes = leoRow * leoHeight;
        native_res = 1;
#endif
        IOLog("N31 display mode: %ux%u (row=%u bytes=%u fmt=0x%08x bpe=%u native=%d)\n",
              leoWidth, leoHeight, leoRow, offscreenPixelBytes, leoPrimaryFmt, leoPrimaryBpe, native_res ? 1 : 0);
    }
#endif
    primaryLock = IOLockAlloc();
    if (!primaryLock) return;
#if defined(BOARD_CONFIG_S5L8740_N31)
    gPresentLock = IOLockAlloc();
    if (gPresentLock) {
        thread_t pthr = THREAD_NULL;
        if (kernel_thread_start(n31_present_thread, NULL, &pthr) == KERN_SUCCESS) {
            /* Promote to genuine RT Time-Constraint policy with tighter constraint (2.5ms)
             * than SpringBoard RenderServer (16.67ms) so VIC1 IRQ 53 preempts immediately
             * (<50us) instead of waiting 3-26ms behind SpringBoard's RT computation slice! */
            AbsoluteTime period_abs, comp_abs, constr_abs;
            nanoseconds_to_absolutetime(16667000ULL, &period_abs);
            nanoseconds_to_absolutetime(2000000ULL, &comp_abs);
            nanoseconds_to_absolutetime(2500000ULL, &constr_abs);
            uint64_t p64 = 0, c64 = 0, x64 = 0;
            memcpy(&p64, &period_abs, sizeof(p64));
            memcpy(&c64, &comp_abs, sizeof(c64));
            memcpy(&x64, &constr_abs, sizeof(x64));
            thread_time_constraint_policy_data_t rt = {
                (uint32_t)p64, (uint32_t)c64, (uint32_t)x64, TRUE
            };
            kern_return_t kr = thread_policy_set(pthr, THREAD_TIME_CONSTRAINT_POLICY,
                                                 (thread_policy_t)&rt, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
            thread_deallocate(pthr);
            IOLog("N31 async RT display presenter started (RT constraint=2.5ms kr=%d, double-buffered RGB565)\n", kr);
        } else {
            IOLockFree(gPresentLock);
            gPresentLock = 0;
        }
    }
#endif
    uint64_t managed=sane_size>>12,freePages=vm_page_free_count;
    uint64_t guard=(managed>>2)+(uint64_t)vm_page_free_reserved+vm_page_free_target;
    if(freePages<=guard){IOLog("Leo display: no room (free=%llu guard=%llu)\n",freePages,guard);return;}
    uint64_t budget=(managed>>3)*4096U,available=((freePages-guard)/2U)*4096U;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    /* 2560x1600x4 = 16 MiB per full-screen surface: allow a swapchain plus layers */
    if(budget>available)budget=available;if(budget>256U*1024U*1024U)budget=256U*1024U*1024U;
#else
    if(budget>available)budget=available;if(budget>16U*1024U*1024U)budget=16U*1024U*1024U;
#endif
    displayBudget=(uint32_t)budget;
    if(displayBudget<offscreenPixelBytes+4096U+65536U || !ios7lab_primary_ready()){
        IOLog("Leo display: primary not ready (budget=%u need=%u free=%u)\n",displayBudget,offscreenPixelBytes+4096U+65536U,(unsigned)vm_page_free_count);
        return;
    }
#if defined(BOARD_CONFIG_S5L8740_N31)
    n31_zc_pool_init();
#endif
    IOSurfaceRoot *surfaces = new IOCoreSurfaceRoot;
    int ios_ver_disp = ios7_compat_ios_ver();
    IOMobileFramebuffer *display =
        (ios_ver_disp >= 5)
            ? (IOMobileFramebuffer *)(new AppleCLCD)
            : (ios_ver_disp == 1)
                ? (IOMobileFramebuffer *)(new AppleH1CLCD)
                : (IOMobileFramebuffer *)(new AppleM2CLCD);
    bool surfacesAttached=false,displayAttached=false;
    bool ready=surfaces && display && surfaces->init() && display->init();
    if(ready){surfacesAttached=surfaces->attach(platform);displayAttached=display->attach(platform);ready=surfacesAttached&&displayAttached;}
    if(ready)ready=surfaces->start(platform)&&display->start(platform);
    if(!ready){
        if(displayAttached)display->detach(platform);if(surfacesAttached)surfaces->detach(platform);
        if(display)display->release();if(surfaces)surfaces->release();
        IOLog("Leo display registration failed; no provider published\n");return;
    }
    surfaces->setName("IOCoreSurfaceRoot");surfaces->setProperty("IOS7LabBackend","Leo owned BGRA CPU surface / real MDP RGB565");
    display->setName("IOS7LeoMDP31");display->setProperty("IOS7LabBackend","HTC Leo MDP31/MDDI native RGB565");
    if (ios_ver_disp >= 8) {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        uint32_t scale = 2U;           /* retina iPad UI: 1280x800 points on 2560x1600 */
#else
        uint32_t scale = 1U;
#endif
        uint32_t rot = 0U;
        OSData *scaleData = OSData::withBytes(&scale, sizeof(scale));
        OSData *rotData = OSData::withBytes(&rot, sizeof(rot));
        if (scaleData) {
            display->setProperty("display-scale", scaleData);
            scaleData->release();
        }
        if (rotData) {
            display->setProperty("display-rotation", rotData);
            rotData->release();
        }
    }
    surfaces->registerService();display->registerService();
    IOLog("Leo native display provider published %ux%u BGRA row%u bytes%u; dynamicbudget=%u\n",leoWidth,leoHeight,leoRow,offscreenPixelBytes,displayBudget);
    surfaces->release();display->release();
}
#endif

#endif /* Leo-only hardware backend. */
