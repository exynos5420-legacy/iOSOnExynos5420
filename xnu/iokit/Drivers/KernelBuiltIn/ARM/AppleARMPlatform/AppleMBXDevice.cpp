/* PowerVR MBX Lite: iPod nano 7G hardware, not on the Exynos 5420. */
#if !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * AppleMBXDevice.cpp -- PowerVR MBX Lite IOKit driver for S5L8740 (iPod nano 7G).
 *
 * Implements the AppleMBXDevice IOService and its Shared (type=0) and
 * Context (type=1) UserClients matching iOS 4.2.1 (iPod2,1 8C148)
 * MBXGLEngine.bundle and MBX2D.framework.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/OSAtomic.h>
#include <mach/thread_policy.h>
#include <string.h>

extern "C" {
extern kern_return_t thread_policy_set(thread_t thread, thread_policy_flavor_t flavor,
                                       thread_policy_t policy_info, mach_msg_type_number_t count);
}

extern "C" {
    uint64_t n31_read_usec_raw(void);
    extern volatile uint32_t gN31ProfMbxKicks, gN31ProfMbxUs;
}

#include "n31_mbx_hw.h"

extern "C" bool ios7leo_lookup_iosurface(uint32_t iosurfaceID,
                                         IOMemoryDescriptor **outPixels,
                                         IOMemoryMap **outKernelMap,
                                         uint32_t *outBytes);
extern "C" uint32_t gN31DetectedIOSMajor;

static IOLock *gMbxLock = 0;
static IOLock *gMbxFlushLock = 0;
static bool gMbxHwInitialized = false;

/* Static DMA buffers owned by AppleMBXDevice for the MBX MMU & parameter allocator */
static IOBufferMemoryDescriptor *gPtDesc = 0;
static IOBufferMemoryDescriptor *gParamTblDesc = 0;
static IOBufferMemoryDescriptor *gAuxDesc = 0;
static IOBufferMemoryDescriptor *gParamDesc = 0;

static bool extract_phys_pages(IOMemoryDescriptor *md, uint32_t npages, uint32_t *out_pa)
{
    if (!md || !out_pa || npages == 0) return false;
    for (uint32_t i = 0; i < npages; ++i) {
        IOByteCount segLen = 0;
        IOPhysicalAddress pa = md->getPhysicalSegment((IOByteCount)i * 4096u, &segLen);
        if (!pa) return false;
        out_pa[i] = (uint32_t)(pa & ~0xfffu);
    }
    return true;
}

/* Forward declarations */
class AppleMBXDevice;
class AppleMBXSharedUserClient;
class AppleMBXContextUserClient;

/* Global registry of active SharedUserClients by sharedToken */
enum {
    MBX_MAX_SHARED_CLIENTS = 32,
    MBX_MAX_SURFACES       = 512,
    MBX_MAX_DEVMEMS        = 128,
    MBX_CMD_BUF_BYTES      = 32u * 1024u, /* 2 x 32 KiB double-buffered = 64 KiB/ctx (saves 64 KiB/app) */
    MBX_SYNC_PAGE_BYTES    = 4096u,
    MBX_MAX_INFLIGHT_SURFS = 256,
};

struct MBXInFlight {
    bool active;
    AppleMBXSharedUserClient *shared;
    uint32_t dstGpuAddr;
    uint32_t nSurf;
    uint32_t surfaceIDs[MBX_MAX_INFLIGHT_SURFS];
};
static MBXInFlight gInFlight;

struct MBXSurfaceRec {
    uint32_t id;
    uint32_t gpuAddr;
    uint32_t npages;
    uint32_t size;
    uint32_t syncSlot;
    uint32_t iosurfaceID;       /* non-zero if bound from IOSurface */
    IOMemoryDescriptor *desc;
    IOMemoryMap *userMap;
    IOMemoryMap *kernMap;       /* owned only when !borrowedKernMap */
    bool borrowedKernMap;
    bool preparedUserDesc;
    void *kernVA;
    uint32_t userVA;
};

struct MBXDevMemRec {
    uint32_t id;
    uint32_t gpuAddr;
    uint32_t npages;
    uint32_t size;
    IOBufferMemoryDescriptor *desc;
    IOMemoryMap *userMap;
    void *kernVA;
    uint32_t userVA;
};

static AppleMBXSharedUserClient *gSharedClients[MBX_MAX_SHARED_CLIENTS];
static uint32_t gNextSharedToken = 1;
static uint32_t gNextSurfaceID = 1;
static uint32_t gNextDevMemID = 1;
static uint32_t gNextRenderTargetID = 1;

class AppleMBXSharedUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleMBXSharedUserClient);

public:
    task_t ownerTask;
    uint32_t sharedToken;
    IOLock *clientLock;

    IOBufferMemoryDescriptor *syncDesc;
    IOMemoryMap *syncUserMap;
    volatile uint32_t *syncKernBase;
    uint32_t syncUserBase;
    uint32_t nextSyncSlot;

#define MBX_MAX_SURF_POOL 24
#define MBX_SURF_POOL_MAX_BYTES (2048u * 1024u)
#define MBX_SURF_POOL_MAX_ITEM  (512u * 1024u)

    MBXSurfaceRec surfaces[MBX_MAX_SURFACES];
    MBXSurfaceRec surfPool[MBX_MAX_SURF_POOL];
    uint32_t surfPoolBytes;
    uint32_t surfPoolEvict;
    uint32_t scanoutGpuCache[4];
    uint32_t scanoutCacheIdx;
    MBXDevMemRec devmems[MBX_MAX_DEVMEMS];

    /* iPhone OS 1.x unified command buffer state */
    IOBufferMemoryDescriptor *ios1CmdDesc;
    IOMemoryMap *ios1CmdMap;
    void *ios1CmdKern;
    uint32_t ios1CmdUserVA;
    uint32_t ios1FbSurfID;

    inline MBXSurfaceRec *findSurfaceById(uint32_t sid) {
        if (!sid) return 0;
        MBXSurfaceRec *s = &surfaces[sid & (MBX_MAX_SURFACES - 1)];
        return (s->id == sid) ? s : 0;
    }
    inline uint32_t makeSurfaceId(int slotIdx) {
        uint32_t gen = gNextSurfaceID++;
        if ((gen & 0x7FFFFFu) == 0u) gen = gNextSurfaceID++;
        return ((gen & 0x7FFFFFu) << 9) | ((uint32_t)slotIdx & (MBX_MAX_SURFACES - 1));
    }

    virtual bool initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties);
    virtual bool start(IOService *provider);
    virtual void free(void);
    virtual IOReturn clientClose(void);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);

    void cleanReferencedCaches(const uint32_t *surfaceIDs, uint32_t count);
    void invalidateTargetCache(uint32_t dstGpuAddr);
    void releaseSyncRefs(const uint32_t *surfaceIDs, uint32_t count);

private:
    uint32_t allocSyncSlot(uint32_t *outUserPtr);
    void freeSurfaceSlot(MBXSurfaceRec *s);
    void freeDevMemSlot(MBXDevMemRec *m);
    IOReturn handleBindIOSurface(uint32_t iosurfaceID, uint32_t flags, uint32_t out[5]);
    IOReturn handleAllocSurface(uint32_t size, uint32_t flags, uint32_t out[5], bool mbx2dLayout);
    IOReturn handleWrapSurface(uint32_t userVA, uint32_t size, uint32_t out[5]);
    IOReturn handleFreeSurface(uint32_t surfaceID);
    IOReturn handleAllocDevMem(uint32_t flags, uint32_t size, uint32_t align, uint32_t out[6]);
    IOReturn handleFreeDevMem(uint32_t memID);
    IOReturn externalMethodIOS1(uint32_t selector, IOExternalMethodArguments *args);
    bool execIOS1CommandBuffer(uint32_t usedBytes);
    void execIOS1Blit2D(uint32_t cmdType, uint32_t srcID, uint32_t dstID, const uint32_t *p, uint32_t nwords);
    void execIOS1Quad3D(uint32_t cmdType, uint32_t srcID, uint32_t dstID, const uint32_t *p, uint32_t nwords);
};

OSDefineMetaClassAndStructors(AppleMBXSharedUserClient, IOUserClient);

bool AppleMBXSharedUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties)
{
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties))
        return false;
    ownerTask = owningTask;
    sharedToken = 0;
    clientLock = IOLockAlloc();
    syncDesc = 0;
    syncUserMap = 0;
    syncKernBase = 0;
    syncUserBase = 0;
    nextSyncSlot = 1;
    bzero(surfaces, sizeof(surfaces));
    bzero(surfPool, sizeof(surfPool));
    surfPoolBytes = 0;
    surfPoolEvict = 0;
    bzero(devmems, sizeof(devmems));
    ios1CmdDesc = 0;
    ios1CmdMap = 0;
    ios1CmdKern = 0;
    ios1CmdUserVA = 0;
    ios1FbSurfID = 0;
    return clientLock != 0;
}

bool AppleMBXSharedUserClient::start(IOService *provider)
{
    if (!IOUserClient::start(provider))
        return false;

    syncDesc = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryKernelUserShared, MBX_SYNC_PAGE_BYTES, 4096u);
    if (!syncDesc) return false;
    bzero(syncDesc->getBytesNoCopy(), MBX_SYNC_PAGE_BYTES);
    syncKernBase = (volatile uint32_t *)syncDesc->getBytesNoCopy();

    syncUserMap = syncDesc->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!syncUserMap) return false;
    syncUserBase = (uint32_t)syncUserMap->getAddress();

    IOLockLock(gMbxLock);
    sharedToken = gNextSharedToken++;
    if (!sharedToken) sharedToken = gNextSharedToken++;
    for (int i = 0; i < MBX_MAX_SHARED_CLIENTS; ++i) {
        if (!gSharedClients[i]) {
            gSharedClients[i] = this;
            break;
        }
    }
    IOLockUnlock(gMbxLock);
    return true;
}

void AppleMBXSharedUserClient::freeSurfaceSlot(MBXSurfaceRec *s)
{
    if (!s || !s->id) return;
    if (s->gpuAddr && s->npages) {
        n31_mbx_mmu_unmap_and_free(s->gpuAddr, s->npages);
    }
    if (s->userMap) { s->userMap->release(); s->userMap = 0; }
    if (s->kernMap && !s->borrowedKernMap) { s->kernMap->release(); }
    s->kernMap = 0;
    if (s->desc) {
        if (s->preparedUserDesc) s->desc->complete();
        s->desc->release();
        s->desc = 0;
    }
    bzero(s, sizeof(*s));
}

void AppleMBXSharedUserClient::freeDevMemSlot(MBXDevMemRec *m)
{
    if (!m || !m->id) return;
    if (m->gpuAddr && m->npages) {
        n31_mbx_mmu_unmap_and_free(m->gpuAddr, m->npages);
    }
    if (m->userMap) { m->userMap->release(); m->userMap = 0; }
    if (m->desc) { m->desc->release(); m->desc = 0; }
    bzero(m, sizeof(*m));
}

static bool n31_mbx_surface_in_flight(uint32_t sid)
{
    if (!gMbxLock || !sid) return false;
    bool hit = false;
    IOLockLock(gMbxLock);
    if (gInFlight.active) {
        for (uint32_t k = 0; k < gInFlight.nSurf; ++k) {
            if (gInFlight.surfaceIDs[k] == sid) { hit = true; break; }
        }
    }
    IOLockUnlock(gMbxLock);
    return hit;
}

extern "C" void n31_mbx_flush_inflight(void)
{
    if (!gMbxFlushLock || !gMbxLock) return;
    IOLockLock(gMbxFlushLock);
    IOLockLock(gMbxLock);
    if (!gInFlight.active) {
        IOLockUnlock(gMbxLock);
        IOLockUnlock(gMbxFlushLock);
        return;
    }
    (void)n31_mbx_wait_isp();
    MBXInFlight done = gInFlight;
    gInFlight.active = false;
    gInFlight.shared = 0;
    gInFlight.dstGpuAddr = 0;
    gInFlight.nSurf = 0;
    IOLockUnlock(gMbxLock);

    if (done.shared) {
        done.shared->invalidateTargetCache(done.dstGpuAddr);
        done.shared->releaseSyncRefs(done.surfaceIDs, done.nSurf);
        done.shared->release();
    }
    IOLockUnlock(gMbxFlushLock);
}

IOReturn AppleMBXSharedUserClient::clientClose(void)
{
    /* Wait for any in-flight ISP referencing our surfaces BEFORE tearing them down! */
    n31_mbx_flush_inflight();

    IOLockLock(gMbxLock);
    for (int i = 0; i < MBX_MAX_SHARED_CLIENTS; ++i) {
        if (gSharedClients[i] == this) gSharedClients[i] = 0;
    }
    IOLockUnlock(gMbxLock);

    if (clientLock) {
        IOLockLock(clientLock);
        IOLockLock(gMbxLock);
        for (int i = 0; i < MBX_MAX_SURFACES; ++i) freeSurfaceSlot(&surfaces[i]);
        for (int i = 0; i < MBX_MAX_SURF_POOL; ++i) freeSurfaceSlot(&surfPool[i]);
        surfPoolBytes = 0;
        for (int i = 0; i < MBX_MAX_DEVMEMS; ++i) freeDevMemSlot(&devmems[i]);
        IOLockUnlock(gMbxLock);
        IOLockUnlock(clientLock);
    }
    if (ios1CmdMap) { ios1CmdMap->release(); ios1CmdMap = 0; }
    if (ios1CmdDesc) { ios1CmdDesc->release(); ios1CmdDesc = 0; }
    ios1CmdKern = 0;
    ios1CmdUserVA = 0;
    if (syncUserMap) { syncUserMap->release(); syncUserMap = 0; }
    if (syncDesc) { syncDesc->release(); syncDesc = 0; }
    terminate();
    return kIOReturnSuccess;
}

void AppleMBXSharedUserClient::free(void)
{
    if (clientLock) { IOLockFree(clientLock); clientLock = 0; }
    IOUserClient::free();
}

uint32_t AppleMBXSharedUserClient::allocSyncSlot(uint32_t *outUserPtr)
{
    uint32_t slot = nextSyncSlot++;
    if (slot >= (MBX_SYNC_PAGE_BYTES / 4u)) {
        slot = 1u + (slot % ((MBX_SYNC_PAGE_BYTES / 4u) - 1u));
    }
    syncKernBase[slot] = 1u;
    if (outUserPtr) *outUserPtr = syncUserBase + slot * 4u;
    return slot;
}

IOReturn AppleMBXSharedUserClient::handleBindIOSurface(uint32_t iosurfaceID, uint32_t flags, uint32_t out[5])
{
    IOMemoryDescriptor *pixels = 0;
    IOMemoryMap *kmap = 0;
    uint32_t bytes = 0;

    if (!ios7leo_lookup_iosurface(iosurfaceID, &pixels, &kmap, &bytes)) {
        /* Fallback for MBX2D CreateSurface(size, 0) where arg0 is byte size */
        if (iosurfaceID >= 4096u && flags == 0u) {
            return handleAllocSurface(iosurfaceID, flags, out, true);
        }
        IOLog("AppleMBX: BindIOSurface id=%u not found\n", iosurfaceID);
        return kIOReturnNotFound;
    }

    IOByteCount firstSegLen = 0;
    IOPhysicalAddress firstPA = pixels->getPhysicalSegment(0, &firstSegLen);
    uint32_t pageOff = (uint32_t)(firstPA & 4095u);
    uint32_t aligned = (pageOff + bytes + 4095u) & ~4095u;
    uint32_t npages = aligned >> 12;
    if (npages == 0 || npages > 2048u) return kIOReturnNoMemory;

    uint32_t *pa = (uint32_t *)IOMalloc(npages * sizeof(uint32_t));
    if (!pa) return kIOReturnNoMemory;

    bool ok = true;
    for (uint32_t pi = 0; pi < npages; ++pi) {
        IOByteCount segLen = 0;
        IOByteCount off = (pi == 0) ? 0 : (IOByteCount)(pi * 4096u - pageOff);
        if (off >= bytes) off = bytes - 1u;
        IOPhysicalAddress p = pixels->getPhysicalSegment(off, &segLen);
        if (!p) { ok = false; break; }
        pa[pi] = (uint32_t)(p & ~0xfffu);
    }
    uint32_t gpuAddr = 0;
    if (ok) {
        IOLockLock(gMbxLock);
        gpuAddr = n31_mbx_mmu_alloc_and_map(pa, npages);
        IOLockUnlock(gMbxLock);
    }
    IOFree(pa, npages * sizeof(uint32_t));
    if (!gpuAddr) return kIOReturnNoMemory;

    MBXSurfaceRec *slot = 0;
    for (int i = 0; i < MBX_MAX_SURFACES; ++i) {
        if (!surfaces[i].id) { slot = &surfaces[i]; break; }
    }
    if (!slot) {
        IOLockLock(gMbxLock);
        n31_mbx_mmu_unmap_and_free(gpuAddr, npages);
        IOLockUnlock(gMbxLock);
        return kIOReturnNoResources;
    }

    pixels->retain();
    uint32_t userSync = 0;
    uint32_t syncSlot = allocSyncSlot(&userSync);

    slot->id = makeSurfaceId((int)(slot - surfaces));
    slot->gpuAddr = gpuAddr;
    slot->npages = npages;
    slot->size = bytes;
    slot->syncSlot = syncSlot;
    slot->iosurfaceID = iosurfaceID;
    slot->desc = pixels;
    slot->userMap = 0;
    slot->kernMap = kmap;
    slot->borrowedKernMap = true;
    slot->preparedUserDesc = false;
    slot->kernVA = kmap ? (void *)kmap->getAddress() : 0;
    slot->userVA = 0;
    if (iosurfaceID == 1u || (iosurfaceID != 0u && bytes >= 200000u)) {
        scanoutGpuCache[scanoutCacheIdx++ & 3u] = gpuAddr;
    }

    out[0] = slot->id;
    out[1] = iosurfaceID;
    out[2] = gpuAddr + pageOff;
    out[3] = userSync;
    out[4] = 0;

    static uint32_t bindLogs = 0;
    if (bindLogs++ < 16u) {
        IOLog("AppleMBX: BindIOSurface iosurf=%u -> surf=%u gpu=0x%08x(+0x%x) bytes=%u\n",
              iosurfaceID, slot->id, gpuAddr, pageOff, bytes);
    }
    return kIOReturnSuccess;
}

IOReturn AppleMBXSharedUserClient::handleAllocSurface(uint32_t size, uint32_t flags, uint32_t out[5], bool mbx2dLayout)
{
    (void)flags;
    if (size == 0 || size > 8u * 1024u * 1024u) return kIOReturnBadArgument;
    uint32_t aligned = (size + 4095u) & ~4095u;
    uint32_t npages = aligned >> 12;

    MBXSurfaceRec *slot = 0;
    for (int i = 0; i < MBX_MAX_SURFACES; ++i) {
        if (!surfaces[i].id) { slot = &surfaces[i]; break; }
    }
    if (!slot) return kIOReturnNoResources;

    /* Fast-path O(1) recycle pool hit: reuse already-allocated kernel+user+GPU-MMU surface
     * of identical page-aligned size (<1 us vs 8-10 ms VM alloc/zero/map/unmap churn during
     * UITableView cell scrolling!). */
    if (aligned <= MBX_SURF_POOL_MAX_ITEM) {
        for (int p = 0; p < MBX_MAX_SURF_POOL; ++p) {
            if (surfPool[p].id && surfPool[p].size == aligned) {
                *slot = surfPool[p];
                bzero(&surfPool[p], sizeof(surfPool[p]));
                if (surfPoolBytes >= aligned) surfPoolBytes -= aligned;
                else surfPoolBytes = 0;
                uint32_t userSync = 0;
                uint32_t syncSlot = allocSyncSlot(&userSync);
                slot->id = makeSurfaceId((int)(slot - surfaces));
                slot->syncSlot = syncSlot;
                if (mbx2dLayout) {
                    out[0] = slot->id;
                    out[1] = slot->gpuAddr;
                    out[2] = slot->userVA;
                    out[3] = userSync;
                    out[4] = aligned;
                } else {
                    out[0] = slot->id;
                    out[1] = 0;
                    out[2] = slot->gpuAddr;
                    out[3] = userSync;
                    out[4] = slot->userVA;
                }
                return kIOReturnSuccess;
            }
        }
    }

    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryKernelUserShared, aligned, 4096u);
    if (!buf) return kIOReturnNoMemory;
    bzero(buf->getBytesNoCopy(), aligned);

    IOMemoryMap *umap = buf->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!umap) { buf->release(); return kIOReturnNoMemory; }

    uint32_t *pa = (uint32_t *)IOMalloc(npages * sizeof(uint32_t));
    if (!pa) { umap->release(); buf->release(); return kIOReturnNoMemory; }

    bool ok = extract_phys_pages(buf, npages, pa);
    uint32_t gpuAddr = 0;
    if (ok) {
        IOLockLock(gMbxLock);
        gpuAddr = n31_mbx_mmu_alloc_and_map(pa, npages);
        IOLockUnlock(gMbxLock);
    }
    IOFree(pa, npages * sizeof(uint32_t));
    if (!gpuAddr) { umap->release(); buf->release(); return kIOReturnNoMemory; }

    uint32_t userSync = 0;
    uint32_t syncSlot = allocSyncSlot(&userSync);

    slot->id = makeSurfaceId((int)(slot - surfaces));
    slot->gpuAddr = gpuAddr;
    slot->npages = npages;
    slot->size = aligned;
    slot->syncSlot = syncSlot;
    slot->iosurfaceID = 0;
    slot->desc = buf;
    slot->userMap = umap;
    slot->kernMap = 0;
    slot->borrowedKernMap = false;
    slot->preparedUserDesc = false;
    slot->kernVA = buf->getBytesNoCopy();
    slot->userVA = (uint32_t)umap->getAddress();

    if (mbx2dLayout) {
        out[0] = slot->id;
        out[1] = gpuAddr;
        out[2] = slot->userVA;
        out[3] = userSync;
        out[4] = aligned;
    } else {
        /* MBXGLEngine sel 3 layout: [surfID, 0, gpuAddr, syncPtr, userVA] */
        out[0] = slot->id;
        out[1] = 0;
        out[2] = gpuAddr;
        out[3] = userSync;
        out[4] = slot->userVA;
    }
    return kIOReturnSuccess;
}

IOReturn AppleMBXSharedUserClient::handleWrapSurface(uint32_t userVA, uint32_t size, uint32_t out[5])
{
    if (!userVA || !size || size > 8u * 1024u * 1024u) return kIOReturnBadArgument;
    uint32_t pageOff = userVA & 4095u;
    uint32_t baseVA = userVA & ~4095u;
    uint32_t aligned = (pageOff + size + 4095u) & ~4095u;
    uint32_t npages = aligned >> 12;

    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
        baseVA, aligned, kIODirectionInOut, ownerTask);
    if (!md) return kIOReturnNoMemory;
    if (md->prepare(kIODirectionInOut) != kIOReturnSuccess) {
        md->release();
        return kIOReturnVMError;
    }

    /* Skip unused md->map(kIOMapCopybackCache) kernel mapping (saves expensive
     * IOMemoryDescriptor::makeMapping / vm_map_enter on every wrapped texture;
     * cleanReferencedCaches uses fast L1 set/way clean_all). */
    uint32_t *pa = (uint32_t *)IOMalloc(npages * sizeof(uint32_t));
    if (!pa) {
        md->complete();
        md->release();
        return kIOReturnNoMemory;
    }

    bool ok = extract_phys_pages(md, npages, pa);
    uint32_t gpuBase = 0;
    if (ok) {
        IOLockLock(gMbxLock);
        gpuBase = n31_mbx_mmu_alloc_and_map(pa, npages);
        IOLockUnlock(gMbxLock);
    }
    IOFree(pa, npages * sizeof(uint32_t));
    if (!gpuBase) {
        md->complete();
        md->release();
        return kIOReturnNoMemory;
    }

    MBXSurfaceRec *slot = 0;
    for (int i = 0; i < MBX_MAX_SURFACES; ++i) {
        if (!surfaces[i].id) { slot = &surfaces[i]; break; }
    }
    if (!slot) {
        IOLockLock(gMbxLock);
        n31_mbx_mmu_unmap_and_free(gpuBase, npages);
        IOLockUnlock(gMbxLock);
        md->complete();
        md->release();
        return kIOReturnNoResources;
    }

    uint32_t userSync = 0;
    uint32_t syncSlot = allocSyncSlot(&userSync);

    slot->id = makeSurfaceId((int)(slot - surfaces));
    slot->gpuAddr = gpuBase;
    slot->npages = npages;
    slot->size = aligned;
    slot->syncSlot = syncSlot;
    slot->iosurfaceID = 0;
    slot->desc = md;
    slot->userMap = 0;
    slot->kernMap = 0;
    slot->borrowedKernMap = false;
    slot->preparedUserDesc = true;
    slot->kernVA = 0;
    if (gN31DetectedIOSMajor == 1u) {
        /* iOS 1 uses the CPU software rasterizer (execIOS1Blit2D/Quad3D) which requires
         * a valid kernel mapping on every wrapped surface so layers/icons are never dropped. */
        IOMemoryMap *km = md->map(kIOMapCopybackCache);
        if (km) {
            slot->kernMap = km;
            slot->kernVA = (void *)(uintptr_t)km->getVirtualAddress();
        }
    }
    slot->userVA = userVA;

    out[0] = slot->id;
    out[1] = gpuBase + pageOff;
    out[2] = userVA;
    out[3] = userSync;
    out[4] = size;
    return kIOReturnSuccess;
}

extern "C" unsigned int vm_page_free_count;

IOReturn AppleMBXSharedUserClient::handleFreeSurface(uint32_t surfaceID)
{
    MBXSurfaceRec *s = findSurfaceById(surfaceID);
    if (s) {
            if (s->iosurfaceID == 0 && s->userMap != 0 && !s->preparedUserDesc &&
                s->size > 0 && s->size <= MBX_SURF_POOL_MAX_ITEM &&
                vm_page_free_count >= 256u) {
                /* Recycle into per-client pool (evicting LRU entries if over 1 MiB budget). */
                int dst = -1;
                for (int p = 0; p < MBX_MAX_SURF_POOL; ++p) {
                    if (!surfPool[p].id) { dst = p; break; }
                }
                if (dst < 0 || surfPoolBytes + s->size > MBX_SURF_POOL_MAX_BYTES) {
                    IOLockLock(gMbxLock);
                    for (int tries = 0; tries < MBX_MAX_SURF_POOL &&
                         (dst < 0 || surfPoolBytes + s->size > MBX_SURF_POOL_MAX_BYTES); ++tries) {
                        int ev = (int)(surfPoolEvict++ % MBX_MAX_SURF_POOL);
                        if (surfPool[ev].id) {
                            uint32_t sz = surfPool[ev].size;
                            freeSurfaceSlot(&surfPool[ev]);
                            if (surfPoolBytes >= sz) surfPoolBytes -= sz;
                            else surfPoolBytes = 0;
                            if (dst < 0) dst = ev;
                        }
                    }
                    IOLockUnlock(gMbxLock);
                }
                if (dst >= 0 && surfPoolBytes + s->size <= MBX_SURF_POOL_MAX_BYTES) {
                    surfPool[dst] = *s;
                    surfPoolBytes += s->size;
                    bzero(s, sizeof(*s));
                    return kIOReturnSuccess;
                }
            }
            for (int c = 0; c < 4; ++c) {
                if (scanoutGpuCache[c] == s->gpuAddr) scanoutGpuCache[c] = 0;
            }
            IOLockLock(gMbxLock);
            freeSurfaceSlot(s);
            IOLockUnlock(gMbxLock);
            return kIOReturnSuccess;
    }
    return kIOReturnSuccess;
}

IOReturn AppleMBXSharedUserClient::handleAllocDevMem(uint32_t flags, uint32_t size, uint32_t align, uint32_t out[6])
{
    (void)flags; (void)align;
    if (size == 0 || size > 8u * 1024u * 1024u) return kIOReturnBadArgument;
    uint32_t aligned = (size + 4095u) & ~4095u;
    uint32_t npages = aligned >> 12;

    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryKernelUserShared, aligned, 4096u);
    if (!buf) return kIOReturnNoMemory;
    bzero(buf->getBytesNoCopy(), aligned);

    IOMemoryMap *umap = buf->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
    if (!umap) { buf->release(); return kIOReturnNoMemory; }

    uint32_t *pa = (uint32_t *)IOMalloc(npages * sizeof(uint32_t));
    if (!pa) { umap->release(); buf->release(); return kIOReturnNoMemory; }

    bool ok = extract_phys_pages(buf, npages, pa);
    uint32_t gpuAddr = 0;
    if (ok) {
        IOLockLock(gMbxLock);
        gpuAddr = n31_mbx_mmu_alloc_and_map(pa, npages);
        IOLockUnlock(gMbxLock);
    }
    IOFree(pa, npages * sizeof(uint32_t));
    if (!gpuAddr) { umap->release(); buf->release(); return kIOReturnNoMemory; }

    MBXDevMemRec *slot = 0;
    for (int i = 0; i < MBX_MAX_DEVMEMS; ++i) {
        if (!devmems[i].id) { slot = &devmems[i]; break; }
    }
    if (!slot) {
        IOLockLock(gMbxLock);
        n31_mbx_mmu_unmap_and_free(gpuAddr, npages);
        IOLockUnlock(gMbxLock);
        umap->release();
        buf->release();
        return kIOReturnNoResources;
    }

    slot->id = gNextDevMemID++;
    slot->gpuAddr = gpuAddr;
    slot->npages = npages;
    slot->size = aligned;
    slot->desc = buf;
    slot->userMap = umap;
    slot->kernVA = buf->getBytesNoCopy();
    slot->userVA = (uint32_t)umap->getAddress();

    out[0] = slot->id;
    out[1] = slot->userVA;
    out[2] = gpuAddr;
    out[3] = aligned;
    out[4] = 0;
    out[5] = 0;
    return kIOReturnSuccess;
}

IOReturn AppleMBXSharedUserClient::handleFreeDevMem(uint32_t memID)
{
    for (int i = 0; i < MBX_MAX_DEVMEMS; ++i) {
        if (devmems[i].id == memID) {
            IOLockLock(gMbxLock);
            freeDevMemSlot(&devmems[i]);
            IOLockUnlock(gMbxLock);
            return kIOReturnSuccess;
        }
    }
    return kIOReturnSuccess;
}

void AppleMBXSharedUserClient::cleanReferencedCaches(const uint32_t *surfaceIDs, uint32_t count)
{
    (void)surfaceIDs;
    (void)count;
    /* Cortex-A5 has a 32 KiB L1 D-cache (LoC=1): cleaning all sets/ways takes ~5 us
     * vs 5-15 ms for per-line MVA loops across megabytes of surfaces/devmems! */
    n31_mbx_dcache_clean_all();
}

extern "C" volatile uint32_t gN31MbxRenderedScanout;

void AppleMBXSharedUserClient::invalidateTargetCache(uint32_t dstGpuAddr)
{
    if (!dstGpuAddr) return;
    /* Fast O(1) scanout cache hit: skips scanning 28 KiB surfaces[] on every 60 FPS frame! */
    for (int c = 0; c < 4; ++c) {
        if (scanoutGpuCache[c] == dstGpuAddr) {
            gN31MbxRenderedScanout = 1u;
            return;
        }
    }
    IOLockLock(clientLock);
    for (int i = 0; i < MBX_MAX_SURFACES; ++i) {
        if (surfaces[i].id && surfaces[i].gpuAddr == dstGpuAddr) {
            /* Only treat low-ID display swapchain buffers (sid 1..8) as pure scanout;
             * larger offscreen render targets (e.g. screenshot/snapshot IOSurfaces)
             * MUST invalidate Cortex-A5 L1 D-cache so CPU readback never sees zeroes! */
            if (surfaces[i].iosurfaceID == 1u ||
                (surfaces[i].iosurfaceID != 0u && surfaces[i].iosurfaceID <= 8u &&
                 surfaces[i].size >= 200000u)) {
                scanoutGpuCache[scanoutCacheIdx++ & 3u] = dstGpuAddr;
                gN31MbxRenderedScanout = 1u;
                IOLockUnlock(clientLock);
                return;
            }
            if (surfaces[i].kernVA && surfaces[i].size > 0 && surfaces[i].size <= 16384u) {
                void *kva = surfaces[i].kernVA;
                uint32_t sz = surfaces[i].size;
                IOLockUnlock(clientLock);
                n31_mbx_dcache_inv(kva, sz);
                return;
            }
            break;
        }
    }
    IOLockUnlock(clientLock);
    /* Larger non-scanout offscreen render targets (e.g. game FBO): clean+inv L1 (~6 us). */
    n31_mbx_dcache_clean_inv_all();
}

void AppleMBXSharedUserClient::releaseSyncRefs(const uint32_t *surfaceIDs, uint32_t count)
{
    if (!syncKernBase || !count) return;
    IOLockLock(clientLock);
    for (uint32_t k = 0; k < count; ++k) {
        MBXSurfaceRec *s = findSurfaceById(surfaceIDs[k]);
        if (s) {
            uint32_t slot = s->syncSlot;
            if (slot < (MBX_SYNC_PAGE_BYTES / 4u)) {
                uint32_t v = syncKernBase[slot];
                if (v > 1u) {
                    OSDecrementAtomic((SInt32 *)&syncKernBase[slot]);
                }
            }
        }
    }
    IOLockUnlock(clientLock);
}

static inline uint32_t ios1_read_pixel_bgra(const uint8_t *ptr, uint32_t fmt)
{
    if (fmt == 7u) { /* RGB565 */
        uint16_t v = *(const uint16_t *)ptr;
        uint32_t r = ((v >> 11) & 0x1fu); r = (r << 3) | (r >> 2);
        uint32_t g = ((v >> 5) & 0x3fu);  g = (g << 2) | (g >> 4);
        uint32_t b = (v & 0x1fu);         b = (b << 3) | (b >> 2);
        return 0xff000000u | (r << 16) | (g << 8) | b;
    } else if (fmt == 11u || fmt == 12u) { /* ARGB8888 / XRGB8888 (BGRA in memory) */
        uint32_t v = *(const uint32_t *)ptr;
        return (fmt == 12u) ? (v | 0xff000000u) : v;
    } else if (fmt == 8u) { /* ARGB4444 */
        uint16_t v = *(const uint16_t *)ptr;
        uint32_t a = ((v >> 12) & 0xfu) * 17u;
        uint32_t r = ((v >> 8) & 0xfu) * 17u;
        uint32_t g = ((v >> 4) & 0xfu) * 17u;
        uint32_t b = (v & 0xfu) * 17u;
        return (a << 24) | (r << 16) | (g << 8) | b;
    } else if (fmt == 9u) { /* ARGB1555 */
        uint16_t v = *(const uint16_t *)ptr;
        uint32_t a = (v & 0x8000u) ? 0xffu : 0u;
        uint32_t r = ((v >> 10) & 0x1fu); r = (r << 3) | (r >> 2);
        uint32_t g = ((v >> 5) & 0x1fu);  g = (g << 3) | (g >> 2);
        uint32_t b = (v & 0x1fu);         b = (b << 3) | (b >> 2);
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    return *(const uint32_t *)ptr;
}

static inline void ios1_write_pixel_bgra(uint8_t *ptr, uint32_t fmt, uint32_t c)
{
    if (fmt == 7u) { /* RGB565 */
        uint16_t v = (uint16_t)((((c >> 16) & 0xf8u) << 8) |
                                (((c >> 8) & 0xfcu) << 3) |
                                ((c & 0xf8u) >> 3));
        *(uint16_t *)ptr = v;
    } else if (fmt == 11u || fmt == 12u) {
        *(uint32_t *)ptr = (fmt == 12u) ? (c | 0xff000000u) : c;
    } else if (fmt == 8u) {
        uint16_t v = (uint16_t)((((c >> 28) & 0xfu) << 12) |
                                (((c >> 20) & 0xfu) << 8) |
                                (((c >> 12) & 0xfu) << 4) |
                                ((c >> 4) & 0xfu));
        *(uint16_t *)ptr = v;
    } else if (fmt == 9u) {
        uint16_t v = (uint16_t)(((c & 0x80000000u) ? 0x8000u : 0u) |
                                (((c >> 19) & 0x1fu) << 10) |
                                (((c >> 11) & 0x1fu) << 5) |
                                ((c >> 3) & 0x1fu));
        *(uint16_t *)ptr = v;
    } else {
        *(uint32_t *)ptr = c;
    }
}

static inline uint32_t ios1_fmt_bpp(uint32_t fmt)
{
    if (fmt == 7u || fmt == 8u || fmt == 9u) return 2u;
    if (fmt == 10u) return 3u;
    return 4u;
}

static inline uint32_t ios1_div255(uint32_t x)
{
    uint32_t t = x + 128u;
    return (t + (t >> 8)) >> 8;
}

static inline uint32_t ios1_blend_premul_over(uint32_t src, uint32_t dst, uint32_t globAlpha)
{
    uint32_t sa = (src >> 24) & 0xffu;
    uint32_t sr = (src >> 16) & 0xffu;
    uint32_t sg = (src >> 8) & 0xffu;
    uint32_t sb = src & 0xffu;
    if (globAlpha < 255u) {
        sa = ios1_div255(sa * globAlpha);
        sr = ios1_div255(sr * globAlpha);
        sg = ios1_div255(sg * globAlpha);
        sb = ios1_div255(sb * globAlpha);
    }
    if (sa == 0u) return dst;
    if (sa == 255u) return (0xff000000u | (sr << 16) | (sg << 8) | sb);
    uint32_t inv = 255u - sa;
    uint32_t da = (dst >> 24) & 0xffu;
    uint32_t dr = (dst >> 16) & 0xffu;
    uint32_t dg = (dst >> 8) & 0xffu;
    uint32_t db = dst & 0xffu;
    uint32_t oa = sa + ios1_div255(da * inv);
    uint32_t or_ = sr + ios1_div255(dr * inv);
    uint32_t og = sg + ios1_div255(dg * inv);
    uint32_t ob = sb + ios1_div255(db * inv);
    if (oa > 255u) oa = 255u;
    if (or_ > 255u) or_ = 255u;
    if (og > 255u) og = 255u;
    if (ob > 255u) ob = 255u;
    return (oa << 24) | (or_ << 16) | (og << 8) | ob;
}

void AppleMBXSharedUserClient::execIOS1Blit2D(uint32_t cmdType, uint32_t srcID, uint32_t dstID,
                                             const uint32_t *p, uint32_t nwords)
{
    if (nwords < 10u) return;
    MBXSurfaceRec *dst = findSurfaceById(dstID);
    if (!dst || !dst->kernVA) return;
    MBXSurfaceRec *src = srcID ? findSurfaceById(srcID) : 0;

    uint32_t dstBH = p[0];
    uint32_t dstOff = p[1] & 0x7fffffffu;
    uint32_t srcBH = p[2];
    uint32_t srcOff = p[3] & 0x7fffffffu;
    uint32_t srcOffBH = p[4];

    int32_t dstStride = ((int32_t)(dstBH << 17)) >> 17;
    uint32_t dstFmt = (dstBH >> 15) & 0xfu;
    uint32_t dstBpp = ios1_fmt_bpp(dstFmt);

    int32_t srcStride = ((int32_t)(srcBH << 17)) >> 17;
    uint32_t srcFmt = (srcBH >> 15) & 0xfu;
    uint32_t srcBpp = ios1_fmt_bpp(srcFmt);

    int32_t srcX0 = (int32_t)((srcOffBH >> 14) & 0x1fffu);
    int32_t srcY0 = (int32_t)(srcOffBH & 0x1fffu);

    uint32_t idx = 5u;
    bool hasAlpha = false;
    uint32_t alphaReg = 0;
    if (idx + 1u < nwords && p[idx] == 0x20000004u) {
        hasAlpha = true;
        alphaReg = p[idx + 1u];
        idx += 2u;
    }
    bool hasClip = false;
    int32_t clipX0 = 0, clipY0 = 0, clipX1 = 4096, clipY1 = 4096;
    if (idx + 2u < nwords && p[idx] == 0x00000001u) {
        hasClip = true;
        uint32_t cmin = p[idx + 1u];
        uint32_t cmax = p[idx + 2u];
        clipX0 = (int32_t)((cmin >> 16) & 0x1fffu);
        clipY0 = (int32_t)(cmin & 0x1fffu);
        clipX1 = (int32_t)((cmax >> 16) & 0x1fffu);
        clipY1 = (int32_t)(cmax & 0x1fffu);
        idx += 3u;
    }
    if (idx + 4u >= nwords) return;
    uint32_t blitBH = p[idx];
    uint32_t ctl = p[idx + 1u];
    uint32_t colorWord = p[idx + 2u];
    uint32_t xy0 = p[idx + 3u];
    uint32_t xy1 = p[idx + 4u];
    (void)blitBH; (void)ctl;

    int32_t dx0 = (int32_t)((xy0 >> 16) & 0x1fffu);
    int32_t dy0 = (int32_t)(xy0 & 0x1fffu);
    int32_t dx1 = (int32_t)((xy1 >> 16) & 0x1fffu);
    int32_t dy1 = (int32_t)(xy1 & 0x1fffu);

    static uint32_t sLogCnt = 0;
    if (sLogCnt < 16u) {
        sLogCnt++;
        IOLog("MBX1-2D[%u] type=%u src=%u(fmt=%u st=%d off=0x%x xy=%d,%d) dst=%u(fmt=%u st=%d off=0x%x) rect=%d,%d..%d,%d alpha=%d(0x%x) clip=%d(%d,%d..%d,%d) col=0x%x\n",
              sLogCnt, cmdType, srcID, srcFmt, srcStride, srcOff, srcX0, srcY0,
              dstID, dstFmt, dstStride, dstOff, dx0, dy0, dx1, dy1,
              hasAlpha ? 1 : 0, alphaReg, hasClip ? 1 : 0, clipX0, clipY0, clipX1, clipY1, colorWord);
    }

    int32_t rx0 = dx0, ry0 = dy0, rx1 = dx1, ry1 = dy1;
    if (hasClip) {
        if (rx0 < clipX0) rx0 = clipX0;
        if (ry0 < clipY0) ry0 = clipY0;
        if (rx1 > clipX1) rx1 = clipX1;
        if (ry1 > clipY1) ry1 = clipY1;
    }
    if (rx0 < 0) rx0 = 0;
    if (ry0 < 0) ry0 = 0;
    if (rx0 >= rx1 || ry0 >= ry1) return;

    uint32_t globAlpha = 255u;
    if (hasAlpha && (alphaReg & 0x80000000u)) {
        globAlpha = (alphaReg >> 16) & 0xffu;
    }

    uint8_t *dstBase = (uint8_t *)dst->kernVA + dstOff;
    uint32_t dstSize = dst->size;

    if (cmdType == 4u) {
        /* Solid color fill */
        uint32_t colBGRA = colorWord;
        if (dstFmt == 7u) {
            uint16_t v = (uint16_t)(colorWord & 0xffffu);
            uint32_t r = ((v >> 11) & 0x1fu); r = (r << 3) | (r >> 2);
            uint32_t g = ((v >> 5) & 0x3fu);  g = (g << 2) | (g >> 4);
            uint32_t b = (v & 0x1fu);         b = (b << 3) | (b >> 2);
            colBGRA = 0xff000000u | (r << 16) | (g << 8) | b;
        }
        for (int32_t y = ry0; y < ry1; ++y) {
            int32_t rowOff = (int32_t)dstOff + y * dstStride;
            if (rowOff < 0 || (uint32_t)(rowOff + rx1 * (int32_t)dstBpp) > dstSize) continue;
            uint8_t *row = (uint8_t *)dst->kernVA + rowOff;
            for (int32_t x = rx0; x < rx1; ++x) {
                uint8_t *dp = row + x * (int32_t)dstBpp;
                if (hasAlpha) {
                    uint32_t dpx = ios1_read_pixel_bgra(dp, dstFmt);
                    ios1_write_pixel_bgra(dp, dstFmt, ios1_blend_premul_over(colBGRA, dpx, globAlpha));
                } else {
                    ios1_write_pixel_bgra(dp, dstFmt, colBGRA);
                }
            }
        }
    } else if (cmdType == 5u && src && src->kernVA) {
        /* 2D Blit Copy */
        uint32_t srcSize = src->size;
        uint32_t sxFixed = ((blitBH >> 18) & 0x3ffu);
        uint32_t syFixed = ((blitBH >> 4) & 0x3ffu);
        if (sxFixed == 0u) sxFixed = 32u;
        if (syFixed == 0u) syFixed = 32u;
        bool sameFmtNoScale = (!hasAlpha && srcFmt == dstFmt && sxFixed == 32u && syFixed == 32u);
        bool revRows = (src == dst && dy0 > srcY0);
        for (int32_t yi = 0; yi < (ry1 - ry0); ++yi) {
            int32_t y = revRows ? (ry1 - 1 - yi) : (ry0 + yi);
            int32_t sy = srcY0 + (int32_t)(((uint32_t)(y - dy0) * syFixed) >> 5);
            int32_t dRowOff = (int32_t)dstOff + y * dstStride;
            int32_t sRowOff = (int32_t)srcOff + sy * srcStride;
            if (dRowOff < 0 || sRowOff < 0) continue;
            if ((uint32_t)(dRowOff + rx1 * (int32_t)dstBpp) > dstSize) continue;
            uint8_t *dRow = (uint8_t *)dst->kernVA + dRowOff;
            const uint8_t *sRow = (const uint8_t *)src->kernVA + sRowOff;
            if (sameFmtNoScale) {
                int32_t sxStart = srcX0 + (rx0 - dx0);
                int32_t wBytes = (rx1 - rx0) * (int32_t)dstBpp;
                if (sxStart >= 0 && (uint32_t)(sRowOff + (sxStart + (rx1 - rx0)) * (int32_t)srcBpp) <= srcSize) {
                    if (src == dst)
                        memmove(dRow + rx0 * (int32_t)dstBpp, sRow + sxStart * (int32_t)srcBpp, (size_t)wBytes);
                    else
                        memcpy(dRow + rx0 * (int32_t)dstBpp, sRow + sxStart * (int32_t)srcBpp, (size_t)wBytes);
                }
                continue;
            }
            for (int32_t x = rx0; x < rx1; ++x) {
                int32_t sx = srcX0 + (int32_t)(((uint32_t)(x - dx0) * sxFixed) >> 5);
                if (sx < 0 || (uint32_t)(sRowOff + (sx + 1) * (int32_t)srcBpp) > srcSize) continue;
                uint32_t spx = ios1_read_pixel_bgra(sRow + sx * (int32_t)srcBpp, srcFmt);
                uint8_t *dp = dRow + x * (int32_t)dstBpp;
                if (hasAlpha) {
                    uint32_t dpx = ios1_read_pixel_bgra(dp, dstFmt);
                    ios1_write_pixel_bgra(dp, dstFmt, ios1_blend_premul_over(spx, dpx, globAlpha));
                } else {
                    ios1_write_pixel_bgra(dp, dstFmt, spx);
                }
            }
        }
    }
    (void)dstBase;
}

static inline int32_t ios1_f32_to_fx16(uint32_t bits)
{
    uint32_t sign = bits >> 31;
    int32_t exp = (int32_t)((bits >> 23) & 0xffu) - 127;
    uint32_t mant = bits & 0x7fffffu;
    if (exp == -127) return 0;
    if (exp > 14) return sign ? -0x7fffffff : 0x7fffffff;
    uint64_t val = (uint64_t)(mant | 0x800000u);
    int32_t shift = exp - 7; /* 23 - 16 = 7 */
    if (shift >= 0) {
        val <<= (uint32_t)shift;
    } else if (shift > -32) {
        val >>= (uint32_t)(-shift);
    } else {
        val = 0;
    }
    int32_t res = (val > 0x7fffffffULL) ? 0x7fffffff : (int32_t)val;
    return sign ? -res : res;
}

static inline uint32_t ios1_3dfmt_to_2dfmt(uint32_t fmt3d)
{
    if (fmt3d == 0x18000u) return 11u; /* ARGB8888 */
    if (fmt3d == 0x30000u) return 12u; /* XRGB8888 */
    if (fmt3d == 0x8000u)  return 7u;  /* RGB565 */
    if (fmt3d == 0x4000u)  return 8u;  /* ARGB4444 */
    if (fmt3d == 0x0u)     return 9u;  /* ARGB1555 */
    return 11u;
}

static inline uint32_t ios1_modulate_color(uint32_t px, uint32_t tint)
{
    if (tint == 0xffffffffu) return px;
    uint32_t ta = (tint >> 24) & 0xffu;
    uint32_t tr = (tint >> 16) & 0xffu;
    uint32_t tg = (tint >> 8) & 0xffu;
    uint32_t tb = tint & 0xffu;
    /* MBX2D often passes 0xff000000 (alpha-only, RGB=0) when tinting alpha only */
    if ((tint & 0x00ffffffu) == 0u) {
        if (ta == 255u) return px;
        tr = tg = tb = ta;
    }
    uint32_t pa = ios1_div255(((px >> 24) & 0xffu) * ta);
    uint32_t pr = ios1_div255(((px >> 16) & 0xffu) * tr);
    uint32_t pg = ios1_div255(((px >> 8) & 0xffu) * tg);
    uint32_t pb = ios1_div255((px & 0xffu) * tb);
    return (pa << 24) | (pr << 16) | (pg << 8) | pb;
}

void AppleMBXSharedUserClient::execIOS1Quad3D(uint32_t cmdType, uint32_t srcID, uint32_t dstID,
                                             const uint32_t *p, uint32_t nwords)
{
    bool isTextured = (cmdType == 8u || cmdType == 9u);
    bool doBlend = (cmdType == 7u || cmdType == 9u);
    if (isTextured && nwords < 32u) return;
    if (!isTextured && nwords < 19u) return;

    MBXSurfaceRec *dst = findSurfaceById(dstID);
    if (!dst || !dst->kernVA) return;
    MBXSurfaceRec *src = isTextured ? findSurfaceById(srcID) : 0;
    if (isTextured && (!src || !src->kernVA)) return;

    int32_t cx0 = (ios1_f32_to_fx16(p[0]) + 0x8000) >> 16;
    int32_t cy0 = (ios1_f32_to_fx16(p[1]) + 0x8000) >> 16;
    int32_t cx1 = (ios1_f32_to_fx16(p[2]) + 0x8000) >> 16;
    int32_t cy1 = (ios1_f32_to_fx16(p[3]) + 0x8000) >> 16;

    uint32_t dstFmt = ios1_3dfmt_to_2dfmt(p[4]);
    uint32_t dstBpp = ios1_fmt_bpp(dstFmt);
    int32_t dstStridePx = (int32_t)p[5];
    int32_t dstStride = dstStridePx * (int32_t)dstBpp;
    if (dstStride <= 0) return;

    int32_t vx[4], vy[4]; /* 16.16 fixed */
    int32_t vu[4], vv[4]; /* 16.16 fixed in texels */
    uint32_t srcFmt = 11u, srcBpp = 4u;
    int32_t srcStride = 0;
    uint32_t colorWord = 0xffffffffu;

    if (isTextured) {
        uint32_t texW = 1u << ((p[10] & 0xfu) + 3u);
        uint32_t texH = 1u << ((p[11] & 0xfu) + 3u);
        srcFmt = ios1_3dfmt_to_2dfmt(p[12]);
        srcBpp = ios1_fmt_bpp(srcFmt);
        srcStride = (int32_t)p[13] * (int32_t)srcBpp;
        if (srcStride <= 0) return;
        for (int i = 0; i < 4; ++i) {
            vx[i] = ios1_f32_to_fx16(p[14 + i * 2]);
            vy[i] = ios1_f32_to_fx16(p[15 + i * 2]);
            int64_t ufx = (int64_t)ios1_f32_to_fx16(p[22 + i * 2]) * (int64_t)texW;
            int64_t vfx = (int64_t)ios1_f32_to_fx16(p[23 + i * 2]) * (int64_t)texH;
            vu[i] = (int32_t)ufx;
            vv[i] = (int32_t)vfx;
        }
        colorWord = p[31];
    } else {
        for (int i = 0; i < 4; ++i) {
            vx[i] = ios1_f32_to_fx16(p[10 + i * 2]);
            vy[i] = ios1_f32_to_fx16(p[11 + i * 2]);
            vu[i] = vv[i] = 0;
        }
        colorWord = p[18];
    }

    /* Fast path: check if quad is axis-aligned (v0..v3 share only 2 unique X and 2 unique Y) */
    int32_t minX = vx[0], maxX = vx[0], minY = vy[0], maxY = vy[0];
    for (int i = 1; i < 4; ++i) {
        if (vx[i] < minX) minX = vx[i];
        if (vx[i] > maxX) maxX = vx[i];
        if (vy[i] < minY) minY = vy[i];
        if (vy[i] > maxY) maxY = vy[i];
    }

    int32_t ix0 = (minX + 0x7fff) >> 16;
    int32_t iy0 = (minY + 0x7fff) >> 16;
    int32_t ix1 = (maxX + 0x7fff) >> 16;
    int32_t iy1 = (maxY + 0x7fff) >> 16;
    if (ix0 < cx0) ix0 = cx0;
    if (iy0 < cy0) iy0 = cy0;
    if (ix1 > cx1) ix1 = cx1;
    if (iy1 > cy1) iy1 = cy1;
    if (ix0 < 0) ix0 = 0;
    if (iy0 < 0) iy0 = 0;
    if (ix0 >= ix1 || iy0 >= iy1) return;

    /* Rasterize two triangles of the strip: (0,1,2) and (1,2,3) using precomputed
     * affine gradients (zero per-pixel divisions -> 100x faster, 60fps on Cortex-A5!). */
    static const int triIdx[2][3] = { {0, 1, 2}, {1, 2, 3} };
    uint32_t dstSize = dst->size;
    uint32_t srcSize = src ? src->size : 0u;
    uint32_t tintAlpha = (colorWord >> 24) & 0xffu;
    bool fastBGRA32 = (!isTextured || (srcFmt == 11u || srcFmt == 12u)) &&
                      (dstFmt == 11u || dstFmt == 12u);
    bool needModulate = isTextured && (colorWord != 0xffffffffu && colorWord != 0xff000000u);

    /* Fast path for axis-aligned unrotated rectangles (99% of LayerKit 1.1.5 quads) */
    if ((vx[0] == vx[1] && vx[2] == vx[3] && vy[0] == vy[2] && vy[1] == vy[3]) ||
        (vx[0] == vx[2] && vx[1] == vx[3] && vy[0] == vy[1] && vy[2] == vy[3])) {
        int32_t spanX = maxX - minX;
        int32_t spanY = maxY - minY;
        if (spanX > 0 && spanY > 0) {
            /* Map (minX, minY) and (maxX, maxY) corners to their UVs */
            int32_t uL = vu[0], uR = vu[0], vT = vv[0], vB = vv[0];
            for (int i = 0; i < 4; ++i) {
                if (vx[i] == minX && vy[i] == minY) { uL = vu[i]; vT = vv[i]; }
                if (vx[i] == maxX && vy[i] == minY) { uR = vu[i]; }
                if (vx[i] == minX && vy[i] == maxY) { vB = vv[i]; }
            }
            int32_t du_dx = isTextured ? (int32_t)(((int64_t)(uR - uL) << 16) / (int64_t)spanX) : 0;
            int32_t dv_dy = isTextured ? (int32_t)(((int64_t)(vB - vT) << 16) / (int64_t)spanY) : 0;
            bool oneToOne = isTextured && (du_dx == 0x10000) && (dv_dy == 0x10000);

            for (int32_t py = iy0; py < iy1; ++py) {
                int32_t dRowOff = py * dstStride;
                if (dRowOff < 0 || (uint32_t)(dRowOff + ix1 * (int32_t)dstBpp) > dstSize) continue;
                uint8_t *dRow = (uint8_t *)dst->kernVA + dRowOff;
                if (!isTextured) {
                    for (int32_t px = ix0; px < ix1; ++px) {
                        uint8_t *dp = dRow + px * (int32_t)dstBpp;
                        if (doBlend) {
                            uint32_t dpx = fastBGRA32 ? *(uint32_t *)dp : ios1_read_pixel_bgra(dp, dstFmt);
                            uint32_t outc = ios1_blend_premul_over(colorWord, dpx, 255u);
                            if (fastBGRA32) *(uint32_t *)dp = outc;
                            else ios1_write_pixel_bgra(dp, dstFmt, outc);
                        } else {
                            if (fastBGRA32) *(uint32_t *)dp = colorWord;
                            else ios1_write_pixel_bgra(dp, dstFmt, colorWord);
                        }
                    }
                    continue;
                }
                int32_t srcStridePx = (srcStride > 0 && srcBpp > 0) ? (srcStride / (int32_t)srcBpp) : 0;
                int32_t srcMaxY = (srcStride > 0) ? (int32_t)(srcSize / (uint32_t)srcStride) : 0;
                int64_t vCur = (int64_t)vT + (((int64_t)(((py << 16) + 0x8000) - minY) * (int64_t)dv_dy) >> 16);
                int32_t ty = (int32_t)(vCur >> 16);
                if (ty < 0) ty = 0;
                if (srcMaxY > 0 && ty >= srcMaxY) ty = srcMaxY - 1;
                int32_t sRowOff = ty * srcStride;
                if (sRowOff < 0 || (uint32_t)sRowOff >= srcSize) continue;
                const uint8_t *sRow = (const uint8_t *)src->kernVA + sRowOff;
                int32_t uCur = (int32_t)((int64_t)uL + (((int64_t)(((ix0 << 16) + 0x8000) - minX) * (int64_t)du_dx) >> 16));

                if (oneToOne && fastBGRA32 && !needModulate) {
                    int32_t tx0 = uCur >> 16;
                    if (tx0 >= 0 && tx0 + (ix1 - ix0) <= srcStridePx &&
                        (uint32_t)(sRowOff + (tx0 + (ix1 - ix0)) * 4) <= srcSize) {
                        const uint32_t *sp = (const uint32_t *)sRow + tx0;
                        uint32_t *dp = (uint32_t *)dRow + ix0;
                        int32_t n = ix1 - ix0;
                        if (!doBlend && srcFmt == dstFmt) {
                            if (src == dst) memmove(dp, sp, (size_t)n * 4u);
                            else memcpy(dp, sp, (size_t)n * 4u);
                        } else if (!doBlend) {
                            uint32_t orMask = (srcFmt == 12u || dstFmt == 12u) ? 0xff000000u : 0u;
                            for (int32_t k = 0; k < n; ++k) dp[k] = sp[k] | orMask;
                        } else {
                            uint32_t srcOr = (srcFmt == 12u) ? 0xff000000u : 0u;
                            for (int32_t k = 0; k < n; ++k) {
                                uint32_t sc = sp[k] | srcOr;
                                uint32_t sa = sc >> 24;
                                if (sa == 0u) continue;
                                if (sa == 255u && tintAlpha == 255u) dp[k] = sc;
                                else dp[k] = ios1_blend_premul_over(sc, dp[k], tintAlpha);
                            }
                        }
                        continue;
                    }
                }

                if (fastBGRA32 && !needModulate && srcStridePx > 0) {
                    const uint32_t *sRow32 = (const uint32_t *)sRow;
                    uint32_t *dRow32 = (uint32_t *)dRow;
                    uint32_t srcOr = (srcFmt == 12u) ? 0xff000000u : 0u;
                    uint32_t dstOr = (dstFmt == 12u) ? 0xff000000u : 0u;
                    int32_t maxTx = srcStridePx - 1;
                    if (!doBlend) {
                        uint32_t m = srcOr | dstOr;
                        for (int32_t px = ix0; px < ix1; ++px, uCur += du_dx) {
                            int32_t tx = uCur >> 16;
                            if (tx < 0) tx = 0; else if (tx > maxTx) tx = maxTx;
                            dRow32[px] = sRow32[tx] | m;
                        }
                    } else {
                        for (int32_t px = ix0; px < ix1; ++px, uCur += du_dx) {
                            int32_t tx = uCur >> 16;
                            if (tx < 0) tx = 0; else if (tx > maxTx) tx = maxTx;
                            uint32_t sc = sRow32[tx] | srcOr;
                            uint32_t sa = sc >> 24;
                            if (sa == 0u) continue;
                            if (sa == 255u && tintAlpha == 255u) dRow32[px] = sc | dstOr;
                            else dRow32[px] = ios1_blend_premul_over(sc, dRow32[px], tintAlpha) | dstOr;
                        }
                    }
                    continue;
                }

                for (int32_t px = ix0; px < ix1; ++px, uCur += du_dx) {
                    int32_t tx = uCur >> 16;
                    if (tx < 0) tx = 0;
                    if (srcStridePx > 0 && tx >= srcStridePx) tx = srcStridePx - 1;
                    int32_t sOff = sRowOff + tx * (int32_t)srcBpp;
                    if ((uint32_t)(sOff + (int32_t)srcBpp) > srcSize) continue;
                    uint32_t col = fastBGRA32
                        ? ((srcFmt == 12u) ? (*(const uint32_t *)((const uint8_t *)src->kernVA + sOff) | 0xff000000u)
                                           : *(const uint32_t *)((const uint8_t *)src->kernVA + sOff))
                        : ios1_read_pixel_bgra((const uint8_t *)src->kernVA + sOff, srcFmt);
                    if (needModulate) col = ios1_modulate_color(col, colorWord);
                    uint8_t *dp = dRow + px * (int32_t)dstBpp;
                    if (doBlend) {
                        uint32_t dpx = fastBGRA32 ? *(uint32_t *)dp : ios1_read_pixel_bgra(dp, dstFmt);
                        uint32_t outc = ios1_blend_premul_over(col, dpx, tintAlpha);
                        if (fastBGRA32) *(uint32_t *)dp = outc;
                        else ios1_write_pixel_bgra(dp, dstFmt, outc);
                    } else {
                        if (fastBGRA32) *(uint32_t *)dp = (dstFmt == 12u) ? (col | 0xff000000u) : col;
                        else ios1_write_pixel_bgra(dp, dstFmt, col);
                    }
                }
            }
            return;
        }
    }

    for (int t = 0; t < 2; ++t) {
        int i0 = triIdx[t][0], i1 = triIdx[t][1], i2 = triIdx[t][2];
        int64_t x0 = vx[i0] >> 8, y0 = vy[i0] >> 8;
        int64_t x1 = vx[i1] >> 8, y1 = vy[i1] >> 8;
        int64_t x2 = vx[i2] >> 8, y2 = vy[i2] >> 8;
        int64_t area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
        if (area == 0) continue;
        if (area < 0) {
            int tmp = i1; i1 = i2; i2 = tmp;
            int64_t tx = x1; x1 = x2; x2 = tx;
            int64_t ty = y1; y1 = y2; y2 = ty;
            area = -area;
        }
        /* Edge step increments per +1 pixel in X (256 in 24.8) */
        int64_t dw0_dx = (y1 - y2) << 8, dw1_dx = (y2 - y0) << 8;
        int64_t u0 = vu[i0], v0 = vv[i0];
        int64_t u1 = vu[i1], v1 = vv[i1];
        int64_t u2 = vu[i2], v2 = vv[i2];
        int64_t du_dx = isTextured ? ((u0 * dw0_dx + u1 * dw1_dx + u2 * (-dw0_dx - dw1_dx)) / area) : 0;
        int64_t dv_dx = isTextured ? ((v0 * dw0_dx + v1 * dw1_dx + v2 * (-dw0_dx - dw1_dx)) / area) : 0;

        for (int32_t py = iy0; py < iy1; ++py) {
            int32_t dRowOff = py * dstStride;
            if (dRowOff < 0 || (uint32_t)(dRowOff + ix1 * (int32_t)dstBpp) > dstSize) continue;
            uint8_t *dRow = (uint8_t *)dst->kernVA + dRowOff;
            int64_t sy = ((int64_t)py << 8) + 128;
            int64_t sx0 = ((int64_t)ix0 << 8) + 128;
            int64_t w0 = (x1 - sx0) * (y2 - sy) - (y1 - sy) * (x2 - sx0);
            int64_t w1 = (x2 - sx0) * (y0 - sy) - (y2 - sy) * (x0 - sx0);
            int64_t u = isTextured ? ((w0 * u0 + w1 * u1 + (area - w0 - w1) * u2) / area) : 0;
            int64_t v = isTextured ? ((w0 * v0 + w1 * v1 + (area - w0 - w1) * v2) / area) : 0;

            for (int32_t px = ix0; px < ix1; ++px, w0 += dw0_dx, w1 += dw1_dx, u += du_dx, v += dv_dx) {
                if (w0 < 0 || w1 < 0 || (area - w0 - w1) < 0) continue;

                uint32_t col;
                if (isTextured) {
                    int32_t tx = (int32_t)(u >> 16);
                    int32_t ty = (int32_t)(v >> 16);
                    if (tx < 0) tx = 0;
                    if (ty < 0) ty = 0;
                    int32_t sOff = ty * srcStride + tx * (int32_t)srcBpp;
                    if (sOff < 0 || (uint32_t)(sOff + (int32_t)srcBpp) > srcSize) continue;
                    col = ios1_read_pixel_bgra((const uint8_t *)src->kernVA + sOff, srcFmt);
                    if (needModulate) col = ios1_modulate_color(col, colorWord);
                } else {
                    col = colorWord;
                }

                uint8_t *dp = dRow + px * (int32_t)dstBpp;
                if (doBlend) {
                    uint32_t dpx = ios1_read_pixel_bgra(dp, dstFmt);
                    ios1_write_pixel_bgra(dp, dstFmt, ios1_blend_premul_over(col, dpx, isTextured ? tintAlpha : 255u));
                } else {
                    ios1_write_pixel_bgra(dp, dstFmt, col);
                }
            }
        }
    }
}

extern "C" uint32_t n31_ios1_active_scanout_id(void);
extern "C" int n31_ios1_has_swapped(void);
extern "C" void n31_ios1_present_active(void);
extern "C" void n31_mbx_dcache_clean_inv_all(void);

bool AppleMBXSharedUserClient::execIOS1CommandBuffer(uint32_t usedBytes)
{
    if (!ios1CmdKern || usedBytes < 20u) return false;
    if (usedBytes > (65536u - 16u)) usedBytes = 65536u - 16u;
    const uint8_t *base = (const uint8_t *)ios1CmdKern + 16u;
    uint32_t off = 0;
    static uint32_t sOtherLog = 0;
    static bool sIos1ClearedFB = false;
    uint32_t activeId = n31_ios1_active_scanout_id();
    bool wroteActive = false;
    while (off + 20u <= usedBytes) {
        const uint32_t *hdr = (const uint32_t *)(base + off);
        uint32_t totalLen = hdr[0];
        uint32_t cmdType = hdr[1];
        uint32_t payloadBytes = hdr[2];
        uint32_t numSrc = hdr[3];
        uint32_t numDst = hdr[4];
        uint32_t alignedLen = (totalLen + 3u) & ~3u;
        if (totalLen < 16u || off + 4u + alignedLen > usedBytes) break;

        const uint32_t *srcIDs = hdr + 5;
        const uint32_t *dstIDs = srcIDs + numSrc;
        const uint32_t *payload = dstIDs + numDst;
        uint32_t payloadWords = payloadBytes / 4u;

        if (cmdType == 4u || cmdType == 5u ||
            cmdType == 6u || cmdType == 7u || cmdType == 8u || cmdType == 9u) {
            uint32_t sID = (numSrc >= 1u) ? srcIDs[0] : 0u;
            uint32_t dID = (numDst >= 1u) ? dstIDs[0] : 0u;
            if (dID) {
                MBXSurfaceRec *fb = findSurfaceById(dID);
                if (dID == ios1FbSurfID && !sIos1ClearedFB) {
                    sIos1ClearedFB = true;
                    if (fb && fb->kernVA && fb->size) bzero(fb->kernVA, fb->size);
                }
                if ((fb && fb->iosurfaceID == activeId) || (dID == ios1FbSurfID && activeId == 1u)) {
                    wroteActive = true;
                }
            }
            if (cmdType == 4u || cmdType == 5u) {
                execIOS1Blit2D(cmdType, sID, dID, payload, payloadWords);
            } else {
                execIOS1Quad3D(cmdType, sID, dID, payload, payloadWords);
            }
        } else if (sOtherLog < 12u) {
            sOtherLog++;
            IOLog("MBX1-CMD[%u] type=%u payload=%uB nsrc=%u(s0=%u) ndst=%u(d0=%u)\n",
                  sOtherLog, cmdType, payloadBytes, numSrc, numSrc ? srcIDs[0] : 0u,
                  numDst, numDst ? dstIDs[0] : 0u);
        }
        off += 4u + alignedLen;
    }
    return wroteActive;
}

IOReturn AppleMBXSharedUserClient::externalMethodIOS1(uint32_t selector, IOExternalMethodArguments *args)
{
    IOReturn ret = kIOReturnUnsupported;
    IOLockLock(clientLock);

    switch (selector) {
    case 0: /* OpenClient */
    case 1: /* CloseClient */
        ret = kIOReturnSuccess;
        break;

    case 3: /* mbxCreateSurface(coreSurfaceID) -> mbxSurfaceID */
        if (args->scalarInputCount >= 1 && args->scalarOutputCount >= 1) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            ret = handleBindIOSurface((uint32_t)args->scalarInput[0], 0u, out);
            if (ret == kIOReturnSuccess) args->scalarOutput[0] = out[0];
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 4: /* mbxReleaseSurface(mbxSurfaceID) */
        if (args->scalarInputCount >= 1) {
            ret = handleFreeSurface((uint32_t)args->scalarInput[0]);
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 5: /* mbxCreateWiredSurface(coreSurfaceID) -> (mbxSurfaceID, gpuAddr) */
        if (args->scalarInputCount >= 1 && args->scalarOutputCount >= 2) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            ret = handleBindIOSurface((uint32_t)args->scalarInput[0], 0u, out);
            if (ret == kIOReturnSuccess) {
                args->scalarOutput[0] = out[0];
                args->scalarOutput[1] = out[2];
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 6: /* GetCommandBuffer() -> cmdBufHdrVA */
        if (args->scalarOutputCount >= 1) {
            if (!ios1CmdDesc) {
                ios1CmdDesc = IOBufferMemoryDescriptor::withOptions(
                    kIODirectionInOut | kIOMemoryKernelUserShared, 65536u, 4096u);
                if (!ios1CmdDesc) { ret = kIOReturnNoMemory; break; }
                ios1CmdKern = ios1CmdDesc->getBytesNoCopy();
                bzero(ios1CmdKern, 65536u);
                ios1CmdMap = ios1CmdDesc->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
                if (!ios1CmdMap) { ret = kIOReturnNoMemory; break; }
                ios1CmdUserVA = (uint32_t)ios1CmdMap->getAddress();
                uint32_t *hdr = (uint32_t *)ios1CmdKern;
                hdr[0] = 65536u - 16u;
                hdr[1] = 0u;
                hdr[2] = 0u;
                hdr[3] = ios1CmdUserVA + 16u;
                /* Flush VIPT cache so user space sees the initialized cmdbuf header! */
                n31_mbx_dcache_clean_inv_all();
            }
            args->scalarOutput[0] = ios1CmdUserVA;
            ret = kIOReturnSuccess;
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 7: /* SubmitCommandBuffer() -> cmdBufHdrVA */
        if (ios1CmdKern) {
            /* Clean+inv BEFORE reading hdr[1] so Cortex-A5 VIPT 2-color aliasing cannot
             * return a stale usedBytes or stale command/pixel cache lines! */
            n31_mbx_dcache_clean_inv_all();
            volatile uint32_t *hdr = (volatile uint32_t *)ios1CmdKern;
            uint32_t used = hdr[1];
            bool wroteFB = execIOS1CommandBuffer(used);
            hdr[1] = 0u;
            /* Clean+inv AFTER clearing hdr[1] = 0 so BOTH user space (color 0) sees
             * hdr[1] == 0 AND MIPI-DSI DMA sees all rendered framebuffer pixels! */
            n31_mbx_dcache_clean_inv_all();
            if (args->scalarOutputCount >= 1) args->scalarOutput[0] = ios1CmdUserVA;
            if (wroteFB && !n31_ios1_has_swapped()) {
                /* Only push directly before SwapEnd starts; once IOMobileFramebufferSwapEnd
                 * is active, n31_present_thread owns MIPI-DSI exclusively (zero DSI races!). */
                IOLockUnlock(clientLock);
                n31_ios1_present_active();
                return kIOReturnSuccess;
            }
            ret = kIOReturnSuccess;
        } else {
            ret = kIOReturnNotReady;
        }
        break;

    case 8: /* GetFramebufferSurface() -> fbMbxSurfaceID */
        if (args->scalarOutputCount >= 1) {
            if (!ios1FbSurfID) {
                uint32_t out[5] = {0, 0, 0, 0, 0};
                if (handleBindIOSurface(1u, 0u, out) == kIOReturnSuccess)
                    ios1FbSurfID = out[0];
            }
            args->scalarOutput[0] = ios1FbSurfID;
            ret = ios1FbSurfID ? kIOReturnSuccess : kIOReturnNotReady;
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 9: /* GetFramebufferInfo() -> 172B */
        if (args->structureOutput && args->structureOutputSize >= 172u) {
            bzero(args->structureOutput, 172u);
            args->structureOutputSize = 172u;
            ret = kIOReturnSuccess;
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 10: /* FinishSurface(mbxSurfaceID) */
        ret = kIOReturnSuccess;
        break;

    case 21: /* mbxWrapSurface(userVA, size) -> (mbxSurfaceID, coreSurfaceID) */
        if (args->scalarInputCount >= 2 && args->scalarOutputCount >= 2) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            ret = handleWrapSurface((uint32_t)args->scalarInput[0], (uint32_t)args->scalarInput[1], out);
            if (ret == kIOReturnSuccess) {
                args->scalarOutput[0] = out[0];
                args->scalarOutput[1] = 0u;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    default:
        IOLog("AppleMBX1: unknown sel=%u in=%u out=%u sIn=%u sOut=%u\n",
              selector, args->scalarInputCount, args->scalarOutputCount,
              args->structureInputSize, args->structureOutputSize);
        ret = kIOReturnUnsupported;
        break;
    }

    IOLockUnlock(clientLock);
    return ret;
}

IOReturn AppleMBXSharedUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                  IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
    (void)dispatch; (void)target; (void)reference;
    if (!args) return kIOReturnBadArgument;
    if (gN31DetectedIOSMajor == 1u) {
        return externalMethodIOS1(selector, args);
    }

    IOReturn ret = kIOReturnUnsupported;
    /* Only flush in-flight async ISP when freeing/finishing a surface that is actually
     * referenced by the in-flight ISP (or freeing devmem while ISP is active).
     * New allocations (sel=2,3,4,6) use deferred MMU TLB invalidation in n31_mbx_hw.c,
     * eliminating mid-animation stalls during folder open, Home swipe, and app launch! */
    if ((selector == 5 || selector == 10) && args->scalarInputCount >= 1) {
        if (n31_mbx_surface_in_flight((uint32_t)args->scalarInput[0])) {
            n31_mbx_flush_inflight();
        }
    } else if (selector == 7) {
        n31_mbx_flush_inflight();
    }
    IOLockLock(clientLock);

    switch (selector) {
    case 0: /* GetSharedToken */
        if (args->scalarOutputCount >= 1) {
            args->scalarOutput[0] = sharedToken;
            ret = kIOReturnSuccess;
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 1: /* CloseShared (iOS 2.x/3.x) */
        ret = kIOReturnSuccess;
        break;

    case 2: /* BindIOSurface(iosurfaceID, flags) -> 20B */
        if (args->scalarInputCount >= 1 && args->structureOutput && args->structureOutputSize >= 20u) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            uint32_t flags = (args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 0u;
            ret = handleBindIOSurface((uint32_t)args->scalarInput[0], flags, out);
            if (ret == kIOReturnSuccess) {
                memcpy(args->structureOutput, out, 20u);
                args->structureOutputSize = 20u;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 3: /* AllocateDeviceSurface(alignedSize, flags) -> 20B */
        if (args->scalarInputCount >= 1 && args->structureOutput && args->structureOutputSize >= 20u) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            uint32_t flags = (args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 1u;
            ret = handleAllocSurface((uint32_t)args->scalarInput[0], flags, out, false);
            if (ret == kIOReturnSuccess) {
                memcpy(args->structureOutput, out, 20u);
                args->structureOutputSize = 20u;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 4: /* WrapSurface(userVA, size, flags) -> 20B */
        if (args->scalarInputCount >= 2 && args->structureOutput && args->structureOutputSize >= 20u) {
            uint32_t out[5] = {0, 0, 0, 0, 0};
            ret = handleWrapSurface((uint32_t)args->scalarInput[0], (uint32_t)args->scalarInput[1], out);
            if (ret == kIOReturnSuccess) {
                memcpy(args->structureOutput, out, 20u);
                args->structureOutputSize = 20u;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 5: /* FreeDeviceSurface(surfaceID) */
        if (args->scalarInputCount >= 1) {
            ret = handleFreeSurface((uint32_t)args->scalarInput[0]);
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 6: /* AllocateDeviceMemory(flags, size, align) -> 24B */
        if (args->scalarInputCount >= 2 && args->structureOutput && args->structureOutputSize >= 24u) {
            uint32_t out[6] = {0, 0, 0, 0, 0, 0};
            uint32_t align = (args->scalarInputCount >= 3) ? (uint32_t)args->scalarInput[2] : 4096u;
            ret = handleAllocDevMem((uint32_t)args->scalarInput[0], (uint32_t)args->scalarInput[1], align, out);
            if (ret == kIOReturnSuccess) {
                memcpy(args->structureOutput, out, 24u);
                args->structureOutputSize = 24u;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 7: /* FreeDeviceMemory(memID) */
        if (args->scalarInputCount >= 1) {
            ret = handleFreeDevMem((uint32_t)args->scalarInput[0]);
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 8: /* AllocateRenderTarget(width, height, flags) -> 32B (iOS 2/3) or 36B (iOS 4) */
        if (args->scalarInputCount >= 2 && args->structureOutput && args->structureOutputSize >= 32u) {
            uint32_t w = (uint32_t)args->scalarInput[0];
            uint32_t h = (uint32_t)args->scalarInput[1];
            uint32_t flags = (args->scalarInputCount >= 3) ? (uint32_t)args->scalarInput[2] : 0u;
            /* PowerVR MBX Lite uses 8x16 pixel tiles (e.g. 240x432 -> 30x27, 320x576 -> 40x36).
             * MBXGLEngine computes CORE(0x85c) from ((nx-1)<<19)&0x07f00000 | ((ny-1)<<10). */
            uint32_t nx = (w + 7u) / 8u;
            uint32_t ny = (h + 15u) / 16u;
            if (!nx) nx = 1u;
            if (!ny) ny = 1u;
            if (args->structureOutputSize >= 36u) {
                uint32_t rtSyncUser = 0;
                (void)allocSyncSlot(&rtSyncUser);
                uint32_t rt[9] = {
                    gNextRenderTargetID++, rtSyncUser, nx, 0u, ny, 0u, nx, ny, flags
                };
                memcpy(args->structureOutput, rt, 36u);
                args->structureOutputSize = 36u;
            } else {
                uint32_t rt[8] = {
                    gNextRenderTargetID++, nx, 0u, ny, 0u, nx, ny, flags
                };
                memcpy(args->structureOutput, rt, 32u);
                args->structureOutputSize = 32u;
            }
            ret = kIOReturnSuccess;
        } else {
            IOLog("AppleMBX: AllocateRenderTarget bad args in=%u outSz=%u\n",
                  (unsigned)args->scalarInputCount, (unsigned)args->structureOutputSize);
            ret = kIOReturnBadArgument;
        }
        break;

    case 9: /* FreeRenderTarget(rtID) */
        ret = kIOReturnSuccess;
        break;

    case 10: /* FinishSurface(surfaceID) */
    case 11: /* TestSurface(surfaceID) */
        if (args->scalarInputCount >= 1 && syncKernBase) {
            uint32_t sid = (uint32_t)args->scalarInput[0];
            if (selector == 10) {
                /* Wait for in-flight ISP and invalidate L1 D-cache before returning
                 * from glFinish / FinishSurface so CPU readback sees rendered pixels. */
                IOLockUnlock(clientLock);
                n31_mbx_flush_inflight();
                n31_mbx_dcache_clean_inv_all();
                IOLockLock(clientLock);
                MBXSurfaceRec *s = findSurfaceById(sid);
                if (s && s->syncSlot < (MBX_SYNC_PAGE_BYTES / 4u)) {
                    syncKernBase[s->syncSlot] = 1u;
                }
            } else if (!n31_mbx_surface_in_flight(sid)) {
                MBXSurfaceRec *s = findSurfaceById(sid);
                if (s && s->syncSlot < (MBX_SYNC_PAGE_BYTES / 4u)) {
                    syncKernBase[s->syncSlot] = 1u;
                }
            }
        }
        ret = kIOReturnSuccess;
        break;

    case 12: /* WireDeviceSurface(surfaceID) -> gpuAddr */
        if (args->scalarInputCount >= 1 && args->scalarOutputCount >= 1) {
            MBXSurfaceRec *s = findSurfaceById((uint32_t)args->scalarInput[0]);
            if (s && s->gpuAddr) {
                args->scalarOutput[0] = s->gpuAddr;
                ret = kIOReturnSuccess;
            } else {
                ret = kIOReturnNotFound;
            }
        } else {
            ret = kIOReturnBadArgument;
        }
        break;

    case 13: /* UnwireDeviceSurface(surfaceID) */
        ret = kIOReturnSuccess;
        break;

    default:
        IOLog("AppleMBX: SharedClient unknown sel=%u in=%u/%u out=%u/%u\n",
              selector, args->scalarInputCount, args->structureInputSize,
              args->scalarOutputCount, args->structureOutputSize);
        ret = kIOReturnUnsupported;
        break;
    }

    IOLockUnlock(clientLock);
    return ret;
}

/* -------------------------------------------------------------------------- */
/* Context UserClient (type=1)                                                */
/* -------------------------------------------------------------------------- */

class AppleMBXContextUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleMBXContextUserClient);

public:
    task_t ownerTask;
    AppleMBXSharedUserClient *boundShared;
    IOBufferMemoryDescriptor *cmdDesc[2];
    IOMemoryMap *cmdUserMap[2];
    uint32_t *cmdKernVA[2];
    uint32_t cmdUserVA[2];
    int curBuf;
    bool boostedPrio;

    virtual bool initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties);
    virtual bool start(IOService *provider);
    virtual IOReturn clientClose(void);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);

private:
    void resetCmdHeader(int idx);
    void executeCommandBuffer(int idx);
};

OSDefineMetaClassAndStructors(AppleMBXContextUserClient, IOUserClient);

bool AppleMBXContextUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type, OSDictionary *properties)
{
    if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties))
        return false;
    ownerTask = owningTask;
    boundShared = 0;
    for (int i = 0; i < 2; ++i) {
        cmdDesc[i] = 0;
        cmdUserMap[i] = 0;
        cmdKernVA[i] = 0;
        cmdUserVA[i] = 0;
    }
    curBuf = 0;
    boostedPrio = false;
    return true;
}

void AppleMBXContextUserClient::resetCmdHeader(int idx)
{
    if (!cmdKernVA[idx]) return;
    cmdKernVA[idx][0] = MBX_CMD_BUF_BYTES - 16u;  /* capacity */
    cmdKernVA[idx][1] = 0u;                       /* used */
    cmdKernVA[idx][2] = 0u;                       /* flags */
    cmdKernVA[idx][3] = cmdUserVA[idx] + 16u;     /* payloadPtr */
}

bool AppleMBXContextUserClient::start(IOService *provider)
{
    if (!IOUserClient::start(provider))
        return false;

    for (int i = 0; i < 2; ++i) {
        cmdDesc[i] = IOBufferMemoryDescriptor::withOptions(
            kIODirectionInOut | kIOMemoryKernelUserShared, MBX_CMD_BUF_BYTES, 4096u);
        if (!cmdDesc[i]) return false;
        cmdKernVA[i] = (uint32_t *)cmdDesc[i]->getBytesNoCopy();
        bzero(cmdKernVA[i], MBX_CMD_BUF_BYTES);

        cmdUserMap[i] = cmdDesc[i]->createMappingInTask(ownerTask, 0, kIOMapAnywhere | kIOMapCopybackCache);
        if (!cmdUserMap[i]) return false;
        cmdUserVA[i] = (uint32_t)cmdUserMap[i]->getAddress();
        resetCmdHeader(i);
    }
    return true;
}

IOReturn AppleMBXContextUserClient::clientClose(void)
{
    n31_mbx_flush_inflight();
    if (boundShared) {
        boundShared->release();
        boundShared = 0;
    }
    for (int i = 0; i < 2; ++i) {
        if (cmdUserMap[i]) { cmdUserMap[i]->release(); cmdUserMap[i] = 0; }
        if (cmdDesc[i]) { cmdDesc[i]->release(); cmdDesc[i] = 0; }
        cmdKernVA[i] = 0;
    }
    terminate();
    return kIOReturnSuccess;
}

void AppleMBXContextUserClient::executeCommandBuffer(int idx)
{
    uint32_t *kva = cmdKernVA[idx];
    if (!kva) return;
    if (!boostedPrio) {
        /* Elevate the primary compositor context (first context = SpringBoard RenderServer)
         * to Real-Time Time-Constraint policy (prio 96 > BASEPRI_KERNEL 81) so VIC1 IRQ 53
         * preempts NAND/USB/app threads immediately without slow_wake jitter! */
        boostedPrio = true;
        static int gCtxNum = 0;
        int cnum = ++gCtxNum;
        if (cnum == 1) {
            /* Elevate primary compositor (SpringBoard RenderServer) to RT EDF policy with
             * 14.0ms constraint: beats all BASEPRI_KERNEL (81) threads (USB/NAND/BSD) and
             * apps (31), while EDF-yielding instantly to tighter RT threads: VS0/VS1 (0.5ms),
             * Touch (1.0ms), and n31_present_thread (2.5ms)! */
            AbsoluteTime period_abs, comp_abs, constr_abs;
            nanoseconds_to_absolutetime(16667000ULL, &period_abs);
            nanoseconds_to_absolutetime(8000000ULL, &comp_abs);
            nanoseconds_to_absolutetime(14000000ULL, &constr_abs);
            uint64_t p64 = 0, c64 = 0, x64 = 0;
            memcpy(&p64, &period_abs, sizeof(p64));
            memcpy(&c64, &comp_abs, sizeof(c64));
            memcpy(&x64, &constr_abs, sizeof(x64));
            thread_time_constraint_policy_data_t rt = {
                (uint32_t)p64, (uint32_t)c64, (uint32_t)x64, TRUE
            };
            kern_return_t kr = thread_policy_set(current_thread(), THREAD_TIME_CONSTRAINT_POLICY,
                                                 (thread_policy_t)&rt, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
            IOLog("AppleMBX: ctx#%d RT policy (period=%u comp=%u constr=%u) kr=%d\n",
                  cnum, (unsigned)p64, (unsigned)c64, (unsigned)x64, kr);
        } else {
            thread_precedence_policy_data_t prec = { 8 };
            kern_return_t kr = thread_policy_set(current_thread(), THREAD_PRECEDENCE_POLICY,
                                                 (thread_policy_t)&prec, THREAD_PRECEDENCE_POLICY_COUNT);
            if (cnum <= 4)
                IOLog("AppleMBX: ctx#%d thread prio boost imp=8 kr=%d\n", cnum, kr);
        }
    }
    uint32_t cap = MBX_CMD_BUF_BYTES - 16u;
    uint32_t used = kva[1];
    if (used == 0) return;
    if (used > cap) used = cap;

    const uint8_t *base = (const uint8_t *)kva + 16u;
    uint32_t off = 0;
    static uint32_t unknownLog = 0;

    while (off + 20u <= used) {
        const uint32_t *pkt = (const uint32_t *)(base + off);
        uint32_t totalBytesMinus4 = pkt[0];
        uint32_t cmdType = pkt[1];
        uint32_t payloadBytes = pkt[2];
        uint32_t numSurfacesUsed = pkt[3];
        uint32_t surfaceSlots = pkt[4];

        if (totalBytesMinus4 < 16u || off + 4u + totalBytesMinus4 > used) {
            break;
        }
        uint32_t hdrBytes = 20u + surfaceSlots * 4u;
        if (hdrBytes > 4u + totalBytesMinus4) {
            break;
        }
        uint32_t availPayload = (4u + totalBytesMinus4) - hdrBytes;
        if (payloadBytes > availPayload) payloadBytes = availPayload;

        const uint32_t *surfaceIDs = &pkt[5];
        uint32_t nSurf = (numSurfacesUsed <= surfaceSlots) ? numSurfacesUsed : surfaceSlots;
        const uint8_t *payload = base + off + hdrBytes;

        if (cmdType == 10u && payloadBytes >= 0x74u && gMbxHwInitialized) {
            /* Complete any prior in-flight ISP scene before cleaning caches & kicking next scene */
            n31_mbx_flush_inflight();
            if (boundShared) {
                boundShared->cleanReferencedCaches(surfaceIDs, nSurf);
            }
            const uint32_t *p32 = (const uint32_t *)payload;
            uint32_t norm_cc[36];
            const uint32_t *cc = p32;
            uint32_t hdr_sz = 0x90u;

            /* Auto-detect iOS 2.2.1 (0x74B header, TA viewport at +0x0c) vs
             * iOS 3.1.3 (0x7cB header, TA viewport at +0x14) vs iOS 4.2.1 (0x90B header, +0x3c)
             * via the constant 1e-5f (0x3727c5ac) written to CORE(0x854) & CORE(0x858). */
            uint32_t legacy_base = 0;
            if (payloadBytes >= 0x90u && p32[0x44 / 4] == 0x3727c5acu) {
                hdr_sz = 0x90u;
            } else if (payloadBytes >= 0x7cu && p32[0x1c / 4] == 0x3727c5acu && p32[0x20 / 4] == 0x3727c5acu) {
                legacy_base = 0x14u; /* iOS 3.1.3 */
                hdr_sz = 0x7cu;
            } else if (payloadBytes >= 0x74u && p32[0x14 / 4] == 0x3727c5acu && p32[0x18 / 4] == 0x3727c5acu) {
                legacy_base = 0x0cu; /* iPhone OS 2.2.1 */
                hdr_sz = 0x74u;
            } else if (payloadBytes < 0x90u) {
                off += 4u + totalBytesMinus4;
                continue;
            }

            if (legacy_base) {
                bzero(norm_cc, sizeof(norm_cc));
                const uint32_t *b = &p32[legacy_base / 4u];
                norm_cc[0x00 / 4] = p32[0];
                if (legacy_base == 0x14u) {
                    /* iOS 3.1.3 places ISP depth/color background words at +0x04..+0x10
                     * and trailing clear/preserve flags at +0x78 (b[0x64/4]). */
                    norm_cc[0x04 / 4] = p32[0x04 / 4];
                    norm_cc[0x08 / 4] = p32[0x08 / 4];
                    norm_cc[0x0c / 4] = p32[0x0c / 4];
                    norm_cc[0x10 / 4] = p32[0x10 / 4];
                    norm_cc[0x8c / 4] = b[0x64 / 4];
                }
                norm_cc[0x3c / 4] = b[0x00 / 4]; /* CORE(0x84c) w<<16 */
                norm_cc[0x40 / 4] = b[0x04 / 4]; /* CORE(0x850) h<<16 */
                norm_cc[0x44 / 4] = b[0x08 / 4]; /* CORE(0x854) 1e-5f */
                norm_cc[0x48 / 4] = b[0x0c / 4]; /* CORE(0x858) 1e-5f */
                norm_cc[0x4c / 4] = b[0x10 / 4]; /* CORE(0x85c) ta_cfg */
                norm_cc[0x50 / 4] = b[0x14 / 4]; /* CORE(0x630) depth/ctrl */
                norm_cc[0x54 / 4] = b[0x18 / 4];
                norm_cc[0x58 / 4] = b[0x1c / 4];
                norm_cc[0x5c / 4] = b[0x20 / 4];
                norm_cc[0x60 / 4] = b[0x24 / 4]; /* raw_bg clear color */
                norm_cc[0x64 / 4] = b[0x28 / 4]; /* aa/scale */
                norm_cc[0x68 / 4] = b[0x2c / 4];
                norm_cc[0x6c / 4] = b[0x30 / 4];
                norm_cc[0x14 / 4] = b[0x34 / 4]; /* raw_mode pixel format */
                norm_cc[0x20 / 4] = b[0x38 / 4]; /* clip0 CORE(0x654) */
                norm_cc[0x24 / 4] = b[0x3c / 4]; /* clip1 CORE(0x658) */
                norm_cc[0x18 / 4] = b[0x40 / 4]; /* dst gpuAddr CORE(0x65c) */
                norm_cc[0x1c / 4] = b[0x44 / 4]; /* stride CORE(0x660) */
                norm_cc[0x7c / 4] = b[0x54 / 4]; /* grid (nx-1)|((ny-1)<<16) */
                norm_cc[0x70 / 4] = b[0x58 / 4]; /* trailing config word */
                cc = norm_cc;
            }

            const uint32_t *ta_words = (const uint32_t *)(payload + hdr_sz);
            uint32_t ta_nwords = (payloadBytes - hdr_sz) / 4u;

            bool async_ok = (nSurf <= MBX_MAX_INFLIGHT_SURFS);
            uint64_t mbx_t0 = n31_read_usec_raw();
            IOLockLock(gMbxLock);
            int kr_mbx = n31_mbx_kick_gles_scene(cc, ta_words, ta_nwords);
            gN31ProfMbxKicks++;
            gN31ProfMbxUs += (uint32_t)(n31_read_usec_raw() - mbx_t0);
            if (kr_mbx == 0 && (cc[0x1c / 4] == 240u || cc[0x1c / 4] == 120u)) {
                gN31MbxRenderedScanout = 1u;
            }
            if (kr_mbx == 0 && async_ok) {
                gInFlight.active = true;
                gInFlight.dstGpuAddr = cc[0x18 / 4];
                gInFlight.nSurf = nSurf;
                for (uint32_t k = 0; k < nSurf; ++k) gInFlight.surfaceIDs[k] = surfaceIDs[k];
                if (boundShared) {
                    boundShared->retain();
                    gInFlight.shared = boundShared;
                } else {
                    gInFlight.shared = 0;
                }
                IOLockUnlock(gMbxLock);
            } else {
                if (kr_mbx == 0) (void)n31_mbx_wait_isp();
                IOLockUnlock(gMbxLock);
                if (boundShared) {
                    boundShared->invalidateTargetCache(cc[0x18 / 4]);
                    boundShared->releaseSyncRefs(surfaceIDs, nSurf);
                }
            }
#if 0
            if (cc[0x1c / 4] == 240u || cc[0x1c / 4] == 320u) {
                extern volatile vm_offset_t gN31ActiveFbVirt;
                extern volatile uint32_t gN31ActiveFbFmt;
                extern vm_offset_t gN31FbVirt;
                vm_offset_t fbva = gN31ActiveFbVirt ? gN31ActiveFbVirt : gN31FbVirt;
                static uint32_t greenLogs = 0;
                static uint32_t blackLogs = 0;
                uint32_t s_ok = 0, s_fail = 0, s_rearm = 0;
                n31_mbx_hw_get_stats(&s_ok, &s_fail, &s_rearm);
                if (fbva && gN31ActiveFbFmt != 0x4c353635u && (greenLogs < 4u || (s_ok > 15u && blackLogs < 4u))) {
                    uint32_t *fb = (uint32_t *)fbva;
                    /* Invalidate only the 4 sampled cache lines (~0.2 us) since scanout skips L1 wipe */
                    n31_mbx_dcache_inv((void *)&fb[24u * 240u + 10u], 32u);
                    n31_mbx_dcache_inv((void *)&fb[24u * 240u + 120u], 32u);
                    n31_mbx_dcache_inv((void *)&fb[120u * 240u + 10u], 32u);
                    n31_mbx_dcache_inv((void *)&fb[240u * 240u + 120u], 32u);
                    uint32_t px1 = fb[24u * 240u + 10u] & 0x00ffffffu;
                    uint32_t px2 = fb[24u * 240u + 120u] & 0x00ffffffu;
                    uint32_t px3 = fb[120u * 240u + 10u] & 0x00ffffffu;
                    uint32_t px4 = fb[240u * 240u + 120u] & 0x00ffffffu;
                    bool is_green = (greenLogs < 4u) && (px1 == 0x0084a542u || px2 == 0x0084a542u || px3 == 0x0084a542u);
                    bool is_black = (s_ok > 15u && blackLogs < 4u) && (px1 == 0u && px2 == 0u && px3 == 0u && px4 == 0u);
                    static uint32_t dumpNextAfterBlack = 0;
                    bool is_next = (dumpNextAfterBlack != 0u && s_ok == dumpNextAfterBlack);
                    if (is_next) dumpNextAfterBlack = 0;
                    if (is_green || is_black || is_next) {
                        if (is_green) ++greenLogs;
                        if (is_black) {
                            ++blackLogs;
                            if (blackLogs == 1u) dumpNextAfterBlack = s_ok + 1u;
                        }
                        extern volatile uint32_t gN31MbxLastNzTiles, gN31MbxLastReg0W0, gN31MbxLastReg0W1, gN31MbxLastBells;
                        IOLog("N31MBX: %s! scene=%u rearms=%u ta_n=%u nz=%u bells=%u reg0=%08x/%08x cc14=%08x cc60=%08x dst=%08x stride=%u\n",
                              is_green ? "GREEN #84a542" : (is_black ? "BLACK FLASH" : "NORMAL AFTER BLACK"),
                              s_ok, s_rearm, ta_nwords, gN31MbxLastNzTiles, gN31MbxLastBells,
                              gN31MbxLastReg0W0, gN31MbxLastReg0W1,
                              cc[0x14 / 4], cc[0x60 / 4], cc[0x18 / 4], cc[0x1c / 4]);
                        /* Also scan ALL 0x1xxxxxxx blocks for any clip/opaque/b4/b7/last-prim across the TA buffer! */
                        if (is_black || is_next) {
                            uint32_t sk = 0, n_op = 0, n_tr = 0, n_clip = 0, n_b4 = 0, last_prim = 0, logged_b7 = 0, logged_c0 = 0;
                            while (sk < ta_nwords) {
                                uint32_t sw = ta_words[sk];
                                if ((sw >> 28) == 0x8u) {
                                    uint32_t m = sw & 0xffffu, nd = 0;
                                    while (m) { m &= m - 1u; ++nd; }
                                    sk += 1u + nd;
                                    if (sk < ta_nwords && (ta_words[sk] >> 28) == 0x9u) {
                                        uint32_t a = (ta_words[sk] >> 16) & 0xfffu, e = ta_words[sk] & 0xfffu;
                                        sk += 1u + ((e >= a) ? 2u * (e - a + 1u) : 0u);
                                    }
                                } else if ((sw >> 24) == 0xa0u) {
                                    uint32_t a = (sw >> 16) & 0xffu, e = sw & 0xffu;
                                    if (!logged_c0 && a == 0u && sk + 8u < ta_nwords) {
                                        logged_c0 = 1;
                                        IOLog("N31MBX: %s c0..c1 @%u (%08x): %08x %08x %08x %08x | %08x %08x %08x %08x\n",
                                              is_black ? "BLK" : "NRM", sk, sw,
                                              ta_words[sk+1], ta_words[sk+2], ta_words[sk+3], ta_words[sk+4],
                                              ta_words[sk+5], ta_words[sk+6], ta_words[sk+7], ta_words[sk+8]);
                                    }
                                    sk += 1u + ((e >= a) ? 4u * (e - a + 1u) : 0u);
                                } else if ((sw >> 28) == 0x1u) {
                                    uint32_t m = sw & 0xfffu, pos = sk + 1u;
                                    for (uint32_t b = 0; b <= 11u && pos < ta_nwords; ++b) {
                                        if (!(m & (1u << b))) continue;
                                        uint32_t cnt = (b == 2u || b == 3u) ? 3u : (b == 7u ? 6u : 1u);
                                        if (b == 0u) {
                                            uint32_t b0 = ta_words[pos];
                                            uint32_t pt = (b0 >> 12) & 7u;
                                            if (pt == 0u) ++n_op;
                                            else if (pt == 2u) ++n_tr;
                                            else if (pt == 6u || pt == 7u) {
                                                ++n_clip;
                                                IOLog("N31MBX: %s clip @%u m=%03x b0=%08x\n", is_black ? "BLK" : "NRM", sk, m, b0);
                                            }
                                        }
                                        if (b == 4u && ta_words[pos] != 0u) {
                                            ++n_b4;
                                            IOLog("N31MBX: %s b4 @%u val=%08x\n", is_black ? "BLK" : "NRM", sk, ta_words[pos]);
                                        }
                                        if (b == 7u && !logged_b7 && pos + 5u < ta_nwords) {
                                            logged_b7 = 1;
                                            IOLog("N31MBX: %s b7 @%u: %08x %08x %08x %08x %08x %08x\n",
                                                  is_black ? "BLK" : "NRM", pos,
                                                  ta_words[pos], ta_words[pos+1], ta_words[pos+2],
                                                  ta_words[pos+3], ta_words[pos+4], ta_words[pos+5]);
                                        }
                                        pos += cnt;
                                    }
                                    sk = pos;
                                } else if ((sw >> 28) == 0x4u || (sw >> 28) == 0x5u) {
                                    last_prim = sk;
                                    ++sk;
                                } else {
                                    ++sk;
                                }
                            }
                            IOLog("N31MBX: %s summary op=%u tr=%u clip=%u b4=%u last_prim@%u: %08x %08x %08x %08x %08x %08x\n",
                                  is_black ? "BLK" : "NRM", n_op, n_tr, n_clip, n_b4, last_prim,
                                  (last_prim+0<ta_nwords)?ta_words[last_prim+0]:0u,
                                  (last_prim+1<ta_nwords)?ta_words[last_prim+1]:0u,
                                  (last_prim+2<ta_nwords)?ta_words[last_prim+2]:0u,
                                  (last_prim+3<ta_nwords)?ta_words[last_prim+3]:0u,
                                  (last_prim+4<ta_nwords)?ta_words[last_prim+4]:0u,
                                  (last_prim+5<ta_nwords)?ta_words[last_prim+5]:0u);
                        }
                        /* Properly skip VGP 8000/9000/a000 blocks and dump first 4 real draw calls! */
                        uint32_t k = 0, draws = 0;
                        while (k < ta_nwords && draws < 4u) {
                            uint32_t w = ta_words[k];
                            if ((w >> 28) == 0x8u) {
                                uint32_t m = w & 0xffffu, nd = 0;
                                while (m) { m &= m - 1u; ++nd; }
                                k += 1u + nd;
                                if (k < ta_nwords && (ta_words[k] >> 28) == 0x9u) {
                                    uint32_t a = (ta_words[k] >> 16) & 0xfffu, e = ta_words[k] & 0xfffu;
                                    k += 1u + ((e >= a) ? 2u * (e - a + 1u) : 0u);
                                }
                            } else if ((w >> 24) == 0xa0u) {
                                uint32_t a = (w >> 16) & 0xffu, e = w & 0xffu;
                                k += 1u + ((e >= a) ? 4u * (e - a + 1u) : 0u);
                            } else if ((w >> 28) == 0x1u) {
                                uint32_t m = w & 0xfffu, len = 1u;
                                for (uint32_t b = 0; b <= 8u; ++b)
                                    if (m & (1u << b)) len += (b == 2u || b == 3u) ? 3u : (b == 7u ? 6u : 1u);
                                if (m != 0x10u) {
                                    ++draws;
                                    IOLog("N31MBX: GREEN state#%u @%u(len=%u): %08x %08x %08x %08x %08x %08x %08x %08x\n",
                                          draws, k, len,
                                          ta_words[k], (k+1<ta_nwords)?ta_words[k+1]:0u,
                                          (k+2<ta_nwords)?ta_words[k+2]:0u, (k+3<ta_nwords)?ta_words[k+3]:0u,
                                          (k+4<ta_nwords)?ta_words[k+4]:0u, (k+5<ta_nwords)?ta_words[k+5]:0u,
                                          (k+6<ta_nwords)?ta_words[k+6]:0u, (k+7<ta_nwords)?ta_words[k+7]:0u);
                                    uint32_t p = k + len;
                                    IOLog("N31MBX: GREEN prim#%u @%u: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                                          draws, p,
                                          (p+0<ta_nwords)?ta_words[p+0]:0u, (p+1<ta_nwords)?ta_words[p+1]:0u,
                                          (p+2<ta_nwords)?ta_words[p+2]:0u, (p+3<ta_nwords)?ta_words[p+3]:0u,
                                          (p+4<ta_nwords)?ta_words[p+4]:0u, (p+5<ta_nwords)?ta_words[p+5]:0u,
                                          (p+6<ta_nwords)?ta_words[p+6]:0u, (p+7<ta_nwords)?ta_words[p+7]:0u);
                                }
                                k += len;
                            } else {
                                ++k;
                            }
                        }
                    }
                }
            }
#endif
        } else if (cmdType == 3u || cmdType == 0u) {
            /* cmdType 3 = sync/noop, cmdType 0 = cancelled/no-op 3D scene packet */
            if (boundShared) {
                boundShared->releaseSyncRefs(surfaceIDs, nSurf);
            }
        } else {
            if (unknownLog++ < 8u) {
                IOLog("AppleMBX: unhandled cmdType=%u payload=%u nSurf=%u slots=%u\n",
                      cmdType, payloadBytes, nSurf, surfaceSlots);
            }
            if (boundShared) {
                boundShared->releaseSyncRefs(surfaceIDs, nSurf);
            }
        }

        off += 4u + totalBytesMinus4;
        off = (off + 3u) & ~3u;
    }

    resetCmdHeader(idx);
}

IOReturn AppleMBXContextUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                   IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
    (void)dispatch; (void)target; (void)reference;
    if (!args) return kIOReturnBadArgument;

    switch (selector) {
    case 0: /* BindToSharedClient(sharedToken, flags) */
        if (args->scalarInputCount < 1) return kIOReturnBadArgument;
        {
            uint32_t tok = (uint32_t)args->scalarInput[0];
            AppleMBXSharedUserClient *found = 0;
            IOLockLock(gMbxLock);
            for (int i = 0; i < MBX_MAX_SHARED_CLIENTS; ++i) {
                if (gSharedClients[i] && gSharedClients[i]->sharedToken == tok) {
                    found = gSharedClients[i];
                    found->retain();
                    break;
                }
            }
            IOLockUnlock(gMbxLock);
            if (!found) return kIOReturnNotFound;
            if (boundShared) boundShared->release();
            boundShared = found;
            return kIOReturnSuccess;
        }

    case 1: /* CloseClient */
        n31_mbx_flush_inflight();
        return kIOReturnSuccess;

    case 2: /* GetCommandBuffer() -> cmdBufUserVA */
        if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
        resetCmdHeader(curBuf);
        args->scalarOutput[0] = cmdUserVA[curBuf];
        return kIOReturnSuccess;

    case 3: /* SubmitCommandBuffer(flushFlags) -> nextCmdBufUserVA */
        {
            int submitIdx = curBuf;
            executeCommandBuffer(submitIdx);
            curBuf ^= 1;
            resetCmdHeader(curBuf);
            if (args->scalarOutputCount >= 1) {
                args->scalarOutput[0] = cmdUserVA[curBuf];
            }
        }
        return kIOReturnSuccess;

    case 4: /* WaitForLastSubmission */
        n31_mbx_flush_inflight();
        return kIOReturnSuccess;

    default:
        IOLog("AppleMBX: ContextClient unknown sel=%u in=%u out=%u\n",
              selector, args->scalarInputCount, args->scalarOutputCount);
        return kIOReturnUnsupported;
    }
}

/* -------------------------------------------------------------------------- */
/* AppleMBXDevice IOService                                                   */
/* -------------------------------------------------------------------------- */

class AppleMBXDevice : public IOService {
    OSDeclareDefaultStructors(AppleMBXDevice);

public:
    virtual bool start(IOService *provider);
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};

OSDefineMetaClassAndStructors(AppleMBXDevice, IOService);

bool AppleMBXDevice::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;

    if (!gMbxLock) gMbxLock = IOLockAlloc();
    if (!gMbxFlushLock) gMbxFlushLock = IOLockAlloc();
    if (!gMbxLock || !gMbxFlushLock) return false;

    /* Allocate MBX page tables, PB/region array, aux workspace, and parameter pool
     * (normal cached DRAM with explicit ARMv7 DCCMVAC/DCIMVAC maintenance in n31_mbx_hw.c). */
    gPtDesc = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, 8u * 4096u, 4096u);
    gParamTblDesc = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut, N31_MBX_PB_PAGES * 4096u, 4096u);
    gAuxDesc = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut, N31_MBX_AUX_PAGES * 4096u, 4096u);
    gParamDesc = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut, N31_MBX_PARAM_PAGES * 4096u, 4096u);

    if (!gPtDesc || !gParamTblDesc || !gAuxDesc || !gParamDesc) {
        IOLog("AppleMBXDevice: failed to allocate DMA buffers\n");
        return false;
    }

    bzero(gPtDesc->getBytesNoCopy(), 8u * 4096u);
    bzero(gParamTblDesc->getBytesNoCopy(), N31_MBX_PB_PAGES * 4096u);
    bzero(gAuxDesc->getBytesNoCopy(), N31_MBX_AUX_PAGES * 4096u);
    bzero(gParamDesc->getBytesNoCopy(), N31_MBX_PARAM_PAGES * 4096u);

    struct n31_mbx_hw_buffers bufs;
    bzero(&bufs, sizeof(bufs));
    bufs.pt_va    = (uint32_t *)gPtDesc->getBytesNoCopy();
    bufs.pb_va    = (uint32_t *)gParamTblDesc->getBytesNoCopy();
    bufs.aux_va   = (uint32_t *)gAuxDesc->getBytesNoCopy();
    bufs.param_va = (uint32_t *)gParamDesc->getBytesNoCopy();

    if (!extract_phys_pages(gPtDesc, 8u, bufs.pt_pa) ||
        !extract_phys_pages(gParamTblDesc, N31_MBX_PB_PAGES, bufs.pb_pa) ||
        !extract_phys_pages(gAuxDesc, N31_MBX_AUX_PAGES, bufs.aux_pa) ||
        !extract_phys_pages(gParamDesc, N31_MBX_PARAM_PAGES, bufs.param_pa)) {
        IOLog("AppleMBXDevice: failed to extract physical pages\n");
        return false;
    }

    gMbxHwInitialized = (n31_mbx_hw_init(&bufs) != 0);
    if (!gMbxHwInitialized) {
        IOLog("AppleMBXDevice: hardware init failed, continuing without publishing\n");
        return false;
    }

    setProperty("ParameterBufferSize", (unsigned long long)(N31_MBX_PARAM_DATA_PAGES * 4096u), 32);
    setProperty("IOClass", "AppleMBXDevice");
    registerService();
    IOLog("AppleMBXDevice: registered PowerVR MBX Lite service\n");
    return true;
}

IOReturn AppleMBXDevice::newUserClient(task_t task, void *security, UInt32 type,
                                       OSDictionary *properties, IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = 0;

    IOUserClient *client = 0;
    if (type == 0) {
        client = new AppleMBXSharedUserClient;
    } else if (type == 1) {
        client = new AppleMBXContextUserClient;
    } else {
        IOLog("AppleMBXDevice: unsupported client type=%u\n", (unsigned int)type);
        return kIOReturnBadArgument;
    }
    if (!client) return kIOReturnNoMemory;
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

extern "C" void n31_register_mbx(IOService *provider)
{
    if (!provider) return;
    AppleMBXDevice *dev = new AppleMBXDevice;
    if (!dev) return;
    if (!dev->init()) { dev->release(); return; }
    if (!dev->attach(provider)) { dev->release(); return; }
    if (!dev->start(provider)) {
        dev->detach(provider);
        dev->release();
        return;
    }
}

#endif /* !BOARD_CONFIG_EXYNOS5420_CHAGALL */
