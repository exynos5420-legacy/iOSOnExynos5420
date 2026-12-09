/*
 * chagallte Mali-T628: IOAcceleratorES service + user client for the Mesa Panfrost GL bundle
 * (gpu/ios-gl, "Mali400GLDriverEX"). Same ABI v2 as the iOS 9 shim (xnushim5420/gpu.c):
 *   0 INFO     scalar out {gpu_id, slice_pa, slice_size, abi}, struct out exy_gpu_params
 *   1 SUBMIT   struct in {jc lo, jc hi, req}, scalar out {JS status, 0 = done}
 *   2 KLOG     struct in = string -> kernel log
 *   3 IMPORT   scalar in {uva, size} -> scalar out {gpu va}
 *   4 RELEASE  scalar in {gpu va}
 *   clientMemoryForType 0 = this client's pool slice, 1 = debug snapshot area
 * GFXShared (iOS 10) matches IOAcceleratorES and loads /System/Library/Extensions/<IOGLESBundleName>.bundle.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLib.h>

extern "C" {
void exy_mali_setup(void);
int exy_mali_client_enter(void *uc);
void exy_mali_client_gone(void *uc);
uint32_t exy_mali_params_size(void);
void exy_mali_info(int ci, uint64_t *so, uint32_t *so_cnt, void *po, uint32_t *po_size);
uint32_t exy_mali_submit(int ci, const uint32_t *in, int *bad);
uint32_t exy_mali_import(int ci, uint32_t uva, uint32_t size);
int exy_mali_release(int ci, uint32_t va);
uint32_t exy_mali_slice_pa(int ci);
uint32_t exy_mali_slice_size(int ci);
uint32_t exy_mali_wait(void);
uint32_t exy_mali_snap_pa(void);
uint32_t exy_mali_snap_size(void);
}

class IOAcceleratorES : public IOService {
    OSDeclareDefaultStructors(IOAcceleratorES);
};
OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);

class ExynosMaliT628 : public IOAcceleratorES {
    OSDeclareDefaultStructors(ExynosMaliT628);
public:
    virtual bool start(IOService *provider);
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};
OSDefineMetaClassAndStructors(ExynosMaliT628, IOAcceleratorES);

class ExynosMaliUserClient : public IOUserClient {
    OSDeclareDefaultStructors(ExynosMaliUserClient);
public:
    virtual void stop(IOService *provider);
    virtual IOReturn clientClose(void);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);
    virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory);
};
OSDefineMetaClassAndStructors(ExynosMaliUserClient, IOUserClient);

bool ExynosMaliT628::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    exy_mali_setup();
    setProperty("IOClass", "ExynosMaliT628");
    setProperty("IOGLESBundleName", "Mali400GLDriverEX");
    setProperty("IOGLESDefaultUseMetal", false);
    setProperty("IOUserClientClass", "ExynosMaliUserClient");
    registerService();
    IOLog("ExynosMaliT628: IOAcceleratorES registered (GL bundle Mali400GLDriverEX)\n");
    return true;
}

IOReturn ExynosMaliT628::newUserClient(task_t task, void *security, UInt32 type,
                                       OSDictionary *properties, IOUserClient **handler)
{
    static unsigned logs;
    if (!handler) return kIOReturnBadArgument;
    *handler = 0;
    if (logs++ < 16) IOLog("ExynosMaliT628: newUserClient type=%u\n", (unsigned)type);
    ExynosMaliUserClient *c = new ExynosMaliUserClient;
    if (!c) return kIOReturnNoMemory;
    if (!c->initWithTask(task, security, type, properties)) { c->release(); return kIOReturnNoMemory; }
    if (!c->attach(this)) { c->release(); return kIOReturnError; }
    if (!c->start(this)) { c->detach(this); c->release(); return kIOReturnError; }
    *handler = c;
    return kIOReturnSuccess;
}

void ExynosMaliUserClient::stop(IOService *provider)
{
    exy_mali_client_gone(this);
    IOUserClient::stop(provider);
}

IOReturn ExynosMaliUserClient::clientClose(void)
{
    exy_mali_client_gone(this);
    terminate();
    return kIOReturnSuccess;
}

IOReturn ExynosMaliUserClient::externalMethod(uint32_t sel, IOExternalMethodArguments *a,
                                              IOExternalMethodDispatch *, OSObject *, void *)
{
    static unsigned logs;
    if (!a) return kIOReturnBadArgument;
    if (logs++ < 32)
        IOLog("ExynosMali: method %u sin=%u stin=%u sout=%u stout=%u\n", sel, a->scalarInputCount,
              a->structureInputSize, a->scalarOutputCount, a->structureOutputSize);
    if (sel == 2) {
        const char *s = (const char *)a->structureInput;
        if (s && a->structureInputSize) {
            char b[204];
            uint32_t n = a->structureInputSize < 200 ? a->structureInputSize : 200;
            memcpy(b, s, n); b[n] = 0;
            IOLog("%s", b);
        }
        return kIOReturnSuccess;
    }
    if (a->structureInputDescriptor || a->structureOutputDescriptor) return kIOReturnUnsupported;
    int ci = exy_mali_client_enter(this);
    if (ci == -1) return kIOReturnNoMemory;
    if (ci < 0) return kIOReturnIOError;
    switch (sel) {
    case 0: {
        uint32_t so_cnt = a->scalarOutputCount, po = a->structureOutputSize;
        exy_mali_info(ci, a->scalarOutput, &so_cnt, a->structureOutput, &po);
        a->scalarOutputCount = so_cnt;
        if (a->structureOutput) a->structureOutputSize = po;
        return kIOReturnSuccess;
    }
    case 1: {
        if (!a->structureInput || a->structureInputSize < 12) return kIOReturnBadArgument;
        int bad = 0;
        uint32_t st = exy_mali_submit(ci, (const uint32_t *)a->structureInput, &bad);
        if (bad) return kIOReturnBadArgument;
        if (a->scalarOutput && a->scalarOutputCount >= 1) { a->scalarOutput[0] = st; a->scalarOutputCount = 1; }
        return kIOReturnSuccess;
    }
    case 3: {
        if (!a->scalarInput || a->scalarInputCount < 2 || !a->scalarOutput || a->scalarOutputCount < 1)
            return kIOReturnBadArgument;
        uint32_t va = exy_mali_import(ci, (uint32_t)a->scalarInput[0], (uint32_t)a->scalarInput[1]);
        a->scalarOutput[0] = va;
        a->scalarOutputCount = 1;
        return va ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    case 5: {   /* WAIT: collect the async chain */
        uint32_t st = exy_mali_wait();
        if (a->scalarOutput && a->scalarOutputCount >= 1) { a->scalarOutput[0] = st; a->scalarOutputCount = 1; }
        return kIOReturnSuccess;
    }
    case 4:
        if (!a->scalarInput || a->scalarInputCount < 1) return kIOReturnBadArgument;
        return exy_mali_release(ci, (uint32_t)a->scalarInput[0]) ? kIOReturnSuccess : kIOReturnBadArgument;
    default:
        return kIOReturnUnsupported;
    }
}

IOReturn ExynosMaliUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    if (!memory || type > 1) return kIOReturnBadArgument;
    IOMemoryDescriptor *md;
    if (type == 1) {
        md = IOMemoryDescriptor::withPhysicalAddress(exy_mali_snap_pa(), exy_mali_snap_size(), kIODirectionInOut);
    } else {
        int ci = exy_mali_client_enter(this);
        if (ci == -1) return kIOReturnNoMemory;
        if (ci < 0) return kIOReturnIOError;
        md = IOMemoryDescriptor::withPhysicalAddress(exy_mali_slice_pa(ci), exy_mali_slice_size(ci), kIODirectionInOut);
    }
    if (!md) return kIOReturnIOError;
    if (options) *options = kIOMapWriteCombineCache;
    *memory = md;   /* caller releases */
    return kIOReturnSuccess;
}

extern "C" void exynos5420_register_mali(IOService *provider)
{
    if (!provider) return;
    ExynosMaliT628 *dev = new ExynosMaliT628;
    if (!dev) return;
    if (!dev->init()) { dev->release(); return; }
    if (!dev->attach(provider)) { dev->release(); return; }
    if (!dev->start(provider)) { dev->detach(provider); dev->release(); }
}
#endif
