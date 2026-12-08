#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * N31BlockDev.cpp -- Block storage device for N31 (iPod nano 7G).
 *
 * Backs an Apple_HFS IOMedia via the NanoEmu host-COW DMA block engine
 * (0x3e400000, magic "NBLK") so real iOS rootfs images mount cleanly with
 * demand paging in 64 MiB DRAM.
 */
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOBlockStorageDriver.h>
#include <IOKit/storage/IOMedia.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSUnserialize.h>

extern "C" {
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <kern/thread.h>
#include <mach/thread_policy.h>
extern kern_return_t thread_policy_set(thread_t thread, thread_policy_flavor_t flavor,
                                       thread_policy_t policy_info, mach_msg_type_number_t count);
int n31_usb_blk_init(uint64_t *out_sectors);
int n31_usb_blk_read(uint64_t lba, uint32_t count, void *buf);
int n31_usb_blk_write(uint64_t lba, uint32_t count, const void *buf);
void n31_usb_blk_poll_idle(void);
void n31_usb_blk_ensure_ep0(void);
int  n31_usb_mux_is_configured(void);
int  n31_usbmux_is_active(void);
int  n31_usbmux_poll(void);
void n31_nand_set_cached_dma_ex(void *virt, uint32_t phys, uint32_t size);
int n31_nand_blk_init(uint64_t *out_sectors);
int n31_nand_blk_read(uint64_t lba, uint32_t count, void *buf);
int n31_nand_blk_read_stream(uint64_t lba, uint32_t count,
                             int (*sink)(void *ctx, uint32_t byte_off, const void *src, uint32_t len),
                             void *ctx);
int n31_nand_blk_write(uint64_t lba, uint32_t count, const void *buf);
int n31_nand_blk_flush(void);
int n31_nand_blk_close_active(void);
int n31_nand_blk_flush_if_idle(uint32_t idle_ticks);
int n31_nand_is_rw(void);
}

static IOLock *gN31BlkUsbLock = 0;
static IOLock *gN31BlkNandLock = 0;
static volatile bool gN31BlkUsbActive = false;

extern "C" void n31_blk_flush_for_reboot(void)
{
    if (!gN31BlkNandLock)
        return;
    for (unsigned i = 0; i < 100u; i++) {
        if (IOLockTryLock(gN31BlkNandLock)) {
            (void)n31_nand_blk_close_active();
            IOLockUnlock(gN31BlkNandLock);
            return;
        }
        IODelay(1000);
    }
}

extern "C" int n31_display_is_on(void);

extern "C" void n31_blk_service_usb_idle(void)
{
    int did_work = 0;
    if (!gN31BlkUsbActive || !gN31BlkUsbLock)
        return;
    if (IOLockTryLock(gN31BlkUsbLock)) {
        /* Drain bursts back-to-back while USB/USBMux traffic is flowing
         * (turns 200 KiB/s single-packet polling into multi-MiB/s AFC transfers!) */
        for (unsigned burst = 0; burst < 32u; burst++) {
            n31_usb_blk_poll_idle();
            if (!n31_usbmux_poll())
                break;
            did_work = 1;
        }
        IOLockUnlock(gN31BlkUsbLock);
    }
    if (!did_work && gN31BlkNandLock && IOLockTryLock(gN31BlkNandLock)) {
        /* Flush partial NAND write stripe after ~600ms idle when display is active (200ms
         * when off) so rapid writes coalesce into full 64 KiB stripes without stalling UI swipes. */
        uint32_t idle_ms = n31_display_is_on() ? 600u : 200u;
        (void)n31_nand_blk_flush_if_idle(idle_ms);
        IOLockUnlock(gN31BlkNandLock);
    }
}

extern "C" int n31_usb_ep0_busy(void);
extern "C" int n31_display_is_on(void);
extern "C" int n31_pmu_is_ext_connected(void);
extern "C" void IODelay(unsigned int microseconds);

static void n31_usb_idle_thread(void *param __unused, wait_result_t wr __unused)
{
    /* Run at normal priority (0) when holding NAND/USB locks to avoid priority inversion
     * stalling foreground page faults behind a low-priority background NAND flush. */
    thread_precedence_policy_data_t prec = { 0 };
    (void)thread_policy_set(current_thread(), THREAD_PRECEDENCE_POLICY,
                            (thread_policy_t)&prec, THREAD_PRECEDENCE_POLICY_COUNT);
    for (;;) {
        n31_blk_service_usb_idle();
        if (n31_usb_ep0_busy()) {
            for (unsigned w = 0; w < 10u; w++) {
                IODelay(50);
                n31_blk_service_usb_idle();
            }
            IOSleep(1);
        } else if (n31_usbmux_is_active()) {
            IOSleep(4);
        } else if (!n31_pmu_is_ext_connected()) {
            /* Unplugged on battery: back off USB poll to 5 Hz (10x fewer wakeups)
             * while still flushing NAND write stripes every 200 ms. */
            IOSleep(200);
        } else {
            IOSleep(n31_display_is_on() ? 20 : 50);
        }
    }
}

#define N31_BLK_PHYS        0x3e400000u
#define N31_BLK_MAGIC       0x4b4c424eu /* "NBLK" */
#define N31_BLK_CHUNK_SECS  128u        /* 64 KiB per transfer (4x16 KiB full 4-bank NAND stripe!) */
#define N31_USB_CHUNK_SECS  8u          /* 4 KiB per DWC2 USB transfer (single 8-pkt burst) */
#define N31_BLK_CHUNK_BYTES (N31_BLK_CHUNK_SECS * 512u)

class N31BlockDev : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(N31BlockDev)
    IOMemoryDescriptor *mmio;
    IOMemoryMap *mmioMap;
    volatile UInt32 *regs;
    IOBufferMemoryDescriptor *bounce;
    IOBufferMemoryDescriptor *nandDma;
    UInt8 *bounceVirt;
    UInt32 bouncePhys;
    IOLock *mutex;
    UInt64 sectorCount;
    bool useUsb;
    bool useNand;
    bool initialized;

    UInt32 rd(unsigned off) { OSSynchronizeIO(); return regs[off / 4]; }
    void wr(unsigned off, UInt32 v) { regs[off / 4] = v; OSSynchronizeIO(); }

public:
    virtual bool init(OSDictionary *properties = 0);
    virtual bool start(IOService *provider);
    virtual void free();
    UInt64 totalBytes() const { return sectorCount * 512ULL; }
    bool ready() const { return initialized; }

    virtual IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                      IOStorageAttributes *attributes,
                                      IOStorageCompletion *completion);
    virtual IOReturn doEjectMedia() { return kIOReturnUnsupported; }
    virtual IOReturn doFormatMedia(UInt64) { return kIOReturnUnsupported; }
    virtual UInt32 doGetFormatCapacities(UInt64 *, UInt32) const { return 0; }
    virtual IOReturn doLockUnlockMedia(bool) { return kIOReturnUnsupported; }
    virtual IOReturn doSynchronizeCache() {
        if (useNand && mutex) {
            IOLockLock(mutex);
            int rc = n31_nand_blk_flush();
            IOLockUnlock(mutex);
            return (rc == 0) ? kIOReturnSuccess : kIOReturnIOError;
        }
        return kIOReturnSuccess;
    }
    virtual char *getVendorString() { static char s[] = "Apple"; return s; }
    virtual char *getProductString() { static char s[] = "N31 Block Storage"; return s; }
    virtual char *getRevisionString() { static char s[] = "1.0"; return s; }
    virtual char *getAdditionalDeviceInfoString() { static char s[] = "S5L8740 N31"; return s; }
    virtual IOReturn reportBlockSize(UInt64 *v) { *v = 512; return kIOReturnSuccess; }
    virtual IOReturn reportMaxValidBlock(UInt64 *v) { *v = sectorCount ? sectorCount - 1 : 0; return kIOReturnSuccess; }
    virtual IOReturn reportEjectability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportLockability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportRemovability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportMediaState(bool *p, bool *c) { *p = initialized; *c = false; return kIOReturnSuccess; }
    virtual IOReturn reportPollRequirements(bool *r, bool *e) { *r = false; *e = false; return kIOReturnSuccess; }
    virtual IOReturn reportWriteProtection(bool *v) { *v = false; return kIOReturnSuccess; }
};

OSDefineMetaClassAndStructors(N31BlockDev, IOBlockStorageDevice)

bool N31BlockDev::init(OSDictionary *properties)
{
    if (!IOBlockStorageDevice::init(properties)) return false;
    mmio = 0; mmioMap = 0; regs = 0; bounce = 0; nandDma = 0; bounceVirt = 0; bouncePhys = 0;
    mutex = 0; sectorCount = 0; useUsb = false; useNand = false; initialized = false;
    return true;
}

bool N31BlockDev::start(IOService *provider)
{
    if (!IOBlockStorageDevice::start(provider)) return false;
    mutex = IOLockAlloc();
    if (!mutex) return false;

    /* 1. Try NanoEmu NBLK DMA engine first (0x3e400000) */
    mmio = IOMemoryDescriptor::withPhysicalAddress(N31_BLK_PHYS, 4096, kIODirectionInOut);
    if (mmio) {
        mmioMap = mmio->map(kIOMapInhibitCache);
        if (mmioMap)
            regs = (volatile UInt32 *)mmioMap->getAddress();
    }
    if (regs && rd(0x00) == N31_BLK_MAGIC) {
        UInt32 lo = rd(0x08), hi = rd(0x0c);
        sectorCount = ((UInt64)hi << 32) | lo;
        useUsb = false;
        useNand = false;
    } else {
        /* 2. Real S5L8740 hardware: internal PPN NAND (16K read + 128K write stripe + 4K prep = 148 KiB DMA) */
        regs = 0;
        nandDma = IOBufferMemoryDescriptor::withOptions(
            kIODirectionInOut | kIOMemoryPhysicallyContiguous, 151552u, 4096u);
        if (nandDma) {
            void *dv = nandDma->getBytesNoCopy();
            uint32_t dp = (uint32_t)pmap_extract(kernel_pmap, (vm_offset_t)dv);
            if (dv && dp)
                n31_nand_set_cached_dma_ex(dv, dp, 151552u);
        }
        uint64_t nandSecs = 0;
        if (n31_nand_blk_init(&nandSecs) == 0 && nandSecs > 0) {
            sectorCount = nandSecs;
            useNand = true;
            useUsb = false;
            gN31BlkNandLock = mutex;
        } else {
            /* 3. Fallback: serve rootfs over DWC2 USB 2.0 (zero NAND writes!) */
            uint64_t usbSecs = 0;
            if (n31_usb_blk_init(&usbSecs) != 0 || usbSecs == 0) {
                IOLog("N31BlockDev: neither NBLK (0x%08x), NAND manifest, nor USB block host available\n", N31_BLK_PHYS);
                return false;
            }
            sectorCount = usbSecs;
            useUsb = true;
            useNand = false;
        }
    }
    if (!sectorCount) return false;

    bounce = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous,
        N31_BLK_CHUNK_BYTES, 4096);
    if (!bounce) return false;
    bounceVirt = (UInt8 *)bounce->getBytesNoCopy();
    bouncePhys = (UInt32)pmap_extract(kernel_pmap, (vm_offset_t)bounceVirt);
    if (!bounceVirt || (!useUsb && !useNand && !bouncePhys)) return false;

    initialized = true;
    if (useNand) {
        /* Keep passive non-blocking USB EP0 alive on its OWN lock (disjoint from NAND mutex!)
         * so live logs/FB/reboot never stall behind NAND I/O. */
        n31_usb_blk_ensure_ep0();
        for (unsigned i = 0; i < 250; i++) {
            n31_usb_blk_poll_idle();
            IODelay(1000);
        }
        gN31BlkUsbLock = IOLockAlloc();
        gN31BlkUsbActive = (gN31BlkUsbLock != 0);
        thread_t thr = THREAD_NULL;
        if (kernel_thread_start(n31_usb_idle_thread, NULL, &thr) == KERN_SUCCESS)
            thread_deallocate(thr);
    } else if (useUsb) {
        gN31BlkUsbLock = mutex;
        gN31BlkUsbActive = true;
        thread_t thr = THREAD_NULL;
        if (kernel_thread_start(n31_usb_idle_thread, NULL, &thr) == KERN_SUCCESS)
            thread_deallocate(thr);
    }
    /* Publish Solid-State flash characteristics so IOMediaBSDClient (DKIOCISSOLIDSTATE),
     * VFS (MNTK_SSD), HFS+, and vm_object_cluster_size() use SSD read-ahead instead of
     * spinning-HDD 512 KiB–1 MiB speculative prefetch that thrashes 64 MiB DRAM! */
    {
        OSDictionary *devChars = OSDictionary::withCapacity(2);
        if (devChars) {
            OSString *ssdStr = OSString::withCString("Solid State");
            if (ssdStr) {
                devChars->setObject("Medium Type", ssdStr);
                ssdStr->release();
            }
            setProperty("Device Characteristics", devChars);
            devChars->release();
        }
    }
    IOLog("N31BlockDev: online (%s, SSD) sectors=%llu (%llu MiB)\n",
          useNand ? (n31_nand_is_rw() ? "NAND-RW(sFTL)" : "NAND-RO+COW")
                  : (useUsb ? "DWC2-USB" : "NBLK-DMA"),
          (unsigned long long)sectorCount,
          (unsigned long long)((sectorCount * 512ULL) >> 20));
    return true;
}

void N31BlockDev::free()
{
    if (bounce) bounce->release();
    if (mmioMap) mmioMap->release();
    if (mmio) mmio->release();
    if (mutex) IOLockFree(mutex);
    IOBlockStorageDevice::free();
}

static int n31_nand_desc_sink(void *ctx, uint32_t byte_off, const void *src, uint32_t len)
{
    IOMemoryDescriptor *buf = (IOMemoryDescriptor *)ctx;
    return (buf->writeBytes((IOByteCount)byte_off, src, len) == len) ? 0 : -1;
}

extern "C" {
    uint64_t n31_read_usec_raw(void);
    extern volatile uint32_t gN31ProfBlkRd, gN31ProfBlkWr, gN31ProfBlkKb, gN31ProfBlkUs;
}

IOReturn N31BlockDev::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                       IOStorageAttributes *attributes,
                                       IOStorageCompletion *completion)
{
    if (!initialized || !buffer || !completion || !completion->action)
        return kIOReturnBadArgument;
    if (block + nblks > sectorCount)
        return kIOReturnBadArgument;

    IODirection dir = buffer->getDirection();
    bool writing = (dir == kIODirectionOut);
    IOStorageCompletion copied = *completion;
    UInt64 doneBytes = 0;
    IOReturn res = kIOReturnSuccess;

    uint64_t prof_t0 = n31_read_usec_raw();

    IOLockLock(mutex);
    if (useNand && !writing && nblks <= 0xffffffffULL) {
        /* Zero-bounce direct NAND streaming: write straight from pcache/stripe into
         * IOMemoryDescriptor + trigger 2-CE sequential read-ahead on 4 KiB page faults! */
        int rc = n31_nand_blk_read_stream(block, (uint32_t)nblks, n31_nand_desc_sink, buffer);
        if (rc == 0) {
            doneBytes = nblks * 512ULL;
        } else {
            res = (rc == -2) ? kIOReturnUnderrun : kIOReturnIOError;
        }
        IOLockUnlock(mutex);
        gN31ProfBlkRd++;
        gN31ProfBlkKb += (uint32_t)((doneBytes + 1023ULL) >> 10);
        gN31ProfBlkUs += (uint32_t)(n31_read_usec_raw() - prof_t0);
        IOStorage::complete(&copied, res, doneBytes);
        return kIOReturnSuccess;
    }
    UInt64 rem = nblks;
    UInt64 cur = block;
    UInt32 maxChunk = useUsb ? N31_USB_CHUNK_SECS : N31_BLK_CHUNK_SECS;
    while (rem > 0) {
        UInt32 chunk = (rem > maxChunk) ? maxChunk : (UInt32)rem;
        UInt32 bytes = chunk * 512u;
        if (writing) {
            if (buffer->readBytes((IOByteCount)doneBytes, bounceVirt, bytes) != bytes) {
                res = kIOReturnUnderrun;
                break;
            }
            /* Ensure bounce buffer writes reach DRAM before host DMA reads */
            __asm__ volatile("dsb sy" ::: "memory");
        }
        if (useNand) {
            int rc = writing ? n31_nand_blk_write(cur, chunk, bounceVirt)
                             : n31_nand_blk_read(cur, chunk, bounceVirt);
            if (rc != 0) {
                res = kIOReturnIOError;
                break;
            }
        } else if (useUsb) {
            int rc = writing ? n31_usb_blk_write(cur, chunk, bounceVirt)
                             : n31_usb_blk_read(cur, chunk, bounceVirt);
            if (rc != 0) {
                res = kIOReturnIOError;
                break;
            }
        } else {
            wr(0x10, (UInt32)cur);
            wr(0x14, (UInt32)(cur >> 32));
            wr(0x18, bouncePhys);
            wr(0x1c, chunk);
            wr(0x20, writing ? 2u : 1u);
            if (rd(0x24) != 0) {
                res = kIOReturnIOError;
                break;
            }
        }
        if (!writing) {
            __asm__ volatile("dsb sy" ::: "memory");
            if (buffer->writeBytes((IOByteCount)doneBytes, bounceVirt, bytes) != bytes) {
                res = kIOReturnUnderrun;
                break;
            }
        }
        cur += chunk;
        rem -= chunk;
        doneBytes += bytes;
    }
    IOLockUnlock(mutex);
    if (writing) {
        gN31ProfBlkWr++;
    } else {
        gN31ProfBlkRd++;
        gN31ProfBlkKb += (uint32_t)((doneBytes + 1023ULL) >> 10);
        gN31ProfBlkUs += (uint32_t)(n31_read_usec_raw() - prof_t0);
    }
    IOStorage::complete(&copied, res, doneBytes);
    return kIOReturnSuccess;
}

class N31BlockDriver : public IOBlockStorageDriver {
    OSDeclareDefaultStructors(N31BlockDriver)
protected:
    virtual IOMedia *instantiateMediaObject(UInt64 base, UInt64 byteSize,
                                            UInt32 blockSize, char *mediaName);
};
OSDefineMetaClassAndStructors(N31BlockDriver, IOBlockStorageDriver)

IOMedia *N31BlockDriver::instantiateMediaObject(UInt64 base, UInt64 byteSize,
                                                UInt32 blockSize, char *mediaName)
{
    IOMedia *media = instantiateDesiredMediaObject();
    if (!media) return 0;
    IOMediaAttributeMask attrs = 0;
    if (!media->init(base, byteSize, blockSize, attrs, true, true, "Apple_HFS")) {
        media->release();
        return 0;
    }
    if (mediaName) media->setName(mediaName);
    IOLog("N31BlockDriver: published Apple_HFS IOMedia (%llu bytes)\n",
          (unsigned long long)byteSize);
    return media;
}

static const char n31StoragePersonalities[] =
"<array>"
"<dict>"
"  <key>IOClass</key><string>N31BlockDriver</string>"
"  <key>IOProviderClass</key><string>N31BlockDev</string>"
"  <key>IOProbeScore</key><integer>10000</integer>"
"</dict>"
"<dict>"
"  <key>IOClass</key><string>IOMediaBSDClient</string>"
"  <key>IOMatchCategory</key><string>IOMediaBSDClient</string>"
"  <key>IOProbeScore</key><integer>30000</integer>"
"  <key>IOProviderClass</key><string>IOMedia</string>"
"  <key>IOResourceMatch</key><string>IOBSD</string>"
"</dict>"
"</array>";

void n31_register_storage(IOService *platform)
{
    OSObject *decoded = OSUnserializeXML(n31StoragePersonalities);
    OSArray *drivers = OSDynamicCast(OSArray, decoded);
    if (!drivers || !gIOCatalogue->addDrivers(drivers, false)) {
        IOLog("N31BlockDev: catalogue registration failed\n");
        if (decoded) decoded->release();
        return;
    }
    decoded->release();

    N31BlockDev *dev = new N31BlockDev;
    if (!dev) return;
    bool attached = dev->init() && dev->attach(platform);
    if (attached && dev->start(platform))
        dev->registerService();
    else if (attached)
        dev->detach(platform);
    dev->release();
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
