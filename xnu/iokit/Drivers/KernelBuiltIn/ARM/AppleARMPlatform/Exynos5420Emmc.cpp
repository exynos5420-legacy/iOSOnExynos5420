#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * Exynos5420Emmc.cpp -- eMMC (DesignWare MSHC ch0, IDMAC) block storage for chagallte.
 *
 * lk2nd leaves the card initialised in transfer state (sector addressing), so this
 * driver only does data transfers: CMD17/18 reads, CMD24/25 writes with auto-stop,
 * through a chained IDMAC descriptor ring and a physically contiguous bounce buffer.
 * The transfer sequence is the one proven in xnushim5420 (emmc_idmac_xfer1).
 *
 * The GPT is read at start and the iOS disk layout is published, which launchd's
 * fsck-safe boot task and the stock fstab expect:
 *   disk0       whole eMMC user area          Content "Exynos_eMMC"
 *   disk0s1     SYSTEM   (root)               Content "Apple_HFS"
 *   disk0s2     USERDATA (/private/var)       Content "Apple_HFSX"
 * (iOS 10's fsck-safe task checks rdisk0s1 / disk0s2 by name, so no LwVM-style
 * disk0s1s1 nesting.) The slices come from Exynos5420EmmcScheme (an IOPartitionScheme;
 * the base class adds each child's base offset on read/write).
 */
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOBlockStorageDriver.h>
#include <IOKit/storage/IOMedia.h>
#include <IOKit/storage/IOPartitionScheme.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSUnserialize.h>

extern "C" {
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <kern/clock.h>
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
typedef void (*exy_irq_handler_t)(unsigned int id, void *arg);
int exynos5420_irq_register(unsigned int id, exy_irq_handler_t fn, void *arg, uint32_t cpumask);
boolean_t ml_get_interrupts_enabled(void);
wait_result_t assert_wait_timeout(event_t event, wait_interrupt_t interruptible, uint32_t interval, uint32_t scale_factor);
wait_result_t thread_block(thread_continue_t continuation);
kern_return_t clear_wait(thread_t thread, wait_result_t result);
}

#define MSHC_PA         0x12200000u
#define MSHC_CTRL       0x000
#define MSHC_INTMASK    0x024
#define MSHC_MINTSTS    0x040
#define MSHC_BLKSIZ     0x01c
#define MSHC_BYTCNT     0x020
#define MSHC_CMDARG     0x028
#define MSHC_CMD        0x02c
#define MSHC_RINTSTS    0x044
#define MSHC_STATUS     0x048
#define MSHC_BMOD       0x080
#define MSHC_DBADDR     0x088
#define MSHC_IDSTS      0x08c
#define MSHC_IDINTEN    0x090
#define MSHC_MPSBEGIN0  0x1200
#define MSHC_MPSEND0    0x1204
#define MSHC_MPSCTRL0   0x120c
#define MPSCTRL_BYPASS  ((1u<<7)|(1u<<6)|(1u<<5)|(1u<<4)|(1u<<0))
#define MSHC_ERRS       0xbfc2u
#define MSHC_DTO        (1u << 3)
#define MSHC_ACD        (1u << 14)
#define GIC_MSHC0       (32u + 75u)       /* mmc_0: GIC_SPI 75 (exynos5420.dtsi) */

#define IDMAC_OWN   (1u << 31)
#define IDMAC_CH    (1u << 4)
#define IDMAC_FS    (1u << 3)
#define IDMAC_LD    (1u << 2)
#define IDMAC_DESC_BYTES 4096u          /* per descriptor (limit 8191) */

#define EMMC_MAX_SECS   128u            /* 64 KiB per command */
#define EMMC_BOUNCE     (EMMC_MAX_SECS * 512u)
#define EMMC_NDESC      (EMMC_BOUNCE / IDMAC_DESC_BYTES)
#define CACHE_LINE      64u

struct idmac_desc { uint32_t flags, size, addr, next; };

/* ---------------- hardware layer (one controller, one lock) ---------------- */

static volatile uint32_t *gMshc;
static IOLock *gEmmcLock;
static IOBufferMemoryDescriptor *gEmmcBuf;     /* bounce + descriptor ring */
static uint8_t *gBounce;
static uint32_t gBouncePa;
static struct idmac_desc *gRing;
static uint32_t gRingPa;
static uint32_t gEmmcMaxSecs = EMMC_MAX_SECS;
uint32_t gExyEmmcErr[6];                        /* first failure: lba, n|w<<31, rintsts, status, idsts, ctrl */
uint32_t gExyEmmcStats[4];                      /* reads, writes, sectors, errors */

static inline uint32_t mrd(unsigned off) { uint32_t v = gMshc[off / 4]; __asm__ volatile("dsb" ::: "memory"); return v; }
static inline void mwr(unsigned off, uint32_t v) { __asm__ volatile("dsb" ::: "memory"); gMshc[off / 4] = v; }

/* ---- interrupt-driven completion: the ISR latches MINTSTS, the issuing thread sleeps ---- */
static volatile uint32_t gEmmcIrqSt;
static bool gEmmcIrq;                           /* MSHC0 line claimed */
uint32_t gExyEmmcIrqs;

static void emmc_isr(unsigned int, void *)
{
    uint32_t st = mrd(MSHC_MINTSTS);
    if (!st) return;
    mwr(MSHC_RINTSTS, st);
    __sync_fetch_and_or(&gEmmcIrqSt, st);
    gExyEmmcIrqs++;
    thread_wakeup_prim((event_t)&gEmmcIrqSt, FALSE, THREAD_AWAKENED);
}

/* Wait until all of `want` (or any error) has been latched; sleeps when it may, spins otherwise.
 * Returns the latched status, with bit 31 set on timeout. */
static uint32_t emmc_wait_irq(uint32_t want, uint32_t us)
{
    uint64_t deadline = mach_absolute_time() + (uint64_t)us * 24u;
    bool can_sleep = gEmmcIrq && ml_get_interrupts_enabled();
    for (;;) {
        uint32_t st = gEmmcIrqSt;
        if (!can_sleep) st |= mrd(MSHC_RINTSTS);
        if ((st & MSHC_ERRS) || (st & want) == want) return st;
        uint64_t now = mach_absolute_time();
        if (now > deadline) return st | (1u << 31);
        if (!can_sleep) continue;
        uint32_t left_us = (uint32_t)((deadline - now) / 24u) + 1u;
        assert_wait_timeout((event_t)&gEmmcIrqSt, THREAD_UNINT, left_us, NSEC_PER_USEC);
        st = gEmmcIrqSt;
        if ((st & MSHC_ERRS) || (st & want) == want) { clear_wait(current_thread(), THREAD_AWAKENED); return st; }
        thread_block(THREAD_CONTINUE_NULL);
    }
}

/* Card busy (STATUS bit 9) after writes: no interrupt for it on this controller - sleep 1 ms between checks. */
static bool emmc_wait_not_busy(uint32_t us)
{
    uint64_t deadline = mach_absolute_time() + (uint64_t)us * 24u;
    while (mrd(MSHC_STATUS) & (1u << 9)) {
        if (mach_absolute_time() > deadline) return false;
        if (ml_get_interrupts_enabled()) IOSleep(1);
    }
    return true;
}

static void dc_clean_inv(const void *p, uint32_t len)
{
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(CACHE_LINE - 1), e = (uintptr_t)p + len;
    for (; a < e; a += CACHE_LINE)
        __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"(a) : "memory");
    __asm__ volatile("dsb" ::: "memory");
}

static void dc_inv(const void *p, uint32_t len)
{
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(CACHE_LINE - 1), e = (uintptr_t)p + len;
    for (; a < e; a += CACHE_LINE)
        __asm__ volatile("mcr p15, 0, %0, c7, c6, 1" :: "r"(a) : "memory");
    __asm__ volatile("dsb" ::: "memory");
}

/* Poll until (reg & mask) == want, at most `us` microseconds. */
static bool mshc_wait(unsigned off, uint32_t mask, uint32_t want, uint32_t us)
{
    uint64_t now, deadline = mach_absolute_time() + (uint64_t)us * 24u;  /* MCT timebase 24 MHz */
    for (;;) {
        if ((mrd(off) & mask) == want) return true;
        now = mach_absolute_time();
        if (now > deadline) return (mrd(off) & mask) == want;
    }
}

/* One command, n <= gEmmcMaxSecs sectors, data in gBounce. Returns 0 or RINTSTS|flags. */
static uint32_t emmc_xfer1(uint32_t lba, uint32_t n, bool write)
{
    uint32_t bytes = n * 512u, st = 0, nd = 0;

    emmc_wait_not_busy(1000000);                    /* card not busy */

    dc_clean_inv(gBounce, bytes);
    for (uint32_t off = 0; off < bytes; off += IDMAC_DESC_BYTES, nd++) {
        uint32_t len = bytes - off < IDMAC_DESC_BYTES ? bytes - off : IDMAC_DESC_BYTES;
        gRing[nd].flags = IDMAC_OWN | IDMAC_CH;
        gRing[nd].size = len;
        gRing[nd].addr = gBouncePa + off;
        gRing[nd].next = gRingPa + (nd + 1) * sizeof(struct idmac_desc);
    }
    gRing[0].flags |= IDMAC_FS;
    gRing[nd - 1].flags |= IDMAC_LD;
    gRing[nd - 1].next = gRingPa;
    dc_clean_inv(gRing, nd * sizeof(struct idmac_desc));

    mwr(MSHC_CTRL, mrd(MSHC_CTRL) | (1u << 2) | (1u << 1));     /* DMA + FIFO reset */
    mshc_wait(MSHC_CTRL, (1u << 2) | (1u << 1), 0, 100000);
    mwr(MSHC_RINTSTS, ~0u);
    mwr(MSHC_IDSTS, ~0u);
    mwr(MSHC_IDINTEN, 0);
    gEmmcIrqSt = 0;
    if (gEmmcIrq)                                               /* data over, auto-stop done, errors */
        mwr(MSHC_INTMASK, MSHC_DTO | MSHC_ACD | MSHC_ERRS);

    mwr(MSHC_CTRL, mrd(MSHC_CTRL) | (1u << 25));                /* USE_IDMAC */
    mwr(MSHC_BMOD, (1u << 7) | (1u << 1));                      /* IDMAC enable, fixed burst */
    mwr(MSHC_DBADDR, gRingPa);

    mwr(MSHC_BLKSIZ, 512);
    mwr(MSHC_BYTCNT, bytes);
    mwr(MSHC_CMDARG, lba);
    uint32_t cmd = (1u << 31) | (1u << 29) | (1u << 13) | (1u << 9) | (1u << 8) | (1u << 6);
    if (write) cmd |= 1u << 10;
    cmd |= (n > 1) ? ((1u << 12) | (write ? 25 : 18)) : (write ? 24 : 17);
    mwr(MSHC_CMD, cmd);

    st = emmc_wait_irq(MSHC_DTO, 2000000);                          /* data over, 2 s */
    if (st & (MSHC_ERRS | (1u << 31))) goto fail;
    if (n > 1)
        (void)emmc_wait_irq(MSHC_DTO | MSHC_ACD, 500000);           /* auto-stop done */
    if (write)
        emmc_wait_not_busy(2000000);                                /* programming */
    mwr(MSHC_INTMASK, 0);
    mwr(MSHC_RINTSTS, ~0u);
    if (!write)
        dc_inv(gBounce, bytes);
    mwr(MSHC_CTRL, mrd(MSHC_CTRL) & ~(1u << 25));
    mwr(MSHC_BMOD, 0);
    return 0;

fail:
    mwr(MSHC_INTMASK, 0);
    if (!gExyEmmcErr[0] && !gExyEmmcErr[2]) {
        gExyEmmcErr[0] = lba; gExyEmmcErr[1] = n | ((uint32_t)write << 31);
        gExyEmmcErr[2] = st | 1; gExyEmmcErr[3] = mrd(MSHC_STATUS);
        gExyEmmcErr[4] = mrd(MSHC_IDSTS); gExyEmmcErr[5] = mrd(MSHC_CTRL);
    }
    mwr(MSHC_RINTSTS, ~0u);
    mwr(MSHC_CTRL, mrd(MSHC_CTRL) & ~(1u << 25));
    mwr(MSHC_BMOD, 0);
    return st ? st : 1;
}

static bool emmc_hw_init(void)
{
    if (gMshc) return true;
    gEmmcLock = IOLockAlloc();
    gEmmcBuf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, EMMC_BOUNCE + 4096, 4096);
    if (!gEmmcLock || !gEmmcBuf) return false;
    gBounce = (uint8_t *)gEmmcBuf->getBytesNoCopy();
    gBouncePa = (uint32_t)pmap_extract(kernel_pmap, (vm_offset_t)gBounce);
    gRing = (struct idmac_desc *)(gBounce + EMMC_BOUNCE);
    gRingPa = gBouncePa + EMMC_BOUNCE;
    if (!gBounce || !gBouncePa) return false;

    uint32_t cap;
    if (PE_parse_boot_argn("emmc_secs", &cap, sizeof(cap)) && cap >= 1 && cap <= EMMC_MAX_SECS)
        gEmmcMaxSecs = cap;

    gMshc = (volatile uint32_t *)ml_io_map(MSHC_PA, 0x2000);
    if (!gMshc) return false;
    mwr(MSHC_MPSBEGIN0, 0);
    mwr(MSHC_MPSEND0, 0xFFFFFFFFu);
    mwr(MSHC_MPSCTRL0, MPSCTRL_BYPASS);
    /* interrupt-driven completion (boot-arg emmc_poll=1 keeps the old spin) */
    uint32_t pollmode = 0;
    (void)PE_parse_boot_argn("emmc_poll", &pollmode, sizeof(pollmode));
    if (!pollmode) {
        mwr(MSHC_INTMASK, 0);
        mwr(MSHC_RINTSTS, ~0u);
        mwr(MSHC_CTRL, mrd(MSHC_CTRL) | (1u << 4));             /* INT_ENABLE */
        gEmmcIrq = exynos5420_irq_register(GIC_MSHC0, emmc_isr, NULL, 1u) == 0;
    }
    return true;
}

/* Transfer between the card and a kernel buffer, or (desc != 0) an IOMemoryDescriptor. */
static int emmc_rw(uint64_t lba, uint64_t n, bool write, IOMemoryDescriptor *desc, void *kbuf)
{
    uint64_t done = 0;
    int rc = 0;
    IOLockLock(gEmmcLock);
    while (done < n) {
        uint32_t c = (n - done > gEmmcMaxSecs) ? gEmmcMaxSecs : (uint32_t)(n - done);
        uint32_t bytes = c * 512u;
        IOByteCount off = (IOByteCount)(done * 512u);
        if (write) {
            if (desc) { if (desc->readBytes(off, gBounce, bytes) != bytes) { rc = -2; break; } }
            else bcopy((uint8_t *)kbuf + off, gBounce, bytes);
        }
        if (emmc_xfer1((uint32_t)(lba + done), c, write)) {
            /* one retry (bounce still holds the write data) */
            if (emmc_xfer1((uint32_t)(lba + done), c, write)) { gExyEmmcStats[3]++; rc = -1; break; }
        }
        if (!write) {
            if (desc) { if (desc->writeBytes(off, gBounce, bytes) != bytes) { rc = -2; break; } }
            else bcopy(gBounce, (uint8_t *)kbuf + off, bytes);
        }
        done += c;
    }
    gExyEmmcStats[write ? 1 : 0]++;
    gExyEmmcStats[2] += (uint32_t)done;
    IOLockUnlock(gEmmcLock);
    return rc;
}

/* ---------------- IOKit block device: one per partition ---------------- */

class Exynos5420EmmcPart : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(Exynos5420EmmcPart)
    uint64_t base, sectors;
    const char *partName;
public:
    bool initPart(const char *name, uint64_t firstLba, uint64_t count, const char *content)
    {
        if (!IOBlockStorageDevice::init(0)) return false;
        partName = name; base = firstLba; sectors = count;
        setProperty("Exynos Partition", name);
        setProperty("Exynos Content", content);
        OSDictionary *chars = OSDictionary::withCapacity(1);
        if (chars) {
            OSString *s = OSString::withCString("Solid State");
            if (s) { chars->setObject("Medium Type", s); s->release(); }
            setProperty("Device Characteristics", chars);
            chars->release();
        }
        return true;
    }
    virtual IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                      IOStorageAttributes *, IOStorageCompletion *completion)
    {
        if (!buffer || !completion || !completion->action) return kIOReturnBadArgument;
        if (block > sectors || nblks > sectors - block) return kIOReturnBadArgument;
        bool writing = buffer->getDirection() == kIODirectionOut;
        buffer->prepare();
        int rc = emmc_rw(base + block, nblks, writing, buffer, 0);
        buffer->complete();
        IOStorage::complete(completion, rc == 0 ? kIOReturnSuccess
                            : (rc == -2 ? kIOReturnUnderrun : kIOReturnIOError),
                            rc == 0 ? nblks * 512ULL : 0);
        return kIOReturnSuccess;
    }
    virtual IOReturn doEjectMedia() { return kIOReturnUnsupported; }
    virtual IOReturn doFormatMedia(UInt64) { return kIOReturnUnsupported; }
    virtual UInt32 doGetFormatCapacities(UInt64 *, UInt32) const { return 0; }
    virtual IOReturn doLockUnlockMedia(bool) { return kIOReturnUnsupported; }
    virtual IOReturn doSynchronizeCache() { return kIOReturnSuccess; }
    virtual char *getVendorString() { static char s[] = "Samsung"; return s; }
    virtual char *getProductString() { return (char *)partName; }
    virtual char *getRevisionString() { static char s[] = "1.0"; return s; }
    virtual char *getAdditionalDeviceInfoString() { static char s[] = "Exynos5420 MSHC0"; return s; }
    virtual IOReturn reportBlockSize(UInt64 *v) { *v = 512; return kIOReturnSuccess; }
    virtual IOReturn reportMaxValidBlock(UInt64 *v) { *v = sectors - 1; return kIOReturnSuccess; }
    virtual IOReturn reportEjectability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportLockability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportRemovability(bool *v) { *v = false; return kIOReturnSuccess; }
    virtual IOReturn reportMediaState(bool *p, bool *c) { *p = true; *c = false; return kIOReturnSuccess; }
    virtual IOReturn reportPollRequirements(bool *r, bool *e) { *r = false; *e = false; return kIOReturnSuccess; }
    virtual IOReturn reportWriteProtection(bool *v) { *v = false; return kIOReturnSuccess; }
};
OSDefineMetaClassAndStructors(Exynos5420EmmcPart, IOBlockStorageDevice)

class Exynos5420EmmcDriver : public IOBlockStorageDriver {
    OSDeclareDefaultStructors(Exynos5420EmmcDriver)
protected:
    virtual IOMedia *instantiateMediaObject(UInt64 base, UInt64 byteSize, UInt32 blockSize, char *mediaName)
    {
        IOMedia *media = instantiateDesiredMediaObject();
        if (!media) return 0;
        OSString *content = OSDynamicCast(OSString, getProvider()->getProperty("Exynos Content"));
        OSString *pname = OSDynamicCast(OSString, getProvider()->getProperty("Exynos Partition"));
        if (!media->init(base, byteSize, blockSize, (IOMediaAttributeMask)0, true, true,
                         content ? content->getCStringNoCopy() : "Apple_HFS")) {
            media->release();
            return 0;
        }
        media->setName(pname ? pname->getCStringNoCopy() : mediaName);
        IOLog("EXYEMMC: %s IOMedia %s %llu MiB\n", pname ? pname->getCStringNoCopy() : "?",
              content ? content->getCStringNoCopy() : "Apple_HFS", (unsigned long long)(byteSize >> 20));
        return media;
    }
};
OSDefineMetaClassAndStructors(Exynos5420EmmcDriver, IOBlockStorageDriver)

/* GPT result, filled before the whole-disk device is published */
static uint64_t gDiskSectors, gSysF, gSysN, gUdF, gUdN;

/* ---------------- partition scheme: two nested levels ---------------- */

class Exynos5420EmmcScheme : public IOPartitionScheme {
    OSDeclareDefaultStructors(Exynos5420EmmcScheme)
    OSSet *parts;
    IOMedia *child(IOMedia *media, const char *name, const char *loc, uint32_t id,
                   uint64_t base, uint64_t bytes, const char *content)
    {
        IOMedia *m = new IOMedia;
        if (!m) return 0;
        if (!m->init(base, bytes, media->getPreferredBlockSize(), media->getAttributes(),
                     false, media->isWritable(), content)) {
            m->release();
            return 0;
        }
        m->setName(name);
        m->setLocation(loc);
        m->setProperty(kIOMediaPartitionIDKey, id, 32);
        return m;
    }
public:
    virtual bool init(OSDictionary *p = 0) { parts = 0; return IOPartitionScheme::init(p); }
    virtual void free() { if (parts) parts->release(); IOPartitionScheme::free(); }
    virtual IOService *probe(IOService *provider, SInt32 *score)
    {
        IOMedia *m = OSDynamicCast(IOMedia, provider);
        if (!m) return 0;
        const char *c = m->getContentHint();
        if (!c || strcmp(c, "Exynos_eMMC")) return 0;
        return IOPartitionScheme::probe(provider, score);
    }
    virtual bool start(IOService *provider)
    {
        if (!IOPartitionScheme::start(provider)) return false;
        IOMedia *media = getProvider();
        parts = OSSet::withCapacity(2);
        if (!parts) return false;
        IOMedia *m = child(media, "SYSTEM", "1", 1, gSysF * 512ULL, gSysN * 512ULL, "Apple_HFS");
        if (m) { parts->setObject(m); m->release(); }
        if (gUdN) {
            m = child(media, "USERDATA", "2", 2, gUdF * 512ULL, gUdN * 512ULL, "Apple_HFSX");
            if (m) { parts->setObject(m); m->release(); }
        }
        OSIterator *it = OSCollectionIterator::withCollection(parts);
        if (!it) return false;
        while ((m = (IOMedia *)it->getNextObject())) {
            if (m->attach(this)) {
                attachMediaObjectToDeviceTree(m);
                m->registerService();
                IOLog("EXYEMMC: disk0s%s %s %llu MiB\n", m->getLocation(),
                      m->getContentHint(), (unsigned long long)(m->getSize() >> 20));
            }
        }
        it->release();
        return true;
    }
};
OSDefineMetaClassAndStructors(Exynos5420EmmcScheme, IOPartitionScheme)

static const char exyEmmcPersonalities[] =
"<array>"
"<dict>"
"  <key>IOClass</key><string>Exynos5420EmmcDriver</string>"
"  <key>IOProviderClass</key><string>Exynos5420EmmcPart</string>"
"  <key>IOProbeScore</key><integer>10000</integer>"
"</dict>"
"<dict>"
"  <key>IOClass</key><string>Exynos5420EmmcScheme</string>"
"  <key>IOProviderClass</key><string>IOMedia</string>"
"  <key>IOMatchCategory</key><string>IOStorage</string>"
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

/* GPT: match the partition name (UTF-16LE, ASCII only), else fall back to the entry index. */
static bool gpt_find(const uint8_t *ents, uint32_t nents, uint32_t esz, const char *name,
                     uint32_t fallbackIdx, uint64_t *first, uint64_t *count)
{
    int hit = -1;
    for (uint32_t i = 0; i < nents && hit < 0; i++) {
        const uint8_t *e = ents + i * esz;
        uint32_t k = 0;
        for (; name[k]; k++) {
            uint8_t c = e[56 + 2 * k];
            if (c >= 'a' && c <= 'z') c -= 32;
            if (c != (uint8_t)name[k] || e[57 + 2 * k]) break;
        }
        if (!name[k] && !e[56 + 2 * k] && !e[57 + 2 * k]) hit = (int)i;
    }
    if (hit < 0 && fallbackIdx < nents) hit = (int)fallbackIdx;
    if (hit < 0) return false;
    const uint8_t *e = ents + hit * esz;
    uint64_t f, l;
    bcopy(e + 32, &f, 8);
    bcopy(e + 40, &l, 8);
    if (!f || l < f) return false;
    *first = f; *count = l - f + 1;
    IOLog("EXYEMMC: GPT #%d %s lba %llu, %llu sectors\n", hit + 1, name,
          (unsigned long long)f, (unsigned long long)(l - f + 1));
    return true;
}

void exynos5420_register_storage(IOService *platform)
{
    if (!emmc_hw_init()) { IOLog("EXYEMMC: init failed\n"); return; }

    /* GPT header at LBA 1, entries (normally 128 x 128 bytes) following it. */
    uint8_t *tbl = (uint8_t *)IOMalloc(64 * 512);
    if (!tbl) return;
    if (emmc_rw(1, 1, false, 0, tbl) == 0 && !bcmp(tbl, "EFI PART", 8)) {
        uint64_t entLba, altLba; uint32_t nents, esz;
        bcopy(tbl + 32, &altLba, 8);   /* backup header = last LBA of the device */
        bcopy(tbl + 72, &entLba, 8); bcopy(tbl + 80, &nents, 4); bcopy(tbl + 84, &esz, 4);
        gDiskSectors = altLba + 1;
        if (esz >= 128 && esz <= 512 && nents && (uint64_t)nents * esz <= 64 * 512 &&
            emmc_rw(entLba, ((uint64_t)nents * esz + 511) / 512, false, 0, tbl) == 0) {
            gpt_find(tbl, nents, esz, "SYSTEM", 17, &gSysF, &gSysN);
            gpt_find(tbl, nents, esz, "USERDATA", 20, &gUdF, &gUdN);
        }
    } else {
        IOLog("EXYEMMC: no GPT at LBA1 (err %x st %x)\n", gExyEmmcErr[2], gExyEmmcErr[3]);
    }
    IOFree(tbl, 64 * 512);
    if (!gSysN || !gDiskSectors || gSysF + gSysN > gDiskSectors ||
        (gUdN && (gUdF < gSysF || gUdF + gUdN > gDiskSectors))) {
        IOLog("EXYEMMC: no usable SYSTEM/USERDATA in GPT\n");
        return;
    }

    OSObject *decoded = OSUnserializeXML(exyEmmcPersonalities);
    OSArray *drivers = OSDynamicCast(OSArray, decoded);
    if (!drivers || !gIOCatalogue->addDrivers(drivers, false)) {
        IOLog("EXYEMMC: catalogue registration failed\n");
        if (decoded) decoded->release();
        return;
    }
    decoded->release();

    Exynos5420EmmcPart *dev = new Exynos5420EmmcPart;
    if (!dev) return;
    if (dev->initPart("eMMC", 0, gDiskSectors, "Exynos_eMMC") && dev->attach(platform)) {
        if (dev->start(platform)) dev->registerService();
        else dev->detach(platform);
    }
    dev->release();
    IOLog("EXYEMMC: online, %llu sectors, %u sectors/cmd\n", (unsigned long long)gDiskSectors, gEmmcMaxSecs);
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
