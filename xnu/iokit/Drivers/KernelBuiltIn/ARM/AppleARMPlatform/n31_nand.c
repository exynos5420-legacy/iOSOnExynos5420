#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * n31_nand.c -- S5L8740 PPN NAND Block Driver with Volatile RAM COW & Optional
 *               Persistent FTL Write Support.
 *
 * Logical-to-physical translation uses a pre-handoff physical extent manifest
 * placed at physical DRAM 0x0be80000 (512 KiB reserved above the 0x0be00000
 * LCD framebuffer) built from the pre-handoff logical-to-physical translation
 * state. When persistent writes are disabled (or no free erase band pool is
 * present), all filesystem writes from XNU/iOS are absorbed into an in-RAM
 * volatile Copy-On-Write (COW) overlay and discarded on reboot.
 */

#include <stdint.h>
#include <string.h>
#include <libkern/libkern.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void n31_mbx_dcache_clean(const void *va, size_t len);
extern void n31_mbx_dcache_inv(void *va, size_t len);
extern void n31_mbx_dcache_clean_inv(void *va, size_t len);
extern volatile uint32_t gN31BootReads;
extern volatile uint32_t gN31TickCount;
extern volatile uint32_t gN31LastUsbTick;

/* Physical MMIO & manifest addresses */
#define N31_FMC_PHYS            0x38a00000u
#define N31_PSC_PHYS            0x39700000u
#define N31_CLKCON_PHYS         0x3c500000u
#define N31_USEC_PHYS           0x3c700000u /* +0x84 = 1 MHz timer counter */
#define N31_GPIO_PHYS           0x3cf00000u

#define N31_NAND_MANIFEST_PHYS  0x0be80000u /* 512 KiB manifest window above LCD framebuffer */
#define N31_NAND_MANIFEST_SIZE  0x00080000u
#define N31_NAND_DMA_PHYS       0x0bfc0000u /* 16 KiB uncached fallback DMA buf (cached IOBuffer used normally) */
#define N31_NAND_DMA_SIZE       0x00004000u
#define N31_NAND_MANIFEST_MAGIC 0x4e31334eu /* "N31N" */
#define N31_NAND_MANIFEST_VER   1u
#define N31_NAND_MANIFEST_VER2  2u
#define N31_NAND_WPOOL_MAGIC    0x5731334eu /* "N31W" */
#define N31_NAND_WPOOL_VER      1u
#define N31_NAND_WPOOL_MAX_SB   128u
#define N31_MAX_DIE_BLOCKS      16384u

/* On-media FTL metadata tags and padding sentinel */
#define N31_LBA_PAD_SENTINEL    0xffff0000u
#define N31_META_TYPE_DATA      0x01u
#define N31_META_TYPE_INDEX     0x1cu
#define N31_META_TYPE_CXT       0x1fu

/* FMC bus profiles and status/control bitmasks */
#define FMC_WAIT_US             100000u
#define FMC_PROG_WAIT_US        500000u
#define FMC_POLL_BIT            0x00800000u
#define FMC_STAT_POLL_CLR       0x01800000u
#define FMC_STAT_XFER_BOTH      0x00100008u
#define FMC_RUN_TM              0x20010000u
#define FMC_TM_READ_DMA         0x21010800u
#define FMC_TM_WRITE            0x01033800u
#define FMC_TM_STATUS           0x21011800u
#define FMC_SLOW_TM             0x000ff000u
#define FMC_CS_PROBE            0x20010001u
#define FMC_CTRL0_DMA_CLR       ((1u << 24) | (1u << 10))
#define FMC_CTRL0_DMA_START     ((1u << 24) | 1u)
#define FMC_CTRL0_DMA_SET       (1u << 24)
#define CLK_G4C_MASK            0x00545000u
#define CLK_G68_MASK            0x00002800u
#define PSC_FMC_DOM             0x00000040u

/* PPN controller protocol commands, features, and status masks */
#define PPN_FEAT_POWER_STATE    0x0180u
#define PPN_FEAT_ERR_CLEAR      0x3380u
#define PPN_CMD_ERASE           0x67u
#define PPN_CMD_ERASE_LAST      0x6au
#define PPN_CMD_ERASE_EXEC      0xd7u
#define PPN_ST_READY            0x40u
#define PPN_ST_ERASE_CHECK_MASK 0x55u
#define PPN_CTRL_ERR_MASK       0x11u
#define PPN_CTRL_READY_MASK     0x42u
#define PPN_CTRL_IDLE_MASK      0x62u

/* Pre-handoff extent manifest layout (shared with n31/tools/boot_ios_nand.py) */
struct n31_nand_extent {
    uint32_t img_lba4k;   /* 4 KiB block index in image (sorted ascending) */
    uint32_t count4k;     /* contiguous 4 KiB blocks */
    uint32_t vpn_start;   /* starting virtual page index (unmapped_vpn = zeros) */
    uint32_t ftl_lba0;    /* starting logical 4 KiB block index (equals meta[2]) */
};

struct n31_nand_manifest_hdr {
    uint32_t magic;
    uint32_t version;
    uint32_t total_sectors512;
    uint32_t num_extents;
    uint32_t vblk_pages;
    uint32_t sects_per_page;
    uint32_t die_blocks;
    uint32_t unmapped_vpn;
    uint32_t crc32;
    uint32_t test_vpn;
    uint32_t test_ftl_lba;
    uint32_t flags;
    uint8_t  good_bank_bm[1088];
};

struct n31_nand_manifest_v2_hdr {
    uint32_t magic;
    uint32_t version;
    uint32_t total_sectors512;
    uint32_t num_extents;
    uint32_t vblk_pages;
    uint32_t sects_per_page;
    uint32_t die_blocks;
    uint32_t unmapped_vpn;
    uint32_t crc32;
    uint32_t test_vpn;
    uint32_t test_ftl_lba;
    uint32_t flags;
    uint32_t bitmap_bytes;
    uint16_t pages_per_block;
    uint8_t  num_ces;
    uint8_t  dies_per_ce;
    uint8_t  num_banks;
    uint8_t  bm_stride;
    uint8_t  page_bits;
    uint8_t  block_bits;
    uint8_t  die_bits;
    uint8_t  row_addr_bytes;
    uint8_t  full_addr_bytes;
    uint8_t  reserved0;
    uint8_t  ce_map[4];
    uint32_t proto_ver;
    uint32_t reserved1[2];
};
_Static_assert(sizeof(struct n31_nand_manifest_v2_hdr) == 80u, "n31_nand_manifest_v2_hdr must be 80 bytes");

struct n31_nand_geom {
    uint32_t vblk_pages;
    uint32_t sects_per_page;
    uint32_t page_bytes;
    uint32_t die_blocks;
    uint32_t pages_per_block;
    uint32_t num_ces;
    uint32_t dies_per_ce;
    uint32_t num_banks;
    uint32_t bm_stride;
    uint32_t bm_bytes;
    uint32_t page_bits;
    uint32_t block_bits;
    uint32_t die_bits;
    uint32_t row_addr_bytes;
    uint32_t full_addr_bytes;
    uint32_t proto_ver;
    uint8_t  ce_map[4];
    uint8_t  full_sect_mask;
    uint8_t  full_bm_tag;
    uint32_t stripe_pages;
    uint32_t stripe_vbas;
};

struct n31_nand_free_band {
    uint16_t band;
    uint8_t  needs_erase;
    uint8_t  good_bm;
};

struct n31_nand_wpool_hdr {
    uint32_t magic;
    uint32_t version;
    uint32_t start_seq_lo;
    uint32_t start_seq_hi;
    uint32_t max_lba;
    uint32_t num_free_bands;
    uint32_t crc32;
    uint32_t reserved;
};

/* 16-byte FTL band-index run entry */
struct n31_ftl_run_entry {
    uint32_t seq_off;
    uint32_t seq_hi;
    uint32_t lba;
    uint32_t count;
};

/* MMIO mappings */
static vm_offset_t gFmcBase  = 0;
static vm_offset_t gPscBase  = 0;
static vm_offset_t gClkBase  = 0;
static vm_offset_t gUsecBase = 0;
static vm_offset_t gGpioBase = 0;
static vm_offset_t gDmaVirt  = 0;
static uint32_t    gDmaPhys  = N31_NAND_DMA_PHYS;
static int         gDmaCached = 0;
static uint8_t    *gWrBufVirt = NULL; /* 64 KiB or 128 KiB physically contiguous write stripe */
static uint32_t    gWrBufPhys = 0;
static uint32_t    gWrBufSize = 0;
static uint32_t   *gPrepVirt  = NULL; /* 4 KiB physically contiguous prep row list */
static uint32_t    gPrepPhys  = 0;

void n31_nand_set_cached_dma_ex(void *virt, uint32_t phys, uint32_t size)
{
    if (virt && phys && size >= 16384u) {
        gDmaVirt   = (vm_offset_t)virt;
        gDmaPhys   = phys;
        gDmaCached = 1;
        if (size >= 151552u) { /* 16 KiB read + 128 KiB write stripe + 4 KiB prep list = 148 KiB */
            gWrBufVirt = (uint8_t *)virt + 16384u;
            gWrBufPhys = phys + 16384u;
            gWrBufSize = 131072u;
            gPrepVirt  = (uint32_t *)((uint8_t *)virt + 147456u);
            gPrepPhys  = phys + 147456u;
        } else if (size >= 86016u) { /* 16 KiB read + 64 KiB write stripe + 4 KiB prep list = 84 KiB */
            gWrBufVirt = (uint8_t *)virt + 16384u;
            gWrBufPhys = phys + 16384u;
            gWrBufSize = 65536u;
            gPrepVirt  = (uint32_t *)((uint8_t *)virt + 81920u);
            gPrepPhys  = phys + 81920u;
        }
    }
}

static inline volatile uint32_t *reg32(vm_offset_t base, uint32_t off)
{
    return (volatile uint32_t *)(base + off);
}

#define FMC(o)  (*reg32(gFmcBase,  (o)))
#define PSC(o)  (*reg32(gPscBase,  (o)))
#define CLK(o)  (*reg32(gClkBase,  (o)))
#define GPIO(o) (*reg32(gGpioBase, (o)))
#define USEC    (*reg32(gUsecBase, 0x84u)) /* 1 MHz monotonic counter low 32 bits */

/* Driver state */
static struct n31_nand_manifest_hdr gHdr;
static struct n31_nand_geom gGeom;
static uint8_t *gGoodBm = NULL;
static struct n31_nand_extent *gExtents = NULL;
static uint32_t gReadMode = 0; /* 1=PIO-full, 2=PIO-row, 3=PIO-1sect, 4=DMA-page */
static uint8_t  gLastSt   = 0;
static uint32_t gNandReads = 0;
static uint32_t gCacheHits = 0;
static uint32_t gCowWrites = 0;
static uint32_t gMetaMismatches = 0;
static int      gNandReady = 0;

/* 32-page (512 KiB) 16 KiB-page LRU read cache: maximizes 2 us RAM hits for adjacent
 * 4 KiB random dyld_shared_cache faults during cold app launches & Spotlight. */
#define NAND_PCACHE_SLOTS 32u
struct nand_pcache_entry {
    uint32_t ce;
    uint32_t row;
    uint32_t age;
    uint8_t  valid_mask; /* bit s = sector s valid (0..3) */
    uint32_t meta[4][4];
    uint8_t  data[4 * 4096];
};
static struct nand_pcache_entry *gPCache = NULL;
static uint32_t gPCacheTick = 0;

/* Dynamic volatile RAM COW hash table (up to 1024 x 4 KiB = 4 MiB max, allocated on demand) */
#define NAND_COW_BUCKETS 512u
#define NAND_COW_MAX_SLOTS 1024u
struct nand_cow_slot {
    uint32_t lba4k;
    uint8_t *data; /* 4096 bytes */
    struct nand_cow_slot *next;
};
static struct nand_cow_slot *gCowBuckets[NAND_COW_BUCKETS];
static uint32_t gCowCount = 0;

/* --- Utilities --- */

static uint32_t crc32_ieee(const uint8_t *buf, uint32_t len)
{
    uint32_t crc = 0xffffffffu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (unsigned b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
    return ~crc;
}

static void ndelay_us(uint32_t us)
{
    uint32_t t0 = USEC;
    uint32_t spin = 0;
    while ((uint32_t)(USEC - t0) < us && ++spin < us * 128u + 1024u)
        __asm__ volatile("" ::: "memory");
}

static int wait_any32(volatile uint32_t *reg, uint32_t mask, uint32_t timeout_us)
{
    uint32_t t0 = USEC;
    for (uint32_t n = 0; ; n++) {
        if (*reg & mask)
            return 0;
        if ((uint32_t)(USEC - t0) >= timeout_us || n >= timeout_us * 64u)
            return -1;
    }
}

static int wait_eq32(volatile uint32_t *reg, uint32_t mask, uint32_t val, uint32_t timeout_us)
{
    uint32_t t0 = USEC;
    for (uint32_t n = 0; ; n++) {
        if ((*reg & mask) == val)
            return 0;
        if ((uint32_t)(USEC - t0) >= timeout_us || n >= timeout_us * 64u)
            return -1;
    }
}

/* --- Low-level FMC bus primitives --- */

static int fmc_wt(uint32_t m)
{
    int r = wait_any32(&FMC(0x48), m, FMC_WAIT_US);
    if (r != 0 && m != FMC_POLL_BIT)
        return -1;
    if (m == FMC_POLL_BIT)
        FMC(0x04) = 0x20u;
    FMC(0x48) = m;
    __asm__ volatile("dsb sy" ::: "memory");
    return r;
}

static int fmc_cmd(uint32_t c)
{
    FMC(0x08) = c;
    __asm__ volatile("dsb sy" ::: "memory");
    return fmc_wt(2u);
}

static int fmc_addr_lo(unsigned n, uint32_t a0)
{
    FMC(0x0c) = a0;
    FMC(0x2c) = n - 1u;
    FMC(0x04) = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    return fmc_wt(4u);
}

static int fmc_addr_full(unsigned n, uint32_t a0, uint32_t a1)
{
    FMC(0x10) = a1;
    return fmc_addr_lo(n, a0);
}

static int bm_is_all_good(const uint8_t *bm_base, uint32_t vblk)
{
    if (!bm_base || vblk >= gGeom.die_blocks)
        return 0;
    const uint8_t *p = bm_base + vblk * gGeom.bm_stride;
    for (uint32_t b = 0; b < gGeom.num_banks; b++) {
        if ((p[b >> 3] & (1u << (b & 7u))) == 0u)
            return 0;
    }
    return 1;
}

static inline int ppn_ver_is_15_plus(uint32_t v)
{
    uint32_t maj = (v >> 16) & 0xffu;
    uint32_t min = (v >> 8) & 0xffu;
    return (maj > 1u) || (maj == 1u && min >= 5u);
}

static inline unsigned ce_to_slot(unsigned ce)
{
    for (unsigned i = 0; i < gGeom.num_ces && i < 2u; i++) {
        if (gGeom.ce_map[i] == ce)
            return i;
    }
    return 0u;
}

static int fmc_data_in(uint32_t *buf, unsigned len)
{
    FMC(0x30) = len - 1u;
    FMC(0x14) = 1u;
    FMC(0x24) = 0u;
    FMC(0x04) = 0x22u;
    __asm__ volatile("dsb sy" ::: "memory");
    int r = fmc_wt(8u);
    if (r != 0)
        return r;
    FMC(0x30) = 3u;
    FMC(0x14) = 0x100u;
    FMC(0x00) &= 0xfefffbffu;
    FMC(0x28) = 0u;
    FMC(0x04) = 0x1e0u;
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i = 0, stall = 0; i < len / 4u; ) {
        uint32_t w = FMC(0x80);
        if ((FMC(0x28) & 0xffu) == ((i * 4u + 4u) & 0xffu)) {
            buf[i++] = w;
            stall = 0;
        } else if (++stall > 8192u) {
            r = -1;
            break;
        }
    }
    FMC(0x48) = 0x00100000u;
    FMC(0x04) = 0x20u;
    __asm__ volatile("dsb sy" ::: "memory");
    return r;
}

static inline void fmc_sel(unsigned ce, uint32_t tm)
{
    FMC(0x00) = tm | ((1u << ce) << 1) | 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void fmc_desel(void)
{
    FMC(0x00) = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Deselect CEs while preserving the bus write profile across erase/program transfers. */
static inline void fmc_desel_wr(void)
{
    FMC(0x00) = (FMC_TM_WRITE & ~0x01000000u) | 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void fmc_quiesce(void)
{
    fmc_desel();
    FMC(0x04) = 0x20u;
    FMC(0x48) = 0xffffffffu;
    FMC(0x14) = 0u;
    FMC(0x24) = 0u;
    FMC(0x28) = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    ndelay_us(1000u);
}

static uint32_t fmc_ctl_init(void)
{
    FMC(0x00) = 1u;
    FMC(0xc00) = 8u;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t t0 = USEC, v;
    for (uint32_t n = 0; (v = FMC(0xc08)) != 0u; n++) {
        if (v == 4u)
            FMC(0xc00) = 2u;
        if ((uint32_t)(USEC - t0) >= FMC_WAIT_US || n >= FMC_WAIT_US * 64u)
            return 1u;
    }
    if (FMC(0xc6c) != 0x10u) {
        FMC(0xc60) = 1u;
        int r = wait_eq32(&FMC(0xc64), ~0u, 1u, FMC_WAIT_US);
        FMC(0xc60) = 0u;
        if (r != 0)
            return 2u;
    }
    FMC(0xc00) = 0x00080000u;
    FMC(0x04)  = 0x00000800u;
    __asm__ volatile("dsb sy" ::: "memory");
    if (wait_any32(&FMC(0x04), 0x40000000u, FMC_WAIT_US) != 0)
        return 3u;
    FMC(0x04)  = 0x80000000u;
    FMC(0x81c) = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0u;
}

static uint32_t fmc_latch(void)
{
    FMC(0x00) = FMC_CS_PROBE;
    __asm__ volatile("dsb sy" ::: "memory");
    return FMC(0x00);
}

static uint32_t fmc_power_wake(void)
{
    if ((PSC(0x14) & PSC_FMC_DOM) == 0u)
        return 0u;
    uint32_t r = 1u;
    PSC(0x1c) = 0x00140065u;
    PSC(0x100) &= ~PSC_FMC_DOM;
    PSC(0x0c) = PSC_FMC_DOM;
    __asm__ volatile("dsb sy" ::: "memory");
    if (wait_eq32(&PSC(0x14), PSC_FMC_DOM, 0u, FMC_WAIT_US) != 0)
        r = 2u;
    ndelay_us(1000u);
    PSC(0x100) |= PSC_FMC_DOM;
    __asm__ volatile("dsb sy" ::: "memory");
    return r;
}

static void fmc_nand_pins(void)
{
    GPIO(0xc0)  = (GPIO(0xc0)  & 0x0fu)       | 0x22222220u;
    GPIO(0xe0)  = 0x22222222u;
    GPIO(0xf4) |= 0xfeu;
    GPIO(0x100) = (GPIO(0x100) & 0xff0000f0u) | 0x00333302u;
    GPIO(0x114) |= 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void fmc_recover(void)
{
    (void)fmc_ctl_init();
    if (fmc_latch() == FMC_CS_PROBE)
        return;
    CLK(0x1c) = (CLK(0x1c) & 0xffffu) | 0x10050000u; /* Default FMC clock divider */
    __asm__ volatile("dsb sy" ::: "memory");
    ndelay_us(100u);
    if (fmc_latch() == FMC_CS_PROBE)
        return;
    if (fmc_power_wake() == 1u)
        ndelay_us(2000u);
    if (fmc_latch() == FMC_CS_PROBE)
        return;
    CLK(0x4c) &= ~CLK_G4C_MASK;
    CLK(0x68) &= ~CLK_G68_MASK;
    __asm__ volatile("dsb sy" ::: "memory");
    ndelay_us(100u);
    (void)fmc_latch();
}

/* PPN 1.5 SET FEATURES helper (0xEF + 2B addr + 4B val + 0xE7 + 0x77/0x7D poll). */
static int fmc_ppn_set_feature(unsigned ce, uint16_t feat_addr, uint32_t feat_val)
{
    fmc_sel(ce, FMC_SLOW_TM);
    int r = fmc_cmd(0xefu);
    if (!r) r = fmc_addr_lo(2u, feat_addr);
    if (!r) {
        FMC(0x00) |= (1u << 25);
        FMC(0x00) &= 0xfefffbffu;
        FMC(0x14) = 1u;
        FMC(0x24) = 0u;
        FMC(0x04) = 0x2e0u;
        FMC(0x80) = feat_val;
        FMC(0x48) = 0x00100000u;
        FMC(0x04) = 0x20u;
        FMC(0x00) &= ~(1u << 25);
        FMC(0x30) = 3u;
        FMC(0x14) = 0x100u;
        FMC(0x04) = 0x000100e4u;
        __asm__ volatile("dsb sy" ::: "memory");
        r = fmc_wt(8u);
    }
    if (!r) r = fmc_cmd(0xe7u);
    if (!r) r = fmc_cmd(0x77u);
    if (!r) r = fmc_cmd(0x7du);
    if (!r) {
        FMC(0x48) = FMC_POLL_BIT;
        FMC(0x04) = 0xeau;
        __asm__ volatile("dsb sy" ::: "memory");
        if (wait_any32(&FMC(0x48), FMC_POLL_BIT, 100000u) != 0)
            r = -1;
        FMC(0x04) = 0x20u;
        FMC(0x48) = FMC_POLL_BIT;
        gLastSt = (uint8_t)(FMC(0x4c) & 0xffu);
        FMC(0x48) = 0x01000000u;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (!r) r = fmc_cmd(0x77u);
    if (r != 0)
        fmc_quiesce();
    else
        fmc_desel();
    return r;
}

static int fmc_set_power(unsigned ce)
{
    return fmc_ppn_set_feature(ce, PPN_FEAT_POWER_STATE, 2u);
}

/* Clear latched controller error state via SET FEATURES without issuing 0xFF reset. */
static void fmc_ppn_clear_err(unsigned ce)
{
    fmc_quiesce();
    /* Drain pending status byte before clearing error state */
    fmc_sel(ce, FMC_TM_STATUS);
    (void)fmc_cmd(0x77u);
    fmc_desel();
    if (fmc_ppn_set_feature(ce, PPN_FEAT_ERR_CLEAR, 1u) != 0)
        fmc_quiesce();
    else
        fmc_desel();
    if (gPCache) {
        for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
            if (gPCache[i].valid_mask && gPCache[i].ce == ce)
                gPCache[i].valid_mask = 0;
        }
    }
}

static int fmc_probe_ce(unsigned ce, uint32_t *out_id0, uint32_t *out_id1, int *out_pwr_rc, uint8_t *out_pwr_st)
{
    uint32_t p[2] = {0, 0};
    /* First try non-destructive READ ID at active runtime timing (preserve initialized die state) */
    fmc_sel(ce, FMC_RUN_TM);
    if (!fmc_cmd(0x90u) && !fmc_addr_lo(1u, 0u))
        (void)fmc_data_in(p, 8u);
    fmc_desel();
    if ((p[0] & 0xffffffu) == 0x4e5050u) {
        if (out_id0) *out_id0 = p[0];
        if (out_id1) *out_id1 = p[1];
        if (out_pwr_rc) *out_pwr_rc = 99; /* preserved active die state */
        if (out_pwr_st) *out_pwr_st = PPN_ST_READY;
        return 0;
    }

    /* Fallback: cold reset + READ ID + volatile power state 2 */
    for (unsigned t = 0; t < 3u; t++) {
        uint32_t tm = (t == 1u) ? FMC_RUN_TM : FMC_SLOW_TM;
        if (t == 2u)
            fmc_quiesce();
        if (t != 1u) {
            fmc_sel(ce, tm);
            ndelay_us(10u);
            (void)fmc_cmd(0xffu);
            ndelay_us(t ? 100000u : 50000u);
        }
        p[0] = p[1] = 0;
        fmc_sel(ce, tm);
        if (!fmc_cmd(0x90u) && !fmc_addr_lo(1u, 0u))
            (void)fmc_data_in(p, 8u);
        fmc_desel();
        if ((p[0] & 0xffffffu) == 0x4e5050u) /* "PPN" */
            break;
    }
    if (out_id0) *out_id0 = p[0];
    if (out_id1) *out_id1 = p[1];
    if ((p[0] & 0xffffffu) != 0x4e5050u)
        return -1;
    int prc = fmc_set_power(ce);
    if (out_pwr_rc) *out_pwr_rc = prc;
    if (out_pwr_st) *out_pwr_st = gLastSt;
    return 0;
}

static int fmc_poll_ca(uint8_t *out_st)
{
    FMC(0x48) = FMC_POLL_BIT;
    FMC(0x04) = 0x00cau;
    __asm__ volatile("dsb sy" ::: "memory");
    int r = wait_any32(&FMC(0x48), FMC_POLL_BIT, FMC_WAIT_US);
    uint8_t st = (uint8_t)(FMC(0x4c) & 0xffu);
    FMC(0x04) = 0x00030020u;
    FMC(0x48) = FMC_STAT_POLL_CLR;
    __asm__ volatile("dsb sy" ::: "memory");
    gLastSt = st;
    if (out_st)
        *out_st = st;
    return r;
}

static int fmc_wait_all(uint32_t mask)
{
    int r = wait_eq32(&FMC(0x48), mask, mask, FMC_WAIT_US);
    FMC(0x48) = mask;
    __asm__ volatile("dsb sy" ::: "memory");
    return r;
}

static void fmc_ppn_epilogue(void)
{
    /* Wait for controller idle */
    if (!fmc_cmd(0x77u) && !fmc_cmd(0x79u)) {
        for (unsigned tries = 0; tries < 256u; tries++) {
            uint8_t st = 0;
            if (fmc_poll_ca(&st) != 0)
                break;
            if ((st & PPN_CTRL_IDLE_MASK) == PPN_CTRL_IDLE_MASK)
                break;
            ndelay_us(2u);
        }
    }
    FMC(0x00) = FMC_CS_PROBE;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Phase 1: issue PPN read command to start flash array sense (tR).
 * Returns immediately (~2 us) so another CE can be issued in parallel. */
static int fmc_issue_read(unsigned ce, uint32_t row)
{
    FMC(0x00) = FMC_TM_READ_DMA | ((1u << ce) << 1) | 1u;
    FMC(0x48) = 0x0ff00ffeu;
    __asm__ volatile("dsb sy" ::: "memory");

    int r = fmc_cmd(0x0au);
    if (!r) r = fmc_addr_full(gGeom.full_addr_bytes, gGeom.sects_per_page * 0x1010u, row);
    if (!r) r = fmc_cmd(0x37u);
    FMC(0x00) = FMC_CS_PROBE;
    __asm__ volatile("dsb sy" ::: "memory");
    return r;
}

/* Phase 2: poll ready and stream sects_per_page x 4 KiB via hardware FMC DMA. */
static int fmc_finish_dma(unsigned ce, uint32_t out_meta[4][4], uint8_t *out_data)
{
    if (!gDmaVirt)
        return -1;
    unsigned sects = gGeom.sects_per_page;
    unsigned pbytes = gGeom.page_bytes;
    FMC(0x00) = FMC_TM_READ_DMA | ((1u << ce) << 1) | 1u;
    FMC(0x48) = 0x0ff00ffeu;
    __asm__ volatile("dsb sy" ::: "memory");

    /* Evict/invalidate any dirty cache lines in cached DMA buffer BEFORE hardware DMA writes DRAM! */
    if (gDmaCached)
        n31_mbx_dcache_clean_inv((void *)gDmaVirt, pbytes);

    int r = fmc_cmd(0x77u);
    if (!r) r = fmc_cmd(0x7du);
    uint8_t st = 0;
    if (!r) r = fmc_poll_ca(&st);
    int st_fail = (!r && (st & 0x10u)) ? 1 : 0;
    if (!r && !st_fail) r = fmc_cmd(0x7au);

    if (!r && !st_fail) {
        /* Read sector 0 metadata and first 1 KiB chunk */
        FMC(0x48) = FMC_STAT_XFER_BOTH;
        FMC(0x30) = 0x0fu;
        FMC(0x58) = 0x20u;
        FMC(0x04) = 0x32u;
        __asm__ volatile("dsb sy" ::: "memory");
        r = fmc_wt(8u);
        if (!r) {
            FMC(0x30) = 0x3ffu;
            FMC(0x58) = 0x01u;
            FMC(0x04) = 0x62u;
            FMC(0x40) = 0x1102u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = wait_eq32(&FMC(0x40), 2u, 0u, FMC_WAIT_US);
        }
        if (!r) {
            out_meta[0][0] = FMC(0x60);
            out_meta[0][1] = FMC(0x64);
            out_meta[0][2] = FMC(0x68);
            out_meta[0][3] = FMC(0x6c);
            FMC(0x34) = (gDmaPhys + 0u) | 0x80000000u;
            FMC(0x38) = 7u;
            FMC(0xc54) = 0x0cu;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wt(8u);
        }

        for (unsigned s = 0; !r && s < sects; s++) {
            /* Stream chunks 1, 2, 3 while DMA drains previous chunks to DRAM */
            FMC(0x14) = 0x102u; FMC(0x18) = 1u; FMC(0x04) = 0x1e2u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wait_all(FMC_STAT_XFER_BOTH);
            if (r) break;

            FMC(0x14) = 0x201u; FMC(0x18) = 2u; FMC(0x04) = 0x1e2u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wait_all(FMC_STAT_XFER_BOTH);
            if (r) break;

            FMC(0x14) = 0x102u; FMC(0x18) = 1u; FMC(0x04) = 0x1e2u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wait_all(FMC_STAT_XFER_BOTH);
            if (r) break;

            if (s + 1u < sects) {
                /* Read next sector metadata and chunk 0 while chunk 3 drains via DMA */
                FMC(0x30) = 0x0fu;
                FMC(0x58) = 0x20u;
                FMC(0x04) = 0x32u;
                __asm__ volatile("dsb sy" ::: "memory");
                r = fmc_wt(8u);
                if (r) break;

                FMC(0x14) = 0x201u;
                FMC(0x18) = 2u;
                FMC(0x30) = 0x3ffu;
                FMC(0x04) = 0x1e2u;
                FMC(0x40) = 0x1102u;
                __asm__ volatile("dsb sy" ::: "memory");
                r = wait_eq32(&FMC(0x40), 2u, 0u, FMC_WAIT_US);
                if (r) break;

                out_meta[s + 1u][0] = FMC(0x60);
                out_meta[s + 1u][1] = FMC(0x64);
                out_meta[s + 1u][2] = FMC(0x68);
                out_meta[s + 1u][3] = FMC(0x6c);

                r = wait_any32(&FMC(0x48), 0x00100000u, FMC_WAIT_US);
                if (r) break;

                FMC(0x34) = (gDmaPhys + (s + 1u) * 4096u) | 0x80000000u;
                FMC(0x38) = 7u;
                FMC(0xc54) = 0x0cu;
                __asm__ volatile("dsb sy" ::: "memory");
                r = fmc_wait_all(FMC_STAT_XFER_BOTH);
            } else {
                /* Drain final 1 KiB chunk of last sector via DMA */
                FMC(0x14) = 0x200u;
                FMC(0x18) = 2u;
                FMC(0x30) = 0x3ffu;
                FMC(0x04) = 0x1a0u;
                __asm__ volatile("dsb sy" ::: "memory");
                r = fmc_wait_all(0x00100000u);
            }
        }
    }

    fmc_ppn_epilogue();
    if (r != 0)
        return -1;
    if (st_fail)
        return -2;
    __asm__ volatile("dsb sy" ::: "memory");
    if (gDmaCached)
        n31_mbx_dcache_inv((void *)gDmaVirt, pbytes);
    memcpy(out_data, (const void *)gDmaVirt, pbytes);
    return 0;
}

/* Hardware FMC DMA 16 KiB (4x4 KiB) single-page read */
static int fmc_read_dma(unsigned ce, uint32_t row,
                        uint32_t out_meta[4][4], uint8_t *out_data)
{
    int r = fmc_issue_read(ce, row);
    if (r != 0) {
        fmc_ppn_epilogue();
        return -1;
    }
    return fmc_finish_dma(ce, out_meta, out_data);
}

/* 2-CE Interleaved Pipelined DMA Read (strictly read-only):
 * Issues 0x0a/0x37 to BOTH CE0 and CE1 up front so both NAND dies sense in parallel,
 * hiding the second die's tR latency completely behind the first die's 16 KiB DMA! */
static int fmc_read_dma_pair(unsigned ce0, uint32_t row0, uint32_t meta0[4][4], uint8_t *data0,
                             unsigned ce1, uint32_t row1, uint32_t meta1[4][4], uint8_t *data1)
{
    if (ce0 == ce1) {
        int r0 = fmc_read_dma(ce0, row0, meta0, data0);
        if (r0 != 0) return r0;
        return fmc_read_dma(ce1, row1, meta1, data1);
    }
    if (fmc_issue_read(ce0, row0) != 0) {
        fmc_ppn_epilogue();
        return -1;
    }
    if (fmc_issue_read(ce1, row1) != 0) {
        fmc_ppn_epilogue();
        return -1;
    }
    int r0 = fmc_finish_dma(ce0, meta0, data0);
    int r1 = fmc_finish_dma(ce1, meta1, data1);
    return (r0 != 0) ? r0 : r1;
}

/* Raw read of sectors from a PPN page.
 * mode 4: hardware FMC DMA (full page)
 * mode 1: PIO full addr, first_sect=0, count=sects_per_page
 * mode 2: PIO row-only addr, streams all sectors
 * mode 3: PIO full addr, single sector `req_sect`, count=1 */
static int fmc_read_raw(unsigned mode, unsigned ce, uint32_t row, unsigned req_sect,
                        uint32_t out_meta[4][4], uint8_t *out_data)
{
    if (mode == 4u)
        return fmc_read_dma(ce, row, out_meta, out_data);

    unsigned sects = gGeom.sects_per_page;
    FMC(0x38) = 7u;
    fmc_sel(ce, FMC_TM_READ_DMA);
    FMC(0x48) = 0x0ff00ffeu;
    FMC(0x81c) = 1u;
    __asm__ volatile("dsb sy" ::: "memory");

    int r = fmc_cmd(0x0au);
    if (!r) {
        if (mode == 1u) {
            /* Transfer length word: low16 = sects * (4096 + 16), high16 = byte offset (0) */
            r = fmc_addr_full(gGeom.full_addr_bytes, sects * 0x1010u, row);
        } else if (mode == 2u) {
            r = fmc_addr_lo(gGeom.row_addr_bytes, row);
        } else {
            r = fmc_addr_full(gGeom.full_addr_bytes, (((req_sect & 3u) * 0x1010u) << 16) | 0x1010u, row);
        }
    }
    if (!r) r = fmc_cmd(0x37u);
    if (!r) r = fmc_cmd(0x77u);
    if (!r) r = fmc_cmd(0x7du);
    uint8_t st = 0;
    if (!r) r = fmc_poll_ca(&st);
    int st_fail = (!r && (st & 0x10u)) ? 1 : 0;
    if (!r && !st_fail) r = fmc_cmd(0x7au);

    if (!r && !st_fail) {
        unsigned s_start = (mode == 3u) ? (req_sect & 3u) : 0u;
        unsigned s_end   = (mode == 3u) ? (s_start + 1u) : sects;
        for (unsigned s = s_start; !r && s < s_end; s++) {
            r = fmc_data_in(out_meta[s], 16u);
            uint32_t *dst = (uint32_t *)(out_data + s * 4096u);
            for (unsigned k = 0; !r && k < 4u; k++)
                r = fmc_data_in(dst + 256u * k, 1024u);
        }
    }
    fmc_ppn_epilogue();
    if (r != 0)
        return -1;
    return st_fail ? -2 : 0;
}

/* --- VFL VPN -> (ce, row, sector) --- */

static int vpn_to_phys(uint32_t vpn, unsigned *out_ce, uint32_t *out_row, unsigned *out_sect)
{
    uint32_t vpage = vpn / gGeom.sects_per_page;
    uint32_t sect  = vpn % gGeom.sects_per_page;
    uint32_t vblk  = vpage / gGeom.vblk_pages;
    uint32_t rem   = vpage % gGeom.vblk_pages;
    if (!gGoodBm || vblk >= gGeom.die_blocks)
        return -1;
    const uint8_t *bm = gGoodBm + vblk * gGeom.bm_stride;
    uint8_t banks[128];
    unsigned nb = 0;
    for (unsigned b = 0; b < gGeom.num_banks; b++) {
        if (bm[b >> 3] & (1u << (b & 7u)))
            banks[nb++] = (uint8_t)b;
    }
    if (nb == 0u)
        return -1;
    uint32_t pg_in_blk = rem / nb;
    if (pg_in_blk >= gGeom.pages_per_block)
        return -1;
    uint32_t bank   = banks[rem % nb];
    uint32_t die    = bank % gGeom.dies_per_ce;
    uint32_t ce_idx = (bank / gGeom.dies_per_ce) % gGeom.num_ces;
    *out_ce   = gGeom.ce_map[ce_idx];
    *out_row  = (die << (gGeom.page_bits + gGeom.block_bits)) | (vblk << gGeom.page_bits) | pg_in_blk;
    *out_sect = sect;
    return 0;
}

/* --- Page-cached 4 KiB sector read --- */

static const uint8_t gZero4k[4096];

static int nand_read_vpn_4k_ptr(uint32_t vpn, uint32_t expected_ftl_lba, const uint8_t **out_ptr)
{
    if (vpn >= gHdr.unmapped_vpn) {
        *out_ptr = gZero4k;
        return 0;
    }
    unsigned ce = 0, sect = 0;
    uint32_t row = 0;
    if (vpn_to_phys(vpn, &ce, &row, &sect) != 0)
        return -1;

    /* Check 32-page LRU cache */
    struct nand_pcache_entry *hit = NULL;
    struct nand_pcache_entry *lru = &gPCache[0];
    for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
        struct nand_pcache_entry *e = &gPCache[i];
        if (e->valid_mask && e->ce == ce && e->row == row) {
            hit = e;
            break;
        }
        if (!e->valid_mask || e->age < lru->age)
            lru = e;
    }

    if (hit && (hit->valid_mask & (1u << sect))) {
        if ((gHdr.flags & 1u) && expected_ftl_lba != 0xffffffffu &&
            hit->meta[sect][2] != expected_ftl_lba) {
            if (++gMetaMismatches <= 8u) {
                IOLog("N31Nand: HIT meta mismatch #%u: got=0x%x exp=0x%x ce=%u row=0x%06x s=%u\n",
                      gMetaMismatches, hit->meta[sect][2], expected_ftl_lba, ce, row, sect);
            }
            hit->valid_mask = 0; /* force clean re-read */
        } else {
            hit->age = ++gPCacheTick;
            gCacheHits++;
            *out_ptr = hit->data + sect * 4096u;
            return 0;
        }
    }

    struct nand_pcache_entry *slot = hit ? hit : lru;
    if (!hit) {
        slot->ce = ce;
        slot->row = row;
        slot->valid_mask = 0;
    }

    int rc = fmc_read_raw(gReadMode, ce, row, sect, slot->meta, slot->data);
    if (rc != 0) {
        /* Clear latched controller error without issuing a full 0xFF reset */
        IOLog("N31Nand: read retry rc=%d ce=%u row=0x%06x sect=%u st=0x%02x -> clearing error\n",
              rc, ce, row, sect, gLastSt);
        fmc_ppn_clear_err(ce);
        slot->ce = ce;
        slot->row = row;
        slot->valid_mask = 0;
        rc = fmc_read_raw(gReadMode, ce, row, sect, slot->meta, slot->data);
        if (rc != 0) {
            IOLog("N31Nand: read err=%d ce=%u row=0x%06x sect=%u st=0x%02x lba=0x%x meta=%08x,%08x,%08x,%08x\n",
                  rc, ce, row, sect, gLastSt, expected_ftl_lba,
                  slot->meta[sect][0], slot->meta[sect][1], slot->meta[sect][2], slot->meta[sect][3]);
            return -1;
        }
    }

    slot->valid_mask |= (gReadMode == 3u) ? (uint8_t)(1u << sect) : gGeom.full_sect_mask;
    slot->age = ++gPCacheTick;
    gNandReads++;
    if ((gNandReads & 0xfffu) == 0u) {
        IOLog("N31Nand: pcache reads=%u hits=%u (%u%% hit)\n",
              gNandReads, gCacheHits,
              (gNandReads + gCacheHits) ? ((gCacheHits * 100u) / (gNandReads + gCacheHits)) : 0u);
    }

    if ((gHdr.flags & 1u) && expected_ftl_lba != 0xffffffffu) {
        if (slot->meta[sect][2] != expected_ftl_lba) {
            if (++gMetaMismatches <= 8u) {
                IOLog("N31Nand: meta LBA mismatch #%u: got=0x%x exp=0x%x ce=%u row=0x%06x s=%u m=%08x,%08x,%08x,%08x -> clearing CE%u error & retrying\n",
                      gMetaMismatches, slot->meta[sect][2], expected_ftl_lba, ce, row, sect,
                      slot->meta[sect][0], slot->meta[sect][1], slot->meta[sect][2], slot->meta[sect][3], ce);
            }
            /* Non-destructive error clear & re-read */
            fmc_ppn_clear_err(ce);
            slot->ce = ce;
            slot->row = row;
            slot->valid_mask = 0;
            if (fmc_read_raw(gReadMode, ce, row, sect, slot->meta, slot->data) == 0) {
                slot->valid_mask = (gReadMode == 3u) ? (uint8_t)(1u << sect) : gGeom.full_sect_mask;
                slot->age = ++gPCacheTick;
                if (slot->meta[sect][2] == expected_ftl_lba) {
                    IOLog("N31Nand: CE%u resync recovered (lba=0x%x)\n", ce, expected_ftl_lba);
                }
            }
        }
    }

    *out_ptr = slot->data + sect * 4096u;
    return 0;
}

static int nand_read_vpn_4k(uint32_t vpn, uint32_t expected_ftl_lba, uint8_t *dst4k)
{
    const uint8_t *src = NULL;
    if (nand_read_vpn_4k_ptr(vpn, expected_ftl_lba, &src) != 0)
        return -1;
    memcpy(dst4k, src, 4096u);
    return 0;
}

/* Binary search image 4 KiB LBA -> (vpn, ftl_lba) */
static int lookup_extent(uint32_t img_lba4k, uint32_t *out_vpn, uint32_t *out_ftl_lba)
{
    uint32_t lo = 0, hi = gHdr.num_extents;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        const struct n31_nand_extent *ex = &gExtents[mid];
        if (img_lba4k < ex->img_lba4k) {
            hi = mid;
        } else if (img_lba4k >= ex->img_lba4k + ex->count4k) {
            lo = mid + 1u;
        } else {
            uint32_t ofs = img_lba4k - ex->img_lba4k;
            *out_vpn = (ex->vpn_start < gHdr.unmapped_vpn)
                     ? (ex->vpn_start + ofs) : gHdr.unmapped_vpn;
            *out_ftl_lba = ex->ftl_lba0 + ofs;
            return 0;
        }
    }
    return -1;
}

/* --- Persistent FTL Write State & PPN Write/Erase --- */

static uint32_t gRwMode = 1u;          /* boot-arg n31_nand_rw: 0=RO+COW, 1=RW (default), 2=self-test+RO */
static int      gRwEnabled = 0;        /* 1 when N31W pool active & live writes enabled */
static struct n31_nand_free_band gWPoolBands[N31_NAND_WPOOL_MAX_SB];
static uint32_t gWPoolCount = 0;
static uint32_t gMaxFtlLba = 0;
static uint64_t gCurWriteSeq = 0;
static uint32_t gCurBandIdx = 0;
static uint32_t gCurSlotOfs = 0;       /* next 4 KiB slot offset inside current band (mult of 4) */
static uint64_t gBandMinSeq = 0;
static struct n31_ftl_run_entry *gBandIndex = NULL;
static uint32_t gBandIndexCap = 0;
static uint32_t gBandIndexCount = 0;
static uint32_t gNandProgPages = 0;
static uint32_t gNandErasedBands = 0;
static uint32_t gNandClosedBands = 0;
static uint32_t gLastWriteTick = 0;

/* 2-level sparse LBA->VPN overlay (up to 4096 x 1024 x 4 KiB = 16 GiB, lazy 4 KiB chunks) */
#define NAND_OVL_DIR_SLOTS 4096u
#define NAND_OVL_LEAF_CNT  1024u
static uint32_t *gVpnDir[NAND_OVL_DIR_SLOTS];

/* Coalescing write stripe buffer (up to 32 x 4 KiB = 128 KiB, backed directly by gWrBufVirt) */
#define NAND_STRIPE_MAX_PAGES 16u
#define NAND_STRIPE_MAX_VBAS  32u
static uint32_t gStripeCount = 0;
static uint32_t gStripeImgLba[NAND_STRIPE_MAX_VBAS];
static uint32_t gStripeFtlLba[NAND_STRIPE_MAX_VBAS];

struct ppn_prog_desc {
    unsigned ce;
    uint32_t row;
    int      is_last_ce;
    uint8_t *data_virt;
    uint32_t data_phys;
    uint32_t meta[4][4];
};

static uint32_t ovl_get_vpn(uint32_t img_lba4k)
{
    uint32_t d = img_lba4k >> 10;
    if (d >= NAND_OVL_DIR_SLOTS || !gVpnDir[d])
        return 0xffffffffu;
    return gVpnDir[d][img_lba4k & (NAND_OVL_LEAF_CNT - 1u)];
}

static int ovl_set_vpn(uint32_t img_lba4k, uint32_t vpn)
{
    uint32_t d = img_lba4k >> 10;
    if (d >= NAND_OVL_DIR_SLOTS)
        return -1;
    if (!gVpnDir[d]) {
        uint32_t *leaf = (uint32_t *)IOMalloc(NAND_OVL_LEAF_CNT * sizeof(uint32_t));
        if (!leaf)
            return -1;
        memset(leaf, 0xff, NAND_OVL_LEAF_CNT * sizeof(uint32_t));
        gVpnDir[d] = leaf;
    }
    gVpnDir[d][img_lba4k & (NAND_OVL_LEAF_CNT - 1u)] = vpn;
    return 0;
}

static int stripe_find_lba(uint32_t img_lba4k)
{
    for (int i = (int)gStripeCount - 1; i >= 0; i--) {
        if (gStripeImgLba[i] == img_lba4k)
            return i;
    }
    return -1;
}

static void pcache_invalidate_page(unsigned ce, uint32_t row)
{
    if (!gPCache) return;
    for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
        if (gPCache[i].valid_mask && gPCache[i].ce == ce && gPCache[i].row == row)
            gPCache[i].valid_mask = 0;
    }
}

static void pcache_invalidate_band(uint32_t band)
{
    if (!gPCache) return;
    uint32_t blk_mask = (1u << gGeom.block_bits) - 1u;
    for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
        if (gPCache[i].valid_mask && (((gPCache[i].row >> gGeom.page_bits) & blk_mask) == band))
            gPCache[i].valid_mask = 0;
    }
}

static int fmc_ppn_wait_ctrl(unsigned ce, uint8_t req_mask, uint8_t *out_st)
{
    fmc_sel(ce, FMC_TM_STATUS);
    FMC(0x48) = 0x0ff00ffeu;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t t0 = USEC;
    for (unsigned tries = 0; ; tries++) {
        if (fmc_cmd(0x79u) != 0) {
            fmc_quiesce();
            return -1;
        }
        uint8_t st = 0;
        if (fmc_poll_ca(&st) != 0) {
            fmc_quiesce();
            return -1;
        }
        if (out_st) *out_st = st;
        if (st & PPN_CTRL_ERR_MASK) {
            fmc_ppn_clear_err(ce);
            return -2;
        }
        if ((st & req_mask) == req_mask)
            return 0;
        if ((uint32_t)(USEC - t0) >= FMC_PROG_WAIT_US || tries >= 50000u) {
            fmc_quiesce();
            return -3;
        }
        ndelay_us(10u);
    }
}

/* Multi-bank erase across all active banks of a free erase band. */
static int fmc_ppn_erase_band(uint32_t band, uint8_t good_bm)
{
    if (band < 4u || band >= gGeom.die_blocks || good_bm != gGeom.full_bm_tag ||
        !bm_is_all_good(gGoodBm, band)) {
        IOLog("N31Nand: refusing erase of invalid band=%u bm=0x%02x\n", band, good_bm);
        return -1;
    }

    /* Pre-erase guard: read page 0 across ALL active banks and abort if any holds reserved metadata (0x1f) */
    uint32_t die_shift = gGeom.page_bits + gGeom.block_bits;
    for (unsigned ci = 0; ci < gGeom.num_ces; ci++) {
        unsigned ce = gGeom.ce_map[ci];
        for (unsigned die = 0; die < gGeom.dies_per_ce; die++) {
            uint32_t chk_meta[4][4];
            bzero(chk_meta, sizeof(chk_meta));
            gPCache[0].valid_mask = 0;
            uint32_t row0 = (die << die_shift) | (band << gGeom.page_bits);
            if (fmc_read_dma(ce, row0, chk_meta, gPCache[0].data) == 0) {
                uint8_t pt = (uint8_t)(chk_meta[0][0] & 0xffu);
                if (pt == N31_META_TYPE_CXT) {
                    IOLog("N31Nand: abort erase — band=%u ce=%u die=%u holds reserved metadata (type=0x1f)\n",
                          band, ce, die);
                    return -1;
                }
            }
        }
    }

    int err = 0;
    /* Erase in batches of at most 4 dies per CE so controller erase queue depth is respected */
    for (unsigned die_base = 0; die_base < gGeom.dies_per_ce && err == 0; die_base += 4u) {
        unsigned batch = gGeom.dies_per_ce - die_base;
        if (batch > 4u) batch = 4u;

        for (unsigned ci = 0; ci < gGeom.num_ces; ci++) {
            unsigned ce = gGeom.ce_map[ci];
            uint8_t pre_st = 0;
            int wr = fmc_ppn_wait_ctrl(ce, PPN_CTRL_IDLE_MASK, &pre_st);
            if (wr != 0)
                IOLog("N31Nand: pre-erase dirty ce=%u rc=%d st=0x%02x (cleared)\n", ce, wr, pre_st);
            for (unsigned k = 0; k < batch; k++) {
                uint32_t row = ((die_base + k) << die_shift) | (band << gGeom.page_bits);
                fmc_sel(ce, FMC_TM_WRITE);
                FMC(0x48) = 0x0ff00ffeu;
                __asm__ volatile("dsb sy" ::: "memory");
                int r = fmc_cmd((k + 1u == batch) ? PPN_CMD_ERASE_LAST : PPN_CMD_ERASE);
                if (!r) r = fmc_addr_lo(gGeom.row_addr_bytes, row);
                if (!r) r = fmc_cmd(PPN_CMD_ERASE_EXEC);
                fmc_desel_wr();
                if (r != 0) {
                    fmc_quiesce();
                    return -1;
                }
            }
        }

        for (unsigned ci = 0; ci < gGeom.num_ces; ci++) {
            unsigned ce = gGeom.ce_map[ci];
            fmc_sel(ce, FMC_TM_STATUS);
            FMC(0x48) = 0x0ff00ffeu;
            __asm__ volatile("dsb sy" ::: "memory");
            int ce_err = 0;
            for (unsigned k = 0; k < batch; k++) {
                uint8_t st = 0;
                if (fmc_cmd(0x77u) != 0 || fmc_cmd(0x7du) != 0 || fmc_poll_ca(&st) != 0) {
                    ce_err = -1;
                    break;
                }
                if ((st & PPN_ST_ERASE_CHECK_MASK) != PPN_ST_READY) {
                    IOLog("N31Nand: erase status fail band=%u ce=%u die=%u st=0x%02x\n",
                          band, ce, die_base + k, st);
                    ce_err = -2;
                }
            }
            /* Finish status sequence and deselect CE */
            (void)fmc_cmd(0x77u);
            fmc_desel_wr();
            if (ce_err == -2)
                fmc_ppn_clear_err(ce);
            if (ce_err != 0)
                err = ce_err;
        }
    }
    fmc_desel();

    pcache_invalidate_band(band);
    if (err == 0)
        gNandErasedBands++;
    return err;
}

/* Step 1 of multi-page program: send row list (0xB0 .. 0xB8) on one CE */
static int fmc_ppn_prep_ce(unsigned ce, const uint32_t *rows, unsigned count)
{
    if (!gPrepVirt || !gPrepPhys || count == 0u || count > 64u)
        return -1;
    bzero(gPrepVirt, 1024u);
    for (unsigned i = 0; i < count; i++)
        gPrepVirt[i] = rows[i];
    n31_mbx_dcache_clean(gPrepVirt, 1024u);

    fmc_sel(ce, FMC_TM_WRITE);
    FMC(0x48) = 0x0ff00ffeu;
    __asm__ volatile("dsb sy" ::: "memory");

    int r = fmc_cmd(0xb0u);
    if (!r) {
        FMC(0x30) = (count * 4u) - 1u;
        r = fmc_addr_lo(3u, (count << 8) | 0x87u);
    }
    if (!r) {
        /* Load row list via DMA */
        FMC(0x48) = 0x00100000u;
        FMC(0x34) = gPrepPhys;
        FMC(0x00) = (FMC(0x00) & ~FMC_CTRL0_DMA_CLR) | FMC_CTRL0_DMA_START;
        FMC(0x38) = 7u;
        FMC(0x14) = 1u;
        FMC(0x04) = 0x260u;
        __asm__ volatile("dsb sy" ::: "memory");
        r = fmc_wt(0x00100000u);
    }
    if (!r) {
        /* Transfer row list to NAND */
        FMC(0x28) = 0u;
        FMC(0x14) = 0x100u;
        FMC(0x04) = 0x24u;
        __asm__ volatile("dsb sy" ::: "memory");
        r = fmc_wt(8u);
    }
    if (!r)
        r = fmc_cmd(0xb8u);
    fmc_desel_wr();
    return r;
}

/* Program a single prep+write batch (<= 4 pages per CE) across touched CEs */
static int fmc_ppn_program_batch(const struct ppn_prog_desc *pages, unsigned n_pages)
{
    if (!pages || n_pages == 0u || n_pages > 8u || !gPrepVirt)
        return -1;

    uint32_t rows_ce[2][4];
    unsigned cnt_ce[2] = { 0u, 0u };
    int last_idx[2] = { -1, -1 };
    for (unsigned i = 0; i < n_pages; i++) {
        unsigned ci = ce_to_slot(pages[i].ce);
        if (cnt_ce[ci] >= 4u)
            return -1;
        rows_ce[ci][cnt_ce[ci]++] = pages[i].row;
        last_idx[ci] = (int)i;
    }

    /* Step 1: Wait for each touched CE to become idle and issue row-list prep */
    for (unsigned ci = 0; ci < gGeom.num_ces && ci < 2u; ci++) {
        if (cnt_ce[ci] > 0u) {
            unsigned ce = gGeom.ce_map[ci];
            uint8_t pre_st = 0;
            int wr = fmc_ppn_wait_ctrl(ce, PPN_CTRL_IDLE_MASK, &pre_st);
            if (wr != 0) {
                IOLog("N31Nand: pre-prep dirty ce=%u rc=%d st=0x%02x (cleared)\n", ce, wr, pre_st);
            }
            if (fmc_ppn_prep_ce(ce, rows_ce[ci], cnt_ce[ci]) != 0) {
                for (unsigned k = 0; k < gGeom.num_ces && k < 2u; k++)
                    fmc_ppn_clear_err(gGeom.ce_map[k]);
                return -1;
            }
        }
    }

    unsigned sects = gGeom.sects_per_page;
    unsigned pbytes = gGeom.page_bytes;

    /* Step 2: Interleaved page program transfers (0x87 / 0x8A .. 0x17) */
    for (unsigned i = 0; i < n_pages; i++) {
        const struct ppn_prog_desc *p = &pages[i];
        int is_last = ((int)i == last_idx[ce_to_slot(p->ce)]);
        n31_mbx_dcache_clean(p->data_virt, pbytes);

        uint8_t st = 0;
        int r = fmc_ppn_wait_ctrl(p->ce, PPN_CTRL_READY_MASK, &st);
        if (r != 0) {
            IOLog("N31Nand: prog pre-status err=%d ce=%u row=0x%06x st=0x%02x -> clearing CEs\n",
                  r, p->ce, p->row, st);
            for (unsigned k = 0; k < gGeom.num_ces && k < 2u; k++)
                fmc_ppn_clear_err(gGeom.ce_map[k]);
            return r;
        }
        fmc_sel(p->ce, FMC_TM_WRITE);
        r = fmc_cmd(is_last ? 0x8au : 0x87u);
        if (!r) r = fmc_addr_lo(gGeom.row_addr_bytes, p->row);

        for (unsigned s = 0; !r && s < sects; s++) {
            /* Write 16-byte page metadata */
            FMC(0x60) = p->meta[s][0];
            FMC(0x64) = p->meta[s][1];
            FMC(0x68) = p->meta[s][2];
            FMC(0x6c) = p->meta[s][3];
            FMC(0x40) = 0x101u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = wait_eq32(&FMC(0x40), 1u, 0u, FMC_WAIT_US);
            if (r) break;

            FMC(0x30) = 15u;
            FMC(0x14) = 0x1000u;
            FMC(0x28) = 0u;
            FMC(0x04) = 0x34u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wt(8u);
            if (r) break;

            /* Write 4 KiB sector payload in 1 KiB DMA chunks */
            uint32_t pa = p->data_phys + s * 4096u;
            FMC(0x48) = FMC_STAT_XFER_BOTH;
            FMC(0x34) = pa;
            FMC(0x38) = 7u;
            FMC(0x00) = (FMC(0x00) & ~FMC_CTRL0_DMA_CLR) | FMC_CTRL0_DMA_START;
            FMC(0x14) = 1u;
            FMC(0x30) = 1023u;
            FMC(0x04) = 0x260u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wt(0x00100000u);
            if (r) break;

            for (unsigned k = 1u; k < 4u; k++) {
                FMC(0x14) = (k & 1u) ? 0x102u : 0x201u;
                FMC(0x34) = pa + k * 1024u;
                FMC(0x38) = 7u;
                FMC(0x00) = (FMC(0x00) & ~FMC_CTRL0_DMA_CLR) | FMC_CTRL0_DMA_SET;
                FMC(0x30) = 1023u;
                FMC(0x28) = 0u;
                FMC(0x04) = 0x2e4u;
                __asm__ volatile("dsb sy" ::: "memory");
                r = fmc_wait_all(FMC_STAT_XFER_BOTH);
                if (r) break;
            }
            if (r) break;

            /* Final 1 KiB chunk to NAND */
            FMC(0x14) = 0x200u;
            FMC(0x30) = 1023u;
            FMC(0x28) = 0u;
            FMC(0x04) = 0xa4u;
            __asm__ volatile("dsb sy" ::: "memory");
            r = fmc_wt(8u);
        }

        if (!r) r = fmc_cmd(0x17u);
        fmc_desel_wr();
        if (r != 0) {
            IOLog("N31Nand: prog xfer err=%d ce=%u row=0x%06x\n", r, p->ce, p->row);
            for (unsigned k = 0; k < gGeom.num_ces && k < 2u; k++)
                fmc_ppn_clear_err(gGeom.ce_map[k]);
            return -1;
        }
    }

    /* Step 3: Wait for controller idle on every CE touched */
    int err = 0;
    for (unsigned ci = 0; ci < gGeom.num_ces && ci < 2u; ci++) {
        if (cnt_ce[ci] > 0u) {
            unsigned ce = gGeom.ce_map[ci];
            uint8_t st = 0;
            int r = fmc_ppn_wait_ctrl(ce, PPN_CTRL_IDLE_MASK, &st);
            if (r != 0) {
                IOLog("N31Nand: prog post-status err=%d ce=%u st=0x%02x\n", r, ce, st);
                err = r;
            }
            fmc_desel_wr();
        }
    }
    if (err != 0) {
        for (unsigned k = 0; k < gGeom.num_ces && k < 2u; k++)
            fmc_ppn_clear_err(gGeom.ce_map[k]);
    }
    fmc_desel();

    for (unsigned i = 0; i < n_pages; i++)
        pcache_invalidate_page(pages[i].ce, pages[i].row);
    if (err == 0)
        gNandProgPages += n_pages;
    return err;
}

/* Multi-page interleaved program across touched CEs (auto-batched to <= 4 pages per CE) */
static int fmc_ppn_program_pages(const struct ppn_prog_desc *pages, unsigned n_pages)
{
    if (!pages || n_pages == 0u || n_pages > NAND_STRIPE_MAX_PAGES || !gPrepVirt)
        return -1;
    unsigned pos = 0u;
    while (pos < n_pages) {
        unsigned cnt_ce[2] = { 0u, 0u };
        unsigned end = pos;
        while (end < n_pages) {
            unsigned ci = ce_to_slot(pages[end].ce);
            if (cnt_ce[ci] >= 4u)
                break;
            cnt_ce[ci]++;
            end++;
        }
        if (end == pos)
            return -1;
        int r = fmc_ppn_program_batch(&pages[pos], end - pos);
        if (r != 0)
            return r;
        pos = end;
    }
    return 0;
}

static inline uint32_t nand_band_slots(void)
{
    return gGeom.vblk_pages * gGeom.sects_per_page;
}

static inline uint32_t nand_max_index_pages(void)
{
    uint32_t max_bytes = nand_band_slots() * (uint32_t)sizeof(struct n31_ftl_run_entry);
    uint32_t pages = ((max_bytes + gGeom.page_bytes - 1u) / gGeom.page_bytes) + 1u;
    uint32_t max_7bit_pages = 127u / gGeom.sects_per_page;
    if (pages > max_7bit_pages)
        pages = max_7bit_pages;
    if (pages < 1u)
        pages = 1u;
    return pages;
}

static inline uint32_t nand_idx_pages_for(uint32_t entries)
{
    uint32_t bytes = (entries + 1u) * (uint32_t)sizeof(struct n31_ftl_run_entry);
    uint32_t pages = (bytes + gGeom.page_bytes - 1u) / gGeom.page_bytes;
    if (pages < 1u) pages = 1u;
    return pages;
}

static inline uint32_t nand_idx_slots_for(uint32_t entries)
{
    return nand_idx_pages_for(entries) * gGeom.sects_per_page;
}

static void nand_idx_record(uint32_t ftl_lba, uint64_t seq)
{
    if (!gBandIndex) return;
    if (gBandIndexCount > 0u) {
        struct n31_ftl_run_entry *prev = &gBandIndex[gBandIndexCount - 1u];
        if ((prev->lba == N31_LBA_PAD_SENTINEL && ftl_lba == N31_LBA_PAD_SENTINEL) ||
            (prev->lba != N31_LBA_PAD_SENTINEL && ftl_lba != N31_LBA_PAD_SENTINEL && prev->lba + prev->count == ftl_lba)) {
            prev->count++;
            return;
        }
    }
    if (gBandIndexCount + 1u < gBandIndexCap) {
        struct n31_ftl_run_entry *e = &gBandIndex[gBandIndexCount++];
        e->seq_off = (uint32_t)(seq - gBandMinSeq);
        e->seq_hi  = (uint32_t)(seq >> 16);
        e->lba     = ftl_lba;
        e->count   = 1u;
    }
}

static void fill_meta_data(uint32_t out[4], uint32_t ftl_lba, uint64_t seq)
{
    /* Data page metadata: tag, sequence low/high, logical block index */
    out[0] = N31_META_TYPE_DATA | (((uint32_t)(seq & 0xffffu)) << 16);
    out[1] = (uint32_t)(seq >> 16);
    out[2] = ftl_lba;
    out[3] = (uint32_t)(seq >> 16);
}

static void fill_meta_index(uint32_t out[4], uint32_t idx_slots, uint64_t min_seq, uint32_t max_delta)
{
    /* Closing index page metadata */
    uint8_t flags = (uint8_t)((idx_slots & 0x7fu) << 1);
    out[0] = N31_META_TYPE_INDEX | ((uint32_t)flags << 8) | (((uint32_t)(min_seq & 0xffffu)) << 16);
    out[1] = (uint32_t)(min_seq >> 16);
    out[2] = max_delta;
    out[3] = 0xffffffffu;
}

static int nand_wr_ensure_band(void)
{
    while (gCurBandIdx < gWPoolCount) {
        struct n31_nand_free_band *fb = &gWPoolBands[gCurBandIdx];
        if (gCurSlotOfs == 0u) {
            /* Always erase every free band before first write (never trust stale
             * pre-erased markers across uncheckpointed resets). */
            if (fmc_ppn_erase_band(fb->band, fb->good_bm) != 0) {
                IOLog("N31Nand: erase failed band=%u, advancing pool\n", fb->band);
                gCurBandIdx++;
                continue;
            }
            fb->needs_erase = 0;
            gBandMinSeq     = gCurWriteSeq;
            gBandIndexCount = 0;
        }
        return 0;
    }
    return -1;
}

/* Close current erase band by padding remaining slots and writing the closing index pages. */
static int nand_wr_close_band(void)
{
    if (gCurBandIdx >= gWPoolCount || gCurSlotOfs == 0u)
        return 0;
    uint32_t band = gWPoolBands[gCurBandIdx].band;
    uint32_t slots_total = nand_band_slots();
    uint32_t sects = gGeom.sects_per_page;
    uint32_t pbytes = gGeom.page_bytes;
    uint32_t svbas = gGeom.stripe_vbas;

    uint32_t idx_pages = nand_idx_pages_for(gBandIndexCount + 1u);
    uint32_t max_idx_pages = nand_max_index_pages();
    if (idx_pages > max_idx_pages)
        idx_pages = max_idx_pages;
    uint32_t idx_slots = idx_pages * sects;
    if (gCurSlotOfs + idx_slots > slots_total) {
        gCurBandIdx++;
        gCurSlotOfs = 0;
        gBandIndexCount = 0;
        return 0;
    }

    uint32_t data_end = slots_total - idx_slots;
    uint32_t pad_slots = data_end - gCurSlotOfs;
    uint32_t band_vpn_base = band * slots_total;

    /* Finalize run table in RAM before programming the closing stripes */
    for (uint32_t v = 0; v < pad_slots; v++)
        nand_idx_record(N31_LBA_PAD_SENTINEL, gCurWriteSeq + v);
    if (gBandIndex && gBandIndexCount < gBandIndexCap)
        bzero(&gBandIndex[gBandIndexCount], sizeof(*gBandIndex));

    uint32_t idx_bytes = (gBandIndexCount + 1u) * (uint32_t)sizeof(struct n31_ftl_run_entry);
    if (idx_bytes > idx_pages * pbytes) {
        uint32_t max_entries = (idx_pages * pbytes) / (uint32_t)sizeof(struct n31_ftl_run_entry);
        if (max_entries > 0u && gBandIndex) {
            gBandIndexCount = max_entries - 1u;
            bzero(&gBandIndex[gBandIndexCount], sizeof(*gBandIndex));
            idx_bytes = max_entries * (uint32_t)sizeof(struct n31_ftl_run_entry);
        }
    }

    uint64_t pad_seq_base = gCurWriteSeq;
    uint32_t max_delta = (uint32_t)((pad_seq_base + pad_slots + 1ULL) - gBandMinSeq);

    /* Program remaining pad and closing index stripes */
    uint32_t slot = gCurSlotOfs;
    while (slot < slots_total) {
        uint32_t n_slots = slots_total - slot;
        if (n_slots > svbas) n_slots = svbas;
        uint32_t n_pages = n_slots / sects;
        bzero(gWrBufVirt, n_pages * pbytes);

        struct ppn_prog_desc desc[NAND_STRIPE_MAX_PAGES];
        int last_idx[2] = { -1, -1 };
        for (uint32_t p = 0; p < n_pages; p++) {
            uint32_t page_slot = slot + p * sects;
            unsigned ce = 0, sect = 0;
            uint32_t row = 0;
            if (vpn_to_phys(band_vpn_base + page_slot, &ce, &row, &sect) != 0)
                return -1;
            desc[p].ce = ce;
            desc[p].row = row;
            desc[p].is_last_ce = 0;
            desc[p].data_virt = gWrBufVirt + p * pbytes;
            desc[p].data_phys = gWrBufPhys + p * pbytes;
            if (page_slot < data_end) {
                uint64_t base_seq = pad_seq_base + (uint64_t)(page_slot - gCurSlotOfs);
                for (unsigned s = 0; s < sects; s++)
                    fill_meta_data(desc[p].meta[s], N31_LBA_PAD_SENTINEL, base_seq + s);
            } else {
                uint32_t idx_p = (page_slot - data_end) / sects;
                uint32_t src_off = idx_p * pbytes;
                if (gBandIndex && src_off < idx_bytes) {
                    uint32_t take = idx_bytes - src_off;
                    if (take > pbytes) take = pbytes;
                    memcpy(gWrBufVirt + p * pbytes, ((const uint8_t *)gBandIndex) + src_off, take);
                }
                for (unsigned s = 0; s < sects; s++)
                    fill_meta_index(desc[p].meta[s], idx_slots, gBandMinSeq, max_delta);
            }
            last_idx[ce_to_slot(ce)] = (int)p;
        }
        if (last_idx[0] >= 0) desc[last_idx[0]].is_last_ce = 1;
        if (last_idx[1] >= 0) desc[last_idx[1]].is_last_ce = 1;
        if (fmc_ppn_program_pages(desc, n_pages) != 0) {
            gCurWriteSeq = pad_seq_base + pad_slots + idx_slots + 16ULL;
            return -1;
        }
        slot += n_slots;
    }

    gCurWriteSeq = pad_seq_base + pad_slots + idx_slots + 1ULL;
    gNandClosedBands++;
    IOLog("N31Nand: closed band %u index (%u runs, %u pages / %u slots, seq=0x%llx)\n",
          band, gBandIndexCount, idx_pages, idx_slots, (unsigned long long)gCurWriteSeq);
    gCurBandIdx++;
    gCurSlotOfs = 0;
    gBandIndexCount = 0;
    return 0;
}

/* Flush gStripeCount (1..stripe_vbas) buffered 4 KiB blocks in gWrBufVirt to NAND.
 * Pads to a full multi-bank stripe so multi-die program writes stay aligned across all banks. */
static int nand_wr_flush_stripe(void)
{
    if (!gRwEnabled || gStripeCount == 0u)
        return 0;

    uint32_t sects   = gGeom.sects_per_page;
    uint32_t pbytes  = gGeom.page_bytes;
    uint32_t n_slots = gGeom.stripe_vbas;
    uint32_t n_pages = gGeom.stripe_pages;
    uint32_t sbytes  = n_slots * 4096u;

    /* Pad tail of partial stripe with sentinel */
    for (uint32_t v = gStripeCount; v < n_slots; v++) {
        bzero(gWrBufVirt + v * 4096u, 4096u);
        gStripeImgLba[v] = 0xffffffffu;
        gStripeFtlLba[v] = N31_LBA_PAD_SENTINEL;
    }

    /* Ensure active band has enough room for this stripe plus its closing index
     * (and never exceed gBandIndexCap, firmware index page cap, or 7-bit idx_slots limit). */
    uint32_t slots_total = nand_band_slots();
    uint32_t max_idx_slots = nand_max_index_pages() * sects;
    if (max_idx_slots > 127u) max_idx_slots = 127u;
    uint32_t need_idx = nand_idx_slots_for(gBandIndexCount + n_slots + 2u);
    if (gCurSlotOfs > 0u &&
        (gCurSlotOfs + n_slots + need_idx > slots_total ||
         gBandIndexCount + n_slots + 2u >= gBandIndexCap ||
         need_idx > max_idx_slots)) {
        uint8_t *saved = (uint8_t *)IOMalloc(sbytes);
        if (!saved)
            return -1;
        memcpy(saved, gWrBufVirt, sbytes);
        if (nand_wr_close_band() != 0) {
            IOLog("N31Nand: band close failed, advancing pool\n");
            gCurBandIdx++;
            gCurSlotOfs = 0;
            gBandIndexCount = 0;
        }
        memcpy(gWrBufVirt, saved, sbytes);
        IOFree(saved, sbytes);
    }

    /* Program into active band (advancing to next free band on error) */
    for (unsigned attempt = 0; attempt < 2u; attempt++) {
        if (nand_wr_ensure_band() != 0) {
            IOLog("N31Nand: free band pool exhausted (%u/%u used); refusing write\n",
                  gCurBandIdx, gWPoolCount);
            return -1;
        }
        uint32_t band = gWPoolBands[gCurBandIdx].band;
        uint32_t band_vpn_base = band * slots_total;
        struct ppn_prog_desc desc[NAND_STRIPE_MAX_PAGES];
        int last_idx[2] = { -1, -1 };
        for (uint32_t p = 0; p < n_pages; p++) {
            unsigned ce = 0, sect = 0;
            uint32_t row = 0;
            if (vpn_to_phys(band_vpn_base + gCurSlotOfs + p * sects, &ce, &row, &sect) != 0)
                return -1;
            desc[p].ce = ce;
            desc[p].row = row;
            desc[p].is_last_ce = 0;
            desc[p].data_virt = gWrBufVirt + p * pbytes;
            desc[p].data_phys = gWrBufPhys + p * pbytes;
            for (unsigned s = 0; s < sects; s++) {
                uint32_t v = p * sects + s;
                fill_meta_data(desc[p].meta[s], gStripeFtlLba[v], gCurWriteSeq + v);
            }
            last_idx[ce_to_slot(ce)] = (int)p;
        }
        if (last_idx[0] >= 0) desc[last_idx[0]].is_last_ce = 1;
        if (last_idx[1] >= 0) desc[last_idx[1]].is_last_ce = 1;

        if (fmc_ppn_program_pages(desc, n_pages) == 0) {
            for (uint32_t v = 0; v < n_slots; v++) {
                uint32_t new_vpn = band_vpn_base + gCurSlotOfs + v;
                if (gStripeFtlLba[v] != N31_LBA_PAD_SENTINEL && gStripeImgLba[v] != 0xffffffffu) {
                    (void)ovl_set_vpn(gStripeImgLba[v], new_vpn);
                }
                nand_idx_record(gStripeFtlLba[v], gCurWriteSeq + v);
            }
            gCurSlotOfs += n_slots;
            gCurWriteSeq += n_slots;
            gStripeCount = 0;
            /* Proactively close band while gWrBufVirt is empty if <1 full stripe + index remains */
            uint32_t next_idx = nand_idx_slots_for(gBandIndexCount + n_slots + 2u);
            if (gCurSlotOfs + n_slots + next_idx > slots_total ||
                gBandIndexCount + n_slots + 2u >= gBandIndexCap ||
                next_idx > max_idx_slots) {
                if (nand_wr_close_band() != 0) {
                    IOLog("N31Nand: proactive band close failed, advancing pool\n");
                    gCurBandIdx++;
                    gCurSlotOfs = 0;
                    gBandIndexCount = 0;
                }
            }
            return 0;
        }
        IOLog("N31Nand: program failed on band=%u slot=%u, advancing pool and retrying\n",
              band, gCurSlotOfs);
        /* Advance sequence past partially programmed stripe so no two bands share a seq! */
        gCurWriteSeq += n_slots + 16ULL;
        gCurBandIdx++;
        gCurSlotOfs = 0;
        gBandIndexCount = 0;
    }
    return -1;
}

/* Non-destructive hardware write + readback + erase self-test (n31_nand_rw=2) */
static void nand_wr_selftest(void)
{
    if (gWPoolCount == 0u || !gWrBufVirt || !gPrepVirt) {
        IOLog("N31Nand: RW self-test skipped (pool=%u dma=%d)\n", gWPoolCount, gWrBufVirt != NULL);
        return;
    }
    struct n31_nand_free_band fb = gWPoolBands[0];
    uint32_t band = fb.band;
    uint32_t sects  = gGeom.sects_per_page;
    uint32_t pbytes = gGeom.page_bytes;
    uint32_t pwords = pbytes / 4u;
    uint32_t spages = gGeom.stripe_pages;
    IOLog("N31Nand: RW self-test starting on free band %u (needs_erase=%u bm=0x%02x)...\n",
          band, fb.needs_erase, fb.good_bm);

    uint32_t te0 = USEC;
    {
        int erc = fmc_ppn_erase_band(band, fb.good_bm);
        if (erc != 0) {
            IOLog("N31Nand: RW self-test fail pre-erase band=%u rc=%d\n", band, erc);
            return;
        }
    }
    uint32_t dt_erase = USEC - te0;

    /* Fill one full multi-bank stripe with sentinel test pattern */
    uint32_t band_vpn_base = band * nand_band_slots();
    struct ppn_prog_desc desc[NAND_STRIPE_MAX_PAGES];
    int last_idx[2] = { -1, -1 };
    for (uint32_t p = 0; p < spages; p++) {
        uint32_t *wbuf = (uint32_t *)(gWrBufVirt + p * pbytes);
        for (uint32_t w = 0; w < pwords; w++)
            wbuf[w] = 0xa55a0000u ^ (p << 20) ^ (w * 0x01010101u);
        unsigned ce = 0, sect = 0;
        uint32_t row = 0;
        if (vpn_to_phys(band_vpn_base + p * sects, &ce, &row, &sect) != 0)
            return;
        desc[p].ce = ce;
        desc[p].row = row;
        desc[p].is_last_ce = 0;
        desc[p].data_virt = gWrBufVirt + p * pbytes;
        desc[p].data_phys = gWrBufPhys + p * pbytes;
        for (unsigned s = 0; s < sects; s++)
            fill_meta_data(desc[p].meta[s], N31_LBA_PAD_SENTINEL, gCurWriteSeq + p * sects + s);
        last_idx[ce_to_slot(ce)] = (int)p;
    }
    if (last_idx[0] >= 0) desc[last_idx[0]].is_last_ce = 1;
    if (last_idx[1] >= 0) desc[last_idx[1]].is_last_ce = 1;

    uint32_t tp0 = USEC;
    int prc = fmc_ppn_program_pages(desc, spages);
    uint32_t dt_prog = USEC - tp0;
    if (prc != 0) {
        IOLog("N31Nand: RW self-test fail program band=%u rc=%d dt=%uus\n", band, prc, dt_prog);
        return;
    }

    /* Read back all pages via hardware FMC DMA and verify data and metadata words */
    uint32_t ok_words = 0, ok_meta = 0, bad_words = 0, bad_meta = 0;
    uint32_t rmeta[4][4];
    for (uint32_t p = 0; p < spages; p++) {
        bzero(rmeta, sizeof(rmeta));
        bzero(gPCache[0].data, pbytes);
        gPCache[0].valid_mask = 0;
        int rrc = fmc_read_dma(desc[p].ce, desc[p].row, rmeta, gPCache[0].data);
        if (rrc != 0) {
            IOLog("N31Nand: RW self-test readback fail p=%u ce=%u row=0x%06x rc=%d st=0x%02x\n",
                  p, desc[p].ce, desc[p].row, rrc, gLastSt);
            bad_words += pwords;
            bad_meta += sects * 4u;
            continue;
        }
        const uint32_t *exp = (const uint32_t *)(gWrBufVirt + p * pbytes);
        const uint32_t *got = (const uint32_t *)gPCache[0].data;
        for (uint32_t w = 0; w < pwords; w++) {
            if (got[w] == exp[w]) ok_words++;
            else {
                if (bad_words < 4u)
                    IOLog("N31Nand: RW mismatch p=%u w=%u got=0x%08x exp=0x%08x\n", p, w, got[w], exp[w]);
                bad_words++;
            }
        }
        for (unsigned s = 0; s < sects; s++) {
            for (unsigned m = 0; m < 4u; m++) {
                if (rmeta[s][m] == desc[p].meta[s][m]) ok_meta++;
                else {
                    if (bad_meta < 4u)
                        IOLog("N31Nand: RW meta mismatch p=%u s=%u m=%u got=0x%08x exp=0x%08x\n",
                              p, s, m, rmeta[s][m], desc[p].meta[s][m]);
                    bad_meta++;
                }
            }
        }
    }

    /* Re-erase test band clean */
    uint32_t te1 = USEC;
    int erc2 = fmc_ppn_erase_band(band, fb.good_bm);
    uint32_t dt_erase2 = USEC - te1;

    uint32_t skib = (spages * pbytes) / 1024u;
    uint32_t kbps = dt_prog ? (skib * 1000000u / dt_prog) : 0u;
    IOLog("N31Nand: RW self-test %s band=%u prog%uK=%uus (%u.%u MiB/s) verify=%u/%u words %u/%u meta erase=%u/%uus re-erase=%d\n",
          (bad_words == 0u && bad_meta == 0u && erc2 == 0) ? "PASSED" : "FAILED",
          band, skib, dt_prog, kbps / 1024u, ((kbps % 1024u) * 10u) / 1024u,
          ok_words, spages * pwords, ok_meta, spages * sects * 4u, dt_erase, dt_erase2, erc2);
}

int n31_nand_is_rw(void)
{
    return gRwEnabled;
}

int n31_nand_blk_flush(void)
{
    if (!gNandReady || !gRwEnabled || gStripeCount == 0u)
        return 0;
    return nand_wr_flush_stripe();
}

int n31_nand_blk_close_active(void)
{
    if (!gNandReady || !gRwEnabled)
        return 0;
    int rc = 0;
    if (gStripeCount > 0u)
        rc = nand_wr_flush_stripe();
    if (rc == 0 && gCurSlotOfs > 0u)
        rc = nand_wr_close_band();
    return rc;
}

int n31_nand_blk_flush_if_idle(uint32_t idle_ticks)
{
    if (!gNandReady || !gRwEnabled || gStripeCount == 0u)
        return 0;
    if ((uint32_t)(gN31TickCount - gLastWriteTick) < idle_ticks)
        return 0;
    return nand_wr_flush_stripe();
}

/* --- Volatile RAM COW overlay (fallback when RO or free-SB pool absent/full) --- */

static uint8_t *cow_find(uint32_t lba4k)
{
    struct nand_cow_slot *s = gCowBuckets[lba4k & (NAND_COW_BUCKETS - 1u)];
    while (s) {
        if (s->lba4k == lba4k)
            return s->data;
        s = s->next;
    }
    return NULL;
}

static uint8_t *cow_get_or_alloc(uint32_t lba4k, int *out_created)
{
    uint8_t *existing = cow_find(lba4k);
    if (existing) {
        if (out_created) *out_created = 0;
        return existing;
    }
    if (gCowCount >= NAND_COW_MAX_SLOTS)
        return NULL;
    struct nand_cow_slot *s = (struct nand_cow_slot *)IOMalloc(sizeof(*s));
    if (!s)
        return NULL;
    s->data = (uint8_t *)IOMalloc(4096u);
    if (!s->data) {
        IOFree(s, sizeof(*s));
        return NULL;
    }
    s->lba4k = lba4k;
    uint32_t bkt = lba4k & (NAND_COW_BUCKETS - 1u);
    s->next = gCowBuckets[bkt];
    gCowBuckets[bkt] = s;
    gCowCount++;
    if (out_created) *out_created = 1;
    return s->data;
}

static int read_img_4k_ptr(uint32_t img_lba4k, const uint8_t **out_ptr)
{
    /* 1. Latest unflushed stripe buffer hit */
    if (gRwEnabled && gStripeCount > 0u) {
        int si = stripe_find_lba(img_lba4k);
        if (si >= 0) {
            *out_ptr = gWrBufVirt + (uint32_t)si * 4096u;
            return 0;
        }
    }
    /* 2. Fallback RAM COW hit */
    uint8_t *cow = cow_find(img_lba4k);
    if (cow) {
        *out_ptr = cow;
        return 0;
    }
    /* 3. Resolve FTL LBA + initial VPN, overriding with persistent VPN overlay if written */
    uint32_t vpn = gHdr.unmapped_vpn, ftl_lba = 0xffffffffu;
    if (lookup_extent(img_lba4k, &vpn, &ftl_lba) != 0) {
        *out_ptr = gZero4k;
        return 0;
    }
    uint32_t ovl = ovl_get_vpn(img_lba4k);
    if (ovl != 0xffffffffu)
        vpn = ovl;
    return nand_read_vpn_4k_ptr(vpn, ftl_lba, out_ptr);
}

static int read_img_4k(uint32_t img_lba4k, uint8_t *dst4k)
{
    const uint8_t *src = NULL;
    if (read_img_4k_ptr(img_lba4k, &src) != 0)
        return -1;
    memcpy(dst4k, src, 4096u);
    return 0;
}

/* --- Public Block Storage Interface (called by N31BlockDev.cpp) --- */
int n31_nand_blk_read(uint64_t lba512, uint32_t count512, void *buf);
static int gNandPipeOk = 0;

int n31_nand_blk_init(uint64_t *out_sectors)
{
    if (gNandReady) {
        if (out_sectors) *out_sectors = gHdr.total_sectors512;
        return 0;
    }

    /* 1. Map reserved manifest DRAM window 0x0be80000 (512 KiB) */
    vm_offset_t mva = ml_io_map(N31_NAND_MANIFEST_PHYS, N31_NAND_MANIFEST_SIZE);
    if (!mva)
        return -1;

    const volatile struct n31_nand_manifest_hdr *vhdr =
        (const volatile struct n31_nand_manifest_hdr *)mva;
    if (vhdr->magic != N31_NAND_MANIFEST_MAGIC ||
        (vhdr->version != N31_NAND_MANIFEST_VER && vhdr->version != N31_NAND_MANIFEST_VER2))
        return -1;
    if (vhdr->num_extents == 0u || vhdr->num_extents > 32000u || vhdr->total_sectors512 == 0u) {
        IOLog("N31Nand: bad manifest counts extents=%u secs=%u\n",
              vhdr->num_extents, vhdr->total_sectors512);
        return -1;
    }

    bzero(&gHdr, sizeof(gHdr));
    bzero(&gGeom, sizeof(gGeom));
    uint32_t bm_off = 0, bm_len = 0, ext_off = 0;

    if (vhdr->version == N31_NAND_MANIFEST_VER) {
        memcpy(&gHdr, (const void *)mva, sizeof(gHdr));
        bm_off  = (uint32_t)offsetof(struct n31_nand_manifest_hdr, good_bank_bm);
        bm_len  = (uint32_t)sizeof(gHdr.good_bank_bm);
        ext_off = (uint32_t)sizeof(gHdr);

        gGeom.vblk_pages      = gHdr.vblk_pages;
        gGeom.sects_per_page  = 4u;
        gGeom.page_bytes      = 16384u;
        gGeom.die_blocks      = gHdr.die_blocks;
        gGeom.pages_per_block = 256u;
        gGeom.num_ces         = 2u;
        gGeom.dies_per_ce     = 2u;
        gGeom.num_banks       = 4u;
        gGeom.bm_stride       = 1u;
        gGeom.bm_bytes        = gHdr.die_blocks;
        gGeom.page_bits       = 8u;
        gGeom.block_bits      = 11u;
        gGeom.die_bits        = 1u;
        gGeom.row_addr_bytes  = 4u;
        gGeom.full_addr_bytes = 8u;
        gGeom.proto_ver       = (1u << 16) | (5u << 8);
        gGeom.ce_map[0]       = 0u;
        gGeom.ce_map[1]       = 1u;
        gGeom.ce_map[2]       = 2u;
        gGeom.ce_map[3]       = 3u;
        if (gGeom.die_blocks == 0u || gGeom.die_blocks > 1088u || gGeom.vblk_pages == 0u) {
            IOLog("N31Nand: invalid v1 geometry blks=%u vpg=%u\n", gGeom.die_blocks, gGeom.vblk_pages);
            return -1;
        }
    } else {
        struct n31_nand_manifest_v2_hdr v2;
        memcpy(&v2, (const void *)mva, sizeof(v2));
        memcpy(&gHdr, &v2, 48u);
        bm_off  = (uint32_t)sizeof(v2);
        bm_len  = v2.bitmap_bytes;
        ext_off = bm_off + bm_len;

        gGeom.vblk_pages      = v2.vblk_pages;
        gGeom.sects_per_page  = v2.sects_per_page;
        gGeom.page_bytes      = v2.sects_per_page * 4096u;
        gGeom.die_blocks      = v2.die_blocks;
        gGeom.pages_per_block = v2.pages_per_block;
        gGeom.num_ces         = v2.num_ces;
        gGeom.dies_per_ce     = v2.dies_per_ce;
        gGeom.num_banks       = v2.num_banks;
        gGeom.bm_stride       = v2.bm_stride;
        gGeom.bm_bytes        = v2.die_blocks * v2.bm_stride;
        gGeom.page_bits       = v2.page_bits;
        gGeom.block_bits      = v2.block_bits;
        gGeom.die_bits        = v2.die_bits;
        gGeom.row_addr_bytes  = v2.row_addr_bytes;
        gGeom.full_addr_bytes = v2.full_addr_bytes;
        gGeom.proto_ver       = v2.proto_ver;
        for (unsigned i = 0; i < 4u; i++)
            gGeom.ce_map[i]   = v2.ce_map[i];

        int ce_bad = 0;
        for (unsigned i = 0; i < gGeom.num_ces && i < 4u; i++) {
            if (gGeom.ce_map[i] >= 8u)
                ce_bad = 1;
        }
        if (ce_bad ||
            gGeom.num_ces == 0u || gGeom.num_ces > 2u ||
            gGeom.dies_per_ce == 0u || gGeom.num_banks == 0u || gGeom.num_banks > 128u ||
            gGeom.num_banks != gGeom.num_ces * gGeom.dies_per_ce ||
            gGeom.bm_stride != (gGeom.num_banks + 7u) / 8u ||
            gGeom.die_blocks == 0u || gGeom.die_blocks > N31_MAX_DIE_BLOCKS ||
            (bm_len & 3u) != 0u || bm_len < gGeom.bm_bytes || bm_len > 131072u ||
            gGeom.pages_per_block < 16u || gGeom.pages_per_block > 1024u ||
            gGeom.page_bits < 4u || gGeom.page_bits > 10u ||
            (1u << gGeom.page_bits) != gGeom.pages_per_block ||
            gGeom.block_bits < 8u || gGeom.block_bits > 15u ||
            gGeom.die_blocks > (1u << gGeom.block_bits) ||
            gGeom.die_bits > 7u || (1u << gGeom.die_bits) < gGeom.dies_per_ce ||
            (gGeom.page_bits + gGeom.block_bits + gGeom.die_bits) > 30u ||
            (gGeom.sects_per_page != 1u && gGeom.sects_per_page != 2u && gGeom.sects_per_page != 4u) ||
            (gGeom.row_addr_bytes != 3u && gGeom.row_addr_bytes != 4u) ||
            (gGeom.full_addr_bytes != 7u && gGeom.full_addr_bytes != 8u) ||
            gGeom.full_addr_bytes < gGeom.row_addr_bytes + 3u ||
            gGeom.vblk_pages != gGeom.num_banks * gGeom.pages_per_block) {
            IOLog("N31Nand: invalid v2 geometry blks=%u bnks=%u ces=%u spp=%u bits=%u/%u/%u addr=%u/%u\n",
                  gGeom.die_blocks, gGeom.num_banks, gGeom.num_ces, gGeom.sects_per_page,
                  gGeom.page_bits, gGeom.block_bits, gGeom.die_bits,
                  gGeom.row_addr_bytes, gGeom.full_addr_bytes);
            return -1;
        }
    }

    gGeom.full_sect_mask = (uint8_t)((1u << gGeom.sects_per_page) - 1u);
    gGeom.full_bm_tag    = (gGeom.num_banks < 8u) ? (uint8_t)((1u << gGeom.num_banks) - 1u) : 0xffu;
    gGeom.stripe_pages   = gGeom.num_banks;
    gGeom.stripe_vbas    = gGeom.stripe_pages * gGeom.sects_per_page;

    uint32_t ext_bytes = gHdr.num_extents * (uint32_t)sizeof(struct n31_nand_extent);
    if (ext_off + ext_bytes > N31_NAND_MANIFEST_SIZE) {
        IOLog("N31Nand: manifest overflow (%u bytes)\n", (unsigned)(ext_off + ext_bytes));
        return -1;
    }

    /* Verify CRC32 over good_bank_bm[bm_len] + extents[] */
    uint32_t crc_len = bm_len + ext_bytes;
    const uint8_t *crc_src = (const uint8_t *)(mva + bm_off);
    uint32_t got_crc = crc32_ieee(crc_src, crc_len);
    if (got_crc != gHdr.crc32) {
        IOLog("N31Nand: manifest CRC mismatch got=0x%08x exp=0x%08x\n", got_crc, gHdr.crc32);
        return -1;
    }

    gGoodBm  = (uint8_t *)IOMalloc(bm_len);
    gExtents = (struct n31_nand_extent *)IOMalloc(ext_bytes);
    gPCache  = (struct nand_pcache_entry *)IOMalloc(NAND_PCACHE_SLOTS * sizeof(*gPCache));
    if (!gGoodBm || !gExtents || !gPCache) {
        IOLog("N31Nand: IOMalloc failed\n");
        return -1;
    }
    memcpy(gGoodBm,  (const void *)(mva + bm_off), bm_len);
    memcpy(gExtents, (const void *)(mva + ext_off), ext_bytes);
    bzero(gPCache, NAND_PCACHE_SLOTS * sizeof(*gPCache));
    bzero(gCowBuckets, sizeof(gCowBuckets));
    bzero(gVpnDir, sizeof(gVpnDir));

    /* Parse optional trailing N31W free erase band pool */
    gWPoolCount = 0;
    gRwEnabled = 0;
    uint32_t rw_arg = 0u;
    if (PE_parse_boot_argn("n31_nand_rw", &rw_arg, sizeof(rw_arg)))
        gRwMode = rw_arg;
    uint32_t wp_off = ext_off + ext_bytes;
    if ((gHdr.flags & 2u) && (wp_off + sizeof(struct n31_nand_wpool_hdr) <= N31_NAND_MANIFEST_SIZE)) {
        const uint8_t *wp_base = (const uint8_t *)(mva + wp_off);
        struct n31_nand_wpool_hdr wh;
        memcpy(&wh, wp_base, sizeof(wh));
        if (wh.magic == N31_NAND_WPOOL_MAGIC && wh.version == N31_NAND_WPOOL_VER &&
            wh.num_free_bands > 0u && wh.num_free_bands <= N31_NAND_WPOOL_MAX_SB) {
            uint32_t ent_bytes = wh.num_free_bands * (uint32_t)sizeof(struct n31_nand_free_band);
            if (wp_off + sizeof(wh) + ent_bytes <= N31_NAND_MANIFEST_SIZE) {
                /* Verify CRC32 over [start_seq_lo .. num_free_bands] + entries[] */
                uint8_t *tmp_crc = (uint8_t *)IOMalloc(16u + ent_bytes);
                if (tmp_crc) {
                    memcpy(tmp_crc, wp_base + 8u, 16u);
                    memcpy(tmp_crc + 16u, wp_base + sizeof(wh), ent_bytes);
                    uint32_t wc = crc32_ieee(tmp_crc, 16u + ent_bytes);
                    IOFree(tmp_crc, 16u + ent_bytes);
                    if (wc == wh.crc32) {
                        const struct n31_nand_free_band *ents =
                            (const struct n31_nand_free_band *)(wp_base + sizeof(wh));
                        uint32_t valid = 0;
                        for (uint32_t i = 0; i < wh.num_free_bands; i++) {
                            if (ents[i].band >= 4u && ents[i].band < gGeom.die_blocks &&
                                ents[i].good_bm == gGeom.full_bm_tag && bm_is_all_good(gGoodBm, ents[i].band)) {
                                gWPoolBands[valid++] = ents[i];
                            }
                        }
                        gWPoolCount  = valid;
                        gMaxFtlLba   = wh.max_lba;
                        gCurWriteSeq = ((uint64_t)wh.start_seq_hi << 32) | wh.start_seq_lo;
                        uint32_t pool_mb = (uint32_t)(((uint64_t)gWPoolCount * nand_band_slots() * 4ULL) / 1024ULL);
                        IOLog("N31Nand: valid N31W pool: free_bands=%u (%u MiB) seq=0x%llx max_lba=0x%x rw_mode=%u\n",
                              gWPoolCount, pool_mb, (unsigned long long)gCurWriteSeq,
                              gMaxFtlLba, gRwMode);
                    } else {
                        IOLog("N31Nand: N31W CRC mismatch got=0x%08x exp=0x%08x (forcing RO)\n", wc, wh.crc32);
                    }
                }
            }
        }
    }

    IOLog("N31Nand: valid manifest v%u! sectors=%u (%u MiB) extents=%u geom=%uCE x %uDie x %ublk x %upg x %uK crc=0x%08x\n",
          gHdr.version, gHdr.total_sectors512, gHdr.total_sectors512 >> 11, gHdr.num_extents,
          gGeom.num_ces, gGeom.dies_per_ce, gGeom.die_blocks, gGeom.pages_per_block,
          gGeom.page_bytes >> 10, got_crc);

    /* Unmap temporary uncached manifest window so 0x0be80000..0x0befffff (512 KiB)
     * can be safely mapped write-back cached by n31_zpager without cache-alias hazards. */
    pmap_remove(kernel_pmap, mva, mva + N31_NAND_MANIFEST_SIZE);

    /* 2. Map S5L8740 FMC / PSC / CLKCON / USEC / GPIO + 16 KiB uncached DMA buffer */
    if (!gFmcBase)  gFmcBase  = ml_io_map(N31_FMC_PHYS,    0x1000u);
    if (!gPscBase)  gPscBase  = ml_io_map(N31_PSC_PHYS,    0x1000u);
    if (!gClkBase)  gClkBase  = ml_io_map(N31_CLKCON_PHYS, 0x1000u);
    if (!gUsecBase) gUsecBase = ml_io_map(N31_USEC_PHYS,   0x1000u);
    if (!gGpioBase) gGpioBase = ml_io_map(N31_GPIO_PHYS,   0x1000u);
    if (!gDmaVirt)  gDmaVirt  = ml_io_map(N31_NAND_DMA_PHYS, N31_NAND_DMA_SIZE);
    if (!gFmcBase || !gPscBase || !gClkBase || !gUsecBase || !gGpioBase) {
        IOLog("N31Nand: ml_io_map failed\n");
        return -1;
    }

    /* 3. Bring up FMC & probe active CEs (preserve initialized pin/die state first) */
    int did_recover = 0;
    if (fmc_latch() != FMC_CS_PROBE) {
        fmc_recover();
        fmc_nand_pins();
        did_recover = 1;
    }
    uint32_t init_rc = fmc_ctl_init();
    FMC(0x38) = 7u;
    __asm__ volatile("dsb sy" ::: "memory");

    uint32_t id0_a = 0, id0_b = 0, id1_a = 0, id1_b = 0;
    int pwr0_rc = -9, pwr1_rc = -9;
    uint8_t pwr0_st = 0, pwr1_st = 0;
    int p0 = fmc_probe_ce(gGeom.ce_map[0], &id0_a, &id0_b, &pwr0_rc, &pwr0_st);
    int p1 = (gGeom.num_ces >= 2u) ? fmc_probe_ce(gGeom.ce_map[1], &id1_a, &id1_b, &pwr1_rc, &pwr1_st) : 0;
    if ((p0 != 0 || p1 != 0) && !did_recover) {
        fmc_nand_pins();
        p0 = fmc_probe_ce(gGeom.ce_map[0], &id0_a, &id0_b, &pwr0_rc, &pwr0_st);
        p1 = (gGeom.num_ces >= 2u) ? fmc_probe_ce(gGeom.ce_map[1], &id1_a, &id1_b, &pwr1_rc, &pwr1_st) : 0;
    }
    IOLog("N31Nand: ctl_init=%u CE%u=%s(0x%08x,0x%08x pwr=%d/0x%02x) CE%u=%s(0x%08x,0x%08x pwr=%d/0x%02x)\n",
          init_rc,
          gGeom.ce_map[0], p0 == 0 ? "OK" : "FAIL", id0_a, id0_b, pwr0_rc, pwr0_st,
          gGeom.ce_map[1], (gGeom.num_ces < 2u) ? "N/A" : (p1 == 0 ? "OK" : "FAIL"), id1_a, id1_b, pwr1_rc, pwr1_st);
    if (p0 != 0 || p1 != 0)
        return -1;

    /* Cross-check live protocol version from CE0 READ_ID[3..5] so PPN 1.0 address lengths
     * are always exact even if the manifest did not probe READ_ID directly. */
    uint32_t live_pv = ((id0_a >> 24) << 16) | ((id0_b & 0xffu) << 8) | ((id0_b >> 8) & 0xffu);
    if ((live_pv >> 16) == 1u) {
        gGeom.proto_ver = live_pv;
        if (ppn_ver_is_15_plus(live_pv)) {
            gGeom.row_addr_bytes  = 4u;
            gGeom.full_addr_bytes = 8u;
        } else {
            /* PPN 1.0 full address is always 7 bytes; row address includes 2 mode bits */
            gGeom.row_addr_bytes  = ((gGeom.page_bits + gGeom.block_bits + gGeom.die_bits + 2u) > 24u) ? 4u : 3u;
            gGeom.full_addr_bytes = 7u;
        }
        IOLog("N31Nand: PPN proto=0x%06x addr=%u/%uB\n",
              gGeom.proto_ver, gGeom.row_addr_bytes, gGeom.full_addr_bytes);
    }

    /* 4. Auto-probe PPN read mode: try hardware FMC DMA (mode 4) first,
     * falling back to PIO (modes 1..3) if DMA doesn't pass meta[2] + HFS signature check */
    uint32_t tvpn = gHdr.test_vpn ? gHdr.test_vpn : gExtents[0].vpn_start;
    uint32_t tlba = gHdr.test_vpn ? gHdr.test_ftl_lba : gExtents[0].ftl_lba0;
    unsigned tce = 0, tsect = 0;
    uint32_t trow = 0;
    if (vpn_to_phys(tvpn, &tce, &trow, &tsect) != 0) {
        IOLog("N31Nand: bad test_vpn=0x%x\n", tvpn);
        return -1;
    }

    static const unsigned kTryModes[4] = { 4u, 1u, 2u, 3u };
    struct nand_pcache_entry *tmp = &gPCache[0];
    gReadMode = 0;
    for (unsigned mi = 0; mi < 4u; mi++) {
        unsigned mode = kTryModes[mi];
        bzero(tmp->meta, sizeof(tmp->meta));
        bzero(tmp->data, sizeof(tmp->data));
        uint32_t t0 = USEC;
        int rc = fmc_read_raw(mode, tce, trow, tsect, tmp->meta, tmp->data);
        uint32_t dt = USEC - t0;
        uint32_t *w = (uint32_t *)(tmp->data + tsect * 4096u);
        uint16_t sig = (uint16_t)((tmp->data[tsect * 4096u + 1024u] << 8) | tmp->data[tsect * 4096u + 1025u]);
        IOLog("N31Nand: probe mode=%u(%s) ce=%u row=0x%06x s=%u rc=%d st=0x%02x dt=%uus meta=%08x,%08x sig=0x%04x data=%08x\n",
              mode, mode == 4u ? "DMA" : "PIO", tce, trow, tsect, rc, gLastSt, dt,
              tmp->meta[tsect][0], tmp->meta[tsect][2], sig, w[0]);
        if (rc == 0 && tmp->meta[tsect][2] == tlba && (sig == 0x4858u || sig == 0x482bu)) {
            gReadMode = mode;
            break;
        }
        fmc_quiesce();
    }
    bzero(tmp, sizeof(*tmp));

    if (gReadMode == 0) {
        IOLog("N31Nand: all PPN read modes failed self-test (exp lba=0x%x)\n", tlba);
        return -1;
    }

    /* 5. Verify HFS+ volume header at img sector 2 (offset 1024 in img_lba4k=0 -> 'H+' or 'HX') */
    uint8_t blk0[4096];
    if (read_img_4k(0u, blk0) != 0) {
        IOLog("N31Nand: failed reading img_lba4k=0\n");
        return -1;
    }
    uint16_t hfs_sig = (uint16_t)((blk0[1024] << 8) | blk0[1025]);
    IOLog("N31Nand: online mode=%u cached_dma=%d HFS_sig=0x%04x ('%c%c')\n",
          gReadMode, gDmaCached, hfs_sig,
          (blk0[1024] >= 0x20 && blk0[1024] < 0x7f) ? blk0[1024] : '?',
          (blk0[1025] >= 0x20 && blk0[1025] < 0x7f) ? blk0[1025] : '?');

    gNandReady = 1;

    /* 6. Verify 2-CE pipelined cached DMA pair read (when >= 2 CEs are present) */
    if (gReadMode == 4u && gGeom.num_ces >= 2u) {
        unsigned p_ce[2] = {0, 0}, p_s[2] = {0, 0};
        uint32_t p_row[2] = {0, 0}, p_lba[2] = {0, 0};
        int found_pair = 0;
        uint32_t step = gGeom.sects_per_page;
        for (uint32_t b = 0; b < 64u && !found_pair; b += step) {
            uint32_t v0, l0;
            if (lookup_extent(b, &v0, &l0) != 0 || v0 >= gHdr.unmapped_vpn ||
                vpn_to_phys(v0, &p_ce[0], &p_row[0], &p_s[0]) != 0)
                continue;
            for (uint32_t b2 = b + step; b2 < b + step * (gGeom.dies_per_ce + 4u) && !found_pair; b2 += step) {
                uint32_t v1, l1;
                if (lookup_extent(b2, &v1, &l1) == 0 && v1 < gHdr.unmapped_vpn &&
                    vpn_to_phys(v1, &p_ce[1], &p_row[1], &p_s[1]) == 0 &&
                    p_ce[0] != p_ce[1]) {
                    p_lba[0] = l0; p_lba[1] = l1;
                    found_pair = 1;
                }
            }
        }
        if (found_pair) {
            int prc = fmc_read_dma_pair(p_ce[0], p_row[0], gPCache[0].meta, gPCache[0].data,
                                        p_ce[1], p_row[1], gPCache[1].meta, gPCache[1].data);
            if (prc == 0 &&
                gPCache[0].meta[p_s[0]][2] == p_lba[0] &&
                gPCache[1].meta[p_s[1]][2] == p_lba[1]) {
                gNandPipeOk = 1;
            } else {
                fmc_quiesce();
            }
            bzero(&gPCache[0], sizeof(gPCache[0]));
            bzero(&gPCache[1], sizeof(gPCache[1]));
        }
    }

    /* 7. Activate persistent FTL writes (default ON on PPN 1.5+) or run non-destructive self-test */
    if (gReadMode == 4u && gWPoolCount > 0u && gWrBufVirt && gPrepVirt &&
        ppn_ver_is_15_plus(gGeom.proto_ver) &&
        gGeom.num_ces <= 2u && gGeom.stripe_pages <= NAND_STRIPE_MAX_PAGES &&
        gGeom.stripe_vbas <= NAND_STRIPE_MAX_VBAS &&
        gGeom.stripe_pages * gGeom.page_bytes <= gWrBufSize) {
        if (gRwMode == 2u) {
            nand_wr_selftest();
        } else if (gRwMode == 1u) {
            gBandIndexCap = nand_band_slots();
            if (gBandIndexCap < 4096u) gBandIndexCap = 4096u;
            if (gBandIndexCap > 8192u) gBandIndexCap = 8192u;
            gBandIndex = (struct n31_ftl_run_entry *)IOMalloc(gBandIndexCap * sizeof(*gBandIndex));
            if (gBandIndex) {
                bzero(gBandIndex, gBandIndexCap * sizeof(*gBandIndex));
                gCurBandIdx = 0;
                gCurSlotOfs = 0;
                gBandIndexCount = 0;
                gStripeCount = 0;
                gRwEnabled = 1;
                uint32_t pool_mb = (uint32_t)(((uint64_t)gWPoolCount * nand_band_slots() * 4ULL) / 1024ULL);
                IOLog("N31Nand: persistent RW enabled (%u free bands = %u MiB, %uKiB stripes, max_idx_pg=%u)\n",
                      gWPoolCount, pool_mb, (gGeom.stripe_vbas * 4u), nand_max_index_pages());
            }
        }
    } else if (gRwMode == 1u && !ppn_ver_is_15_plus(gGeom.proto_ver)) {
        IOLog("N31Nand: persistent RW blocked on PPN 1.0 (proto=0x%06x); using safe RO+COW\n", gGeom.proto_ver);
    }
    if (!gRwEnabled) {
        IOLog("N31Nand: read-only mode (volatile RAM COW overlay active)\n");
    }

    if (out_sectors)
        *out_sectors = gHdr.total_sectors512;
    return 0;
}

static struct nand_pcache_entry *pcache_find_or_evict(unsigned ce, uint32_t row,
                                                      struct nand_pcache_entry *exclude,
                                                      int *out_hit)
{
    struct nand_pcache_entry *lru = NULL;
    for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
        struct nand_pcache_entry *e = &gPCache[i];
        if (e == exclude)
            continue;
        if (e->valid_mask && e->ce == ce && e->row == row) {
            if (out_hit) *out_hit = 1;
            return e;
        }
        if (!lru || (!e->valid_mask && lru->valid_mask) ||
            (e->valid_mask == lru->valid_mask && e->age < lru->age))
            lru = e;
    }
    if (out_hit) *out_hit = 0;
    if (!lru) return NULL;
    lru->ce = ce;
    lru->row = row;
    lru->valid_mask = 0;
    lru->age = ++gPCacheTick;
    return lru;
}

/* Prefetch up to 8 unique uncached 16 KiB pages for a multi-sector read using
 * 2-CE interleaved pipelined DMA (CE0 and CE1 array-sense in parallel!). */
static void nand_prefetch_range(uint64_t lba512, uint32_t count512)
{
    if (!gNandPipeOk || gReadMode != 4u || count512 < 16u)
        return;
    uint32_t first4k = (uint32_t)(lba512 >> 3);
    uint32_t last4k  = (uint32_t)((lba512 + count512 - 1u) >> 3);
    struct { unsigned ce; uint32_t row; } pend[8];
    unsigned npend = 0;

    for (uint32_t lba4k = first4k; lba4k <= last4k && npend < 8u; lba4k++) {
        if ((gRwEnabled && gStripeCount > 0u && stripe_find_lba(lba4k) >= 0) || cow_find(lba4k))
            continue;
        uint32_t vpn = gHdr.unmapped_vpn, flba = 0xffffffffu;
        if (lookup_extent(lba4k, &vpn, &flba) != 0)
            continue;
        uint32_t ovl = ovl_get_vpn(lba4k);
        if (ovl != 0xffffffffu)
            vpn = ovl;
        if (vpn >= gHdr.unmapped_vpn)
            continue;
        unsigned ce = 0, sect = 0;
        uint32_t row = 0;
        if (vpn_to_phys(vpn, &ce, &row, &sect) != 0)
            continue;
        /* Already in pcache or already queued? */
        int seen = 0;
        for (unsigned i = 0; i < NAND_PCACHE_SLOTS; i++) {
            if (gPCache[i].valid_mask == gGeom.full_sect_mask && gPCache[i].ce == ce && gPCache[i].row == row) {
                seen = 1;
                break;
            }
        }
        for (unsigned i = 0; !seen && i < npend; i++) {
            if (pend[i].ce == ce && pend[i].row == row)
                seen = 1;
        }
        if (!seen) {
            pend[npend].ce = ce;
            pend[npend].row = row;
            npend++;
        }
    }
    if (npend < 2u || gGeom.num_ces < 2u)
        return;

    /* Build an alternating 2-CE queue and run a continuous 2-CE ring pipeline:
     * keep BOTH CEs sensing in parallel at all times, issuing the next page
     * on CE_cur IMMEDIATELY after draining CE_cur so its tR overlaps CE_other's DMA! */
    unsigned ce_phy[2] = { gGeom.ce_map[0], gGeom.ce_map[1] };
    unsigned q0[8], q1[8], n0 = 0, n1 = 0;
    for (unsigned i = 0; i < npend; i++) {
        if (pend[i].ce == ce_phy[0])      q0[n0++] = i;
        else if (pend[i].ce == ce_phy[1]) q1[n1++] = i;
    }
    if (n0 == 0u || n1 == 0u)
        return;

    /* Pre-allocate distinct pcache slots for the queued pages (leave headroom in 32 slots) */
    unsigned i0 = 0, i1 = 0;
    int in_flight[2] = {0, 0};
    struct nand_pcache_entry *slot[2] = {NULL, NULL};

    /* Prime both CEs simultaneously */
    {
        int h = 0;
        slot[0] = pcache_find_or_evict(ce_phy[0], pend[q0[i0]].row, NULL, &h);
        if (slot[0] && !h && fmc_issue_read(ce_phy[0], pend[q0[i0]].row) == 0) {
            in_flight[0] = 1;
            i0++;
        } else {
            slot[0] = NULL;
        }
    }
    {
        int h = 0;
        slot[1] = pcache_find_or_evict(ce_phy[1], pend[q1[i1]].row, slot[0], &h);
        if (slot[1] && !h && fmc_issue_read(ce_phy[1], pend[q1[i1]].row) == 0) {
            in_flight[1] = 1;
            i1++;
        } else {
            slot[1] = NULL;
        }
    }

    unsigned turn = 0u;
    while (in_flight[0] || in_flight[1]) {
        if (!in_flight[turn]) {
            turn ^= 1u;
            continue;
        }
        struct nand_pcache_entry *cur = slot[turn];
        int rc = fmc_finish_dma(ce_phy[turn], cur->meta, cur->data);
        in_flight[turn] = 0;
        if (rc == 0) {
            cur->valid_mask = gGeom.full_sect_mask;
            cur->age = ++gPCacheTick;
            gNandReads++;
        } else {
            cur->valid_mask = 0;
            if (rc == -2) {
                /* Status error (e.g. erased/uncorrectable page): stop queueing new pages,
                 * but complete the in-flight transfer on the other CE before returning. */
                i0 = n0;
                i1 = n1;
                turn ^= 1u;
                continue;
            }
            /* Protocol error: clear latched status non-destructively */
            IOLog("N31Nand: prefetch err=%d ce=%u -> clearing error\n", rc, ce_phy[turn]);
            fmc_ppn_clear_err(ce_phy[turn]);
            if (in_flight[turn ^ 1u]) {
                in_flight[turn ^ 1u] = 0;
                slot[turn ^ 1u]->valid_mask = 0;
                fmc_ppn_clear_err(ce_phy[turn ^ 1u]);
            }
            break;
        }
        /* Immediately re-arm this CE with its next pending page BEFORE draining the other CE! */
        unsigned *idx = (turn == 0u) ? &i0 : &i1;
        unsigned  cnt = (turn == 0u) ? n0  : n1;
        unsigned *q   = (turn == 0u) ? q0  : q1;
        if (*idx < cnt) {
            int h = 0;
            struct nand_pcache_entry *other = in_flight[turn ^ 1u] ? slot[turn ^ 1u] : NULL;
            struct nand_pcache_entry *nxt = pcache_find_or_evict(ce_phy[turn], pend[q[*idx]].row, other, &h);
            if (nxt && !h && fmc_issue_read(ce_phy[turn], pend[q[*idx]].row) == 0) {
                slot[turn] = nxt;
                in_flight[turn] = 1;
                (*idx)++;
            }
        }
        turn ^= 1u;
    }
}

static uint32_t gPrevRead4k = 0xffffffffu;

static void nand_smart_prefetch(uint64_t lba512, uint32_t count512)
{
    if (!count512)
        return;
    uint32_t first4k = (uint32_t)(lba512 >> 3);
    uint32_t last4k  = (uint32_t)((lba512 + count512 - 1u) >> 3);
    if (count512 >= 16u) {
        nand_prefetch_range(lba512, count512);
    } else if (count512 == 8u && gPrevRead4k != 0xffffffffu &&
               first4k == gPrevRead4k + 1u) {
        /* Sequential 4 KiB VM page-in stream (app launch / dyld_shared_cache):
         * trigger 2-CE interleaved prefetch of the next 32 KiB across CE0+CE1! */
        nand_prefetch_range(lba512, 64u);
    }
    gPrevRead4k = last4k;
}

int n31_nand_blk_read_stream(uint64_t lba512, uint32_t count512,
                             int (*sink)(void *ctx, uint32_t byte_off, const void *src, uint32_t len),
                             void *ctx)
{
    if (!gNandReady || !sink)
        return -1;
    nand_smart_prefetch(lba512, count512);
    uint32_t rem = count512;
    uint64_t cur = lba512;
    uint32_t byte_off = 0;

    while (rem > 0u) {
        uint32_t lba4k = (uint32_t)(cur >> 3);
        uint32_t sub   = (uint32_t)(cur & 7u);
        uint32_t take  = 8u - sub;
        if (take > rem)
            take = rem;

        const uint8_t *src4k = NULL;
        if (read_img_4k_ptr(lba4k, &src4k) != 0)
            return -1;
        uint32_t len = take * 512u;
        if (sink(ctx, byte_off, src4k + sub * 512u, len) != 0)
            return -2;

        cur += take;
        rem -= take;
        byte_off += len;
        gN31BootReads++;
        gN31LastUsbTick = gN31TickCount;
    }
    return 0;
}

int n31_nand_blk_read(uint64_t lba512, uint32_t count512, void *buf)
{
    if (!gNandReady || !buf)
        return -1;
    nand_smart_prefetch(lba512, count512);
    uint8_t *out = (uint8_t *)buf;
    uint32_t rem = count512;
    uint64_t cur = lba512;

    while (rem > 0u) {
        uint32_t lba4k = (uint32_t)(cur >> 3);
        uint32_t sub   = (uint32_t)(cur & 7u);
        uint32_t take  = 8u - sub;
        if (take > rem)
            take = rem;

        const uint8_t *src4k = NULL;
        if (read_img_4k_ptr(lba4k, &src4k) != 0)
            return -1;
        memcpy(out, src4k + sub * 512u, take * 512u);

        cur += take;
        rem -= take;
        out += take * 512u;
        gN31BootReads++;
        gN31LastUsbTick = gN31TickCount;
    }
    return 0;
}

int n31_nand_blk_write(uint64_t lba512, uint32_t count512, const void *buf)
{
    if (!gNandReady || !buf)
        return -1;
    const uint8_t *in = (const uint8_t *)buf;
    uint32_t rem = count512;
    uint64_t cur = lba512;

    while (rem > 0u) {
        uint32_t lba4k = (uint32_t)(cur >> 3);
        uint32_t sub   = (uint32_t)(cur & 7u);
        uint32_t take  = 8u - sub;
        if (take > rem)
            take = rem;

        if (gRwEnabled) {
            uint32_t dummy_vpn = gHdr.unmapped_vpn, ftl_lba = 0xffffffffu;
            if (lookup_extent(lba4k, &dummy_vpn, &ftl_lba) != 0 ||
                (gMaxFtlLba && ftl_lba >= gMaxFtlLba)) {
                IOLog("N31Nand: out-of-range write img_lba4k=%u ftl_lba=0x%x max=0x%x\n",
                      lba4k, ftl_lba, gMaxFtlLba);
                return -1;
            }
            int si = stripe_find_lba(lba4k);
            uint8_t *slot = NULL;
            if (si >= 0) {
                slot = gWrBufVirt + (uint32_t)si * 4096u;
            } else {
                if (gStripeCount >= gGeom.stripe_vbas) {
                    if (nand_wr_flush_stripe() != 0)
                        return -1;
                }
                si = (int)gStripeCount;
                slot = gWrBufVirt + (uint32_t)si * 4096u;
                if (sub != 0u || take != 8u) {
                    if (read_img_4k(lba4k, slot) != 0)
                        return -1;
                }
                gStripeImgLba[si] = lba4k;
                gStripeFtlLba[si] = ftl_lba;
                gStripeCount++;
            }
            memcpy(slot + sub * 512u, in, take * 512u);
            gLastWriteTick = gN31TickCount;
            if (gStripeCount >= gGeom.stripe_vbas) {
                if (nand_wr_flush_stripe() != 0)
                    return -1;
            }
        } else {
            int created = 0;
            uint8_t *slot = cow_get_or_alloc(lba4k, &created);
            if (!slot) {
                IOLog("N31Nand: volatile COW full (%u slots)\n", gCowCount);
                return -1;
            }
            if (created && (sub != 0u || take != 8u)) {
                uint32_t vpn = gHdr.unmapped_vpn, ftl_lba = 0xffffffffu;
                if (lookup_extent(lba4k, &vpn, &ftl_lba) == 0) {
                    uint32_t ovl = ovl_get_vpn(lba4k);
                    if (ovl != 0xffffffffu) vpn = ovl;
                    if (nand_read_vpn_4k(vpn, ftl_lba, slot) != 0)
                        return -1;
                } else {
                    bzero(slot, 4096u);
                }
            }
            memcpy(slot + sub * 512u, in, take * 512u);
        }

        cur += take;
        rem -= take;
        in  += take * 512u;
        gCowWrites++;
        gN31LastUsbTick = gN31TickCount;
    }
    return 0;
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
