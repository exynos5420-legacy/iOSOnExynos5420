/* PowerVR MBX Lite: iPod nano 7G hardware, not on the Exynos 5420. */
#if !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * n31_mbx_hw.c -- S5L8740 PowerVR MBX Lite hardware driver for XNU (N31).
 *
 * Implements power-domain wake, clock ungating, 16-pass core reset,
 * 32 MiB MBX MMU page table management, parameter-buffer allocator with
 * automatic pool re-arm, stateful PowerVR TA FIFO + doorbell streaming,
 * and ISP rasterization kick/wait.
 *
 * Compatible with both real S5L8740 silicon (iPod nano 7G) and NanoEmu.
 */
#include "n31_mbx_hw.h"

#include <mach/vm_types.h>
#include <kern/sched_prim.h>
#include <string.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern void n31_vic1_enable_irq(uint32_t bit);
extern void n31_vic1_disable_irq(uint32_t bit);
extern void IOLog(const char *format, ...);

/* Physical MMIO addresses (S5L8740) */
#define N31_MBX_CORE_PHYS      0x3b000000u
#define N31_MBX_TA_FIFO_PHYS   0x3b800000u
#define N31_MBX_DOORBELL_PHYS  0x3bc00000u
#define N31_MBX_PSC_PHYS       0x39700000u
#define N31_MBX_CLKCON_PHYS    0x3c500000u
#define N31_MBX_USEC_PHYS      0x3c700000u

#define RENDER_DONE            0x10u
#define JOB_DONE               0x44u
#define OVERFLOW_BIT           0x20u
#define WAIT_US                25000u
#define WAIT_TA_US             120000u
#define WAIT_ISP_US            150000u
#define PD_US                  2000u

/* Re-arm parameter allocator every 8 scenes (~20 us reset-free) so 128-page pool never fills */
#define MBX_REARM_EVERY_SCENES 8u

static vm_offset_t gCoreBase;
static vm_offset_t gFifoBase;
static vm_offset_t gBellBase;
static vm_offset_t gPscBase;
static vm_offset_t gClkBase;
static vm_offset_t gUsecBase;

#define CORE(o)     (*(volatile uint32_t *)(gCoreBase + (o)))
#define TA_FIFO     (*(volatile uint32_t *)(gFifoBase))
#define DOORBELL    (*(volatile uint32_t *)(gBellBase))
#define PSC(o)      (*(volatile uint32_t *)(gPscBase + (o)))
#define CLK(o)      (*(volatile uint32_t *)(gClkBase + (o)))
/* S5L8740 64-bit 1 MHz free-running microsecond timer low word at 0x3c700084 */
#define USEC        (*(volatile uint32_t *)(gUsecBase + 0x84u))

static struct n31_mbx_hw_buffers gBufs;
static int gHwReady = 0;
static int gIsNanoEmu = 0;
static int gPfxPending = 1;
static uint32_t gLastRegionWord = 0;
static uint32_t gScenesSinceRearm = 0;
static uint32_t gScenesOk = 0;
static uint32_t gScenesFail = 0;
static uint32_t gRearms = 0;
static uint32_t gLogScenes = 0;
volatile uint32_t gN31MbxLastNzTiles = 0;
volatile uint32_t gN31MbxLastReg0W0 = 0;
volatile uint32_t gN31MbxLastReg0W1 = 0;
volatile uint32_t gN31MbxLastBells = 0;
static int gMbxWaitChan = 0;
static volatile uint32_t gMbxIrqCount = 0;
static volatile uint32_t gMbxIrqTime = 0;
static volatile uint32_t gMbxIrqSt = 0;
static uint32_t gMbxIrqWakes = 0;
static uint32_t gMbxPollWakes = 0;
static uint32_t gMbxExtraAckUs = 0;
static uint32_t gMbxFastRearms = 0;

void n31_mbx_irq_wakeup(void)
{
    if (gUsecBase) gMbxIrqTime = USEC;
    if (gCoreBase) gMbxIrqSt = CORE(0x12c);
    ++gMbxIrqCount;
    thread_wakeup_prim((event_t)&gMbxWaitChan, FALSE, THREAD_AWAKENED);
}

/* Dynamic GPU VA page allocator bitmap (8192 pages = 256 x uint32_t) */
static uint32_t gVaBitmap[N31_MBX_TOTAL_PAGES / 32u];

static inline void mbx_dsb(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

void n31_mbx_dcache_clean(const void *va, size_t len)
{
    if (!va || !len) return;
    uintptr_t start = ((uintptr_t)va) & ~(uintptr_t)31u;
    uintptr_t end = ((uintptr_t)va + len + 31u) & ~(uintptr_t)31u;
    for (uintptr_t p = start; p < end; p += 32u) {
        __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"(p) : "memory");
    }
    mbx_dsb();
}

void n31_mbx_dcache_inv(void *va, size_t len)
{
    if (!va || !len) return;
    uintptr_t start = ((uintptr_t)va) & ~(uintptr_t)31u;
    uintptr_t end = ((uintptr_t)va + len + 31u) & ~(uintptr_t)31u;
    for (uintptr_t p = start; p < end; p += 32u) {
        __asm__ volatile("mcr p15, 0, %0, c7, c6, 1" :: "r"(p) : "memory");
    }
    mbx_dsb();
}

void n31_mbx_dcache_clean_inv(void *va, size_t len)
{
    if (!va || !len) return;
    uintptr_t start = ((uintptr_t)va) & ~(uintptr_t)31u;
    uintptr_t end = ((uintptr_t)va + len + 31u) & ~(uintptr_t)31u;
    for (uintptr_t p = start; p < end; p += 32u) {
        __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"(p) : "memory");
    }
    mbx_dsb();
}

/* Fast ARMv7 set/way D-cache maintenance to Point of Coherency (~5 us on 32 KiB Cortex-A5 L1). */
static uint32_t gDcacheLoc = 0;
static uint32_t gDcacheWayShift = 30u;
static uint32_t gDcacheNumWays = 4u;
static uint32_t gDcacheLineShift = 5u;
static uint32_t gDcacheNumSets = 256u;

static void mbx_probe_dcache(void)
{
    uint32_t clidr = 0, ccsidr = 0;
    __asm__ volatile("mrc p15, 1, %0, c0, c0, 1" : "=r"(clidr));
    uint32_t loc = (clidr >> 24) & 7u;
    gDcacheLoc = loc;
    if (loc >= 1u) {
        uint32_t csselr = 0u; /* Level 1 data cache */
        __asm__ volatile("mcr p15, 2, %0, c0, c0, 0\n\tisb" :: "r"(csselr));
        __asm__ volatile("mrc p15, 1, %0, c0, c0, 0" : "=r"(ccsidr));
        gDcacheLineShift = (ccsidr & 7u) + 4u;
        gDcacheNumWays = ((ccsidr >> 3) & 0x3ffu) + 1u;
        gDcacheNumSets = ((ccsidr >> 13) & 0x7fffu) + 1u;
        gDcacheWayShift = (gDcacheNumWays > 1u) ? (uint32_t)__builtin_clz(gDcacheNumWays - 1u) : 0u;
    }
    IOLog("N31MBX: D-cache CLIDR=0x%08x LoC=%u CCSIDR=0x%08x ways=%u sets=%u line=%uB\n",
          clidr, loc, ccsidr, gDcacheNumWays, gDcacheNumSets, 1u << gDcacheLineShift);
}

void n31_mbx_dcache_clean_all(void)
{
    if (gDcacheLoc == 1u) {
        uint32_t ws = gDcacheWayShift, ls = gDcacheLineShift;
        uint32_t nw = gDcacheNumWays, ns = gDcacheNumSets;
        for (uint32_t w = 0; w < nw; ++w) {
            uint32_t wbits = w << ws;
            for (uint32_t s = 0; s < ns; ++s) {
                uint32_t sw = wbits | (s << ls);
                __asm__ volatile("mcr p15, 0, %0, c7, c10, 2" :: "r"(sw) : "memory");
            }
        }
        mbx_dsb();
        return;
    }
    uint32_t clidr = 0;
    __asm__ volatile("mrc p15, 1, %0, c0, c0, 1" : "=r"(clidr));
    uint32_t loc = (clidr >> 24) & 7u;
    for (uint32_t lvl = 0; lvl < loc; ++lvl) {
        uint32_t ct = (clidr >> (lvl * 3u)) & 7u;
        if (ct < 2u) continue;
        uint32_t csselr = lvl << 1;
        uint32_t ccsidr = 0;
        __asm__ volatile("mcr p15, 2, %0, c0, c0, 0\n\tisb" :: "r"(csselr));
        __asm__ volatile("mrc p15, 1, %0, c0, c0, 0" : "=r"(ccsidr));
        uint32_t ls = (ccsidr & 7u) + 4u;
        uint32_t nw = ((ccsidr >> 3) & 0x3ffu) + 1u;
        uint32_t ns = ((ccsidr >> 13) & 0x7fffu) + 1u;
        uint32_t ws = (nw > 1u) ? (uint32_t)__builtin_clz(nw - 1u) : 0u;
        for (uint32_t w = 0; w < nw; ++w) {
            uint32_t wbits = (w << ws) | csselr;
            for (uint32_t s = 0; s < ns; ++s) {
                uint32_t sw = wbits | (s << ls);
                __asm__ volatile("mcr p15, 0, %0, c7, c10, 2" :: "r"(sw) : "memory");
            }
        }
    }
    mbx_dsb();
}

void n31_mbx_dcache_clean_inv_all(void)
{
    if (gDcacheLoc == 1u) {
        uint32_t ws = gDcacheWayShift, ls = gDcacheLineShift;
        uint32_t nw = gDcacheNumWays, ns = gDcacheNumSets;
        for (uint32_t w = 0; w < nw; ++w) {
            uint32_t wbits = w << ws;
            for (uint32_t s = 0; s < ns; ++s) {
                uint32_t sw = wbits | (s << ls);
                __asm__ volatile("mcr p15, 0, %0, c7, c14, 2" :: "r"(sw) : "memory");
            }
        }
        mbx_dsb();
        return;
    }
    uint32_t clidr = 0;
    __asm__ volatile("mrc p15, 1, %0, c0, c0, 1" : "=r"(clidr));
    uint32_t loc = (clidr >> 24) & 7u;
    for (uint32_t lvl = 0; lvl < loc; ++lvl) {
        uint32_t ct = (clidr >> (lvl * 3u)) & 7u;
        if (ct < 2u) continue;
        uint32_t csselr = lvl << 1;
        uint32_t ccsidr = 0;
        __asm__ volatile("mcr p15, 2, %0, c0, c0, 0\n\tisb" :: "r"(csselr));
        __asm__ volatile("mrc p15, 1, %0, c0, c0, 0" : "=r"(ccsidr));
        uint32_t ls = (ccsidr & 7u) + 4u;
        uint32_t nw = ((ccsidr >> 3) & 0x3ffu) + 1u;
        uint32_t ns = ((ccsidr >> 13) & 0x7fffu) + 1u;
        uint32_t ws = (nw > 1u) ? (uint32_t)__builtin_clz(nw - 1u) : 0u;
        for (uint32_t w = 0; w < nw; ++w) {
            uint32_t wbits = (w << ws) | csselr;
            for (uint32_t s = 0; s < ns; ++s) {
                uint32_t sw = wbits | (s << ls);
                __asm__ volatile("mcr p15, 0, %0, c7, c14, 2" :: "r"(sw) : "memory");
            }
        }
    }
    mbx_dsb();
}

static void mbx_delay_us(uint32_t us)
{
    uint32_t t0 = USEC;
    uint32_t spins = 0;
    while ((uint32_t)(USEC - t0) < us && ++spins < us * 128u + 1024u) {
        __asm__ volatile("" ::: "memory");
    }
}

static int mbx_wait_until(volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t timeout_us)
{
    uint32_t t0 = USEC;
    for (uint32_t spins = 0; ; ++spins) {
        if ((*reg & mask) == want) return 0;
        if ((uint32_t)(USEC - t0) >= timeout_us || spins >= timeout_us * 64u)
            return -1;
    }
}

static int mbx_wait_any(volatile uint32_t *reg, uint32_t mask, uint32_t timeout_us)
{
    uint32_t t0 = USEC;
    for (uint32_t spins = 0; ; ++spins) {
        if (*reg & mask) return 0;
        if ((uint32_t)(USEC - t0) >= timeout_us || spins >= timeout_us * 64u)
            return -1;
    }
}

/* Cold-boot VGP/TA startup prefix (streamed before first +0x800, no doorbell) */
static const uint32_t gMbxPrefix[] = {
    0x10000010u, 0x2003801au, 0x80000004u, 0x01000700u, 0x90000007u, 0xe4e4e408u,
    0x4c440000u, 0xe4e4e408u, 0x4c840010u, 0xe4e4e408u, 0x4d040020u, 0xe4e4e408u,
    0x4e040030u, 0xe4e4c601u, 0x07c1000fu, 0xe4e4e401u, 0x03c20003u, 0xe4e4e408u,
    0x14461003u, 0xe4e4e408u, 0x14861013u, 0x80000008u, 0x00000c08u, 0x9008000cu,
    0xe4e4e408u, 0x410400a0u, 0xe4e4e408u, 0x40440080u, 0xe4e4e408u, 0x40840090u,
    0xe4e4e408u, 0x420400b0u, 0xe4aaaa4au, 0x67ca0000u, 0x80000010u, 0x0660180du,
    0x900d0018u, 0xe4e4aa01u, 0x53c10004u, 0xe400e40au, 0x57c60044u, 0xe455e409u,
    0x57c60045u, 0xe4e4ff04u, 0x57ca0053u, 0xe400e404u, 0x4bc60055u, 0xe455e404u,
    0x57c60055u, 0xe400ff22u, 0x53c10073u, 0xe4e4e404u, 0x4bca0042u, 0xe455ff22u,
    0x53c10073u, 0xe4e4e404u, 0x57ca0045u, 0xe400e402u, 0x004a0032u, 0xe455e402u,
    0x008a0035u, 0x80000020u, 0x06501e1eu, 0x901e001eu, 0xe4e4e408u, 0x150600d0u,
    0x80000040u, 0x0500291fu, 0x901f0029u, 0x5500e403u, 0x57d45cc1u, 0xe4e4e412u,
    0x47c2000cu, 0xe4e4e401u, 0x6bc11006u, 0xe4e4e401u, 0x6fc11007u, 0xe4e4e401u,
    0x4bc11004u, 0xe4e4e405u, 0x77c20000u, 0xe4e4e407u, 0x444600c5u, 0xe4e4e407u,
    0x448600d5u, 0xe4e4e407u, 0x450600e5u, 0xe4e4e404u, 0x43ca000du, 0xe4e4e401u,
    0x77c11008u, 0x80000080u, 0x00803533u, 0x90330035u, 0xe4e4e407u, 0x57ca0011u,
    0xe4e4e406u, 0x57c20005u, 0xe4e4e404u, 0x47ca0051u, 0x80000100u, 0x05103c36u,
    0x9036003cu, 0xe4e4e402u, 0x73c6404cu, 0xe4e4e404u, 0x57c680ebu, 0xe4e4e407u,
    0x5bc680c1u, 0xe4e4e403u, 0x4be682dau, 0xe4e4e412u, 0x47c2000cu, 0xe400e40au,
    0x5bc64036u, 0xe4e4e403u, 0x4bea0256u, 0x80000200u, 0x05105141u, 0x90410051u,
    0xe4e4e402u, 0x73c6404cu, 0xe4e4e442u, 0x57c9800bu, 0xe4e4e407u, 0x5fca0055u,
    0xe4e4e40au, 0x5fc65067u, 0xe4e4e406u, 0x5bc20007u, 0xe4e4e410u, 0x5fca0067u,
    0xe4e4e404u, 0x5bca0065u, 0xe4e4e407u, 0x5fc69017u, 0xe4e4e407u, 0x63ca0061u,
    0xe4e4e405u, 0x5fc20007u, 0xe400e40au, 0x5bc64038u, 0xe4e4e404u, 0x57ca007au,
    0xe4e4e403u, 0x4be682d5u, 0xe4e4e404u, 0x57ca007bu, 0xe4e4e404u, 0x57c680e5u,
    0xe4e4e412u, 0x47c2000cu, 0xe4e4e403u, 0x4bea0256u, 0x80000400u, 0x01106363u,
    0x90630063u, 0xe4e4c601u, 0x07c10004u, 0x80000800u, 0x05506865u, 0x90650068u,
    0xe4e4e401u, 0x03c00000u, 0xe455c604u, 0x07c40042u, 0xe4e4e401u, 0x0fc00003u,
    0xe4e4e401u, 0x13c00004u, 0x80001000u, 0x00806969u, 0x90690069u, 0xe4e4e401u,
    0x0fc00003u, 0x80002000u, 0x00806e6eu, 0x906e006eu, 0xe4e4e401u, 0x13c00004u,
    0x80004000u, 0x05507473u, 0x90730074u, 0xe4e4aa04u, 0x57c9009bu, 0xe4e4e433u,
    0x0a020005u, 0xa0100011u, 0x00000000u, 0x00000000u, 0x3f800000u, 0x3f800000u,
    0x00000000u, 0x00000000u, 0xbf800000u, 0x3f800000u, 0xa0530054u, 0x00000000u,
    0x00000000u, 0x3f800000u, 0x00000000u, 0x40e00000u, 0x3f808084u, 0x40e00000u,
    0x40e00000u, 0xa0660066u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
};

/* Parameter allocator template (0x68 bytes at start of param page 0).
 * Word 4 (background object control) MUST keep bit 17 clear -> 0x02200e80u
 * (solid black untextured background pass); setting bit 17 (0x22220e80u)
 * sampled unmapped VA 0 and produced #84a542 olive-green on uncovered pixels. */
static const uint32_t gParamTemplate[0x68 / 4] = {
    0xe0000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x02200e80u, 0, 0, 0, 0, 0, 0,
    0x3f800000u, 0x3f800000u, 0x3f800000u, 0x3f800000u,
    0x3f800000u, 0x3f800000u, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

static int mbx_identify(uint32_t *out_id, uint32_t *out_rev)
{
    uint32_t id = CORE(0xf00);
    uint32_t rev = CORE(0xf10);
    if (out_id) *out_id = id;
    if (out_rev) *out_rev = rev;
    if (CORE(0xff0) == 0xb105f00du)
        return 1;
    uint32_t sig = (CORE(0xff0) & 0xffu) |
                   ((CORE(0xff4) & 0xffu) << 8) |
                   ((CORE(0xff8) & 0xffu) << 16) |
                   ((CORE(0xffc) & 0xffu) << 24);
    if (sig == 0xb105f00du)
        return 1;
    return id == 0x01020003u;
}

static void mbx_reset(uint32_t us, uint32_t passes)
{
    for (uint32_t i = 0; i < passes; ++i) {
        CORE(0x134) = 0xffffu;
        CORE(0x080) = 0x111u;
        mbx_dsb();
        mbx_delay_us(us);
        CORE(0x080) = 0;
        mbx_dsb();
        mbx_delay_us(us);
    }
}

static void mbx_ungate(void)
{
    CLK(0x58) &= ~(1u << 12);
    CLK(0x68) &= ~((1u << 17) | 0xe0u);
    mbx_dsb();
    mbx_delay_us(100u);
}

static void mbx_power_wake(void)
{
    /* S5L8740 PSC modes (6, 5, 3) */
    static const struct { uint32_t mode, param; } domains[3] = {
        { 6u, 0x00140065u },
        { 5u, 0x001d00e2u },
        { 3u, 0x00330080u },
    };

    mbx_ungate();
    if (mbx_identify(NULL, NULL)) return;

    for (uint32_t i = 0; i < 3u; ++i) {
        uint32_t bit = 1u << domains[i].mode;
        if (PSC(0x14) & bit) {
            PSC(0x1c) = domains[i].param;
            PSC(0x100) &= ~bit;
            PSC(0x0c) = bit;
            mbx_dsb();
            uint32_t t0 = USEC;
            while ((PSC(0x14) & bit) != 0u && (uint32_t)(USEC - t0) < PD_US) {
                __asm__ volatile("nop");
            }
            mbx_delay_us(1000u);
            PSC(0x100) |= bit;
            mbx_dsb();
        }
        mbx_ungate();
        if (mbx_identify(NULL, NULL)) return;
    }
}

static void mbx_ev_ack(uint32_t bits)
{
    CORE(0x130) = 0;
    mbx_dsb();
    CORE(0x134) = bits;
    mbx_dsb();
    CORE(0x130) = 0x8775u;
    mbx_dsb();
}

static void mbx_wake(void)
{
    CORE(0x12c) = 1u;
    mbx_dsb();
    mbx_ev_ack(1u);
}

static int mbx_ctx_init(void)
{
    CORE(0x134) = 0x100u;
    mbx_dsb();
    CORE(0x810) = 0;
    mbx_dsb();
    CORE(0x81c) = 1u;
    mbx_dsb();
    int ok = (mbx_wait_any(&CORE(0x12c), 0x100u, WAIT_US) == 0);
    mbx_ev_ack(0x100u);
    return ok;
}

static int mbx_mmu_enable(void)
{
    for (uint32_t i = 0; i < 8; ++i) {
        CORE(0x1000u + 4u * i) = gBufs.pt_pa[i] & 0x7fffffffu;
    }
    mbx_dsb();

    CORE(0x1020) &= ~1u;
    mbx_dsb();
    if (mbx_wait_until(&CORE(0x1020), 0x10000u, 0, WAIT_US) != 0)
        return 0;

    CORE(0x1020) |= 1u;
    mbx_dsb();
    if (mbx_wait_until(&CORE(0x1020), 0x10000u, 0, WAIT_US) != 0 &&
        mbx_wait_any(&CORE(0x1020), 0x10000u, WAIT_US) != 0)
        return 0;

    return 1;
}

static void mbx_mmu_invalidate_tlb(void)
{
    if (gIsNanoEmu) {
        CORE(0x1020) |= 0x100u;
        mbx_dsb();
        return;
    }
    /* Real S5L8740 silicon: toggle bit 0 to flush TLB cleanly */
    CORE(0x1020) &= ~1u;
    mbx_dsb();
    (void)mbx_wait_until(&CORE(0x1020), 0x10000u, 0, 2000u);
    CORE(0x1020) |= 1u;
    mbx_dsb();
    (void)mbx_wait_until(&CORE(0x1020), 0x10000u, 0, 2000u);
}

static int mbx_init_param_allocator(int full_zero)
{
    if (full_zero) {
        memset(gBufs.param_va, 0, N31_MBX_PARAM_PAGES * 4096u);
        memset(gBufs.aux_va, 0, N31_MBX_AUX_PAGES * 4096u);
        memcpy(gBufs.param_va, gParamTemplate, sizeof(gParamTemplate));
        n31_mbx_dcache_clean_inv_all();
    } else {
        /* Only template page 0 (4 KiB) + aux workspace (16 KiB) need re-init on routine re-arm */
        memset(gBufs.param_va, 0, 4096u);
        memset(gBufs.aux_va, 0, N31_MBX_AUX_PAGES * 4096u);
        memcpy(gBufs.param_va, gParamTemplate, sizeof(gParamTemplate));
        n31_mbx_dcache_clean_inv(gBufs.param_va, 4096u);
        n31_mbx_dcache_clean_inv(gBufs.aux_va, N31_MBX_AUX_PAGES * 4096u);
    }

    uint32_t first_page = (N31_MBX_PARAM_GPU_VA >> 12) + 1u;
    uint32_t last_page = first_page + N31_MBX_PARAM_DATA_PAGES;

    CORE(0x134) = 0x40u;
    CORE(0x824) = N31_MBX_AUX_GPU_VA;
    CORE(0x828) = first_page;
    CORE(0x82c) = last_page;
    CORE(0x838) = 1u;
    CORE(0x83c) = N31_MBX_PARAM_GPU_VA;
    mbx_dsb();
    CORE(0x6d8) = 0x09000000u;
    mbx_dsb();

    int ok = (mbx_wait_any(&CORE(0x12c), 0x40u, WAIT_US) == 0);
    CORE(0x134) = 0x40u;
    mbx_dsb();
    return ok;
}

static void mbx_init_pb_regions(uint32_t nx, uint32_t ny)
{
    uint32_t ntiles = nx * ny;
    if (ntiles > 2048u) ntiles = 2048u;
    /* Only zero+init the active tile pointer table + region array (not all 64 KiB if smaller) */
    uint32_t tbl_bytes = ntiles * 4u;
    if (tbl_bytes > N31_MBX_SCENE_OFFSET) tbl_bytes = N31_MBX_SCENE_OFFSET;
    memset(gBufs.pb_va, 0, tbl_bytes);
    uint32_t reg_bytes = ntiles * 8u;
    if (N31_MBX_SCENE_OFFSET + reg_bytes > N31_MBX_PB_PAGES * 4096u)
        reg_bytes = N31_MBX_PB_PAGES * 4096u - N31_MBX_SCENE_OFFSET;
    uint32_t *reg = &gBufs.pb_va[N31_MBX_SCENE_OFFSET / 4u];
    for (uint32_t i = 0; i < reg_bytes / 8u; ++i) {
        reg[2u * i] = 0x22000000u;
        reg[2u * i + 1u] = 0u;
    }
    n31_mbx_dcache_clean_inv(gBufs.pb_va, tbl_bytes);
    n31_mbx_dcache_clean_inv(reg, reg_bytes);
}

/* reset_mode: 0 = no reset (initial boot after power-wake reset),
 *             1 = fast periodic re-arm (~200 us),
 *             2 = full error recovery reset (~16 ms). */
static int mbx_core_reinit(int reset_mode)
{
    if (reset_mode == 2) {
        mbx_reset(500u, 16u);
    } else if (reset_mode == 1) {
        mbx_reset(100u, 4u);
    }
    CORE(0x85c) = 0x80u;
    CORE(0x134) = 0xffffu;
    CORE(0x130) = 0x8775u;
    mbx_init_pb_regions(40u, 36u);

    if (!mbx_mmu_enable()) {
        IOLog("N31MBX: MMU enable failed (r1020=0x%08x)\n", CORE(0x1020));
        return 0;
    }
    if (!mbx_init_param_allocator(reset_mode != 1)) {
        IOLog("N31MBX: param allocator init failed (r12c=0x%08x)\n", CORE(0x12c));
        return 0;
    }
    if (!mbx_ctx_init()) {
        IOLog("N31MBX: ctx_init failed (r12c=0x%08x)\n", CORE(0x12c));
        return 0;
    }
    gPfxPending = 1;
    gLastRegionWord = 0;
    gScenesSinceRearm = 0;
    return 1;
}

static int mbx_fifo_push_block(const uint32_t *w, uint32_t n);
static int mbx_wait_status(uint32_t bits, uint32_t timeout_us, uint32_t extra_ack_bits);

int n31_mbx_hw_init(const struct n31_mbx_hw_buffers *bufs)
{
    if (!bufs || !bufs->pt_va || !bufs->pb_va || !bufs->aux_va || !bufs->param_va)
        return 0;

    gBufs = *bufs;
    if (!gCoreBase) gCoreBase = ml_io_map(N31_MBX_CORE_PHYS, 0x4000u);
    if (!gFifoBase) gFifoBase = ml_io_map(N31_MBX_TA_FIFO_PHYS, 0x4000u);
    if (!gBellBase) gBellBase = ml_io_map(N31_MBX_DOORBELL_PHYS, 0x4000u);
    if (!gPscBase)  gPscBase  = ml_io_map(N31_MBX_PSC_PHYS, 0x1000u);
    if (!gClkBase)  gClkBase  = ml_io_map(N31_MBX_CLKCON_PHYS, 0x1000u);
    if (!gUsecBase) gUsecBase = ml_io_map(N31_MBX_USEC_PHYS, 0x1000u);

    if (!gCoreBase || !gFifoBase || !gBellBase || !gPscBase || !gClkBase || !gUsecBase) {
        IOLog("N31MBX: ml_io_map failed\n");
        return 0;
    }

    mbx_probe_dcache();
    mbx_power_wake();

    uint32_t id = 0, rev = 0;
    int ok = mbx_identify(&id, &rev);
    for (uint32_t i = 0, us = 500u; i < 3; ++i, us *= 4u) {
        mbx_reset(us, i ? 1u : 16u);
        if (mbx_identify(&id, &rev)) { ok = 1; break; }
    }
    if (!ok) {
        IOLog("N31MBX: identify failed (id=0x%08x rev=0x%08x clk58=0x%08x clk68=0x%08x psc14=0x%08x)\n",
              id, rev, CLK(0x58), CLK(0x68), PSC(0x14));
        return 0;
    }

    /* Populate static MBX MMU mappings (page 0 reserved, PB, AUX, PARAM) */
    memset(gBufs.pt_va, 0, N31_MBX_TOTAL_PAGES * sizeof(uint32_t));
    memset(gVaBitmap, 0, sizeof(gVaBitmap));
    for (uint32_t p = 0; p < N31_MBX_DYN_FIRST_PAGE; ++p) {
        gVaBitmap[p >> 5] |= (1u << (p & 31u));
    }

    for (uint32_t i = 0; i < N31_MBX_PB_PAGES; ++i)
        gBufs.pt_va[(N31_MBX_PB_GPU_VA >> 12) + i] = gBufs.pb_pa[i] & ~0xfffu;
    for (uint32_t i = 0; i < N31_MBX_AUX_PAGES; ++i)
        gBufs.pt_va[(N31_MBX_AUX_GPU_VA >> 12) + i] = gBufs.aux_pa[i] & ~0xfffu;
    for (uint32_t i = 0; i < N31_MBX_PARAM_PAGES; ++i)
        gBufs.pt_va[(N31_MBX_PARAM_GPU_VA >> 12) + i] = gBufs.param_pa[i] & ~0xfffu;

    n31_mbx_dcache_clean(gBufs.pt_va, N31_MBX_TOTAL_PAGES * sizeof(uint32_t));

    if (!mbx_core_reinit(0))
        return 0;

    /* NanoEmu sets full 32-bit 0xb105f00d at +0xff0; real S5L8740 silicon reads 0x00010001. */
    gIsNanoEmu = (CORE(0xff0) == 0xb105f00du);
    if (gIsNanoEmu) gPfxPending = 0;

    gHwReady = 1;
    IOLog("N31MBX: PowerVR MBX Lite ready (id=0x%08x rev=0x%08x mmu=0x%08x pt0=0x%08x clk1c=0x%08x emu=%d)\n",
          id, rev, CORE(0x1020), gBufs.pt_pa[0], CLK(0x1c), gIsNanoEmu);
    return 1;
}

static int gIspInFlight = 0;
static int gMbxTlbDirty = 0;

uint32_t n31_mbx_mmu_alloc_and_map(const uint32_t *phys_pages, uint32_t npages)
{
    if (!gHwReady || !phys_pages || npages == 0 || npages > (N31_MBX_TOTAL_PAGES - N31_MBX_DYN_FIRST_PAGE))
        return 0;

    uint32_t run = 0;
    uint32_t start = N31_MBX_DYN_FIRST_PAGE;
    for (uint32_t p = N31_MBX_DYN_FIRST_PAGE; p < N31_MBX_TOTAL_PAGES; ++p) {
        if (gVaBitmap[p >> 5] & (1u << (p & 31u))) {
            run = 0;
            start = p + 1u;
        } else {
            if (++run == npages) {
                for (uint32_t k = 0; k < npages; ++k) {
                    uint32_t idx = start + k;
                    gVaBitmap[idx >> 5] |= (1u << (idx & 31u));
                    gBufs.pt_va[idx] = phys_pages[k] & ~0xfffu;
                }
                n31_mbx_dcache_clean(&gBufs.pt_va[start], npages * sizeof(uint32_t));
                /* Never toggle CORE(0x1020) MMU enable bit while ISP is in flight!
                 * Newly mapped VA pages are not referenced by the in-flight ISP, so
                 * deferring TLB invalidation until the next scene kick is 100% safe
                 * and prevents mid-animation stalls during folder open / app launch. */
                if (gIspInFlight) {
                    gMbxTlbDirty = 1;
                } else {
                    mbx_mmu_invalidate_tlb();
                    gMbxTlbDirty = 0;
                }
                return start << 12;
            }
        }
    }
    return 0;
}

void n31_mbx_mmu_unmap_and_free(uint32_t gpu_va, uint32_t npages)
{
    if (!gHwReady || !gpu_va || npages == 0) return;
    uint32_t start = gpu_va >> 12;
    if (start < N31_MBX_DYN_FIRST_PAGE || start + npages > N31_MBX_TOTAL_PAGES) return;
    for (uint32_t k = 0; k < npages; ++k) {
        uint32_t idx = start + k;
        gVaBitmap[idx >> 5] &= ~(1u << (idx & 31u));
        gBufs.pt_va[idx] = 0;
    }
    n31_mbx_dcache_clean(&gBufs.pt_va[start], npages * sizeof(uint32_t));
    if (gIspInFlight) {
        gMbxTlbDirty = 1;
    } else {
        mbx_mmu_invalidate_tlb();
        gMbxTlbDirty = 0;
    }
}

/* Compute vertex size in 32-bit words from MBX vertex format word (8 nibbles). */
static uint32_t mbx_vtx_words_from_fmt(uint32_t fmt)
{
    /* Nibbles 0x0..0x8 = float/byte/short/ubyte, 0x9..0xC = 1D..4D 16.16 fixed-point */
    static const uint8_t sz[16] = {
        0, 1, 2, 3, 4, 1, 1, 1, 2, 1, 2, 3, 4, 0, 0, 0
    };
    uint32_t total = 0;
    for (uint32_t s = 0; s < 8; ++s) {
        total += sz[(fmt >> (4u * s)) & 0xfu];
    }
    return total ? total : 4u;
}

static inline uint32_t mbx_popcount16(uint32_t x)
{
    uint32_t c = 0;
    x &= 0xffffu;
    while (x) { x &= (x - 1u); ++c; }
    return c;
}

static uint32_t gFifoFree = 0;

static inline int mbx_fifo_refill(void)
{
    uint32_t t0 = 0;
    for (uint32_t spins = 0; spins < WAIT_US * 64u; ++spins) {
        uint32_t st = CORE(0x12c);
        if (st & OVERFLOW_BIT) return -2;
        uint32_t occ = (st >> 16) & 0xffu;
        if (occ < 0x74u) {
            gFifoFree = 0x74u - occ;
            return 0;
        }
        if (!spins) t0 = USEC;
        else if ((uint32_t)(USEC - t0) >= WAIT_US) break;
    }
    return -3;
}

static inline int mbx_fifo_push(uint32_t word)
{
    if (gFifoFree == 0u) {
        int r = mbx_fifo_refill();
        if (r != 0) return r;
    }
    TA_FIFO = word;
    --gFifoFree;
    return 0;
}

static int mbx_fifo_push_block(const uint32_t *w, uint32_t n)
{
    uint32_t i = 0;
    while (i < n) {
        if (gFifoFree == 0u) {
            int r = mbx_fifo_refill();
            if (r != 0) return r;
        }
        uint32_t take = n - i;
        if (take > gFifoFree) take = gFifoFree;
        for (uint32_t k = 0; k < take; ++k) {
            TA_FIFO = w[i + k];
        }
        gFifoFree -= take;
        i += take;
    }
    return 0;
}

static int mbx_wait_status(uint32_t bits, uint32_t timeout_us, uint32_t extra_ack_bits)
{
    uint32_t t0 = USEC;
    int r = -1;
    uint32_t st = 0;
    int use_irq = (!gIsNanoEmu && bits == JOB_DONE) ? 1 : 0;

    if (use_irq) {
        for (;;) {
            boolean_t prev = ml_set_interrupts_enabled(FALSE);
            st = CORE(0x12c);
            if (st & OVERFLOW_BIT) {
                n31_vic1_disable_irq(21u);
                ml_set_interrupts_enabled(prev);
                r = -10;
                break;
            }
            if ((st & bits) == bits) {
                n31_vic1_disable_irq(21u);
                ml_set_interrupts_enabled(prev);
                r = 0;
                break;
            }
            if ((uint32_t)(USEC - t0) >= timeout_us) {
                n31_vic1_disable_irq(21u);
                ml_set_interrupts_enabled(prev);
                r = -8;
                break;
            }
            uint32_t irq_before = gMbxIrqCount;
            assert_wait_timeout((event_t)&gMbxWaitChan, THREAD_UNINT, 50000u, 1000u);
            n31_vic1_enable_irq(21u);
            ml_set_interrupts_enabled(prev);
            wait_result_t wr = thread_block(THREAD_CONTINUE_NULL);
            n31_vic1_disable_irq(21u);
            if (wr == THREAD_AWAKENED || gMbxIrqCount != irq_before)
                ++gMbxIrqWakes;
            else
                ++gMbxPollWakes;
        }
    } else {
        for (uint32_t spins = 0; ; ++spins) {
            st = CORE(0x12c);
            if (st & OVERFLOW_BIT) { r = -10; break; }
            if ((st & bits) == bits) { r = 0; break; }
            if ((uint32_t)(USEC - t0) >= timeout_us || spins >= timeout_us * 64u) {
                r = -8;
                break;
            }
        }
    }
    if (r == 0 && extra_ack_bits && (st & extra_ack_bits) != extra_ack_bits) {
        uint32_t t1 = USEC;
        for (uint32_t s = 0; s < 2000u * 64u && (uint32_t)(USEC - t1) < 2000u; ++s) {
            if ((CORE(0x12c) & extra_ack_bits) == extra_ack_bits) break;
        }
        gMbxExtraAckUs += (uint32_t)(USEC - t1);
    }
    if (extra_ack_bits) {
        CORE(0x134) = 0x0cu;
        CORE(0x134) = 0x40u;
    }
    CORE(0x134) = 0xffffu;
    mbx_dsb();
    return r;
}

static struct {
    uint32_t t_isp0;
    uint32_t irq_before_isp;
    uint32_t ta_us;
    uint32_t dst;
    uint32_t stride;
    uint32_t mode;
    uint32_t grid;
    uint32_t clip0;
    uint32_t clip1;
    uint32_t reg0;
    uint32_t reg1;
    uint32_t nz;
    uint32_t raw_bg;
    uint32_t nx;
    uint32_t ny;
    uint32_t pushed;
    uint32_t bells;
    uint32_t cc50, cc64, cc68, cc70;
    uint8_t  used_preserve;
} gIspMeta;

int n31_mbx_wait_isp(void)
{
    if (!gIspInFlight) return 0;
    gIspInFlight = 0;

    uint32_t t_wait0 = USEC;
    int isp_r = mbx_wait_status(JOB_DONE, WAIT_ISP_US, 0x08u);
    uint32_t t_isp_end = USEC;
    uint32_t isp_us = (uint32_t)(t_isp_end - gIspMeta.t_isp0);
    int got_irq = (gMbxIrqCount != gIspMeta.irq_before_isp);
    uint32_t hw_isp_us = got_irq
                             ? (uint32_t)(gMbxIrqTime - gIspMeta.t_isp0)
                             : isp_us;
    if (isp_r != 0) {
        ++gScenesFail;
        IOLog("N31MBX: ISP wait timeout r=%d(%uus) st=0x%08x dst=0x%08x stride=%u mode=0x%x grid=0x%08x clip=%08x/%08x reg0=%08x/%08x nz=%u cc50=%08x cc64=%08x cc68=%08x cc70=%08x\n",
              isp_r, isp_us, CORE(0x12c), gIspMeta.dst, gIspMeta.stride, gIspMeta.mode, gIspMeta.grid,
              gIspMeta.clip0, gIspMeta.clip1, gIspMeta.reg0, gIspMeta.reg1, gIspMeta.nz,
              gIspMeta.cc50, gIspMeta.cc64, gIspMeta.cc68, gIspMeta.cc70);
        mbx_core_reinit(2);
        return isp_r;
    }

    ++gScenesOk;
    ++gScenesSinceRearm;
    static uint32_t gPerfN = 0, gPerfTaUs = 0, gPerfIspUs = 0, gPerfHwIspUs = 0, gPerfT0 = 0;
    static uint32_t gPerfSlowWake = 0, gPerfMaxWakeUs = 0, gPerfPreserve = 0;
    if (gPerfN == 0) gPerfT0 = USEC;
    gPerfTaUs += gIspMeta.ta_us;
    gPerfIspUs += isp_us;
    gPerfHwIspUs += hw_isp_us;
    if (gIspMeta.used_preserve) ++gPerfPreserve;
    uint32_t wake_us = (got_irq && (int32_t)(gMbxIrqTime - t_wait0) >= 0 && t_isp_end > gMbxIrqTime)
                           ? (uint32_t)(t_isp_end - gMbxIrqTime)
                           : 0u;
    if (wake_us > 1000u) ++gPerfSlowWake;
    if (wake_us > gPerfMaxWakeUs) gPerfMaxWakeUs = wake_us;
    if (++gPerfN >= 120u) {
        uint32_t dt_ms = (uint32_t)(USEC - gPerfT0) / 1000u;
        uint32_t sps = dt_ms ? (120000u / dt_ms) : 0u;
        IOLog("N31MBX: perf #%u avg_ta=%uus avg_hw_isp=%uus avg_isp=%uus pq=%u slow_wake=%u(max=%uus) extra=%uus ist=0x%x rearms=%u(fast=%u) fail=%u irq=%u/%u\n",
              gScenesOk, gPerfTaUs / gPerfN, gPerfHwIspUs / gPerfN, gPerfIspUs / gPerfN, gPerfPreserve,
              gPerfSlowWake, gPerfMaxWakeUs, gMbxExtraAckUs / gPerfN, gMbxIrqSt,
              gRearms, gMbxFastRearms, gScenesFail, gMbxIrqWakes, gMbxPollWakes);
        gMbxExtraAckUs = 0;
        gPerfN = 0;
        gPerfTaUs = 0;
        gPerfIspUs = 0;
        gPerfHwIspUs = 0;
        gPerfPreserve = 0;
        gPerfSlowWake = 0;
        gPerfMaxWakeUs = 0;
        (void)sps;
    }
    if (gLogScenes < 6u) {
        ++gLogScenes;
        IOLog("N31MBX: scene #%u OK ta=%uus hw_isp=%uus dst=0x%08x stride=%u mode=0x%x bg=0x%08x clip=%ux%u grid=%ux%u ta_w=%u bells=%u\n",
              gScenesOk, gIspMeta.ta_us, hw_isp_us, gIspMeta.dst, gIspMeta.stride, gIspMeta.mode, gIspMeta.raw_bg,
              (gIspMeta.clip0 >> 16) + 1u, (gIspMeta.clip1 >> 16) + 1u,
              gIspMeta.nx, gIspMeta.ny, gIspMeta.pushed, gIspMeta.bells);
    }
    return 0;
}

/* Integer-only IEEE-754 float32 conversion: returns float32 bits of (n / (1 << shift)).
 * Zero VFP instructions (safe inside XNU kernel). */
static uint32_t mbx_u32_to_f32_div_pow2(uint32_t n, uint32_t shift)
{
    if (n == 0u) return 0u;
    uint32_t k = 31u - (uint32_t)__builtin_clz(n);
    int32_t exp = 127 + (int32_t)k - (int32_t)shift;
    if (exp <= 0) return 0u;
    if (exp >= 255) return 0x7f800000u;
    uint32_t mant = (k <= 23u) ? ((n << (23u - k)) & 0x7fffffu)
                               : ((n >> (k - 23u)) & 0x7fffffu);
    return ((uint32_t)exp << 23) | mant;
}

/* Emit a full-screen textured screen-space passthrough quad into TA FIFO0 to preserve
 * existing color buffer contents on mid-frame FBO resumes (preserve_color == 1).
 * Uses a constant-free screen-space passthrough vertex program (slots 0x7d..0x80, zero
 * VGP constants, zero viewport clobber) and tile-local read-before-writeback of dst.
 * Works identically on real S5L8740 PowerVR MBX Lite silicon and NanoEmu. */
static int mbx_emit_preserve_quad(const uint32_t *cc, uint32_t region_word,
                                  uint32_t *pushed_io, uint32_t *bells_io)
{
    uint32_t dst = cc[0x18 / 4];
    uint32_t stride = cc[0x1c / 4] & 0xffffu;
    uint32_t w = ((cc[0x20 / 4] >> 16) & 0xffffu) + 1u;
    uint32_t h = ((cc[0x24 / 4] >> 16) & 0xffffu) + 1u;
    uint32_t raw_mode = cc[0x14 / 4];
    uint32_t pbe_fmt = raw_mode & 7u;
    int pbe_twiddled = (raw_mode & (1u << 20)) != 0u;

    if (!dst || !w || !h) return 0;

    uint32_t fmt_lin;
    switch (pbe_fmt) {
    case 6u: fmt_lin = 0x18u; break; /* ARGB8888 (32 bpp) */
    case 1u: fmt_lin = 0x04u; break; /* RGB565   (16 bpp) */
    case 2u: fmt_lin = 0x08u; break; /* ARGB4444 (16 bpp) */
    case 3u: fmt_lin = 0x00u; break; /* ARGB1555 (16 bpp) */
    default: return 0;
    }

    /* PBE CORE(0x660) stride is always in 32-bit words, whereas MBX strided linear
     * texture words (tw0/tw1) encode stride in 8-texel units: for 16-bit surfaces
     * (RGB565/ARGB4444/ARGB1555) there are 2 texels per 32-bit word! Passing raw
     * PBE stride=120 for 240px RGB565 caused 1-frame repeated-texture corruption on
     * iOS 4.2.1 & 4.3.5 (folder open, page swipe, VC push, Voice Memos). */
    uint32_t tex_stride = (pbe_fmt == 6u) ? stride : (stride * 2u);
    if (!pbe_twiddled && (tex_stride < 8u || (tex_stride & 7u) != 0u)) return 0;

    uint32_t lw = 3u, lh = 3u;
    uint32_t tw0, tw1;
    if (pbe_twiddled) {
        lw = ((raw_mode >> 21) & 0xfu) + 3u;
        int dh = (int)((raw_mode >> 25) & 0xfu);
        if (dh >= 8) dh -= 16;
        if (4 + dh < 3) return 0;
        lh = (uint32_t)(4 + dh);
        if (lw > 11u || lh > 11u) return 0;
        tw0 = 0xa0000000u | ((lw - 3u) << 24) | ((lh - 3u) << 20) |
              ((fmt_lin | 1u) << 12) | 0x00000600u;
        tw1 = 0x12000000u | ((dst >> 7) & 0x3ffffu);
    } else {
        while (lw < 11u && (1u << lw) < w) ++lw;
        while (lh < 11u && (1u << lh) < h) ++lh;
        tw0 = 0xa0000000u | ((lw - 3u) << 24) | ((lh - 3u) << 20) |
              (fmt_lin << 12) | ((tex_stride >> 3) & 1u);
        tw1 = 0x0e000000u | (((tex_stride >> 4) & 0x7fu) << 18) | ((dst >> 7) & 0x3ffffu);
    }
    uint32_t tw2 = 0xd6087610u;

    uint32_t fw = mbx_u32_to_f32_div_pow2(w, 0u);
    uint32_t fh = mbx_u32_to_f32_div_pow2(h, 0u);
    uint32_t fu = mbx_u32_to_f32_div_pow2(w, lw);
    uint32_t fv = mbx_u32_to_f32_div_pow2(h, lh);

    /* Ensure VGP Section 14 (0x7d..0x80) holds the constant-free passthrough
     * vertex program (o0=v0, o1=v2.bgra, o3=v3, o4=v4) before emitting the quad. */
    static const uint32_t kPassSec14[] = {
        0x80004000u, 0x0080807du, 0x907d0080u,
        0xe4e4e401u, 0x03c00000u,
        0xe4e4c601u, 0x07c00002u,
        0xe4e4e401u, 0x0fc00003u,
        0xe4e4e401u, 0x13c00004u,
    };
    uint32_t quad[] = {
        /* b0=TSP, b1=ISP(alpha=ALWAYS), b2=TEX0(3w), b4=region, b5=vtxfmt, b6=0 */
        0x10000077u,
        0x22620e80u,
        0xe0000000u,
        tw0, tw1, tw2,
        region_word,
        0x00002503u,
        0x00000000u,
        /* Triangle strip (no cull), passthrough VGP section 14 (bit 30 = 0) */
        0x40000000u, 0xb00e4000u,
        /* v0: (0, 0, 1.0), white, (0, 0) */
        0x00000000u, 0x00000000u, 0x3f800000u, 0xffffffffu, 0x00000000u, 0x00000000u,
        /* v1: (w, 0, 1.0), white, (w/tw, 0) */
        fw,          0x00000000u, 0x3f800000u, 0xffffffffu, fu,          0x00000000u,
        /* v2: (0, h, 1.0), white, (0, h/th) */
        0x00000000u, fh,          0x3f800000u, 0xffffffffu, 0x00000000u, fv,
        /* v3: (w, h, 1.0), white, (w/tw, h/th) */
        fw,          fh,          0x3f800000u, 0xffffffffu, fu,          fv,
    };

    int err = mbx_fifo_push_block(kPassSec14, sizeof(kPassSec14) / 4u);
    if (!err) {
        *pushed_io += (uint32_t)(sizeof(kPassSec14) / 4u);
        if (gIsNanoEmu) {
            mbx_dsb();
            DOORBELL = 1u;
            mbx_dsb();
            ++(*bells_io);
        }
        err = mbx_fifo_push_block(quad, sizeof(quad) / 4u);
    }
    if (!err) {
        *pushed_io += (uint32_t)(sizeof(quad) / 4u);
        mbx_dsb();
        DOORBELL = 1u;
        mbx_dsb();
        ++(*bells_io);
    }
    return err;
}

int n31_mbx_kick_gles_scene(const uint32_t *cc,
                            const uint32_t *ta_words,
                            uint32_t ta_nwords)
{
    if (!gHwReady || !cc || !ta_words) return -1;
    if (gIspInFlight) (void)n31_mbx_wait_isp();
    if (gMbxTlbDirty) {
        mbx_mmu_invalidate_tlb();
        gMbxTlbDirty = 0;
    }

    /* Re-arm parameter allocator periodically while GPU is idle.
     * Try reset-free param re-arm first (~20 us, preserves ALL MBXGLEngine VGP shaders
     * and constants in hardware!); fall back to full core reinit only if needed. */
    if (!gPfxPending && gScenesSinceRearm >= MBX_REARM_EVERY_SCENES) {
        ++gRearms;
        if (mbx_init_param_allocator(0)) {
            ++gMbxFastRearms;
            gScenesSinceRearm = 0;
        } else if (!mbx_core_reinit(2)) {
            ++gScenesFail;
            return -12;
        }
    }

    uint32_t grid = cc[0x7c / 4];
    uint32_t nx = (grid & 0x3ffu) + 1u;
    uint32_t ny = ((grid >> 16) & 0x3ffu) + 1u;
    if (nx == 0 || ny == 0 || nx * ny > 2048u) {
        /* Fallback to clip bounds if grid wasn't populated (8x16 tiles) */
        uint32_t w = (cc[0x3c / 4] >> 16);
        uint32_t h = (cc[0x40 / 4] >> 16);
        if (!w) w = 320u;
        if (!h) h = 576u;
        nx = (w + 7u) / 8u;
        ny = (h + 15u) / 16u;
        grid = ((ny - 1u) << 16) | (nx - 1u);
    }
    uint32_t ntiles = nx * ny;
    /* Block 4 tile region clip word for S5L8740 (0x2003801a for 30x27):
     * bit 29 = 1, [23:14] = (nx_16 - 1), [9:0] = (ny - 1) where nx_16 = (nx + 1) / 2. */
    uint32_t nx16 = (nx + 1u) >> 1;
    if (!nx16) nx16 = 1u;
    uint32_t region_word = 0x20000000u | (((nx16 - 1u) & 0x3ffu) << 14) | ((ny - 1u) & 0x3ffu);

    CORE(0x134) = 0xffffu;
    gFifoFree = 0;
    mbx_init_pb_regions(nx, ny);

    if (gPfxPending && !gIsNanoEmu) {
        gPfxPending = 0;
        uint32_t pfx_len = sizeof(gMbxPrefix) / 4u;
        int pr = mbx_fifo_push(gMbxPrefix[0]);
        if (!pr) pr = mbx_fifo_push(region_word);
        if (!pr && pfx_len > 2u) pr = mbx_fifo_push_block(&gMbxPrefix[2], pfx_len - 2u);
        if (pr != 0) {
            ++gScenesFail;
            return pr;
        }
        gLastRegionWord = region_word;
        mbx_dsb();
    } else if (!gPfxPending) {
        mbx_wake();
        mbx_wake();
        if (!mbx_ctx_init()) {
            /* Attempt one recovery reset */
            ++gRearms;
            if (!mbx_core_reinit(2)) {
                ++gScenesFail;
                return -5;
            }
            if (!gIsNanoEmu) {
                gPfxPending = 0;
                uint32_t pfx_len = sizeof(gMbxPrefix) / 4u;
                int pr = mbx_fifo_push(gMbxPrefix[0]);
                if (!pr) pr = mbx_fifo_push(region_word);
                if (!pr && pfx_len > 2u) pr = mbx_fifo_push_block(&gMbxPrefix[2], pfx_len - 2u);
                if (pr != 0) {
                    ++gScenesFail;
                    return -5;
                }
                gLastRegionWord = region_word;
            }
        }
    } else {
        gPfxPending = 0;
    }

    mbx_wake();

    /* Configure TA registers from MBXGLEngine cc[] header */
    uint32_t ta_cfg = cc[0x4c / 4];
    if (!ta_cfg) {
        ta_cfg = 0x000000e1u | (((nx - 1u) << 19) & 0x07f00000u) | ((ny - 1u) << 10);
    }
    ta_cfg &= ~0x00040000u; /* Clear bit 18 as required on S5L8740 */
    CORE(0x85c) = (ta_cfg & ~0x388u) | (CORE(0x85c) & 0x388u) | 0x80u;
    CORE(0x840) = N31_MBX_PB_GPU_VA;
    CORE(0x844) = N31_MBX_SCENE_GPU_VA;
    CORE(0x84c) = cc[0x3c / 4];
    CORE(0x850) = cc[0x40 / 4];
    CORE(0x854) = cc[0x44 / 4] ? cc[0x44 / 4] : 0x3727c5acu;
    CORE(0x858) = cc[0x48 / 4] ? cc[0x48 / 4] : 0x3727c5acu;
    mbx_dsb();

    /* Kick TA */
    gFifoFree = 0;
    CORE(0x800) = 1u;
    mbx_dsb();

    /* Stateful TA FIFO stream feeder:
     * MBXGLEngine (iPod2,1 S5L8720) emits primitive bit 27 (0x08000000) with
     * inline per-vertex control tags in the stream:
     *   0x00000000 = vertex follows (strip tag, push next vtx_words raw words)
     *   0x00000002 = strip restart (ring DOORBELL = 1, re-emit prim+ctrl w/o bit 27)
     *   0x00000003 = end of draw segment (ring DOORBELL = 1)
     *   0xf0000000 = end of scene (ring DOORBELL = 1 if in_draw, push EOL)
     * Clearing bit 27 on primitive words translates cleanly into the
     * S5L8740 segment-doorbell wire format. */
    uint32_t i = 0;
    uint32_t vtx_words = 4u;
    uint32_t last_hdr[3] = {0, 0, 0};
    uint32_t last_hdr_n = 0;
    int in_draw = 0;
    uint32_t vtx_rem = 0;
    int seen_eol = 0;
    uint32_t bells = 0;
    uint32_t pushed = 0;
    int err = 0;

    /* Preserve existing color buffer on mid-frame FBO resumes (cc[0x8c] bit 1 == 0)
     * by emitting a full-screen textured passthrough quad sampling dst before the
     * scene's own geometry. Setting bit 17 in background parameter word 4 without
     * background plane geometry renders solid white on real S5L8740 silicon, whereas
     * sampling dst via a TA quad works identically on real hardware and NanoEmu. */
    int preserve_color = ((cc[0x8c / 4] & 0x2u) == 0u) && (cc[0x0c / 4] != 0u) && (cc[0x10 / 4] != 0u);
    if (preserve_color) {
        static uint32_t presLogs = 0;
        if (presLogs++ < 6u) {
            IOLog("N31MBX: preserve quad #%u dst=0x%08x stride=%u mode=0x%08x clip=%ux%u ta0=0x%08x\n",
                  presLogs, cc[0x18 / 4], cc[0x1c / 4], cc[0x14 / 4],
                  ((cc[0x20 / 4] >> 16) & 0xffffu) + 1u,
                  ((cc[0x24 / 4] >> 16) & 0xffffu) + 1u,
                  ta_nwords ? ta_words[0] : 0u);
        }
        err = mbx_emit_preserve_quad(cc, region_word, &pushed, &bells);
        if (!err) gLastRegionWord = region_word;
    } else if (!gIsNanoEmu && region_word != gLastRegionWord) {
        /* Update TA region clip when render target dimensions change (e.g. offscreen FBO <-> FB). */
        uint32_t reg_pkt[2] = { 0x10000010u, region_word };
        err = mbx_fifo_push_block(reg_pkt, 2u);
        if (!err) {
            pushed += 2u;
            gLastRegionWord = region_word;
        }
    }

    while (i < ta_nwords && !err) {
        uint32_t w = ta_words[i];

        if (in_draw) {
            if (vtx_rem == 0) {
                if (w == 0x00000000u) {
                    vtx_rem = vtx_words;
                    ++i;
                    continue;
                } else if (w == 0x00000002u) {
                    /* End current strip via DOORBELL = 1, then start next strip ONLY if
                     * another vertex follows (MBXGLEngine can emit 0x2 right before 0x3/0xf0000000!). */
                    mbx_dsb();
                    DOORBELL = 1u;
                    mbx_dsb();
                    ++bells;
                    if (i + 1u < ta_nwords &&
                        ta_words[i + 1u] != 0x00000003u &&
                        ta_words[i + 1u] != 0xf0000000u) {
                        if (last_hdr_n > 0) {
                            err = mbx_fifo_push_block(last_hdr, last_hdr_n);
                            pushed += last_hdr_n;
                        }
                    } else {
                        in_draw = 0;
                    }
                    ++i;
                    continue;
                } else if (w == 0x00000003u) {
                    mbx_dsb();
                    DOORBELL = 1u;
                    mbx_dsb();
                    ++bells;
                    in_draw = 0;
                    ++i;
                    continue;
                } else if (w == 0xf0000000u) {
                    mbx_dsb();
                    DOORBELL = 1u;
                    mbx_dsb();
                    ++bells;
                    in_draw = 0;
                    err = mbx_fifo_push(w);
                    ++pushed;
                    seen_eol = 1;
                    ++i;
                    break;
                }
                /* Fallback if untagged vertex data */
                err = mbx_fifo_push(w);
                ++pushed;
                vtx_rem = (vtx_words > 1u) ? (vtx_words - 1u) : 0u;
                ++i;
            } else {
                uint32_t take = vtx_rem;
                if (i + take > ta_nwords) take = ta_nwords - i;
                err = mbx_fifo_push_block(&ta_words[i], take);
                pushed += take;
                vtx_rem -= take;
                i += take;
            }
            continue;
        }

        /* Command position */
        if (w == 0x00000002u || w == 0x00000003u) {
            mbx_dsb();
            DOORBELL = 1u;
            mbx_dsb();
            ++bells;
            ++i;
        } else if (w == 0xf0000000u) {
            err = mbx_fifo_push(w);
            ++pushed;
            seen_eol = 1;
            ++i;
            break;
        } else if ((w >> 28) == 0x8u) {
            /* VGP program upload: 1 + popcount(w & 0xffff), optionally followed by 0x90SS00EE + instructions */
            uint32_t ndesc = mbx_popcount16(w & 0xffffu);
            uint32_t take = 1u + ndesc;
            if (i + take > ta_nwords) take = ta_nwords - i;
            err = mbx_fifo_push_block(&ta_words[i], take);
            pushed += take;
            i += take;
            if (!err && i < ta_nwords && (ta_words[i] >> 28) == 0x9u) {
                uint32_t hdr = ta_words[i];
                uint32_t a = (hdr >> 16) & 0xfffu;
                uint32_t e = hdr & 0xfffu;
                uint32_t ninst = (e >= a) ? (2u * (e - a + 1u)) : 0u;
                uint32_t itake = 1u + ninst;
                if (i + itake > ta_nwords) itake = ta_nwords - i;
                err = mbx_fifo_push_block(&ta_words[i], itake);
                pushed += itake;
                i += itake;
            }
        } else if ((w >> 28) == 0x9u) {
            /* Standalone VGP instruction block: 1 + 2 * (e - a + 1) */
            uint32_t a = (w >> 16) & 0xfffu;
            uint32_t e = w & 0xfffu;
            uint32_t ninst = (e >= a) ? (2u * (e - a + 1u)) : 0u;
            uint32_t itake = 1u + ninst;
            if (i + itake > ta_nwords) itake = ta_nwords - i;
            err = mbx_fifo_push_block(&ta_words[i], itake);
            pushed += itake;
            i += itake;
        } else if ((w >> 24) == 0xa0u) {
            /* VGP constants: 1 + 4 * (e - a + 1) */
            uint32_t a = (w >> 16) & 0xffu;
            uint32_t e = w & 0xffu;
            uint32_t nc = (e >= a) ? (4u * (e - a + 1u)) : 0u;
            uint32_t take = 1u + nc;
            if (i + take > ta_nwords) take = ta_nwords - i;
            err = mbx_fifo_push_block(&ta_words[i], take);
            pushed += take;
            i += take;
        } else if ((w >> 28) == 0x1u) {
            /* Draw state header (bits 0..11, including vertex program words at bits 9..11) */
            uint32_t m = w & 0xfffu;
            err = mbx_fifo_push(w);
            ++pushed;
            ++i;
            for (uint32_t b = 0; b <= 11u && i < ta_nwords && !err; ++b) {
                if (!(m & (1u << b))) continue;
                uint32_t cnt = 1u;
                if (b == 2u || b == 3u) cnt = 3u;
                else if (b == 7u) cnt = 6u;
                if (b == 5u) vtx_words = mbx_vtx_words_from_fmt(ta_words[i]);
                if (b == 4u) {
                    if (ta_words[i] == 0x00000000u) {
                        /* Replace empty S5L8720 block 4 with S5L8740 tile region clip word */
                        err = mbx_fifo_push(region_word);
                        ++pushed;
                        ++i;
                        continue;
                    } else {
                        static uint32_t b4Logs = 0;
                        if (b4Logs++ < 16u)
                            IOLog("N31MBX: non-zero b4=0x%08x (reg=0x%08x scene=#%u bells=%u)\n",
                                  ta_words[i], region_word, gScenesOk + 1u, bells);
                    }
                }
                if (i + cnt > ta_nwords) cnt = ta_nwords - i;
                err = mbx_fifo_push_block(&ta_words[i], cnt);
                pushed += cnt;
                i += cnt;
            }
            /* If this was a state-only update (e.g. 0x10000010 followed by 0x8000xxxx
             * instead of a primitive), commit it on NanoEmu so it parses the following VGP cmd. */
            if (!err && gIsNanoEmu && i < ta_nwords) {
                uint32_t nt = ta_words[i] >> 28;
                if (nt != 0x4u && nt != 0x5u && nt != 0x6u && nt != 0x7u && nt != 0xeu) {
                    mbx_dsb();
                    DOORBELL = 1u;
                    mbx_dsb();
                    ++bells;
                }
            }
        } else if ((w >> 28) == 0x4u || (w >> 28) == 0x5u || (w >> 28) == 0x7u ||
                   (w >> 28) == 0x6u || (w >> 28) == 0xeu) {
            /* Primitive word (+ half-width for lines 0x6 / points 0xe) + control word.
             * Clear bit 27 (0x08000000) so real S5L8740 TA uses segment doorbells
             * instead of expecting inline vertex control tags in FIFO0. */
            uint32_t hdr_words = ((w >> 28) == 0x6u || (w >> 28) == 0xeu) ? 3u : 2u;
            if (i + hdr_words > ta_nwords) hdr_words = ta_nwords - i;
            last_hdr_n = hdr_words;
            for (uint32_t k = 0; k < hdr_words; ++k) {
                last_hdr[k] = (k == 0u) ? (ta_words[i] & ~0x08000000u) : ta_words[i + k];
            }
            err = mbx_fifo_push_block(last_hdr, hdr_words);
            pushed += hdr_words;
            i += hdr_words;
            in_draw = 1;
            vtx_rem = 0;
        } else {
            /* Unknown/passthrough command word */
            err = mbx_fifo_push(w);
            ++pushed;
            ++i;
        }
    }

    if (!err && !seen_eol) {
        if (in_draw) {
            mbx_dsb();
            DOORBELL = 1u;
            mbx_dsb();
            ++bells;
        }
        err = mbx_fifo_push(0xf0000000u);
        ++pushed;
    }

    if (err != 0) {
        ++gScenesFail;
        IOLog("N31MBX: TA FIFO push failed err=%d st=0x%08x pushed=%u bells=%u\n",
              err, CORE(0x12c), pushed, bells);
        mbx_core_reinit(2);
        return err;
    }

    /* Wake + wait TA RENDER_DONE (0x10) */
    uint32_t t_ta0 = USEC;
    mbx_wake();
    int ta_r = mbx_wait_status(RENDER_DONE, WAIT_TA_US, 0u);
    uint32_t ta_us = (uint32_t)(USEC - t_ta0);
    if (ta_r != 0) {
        ++gScenesFail;
        IOLog("N31MBX: TA wait timeout r=%d(%uus) st=0x%08x pushed=%u bells=%u nx=%u ny=%u r85c=0x%08x clip=%08x/%08x reg=0x%08x\n",
              ta_r, ta_us, CORE(0x12c), pushed, bells, nx, ny, CORE(0x85c), cc[0x3c / 4], cc[0x40 / 4], region_word);
        mbx_core_reinit(2);
        return ta_r;
    }

    /* Finalize region records after TA completion (invalidate only active region array!) */
    uint32_t reg_bytes = ntiles * 8u;
    if (N31_MBX_SCENE_OFFSET + reg_bytes > N31_MBX_PB_PAGES * 4096u)
        reg_bytes = N31_MBX_PB_PAGES * 4096u - N31_MBX_SCENE_OFFSET;
    uint32_t *reg_arr = &gBufs.pb_va[N31_MBX_SCENE_OFFSET / 4u];
    n31_mbx_dcache_inv(reg_arr, reg_bytes);
    uint32_t reg0_w0 = reg_arr[0u];
    uint32_t reg0_w1 = reg_arr[1u];
    uint32_t reg_nz_w1 = 0;
    uint32_t reg_cnt = reg_bytes / 8u;
    for (uint32_t t = 0; t < reg_cnt; ++t) {
        if (reg_arr[2u * t + 1u]) ++reg_nz_w1;
        reg_arr[2u * t] |= (t == reg_cnt - 1u) ? 0xc0000000u : 0x40000000u;
    }
    gN31MbxLastNzTiles = reg_nz_w1;
    gN31MbxLastReg0W0 = reg0_w0;
    gN31MbxLastReg0W1 = reg0_w1;
    gN31MbxLastBells = bells;
    n31_mbx_dcache_clean_inv(reg_arr, reg_bytes);

    /* Program ISP register list using RetailOS/S5L8740 values and order
     * (keep +0x644 zeroed; do not write +0x628). */
    uint32_t raw_mode = cc[0x14 / 4];
    uint32_t raw_bg = cc[0x60 / 4];
    static uint32_t bgModeLogs = 0;
    if ((raw_bg != 0u || (raw_mode != 0u && raw_mode != 0xeu)) && bgModeLogs < 16u) {
        ++bgModeLogs;
        IOLog("N31MBX: unusual scene #%u raw_mode=0x%08x raw_bg=0x%08x dst=0x%08x stride=%u clip=%ux%u\n",
              gScenesOk + 1u, raw_mode, raw_bg, cc[0x18 / 4], cc[0x1c / 4],
              (cc[0x20 / 4] >> 16) + 1u, (cc[0x24 / 4] >> 16) + 1u);
    }
    /* Preserve pixel backend format register 0x650 (0x1/0x9=RGB565 'L565', 0x2/0xa=ARGB4444,
     * 0x3/0xb=ARGB1555, 0x6/0xe=ARGB8888); never force 32-bpp 0xe onto 16-bpp RGB565 games! */
    uint32_t pixelbe_mode = (raw_mode == 0x6u) ? 0xeu : raw_mode;

    /* Keep ISP Background Object untextured (TEX=0, solid black) because mid-frame
     * color preservation is handled by mbx_emit_preserve_quad() above. */
    if (gBufs.param_va[4] != 0x02200e80u) {
        gBufs.param_va[4] = 0x02200e80u;
        gBufs.param_va[5] = 0u;
        gBufs.param_va[6] = 0u;
        gBufs.param_va[7] = 0u;
        n31_mbx_dcache_clean(gBufs.param_va, 32u);
    }

    if (!gIsNanoEmu) {
        CORE(0x6ec) = 0u;
    }
    CORE(0x608) = N31_MBX_SCENE_GPU_VA;
    CORE(0x610) = 0x00030000u;
    CORE(0x614) = 0x1e3ce508u;
    CORE(0x618) = 0x1e3ce508u;
    CORE(0x61c) = 0x00020007u;
    CORE(0x63c) = raw_bg;
    CORE(0x644) = 0u;
    CORE(0x648) = 1u;
    CORE(0x64c) = 0u;
    CORE(0x650) = pixelbe_mode;
    CORE(0x654) = cc[0x20 / 4];
    CORE(0x658) = cc[0x24 / 4];
    CORE(0x65c) = cc[0x18 / 4];
    CORE(0x660) = cc[0x1c / 4];
    CORE(0x674) = 0u;
    CORE(0x6d0) = 1u;
    CORE(0x6dc) = 0x3f800001u;
    CORE(0x860) = grid;
    CORE(0x60c) = N31_MBX_PARAM_GPU_VA;
    mbx_dsb();

    uint32_t t_isp0 = USEC;
    uint32_t irq_before_isp = gMbxIrqCount;
    gIspMeta.t_isp0 = t_isp0;
    gIspMeta.irq_before_isp = irq_before_isp;
    gIspMeta.ta_us = ta_us;
    gIspMeta.dst = cc[0x18 / 4];
    gIspMeta.stride = cc[0x1c / 4];
    gIspMeta.mode = pixelbe_mode;
    gIspMeta.grid = grid;
    gIspMeta.clip0 = cc[0x20 / 4];
    gIspMeta.clip1 = cc[0x24 / 4];
    gIspMeta.reg0 = reg0_w0;
    gIspMeta.reg1 = reg0_w1;
    gIspMeta.nz = reg_nz_w1;
    gIspMeta.raw_bg = raw_bg;
    gIspMeta.nx = nx;
    gIspMeta.ny = ny;
    gIspMeta.pushed = pushed;
    gIspMeta.bells = bells;
    gIspMeta.cc50 = cc[0x50 / 4];
    gIspMeta.cc64 = cc[0x64 / 4];
    gIspMeta.cc68 = cc[0x68 / 4];
    gIspMeta.cc70 = cc[0x70 / 4];
    gIspMeta.used_preserve = (uint8_t)(preserve_color ? 1u : 0u);
    gIspInFlight = 1;

    /* Kick ISP: NanoEmu renders on +0x6ec=0; real S5L8740 silicon kicks on +0x680=1.
     * Arm VIC1 IRQ 21 immediately on kick so n31_mbx_irq_wakeup() captures the exact
     * hardware ISP finish timestamp even when CPU overlaps next-frame prep! */
    if (gIsNanoEmu) {
        CORE(0x6ec) = 0u;
        mbx_dsb();
    } else {
        CORE(0x134) = 0xffffu;
        mbx_dsb();
        CORE(0x680) = 1u;
        mbx_dsb();
        n31_vic1_enable_irq(21u);
    }
    return 0;
}

int n31_mbx_exec_gles_scene(const uint32_t *cc,
                            const uint32_t *ta_words,
                            uint32_t ta_nwords)
{
    int r = n31_mbx_kick_gles_scene(cc, ta_words, ta_nwords);
    if (r != 0) return r;
    return n31_mbx_wait_isp();
}

void n31_mbx_hw_get_stats(uint32_t *scenes_ok, uint32_t *scenes_fail, uint32_t *rearms)
{
    if (scenes_ok) *scenes_ok = gScenesOk;
    if (scenes_fail) *scenes_fail = gScenesFail;
    if (rearms) *rearms = gRearms;
}

#endif /* !BOARD_CONFIG_EXYNOS5420_CHAGALL */
