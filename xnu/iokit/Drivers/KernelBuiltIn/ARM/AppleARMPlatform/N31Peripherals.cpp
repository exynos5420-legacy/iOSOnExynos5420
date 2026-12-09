#if defined(BOARD_CONFIG_S5L8740_N31)
/*
 * N31Peripherals.cpp -- Hardware drivers for iPod nano 7G (S5L8740):
 *   1. Audio codec (SPI0 0x3c300000, chip ID 0x4281) + I2S0 (0x3ca00000) + DMA1 ch2/ch3
 *   2. Bluetooth HCI UART1 (0x3db00000), PMU rails, and GPIO 70/78..81
 */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSUnserialize.h>
#include <string.h>

extern "C" {
#include <mach/mach_time.h>
#include <mach/message.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
extern kern_return_t mach_msg_send_from_kernel_proper(mach_msg_header_t *msg, mach_msg_size_t send_size);
extern int  proc_selfpid(void);
extern int  n31_pmu_write_reg(uint8_t reg, uint8_t val);
extern int  n31_pmu_read_reg(uint8_t reg);
extern void n31_mbx_dcache_clean(const void *va, size_t len);
extern void n31_mbx_dcache_inv(void *va, size_t len);
typedef void (*n31_ueth_notify_fn)(void *ctx, int enabled);
extern int  n31_ueth_create(const uint8_t mac[6], n31_ueth_notify_fn notify_fn, void *notify_ctx, uint64_t *out_cookie, uint32_t *out_unit);
extern int  n31_ueth_set_link(uint64_t cookie, int up);
extern int  n31_ueth_is_enabled(uint64_t cookie);
extern void n31_ueth_destroy(uint64_t cookie);
}

#define N31_SPI0_PHYS    0x3c300000u
#define N31_I2S0_PHYS    0x3ca00000u
#define N31_DMA1_PHYS    0x38200000u
#define N31_UART1_PHYS   0x3db00000u
#define N31_GPIO_PHYS    0x3cf00000u
#define N31_CLKCON_PHYS  0x3c500000u
#define N31_USEC_PHYS    0x3c700000u

#define I2S0_TX_FIFO_PHYS (N31_I2S0_PHYS + 0x10u)
#define I2S0_RX_FIFO_PHYS (N31_I2S0_PHYS + 0x38u)
#define DMA1_CH2_OFF      0x140u   /* channel 2 = 0x100 + 0x20 * 2 (I2S0 TX) */
#define DMA1_CH3_OFF      0x160u   /* channel 3 = 0x100 + 0x20 * 3 (I2S0 RX) */
#define DMA_CFG_16BIT_TX  0x84249000u /* bit 26 = SRC inc, 16-bit */
#define DMA_CFG_16BIT_RX  0x88249000u /* bit 27 = DST inc, 16-bit */
#define DMA_GO_I2S0_TX    0x8a81u  /* enable | mem->periph (0x800) | dst_req 10<<6 | ITC */
#define DMA_GO_I2S0_RX    0x9017u  /* enable | periph->mem (0x1000) | src_req 11<<1 | ITC */

static volatile uint8_t *gSpi0  = NULL;
static volatile uint8_t *gI2s0  = NULL;
static volatile uint8_t *gDma1  = NULL;
static volatile uint8_t *gUart1 = NULL;
static volatile uint8_t *gUart1Orig = NULL;
static volatile uint8_t *gGpio  = NULL;
static volatile uint8_t *gClk   = NULL;
static volatile uint8_t *gUsec  = NULL;

static inline uint32_t mm_r32(volatile uint8_t *b, uint32_t o)
{
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t v = *(volatile uint32_t *)(b + o);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

static inline void mm_w32(volatile uint8_t *b, uint32_t o, uint32_t v)
{
    *(volatile uint32_t *)(b + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t usec_now(void)
{
    return gUsec ? *(volatile uint32_t *)(gUsec + 0x84u) : 0u;
}

static void busy_us(uint32_t us)
{
    uint32_t t0 = usec_now();
    for (uint32_t n = 0; n < us * 128u + 1024u; n++) {
        if ((uint32_t)(usec_now() - t0) >= us) break;
        __asm__ volatile("" ::: "memory");
    }
}

/* =========================================================================
 * 1. SPI0 Polled Codec 0x4281 (Cirrus CLI1599A1) + I2S0 + DMA1 ch2
 * ========================================================================= */
static IOLock *gAudioLock = NULL;
static IOBufferMemoryDescriptor *gAudioDmaBuf = NULL;
static uint8_t *gAudioDmaVirt = NULL;
static uint32_t gAudioDmaPhys = 0;
static bool gCodecOnline = false;

struct N31DmaLLI {
    uint32_t src;
    uint32_t dst;
    uint32_t next;
    uint32_t cfg;
    uint32_t count;
};

static int spi0_wait_eq(uint32_t mask, uint32_t want, uint32_t us)
{
    uint32_t t0 = usec_now();
    for (uint32_t n = 0; n < us * 64u + 1024u; n++) {
        if ((mm_r32(gSpi0, 0x08u) & mask) == want) return 1;
        if ((uint32_t)(usec_now() - t0) >= us) break;
    }
    return 0;
}

static int spi0_wait_any(uint32_t mask, uint32_t us)
{
    uint32_t t0 = usec_now();
    for (uint32_t n = 0; n < us * 64u + 1024u; n++) {
        if (mm_r32(gSpi0, 0x08u) & mask) return 1;
        if ((uint32_t)(usec_now() - t0) >= us) break;
    }
    return 0;
}

static int spi0_xfer(const uint8_t *tx, uint8_t *rx, unsigned n, uint32_t us)
{
    if (!gSpi0) return 0;
    int ok = 0;
    mm_w32(gSpi0, 0x0cu, mm_r32(gSpi0, 0x0cu) & ~2u);          /* CS low */
    mm_w32(gSpi0, 0x04u, mm_r32(gSpi0, 0x04u) & ~0x60u);       /* polled mode */
    mm_w32(gSpi0, 0x00u, mm_r32(gSpi0, 0x00u) | 0x0cu);        /* flush FIFOs */
    if (!spi0_wait_eq(0xffc0u, 0u, us)) goto out;
    mm_w32(gSpi0, 0x04u, mm_r32(gSpi0, 0x04u) & ~1u);          /* TX + RX */
    mm_w32(gSpi0, 0x08u, mm_r32(gSpi0, 0x08u) | 0x400000u);
    for (unsigned i = 0; i < n; i++) {
        mm_w32(gSpi0, 0x34u, 1u);
        if (!spi0_wait_eq(0x7c0u, 0u, us)) goto out;
        mm_w32(gSpi0, 0x10u, tx[i]);
        mm_w32(gSpi0, 0x4cu, 1u);
        if (!spi0_wait_any(0xf800u, us)) goto out;
        rx[i] = (uint8_t)(mm_r32(gSpi0, 0x20u) & 0xffu);
    }
    ok = 1;
out:
    mm_w32(gSpi0, 0x04u, mm_r32(gSpi0, 0x04u) & 0xffbffffeu);
    mm_w32(gSpi0, 0x0cu, mm_r32(gSpi0, 0x0cu) | 2u);           /* CS high */
    return ok;
}

extern "C" int n31_codec_read(uint16_t reg)
{
    uint8_t tx[5] = { 0x6du, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xffu), 0x00u, 0x00u };
    uint8_t rx[5] = { 0 };
    return spi0_xfer(tx, rx, 5u, 10000u) ? (int)rx[4] : -1;
}

extern "C" int n31_codec_write(uint16_t reg, uint8_t val)
{
    uint8_t tx[5] = { 0x6cu, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xffu), 0x00u, val };
    uint8_t rx[5] = { 0 };
    return spi0_xfer(tx, rx, 5u, 10000u) ? 0 : -1;
}

/* Map headphone attenuation (dB <= 0) to the 7-bit codec gain register code:
 * 0x40 = mute, 0x4e..0x7f & 0x00 = -50..0 dB (1 dB/step),
 * 0x41..0x4d = -76..-52 dB (2 dB/step); bit 7 stays clear. */
static uint8_t n31_codec_db_to_reg(int32_t db)
{
    if (db <= -77) return 0x40u;
    if (db >= 0)   return 0x00u;
    int32_t code = (db >= -50) ? (128 + db) : (78 + (db + 50) / 2);
    return (uint8_t)((uint32_t)code & 0x7fu);
}

extern "C" int n31_codec_set_volume(uint8_t vol_reg)
{
    if (!gCodecOnline || !gAudioLock) return -1;
    vol_reg &= 0x7fu; /* CLI1599A1 HP L/R 0x0227/0x0228 are 7-bit signed (bit 6 = sign) */
    IOLockLock(gAudioLock);
    int r = n31_codec_write(0x0227u, vol_reg);
    r |= n31_codec_write(0x0228u, vol_reg);
    IOLockUnlock(gAudioLock);
    return r;
}

/* Headphone playback RMW sequence: reg<<16 | mask<<8 | val
 * (init HP L/R 0x0227/0x0228 to 0x6c = -20 dB comfortable default in 7-bit signed 1 dB/step) */
static const uint32_t kCodecPlaySeq[] = {
    0x00074000u, 0x02197878u, 0x0229ff40u, 0x022aff40u, 0x00060100u,
    0x0201e040u, 0xc81fffffu, 0xc85fff0fu, 0xc96fff0eu, 0x0223ff08u,
    0x0224ff09u, 0x0225ff00u, 0x0226ff00u, 0x0227ff6cu, 0x0228ff6cu,
    0x0229ff41u, 0x022aff41u, 0x00758080u,
};

extern "C" void n31_i2s0_start_ring(uint32_t pcm_phys, uint32_t ring_bytes, uint32_t sample_rate)
{
    if (!gI2s0 || !gDma1 || !gAudioDmaVirt || !pcm_phys || ring_bytes < 256u) return;
    /* Split ring into two half-buffer LLIs looping back to each other! */
    uint32_t half_bytes = ring_bytes / 2u;
    uint32_t half_elems = half_bytes / 2u; /* 16-bit elements */
    volatile struct N31DmaLLI *lli = (volatile struct N31DmaLLI *)gAudioDmaVirt;
    uint32_t lli0_pa = gAudioDmaPhys;
    uint32_t lli1_pa = gAudioDmaPhys + (uint32_t)sizeof(struct N31DmaLLI);

    lli[0].src   = pcm_phys;
    lli[0].dst   = I2S0_TX_FIFO_PHYS;
    lli[0].next  = lli1_pa;
    lli[0].cfg   = DMA_CFG_16BIT_TX;
    lli[0].count = half_elems;

    lli[1].src   = pcm_phys + half_bytes;
    lli[1].dst   = I2S0_TX_FIFO_PHYS;
    lli[1].next  = lli0_pa;
    lli[1].cfg   = DMA_CFG_16BIT_TX;
    lli[1].count = half_elems;
    n31_mbx_dcache_clean((const void *)gAudioDmaVirt, 64u);

    mm_w32(gDma1, DMA1_CH2_OFF + 0x10u, 0u);                  /* abort channel */
    mm_w32(gI2s0, 0x08u, mm_r32(gI2s0, 0x08u) & ~6u);         /* TX off */
    mm_w32(gI2s0, 0x00u, 1u);                                 /* I2S0 reset */
    mm_w32(gI2s0, 0x04u, 0x03100099u);                        /* 16-bit stereo TX */
    mm_w32(gI2s0, 0x30u, 0x1000u);
    mm_w32(gI2s0, 0x40u, (sample_rate == 48000u) ? 0xfau : 0x110u); /* 44.1 / 48 kHz */
    mm_w32(gI2s0, 0x3cu, mm_r32(gI2s0, 0x3cu));               /* clear sticky underrun */
    mm_w32(gDma1, 0x08u, 1u << 2);                            /* ack stale ch2 IRQ */

    mm_w32(gDma1, DMA1_CH2_OFF + 0x00u, lli[0].src);
    mm_w32(gDma1, DMA1_CH2_OFF + 0x04u, lli[0].dst);
    mm_w32(gDma1, DMA1_CH2_OFF + 0x08u, lli[0].next);
    mm_w32(gDma1, DMA1_CH2_OFF + 0x0cu, lli[0].cfg);
    mm_w32(gDma1, DMA1_CH2_OFF + 0x14u, lli[0].count);
    mm_w32(gDma1, DMA1_CH2_OFF + 0x10u, DMA_GO_I2S0_TX);
    mm_w32(gI2s0, 0x08u, mm_r32(gI2s0, 0x08u) | 6u);          /* TX on */
}

extern "C" void n31_i2s0_stop_ring(void)
{
    if (!gDma1 || !gI2s0) return;
    mm_w32(gDma1, DMA1_CH2_OFF + 0x10u, 0u);
    mm_w32(gI2s0, 0x08u, mm_r32(gI2s0, 0x08u) & ~6u);
}

extern "C" uint32_t n31_i2s0_dma_src_phys(void)
{
    return gDma1 ? mm_r32(gDma1, DMA1_CH2_OFF + 0x00u) : 0u;
}

static void codec_rmw(uint16_t reg, uint8_t mask, uint8_t val)
{
    int old = (mask == 0xffu) ? 0 : n31_codec_read(reg);
    if (old < 0) return;
    (void)n31_codec_write(reg, (uint8_t)(((unsigned)old & ~mask) | (val & mask)));
}

/* Enable or disable the wired headset microphone input path on the SPI0 codec. */
extern "C" void n31_codec_enable_mic(bool enable)
{
    if (!gCodecOnline || !gAudioLock) return;
    IOLockLock(gAudioLock);
    if (enable) {
        codec_rmw(0x0006u, 0x44u, 0x00u);
        codec_rmw(0x000fu, 0x80u, 0x80u);
        codec_rmw(0x000du, 0x03u, 0x02u);
        codec_rmw(0x0206u, 0x3fu, 0x18u);
        codec_rmw(0x0207u, 0x3fu, 0x34u);
        codec_rmw(0x0205u, 0xffu, 0x5au);
        codec_rmw(0x0204u, 0x03u, 0x00u);
        codec_rmw(0x0206u, 0xc0u, 0x80u);
        codec_rmw(0x0207u, 0xc0u, 0x80u);
        codec_rmw(0x0203u, 0xc0u, 0x00u);
        codec_rmw(0x000eu, 0x40u, 0x40u);
        codec_rmw(0x011fu, 0x3fu, 0x1cu);
        codec_rmw(0x0120u, 0x3fu, 0x1cu);
        codec_rmw(0x012eu, 0xffu, 0xaau);
        codec_rmw(0x000eu, 0x40u, 0x00u);
    } else {
        /* Leave register 0x000d powered so inline headset remote buttons keep working. */
        codec_rmw(0x0203u, 0xc0u, 0xc0u);
        codec_rmw(0x0206u, 0xc0u, 0x00u);
        codec_rmw(0x0207u, 0xc0u, 0x00u);
        codec_rmw(0x0006u, 0x04u, 0x04u);
    }
    IOLockUnlock(gAudioLock);
}

extern "C" void n31_i2s0_start_rx_ring(uint32_t pcm_phys, uint32_t ring_bytes, uint32_t sample_rate)
{
    if (!gI2s0 || !gDma1 || !gAudioDmaVirt || !pcm_phys || ring_bytes < 256u) return;
    /* Place RX LLI descriptors at +128 bytes in gAudioDmaVirt (TX uses +0..+39) */
    uint32_t half_bytes = ring_bytes / 2u;
    uint32_t half_elems = half_bytes / 2u;
    volatile struct N31DmaLLI *lli = (volatile struct N31DmaLLI *)(gAudioDmaVirt + 128u);
    uint32_t lli0_pa = gAudioDmaPhys + 128u;
    uint32_t lli1_pa = gAudioDmaPhys + 128u + (uint32_t)sizeof(struct N31DmaLLI);

    lli[0].src   = I2S0_RX_FIFO_PHYS;
    lli[0].dst   = pcm_phys;
    lli[0].next  = lli1_pa;
    lli[0].cfg   = DMA_CFG_16BIT_RX;
    lli[0].count = half_elems;

    lli[1].src   = I2S0_RX_FIFO_PHYS;
    lli[1].dst   = pcm_phys + half_bytes;
    lli[1].next  = lli0_pa;
    lli[1].cfg   = DMA_CFG_16BIT_RX;
    lli[1].count = half_elems;
    n31_mbx_dcache_clean((const void *)(gAudioDmaVirt + 128u), 64u);

    mm_w32(gDma1, DMA1_CH3_OFF + 0x10u, 0u);                  /* abort channel 3 */
    mm_w32(gI2s0, 0x34u, mm_r32(gI2s0, 0x34u) & ~6u);         /* RX off */
    /* Always configure RX format register (0x30) even when TX is already active;
     * only skip shared TX/master clock setup when TX is already running. */
    if (!(mm_r32(gI2s0, 0x08u) & 6u)) {
        mm_w32(gI2s0, 0x00u, 1u);
        mm_w32(gI2s0, 0x04u, 0x03100099u);
        mm_w32(gI2s0, 0x40u, (sample_rate == 48000u) ? 0xfau : 0x110u);
    }
    mm_w32(gI2s0, 0x30u, 0x1000u);
    mm_w32(gI2s0, 0x3cu, mm_r32(gI2s0, 0x3cu));               /* clear sticky status */
    mm_w32(gDma1, 0x08u, 1u << 3);                            /* ack stale ch3 IRQ */

    mm_w32(gDma1, DMA1_CH3_OFF + 0x00u, lli[0].src);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x04u, lli[0].dst);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x08u, lli[0].next);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x0cu, lli[0].cfg);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x14u, lli[0].count);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x10u, DMA_GO_I2S0_RX);
    mm_w32(gI2s0, 0x34u, mm_r32(gI2s0, 0x34u) | 6u);          /* I2S0 RX enable */
}

extern "C" void n31_i2s0_stop_rx_ring(void)
{
    if (!gDma1 || !gI2s0) return;
    mm_w32(gDma1, DMA1_CH3_OFF + 0x10u, 0u);
    mm_w32(gI2s0, 0x34u, mm_r32(gI2s0, 0x34u) & ~6u);
}

extern "C" uint32_t n31_i2s0_rx_dma_dst_phys(void)
{
    return gDma1 ? mm_r32(gDma1, DMA1_CH3_OFF + 0x04u) : 0u;
}

static void gpio_pin_cmd(unsigned p, unsigned cmd);

static void n31_audio_hw_init(void)
{
    if (!gSpi0 || !gI2s0 || !gDma1) return;
    /* Stop any residual RetailOS audio DMA streams before reinitializing I2S0 */
    mm_w32(gDma1, DMA1_CH2_OFF + 0x10u, 0u);
    mm_w32(gDma1, DMA1_CH3_OFF + 0x10u, 0u);
    /* Ensure I2S0 clock gate (CLKCON+0x4c bit 7), MCLK (CLKCON+0x0c), and I2S0 pins 7 & 20 are enabled */
    if (gClk) {
        mm_w32(gClk, 0x4cu, mm_r32(gClk, 0x4cu) & ~(1u << 7));
        if ((mm_r32(gClk, 0x0cu) & 0x80000000u) == 0u) {
            mm_w32(gClk, 0x0cu, 0x80000001u); /* MCLK enable */
        }
    }
    if (gGpio) {
        gpio_pin_cmd(7u, 3u);
        gpio_pin_cmd(20u, 3u);
    }
    gAudioDmaBuf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096u, 4096u);
    if (gAudioDmaBuf) {
        gAudioDmaVirt = (uint8_t *)gAudioDmaBuf->getBytesNoCopy();
        gAudioDmaPhys = (uint32_t)pmap_extract(kernel_pmap, (vm_offset_t)gAudioDmaVirt);
        bzero(gAudioDmaVirt, 4096u);
    }

    int id0 = n31_codec_read(0x0000u);
    int id1 = n31_codec_read(0x0001u);
    int id2 = n31_codec_read(0x0002u);
    int id3 = n31_codec_read(0x0003u);
    int r2f = n31_codec_read(0x002fu);
    if (id0 < 0 || id1 < 0 || r2f < 0 || r2f == 0xff) {
        IOLog("N31Audio: SPI0 codec probe failed (id=%02x %02x %02x %02x r2f=%02x)\n",
              id0 & 0xff, id1 & 0xff, id2 & 0xff, id3 & 0xff, r2f & 0xff);
        return;
    }

    unsigned written = 0;
    for (unsigned i = 0; i < sizeof(kCodecPlaySeq) / sizeof(kCodecPlaySeq[0]); i++) {
        uint16_t reg = (uint16_t)(kCodecPlaySeq[i] >> 16);
        uint8_t mask = (uint8_t)((kCodecPlaySeq[i] >> 8) & 0xffu);
        uint8_t val  = (uint8_t)(kCodecPlaySeq[i] & 0xffu);
        int old = (mask == 0xffu) ? 0 : n31_codec_read(reg);
        if (old < 0) break;
        if (n31_codec_write(reg, (uint8_t)(((unsigned)old & ~mask) | (val & mask))) != 0)
            break;
        written++;
    }
    gCodecOnline = (written == sizeof(kCodecPlaySeq) / sizeof(kCodecPlaySeq[0]));
    if (gCodecOnline) {
        /* Configure inline 3-button headset remote detection. */
        codec_rmw(0x0073u, 0xc3u, 0x00u);
        codec_rmw(0x0073u, 0xc0u, 0xc0u);
        codec_rmw(0x0075u, 0x3fu, 0x3cu);
        codec_rmw(0x0076u, 0xffu, 0x2au);
        codec_rmw(0x000du, 0x03u, 0x02u);
        (void)n31_codec_write(0x0070u, 0x61u);
        (void)n31_codec_write(0x0074u, 0x1fu);
        IOSleep(40);
        (void)n31_codec_write(0x0079u, 0x1fu);
        (void)n31_codec_write(0x007au, 0xdcu);
        (void)n31_codec_read(0x007bu);
        (void)n31_codec_read(0x007cu);
        (void)n31_codec_read(0x007bu);
        (void)n31_codec_read(0x007cu);
        IOLog("N31Audio: wired EarPods remote enabled (r77=0x%02x r78=0x%02x)\n",
              n31_codec_read(0x0077u) & 0xff, n31_codec_read(0x0078u) & 0xff);
    }
    IOLog("N31Audio: Codec CLI1599A1 online! id=%02x%02x%02x%02x r2f=0x%02x seq=%u/%u mclk=0x%x c4c=0x%x c6c=0x%x i2s_div=0x%x\n",
          id0 & 0xff, id1 & 0xff, id2 & 0xff, id3 & 0xff, r2f & 0xff,
          written, (unsigned)(sizeof(kCodecPlaySeq) / sizeof(kCodecPlaySeq[0])),
          gClk ? mm_r32(gClk, 0x0cu) : 0u,
          gClk ? mm_r32(gClk, 0x4cu) : 0u,
          gClk ? mm_r32(gClk, 0x6cu) : 0u,
          mm_r32(gI2s0, 0x40u));
}

/* Wired EarPods 3-button inline remote poller (CLI1599A1 Mikey IRQ on active-low GPIO 0x55).
 * Zero SPI0 bus traffic unless GPIO 0x55 is asserted! */
static struct {
    uint16_t page;
    uint16_t usage;
    uint32_t down;
} gMikeyRing[16];
static uint32_t gMikeyHead = 0, gMikeyTail = 0;
static uint16_t gMikeyHeldVol = 0;

static void mikey_push(uint16_t usage, uint32_t down)
{
    uint32_t next = (gMikeyTail + 1u) & 15u;
    if (next == gMikeyHead) return;
    gMikeyRing[gMikeyTail].page  = 0x0cu; /* HID Consumer Page */
    gMikeyRing[gMikeyTail].usage = usage;
    gMikeyRing[gMikeyTail].down  = down;
    gMikeyTail = next;
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
extern "C" int n31_mikey_poll_button_n31(uint16_t *page, uint16_t *usage, uint32_t *down)
#else
extern "C" int n31_mikey_poll_button(uint16_t *page, uint16_t *usage, uint32_t *down)
#endif
{
    if (gMikeyHead == gMikeyTail && gCodecOnline && gGpio && gAudioLock) {
        /* GPIO 0x55 (85): bank 10 (0x144), bit 5, active-low */
        if ((mm_r32(gGpio, 0x144u) & (1u << 5)) == 0u) {
            IOLockLock(gAudioLock);
            int r7b = n31_codec_read(0x007bu);
            int r7c = n31_codec_read(0x007cu);
            IOLockUnlock(gAudioLock);
            if (r7b >= 0 && r7c >= 0 && ((r7b & 0x1fu) || (r7c & 0x03u))) {
                IOLog("N31Mikey: EarPods IRQ r7b=0x%02x r7c=0x%02x\n", r7b & 0xff, r7c & 0xff);
                if (r7c & 0x01) mikey_push(0x00cdu, 1u); /* Play/Pause DOWN */
                if (r7c & 0x02) mikey_push(0x00cdu, 0u); /* Play/Pause UP */
                if (r7b & 0x01) { mikey_push(0x00e9u, 1u); gMikeyHeldVol = 0x00e9u; } /* Vol+ DOWN */
                if (r7b & 0x02) { mikey_push(0x00eau, 1u); gMikeyHeldVol = 0x00eau; } /* Vol- DOWN */
                if ((r7b & 0x10) && gMikeyHeldVol) {
                    mikey_push(gMikeyHeldVol, 0u);
                    gMikeyHeldVol = 0;
                }
            }
        }
    }
    if (gMikeyHead == gMikeyTail) return 0;
    *page  = gMikeyRing[gMikeyHead].page;
    *usage = gMikeyRing[gMikeyHead].usage;
    *down  = gMikeyRing[gMikeyHead].down;
    gMikeyHead = (gMikeyHead + 1u) & 15u;
    return 1;
}

/* =========================================================================
 * 2. Bluetooth BCM2076B1 (UART1 0x3db00000 + PMU power/reset + GPIO)
 * ========================================================================= */
static bool gBtOnline = false;
static bool gBtClkUngated = false;
static bool gBtPowerTried = false;
static IOLock *gBtLock = NULL;

static void gpio_pin_cmd(unsigned p, unsigned cmd)
{
    if (!gGpio) return;
    uint32_t bit = 1u << (p & 7u);
    uint32_t oe_off = (p >> 3) * 0x20u + 0x14u;
    uint32_t oe = mm_r32(gGpio, oe_off);
    mm_w32(gGpio, oe_off, cmd ? (oe | bit) : (oe & ~bit));
    mm_w32(gGpio, 0x1e0u, ((p >> 3) << 16) | ((p & 7u) << 8) | cmd);
}

static void gpio_pull_up(unsigned p)
{
    if (!gGpio) return;
    uint32_t pu_off = (p >> 3) * 0x20u + 0x0cu;
    mm_w32(gGpio, pu_off, mm_r32(gGpio, pu_off) | (1u << (p & 7u)));
}

static int pmu_set_verify(uint8_t reg, uint8_t val)
{
    for (unsigned tries = 0; tries < 8u; tries++) {
        if (n31_pmu_write_reg(reg, val) && n31_pmu_read_reg(reg) == (int)val)
            return 1;
        busy_us(2000u);
    }
    return 0;
}

#if !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)   /* chagall: pexpert/arm/pe_exynos5420_bt.c */
extern "C" void n31_bt_uart_set_baud(uint32_t baud)
{
    if (!gUart1 || !gClk || !baud || !gBtClkUngated) return;
    uint32_t c10 = mm_r32(gClk, 0x10u);
    uint32_t div = 0u;
    if (((c10 >> 28) & 3u) == 0u) {
        uint32_t d1 = ((c10 >> 16) & 15u) + 1u;
        uint32_t d2 = ((c10 >> 20) & 15u) + 1u;
        uint32_t clk_hz = 24000000u / (d1 * d2);
        div = (clk_hz + 8u * baud) / (16u * baud);
        if (div > 0) div -= 1u;
        mm_w32(gUart1, 0x2cu, 0u); /* clear any residual fractional divisor */
        mm_w32(gUart1, 0x28u, div);
    }
    static unsigned sBaudLogs = 0;
    if (sBaudLogs < 12u) {
        sBaudLogs++;
        IOLog("N31BT: UART1 set baud=%u div=0x%x c10=0x%08x\n",
              (unsigned)baud, (unsigned)div, (unsigned)c10);
    }
}

extern "C" void n31_bt_uart_write(const uint8_t *buf, uint32_t len)
{
    if (!gUart1 || !buf || !gBtClkUngated) return;
    for (uint32_t i = 0; i < len; i++) {
        for (uint32_t s = 0; (mm_r32(gUart1, 0x18u) & 0x200u) && s < 100000u; s++) {}
        mm_w32(gUart1, 0x20u, buf[i]);
    }
}

extern "C" uint32_t n31_bt_uart_read(uint8_t *buf, uint32_t max_len, uint32_t timeout_us)
{
    if (!gUart1 || !buf || !max_len) return 0u;
    uint32_t got = 0u;
    uint32_t t0 = usec_now();
    while (got < max_len) {
        if (mm_r32(gUart1, 0x10u) & 1u) {
            buf[got++] = (uint8_t)(mm_r32(gUart1, 0x24u) & 0xffu);
            t0 = usec_now();
        } else {
            if ((uint32_t)(usec_now() - t0) >= timeout_us) break;
        }
    }
    return got;
}

static void n31_bt_hw_init(void)
{
    if (!gUart1 || !gGpio || !gClk) return;
    /* Bluetooth PMU power rails and reset sequence (I2C1 + GPIO). */
    gpio_pin_cmd(70u, 0xfu); /* Bluetooth wake pin high */
    gpio_pull_up(70u);
    if (!pmu_set_verify(0x52u, 0xeau) || !pmu_set_verify(0x56u, 0x49u)) {
        IOLog("N31BT: PMU Bluetooth power rails failed\n");
        return;
    }
    IOSleep(20);
    if (!pmu_set_verify(0x4bu, 0x09u)) { /* assert reset */
        IOLog("N31BT: PMU reset assert failed\n");
        return;
    }
    IOSleep(60);
    if (!pmu_set_verify(0x4bu, 0x0bu)) { /* release reset */
        IOLog("N31BT: PMU reset release failed\n");
        return;
    }
    IOSleep(20);

    /* Configure UART1 pins (78=TX, 79=RX, 80=RTS, 81=CTS) and ungate UART1 */
    mm_w32(gClk, 0x4cu, mm_r32(gClk, 0x4cu) & ~0x20000000u);
    mm_w32(gClk, 0x6cu, mm_r32(gClk, 0x6cu) & ~0x100u);
    gBtClkUngated = true;
    gpio_pin_cmd(78u, 2u);
    gpio_pin_cmd(79u, 2u);
    gpio_pin_cmd(80u, 0xfu);       /* hold RTS high until UART1 FIFOs are ready */
    gpio_pin_cmd(81u, 2u);
    gpio_pull_up(78u);
    gpio_pull_up(81u);

    mm_w32(gUart1, 0x00u, 3u);     /* 8N1 */
    mm_w32(gUart1, 0x04u, 0x405u); /* TX/RX polling + clock */
    mm_w32(gUart1, 0x08u, 7u);     /* FIFOs on + reset */
    mm_w32(gUart1, 0x0cu, 0x11u);  /* auto flow control */
    mm_w32(gUart1, 0x10u, 0x170u); /* W1C status */
    n31_bt_uart_set_baud(115200u);
    gpio_pin_cmd(80u, 2u);         /* RTS func 2 */
    IOSleep(15);

    /* Drain any stale RX bytes */
    for (unsigned s = 0; s < 256u && (mm_r32(gUart1, 0x10u) & 1u); s++)
        (void)mm_r32(gUart1, 0x24u);

    /* Send HCI_Reset (0x0c03) and wait for Command Complete (04 0e 04 01 03 0c 00) */
    static const uint8_t hci_reset[4] = { 0x01, 0x03, 0x0c, 0x00 };
    uint8_t rsp[16] = { 0 };
    uint32_t n = 0;
    for (unsigned tries = 0; tries < 3u; tries++) {
        n31_bt_uart_write(hci_reset, 4u);
        n = n31_bt_uart_read(rsp, 7u, 200000u);
        if (n >= 7u && rsp[0] == 0x04u && rsp[1] == 0x0eu && rsp[4] == 0x03u && rsp[5] == 0x0cu)
            break;
        IOSleep(50);
    }
    if (n >= 7u && rsp[0] == 0x04u && rsp[6] == 0x00u) {
        /* Read_Local_Version_Information (0x1001) */
        static const uint8_t hci_ver[4] = { 0x01, 0x01, 0x10, 0x00 };
        uint8_t vr[16] = { 0 };
        n31_bt_uart_write(hci_ver, 4u);
        uint32_t vn = n31_bt_uart_read(vr, 15u, 200000u);
        gBtOnline = true;
        if (vn >= 15u && vr[0] == 0x04u && vr[6] == 0x00u) {
            uint16_t mfr = (uint16_t)(vr[11] | ((uint16_t)vr[12] << 8));
            uint16_t lmp = (uint16_t)(vr[13] | ((uint16_t)vr[14] << 8));
            IOLog("N31BT: BCM2076B1 HCI ONLINE! hci_ver=0x%02x mfr=0x%04x lmp_sub=0x%04x uart_div=0x%x\n",
                  vr[7], mfr, lmp, mm_r32(gUart1, 0x28u));
        } else {
            IOLog("N31BT: HCI_Reset OK (n=%u), version read n=%u\n", n, vn);
        }
    } else {
        IOLog("N31BT: HCI_Reset no reply (n=%u b0=0x%02x uart10=0x%08x div=0x%x)\n",
              n, rsp[0], mm_r32(gUart1, 0x10u), mm_r32(gUart1, 0x28u));
    }
}

extern "C" void n31_bt_ensure_power(void)
{
    if (gBtOnline || !gBtLock) return;
    IOLockLock(gBtLock);
    if (!gBtOnline) {
        gBtPowerTried = true;
        n31_bt_hw_init();
    }
    IOLockUnlock(gBtLock);
}

extern "C" uint32_t n31_bt_uart_read_nb(uint8_t *buf, uint32_t max_len)
{
    if (!gBtClkUngated) return 0u;
    if (gUart1Orig && gUart1 != gUart1Orig) {
        static uint32_t sCorrLogs = 0;
        if (sCorrLogs++ < 2u) {
            const uint32_t *p = (const uint32_t *)((uintptr_t)&gUart1 - 32u);
            IOLog("N31BT: CRITICAL gUart1 corrupted! was=0x%08x orig=0x%08x @0x%08x\n",
                  (unsigned)(uintptr_t)gUart1, (unsigned)(uintptr_t)gUart1Orig, (unsigned)(uintptr_t)&gUart1);
            IOLog("N31BT: mem[-32..+32]: %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x\n",
                  p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11]);
        }
        gUart1 = gUart1Orig;
    }
    if (!gUart1 || !buf || !max_len) return 0u;
    uint32_t got = 0u;
    while (got < max_len && (mm_r32(gUart1, 0x10u) & 1u)) {
        buf[got++] = (uint8_t)(mm_r32(gUart1, 0x24u) & 0xffu);
    }
    return got;
}

extern "C" void n31_bt_set_wake(int awake)
{
    if (!gGpio) return;
    if (awake) n31_bt_ensure_power();
    else if (!gBtClkUngated) return;
    gpio_pin_cmd(70u, awake ? 0xfu : 0x0u);
    if (awake) gpio_pull_up(70u);
}

extern "C" void n31_bt_set_reset(int hold_reset)
{
    if (!gBtOnline) return;
    if (hold_reset) {
        (void)pmu_set_verify(0x4bu, 0x09u);
    } else {
        (void)pmu_set_verify(0x4bu, 0x0bu);
        IOSleep(50);
    }
}

extern "C" int n31_bt_is_present(void)
{
    return (gBtLock != NULL && gUart1 != NULL) ? 1 : 0;
}

extern "C" int n31_bt_is_online(void)
{
    return gBtOnline ? 1 : 0;
}
#endif

extern "C" void n31_codec_set_mute(bool mute)
{
    if (!gCodecOnline || !gAudioLock) return;
    IOLockLock(gAudioLock);
    codec_rmw(0x0220u, 0x20u, mute ? 0x20u : 0x00u);
    IOLockUnlock(gAudioLock);
}

/* =========================================================================
 * 3. iOS 4.2.1 CoreAudio HAL IOAudio2Device + IOAudio2DeviceUserClient
 *    Backed by CLI1599A1 (SPI0) + I2S0 TX/RX (DMA1 ch2/ch3)
 * ========================================================================= */
#define N31_AUDIO_RING_FRAMES 4096u
#define N31_AUDIO_FRAME_BYTES 4u
#define N31_AUDIO_RING_BYTES  (N31_AUDIO_RING_FRAMES * N31_AUDIO_FRAME_BYTES) /* 16384 B */
#define N31_STREAM_OUT_ID     1u
#define N31_STREAM_IN_ID      2u
#define N31_CTRL_VOL_OUT      10u
#define N31_CTRL_MUTE_OUT     11u
#define N31_CTRL_JACK_OUT     12u
#define N31_CTRL_JACK_IN      13u
#define N31_CTRL_DSRC_OUT     14u
#define N31_CTRL_DSRC_IN      15u

struct IOAudio2EngineStatus {
    uint64_t mSampleTime;
    uint64_t mHostTime;
    uint64_t mSeed;
    uint64_t mLastReadSampleTime;
    uint64_t mLastWriteSampleTime;
};

static OSDictionary *make_format_dict(uint32_t rate_hz)
{
    OSDictionary *d = OSDictionary::withCapacity(10);
    if (!d) return NULL;
    uint64_t q32 = ((uint64_t)rate_hz) << 32;
    OSNumber *n;
#define SET_U64(k, v) do { n = OSNumber::withNumber((unsigned long long)(v), 64); if (n) { d->setObject(k, n); n->release(); } } while (0)
#define SET_U32(k, v) do { n = OSNumber::withNumber((unsigned long long)(v), 32); if (n) { d->setObject(k, n); n->release(); } } while (0)
    SET_U64("sample rate", q32);
    SET_U64("min sample rate", q32);
    SET_U64("max sample rate", q32);
    SET_U32("format ID", 0x6c70636du); /* 'lpcm' */
    SET_U32("format id", 0x6c70636du); /* 'lpcm' (iOS 1 CoreAudio key) */
    SET_U32("format flags", 0x0cu);    /* signed int | packed */
    SET_U32("bytes per packet", 4u);
    SET_U32("frames per packet", 1u);
    SET_U32("bytes per frame", 4u);
    SET_U32("channels per frame", 2u);
    SET_U32("bits per channel", 16u);
#undef SET_U64
#undef SET_U32
    return d;
}

static OSDictionary *make_stream_dict(uint32_t stream_id, uint32_t term_type)
{
    OSDictionary *s = OSDictionary::withCapacity(6);
    if (!s) return NULL;
    OSNumber *n;
    n = OSNumber::withNumber((unsigned long long)stream_id, 32); if (n) { s->setObject("stream ID", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)1u, 32);        if (n) { s->setObject("starting channel", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)term_type, 32); if (n) { s->setObject("terminal type", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)1u, 32);        if (n) { s->setObject("buffer mapping options", n); n->release(); }

    OSDictionary *f44 = make_format_dict(44100u);
    OSDictionary *f48 = make_format_dict(48000u);
    if (f44) s->setObject("current format", f44);
    OSArray *avail = OSArray::withCapacity(2);
    if (avail) {
        if (f44) avail->setObject(f44);
        if (f48) avail->setObject(f48);
        s->setObject("available formats", avail);
        avail->release();
    }
    if (f44) f44->release();
    if (f48) f48->release();
    return s;
}

static OSDictionary *make_ctrl_dict(uint32_t id, uint32_t base_cls, uint32_t cls,
                                    uint32_t scope, uint32_t elem, int32_t val,
                                    bool ro, const char *name)
{
    OSDictionary *c = OSDictionary::withCapacity(10);
    if (!c) return NULL;
    OSNumber *n;
    n = OSNumber::withNumber((unsigned long long)id, 32);       if (n) { c->setObject("control ID", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)base_cls, 32); if (n) { c->setObject("base class", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)cls, 32);      if (n) { c->setObject("class", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)scope, 32);    if (n) { c->setObject("scope", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)elem, 32);     if (n) { c->setObject("element", n); n->release(); }
    n = OSNumber::withNumber((unsigned long long)(uint32_t)val, 32); if (n) { c->setObject("value", n); n->release(); }
    c->setObject("read only", ro ? kOSBooleanTrue : kOSBooleanFalse);
    OSString *sn = OSString::withCString(name);
    if (sn) { c->setObject("name", sn); sn->release(); }
    return c;
}

static OSDictionary *make_vol_ctrl(uint32_t id, uint32_t scope, uint32_t elem,
                                   uint32_t val, int32_t min_db, int32_t max_db,
                                   const char *name, uint32_t cls = 0x766c6d65u /* 'vlme' */)
{
    /* Use exact 0.5 dB (0x8000 in Q16.16) steps so max_db is exact with zero
     * integer-division truncation (VirtualAudio throws domain_error if max < 0.0 dB). */
    uint32_t steps = (uint32_t)((max_db - min_db) * 2);
    if (val > steps) val = steps;
    OSDictionary *cVol = make_ctrl_dict(id, 0x6c65766cu /* 'levl' */,
                                        cls, scope,
                                        elem, (int32_t)val, false, name);
    if (!cVol) return NULL;
    OSNumber *mn = OSNumber::withNumber((unsigned long long)0u, 32);
    OSNumber *mx = OSNumber::withNumber((unsigned long long)steps, 32);
    if (mn) { cVol->setObject("minimum value", mn); mn->release(); }
    if (mx) { cVol->setObject("maximum value", mx); mx->release(); }
    OSArray *rmap = OSArray::withCapacity(1);
    OSDictionary *r0 = OSDictionary::withCapacity(4);
    if (rmap && r0) {
        /* IOAudio2Fixed is signed 32.32 fixed point (64-bit OSNumber):
         * start_db = min_db << 32, db_per_step = 0.5 dB = 1ULL << 31. */
        OSNumber *a = OSNumber::withNumber((unsigned long long)0u, 32);
        OSNumber *b = OSNumber::withNumber((unsigned long long)((int64_t)min_db << 32), 64);
        OSNumber *c = OSNumber::withNumber((unsigned long long)steps, 32);
        OSNumber *d = OSNumber::withNumber((unsigned long long)(1ULL << 31), 64); /* +0.5 dB exact */
        if (a) { r0->setObject("start int value", a); a->release(); }
        if (b) { r0->setObject("start db value", b); b->release(); }
        if (c) { r0->setObject("integer steps", c); c->release(); }
        if (d) { r0->setObject("db per step", d); d->release(); }
        rmap->setObject(r0);
        cVol->setObject("range map", rmap);
    }
    if (r0) r0->release();
    if (rmap) rmap->release();
    return cVol;
}

class IOAudio2DeviceUserClient;

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* chagallte backend: WM5102 + I2S0/IDMA (pexpert/arm/pe_exynos5420_audio.c), interrupt-driven.
 * IDMA plays the CoreAudio output ring directly (physically contiguous, user mapping uncached) and the
 * I2S0 period interrupt fires once per ring wrap -> zero timestamp published from IRQ context.
 * No audioTick timer, no copying. Capture (mic) is not wired yet. */
extern "C" {
void     exy_wlan_start(void);
void     exy_bt_start(void);
void     exy_panel_irq_init(void);
typedef void (*exy_audio_period_fn)(void *arg);
int      exy_audio_start(uint32_t phys, uint32_t bytes, uint32_t period_bytes, uint32_t vol,
                         exy_audio_period_fn cb, void *arg);
void     exy_audio_stop(void);
uint32_t exy_audio_position(void);
void     exy_audio_volume(uint32_t vol, int mute);
}
static volatile IOAudio2EngineStatus *gChgStatus;
static uint32_t gChgRingPhys, gChgVol = 60u;
static bool gChgMute;
static void chg_period(void *arg)
{
    (void)arg;
    volatile IOAudio2EngineStatus *st = gChgStatus;
    if (!st) return;
    uint64_t now = mach_absolute_time();
    uint64_t s = st->mSampleTime + N31_AUDIO_RING_FRAMES;
    __asm__ volatile("dmb sy" ::: "memory");
    st->mSampleTime = s;
    st->mHostTime = now;
    __asm__ volatile("dmb sy" ::: "memory");
}
static void chg_start_ring(uint32_t phys, uint32_t bytes, uint32_t rate)
{
    (void)rate;                                  /* WM5102 core runs 48 kHz */
    gChgRingPhys = phys;
    if (exy_audio_start(phys, bytes, bytes, gChgMute ? 0u : gChgVol, chg_period, NULL) != 0)
        IOLog("IOAudio2Device: exy_audio_start failed\n");
}
static void chg_stop_ring(void) { exy_audio_stop(); }
static uint32_t chg_dma_src_phys(void) { return gChgRingPhys + exy_audio_position(); }
static uint32_t chg_rx_dst_phys(void) { return 0u; }
static void chg_rx_start(uint32_t, uint32_t, uint32_t) { }
static void chg_rx_stop(void) { }
static void chg_enable_mic(bool) { }
/* nano volume path works in dB; map -57..0 dB onto the 0..100 scalar the WM5102 core takes */
static uint8_t chg_db_to_vol(int32_t db)
{
    if (db <= -57) return 0u;
    if (db >= 0) return 100u;
    return (uint8_t)(100 + (db * 100) / 57);
}
static void chg_set_volume(uint8_t v) { gChgVol = v > 100u ? 100u : v; exy_audio_volume(gChgVol, gChgMute); }
static void chg_set_mute(bool m) { gChgMute = m; exy_audio_volume(gChgVol, m); }
#define n31_i2s0_start_ring      chg_start_ring
#define n31_i2s0_stop_ring       chg_stop_ring
#define n31_i2s0_dma_src_phys    chg_dma_src_phys
#define n31_i2s0_rx_dma_dst_phys chg_rx_dst_phys
#define n31_i2s0_start_rx_ring   chg_rx_start
#define n31_i2s0_stop_rx_ring    chg_rx_stop
#define n31_codec_enable_mic     chg_enable_mic
#define n31_codec_db_to_reg      chg_db_to_vol
#define n31_codec_set_volume     chg_set_volume
#define n31_codec_set_mute       chg_set_mute
#endif

class IOAudio2Device : public IOService {
    OSDeclareDefaultStructors(IOAudio2Device)
    IOLock *fLock;
    IOWorkLoop *fLoop;
    IOTimerEventSource *fTimer;
    IOBufferMemoryDescriptor *fStatusBuf;
    IOBufferMemoryDescriptor *fOutRingBuf;
    IOBufferMemoryDescriptor *fInRingBuf;
    volatile IOAudio2EngineStatus *fStatus;
    uint8_t *fOutVirt, *fInVirt;
    uint32_t fOutPhys, fInPhys;
    uint32_t fSampleRate;
    uint32_t fPrevTxOff;
    uint32_t fVolMaster;
    uint32_t fVolOut;
    bool     fMuteOut;
    bool     fMuteHP;
    bool     fMuteSpk;
    bool     fMuteDmut;
    bool     fRunning;
    bool     fOutActive;
    bool     fInActive;
    uint32_t fStartCount;
    uint32_t fRunTicks;
    uint32_t fRunNzTicks;
    int32_t  fRunPeak;
    static void audioTick(OSObject *owner, IOTimerEventSource *src);
    void onTick(void);
    void publishAudioProperties(void);
public:
    virtual bool start(IOService *provider);
    virtual void free(void);
    virtual IOReturn setProperties(OSObject *properties);
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
    IOReturn startIO(void);
    IOReturn stopIO(void);
    IOReturn setControlValue(uint32_t ctrlId, uint32_t val, uint32_t *outVal);
    IOReturn setSampleRate(uint32_t hz);
    IOReturn setStreamActive(uint32_t streamId, bool active);
    IOReturn mapMemory(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory);
};

class IOAudio2DeviceUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IOAudio2DeviceUserClient)
    IOAudio2Device *fDev;
    mach_port_t fNotifPort;
    uint32_t fNotifRef;
    void sendStateNotif(uint32_t msgType);
public:
    virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *props);
    virtual bool start(IOService *provider);
    virtual IOReturn clientClose(void);
    virtual IOService *getService(void);
    virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t ref);
    virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 ref);
    virtual IOReturn setProperties(OSObject *properties);
    virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *ref);
};

OSDefineMetaClassAndStructors(IOAudio2Device, IOService)
OSDefineMetaClassAndStructors(IOAudio2DeviceUserClient, IOUserClient)

void IOAudio2Device::publishAudioProperties(void)
{
    int ios_ver = 6;
    (void)PE_parse_boot_argn("ios_ver", &ios_ver, sizeof(ios_ver));
    setName("N31AudioCodec");
    setProperty("device UID", (ios_ver == 1) ? "WM8758 Output Device audio0" : "Codec");
    setProperty("device name", "Nano 7G Audio");
    setProperty("device manufacturer", "Apple");
    setProperty("transport type", 0x626c746eu, 32); /* 'bltn' */
    setProperty("clock domain", 1u, 32);
    setProperty("sample rate", ((unsigned long long)fSampleRate) << 32, 64);
    setProperty("io buffer frame size", (unsigned long long)N31_AUDIO_RING_FRAMES, 32);
    setProperty("input latency", 64u, 32);
    setProperty("output latency", 64u, 32);
    setProperty("input safety offset", 64u, 32);
    setProperty("output safety offset", 64u, 32);
    setProperty("is running", fRunning);
    setProperty("exclusive access owner", (unsigned long long)0xFFFFFFFFu, 32);

    OSArray *outs = OSArray::withCapacity(1);
    OSDictionary *so = make_stream_dict(N31_STREAM_OUT_ID, 0x0302u);
    if (outs && so) { outs->setObject(so); setProperty("output streams", outs); }
    if (so) so->release();
    if (outs) outs->release();

    OSArray *ins = OSArray::withCapacity(1);
    OSDictionary *si = make_stream_dict(N31_STREAM_IN_ID, 0x0201u);
    if (ins && si) { ins->setObject(si); setProperty("input streams", ins); }
    if (si) si->release();
    if (ins) ins->release();

    OSArray *ctrls = OSArray::withCapacity(20);
    if (ctrls) {
        OSDictionary *c;
        /* Per-port Volume & Mute controls for CoreAudio output routing:
         * elem 0 = Master, 1 = Headphones ('phpw'), 2 = LineOut ('plou'), 4 = Speaker ('pspk').
         * Calibrated to -48..0 dB (96 x 0.5 dB steps; val=0 = -90 dB hardware mute) so low/mid
         * iOS slider positions remain comfortably audible on EarPods instead of -45 dB whisper. */
        static const uint32_t kOutElems[4] = { 0u, 1u, 2u, 4u };
        for (unsigned ei = 0; ei < 4u; ei++) {
            uint32_t el = kOutElems[ei];
            c = make_vol_ctrl(10u + ei * 2u, 0x6f757470u /* 'outp' */, el, fVolOut, -48, 0, "Output Volume");
            if (c) { ctrls->setObject(c); c->release(); }
            c = make_ctrl_dict(11u + ei * 2u, 0x746f676cu /* 'togl' */,
                               0x6d757465u /* 'mute' */, 0x6f757470u, el,
                               fMuteOut ? 1 : 0, false, "Output Mute");
            if (c) { ctrls->setObject(c); c->release(); }
        }
        /* Input Volume & Mute (elem 0 Master, 1 IntMic, 2 ExtMic): -12 dB .. +40 dB (0 dB default = 24) */
        for (unsigned el = 0; el < 3u; el++) {
            c = make_vol_ctrl(20u + el * 2u, 0x696e7074u /* 'inpt' */, el, 24u, -12, 40, "Input Gain");
            if (c) { ctrls->setObject(c); c->release(); }
            c = make_ctrl_dict(21u + el * 2u, 0x746f676cu, 0x6d757465u,
                               0x696e7074u, el, 0, false, "Input Mute");
            if (c) { ctrls->setObject(c); c->release(); }
        }
        /* Jack Detect controls ('jack' on outp elem 1=Headphones, outp elem 0, inpt elem 0/1/2, glob elem 0) */
        c = make_ctrl_dict(30u, 0x746f676cu, 0x6a61636bu /* 'jack' */, 0x6f757470u, 1u, 1, true, "Headphone Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        c = make_ctrl_dict(31u, 0x746f676cu, 0x6a61636bu, 0x6f757470u, 0u, 1, true, "Output Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        c = make_ctrl_dict(32u, 0x746f676cu, 0x6a61636bu, 0x696e7074u, 0u, 1, true, "Headset Mic Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        c = make_ctrl_dict(35u, 0x746f676cu, 0x6a61636bu, 0x696e7074u, 1u, 1, true, "Built-in Mic Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        c = make_ctrl_dict(36u, 0x746f676cu, 0x6a61636bu, 0x696e7074u, 2u, 1, true, "External Mic Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        c = make_ctrl_dict(33u, 0x746f676cu, 0x6a61636bu, 0x676c6f62u /* 'glob' */, 0u, 1, true, "Global Jack");
        if (c) { ctrls->setObject(c); c->release(); }
        /* Global Headset Jack Descriptor ('head' = 'jdhs' wired headset with mic) */
        c = make_ctrl_dict(34u, 0x736c6374u /* 'slct' */, 0x68656164u /* 'head' */,
                           0x676c6f62u /* 'glob' */, 0u, 0x6a646873u /* 'jdhs' */, true, "Jack State");
        if (c) {
            OSArray *sels = OSArray::withCapacity(2);
            OSDictionary *s0 = OSDictionary::withCapacity(2);
            OSDictionary *s1 = OSDictionary::withCapacity(2);
            if (sels && s0 && s1) {
                OSNumber *v0 = OSNumber::withNumber((unsigned long long)0x6a646873u, 32);
                OSString *n0 = OSString::withCString("Headset");
                if (v0) { s0->setObject("value", v0); v0->release(); }
                if (n0) { s0->setObject("name", n0); n0->release(); }
                OSNumber *v1 = OSNumber::withNumber((unsigned long long)0x6a646870u, 32);
                OSString *n1 = OSString::withCString("Headphones");
                if (v1) { s1->setObject("value", v1); v1->release(); }
                if (n1) { s1->setObject("name", n1); n1->release(); }
                sels->setObject(s0); sels->setObject(s1);
                c->setObject("selectors", sels);
            }
            if (s0) s0->release(); if (s1) s1->release(); if (sels) sels->release();
            ctrls->setObject(c); c->release();
        }
        /* Output Data Source ('head' = Headphones, 'line' = Line Out) */
        OSDictionary *cDOut = make_ctrl_dict(40u, 0x736c6374u /* 'slct' */,
                                             0x64737263u /* 'dsrc' */, 0x6f757470u, 0u,
                                             0x68656164u /* 'head' */, false, "Output Source");
        if (cDOut) {
            OSArray *sels = OSArray::withCapacity(2);
            OSDictionary *s0 = OSDictionary::withCapacity(2);
            OSDictionary *s1 = OSDictionary::withCapacity(2);
            if (sels && s0 && s1) {
                OSNumber *v0 = OSNumber::withNumber((unsigned long long)0x68656164u, 32);
                OSString *n0 = OSString::withCString("Headphones");
                if (v0) { s0->setObject("value", v0); v0->release(); }
                if (n0) { s0->setObject("name", n0); n0->release(); }
                OSNumber *v1 = OSNumber::withNumber((unsigned long long)0x6c696e65u, 32);
                OSString *n1 = OSString::withCString("Line Out");
                if (v1) { s1->setObject("value", v1); v1->release(); }
                if (n1) { s1->setObject("name", n1); n1->release(); }
                sels->setObject(s0);
                sels->setObject(s1);
                cDOut->setObject("selectors", sels);
            }
            if (s0) s0->release();
            if (s1) s1->release();
            if (sels) sels->release();
            ctrls->setObject(cDOut);
            cDOut->release();
        }
        /* Input Data Source ('emic' = Wired Headset Mic, 'imic' = Internal Mic) */
        OSDictionary *cDIn = make_ctrl_dict(41u, 0x736c6374u,
                                            0x64737263u, 0x696e7074u, 0u,
                                            0x656d6963u /* 'emic' */, false, "Input Source");
        if (cDIn) {
            OSArray *sels = OSArray::withCapacity(2);
            OSDictionary *s0 = OSDictionary::withCapacity(2);
            OSDictionary *s1 = OSDictionary::withCapacity(2);
            if (sels && s0 && s1) {
                OSNumber *v0 = OSNumber::withNumber((unsigned long long)0x656d6963u, 32);
                OSString *n0 = OSString::withCString("External Microphone");
                if (v0) { s0->setObject("value", v0); v0->release(); }
                if (n0) { s0->setObject("name", n0); n0->release(); }
                OSNumber *v1 = OSNumber::withNumber((unsigned long long)0x696d6963u, 32);
                OSString *n1 = OSString::withCString("Internal Microphone");
                if (v1) { s1->setObject("value", v1); v1->release(); }
                if (n1) { s1->setObject("name", n1); n1->release(); }
                sels->setObject(s0);
                sels->setObject(s1);
                cDIn->setObject("selectors", sels);
            }
            if (s0) s0->release();
            if (s1) s1->release();
            if (sels) sels->release();
            ctrls->setObject(cDIn);
            cDIn->release();
        }
        /* Digital Mute controls ('dmut' = 0x646d7574) required by VirtualAudio RoutingManager */
        for (unsigned ei = 0; ei < 4u; ei++) {
            uint32_t el = kOutElems[ei];
            c = make_ctrl_dict(50u + ei, 0x746f676cu /* 'togl' */,
                               0x646d7574u /* 'dmut' */, 0x6f757470u, el,
                               0, false, "Output Digital Mute");
            if (c) { ctrls->setObject(c); c->release(); }
        }
        for (unsigned el = 0; el < 3u; el++) {
            c = make_ctrl_dict(54u + el, 0x746f676cu /* 'togl' */,
                               0x646d7574u /* 'dmut' */, 0x696e7074u, el,
                               0, false, "Input Digital Mute");
            if (c) { ctrls->setObject(c); c->release(); }
        }
        /* Volume offset controls ('voff' = 0x766f6666) and play-through toggle ('fm2r' on 'ptru')
         * required by iOS 1/2 VirtualAudio and MeCCA routing */
        if (ios_ver >= 1 && ios_ver <= 2) {
            for (unsigned ei = 0; ei < 4u; ei++) {
                uint32_t el = kOutElems[ei];
                c = make_vol_ctrl(60u + ei, 0x6f757470u /* 'outp' */, el,
                                  24u, -12, 12, "Output Volume Offset", 0x766f6666u /* 'voff' */);
                if (c) { ctrls->setObject(c); c->release(); }
            }
            c = make_ctrl_dict(64u, 0x746f676cu /* 'togl' */,
                               0x666d3272u /* 'fm2r' */, 0x70747275u /* 'ptru' */, 0u,
                               0, false, "FM Playthrough");
            if (c) { ctrls->setObject(c); c->release(); }
        }
        setProperty("controls", ctrls);
        ctrls->release();
    }
}

bool IOAudio2Device::start(IOService *provider)
{
    if (!IOService::start(provider)) return false;
    fLock = IOLockAlloc();
    fSampleRate = 44100u;
    fPrevTxOff = 0u;
    fVolMaster = 96u;  /* 0 dB on -48..0 dB (96-step) curve */
    fVolOut = 64u;     /* -16 dB comfortable headphone default */
    fMuteOut = false;
    fMuteHP = false;
    fMuteSpk = false;
    fMuteDmut = false;
    fRunning = false;
    fOutActive = true;
    fInActive = false;
    fStartCount = 0u;
    fRunTicks = 0u;
    fRunNzTicks = 0u;
    fRunPeak = 0;

    fStatusBuf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096u, 4096u);
    fOutRingBuf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, N31_AUDIO_RING_BYTES, 4096u);
    fInRingBuf = IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, N31_AUDIO_RING_BYTES, 4096u);
    if (!fLock || !fStatusBuf || !fOutRingBuf || !fInRingBuf) return false;

    fStatus  = (volatile IOAudio2EngineStatus *)fStatusBuf->getBytesNoCopy();
    fOutVirt = (uint8_t *)fOutRingBuf->getBytesNoCopy();
    fInVirt  = (uint8_t *)fInRingBuf->getBytesNoCopy();
    fOutPhys = (uint32_t)pmap_extract(kernel_pmap, (vm_offset_t)fOutVirt);
    fInPhys  = (uint32_t)pmap_extract(kernel_pmap, (vm_offset_t)fInVirt);
    bzero((void *)fStatus, 4096u);
    bzero(fOutVirt, N31_AUDIO_RING_BYTES);
    bzero(fInVirt,  N31_AUDIO_RING_BYTES);
    fStatus->mSeed = 1ULL;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    fSampleRate = 48000u;
    gChgStatus = fStatus;
#endif

    fLoop = IOWorkLoop::workLoop();
    fTimer = IOTimerEventSource::timerEventSource(this, audioTick);
    if (!fLoop || !fTimer || fLoop->addEventSource(fTimer) != kIOReturnSuccess) return false;

    publishAudioProperties();
    IOLog("IOAudio2Device: published N31 Codec (out_pa=0x%08x in_pa=0x%08x ring=%u frames)\n",
          fOutPhys, fInPhys, N31_AUDIO_RING_FRAMES);
    return true;
}

void IOAudio2Device::free(void)
{
    if (fTimer) fTimer->cancelTimeout();
    if (fLoop && fTimer) fLoop->removeEventSource(fTimer);
    if (fTimer) fTimer->release();
    if (fLoop) fLoop->release();
    if (fStatusBuf) fStatusBuf->release();
    if (fOutRingBuf) fOutRingBuf->release();
    if (fInRingBuf) fInRingBuf->release();
    if (fLock) IOLockFree(fLock);
    IOService::free();
}

void IOAudio2Device::audioTick(OSObject *owner, IOTimerEventSource *src)
{
    IOAudio2Device *dev = OSDynamicCast(IOAudio2Device, owner);
    if (dev) dev->onTick();
    if (dev && dev->fRunning) src->setTimeoutMS(10);
}

void IOAudio2Device::onTick(void)
{
    IOLockLock(fLock);
    if (!fRunning) { IOLockUnlock(fLock); return; }
    /* Flush userland-written PCM to physical DRAM for DMA1 ch2 (I2S0 TX) */
    n31_mbx_dcache_clean(fOutVirt, N31_AUDIO_RING_BYTES);
    /* Sample sparse PCM words across the ring to detect non-zero audio even before CoreAudio's 5s idle silence */
    fRunTicks++;
    {
        const int16_t *pcm = (const int16_t *)fOutVirt;
        int32_t pk = 0;
        for (uint32_t i = 0; i < N31_AUDIO_RING_BYTES / 2u; i += 64u) {
            int32_t v = pcm[i];
            if (v < 0) v = -v;
            if (v > pk) pk = v;
        }
        if (pk > 0) {
            fRunNzTicks++;
            if (pk > fRunPeak) fRunPeak = pk;
        }
    }
    if (fInActive) {
        /* Invalidate D-cache so userland reads fresh mic PCM from DMA1 ch3 (I2S0 RX) */
        n31_mbx_dcache_inv(fInVirt, N31_AUDIO_RING_BYTES);
    }
    uint32_t cur_pa = n31_i2s0_dma_src_phys();
    if (cur_pa >= fOutPhys && cur_pa < fOutPhys + N31_AUDIO_RING_BYTES) {
        uint32_t off = cur_pa - fOutPhys;
        if (off < fPrevTxOff) {
            /* Hardware DMA wrapped around ring boundary -> advance zero-timestamp! */
            uint64_t new_st = fStatus->mSampleTime + N31_AUDIO_RING_FRAMES;
            uint64_t new_ht = mach_absolute_time();
            __asm__ volatile("dmb sy" ::: "memory");
            fStatus->mSampleTime = new_st;
            fStatus->mHostTime   = new_ht;
            __asm__ volatile("dmb sy" ::: "memory");
        }
        fPrevTxOff = off;
    }
    IOLockUnlock(fLock);
}

IOReturn IOAudio2Device::startIO(void)
{
    IOLockLock(fLock);
    if (!fRunning) {
        bzero(fOutVirt, N31_AUDIO_RING_BYTES);
        n31_mbx_dcache_clean(fOutVirt, N31_AUDIO_RING_BYTES);
        fPrevTxOff = 0u;
        fRunTicks = 0u;
        fRunNzTicks = 0u;
        fRunPeak = 0;
        fStatus->mSampleTime = 0ULL;
        fStatus->mHostTime   = mach_absolute_time();
        fStatus->mSeed++;
        __asm__ volatile("dmb sy" ::: "memory");
        /* Ensure CLI1599A1 HP output is unmuted and at current gain when CoreAudio starts IO */
        if (!fMuteOut && !fMuteDmut && fVolOut > 0u && fVolMaster > 0u) {
            int32_t db_m = ((int32_t)fVolMaster - 96) / 2;
            int32_t db_h = ((int32_t)fVolOut - 96) / 2;
            n31_codec_set_mute(false);
            n31_codec_set_volume(n31_codec_db_to_reg(db_m + db_h));
        }
        n31_i2s0_start_ring(fOutPhys, N31_AUDIO_RING_BYTES, fSampleRate);
        /* Always enable RX ring when fInActive is set, OR on iOS <= 3 where VirtualAudio
         * may not issue SetStreamActive(sel=6) before StartIO. */
        int ios_ver = 6;
        (void)PE_parse_boot_argn("ios_ver", &ios_ver, sizeof(ios_ver));
        bool want_in = fInActive || (ios_ver >= 1 && ios_ver <= 3);
        if (want_in) {
            fInActive = true;
            bzero(fInVirt, N31_AUDIO_RING_BYTES);
            n31_mbx_dcache_clean(fInVirt, N31_AUDIO_RING_BYTES);
            n31_codec_enable_mic(true);
            n31_i2s0_start_rx_ring(fInPhys, N31_AUDIO_RING_BYTES, fSampleRate);
        }
        fRunning = true;
        setProperty("is running", true);
#if !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        fTimer->setTimeoutMS(10);       /* chagallte: I2S0 period IRQ instead (chg_period) */
#endif
        fStartCount++;
        IOLog("IOAudio2Device: StartIO #%u rate=%uHz inActive=%u\n",
              fStartCount, fSampleRate, (unsigned)fInActive);
    }
    IOLockUnlock(fLock);
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::stopIO(void)
{
    IOLockLock(fLock);
    if (fRunning) {
        uint32_t tx_pa = n31_i2s0_dma_src_phys();
        uint32_t rx_pa = n31_i2s0_rx_dma_dst_phys();
        uint32_t tx_off = (tx_pa >= fOutPhys && tx_pa < fOutPhys + N31_AUDIO_RING_BYTES) ? (tx_pa - fOutPhys) : 0xffffffffu;
        uint32_t rx_off = (rx_pa >= fInPhys && rx_pa < fInPhys + N31_AUDIO_RING_BYTES) ? (rx_pa - fInPhys) : 0xffffffffu;
        uint32_t nz = 0, rx_nz = 0;
        int32_t tx_pk = 0, rx_pk = 0;
        const int16_t *pcm = (const int16_t *)fOutVirt;
        for (uint32_t i = 0; i < N31_AUDIO_RING_BYTES / 2u; i++) {
            int32_t v = pcm[i];
            if (v != 0) {
                nz++;
                if (v < 0) v = -v;
                if (v > tx_pk) tx_pk = v;
            }
        }
        if (fInActive) {
            n31_mbx_dcache_inv(fInVirt, N31_AUDIO_RING_BYTES);
            const int16_t *rpcm = (const int16_t *)fInVirt;
            for (uint32_t i = 0; i < N31_AUDIO_RING_BYTES / 2u; i++) {
                int32_t v = rpcm[i];
                if (v != 0) {
                    rx_nz++;
                    if (v < 0) v = -v;
                    if (v > rx_pk) rx_pk = v;
                }
            }
        }
        uint32_t dma_ctrl = gDma1 ? mm_r32(gDma1, DMA1_CH2_OFF + 0x10u) : 0u;
        uint32_t i2s_08   = gI2s0 ? mm_r32(gI2s0, 0x08u) : 0u;
        uint32_t i2s_40   = gI2s0 ? mm_r32(gI2s0, 0x40u) : 0u;
        fRunning = false;
        fTimer->cancelTimeout();
        n31_i2s0_stop_ring();
        n31_codec_set_mute(true); /* Mute idle HP amp to save power and eliminate hiss */
        if (fInActive) {
            n31_i2s0_stop_rx_ring();
            n31_codec_enable_mic(false);
        }
        setProperty("is running", false);
        IOLog("IOAudio2Device: StopIO (samples=%llu tx_off=%u rx_off=%u tx_nz=%u(pk=%d) run_nz=%u/%u(pk=%d) rx_nz=%u(pk=%d) i2s08=0x%x i2s40=0x%x dma10=0x%x)\n",
              (unsigned long long)fStatus->mSampleTime, tx_off, rx_off, nz, (int)tx_pk,
              fRunNzTicks, fRunTicks, (int)fRunPeak,
              rx_nz, (int)rx_pk, i2s_08, i2s_40, dma_ctrl);
    }
    IOLockUnlock(fLock);
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::setControlValue(uint32_t ctrlId, uint32_t val, uint32_t *outVal)
{
    IOLockLock(fLock);
    uint32_t actual = val;
    if (ctrlId == 10u || ctrlId == 12u || ctrlId == 14u || ctrlId == 16u) {
        if (actual > 96u) actual = 96u;
        /* Track Master (10) and Headphones (12) separately; ignore LineOut (14) / Speaker (16)
         * so VirtualAudio writing 0 dB to Speaker never clobbers Headphone attenuation! */
        if (ctrlId == 10u) fVolMaster = actual;
        else if (ctrlId == 12u) fVolOut = actual;
        if (ctrlId == 10u || ctrlId == 12u) {
            bool muted = fMuteOut || fMuteDmut || (fVolOut == 0u) || (fVolMaster == 0u);
            if (muted) {
                n31_codec_set_volume(0x40u); /* -90 dB hardware mute */
                n31_codec_set_mute(true);
            } else {
                n31_codec_set_mute(false);
                int32_t db_m = ((int32_t)fVolMaster - 96) / 2;
                int32_t db_h = ((int32_t)fVolOut - 96) / 2;
                int32_t total_db = db_m + db_h;
                uint8_t reg_v = n31_codec_db_to_reg(total_db);
                n31_codec_set_volume(reg_v);
                IOLog("IOAudio2Device: HP vol ctrl=%u val=%u (m=%ddB hp=%ddB -> %ddB reg=0x%02x)\n",
                      ctrlId, actual, (int)db_m, (int)db_h, (int)total_db, (unsigned)reg_v);
            }
        }
    } else if (ctrlId == 11u || ctrlId == 13u || ctrlId == 15u || ctrlId == 17u ||
               (ctrlId >= 50u && ctrlId <= 53u)) {
        bool m = (val != 0u);
        actual = m ? 1u : 0u;
        if (ctrlId == 11u) fMuteOut = m;
        else if (ctrlId == 13u) fMuteHP = m;
        else if (ctrlId == 17u) fMuteSpk = m;
        else if (ctrlId == 50u) fMuteDmut = m;
        bool muted = fMuteOut || fMuteDmut || (fVolOut == 0u) || (fVolMaster == 0u);
        n31_codec_set_mute(muted);
    }
    if (outVal) *outVal = actual;
    IOLockUnlock(fLock);
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::setSampleRate(uint32_t hz)
{
    if (hz != 44100u && hz != 48000u) hz = 44100u;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    hz = 48000u;
#endif
    IOLockLock(fLock);
    fSampleRate = hz;
    setProperty("sample rate", ((unsigned long long)fSampleRate) << 32, 64);
    IOLockUnlock(fLock);
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::setStreamActive(uint32_t streamId, bool active)
{
    IOLockLock(fLock);
    if (streamId == N31_STREAM_OUT_ID) {
        fOutActive = active;
    } else if (streamId == N31_STREAM_IN_ID) {
        fInActive = active;
        if (fRunning) {
            if (active) {
                n31_codec_enable_mic(true);
                n31_i2s0_start_rx_ring(fInPhys, N31_AUDIO_RING_BYTES, fSampleRate);
            } else {
                n31_i2s0_stop_rx_ring();
                n31_codec_enable_mic(false);
            }
        }
    }
    IOLockUnlock(fLock);
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::mapMemory(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    if (!options || !memory) return kIOReturnBadArgument;
    IOBufferMemoryDescriptor *buf = NULL;
    if (type == 0u) buf = fStatusBuf;
    else if (type == (0x10000000u + N31_STREAM_OUT_ID)) buf = fOutRingBuf;
    else if (type == (0x10000000u + N31_STREAM_IN_ID))  buf = fInRingBuf;
    if (!buf) return kIOReturnBadArgument;
    buf->retain();
    *options = 0;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    if (buf == fOutRingBuf) *options = kIOMapInhibitCache;   /* IDMA reads DRAM directly, no cleaning tick */
#endif
    *memory = buf;
    return kIOReturnSuccess;
}

IOReturn IOAudio2Device::setProperties(OSObject *properties)
{
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (dict) {
        OSObject *owner = dict->getObject("exclusive access owner");
        if (owner) {
            setProperty("exclusive access owner", owner);
            return kIOReturnSuccess;
        }
    }
    return IOService::setProperties(properties);
}

IOReturn IOAudio2Device::newUserClient(task_t task, void *security, UInt32 type,
                                       OSDictionary *properties, IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = NULL;
    IOAudio2DeviceUserClient *uc = new IOAudio2DeviceUserClient;
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(task, security, type, properties)) { uc->release(); return kIOReturnNoMemory; }
    if (!uc->attach(this)) { uc->release(); return kIOReturnError; }
    if (!uc->start(this)) { uc->detach(this); uc->release(); return kIOReturnError; }
    *handler = uc;
    IOLog("IOAudio2Device: UserClient opened pid=%d type=%u\n", proc_selfpid(), (unsigned)type);
    return kIOReturnSuccess;
}

bool IOAudio2DeviceUserClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *props)
{
    fDev = NULL; fNotifPort = MACH_PORT_NULL; fNotifRef = 0;
    return IOUserClient::initWithTask(task, security, type, props);
}

bool IOAudio2DeviceUserClient::start(IOService *provider)
{
    if (!IOUserClient::start(provider)) return false;
    fDev = OSDynamicCast(IOAudio2Device, provider);
    return fDev != NULL;
}

IOReturn IOAudio2DeviceUserClient::clientClose(void)
{
    IOLog("IOAudio2Device: UserClient closed\n");
    if (fDev) {
        fDev->stopIO();
        fDev->setProperty("exclusive access owner", (unsigned long long)0xFFFFFFFFu, 32);
        fDev = NULL;
    }
    if (fNotifPort) { releaseNotificationPort(fNotifPort); fNotifPort = MACH_PORT_NULL; }
    terminate();
    return kIOReturnSuccess;
}

IOService *IOAudio2DeviceUserClient::getService(void) { return fDev; }

IOReturn IOAudio2DeviceUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t ref)
{
    IOLog("IOAudio2Device: registerNotificationPort type=%u ref=%u\n", (unsigned)type, (unsigned)ref);
    if (fNotifPort) releaseNotificationPort(fNotifPort);
    fNotifPort = port;
    fNotifRef = (uint32_t)ref;
    return kIOReturnSuccess;
}

IOReturn IOAudio2DeviceUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 ref)
{
    return registerNotificationPort(port, type, (io_user_reference_t)ref);
}

IOReturn IOAudio2DeviceUserClient::setProperties(OSObject *properties)
{
    if (fDev) return fDev->setProperties(properties);
    return kIOReturnNotAttached;
}

IOReturn IOAudio2DeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    IOReturn r = fDev ? fDev->mapMemory(type, options, memory) : kIOReturnNotAttached;
    IOLog("IOAudio2Device: clientMemoryForType type=0x%x -> 0x%x\n", (unsigned)type, (unsigned)r);
    return r;
}

void IOAudio2DeviceUserClient::sendStateNotif(uint32_t msgType)
{
    mach_port_t port = fNotifPort;
    if (port == MACH_PORT_NULL) return;
    struct {
        mach_msg_header_t hdr;
        uint32_t          refcon;
        uint32_t          count;
        uint32_t          obj_id;
        uint32_t          ntype;
        uint32_t          data[6];
    } msg;
    bzero(&msg, sizeof(msg));
    msg.hdr.msgh_bits        = MACH_MSGH_BITS(MACH_MSG_TYPE_COPY_SEND, 0);
    msg.hdr.msgh_size        = sizeof(msg);
    msg.hdr.msgh_remote_port = port;
    msg.hdr.msgh_local_port  = MACH_PORT_NULL;
    msg.hdr.msgh_id          = 0;
    msg.refcon               = fNotifRef;
    msg.count                = 1u;
    msg.obj_id               = 0u;
    msg.ntype                = msgType;
    (void)mach_msg_send_from_kernel_proper(&msg.hdr, sizeof(msg));
}

IOReturn IOAudio2DeviceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                  IOExternalMethodDispatch *, OSObject *, void *)
{
    if (!fDev || !args) return kIOReturnBadArgument;
    static unsigned sExtLogs = 0;
    if (sExtLogs < 32u) {
        sExtLogs++;
        IOLog("IOAudio2Device: extMethod sel=%u sin=%u stin=%u sout=%u stout=%u in0=%llu in1=%llu\n",
              selector, args->scalarInputCount, args->structureInputSize,
              args->scalarOutputCount, args->structureOutputSize,
              (args->scalarInputCount >= 1 && args->scalarInput) ? (unsigned long long)args->scalarInput[0] : 0ULL,
              (args->scalarInputCount >= 2 && args->scalarInput) ? (unsigned long long)args->scalarInput[1] : 0ULL);
    }
    switch (selector) {
    case 0: { /* StartIO */
        IOReturn r = fDev->startIO();
        if (r == kIOReturnSuccess) sendStateNotif(0x676f696eu /* 'goin' */);
        return r;
    }
    case 1: { /* StopIO */
        IOReturn r = fDev->stopIO();
        if (r == kIOReturnSuccess) sendStateNotif(0x68616c74u /* 'halt' */);
        return r;
    }
    case 2: /* SetControlValue: in[0]=ctrlID, in[1]=val -> out[0]=actual */
        if (args->scalarInputCount >= 2 && args->scalarInput) {
            uint32_t actual = 0;
            IOReturn r = fDev->setControlValue((uint32_t)args->scalarInput[0],
                                               (uint32_t)args->scalarInput[1], &actual);
            if (args->scalarOutputCount >= 1 && args->scalarOutput)
                args->scalarOutput[0] = actual;
            return r;
        }
        return kIOReturnBadArgument;
    case 3: /* PerformConfigChange ack */
        return kIOReturnSuccess;
    case 4: /* SetNominalSampleRate: 8-byte Fixed64 Q32.32 */
        if (args->structureInput && args->structureInputSize >= 8) {
            uint64_t q32 = 0;
            memcpy(&q32, args->structureInput, 8);
            return fDev->setSampleRate((uint32_t)(q32 >> 32));
        }
        return kIOReturnSuccess;
    case 5: /* SetStreamFormat */
        return kIOReturnSuccess;
    case 6: /* SetStreamActive: in[0]=streamID, in[1]=isActive */
        if (args->scalarInputCount >= 2 && args->scalarInput) {
            return fDev->setStreamActive((uint32_t)args->scalarInput[0],
                                         args->scalarInput[1] != 0);
        }
        return kIOReturnBadArgument;
    default:
        return kIOReturnUnsupported;
    }
}

/* =========================================================================
 * 4. Platform Registration Entrypoint
 * ========================================================================= */
static IOMemoryDescriptor *dSpi0, *dI2s0, *dDma1, *dUart1, *dGpio, *dClk, *dUsec;
static IOMemoryMap        *mSpi0, *mI2s0, *mDma1, *mUart1, *mGpio, *mClk, *mUsec;

static volatile uint8_t *map_mmio(uint32_t phys, IOMemoryDescriptor **od, IOMemoryMap **om)
{
    *od = IOMemoryDescriptor::withPhysicalAddress(phys, 4096u, kIODirectionInOut);
    *om = *od ? (*od)->map(kIOMapInhibitCache) : NULL;
    return (*om && (*om)->getAddress()) ? (volatile uint8_t *)(*om)->getAddress() : NULL;
}

/* ============================================================================
 * 5. AppleKeyStore & IOAESAccelerator (iOS 4.2.1 Keychain, BT Link Keys & Escrow Bag)
 *    Always-unlocked device keybag for N31 so securityd starts immediately (no 60s
 *    WaitForCryptoService stall) and BTServer / lockdownd / apps persist Keychain items.
 * ============================================================================ */

class AppleKeyStoreUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleKeyStoreUserClient);
public:
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);
};

class AppleKeyStore : public IOService {
    OSDeclareDefaultStructors(AppleKeyStore);
public:
    virtual IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};

class IOAESAcceleratorUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IOAESAcceleratorUserClient);
public:
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);
};

class IOAESAccelerator : public IOService {
    OSDeclareDefaultStructors(IOAESAccelerator);
public:
    virtual IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};

class AppleMobileFileIntegrityUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleMobileFileIntegrityUserClient);
public:
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);
};

class AppleMobileFileIntegrity : public IOService {
    OSDeclareDefaultStructors(AppleMobileFileIntegrity);
public:
    virtual IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};

class AppleDiagnosticDataAccessReadOnly : public IOService {
    OSDeclareDefaultStructors(AppleDiagnosticDataAccessReadOnly);
};

OSDefineMetaClassAndStructors(AppleKeyStoreUserClient, IOUserClient);
OSDefineMetaClassAndStructors(AppleKeyStore, IOService);
OSDefineMetaClassAndStructors(IOAESAcceleratorUserClient, IOUserClient);
OSDefineMetaClassAndStructors(IOAESAccelerator, IOService);
OSDefineMetaClassAndStructors(AppleMobileFileIntegrityUserClient, IOUserClient);
OSDefineMetaClassAndStructors(AppleMobileFileIntegrity, IOService);
OSDefineMetaClassAndStructors(AppleDiagnosticDataAccessReadOnly, IOService);

static const uint8_t kN31AksMagic[8] = { 'N', '3', '1', 'A', 'K', 'S', '0', '1' };
static const uint8_t kN31AksMask[32] = {
    0x4e, 0x33, 0x31, 0x4b, 0x65, 0x79, 0x53, 0x74,
    0x6f, 0x72, 0x65, 0x4d, 0x61, 0x73, 0x6b, 0x30,
    0x9a, 0x7c, 0x5e, 0x3f, 0x1d, 0x2b, 0x4c, 0x6d,
    0x8e, 0xaf, 0xc1, 0xd2, 0xe3, 0xf4, 0x05, 0x16
};

extern "C" void proc_selfname(char *buf, int size);

IOReturn AppleKeyStoreUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                 IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
    (void)dispatch; (void)target; (void)reference;
    if (!args) return kIOReturnBadArgument;

    switch (selector) {
    case 0: /* open */
    case 4: /* release keybag */
    case 5: /* set system keybag */
    case 8:
    case 9:
    case 12:
    case 13:
    case 15:
    case 18:
        /* Device-state and secret-management selectors succeed immediately (always unlocked). */
    case 19: /* obliterate class D */
        return kIOReturnSuccess;

    case 2: /* create keybag */
    case 6: /* create keybag with data */
        if (args->scalarOutputCount >= 1) args->scalarOutput[0] = 1;
        return kIOReturnSuccess;

    case 3: { /* copy keybag data (OOL buffer -> structureOutputDescriptor) */
        static const uint8_t kDummyBag[16] = {
            'N','3','1','B','A','G','0','1', 0x01,0x00,0x00,0x00, 0x00,0x00,0x00,0x00
        };
        if (args->structureOutputDescriptor && args->structureOutputDescriptorSize >= sizeof(kDummyBag)) {
            if (args->structureOutputDescriptor->prepare(kIODirectionIn) == kIOReturnSuccess) {
                args->structureOutputDescriptor->writeBytes(0, kDummyBag, sizeof(kDummyBag));
                args->structureOutputDescriptor->complete(kIODirectionIn);
                args->structureOutputDescriptorSize = sizeof(kDummyBag);
            } else {
                args->structureOutputDescriptorSize = 0;
            }
        } else if (args->structureOutput && args->structureOutputSize >= sizeof(kDummyBag)) {
            memcpy(args->structureOutput, kDummyBag, sizeof(kDummyBag));
            args->structureOutputSize = sizeof(kDummyBag);
        } else {
            args->structureOutputSize = 0;
            args->structureOutputDescriptorSize = 0;
        }
        return kIOReturnSuccess;
    }

    case 7: /* GetLockState: 0x06 = no_pin (0x02) | been_unlocked (0x04), locked (0x01)=0 */
        if (args->scalarOutputCount >= 1) args->scalarOutput[0] = 0x06;
        return kIOReturnSuccess;

    case 10: { /* KeyWrap: inKey (N bytes) -> outBuf (N + 8 bytes) */
        const uint8_t *in = (const uint8_t *)args->structureInput;
        uint8_t *out = (uint8_t *)args->structureOutput;
        uint32_t inLen = args->structureInputSize;
        if (!in || !out || args->structureOutputSize < inLen + 8u) return kIOReturnBadArgument;
        uint32_t kcls = (args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 0u;
        memcpy(out, kN31AksMagic, 8u);
        for (uint32_t i = 0; i < inLen; ++i)
            out[8u + i] = (uint8_t)(in[i] ^ kN31AksMask[i & 31u] ^ (uint8_t)(kcls * 17u));
        args->structureOutputSize = inLen + 8u;
        return kIOReturnSuccess;
    }

    case 11: { /* KeyUnwrap: inWrapped (N >= 8 bytes) -> outBuf (N - 8 bytes; NOTE caller buf is only N-8!) */
        const uint8_t *in = (const uint8_t *)args->structureInput;
        uint8_t *out = (uint8_t *)args->structureOutput;
        uint32_t inLen = args->structureInputSize;
        if (!in || !out || inLen < 8u || args->structureOutputSize < inLen - 8u) return kIOReturnBadArgument;
        if (memcmp(in, kN31AksMagic, 8u) != 0) return kIOReturnError;
        uint32_t kcls = (args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 0u;
        uint32_t outLen = inLen - 8u;
        for (uint32_t i = 0; i < outLen; ++i)
            out[i] = (uint8_t)(in[8u + i] ^ kN31AksMask[i & 31u] ^ (uint8_t)(kcls * 17u));
        args->structureOutputSize = outLen;
        return kIOReturnSuccess;
    }

    case 14: /* get system keybag */
        if (args->scalarOutputCount >= 1) args->scalarOutput[0] = 0;
        return kIOReturnSuccess;

    case 17: /* device lock state: 0 = unlocked */
    case 35: /* iOS 10 extended lock state: 0 = unlocked */
        if (args->scalarOutputCount >= 1) args->scalarOutput[0] = 0;
        return kIOReturnSuccess;

    default: {
        /* Unknown iOS 10 selector: report "nothing / unlocked" instead of leaving the caller's outputs as
         * uninitialized kernel stack (that read as "passcode set" on chagallte). */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        static uint8_t seen[64];
        if (selector < 64 && seen[selector] < 3) {
            seen[selector]++;
            char pn[20] = "?";
            proc_selfname(pn, sizeof(pn));
            kprintf("AppleKeyStore: sel=%u by %s sin=%u [%llx %llx] sout=%u strin=%u strout=%u dout=%u\n",
                    (unsigned)selector, pn, args->scalarInputCount,
                    args->scalarInputCount > 0 ? (unsigned long long)args->scalarInput[0] : 0ull,
                    args->scalarInputCount > 1 ? (unsigned long long)args->scalarInput[1] : 0ull,
                    args->scalarOutputCount, args->structureInputSize, args->structureOutputSize,
                    args->structureOutputDescriptor ? (unsigned)args->structureOutputDescriptorSize : 0u);
        }
#else
        IOLog("AppleKeyStore: unhandled selector=%u\n", (unsigned)selector);
#endif
        for (uint32_t i = 0; i < args->scalarOutputCount; i++) args->scalarOutput[i] = 0;
        if (args->structureOutput && args->structureOutputSize) {
            memset(args->structureOutput, 0, args->structureOutputSize);
            args->structureOutputSize = 0;
        }
        if (args->structureOutputDescriptor) args->structureOutputDescriptorSize = 0;
        return kIOReturnSuccess;
    }
    }
}

IOReturn AppleKeyStore::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                      OSDictionary *properties, IOUserClient **handler)
{
    (void)securityID; (void)properties;
    AppleKeyStoreUserClient *uc = new AppleKeyStoreUserClient;
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(owningTask, securityID, type) || !uc->attach(this) || !uc->start(this)) {
        uc->release();
        return kIOReturnError;
    }
    *handler = uc;
    return kIOReturnSuccess;
}

IOReturn IOAESAcceleratorUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
    (void)selector; (void)dispatch; (void)target; (void)reference;
    if (args && args->structureInput && args->structureOutput && args->structureOutputSize > 0) {
        uint32_t n = args->structureInputSize;
        if (n > args->structureOutputSize) n = args->structureOutputSize;
        memcpy(args->structureOutput, args->structureInput, n);
        args->structureOutputSize = n;
    }
    return kIOReturnSuccess;
}

IOReturn IOAESAccelerator::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                         OSDictionary *properties, IOUserClient **handler)
{
    (void)securityID; (void)properties;
    IOAESAcceleratorUserClient *uc = new IOAESAcceleratorUserClient;
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(owningTask, securityID, type) || !uc->attach(this) || !uc->start(this)) {
        uc->release();
        return kIOReturnError;
    }
    *handler = uc;
    return kIOReturnSuccess;
}

extern "C" void *proc_find(int pid);
extern "C" int   proc_rele(void *p);
extern "C" int   cs_entitlements_blob_get(void *p, void **out_start, size_t *out_length);

IOReturn AppleMobileFileIntegrityUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                            IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
    (void)dispatch; (void)target; (void)reference;
    if (!args) return kIOReturnBadArgument;

    if (selector == 1u) {
        /* _SecTaskLoadEntitlements: inStruct = 32-byte audit_token_t (tok[5] = pid)
         * -> outStruct = NUL-terminated XML entitlements plist (strip 8-byte CS_GenericBlob header) */
        if (!args->structureInput || args->structureInputSize < 32u) return kIOReturnBadArgument;
        const uint32_t *tok = (const uint32_t *)args->structureInput;
        int pid = (int)tok[5];
        void *p = proc_find(pid);
        if (!p) {
            args->structureOutputSize = 0;
            return kIOReturnSuccess;
        }
        void *start = NULL;
        size_t length = 0;
        int err = cs_entitlements_blob_get(p, &start, &length);
        proc_rele(p);
        if (err != 0 || !start || length <= 8u) {
            args->structureOutputSize = 0;
            return kIOReturnSuccess;
        }
        const char *xml = (const char *)start + 8u;
        uint32_t xmlLen = (uint32_t)(length - 8u);
        while (xmlLen > 0u && xml[xmlLen - 1u] == '\0') --xmlLen;
        uint32_t outLen = xmlLen + 1u;
        if (!args->structureOutput || outLen > args->structureOutputSize) {
            args->structureOutputSize = 0;
            return kIOReturnNoSpace;
        }
        memcpy(args->structureOutput, xml, xmlLen);
        ((char *)args->structureOutput)[xmlLen] = '\0';
        args->structureOutputSize = outLen;
        return kIOReturnSuccess;
    }

    return kIOReturnSuccess;
}

IOReturn AppleMobileFileIntegrity::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                                 OSDictionary *properties, IOUserClient **handler)
{
    (void)securityID; (void)properties;
    AppleMobileFileIntegrityUserClient *uc = new AppleMobileFileIntegrityUserClient;
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(owningTask, securityID, type) || !uc->attach(this) || !uc->start(this)) {
        uc->release();
        return kIOReturnError;
    }
    *handler = uc;
    return kIOReturnSuccess;
}

/* =========================================================================
 * 5. IOUserEthernetResource + IONetworkInterface (Bluetooth PAN-U Hotspot)
 *    Exact iOS 4.2.1 IOKit.framework IOEthernetController ABI:
 *      sel 0: Create interface (XML props -> uint64_t cookie)
 *      sel 1: Set link status (uint64_t up)
 *      sel 2: Query enabled state (-> uint64_t enabled)
 * ========================================================================= */
class IONetworkInterface : public IOService {
    OSDeclareDefaultStructors(IONetworkInterface)
};
OSDefineMetaClassAndStructors(IONetworkInterface, IOService)

class IONetworkController : public IOService {
    OSDeclareDefaultStructors(IONetworkController)
};
OSDefineMetaClassAndStructors(IONetworkController, IOService)

class IONetworkStackUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IONetworkStackUserClient)
public:
    virtual IOReturn clientClose(void) { terminate(); return kIOReturnSuccess; }
    virtual IOReturn setProperties(OSObject *properties) {
        (void)properties;
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(IONetworkStackUserClient, IOUserClient)

class IONetworkStack : public IOService {
    OSDeclareDefaultStructors(IONetworkStack)
public:
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler) {
        (void)task; (void)security; (void)type; (void)properties;
        IONetworkStackUserClient *uc = new IONetworkStackUserClient;
        if (!uc) return kIOReturnNoMemory;
        if (!uc->init() || !uc->attach(this) || !uc->start(this)) {
            uc->release();
            return kIOReturnError;
        }
        *handler = uc;
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(IONetworkStack, IOService)

class IOUserEthernetResource : public IOService {
    OSDeclareDefaultStructors(IOUserEthernetResource)
public:
    virtual IOReturn newUserClient(task_t task, void *security, UInt32 type,
                                   OSDictionary *properties, IOUserClient **handler);
};

class IOUserEthernetUserClient : public IOUserClient {
    OSDeclareDefaultStructors(IOUserEthernetUserClient)
    IOUserEthernetResource *fRes;
    IONetworkInterface     *fIface;
    mach_port_t             fNotifPort;
    uint64_t                fCookie;
    uint32_t                fUnit;
    bool                    fCreated;
    static void onEnabledChanged(void *ctx, int enabled);
    void sendNotify(void);
    void teardownInterface(void);
public:
    virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *props);
    virtual bool start(IOService *provider);
    virtual IOReturn clientClose(void);
    virtual void free(void);
    virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t ref);
    virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 ref);
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *ref);
};

OSDefineMetaClassAndStructors(IOUserEthernetResource, IOService)
OSDefineMetaClassAndStructors(IOUserEthernetUserClient, IOUserClient)

IOReturn IOUserEthernetResource::newUserClient(task_t task, void *security, UInt32 type,
                                               OSDictionary *properties, IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = NULL;
    IOUserEthernetUserClient *uc = new IOUserEthernetUserClient;
    if (!uc) return kIOReturnNoMemory;
    if (!uc->initWithTask(task, security, type, properties)) { uc->release(); return kIOReturnNoMemory; }
    if (!uc->attach(this)) { uc->release(); return kIOReturnError; }
    if (!uc->start(this)) { uc->detach(this); uc->release(); return kIOReturnError; }
    *handler = uc;
    IOLog("IOUserEthernetResource: UserClient opened pid=%d\n", proc_selfpid());
    return kIOReturnSuccess;
}

bool IOUserEthernetUserClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *props)
{
    if (!IOUserClient::initWithTask(task, security, type, props)) return false;
    fRes = NULL;
    fIface = NULL;
    fNotifPort = MACH_PORT_NULL;
    fCookie = 0;
    fUnit = 0;
    fCreated = false;
    return true;
}

bool IOUserEthernetUserClient::start(IOService *provider)
{
    if (!IOUserClient::start(provider)) return false;
    fRes = OSDynamicCast(IOUserEthernetResource, provider);
    return fRes != NULL;
}

void IOUserEthernetUserClient::sendNotify(void)
{
    mach_port_t port = fNotifPort;
    if (port == MACH_PORT_NULL) return;
    mach_msg_header_t msg;
    bzero(&msg, sizeof(msg));
    msg.msgh_bits        = MACH_MSGH_BITS(MACH_MSG_TYPE_COPY_SEND, 0);
    msg.msgh_size        = sizeof(msg);
    msg.msgh_remote_port = port;
    msg.msgh_local_port  = MACH_PORT_NULL;
    msg.msgh_id          = 0;
    (void)mach_msg_send_from_kernel_proper(&msg, sizeof(msg));
}

void IOUserEthernetUserClient::onEnabledChanged(void *ctx, int enabled)
{
    IOUserEthernetUserClient *self = (IOUserEthernetUserClient *)ctx;
    if (!self) return;
    IOLog("IOUserEthernet: en%u enabled=%d -> notifying BTServer\n", (unsigned)self->fUnit, enabled);
    self->sendNotify();
}

void IOUserEthernetUserClient::teardownInterface(void)
{
    if (fIface) {
        fIface->terminate(kIOServiceSynchronous);
        fIface->release();
        fIface = NULL;
    }
    if (fCreated) {
        uint64_t c = fCookie;
        fCreated = false;
        fCookie = 0;
        n31_ueth_destroy(c);
    }
}

IOReturn IOUserEthernetUserClient::clientClose(void)
{
    fNotifPort = MACH_PORT_NULL;
    teardownInterface();
    terminate();
    return kIOReturnSuccess;
}

void IOUserEthernetUserClient::free(void)
{
    teardownInterface();
    IOUserClient::free();
}

IOReturn IOUserEthernetUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t ref)
{
    (void)type; (void)ref;
    fNotifPort = port;
    return kIOReturnSuccess;
}

IOReturn IOUserEthernetUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 ref)
{
    return registerNotificationPort(port, type, (io_user_reference_t)ref);
}

IOReturn IOUserEthernetUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                                                  IOExternalMethodDispatch *dispatch, OSObject *target, void *ref)
{
    (void)dispatch; (void)target; (void)ref;
    if (!args) return kIOReturnBadArgument;

    if (selector == 0u) {
        /* Create userspace Ethernet interface from IOCFSerialize'd XML dictionary */
        uint8_t mac[6] = { 0x00, 0x1e, 0xc2, 0x31, 0x07, 0x01 };
        OSDictionary *dict = NULL;
        if (args->structureInput && args->structureInputSize > 0 && args->structureInputSize < 16384u) {
            char *xml = (char *)IOMalloc(args->structureInputSize + 1u);
            if (xml) {
                memcpy(xml, args->structureInput, args->structureInputSize);
                xml[args->structureInputSize] = '\0';
                OSObject *obj = OSUnserializeXML(xml, NULL);
                IOFree(xml, args->structureInputSize + 1u);
                dict = OSDynamicCast(OSDictionary, obj);
                if (!dict && obj) obj->release();
            }
        }
        if (dict) {
            OSData *hw = OSDynamicCast(OSData, dict->getObject("HardwareAddress"));
            if (hw && hw->getLength() >= 6u) {
                memcpy(mac, hw->getBytesNoCopy(), 6u);
            }
        }

        uint64_t cookie = 0;
        uint32_t unit = 0;
        int err = n31_ueth_create(mac, onEnabledChanged, this, &cookie, &unit);
        if (err != 0) {
            if (dict) dict->release();
            return kIOReturnError;
        }
        fCookie = cookie;
        fUnit = unit;
        fCreated = true;

        IONetworkInterface *iface = new IONetworkInterface;
        if (iface && iface->init()) {
            char bsdName[16];
            snprintf(bsdName, sizeof(bsdName), "en%u", (unsigned)unit);
            iface->setName(bsdName);
            iface->setProperty("Cookie", (unsigned long long)cookie, 64);
            iface->setProperty("BSD Name", bsdName);
            iface->setProperty("IOInterfaceNamePrefix", "en");
            iface->setProperty("IOInterfaceType", 6ULL, 32);
            iface->setProperty("IOInterfaceUnit", (unsigned long long)unit, 32);
            iface->setProperty("IOBuiltin", kOSBooleanFalse);
            OSData *macData = OSData::withBytes(mac, 6u);
            if (macData) {
                iface->setProperty("IOMACAddress", macData);
                if (fRes) fRes->setProperty("IOMACAddress", macData);
                macData->release();
            }
            if (dict) {
                OSCollectionIterator *it = OSCollectionIterator::withCollection(dict);
                if (it) {
                    const OSSymbol *key;
                    while ((key = OSDynamicCast(OSSymbol, it->getNextObject())) != NULL) {
                        OSObject *v = dict->getObject(key);
                        if (v) iface->setProperty(key, v);
                    }
                    it->release();
                }
            }
            if (iface->attach(fRes)) {
                iface->start(fRes);
                iface->registerService();
                fIface = iface; /* keep retained ref */
            } else {
                iface->release();
            }
        } else if (iface) {
            iface->release();
        }
        if (dict) dict->release();

        if (args->scalarOutput && args->scalarOutputCount >= 1u) {
            args->scalarOutput[0] = cookie;
            args->scalarOutputCount = 1u;
        }
        IOLog("IOUserEthernet: sel=0 created en%u cookie=0x%llx\n", (unsigned)unit, (unsigned long long)cookie);
        return kIOReturnSuccess;
    }

    if (selector == 1u) {
        if (!fCreated || !args->scalarInput || args->scalarInputCount < 1u)
            return kIOReturnBadArgument;
        int up = (args->scalarInput[0] != 0ULL) ? 1 : 0;
        (void)n31_ueth_set_link(fCookie, up);
        return kIOReturnSuccess;
    }

    if (selector == 2u) {
        uint64_t en = fCreated ? (uint64_t)n31_ueth_is_enabled(fCookie) : 0ULL;
        if (args->scalarOutput && args->scalarOutputCount >= 1u) {
            args->scalarOutput[0] = en;
            args->scalarOutputCount = 1u;
        }
        return kIOReturnSuccess;
    }

    return kIOReturnUnsupported;
}

void n31_register_peripherals(IOService *platform)
{
    if (platform) {
        platform->setProperty("IOPlatformSerialNumber", "N31XNU000001");
        if (IOService *prov = platform->getProvider()) {
            prov->setProperty("IOPlatformSerialNumber", "N31XNU000001");
        }
        /* Publish AppleKeyStore + IOAESAccelerator immediately so securityd/BTServer/lockdownd
         * have full Keychain & escrow bag support without a 60s WaitForCryptoService stall. */
        AppleKeyStore *aks = new AppleKeyStore;
        if (aks) {
            if (aks->init() && aks->attach(platform)) {
                aks->setName("AppleKeyStore");
                if (aks->start(platform)) aks->registerService();
                else aks->detach(platform);
            }
            aks->release();
        }
        IOAESAccelerator *aes = new IOAESAccelerator;
        if (aes) {
            if (aes->init() && aes->attach(platform)) {
                aes->setName("IOAESAccelerator");
                if (aes->start(platform)) aes->registerService();
                else aes->detach(platform);
            }
            aes->release();
        }
        AppleMobileFileIntegrity *amfi = new AppleMobileFileIntegrity;
        if (amfi) {
            if (amfi->init() && amfi->attach(platform)) {
                amfi->setName("AppleMobileFileIntegrity");
                if (amfi->start(platform)) amfi->registerService();
                else amfi->detach(platform);
            }
            amfi->release();
        }
        /* Publish AppleDiagnosticDataAccessReadOnly with a valid Apple SysCfg blob
         * ('SCfg') so libMobileGestalt::__copySyscfgData returns immediately instead
         * of stalling lockdownd -> backboardd for 20s waiting for a matching service. */
        AppleDiagnosticDataAccessReadOnly *diag = new AppleDiagnosticDataAccessReadOnly;
        if (diag) {
            if (diag->init() && diag->attach(platform)) {
                struct {
                    uint32_t magic;
                    uint32_t size;
                    uint32_t max_size;
                    uint32_t version;
                    uint32_t reserved;
                    uint32_t num_entries;
                    struct {
                        uint32_t tag;
                        uint8_t  data[16];
                    } entries[5];
                } syscfg;
                bzero(&syscfg, sizeof(syscfg));
                syscfg.magic       = 0x53436667u; /* 'SCfg' */
                syscfg.size        = (uint32_t)sizeof(syscfg);
                syscfg.max_size    = 4096u;
                syscfg.version     = 0x00020000u;
                syscfg.num_entries = 5u;
                syscfg.entries[0].tag = 0x53724e6du; /* 'SrNm' */
                memcpy(syscfg.entries[0].data, "N31XNU000001", 12);
                syscfg.entries[1].tag = 0x4d6f6423u; /* 'Mod#' */
                memcpy(syscfg.entries[1].data, "MD481", 5);
                syscfg.entries[2].tag = 0x5265676eu; /* 'Regn' */
                memcpy(syscfg.entries[2].data, "LL/A", 4);
                syscfg.entries[3].tag = 0x424d6163u; /* 'BMac' */
                static const uint8_t kBtMac[6] = { 0x00, 0x1e, 0xc2, 0x31, 0x07, 0x01 };
                memcpy(syscfg.entries[3].data, kBtMac, 6);
                syscfg.entries[4].tag = 0x574d6163u; /* 'WMac' */
                static const uint8_t kWifiMac[6] = { 0x00, 0x1e, 0xc2, 0x31, 0x07, 0x02 };
                memcpy(syscfg.entries[4].data, kWifiMac, 6);
                OSData *scData = OSData::withBytes(&syscfg, sizeof(syscfg));
                diag->setName("AppleDiagnosticDataAccessReadOnly");
                if (scData) {
                    diag->setProperty("AppleDiagnosticDataSysCfg", scData);
                    scData->release();
                }
                if (diag->start(platform)) diag->registerService();
                else diag->detach(platform);
            }
            diag->release();
        }
        /* Publish wlan -> IONetworkController with local-mac-address so libMobileGestalt
         * wait_for_mac_address() returns immediately instead of blocking boot for 5-7s.
         * (Does NOT register a BSD interface or IONetworkInterface, so en0 stays free
         * for BTServer PAN-U / Personal Hotspot.) */
        IOService *dtRoot = platform->getProvider() ? platform->getProvider() : platform;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        dtRoot = NULL;  /* chagallte: keep our own iPad DeviceTree model/chip-id */
#endif
        {
            /* Set per-iOS-release DeviceTree model / compatible / chip-id so libMobileGestalt
             * selects a valid UDID version (never falling back to ffff... on iOS 5-10) and
             * macOS Finder recognizes the exact iPod model for every iOS version 1-10. */
            int ver = 0;
            if (!PE_parse_boot_argn("ios_ver", &ver, sizeof(ver))) {
                int ios4 = 0;
                if (PE_parse_boot_argn("ios4", &ios4, sizeof(ios4)) && ios4)
                    ver = 4;
            }
            const char *dtModel = "iPod2,1";
            uint32_t dtChipId = 0x8720u;
            if (ver == 5) {
                dtModel = "iPod3,1";
                dtChipId = 0x8922u;
            } else if (ver == 6) {
                dtModel = "iPod4,1";
                dtChipId = 0x8930u;
            } else if (ver >= 7 && ver <= 9) {
                dtModel = "iPod5,1";
                dtChipId = 0x8942u;
            } else if (ver >= 10) {
                dtModel = "iPhone5,2";
                dtChipId = 0x8950u;
            }
            /* Keep IODeviceTree:/compatible as N72AP (1x non-Retina iPod, no baseband/camera)
             * so SpringBoard, VirtualAudio, and MobileGestalt stay 100% healthy on all releases,
             * while reporting the exact per-OS ProductType (model) + ChipID for Finder/iTunes sync. */
            if (dtRoot) {
                OSData *dModel = OSData::withBytes(dtModel, (unsigned int)(strlen(dtModel) + 1));
                if (dModel) { dtRoot->setProperty("model", dModel); dModel->release(); }
                IORegistryEntry *chosen = dtRoot->childFromPath("chosen", gIODTPlane);
                if (chosen) {
                    OSData *dChip = OSData::withBytes(&dtChipId, sizeof(dtChipId));
                    if (dChip) { chosen->setProperty("chip-id", dChip); dChip->release(); }
                    chosen->release();
                }
                /* Populate existing IODeviceTree:/product node's product-id on iOS 10+
                 * so BTServer selects a valid Broadcom chip profile. */
                if (ver >= 10) {
                    IORegistryEntry *prod = dtRoot->childFromPath("product", gIODTPlane);
                    if (prod) {
                        static const uint8_t kBtProdId[20] = {
                            0x78, 0x6a, 0x8a, 0x7e, 0xdd, 0x3a, 0xf8, 0xec, 0x39, 0x3f,
                            0x22, 0xeb, 0x40, 0x7b, 0x58, 0x6c, 0xf7, 0xeb, 0xb2, 0xfd
                        };
                        OSData *dProd = OSData::withBytes(kBtProdId, sizeof(kBtProdId));
                        if (dProd) { prod->setProperty("product-id", dProd); dProd->release(); }
                        prod->release();
                    }
                }
            }
        }
        IOService *wlan = new IOService;
        IONetworkController *netCtl = new IONetworkController;
        if (wlan && netCtl) {
            static const uint8_t kWlanMac[6] = { 0x00, 0x1e, 0xc2, 0x31, 0x07, 0x02 };
            OSData *dWlanMac = OSData::withBytes(kWlanMac, sizeof(kWlanMac));
            if (wlan->init() && wlan->attach(platform)) {
                wlan->setName("wlan");
                if (dWlanMac) wlan->setProperty("local-mac-address", dWlanMac);
                if (wlan->start(platform)) {
                    wlan->registerService();
                    if (netCtl->init() && netCtl->attach(wlan)) {
                        netCtl->setName("IONetworkController");
                        if (dWlanMac) {
                            netCtl->setProperty("local-mac-address", dWlanMac);
                            netCtl->setProperty("IOMACAddress", dWlanMac);
                        }
                        if (netCtl->start(wlan)) netCtl->registerService();
                        else netCtl->detach(wlan);
                    }
                } else {
                    wlan->detach(platform);
                }
            }
            if (dWlanMac) dWlanMac->release();
        }
        if (netCtl) netCtl->release();
        if (wlan) wlan->release();
        /* Publish IONetworkStack so configd's InterfaceNamer plugin completes
         * immediately at boot and publishes Plugin:InterfaceNamer in SCDynamicStore
         * (otherwise SCNetworkInterfaceCopyAll() in Settings->General->About hangs
         * for 300s waiting on WaitStackTimeout!). */
        IONetworkStack *netStack = new IONetworkStack;
        if (netStack) {
            if (netStack->init() && netStack->attach(platform)) {
                netStack->setName("IONetworkStack");
                if (netStack->start(platform)) netStack->registerService();
                else netStack->detach(platform);
            }
            netStack->release();
        }
        IOLog("N31Crypto: published AppleKeyStore + IOAESAccelerator + AppleMobileFileIntegrity + SysCfg + wlan + IONetworkStack\n");
    }
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    /* chagallte audio: IOAudio2Device on the WM5102/I2S0 backend (no nano MMIO) */
    int noaudio = 0;
    if (platform && !(PE_parse_boot_argn("exy_noaudio", &noaudio, sizeof(noaudio)) && noaudio)) {
        IOAudio2Device *aud = new IOAudio2Device;
        if (aud) {
            if (aud->init() && aud->attach(platform)) {
                if (aud->start(platform)) aud->registerService();
                else aud->detach(platform);
            }
            aud->release();
        }
    }
    exy_panel_irq_init();   /* i80 panel: refresh on present + i80-done IRQ instead of the 20 Hz tick */
    {   /* chagallte Wi-Fi bus (BCM4354 SDIO, interrupt-driven): bring-up test until the en0/IO80211 layer lands */
        int wifi = 0;
        if (PE_parse_boot_argn("exy_wifi", &wifi, sizeof(wifi)) && wifi)
            exy_wlan_start();
    }
    {   /* chagallte Bluetooth (BCM4354 BT on UART0, interrupt-driven): power, patch download, BSD transport */
        int bt = 0;
        if (PE_parse_boot_argn("exy_bt", &bt, sizeof(bt)) && bt)
            exy_bt_start();
    }
    return;     /* chagallte: software crypto/identity services + audio only, no nano MMIO */
#endif
    if (!gAudioLock) gAudioLock = IOLockAlloc();
    if (!gBtLock) gBtLock = IOLockAlloc();
    gSpi0  = map_mmio(N31_SPI0_PHYS,   &dSpi0,  &mSpi0);
    gI2s0  = map_mmio(N31_I2S0_PHYS,   &dI2s0,  &mI2s0);
    gDma1  = map_mmio(N31_DMA1_PHYS,   &dDma1,  &mDma1);
    gUart1 = map_mmio(N31_UART1_PHYS,  &dUart1, &mUart1);
    gUart1Orig = gUart1;
    gGpio  = map_mmio(N31_GPIO_PHYS,   &dGpio,  &mGpio);
    gClk   = map_mmio(N31_CLKCON_PHYS, &dClk,   &mClk);
    gUsec  = map_mmio(N31_USEC_PHYS,   &dUsec,  &mUsec);

    n31_audio_hw_init();
    /* Quiesce any active RetailOS Bluetooth baseband/ACL session by holding BCM2076B1
     * in reset until iOS explicitly opens Bluetooth (eliminates stale RetailOS BT state
     * and idle radio drain when BT is off in iOS). */
    (void)pmu_set_verify(0x4bu, 0x09u);
    IOLog("N31BT: BCM2076B1 held in clean reset [on-demand]\n");

    /* Publish IOAudio2Device so iOS CoreAudio (mediaserverd) binds immediately
     * (works on both real silicon with CLI1599A1 codec and NanoEmu I2S0 sink) */
    if (gI2s0 && gDma1 && platform) {
        IOAudio2Device *aud = new IOAudio2Device;
        if (aud) {
            if (aud->init() && aud->attach(platform)) {
                if (aud->start(platform)) aud->registerService();
                else aud->detach(platform);
            }
            aud->release();
        }
    }

    /* Publish IORegistry "bluetooth" service + IODeviceTree properties for BTServer/BlueTool */
    if (gUart1 && gGpio && gClk && platform) {
        IOService *bt = new IOService;
        if (bt) {
            if (bt->init()) {
                bt->setName("bluetooth");
                static const uint8_t kMac[6] = { 0x00, 0x1e, 0xc2, 0x31, 0x07, 0x01 };
                uint32_t enc = 1u; /* 1 = H4 UART */
                uint32_t spd = 750000u; /* Exact 0.00% error on 24 MHz UART clock (div=1), 2x A2DP SBC */
                OSData *dMac = OSData::withBytes(kMac, sizeof(kMac));
                OSData *dEnc = OSData::withBytes(&enc, sizeof(enc));
                OSData *dSpd = OSData::withBytes(&spd, sizeof(spd));
                if (dMac) { bt->setProperty("local-mac-address", dMac); dMac->release(); }
                if (dEnc) { bt->setProperty("transport-encoding", dEnc); dEnc->release(); }
                if (dSpd) { bt->setProperty("transport-speed", dSpd); dSpd->release(); }
                IOService *dtRoot = platform->getProvider() ? platform->getProvider() : platform;
                bt->attachToParent(dtRoot, gIODTPlane);
                if (bt->attach(platform)) bt->registerService();
                IOLog("N31BT: published IORegistry/IODT bluetooth node (mac=00:1e:c2:31:07:01 spd=%u)\n", spd);
            }
            bt->release();
        }
    }

    /* Publish IOUserEthernetResource so BTServer PAN-U / Personal Hotspot can create en0 */
    if (platform) {
        IOUserEthernetResource *ueth = new IOUserEthernetResource;
        if (ueth) {
            if (ueth->init() && ueth->attach(platform)) {
                ueth->setName("IOUserEthernetResource");
                if (ueth->start(platform)) ueth->registerService();
                else ueth->detach(platform);
            }
            ueth->release();
        }
        IOLog("N31UEth: published IOUserEthernetResource\n");
    }
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* chagallte: nano-only hardware helpers referenced by unused N31 audio/PMU/USB-ethernet code */
extern "C" {
int  n31_pmu_write_reg(uint8_t, uint8_t) { return -1; }
int  n31_pmu_read_reg(uint8_t) { return -1; }
void n31_mbx_dcache_clean(const void *, size_t) { }
void n31_mbx_dcache_inv(void *, size_t) { }
int  n31_ueth_create(const uint8_t [6], n31_ueth_notify_fn, void *, uint64_t *, uint32_t *) { return -1; }
int  n31_ueth_set_link(uint64_t, int) { return -1; }
int  n31_ueth_is_enabled(uint64_t) { return 0; }
void n31_ueth_destroy(uint64_t) { }
}
#endif
#endif /* BOARD_CONFIG_S5L8740_N31 */
