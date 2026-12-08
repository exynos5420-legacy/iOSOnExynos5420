#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * n31_usb_blk.c -- Polled S5L8740 Synopsys DWC2 USB 2.0 High-Speed bulk block
 *                  transport for real iPod nano 7G (N31) hardware.
 *
 * Features:
 *   - Dynamically discovers real hardware IN/OUT endpoints from GHWCFG1.
 *   - Host-initiated EP0 attach (bRequest 0xB0) eliminates EP1 startup races.
 *   - Live EP0 diagnostics (0xEE telemetry, 0xEF live NLOG reader, 0xFE WDT reboot).
 *   - Polled Slave/PIO FIFO mode (GAHBCFG = 0) with ZERO writes to Nano NAND.
 */

#include <stdint.h>
#include <string.h>
#include <pexpert/pexpert.h>
#include <mach/vm_types.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IODelay(unsigned int microseconds);
extern void kprintf(const char *fmt, ...);
extern uint64_t S5L8740_get_timebase(void);
extern vm_offset_t gN31TimerBase;
extern vm_offset_t gN31Vic0Base;
extern vm_offset_t gN31LogBase;
extern vm_offset_t gN31WdtBase;
extern vm_offset_t gN31FbVirt;
extern volatile vm_offset_t gN31ActiveFbVirt;
extern volatile uint32_t gN31TickCount;
extern volatile uint32_t gN31BootReads;
extern volatile uint32_t gN31DsiPushCount;
extern volatile uint32_t gN31LastUsbTick;
extern volatile uint32_t gN31DeadmanArmed;

#define N31_USB_OTG_PHYS    0x38400000u
#define N31_USB_PHY_PHYS    0x3c400000u
#define N31_CLKCON_PHYS     0x3c500000u

/* DWC2 Global Registers */
#define DWC2_GOTGCTL        0x000u
#define DWC2_GAHBCFG        0x008u
#define DWC2_GUSBCFG        0x00cu
#define DWC2_GRSTCTL        0x010u
#define DWC2_GINTSTS        0x014u
#define DWC2_GINTMSK        0x018u
#define DWC2_GRXSTSP        0x020u
#define DWC2_GRXFSIZ        0x024u
#define DWC2_GNPTXFSIZ      0x028u
#define DWC2_GNPTXSTS       0x02cu
#define DWC2_GSNPSID        0x040u
#define DWC2_GHWCFG1        0x044u
#define DWC2_GHWCFG2        0x048u
#define DWC2_GHWCFG3        0x04cu
#define DWC2_GHWCFG4        0x050u
#define DWC2_DIEPTXF(n)     (0x100u + 4u * (n)) /* n >= 1 -> DIEPTXF1 at 0x104 */

/* DWC2 Device Registers */
#define DWC2_DCFG           0x800u
#define DWC2_DCTL           0x804u
#define DWC2_DSTS           0x808u
#define DWC2_DIEPMSK        0x810u
#define DWC2_DOEPMSK        0x814u
#define DWC2_DAINT          0x818u
#define DWC2_DAINTMSK       0x81cu

#define DWC2_DIEPCTL(ep)    (0x900u + 0x20u * (ep))
#define DWC2_DIEPINT(ep)    (0x908u + 0x20u * (ep))
#define DWC2_DIEPTSIZ(ep)   (0x910u + 0x20u * (ep))
#define DWC2_DTXFSTS(ep)    (0x918u + 0x20u * (ep))

#define DWC2_DOEPCTL(ep)    (0xb00u + 0x20u * (ep))
#define DWC2_DOEPINT(ep)    (0xb08u + 0x20u * (ep))
#define DWC2_DOEPTSIZ(ep)   (0xb10u + 0x20u * (ep))

#define DWC2_PCGCCTL        0xe00u
#define DWC2_DFIFO(ep)      (0x1000u + 0x1000u * (ep))

/* Bit definitions */
#define GRSTCTL_CSFTRST     (1u << 0)
#define GRSTCTL_RXFFLSH     (1u << 4)
#define GRSTCTL_TXFFLSH     (1u << 5)
#define GRSTCTL_AHBIDLE     (1u << 31)

#define GINTSTS_RXFLVL      (1u << 4)
#define GINTSTS_USBRST      (1u << 12)
#define GINTSTS_ENUMDONE    (1u << 13)

#define DCTL_SFTDISCON      (1u << 1)

#define DXEPCTL_EPENA       (1u << 31)
#define DXEPCTL_EPDIS       (1u << 30)
#define DXEPCTL_SD0PID      (1u << 28)
#define DXEPCTL_SNAK        (1u << 27)
#define DXEPCTL_CNAK        (1u << 26)
#define DXEPCTL_STALL       (1u << 21)
#define DXEPCTL_NAKSTS      (1u << 17)
#define DXEPCTL_USBACTEP    (1u << 15)

/* Block protocol wire structures (little-endian, 24 bytes each) */
#define N31_USB_REQ_MAGIC   0x4231334eu /* "N31B" */
#define N31_USB_RESP_MAGIC  0x5231334eu /* "N31R" */

#define N31_USB_OP_INFO     1u
#define N31_USB_OP_READ     2u
#define N31_USB_OP_WRITE    3u

/* EP0 Vendor requests */
#define N31_VREQ_ATTACH     0xB0u /* OUT: wValue=sec_lo16, wIndex=sec_hi16 */
#define N31_VREQ_INJECT_BTN 0xE0u /* OUT: wValue=usage(0x40=Home,0x30=Power), wIndex=down */
#define N31_VREQ_INJECT_TCH 0xE1u /* OUT: wValue=x|(down<<15), wIndex=y */
#define N31_VREQ_RECONNECT  0xE2u /* OUT: trigger 250ms USB soft-disconnect + clean DWC2 reinit */
#define N31_VREQ_CTL_BYTES  0xE3u /* OUT: push up to 4 ASCII bytes (wValue lo/hi, wIndex lo/hi) into n31_ctl */
#define N31_VREQ_FB_CHUNK   0xEDu /* IN:  64 bytes of live 240x432 BGRA FB at wValue*64 */
#define N31_VREQ_TELEMETRY  0xEEu /* IN:  64 bytes of DWC2/timer/NLOG telemetry */
#define N31_VREQ_LOG_CHUNK  0xEFu /* IN:  64 bytes of NLOG at wValue*64 */
#define N31_VREQ_DISARM_WDT 0xFDu /* OUT: Disarm bringup auto-reboot deadman */
#define N31_VREQ_REBOOT     0xFEu /* OUT: S5L8740 WDT reset back to RetailOS */

struct __attribute__((packed)) n31_usb_req {
    uint32_t magic;
    uint32_t op;
    uint64_t lba;
    uint32_t count;
    uint32_t seq;
};

struct __attribute__((packed)) n31_usb_resp {
    uint32_t magic;
    uint32_t status;
    uint64_t value;
    uint32_t seq;
    uint32_t pad;
};

static vm_offset_t gOtgBase;
static vm_offset_t gPhyBase;
static vm_offset_t gClkBase;
static uint32_t gDwc2Online;

static uint32_t gDedFifo;
static uint32_t gEpIn  = 1u;
static uint32_t gEpOut = 2u;
static uint32_t gBulkMps = 512u;
static uint32_t gConfigured;
static uint64_t gHostSectors;
static uint32_t gSeq;
static uint8_t  gSetupPkt[8];
static uint32_t gHaveSetup;

/* Active Bulk OUT receive state during polled reads */
static uint8_t *gRxBuf;
static uint32_t gRxWant;
static uint32_t gRxGot;
static uint32_t gRxDone;

/* Apple USBMux v1 (05ac:1293) mode state (active on NAND boots unless n31_usbmux=0) */
#define N31_MUX_RX_RING_SZ   32768u
#define N31_MUX_RX_RING_MASK (N31_MUX_RX_RING_SZ - 1u)
static uint32_t gMuxMode = 0;
static uint32_t gMuxEpoch = 0;
static uint32_t gSoftDisconUntilMs = 0;
static uint8_t  gMuxRxRing[N31_MUX_RX_RING_SZ];
static uint32_t gMuxRxHead = 0;
static uint32_t gMuxRxTail = 0;

static inline uint32_t mux_rx_used(void)
{
    return (gMuxRxTail - gMuxRxHead) & N31_MUX_RX_RING_MASK;
}

static inline uint32_t mux_rx_free(void)
{
    return (N31_MUX_RX_RING_SZ - 1u) - mux_rx_used();
}

static inline uint32_t otg_rd(uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(gOtgBase + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

static inline void otg_wr(uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(gOtgBase + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void phy_wr(uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(gPhyBase + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t clk_rd(uint32_t off)
{
    return *(volatile uint32_t *)(gClkBase + off);
}

static inline void clk_wr(uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(gClkBase + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Monotonic millisecond clock backed by the 1 MHz hardware timer */
static uint32_t n31_now_ms(void)
{
    return (uint32_t)(S5L8740_get_timebase() / 1000ULL);
}

static int wait_reg_bits(vm_offset_t addr, uint32_t mask, uint32_t val, uint32_t timeout_ms)
{
    uint32_t t0 = n31_now_ms();
    uint32_t spins = 0;
    while ((*(volatile uint32_t *)addr & mask) != val) {
        if ((uint32_t)(n31_now_ms() - t0) > timeout_ms || ++spins > 200000u)
            return -1;
        IODelay(5);
    }
    return 0;
}

/* USB 2.0 Descriptors (VID 0x05AC, PID 0x1337, Vendor-specific Bulk IN / OUT) */
static const uint8_t kDevDesc[18] = {
    18, 0x01,               /* bLength, DEVICE */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0xFF, 0x00, 0x00,       /* Vendor-specific class */
    64,                     /* bMaxPacketSize0 */
    0xAC, 0x05,             /* idVendor  0x05AC */
    0x37, 0x13,             /* idProduct 0x1337 */
    0x01, 0x01,             /* bcdDevice 1.01 */
    1, 2, 3,                /* iManufacturer, iProduct, iSerialNumber */
    1                       /* bNumConfigurations */
};

static const uint8_t kDevQualDesc[10] = {
    10, 0x06,
    0x00, 0x02,
    0xFF, 0x00, 0x00,
    64,
    1, 0
};

static uint8_t kCfgDesc[32] = {
    /* Configuration descriptor */
    9, 0x02, 32, 0,
    1, 1, 0,
    0xC0, 250,
    /* Interface descriptor */
    9, 0x04, 0, 0, 2,
    0xFF, 0x4E, 0x31, 0,
    /* Bulk IN endpoint (address patched at [20], MPS at [22..23]) */
    7, 0x05, 0x81, 0x02, 0x00, 0x02, 0,
    /* Bulk OUT endpoint (address patched at [27], MPS at [29..30]) */
    7, 0x05, 0x02, 0x02, 0x00, 0x02, 0
};

static const uint8_t kStrLang[4] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t kStrMfr[12] = { 12, 0x03, 'A',0,'p',0,'p',0,'l',0,'e',0 };
static const uint8_t kStrProd[30] = {
    30, 0x03, 'N',0,'3',0,'1',0,' ',0,'i',0,'O',0,'S',0,'7',0,' ',0,'B',0,'l',0,'o',0,'c',0,'k',0
};
static const uint8_t kStrSer[18] = {
    18, 0x03, 'N',0,'3',0,'1',0,'B',0,'L',0,'K',0,'0',0,'2',0
};

/* Apple iPod touch 2G (05ac:1293) USBMux v1 Descriptors */
static const uint8_t kDevDescMux[18] = {
    18, 0x01,               /* bLength, DEVICE */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0x00, 0x00, 0x00,       /* Interface-defined class */
    64,                     /* bMaxPacketSize0 */
    0xAC, 0x05,             /* idVendor  0x05AC (Apple Inc.) */
    0x93, 0x12,             /* idProduct 0x1293 (iPod touch 2G) */
    0x00, 0x01,             /* bcdDevice 1.00 */
    1, 2, 3,                /* iManufacturer, iProduct, iSerialNumber */
    1                       /* bNumConfigurations */
};

static const uint8_t kDevQualMux[10] = {
    10, 0x06,
    0x00, 0x02,
    0x00, 0x00, 0x00,
    64,
    1, 0
};

static uint8_t kCfgDescMux[32] = {
    /* Configuration descriptor */
    9, 0x02, 32, 0,
    1, 1, 0,
    0xC0, 250,
    /* Interface 0: Apple USBMux (class 0xFF, subclass 0xFE, protocol 0x02) */
    9, 0x04, 0, 0, 2,
    0xFF, 0xFE, 0x02, 0,
    /* Bulk IN endpoint (address patched at [20], MPS at [22..23]) */
    7, 0x05, 0x81, 0x02, 0x00, 0x02, 0,
    /* Bulk OUT endpoint (address patched at [27], MPS at [29..30]) */
    7, 0x05, 0x02, 0x02, 0x00, 0x02, 0
};

static const uint8_t kStrMfrMux[22] = {
    22, 0x03, 'A',0,'p',0,'p',0,'l',0,'e',0,' ',0,'I',0,'n',0,'c',0,'.',0
};
static const uint8_t kStrProdMux[10] = {
    10, 0x03, 'i',0,'P',0,'o',0,'d',0
};
/* 40-char lowercase hex UDID serial descriptor matching lockdownd UniqueDeviceID (82 bytes UTF-16LE).
 * Default: SHA1("N31XNU000001" + "00:1e:c2:31:07:02" + "00:1e:c2:31:07:01") = 48687b70bd221095cf0f3e70786062149cb0bafd
 * Dynamically updated from lockdownd GetValue("UniqueDeviceID") before Finder re-enumeration. */
static uint8_t kStrSerMux[82] = {
    82, 0x03,
    '4',0,'8',0,'6',0,'8',0,'7',0,'b',0,'7',0,'0',0,
    'b',0,'d',0,'2',0,'2',0,'1',0,'0',0,'9',0,'5',0,
    'c',0,'f',0,'0',0,'f',0,'3',0,'e',0,'7',0,'0',0,
    '7',0,'8',0,'6',0,'0',0,'6',0,'2',0,'1',0,'4',0,
    '9',0,'c',0,'b',0,'0',0,'b',0,'a',0,'f',0,'d',0
};

void n31_usb_set_serial_udid(const char *udid40)
{
    if (!udid40) return;
    for (int i = 0; i < 40; i++) {
        char c = udid40[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')))
            return;
    }
    for (int i = 0; i < 40; i++) {
        char c = udid40[i];
        if (c >= 'A' && c <= 'F') c = (char)(c + ('a' - 'A'));
        kStrSerMux[2 + i * 2] = (uint8_t)c;
        kStrSerMux[3 + i * 2] = 0;
    }
    kprintf("N31USB: updated USB serial UDID -> %.40s\n", udid40);
}

void n31_usb_soft_disconnect(void)
{
    if (!gOtgBase) return;
    otg_wr(DWC2_DCTL, otg_rd(DWC2_DCTL) | 2u);
}

static void dwc2_poll_once(void);

static void dwc2_flush_fifos(void)
{
    otg_wr(DWC2_GRSTCTL, GRSTCTL_RXFFLSH);
    wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_RXFFLSH, 0, 50);
    otg_wr(DWC2_GRSTCTL, (0x10u << 6) | GRSTCTL_TXFFLSH);
    wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_TXFFLSH, 0, 50);
}

static void dwc2_arm_ep0_out(void)
{
    otg_wr(DWC2_DOEPTSIZ(0), (3u << 29) | (1u << 19) | 64u);
    otg_wr(DWC2_DOEPCTL(0), DXEPCTL_EPENA | DXEPCTL_CNAK);
}

static uint32_t dwc2_tx_space_words(uint32_t ep)
{
    if (gDedFifo)
        return otg_rd(DWC2_DTXFSTS(ep)) & 0xffffu;
    return otg_rd(DWC2_GNPTXSTS) & 0xffffu;
}

static void dwc2_abort_in_ep(uint32_t ep)
{
    uint32_t ctl = otg_rd(DWC2_DIEPCTL(ep));
    if (ctl & DXEPCTL_EPENA) {
        otg_wr(DWC2_DIEPCTL(ep), ctl | DXEPCTL_SNAK);
        IODelay(50);
        otg_wr(DWC2_DIEPCTL(ep), ctl | DXEPCTL_EPDIS | DXEPCTL_SNAK);
        for (uint32_t i = 0; i < 1000u && !(otg_rd(DWC2_DIEPINT(ep)) & 2u); i++)
            IODelay(5);
    }
    otg_wr(DWC2_DIEPINT(ep), 0xffffffffu);
    uint32_t txfnum = (ep == 0) ? 0u : (gDedFifo ? 1u : 0u);
    otg_wr(DWC2_GRSTCTL, (txfnum << 6) | GRSTCTL_TXFFLSH);
    wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_TXFFLSH, 0, 20);
}

static int dwc2_ep_write_pio(uint32_t ep, const void *data, uint32_t len, uint32_t mps, uint32_t timeout_ms)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t pktcnt = (len == 0) ? 1u : ((len + mps - 1u) / mps);
    uint32_t t0 = n31_now_ms();

    /* Never write DIEPTSIZ while a prior transfer is still active */
    if (otg_rd(DWC2_DIEPCTL(ep)) & DXEPCTL_EPENA) {
        dwc2_abort_in_ep(ep);
    }

    otg_wr(DWC2_DIEPINT(ep), 0xffffffffu);
    otg_wr(DWC2_DIEPTSIZ(ep), (pktcnt << 19) | len);

    uint32_t ctl = otg_rd(DWC2_DIEPCTL(ep));
    ctl &= ~(DXEPCTL_EPDIS | DXEPCTL_SNAK | DXEPCTL_STALL);
    if (ep == 0) {
        ctl &= ~3u; /* EP0 MPS = 64 bytes */
    }
    ctl |= DXEPCTL_EPENA | DXEPCTL_CNAK;
    otg_wr(DWC2_DIEPCTL(ep), ctl);

    uint32_t rem = len;
    while (rem > 0) {
        uint32_t chunk = (rem > mps) ? mps : rem;
        uint32_t words = (chunk + 3u) / 4u;
        while (dwc2_tx_space_words(ep) < words) {
            if (ep != 0) {
                dwc2_poll_once();
                if (!gConfigured) { dwc2_abort_in_ep(ep); return -2; }
            }
            if ((uint32_t)(n31_now_ms() - t0) > timeout_ms) {
                dwc2_abort_in_ep(ep);
                return -1;
            }
            if (otg_rd(DWC2_GINTSTS) & GINTSTS_USBRST) {
                dwc2_abort_in_ep(ep);
                return -2;
            }
            IODelay(1);
        }
        for (uint32_t i = 0; i < words; i++) {
            uint32_t w = 0;
            uint32_t take = (chunk >= 4u) ? 4u : chunk;
            memcpy(&w, p, take);
            *(volatile uint32_t *)(gOtgBase + DWC2_DFIFO(ep)) = w;
            p += take;
            chunk -= take;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        rem -= (rem > mps) ? mps : rem;
    }

    while (!(otg_rd(DWC2_DIEPINT(ep)) & 1u)) {
        if (ep != 0) {
            dwc2_poll_once();
            if (!gConfigured) { dwc2_abort_in_ep(ep); return -2; }
        }
        if ((uint32_t)(n31_now_ms() - t0) > timeout_ms) {
            dwc2_abort_in_ep(ep);
            return -1;
        }
        if (otg_rd(DWC2_GINTSTS) & GINTSTS_USBRST) {
            dwc2_abort_in_ep(ep);
            return -2;
        }
        IODelay(1);
    }
    otg_wr(DWC2_DIEPINT(ep), 1u);
    return 0;
}

static void dwc2_ep0_send(const void *data, uint32_t len, uint32_t req_len)
{
    const uint8_t *p = (const uint8_t *)data;
    if (len > req_len)
        len = req_len;
    if (len == 0u) {
        (void)dwc2_ep_write_pio(0, NULL, 0u, 64u, 250u);
    } else {
        uint32_t off = 0u;
        while (off < len) {
            uint32_t chunk = len - off;
            if (chunk > 64u) chunk = 64u;
            if (dwc2_ep_write_pio(0, p + off, chunk, 64u, 250u) != 0)
                break;
            off += chunk;
        }
        if (len < req_len && (len & 63u) == 0u) {
            (void)dwc2_ep_write_pio(0, NULL, 0u, 64u, 250u);
        }
    }
    dwc2_arm_ep0_out();
}

static void dwc2_ep0_stall(void)
{
    otg_wr(DWC2_DIEPCTL(0), otg_rd(DWC2_DIEPCTL(0)) | DXEPCTL_STALL);
    dwc2_arm_ep0_out();
}

static void dwc2_activate_bulk_eps(void)
{
    uint32_t txfnum = gDedFifo ? 1u : 0u;
    /* Abort any stale in-flight Bulk IN transfer from before USB reset / SET_CONFIGURATION */
    if (otg_rd(DWC2_DIEPCTL(gEpIn)) & DXEPCTL_EPENA)
        dwc2_abort_in_ep(gEpIn);
    /* Bulk IN: Active, Bulk, DATA0 PID, TxFNum, MPS */
    otg_wr(DWC2_DIEPCTL(gEpIn),
           DXEPCTL_USBACTEP | (2u << 18) | DXEPCTL_SD0PID |
           (txfnum << 22) | DXEPCTL_SNAK | (gBulkMps & 0x7ffu));
    /* Bulk OUT: Active, Bulk, DATA0 PID, MPS.
     * Note: on DWC2, writing EPENA=0 does NOT clear an already-set EPENA; never set SNAK
     * while EPENA is set in USBMux mode or DOEPCTL latches at 0x800a8200 (EPENA|NAKSTS)! */
    uint32_t out_cur = otg_rd(DWC2_DOEPCTL(gEpOut));
    uint32_t out_nak = (gMuxMode && (out_cur & DXEPCTL_EPENA)) ? DXEPCTL_CNAK : DXEPCTL_SNAK;
    otg_wr(DWC2_DOEPCTL(gEpOut),
           DXEPCTL_USBACTEP | (2u << 18) | DXEPCTL_SD0PID |
           out_nak | (gBulkMps & 0x7ffu));
    otg_wr(DWC2_DIEPINT(gEpIn), 0xffffffffu);
    otg_wr(DWC2_DOEPINT(gEpOut), 0xffffffffu);
}

static volatile uint32_t gN31RebootStarted = 0u;

static void n31_clean_reboot_thread(void *param __unused, wait_result_t wr __unused)
{
    extern int sync(void *p, void *uap, int *retval);
    extern void *current_proc(void);
    extern void n31_blk_flush_for_reboot(void);
    extern void n31_wdt_reboot(void);
    extern void IODelay(unsigned int microseconds);
    IODelay(20000); /* Let EP0 ZLP complete cleanly to USB host */
    kprintf("N31USB: clean reboot starting (sync + NAND flush + WDT reset)\n");
    (void)sync(current_proc(), NULL, NULL);
    n31_blk_flush_for_reboot();
    IODelay(10000);
    n31_wdt_reboot();
}

static void dwc2_handle_vendor(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, uint16_t wLength)
{
    if (bRequest == N31_VREQ_ATTACH) {
        gN31LastUsbTick = gN31TickCount;
        gHostSectors = (uint64_t)wValue | ((uint64_t)wIndex << 16);
        dwc2_ep0_send(NULL, 0, 0);
        return;
    }
    if (bRequest == N31_VREQ_DISARM_WDT) {
        gN31DeadmanArmed = 0u;
        dwc2_ep0_send(NULL, 0, 0);
        return;
    }
    if (bRequest == N31_VREQ_FB_CHUNK) {
        static uint32_t gFbEp0Buf[1024]; /* 4 KiB BSS */
        uint32_t req = wLength ? (uint32_t)wLength : 64u;
        if (req > sizeof(gFbEp0Buf)) req = sizeof(gFbEp0Buf);
        req &= ~3u;
        if (req == 0u) req = 64u;
        uint32_t off = (uint32_t)wValue * 64u;
        /* Always read the active scanout via the permanent kernel physical-DRAM linear mapping
         * (gVirtBase + (phys - gPhysBase)) instead of gN31ActiveFbVirt, because an IOSurface
         * IOMemoryMap VA can be unmapped concurrently while EP0 runs and cause a data abort! */
        extern volatile uint32_t gN31ActiveFbPhys;
        extern unsigned long gVirtBase, gPhysBase;
        extern uint64_t max_mem;
        uint32_t active_pa = gN31ActiveFbPhys;
        vm_offset_t fb_base = gN31FbVirt;
        uint32_t mem_sz = (max_mem > 0 && max_mem <= 0x10000000ULL) ? (uint32_t)max_mem : 0x04000000u;
        if (active_pa >= (uint32_t)gPhysBase &&
            (active_pa - (uint32_t)gPhysBase) + (240u * 432u * 4u) <= mem_sz &&
            gVirtBase) {
            fb_base = (vm_offset_t)(gVirtBase + (active_pa - (uint32_t)gPhysBase));
        }
        extern volatile uint32_t gN31ActiveFbFmt;
        int src_is_565 = (gN31ActiveFbFmt == 0x4c353635u) ? 1 : 0;
        extern void n31_mbx_dcache_inv(void *va, size_t len);
        if (wIndex == 1u) {
            /* Compact RGB565 wire format (207,360 B = 2x faster tear-free screenshots!) */
            uint32_t total16 = 240u * 432u * 2u;
            if (fb_base && off < total16) {
                uint32_t avail = total16 - off;
                if (avail > req) avail = req;
                uint16_t *dst16 = (uint16_t *)gFbEp0Buf;
                uint32_t npix = avail / 2u;
                if (src_is_565) {
                    n31_mbx_dcache_inv((void *)(fb_base + off), avail);
                    volatile uint16_t *src16 = (volatile uint16_t *)(fb_base + off);
                    for (uint32_t i = 0; i < npix; i++) dst16[i] = src16[i];
                } else {
                    uint32_t off32 = off * 2u;
                    n31_mbx_dcache_inv((void *)(fb_base + off32), npix * 4u);
                    volatile uint32_t *src32 = (volatile uint32_t *)(fb_base + off32);
                    for (uint32_t i = 0; i < npix; i++) {
                        uint32_t px = src32[i];
                        uint32_t r = (px >> 19) & 0x1fu;
                        uint32_t g = (px >> 10) & 0x3fu;
                        uint32_t b = (px >> 3)  & 0x1fu;
                        dst16[i] = (uint16_t)((r << 11) | (g << 5) | b);
                    }
                }
                dwc2_ep0_send(gFbEp0Buf, avail, wLength);
                return;
            }
            dwc2_ep0_send(gFbEp0Buf, 0, wLength);
            return;
        }
        if (fb_base && off < (240u * 432u * 4u)) {
            uint32_t avail = (240u * 432u * 4u) - off;
            if (avail > req) avail = req;
            if (src_is_565) {
                uint32_t off16 = off >> 1;
                uint32_t avail16 = avail >> 1;
                n31_mbx_dcache_inv((void *)(fb_base + off16), avail16);
                volatile uint16_t *src16 = (volatile uint16_t *)(fb_base + off16);
                uint32_t npix = avail / 4u;
                for (uint32_t i = 0; i < npix; i++) {
                    uint32_t p = src16[i];
                    uint32_t r = ((p >> 11) & 0x1fu); r = (r << 3) | (r >> 2);
                    uint32_t g = ((p >> 5)  & 0x3fu); g = (g << 2) | (g >> 4);
                    uint32_t b = (p & 0x1fu);         b = (b << 3) | (b >> 2);
                    gFbEp0Buf[i] = 0xff000000u | (r << 16) | (g << 8) | b;
                }
            } else {
                n31_mbx_dcache_inv((void *)(fb_base + off), avail);
                volatile uint32_t *src32 = (volatile uint32_t *)(fb_base + off);
                uint32_t nwords = avail / 4u;
                for (uint32_t i = 0; i < nwords; i++)
                    gFbEp0Buf[i] = src32[i];
            }
            dwc2_ep0_send(gFbEp0Buf, avail, wLength);
            return;
        }
        dwc2_ep0_send(gFbEp0Buf, 0, wLength);
        return;
    }
    if (bRequest == N31_VREQ_TELEMETRY) {
        uint32_t t[16];
        uint32_t log_wpos = gN31LogBase ? *(volatile uint32_t *)(gN31LogBase + 4u) : 0u;
        uint32_t cpsr = 0;
        __asm__ volatile("mrs %0, cpsr" : "=r"(cpsr));
        t[0]  = otg_rd(DWC2_GSNPSID);
        t[1]  = otg_rd(DWC2_GHWCFG1);
        t[2]  = gN31Vic0Base ? *(volatile uint32_t *)(gN31Vic0Base + 0x008u) : 0u; /* VIC0_RAWINTR */
        t[3]  = gN31Vic0Base ? *(volatile uint32_t *)(gN31Vic0Base + 0x010u) : 0u; /* VIC0_INTENABLE */
        t[4]  = gN31TimerBase ? *(volatile uint32_t *)(gN31TimerBase + 0x20u) : 0u; /* TMR_B_CON */
        t[5]  = gN31DsiPushCount;
        t[6]  = gEpIn;
        t[7]  = gEpOut;
        t[8]  = otg_rd(DWC2_DIEPCTL(gEpIn));
        t[9]  = otg_rd(DWC2_DOEPCTL(gEpOut));
        t[10] = cpsr;
        t[11] = gN31TimerBase ? *(volatile uint32_t *)(gN31TimerBase + 0x84u) : 0u;
        t[12] = gN31TickCount;
        t[13] = log_wpos;
        t[14] = (gDedFifo << 16) | (gConfigured & 0xffffu);
        t[15] = dwc2_tx_space_words(gEpIn);
        dwc2_ep0_send(t, sizeof(t), wLength);
        return;
    }
    if (bRequest == N31_VREQ_LOG_CHUNK) {
        static uint8_t gLogEp0Buf[4096];
        uint32_t req = wLength ? (uint32_t)wLength : 64u;
        if (req > sizeof(gLogEp0Buf)) req = sizeof(gLogEp0Buf);
        if (gN31LogBase) {
            uint32_t wpos = *(volatile uint32_t *)(gN31LogBase + 4u);
            uint32_t off = (uint32_t)wValue * 64u;
            if (off < wpos && wpos <= 0x3f000u) {
                uint32_t avail = wpos - off;
                if (avail > req) avail = req;
                volatile uint8_t *src = (volatile uint8_t *)(gN31LogBase + 8u + off);
                for (uint32_t i = 0; i < avail; i++)
                    gLogEp0Buf[i] = src[i];
                dwc2_ep0_send(gLogEp0Buf, avail, wLength);
                return;
            }
        }
        dwc2_ep0_send(gLogEp0Buf, 0, wLength);
        return;
    }
    if (bRequest == N31_VREQ_INJECT_BTN) {
        extern void n31_pmu_inject_button(uint16_t usage_page, uint16_t usage, uint32_t down);
        n31_pmu_inject_button(0x0cu, wValue, (uint32_t)(wIndex & 1u));
        dwc2_ep0_send(NULL, 0, 0);
        return;
    }
    if (bRequest == N31_VREQ_INJECT_TCH) {
        extern void n31_touch_inject(uint16_t x, uint16_t y, uint32_t down);
        n31_touch_inject((uint16_t)(wValue & 0x7fffu), wIndex, (uint32_t)((wValue >> 15) & 1u));
        dwc2_ep0_send(NULL, 0, 0);
        return;
    }
    if (bRequest == N31_VREQ_RECONNECT) {
        extern void n31_usb_mux_soft_reconnect(void);
        dwc2_ep0_send(NULL, 0, 0);
        n31_usb_mux_soft_reconnect();
        return;
    }
    if (bRequest == N31_VREQ_CTL_BYTES) {
        extern void n31_ctl_push_byte(uint8_t ch);
        uint8_t b[4] = {
            (uint8_t)(wValue & 0xffu),
            (uint8_t)((wValue >> 8) & 0xffu),
            (uint8_t)(wIndex & 0xffu),
            (uint8_t)((wIndex >> 8) & 0xffu),
        };
        for (int i = 0; i < 4 && b[i] != 0u; i++)
            n31_ctl_push_byte(b[i]);
        dwc2_ep0_send(NULL, 0, 0);
        return;
    }
    if (bRequest == N31_VREQ_REBOOT) {
        extern kern_return_t kernel_thread_start(void (*continuation)(void *, wait_result_t), void *parameter, thread_t *new_thread);
        extern void thread_deallocate(thread_t thread);
        dwc2_ep0_send(NULL, 0, 0);
        if (gN31RebootStarted) {
            if (wValue == 1u) {
                extern void n31_blk_flush_for_reboot(void);
                extern void n31_wdt_reboot(void);
                n31_blk_flush_for_reboot();
                IODelay(10000);
                n31_wdt_reboot();
            }
            return;
        }
        gN31RebootStarted = 1u;
        /* Run full BSD sync + vfs_unmountall + NAND flush in an unlocked kernel thread! */
        thread_t thr = NULL;
        if (kernel_thread_start(n31_clean_reboot_thread, NULL, &thr) == 0 && thr) {
            thread_deallocate(thr);
            return;
        }
        extern void n31_wdt_reboot(void);
        IODelay(10000);
        n31_wdt_reboot();
    }
    dwc2_ep0_stall();
}

static void dwc2_arm_mux_out(void);

static uint32_t gLastEp0ActMs = 0u;

int n31_usb_ep0_busy(void)
{
    return (gLastEp0ActMs && ((uint32_t)(n31_now_ms() - gLastEp0ActMs) < 150u)) ? 1 : 0;
}

static void dwc2_handle_setup(void)
{
    uint8_t bmReqType = gSetupPkt[0];
    uint8_t bRequest  = gSetupPkt[1];
    uint16_t wValue   = (uint16_t)gSetupPkt[2] | ((uint16_t)gSetupPkt[3] << 8);
    uint16_t wIndex   = (uint16_t)gSetupPkt[4] | ((uint16_t)gSetupPkt[5] << 8);
    uint16_t wLength  = (uint16_t)gSetupPkt[6] | ((uint16_t)gSetupPkt[7] << 8);
    static const uint8_t zero2[2] = { 0, 0 };
    uint32_t now_ms = n31_now_ms();
    gLastEp0ActMs = now_ms ? now_ms : 1u;

    if ((bmReqType & 0x60u) == 0x40u) {
        dwc2_handle_vendor(bRequest, wValue, wIndex, wLength);
        return;
    }
    if ((bmReqType & 0x60u) != 0) {
        dwc2_ep0_stall();
        return;
    }

    switch (bRequest) {
    case 0x00: /* GET_STATUS */
        dwc2_ep0_send(zero2, 2, wLength);
        break;
    case 0x01: /* CLEAR_FEATURE */
        if (bmReqType == 0x02u && wValue == 0u) {
            /* ENDPOINT_HALT recovery: clear STALL, reset DATA0 PID toggle, re-arm OUT */
            uint32_t ep = (uint32_t)(wIndex & 0x0fu);
            if (wIndex & 0x80u) {
                if (ep == gEpIn) {
                    dwc2_abort_in_ep(gEpIn);
                    uint32_t ctl = otg_rd(DWC2_DIEPCTL(gEpIn));
                    ctl &= ~(DXEPCTL_STALL | DXEPCTL_EPDIS);
                    otg_wr(DWC2_DIEPCTL(gEpIn), ctl | DXEPCTL_SD0PID);
                }
            } else if (ep == gEpOut) {
                uint32_t ctl = otg_rd(DWC2_DOEPCTL(gEpOut));
                ctl &= ~(DXEPCTL_STALL | DXEPCTL_EPDIS | DXEPCTL_SNAK);
                otg_wr(DWC2_DOEPCTL(gEpOut), ctl | DXEPCTL_SD0PID |
                       ((gMuxMode && gConfigured) ? DXEPCTL_CNAK : 0u));
                if (gMuxMode && gConfigured)
                    dwc2_arm_mux_out();
            }
        }
        dwc2_ep0_send(NULL, 0, 0);
        break;
    case 0x03: /* SET_FEATURE */
    case 0x0B: /* SET_INTERFACE */
        dwc2_ep0_send(NULL, 0, 0);
        break;
    case 0x05: { /* SET_ADDRESS */
        uint32_t dcfg = otg_rd(DWC2_DCFG);
        dcfg = (dcfg & ~(0x7fu << 4)) | (((uint32_t)wValue & 0x7fu) << 4);
        otg_wr(DWC2_DCFG, dcfg);
        dwc2_ep0_send(NULL, 0, 0);
        break;
    }
    case 0x06: { /* GET_DESCRIPTOR */
        uint8_t dtype = (uint8_t)(wValue >> 8);
        uint8_t didx  = (uint8_t)(wValue & 0xffu);
        if (dtype == 0x01) {
            if (gMuxMode) dwc2_ep0_send(kDevDescMux, sizeof(kDevDescMux), wLength);
            else          dwc2_ep0_send(kDevDesc, sizeof(kDevDesc), wLength);
        } else if (dtype == 0x02 || dtype == 0x07) {
            uint8_t *cfg = gMuxMode ? kCfgDescMux : kCfgDesc;
            uint32_t mps = (dtype == 0x07) ? ((gBulkMps == 512u) ? 64u : 512u) : gBulkMps;
            cfg[1]  = dtype;
            cfg[20] = (uint8_t)(0x80u | gEpIn);
            cfg[22] = (uint8_t)(mps & 0xffu);
            cfg[23] = (uint8_t)(mps >> 8);
            cfg[27] = (uint8_t)gEpOut;
            cfg[29] = (uint8_t)(mps & 0xffu);
            cfg[30] = (uint8_t)(mps >> 8);
            dwc2_ep0_send(cfg, 32u, wLength);
        } else if (dtype == 0x06) {
            if (gMuxMode) dwc2_ep0_send(kDevQualMux, sizeof(kDevQualMux), wLength);
            else          dwc2_ep0_send(kDevQualDesc, sizeof(kDevQualDesc), wLength);
        } else if (dtype == 0x03) {
            if (didx == 0)      dwc2_ep0_send(kStrLang, sizeof(kStrLang), wLength);
            else if (didx == 1) dwc2_ep0_send(gMuxMode ? kStrMfrMux : kStrMfr,
                                              gMuxMode ? sizeof(kStrMfrMux) : sizeof(kStrMfr), wLength);
            else if (didx == 2) dwc2_ep0_send(gMuxMode ? kStrProdMux : kStrProd,
                                              gMuxMode ? sizeof(kStrProdMux) : sizeof(kStrProd), wLength);
            else if (didx == 3) dwc2_ep0_send(gMuxMode ? kStrSerMux : kStrSer,
                                              gMuxMode ? sizeof(kStrSerMux) : sizeof(kStrSer), wLength);
            else                dwc2_ep0_stall();
        } else {
            dwc2_ep0_stall();
        }
        break;
    }
    case 0x08: { /* GET_CONFIGURATION */
        uint8_t cfg = (uint8_t)(gConfigured ? 1u : 0u);
        dwc2_ep0_send(&cfg, 1, wLength);
        break;
    }
    case 0x09: /* SET_CONFIGURATION */
        gConfigured = (wValue != 0) ? 1u : 0u;
        gMuxEpoch++;
        gMuxRxHead = gMuxRxTail = 0;
        if (gConfigured)
            dwc2_activate_bulk_eps();
        dwc2_ep0_send(NULL, 0, 0);
        break;
    case 0x0A: { /* GET_INTERFACE */
        uint8_t alt = 0;
        dwc2_ep0_send(&alt, 1, wLength);
        break;
    }
    default:
        dwc2_ep0_stall();
        break;
    }
}

static void dwc2_drain_fifo(uint32_t ep __unused, uint8_t *dst, uint32_t bcnt, uint32_t cap)
{
    uint32_t words = (bcnt + 3u) / 4u;
    uint32_t off = 0;
    for (uint32_t i = 0; i < words; i++) {
        /* DWC2 spec: all RX packets are popped from the shared RX FIFO at DFIFO(0) */
        uint32_t w = *(volatile uint32_t *)(gOtgBase + DWC2_DFIFO(0));
        if (dst && off < cap) {
            uint32_t take = bcnt - off;
            if (take > 4u) take = 4u;
            if (off + take > cap) take = cap - off;
            memcpy(dst + off, &w, take);
        }
        off += 4u;
    }
}

static void dwc2_arm_mux_out(void)
{
    if (!gMuxMode || !gConfigured || !gDwc2Online)
        return;
    uint32_t ctl = otg_rd(DWC2_DOEPCTL(gEpOut));
    if (ctl & DXEPCTL_EPENA) {
        /* Never stay wedged in EPENA=1 | NAKSTS=1 (0x800a8200) after reset/reconfig! */
        if ((ctl & DXEPCTL_NAKSTS) && mux_rx_free() >= gBulkMps) {
            ctl &= ~(DXEPCTL_EPDIS | DXEPCTL_SNAK | DXEPCTL_STALL);
            otg_wr(DWC2_DOEPCTL(gEpOut), ctl | DXEPCTL_CNAK);
        }
        return;
    }
    if (mux_rx_free() < gBulkMps)
        return;
    otg_wr(DWC2_DOEPINT(gEpOut), 0xffffffffu);
    otg_wr(DWC2_DOEPTSIZ(gEpOut), (1u << 19) | gBulkMps);
    ctl &= ~(DXEPCTL_EPDIS | DXEPCTL_SNAK | DXEPCTL_STALL);
    otg_wr(DWC2_DOEPCTL(gEpOut), ctl | DXEPCTL_EPENA | DXEPCTL_CNAK);
}

static int dwc2_hardware_init(int enable_mux);

static void dwc2_poll_once(void)
{
    if (gSoftDisconUntilMs) {
        if ((int32_t)(n31_now_ms() - gSoftDisconUntilMs) < 0)
            return;
        gSoftDisconUntilMs = 0;
        /* Full clean DWC2 core soft-reset + FIFO/EP reset so Bulk IN/OUT DATA0 PIDs
         * and EPENA state start spotless for macOS usbmuxd version handshake! */
        (void)dwc2_hardware_init(1);
        kprintf("N31UsbBlock: USBMux cleanly re-initialized & re-attached to USB bus!\n");
        return;
    }

    uint32_t gint = otg_rd(DWC2_GINTSTS);

    if (gint & GINTSTS_USBRST) {
        otg_wr(DWC2_GINTSTS, GINTSTS_USBRST);
        gConfigured = 0;
        gHaveSetup = 0;
        gMuxEpoch++;
        gMuxRxHead = gMuxRxTail = 0;
        otg_wr(DWC2_DCFG, otg_rd(DWC2_DCFG) & ~(0x7fu << 4));
        dwc2_flush_fifos();
        dwc2_arm_ep0_out();
    }

    if (gint & GINTSTS_ENUMDONE) {
        otg_wr(DWC2_GINTSTS, GINTSTS_ENUMDONE);
        uint32_t spd = (otg_rd(DWC2_DSTS) >> 1) & 3u;
        gBulkMps = (spd == 0u) ? 512u : 64u;
        otg_wr(DWC2_DIEPCTL(0), otg_rd(DWC2_DIEPCTL(0)) & ~3u);
        dwc2_arm_ep0_out();
    }

    while (otg_rd(DWC2_GINTSTS) & GINTSTS_RXFLVL) {
        uint32_t grx = otg_rd(DWC2_GRXSTSP);
        uint32_t ep     = grx & 0xfu;
        uint32_t bcnt   = (grx >> 4) & 0x7ffu;
        uint32_t pktsts = (grx >> 17) & 0xfu;

        if (ep == 0 && pktsts == 6u) {
            dwc2_drain_fifo(0, gSetupPkt, bcnt, sizeof(gSetupPkt));
            gHaveSetup = 1u;
        } else if (ep == 0 && pktsts == 4u) {
            otg_wr(DWC2_DOEPINT(0), 0xffffffffu);
            if (gHaveSetup) {
                gHaveSetup = 0;
                dwc2_handle_setup();
            } else {
                dwc2_arm_ep0_out();
            }
        } else if (ep == gEpOut && pktsts == 2u) {
            if (gMuxMode && !gRxBuf) {
                uint8_t pkt[512];
                uint32_t cap = (bcnt <= sizeof(pkt)) ? bcnt : (uint32_t)sizeof(pkt);
                dwc2_drain_fifo(gEpOut, pkt, bcnt, cap);
                for (uint32_t i = 0; i < cap; i++) {
                    uint32_t next = (gMuxRxTail + 1u) & N31_MUX_RX_RING_MASK;
                    if (next == gMuxRxHead) break;
                    gMuxRxRing[gMuxRxTail] = pkt[i];
                    gMuxRxTail = next;
                }
            } else {
                uint32_t room = (gRxBuf && gRxGot < gRxWant) ? (gRxWant - gRxGot) : 0u;
                dwc2_drain_fifo(gEpOut, gRxBuf ? (gRxBuf + gRxGot) : NULL, bcnt, room);
                gRxGot += (bcnt < room) ? bcnt : room;
            }
        } else if (ep == gEpOut && pktsts == 3u) {
            otg_wr(DWC2_DOEPINT(gEpOut), 0xffffffffu);
            if (gMuxMode && !gRxBuf) {
                dwc2_arm_mux_out();
            } else {
                gRxDone = 1u;
            }
        } else {
            if (bcnt > 0)
                dwc2_drain_fifo(ep, NULL, bcnt, 0);
            if (ep == 0 && pktsts == 3u) {
                otg_wr(DWC2_DOEPINT(0), 0xffffffffu);
                dwc2_arm_ep0_out();
            }
        }
    }
    /* Safety net: never allow EP0 OUT (or USBMux Bulk OUT) to stay unarmed */
    if (gDwc2Online && !(otg_rd(DWC2_DOEPCTL(0)) & DXEPCTL_EPENA))
        dwc2_arm_ep0_out();
    if (gMuxMode && gConfigured && !gRxBuf)
        dwc2_arm_mux_out();
}

static int dwc2_bulk_read(void *buf, uint32_t len, uint32_t timeout_ms)
{
    uint8_t *dst = (uint8_t *)buf;
    uint32_t got = 0;
    uint32_t t0 = n31_now_ms();

    while (got < len) {
        if (!gConfigured)
            return -2;
        uint32_t rem = len - got;
        uint32_t xfer = (rem > 4108u) ? 4108u : rem;
        uint32_t pktcnt = (xfer + gBulkMps - 1u) / gBulkMps;
        /* DWC2 spec: DOEPTSIZ.XferSize MUST be a multiple of wMaxPacketSize */
        uint32_t arm_sz = pktcnt * gBulkMps;

        gRxBuf  = dst + got;
        gRxWant = xfer;
        gRxGot  = 0;
        gRxDone = 0;

        otg_wr(DWC2_DOEPINT(gEpOut), 0xffffffffu);
        otg_wr(DWC2_DOEPTSIZ(gEpOut), (pktcnt << 19) | arm_sz);
        uint32_t ctl = otg_rd(DWC2_DOEPCTL(gEpOut));
        ctl &= ~(DXEPCTL_EPDIS | DXEPCTL_SNAK | DXEPCTL_STALL);
        otg_wr(DWC2_DOEPCTL(gEpOut), ctl | DXEPCTL_EPENA | DXEPCTL_CNAK);

        while (!gRxDone) {
            dwc2_poll_once();
            if (!gConfigured) {
                gRxBuf = NULL;
                return -2;
            }
            if ((uint32_t)(n31_now_ms() - t0) > timeout_ms) {
                kprintf("N31UsbBlock: bulk_read TIMEOUT want=%u got=%u/%u doepctl=0x%08x doeptsiz=0x%08x doepint=0x%08x gint=0x%08x\n",
                        xfer, gRxGot, len, otg_rd(DWC2_DOEPCTL(gEpOut)),
                        otg_rd(DWC2_DOEPTSIZ(gEpOut)), otg_rd(DWC2_DOEPINT(gEpOut)),
                        otg_rd(DWC2_GINTSTS));
                gRxBuf = NULL;
                return -1;
            }
            IODelay(1);
        }
        got += gRxGot;
        gRxBuf = NULL;
        if (gRxGot == 0)
            return -1;
    }
    return 0;
}

static int dwc2_bulk_send(const void *buf, uint32_t len, uint32_t timeout_ms)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t sent = 0;
    while (sent < len) {
        if (!gConfigured)
            return -2;
        uint32_t chunk = len - sent;
        if (chunk > 4096u)
            chunk = 4096u;
        int rc = dwc2_ep_write_pio(gEpIn, p + sent, chunk, gBulkMps, timeout_ms);
        if (rc != 0)
            return rc;
        sent += chunk;
    }
    return 0;
}

static void dwc2_select_endpoints(uint32_t hwcfg1, uint32_t hwcfg2)
{
    uint32_t num_eps = (hwcfg2 >> 10) & 0xfu;
    if (num_eps < 2u || num_eps > 15u)
        num_eps = 6u;
    gEpIn = 0;
    gEpOut = 0;
    for (uint32_t ep = 1u; ep <= num_eps; ep++) {
        uint32_t dir = (hwcfg1 >> (2u * ep)) & 3u; /* 0=BIDIR, 1=IN, 2=OUT */
        if (!gEpIn && (dir == 0u || dir == 1u))
            gEpIn = ep;
        else if (!gEpOut && (dir == 0u || dir == 2u))
            gEpOut = ep;
    }
    if (!gEpIn)  gEpIn = 1u;
    if (!gEpOut) gEpOut = (gEpIn == 1u) ? 2u : 1u;
}

void n31_usb_blk_premap(void)
{
    if (!gOtgBase) gOtgBase = ml_io_map(N31_USB_OTG_PHYS, 0x10000u);
    if (!gPhyBase) gPhyBase = ml_io_map(N31_USB_PHY_PHYS, 0x1000u);
    if (!gClkBase) gClkBase = ml_io_map(N31_CLKCON_PHYS,  0x1000u);
}

static int dwc2_hardware_init(int enable_mux)
{
    if (!gOtgBase) gOtgBase = ml_io_map(N31_USB_OTG_PHYS, 0x10000u);
    if (!gPhyBase) gPhyBase = ml_io_map(N31_USB_PHY_PHYS, 0x1000u);
    if (!gClkBase) gClkBase = ml_io_map(N31_CLKCON_PHYS,  0x1000u);
    if (!gOtgBase || !gPhyBase || !gClkBase)
        return -1;

    clk_wr(0x4cu, clk_rd(0x4cu) & ~0x8u);
    clk_wr(0x48u, clk_rd(0x48u) & ~0x4u);
    __asm__ volatile("dsb sy" ::: "memory");

    otg_wr(DWC2_PCGCCTL, 0u);
    IODelay(10);
    phy_wr(0x00u, 0u);
    IODelay(10);
    phy_wr(0x08u, 1u);
    IODelay(10);
    phy_wr(0x08u, 0u);
    IODelay(10);
    phy_wr(0x1cu, 6u);
    phy_wr(0x04u, 1u);
    phy_wr(0x34u, 4u);
    IODelay(1000);

    (void)wait_reg_bits(gPhyBase + 0x28u, 0x20u, 0x20u, 50u);

    uint32_t snpsid = otg_rd(DWC2_GSNPSID);
    if ((snpsid >> 16) != 0x4f54u)
        return -1;

    (void)wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_AHBIDLE, GRSTCTL_AHBIDLE, 50u);
    otg_wr(DWC2_GRSTCTL, GRSTCTL_CSFTRST);
    (void)wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_CSFTRST, 0u, 50u);
    (void)wait_reg_bits(gOtgBase + DWC2_GRSTCTL, GRSTCTL_AHBIDLE, GRSTCTL_AHBIDLE, 50u);

    otg_wr(DWC2_DCTL, DCTL_SFTDISCON);
    IODelay(20000);

    uint32_t hwcfg1 = otg_rd(DWC2_GHWCFG1);
    uint32_t hwcfg2 = otg_rd(DWC2_GHWCFG2);
    uint32_t hwcfg3 = otg_rd(DWC2_GHWCFG3);
    uint32_t hwcfg4 = otg_rd(DWC2_GHWCFG4);
    uint32_t dfifo  = (hwcfg3 >> 16) & 0xffffu;
    gDedFifo = (hwcfg4 >> 25) & 1u;
    dwc2_select_endpoints(hwcfg1, hwcfg2);

    otg_wr(DWC2_GAHBCFG, 0u);
    otg_wr(DWC2_GINTMSK, 0u);
    otg_wr(DWC2_GUSBCFG, 0x1408u);
    otg_wr(DWC2_DCFG, 0u);

    uint32_t rx_sz  = (dfifo >= 2000u) ? 1280u : ((dfifo >= 1200u) ? 512u : 256u);
    uint32_t tx0_sz = gDedFifo ? ((dfifo >= 1200u) ? 128u : 64u)
                               : ((dfifo >= 1200u) ? 512u : 256u);
    uint32_t tx1_sz = (dfifo >= 1200u) ? 512u : 256u;

    otg_wr(DWC2_GRXFSIZ, rx_sz);
    otg_wr(DWC2_GNPTXFSIZ, (tx0_sz << 16) | rx_sz);
    if (gDedFifo)
        otg_wr(DWC2_DIEPTXF(1), (tx1_sz << 16) | (rx_sz + tx0_sz));

    dwc2_flush_fifos();
    otg_wr(DWC2_GINTSTS, 0xffffffffu);
    otg_wr(DWC2_DAINTMSK, 0u);
    otg_wr(DWC2_DIEPMSK, 0u);
    otg_wr(DWC2_DOEPMSK, 0u);

    gConfigured = 0;
    gHostSectors = 0;
    gBulkMps = 512u;
    gSeq = 1u;
    gMuxRxHead = gMuxRxTail = 0;
    gMuxEpoch++;
    {
        int mux_arg = 1;
        (void)PE_parse_boot_argn("n31_usbmux", &mux_arg, sizeof(mux_arg));
        gMuxMode = (enable_mux && mux_arg != 0) ? 1u : 0u;
    }
    gN31LastUsbTick = gN31TickCount;
    gN31DeadmanArmed = 1u;

    uint32_t cpacr = 0;
    __asm__ volatile("mrc p15, 0, %0, c1, c0, 2" : "=r"(cpacr));
    otg_wr(DWC2_DCTL, 0u);
    gDwc2Online = 1u;
    kprintf("N31UsbBlock: DWC2 online id=0x%08x cfg1=0x%08x dfifo=%u ded=%u epIn=0x%02x epOut=0x%02x mux=%u cpacr=0x%08x\n",
            snpsid, hwcfg1, dfifo, gDedFifo, 0x80u | gEpIn, gEpOut, gMuxMode, cpacr);
    return 0;
}

int n31_usb_blk_read(uint64_t lba, uint32_t count, void *buf);

int n31_usb_blk_init(uint64_t *out_sectors)
{
    if (!out_sectors)
        return -1;
    if (dwc2_hardware_init(0) != 0)
        return -1;

    /* Wait cleanly in EP0 poll loop until host sends VREQ_ATTACH (0xB0) */
    uint32_t t_start = n31_now_ms();
    uint32_t last_log = t_start;
    while ((uint32_t)(n31_now_ms() - t_start) < 120000u) {
        dwc2_poll_once();
        if (gConfigured && gHostSectors > 0) {
            static uint8_t probe_buf[1024];
            /* Give host 50 ms after VREQ_ATTACH to enter bulk read loop */
            uint32_t tw = n31_now_ms();
            while ((uint32_t)(n31_now_ms() - tw) < 50u) {
                dwc2_poll_once();
                IODelay(100);
            }
            int prc = n31_usb_blk_read(2ULL, 2u, probe_buf);
            if (prc != 0) {
                kprintf("N31UsbBlock: bulk selftest FAILED rc=%d diep=0x%08x doep=0x%08x rxGot=%u rxDone=%u; staying on EP0\n",
                        prc, otg_rd(DWC2_DIEPINT(gEpIn)), otg_rd(DWC2_DOEPINT(gEpOut)), gRxGot, gRxDone);
                gHostSectors = 0;
                continue;
            }
            kprintf("N31UsbBlock: bulk selftest OK! HFS+ sig=%c%c (0x%02x%02x) sectors=%llu (%llu MiB)\n",
                    probe_buf[0], probe_buf[1], probe_buf[0], probe_buf[1],
                    (unsigned long long)gHostSectors,
                    (unsigned long long)((gHostSectors * 512ULL) >> 20));
            *out_sectors = gHostSectors;
            return 0;
        }
        uint32_t now = n31_now_ms();
        if ((uint32_t)(now - last_log) >= 3000u) {
            kprintf("N31UsbBlock: waiting for host attach 0xB0 (cfg=%u mps=%u)\n",
                    gConfigured, gBulkMps);
            last_log = now;
        }
        IODelay(20);
    }
    kprintf("N31UsbBlock: timed out waiting for host attach\n");
    return -1;
}

int n31_usb_blk_read(uint64_t lba, uint32_t count, void *buf)
{
    static uint8_t rx_frame[sizeof(struct n31_usb_resp) + 8u * 512u];
    static uint32_t sConsecFail = 0;
    if (!gConfigured || !buf || count == 0 || count > 8u)
        return -1;
    struct n31_usb_req req;
    struct n31_usb_resp resp;
    req.magic = N31_USB_REQ_MAGIC;
    req.op    = N31_USB_OP_READ;
    req.lba   = lba;
    req.count = count;
    req.seq   = gSeq++;

    if (dwc2_bulk_send(&req, sizeof(req), 5000u) != 0) {
        kprintf("N31UsbBlock: READ req send failed seq=%u lba=%llu cnt=%u diepctl=0x%08x diepint=0x%08x gint=0x%08x\n",
                req.seq, (unsigned long long)lba, count,
                otg_rd(DWC2_DIEPCTL(gEpIn)), otg_rd(DWC2_DIEPINT(gEpIn)), otg_rd(DWC2_GINTSTS));
        if (++sConsecFail >= 3u) { extern void n31_panic_halt(void); n31_panic_halt(); }
        return -1;
    }
    uint32_t frame_len = (uint32_t)sizeof(resp) + count * 512u;
    int rrc = dwc2_bulk_read(rx_frame, frame_len, 10000u);
    if (rrc != 0) {
        kprintf("N31UsbBlock: READ frame recv failed rc=%d seq=%u lba=%llu cnt=%u rxGot=%u rxDone=%u\n",
                rrc, req.seq, (unsigned long long)lba, count, gRxGot, gRxDone);
        if (++sConsecFail >= 3u) { extern void n31_panic_halt(void); n31_panic_halt(); }
        return -1;
    }
    memcpy(&resp, rx_frame, sizeof(resp));
    if (resp.magic != N31_USB_RESP_MAGIC || resp.status != 0 || resp.seq != req.seq) {
        kprintf("N31UsbBlock: READ bad resp magic=0x%08x st=%u seq=%u (want %u) rxGot=%u frame=%u w0=0x%08x\n",
                resp.magic, resp.status, resp.seq, req.seq, gRxGot, frame_len,
                *(uint32_t *)(rx_frame + 12u));
        if (++sConsecFail >= 3u) { extern void n31_panic_halt(void); n31_panic_halt(); }
        return -1;
    }
    sConsecFail = 0;
    memcpy(buf, rx_frame + sizeof(resp), count * 512u);
    gN31BootReads++;
    gN31LastUsbTick = gN31TickCount;
    return 0;
}

int n31_usb_blk_write(uint64_t lba, uint32_t count, const void *buf)
{
    if (!gConfigured || !buf || count == 0)
        return -1;
    struct n31_usb_req req;
    struct n31_usb_resp resp;
    req.magic = N31_USB_REQ_MAGIC;
    req.op    = N31_USB_OP_WRITE;
    req.lba   = lba;
    req.count = count;
    req.seq   = gSeq++;

    if (dwc2_bulk_send(&req, sizeof(req), 5000u) != 0)
        return -1;
    if (dwc2_bulk_send(buf, count * 512u, 10000u) != 0)
        return -1;
    if (dwc2_bulk_read(&resp, sizeof(resp), 5000u) != 0)
        return -1;
    if (resp.magic != N31_USB_RESP_MAGIC || resp.status != 0 || resp.seq != req.seq)
        return -1;
    gN31LastUsbTick = gN31TickCount;
    return 0;
}

void n31_usb_blk_poll_idle(void)
{
    if (!gDwc2Online)
        return;
    dwc2_poll_once();
}

void n31_usb_blk_ensure_ep0(void)
{
    if (!gDwc2Online) {
        (void)dwc2_hardware_init(1);
    } else if (gOtgBase) {
        dwc2_flush_fifos();
        otg_wr(DWC2_DOEPINT(0), 0xffffffffu);
        otg_wr(DWC2_DIEPINT(0), 0xffffffffu);
        dwc2_arm_ep0_out();
    }
}

/* Public USBMux v1 transport hooks (called under N31BlockDev USB lock) */
void n31_usb_mux_soft_reconnect(void)
{
    if (!gDwc2Online || !gMuxMode || !gOtgBase || gSoftDisconUntilMs)
        return;
    kprintf("N31UsbBlock: USBMux soft-reconnect (lockdownd:62078 ready -> re-enumerating 05ac:1293 for Finder!)\n");
    gConfigured = 0;
    gHaveSetup = 0;
    gMuxEpoch++;
    gMuxRxHead = gMuxRxTail = 0;
    otg_wr(DWC2_DCTL, DCTL_SFTDISCON);
    uint32_t until = n31_now_ms() + 250u;
    gSoftDisconUntilMs = until ? until : 1u;
}

int n31_usb_mux_is_configured(void)
{
    return (gDwc2Online && gMuxMode && gConfigured) ? 1 : 0;
}

uint32_t n31_usb_mux_epoch(void)
{
    return gMuxEpoch;
}

uint32_t n31_usb_mux_rx_pop(uint8_t *dst, uint32_t max_len)
{
    if (!dst || !max_len) return 0u;
    uint32_t n = 0u;
    while (n < max_len && gMuxRxHead != gMuxRxTail) {
        dst[n++] = gMuxRxRing[gMuxRxHead];
        gMuxRxHead = (gMuxRxHead + 1u) & N31_MUX_RX_RING_MASK;
    }
    if (n > 0u) dwc2_arm_mux_out();
    return n;
}

int n31_usb_mux_tx_send(const uint8_t *src, uint32_t len)
{
    if (!gDwc2Online || !gMuxMode || !gConfigured || !src || len == 0u)
        return -1;
    int rc = dwc2_bulk_send(src, len, 4000u);
    if (rc != 0)
        return rc;
    /* Apple usbmuxd expects ZLP when frame length is an exact multiple of wMaxPacketSize */
    if ((len % gBulkMps) == 0u) {
        rc = dwc2_ep_write_pio(gEpIn, NULL, 0u, gBulkMps, 4000u);
    }
    return rc;
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
