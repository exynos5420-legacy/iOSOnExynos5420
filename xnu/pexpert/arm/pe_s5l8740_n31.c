/*
 * Platform Expert for Apple iPod nano 7G (S5L8740 / N31, Cortex-A5).
 * Hardware support for XNU on S5L8740 hardware and NanoEmu.
 */

#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include "n31_apple_logo.h"
#include <pexpert/arm/boot.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>
#include <arm/pmap.h>

#define KPRINTF_PREFIX "PE_S5L8740_N31: "
#define REG32(a) (*(volatile uint32_t *)(uintptr_t)(a))

extern void rtclock_intr(arm_saved_state_t *regs);
extern void rtc_configure(uint64_t hz);
extern void irq_iokit_dispatch(uint32_t irq);

/* Physical MMIO bases (Samsung S5L8740 / N31) */
#define N31_VIC0_PHYS       0x38e00000u
#define N31_VIC1_PHYS       0x38e01000u
#define N31_IRQ_EDGE_PHYS   0x38e02000u
#define N31_TIMER_PHYS      0x3c700000u
#define N31_TIMER_SIZE      0x00001000u
#define N31_WDT_PHYS        0x3c800000u
#define N31_CLKCON_PHYS     0x3c500000u
#define N31_UART3_PHYS      0x3dd00000u
#define N31_LCD_PHYS        0x38900000u
#define N31_DSI_BRIDGE_PHYS 0x38300000u
#define N31_DSI_HOST_PHYS   0x3d800000u

/* Reserved top-of-DRAM log buffer (256 KiB) */
#define N31_LOGBUF_PHYS     0x0bf00000u
#define N31_LOGBUF_SIZE     0x00040000u
#define N31_LOGBUF_MAX      (0x0003f000u - 8u)
#define N31_LOGBUF_MAGIC    0x474f4c4eu /* "NLOG" */

/* PL192 VIC register offsets */
#define VIC_IRQSTATUS       0x000u
#define VIC_FIQSTATUS       0x004u
#define VIC_RAWINTR         0x008u
#define VIC_INTSELECT       0x00cu
#define VIC_INTENABLE       0x010u
#define VIC_INTENCLEAR      0x014u
#define VIC_SWPRIORITYMASK  0x024u
#define VIC_VECTADDRS       0x100u
#define VIC_ADDRESS         0xf00u

/* S5L8740 VIC0 timer IRQ line */
#define N31_IRQ_TIMER       8u

/* S5L8740 Timer block offsets (0x3c700000) */
#define TMR_B_BASE          0x020u /* 16-bit periodic channel B -> IRQ 8 */
#define TMR_CON             0x00u
#define TMR_CMD             0x04u
#define TMR_DATA0           0x08u
#define TMR_DATA1           0x0cu
#define TMR_PRE             0x10u
#define TMR_CNT             0x14u
#define TMR_CNT64_HI        0x80u
#define TMR_CNT64_LO        0x84u

/* S5L UART3 offsets */
#define UART_UFSTAT         0x18u
#define UART_UTXH           0x20u
#define UART_URXH           0x24u
#define UART_UTRSTAT        0x10u

struct n31_log_hdr {
    uint32_t magic;
    uint32_t wpos;
    char data[];
};

/* Mapped virtual bases */
vm_offset_t gN31Vic0Base;
vm_offset_t gN31Vic1Base;
vm_offset_t gN31IrqEdgeBase;
vm_offset_t gN31TimerBase;
vm_offset_t gN31WdtBase;
vm_offset_t gN31ClkBase;
vm_offset_t gN31UartBase;
vm_offset_t gN31LcdBase;
vm_offset_t gN31DsiBridgeBase;
vm_offset_t gN31DsiHostBase;
vm_offset_t gN31LogBase;
vm_offset_t gN31FbVirt;
volatile vm_offset_t gN31ActiveFbVirt = 0;
volatile uint32_t gN31ActiveFbPhys = 0;
static volatile int gN31GraphicsActive = 0;
static volatile int gN31DsiActive = 0;
static volatile uint64_t gN31DsiPushStart = 0;
static uint64_t gN31PresentSeq = 0;
volatile uint32_t gN31BootReads = 0;
volatile uint32_t gN31DsiPushCount = 0;
volatile uint32_t gN31LastUsbTick = 0;
volatile uint32_t gN31DeadmanArmed = 0;
volatile uint32_t gN31LastIrqPc = 0;
volatile uint32_t gN31LastIrqLr = 0;

/* Early boot buffer for chars printed between arm_vm_init TTB switch and ml_io_map */
static volatile int gN31EarlyPhysOk = 1;
static char gN31EarlyRing[16384];
static uint32_t gN31EarlyLen = 0;

uint64_t clock_decrementer = 10000; /* updated to 4000 (4 ms / 250 Hz) on real silicon */
static boolean_t clock_initialized = FALSE;
static volatile boolean_t clock_had_irq = FALSE;
static uint64_t gN31TimebaseOffset = 0;
volatile uint32_t gN31TickCount = 0;
uint32_t gN31TickHz = 100u;
static uint32_t gN31CpuMhz = 342u;

static void n31_uart_tx_raw(vm_offset_t base, char c)
{
    /* Non-blocking UART3 TX: on NanoEmu the FIFO is always ready (100% output),
     * while on real physical Nano 7G (no wired UART cable) this eliminates 5-9 ms
     * busy-wait stalls per kprintf/IOLog while NLOG captures 100% in DRAM! */
    if ((REG32(base + UART_UFSTAT) & (1u << 9)) == 0)
        REG32(base + UART_UTXH) = (uint32_t)(uint8_t)c;
}

static void n31_logbuf_append(vm_offset_t base, char c)
{
    volatile struct n31_log_hdr *h = (volatile struct n31_log_hdr *)base;
    if (h->magic != N31_LOGBUF_MAGIC || h->wpos > N31_LOGBUF_MAX) {
        h->magic = N31_LOGBUF_MAGIC;
        h->wpos = 0;
    }
    uint32_t p = h->wpos;
    if (p < N31_LOGBUF_MAX) {
        h->data[p] = c;
        h->wpos = p + 1u;
    }
}

void n31_vm_will_switch(void)
{
    gN31EarlyPhysOk = 0;
}

void n31_early_putc(char c)
{
    if (gN31UartBase) {
        if (c == '\n')
            n31_uart_tx_raw(gN31UartBase, '\r');
        n31_uart_tx_raw(gN31UartBase, c);
        if (gN31LogBase)
            n31_logbuf_append(gN31LogBase, c);
        return;
    }
    if (gN31EarlyPhysOk) {
        if (c == '\n')
            n31_uart_tx_raw(N31_UART3_PHYS, '\r');
        n31_uart_tx_raw(N31_UART3_PHYS, c);
        n31_logbuf_append(N31_LOGBUF_PHYS, c);
    } else if (gN31EarlyLen < sizeof(gN31EarlyRing)) {
        gN31EarlyRing[gN31EarlyLen++] = c;
    }
}

void S5L8740_putc(int c)
{
    n31_early_putc((char)c);
}

uint64_t n31_read_usec_raw(void);
static void n31_draw_boot_splash(void);
static void n31_draw_boot_splash_with_log(void);
uint32_t n31_lcd_remaining_us(void);
void n31_lcd_wait_idle(void);
int n31_display_is_on(void);
void n31_activity_kick(void);
void n31_lcd_present(uint32_t phys_fb);

extern void n31_blk_flush_for_reboot(void);

int n31_is_real_hw(void)
{
    return (gN31LcdBase && REG32(gN31LcdBase + 0x00u) != 0u) ? 1 : 0;
}

static void n31_persist_panic_log(void);

void n31_wdt_reboot(void)
{
    n31_blk_flush_for_reboot();
    __asm__ volatile("cpsid aif" ::: "memory");
    n31_persist_panic_log();
    if (gN31WdtBase) {
        REG32(gN31WdtBase + 0x00u) = 0x00100000u;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    for (;;) __asm__ volatile("wfi");
}

static void n31_persist_panic_log(void)
{
    extern void n31_mbx_dcache_clean_all(void);
    if (!gN31LogBase || !gVirtBase || 0x095f0000UL < gPhysBase)
        return;
    uint32_t wpos = *(volatile uint32_t *)(gN31LogBase + 4u);
    if (wpos > N31_LOGBUF_MAX)
        wpos = 0u;
    volatile char *dst = (volatile char *)(gVirtBase + (0x095f0000u - gPhysBase));
    static const char hdr[] = "NBLG1234\n[XNU-PANIC]\n";
    uint32_t pos = 0;
    for (uint32_t i = 0; hdr[i] && pos < 4095u; i++)
        dst[pos++] = hdr[i];
    uint32_t max_tail = 4095u - pos;
    uint32_t start = (wpos > max_tail) ? (wpos - max_tail) : 0u;
    volatile const char *src = (volatile const char *)(gN31LogBase + 8u);
    for (uint32_t i = start; i < wpos && pos < 4095u; i++) {
        char c = src[i];
        dst[pos++] = c ? c : ' ';
    }
    dst[pos] = '\0';
    n31_mbx_dcache_clean_all();
    __asm__ volatile("dsb sy" ::: "memory");
}

void n31_panic_halt(void)
{
    extern void n31_usb_blk_poll_idle(void);
    extern void n31_usb_blk_ensure_ep0(void);
    n31_blk_flush_for_reboot();
    __asm__ volatile("cpsid aif" ::: "memory");
    n31_persist_panic_log();
    clock_initialized = FALSE; /* force synchronous 20ms DSI flush */
    gN31GraphicsActive = 0;
    if (PE_state.video.v_baseAddr) {
        n31_draw_boot_splash_with_log();
        n31_lcd_present((uint32_t)PE_state.video.v_baseAddr);
    }
    if (gN31LcdBase && REG32(gN31LcdBase + 0x00u) != 0u) {
        /* Real hardware: keep USB EP0 alive for 15s so host dumps full NLOG,
         * then auto-reboot cleanly back to RetailOS. */
        n31_usb_blk_ensure_ep0();
        uint64_t t0 = n31_read_usec_raw();
        while ((n31_read_usec_raw() - t0) < 15000000ULL) {
            n31_usb_blk_poll_idle();
            __asm__ volatile("nop");
        }
        n31_wdt_reboot();
    }
    for (;;) __asm__ volatile("wfi");
}

/* Unified host->guest programmatic test control FIFO (UART3 RX in NanoEmu,
 * USB EP0 VREQ 0xE3 on real hardware, readable via sysctl kern.n31_ctl). */
#define N31_CTL_QSIZE 16u
static char     gN31CtlLine[256];
static uint32_t gN31CtlLen = 0u;
static char     gN31CtlQ[N31_CTL_QSIZE][256];
static uint32_t gN31CtlQSeq[N31_CTL_QSIZE];
static volatile uint32_t gN31CtlQHead = 0u;
static volatile uint32_t gN31CtlQTail = 0u;
static volatile uint32_t gN31CtlSeq = 0u;

static int n31_ctl_parse_u32(const char **pp, uint32_t *out)
{
    const char *p = *pp;
    while (*p == ' ' || *p == '\t') p++;
    if (*p < '0' || *p > '9') return 0;
    uint32_t v = 0;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
        p += 2;
        while ((*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f') || (*p >= 'A' && *p <= 'F')) {
            uint32_t d = (*p <= '9') ? (uint32_t)(*p - '0')
                       : (*p <= 'F') ? (uint32_t)(*p - 'A' + 10)
                       : (uint32_t)(*p - 'a' + 10);
            v = (v << 4) | d;
            p++;
        }
    } else {
        while (*p >= '0' && *p <= '9') { v = v * 10u + (uint32_t)(*p - '0'); p++; }
    }
    *pp = p;
    *out = v;
    return 1;
}

void n31_ctl_push_byte(uint8_t ch)
{
    if (ch == '\r') return;
    if (ch == '\n' || ch == '\0') {
        if (gN31CtlLen == 0u) return;
        gN31CtlLine[gN31CtlLen] = '\0';
        /* Handle direct kernel input injection immediately (works in NanoEmu & real HW!) */
        if (gN31CtlLine[0] == 'T' && gN31CtlLine[1] == 'C' && gN31CtlLine[2] == 'H' && gN31CtlLine[3] == ' ') {
            extern void n31_touch_inject(uint16_t x, uint16_t y, uint32_t down);
            const char *p = gN31CtlLine + 4;
            uint32_t x = 0, y = 0, dn = 0;
            if (n31_ctl_parse_u32(&p, &x) && n31_ctl_parse_u32(&p, &y) && n31_ctl_parse_u32(&p, &dn))
                n31_touch_inject((uint16_t)x, (uint16_t)y, dn ? 1u : 0u);
        } else if (gN31CtlLine[0] == 'B' && gN31CtlLine[1] == 'T' && gN31CtlLine[2] == 'N' && gN31CtlLine[3] == ' ') {
            extern void n31_pmu_inject_button(uint16_t usage_page, uint16_t usage, uint32_t down);
            const char *p = gN31CtlLine + 4;
            uint32_t usage = 0, dn = 0;
            if (n31_ctl_parse_u32(&p, &usage) && n31_ctl_parse_u32(&p, &dn))
                n31_pmu_inject_button(0x0cu, (uint16_t)usage, dn ? 1u : 0u);
        } else {
            uint32_t next_tail = (gN31CtlQTail + 1u) % N31_CTL_QSIZE;
            if (next_tail == gN31CtlQHead) {
                /* Drop oldest if queue overflows */
                gN31CtlQHead = (gN31CtlQHead + 1u) % N31_CTL_QSIZE;
            }
            uint32_t slot = gN31CtlQTail;
            for (uint32_t i = 0; i <= gN31CtlLen && i < sizeof(gN31CtlQ[0]); i++)
                gN31CtlQ[slot][i] = gN31CtlLine[i];
            gN31CtlQ[slot][sizeof(gN31CtlQ[0]) - 1u] = '\0';
            gN31CtlSeq++;
            gN31CtlQSeq[slot] = gN31CtlSeq;
            gN31CtlQTail = next_tail;
            kprintf("[N31-CTL] #%u %s\n", (unsigned)gN31CtlSeq, gN31CtlQ[slot]);
        }
        gN31CtlLen = 0u;
        return;
    }
    if (gN31CtlLen + 1u < sizeof(gN31CtlLine))
        gN31CtlLine[gN31CtlLen++] = (char)ch;
}

int n31_ctl_format(char *out, int cap)
{
    if (!out || cap < 4) return 0;
    if (gN31CtlQHead == gN31CtlQTail) {
        out[0] = '0'; out[1] = ':'; out[2] = '\0';
        return 2;
    }
    uint32_t slot = gN31CtlQHead;
    uint32_t seq = gN31CtlQSeq[slot];
    char num[12];
    int ni = 0, k = 0;
    uint32_t v = seq;
    while (v && ni < 11) { num[ni++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (ni > 0 && k < cap - 2) out[k++] = num[--ni];
    out[k++] = ':';
    for (int i = 0; gN31CtlQ[slot][i] && k < cap - 1; i++)
        out[k++] = gN31CtlQ[slot][i];
    out[k] = '\0';
    gN31CtlQHead = (slot + 1u) % N31_CTL_QSIZE;
    return k;
}

void n31_ctl_log_user(const char *msg)
{
    if (msg && msg[0])
        kprintf("%s\n", msg);
}

int S5L8740_getc(void)
{
    extern unsigned int debug_mode;
    /* Only hijack getc for USB EP0 log dump + auto-reboot when XNU is ACTUALLY
     * in Debugger()/KDP panic (debug_mode != 0). Never steal UART3 RX bytes from
     * n31_ctl during normal serial_keyboard polling! */
    if (debug_mode)
        n31_panic_halt();
    return -1;
}

uint64_t n31_read_usec_raw(void)
{
    if (!gN31TimerBase)
        return 0;
    uint32_t hi1, lo, hi2;
    do {
        hi1 = REG32(gN31TimerBase + TMR_CNT64_HI);
        lo  = REG32(gN31TimerBase + TMR_CNT64_LO);
        hi2 = REG32(gN31TimerBase + TMR_CNT64_HI);
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

uint64_t S5L8740_get_timebase(void)
{
    if (!gN31TimerBase)
        return 0;
    uint64_t raw = n31_read_usec_raw();
    return (raw >= gN31TimebaseOffset) ? (raw - gN31TimebaseOffset) : raw;
}

uint64_t S5L8740_timer_value(void)
{
    if (!gN31TimerBase)
        return 0;
    return (uint64_t)REG32(gN31TimerBase + TMR_B_BASE + TMR_CNT);
}

void S5L8740_timer_enabled(int enable)
{
    if (!gN31TimerBase)
        return;

    if (enable) {
        /* Channel B periodic tick on VIC0 IRQ 8:
         * NanoEmu clocks Timer B at 3 MHz (PRE=0, period=30000 -> 100 Hz / 10 ms).
         * Real S5L8740 silicon (lcd_ctl != 0) clocks Timer B at 12 MHz (PRE=2 -> 4.000 MHz):
         * period=4000 -> EXACT 1000 Hz (1.000 ms tick) so 16.667 ms VSync fires with <=1ms
         * jitter instead of quantizing to 16.500 ms (< 16.667 ms -> QuartzCore 50% skips!). */
        int real_hw = (gN31LcdBase && REG32(gN31LcdBase + 0x00u) != 0u) ? 1 : 0;
        uint32_t period = real_hw ? 4000u : 30000u;
        uint32_t pre = real_hw ? 2u : 0u;
        gN31TickHz = real_hw ? 1000u : 100u;
        clock_decrementer = real_hw ? 1000ULL : 10000ULL;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CMD) = 0u;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_PRE) = pre;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_DATA0) = period;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CON) = 0x70000u | (1u << 12) | (1u << 6);
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CMD) = 3u; /* start + clear */
    } else {
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CMD) = 0u;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CON) = 0x70000u;
    }
}

void n31_lcd_present_fmt(uint32_t phys_fb, uint32_t lcd_fmt)
{
    if (!gN31LcdBase || !gN31DsiBridgeBase || !gN31DsiHostBase)
        return;

    /* Finish any in-flight MIPI-DSI command-mode transfer using the 1 MHz timer
     * (never affected by gN31TimebaseOffset changes during early boot).
     * Clear gN31DsiActive before writing bridge/host registers so the 1 kHz
     * Timer B IRQ cannot race and deassert bridge+0x80 mid-command! */
    if (gN31DsiActive) {
        while (n31_read_usec_raw() - gN31DsiPushStart < 18000ULL) {
            if ((n31_read_usec_raw() - gN31DsiPushStart) >= 15500ULL &&
                (REG32(gN31DsiBridgeBase + 0x8cu) & 3u) == 0u)
                break;
            __asm__ volatile("nop");
        }
        gN31DsiActive = 0;
        __asm__ volatile("dsb sy" ::: "memory");
        REG32(gN31DsiBridgeBase + 0x80u) = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
    }

    uint64_t t0 = n31_read_usec_raw();
    while (REG32(gN31DsiBridgeBase + 0x8cu) & 3u) {
        if (n31_read_usec_raw() - t0 > 30000ULL) {
            REG32(gN31DsiBridgeBase + 0x80u) = 0u;
            __asm__ volatile("dsb sy" ::: "memory");
            break;
        }
    }

    REG32(gN31LcdBase + 0x20u) = lcd_fmt; /* 0x002107ff=BGRA32, 0x002104ff=RGB565 */
    REG32(gN31LcdBase + 0x24u) = phys_fb;
    REG32(gN31LcdBase + 0x28u) = 240u;    /* Stride in PIXELS (240 for both 16bpp & 32bpp) */
    REG32(gN31LcdBase + 0x2cu) = 0u;
    REG32(gN31LcdBase + 0x30u) = (240u << 16) | 432u;
    REG32(gN31LcdBase + 0x34u) = 0u;
    REG32(gN31LcdBase + 0x04u) = (REG32(gN31LcdBase + 0x04u) & ~0x20u) | 0x10u;
    __asm__ volatile("dsb sy" ::: "memory");

    REG32(gN31DsiBridgeBase + 0x80u) = 1u;
    REG32(gN31DsiHostBase + 0x10u) &= ~(1u << 28);
    REG32(gN31DsiHostBase + 0x38u) = 0x0000002au;
    REG32(gN31DsiHostBase + 0x38u) = 0x000000efu;
    REG32(gN31DsiHostBase + 0x34u) = 0x00000529u;
    t0 = n31_read_usec_raw();
    while ((REG32(gN31DsiHostBase + 0x44u) & 0x500000u) != 0x500000u) {
        if (n31_read_usec_raw() - t0 > 20000ULL) break;
    }

    REG32(gN31DsiHostBase + 0x10u) &= ~(1u << 28);
    REG32(gN31DsiHostBase + 0x38u) = 0x0100002bu;
    REG32(gN31DsiHostBase + 0x38u) = 0x000000afu;
    REG32(gN31DsiHostBase + 0x34u) = 0x00000529u;
    t0 = n31_read_usec_raw();
    while ((REG32(gN31DsiHostBase + 0x44u) & 0x500000u) != 0x500000u) {
        if (n31_read_usec_raw() - t0 > 20000ULL) break;
    }

    REG32(gN31DsiHostBase + 0x34u) = 0x00002c05u;
    t0 = n31_read_usec_raw();
    while ((REG32(gN31DsiHostBase + 0x44u) & 0x400000u) != 0x400000u) {
        if (n31_read_usec_raw() - t0 > 20000ULL) break;
    }

    gN31DsiPushCount++;
    if (!clock_initialized) {
        /* Early boot before Timer B IRQ: complete 20 ms scanout synchronously
         * (proven on real S5L8740 hardware). */
        t0 = n31_read_usec_raw();
        while (n31_read_usec_raw() - t0 < 20000ULL)
            __asm__ volatile("nop");
        REG32(gN31DsiBridgeBase + 0x80u) = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
        gN31DsiActive = 0;
    } else {
        /* Hold bridge +0x80 = 1 while pixels scan out; Timer B tick releases it after 18 ms */
        gN31DsiPushStart = n31_read_usec_raw();
        __asm__ volatile("dsb sy" ::: "memory");
        gN31DsiActive = 1;
    }
}

uint32_t n31_lcd_remaining_us(void)
{
    if (!gN31LcdBase || !gN31DsiBridgeBase || !gN31DsiActive)
        return 0u;
    uint64_t elapsed = n31_read_usec_raw() - gN31DsiPushStart;
    if (elapsed >= 15500ULL)
        return 0u;
    return (uint32_t)(15500ULL - elapsed);
}

void n31_lcd_wait_idle(void)
{
    if (!gN31LcdBase || !gN31DsiBridgeBase || !gN31DsiActive)
        return;
    while (gN31DsiActive && (n31_read_usec_raw() - gN31DsiPushStart < 18000ULL)) {
        if ((n31_read_usec_raw() - gN31DsiPushStart) >= 15500ULL &&
            (REG32(gN31DsiBridgeBase + 0x8cu) & 3u) == 0u)
            break;
        __asm__ volatile("nop");
    }
    gN31DsiActive = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    REG32(gN31DsiBridgeBase + 0x80u) = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

void n31_lcd_present(uint32_t phys_fb)
{
    n31_lcd_present_fmt(phys_fb, 0x002107ffu);
}

static void n31_fill_rect(volatile uint32_t *fb, uint32_t x0, uint32_t y0,
                          uint32_t w, uint32_t h, uint32_t color)
{
    for (uint32_t y = y0; y < y0 + h && y < 432u; y++) {
        volatile uint32_t *row = fb + y * 240u;
        for (uint32_t x = x0; x < x0 + w && x < 240u; x++)
            row[x] = color;
    }
}

/* Compact 5x7 uppercase/digit/symbol font (ASCII 0x20..0x5F, 5 columns each, bit0=top) */
static const uint8_t kN31Font5x7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */ {0x00,0x00,0x5f,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */ {0x14,0x7f,0x14,0x7f,0x14}, /* '#' */
    {0x24,0x2a,0x7f,0x2a,0x12}, /* '$' */ {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */ {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1c,0x22,0x41,0x00}, /* '(' */ {0x00,0x41,0x22,0x1c,0x00}, /* ')' */
    {0x14,0x08,0x3e,0x08,0x14}, /* '*' */ {0x08,0x08,0x3e,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */ {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */ {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3e,0x51,0x49,0x45,0x3e}, /* '0' */ {0x00,0x42,0x7f,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */ {0x21,0x41,0x45,0x4b,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7f,0x10}, /* '4' */ {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3c,0x4a,0x49,0x49,0x30}, /* '6' */ {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */ {0x06,0x49,0x49,0x29,0x1e}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */ {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */ {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */ {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3e}, /* '@' */ {0x7e,0x11,0x11,0x11,0x7e}, /* 'A' */
    {0x7f,0x49,0x49,0x49,0x36}, /* 'B' */ {0x3e,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7f,0x41,0x41,0x22,0x1c}, /* 'D' */ {0x7f,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7f,0x09,0x09,0x09,0x01}, /* 'F' */ {0x3e,0x41,0x49,0x49,0x7a}, /* 'G' */
    {0x7f,0x08,0x08,0x08,0x7f}, /* 'H' */ {0x00,0x41,0x7f,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3f,0x01}, /* 'J' */ {0x7f,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7f,0x40,0x40,0x40,0x40}, /* 'L' */ {0x7f,0x02,0x0c,0x02,0x7f}, /* 'M' */
    {0x7f,0x04,0x08,0x10,0x7f}, /* 'N' */ {0x3e,0x41,0x41,0x41,0x3e}, /* 'O' */
    {0x7f,0x09,0x09,0x09,0x06}, /* 'P' */ {0x3e,0x41,0x51,0x21,0x5e}, /* 'Q' */
    {0x7f,0x09,0x19,0x29,0x46}, /* 'R' */ {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7f,0x01,0x01}, /* 'T' */ {0x3f,0x40,0x40,0x40,0x3f}, /* 'U' */
    {0x1f,0x20,0x40,0x20,0x1f}, /* 'V' */ {0x3f,0x40,0x38,0x40,0x3f}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */ {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */ {0x00,0x7f,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */ {0x00,0x41,0x41,0x7f,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */ {0x40,0x40,0x40,0x40,0x40}, /* '_' */
};

static void n31_draw_char(volatile uint32_t *fb, uint32_t x, uint32_t y, char c, uint32_t fg, uint32_t bg)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < 0x20 || c > 0x5f) c = ' ';
    const uint8_t *g = kN31Font5x7[(uint8_t)c - 0x20u];
    for (uint32_t row = 0; row < 7u && (y + row) < 420u; row++) {
        volatile uint32_t *dst = fb + (y + row) * 240u + x;
        for (uint32_t col = 0; col < 5u && (x + col) < 240u; col++)
            dst[col] = (g[col] & (1u << row)) ? fg : bg;
        if (x + 5u < 240u) dst[5] = bg;
    }
}

static void n31_draw_log_tail(volatile uint32_t *fb)
{
    static uint32_t sLastWpos = 0xffffffffu;
    if (!gN31LogBase) return;
    uint32_t wpos = *(volatile uint32_t *)(gN31LogBase + 4u);
    if (wpos == sLastWpos || wpos > N31_LOGBUF_MAX) return;
    sLastWpos = wpos;

    /* Rolling verbose boot console: up to 44 lines (38 chars/line) from NLOG tail,
     * y=6..401 (9 px/row), with long lines wrapped so nothing important is clipped. */
    volatile uint8_t *logd = (volatile uint8_t *)(gN31LogBase + 8u);
    uint32_t seg_start[46];
    uint32_t seg_len[46];
    uint32_t nlines = 0;
    uint32_t pos = wpos;
    while (pos > 0 && nlines < 43u) {
        if (logd[pos - 1u] == '\n' || logd[pos - 1u] == '\r') {
            pos--;
            continue;
        }
        uint32_t end = pos;
        while (pos > 0 && logd[pos - 1u] != '\n' && logd[pos - 1u] != '\r')
            pos--;
        uint32_t len = end - pos;
        if (len == 0u) continue;
        /* Emit wrapped 38-char chunks from end of this line backward */
        uint32_t nchunks = (len + 37u) / 38u;
        for (uint32_t c = nchunks; c > 0u && nlines < 43u; c--) {
            uint32_t off = (c - 1u) * 38u;
            uint32_t clen = len - off;
            if (clen > 38u) clen = 38u;
            seg_start[nlines] = pos + off;
            seg_len[nlines] = clen;
            nlines++;
        }
    }

    n31_fill_rect(fb, 0, 0, 240, 404, 0xff0b1220u);
    for (uint32_t i = 0; i < nlines; i++) {
        uint32_t idx = nlines - 1u - i;
        uint32_t p = seg_start[idx];
        uint32_t len = seg_len[idx];
        uint32_t y = 6u + i * 9u;
        /* Highlight error/warning lines in amber, driver lines in cyan, normal in light slate */
        uint32_t fg = 0xffcbd5e1u;
        if (len >= 5 && (logd[p] == 'N' && logd[p + 1] == '3' && logd[p + 2] == '1'))
            fg = 0xff7dd3fcu;
        else if (len >= 4 && ((logd[p] == 'p' && logd[p + 1] == 'r' && logd[p + 2] == 'o') ||
                              (logd[p] == '*' && logd[p + 1] == '*')))
            fg = 0xfffde047u;
        for (uint32_t col = 0; col < len && col < 38u; col++)
            n31_draw_char(fb, 6u + col * 6u, y, (char)logd[p + col], fg, 0xff0b1220u);
    }
}

/* Boot splash mode from boot-args:
 *   0 = Default non-verbose authentic iOS Apple boot logo
 *   1 = Verbose scrolling console + bottom progress bar (n31_verbose=1 or -v)
 *   2 = Cohesive Auto-Boot keep mode (n31_bootlogo=keep — preserve RetailOS nano boot logo) */
static int n31_boot_splash_mode(void)
{
    static int cached = -1;
    if (cached >= 0)
        return cached;
    char arg[16];
    int v = 0;
    if (PE_parse_boot_argn("n31_verbose", &v, sizeof(v)) && v != 0) {
        cached = 1;
        return cached;
    }
    if (PE_parse_boot_argn("-v", arg, sizeof(arg))) {
        cached = 1;
        return cached;
    }
    if (PE_parse_boot_argn("n31_bootlogo", arg, sizeof(arg)) &&
        arg[0] == 'k' && arg[1] == 'e' && arg[2] == 'e' && arg[3] == 'p') {
        cached = 2;
        return cached;
    }
    cached = 0;
    return cached;
}

static void n31_draw_apple_logo(volatile uint32_t *fb)
{
    int ios_ver = 6;
    (void)PE_parse_boot_argn("ios_ver", &ios_ver, sizeof(ios_ver));
    int light = 0;
    (void)PE_parse_boot_argn("n31_bootlogo_light", &light, sizeof(light));
    int flat = (ios_ver >= 7 && ios_ver != 435);

    uint32_t bg_r = (flat && light) ? 255u : 0u;
    uint32_t bg_g = bg_r;
    uint32_t bg_b = bg_r;
    uint32_t bg = 0xff000000u | (bg_r << 16) | (bg_g << 8) | bg_b;
    n31_fill_rect(fb, 0, 0, 240, 432, bg);

    uint32_t x0 = (240u - N31_LOGO_W) / 2u;
    uint32_t y0 = (432u - N31_LOGO_H) / 2u - 8u;
    if (!flat) {
        /* Authentic glossy skeuomorphic iOS 1-6 Apple boot logo from Apple IPSW */
        for (uint32_t y = 0; y < N31_LOGO_H; y++) {
            for (uint32_t x = 0; x < N31_LOGO_W; x++) {
                uint32_t v = n31_apple_logo_skeuo[y * N31_LOGO_W + x];
                if (!v) continue;
                fb[(y0 + y) * 240u + (x0 + x)] = 0xff000000u | (v << 16) | (v << 8) | v;
            }
        }
    } else {
        uint32_t fg_r = light ? 0u : 255u;
        for (uint32_t y = 0; y < N31_LOGO_H; y++) {
            for (uint32_t x = 0; x < N31_LOGO_W; x++) {
                uint32_t a = n31_apple_logo_flat[y * N31_LOGO_W + x];
                if (!a) continue;
                uint32_t ia = 255u - a;
                uint32_t c = (fg_r * a + bg_r * ia + 127u) / 255u;
                fb[(y0 + y) * 240u + (x0 + x)] = 0xff000000u | (c << 16) | (c << 8) | c;
            }
        }
    }
}

static void n31_draw_boot_splash_verbose(void)
{
    volatile uint32_t *fb = (volatile uint32_t *)gN31FbVirt;
    static uint32_t drawn_bg = 0;
    static uint32_t last_reads = 0xffffffffu;

    /* Draw clean streamlined verbose boot canvas once (no stripes, progress bar at bottom) */
    if (!drawn_bg || fb[406u * 240u + 2u] != 0xff111827u) {
        n31_fill_rect(fb, 0, 0, 240, 404, 0xff0b1220u);
        n31_fill_rect(fb, 0, 404, 240, 1, 0xff1e293bu);
        n31_fill_rect(fb, 0, 405, 240, 27, 0xff111827u);
        /* Bottom progress bar track (x=12..228, y=414..422) */
        n31_fill_rect(fb, 11, 413, 218, 10, 0xff334155u);
        n31_fill_rect(fb, 12, 414, 216, 8,  0xff1e293bu);
        drawn_bg = 1;
        last_reads = 0xffffffffu;
    }

    /* Update live rootfs read progress bar at bottom (0..15000 reads -> 0..216 px) */
    uint32_t r = gN31BootReads;
    if (r != last_reads) {
        uint32_t fill = (r * 216u) / 15000u;
        if (fill < 4u && r > 0u) fill = 4u;
        if (fill > 216u) fill = 216u;
        n31_fill_rect(fb, 12, 414, fill, 8, 0xff38bdf8u);
        last_reads = r;
    }

    /* Rolling 43-line verbose log (fast no-op when NLOG wpos unchanged) */
    n31_draw_log_tail(fb);

    __asm__ volatile("dsb sy" ::: "memory");
}

static void n31_draw_boot_splash(void)
{
    if (!gN31FbVirt || gN31GraphicsActive)
        return;
    int mode = n31_boot_splash_mode();
    if (mode == 2) {
        /* Cohesive Auto-Boot: keep RetailOS's exact device-color boot logo untouched */
        return;
    }
    if (mode == 0) {
        static uint32_t logo_drawn = 0;
        if (!logo_drawn) {
            n31_draw_apple_logo((volatile uint32_t *)gN31FbVirt);
            logo_drawn = 1;
            __asm__ volatile("dsb sy" ::: "memory");
        }
        return;
    }
    n31_draw_boot_splash_verbose();
}

static void n31_draw_boot_splash_with_log(void)
{
    if (!gN31FbVirt || gN31GraphicsActive)
        return;
    /* Always reveal panic console even when booted in non-verbose or keep-logo mode */
    n31_draw_boot_splash_verbose();
    n31_draw_log_tail((volatile uint32_t *)gN31FbVirt);
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Boot-arg gated verbose debug switch ("n31_debug=1") */
int n31_debug_enabled(void)
{
    static int cached = -1;
    if (cached < 0) {
        int v = 0;
        cached = (PE_parse_boot_argn("n31_debug", &v, sizeof(v)) && v != 0) ? 1 : 0;
    }
    return cached;
}

/* Display backend hooks for IOS7LeoDisplay (IOMobileFramebuffer + IOSurfaceRoot) */
int ios7leo_display_ready(void)
{
    return (gN31LcdBase && gN31DsiBridgeBase && gN31DsiHostBase && gN31FbVirt && PE_state.video.v_baseAddr) ? 1 : 0;
}

extern void n31_mbx_dcache_clean_all(void);

static uint8_t *gN31ScaleStageVirt = NULL;
static uint32_t gN31ScaleStagePhys = 0u;

void n31_display_set_scale_stage(void *virt, uint32_t phys)
{
    gN31ScaleStageVirt = (uint8_t *)virt;
    gN31ScaleStagePhys = phys;
}

/* Branchless SWAR 50/50 ARGB8888 average (all 4 channels in 3 ARM ops, zero multiplies!) */
static __attribute__((always_inline)) inline uint32_t n31_avg2(uint32_t a, uint32_t b)
{
    return (((a ^ b) & 0xfefefefeu) >> 1) + (a & b);
}

extern void n31_mbx_dcache_clean_all(void);
extern void n31_mbx_dcache_clean_inv_all(void);
extern volatile uint32_t gN31MbxRenderedScanout;
extern volatile uint32_t gN31ActiveFbFmt;

static int n31_frame_is_blank_black(const uint8_t *pixels, uint32_t bytes, uint32_t row, int is_565)
{
    if (!pixels || !row || bytes < row)
        return 1;
    uint32_t rows = bytes / row;
    if (rows > 432u) rows = 432u;
    uint32_t cols = is_565 ? (row / 2u) : (row / 4u);
    if (cols > 240u) cols = 240u;
    if (rows < 8u || cols < 8u)
        return 1;
    uint32_t step_y = rows / 8u;
    uint32_t step_x = cols / 8u;
    for (uint32_t y = step_y / 2u; y < rows; y += step_y) {
        const uint8_t *rp = pixels + y * row;
        for (uint32_t x = step_x / 2u; x < cols; x += step_x) {
            if (is_565) {
                uint16_t px = ((const uint16_t *)rp)[x];
                if (px != 0u) return 0;
            } else {
                uint32_t px = ((const uint32_t *)rp)[x];
                if ((px & 0x00ffffffu) != 0u) return 0;
            }
        }
    }
    return 1;
}

int ios7leo_display_present(const uint8_t *pixels, uint32_t bytes, uint32_t row,
                            uint32_t format, uint64_t *completed_sequence)
{
    uint32_t src_rows = row ? (bytes / row) : 0u;
    int is_565 = (row == 240u * 2u && format == 0x4c353635u && src_rows >= 432u);
    if (!ios7leo_display_ready() || !pixels || (!is_565 && row < 240u * 4u))
        return 0;
    /* Seamless Boot Logo Persistence: in non-verbose / Auto-Boot logo modes, hold
     * the boot Apple logo untouched across WindowServer/SpringBoard's initial blank
     * black swapchain clears until the first real non-black UI frame is rendered! */
    if (!gN31GraphicsActive && n31_boot_splash_mode() != 1) {
        if (gN31MbxRenderedScanout) {
            n31_mbx_dcache_clean_inv_all();
            gN31MbxRenderedScanout = 0;
        }
        if (n31_frame_is_blank_black(pixels, bytes, row, is_565)) {
            gN31PresentSeq++;
            if (completed_sequence)
                *completed_sequence = gN31PresentSeq;
            return 1;
        }
    }
    uint64_t t_copy0 = n31_read_usec_raw();
    int use_stage = (gN31ScaleStageVirt != NULL && gN31ScaleStagePhys != 0u);
    uint8_t *dst = use_stage ? gN31ScaleStageVirt : (uint8_t *)gN31FbVirt;
    uint32_t scan_phys = use_stage ? gN31ScaleStagePhys : (uint32_t)PE_state.video.v_baseAddr;

    if (is_565) {
        /* Non-contiguous native 240x432 RGB565 ('L565') scanout fallback:
         * invalidate L1 D-cache if MBX GPU DMA'd directly to DRAM before copying! */
        if (gN31MbxRenderedScanout) {
            n31_mbx_dcache_clean_inv_all();
            gN31MbxRenderedScanout = 0;
        }
        bcopy(pixels, dst, 240u * 432u * 2u);
    } else if (row == 240u * 4u && src_rows >= 432u && format != 0x52474241u) {
        /* Native 1:1 240x432 BGRA fast path: single burst copy, zero scaling overhead! */
        if (gN31MbxRenderedScanout) {
            n31_mbx_dcache_clean_inv_all();
            gN31MbxRenderedScanout = 0;
        }
        bcopy(pixels, dst, 240u * 432u * 4u);
    } else if (row == 320u * 4u && src_rows >= 576u) {
        /* Cache-friendly 1-row-at-a-time SWAR 4:3 downscale (320x576 -> 240x432):
         * keeps active streams to 2 read + 1 write <= Cortex-A5's 4-way L1 D-cache! */
        static const uint8_t off_tbl[3] = { 0, 1, 2 };
        uint32_t *dst32 = (uint32_t *)dst;
        for (uint32_t dy = 0, ty = 0, ry = 0; dy < 432u; dy++) {
            uint32_t sy = ty * 4u + off_tbl[ry];
            const uint32_t *s0 = (const uint32_t *)(pixels + sy * row);
            const uint32_t *s1 = (const uint32_t *)(pixels + (sy + 1u) * row);
            uint32_t *out = dst32 + dy * 240u;
            if (ry == 1u) {
                for (uint32_t sx = 0; sx < 320u; sx += 4u, out += 3u) {
                    __builtin_prefetch(s0 + sx + 16u, 0, 0);
                    __builtin_prefetch(s1 + sx + 16u, 0, 0);
                    uint32_t a0 = s0[sx], a1 = s0[sx + 1u], a2 = s0[sx + 2u], a3 = s0[sx + 3u];
                    uint32_t b0 = s1[sx], b1 = s1[sx + 1u], b2 = s1[sx + 2u], b3 = s1[sx + 3u];
                    out[0] = n31_avg2(a0, b0) | 0xff000000u;
                    out[1] = n31_avg2(n31_avg2(a1, a2), n31_avg2(b1, b2)) | 0xff000000u;
                    out[2] = n31_avg2(a3, b3) | 0xff000000u;
                }
            } else {
                /* ry == 0: favor s0 (75/25); ry == 2: favor s1 (25/75) */
                const uint32_t *dom = (ry == 0u) ? s0 : s1;
                const uint32_t *sub = (ry == 0u) ? s1 : s0;
                for (uint32_t sx = 0; sx < 320u; sx += 4u, out += 3u) {
                    __builtin_prefetch(dom + sx + 16u, 0, 0);
                    __builtin_prefetch(sub + sx + 16u, 0, 0);
                    uint32_t a0 = dom[sx], a1 = dom[sx + 1u], a2 = dom[sx + 2u], a3 = dom[sx + 3u];
                    uint32_t b0 = sub[sx], b1 = sub[sx + 1u], b2 = sub[sx + 2u], b3 = sub[sx + 3u];
                    uint32_t m0 = n31_avg2(a1, a2), m1 = n31_avg2(b1, b2);
                    out[0] = n31_avg2(a0, n31_avg2(a0, b0)) | 0xff000000u;
                    out[1] = n31_avg2(m0, n31_avg2(m0, m1)) | 0xff000000u;
                    out[2] = n31_avg2(a3, n31_avg2(a3, b3)) | 0xff000000u;
                }
            }
            if (++ry == 3u) { ry = 0; ++ty; }
        }
    } else {
        if (gN31MbxRenderedScanout) {
            n31_mbx_dcache_clean_inv_all();
            gN31MbxRenderedScanout = 0;
        }
        uint32_t max_rows = src_rows;
        if (max_rows > 432u) max_rows = 432u;
        for (uint32_t y = 0; y < max_rows; y++) {
            const uint8_t *srow = pixels + y * row;
            uint8_t *drow = dst + y * (240u * 4u);
            if (format == 0x52474241u) { /* RGBA -> BGRA */
                for (uint32_t x = 0; x < 240u; x++) {
                    drow[x * 4 + 0] = srow[x * 4 + 2];
                    drow[x * 4 + 1] = srow[x * 4 + 1];
                    drow[x * 4 + 2] = srow[x * 4 + 0];
                    drow[x * 4 + 3] = srow[x * 4 + 3];
                }
            } else {
                bcopy(srow, drow, 240u * 4u);
            }
        }
    }
    if (use_stage) {
        n31_mbx_dcache_clean_all();
        gN31ActiveFbVirt = (vm_offset_t)gN31ScaleStageVirt;
    } else {
        __asm__ volatile("dsb sy" ::: "memory");
        gN31ActiveFbVirt = gN31FbVirt;
    }
    gN31ActiveFbPhys = scan_phys;
    uint64_t t_dsi0 = n31_read_usec_raw();
    gN31ActiveFbFmt = is_565 ? 0x4c353635u : 0x42475241u;
    gN31GraphicsActive = 1;
    gN31DeadmanArmed = 0u; /* Real iOS UI has taken over the LCD; disarm bringup deadman */
    if (n31_display_is_on()) {
        n31_activity_kick();
        n31_lcd_present_fmt(scan_phys, is_565 ? 0x002104ffu : 0x002107ffu);
    }
    uint64_t t_end = n31_read_usec_raw();
    gN31PresentSeq++;
    static uint32_t gDispN = 0, gDispActiveN = 0;
    static uint64_t gDispCopyUs = 0, gDispDsiUs = 0, gDispLastT = 0, gDispActiveUs = 0;
    if (gDispLastT != 0) {
        uint64_t dt = t_copy0 - gDispLastT;
        if (dt > 0 && dt < 120000ULL) {
            gDispActiveUs += dt;
            ++gDispActiveN;
        }
    }
    gDispLastT = t_copy0;
    gDispCopyUs += (t_dsi0 - t_copy0);
    gDispDsiUs += (t_end - t_dsi0);
    if (++gDispN >= 120u) {
        uint32_t act_fps = (gDispActiveN > 0 && gDispActiveUs > 0)
                           ? (uint32_t)((gDispActiveN * 1000000ULL) / gDispActiveUs) : 0u;
        kprintf(KPRINTF_PREFIX "N31DISP #%llu avg_copy=%uus avg_dsi=%uus active_fps=%u (n=%u)\n",
                (unsigned long long)gN31PresentSeq,
                (uint32_t)(gDispCopyUs / gDispN), (uint32_t)(gDispDsiUs / gDispN), act_fps, gDispActiveN);
        gDispN = 0;
        gDispActiveN = 0;
        gDispCopyUs = 0;
        gDispDsiUs = 0;
        gDispActiveUs = 0;
    }
    if (gN31PresentSeq == 1 || (n31_debug_enabled() && (gN31PresentSeq <= 10 || (gN31PresentSeq % 60) == 0)))
        kprintf(KPRINTF_PREFIX "display_present #%llu (%ux%u->240x432 fmt=0x%08x copy=%uus dsi=%uus)\n",
                (unsigned long long)gN31PresentSeq, row / 4u, src_rows, format,
                (uint32_t)(t_dsi0 - t_copy0), (uint32_t)(t_end - t_dsi0));
    if (completed_sequence)
        *completed_sequence = gN31PresentSeq;
    return 1;
}

extern void n31_mbx_dcache_clean_all(void);
extern void n31_mbx_dcache_clean_inv_all(void);
volatile uint32_t gN31MbxRenderedScanout = 0;
volatile uint32_t gN31ActiveFbFmt = 0x42475241u;

int ios7leo_display_present_phys(uint32_t phys_addr, const uint8_t *kern_va, uint32_t bytes,
                                 uint32_t row, uint32_t format, uint64_t *completed_sequence)
{
    if (!ios7leo_display_ready())
        return 0;
    uint32_t src_rows = row ? (bytes / row) : 0u;
    int zc_bgra = (row == 240u * 4u && format != 0x52474241u);
    int zc_565  = (row == 240u * 2u && format == 0x4c353635u); /* 'L565' native 16-bpp RGB565! */
    if (phys_addr != 0u && (zc_bgra || zc_565) && src_rows >= 432u) {
        /* TRUE ZERO-COPY HARDWARE SCANOUT: LCD controller reads directly from phys_addr!
         * Skip L1 D-cache clean when MBX GPU just DMA'd directly to DRAM (saves ~45 us +
         * avoids pointless bus writebacks on every 60 FPS frame); clean only for CPU draws. */
        uint64_t t0 = n31_read_usec_raw();
        if (!gN31MbxRenderedScanout) {
            n31_mbx_dcache_clean_inv_all();
        }
        /* Seamless Boot Logo Persistence on zero-copy scanout too: skip initial
         * blank black swapchain frames so the Apple logo stays up until iOS paints! */
        if (!gN31GraphicsActive && n31_boot_splash_mode() != 1 && kern_va) {
            if (gN31MbxRenderedScanout)
                n31_mbx_dcache_clean_inv_all();
            if (n31_frame_is_blank_black(kern_va, bytes, row, zc_565)) {
                gN31MbxRenderedScanout = 0;
                gN31PresentSeq++;
                if (completed_sequence)
                    *completed_sequence = gN31PresentSeq;
                return 1;
            }
        }
        gN31MbxRenderedScanout = 0;
        uint64_t t_dsi0 = n31_read_usec_raw();
        gN31ActiveFbVirt = (vm_offset_t)kern_va;
        gN31ActiveFbPhys = phys_addr;
        gN31ActiveFbFmt = zc_565 ? 0x4c353635u : 0x42475241u;
        gN31GraphicsActive = 1;
        gN31DeadmanArmed = 0u;
        n31_lcd_present_fmt(phys_addr, zc_565 ? 0x002104ffu : 0x002107ffu);
        uint64_t t_end = n31_read_usec_raw();
        gN31PresentSeq++;
        static uint32_t gZcN = 0, gZcActiveN = 0;
        static uint32_t gZcF60 = 0, gZcF40 = 0, gZcF30 = 0, gZcFSlow = 0;
        static uint32_t gZcMinUs = 0xffffffffu, gZcMaxUs = 0;
        static uint64_t gZcCleanUs = 0, gZcDsiUs = 0, gZcLastT = 0, gZcActiveUs = 0;
        if (gZcLastT != 0) {
            uint64_t dt = t0 - gZcLastT;
            if (dt > 0 && dt < 120000ULL) {
                gZcActiveUs += dt;
                ++gZcActiveN;
                if ((uint32_t)dt < gZcMinUs) gZcMinUs = (uint32_t)dt;
                if ((uint32_t)dt > gZcMaxUs) gZcMaxUs = (uint32_t)dt;
                if (dt <= 20000ULL) ++gZcF60;
                else if (dt <= 28000ULL) ++gZcF40;
                else if (dt <= 40000ULL) ++gZcF30;
                else ++gZcFSlow;
            }
        }
        gZcLastT = t0;
        gZcCleanUs += (t_dsi0 - t0);
        gZcDsiUs += (t_end - t_dsi0);
        {
            extern volatile uint32_t gN31ProfDispFrames, gN31ProfDispCleanUs;
            gN31ProfDispFrames++;
            gN31ProfDispCleanUs += (uint32_t)(t_dsi0 - t0);
        }
        if (++gZcN >= 120u) {
            uint32_t act_fps = (gZcActiveN > 0 && gZcActiveUs > 0)
                               ? (uint32_t)((gZcActiveN * 1000000ULL) / gZcActiveUs) : 0u;
            kprintf(KPRINTF_PREFIX "N31DISP-ZC #%llu avg_clean=%uus avg_dsi=%uus active_fps=%u (n=%u 60=%u 40=%u 30=%u slow=%u dt=%u..%ums phys=0x%08x)\n",
                    (unsigned long long)gN31PresentSeq,
                    (uint32_t)(gZcCleanUs / gZcN), (uint32_t)(gZcDsiUs / gZcN), act_fps, gZcActiveN,
                    gZcF60, gZcF40, gZcF30, gZcFSlow,
                    gZcActiveN ? (gZcMinUs / 1000u) : 0u, gZcMaxUs / 1000u, phys_addr);
            gZcN = 0;
            gZcActiveN = 0;
            gZcF60 = gZcF40 = gZcF30 = gZcFSlow = 0;
            gZcMinUs = 0xffffffffu; gZcMaxUs = 0;
            gZcCleanUs = 0;
            gZcDsiUs = 0;
            gZcActiveUs = 0;
        }
        if (gN31PresentSeq == 1)
            kprintf(KPRINTF_PREFIX "display_present ZERO-COPY #1 (240x432 phys=0x%08x clean=%uus dsi=%uus)\n",
                    phys_addr, (uint32_t)(t_dsi0 - t0), (uint32_t)(t_end - t_dsi0));
        if (completed_sequence)
            *completed_sequence = gN31PresentSeq;
        return 1;
    }
    gN31ActiveFbVirt = 0;
    gN31ActiveFbPhys = 0;
    return ios7leo_display_present(kern_va, bytes, row, format, completed_sequence);
}

void ios7leo_display_retire_fb_va(const uint8_t *kern_va)
{
    if (kern_va && gN31ActiveFbVirt == (vm_offset_t)kern_va) {
        gN31ActiveFbVirt = 0;
        gN31ActiveFbPhys = 0;
    }
}

int ios7leo_display_completed(uint64_t sequence)
{
    return (sequence > 0 && sequence <= gN31PresentSeq) ? 1 : 0;
}

extern void n31_pmu_set_backlight(int on);
extern void n31_pmu_set_accel_power(int on);

static volatile int      gN31DisplayPowerOn   = 1;
static volatile int      gN31CpuBoostCapable  = 0;
static volatile uint32_t gN31ClkSysBase       = 0;
static volatile uint32_t gN31CurCpuHigh       = 1;
static volatile uint32_t gN31LastActivityTick = 0;

int n31_display_is_on(void)
{
    return gN31DisplayPowerOn ? 1 : 0;
}

static int n31_clk_wr(uint32_t off, uint32_t val);

/* Zero-PLL-relock, zero-voltage-change dynamic CPU divider scaling:
 *   high=1 -> 684 MHz (main PLL / 1, boosted active state)
 *   high=0 -> 342 MHz (main PLL / 2, stock RetailOS active divider)
 * Strictly IRQ-safe (called from both Timer B IRQ and thread context).
 * Buses stay locked at 171/171/85.5 MHz and CLKCON+0x1c[15:0] (DRAM clock) is NEVER touched! */
void n31_cpu_set_boost(int high)
{
    uint32_t want = high ? 1u : 0u;
    if (!gN31CpuBoostCapable || !gN31ClkBase || gN31CurCpuHigh == want)
        return;
    boolean_t istate = ml_set_interrupts_enabled(FALSE);
    if (gN31CurCpuHigh != want) {
        uint32_t target = want ? (gN31ClkSysBase & ~15u) : ((gN31ClkSysBase & ~15u) | 1u);
        if (n31_clk_wr(0x00u, target)) {
            __asm__ volatile("dsb sy\nisb sy" ::: "memory");
            gN31CurCpuHigh = want;
            gN31CpuMhz = want ? 684u : 342u;
        }
    }
    ml_set_interrupts_enabled(istate);
}

/* Instant (<2 us) boost back to 684 MHz on any user input or display activity */
void n31_activity_kick(void)
{
    gN31LastActivityTick = gN31TickCount;
    if (gN31DisplayPowerOn && !gN31CurCpuHigh)
        n31_cpu_set_boost(1);
}

void n31_display_set_power(int on)
{
    int want = on ? 1 : 0;
    if (gN31DisplayPowerOn == want)
        return;
    gN31DisplayPowerOn = want;
    if (!want) {
        /* Turn LCD backlight OFF via PMU reg 0x26 bit 0,
         * power down LIS3DH/BMA250 accelerometer, step CPU to 342 MHz, and blank
         * framebuffer to black so wake never flashes stale pixels. */
        gN31ActiveFbVirt = 0;
        gN31ActiveFbPhys = 0;
        gN31ActiveFbFmt = 0x42475241u;
        n31_pmu_set_backlight(0);
        n31_pmu_set_accel_power(0);
        if (gN31FbVirt) {
            volatile uint32_t *fb = (volatile uint32_t *)gN31FbVirt;
            for (uint32_t i = 0; i < 240u * 432u; i++)
                fb[i] = 0xff000000u;
            __asm__ volatile("dsb sy" ::: "memory");
            n31_lcd_present((uint32_t)PE_state.video.v_baseAddr);
        }
        n31_cpu_set_boost(0);
    } else {
        n31_cpu_set_boost(1);
        gN31LastActivityTick = gN31TickCount;
        n31_pmu_set_accel_power(1);
        n31_pmu_set_backlight(1);
    }
    kprintf(KPRINTF_PREFIX "display_power %s (cpu=%uMHz)\n", want ? "ON" : "OFF", gN31CpuMhz);
}

static int n31_clk_wr(uint32_t off, uint32_t val)
{
    REG32(gN31ClkBase + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
    uint64_t t0 = n31_read_usec_raw();
    while (REG32(gN31ClkBase + off) != val) {
        if (n31_read_usec_raw() - t0 >= 200ULL)
            return 0;
    }
    return 1;
}

static int n31_clk_set_plla(uint32_t pms)
{
    if (!n31_clk_wr(0x44u, REG32(gN31ClkBase + 0x44u) & ~0x10000u) ||
        !n31_clk_wr(0x44u, REG32(gN31ClkBase + 0x44u) & ~1u) ||
        !n31_clk_wr(0x20u, pms) ||
        !n31_clk_wr(0x30u, 0x1c20u) ||
        !n31_clk_wr(0x44u, REG32(gN31ClkBase + 0x44u) | 0x10001u))
        return 0;
    uint64_t t0 = n31_read_usec_raw();
    while (n31_read_usec_raw() - t0 < 400ULL)
        __asm__ volatile("nop");
    t0 = n31_read_usec_raw();
    while ((REG32(gN31ClkBase + 0x40u) & 1u) == 0u) {
        if (n31_read_usec_raw() - t0 >= 2000ULL)
            return 0;
    }
    return 1;
}

/* Configure S5L8740 CPU clock (default stock 342 MHz; opt-in n31_cpu_mhz=532|684). */
static void n31_boost_cpu_clock(void)
{
    if (!gN31ClkBase || !gN31TimerBase)
        return;

    uint32_t actlr = 0, cpacr = 0, mvfr0 = 0, mvfr1 = 0;
    __asm__ volatile("mrc p15, 0, %0, c1, c0, 1" : "=r"(actlr));
    __asm__ volatile("mrc p15, 0, %0, c1, c0, 2" : "=r"(cpacr));
    if ((cpacr & 0x00f00000u) == 0x00f00000u) {
        __asm__ volatile("mrc p10, 7, %0, c7, c0, 0" : "=r"(mvfr0));
        __asm__ volatile("mrc p10, 7, %0, c6, c0, 0" : "=r"(mvfr1));
    }
    kprintf(KPRINTF_PREFIX "Cortex-A5 ACTLR=0x%08x CPACR=0x%08x MVFR0=0x%08x MVFR1=0x%08x\n",
            actlr, cpacr, mvfr0, mvfr1);

    uint32_t target_mhz = 342u;
    (void)PE_parse_boot_argn("n31_cpu_mhz", &target_mhz, sizeof(target_mhz));
    if (target_mhz != 342u && target_mhz != 532u && target_mhz != 684u)
        target_mhz = 342u;
    if (target_mhz == 342u) {
        gN31CpuMhz = 342u;
        kprintf(KPRINTF_PREFIX "CPU clock at stock 342 MHz (pass n31_cpu_mhz=532|684 to overclock)\n");
        return;
    }

    uint32_t sys = REG32(gN31ClkBase + 0x00u);
    uint32_t div = REG32(gN31ClkBase + 0x04u);
    uint32_t pll = REG32(gN31ClkBase + 0x20u);
    uint32_t en  = REG32(gN31ClkBase + 0x44u);
    uint32_t lck = REG32(gN31ClkBase + 0x40u);
    if ((sys & 0x300fu) != 0x1001u || div != 0x00404240u || pll != 0x03000558u ||
        (en & 0x30003u) != 0x30003u || (lck & 3u) != 3u)
        return;
    for (uint32_t o = 0x08u; o <= 0x1cu; o += 4u) {
        uint32_t v = REG32(gN31ClkBase + o);
        if ((((v >> 28) & 3u) == 1u && o != 0x1cu) || (((v >> 12) & 3u) == 1u))
            return;
    }

    uint32_t old1c = REG32(gN31ClkBase + 0x1cu);
    int ok = 0, pll_changed = 0;

    if (target_mhz == 684u) {
        /* Opt-in 684 MHz (PLL-A/1, zero PLL re-lock); step bus dividers first. */
        if (n31_clk_wr(0x04u, 0x00424642u)) {
            if (n31_clk_wr(0x00u, sys & ~15u))
                ok = 1;
        }
    } else {
        /* Opt-in 532 MHz: verify PLL-B is not blocked on audio/disp, park CLKCON+0x1c
         * off PLL-A onto PLL-B/3, retune PLL-A to 532 MHz, and switch CPU to PLL-A/1. */
        uint32_t c64 = REG32(gN31ClkBase + 0x64u);
        if ((c64 & 0xffu) == 0x20u || ((c64 >> 8) & 0xffu) == 0x20u)
            return;
        if (((old1c >> 28) & 3u) == 1u) {
            if (!n31_clk_wr(0x1cu, (old1c & ~0x3fff0000u) | 0x20020000u))
                return;
        }
        if (n31_clk_wr(0x04u, 0x00424642u)) {              /* buses /4 /4 /8 (133/133/66.5 MHz) */
            if (n31_clk_wr(0x00u, sys ^ 0x3000u)) {        /* parent PLL-A/2 -> PLL-B/2 */
                pll_changed = 1;
                if (n31_clk_set_plla(0x03000428u)) {       /* PLL-A = 532 MHz (P=6 M=133 S=0) */
                    if (n31_clk_wr(0x00u, sys) && n31_clk_wr(0x00u, sys & ~15u))
                        ok = 1;
                }
            }
        }
    }

    if (ok) {
        gN31CpuMhz = target_mhz;
        int dvfs = 0;
        (void)PE_parse_boot_argn("n31_dvfs", &dvfs, sizeof(dvfs));
        gN31ClkSysBase = sys;
        gN31CurCpuHigh = 1u;
        gN31CpuBoostCapable = dvfs ? 1 : 0;
        /* Set CLKCON+0x1c[31:16] NAND divider (PLL-A/5 = 106.4 MHz @ 532 MHz,
         * PLL-A/6 = 114 MHz @ 684 MHz) while preserving DRAM divider [15:0]. */
        uint32_t nand_clk = (target_mhz == 684u) ? 0x10050000u : 0x10040000u;
        uint32_t cur1c = REG32(gN31ClkBase + 0x1cu);
        (void)n31_clk_wr(0x1cu, (cur1c & ~0x3fff0000u) | nand_clk);
        kprintf(KPRINTF_PREFIX "CPU clock raised 342 -> %u MHz (pll=0x%08x div=0x%08x clk1c=0x%08x)\n",
                gN31CpuMhz, REG32(gN31ClkBase + 0x20u),
                REG32(gN31ClkBase + 0x04u), REG32(gN31ClkBase + 0x1cu));
        return;
    }
    /* Roll back to stock 342 MHz */
    if (pll_changed) {
        if ((REG32(gN31ClkBase + 0x00u) & 0x3000u) != 0x2000u) {
            (void)n31_clk_wr(0x00u, sys);
            (void)n31_clk_wr(0x00u, sys ^ 0x3000u);
        }
        (void)n31_clk_set_plla(0x03000558u);
    }
    (void)n31_clk_wr(0x00u, sys);
    (void)n31_clk_wr(0x04u, 0x00404240u);
    (void)n31_clk_wr(0x1cu, old1c);
    kprintf(KPRINTF_PREFIX "CPU clock boost rolled back to stock 342 MHz\n");
}

void S5L8740_uart_init(void)
{
    gN31UartBase      = ml_io_map(N31_UART3_PHYS, PAGE_SIZE);
    gN31LogBase       = ml_io_map(N31_LOGBUF_PHYS, N31_LOGBUF_SIZE);
    gN31Vic0Base      = ml_io_map(N31_VIC0_PHYS, PAGE_SIZE);
    gN31Vic1Base      = ml_io_map(N31_VIC1_PHYS, PAGE_SIZE);
    gN31IrqEdgeBase   = ml_io_map(N31_IRQ_EDGE_PHYS, PAGE_SIZE);
    gN31TimerBase     = ml_io_map(N31_TIMER_PHYS, N31_TIMER_SIZE);
    gN31WdtBase       = ml_io_map(N31_WDT_PHYS, PAGE_SIZE);
    gN31ClkBase       = ml_io_map(N31_CLKCON_PHYS, PAGE_SIZE);
    gN31LcdBase       = ml_io_map(N31_LCD_PHYS, 0x2000u);
    gN31DsiBridgeBase = ml_io_map(N31_DSI_BRIDGE_PHYS, PAGE_SIZE);
    gN31DsiHostBase   = ml_io_map(N31_DSI_HOST_PHYS, PAGE_SIZE);
    if (PE_state.video.v_baseAddr)
        /* Map only the 416 KiB LCD FB window (0x0be00000..0x0be67fff) uncached so
         * 0x0be68000..0x0befffff has zero uncached aliases when reclaimed by n31_zpager. */
        gN31FbVirt = ml_io_map((vm_offset_t)PE_state.video.v_baseAddr, 0x068000u);
    {
        extern void n31_usb_blk_premap(void);
        n31_usb_blk_premap();
    }

    /* Flush any chars buffered during the arm_vm_init -> ml_io_map gap */
    if (gN31EarlyLen > 0) {
        for (uint32_t i = 0; i < gN31EarlyLen; i++) {
            char c = gN31EarlyRing[i];
            if (c == '\n')
                n31_uart_tx_raw(gN31UartBase, '\r');
            n31_uart_tx_raw(gN31UartBase, c);
            n31_logbuf_append(gN31LogBase, c);
        }
        gN31EarlyLen = 0;
    }

    kprintf(KPRINTF_PREFIX "MMIO mapped: uart=0x%08x vic0=0x%08x tmr=0x%08x log=0x%08x\n",
            (unsigned)gN31UartBase, (unsigned)gN31Vic0Base,
            (unsigned)gN31TimerBase, (unsigned)gN31LogBase);
    n31_boost_cpu_clock();
}

void S5L8740_interrupt_init(void)
{
    assert(gN31Vic0Base && gN31Vic1Base && gN31IrqEdgeBase);

    REG32(gN31IrqEdgeBase + 0x00u) = 0u;
    REG32(gN31IrqEdgeBase + 0x04u) = 0u;
    REG32(gN31IrqEdgeBase + 0x08u) = 0xffffffffu;
    REG32(gN31IrqEdgeBase + 0x0cu) = 0xffffffffu;

    REG32(gN31Vic0Base + VIC_INTENCLEAR) = 0xffffffffu;
    REG32(gN31Vic1Base + VIC_INTENCLEAR) = 0xffffffffu;
    REG32(gN31Vic0Base + VIC_INTSELECT)  = 0u;
    REG32(gN31Vic1Base + VIC_INTSELECT)  = 0u;
    REG32(gN31Vic0Base + VIC_SWPRIORITYMASK) = 0xffffu;
    REG32(gN31Vic1Base + VIC_SWPRIORITYMASK) = 0xffffu;

    for (uint32_t i = 0; i < 32u; i++) {
        REG32(gN31Vic0Base + VIC_VECTADDRS + i * 4u) = i;
        REG32(gN31Vic1Base + VIC_VECTADDRS + i * 4u) = 32u + i;
    }
    kprintf(KPRINTF_PREFIX "VIC0/VIC1 initialized\n");
}

void S5L8740_timebase_init(void)
{
    assert(gN31TimerBase && gN31Vic0Base);

    uint64_t hz = 1000000ULL; /* 1 MHz hardware 64-bit counter */
    gPEClockFrequencyInfo.timebase_frequency_hz = hz;
    gPEClockFrequencyInfo.dec_clock_rate_hz = hz;
    gPEClockFrequencyInfo.bus_frequency_hz = 133000000ULL;
    gPEClockFrequencyInfo.bus_clock_rate_hz = 133000000ULL;
    gPEClockFrequencyInfo.cpu_frequency_hz = (uint64_t)gN31CpuMhz * 1000000ULL;
    gPEClockFrequencyInfo.cpu_clock_rate_hz = (uint64_t)gN31CpuMhz * 1000000ULL;
    gN31TimebaseOffset = n31_read_usec_raw();
    rtc_configure(hz);

    /* Stop channels A..D and clear pending bits */
    for (uint32_t ch = 0; ch < 4u; ch++) {
        REG32(gN31TimerBase + ch * 0x20u + TMR_CMD) = 0u;
        REG32(gN31TimerBase + ch * 0x20u + TMR_CON) = 0x70000u;
    }

    /* Enable ONLY VIC0 IRQ 8 (timer channel B) */
    REG32(gN31Vic0Base + VIC_INTENABLE) = (1u << N31_IRQ_TIMER);

    clock_initialized = TRUE;
    S5L8740_timer_enabled(TRUE);
    ml_set_interrupts_enabled(TRUE);

    kprintf(KPRINTF_PREFIX "waiting for S5L8740 Timer B IRQ 8...\n");
    uint64_t t0 = S5L8740_get_timebase();
    while (!clock_had_irq) {
        barrier();
        if (S5L8740_get_timebase() - t0 > 500000ULL) {
            kprintf(KPRINTF_PREFIX "WARNING: timer IRQ timeout (vic0_raw=0x%08x tmr_con=0x%08x tmr_cnt=0x%08x)\n",
                    REG32(gN31Vic0Base + VIC_RAWINTR),
                    REG32(gN31TimerBase + TMR_B_BASE + TMR_CON),
                    REG32(gN31TimerBase + TMR_B_BASE + TMR_CNT));
            break;
        }
    }
    if (clock_had_irq) {
        kprintf(KPRINTF_PREFIX "Timer B IRQ 8 online! (ticks=%u)\n", gN31TickCount);
        /* Arm bringup auto-reboot deadman EARLY on real S5L8740 silicon (lcd_ctl != 0;
         * NanoEmu starts with lcd_ctl == 0) so even an early boot hang/panic before USB
         * automatically reboots back to RetailOS in 45s. */
        if (gN31LcdBase && REG32(gN31LcdBase + 0x00u) != 0u) {
            gN31LastUsbTick = gN31TickCount;
            gN31DeadmanArmed = 1u;
        }
    }
}

/* Zero-overhead 10s sampling profiler counters (sampled in 1 kHz timer IRQ) */
volatile uint32_t gN31ProfFaults = 0;
volatile uint32_t gN31ProfBlkRd = 0;
volatile uint32_t gN31ProfBlkWr = 0;
volatile uint32_t gN31ProfBlkKb = 0;
volatile uint32_t gN31ProfBlkUs = 0;
volatile uint32_t gN31ProfMbxKicks = 0;
volatile uint32_t gN31ProfMbxUs = 0;
volatile uint32_t gN31ProfDispFrames = 0;
volatile uint32_t gN31ProfDispCleanUs = 0;
volatile uint32_t gN31ProfExecs = 0;
char gN31ProfLastExec[24] = "-";

struct n31_prof_slot {
    int pid;
    uint32_t ticks;
    char name[12];
};
static struct n31_prof_slot gN31ProfProcs[16];
static uint32_t gN31ProfIdleTicks = 0;
static uint32_t gN31ProfUsrTicks  = 0;
static uint32_t gN31ProfKrnTicks  = 0;

static void n31_prof_record_tick(const arm_saved_state_t *st)
{
    extern void *get_bsdtask_info(task_t);
    extern int proc_pid(void *);
    extern char *proc_name_address(void *);
    extern void machine_idle(void);

    uint32_t pc = st ? (uint32_t)st->pc : 0u;
    int is_user = st && ((st->cpsr & 0x1fu) == 0x10u);
    void *bp = current_task() ? get_bsdtask_info(current_task()) : NULL;
    int pid = bp ? proc_pid(bp) : 0;

    if (!is_user && pid == 0 &&
        pc >= (uint32_t)(uintptr_t)&machine_idle &&
        pc <  (uint32_t)(uintptr_t)&machine_idle + 64u) {
        gN31ProfIdleTicks++;
        return;
    }
    if (is_user) gN31ProfUsrTicks++;
    else         gN31ProfKrnTicks++;

    for (unsigned i = 0; i < 16u; i++) {
        if (gN31ProfProcs[i].ticks > 0 && gN31ProfProcs[i].pid == pid) {
            gN31ProfProcs[i].ticks++;
            return;
        }
    }
    for (unsigned i = 0; i < 16u; i++) {
        if (gN31ProfProcs[i].ticks == 0) {
            gN31ProfProcs[i].pid = pid;
            gN31ProfProcs[i].ticks = 1;
            const char *src = bp ? proc_name_address(bp) : "kern";
            unsigned k = 0;
            if (src) {
                for (; k < 11u && src[k]; k++) gN31ProfProcs[i].name[k] = src[k];
            }
            gN31ProfProcs[i].name[k] = '\0';
            return;
        }
    }
}

static volatile int gN31PoweroffMode = 0;

void S5L8740_handle_interrupt(void *context)
{
    uint32_t s0 = REG32(gN31Vic0Base + VIC_IRQSTATUS);
    uint32_t s1 = REG32(gN31Vic1Base + VIC_IRQSTATUS);

    if (gN31PoweroffMode) {
        if (s0 & (1u << N31_IRQ_TIMER))
            REG32(gN31TimerBase + TMR_B_BASE + TMR_CON) |= 0x70000u;
        return;
    }

    if (s0 & (1u << N31_IRQ_TIMER)) {
        /* Ack Timer Channel B */
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CON) |= 0x70000u;

        gN31TickCount++;
        clock_had_irq = TRUE;
        if (context) {
            arm_saved_state_t *st = (arm_saved_state_t *)context;
            gN31LastIrqPc = (uint32_t)st->pc;
            gN31LastIrqLr = (uint32_t)st->lr;
            n31_prof_record_tick(st);
        }

        if ((gN31TickCount % (gN31TickHz * (n31_debug_enabled() ? 2u : 10u))) == 0u) {
            extern unsigned int vm_page_free_count, vm_page_active_count,
                                vm_page_inactive_count, vm_page_wire_count,
                                vm_page_throttled_count;
            extern void *get_bsdtask_info(task_t);
            extern int proc_pid(void *);
            extern char *proc_name_address(void *);
            extern void n31_zpager_get_stats(void *out);
            struct {
                uint32_t enabled, stored, zero, comp, slabs, ext_slabs, cbytes, po, pi, incomp, objs;
            } zst;
            n31_zpager_get_stats(&zst);
            arm_saved_state_t *st = (arm_saved_state_t *)context;
            void *bp = current_task() ? get_bsdtask_info(current_task()) : NULL;
            kprintf("[N31-HB t=%us] free=%u act=%u inact=%u wire=%u thr=%u z=%u/%u(%ue,0=%u,po=%u,pi=%u) proc=%s(%d) pc=0x%08x\n",
                    gN31TickCount / gN31TickHz,
                    vm_page_free_count, vm_page_active_count,
                    vm_page_inactive_count, vm_page_wire_count,
                    vm_page_throttled_count,
                    zst.stored, zst.slabs, zst.ext_slabs, zst.zero, zst.po, zst.pi,
                    bp ? proc_name_address(bp) : "kern", bp ? proc_pid(bp) : 0,
                    st ? (unsigned)st->pc : 0u);
            uint32_t tot = gN31ProfIdleTicks + gN31ProfUsrTicks + gN31ProfKrnTicks;
            if (tot == 0u) tot = 1u;
            /* Pick top 3 busiest procs in this window */
            int top_idx[3] = { -1, -1, -1 };
            for (int r = 0; r < 3; r++) {
                uint32_t best = 0;
                int bi = -1;
                for (unsigned i = 0; i < 16u; i++) {
                    if (gN31ProfProcs[i].ticks <= best) continue;
                    int used = 0;
                    for (int prev = 0; prev < r; prev++)
                        if (top_idx[prev] == (int)i) used = 1;
                    if (!used) { best = gN31ProfProcs[i].ticks; bi = (int)i; }
                }
                top_idx[r] = bi;
            }
            kprintf("[N31-PROF] cpu=%uMHz idle:%u%% usr:%u%% krn:%u%% | flt=%u ex=%u(%s) blk_r=%u(%uK,%ums) blk_w=%u mbx=%u(%ums) disp=%u(%ums) | top=%s:%u%% %s:%u%% %s:%u%%\n",
                    gN31CpuMhz,
                    (gN31ProfIdleTicks * 100u) / tot,
                    (gN31ProfUsrTicks  * 100u) / tot,
                    (gN31ProfKrnTicks  * 100u) / tot,
                    gN31ProfFaults, gN31ProfExecs, gN31ProfLastExec,
                    gN31ProfBlkRd, gN31ProfBlkKb, gN31ProfBlkUs / 1000u,
                    gN31ProfBlkWr, gN31ProfMbxKicks, gN31ProfMbxUs / 1000u,
                    gN31ProfDispFrames, gN31ProfDispCleanUs / 1000u,
                    top_idx[0] >= 0 ? gN31ProfProcs[top_idx[0]].name : "-",
                    top_idx[0] >= 0 ? (gN31ProfProcs[top_idx[0]].ticks * 100u) / tot : 0u,
                    top_idx[1] >= 0 ? gN31ProfProcs[top_idx[1]].name : "-",
                    top_idx[1] >= 0 ? (gN31ProfProcs[top_idx[1]].ticks * 100u) / tot : 0u,
                    top_idx[2] >= 0 ? gN31ProfProcs[top_idx[2]].name : "-",
                    top_idx[2] >= 0 ? (gN31ProfProcs[top_idx[2]].ticks * 100u) / tot : 0u);
            gN31ProfIdleTicks = gN31ProfUsrTicks = gN31ProfKrnTicks = 0;
            gN31ProfFaults = gN31ProfExecs = gN31ProfBlkRd = gN31ProfBlkWr = gN31ProfBlkKb = gN31ProfBlkUs = 0;
            gN31ProfMbxKicks = gN31ProfMbxUs = gN31ProfDispFrames = gN31ProfDispCleanUs = 0;
            gN31ProfLastExec[0] = '-'; gN31ProfLastExec[1] = '\0';
            for (unsigned i = 0; i < 16u; i++) gN31ProfProcs[i].ticks = 0;
        }

        /* In NanoEmu, drain any queued host->guest test control bytes from UART3 RX */
        if (gN31UartBase && !n31_is_real_hw() && (gN31TickCount % 5u) == 0u) {
            for (unsigned n = 0; n < 128u && (REG32(gN31UartBase + UART_UTRSTAT) & 1u); n++) {
                n31_ctl_push_byte((uint8_t)(REG32(gN31UartBase + UART_URXH) & 0xffu));
            }
        }

        /* Ack PL192 VIC0 BEFORE calling rtclock_intr() so real silicon never
         * locks out IRQ 8 if rtclock_intr() re-enables IRQs or switches context. */
        (void)REG32(gN31Vic0Base + VIC_ADDRESS);
        REG32(gN31Vic0Base + VIC_ADDRESS) = 0u;

        rtclock_intr((arm_saved_state_t *)context);

        /* Adaptive DVFS (every 200 ms): boost to 684 MHz on CPU load burst,
         * step down to 342 MHz when screen is idle >2s and CPU >75% idle! */
        if (gN31CpuBoostCapable && gN31GraphicsActive && gN31DisplayPowerOn) {
            static uint32_t s_dvfs_idle = 0, s_dvfs_busy = 0, s_idle_streak = 0;
            uint32_t cur_tot = gN31ProfIdleTicks + gN31ProfUsrTicks + gN31ProfKrnTicks;
            (void)cur_tot;
            if ((gN31TickCount % (gN31TickHz / 5u)) == 0u) {
                uint32_t di = gN31ProfIdleTicks - s_dvfs_idle;
                uint32_t db = (gN31ProfUsrTicks + gN31ProfKrnTicks) - s_dvfs_busy;
                s_dvfs_idle = gN31ProfIdleTicks;
                s_dvfs_busy = gN31ProfUsrTicks + gN31ProfKrnTicks;
                /* Guard against 10s counter reset wrap */
                if (di < gN31TickHz && db < gN31TickHz) {
                    if (db * 2u >= di + db && (di + db) > 0u) {
                        s_idle_streak = 0u;
                        if (!gN31CurCpuHigh)
                            n31_cpu_set_boost(1);
                    } else if (di >= db * 3u &&
                               (gN31TickCount - gN31LastActivityTick) >= gN31TickHz * 2u) {
                        if (++s_idle_streak >= 8u && gN31CurCpuHigh)
                            n31_cpu_set_boost(0);
                    } else {
                        s_idle_streak = 0u;
                    }
                }
            }
        }

        /* Release MIPI-DSI bridge after 18 ms frame scanout completes (using 1 MHz timer) */
        if (gN31DsiActive && gN31DsiBridgeBase &&
            (n31_read_usec_raw() - gN31DsiPushStart) >= 18000ULL) {
            REG32(gN31DsiBridgeBase + 0x80u) = 0u;
            __asm__ volatile("dsb sy" ::: "memory");
            gN31DsiActive = 0;
        }

        /* Bringup deadman auto-reboot: ONLY on real silicon while armed AND
         * mainline USB has been silent for >25s early boot (or >90s during early
         * userland, or >600s once >=5000 reads so cc_fips_test / SpringBoard init
         * never gets killed prematurely). */
        uint32_t deadman_secs = (gN31BootReads >= 5000u) ? 600u :
                                ((gN31BootReads >= 1000u) ? 90u : 25u);
        uint32_t deadman_ticks = deadman_secs * gN31TickHz;
        if (gN31DeadmanArmed && gN31WdtBase &&
            (gN31TickCount - gN31LastUsbTick) > deadman_ticks) {
            gN31DeadmanArmed = 0u;
            kprintf("[N31-DEADMAN] %us USB stall (ticks=%u last=%u pc=0x%08x lr=0x%08x); dumping log & rebooting\n",
                    deadman_secs, gN31TickCount, gN31LastUsbTick, gN31LastIrqPc, gN31LastIrqLr);
            n31_panic_halt();
        }

        /* Periodically flush verbose boot console (~2 Hz) until iOS graphics takes over */
        if (!gN31GraphicsActive && !gN31DsiActive && n31_boot_splash_mode() == 1 &&
            (gN31TickCount % (gN31TickHz / 2u)) == 0u && PE_state.video.v_baseAddr) {
            n31_draw_boot_splash();
            n31_lcd_present((uint32_t)PE_state.video.v_baseAddr);
        }

        /* Never delay simultaneous VIC1 bit 21 (PowerVR MBX ISP completion IRQ 53)! */
        if (s1 & (1u << 21)) {
            extern void n31_mbx_irq_wakeup(void);
            REG32(gN31Vic1Base + VIC_INTENCLEAR) = (1u << 21);
            __asm__ volatile("dsb sy" ::: "memory");
            (void)REG32(gN31Vic1Base + VIC_ADDRESS);
            REG32(gN31Vic1Base + VIC_ADDRESS) = 0u;
            n31_mbx_irq_wakeup();
        }
        return;
    }

    if (s0) {
        uint32_t irq = (uint32_t)__builtin_ctz(s0);
        irq_iokit_dispatch(irq);
        (void)REG32(gN31Vic0Base + VIC_ADDRESS);
        REG32(gN31Vic0Base + VIC_ADDRESS) = 0u;
    }
    if (s1 & (1u << 21)) {
        /* VIC1 bit 21 = IRQ 53 (PowerVR MBX Lite completion interrupt).
         * Mask VIC1 bit 21 BEFORE acking VIC1, then wake sleeping thread! */
        extern void n31_mbx_irq_wakeup(void);
        REG32(gN31Vic1Base + VIC_INTENCLEAR) = (1u << 21);
        __asm__ volatile("dsb sy" ::: "memory");
        (void)REG32(gN31Vic1Base + VIC_ADDRESS);
        REG32(gN31Vic1Base + VIC_ADDRESS) = 0u;
        n31_mbx_irq_wakeup();
        s1 &= ~(1u << 21);
    }
    if (s1) {
        uint32_t irq = 32u + (uint32_t)__builtin_ctz(s1);
        irq_iokit_dispatch(irq);
        (void)REG32(gN31Vic1Base + VIC_ADDRESS);
        REG32(gN31Vic1Base + VIC_ADDRESS) = 0u;
    }
}

void n31_vic1_enable_irq(uint32_t bit)
{
    if (gN31Vic1Base && bit < 32u) {
        REG32(gN31Vic1Base + VIC_INTENABLE) = (1u << bit);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

void n31_vic1_disable_irq(uint32_t bit)
{
    if (gN31Vic1Base && bit < 32u) {
        REG32(gN31Vic1Base + VIC_INTENCLEAR) = (1u << bit);
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

void S5L8740_framebuffer_init(void)
{
    if (PE_state.video.v_baseAddr) {
        PE_state.video.v_depth = 32;
        /* Hand video_console a tiny 1 KiB dummy scratch at 0x0be66000 (right above 405 KiB FB)
         * so vcattach/vcputc initialize cleanly while freeing 0x0bf40000..0x0bffffff (768 KiB)
         * for n31_zpager external compression slabs! */
        PE_Video vc_vid = PE_state.video;
        vc_vid.v_baseAddr = 0x0be66000u;
        vc_vid.v_width    = 16;
        vc_vid.v_height   = 16;
        vc_vid.v_rowBytes = 64;
        initialize_screen((void *)&vc_vid, kPEAcquireScreen);
        initialize_screen((void *)&vc_vid, kPEGraphicsMode);
        if (n31_boot_splash_mode() != 2) {
            n31_draw_boot_splash();
            n31_lcd_present((uint32_t)PE_state.video.v_baseAddr);
        }
        kprintf(KPRINTF_PREFIX "framebuffer 0x%08x (%ux%u @ %ubpp) lcd_ctl=0x%08x lcd_en=0x%08x lcd_fb=0x%08x br_st=0x%08x dsi_st=0x%08x\n",
                (unsigned)PE_state.video.v_baseAddr,
                (unsigned)PE_state.video.v_width,
                (unsigned)PE_state.video.v_height,
                (unsigned)PE_state.video.v_depth,
                gN31LcdBase ? REG32(gN31LcdBase + 0x00u) : 0u,
                gN31LcdBase ? REG32(gN31LcdBase + 0x04u) : 0u,
                gN31LcdBase ? REG32(gN31LcdBase + 0x24u) : 0u,
                gN31DsiBridgeBase ? REG32(gN31DsiBridgeBase + 0x8cu) : 0u,
                gN31DsiHostBase ? REG32(gN31DsiHostBase + 0x44u) : 0u);
    }
}

extern void n31_pmu_poweroff_rails(void);
extern int  n31_pmu_power_btn_down_raw(void);
extern int  n31_pmu_power_btn_edge_raw(void);
extern void n31_usb_soft_disconnect(void);

static void n31_poweroff_sleep_ms(uint32_t ms, int use_wfi)
{
    if (gN31TimerBase) {
        uint64_t t0 = n31_read_usec_raw();
        uint64_t dur = (uint64_t)ms * 1000ULL;
        while ((n31_read_usec_raw() - t0) < dur) {
            if (use_wfi)
                __asm__ volatile("dsb sy; wfi" ::: "memory");
            else
                __asm__ volatile("nop");
        }
    } else {
        for (volatile uint32_t d = 0; d < ms * 25000u; d++)
            __asm__ volatile("nop");
    }
}

static void n31_clean_poweroff(void)
{
    kprintf(KPRINTF_PREFIX "clean_poweroff: flushing NAND & powering down display/rails\n");
    n31_blk_flush_for_reboot();
    gN31ActiveFbVirt = 0;
    gN31ActiveFbPhys = 0;
    gN31GraphicsActive = 0;
    if (gN31FbVirt && PE_state.video.v_baseAddr) {
        volatile uint32_t *fb = (volatile uint32_t *)gN31FbVirt;
        for (uint32_t i = 0; i < 240u * 432u; i++)
            fb[i] = 0xff000000u;
        __asm__ volatile("dsb sy" ::: "memory");
        n31_lcd_present((uint32_t)PE_state.video.v_baseAddr);
    }
    /* Power down backlight, accel, and BT rails BEFORE entering poweroff idle */
    n31_pmu_poweroff_rails();
    /* Soft-disconnect USB DWC2 pull-up so host macOS cleanly detaches */
    n31_usb_soft_disconnect();

    /* Enter Timer B IRQ-assisted WFI idle; poll Power to cold-reset back to nanoOS. */
    __asm__ volatile("cpsid aif" ::: "memory");
    gN31PoweroffMode = 1;
    int use_wfi = (gN31Vic0Base && gN31Vic1Base && gN31TimerBase && clock_initialized) ? 1 : 0;
    if (use_wfi) {
        REG32(gN31Vic0Base + VIC_INTENCLEAR) = 0xffffffffu;
        REG32(gN31Vic1Base + VIC_INTENCLEAR) = 0xffffffffu;
        REG32(gN31TimerBase + TMR_B_BASE + TMR_CON) |= 0x70000u;
        REG32(gN31Vic0Base + VIC_INTENABLE) = (1u << N31_IRQ_TIMER);
        __asm__ volatile("dsb sy; cpsie i" ::: "memory");
    }

    /* Wait for Power button to be released first (in case held during slide-to-power-off) */
    for (uint32_t rel = 0; rel < 40u; rel++) {
        if (!n31_pmu_power_btn_down_raw())
            break;
        n31_poweroff_sleep_ms(50u, use_wfi);
    }
    (void)n31_pmu_power_btn_edge_raw(); /* clear any stale press edge from before release */

    /* Stay off in WFI until Power is pressed, then trigger WDT reset to nanoOS. */
    uint32_t held_polls = 0;
    for (;;) {
        n31_poweroff_sleep_ms(50u, use_wfi);
        int down = n31_pmu_power_btn_down_raw();
        int edge = n31_pmu_power_btn_edge_raw();
        if (down || edge) {
            held_polls++;
            if (held_polls >= 2u || (edge && down)) {
                __asm__ volatile("cpsid aif" ::: "memory");
                if (gN31WdtBase) {
                    REG32(gN31WdtBase + 0x00u) = 0x00100000u;
                    __asm__ volatile("dsb sy" ::: "memory");
                }
                for (;;) __asm__ volatile("wfi");
            }
        } else {
            held_polls = 0;
        }
    }
}

int S5L8740_halt_restart(int type)
{
    kprintf(KPRINTF_PREFIX "halt_restart(type=%d)\n", type);
    if (type == kPERestartCPU)
        n31_wdt_reboot();
    /* Clean shutdown (kPEHaltCPU / kPEShutDown): never show verbose console or reboot! */
    n31_clean_poweroff();
    return 0;
}

void PE_init_SocSupport_stub(void)
{
    PE_early_puts("PE_init_SocSupport: Initializing for S5L8740_N31 (iPod nano 7G)\n");

    gPESocDispatch.uart_getc        = S5L8740_getc;
    gPESocDispatch.uart_putc        = S5L8740_putc;
    gPESocDispatch.uart_init        = S5L8740_uart_init;
    gPESocDispatch.interrupt_init   = S5L8740_interrupt_init;
    gPESocDispatch.timebase_init    = S5L8740_timebase_init;
    gPESocDispatch.get_timebase     = S5L8740_get_timebase;
    gPESocDispatch.handle_interrupt = S5L8740_handle_interrupt;
    gPESocDispatch.timer_value      = S5L8740_timer_value;
    gPESocDispatch.timer_enabled    = S5L8740_timer_enabled;
    gPESocDispatch.framebuffer_init = S5L8740_framebuffer_init;

    S5L8740_uart_init();
    S5L8740_framebuffer_init();
    PE_halt_restart = S5L8740_halt_restart;
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
