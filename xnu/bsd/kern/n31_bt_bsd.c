/*
 * n31_bt_bsd.c -- BSD devfs & Kernel Control Socket transport for iPod nano 7G (N31)
 *                 Broadcom BCM2076B1 Bluetooth UART1 (0x3db00000).
 *
 * Exposes all iOS 4.2.1 BTServer / BlueTool interfaces:
 *   - Kernel control socket: "com.apple.uart.bluetooth" (TIOCGETA/TIOCSETA + H4 stream)
 *   - /dev/cu.bluetooth & /dev/uart.bluetooth (raw UART H4 + termios + IOSSIOSPEED)
 *   - /dev/btwake  (open = wake pin high, close = wake pin low)
 *   - /dev/btreset (open = assert chip reset, close = release chip reset)
 */
#if defined(BOARD_CONFIG_S5L8740_N31)

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/filio.h>
#include <sys/ioctl.h>
#include <sys/kern_control.h>
#include <sys/mbuf.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/termios.h>
#include <sys/ttycom.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <miscfs/devfs/devfs.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <kern/locks.h>

extern void     n31_bt_uart_set_baud(uint32_t baud);
extern void     n31_bt_uart_write(const uint8_t *buf, uint32_t len);
extern uint32_t n31_bt_uart_read_nb(uint8_t *buf, uint32_t max_len);
extern void     n31_bt_ensure_power(void);
extern void     n31_bt_set_wake(int awake);
extern void     n31_bt_set_reset(int hold_reset);
extern int      n31_bt_is_present(void);
extern int      n31_bt_is_online(void);
extern int      n31_display_is_on(void);
extern void     delay(int usec);

#define IOSSIOSPEED     _IOW('T', 2, speed_t)
#define BT_RX_RING_SZ   32768u
#define BT_RX_RING_MASK (BT_RX_RING_SZ - 1u)

#define BT_MINOR_WAKE   0
#define BT_MINOR_RESET  1
#define BT_MINOR_UART   2

static lck_grp_t      *gBtLckGrp = NULL;
static lck_mtx_t      *gBtMtx    = NULL;
static thread_call_t   gBtPollCall = NULL;
static struct selinfo  gBtSelInfo;
static struct termios  gBtTermios;

static uint8_t         gRxRing[BT_RX_RING_SZ];
static uint32_t        gRxHead = 0, gRxTail = 0;

/* Separate 32 KiB zero-drop staging ring for kern_control (protects against ENOBUFS
 * during large SDP/SSP/AVDTP bursts on iOS 6 AirPods Pro pairing without losing H4 sync). */
static uint8_t         gKctlRxRing[BT_RX_RING_SZ];
static uint32_t        gKctlRxHead = 0, gKctlRxTail = 0;

static kern_ctl_ref    gBtKctlRef = NULL;
static u_int32_t       gBtKctlUnit = 0;
static int             gBtKctlConnected = 0;
static int             gBtUartOpenCount = 0;
static uint32_t        gBtChipBaud = 115200u; /* Tracks live BCM2076B1 UART baud across BlueTool -> BTServer handoff */
static volatile uint64_t gBtLastActNs = 0;

static inline uint64_t bt_now_ns(void)
{
    uint64_t now = 0, ns = 0;
    clock_get_uptime(&now);
    absolutetime_to_nanoseconds(now, &ns);
    return ns;
}

static inline void bt_note_activity(void)
{
    gBtLastActNs = bt_now_ns();
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* chagall: interrupt-driven. The UART0 RX interrupt (pexpert/arm/pe_exynos5420_bt.c) enters gBtPollCall; a timer is
 * armed only to retry a kern_control backlog that hit ENOBUFS. */
extern void exy_bt_set_rx_cb(void (*cb)(void));
static void bt_rx_irq(void)
{
    if (gBtPollCall) thread_call_enter(gBtPollCall);
}
static void bt_schedule_poll(void)
{
    if (gBtPollCall && gBtKctlConnected && gKctlRxHead != gKctlRxTail) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(5, 1000000u, &deadline);
        thread_call_enter_delayed(gBtPollCall, deadline);
    }
}
#else
static void bt_schedule_poll(void)
{
    if (!gBtPollCall) return;
    if (gBtKctlConnected || gBtUartOpenCount > 0) {
        uint64_t now_ns = bt_now_ns();
        uint64_t last_ns = gBtLastActNs;
        uint64_t idle_ns = (last_ns && now_ns > last_ns) ? (now_ns - last_ns) : 0ULL;
        uint32_t delay_ms;
        if (idle_ns < 250000000ULL) {
            delay_ms = 1u;   /* Active HCI/A2DP/PAN burst: 1 kHz */
        } else if (idle_ns < 2000000000ULL) {
            delay_ms = 10u;  /* Post-burst settle: 100 Hz */
        } else if (n31_display_is_on()) {
            delay_ms = 40u;  /* Idle screen-on: 25 Hz (UART1 HW RTS/CTS protects RX FIFO) */
        } else {
            delay_ms = 100u; /* Idle screen-off standby: 10 Hz (100x fewer wakeups) */
        }
        uint64_t deadline = 0;
        clock_interval_to_deadline(delay_ms, 1000000u, &deadline);
        thread_call_enter_delayed(gBtPollCall, deadline);
    }
}
#endif

static void bt_observe_tx_baud_cmd(const uint8_t *buf, uint32_t len)
{
    /* Detect Broadcom HCI_VS_Update_UART_Baud_Rate: 01 18 fc 06 00 00 <u32-le baud> */
    if (len >= 10u && buf[0] == 0x01u && buf[1] == 0x18u && buf[2] == 0xfcu && buf[3] == 0x06u) {
        uint32_t b = (uint32_t)buf[6] | ((uint32_t)buf[7] << 8) |
                     ((uint32_t)buf[8] << 16) | ((uint32_t)buf[9] << 24);
        if (b >= 9600u && b <= 4000000u)
            gBtChipBaud = b;
        return;
    }
    /* Detect Broadcom Launch_RAM (0xFC4E): firmware boots back at 115200 baud */
    if (len >= 4u && buf[0] == 0x01u && buf[1] == 0x4eu && buf[2] == 0xfcu) {
        gBtChipBaud = 115200u;
        return;
    }
    /* Trace HCI pairing commands (PIN / Link Key / SSP Confirmation) */
    if (len >= 4u && buf[0] == 0x01u && buf[2] == 0x04u) {
        uint8_t ocf = buf[1];
        if (ocf == 0x0du || ocf == 0x0eu || (ocf >= 0x2bu && ocf <= 0x34u)) {
            printf("N31BT: hci_pair tx op=0x04%02x len=%u\n", (unsigned)ocf, (unsigned)len);
        }
    }
}

static void bt_rx_drain(void)
{
    uint8_t tmp[512];
    kern_ctl_ref ref = NULL;
    u_int32_t unit = 0;

    lck_mtx_lock(gBtMtx);
    /* Drain UART1 HW FIFO into either gKctlRxRing (when kctl connected) or gRxRing (cdev). */
    for (int burst = 0; burst < 4; burst++) {
        uint32_t space = (gBtKctlConnected && gBtKctlRef)
            ? ((BT_RX_RING_SZ - 1u) - ((gKctlRxTail - gKctlRxHead) & BT_RX_RING_MASK))
            : ((BT_RX_RING_SZ - 1u) - ((gRxTail - gRxHead) & BT_RX_RING_MASK));
        if (space == 0u) break;
        uint32_t want = (space < sizeof(tmp)) ? space : (uint32_t)sizeof(tmp);
        uint32_t n = n31_bt_uart_read_nb(tmp, want);
        if (n == 0u) break;
        bt_note_activity();
        if (gBtKctlConnected && gBtKctlRef) {
            for (uint32_t i = 0; i < n; i++) {
                gKctlRxRing[gKctlRxTail] = tmp[i];
                gKctlRxTail = (gKctlRxTail + 1u) & BT_RX_RING_MASK;
            }
        } else {
            for (uint32_t i = 0; i < n; i++) {
                uint32_t next = (gRxTail + 1u) & BT_RX_RING_MASK;
                if (next == gRxHead) break;
                gRxRing[gRxTail] = tmp[i];
                gRxTail = next;
            }
            wakeup(&gRxRing);
            selwakeup(&gBtSelInfo);
        }
        if (n < want) break;
    }

    if (gBtKctlConnected && gBtKctlRef) {
        ref = gBtKctlRef;
        unit = gBtKctlUnit;
    }
    lck_mtx_unlock(gBtMtx);

    /* Forward staged bytes to kern_control socket without ever dropping on ENOBUFS */
    if (ref) {
        for (int tries = 0; tries < 16; tries++) {
            uint32_t chunk = 0;
            lck_mtx_lock(gBtMtx);
            if (!gBtKctlConnected || gKctlRxHead == gKctlRxTail) {
                lck_mtx_unlock(gBtMtx);
                break;
            }
            uint32_t h = gKctlRxHead;
            while (chunk < sizeof(tmp) && h != gKctlRxTail) {
                tmp[chunk++] = gKctlRxRing[h];
                h = (h + 1u) & BT_RX_RING_MASK;
            }
            lck_mtx_unlock(gBtMtx);

            errno_t eq = ctl_enqueuedata(ref, unit, tmp, chunk, 0);
            if (eq != 0) {
                /* Socket receive buffer temporarily full: keep bytes at head and retry next tick! */
                bt_note_activity();
                break;
            }
            static unsigned sRxLogs = 0;
            if (sRxLogs < 12u) {
                sRxLogs++;
                printf("N31BT: kctl_rx #%u len=%u b=%02x %02x %02x %02x\n",
                       sRxLogs, (unsigned)chunk,
                       chunk > 0 ? tmp[0] : 0, chunk > 1 ? tmp[1] : 0,
                       chunk > 2 ? tmp[2] : 0, chunk > 3 ? tmp[3] : 0);
            } else if (chunk >= 3u && tmp[0] == 0x04u &&
                       ((tmp[1] >= 0x16u && tmp[1] <= 0x18u) || (tmp[1] >= 0x31u && tmp[1] <= 0x36u))) {
                printf("N31BT: hci_pair rx ev=0x%02x len=%u b=%02x %02x %02x %02x\n",
                       (unsigned)tmp[1], (unsigned)chunk,
                       tmp[0], tmp[1], tmp[2], chunk > 3 ? tmp[3] : 0);
            }
            lck_mtx_lock(gBtMtx);
            gKctlRxHead = (gKctlRxHead + chunk) & BT_RX_RING_MASK;
            lck_mtx_unlock(gBtMtx);
        }
    }
}

static void bt_rx_poll_cb(thread_call_param_t p0, thread_call_param_t p1)
{
    (void)p0; (void)p1;
    bt_rx_drain();
    lck_mtx_lock(gBtMtx);
    int active = (gBtKctlConnected || gBtUartOpenCount > 0);
    lck_mtx_unlock(gBtMtx);
    if (active) bt_schedule_poll();
}

/* ===== Kernel Control Socket "com.apple.uart.bluetooth" ===== */
static errno_t bt_kctl_connect(kern_ctl_ref kctlref, struct sockaddr_ctl *sac, void **unitinfo)
{
    (void)unitinfo;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    if (!n31_bt_is_online()) return ENXIO;
#endif
    n31_bt_ensure_power();
    /* Always re-assert BT_WAKE high and allow BCM2076B1 wake settle before BTServer sends HCI_Reset. */
    n31_bt_set_wake(1);
    delay(15000);
    lck_mtx_lock(gBtMtx);
    gBtKctlRef = kctlref;
    gBtKctlUnit = sac ? sac->sc_unit : 0;
    gKctlRxHead = gKctlRxTail = 0;
    gBtKctlConnected = 1;
    uint32_t chip_baud = gBtChipBaud;
    lck_mtx_unlock(gBtMtx);
    n31_bt_uart_set_baud(chip_baud);
    /* Drain any stale pre-connect UART FIFO bytes so BTServer starts cleanly on an H4 packet boundary */
    uint8_t junk[64];
    while (n31_bt_uart_read_nb(junk, sizeof(junk)) > 0u) {}
    bt_note_activity();
    bt_schedule_poll();
    printf("N31BT: kern_control com.apple.uart.bluetooth connected (unit=%u baud=%u)\n",
           (unsigned)gBtKctlUnit, (unsigned)chip_baud);
    return 0;
}

static errno_t bt_kctl_disconnect(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo)
{
    (void)kctlref; (void)unit; (void)unitinfo;
    lck_mtx_lock(gBtMtx);
    gBtKctlConnected = 0;
    gKctlRxHead = gKctlRxTail = 0;
    lck_mtx_unlock(gBtMtx);
    return 0;
}

static errno_t bt_kctl_send(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo, mbuf_t m, int flags)
{
    (void)kctlref; (void)unit; (void)unitinfo; (void)flags;
    uint8_t buf[512];
    size_t total = mbuf_pkthdr_len(m);
    size_t off = 0;
    static unsigned sTxLogs = 0;
    while (off < total) {
        size_t chunk = total - off;
        if (chunk > sizeof(buf)) chunk = sizeof(buf);
        if (mbuf_copydata(m, off, chunk, buf) == 0) {
            if (off == 0) {
                bt_observe_tx_baud_cmd(buf, (uint32_t)chunk);
                if (sTxLogs < 32u) {
                    sTxLogs++;
                    printf("N31BT: kctl_send #%u len=%u b=%02x %02x %02x %02x\n",
                           sTxLogs, (unsigned)total,
                           chunk > 0 ? buf[0] : 0, chunk > 1 ? buf[1] : 0,
                           chunk > 2 ? buf[2] : 0, chunk > 3 ? buf[3] : 0);
                }
            }
            n31_bt_uart_write(buf, (uint32_t)chunk);
        }
        off += chunk;
    }
    mbuf_freem(m);
    bt_note_activity();
    /* NEVER call bt_rx_drain() / ctl_enqueuedata() synchronously here:
     * ctl_send() already holds the kctl socket lock, so calling ctl_enqueuedata()
     * inline deadlocks the kernel. Let the async thread_call drain RX at 1ms. */
    bt_schedule_poll();
    return 0;
}

static errno_t bt_kctl_setopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo,
                              int opt, void *data, size_t len)
{
    (void)kctlref; (void)unit; (void)unitinfo;
    if ((opt == (int)TIOCSETA || opt == (int)TIOCSETAW || opt == (int)TIOCSETAF) &&
        data && len >= sizeof(struct termios)) {
        lck_mtx_lock(gBtMtx);
        bcopy(data, &gBtTermios, sizeof(struct termios));
        speed_t spd = gBtTermios.c_ospeed ? gBtTermios.c_ospeed : gBtTermios.c_ispeed;
        uint32_t chip_baud = gBtChipBaud;
        lck_mtx_unlock(gBtMtx);
        /* Keep UART1 locked to BCM2076B1's live negotiated baud (1,500,000 after BlueTool)
         * so iOS 3 BTServer's stock TIOCSETA never mismatches the chip! */
        uint32_t eff = (chip_baud > 115200u) ? chip_baud : (uint32_t)spd;
        if (eff >= 9600u && eff <= 4000000u)
            n31_bt_uart_set_baud(eff);
        return 0;
    }
    if (opt == (int)IOSSIOSPEED && data && len >= sizeof(speed_t)) {
        speed_t spd = 0;
        bcopy(data, &spd, sizeof(speed_t));
        if (spd >= 9600u && spd <= 4000000u) {
            lck_mtx_lock(gBtMtx);
            gBtTermios.c_ispeed = gBtTermios.c_ospeed = spd;
            uint32_t chip_baud = gBtChipBaud;
            lck_mtx_unlock(gBtMtx);
            uint32_t eff = (chip_baud > 115200u) ? chip_baud : (uint32_t)spd;
            n31_bt_uart_set_baud(eff);
        }
        return 0;
    }
    return 0;
}

static errno_t bt_kctl_getopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo,
                              int opt, void *data, size_t *len)
{
    (void)kctlref; (void)unit; (void)unitinfo;
    if (opt == (int)TIOCGETA && data && len && *len >= sizeof(struct termios)) {
        lck_mtx_lock(gBtMtx);
        bcopy(&gBtTermios, data, sizeof(struct termios));
        lck_mtx_unlock(gBtMtx);
        *len = sizeof(struct termios);
        return 0;
    }
    return 0;
}

/* iOS 10 BTServer control socket stub ("com.apple.uart.sk.bluetooth"):
 * accepts channel-spec setsockopt (0x800c5414) and returns a fixed 16-byte
 * UUID on getsockopt (0x40105412); userspace libn31bt_sk.dylib bridges the
 * resulting channel directly onto "com.apple.uart.bluetooth". */
static kern_ctl_ref gBtSkKctlRef = NULL;

static errno_t bt_sk_kctl_connect(kern_ctl_ref kctlref, struct sockaddr_ctl *sac, void **unitinfo)
{
    (void)kctlref; (void)sac; (void)unitinfo;
    return 0;
}

static errno_t bt_sk_kctl_disconnect(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo)
{
    (void)kctlref; (void)unit; (void)unitinfo;
    return 0;
}

static errno_t bt_sk_kctl_setopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo,
                                 int opt, void *data, size_t len)
{
    (void)kctlref; (void)unit; (void)unitinfo; (void)opt; (void)data; (void)len;
    return 0;
}

static errno_t bt_sk_kctl_getopt(kern_ctl_ref kctlref, u_int32_t unit, void *unitinfo,
                                 int opt, void *data, size_t *len)
{
    (void)kctlref; (void)unit; (void)unitinfo;
    if (opt == 0x40105412 && data && len && *len >= 16) {
        static const uint8_t kUuid[16] = {
            0x4e, 0x33, 0x31, 0x42, 0x54, 0x55, 0x41, 0x52,
            0x54, 0x53, 0x4b, 0x31, 0x00, 0x00, 0x00, 0x01
        };
        bcopy(kUuid, data, 16);
        *len = 16;
        return 0;
    }
    return 0;
}

/* ===== Character Devices: /dev/btwake, /dev/btreset, /dev/cu.bluetooth, /dev/uart.bluetooth ===== */
static int bt_cdev_open(dev_t dev, int flags, int devtype, struct proc *p)
{
    (void)flags; (void)devtype; (void)p;
    int m = minor(dev);
    if (m == BT_MINOR_WAKE) {
        n31_bt_set_wake(1);
        return 0;
    }
    if (m == BT_MINOR_RESET) {
        n31_bt_ensure_power();
        lck_mtx_lock(gBtMtx);
        gBtChipBaud = 115200u; /* Hard reset returns BCM2076B1 ROM to 115200 baud */
        lck_mtx_unlock(gBtMtx);
        n31_bt_set_reset(1);
        return 0;
    }
    if (m == BT_MINOR_UART) {
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        if (!n31_bt_is_online()) return ENXIO;   /* kernel bring-up (patch download) still owns the UART */
#endif
        lck_mtx_lock(gBtMtx);
        if (gBtKctlConnected) {
            /* Prevent BlueToolXPC from colliding with BTServer's live kern_control H4 stream */
            lck_mtx_unlock(gBtMtx);
            return EBUSY;
        }
        lck_mtx_unlock(gBtMtx);
        n31_bt_ensure_power();
        n31_bt_set_wake(1);
        lck_mtx_lock(gBtMtx);
        gBtUartOpenCount++;
        int cnt = gBtUartOpenCount;
        lck_mtx_unlock(gBtMtx);
        printf("N31BT: /dev/cu.bluetooth opened pid=%d cnt=%d\n", proc_selfpid(), cnt);
        bt_note_activity();
        bt_schedule_poll();
        return 0;
    }
    return ENXIO;
}

static int bt_cdev_close(dev_t dev, int flags, int devtype, struct proc *p)
{
    (void)flags; (void)devtype; (void)p;
    int m = minor(dev);
    if (m == BT_MINOR_WAKE) {
        /* Keep BCM2076B1 wake asserted once initialized so BlueTool->BTServer handoff
         * never puts the chip into UART sleep right before BTServer connects. */
        return 0;
    }
    if (m == BT_MINOR_RESET) {
        n31_bt_set_reset(0);
        return 0;
    }
    if (m == BT_MINOR_UART) {
        lck_mtx_lock(gBtMtx);
        if (gBtUartOpenCount > 0) gBtUartOpenCount--;
        lck_mtx_unlock(gBtMtx);
        return 0;
    }
    return 0;
}

static int bt_cdev_read(dev_t dev, struct uio *uio, int ioflag)
{
    if (minor(dev) != BT_MINOR_UART) return 0;
    bt_rx_drain();
    lck_mtx_lock(gBtMtx);
    while (gRxHead == gRxTail) {
        if (ioflag & IO_NDELAY) {
            lck_mtx_unlock(gBtMtx);
            return EAGAIN;
        }
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
        int err = msleep(&gRxRing, gBtMtx, PCATCH | PZERO, "n31btrx", NULL);   /* woken by the RX interrupt path */
#else
        struct timespec ts = { 0, 20 * 1000 * 1000 }; /* 20 ms */
        int err = msleep(&gRxRing, gBtMtx, PCATCH | PZERO, "n31btrx", &ts);
#endif
        if (err && err != EWOULDBLOCK) {
            lck_mtx_unlock(gBtMtx);
            return err;
        }
        lck_mtx_unlock(gBtMtx);
        bt_rx_drain();
        lck_mtx_lock(gBtMtx);
    }
    uint8_t tmp[256];
    size_t want = (size_t)uio_resid(uio);
    if (want > sizeof(tmp)) want = sizeof(tmp);
    size_t got = 0;
    while (got < want && gRxHead != gRxTail) {
        tmp[got++] = gRxRing[gRxHead];
        gRxHead = (gRxHead + 1u) & BT_RX_RING_MASK;
    }
    lck_mtx_unlock(gBtMtx);
    return got ? uiomove((caddr_t)tmp, (int)got, uio) : 0;
}

static int bt_cdev_write(dev_t dev, struct uio *uio, int ioflag)
{
    (void)ioflag;
    if (minor(dev) != BT_MINOR_UART) return 0;
    uint8_t tmp[256];
    while (uio_resid(uio) > 0) {
        int n = (int)uio_resid(uio);
        if (n > (int)sizeof(tmp)) n = (int)sizeof(tmp);
        int err = uiomove((caddr_t)tmp, n, uio);
        if (err) return err;
        bt_observe_tx_baud_cmd(tmp, (uint32_t)n);
        n31_bt_uart_write(tmp, (uint32_t)n);
    }
    bt_note_activity();
    bt_rx_drain();
    bt_schedule_poll();
    return 0;
}

static int bt_cdev_ioctl(dev_t dev, u_long cmd, caddr_t data, int fflag, struct proc *p)
{
    (void)fflag; (void)p;
    if (minor(dev) != BT_MINOR_UART) return 0;
    switch (cmd) {
    case TIOCGETA:
        lck_mtx_lock(gBtMtx);
        bcopy(&gBtTermios, data, sizeof(struct termios));
        lck_mtx_unlock(gBtMtx);
        return 0;
    case TIOCSETA:
    case TIOCSETAW:
    case TIOCSETAF: {
        lck_mtx_lock(gBtMtx);
        bcopy(data, &gBtTermios, sizeof(struct termios));
        speed_t spd = gBtTermios.c_ospeed ? gBtTermios.c_ospeed : gBtTermios.c_ispeed;
        uint32_t chip_baud = gBtChipBaud;
        lck_mtx_unlock(gBtMtx);
        uint32_t eff = (chip_baud > 115200u) ? chip_baud : (uint32_t)spd;
        if (eff >= 9600u && eff <= 4000000u)
            n31_bt_uart_set_baud(eff);
        return 0;
    }
    case IOSSIOSPEED: {
        speed_t spd = *(speed_t *)data;
        if (spd >= 9600u && spd <= 4000000u) {
            lck_mtx_lock(gBtMtx);
            gBtTermios.c_ispeed = gBtTermios.c_ospeed = spd;
            uint32_t chip_baud = gBtChipBaud;
            lck_mtx_unlock(gBtMtx);
            /* Preserve BCM2076B1's live high baud when iOS 1-4 BTServer opens /dev/cu.bluetooth
             * and calls IOSSIOSPEED with its stock baud (e.g. 921600/2400000/115200). */
            uint32_t eff = (chip_baud > 115200u) ? chip_baud : (uint32_t)spd;
            n31_bt_uart_set_baud(eff);
        }
        return 0;
    }
    case FIONREAD: {
        lck_mtx_lock(gBtMtx);
        *(int *)data = (int)((gRxTail - gRxHead) & BT_RX_RING_MASK);
        lck_mtx_unlock(gBtMtx);
        return 0;
    }
    case TIOCFLUSH:
        lck_mtx_lock(gBtMtx);
        gRxHead = gRxTail = 0;
        lck_mtx_unlock(gBtMtx);
        return 0;
    case TIOCMGET:
        *(int *)data = TIOCM_CTS | TIOCM_RTS | TIOCM_DTR | TIOCM_DSR | TIOCM_CD;
        return 0;
    case FIONBIO:
    case TIOCMSET:
    case TIOCMBIS:
    case TIOCMBIC:
    case TIOCSDTR:
    case TIOCCDTR:
    case TIOCEXCL:
    case TIOCNXCL:
        return 0;
    default:
        return 0;
    }
}

static int bt_cdev_select(dev_t dev, int which, void *wql, struct proc *p)
{
    if (minor(dev) != BT_MINOR_UART) return 1;
    if (which == FWRITE) return 1;
    if (which == FREAD) {
        lck_mtx_lock(gBtMtx);
        int avail = (gRxHead != gRxTail);
        if (!avail) selrecord(p, &gBtSelInfo, wql);
        lck_mtx_unlock(gBtMtx);
        return avail;
    }
    return 0;
}

static struct cdevsw gBtCdevSw = {
    bt_cdev_open,
    bt_cdev_close,
    bt_cdev_read,
    bt_cdev_write,
    bt_cdev_ioctl,
    eno_stop,
    eno_reset,
    0,
    bt_cdev_select,
    eno_mmap,
    eno_strat,
    eno_getc,
    eno_putc,
    D_TTY
};

void n31_bt_bsd_init(void)
{
    if (!n31_bt_is_present()) return;

    gBtLckGrp = lck_grp_alloc_init("n31_bt", LCK_GRP_ATTR_NULL);
    gBtMtx    = lck_mtx_alloc_init(gBtLckGrp, LCK_ATTR_NULL);
    gBtPollCall = thread_call_allocate(bt_rx_poll_cb, NULL);
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    exy_bt_set_rx_cb(bt_rx_irq);
#endif

    bzero(&gBtTermios, sizeof(gBtTermios));
    gBtTermios.c_cflag = CS8 | CREAD | CLOCAL | CCTS_OFLOW | CRTS_IFLOW;
    gBtTermios.c_ispeed = 115200;
    gBtTermios.c_ospeed = 115200;

    int major = cdevsw_add(-1, &gBtCdevSw);
    if (major >= 0) {
        (void)devfs_make_node(makedev(major, BT_MINOR_WAKE),  DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "btwake");
        (void)devfs_make_node(makedev(major, BT_MINOR_RESET), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "btreset");
        (void)devfs_make_node(makedev(major, BT_MINOR_UART),  DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "cu.bluetooth");
        (void)devfs_make_node(makedev(major, BT_MINOR_UART),  DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "uart.bluetooth");
    }

    struct kern_ctl_reg kreg;
    bzero(&kreg, sizeof(kreg));
    strlcpy(kreg.ctl_name, "com.apple.uart.bluetooth", sizeof(kreg.ctl_name));
    kreg.ctl_flags      = CTL_FLAG_REG_SOCK_STREAM;
    kreg.ctl_sendsize   = 32768;
    kreg.ctl_recvsize   = 65536;
    kreg.ctl_connect    = bt_kctl_connect;
    kreg.ctl_disconnect = bt_kctl_disconnect;
    kreg.ctl_send       = bt_kctl_send;
    kreg.ctl_setopt     = bt_kctl_setopt;
    kreg.ctl_getopt     = bt_kctl_getopt;
    errno_t kr = ctl_register(&kreg, &gBtKctlRef);

    struct kern_ctl_reg skreg;
    bzero(&skreg, sizeof(skreg));
    strlcpy(skreg.ctl_name, "com.apple.uart.sk.bluetooth", sizeof(skreg.ctl_name));
    skreg.ctl_flags      = CTL_FLAG_REG_SOCK_STREAM;
    skreg.ctl_sendsize   = 4096;
    skreg.ctl_recvsize   = 4096;
    skreg.ctl_connect    = bt_sk_kctl_connect;
    skreg.ctl_disconnect = bt_sk_kctl_disconnect;
    skreg.ctl_setopt     = bt_sk_kctl_setopt;
    skreg.ctl_getopt     = bt_sk_kctl_getopt;
    (void)ctl_register(&skreg, &gBtSkKctlRef);

    printf("N31BT: BSD devfs (major=%d: btwake, btreset, cu.bluetooth, uart.bluetooth) + kctl kr=%d\n",
           major, (int)kr);
}

#endif /* BOARD_CONFIG_S5L8740_N31 */
