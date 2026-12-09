/*
 * chagallte Wi-Fi bus for the nano kernel: Broadcom BCM4354 (FullMAC) on DW-MMC ch1 (SDIO).
 * Port of xnushim5420/wlan.c (iOS 9, working); cores copied unchanged from the UEFI tree (exy_wlan/: Dwmci.c,
 * BcmSdio.c, BcmWpa.c). Board (downstream board-universal5420-wlan.c, gpio-chagall-*.h): WLAN_EN GPY7(7),
 * SDIO GPC1(0,1,3-6) function 2, sclk_dwmci1 from CPLL. Firmware + NVRAM: /chosen/memory-map "WifiPack"
 * ('WFW0', fw_len, nv_len, 0, fw, nv) and a 1 MiB uncached DMA pool "WifiDma", both placed by mkxnu5420_nano.py.
 *
 * Interrupt-driven, as the Windows exynoswifi driver (same cores, BCM_SDIO_IDMAC):
 *  - DW-MMC1 interrupt (GIC 32+76): the SDIO card interrupt (DAT1) masks itself (BcmSdioInterruptIsr) and wakes the
 *    bus thread; while a CMD53 runs by IDMAC (Host.IrqMode) DwmciIsr latches the command/data completion and the
 *    waiting bus thread is woken (Host.WaitIrq sleeps instead of spinning).
 *  - The bus thread sleeps until woken; a 1 s safety timeout (200 ms while scanning/joining, for the core's own
 *    timeouts) is the only timer. It drains the chip, runs host WPA, then acknowledges/unmasks the card interrupt.
 * The en0 / IO80211 / Apple80211 layer (xnushim5420/wifi.c on iOS 9) sits on top: exy_wifi_* callbacks below are
 * weak until that port lands.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <stdarg.h>
#include "pe_exynos5420_GIC.h"
extern uint64_t mach_absolute_time(void);   /* no prototype in pexpert: implicit int truncated it */

#define BCM_SDIO_IDMAC 1
#include "exy_wlan/MmcEnv.h"
#include "exy_wlan/Dwmci.c"
#include "exy_wlan/BcmSdio.c"
#include "exy_wlan/BcmWpa.c"

extern void IOSleep(unsigned int ms);
extern int vsnprintf(char *, size_t, const char *, va_list);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern wait_result_t assert_wait_timeout(event_t event, wait_interrupt_t interruptible,
                                         uint32_t interval, uint32_t scale_factor);
extern wait_result_t thread_block(thread_continue_t continuation);
extern kern_return_t thread_wakeup_prim(event_t event, boolean_t one_thread, wait_result_t result);

#define MMC1_PA       0x12210000u
#define CMU_PAGE_PA   0x10020000u
#define GPIO_RT_PA    0x13400000u     /* GPY7 at +0x000 */
#define GPIO_T_PA     0x13410000u     /* GPC1 at +0x020 */
#define GIC_MMC1      (32u + 76u)
#define SAFETY_MS     1000u
#define BUSY_MS       200u
#define DRAIN_ROUNDS  16u

struct exy_wlan_state {
	uint32_t magic, stage, err, chip, rev, ciu_hz;
	uint8_t mac[6], pad[2];
	uint32_t wakes, irqs, xfer_irqs, timeouts, frames, errors, events;
	uint32_t irq_missed;          /* Dwmci completions found by the 5 ms safety poll, not the IRQ */
};
volatile struct exy_wlan_state exy_wlan;      /* cpu1mon: mon.py sym exy_wlan */

static BCM_SDIO *bcm;
static uintptr_t mmc, cmu, gpio_rt, gpio_t, dma_va;
static uint32_t dma_pa, dma_size, dma_used;
static lck_mtx_t *bus_mtx;
static lck_spin_t *isr_lock;                  /* INTMASK changes vs. the ISR (core 0) */
static volatile uint32_t isr_flags;           /* 1 card interrupt, 2 transfer completion */
static volatile int busy;                     /* scanning / joining: shorter safety timeout */
uint32_t exy_wlan_bus_evt, exy_wlan_xfer_evt;
#define bus_evt exy_wlan_bus_evt
#define xfer_evt exy_wlan_xfer_evt
static uint8_t txbuf[1600];

/* ---- environment ---- */
void exy_wlan_udelay(UINT32 us)
{
	uint64_t end = mach_absolute_time() + (uint64_t)us * 24u;   /* MCT 24 MHz */
	while (mach_absolute_time() < end)
		;
}
void exy_wlan_stall(UINTN us)
{
	if (us >= 2000u && ml_get_interrupts_enabled()) IOSleep((uint32_t)(us / 1000u));
	else exy_wlan_udelay((uint32_t)us);
}
UINT64 exy_wlan_ticks(void) { return mach_absolute_time(); }
VOID *exy_wlan_dma_alloc(UINTN pages)
{
	uint32_t n = (uint32_t)pages * 4096u;
	if (!dma_va || dma_used + n > dma_size) return 0;
	void *p = (void *)(dma_va + dma_used);
	dma_used += n;
	return p;
}
UINT32 exy_wlan_dma_phys(const VOID *va) { return dma_pa + (uint32_t)((uintptr_t)va - dma_va); }
void exy_wlan_log(UINTN lvl, const char *fmt, ...)
{
	char f[160], out[200];
	unsigned i = 0, o = 0;
	va_list ap;
	if (!(lvl & (DEBUG_INFO | DEBUG_ERROR)))
		return;
	for (; fmt[i] && o < sizeof(f) - 1; i++) {
		f[o++] = fmt[i];
		if (fmt[i] == '%' && fmt[i + 1] == 'a') { f[o++] = 's'; i++; }
	}
	f[o] = 0;
	va_start(ap, fmt);
	vsnprintf(out, sizeof(out), f, ap);
	va_end(ap);
	kprintf("WLAN: %s", out);
}

/* ---- upper layer (en0 / IO80211, port of xnushim5420/wifi.c pending) ---- */
__attribute__((weak)) void exy_wifi_rx_eth(const uint8_t *eth, uint32_t len) { (void)eth; (void)len; }
__attribute__((weak)) void exy_wifi_rx_event(const uint8_t *ev, uint32_t len) { (void)ev; (void)len; exy_wlan.events++; }
__attribute__((weak)) void exy_wifi_keys_installed(void) { }
__attribute__((weak)) void exy_wifi_ready(const uint8_t mac[6]) { (void)mac; }

static void wlan_rx(VOID *ctx, UINT8 ch, UINT8 *p, UINT32 len)
{
	(void)ctx;
	if (ch == BCM_CHANNEL_EVENT) exy_wifi_rx_event(p, len);
	else if (ch == BCM_CHANNEL_DATA) exy_wifi_rx_eth(p, len);
}

/* ---- interrupts ---- */
static void mmc1_irq(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	uint32_t f = 0;
	lck_spin_lock(isr_lock);
	if (BcmSdioInterruptIsr((UINT32)mmc))
		f |= 1u;
	if (bcm && bcm->Host.IrqMode && DwmciIsr(&bcm->Host))
		f |= 2u;
	lck_spin_unlock(isr_lock);
	if (!f)
		return;
	__sync_fetch_and_or(&isr_flags, f);
	if (f & 2u) { exy_wlan.xfer_irqs++; thread_wakeup_prim((event_t)&xfer_evt, FALSE, THREAD_AWAKENED); }
	if (f & 1u) { exy_wlan.irqs++; thread_wakeup_prim((event_t)&bus_evt, FALSE, THREAD_AWAKENED); }
}

static void set_xfer_irq(BCM_SDIO *b, BOOLEAN on)
{
	boolean_t ie = ml_set_interrupts_enabled(FALSE);
	lck_spin_lock(isr_lock);
	if (on) __sync_fetch_and_and(&isr_flags, ~2u);
	BcmSdioXferIrqSet(b, on);
	lck_spin_unlock(isr_lock);
	ml_set_interrupts_enabled(ie);
}

/* Dwmci waits while the status they want is not latched yet: sleep on the transfer interrupt (thread context) */
static VOID EFIAPI wait_irq(MMC_HOST *host, UINT32 us)
{
	if (host->IrqStatus != 0)
		return;
	if (!ml_get_interrupts_enabled()) { exy_wlan_udelay(10); return; }
	assert_wait_timeout((event_t)&xfer_evt, THREAD_UNINT, us ? us : 100u, NSEC_PER_USEC);
	if (host->IrqStatus != 0) {              /* latched between the check and the wait */
		clear_wait(current_thread(), THREAD_AWAKENED);
		return;
	}
	thread_block(THREAD_CONTINUE_NULL);
}

static UINT64 EFIAPI now_us(VOID) { return mach_absolute_time() / 24u; }    /* 24 MHz MCT */

static void irq_done(void)
{
	boolean_t ie = ml_set_interrupts_enabled(FALSE);
	lck_spin_lock(isr_lock);
	BcmSdioInterruptDone(bcm);               /* ack + unmask; re-latches if DAT1 is still low */
	lck_spin_unlock(isr_lock);
	ml_set_interrupts_enabled(ie);
}

/* ---- bus API for the en0 / Apple80211 layer; one mutex around every BcmSdio call ---- */
int exy_wlan_ioctl(uint32_t cmd, int set, uint8_t *buf, uint32_t len, uint32_t *out_len, uint32_t *status)
{
	if (exy_wlan.stage < 5 || len > BCM_IOCTL_MAX) return -1;
	lck_mtx_lock(bus_mtx);
	EFI_STATUS st = BcmIoctl(bcm, cmd, set ? TRUE : FALSE, buf, len, 2000);
	uint32_t ist = bcm->IoctlStatus;
	lck_mtx_unlock(bus_mtx);
	if (status) *status = EFI_ERROR(st) ? (ist ? ist : 0xffffffffu) : 0u;
	if (out_len && *out_len > len) *out_len = len;
	return EFI_ERROR(st) && !ist ? -2 : 0;
}

int exy_wlan_tx(const uint8_t *eth, uint32_t len)
{
	if (exy_wlan.stage < 5 || len < 14u || len + 4u > sizeof(txbuf)) return -1;
	lck_mtx_lock(bus_mtx);
	txbuf[0] = 0x20u; txbuf[1] = 0; txbuf[2] = 0; txbuf[3] = 0;       /* BDC v2 */
	CopyMem(txbuf + 4, eth, len);
	EFI_STATUS st = BcmSdioSend(bcm, BCM_CHANNEL_DATA, txbuf, len + 4u);
	lck_mtx_unlock(bus_mtx);
	return EFI_ERROR(st) ? -2 : 0;
}

void exy_wlan_set_busy(int on) { busy = on; if (on) thread_wakeup_prim((event_t)&bus_evt, FALSE, THREAD_AWAKENED); }

static void set_events(void)
{
	UINT8 ev[16];
	ZeroMem(ev, sizeof(ev));
	BcmIovarGet(bcm, "event_msgs", ev, sizeof(ev));
	for (UINTN i = 0; i < ARRAY_SIZE(mEvents); i++) ev[mEvents[i] / 8] |= (UINT8)(1u << (mEvents[i] % 8));
	ev[69 / 8] |= (UINT8)(1u << (69 % 8));                    /* ESCAN_RESULT for Apple80211 scans */
	BcmIovarSet(bcm, "event_msgs", ev, sizeof(ev));
	BcmIovarSetInt(bcm, "bus:rxglom", 0);
}

/* BcmJoin() with wifid's PMK (Apple80211 hands the kernel the PMK, not the passphrase); pmk NULL = open */
int exy_wlan_join(const uint8_t *ssid, uint32_t slen, const uint8_t *pmk)
{
	if (exy_wlan.stage < 5) return -1;
	UINT8 sb[36];
	if (slen > 32u) slen = 32u;
	exy_wlan_set_busy(1);
	lck_mtx_lock(bus_mtx);
	bcm->WpaActive = FALSE;
	set_events();
	BcmIoctlSetInt(bcm, WLC_SET_INFRA, 1);
	BcmIoctlSetInt(bcm, WLC_SET_AUTH, 0);
	EFI_STATUS st = EFI_SUCCESS;
	if (pmk) {
		CHAR8 ss[33];
		CopyMem(ss, ssid, slen); ss[slen] = 0;
		st = BcmWpaSetup(bcm, ss, slen, "placeholder");          /* MAC, seed, state; PMK replaced below */
		if (!EFI_ERROR(st)) {
			CopyMem(bcm->WpaPmk, pmk, 32);
			BcmIoctlSetInt(bcm, WLC_SET_WSEC, AES_ENABLED | TKIP_ENABLED);
			BcmIoctlSetInt(bcm, WLC_SET_WPA_AUTH, WPA2_AUTH_PSK);
		}
	} else {
		BcmIoctlSetInt(bcm, WLC_SET_WSEC, 0);
		BcmIoctlSetInt(bcm, WLC_SET_WPA_AUTH, 0);
	}
	if (!EFI_ERROR(st)) {
		ZeroMem(sb, sizeof(sb));
		Put32Le(sb, slen);
		CopyMem(sb + 4, ssid, slen);
		st = BcmIoctl(bcm, WLC_SET_SSID, TRUE, sb, sizeof(sb), 1000);
	}
	lck_mtx_unlock(bus_mtx);
	kprintf("WLAN: join (%s) %x\n", pmk ? "wpa2" : "open", (uint32_t)st);
	return EFI_ERROR(st) ? -2 : 0;
}

/* join with a passphrase (PMK derived by the host WPA core): kernel-side test path, no wifid */
int exy_wlan_join_pass(const char *ssid, const char *pass)
{
	if (exy_wlan.stage < 5) return -1;
	uint32_t slen = 0;
	while (ssid[slen] && slen < 32u) slen++;
	UINT8 sb[36];
	exy_wlan_set_busy(1);
	lck_mtx_lock(bus_mtx);
	bcm->WpaActive = FALSE;
	set_events();
	BcmIoctlSetInt(bcm, WLC_SET_INFRA, 1);
	BcmIoctlSetInt(bcm, WLC_SET_AUTH, 0);
	EFI_STATUS st = EFI_SUCCESS;
	if (pass && pass[0]) {
		st = BcmWpaSetup(bcm, (const CHAR8 *)ssid, slen, (const CHAR8 *)pass);
		if (!EFI_ERROR(st)) {
			BcmIoctlSetInt(bcm, WLC_SET_WSEC, AES_ENABLED | TKIP_ENABLED);
			BcmIoctlSetInt(bcm, WLC_SET_WPA_AUTH, WPA2_AUTH_PSK);
		}
	} else {
		BcmIoctlSetInt(bcm, WLC_SET_WSEC, 0);
		BcmIoctlSetInt(bcm, WLC_SET_WPA_AUTH, 0);
	}
	if (!EFI_ERROR(st)) {
		ZeroMem(sb, sizeof(sb));
		Put32Le(sb, slen);
		CopyMem(sb + 4, ssid, slen);
		st = BcmIoctl(bcm, WLC_SET_SSID, TRUE, sb, sizeof(sb), 1000);
	}
	lck_mtx_unlock(bus_mtx);
	kprintf("WLAN: join-pass (%s) %x\n", (pass && pass[0]) ? "wpa2" : "open", (uint32_t)st);
	return EFI_ERROR(st) ? -2 : 0;
}

/* cpu1mon test join (mon.py wifijoin SSID PASS): req 1 -> 2 linked / 3 failed. Picked up by the bus thread. */
struct { volatile uint32_t req; char ssid[36]; char pass[68]; } exy_wifi_testjoin __attribute__((aligned(4)));
static void test_join_thread(void *param, wait_result_t wr)
{
	(void)param; (void)wr;
	int linked = 0, rc = -1;
	exy_wifi_testjoin.ssid[35] = 0; exy_wifi_testjoin.pass[67] = 0;
	for (int attempt = 0; attempt < 3 && !linked; attempt++) {
		rc = exy_wlan_join_pass(exy_wifi_testjoin.ssid, exy_wifi_testjoin.pass);
		for (int t = 0; rc == 0 && t < 100; t++) {           /* 10 s for association + 4-way handshake */
			if (bcm->WpaDone) { linked = 1; break; }
			IOSleep(100);
		}
	}
	exy_wlan_set_busy(0);
	kprintf("WLAN: test join rc=%d linked=%d frames=%u\n", rc, linked, bcm->Frames);
	exy_wifi_testjoin.req = linked ? 2u : 3u;
}

void exy_wlan_link_down(void) { lck_mtx_lock(bus_mtx); BcmWpaLinkDown(bcm); lck_mtx_unlock(bus_mtx); exy_wlan_set_busy(0); }

/* ---- bring-up + bus thread ---- */
static void wlan_power(int on)
{
	MmioWrite32(gpio_rt + 0x4u, on ? (MmioRead32(gpio_rt + 0x4u) | (1u << 7)) : (MmioRead32(gpio_rt + 0x4u) & ~(1u << 7)));
	MmioWrite32(gpio_rt + 0x0u, (MmioRead32(gpio_rt + 0x0u) & ~(0xFu << 28)) | (1u << 28));
}

static void wlan_pins(void)
{
	for (uint32_t pin = 0; pin <= 6; pin++) {
		if (pin == 2) continue;                                   /* GPS_EN */
		MmioWrite32(gpio_t + 0x20u, (MmioRead32(gpio_t + 0x20u) & ~(0xFu << (pin * 4))) | (2u << (pin * 4)));
		MmioWrite32(gpio_t + 0x28u, (MmioRead32(gpio_t + 0x28u) & ~(3u << (pin * 2))) | (pin == 0 ? 0u : (3u << (pin * 2))));
		MmioWrite32(gpio_t + 0x2Cu, (MmioRead32(gpio_t + 0x2Cu) & ~(3u << (pin * 2))) | (1u << (pin * 2)));
	}
}

/* sclk_dwmci1 = CPLL / 1; CIU clock = that / 4 (CLKSEL) - as exynoswlan ClockInit */
static uint32_t wlan_clock(void)
{
	MmioWrite32(cmu + 0x944u, MmioRead32(cmu + 0x944u) | (1u << 13));
	MmioWrite32(cmu + 0x340u, MmioRead32(cmu + 0x340u) | (1u << 12));
	uint32_t con = MmioRead32(cmu + 0x120u);
	uint32_t m = (con >> 16) & 0x3FFu, p = (con >> 8) & 0x3Fu, s = con & 7u;
	if (!p) return 0;
	uint32_t cpll = (uint32_t)((24000000ull * m) / ((uint64_t)p << s));
	MmioWrite32(cmu + 0x244u, (MmioRead32(cmu + 0x244u) & ~(7u << 12)) | (1u << 12));
	MmioWrite32(cmu + 0x54Cu, MmioRead32(cmu + 0x54Cu) & ~(0x3FFu << 10));
	exy_wlan_udelay(100);
	return cpll / 4u;
}

static int dt_region(const char *name, uint32_t *pa, uint32_t *size)
{
	DTEntry e;
	void *prop;
	unsigned int sz;
	if (DTLookupEntry(NULL, "/chosen/memory-map", &e) != kSuccess ||
	    DTGetProperty(e, (char *)name, &prop, &sz) != kSuccess || sz < 8)
		return -1;
	*pa = ((uint32_t *)prop)[0];
	*size = ((uint32_t *)prop)[1];
	return (*pa && *size) ? 0 : -1;
}

static void bus_thread(void *param, wait_result_t wr)
{
	(void)param; (void)wr;
	uint32_t pack_pa, pack_size;
	if (dt_region("WifiPack", &pack_pa, &pack_size) || dt_region("WifiDma", &dma_pa, &dma_size)) {
		kprintf("WLAN: no WifiPack/WifiDma in /chosen/memory-map (boot image without wifi.pack)\n");
		exy_wlan.err = 0x101u;
		return;
	}
	const uint32_t *pack = (const uint32_t *)ml_io_map(pack_pa, pack_size);
	dma_va = ml_io_map(dma_pa, dma_size);                     /* device mapping = uncached */
	mmc = ml_io_map(MMC1_PA, 0x1000);
	cmu = ml_io_map(CMU_PAGE_PA, 0x1000);
	gpio_rt = ml_io_map(GPIO_RT_PA, 0x1000);
	gpio_t = ml_io_map(GPIO_T_PA, 0x1000);
	bcm = (BCM_SDIO *)kalloc(sizeof(*bcm));
	exy_wlan.stage = 1;
	if (!pack || !dma_va || !mmc || !cmu || !gpio_rt || !gpio_t || !bcm || pack[0] != 0x30574657u /* 'WFW0' */) {
		exy_wlan.err = 0x100u | (pack ? (pack[0] == 0x30574657u) : 2u);
		kprintf("WLAN: setup failed (pack %x)\n", pack ? pack[0] : 0u);
		return;
	}
	uint32_t fwlen = pack[1], nvlen = pack[2];
	const uint8_t *fw = (const uint8_t *)(pack + 4), *nv = fw + fwlen;
	ZeroMem(bcm, sizeof(*bcm));
	bcm->RxHandler = wlan_rx;
	kprintf("WLAN: fw %u bytes, nvram %u, state %u bytes\n", fwlen, nvlen, (uint32_t)sizeof(*bcm));

	wlan_power(0);
	IOSleep(50);
	wlan_pins();
	wlan_power(1);
	IOSleep(200);
	exy_wlan.ciu_hz = wlan_clock();
	exy_wlan.stage = 2;
	lck_mtx_lock(bus_mtx);
	EFI_STATUS st = exy_wlan.ciu_hz ? BcmSdioAttach(bcm, (UINT32)mmc, exy_wlan.ciu_hz) : EFI_DEVICE_ERROR;
	if (!EFI_ERROR(st)) { exy_wlan.stage = 3; st = BcmSdioDownload(bcm, fw, fwlen, (const CHAR8 *)nv, nvlen); }
	if (!EFI_ERROR(st)) { exy_wlan.stage = 4; st = BcmSdioBusInit(bcm); }
	exy_wlan.chip = bcm->ChipId; exy_wlan.rev = bcm->ChipRev;
	if (EFI_ERROR(st)) {
		lck_mtx_unlock(bus_mtx);
		exy_wlan.err = (uint32_t)st;
		kprintf("WLAN: bring-up failed at stage %u: %x\n", exy_wlan.stage, (uint32_t)st);
		wlan_power(0);
		return;
	}
	{   /* the tab's own MAC (efs/wifi/.mac.info), as the DT's mac-address-wifi0; NVRAM has a placeholder */
		static const UINT8 mac[6] = { 0x38, 0x94, 0x96, 0xe8, 0x48, 0x29 };
		BcmIovarSet(bcm, "cur_etheraddr", mac, 6);
	}
	BcmIovarGet(bcm, "cur_etheraddr", (UINT8 *)exy_wlan.mac, 6);
	BcmIoctlSetInt(bcm, WLC_UP, 0);
	set_events();
	/* interrupt mode: IDMAC + transfer IRQ for big CMD53s, card interrupt for RX/events */
	bcm->Host.NowUs = now_us;
	bcm->Host.WaitIrq = wait_irq;
	bcm->SetXferIrq = set_xfer_irq;
	exynos5420_irq_register(GIC_MMC1, mmc1_irq, 0, 1u);
	BcmSdioEnableInterrupts(bcm);
	exy_wlan.stage = 5;
	lck_mtx_unlock(bus_mtx);
	exy_wlan.magic = 0x4E414C57u;   /* 'WLAN' */
	kprintf("WLAN: BCM%x rev %u up, MAC %02x:%02x:%02x:%02x:%02x:%02x, interrupt-driven\n", exy_wlan.chip, exy_wlan.rev,
	        exy_wlan.mac[0], exy_wlan.mac[1], exy_wlan.mac[2], exy_wlan.mac[3], exy_wlan.mac[4], exy_wlan.mac[5]);
	exy_wifi_ready((const uint8_t *)exy_wlan.mac);

	for (;;) {
		assert_wait_timeout((event_t)&bus_evt, THREAD_UNINT, busy ? BUSY_MS : SAFETY_MS, 1000u * NSEC_PER_USEC);
		if (isr_flags & 1u)
			clear_wait(current_thread(), THREAD_AWAKENED);
		else if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT)
			exy_wlan.timeouts++;
		exy_wlan.wakes++;
		uint32_t f = __sync_fetch_and_and(&isr_flags, ~1u);
		lck_mtx_lock(bus_mtx);
		for (uint32_t r = 0; r < DRAIN_ROUNDS && BcmSdioPoll(bcm) > 0; r++)
			;
		BOOLEAN keys = BcmWpaService(bcm);
		exy_wlan.frames = bcm->Frames; exy_wlan.errors = bcm->Errors; exy_wlan.irq_missed = bcm->Host.IrqMissed;
		lck_mtx_unlock(bus_mtx);
		if (f & 1u)
			irq_done();
		if (keys) exy_wifi_keys_installed();
		if (exy_wifi_testjoin.req == 1u) {
			thread_t jt;
			exy_wifi_testjoin.req = 4u;                          /* running */
			if (kernel_thread_start((thread_continue_t)test_join_thread, 0, &jt) == KERN_SUCCESS) thread_deallocate(jt);
			else exy_wifi_testjoin.req = 3u;
		}
	}
}

void exy_wlan_start(void)
{
	static volatile int started;
	if (!__sync_bool_compare_and_swap(&started, 0, 1))
		return;
	lck_grp_t *grp = lck_grp_alloc_init("exy_wlan", LCK_GRP_ATTR_NULL);
	bus_mtx = lck_mtx_alloc_init(grp, LCK_ATTR_NULL);
	isr_lock = lck_spin_alloc_init(grp, LCK_ATTR_NULL);
	thread_t t;
	if (!bus_mtx || !isr_lock || kernel_thread_start((thread_continue_t)bus_thread, 0, &t) != KERN_SUCCESS) {
		kprintf("WLAN: thread start failed\n");
		return;
	}
	thread_deallocate(t);
}
#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
