/*
 * chagallte Bluetooth for the nano kernel: Broadcom BCM4354 (BT part, Samsung firmware name bcm4350) on UART0, H4.
 *
 * Board (downstream gpio-chagall-3g-rev00.h + board-bluetooth-bcm4339.c): UART0 0x12C00000, GPA0(0..3) RXD/TXD/CTS/RTS
 * function 2; BT_EN GPG0(7) (power, active high, no separate reset line), BT_WAKE GPX3(2) (AP->BT, high = awake),
 * BT_HOST_WAKE GPX2(1) (BT->AP, EINT17; unused: BT_WAKE stays high, the controller never enters LPM sleep).
 * UART clock / AFC setup as the UEFI BtTest app and the Windows exynosuart/exynosbt drivers.
 *
 * Interrupt-driven: UART0 interrupt (GIC 32+51) on core 0. RX FIFO level + RX timeout move bytes from the FIFO into
 * a 32 KiB ring and notify the BSD transport (bsd/kern/n31_bt_bsd.c: /dev/uart.bluetooth, /dev/cu.bluetooth,
 * kern_control com.apple.uart.bluetooth) and any sleeping reader. TX fills the FIFO and sleeps on the TX-level
 * interrupt when it is full. No timers, no polling.
 *
 * Bring-up (thread, boot-arg exy_bt=1): power cycle, HCI_Reset, Read_Local_Name, Download_Minidriver + the .hcd
 * patch (/chosen/memory-map "BtPatch", placed by mkxnu5420_nano.py --bt-hcd), HCI_Reset, Read_Local_Version,
 * Write_BD_ADDR, Read_BD_ADDR. The controller is then left patched at 115200 baud for userspace (BlueTool /
 * bluetoothd). /dev/btreset does NOT power-cycle it afterwards (that would drop the patch).
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <kern/locks.h>
#include "pe_exynos5420_GIC.h"
extern uint64_t mach_absolute_time(void);   /* no prototype in pexpert: implicit int truncated it */
extern boolean_t PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);

extern void IOSleep(unsigned int ms);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern wait_result_t assert_wait_timeout(event_t event, wait_interrupt_t interruptible,
                                         uint32_t interval, uint32_t scale_factor);
extern wait_result_t thread_block(thread_continue_t continuation);
extern kern_return_t thread_wakeup_prim(event_t event, boolean_t one_thread, wait_result_t result);
extern kern_return_t clear_wait(thread_t thread, wait_result_t result);
extern thread_t current_thread(void);

#define UART0_PA     0x12C00000u
#define CMU_TOP_PA   0x10020000u
#define GPIO_LB_PA   0x14000000u      /* GPG0 at +0x080 */
#define GPIO_A_PA    0x14010000u      /* GPA0 at +0x000 */
#define GPX_PA       0x13400000u      /* GPX2 +0xC40, GPX3 +0xC60 */
#define GIC_UART0    (32u + 51u)

#define ULCON    0x00u
#define UCON     0x04u
#define UFCON    0x08u
#define UMCON    0x0Cu
#define UTRSTAT  0x10u
#define UERSTAT  0x14u
#define UFSTAT   0x18u
#define UMSTAT   0x1Cu
#define UTXH     0x20u
#define URXH     0x24u
#define UBRDIV   0x28u
#define UFRACVAL 0x2Cu
#define UINTP    0x30u
#define UINTM    0x38u
#define INT_RX   1u
#define INT_ERR  2u
#define INT_TX   4u
#define INT_MDM  8u

#define RING_SZ   32768u
#define RING_MASK (RING_SZ - 1u)

#define R32(a)     (*(volatile uint32_t *)(a))
#define W32(a, v)  (*(volatile uint32_t *)(a) = (v))

struct exy_bt_state {
	uint32_t magic, stage, err, sclk, baud;
	uint32_t irqs, rx_bytes, tx_bytes, overruns, rx_drop, tx_waits, hci_ver, lmp_subver, patch_records;
	uint8_t bdaddr[6], pad[2];
	char name[32];
	uint32_t step, last_op, reads, read_timeouts, waits, last_wr, lpo;
};
volatile struct exy_bt_state exy_bt;           /* cpu1mon: mon.py sym exy_bt */

static uintptr_t uart, cmu, gpio_lb, gpio_a, gpx;
static lck_spin_t *isr_lock;
static uint8_t ring[RING_SZ];
static volatile uint32_t rx_head, rx_tail;     /* producer: ISR (tail); consumer: one thread at a time (head) */
uint32_t exy_bt_rx_evt, exy_bt_tx_evt;
#define rx_evt exy_bt_rx_evt
#define tx_evt exy_bt_tx_evt
static void (*rx_cb)(void);
static volatile int online;                    /* patched and handed to the BSD transport */

/* ---- GPIO ---- */
static void gpio_out(uintptr_t bank, uint32_t pin, int val)
{
	boolean_t ie = ml_set_interrupts_enabled(FALSE);
	W32(bank + 0x4u, val ? (R32(bank + 0x4u) | (1u << pin)) : (R32(bank + 0x4u) & ~(1u << pin)));
	W32(bank + 0x0u, (R32(bank + 0x0u) & ~(0xFu << (pin * 4))) | (1u << (pin * 4)));
	ml_set_interrupts_enabled(ie);
}
static void bt_en(int on)   { gpio_out(gpio_lb + 0x080u, 7, on); }
static void bt_wake(int on) { gpio_out(gpx + 0xC60u, 2, on); }

/* ---- UART0 ---- */
static const uint16_t pll_con0[8] = { 0, 0x120, 0x128, 0x180, 0x160, 0x150, 0x130, 0x140 };

static uint32_t pll_hz(uint32_t con)
{
	uint32_t p = (con >> 8) & 0x3Fu;
	return p ? (uint32_t)((24000000ull * ((con >> 16) & 0x3FFu)) / ((uint64_t)p << (con & 7u))) : 0u;
}

/* sclk_uart0 from UART2's (console) parent, divided to <= 150 MHz, as exynosuart */
static uint32_t uart_clock(void)
{
	uint32_t src = R32(cmu + 0x250u), mux = (src >> 12) & 7u;
	uint32_t parent = mux == 0 ? 24000000u : (pll_con0[mux] ? pll_hz(R32(cmu + pll_con0[mux])) : 0u);
	uint32_t div = 3u;
	if (!parent) return 0;
	if (parent / (div + 1u) > 150000000u) div = parent / 150000000u;
	W32(cmu + 0x250u, (src & ~(7u << 4)) | (mux << 4));
	W32(cmu + 0x558u, (R32(cmu + 0x558u) & ~(0xFu << 8)) | (div << 8));
	W32(cmu + 0x850u, R32(cmu + 0x850u) | 1u);
	W32(cmu + 0x950u, R32(cmu + 0x950u) | 1u);
	return parent / (div + 1u);
}

void n31_bt_uart_set_baud(uint32_t baud)
{
	if (!uart || !exy_bt.sclk || !baud) return;
	uint32_t s = (exy_bt.sclk + baud / 2u) / baud;           /* sixteenths of a bit */
	/* let the TX FIFO and shifter empty first (bounded: 256 bytes at 115200 = 22 ms) */
	for (uint32_t i = 0; i < 5000u && !(R32(uart + UTRSTAT) & 4u); i++) {
		uint64_t end = mach_absolute_time() + 240u;
		while (mach_absolute_time() < end) ;
	}
	W32(uart + UBRDIV, s / 16u - 1u);
	W32(uart + UFRACVAL, s % 16u);
	exy_bt.baud = baud;
}

static int uart_afc = 1;                       /* hardware RTS/CTS; try 3 runs without it (diagnostics) */
static void uart_init(uint32_t baud)
{
	for (uint32_t pin = 0; pin < 4; pin++) {                 /* GPA0(0..3) function 2, no pull */
		W32(gpio_a + 0x0u, (R32(gpio_a + 0x0u) & ~(0xFu << (pin * 4))) | (2u << (pin * 4)));
		W32(gpio_a + 0x8u, R32(gpio_a + 0x8u) & ~(3u << (pin * 2)));
	}
	W32(uart + UINTM, 0xFu);
	W32(uart + UFCON, 0x7u | (0u << 4) | (1u << 8));        /* FIFOs on + reset; RX trigger 32 B, TX trigger 32 B */
	W32(uart + ULCON, 0x3u);                                 /* 8N1 */
	/* RX/TX interrupt mode, RX error int, RX timeout (32 frames), level-triggered RX/TX */
	W32(uart + UCON, 1u | (1u << 2) | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (3u << 12));
	n31_bt_uart_set_baud(baud);
	W32(uart + UMCON, uart_afc ? ((1u << 4) | (3u << 5)) : 1u);   /* AFC, or nRTS asserted by hand */
	W32(uart + UINTP, 0xFu);
}

static void rx_fifo_drain(void)
{
	uint32_t st;
	while ((st = R32(uart + UFSTAT)) & 0x1FFu) {
		uint32_t n = (st & 0x100u) ? 256u : (st & 0xFFu);
		while (n--) {
			uint8_t c = (uint8_t)R32(uart + URXH);
			uint32_t t = rx_tail, nt = (t + 1u) & RING_MASK;
			if (nt == rx_head) { exy_bt.rx_drop++; continue; }
			ring[t] = c;
			__asm__ volatile("dmb ish" ::: "memory");
			rx_tail = nt;
			exy_bt.rx_bytes++;
		}
	}
}

static void uart0_irq(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	uint32_t p = R32(uart + UINTP), m;
	if (!p) return;
	exy_bt.irqs++;
	lck_spin_lock(isr_lock);
	if (p & INT_ERR) {
		if (R32(uart + UERSTAT) & 1u) exy_bt.overruns++;
	}
	if (p & (INT_RX | INT_ERR)) rx_fifo_drain();
	if (p & INT_TX) {                                        /* TX below trigger: mask it again, wake the writer */
		m = R32(uart + UINTM);
		W32(uart + UINTM, m | INT_TX);
	}
	W32(uart + UINTP, p);
	lck_spin_unlock(isr_lock);
	if (p & INT_TX) thread_wakeup_prim((event_t)&tx_evt, FALSE, THREAD_AWAKENED);
	if (p & (INT_RX | INT_ERR)) {
		thread_wakeup_prim((event_t)&rx_evt, FALSE, THREAD_AWAKENED);
		if (online && rx_cb) rx_cb();
	}
}

uint32_t n31_bt_uart_read_nb(uint8_t *buf, uint32_t max)
{
	uint32_t n = 0, h = rx_head;
	while (n < max && h != rx_tail) {
		buf[n++] = ring[h];
		h = (h + 1u) & RING_MASK;
	}
	__asm__ volatile("dmb ish" ::: "memory");
	rx_head = h;
	return n;
}

static void rx_purge(void)
{
	boolean_t ie = ml_set_interrupts_enabled(FALSE);
	lck_spin_lock(isr_lock);
	rx_fifo_drain();
	rx_head = rx_tail;
	lck_spin_unlock(isr_lock);
	ml_set_interrupts_enabled(ie);
}

void n31_bt_uart_write(const uint8_t *buf, uint32_t len)
{
	if (!uart) return;
	for (uint32_t i = 0; i < len; ) {
		uint32_t st = R32(uart + UFSTAT);
		if (!(st & (1u << 24))) {                            /* TX FIFO not full */
			uint32_t room = 256u - ((st >> 16) & 0xFFu);
			while (room-- && i < len) W32(uart + UTXH, buf[i++]);
			continue;
		}
		exy_bt.tx_waits++;
		if (!ml_get_interrupts_enabled()) {                  /* cannot sleep: wait a character time */
			uint64_t end = mach_absolute_time() + 24u * 100u;
			while (mach_absolute_time() < end) ;
			continue;
		}
		/* sleep until the FIFO falls below the TX trigger (the interrupt masks itself again) */
		assert_wait_timeout((event_t)&tx_evt, THREAD_UNINT, 50u, 1000u * NSEC_PER_USEC);
		boolean_t ie = ml_set_interrupts_enabled(FALSE);
		lck_spin_lock(isr_lock);
		W32(uart + UINTP, INT_TX);
		W32(uart + UINTM, R32(uart + UINTM) & ~INT_TX);
		lck_spin_unlock(isr_lock);
		ml_set_interrupts_enabled(ie);
		thread_block(THREAD_CONTINUE_NULL);
	}
	exy_bt.tx_bytes += len;
}

/* blocking read of exactly len bytes, sleeping on the RX interrupt; 0 on success */
static int uart_read(uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
	uint64_t deadline = mach_absolute_time() + (uint64_t)timeout_ms * 24000u;
	uint32_t got = 0;
	exy_bt.reads++;
	while (got < len) {
		got += n31_bt_uart_read_nb(buf + got, len - got);
		if (got == len) break;
		uint64_t now = mach_absolute_time();
		if (now >= deadline) { exy_bt.read_timeouts++; return -1; }
		uint32_t left_ms = (uint32_t)((deadline - now) / 24000u) + 1u;
		if (left_ms > timeout_ms + 1u) left_ms = timeout_ms + 1u;
		assert_wait_timeout((event_t)&rx_evt, THREAD_UNINT, left_ms, 1000u * NSEC_PER_USEC);
		if (rx_head != rx_tail) { clear_wait(current_thread(), THREAD_AWAKENED); continue; }
		exy_bt.waits++;
		exy_bt.last_wr = (uint32_t)thread_block(THREAD_CONTINUE_NULL);
	}
	return 0;
}

/* ---- HCI (bring-up only, before the BSD transport is online) ---- */
static int hci_cmd(uint16_t op, const uint8_t *p, uint8_t plen, uint8_t *out, uint32_t outsz, uint32_t *outlen)
{
	uint8_t cmd[4 + 255], hdr[3], ev[255];
	exy_bt.last_op = op;
	cmd[0] = 0x01; cmd[1] = (uint8_t)op; cmd[2] = (uint8_t)(op >> 8); cmd[3] = plen;
	for (uint32_t i = 0; i < plen; i++) cmd[4 + i] = p[i];
	n31_bt_uart_write(cmd, 4u + plen);
	for (int tries = 0; tries < 8; tries++) {
		if (uart_read(hdr, 3, 2000)) return -1;
		if (hdr[0] != 0x04) return -2;
		if (hdr[2] && uart_read(ev, hdr[2], 2000)) return -1;
		if (hdr[1] == 0x0E && hdr[2] >= 3 && (ev[1] | (ev[2] << 8)) == op) {
			if (out) {
				uint32_t n = hdr[2] - 3u;
				if (n > outsz) n = outsz;
				for (uint32_t i = 0; i < n; i++) out[i] = ev[3 + i];
				*outlen = n;
			}
			return (hdr[2] > 3 && ev[3]) ? -3 : 0;
		}
		if (hdr[1] == 0x0F && hdr[2] >= 4 && (ev[2] | (ev[3] << 8)) == op && ev[0]) return -3;
	}
	return -4;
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

static int download_patch(const uint8_t *hcd, uint32_t size)
{
	int r = hci_cmd(0xFC2E, 0, 0, 0, 0, 0);                  /* Download_Minidriver */
	uint32_t recs = 0;
	if (r) return r;
	IOSleep(50);
	for (uint32_t off = 0; off + 3u <= size; ) {
		uint16_t op = (uint16_t)(hcd[off] | (hcd[off + 1] << 8));
		uint8_t len = hcd[off + 2];
		if (off + 3u + len > size) break;
		r = hci_cmd(op, hcd + off + 3, len, 0, 0, 0);
		if (r) { kprintf("BT: patch record %u (op %04x at %u) failed %d\n", recs, op, off, r); break; }
		recs++;
		off += 3u + len;
	}
	exy_bt.patch_records = recs;
	IOSleep(250);                                            /* Launch_RAM: the patch boots at 115200 */
	return r;
}

static void bt_thread(void *param, wait_result_t wr)
{
	(void)param; (void)wr;
	uint8_t out[255];
	uint32_t ol = 0, hcd_pa = 0, hcd_size = 0;
	const uint8_t *hcd = 0;
	int r = -1;

	{   /* BCM4354 combo: BT shares the chip PMU/clocks with WLAN; with exy_wifi=1 let WLAN finish bring-up first */
		extern volatile uint32_t exy_wlan[];                 /* struct exy_wlan_state: [0] magic, [1] stage */
		uint32_t wf = 0;
		if (PE_parse_boot_argn("exy_wifi", &wf, sizeof(wf)) && wf) {
			for (int i = 0; i < 300 && exy_wlan[0] != 0x4E414C57u && !exy_wlan[2]; i++)
				IOSleep(100);
			kprintf("BT: WLAN stage %u err %x before BT power-up\n", exy_wlan[1], exy_wlan[2]);
		}
	}
	{   /* the controller boots from the S2MPS11 BT 32 kHz LPO clock: switch it on (done by the DVFS tick thread) */
		extern volatile uint32_t exy_pmic_req, exy_pmic_req_val;
		exy_pmic_req = 1u;
		uint64_t lpo_dl = mach_absolute_time() + 60ull * 24000000ull;   /* the 1 Hz platform tick starts ~20 s into boot */
		while (exy_pmic_req == 1u && mach_absolute_time() < lpo_dl) {
			assert_wait_timeout((event_t)&exy_pmic_req, THREAD_UNINT, 1000u, 1000u * NSEC_PER_USEC);
			if (exy_pmic_req != 1u) { clear_wait(current_thread(), THREAD_AWAKENED); break; }
			thread_block(THREAD_CONTINUE_NULL);
		}
		exy_bt.lpo = exy_pmic_req;
		kprintf("BT: 32k LPO: RTC_CTRL was %02x, request %u\n", exy_pmic_req_val, exy_pmic_req);
		IOSleep(10);
	}
	exy_bt.sclk = uart_clock();
	exy_bt.stage = 1;
	if (!exy_bt.sclk) { exy_bt.err = 0x101; kprintf("BT: no UART0 clock\n"); return; }
	if (!dt_region("BtPatch", &hcd_pa, &hcd_size)) hcd = (const uint8_t *)ml_io_map(hcd_pa, hcd_size);
	exynos5420_irq_register(GIC_UART0, uart0_irq, 0, 1u);

	for (int t = 0; t < 3 && r; t++) {                      /* power cycle; ROM signals ready via CTS */
		exy_bt.step = 10u + (uint32_t)t * 10u;
		uart_afc = (t < 2);
		bt_wake(0);
		bt_en(0);
		IOSleep(100);
		exy_bt.step++;
		uart_init(115200u);
		exy_bt.step++;
		bt_en(1);
		bt_wake(1);
		IOSleep(100u + (uint32_t)t * 450u);
		exy_bt.step++;
		rx_purge();
		exy_bt.step++;
		{
			boolean_t ie = ml_set_interrupts_enabled(FALSE);
			lck_spin_lock(isr_lock);
			W32(uart + UINTM, INT_TX | INT_MDM);             /* RX + error interrupts on */
			lck_spin_unlock(isr_lock);
			ml_set_interrupts_enabled(ie);
		}
		exy_bt.step++;
		r = hci_cmd(0x0C03, 0, 0, 0, 0, 0);                  /* HCI_Reset */
		exy_bt.step++;
		kprintf("BT: power on try %d (afc %d): HCI_Reset %d (UMSTAT %x UFSTAT %x irqs %u rx %u, GPA0 %02x GPG0 %02x GPX3 %02x)\n",
		        t + 1, uart_afc, r, R32(uart + UMSTAT), R32(uart + UFSTAT), exy_bt.irqs, exy_bt.rx_bytes,
		        R32(gpio_a + 4u) & 0xFFu, R32(gpio_lb + 0x84u) & 0xFFu, R32(gpx + 0xC64u) & 0xFFu);
	}
	if (r) { exy_bt.err = 0x200u | (uint32_t)(-r); bt_en(0); return; }
	exy_bt.stage = 2;
	if (!hci_cmd(0x0C14, 0, 0, out, sizeof(out), &ol) && ol > 1) {   /* Read_Local_Name */
		uint32_t i;
		for (i = 0; i < sizeof(exy_bt.name) - 1u && i + 1u < ol && out[1 + i]; i++) exy_bt.name[i] = (char)out[1 + i];
		exy_bt.name[i] = 0;
	}
	kprintf("BT: controller \"%s\"\n", (const char *)exy_bt.name);
	if (hcd) {
		exy_bt.stage = 3;
		r = download_patch(hcd, hcd_size);
		kprintf("BT: patch %u bytes, %u records: %d\n", hcd_size, exy_bt.patch_records, r);
		n31_bt_uart_set_baud(115200u);
		rx_purge();
		r = hci_cmd(0x0C03, 0, 0, 0, 0, 0);
		if (r) { exy_bt.err = 0x300u | (uint32_t)(-r); kprintf("BT: HCI_Reset after patch %d\n", r); return; }
	} else
		kprintf("BT: no BtPatch in /chosen/memory-map, running the ROM firmware\n");
	exy_bt.stage = 4;
	if (!hci_cmd(0x1001, 0, 0, out, sizeof(out), &ol) && ol >= 9) {  /* Read_Local_Version */
		exy_bt.hci_ver = out[1] | ((uint32_t)(out[2] | (out[3] << 8)) << 8);
		exy_bt.lmp_subver = out[7] | (out[8] << 8);
	}
	{   /* Samsung stores the BD_ADDR in efs; use the Wi-Fi MAC + 1 (38:94:96:e8:48:2a), little-endian on the wire */
		static const uint8_t a[6] = { 0x2a, 0x48, 0xe8, 0x96, 0x94, 0x38 };
		hci_cmd(0xFC01, a, 6, 0, 0, 0);                      /* Broadcom Write_BD_ADDR */
	}
	if (!hci_cmd(0x1009, 0, 0, out, sizeof(out), &ol) && ol >= 7)
		for (int i = 0; i < 6; i++) exy_bt.bdaddr[i] = out[6 - i];
	rx_purge();
	exy_bt.stage = 5;
	exy_bt.magic = 0x54424558u;                              /* 'EXBT' */
	online = 1;
	kprintf("BT: \"%s\" HCI %x LMP subver %04x, BD_ADDR %02x:%02x:%02x:%02x:%02x:%02x, 115200 baud, interrupt-driven\n",
	        (const char *)exy_bt.name, exy_bt.hci_ver, exy_bt.lmp_subver, exy_bt.bdaddr[0], exy_bt.bdaddr[1],
	        exy_bt.bdaddr[2], exy_bt.bdaddr[3], exy_bt.bdaddr[4], exy_bt.bdaddr[5]);
}

/* ---- interface for bsd/kern/n31_bt_bsd.c ---- */
void exy_bt_set_rx_cb(void (*cb)(void)) { rx_cb = cb; }
int  n31_bt_is_present(void) { return 1; }
int  n31_bt_is_online(void) { return online; }
void n31_bt_ensure_power(void) { }                           /* powered and patched by bt_thread */
void n31_bt_set_wake(int awake) { if (gpx && awake) bt_wake(1); }   /* stays awake: no LPM */
void n31_bt_set_reset(int hold)
{
	/* no reset line on chagall; a BT_EN power cycle would drop the kernel-loaded patch */
	(void)hold;
}

void exy_bt_start(void)
{
	static volatile int started;
	thread_t t;
	if (!__sync_bool_compare_and_swap(&started, 0, 1))
		return;
	uart = ml_io_map(UART0_PA, 0x1000);
	cmu = ml_io_map(CMU_TOP_PA, 0x1000);
	gpio_lb = ml_io_map(GPIO_LB_PA, 0x1000);
	gpio_a = ml_io_map(GPIO_A_PA, 0x1000);
	gpx = ml_io_map(GPX_PA, 0x1000);
	isr_lock = lck_spin_alloc_init(lck_grp_alloc_init("exy_bt", LCK_GRP_ATTR_NULL), LCK_ATTR_NULL);
	if (!uart || !cmu || !gpio_lb || !gpio_a || !gpx || !isr_lock ||
	    kernel_thread_start((thread_continue_t)bt_thread, 0, &t) != KERN_SUCCESS) {
		kprintf("BT: start failed\n");
		return;
	}
	thread_deallocate(t);
}
#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
