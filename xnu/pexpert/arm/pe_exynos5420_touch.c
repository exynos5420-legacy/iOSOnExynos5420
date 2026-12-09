/*
 * chagallte touchscreen for the nano kernel: Synaptics DSX (RMI4) at I2C0 address 0x20, ATTN on GPX1(6),
 * supplies S2MPS11 LDO24 (3.3 V) + LDO32 (1.9 V). Port of xnushim5420/touch.c.
 *
 * exy_touch_tick() runs once a second from lightning_bolt, the same thread as exy_dvfs_tick(), so the
 * PMIC (HSI2C7) is never used concurrently: it powers the controller and probes RMI4 once, then starts
 * a 100 Hz poll thread that only uses I2C0 (touch-exclusive). Finger 0 goes into the native HID touch
 * service through n31_touch_inject() in panel pixels (2560x1600).
 *
 * exy_touch_fake keeps the iOS 9 layout so cpu1mon's `mon.py tap/swipe` work: write f[]/count, then
 * bump seq. Keys (active low: Home GPX0(5), Power GPX2(2), Vol+ GPX0(2), Vol- GPX0(3), plus
 * exy_touch_fake.buttons bits 0..3 from `mon.py key`) are polled by the same thread and handed to the
 * HID service through n31_pmu_poll_button() as consumer-page usages.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <kern/thread.h>

extern void delay(int usec);
extern void IOSleep(unsigned int milliseconds);
extern int exy_pmic_rd(uint8_t reg, uint8_t *v);
extern int exy_pmic_wr(uint8_t reg, uint8_t v);
extern int exy_pmic_ensure(void);
extern int n31_display_is_on(void);
extern void n31_touch_inject(uint16_t x, uint16_t y, uint32_t down);
extern void exy_hid_kick(void);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);

#define trd(a)       (*(volatile uint32_t *)(a))
#define twr(a, v)    (*(volatile uint32_t *)(a) = (v))

#define I2C0_PA       0x12C60000u
#define IICCON        0x00u
#define IICSTAT       0x04u
#define IICDS         0x0Cu
#define IICLC         0x10u
#define GPIO_B_PA     0x14010000u
#define GPB3CON       0xC0u
#define GPB3PUD       0xC8u
#define CMU_PA        0x10020000u
#define GATE_IP_PERIC 0x950u       /* bit 6: I2C0 */
#define SYSREG_PA     0x10050000u
#define SYS_I2C_CFG   0x234u       /* bit n = 1: channel n on HSI2C; 0: legacy s3c I2C */
#define GPX_PA        0x13400000u
#define GPX0CON       0xC00u
#define GPX1CON       0xC20u
#define GPX1DAT       0xC24u
#define GPX2CON       0xC40u
/* EINT (alive GPX bank): EXT_INT4n_{CON,MASK,PEND} for GPX0..3 (n = 0..3) */
#define EINT_CON(n)   (0xE00u + 4u * (n))   /* 4 bits/pin: 0 low, 1 high, 2 fall, 3 rise, 4 both */
#define EINT_MASK(n)  (0xF00u + 4u * (n))
#define EINT_PEND(n)  (0xF40u + 4u * (n))   /* write 1 to clear */
/* Interrupt combiner: groups 0..31 -> GIC SPI 0..31; 4 groups per 0x10 block, 8 bits per group */
#define COMBINER_PA   0x10440000u
#define COMB_ENSET(g) (0x10u * ((g) / 4u) + 0x0u)
#define COMB_BIT(g, b) (1u << (8u * ((g) % 4u) + (b)))
/* GIC IDs (32 + SPI) of the EINT lines used here (downstream irqs-exynos5.h) */
#define GIC_EINT2_3   (32u + 25u)  /* combiner 25: EINT2 (vol+ GPX0[2]) bit0, EINT3 (vol- GPX0[3]) bit1 */
#define GIC_EINT5     (32u + 26u)  /* combiner 26 bit1: EINT5 (home GPX0[5]) */
#define GIC_EINT14    (32u + 31u)  /* combiner 31 bit0: EINT14 = touch ATTN GPX1[6] (board-chagall-input.c) */
#define GIC_EINT16_31 (32u + 32u)  /* direct SPI 32: EINT18 = power GPX2[2] */
#define TS_ADDR       0x20u
#define S2MPS11_L24CTRL 0x54u
#define S2MPS11_L32CTRL 0x5Cu
#define TS_W          2560u
#define TS_H          1600u
#define NF            5u

/* IICCON: ACK enable(7) | Tx clk /512 (6) | IRQ enable(5) | pending(4) | prescaler(3:0) */
#define IICCON_SLOW  ((1u << 7) | (1u << 6) | (1u << 5) | 1u)    /* ~65 kHz */
#define IICCON_FAST  ((1u << 7) | (1u << 5) | 15u)              /* ~258 kHz */
static uint32_t iiccon_base = IICCON_SLOW;
static uintptr_t i2c0, gpiob, cmu, sysreg, gpx;

static int i2c_wait(void)
{
	for (uint32_t i = 0; i < 20000u; i++) {
		if (trd(i2c0 + IICCON) & (1u << 4))
			return 0;
		delay(1);
	}
	return -1;
}

static void i2c_stop(uint32_t mode)
{
	twr(i2c0 + IICSTAT, mode);
	twr(i2c0 + IICCON, iiccon_base);
	for (uint32_t i = 0; i < 1000u && (trd(i2c0 + IICSTAT) & (1u << 5)); i++)
		delay(1);
}

/* write `wn` bytes, then (optionally) repeated-start and read `rn` bytes */
static int i2c_xfer(uint8_t addr, const uint8_t *w, uint32_t wn, uint8_t *r, uint32_t rn)
{
	if (wn) {
		twr(i2c0 + IICCON, iiccon_base);
		twr(i2c0 + IICSTAT, 0xD0u);
		twr(i2c0 + IICDS, (uint32_t)addr << 1);
		twr(i2c0 + IICSTAT, 0xF0u);
		if (i2c_wait()) { i2c_stop(0xD0u); return -1; }
		if (trd(i2c0 + IICSTAT) & 1u) { i2c_stop(0xD0u); return -2; }
		for (uint32_t i = 0; i < wn; i++) {
			twr(i2c0 + IICDS, w[i]);
			twr(i2c0 + IICCON, iiccon_base);
			if (i2c_wait()) { i2c_stop(0xD0u); return -3; }
			if (trd(i2c0 + IICSTAT) & 1u) { i2c_stop(0xD0u); return -4; }
		}
		if (!rn) { i2c_stop(0xD0u); return 0; }
	}
	twr(i2c0 + IICSTAT, 0x90u);
	twr(i2c0 + IICDS, ((uint32_t)addr << 1) | 1u);
	twr(i2c0 + IICSTAT, 0xB0u);
	twr(i2c0 + IICCON, iiccon_base);
	if (i2c_wait()) { i2c_stop(0x90u); return -5; }
	if (trd(i2c0 + IICSTAT) & 1u) { i2c_stop(0x90u); return -6; }
	for (uint32_t i = 0; i < rn; i++) {
		uint32_t con = iiccon_base;
		if (i == rn - 1u)
			con &= ~(1u << 7);         /* NACK the last byte */
		twr(i2c0 + IICCON, con);
		if (i2c_wait()) { i2c_stop(0x90u); return -7; }
		r[i] = (uint8_t)trd(i2c0 + IICDS);
	}
	i2c_stop(0x90u);
	return 0;
}

static int i2c0_init(void)
{
	i2c0 = ml_io_map(I2C0_PA, 0x1000);
	gpiob = ml_io_map(GPIO_B_PA, 0x1000);
	cmu = ml_io_map(CMU_PA, 0x1000);
	sysreg = ml_io_map(SYSREG_PA, 0x1000);
	gpx = ml_io_map(GPX_PA, 0x1000);
	if (!i2c0 || !gpiob || !cmu || !sysreg)
		return -1;
	twr(sysreg + SYS_I2C_CFG, trd(sysreg + SYS_I2C_CFG) & ~1u);
	twr(cmu + GATE_IP_PERIC, trd(cmu + GATE_IP_PERIC) | (1u << 6));
	twr(gpiob + GPB3CON, (trd(gpiob + GPB3CON) & ~0xFFu) | 0x22u);   /* GPB3[0]=SDA, [1]=SCL */
	twr(gpiob + GPB3PUD, (trd(gpiob + GPB3PUD) & ~0xFu) | 0xFu);
	twr(i2c0 + IICLC, 0);
	twr(i2c0 + IICCON, iiccon_base);
	twr(i2c0 + IICSTAT, 0x10u);
	return 0;
}

static void ldo_on(const char *name, uint8_t reg, uint8_t val)
{
	uint8_t before = 0xEE, after = 0xEE;
	int r1 = exy_pmic_rd(reg, &before);
	int r2 = exy_pmic_wr(reg, val);
	int r3 = exy_pmic_rd(reg, &after);
	kprintf("EXYTOUCH: %s %02x->%02x r=%d,%d,%d\n", name, before, after, r1, r2, r3);
}

/* ---- RMI4 ---- */
struct exy_finger { uint8_t id, down; uint16_t x, y, pad; };
struct exy_touch_state { uint32_t seq, chip, buttons, count; struct exy_finger f[NF]; };
volatile struct exy_touch_state exy_touch_fake __attribute__((aligned(64)));
struct { uint32_t magic, ready, polls, reads, errs, injects, x, y, down, raw_x, raw_y, keys; } exy_touch;
static int touch_ok;

static uint8_t f01_data, f01_ctrl, f12_q, f12_c, f12_d;
static uint32_t f12_d1_off, f12_d1_size = 8u * NF, max_x = TS_W - 1u, max_y = TS_H - 1u;

static int rmi_read(uint8_t reg, uint8_t *b, uint32_t n) { return i2c_xfer(TS_ADDR, &reg, 1, b, n); }
static int rmi_write1(uint8_t reg, uint8_t v) { uint8_t w[2] = { reg, v }; return i2c_xfer(TS_ADDR, w, 2, 0, 0); }

/* RMI4 register descriptor at qaddr: offset + size of register `want`, or <0 if absent */
static int rmi_desc_find(uint8_t qaddr, uint32_t want, uint32_t *off, uint32_t *size)
{
	uint8_t psz = 0, pb[16], sb[96];
	if (rmi_read(qaddr, &psz, 1) || !psz || psz > sizeof(pb)) return -2;
	if (rmi_read(qaddr + 1u, pb, psz)) return -3;
	uint32_t po = 1, ssz = pb[0];
	if (!pb[0]) { po = 3; ssz = pb[1] | (uint32_t)pb[2] << 8; }
	if (!ssz || ssz > sizeof(sb) || rmi_read(qaddr + 2u, sb, ssz)) return -4;
	uint32_t so = 0, acc = 0;
	for (uint32_t r = 0; r < (psz - po) * 8u && so < ssz; r++) {
		if (!(pb[po + r / 8u] & (1u << (r % 8u)))) continue;
		uint32_t sz = sb[so];
		if (!sz) {
			sz = sb[so + 1u] | (uint32_t)sb[so + 2u] << 8; so += 3u;
			if (!sz) { sz = sb[so] | (uint32_t)sb[so + 1u] << 8 | (uint32_t)sb[so + 2u] << 16 | (uint32_t)sb[so + 3u] << 24; so += 4u; }
		} else
			so++;
		while (so < ssz && (sb[so++] & 0x80u)) ;
		if (r == want) { *off = acc; *size = sz; return 0; }
		acc += sz;
	}
	return -1;
}

static int f12_setup(void)
{
	uint8_t b[4];
	uint32_t off = 0, sz = 0;
	int r = rmi_desc_find(f12_q + 1u, 8u, &off, &sz);            /* ctrl8: sensor max x/y */
	if (!r && !rmi_read(f12_c + off, b, 4)) {
		uint32_t mx = b[0] | (uint32_t)b[1] << 8, my = b[2] | (uint32_t)b[3] << 8;
		if (mx > 100u && my > 100u) { max_x = mx; max_y = my; }
	}
	r = rmi_desc_find(f12_q + 7u, 1u, &off, &sz);                /* data1: finger objects */
	if (!r) { f12_d1_off = off; if (sz && sz < f12_d1_size) f12_d1_size = sz; }
	uint8_t c0 = 0;
	rmi_read(f01_ctrl, &c0, 1);
	int w = rmi_write1(f01_ctrl, (uint8_t)((c0 & ~3u) | 0x84u));  /* nosleep + configured, normal mode */
	if (gpx) twr(gpx + GPX1CON, trd(gpx + GPX1CON) & ~(0xFu << 24));   /* ATTN GPX1(6) input */
	iiccon_base = IICCON_FAST;
	uint8_t st = 0;
	if (rmi_read(f01_data, &st, 1)) iiccon_base = IICCON_SLOW;
	kprintf("EXYTOUCH: f12 max %ux%u data1 +%u/%u ctrl0 %02x w=%d status %02x i2c %s\n", max_x, max_y,
	        f12_d1_off, f12_d1_size, c0, w, st, iiccon_base == IICCON_FAST ? "fast" : "slow");
	return 0;
}

static int touch_probe(void)
{
	if (i2c0_init()) return -1;
	if (exy_pmic_ensure()) { kprintf("EXYTOUCH: pmic not available\n"); return -2; }
	ldo_on("ldo24", S2MPS11_L24CTRL, 0xC0u | 50u);   /* 3.3 V */
	ldo_on("ldo32", S2MPS11_L32CTRL, 0xC0u | 22u);   /* 1.9 V */
	delay(200000);                                     /* RMI4 startup */
	uint8_t sel[2] = { 0xFFu, 0x00u };                 /* page 0 */
	int r = i2c_xfer(TS_ADDR, sel, 2, 0, 0);
	int have01 = 0, have12 = 0;
	for (uint32_t a = 0xE9u; a >= 0x0Au; a -= 6u) {
		uint8_t reg = (uint8_t)a, e[6] = {0};
		r = i2c_xfer(TS_ADDR, &reg, 1, e, 6);
		if (r || !e[5] || e[5] == 0xFFu) break;
		kprintf("EXYTOUCH: pdt %02x = %02x %02x %02x %02x %02x F%02x\n", a, e[0], e[1], e[2], e[3], e[4], e[5]);
		if (e[5] == 0x01u) { f01_ctrl = e[2]; f01_data = e[3]; have01 = 1; }
		if (e[5] == 0x12u) { f12_q = e[0]; f12_c = e[2]; f12_d = e[3]; have12 = 1; }
	}
	if (!have01 || !have12) { kprintf("EXYTOUCH: RMI4 F01/F12 missing (r=%d)\n", r); return -3; }
	return f12_setup();
}

/* ---- polling ---- */
static uint16_t cur_x, cur_y;
static uint32_t cur_down, fake_seq;

static void report(uint32_t down, uint32_t x, uint32_t y)
{
	if (x >= TS_W) x = TS_W - 1u;
	if (y >= TS_H) y = TS_H - 1u;
	int moved = down && (x != cur_x || y != cur_y);
	if (down == cur_down && !moved)
		return;              /* HID no longer times contacts out (lift comes from the controller) */
	if (down) { cur_x = (uint16_t)x; cur_y = (uint16_t)y; }
	cur_down = down;
	n31_touch_inject(cur_x, cur_y, down);
	exy_touch.injects++; exy_touch.x = cur_x; exy_touch.y = cur_y; exy_touch.down = down;
	if (exy_touch.injects <= 20u)
		kprintf("EXYTOUCH: %s %u,%u\n", down ? "down" : "up", cur_x, cur_y);
}

static void touch_poll_once(void)
{
	exy_touch.polls++;
	/* fake input from cpu1mon wins while it changes */
	uint32_t fs = exy_touch_fake.seq;
	if (fs && fs != fake_seq) {
		fake_seq = fs;
		report(exy_touch_fake.count && exy_touch_fake.f[0].down, exy_touch_fake.f[0].x, exy_touch_fake.f[0].y);
		return;
	}
	int attn = gpx ? !((trd(gpx + GPX1DAT) >> 6) & 1u) : 1;
	if (!attn && !cur_down && (exy_touch.polls & 15u)) return;
	uint8_t irq, d[8u * NF];
	if (rmi_read(f01_data + 1u, &irq, 1) || rmi_read(f12_d + f12_d1_off, d, f12_d1_size)) {
		exy_touch.errs++;
		return;
	}
	exy_touch.reads++;
	const uint8_t *o = d;                              /* finger 0 */
	if (!o[0] || o[0] == 0xFFu) { report(0, 0, 0); return; }
	uint32_t x = o[1] | (uint32_t)o[2] << 8, y = o[3] | (uint32_t)o[4] << 8;
	if (x > max_x) x = max_x;
	if (y > max_y) y = max_y;
	exy_touch.raw_x = x; exy_touch.raw_y = y;
	report(1, (max_x - x) * (TS_W - 1u) / max_x,       /* touchscreen-inverted-x */
	          (max_y - y) * (TS_H - 1u) / max_y);      /* touchscreen-inverted-y */
}

/* ---- keys ---- */
struct key_ev { uint16_t usage; uint8_t down; };
static volatile struct key_ev key_ring[16];
static volatile uint32_t key_head, key_tail;
static uint32_t keys_last;

static void key_push(uint16_t u, uint8_t down)
{
	uint32_t next = (key_tail + 1u) & 15u;
	if (next == key_head) return;
	key_ring[key_tail].usage = u;
	key_ring[key_tail].down = down;
	__asm__ volatile("dmb sy" ::: "memory");
	key_tail = next;
	exy_hid_kick();                      /* event-driven HID: no polling on the IOKit side */
}

static void keys_poll(void)
{
	static const uint16_t usage[4] = { 0x40u /* Menu/Home */, 0x30u /* Power */, 0xE9u /* Vol+ */, 0xEAu /* Vol- */ };
	uint32_t keys = 0;
	if (gpx) {
		uint32_t x0 = trd(gpx + 0xC04u), x2 = trd(gpx + 0xC44u);
		keys = (!((x0 >> 5) & 1u) ? 1u : 0u) | (!((x2 >> 2) & 1u) ? 2u : 0u) |
		       (!((x0 >> 2) & 1u) ? 4u : 0u) | (!((x0 >> 3) & 1u) ? 8u : 0u);
	}
	keys |= exy_touch_fake.buttons & 0xFu;
	uint32_t diff = keys ^ keys_last;
	if (!diff) return;
	keys_last = keys;
	for (uint32_t i = 0; i < 4u; i++) {
		if (!(diff & (1u << i))) continue;
		key_push(usage[i], (uint8_t)((keys >> i) & 1u));
		exy_touch.keys++;
		kprintf("EXYKEY: %s %s\n", (const char *[]){ "home", "power", "vol+", "vol-" }[i], ((keys >> i) & 1u) ? "down" : "up");
	}
}

/* polled by IOHIDEventService::poll() (IOS7LeoHIDTouch.cpp) */
int n31_pmu_poll_button(uint16_t *usage_page, uint16_t *usage, uint32_t *down)
{
	if (key_head == key_tail || !usage_page || !usage || !down) return 0;
	*usage_page = 0x0Cu;
	*usage = key_ring[key_head].usage;
	*down = key_ring[key_head].down;
	__asm__ volatile("dmb sy" ::: "memory");
	key_head = (key_head + 1u) & 15u;
	return 1;
}

/* ---- interrupts: touch ATTN (EINT14, level low) + keys (EINT2/3/5/18, both edges) ----
 * The handler only masks the (level) touch line / clears pending bits and wakes touch_thread;
 * all I2C stays in the thread.  The thread unmasks ATTN before sleeping again. */
#include "pe_exynos5420_GIC.h"
extern wait_result_t thread_block(thread_continue_t continuation);
extern wait_result_t assert_wait_timeout(event_t event, wait_interrupt_t interruptible,
                                         uint32_t interval, uint32_t scale_factor);
extern kern_return_t thread_wakeup_prim(event_t event, boolean_t one_thread, wait_result_t result);
static int irq_ok;
static uint32_t touch_evt;
static volatile uint32_t eint_count;
#define TOUCH_PIN 6u        /* GPX1[6] */
#define KEYS0     ((1u << 2) | (1u << 3) | (1u << 5))   /* GPX0: vol+, vol-, home */
#define KEYS2     (1u << 2)                              /* GPX2: power */

static void exy_touch_eint_irq(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	if (!irq_ok)
		return;
	uint32_t p0 = trd(gpx + EINT_PEND(0)) & KEYS0;
	uint32_t p1 = trd(gpx + EINT_PEND(1)) & (1u << TOUCH_PIN);
	uint32_t p2 = trd(gpx + EINT_PEND(2)) & KEYS2;
	if (p1) twr(gpx + EINT_MASK(1), trd(gpx + EINT_MASK(1)) | p1);   /* level: hold off until read */
	if (p0) twr(gpx + EINT_PEND(0), p0);
	if (p1) twr(gpx + EINT_PEND(1), p1);
	if (p2) twr(gpx + EINT_PEND(2), p2);
	eint_count++;
	thread_wakeup_prim((event_t)&touch_evt, FALSE, THREAD_AWAKENED);
}

static void eint_setup(void)
{
	uintptr_t comb = ml_io_map(COMBINER_PA, 0x1000);
	if (!comb || !gpx) return;
	/* pins -> EINT function (0xF); DAT stays readable for keys_poll()/ATTN */
	twr(gpx + GPX1CON, trd(gpx + GPX1CON) | (0xFu << (4u * TOUCH_PIN)));
	twr(gpx + GPX0CON, trd(gpx + GPX0CON) | (0xFu << 8) | (0xFu << 12) | (0xFu << 20));
	twr(gpx + GPX2CON, trd(gpx + GPX2CON) | (0xFu << 8));
	/* trigger: touch level-low, keys both edges */
	twr(gpx + EINT_CON(1), (trd(gpx + EINT_CON(1)) & ~(7u << (4u * TOUCH_PIN))));
	twr(gpx + EINT_CON(0), (trd(gpx + EINT_CON(0)) & ~((7u << 8) | (7u << 12) | (7u << 20))) |
	                       (4u << 8) | (4u << 12) | (4u << 20));
	twr(gpx + EINT_CON(2), (trd(gpx + EINT_CON(2)) & ~(7u << 8)) | (4u << 8));
	twr(gpx + EINT_PEND(0), KEYS0);
	twr(gpx + EINT_PEND(1), 1u << TOUCH_PIN);
	twr(gpx + EINT_PEND(2), KEYS2);
	irq_ok = 1;
	twr(gpx + EINT_MASK(0), trd(gpx + EINT_MASK(0)) & ~KEYS0);
	twr(gpx + EINT_MASK(2), trd(gpx + EINT_MASK(2)) & ~KEYS2);
	/* (touch ATTN is unmasked by touch_thread before it sleeps) */
	twr(comb + COMB_ENSET(25), COMB_BIT(25, 0) | COMB_BIT(25, 1));
	twr(comb + COMB_ENSET(26), COMB_BIT(26, 1));
	twr(comb + COMB_ENSET(31), COMB_BIT(31, 0));
	static const unsigned ids[4] = { GIC_EINT2_3, GIC_EINT5, GIC_EINT14, GIC_EINT16_31 };
	for (int i = 0; i < 4; i++)
		exynos5420_irq_register(ids[i], exy_touch_eint_irq, 0, 1u);   /* core 0 */
	kprintf("EXYTOUCH: EINT mode (touch EINT14 + keys EINT2/3/5/18)\n");
}

static void touch_thread(void *p, wait_result_t w)
{
	(void)p; (void)w;
	for (;;) {
		keys_poll();
		if (n31_display_is_on() && touch_ok) {
			/* drain: read while ATTN is asserted (bounded) */
			uint32_t n = 0;
			do {
				touch_poll_once();
			} while (++n < 8u && gpx && !((trd(gpx + GPX1DAT) >> TOUCH_PIN) & 1u));
		}
		if (!irq_ok) { IOSleep(10); continue; }
		/* pure EINT: the 1 s timeout only serves cpu1mon fake input (exy_touch_fake) and a lost edge */
		assert_wait_timeout((event_t)&touch_evt, THREAD_UNINT, 1000u, 1000u * NSEC_PER_USEC);
		twr(gpx + EINT_MASK(1), trd(gpx + EINT_MASK(1)) & ~(1u << TOUCH_PIN));
		thread_block(THREAD_CONTINUE_NULL);
	}
}

void exy_touch_tick(void)
{
	static volatile int state;     /* 0 = waiting, 2 = probing, 1 = running, -1 = failed */
	static volatile uint32_t ticks;
	if (state || __sync_add_and_fetch(&ticks, 1u) < 3u) return;   /* after DVFS init (first tick) */
	/* SMP: the probe takes > 1 s, so the next 1 Hz tick (possibly on another core) used to start a
	 * second probe + second polling thread on the same I2C bus -> corrupted transfers. */
	if (!__sync_bool_compare_and_swap(&state, 0, 2)) return;
	exy_touch.magic = 0x48435554u;       /* 'TUCH' */
	int r = touch_probe();
	if (r) kprintf("EXYTOUCH: probe failed %d (keys only)\n", r);
	else touch_ok = 1;
	if (!gpx) gpx = ml_io_map(GPX_PA, 0x1000);
	if (!PE_parse_boot_argn("exy_touch_poll", &ticks, sizeof(ticks)))
		eint_setup();
	thread_t t;
	if (kernel_thread_start((thread_continue_t)touch_thread, 0, &t) != KERN_SUCCESS) { state = -1; return; }
	thread_deallocate(t);
	exy_touch.ready = 1 + touch_ok;
	state = 1;
	kprintf("EXYTOUCH: polling\n");
}
#endif
