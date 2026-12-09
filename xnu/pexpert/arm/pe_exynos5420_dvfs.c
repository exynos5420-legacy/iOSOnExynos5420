/*
 * chagallte A15 cluster DVFS for the nano kernel (port of xnushim5420/cpufreq.c).
 * Shared UEFI A15Dvfs.c (Samsung OPP table, worst-case voltages), VDD_ARM = S2MPS11 BUCK2
 * (B2CTRL2 0x28, 600 mV + 6.25 mV/step) over HSI2C7.  sboot leaves 800 MHz.
 * Policy: FAST (1600 MHz) while the hottest TMU < 75 C, 800 MHz from 85 C.  exy_dvfs_tick()
 * runs once a second from lightning_bolt; the touch probe (exy_touch_tick) shares HSI2C7 from the
 * same thread, so no lock.
 * Boot-arg exy_mhz=0 keeps sboot's 800 MHz.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include "exy_dvfs/Base.h"
#include "exy_dvfs/A15Dvfs.c"

extern void delay(int usec);

#define trd(a)       (*(volatile uint32_t *)(a))
#define twr(a, v)    (*(volatile uint32_t *)(a) = (v))

#define CMU_TOP_PA     0x10020000u
#define GPIO_B_PA      0x14010000u
#define GATE_IP_PERIC  0x950u
#define HSI2C7_PA      0x12CD0000u
#define HS_CTL         0x00u
#define HS_FIFO_CTL    0x04u
#define HS_TRAILIG     0x08u
#define HS_INT_EN      0x20u
#define HS_INT_STAT    0x24u
#define HS_FIFO_STAT   0x30u
#define HS_TXDATA      0x34u
#define HS_RXDATA      0x38u
#define HS_CONF        0x40u
#define HS_AUTO_CONF   0x44u
#define HS_TIMEOUT     0x48u
#define HS_TRANS_STAT  0x50u
#define HS_TIMING_FS1  0x60u
#define HS_TIMING_FS2  0x64u
#define HS_TIMING_FS3  0x68u
#define HS_TIMING_SLA  0x6Cu
#define HS_ADDR        0x70u
#define HS_INT_I2C     (1u << 9)
#define PMIC_ADDR      0x66u
#define PMIC_B2CTRL2   0x28u
#define FAST_LEVEL     2u      /* gA15Opp[2] = 1600 MHz */
#define SLOW_LEVEL     10u     /* 800 MHz, the sboot setting */
#define HOT_C          85
#define COOL_C         75

struct { uint32_t magic, mhz, level, uv, temp_c, changes, errs, hot; } exy_cpufreq;

static uintptr_t hs7;
static A15_DVFS dvfs;
static uintptr_t tmu[4];
static int thermal_hold, dvfs_state;   /* 0 = not tried, 1 = running, -1 = off */

static int hs_poll_fifo(int rx)
{
	uint32_t bit = rx ? (1u << 24) : (1u << 7);
	for (uint32_t i = 0; i < 10000u; i++) {
		if (!(trd(hs7 + HS_FIFO_STAT) & bit))
			return 0;
		if (trd(hs7 + HS_INT_STAT) & HS_INT_I2C) {
			if (rx && !(trd(hs7 + HS_FIFO_STAT) & bit))
				return 0;
			return -1;
		}
		delay(1);
	}
	return -2;
}

static int hs_wait_trx(void)
{
	for (uint32_t i = 0; i < 10000u; i++) {
		uint32_t is = trd(hs7 + HS_INT_STAT);
		twr(hs7 + HS_INT_STAT, is);
		if (!(is & HS_INT_I2C)) { delay(1); continue; }
		uint32_t ts = trd(hs7 + HS_TRANS_STAT);
		if (ts & (1u << 2)) return -10;
		if (ts & (1u << 3)) return -11;
		if (ts & (1u << 1)) return -12;
		if (ts & (1u << 4)) return -13;
		return 0;
	}
	return -14;
}

static void hs_idle(void)
{
	for (uint32_t i = 0; i < 10000u && (trd(hs7 + HS_TRANS_STAT) & (1u << 17)); i++)
		delay(1);
	twr(hs7 + HS_CTL, 1u);
}

static void hs_prepare(uint8_t chip, uint32_t len, int rx, int stop)
{
	uint32_t conf = len | (1u << 31) | (stop ? (1u << 17) : 0);
	twr(hs7 + HS_TIMEOUT, trd(hs7 + HS_TIMEOUT) & ~(1u << 31));
	twr(hs7 + HS_ADDR, (uint32_t)chip << 10);
	twr(hs7 + HS_CTL, (rx ? (1u << 6) : (1u << 7)) | (1u << 3) | 1u);
	twr(hs7 + HS_AUTO_CONF, conf | (rx ? (1u << 16) : 0));
	twr(hs7 + HS_INT_STAT, HS_INT_I2C);
}

static int hs_write(uint8_t chip, const uint8_t *b, uint32_t n, int stop)
{
	int r = 0;
	hs_prepare(chip, n, 0, stop);
	for (uint32_t i = 0; i < n; i++) {
		if ((r = hs_poll_fifo(0)))
			break;
		twr(hs7 + HS_TXDATA, b[i]);
	}
	if (!r)
		r = hs_wait_trx();
	if (stop)
		hs_idle();
	else
		twr(hs7 + HS_CTL, 1u);
	return r;
}

int exy_pmic_rd(uint8_t reg, uint8_t *v)
{
	if (!hs7) return -1;
	int r = hs_write(PMIC_ADDR, &reg, 1, 0);
	if (r) { hs_idle(); return r; }
	hs_prepare(PMIC_ADDR, 1, 1, 1);
	if (!(r = hs_poll_fifo(1)))
		*v = (uint8_t)trd(hs7 + HS_RXDATA);
	if (!r)
		r = hs_wait_trx();
	hs_idle();
	return r;
}

int exy_pmic_wr(uint8_t reg, uint8_t v)
{
	uint8_t b[2] = { reg, v };
	if (!hs7) return -1;
	return hs_write(PMIC_ADDR, b, 2, 1);
}

static int hs7_init(void)
{
	uintptr_t cmu = ml_io_map(CMU_TOP_PA, 0x1000);
	uintptr_t gpiob = ml_io_map(GPIO_B_PA, 0x1000);
	hs7 = ml_io_map(HSI2C7_PA, 0x1000);
	if (!cmu || !gpiob || !hs7) { hs7 = 0; return -1; }
	twr(cmu + GATE_IP_PERIC, trd(cmu + GATE_IP_PERIC) | (1u << 13));
	twr(gpiob + 0xA0u, (trd(gpiob + 0xA0u) & ~0xFF00u) | 0x3300u);   /* gpb2-2/3 SDA7/SCL7 */
	twr(gpiob + 0xA8u, (trd(gpiob + 0xA8u) & ~0xF0u) | 0xF0u);
	int r = -1;
	for (int attempt = 0; attempt < 2 && r; attempt++) {
		if (attempt) {
			twr(hs7 + HS_CTL, trd(hs7 + HS_CTL) | (1u << 31));
			twr(hs7 + HS_CTL, trd(hs7 + HS_CTL) & ~(1u << 31));
		}
		if (attempt || !(trd(hs7 + HS_TIMING_FS3) | trd(hs7 + HS_TIMING_FS2))) {
			uint32_t cyc = 322u, l = cyc / 2u;   /* aclk66 -> 100 kHz */
			twr(hs7 + HS_TIMING_FS1, l << 24 | l << 16 | l << 8);
			twr(hs7 + HS_TIMING_FS2, (l / 2u) << 24 | l << 8 | l);
			twr(hs7 + HS_TIMING_FS3, 1u << 16 | cyc);
			twr(hs7 + HS_TIMING_SLA, l / 2u);
		}
		twr(hs7 + HS_TRAILIG, 0xFFu);
		twr(hs7 + HS_CONF, trd(hs7 + HS_CONF) | (1u << 31));
		twr(hs7 + HS_INT_EN, HS_INT_I2C);
		twr(hs7 + HS_FIFO_CTL, 3u);
		twr(hs7 + HS_CTL, 1u);
		uint8_t id = 0xEE;
		r = exy_pmic_rd(0x00, &id);
		kprintf("CPUFREQ: pmic id=%02x r=%d\n", id, r);
	}
	if (r) hs7 = 0;
	return r;
}

/* PMIC for the touch probe (same lightning_bolt thread, so no lock): bring HSI2C7 up if DVFS is off */
int exy_pmic_ensure(void)
{
	return hs7 ? 0 : hs7_init();
}

/* ---- S2MPS11 RTC (7-bit 0x06 on HSI2C7): binary, UTC (port of xnushim5420/touch.c exy_rtc_hw_read) ----
 * Read sequence of Samsung's rtc-sec.c: UPDATE (0x02) |= RUDR, &= ~WUDR, wait 1 ms, read SEC..YEAR (0x04..0x0A).
 * exy_rtc_tick() runs once from lightning_bolt and sets the calendar (getGMTTimeOfDay() is 0 on chagallte). */
#define RTC_ADDR 0x06u
extern void clock_set_calendar_microtime(unsigned long secs, unsigned int microsecs);
struct { uint32_t magic, ok, err, unix_s; uint8_t raw[9]; } exy_rtc;

static int rtc_rd(uint8_t reg, uint8_t *v, uint32_t n)
{
	int r = hs_write(RTC_ADDR, &reg, 1, 0);
	if (r) { hs_idle(); return r; }
	hs_prepare(RTC_ADDR, n, 1, 1);
	for (uint32_t i = 0; i < n && !r; i++)
		if (!(r = hs_poll_fifo(1)))
			v[i] = (uint8_t)trd(hs7 + HS_RXDATA);
	if (!r)
		r = hs_wait_trx();
	hs_idle();
	return r;
}

static uint32_t days_from_civil(uint32_t y, uint32_t m, uint32_t d)   /* days since 1970-01-01 */
{
	static const uint16_t cum[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
	uint32_t days = (y - 1970u) * 365u + ((y - 1969u) / 4u) - ((y - 1901u) / 100u) + ((y - 1601u) / 400u);
	days += cum[m - 1u] + d - 1u;
	if (m > 2u && ((y % 4u == 0u && y % 100u != 0u) || y % 400u == 0u))
		days++;
	return days;
}

static int rtc_read_unix(uint32_t *out)
{
	uint8_t ctrl = 0, upd = 0, t[7];
	int r = rtc_rd(0x00, &ctrl, 1);
	if (!r) r = rtc_rd(0x02, &upd, 1);
	if (!r) {
		uint8_t w[2] = { 0x02, (uint8_t)((upd | 0x01u) & ~0x10u) };
		r = hs_write(RTC_ADDR, w, 2, 1);
	}
	if (!r) { delay(1000); r = rtc_rd(0x04, t, 7); }
	if (r) return r;
	exy_rtc.raw[0] = ctrl; exy_rtc.raw[1] = upd;
	for (int i = 0; i < 7; i++) exy_rtc.raw[2 + i] = t[i];
	uint32_t s = t[0] & 0x7Fu, mi = t[1] & 0x7Fu;
	uint32_t h = (ctrl & 0x02u) ? (t[2] & 0x1Fu) : ((t[2] & 0x0Fu) + ((t[2] & 0x40u) ? 12u : 0u));
	uint32_t d = t[4] & 0x1Fu, mo = t[5] & 0x0Fu, y = 2000u + (t[6] & 0x7Fu);
	if (s > 59u || mi > 59u || h > 23u || !d || d > 31u || !mo || mo > 12u || y < 2015u)
		return -20;
	*out = days_from_civil(y, mo, d) * 86400u + h * 3600u + mi * 60u + s;
	kprintf("RTC: %04u-%02u-%02u %02u:%02u:%02u UTC\n", y, mo, d, h, mi, s);
	return 0;
}

void exy_rtc_tick(void)
{
	static int done;
	if (done) return;
	done = 1;
	exy_rtc.magic = 0x52435452u;   /* 'RTCR' */
	uint32_t secs = 0;
	int r = (hs7 || hs7_init() == 0) ? rtc_read_unix(&secs) : -1;
	if (r) { exy_rtc.err = (uint32_t)r; kprintf("RTC: read failed %d\n", r); return; }
	exy_rtc.ok = 1; exy_rtc.unix_s = secs;
	clock_set_calendar_microtime(secs, 0);
}

static INTN set_vdd(VOID *ctx, UINT32 uv)
{
	(void)ctx;
	uint8_t code = (uint8_t)((uv - 600000u + 6249u) / 6250u), rb = 0;
	if (exy_pmic_wr(PMIC_B2CTRL2, code) != 0 || exy_pmic_rd(PMIC_B2CTRL2, &rb) != 0 || rb != code) {
		exy_cpufreq.errs++;
		return -1;
	}
	delay(200);
	exy_cpufreq.uv = uv;
	return 0;
}

static void stall(UINTN us) { delay((int)us); }

static int max_temp_c(void)
{
	int mx = -100;
	for (int i = 0; i < 4; i++) {
		if (!tmu[i]) continue;
		uint32_t te1 = trd(tmu[i] + 0x0u) & 0xFFu;
		uint32_t raw = trd(tmu[i] + 0x40u) & 0xFFu;
		if (!te1 || !raw) continue;
		int t = (int)raw - (int)te1 + 25;
		if (t > mx) mx = t;
	}
	return mx;
}

static void go(UINTN level)
{
	if (dvfs.Level == level) return;
	boolean_t s = ml_set_interrupts_enabled(FALSE);
	INTN r = A15SetLevel(&dvfs, level);
	if (r != 0 && dvfs.Level != SLOW_LEVEL)
		(void)A15SetLevel(&dvfs, SLOW_LEVEL);
	ml_set_interrupts_enabled(s);
	exy_cpufreq.level = (uint32_t)dvfs.Level;
	exy_cpufreq.mhz = A15ArmClockHz(&dvfs) / 1000000u;
	if (r != 0) {
		kprintf("CPUFREQ: level %u failed (%d), DVFS off, %u MHz\n", (uint32_t)level, (int)r, exy_cpufreq.mhz);
		dvfs_state = -1;
		return;
	}
	exy_cpufreq.changes++;
	kprintf("CPUFREQ: -> %u MHz, vdd %u uV, %d C\n", exy_cpufreq.mhz, exy_cpufreq.uv, max_temp_c());
}

static void dvfs_init(void)
{
	uint32_t want = 1600;
	dvfs_state = -1;
	PE_parse_boot_argn("exy_mhz", &want, sizeof(want));
	exy_cpufreq.magic = 0x51455246u;
	dvfs.Cmu = ml_io_map(0x10010000u, 0x2000);
	dvfs.CmuTop = ml_io_map(CMU_TOP_PA, 0x1000);
	for (int i = 0; i < 4; i++)
		tmu[i] = ml_io_map(0x10060000u + 0x4000u * (uint32_t)i, 0x1000);
	for (int i = 0; i < 4; i++)          /* sboot leaves the TMUs off: CONTROL.CORE_EN */
		if (tmu[i]) twr(tmu[i] + 0x20u, trd(tmu[i] + 0x20u) | 1u);
	delay(1000);
	if (!dvfs.Cmu || !dvfs.CmuTop) return;
	dvfs.SetVdd = set_vdd;
	dvfs.Stall = stall;
	dvfs.Level = A15FindLevel(&dvfs);
	int pr = hs7_init();
	uint8_t b2 = 0, b2b = 0xFF;
	if (!pr) pr = exy_pmic_rd(PMIC_B2CTRL2, &b2) | exy_pmic_rd(PMIC_B2CTRL2, &b2b);
	if (pr == 0 && (b2 != b2b || b2 < 0x20u || b2 > 0x70u))
		pr = -2;
	exy_cpufreq.uv = pr == 0 ? 600000u + b2 * 6250u : 0u;
	exy_cpufreq.level = (uint32_t)dvfs.Level;
	exy_cpufreq.mhz = A15ArmClockHz(&dvfs) / 1000000u;
	kprintf("CPUFREQ: boot level %u, %u MHz, vdd %u uV (pmic %d), %d C, want %u\n", (uint32_t)dvfs.Level,
	        exy_cpufreq.mhz, exy_cpufreq.uv, pr, max_temp_c(), want);
	if (dvfs.Level >= A15_OPP_COUNT || pr != 0 || want < 1000u) return;
	dvfs_state = 1;
	go(FAST_LEVEL);
}

/* PMIC requests from other drivers, run here so every HSI2C7 access stays on the lightning_bolt thread (no lock).
 * exy_pmic_req: 1 = turn on the S2MPS11 BT 32.768 kHz output (RTC_CTRL 0x0B bit 2) -> 2 done / 3 failed. */
volatile uint32_t exy_pmic_req, exy_pmic_req_val;
extern kern_return_t thread_wakeup_prim(event_t event, boolean_t one_thread, wait_result_t result);
static void pmic_requests(void)
{
	if (exy_pmic_req != 1u) return;
	uint8_t v = 0;
	int r = exy_pmic_ensure();
	if (!r) r = exy_pmic_rd(0x0Bu, &v);
	if (!r && !(v & 4u)) r = exy_pmic_wr(0x0Bu, (uint8_t)(v | 4u));
	exy_pmic_req_val = v;
	exy_pmic_req = r ? 3u : 2u;
	thread_wakeup_prim((event_t)&exy_pmic_req, FALSE, THREAD_AWAKENED);
}

void exy_dvfs_tick(void)
{
	pmic_requests();
	if (dvfs_state == 0) { dvfs_init(); return; }
	if (dvfs_state < 0) return;
	int t = max_temp_c();
	exy_cpufreq.temp_c = (uint32_t)t;
	if (t >= HOT_C) { if (!thermal_hold) exy_cpufreq.hot++; thermal_hold = 1; }
	else if (t <= COOL_C) thermal_hold = 0;
	go(thermal_hold ? SLOW_LEVEL : FAST_LEVEL);
}
#endif
