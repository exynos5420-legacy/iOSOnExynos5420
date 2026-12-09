/*
 * chagallte audio hardware for the nano kernel: WM5102 codec on SPI2 + Exynos I2S0 fed by IDMA.
 * Port of xnushim5420/audiohw.c (iOS 9, working), cores copied unchanged from the UEFI tree
 * (exy_audio/: SpiCore.c, Wm5102Core.c, ExynosI2sCore.c). Board (downstream board-universal5420-audio-w.c,
 * gpio-chagall-*.h): LDOENA GPG0(1), /RESET GPG0(6), SPI2 GPB1(1..4) with CS GPB1(2) as GPIO,
 * codec IRQ GPX2(5) = EINT21 level high, MCLK1 = 24 MHz XXTI on CLKOUT.
 *
 * Interrupt-driven (no pump thread, no tick):
 *  - IDMA plays straight from the caller's physically contiguous, uncached ring and raises the I2S0
 *    level-0 interrupt (GIC 32+115) once per period; the handler calls the period callback (IOAudio2Device
 *    publishes the CoreAudio zero timestamp from it) - the codec's LRCLK is the clock.
 *  - Jack insert/remove: codec IRQ EINT21 (combined EINT16_31 line, GIC 32+32, shared with the power key)
 *    masks itself and kicks a thread_call that talks SPI (acknowledge, re-route HP / speaker), then unmasks.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <kern/thread_call.h>
#include <kern/locks.h>
#include <stdarg.h>
#include "pe_exynos5420_GIC.h"
extern uint64_t mach_absolute_time(void);   /* no prototype in pexpert: implicit int truncated it */
#include "exy_audio/ExynosEnv.h"
#include "exy_audio/SpiCore.c"
#include "exy_audio/Wm5102Core.c"
#include "exy_audio/ExynosI2sCore.c"

extern void delay(int usec);
extern void IOSleep(unsigned int ms);
extern int vsnprintf(char *, size_t, const char *, va_list);

void exy_audio_udelay(UINT32 us)
{
	uint64_t end = mach_absolute_time() + (uint64_t)us * 24u;   /* MCT 24 MHz */
	while (mach_absolute_time() < end)
		;
}
void exy_audio_msleep(UINT32 ms) { IOSleep(ms); }

void exy_audio_log(UINTN lvl, const char *fmt, ...)
{
	char f[160], out[200];
	unsigned i = 0, o = 0;
	va_list ap;
	(void)lvl;
	for (; fmt[i] && o < sizeof(f) - 1; i++) {
		f[o++] = fmt[i];
		if (fmt[i] == '%' && fmt[i + 1] == 'a') { f[o++] = 's'; i++; }
	}
	f[o] = 0;
	va_start(ap, fmt);
	vsnprintf(out, sizeof(out), f, ap);
	va_end(ap);
	kprintf("EXYAUDIO: %s", out);
}

#define SPI2_PA       0x12D40000u
#define GPIO_LB_PA    0x14000000u        /* GPG0 at +0x080 */
#define GPIO_B_PA     0x14010000u        /* GPB1 at +0x080 */
#define GPX_PA        0x13400000u        /* GPX2CON +0xC40, EINT42 CON/MASK/PEND +0xE08/+0xF08/+0xF48 */
#define CMU_TOP_PA    0x10020000u
#define GPG0          0x080u
#define GIC_I2S0      (32u + 115u)
#define GIC_EINT16_31 (32u + 32u)
#define CODEC_IRQ_PIN 5u                 /* GPX2[5] = EINT21 */

static EXYNOS_SPI spi;
static WM5102 codec;
static EXYNOS_I2S i2s;
static uintptr_t gpio_lb, gpx;
static lck_mtx_t *alock;
static thread_call_t jack_tc;
static exy_audio_period_fn period_cb;
static void *period_arg;
static volatile int running;
int exy_audio_state;                     /* 0 untried, 1 ready, < 0 failed step */
volatile uint32_t exy_audio_stats[8];    /* periods, jack irqs, starts, id, rev, hp, spi timeouts */

static INTN codec_xfer(VOID *ctx, CONST UINT8 *tx, UINTN txl, UINT8 *rx, UINTN rxl)
{
	(void)ctx;
	return SpiCoreTransfer(&spi, tx, txl, rx, rxl);
}

static void gpio_out(uintptr_t bank, unsigned pin, int hi)
{
	MmioAndThenOr32(bank + 0x4u, ~(1u << pin), (hi ? 1u : 0u) << pin);
	MmioAndThenOr32(bank + 0x0u, ~(0xFu << (pin * 4u)), 1u << (pin * 4u));
	MmioAnd32(bank + 0x8u, ~(3u << (pin * 2u)));
}

/* ---- interrupts ---- */
static void i2s_irq(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	if (ExynosI2sInterrupt(&i2s)) {
		exy_audio_stats[0]++;
		if (running && period_cb)
			period_cb(period_arg);
	}
}

static void codec_eint(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	uint32_t p = MmioRead32(gpx + 0xF48u) & (1u << CODEC_IRQ_PIN);
	if (!p)
		return;                                          /* shared line: power key */
	MmioOr32(gpx + 0xF08u, p);                               /* level: mask until serviced */
	MmioWrite32(gpx + 0xF48u, p);
	exy_audio_stats[1]++;
	thread_call_enter(jack_tc);
}

static void jack_work(thread_call_param_t a, thread_call_param_t b)
{
	(void)a; (void)b;
	lck_mtx_lock(alock);
	(void)Wm5102IrqAcknowledge(&codec);
	BOOLEAN hp = Wm5102JackPresent(&codec);
	if (hp != codec.Headphones) {
		kprintf("EXYAUDIO: jack %s\n", hp ? "in (headphones)" : "out (speaker)");
		Wm5102SelectOutput(&codec, hp);
	}
	exy_audio_stats[5] = hp;
	lck_mtx_unlock(alock);
	MmioWrite32(gpx + 0xF48u, 1u << CODEC_IRQ_PIN);
	MmioAnd32(gpx + 0xF08u, ~(1u << CODEC_IRQ_PIN));        /* unmask (re-fires if still asserted) */
}

/* ---- API (pexpert/arm/protos.h-style C, used by the IOAudio2Device glue) ---- */
int exy_audio_init(void)
{
	if (exy_audio_state)
		return exy_audio_state > 0 ? 0 : exy_audio_state;
	lck_grp_t *grp = lck_grp_alloc_init("exy_audio", LCK_GRP_ATTR_NULL);
	alock = lck_mtx_alloc_init(grp, LCK_ATTR_NULL);
	jack_tc = thread_call_allocate(jack_work, NULL);
	uintptr_t cmu = ml_io_map(CMU_TOP_PA, 0x1000), gpb = ml_io_map(GPIO_B_PA, 0x1000);
	gpio_lb = ml_io_map(GPIO_LB_PA, 0x1000);
	gpx = ml_io_map(GPX_PA, 0x1000);
	spi.Base = ml_io_map(SPI2_PA, 0x1000);
	i2s.I2s = ml_io_map(EXYNOS_I2S0_PHYS, 0x1000);
	i2s.Audss = ml_io_map(EXYNOS_AUDSS_PHYS, 0x1000);
	i2s.Gpz = ml_io_map(EXYNOS_GPZ_PHYS, 0x1000);
	i2s.Pmu = ml_io_map(EXYNOS_PMU_PHYS, 0x5000);            /* MAU_CONFIG at +0x40E0 */
	if (!alock || !jack_tc || !cmu || !gpb || !gpio_lb || !gpx || !spi.Base || !i2s.I2s || !i2s.Audss ||
	    !i2s.Gpz || !i2s.Pmu)
		return exy_audio_state = -1;
	lck_mtx_lock(alock);
	/* SCLK_SPI2 = XXTI 24 MHz /1, pre-divider /2, unmasked, gate on (as UEFI SpiDxe) */
	MmioAndThenOr32(cmu + 0x254u, ~(7u << 28), 0u);
	MmioAndThenOr32(cmu + 0x55Cu, ~(0xFu << 28), 0u);
	MmioAndThenOr32(cmu + 0x568u, ~(0xFFu << 24), 1u << 24);
	MmioOr32(cmu + 0x354u, 1u << 28);
	MmioOr32(cmu + 0x950u, 1u << 18);
	for (unsigned pin = 1; pin <= 4; pin++) {
		if (pin == 2) continue;                                   /* chip select: GPIO, SpiCore drives it */
		MmioAndThenOr32(gpb + 0x80u + 0x0u, ~(0xFu << (pin * 4u)), 5u << (pin * 4u));
		MmioAndThenOr32(gpb + 0x80u + 0x8u, ~(3u << (pin * 2u)), 3u << (pin * 2u));
		MmioAndThenOr32(gpb + 0x80u + 0xCu, ~(3u << (pin * 2u)), 3u << (pin * 2u));
	}
	spi.CsBank = gpb + 0x80u;
	spi.CsPin = 2;
	SpiCoreInit(&spi);
	/* codec in reset, LDO on, audio block + MCLK1 up, out of reset */
	gpio_out(gpio_lb + GPG0, 6, 0);
	gpio_out(gpio_lb + GPG0, 1, 1);
	EnvSleepMs(5);
	if (ExynosI2sPowerUp(&i2s) != 0) {
		lck_mtx_unlock(alock);
		return exy_audio_state = -2;
	}
	EnvSleepMs(2);
	gpio_out(gpio_lb + GPG0, 6, 1);
	EnvSleepMs(10);
	codec.Xfer = codec_xfer;
	codec.Context = 0;
	if (Wm5102Init(&codec) != 0) {
		exy_audio_stats[3] = codec.Id; exy_audio_stats[6] = spi.Timeouts;
		lck_mtx_unlock(alock);
		return exy_audio_state = -3;
	}
	Wm5102JackInit(&codec);
	Wm5102IrqInit(&codec);
	codec.Headphones = Wm5102JackPresent(&codec);
	exy_audio_stats[3] = codec.Id; exy_audio_stats[4] = codec.Rev; exy_audio_stats[5] = codec.Headphones;
	lck_mtx_unlock(alock);
	/* codec IRQ: GPX2[5] EINT21, level high */
	MmioOr32(gpx + 0xC40u, 0xFu << (4u * CODEC_IRQ_PIN));
	MmioAndThenOr32(gpx + 0xE08u, ~(7u << (4u * CODEC_IRQ_PIN)), 1u << (4u * CODEC_IRQ_PIN));
	MmioWrite32(gpx + 0xF48u, 1u << CODEC_IRQ_PIN);
	exynos5420_irq_register(GIC_EINT16_31, codec_eint, 0, 1u);
	MmioAnd32(gpx + 0xF08u, ~(1u << CODEC_IRQ_PIN));
	exynos5420_irq_register(GIC_I2S0, i2s_irq, 0, 1u);
	kprintf("EXYAUDIO: WM5102 id %04x rev %u, %s\n", codec.Id, codec.Rev, codec.Headphones ? "headphones" : "speaker");
	return exy_audio_state = 1, 0;
}

/* 0..100 (CoreAudio scalar, -57..0 dB) -> DAC volume, 0x80 = 0 dB, 0.5 dB steps */
static uint8_t dac_vol(uint32_t v)
{
	if (v > 100u) v = 100u;
	return (uint8_t)(0x80u - ((100u - v) * 114u) / 100u);
}

/* Play the physically contiguous ring [phys, phys + bytes) (16-bit stereo 48 kHz, written by CoreAudio through
 * an uncached mapping) in a loop; cb(arg) runs in interrupt context every period_bytes. */
int exy_audio_start(uint32_t phys, uint32_t bytes, uint32_t period_bytes, uint32_t vol,
		    exy_audio_period_fn cb, void *arg)
{
	if (exy_audio_init() != 0)
		return -1;
	lck_mtx_lock(alock);
	codec.Headphones = Wm5102JackPresent(&codec);
	ExynosI2sConfigure(&i2s);
	if (Wm5102StartPlayback(&codec, dac_vol(vol)) != 0) {
		lck_mtx_unlock(alock);
		return -2;
	}
	period_cb = cb;
	period_arg = arg;
	__asm__ volatile("dmb ish" ::: "memory");
	running = 1;
	ExynosI2sStart(&i2s, phys, bytes, period_bytes, TRUE);
	exy_audio_stats[2]++;
	lck_mtx_unlock(alock);
	return 0;
}

void exy_audio_stop(void)
{
	if (exy_audio_state <= 0)
		return;
	lck_mtx_lock(alock);
	running = 0;
	ExynosI2sStop(&i2s);
	Wm5102StopPlayback(&codec);
	lck_mtx_unlock(alock);
}

uint32_t exy_audio_position(void)               /* byte offset IDMA reads next */
{
	return exy_audio_state > 0 ? ExynosI2sPosition(&i2s) : 0u;
}

void exy_audio_volume(uint32_t vol, int mute)
{
	if (exy_audio_state <= 0)
		return;
	lck_mtx_lock(alock);
	Wm5102SetVolume(&codec, dac_vol(vol), mute || !vol);
	lck_mtx_unlock(alock);
}
#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
