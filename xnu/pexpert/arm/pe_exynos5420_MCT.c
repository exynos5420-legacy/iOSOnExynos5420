/*
 * pe_exynos5420_MCT.c - Exynos 5420 MCT: timebase and periodic tick.
 *
 * The global counter runs at XXTI (24 MHz) and was started by sboot; it is
 * left running so cpu1mon timestamps stay monotonic across the hand-off.
 * L0 ticks at EXY_TICK_HZ in interval mode: TCNTB=1 divides XXTI by two,
 * so ICNTB counts at 12 MHz.
 */

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>

#include <kern/cpu_number.h>
#include "pe_exynos5420_MCT.h"
#include "pe_exynos5420_GIC.h"

#define REG32(a)        (*(volatile uint32_t *)(uintptr_t)(a))

extern void rtclock_intr(arm_saved_state_t *regs);
extern void rtc_configure(uint64_t hz);
extern void exynos5420_panel_trigger(void);

uint64_t clock_decrementer = EXY_MCT_HZ / EXY_TICK_HZ;  /* referenced by osfmk/arm/rtclock.c */

static vm_offset_t gMct;
static uint64_t gTimebaseOffset;
static volatile int gHadTick;
volatile uint32_t gExyTickCount;

static void mct_wait(vm_offset_t stat, uint32_t bit)
{
	for (int i = 0; i < 100000 && !(REG32(stat) & bit); i++)
		;
	REG32(stat) = bit;
}

static void mct_l_wr(uint32_t off, uint32_t v, uint32_t wbit)
{
	vm_offset_t lb = gMct + MCT_L_BASE(0);
	REG32(lb + off) = v;
	mct_wait(lb + MCT_L_WSTAT, wbit);
}

uint64_t exynos5420_mct_count(void)
{
	uint32_t hi, lo;
	do {
		hi = REG32(gMct + MCT_G_CNT_U);
		lo = REG32(gMct + MCT_G_CNT_L);
	} while (hi != REG32(gMct + MCT_G_CNT_U));
	return ((uint64_t)hi << 32) | lo;
}

void exynos5420_mct_init(void)
{
	uint32_t tcon;

	if (gMct)
		return;
	gMct = ml_io_map(EXY_MCT_PHYS, 0x1000);

	REG32(gMct + MCT_G_INT_ENB) = 0;
	REG32(gMct + MCT_G_INT_CSTAT) = 0xf;
	tcon = REG32(gMct + MCT_G_TCON);
	if (!(tcon & MCT_G_TCON_START)) {
		REG32(gMct + MCT_G_CNT_L) = 0;
		mct_wait(gMct + MCT_G_CNT_WSTAT, 1u << 0);
		REG32(gMct + MCT_G_CNT_U) = 0;
		mct_wait(gMct + MCT_G_CNT_WSTAT, 1u << 1);
		REG32(gMct + MCT_G_TCON) = tcon | MCT_G_TCON_START;
		mct_wait(gMct + MCT_G_WSTAT, 1u << 16);
	}

	/* Quiesce L0..L3: sboot or a previous kernel may have left them armed. */
	for (uint32_t c = 0; c < 4u; c++) {
		vm_offset_t lb = gMct + MCT_L_BASE(c);
		REG32(lb + MCT_L_INT_ENB) = 0;
		REG32(lb + MCT_L_TCON) = 0;
		mct_wait(lb + MCT_L_WSTAT, 1u << 3);
		REG32(lb + MCT_L_INT_CSTAT) = 3;
	}
}

uint64_t exynos5420_get_timebase(void)
{
	if (!gMct)
		return 0;
	return exynos5420_mct_count() - gTimebaseOffset;
}

uint64_t exynos5420_timer_value(void)
{
	if (!gMct)
		return 0;
	return REG32(gMct + MCT_L_BASE(0) + 0x0cu);   /* L_ICNTO */
}

void exynos5420_timer_enabled(int enable)
{
	if (!gMct)
		return;
	if (enable) {
		mct_l_wr(MCT_L_TCON, 0, 1u << 3);
		REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_CSTAT) = 3;
		mct_l_wr(MCT_L_TCNTB, 1, 1u << 0);
		mct_l_wr(MCT_L_ICNTB, ((EXY_MCT_HZ / 2u) / EXY_TICK_HZ) | MCT_L_ICNTB_MANUAL, 1u << 1);
		REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_ENB) = 1;
		mct_l_wr(MCT_L_TCON, MCT_L_TCON_TIMER_START | MCT_L_TCON_INT_START | MCT_L_TCON_INTERVAL,
		         1u << 3);
	} else {
		REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_ENB) = 0;
		mct_l_wr(MCT_L_TCON, 0, 1u << 3);
		REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_CSTAT) = 3;
	}
}

void exynos5420_mct_ack(void)
{
	REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_CSTAT) = 1;
}

/* SMP: periodic tick on MCT local timer `cpu` (L1/L2 for cores 1/2), same rate as L0. */
static void mct_lc_wr(uint32_t cpu, uint32_t off, uint32_t v, uint32_t wbit)
{
	vm_offset_t lb = gMct + MCT_L_BASE(cpu);
	REG32(lb + off) = v;
	mct_wait(lb + MCT_L_WSTAT, wbit);
}

void exynos5420_mct_local_start(uint32_t cpu)
{
	vm_offset_t lb = gMct + MCT_L_BASE(cpu);

	mct_lc_wr(cpu, MCT_L_TCON, 0, 1u << 3);
	REG32(lb + MCT_L_INT_CSTAT) = 3;
	mct_lc_wr(cpu, MCT_L_TCNTB, 1, 1u << 0);
	mct_lc_wr(cpu, MCT_L_ICNTB, ((EXY_MCT_HZ / 2u) / EXY_TICK_HZ) | MCT_L_ICNTB_MANUAL, 1u << 1);
	REG32(lb + MCT_L_INT_ENB) = 1;
	mct_lc_wr(cpu, MCT_L_TCON, MCT_L_TCON_TIMER_START | MCT_L_TCON_INT_START | MCT_L_TCON_INTERVAL, 1u << 3);
}

void exynos5420_mct_ack_cpu(uint32_t cpu)
{
	REG32(gMct + MCT_L_BASE(cpu) + MCT_L_INT_CSTAT) = 1;
}

volatile uint32_t gExyTickCountCpu[4];

void exynos5420_mct_tick_secondary(void *context)
{
	gExyTickCountCpu[cpu_number() & 3]++;
	rtclock_intr((arm_saved_state_t *)context);
}

void exynos5420_mct_tick(void *context)
{
	gExyTickCount++;
	gHadTick = 1;
	/* Command-mode (i80) panel: it only shows the framebuffer after a
	 * software trigger, so refresh it at 20 Hz. */
	if ((gExyTickCount % (EXY_TICK_HZ / 20u)) == 0) {
		extern void exynos5420_panel_tick(void);
		exynos5420_panel_tick();                 /* legacy 20 Hz refresh until the i80-done IRQ works */
	}
	{
		extern void exy_prof_sample(arm_saved_state_t *);
		exy_prof_sample((arm_saved_state_t *)context);
	}
	rtclock_intr((arm_saved_state_t *)context);
}

void exynos5420_timebase_init(void)
{
	uint64_t t0;

	exynos5420_mct_init();

	gPEClockFrequencyInfo.timebase_frequency_hz = EXY_MCT_HZ;
	gPEClockFrequencyInfo.dec_clock_rate_hz = EXY_MCT_HZ;
	gPEClockFrequencyInfo.bus_frequency_hz = 400000000ULL;
	gPEClockFrequencyInfo.bus_clock_rate_hz = 400000000ULL;
	gPEClockFrequencyInfo.cpu_frequency_hz = 1600000000ULL;
	gPEClockFrequencyInfo.cpu_clock_rate_hz = 1600000000ULL;

	gTimebaseOffset = exynos5420_mct_count();
	rtc_configure(EXY_MCT_HZ);

	exynos5420_gic_enable(EXY_MCT_L0_IRQ);
	exynos5420_timer_enabled(TRUE);
	ml_set_interrupts_enabled(TRUE);

	kprintf("PE_EXYNOS5420: waiting for MCT L0 tick (GIC %u)...\n", EXY_MCT_L0_IRQ);
	t0 = exynos5420_get_timebase();
	while (!gHadTick) {
		if (exynos5420_get_timebase() - t0 > EXY_MCT_HZ / 2u) {
			kprintf("PE_EXYNOS5420: WARNING: no MCT tick in 500 ms (l0 cstat=0x%x tcon=0x%x)\n",
			        REG32(gMct + MCT_L_BASE(0) + MCT_L_INT_CSTAT),
			        REG32(gMct + MCT_L_BASE(0) + MCT_L_TCON));
			return;
		}
	}
	kprintf("PE_EXYNOS5420: MCT tick online (%u Hz)\n", EXY_TICK_HZ);
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
