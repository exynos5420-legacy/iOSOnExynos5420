/*
 * Samsung Galaxy Tab S 10.5 (chagallte, Exynos 5420) board file.
 *
 * Structure follows the HD2 (Leo) pexpert: this file is wiring only, the
 * hardware lives next to it:
 *
 *   pe_exynos5420_GIC.c   GIC-400 interrupt controller   (exynos5420_gic_*)
 *   pe_exynos5420_MCT.c   MCT timebase + periodic tick    (exynos5420_mct_*, *timebase*)
 *
 * What is left here is the console, the framebuffer, reset and the hooks the
 * shared nano (N31) iOS-compat code calls by name.
 *
 * Console: there is no UART cable.  Everything goes to the exy_log RAM ring
 * that cpu1mon (Exynos core 1) streams over USB: `mon.py log` finds it by the
 * exy_log symbol.  Layout {magic 'XLOG', pos, buf[256 KiB]} must not change.
 */

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <pexpert/arm/boot.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>
#include <arm/pmap.h>

#include "pe_exynos5420_GIC.h"
extern uint64_t mach_absolute_time(void);   /* no prototype in pexpert: implicit int truncated it */
#include "pe_exynos5420_MCT.h"

#define KPRINTF_PREFIX  "PE_EXYNOS5420: "
#define REG32(a)        (*(volatile uint32_t *)(uintptr_t)(a))

#define EXY_WDT_PHYS            0x101D0000u
#define EXY_PMU_PHYS            0x10040000u
#define EXY_PMU_INFORM3         0x0808u   /* sboot reboot-mode word (shim-verified) */
#define EXY_PMU_SWRESET         0x0400u
#define EXY_FIMD1_TIMING_PHYS   0x14420000u
#define EXY_FIMD_TRIGCON        0x1a4u    /* command-mode (i80) panel: SW trigger */
#define EXY_CACHE_LINE          64u

/* ---- console: exy_log ring for cpu1mon ---- */

#define EXY_LOG_MAGIC   0x474f4c58u     /* 'XLOG' */
#define EXY_LOG_SIZE    0x40000u

struct exy_log_s {
	uint32_t magic, pos;
	char buf[EXY_LOG_SIZE];
};
struct exy_log_s exy_log __attribute__((aligned(64)));

static inline void exy_clean_line(volatile void *p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"((uintptr_t)p & ~(EXY_CACHE_LINE - 1u)) : "memory");
}


void exy_putc(char c)
{
	uint32_t p, sctlr;

	/* Before cache_initialize() the D-cache is off: exclusives on shareable (SMP) memory
	 * then need an external global monitor, which Exynos DRAM lacks, so strex never
	 * succeeds.  Only core 0 runs that early: a plain increment is enough. */
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(sctlr));
	if (sctlr & (1u << 2))
		p = __sync_fetch_and_add(&exy_log.pos, 1u);
	else
		p = exy_log.pos++;
	volatile char *slot = &exy_log.buf[p % EXY_LOG_SIZE];

	*slot = c;
	exy_log.magic = EXY_LOG_MAGIC;
	/* cpu1mon reads DRAM from the other core: push the line out now, so the
	 * last words before a hang are visible. */
	exy_clean_line(slot);
	exy_clean_line(&exy_log);
	__asm__ volatile("dsb sy" ::: "memory");
}

/* Called by pexpert/arm/common (PE_early_puts, PE_kputc) for N31 boards. */
void n31_early_putc(char c)
{
	exy_putc(c);
}

void n31_vm_will_switch(void)
{
	/* exy_log is a kernel global: valid across the arm_vm_init TTB switch. */
}

static void exynos5420_putc(int c)
{
	exy_putc((char)c);
}

static int exynos5420_getc(void)
{
	return -1;
}

static void exynos5420_uart_init(void)
{
	/* No UART: the console is exy_log.  Map the rest of the always-on
	 * blocks here, this is the first dispatch hook after ml_io_map works. */
	exynos5420_mct_init();
}

/* ---- framebuffer: FIMD1, left scanning by sboot ---- */

static vm_offset_t gFimdTiming, gFimdBase;
volatile uint32_t gExyPanelTriggers;

/*
 * Command-mode (i80) panel, interrupt-driven (as mainline exynos_drm_fimd: VIDINTCON0_INT_I80IFDONE): a present
 * triggers one transfer of the frame to the panel; the FIMD1 "i80 done" interrupt (combiner 18 input 5 -> GIC 50)
 * ends it and, if another present came in meanwhile, starts the next one. Nothing is sent while the screen does not
 * change. Until the first i80-done interrupt has been seen (early boot, -v console) the old behaviour stays:
 * every call triggers and the MCT tick refreshes at 20 Hz.
 */
#define EXY_FIMD1_PHYS          0x14400000u
#define EXY_VIDINTCON0          0x130u
#define EXY_VIDINTCON1          0x134u
#define VIDINTCON0_INT_ENABLE   (1u << 0)
#define VIDINTCON0_INT_I80DONE  (1u << 17)
#define VIDINTCON0_INT_SYSSUB   (1u << 19)
#define VIDINTCON1_INT_I80      (1u << 2)
#define EXY_COMBINER_PHYS       0x10440000u
#define GIC_FIMD1_COMBINED      (32u + 18u)

volatile uint32_t gExyI80Irqs, gExyPanelCoalesced, gExyPanelRecover;
static volatile uint32_t gTrigBusy, gTrigPending;
static volatile uint64_t gTrigAt;

static inline void panel_trigger_hw(void)
{
	gTrigAt = mach_absolute_time();
	REG32(gFimdTiming + EXY_FIMD_TRIGCON) |= 3u;   /* TRGMODE | SWTRGCMD */
	gExyPanelTriggers++;
}

void exynos5420_panel_trigger(void)
{
	if (!gFimdTiming)
		return;
	if (!gExyI80Irqs) {                          /* interrupt path not proven (yet): trigger every time */
		panel_trigger_hw();
		return;
	}
	gTrigPending = 1;
	__asm__ volatile("dmb ish" ::: "memory");
	if (__sync_bool_compare_and_swap(&gTrigBusy, 0, 1)) {
		gTrigPending = 0;
		panel_trigger_hw();
	} else
		gExyPanelCoalesced++;
}

static void exy_fimd_irq(unsigned int id, void *arg)
{
	(void)id; (void)arg;
	uint32_t v = REG32(gFimdBase + EXY_VIDINTCON1);
	if (!(v & VIDINTCON1_INT_I80))
		return;
	REG32(gFimdBase + EXY_VIDINTCON1) = VIDINTCON1_INT_I80;
	gExyI80Irqs++;
	gTrigBusy = 0;
	__asm__ volatile("dmb ish" ::: "memory");
	if (gTrigPending && __sync_bool_compare_and_swap(&gTrigBusy, 0, 1)) {
		gTrigPending = 0;
		panel_trigger_hw();
	}
}

/* iOS presents (pe_exynos5420_FB.c): after the first one the legacy refresh only runs while frames are coming in */
static volatile uint64_t gPresentAt;
static int gPanelAlways;                         /* boot-arg exy_panel_refresh=1: old unconditional 20 Hz */
volatile uint32_t gExyPanelPresents, gExyPanelIdleSkips;
void exynos5420_panel_present(void)
{
	gPresentAt = mach_absolute_time();
	gExyPanelPresents++;
	exynos5420_panel_trigger();
}

/* MCT tick (core 0, 20 Hz check): legacy refresh until the interrupt works, then only lost-interrupt recovery.
 * Legacy refresh = re-send the frame so a present that hit a busy transfer still lands; skipped when the screen
 * has not changed for 200 ms (a 2560x1600 frame is 16 MB of DRAM reads per trigger). */
void exynos5420_panel_tick(void)
{
	if (!gExyI80Irqs) {
		if (!gFimdTiming)
			return;
		if (!gPanelAlways && gExyPanelPresents && mach_absolute_time() - gPresentAt > 24000000ull / 5u) {
			gExyPanelIdleSkips++;
			return;
		}
		panel_trigger_hw();
		return;
	}
	if (gTrigBusy && mach_absolute_time() - gTrigAt > 24000000ull / 10u) {   /* no i80 done for 100 ms */
		gExyPanelRecover++;
		gTrigBusy = 0;
		exynos5420_panel_trigger();
	}
}

/* thread context, after the GIC is up (N31Peripherals start); boot-arg exy_panel_poll=1 keeps the 20 Hz refresh */
void exy_panel_irq_init(void)
{
	int poll = 0;
	vm_offset_t comb;
	if (PE_parse_boot_argn("exy_panel_refresh", &poll, sizeof(poll)) && poll)
		gPanelAlways = 1;
	poll = 0;
	if (PE_parse_boot_argn("exy_panel_poll", &poll, sizeof(poll)) && poll)
		return;
	gFimdBase = ml_io_map(EXY_FIMD1_PHYS, 0x1000);
	comb = ml_io_map(EXY_COMBINER_PHYS, 0x1000);
	if (!gFimdBase || !comb || !gFimdTiming)
		return;
	REG32(gFimdBase + EXY_VIDINTCON1) = VIDINTCON1_INT_I80 | 7u;
	REG32(gFimdBase + EXY_VIDINTCON0) = (REG32(gFimdBase + EXY_VIDINTCON0) & ~VIDINTCON0_INT_SYSSUB) |
	                                    VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_I80DONE;
	exynos5420_irq_register(GIC_FIMD1_COMBINED, exy_fimd_irq, 0, 1u);
	REG32(comb + 0x40u) = 1u << (2 * 8 + 5);                /* combiner group 18 input 5 (FIMD1 vsync / i80) */
	kprintf(KPRINTF_PREFIX "panel: i80-done interrupt armed (VIDINTCON0 %08x)\n", REG32(gFimdBase + EXY_VIDINTCON0));
}

static void exynos5420_framebuffer_init(void)
{
	char tempbuf[16];

	gFimdTiming = ml_io_map(EXY_FIMD1_TIMING_PHYS, 0x1000);

	if (!PE_state.video.v_baseAddr) {
		kprintf(KPRINTF_PREFIX "no framebuffer in boot_args\n");
		return;
	}

	PE_state.video.v_depth = 32;
	kprintf(KPRINTF_PREFIX "framebuffer 0x%08x %ux%u@%u stride %u\n",
	        (unsigned)PE_state.video.v_baseAddr, (unsigned)PE_state.video.v_width,
	        (unsigned)PE_state.video.v_height, (unsigned)PE_state.video.v_depth,
	        (unsigned)PE_state.video.v_rowBytes);

	{
		/* bit 0: physical address, the console maps it itself */
		PE_Video v = PE_state.video;
		v.v_baseAddr |= 1u;
		if (PE_parse_boot_argn("-v", tempbuf, sizeof(tempbuf)))
			initialize_screen((void *)&v, kPETextMode);
		else
			initialize_screen((void *)&v, kPEGraphicsMode);
	}
	exynos5420_panel_trigger();
}

/* ---- reset ---- */

static void exynos5420_reset(uint32_t mode)
{
	vm_offset_t pmu = ml_io_map(EXY_PMU_PHYS, 0x1000);

	__asm__ volatile("cpsid aif" ::: "memory");
	if (pmu) {
		REG32(pmu + EXY_PMU_INFORM3) = mode;
		__asm__ volatile("dsb sy" ::: "memory");
		REG32(pmu + EXY_PMU_SWRESET) = 1;
	}
	for (;;)
		__asm__ volatile("wfi");
}

static int exynos5420_halt_restart(int type)
{
	kprintf(KPRINTF_PREFIX "halt_restart(type=%d)\n", type);
	/* 0x12345671: sboot boots fastboot -> lk2nd, the bring-up loop. */
	exynos5420_reset(0x12345671u);
	return 0;
}

/* ---- hooks the shared N31 code calls by name ---- */

void n31_panic_halt(void)
{
	/* Stay up: cpu1mon keeps serving the log and memory until the
	 * watchdog or the user resets the tab. */
	__asm__ volatile("cpsid if" ::: "memory");
	kprintf(KPRINTF_PREFIX "halted (panic); log via cpu1mon\n");
	/* No more ticks: push the panic text to the command-mode panel once. */
	exynos5420_panel_trigger();
	for (;;)
		__asm__ volatile("wfi");
}

void n31_wdt_reboot(void)
{
	exynos5420_reset(0x12345671u);
}

int n31_is_real_hw(void)
{
	return 1;
}

int n31_debug_enabled(void)
{
	return 1;
}

uint64_t n31_read_usec_raw(void)
{
	return exynos5420_mct_count() / (EXY_MCT_HZ / 1000000u);
}

/* ---- wiring ---- */

void PE_init_SocSupport_stub(void)
{
	PE_early_puts("PE_init_SocSupport: Initializing for EXYNOS5420_CHAGALL (Galaxy Tab S 10.5)\n");

	gPESocDispatch.uart_getc        = exynos5420_getc;
	gPESocDispatch.uart_putc        = exynos5420_putc;
	gPESocDispatch.uart_init        = exynos5420_uart_init;
	gPESocDispatch.interrupt_init   = exynos5420_gic_init;
	gPESocDispatch.handle_interrupt = exynos5420_handle_interrupt;
	gPESocDispatch.timebase_init    = exynos5420_timebase_init;
	gPESocDispatch.get_timebase     = exynos5420_get_timebase;
	gPESocDispatch.timer_value      = exynos5420_timer_value;
	gPESocDispatch.timer_enabled    = exynos5420_timer_enabled;
	gPESocDispatch.framebuffer_init = exynos5420_framebuffer_init;

	/* Common code never calls these two: the board does (as N31 and Leo do). */
	exynos5420_uart_init();
	exynos5420_framebuffer_init();

	PE_halt_restart = exynos5420_halt_restart;
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
