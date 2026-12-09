/*
 * pe_exynos5420_FB.c - display and input back-ends for the shared IOS7Leo
 * IOKit classes (IOS7LeoDisplay, IOS7LeoHIDTouch) on the Exynos 5420.
 *
 * Display: FIMD1 window 0 scans the framebuffer sboot set up (boot_args
 * Video).  Bring-up path is a CPU copy of each presented surface into it,
 * followed by the command-mode panel's software trigger.  Zero-copy (point
 * the FIMD window at the client surface) comes later.
 *
 * Input: Synaptics touch, buttons and the accelerometer are not wired yet;
 * the hooks report "nothing" so the HID classes come up idle.
 */

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <string.h>
#ifndef REG32
#define REG32(a) (*(volatile uint32_t *)(a))
#endif

#define KPRINTF_PREFIX  "PE_EXYNOS5420: "

extern void exynos5420_panel_trigger(void);

/* ---- profiling counters the shared N31 code bumps ---- */
volatile uint32_t gN31ProfFaults, gN31ProfExecs, gN31ProfMbxKicks, gN31ProfMbxUs;
volatile uint32_t gN31ProfDispFrames, gN31ProfDispCleanUs;
char gN31ProfLastExec[24] = "-";

/* ---- kern.n31_ctl sysctl: no host control channel on this board ---- */
int n31_ctl_format(char *out, int cap)
{
	if (cap > 0)
		out[0] = '\0';
	return 0;
}

void n31_ctl_log_user(const char *msg)
{
	kprintf("[ctl] %s\n", msg ? msg : "");
}

/* ---- display ---- */

static vm_offset_t gFbVirt;
static uint32_t gFbRow, gFbW, gFbH;
static uint64_t gPresentSeq;
static int gDisplayOn = 1;

int ios7leo_display_ready(void)
{
	if (!gFbVirt && PE_state.video.v_baseAddr) {
		gFbW = (uint32_t)PE_state.video.v_width;
		gFbH = (uint32_t)PE_state.video.v_height;
		gFbRow = (uint32_t)PE_state.video.v_rowBytes;
		gFbVirt = ml_io_map((vm_offset_t)(PE_state.video.v_baseAddr & ~1ul), gFbRow * gFbH);
	}
	return gFbVirt != 0;
}

int ios7leo_display_present(const uint8_t *pixels, uint32_t bytes, uint32_t row,
                            uint32_t format, uint64_t *completed_sequence)
{
	uint32_t rows, copy, y;

	(void)format;
	if (!ios7leo_display_ready() || !pixels || !row)
		return 0;
	rows = bytes / row;
	if (rows > gFbH)
		rows = gFbH;
	copy = row < gFbRow ? row : gFbRow;
	for (y = 0; y < rows; y++)
		memcpy((void *)(gFbVirt + y * gFbRow), pixels + y * row, copy);
	__asm__ volatile("dsb sy" ::: "memory");
	exynos5420_panel_trigger();

	gPresentSeq++;
	if (gPresentSeq == 1)
		kprintf(KPRINTF_PREFIX "first present: %u rows x %u bytes (fb %ux%u)\n", rows, row, gFbW, gFbH);
	if (completed_sequence)
		*completed_sequence = gPresentSeq;
	return 1;
}

#define EXY_FIMD1_PHYS		0x14400000u
#define EXY_VIDW00ADD0B0	0x0a0u
#define EXY_VIDW00ADD1B0	0x0d0u
static vm_offset_t gFimdWin;
static uint32_t gFbPhys, gFimdCurBase;
static int gZcLogged;

static void exy_fimd_set_base(uint32_t phys)
{
	if (!gFimdWin) {
		gFimdWin = ml_io_map(EXY_FIMD1_PHYS, 0x1000);
		gFbPhys = (uint32_t)(PE_state.video.v_baseAddr & ~1ul);
		gFimdCurBase = gFbPhys;
	}
	if (!gFimdWin || !phys || phys == gFimdCurBase)
		return;
	REG32(gFimdWin + EXY_VIDW00ADD0B0) = phys;
	REG32(gFimdWin + EXY_VIDW00ADD1B0) = phys + gFbRow * gFbH;
	gFimdCurBase = phys;
}

int ios7leo_display_present_phys(uint32_t phys_addr, const uint8_t *kern_va, uint32_t bytes,
                                 uint32_t row, uint32_t format, uint64_t *completed_sequence)
{
	extern void flush_dcache(vm_offset_t va, unsigned length, boolean_t phys);
	uint32_t need = gFbRow * gFbH;

	if (phys_addr && kern_va && row == gFbRow && bytes >= need && ios7leo_display_ready()) {
		/* Zero-copy: write back the CPU-rendered surface and point FIMD1 window 0 at it. */
		flush_dcache((vm_offset_t)kern_va, need, FALSE);
		__asm__ volatile("dsb sy" ::: "memory");
		exy_fimd_set_base(phys_addr);
		exynos5420_panel_trigger();
		gPresentSeq++;
		if (gPresentSeq == 1 || !gZcLogged) {
			gZcLogged = 1;
			kprintf(KPRINTF_PREFIX "zero-copy scanout phys=0x%08x\n", phys_addr);
		}
		if (completed_sequence)
			*completed_sequence = gPresentSeq;
		return 1;
	}
	exy_fimd_set_base(gFbPhys);
	return ios7leo_display_present(kern_va, bytes, row, format, completed_sequence);
}

void ios7leo_display_retire_fb_va(const uint8_t *kern_va)
{
	(void)kern_va;
}

int ios7leo_display_completed(uint64_t sequence)
{
	return sequence <= gPresentSeq;
}

int n31_display_is_on(void)
{
	return gDisplayOn;
}

void n31_display_set_power(int on)
{
	gDisplayOn = on ? 1 : 0;
}

void n31_display_set_scale_stage(void *virt, uint32_t phys)
{
	(void)virt;
	(void)phys;
}

uint32_t n31_lcd_remaining_us(void)
{
	return 0;
}

void n31_lcd_wait_idle(void)
{
}

void n31_activity_kick(void)
{
}

/* No MBX GPU here: nothing in flight; a surface handed to the display only
 * needs the CPU's writes pushed out. */
extern void arm_idcache_wbinv_all(void);

void n31_mbx_flush_inflight(void)
{
}

void n31_mbx_dcache_clean_inv_all(void)
{
	arm_idcache_wbinv_all();
}

/* ---- input: touch/keys live in pe_exynos5420_touch.c; these satisfy the nano HID service ---- */

#include "../../iokit/Drivers/KernelBuiltIn/ARM/AppleARMPlatform/IOS7LeoTouchTransport.h"

int leo_touch_transport_init(struct LeoTouchState *st, const struct LeoTouchIO *io)
{
	(void)io;
	/* the real controller is driven from pe_exynos5420_touch.c; report ready so the HID service publishes */
	if (st) st->ready = 1;
	return 0;
}

int leo_touch_transport_poll(struct LeoTouchState *st, struct LeoTouchReport *rep)
{
	(void)st;
	(void)rep;
	return 0;
}

/* n31_pmu_poll_button(): chagallte keys, in pe_exynos5420_touch.c */

int n31_mikey_poll_button(uint16_t *page, uint16_t *usage, uint32_t *down)
{
	(void)page;
	(void)usage;
	(void)down;
	return 0;
}

int n31_accel_read_xyz(int32_t *x, int32_t *y, int32_t *z)
{
	(void)x;
	(void)y;
	(void)z;
	return 0;
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
