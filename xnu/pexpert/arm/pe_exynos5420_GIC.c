/*
 * pe_exynos5420_GIC.c - GIC-400 for the Exynos 5420 (chagallte).
 *
 * Every line starts masked; the MCT tick is the only source until an IOKit
 * driver enables its own.  IOKit sees SPIs numbered from 0 (GIC ID - 32),
 * the same convention the old xnushim used for its AIC emulation.
 */

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>

#include "pe_exynos5420_GIC.h"
#include "pe_exynos5420_MCT.h"

#define REG32(a)        (*(volatile uint32_t *)(uintptr_t)(a))
#define REG8(a)         (*(volatile uint8_t *)(uintptr_t)(a))

extern void irq_iokit_dispatch(uint32_t irq);

static vm_offset_t gGicd, gGicc;
volatile uint32_t gExyIrqCount, gExySpuriousCount, gExyLastIrq;

void exynos5420_gic_enable(unsigned int id)
{
	REG32(gGicd + GICD_ISENABLER + 4u * (id / 32u)) = 1u << (id % 32u);
}

void exynos5420_gic_disable(unsigned int id)
{
	REG32(gGicd + GICD_ICENABLER + 4u * (id / 32u)) = 1u << (id % 32u);
}

unsigned exynos5420_gic_ack(void)
{
	return REG32(gGicc + GICC_IAR);
}

void exynos5420_gic_eoi(unsigned int iar)
{
	REG32(gGicc + GICC_EOIR) = iar;
}

void exynos5420_gic_init(void)
{
	uint32_t i, regs;

	if (!gGicd) {
		gGicd = ml_io_map(EXY_GICD_PHYS, 0x1000);
		gGicc = ml_io_map(EXY_GICC_PHYS, 0x2000);
	}

	REG32(gGicd + GICD_CTLR) = 0;
	regs = (REG32(gGicd + GICD_TYPER) & 0x1fu) + 1u;
	for (i = 0; i < regs; i++) {
		REG32(gGicd + GICD_ICENABLER + 4u * i) = ~0u;
		REG32(gGicd + GICD_ICPENDR + 4u * i) = ~0u;
		REG32(gGicd + GICD_IGROUPR + 4u * i) = ~0u;
	}
	for (i = 0; i < 8u * regs; i++)
		REG32(gGicd + GICD_IPRIORITYR + 4u * i) = 0x80808080u;

	/* SPIs to CPU0: cpus=1 bring-up. */
	for (i = GIC_SPI_BASE; i < 32u * regs; i++)
		REG8(gGicd + GICD_ITARGETSR + i) = 0x01;
	REG8(gGicd + GICD_IPRIORITYR + EXY_MCT_L0_IRQ) = 0x00;

	REG32(gGicd + GICD_CTLR) = 3;
	REG32(gGicc + GICC_PMR) = 0xf0;
	REG32(gGicc + GICC_CTLR) = 0xf;
	REG32(gGicd + GICD_ISENABLER) = 1u << EXY_IPI_SGI;     /* SMP: IPI (banked SGI enable) */

	kprintf("PE_EXYNOS5420: GIC-400 up, %u lines, gicd=0x%08x gicc=0x%08x\n",
	        32u * regs, (unsigned)gGicd, (unsigned)gGicc);
}

/* Secondary core: banked SGI/PPI state and its CPU interface. */
void exynos5420_gic_cpu_init(void)
{
	uint32_t i;

	REG32(gGicd + GICD_ICENABLER) = ~0u;
	REG32(gGicd + GICD_ICPENDR) = ~0u;
	for (i = 0; i < 8u; i++)
		REG32(gGicd + GICD_IPRIORITYR + 4u * i) = 0x80808080u;
	REG32(gGicd + GICD_ISENABLER) = 1u << EXY_IPI_SGI;
	REG32(gGicc + GICC_PMR) = 0xf0;
	REG32(gGicc + GICC_CTLR) = 0xf;
}

void exynos5420_gic_set_target(unsigned int id, uint32_t cpumask)
{
	REG8(gGicd + GICD_ITARGETSR + id) = (uint8_t)cpumask;
}

volatile uint32_t gExySgiSent[4];

void exynos5420_gic_send_sgi(unsigned int cpu, unsigned int sgi)
{
	__asm__ volatile("dsb" ::: "memory");
	/* bit 15 NSATT: Group 1 SGI (what a non-secure write can raise anyway) */
	REG32(gGicd + GICD_SGIR) = (1u << (16u + cpu)) | (1u << 15) | sgi;
	gExySgiSent[cpu & 3u]++;
}

/* Platform IRQ table for drivers that live in pexpert (interrupt-driven, no polling). */
#define EXY_IRQ_MAX 256u
#define EXY_IRQ_CHAIN 4u                 /* shared lines, e.g. combined EINT16_31: power key + codec */
static exy_irq_handler_t gExyIrqHandler[EXY_IRQ_MAX][EXY_IRQ_CHAIN];
static void *gExyIrqArg[EXY_IRQ_MAX][EXY_IRQ_CHAIN];

int exynos5420_irq_register(unsigned int id, exy_irq_handler_t fn, void *arg, uint32_t cpumask)
{
	unsigned i;
	if (id < GIC_SPI_BASE || id >= EXY_IRQ_MAX || !fn)
		return -1;
	for (i = 0; i < EXY_IRQ_CHAIN && gExyIrqHandler[id][i]; i++)
		;
	if (i == EXY_IRQ_CHAIN)
		return -1;
	gExyIrqArg[id][i] = arg;
	__asm__ volatile("dmb ish" ::: "memory");
	gExyIrqHandler[id][i] = fn;
	exynos5420_gic_set_target(id, cpumask ? cpumask : 1u);
	exynos5420_gic_enable(id);
	return 0;
}

void exynos5420_handle_interrupt(void *context)
{
	for (;;) {
		uint32_t iar = exynos5420_gic_ack();
		uint32_t id = iar & 0x3ffu;

		if (id == GIC_SPURIOUS) {
			gExySpuriousCount++;
			return;
		}
		gExyIrqCount++;
		gExyLastIrq = id;

		if (id == EXY_MCT_L0_IRQ) {
			/* EOI before rtclock_intr(): it may switch context. */
			exynos5420_mct_ack();
			exynos5420_gic_eoi(iar);
			exynos5420_mct_tick(context);
			continue;
		}
		if (id > EXY_MCT_L0_IRQ && id <= EXY_MCT_L0_IRQ + 2u) {
			/* SMP: local tick of core 1/2 (MCT L1/L2) */
			exynos5420_mct_ack_cpu(id - EXY_MCT_L0_IRQ);
			exynos5420_gic_eoi(iar);
			exynos5420_mct_tick_secondary(context);
			continue;
		}
		if (id < GIC_SPI_BASE) {
			exynos5420_gic_eoi(iar);
			if (id == EXY_IPI_SGI)
				exynos5420_smp_ipi();
			continue;
		}
		if (id < EXY_IRQ_MAX && gExyIrqHandler[id][0]) {
			/* pexpert-owned line (touch/key EINTs, audio IDMA, ...): each handler quiets its own source */
			for (unsigned i = 0; i < EXY_IRQ_CHAIN && gExyIrqHandler[id][i]; i++)
				gExyIrqHandler[id][i](id, gExyIrqArg[id][i]);
			exynos5420_gic_eoi(iar);
			continue;
		}
		/* Level lines: mask until the driver re-enables after servicing. */
		exynos5420_gic_disable(id);
		exynos5420_gic_eoi(iar);
		irq_iokit_dispatch(id - GIC_SPI_BASE);
	}
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
