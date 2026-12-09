/*
 * pe_exynos5420_GIC.h - GIC-400 interrupt controller of the Exynos 5420
 * (Galaxy Tab S 10.5, chagallte).
 *
 * The kernel runs non-secure (sboot keeps the secure side), so IGROUPR is
 * RAZ/WI and every line arrives as an IRQ.  The CPU interface is the
 * standard banked one; there is no per-CPU register stride like the 4412.
 */

#ifndef _PEXPERT_EXYNOS5420_GIC_H_
#define _PEXPERT_EXYNOS5420_GIC_H_

#include <mach/mach_types.h>

#define EXY_GICD_PHYS           0x10481000u
#define EXY_GICC_PHYS           0x10482000u

#define GICD_CTLR               0x000u
#define GICD_TYPER              0x004u
#define GICD_IGROUPR            0x080u
#define GICD_ISENABLER          0x100u
#define GICD_ICENABLER          0x180u
#define GICD_ISPENDR            0x200u
#define GICD_ICPENDR            0x280u
#define GICD_IPRIORITYR         0x400u
#define GICD_ITARGETSR          0x800u
#define GICD_SGIR               0xf00u

#define GICC_CTLR               0x000u
#define GICC_PMR                0x004u
#define GICC_IAR                0x00cu
#define GICC_EOIR               0x010u

#define GIC_SPURIOUS            1023u
#define GIC_SPI_BASE            32u      /* IOKit numbers lines from the first SPI */
#define EXY_IPI_SGI             0u       /* SMP: cause_ast_check / machine_signal_idle */

void exynos5420_gic_cpu_init(void);
void exynos5420_gic_set_target(unsigned int id, uint32_t cpumask);
void exynos5420_gic_send_sgi(unsigned int cpu, unsigned int sgi);
void exynos5420_smp_ipi(void);

void        exynos5420_gic_init(void);                  /* gPESocDispatch.interrupt_init */
void        exynos5420_gic_enable(unsigned int id);     /* raw GIC ID */
typedef void (*exy_irq_handler_t)(unsigned int id, void *arg);
/* claim a GIC line (raw ID >= 32) for a pexpert driver; routed to cpumask (0 = core 0) and enabled */
int         exynos5420_irq_register(unsigned int id, exy_irq_handler_t fn, void *arg, uint32_t cpumask);

/* audio (pe_exynos5420_audio.c) */
typedef void (*exy_audio_period_fn)(void *arg);
int         exy_audio_init(void);
int         exy_audio_start(uint32_t phys, uint32_t bytes, uint32_t period_bytes, uint32_t vol,
                            exy_audio_period_fn cb, void *arg);
void        exy_audio_stop(void);
uint32_t    exy_audio_position(void);
void        exy_audio_volume(uint32_t vol, int mute);
void        exynos5420_gic_disable(unsigned int id);
unsigned    exynos5420_gic_ack(void);                   /* IAR, GIC_SPURIOUS if none */
void        exynos5420_gic_eoi(unsigned int iar);
void        exynos5420_handle_interrupt(void *context); /* gPESocDispatch.handle_interrupt */

#endif /* _PEXPERT_EXYNOS5420_GIC_H_ */
