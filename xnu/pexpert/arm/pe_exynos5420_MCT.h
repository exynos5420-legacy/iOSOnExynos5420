/*
 * pe_exynos5420_MCT.h - Multi-Core Timer of the Exynos 5420: the 64-bit
 * global counter is the timebase, local timer L0 is the periodic tick.
 */

#ifndef _PEXPERT_EXYNOS5420_MCT_H_
#define _PEXPERT_EXYNOS5420_MCT_H_

#include <mach/mach_types.h>

#define EXY_MCT_PHYS            0x101C0000u
#define EXY_MCT_HZ              24000000u      /* XXTI */
#define EXY_MCT_L0_IRQ          152u           /* GIC ID: L0..L3 = SPI 120..123 */
#define EXY_TICK_HZ             1000u

#define MCT_G_CNT_L             0x100u
#define MCT_G_CNT_U             0x104u
#define MCT_G_CNT_WSTAT         0x110u
#define MCT_G_TCON              0x240u
#define MCT_G_INT_CSTAT         0x244u
#define MCT_G_INT_ENB           0x248u
#define MCT_G_WSTAT             0x24cu
#define MCT_G_TCON_START        (1u << 8)

#define MCT_L_BASE(cpu)         (0x300u + ((cpu) << 8))
#define MCT_L_TCNTB             0x00u
#define MCT_L_ICNTB             0x08u
#define MCT_L_TCON              0x20u
#define MCT_L_INT_CSTAT         0x30u
#define MCT_L_INT_ENB           0x34u
#define MCT_L_WSTAT             0x40u

#define MCT_L_TCON_TIMER_START  (1u << 0)
#define MCT_L_TCON_INT_START    (1u << 1)
#define MCT_L_TCON_INTERVAL     (1u << 2)
#define MCT_L_ICNTB_MANUAL      (1u << 31)

void        exynos5420_mct_init(void);              /* map + start the global counter */
void        exynos5420_timebase_init(void);         /* gPESocDispatch.timebase_init */
uint64_t    exynos5420_get_timebase(void);          /* gPESocDispatch.get_timebase  */
uint64_t    exynos5420_timer_value(void);           /* gPESocDispatch.timer_value   */
void        exynos5420_timer_enabled(int enable);   /* gPESocDispatch.timer_enabled */
void        exynos5420_mct_ack(void);
void        exynos5420_mct_tick(void *context);     /* from the GIC handler */
uint64_t    exynos5420_mct_count(void);
void        exynos5420_mct_local_start(uint32_t cpu);     /* SMP: L<cpu> periodic tick */
void        exynos5420_mct_ack_cpu(uint32_t cpu);
void        exynos5420_mct_tick_secondary(void *context);

extern volatile uint32_t gExyTickCount;

#endif /* _PEXPERT_EXYNOS5420_MCT_H_ */
