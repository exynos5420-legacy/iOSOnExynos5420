/*
 * pe_exynos5420_smp.c - Exynos 5420 secondary A15 cores, bring-up test.
 *
 * SMP step "park" (boot-arg smp_park=N, N = 1..2): core 0 powers A15 cores 1..N
 * (core 3 runs cpu1mon) into _exy_smp_entry.  The core turns its MMU on with a
 * private copy of the kernel L1 (plus an identity section for this code), moves to
 * the kernel VA, switches to core 0's live TTBR0/TTBR1/TTBCR, and parks in a C loop
 * with interrupts masked.  It never touches scheduler state.  Every 10 ms it records
 * an alive count, core 0's MCT tick count and a command word core 0 writes WITHOUT
 * cache maintenance: those show whether non-shareable kernel memory is coherent
 * between the cores.  Faults land in private vectors that record them and spin.
 * State: exy_smp_boot / exy_smp_dbg (mon.py sym), kprintf summary from core 0.
 */

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>
#include <arm/pmap.h>

#include "pe_exynos5420_MCT.h"
#include "pe_exynos5420_GIC.h"

#define KPRINTF_PREFIX          "PE_EXYNOS5420: SMP: "
#define REG32(a)                (*(volatile uint32_t *)(uintptr_t)(a))

#define EXY_SYSRAM_NS_PHYS      0x02073000u     /* +0x1C: secondary entry (5420 TZ: one vector) */
#define EXY_PMU_PHYS            0x10040000u
#define EXY_PMU_CORE_CFG(c)     (0x2000u + 0x80u * (c))
#define EXY_PMU_CORE_STAT(c)    (0x2004u + 0x80u * (c))
#define EXY_MON_CORE            3u              /* cpu1mon */
#define EXY_SMP_MAX             4u

extern unsigned long gPhysBase, gVirtBase;

/* Offsets are used by the entry assembly below: keep them in step. */
struct exy_smp_boot {
	volatile uint32_t entered[4];           /* 0x00 written by the core with caches off */
	uint32_t pad0[12];
	uint32_t boot_ttbr;                     /* 0x40 private L1 (PA | walk attrs) */
	uint32_t ttbcr;                         /* 0x44 core 0's live values */
	uint32_t ttbr0;                         /* 0x48 */
	uint32_t ttbr1;                         /* 0x4c */
	uint32_t dacr;                          /* 0x50 */
	uint32_t sctlr;                         /* 0x54 */
	uint32_t prrr;                          /* 0x58 */
	uint32_t nmrr;                          /* 0x5c */
	uint32_t stack[4];                      /* 0x60 SVC stack top (VA) */
	uint32_t exc_stack[4];                  /* 0x70 ABT/UND/IRQ/FIQ stack top (VA) */
	uint32_t vbar;                          /* 0x80 */
	uint32_t mct;                           /* 0x84 MCT VA */
	uint32_t mode;                          /* 0x88 0 = park test, 1 = join the kernel */
	uint32_t pad1[13];
	volatile uint32_t cmd;                  /* 0xc0 core 0 writes it with no cache maintenance */
	uint32_t pad2[15];
};

struct exy_smp_dbg {                            /* one cache line per core */
	volatile uint32_t alive;                /* 0x00 */
	volatile uint32_t state;                /* 0x04 1 = in C, 2 = parked */
	volatile uint32_t seen_tick;            /* 0x08 gExyTickCount as this core reads it */
	volatile uint32_t seen_cmd;             /* 0x0c exy_smp_boot.cmd as this core reads it */
	uint32_t mpidr, sctlr, actlr, ttbr0;    /* 0x10 */
	uint32_t ttbr1, ttbcr, cpsr, sp;        /* 0x20 */
	volatile uint32_t fault_kind;           /* 0x30 1 und 2 svc 3 pabt 4 dabt 6 irq 7 fiq */
	volatile uint32_t fault_pc;             /* 0x34 */
	volatile uint32_t dfsr, dfar;           /* 0x38 */
};

struct exy_smp_boot exy_smp_boot __attribute__((aligned(64)));
struct exy_smp_dbg exy_smp_dbg[EXY_SMP_MAX] __attribute__((aligned(64)));
/* ld64 caps __bss alignment at 4 KiB: carve the 16 KiB-aligned boot L1 out of 32 KiB. */
uint32_t exy_smp_l1_raw[8192] __attribute__((aligned(64)));
static uint32_t *exy_smp_l1;
static uint8_t exy_smp_stack[EXY_SMP_MAX][8192] __attribute__((aligned(64)));
static uint8_t exy_smp_exc_stack[EXY_SMP_MAX][1024] __attribute__((aligned(64)));

extern char exy_smp_entry[], exy_smp_park_vectors[], ExceptionVectorsBase[];
extern volatile uint32_t exy_smp_up_mask;              /* osfmk/arm/mp.c */
extern void arm_secondary_kernel_init(int cpu);        /* osfmk/arm/mp.c */

/*
 * Secondary entry, physical, MMU off, NS SVC (what sboot's WFE loop hands over).
 * r4 = cpu, r11 = &exy_smp_boot (PA, then VA).
 */
__asm__(
"	.text\n"
"	.align	6\n"
"	.code	32\n"
"	.globl	_exy_smp_entry\n"
"_exy_smp_entry:\n"
"	cpsid	aif, #0x13\n"
"	mrc	p15, 0, r4, c0, c0, 5\n"
"	and	r4, r4, #3\n"
"	adr	r12, Lexy_smp_rel\n"
"	ldr	r0, [r12]\n"
"	add	r11, r12, r0\n"
"	ldr	r1, [r11, r4, lsl #2]\n"
"	add	r1, r1, #1\n"
"	str	r1, [r11, r4, lsl #2]\n"
"	dsb\n"
"	mov	r0, #0\n"
"	mcr	p15, 0, r0, c7, c5, 0\n"        /* ICIALLU */
"	mcr	p15, 0, r0, c7, c5, 6\n"        /* BPIALL */
"	mcr	p15, 0, r0, c8, c7, 0\n"        /* TLBIALL */
"	dsb\n"
"	isb\n"
"	mrc	p15, 0, r0, c1, c0, 1\n"
"	orr	r0, r0, #0x40\n"                /* ACTLR.SMP: join coherency */
"	mcr	p15, 0, r0, c1, c0, 1\n"
"	isb\n"
"	mov	r0, #0\n"
"	mcr	p15, 0, r0, c2, c0, 2\n"        /* TTBCR = 0: boot L1 covers everything */
"	ldr	r0, [r11, #0x40]\n"
"	mcr	p15, 0, r0, c2, c0, 0\n"
"	ldr	r0, [r11, #0x50]\n"
"	mcr	p15, 0, r0, c3, c0, 0\n"
"	ldr	r0, [r11, #0x58]\n"
"	mcr	p15, 0, r0, c10, c2, 0\n"
"	ldr	r0, [r11, #0x5c]\n"
"	mcr	p15, 0, r0, c10, c2, 1\n"
"	mov	r0, #0\n"
"	mcr	p15, 0, r0, c13, c0, 1\n"       /* CONTEXTIDR: kernel ASID */
"	isb\n"
"	ldr	r0, [r11, #0x54]\n"
"	ldr	r5, Lexy_smp_va\n"
"	mcr	p15, 0, r0, c1, c0, 0\n"        /* MMU + caches on (identity section) */
"	isb\n"
"	bx	r5\n"
"Lexy_smp_rel:\n"
"	.long	_exy_smp_boot - Lexy_smp_rel\n"
"Lexy_smp_va:\n"
"	.long	Lexy_smp_virt\n"
"Lexy_smp_virt:\n"
"	ldr	r11, Lexy_smp_boot_va\n"
"	ldr	r0, [r11, #0x4c]\n"
"	mcr	p15, 0, r0, c2, c0, 1\n"
"	ldr	r0, [r11, #0x48]\n"
"	mcr	p15, 0, r0, c2, c0, 0\n"
"	ldr	r0, [r11, #0x44]\n"
"	mcr	p15, 0, r0, c2, c0, 2\n"
"	isb\n"
"	mov	r0, #0\n"
"	mcr	p15, 0, r0, c8, c7, 0\n"
"	mcr	p15, 0, r0, c7, c5, 0\n"
"	dsb\n"
"	isb\n"
"	ldr	r0, [r11, #0x80]\n"
"	mcr	p15, 0, r0, c12, c0, 0\n"       /* VBAR */
"	add	r1, r11, #0x70\n"
"	ldr	r1, [r1, r4, lsl #2]\n"
"	cps	#0x17\n"
"	mov	sp, r1\n"
"	cps	#0x1b\n"
"	mov	sp, r1\n"
"	cps	#0x12\n"
"	mov	sp, r1\n"
"	cps	#0x11\n"
"	mov	sp, r1\n"
"	cps	#0x13\n"
"	add	r1, r11, #0x60\n"
"	ldr	sp, [r1, r4, lsl #2]\n"
"	mov	r0, r4\n"
"	ldr	r3, Lexy_smp_main\n"
"	blx	r3\n"
"1:	wfe\n"
"	b	1b\n"
"Lexy_smp_boot_va:\n"
"	.long	_exy_smp_boot\n"
"Lexy_smp_main:\n"
"	.long	_exy_smp_secondary_main\n"
"\n"
"	.align	5\n"
"	.globl	_exy_smp_park_vectors\n"
"_exy_smp_park_vectors:\n"
"	b	.\n"
"	b	Lexy_pv_und\n"
"	b	Lexy_pv_svc\n"
"	b	Lexy_pv_pabt\n"
"	b	Lexy_pv_dabt\n"
"	b	.\n"
"	b	Lexy_pv_irq\n"
"	b	Lexy_pv_fiq\n"
"Lexy_pv_und:	mov	r2, #1\n"
"	b	Lexy_pv_rec\n"
"Lexy_pv_svc:	mov	r2, #2\n"
"	b	Lexy_pv_rec\n"
"Lexy_pv_pabt:	mov	r2, #3\n"
"	b	Lexy_pv_rec\n"
"Lexy_pv_dabt:	mov	r2, #4\n"
"	b	Lexy_pv_rec\n"
"Lexy_pv_irq:	mov	r2, #6\n"
"	b	Lexy_pv_rec\n"
"Lexy_pv_fiq:	mov	r2, #7\n"
"Lexy_pv_rec:\n"
"	mrc	p15, 0, r0, c0, c0, 5\n"
"	and	r0, r0, #3\n"
"	ldr	r1, Lexy_pv_dbg\n"
"	add	r1, r1, r0, lsl #6\n"
"	str	r2, [r1, #0x30]\n"
"	str	lr, [r1, #0x34]\n"
"	mrc	p15, 0, r0, c5, c0, 0\n"
"	str	r0, [r1, #0x38]\n"
"	mrc	p15, 0, r0, c6, c0, 0\n"
"	str	r0, [r1, #0x3c]\n"
"	dsb\n"
"	mcr	p15, 0, r1, c7, c10, 1\n"       /* DCCMVAC: visible to cpu1mon/core 0 */
"	dsb\n"
"2:	wfe\n"
"	b	2b\n"
"Lexy_pv_dbg:\n"
"	.long	_exy_smp_dbg\n"
"	.text\n"
);

static inline void dc_clean(volatile void *p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"((uintptr_t)p & ~63u) : "memory");
}

static inline void dc_clean_inv(volatile void *p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"((uintptr_t)p & ~63u) : "memory");
}

static inline void dc_inv(volatile void *p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c6, 1" :: "r"((uintptr_t)p & ~63u) : "memory");
}

static void dc_clean_range(void *p, uint32_t len)
{
	uintptr_t a = (uintptr_t)p & ~63u, e = (uintptr_t)p + len;
	for (; a < e; a += 64)
		dc_clean_inv((void *)a);
	__asm__ volatile("dsb" ::: "memory");
}

static inline uint32_t k2p(const void *va)
{
	return (uint32_t)((uintptr_t)va - gVirtBase + gPhysBase);
}

/* Runs on the secondary core, ARM state, MMU on, interrupts masked. */
__attribute__((target("arm"), noinline, used))
void exy_smp_secondary_main(uint32_t cpu)
{
	volatile struct exy_smp_dbg *d = &exy_smp_dbg[cpu];
	uint32_t mct = exy_smp_boot.mct, last, v;

	__asm__ volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(v)); d->mpidr = v;
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(v)); d->sctlr = v;
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 1" : "=r"(v)); d->actlr = v;
	__asm__ volatile("mrc p15, 0, %0, c2, c0, 0" : "=r"(v)); d->ttbr0 = v;
	__asm__ volatile("mrc p15, 0, %0, c2, c0, 1" : "=r"(v)); d->ttbr1 = v;
	__asm__ volatile("mrc p15, 0, %0, c2, c0, 2" : "=r"(v)); d->ttbcr = v;
	__asm__ volatile("mrs %0, cpsr" : "=r"(v)); d->cpsr = v;
	__asm__ volatile("mov %0, sp" : "=r"(v)); d->sp = v;
	d->state = 1;
	__asm__ volatile("dsb" ::: "memory");
	dc_clean(d);
	__asm__ volatile("dsb" ::: "memory");

	if (exy_smp_boot.mode == 1) {
		d->state = 3;
		dc_clean(d);
		__asm__ volatile("dsb" ::: "memory");
		arm_secondary_kernel_init((int)cpu);    /* never returns */
		d->state = 0xdead;
		for (;;)
			__asm__ volatile("wfe");
	}

	last = REG32(mct + MCT_G_CNT_L);
	for (;;) {
		while (REG32(mct + MCT_G_CNT_L) - last < EXY_MCT_HZ / 100u)
			;
		last += EXY_MCT_HZ / 100u;
		d->alive++;
		d->seen_tick = gExyTickCount;
		d->seen_cmd = exy_smp_boot.cmd;
		d->state = 2;
		__asm__ volatile("dsb" ::: "memory");
		dc_clean(d);
		__asm__ volatile("dsb" ::: "memory");
	}
}

static void mct_delay_us(uint32_t us)
{
	uint64_t t0 = exynos5420_mct_count();
	while (exynos5420_mct_count() - t0 < (uint64_t)us * (EXY_MCT_HZ / 1000000u))
		;
}

static void smp_print(uint32_t cpu)
{
	volatile struct exy_smp_dbg *d = &exy_smp_dbg[cpu];

	dc_inv(d);
	__asm__ volatile("dsb" ::: "memory");
	kprintf(KPRINTF_PREFIX "cpu%u state %u alive %u tick %u (core0 %u) cmd %08x fault %u pc %08x dfsr %08x dfar %08x\n",
	        cpu, d->state, d->alive, d->seen_tick, gExyTickCount, d->seen_cmd,
	        d->fault_kind, d->fault_pc, d->dfsr, d->dfar);
	kprintf(KPRINTF_PREFIX "cpu%u mpidr %08x sctlr %08x actlr %08x ttbr0 %08x ttbr1 %08x ttbcr %x cpsr %08x sp %08x\n",
	        cpu, d->mpidr, d->sctlr, d->actlr, d->ttbr0, d->ttbr1, d->ttbcr, d->cpsr, d->sp);
}

static vm_offset_t smp_sysram, smp_pmu;
static uint32_t smp_entry_pa;

/* Boot table, stacks and core 0's MMU state for the secondary entry.  mode 0 = park, 1 = kernel. */
static void smp_prepare(uint32_t mode)
{
	struct exy_smp_boot *b = &exy_smp_boot;
	uint32_t cpu, mb;

	__asm__ volatile("mrc p15, 0, %0, c2, c0, 2" : "=r"(b->ttbcr));
	__asm__ volatile("mrc p15, 0, %0, c2, c0, 0" : "=r"(b->ttbr0));
	__asm__ volatile("mrc p15, 0, %0, c2, c0, 1" : "=r"(b->ttbr1));
	__asm__ volatile("mrc p15, 0, %0, c3, c0, 0" : "=r"(b->dacr));
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(b->sctlr));
	__asm__ volatile("mrc p15, 0, %0, c10, c2, 0" : "=r"(b->prrr));
	__asm__ volatile("mrc p15, 0, %0, c10, c2, 1" : "=r"(b->nmrr));

	/* Private boot L1: the kernel's (TTBR1) table + identity sections for the entry code. */
	exy_smp_l1 = (uint32_t *)(((uintptr_t)exy_smp_l1_raw + 0x3fffu) & ~(uintptr_t)0x3fffu);
	bcopy((void *)(uintptr_t)((b->ttbr1 & ~0x3fffu) - gPhysBase + gVirtBase), exy_smp_l1, 0x4000);
	smp_entry_pa = k2p(exy_smp_entry);
	mb = smp_entry_pa >> 20;
	exy_smp_l1[mb] = (mb << 20) | 0x1040e;          /* section, AP=01 priv RW, C B, S */
	exy_smp_l1[mb + 1] = ((mb + 1) << 20) | 0x1040e;
	dc_clean_range(exy_smp_l1, 0x4000);
	b->boot_ttbr = k2p(exy_smp_l1) | (b->ttbr1 & 0x7fu);

	for (cpu = 0; cpu < EXY_SMP_MAX; cpu++) {
		b->stack[cpu] = (uint32_t)(uintptr_t)&exy_smp_stack[cpu][sizeof(exy_smp_stack[cpu])];
		b->exc_stack[cpu] = (uint32_t)(uintptr_t)&exy_smp_exc_stack[cpu][sizeof(exy_smp_exc_stack[cpu])];
	}
	b->mode = mode;
	b->vbar = (uint32_t)(uintptr_t)(mode ? ExceptionVectorsBase : exy_smp_park_vectors);
	b->mct = (uint32_t)ml_io_map(EXY_MCT_PHYS, 0x1000);
	b->cmd = 0;
	dc_clean_range(b, sizeof(*b));
	dc_clean_range(exy_smp_dbg, sizeof(exy_smp_dbg));

	if (!smp_sysram) {
		smp_sysram = ml_io_map(EXY_SYSRAM_NS_PHYS, 0x1000);
		smp_pmu = ml_io_map(EXY_PMU_PHYS, 0x3000);
	}
	kprintf(KPRINTF_PREFIX "mode %u entry %08x boot_ttbr %08x ttbr0 %08x ttbr1 %08x ttbcr %x sctlr %08x vbar %08x\n",
	        mode, smp_entry_pa, b->boot_ttbr, b->ttbr0, b->ttbr1, b->ttbcr, b->sctlr, b->vbar);
	for (cpu = 0; cpu < EXY_SMP_MAX; cpu++)
		kprintf(KPRINTF_PREFIX "core%u PMU status %08x\n", cpu, REG32(smp_pmu + EXY_PMU_CORE_STAT(cpu)));
}

/* Vector -> SYSRAM_NS + 0x1C, power the core, SEV until it checks in.  Returns TRUE once it entered. */
static boolean_t smp_power_on(uint32_t cpu)
{
	struct exy_smp_boot *b = &exy_smp_boot;
	uint32_t seen, v, i;

	if (cpu == 0 || cpu >= EXY_MON_CORE)
		return FALSE;                   /* core 3 runs cpu1mon */
	dc_inv(&b->entered[0]);
	__asm__ volatile("dsb" ::: "memory");
	seen = b->entered[cpu];
	REG32(smp_sysram + 0x1c) = smp_entry_pa;
	__asm__ volatile("dsb" ::: "memory");
	v = REG32(smp_pmu + EXY_PMU_CORE_STAT(cpu));
	if ((v & 3u) != 3u) {
		REG32(smp_pmu + EXY_PMU_CORE_CFG(cpu)) = 3u;
		for (i = 0; i < 1000 && (REG32(smp_pmu + EXY_PMU_CORE_STAT(cpu)) & 3u) != 3u; i++)
			mct_delay_us(10);
	}
	/* sboot holds the core in WFE until it sees the vector: keep signalling */
	for (i = 0; i < 2000; i++) {
		__asm__ volatile("dsb\n\tsev" ::: "memory");
		dc_inv(&b->entered[0]);
		__asm__ volatile("dsb" ::: "memory");
		if (b->entered[cpu] != seen)
			break;
		mct_delay_us(100);
	}
	kprintf(KPRINTF_PREFIX "cpu%u: PMU %08x -> %08x, entered %u (%s, %u us)\n", cpu, v,
	        REG32(smp_pmu + EXY_PMU_CORE_STAT(cpu)), b->entered[cpu],
	        b->entered[cpu] != seen ? "ok" : "NO ENTRY", i * 100u);
	return b->entered[cpu] != seen;
}

void exynos5420_smp_park_test(void)
{
	uint32_t n = 0, cpu;

	if (!PE_parse_boot_argn("smp_park", &n, sizeof(n)) || n == 0)
		return;
	if (n >= EXY_MON_CORE)
		n = EXY_MON_CORE - 1;
	smp_prepare(0);
	for (cpu = 1; cpu <= n; cpu++) {
		smp_power_on(cpu);
		mct_delay_us(20000);
		smp_print(cpu);
	}
	/* Coherency probe: plain store, no cache maintenance on this side. */
	exy_smp_boot.cmd = 0x5a5a0001u;
	__asm__ volatile("dsb" ::: "memory");
	mct_delay_us(50000);
	for (cpu = 1; cpu <= n; cpu++)
		smp_print(cpu);
	kprintf(KPRINTF_PREFIX "park test done (cmd %08x: cores reporting it see core 0's cached stores)\n", exy_smp_boot.cmd);
}

/* cpu_start() for a secondary: called by processor_start() on core 0. */
kern_return_t exynos5420_smp_cpu_start(int cpu)
{
	static boolean_t prepared;
	uint32_t i;

	if (!prepared) {
		smp_prepare(1);
		prepared = TRUE;
	}
	if (!smp_power_on((uint32_t)cpu)) {
		smp_print((uint32_t)cpu);
		return KERN_FAILURE;
	}
	/* wait (1 s) for arm_secondary_kernel_init() to report the core up */
	for (i = 0; i < 10000 && !(exy_smp_up_mask & (1u << cpu)); i++)
		mct_delay_us(100);
	smp_print((uint32_t)cpu);
	if (!(exy_smp_up_mask & (1u << cpu))) {
		kprintf(KPRINTF_PREFIX "cpu%d entered but did not come up\n", cpu);
		return KERN_FAILURE;
	}
	kprintf(KPRINTF_PREFIX "cpu%d up after %u us\n", cpu, i * 100u);
	return KERN_SUCCESS;
}

/* On the secondary, from arm_secondary_kernel_init(): its banked GIC state and local tick. */
void exynos5420_smp_cpu_hw_init(int cpu)
{
	exynos5420_gic_cpu_init();
	exynos5420_gic_set_target(EXY_MCT_L0_IRQ + (uint32_t)cpu, 1u << cpu);
	exynos5420_mct_local_start((uint32_t)cpu);
	exynos5420_gic_enable(EXY_MCT_L0_IRQ + (uint32_t)cpu);
}

void exynos5420_smp_signal(int cpu)
{
	if (cpu >= 0 && cpu < (int)EXY_MON_CORE && (exy_smp_up_mask & (1u << cpu)))
		exynos5420_gic_send_sgi((unsigned)cpu, EXY_IPI_SGI);
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
