/*
 * Copyright 2013, winocm. <winocm@icloud.com>
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 * 
 *   Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 * 
 *   Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 * 
 *   If you are going to use this software in any form that does not involve
 *   releasing the source to this project or improving it, let me know beforehand.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * AST support for ARM
 */

#include <mach/mach_types.h>
#include <kern/debug.h>
#include <kern/processor.h>

unsigned int real_ncpus = 1;

void init_ast_check(processor_t processor)
{

}

void cause_ast_check(processor_t processor)
{
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    /* SGI 0 to the other core: its IRQ return runs ast_check()/ast_taken() */
    extern void exynos5420_smp_signal(int cpu);
    if (processor != current_processor())
        exynos5420_smp_signal(processor->cpu_id);
#endif
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* The scheduler queued work for an idle core sitting in WFI: wake it. */
void machine_signal_idle(processor_t processor)
{
    extern void exynos5420_smp_signal(int cpu);
    if (processor != current_processor())
        exynos5420_smp_signal(processor->cpu_id);
}
#endif

/*
 * Not safe to call with interrupts disabled.
 */
kern_return_t ml_interrupt_prewarm(uint64_t deadline)
{
    if (ml_get_interrupts_enabled() == FALSE) {
        panic("%s: Interrupts disabled?\n", __FUNCTION__);
    }
 	return KERN_SUCCESS;
}


#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * Exynos 5420 SMP (tri-core: iOS on A15 cores 0-2, cpu1mon on core 3).
 * Boot-arg cpus=N (default 1).  Core 0 builds cpu_data + processor for cores 1..N-1 and
 * processor_start()s them; cpu_start() -> exynos5420_smp_cpu_start() powers the core,
 * which enters arm_secondary_kernel_init() with the MMU on and kernel TTBRs loaded.
 */
#include <kern/cpu_data.h>
#include <kern/thread.h>
#include <kern/ast.h>
#include <kern/misc_protos.h>
#include <kern/kalloc.h>
#include <mach/machine.h>
#include <arm/cpu_data.h>
#include <arm/misc_protos.h>
#include <arm/pmap.h>
#include <pexpert/pexpert.h>

extern cpu_data_t *cpu_data_ptr[];
extern void init_vfp(void);
extern void cpu_init(void);
extern void pmap_asid_configure(void);
extern void slave_main(void *machine_param);
extern void exynos5420_smp_cpu_hw_init(int cpu);   /* pexpert: GIC CPU interface, MCT local tick */

#define EXY_SMP_CPUS_MAX    3       /* core 3 = cpu1mon */
#define EXY_IRQ_STACK_SIZE  8192

static uint8_t exy_irq_stacks[EXY_SMP_CPUS_MAX][EXY_IRQ_STACK_SIZE] __attribute__((aligned(64)));
volatile uint32_t exy_smp_ipi_count[4];
volatile uint32_t exy_smp_up_mask = 1;

void exynos5420_smp_start_cpus(void)
{
    uint32_t n = 1, cpu;

    if (!PE_parse_boot_argn("cpus", &n, sizeof(n)) || n < 2)
        return;
    if (n > EXY_SMP_CPUS_MAX)
        n = EXY_SMP_CPUS_MAX;

    real_ncpus = n;
    machine_info.max_cpus = n;
    machine_info.physical_cpu_max = n;
    machine_info.logical_cpu_max = n;

    for (cpu = 1; cpu < n; cpu++) {
        cpu_data_t *cdp = (cpu_data_t *)kalloc(sizeof(cpu_data_t));
        processor_t proc;
        kern_return_t kr;

        if (!cdp)
            panic("SMP: cpu_data alloc");
        bzero(cdp, sizeof(*cdp));
        proc = cpu_processor_alloc(FALSE);
        if (!proc)
            panic("SMP: processor alloc");
        cdp->cpu_this = cdp;
        cdp->cpu_number = cpu;
        cdp->cpu_phys_number = cpu;
        cdp->cpu_processor = proc;
        cdp->cpu_irq_stack_top = (vm_offset_t)&exy_irq_stacks[cpu][EXY_IRQ_STACK_SIZE];
        cdp->cpu_int_stack_top = cdp->cpu_irq_stack_top;
        cdp->cpu_pending_ast = AST_NONE;
        processor_init(proc, cpu, master_processor->processor_set);
        __asm__ volatile("dmb ish" ::: "memory");
        cpu_data_ptr[cpu] = cdp;

        kr = processor_start(proc);
        kprintf("SMP: processor_start(cpu%u) = %d, up mask 0x%x\n", cpu, kr, exy_smp_up_mask);
    }
    printf("SMP: %u cores configured (cpus=%u), up mask 0x%x\n", n, n, exy_smp_up_mask);
}

/* On the secondary core: MMU on, kernel TTBRs, VBAR = kernel vectors, IRQs masked. */
void arm_secondary_kernel_init(int cpu)
{
    cpu_data_t *cdp = cpu_data_ptr[cpu];
    processor_t proc = cdp->cpu_processor;
    thread_t idle = proc->idle_thread;

    /* A thread register before anything touches preemption counts */
    idle->machine.cpu_data = cdp;
    __asm__ volatile("mcr p15, 0, %0, c13, c0, 4" :: "r"(idle));
    __asm__ volatile("mcr p15, 0, %0, c13, c0, 3" :: "r"(0));

    init_vfp();
    cpu_init();
    pmap_asid_configure();
    exynos5420_smp_cpu_hw_init(cpu);
    cdp->cpu_running = TRUE;
    (void)hw_atomic_or(&exy_smp_up_mask, 1u << cpu);

    slave_main(NULL);
    /* NOTREACHED */
}

/* processor_start_thread() on the new core, splsched */
void slave_machine_init(__unused void *param)
{
    kprintf("SMP: cpu%d running (processor %p)\n", cpu_number(), current_processor());
}

/* SGI 0 */
void exynos5420_smp_ipi(void)
{
    exy_smp_ipi_count[cpu_number() & 3]++;
    ast_check(current_processor());
}
#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
