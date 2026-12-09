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
 * ARM trap handlers.
 */

#include <mach/mach_types.h>
#include <mach/mach_traps.h>
#include <mach/thread_status.h>
#include <mach_assert.h>
#include <mach_kdp.h>
#include <kern/thread.h>
#include <kern/kalloc.h>
#include <stdarg.h>
#include <vm/vm_kern.h>
#include <vm/pmap.h>
#include <stdarg.h>
#include <machine/machine_routines.h>
#include <arm/misc_protos.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/boot.h>
#include <pexpert/arm/protos.h>
#include <vm/vm_fault.h>
#include <vm/vm_kern.h>         /* For kernel_map */
#include <libkern/OSByteOrder.h>
#include <libsa/string.h>
#include <arm/armops.h>
#if defined(BOARD_CONFIG_QSD8250_LEO)
#include "ios7lab_fault_witness.h"
#endif
struct proc;
extern char *proc_name_address(void *p);
extern int proc_pid(struct proc *p);

#define ANSI_COLOR_RED     "\x1b[31m"
#define ANSI_COLOR_GREEN   "\x1b[32m"
#define ANSI_COLOR_YELLOW  "\x1b[33m"
#define ANSI_COLOR_BLUE    "\x1b[34m"
#define ANSI_COLOR_MAGENTA "\x1b[35m"
#define ANSI_COLOR_CYAN    "\x1b[36m"
#define ANSI_COLOR_RESET   "\x1b[0m"


/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)

#include <kern/misc_protos.h>
#include <libkern/OSAtomic.h>
#include <sys/errno.h>
static volatile UInt32 ios7leo_dyld_phase;
static task_t ios7leo_dyld_task;
static arm_saved_state_t ios7leo_dyld_state;
static boolean_t ios7leo_dyld_matches(thread_t thread,arm_saved_state_t *state,uint32_t instruction)
{
    uint64_t info;
    if(!thread || !thread->task || !thread->task->bsd_info ||
       (state->cpsr & 0x3fU)!=0x10U || instruction!=0xfedeffe7U ||
       proc_pid(thread->task->bsd_info)!=1 ||
       strcmp(proc_name_address(thread->task->bsd_info),"launchd")!=0 ||
       thread->task->all_image_info_size!=0xa4U) return FALSE;
    info=thread->task->all_image_info_addr;
    /* Current pinned dyld offsets; no assumed ASLR slide or direct user dereference. */
    if(info<0x20bc8U+0x1000U || info>=0x40000000ULL ||
       info+0xa4U>0x40000000ULL || info+0x278d8U+512U>0x40000000ULL) return FALSE;
    return state->pc==info-0x20bc8U && state->r[0]==info+0x278d8U;
}

static boolean_t ios7leo_dyld_repeat(task_t task,arm_saved_state_t *state)
{
    if(ios7leo_dyld_phase!=2U) return FALSE;
    OSMemoryBarrier();
    return task==ios7leo_dyld_task && bcmp(state,&ios7leo_dyld_state,sizeof(*state))==0;
}
__attribute__((noinline)) static void ios7leo_dyld_witness(task_t task,arm_saved_state_t *state)
{
    char message[512];vm_size_t copied=0;unsigned used=0,index;int error;
    if(!OSCompareAndSwap(0U,1U,&ios7leo_dyld_phase)) return;
    ios7leo_dyld_task=task;ios7leo_dyld_state=*state;
    bzero(message,sizeof(message));
    error=copyinstr((user_addr_t)state->r[0],message,sizeof(message),&copied);
    message[sizeof(message)-1]=0;
    printf("Leo DYLD witness err=%d len=%u trunc=%u\n",error,(unsigned)copied,(unsigned)(error==ENAMETOOLONG));
    if(error==0 || error==ENAMETOOLONG) {
        while(used<sizeof(message)-1 && message[used]) {
            unsigned char ch=(unsigned char)message[used];
            if(ch<0x20U || ch>0x7eU) message[used]='?';
            ++used;
        }
        for(index=0;index<used;index+=48U) {
            unsigned count=used-index;if(count>48U)count=48U;
            printf("dyld> %.*s\n",(int)count,message+index);
        }
        if(!used)printf("dyld> <empty>\n");
    } else printf("dyld> <copy failed; no data printed>\n");
    OSMemoryBarrier();ios7leo_dyld_phase=2U;
}

#endif
/* IOS7LEO_DYLD_END */
typedef enum {
    SLEH_ABORT_TYPE_PREFETCH_ABORT = 3,
    SLEH_ABORT_TYPE_DATA_ABORT = 4,
} sleh_abort_reasons;

void doexception(int exc, mach_exception_code_t code,
                 mach_exception_subcode_t sub)
{
    mach_exception_data_type_t codes[EXCEPTION_CODE_MAX];

    codes[0] = code;
    codes[1] = sub;
    exception_triage(exc, codes, 2);
}

/**
 * ifsr_to_human
 *
 * Return a human readable representation of the IFSR bits.
 */
static char *ifsr_to_human(uint32_t ifsr)
{
    switch ((ifsr & 0xF)) {
    case 0:
        return "No function, reset value";
    case 1:
        return "Alignment fault";
    case 2:
        return "Debug event fault";
    case 3:
        return "Access flag fault on section";
    case 4:
        return "No function";
    case 5:
        return "Translation fault on section";
    case 6:
        return "Access flag fault on page";
    case 7:
        return "Translation fault on page";
    case 8:
        return "Precise external abort";
    case 9:
        return "Domain fault on section";
    case 10:
        return "No function";
    case 11:
        return "Domain fault on page";
    case 12:
        return "External abort on translation, level one";
    case 13:
        return "Permission fault on section";
    case 14:
        return "External abort on translation, level two";
    case 15:
        return "Permission fault on page";
    default:
        return "Unknown";
    }
    return "Unknown";
}

/**
 * sleh_fatal_exception
 */
void sleh_fatal_exception(abort_information_context_t * arm_ctx, char *message)
{
#if defined(BOARD_CONFIG_QSD8250_LEO)
    extern int ios7leo_fatal_report(unsigned int,unsigned int,unsigned int,
        unsigned int,unsigned int,unsigned int,unsigned int,const char *);
    /* Saved exception fields from the original vector context, no new probes.
     * Ordinary fatal handler/Debugger/Halt_system below stays byte-for-byte. */
    if(arm_ctx) ios7leo_fatal_report(0xf102U,
       ((unsigned int)__builtin_return_address(0)) & ~1U,
       arm_ctx->pc,arm_ctx->lr,arm_ctx->far,arm_ctx->fsr,15U,message);
    else ios7leo_fatal_report(0xf102U,
       ((unsigned int)__builtin_return_address(0)) & ~1U,0,0,0,0,0,message);
#endif
    debug_mode = TRUE;
    printf("Fatal exception: %s\n", message);
    printf("ARM register state: (saved state %p)\n"
           "  r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
           "  r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
           "  r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
           " r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
           "cpsr: 0x%08x fsr: 0x%08x far: 0x%08x\n", arm_ctx,
           arm_ctx->r[0], arm_ctx->r[1], arm_ctx->r[2], arm_ctx->r[3],
           arm_ctx->r[4], arm_ctx->r[5], arm_ctx->r[6], arm_ctx->r[7],
           arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10], arm_ctx->r[11],
           arm_ctx->r[12], arm_ctx->sp, arm_ctx->lr, arm_ctx->pc, arm_ctx->cpsr,
           arm_ctx->fsr, arm_ctx->far);
    printf("Current thread: %p\n", current_thread());

    uint32_t ttbcr, ttbr0, ttbr1;
    __asm__ __volatile__("mrc p15, 0, %0, c2, c0, 0":"=r"(ttbr0));
    __asm__ __volatile__("mrc p15, 0, %0, c2, c0, 1":"=r"(ttbr1));
    __asm__ __volatile__("mrc p15, 0, %0, c2, c0, 2":"=r"(ttbcr));

    printf("Control registers:\n"
           "  ttbcr: 0x%08x  ttbr0:  0x%08x  ttbr1:  0x%08x\n",
           ttbcr, ttbr0, ttbr1);
#if defined(BOARD_CONFIG_S5L8740_N31)
    kprintf("FATAL EXCEPTION: %s pc=0x%08x lr=0x%08x sp=0x%08x cpsr=0x%08x fsr=0x%08x far=0x%08x\n",
            message ? message : "?",
            arm_ctx ? arm_ctx->pc : 0u, arm_ctx ? arm_ctx->lr : 0u,
            arm_ctx ? arm_ctx->sp : 0u, arm_ctx ? arm_ctx->cpsr : 0u,
            arm_ctx ? arm_ctx->fsr : 0u, arm_ctx ? arm_ctx->far : 0u);
    {
        extern void n31_panic_halt(void);
        n31_panic_halt();
    }
#endif
    Debugger("fatal exception");
    printf("We are hanging here ...\n");

    Halt_system();
}

/**
 * sleh_abort
 *
 * Handle prefetch and data aborts. (EXC_BAD_ACCESS IS NOT HERE YET)
 */
/* IOS7LEO_INSTALLD_WITNESS_BEGIN */
#if BOARD_CONFIG_QSD8250_LEO
static volatile UInt32 ios7leo_installd_observed;
__attribute__((noinline)) static void
ios7leo_installd_fault(thread_t thread, const abort_information_context_t *ctx,
                      kern_return_t fault_result)
{
    uint32_t instruction[4] = {0,0,0,0};
    uint32_t pc=ctx->pc, far=ctx->far, fsr=ctx->fsr, psr=ctx->cpsr;
    int error;
    if(!thread || !thread->task || !thread->task->bsd_info ||
       (psr & 0x1fU)!=0x10U ||
       strcmp(proc_name_address(thread->task->bsd_info), "installd")!=0 ||
       !OSCompareAndSwap(0U,1U,&ios7leo_installd_observed)) return;
    /* One existing failed data abort, after the original IRQ-enable point.
     * No recovery/retry or protection change; preserve exception delivery. */
    printf("Leo installd fault result=%d FSR=%08x FAR=%08x\n",
           (int)fault_result,(unsigned)fsr,(unsigned)far);
    printf("Leo installd PC=%08x CPSR=%08x WNR=%u\n",
           (unsigned)pc,(unsigned)psr,(unsigned)((fsr>>11)&1U));
    if(pc<0x1004U || pc>0x40000000U-12U) {
        printf("Leo installd instruction range rejected\n");
        return;
    }
    error=copyin((user_addr_t)(pc-4U),instruction,sizeof(instruction));
    printf("Leo installd instruction copyin=%d start=%08x bytes=16\n",
           error,(unsigned)(pc-4U));
    if(error==0)
        printf("Leo installd LE32 %08x %08x %08x %08x\n",
               (unsigned)instruction[0],(unsigned)instruction[1],
               (unsigned)instruction[2],(unsigned)instruction[3]);
}
#endif
/* IOS7LEO_INSTALLD_WITNESS_END */

#if BOARD_CONFIG_QSD8250_LEO
#include "ios7leo_data_abort037.h"
#include "IOS7LeoAppFault057.h"
#endif

/*
 * Emulate user-mode ARM/Thumb unaligned LDM/STM/LDRD/STRD faults (needed for
 * ARMv6 iPhone OS 1.x/2.x binaries where gcc-4.0 emits LDM/STM/LDRD/STRD on
 * 2-byte aligned buffers, e.g. CoreFoundation binary plist writer).
 * Returns TRUE if emulated and PC advanced, FALSE if unhandled.
 */
static uint32_t arm_ctx_get_reg(const abort_information_context_t *ctx, unsigned reg)
{
    if (reg < 13u) return ctx->r[reg];
    if (reg == 13u) return ctx->sp;
    if (reg == 14u) return ctx->lr;
    return ctx->pc + ((ctx->cpsr & 0x20u) ? 4u : 8u);
}

static void arm_ctx_set_reg(abort_information_context_t *ctx, unsigned reg, uint32_t val)
{
    if (reg < 13u) ctx->r[reg] = val;
    else if (reg == 13u) ctx->sp = val;
    else if (reg == 14u) ctx->lr = val;
    else ctx->pc = val;
}

static boolean_t
arm_emulate_user_alignment_fault(abort_information_context_t *ctx, uint32_t dfar)
{
    (void)dfar;
    if (ctx->cpsr & 0x20u) {
        /* Thumb 16-bit LDMIA / STMIA: 1100 L Rn[2:0] reglist[7:0] */
        uint16_t insn16 = 0;
        if (copyin((user_addr_t)ctx->pc, &insn16, sizeof(insn16)) != 0)
            return FALSE;
        if ((insn16 & 0xf000u) == 0xc000u) {
            unsigned is_load = (insn16 >> 11) & 1u;
            unsigned rn = (insn16 >> 8) & 7u;
            unsigned reglist = insn16 & 0xffu;
            uint32_t addr = arm_ctx_get_reg(ctx, rn);
            unsigned i;
            for (i = 0; i < 8u; i++) {
                if (!(reglist & (1u << i))) continue;
                uint32_t v;
                if (is_load) {
                    if (copyin((user_addr_t)addr, &v, 4) != 0) return FALSE;
                    arm_ctx_set_reg(ctx, i, v);
                } else {
                    v = arm_ctx_get_reg(ctx, i);
                    if (copyout(&v, (user_addr_t)addr, 4) != 0) return FALSE;
                }
                addr += 4u;
            }
            if (!is_load || !(reglist & (1u << rn)))
                arm_ctx_set_reg(ctx, rn, addr);
            ctx->pc += 2u;
            return TRUE;
        }
        /* Thumb-2 32-bit instructions: hw1[15:11] in {0x1d, 0x1e, 0x1f} */
        if ((insn16 & 0xe000u) == 0xe000u && (insn16 & 0x1800u) != 0u) {
            uint16_t hw1 = insn16, hw2 = 0;
            if (copyin((user_addr_t)(ctx->pc + 2u), &hw2, sizeof(hw2)) != 0)
                return FALSE;
            /* Thumb-2 LDRD / STRD (immediate): 1110 100 P U 1 W L Rn | Rt Rt2 imm8 */
            if ((hw1 & 0xfe40u) == 0xe840u) {
                unsigned p_bit = (hw1 >> 8) & 1u;
                unsigned u_bit = (hw1 >> 7) & 1u;
                unsigned w_bit = (hw1 >> 5) & 1u;
                unsigned is_load = (hw1 >> 4) & 1u;
                if (p_bit || w_bit) {
                    unsigned rn = hw1 & 0xfu;
                    unsigned rt = (hw2 >> 12) & 0xfu;
                    unsigned rt2 = (hw2 >> 8) & 0xfu;
                    uint32_t imm32 = ((uint32_t)(hw2 & 0xffu)) << 2;
                    uint32_t base = (rn == 15u) ? ((ctx->pc + 4u) & ~3u) : arm_ctx_get_reg(ctx, rn);
                    uint32_t offset_addr = u_bit ? (base + imm32) : (base - imm32);
                    uint32_t addr = p_bit ? offset_addr : base;
                    if (is_load) {
                        uint32_t v0 = 0, v1 = 0;
                        if (copyin((user_addr_t)addr, &v0, 4) != 0) return FALSE;
                        if (copyin((user_addr_t)(addr + 4u), &v1, 4) != 0) return FALSE;
                        arm_ctx_set_reg(ctx, rt, v0);
                        arm_ctx_set_reg(ctx, rt2, v1);
                        if (w_bit && rn != rt && rn != rt2)
                            arm_ctx_set_reg(ctx, rn, offset_addr);
                    } else {
                        uint32_t v0 = arm_ctx_get_reg(ctx, rt);
                        uint32_t v1 = arm_ctx_get_reg(ctx, rt2);
                        if (copyout(&v0, (user_addr_t)addr, 4) != 0) return FALSE;
                        if (copyout(&v1, (user_addr_t)(addr + 4u), 4) != 0) return FALSE;
                        if (w_bit)
                            arm_ctx_set_reg(ctx, rn, offset_addr);
                    }
                    ctx->pc += 4u;
                    return TRUE;
                }
            }
            /* Thumb-2 LDM.W / STM.W (0xe880) and LDMDB / STMDB (0xe900) */
            if ((hw1 & 0xffc0u) == 0xe880u || (hw1 & 0xffc0u) == 0xe900u) {
                unsigned is_db = ((hw1 & 0xffc0u) == 0xe900u);
                unsigned w_bit = (hw1 >> 5) & 1u;
                unsigned is_load = (hw1 >> 4) & 1u;
                unsigned rn = hw1 & 0xfu;
                unsigned reglist = hw2;
                unsigned count = 0, i;
                for (i = 0; i < 16u; i++)
                    if (reglist & (1u << i)) count++;
                uint32_t base = arm_ctx_get_reg(ctx, rn);
                uint32_t addr = is_db ? (base - 4u * count) : base;
                uint32_t new_pc = ctx->pc + 4u;
                boolean_t loaded_pc = FALSE;
                for (i = 0; i < 16u; i++) {
                    if (!(reglist & (1u << i))) continue;
                    uint32_t v;
                    if (is_load) {
                        if (copyin((user_addr_t)addr, &v, 4) != 0) return FALSE;
                        if (i == 15u) {
                            new_pc = v & ~1u;
                            if (v & 1u) ctx->cpsr |= 0x20u;
                            else ctx->cpsr &= ~0x20u;
                            loaded_pc = TRUE;
                        } else {
                            arm_ctx_set_reg(ctx, i, v);
                        }
                    } else {
                        v = (i == 15u) ? (ctx->pc + 4u) : arm_ctx_get_reg(ctx, i);
                        if (copyout(&v, (user_addr_t)addr, 4) != 0) return FALSE;
                    }
                    addr += 4u;
                }
                if (w_bit && (!is_load || !(reglist & (1u << rn))))
                    arm_ctx_set_reg(ctx, rn, is_db ? (base - 4u * count) : (base + 4u * count));
                ctx->pc = loaded_pc ? new_pc : (ctx->pc + 4u);
                return TRUE;
            }
        }
        return FALSE;
    }

    uint32_t insn = 0;
    if (copyin((user_addr_t)ctx->pc, &insn, sizeof(insn)) != 0)
        return FALSE;

    /* ARM LDM / STM: bits[27:25] = 100 */
    if ((insn & 0x0e000000u) == 0x08000000u) {
        unsigned p_bit = (insn >> 24) & 1u;
        unsigned u_bit = (insn >> 23) & 1u;
        unsigned w_bit = (insn >> 21) & 1u;
        unsigned is_load = (insn >> 20) & 1u;
        unsigned rn = (insn >> 16) & 0xfu;
        unsigned reglist = insn & 0xffffu;
        unsigned count = 0, i;
        for (i = 0; i < 16u; i++)
            if (reglist & (1u << i)) count++;
        uint32_t base = arm_ctx_get_reg(ctx, rn);
        uint32_t addr;
        if (u_bit) {
            addr = p_bit ? (base + 4u) : base;
        } else {
            addr = p_bit ? (base - 4u * count) : (base - 4u * count + 4u);
        }
        uint32_t new_pc = ctx->pc + 4u;
        boolean_t loaded_pc = FALSE;
        for (i = 0; i < 16u; i++) {
            if (!(reglist & (1u << i))) continue;
            uint32_t v;
            if (is_load) {
                if (copyin((user_addr_t)addr, &v, 4) != 0) return FALSE;
                if (i == 15u) {
                    new_pc = v & ~1u;
                    if (v & 1u) ctx->cpsr |= 0x20u;
                    else ctx->cpsr &= ~0x20u;
                    loaded_pc = TRUE;
                } else {
                    arm_ctx_set_reg(ctx, i, v);
                }
            } else {
                v = arm_ctx_get_reg(ctx, i);
                if (copyout(&v, (user_addr_t)addr, 4) != 0) return FALSE;
            }
            addr += 4u;
        }
        if (w_bit && (!is_load || !(reglist & (1u << rn)))) {
            arm_ctx_set_reg(ctx, rn, u_bit ? (base + 4u * count) : (base - 4u * count));
        }
        ctx->pc = loaded_pc ? new_pc : (ctx->pc + 4u);
        return TRUE;
    }

    /* ARM LDRD / STRD: bits[27:25]=000, bit[20]=0, bits[7:4]=1101(LDRD) or 1111(STRD) */
    if ((insn & 0x0e1000d0u) == 0x000000d0u) {
        unsigned p_bit = (insn >> 24) & 1u;
        unsigned u_bit = (insn >> 23) & 1u;
        unsigned i_bit = (insn >> 22) & 1u;
        unsigned w_bit = (insn >> 21) & 1u;
        unsigned rn = (insn >> 16) & 0xfu;
        unsigned rd = (insn >> 12) & 0xfu;
        unsigned is_store = (insn >> 5) & 1u;
        uint32_t off = i_bit ? (((insn >> 4) & 0xf0u) | (insn & 0xfu))
                             : arm_ctx_get_reg(ctx, insn & 0xfu);
        uint32_t base = arm_ctx_get_reg(ctx, rn);
        uint32_t wb_addr = u_bit ? (base + off) : (base - off);
        uint32_t ea = p_bit ? wb_addr : base;
        uint32_t pair[2];
        if (is_store) {
            pair[0] = arm_ctx_get_reg(ctx, rd);
            pair[1] = arm_ctx_get_reg(ctx, rd + 1u);
            if (copyout(pair, (user_addr_t)ea, 8) != 0) return FALSE;
        } else {
            if (copyin((user_addr_t)ea, pair, 8) != 0) return FALSE;
            arm_ctx_set_reg(ctx, rd, pair[0]);
            arm_ctx_set_reg(ctx, rd + 1u, pair[1]);
        }
        if (!p_bit || w_bit)
            arm_ctx_set_reg(ctx, rn, wb_addr);
        ctx->pc += 4u;
        return TRUE;
    }

    return FALSE;
}

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/* SMP: recursion is per core (the count is dropped before vm_fault, with IRQs still
 * masked, so the thread cannot migrate between ++ and --). */
#include <kern/cpu_number.h>
static int __abort_count_cpu[4];
#define __abort_count (__abort_count_cpu[cpu_number() & 3])
#else
static int __abort_count = 0;
#endif
void sleh_abort(void *context, int reason)
{
#if BOARD_CONFIG_QSD8250_LEO
    kern_return_t leo_installd_fault_result=KERN_SUCCESS;
    boolean_t leo_installd_failed=FALSE;
    ios7leo037_data_snapshot_t leo037_data_snapshot;
    kern_return_t leo037_data_error=KERN_SUCCESS;
    uint32_t leo037_data_bad_address=0U;
    leo037_data_snapshot.valid=0U;
#endif
#if defined(BOARD_CONFIG_QSD8250_LEO)
    kern_return_t ios7lab_exception_code=KERN_SUCCESS;
    uint32_t leo037_prefetch_bad_address=0U;
#endif
    uint32_t dfsr = 0, dfar = 0, ifsr = 0, ifar = 0, cpsr, exception_type =
        0, exception_subcode = 0;
    abort_information_context_t *arm_ctx =
        (abort_information_context_t *) context;
    thread_t thread = current_thread();

    /*
     * Make sure we get the correct registers only if required.
     */
#if 0
    kprintf("sleh_abort: pc %x lr %x far %x fsr %x psr %x\n", arm_ctx->pc, arm_ctx->lr, arm_ctx->far, arm_ctx->fsr, arm_ctx->cpsr);
#endif
    if (reason == SLEH_ABORT_TYPE_DATA_ABORT) {
        dfsr = arm_ctx->fsr;
        dfar = arm_ctx->far;
#if BOARD_CONFIG_QSD8250_LEO
        if((arm_ctx->cpsr&0x1fU)==0x10U) {
            ios7leo037_data_entry(&leo037_data_snapshot,arm_ctx,thread);
            leo037_data_bad_address=dfar;
        }
#endif
    } else if (reason == SLEH_ABORT_TYPE_PREFETCH_ABORT) {
        ifsr = arm_ctx->fsr;
        ifar = arm_ctx->far;
#if BOARD_CONFIG_QSD8250_LEO
        leo037_prefetch_bad_address=arm_ctx->pc;
#endif
    } else {
        sleh_fatal_exception(arm_ctx, "sleh_abort: weird abort");
    }

    /*
     * We do not want anything entering sleh_abort recursively.
     */
    if (__abort_count != 0) {
        sleh_fatal_exception(arm_ctx, "sleh_abort: recursive abort");
    }
    __abort_count++;

    /*
     * Panic if it's a kernel-mode alignment fault. User-mode alignment faults
     * (DFSR FS=1, including writes 0x801) are emulated in the user-mode handler.
     */
    if ((arm_ctx->cpsr & 0x1Fu) != 0x10u &&
        (((ifsr & 0x40fu) == 1u) || ((dfsr & 0x40fu) == 1u))) {
        sleh_fatal_exception(arm_ctx, "sleh_abort: alignment fault");
    }


    if (!kernel_map) {
        sleh_fatal_exception(arm_ctx,
                             "sleh_abort: kernel map is NULL, probably a fault before vm_bootstrap?");
    }

    if (!thread) {
        sleh_fatal_exception(arm_ctx, "sleh_abort: current thread is null?");
    }

    if(ml_at_interrupt_context()) {
#if defined(BOARD_CONFIG_S5L8740_N31)
        extern volatile uint32_t gN31IrqEnterCnt, gN31IrqExitCnt;
        uint32_t cur_cpsr = 0;
        __asm__ volatile("mrs %0, cpsr" : "=r"(cur_cpsr));
        void *bp = (thread && thread->task) ? thread->task->bsd_info : NULL;
        debug_mode = TRUE;
        kprintf("N31_ABORT_INTR: int_lvl=%d preempt=%d cur_cpsr=0x%08x reason=%d irq_in=%u irq_out=%u proc=%s(%d) pc=0x%08x far=0x%08x fsr=0x%08x\n",
                current_cpu_datap()->cpu_interrupt_level,
                get_preemption_level(),
                cur_cpsr, reason,
                (unsigned)gN31IrqEnterCnt, (unsigned)gN31IrqExitCnt,
                bp ? proc_name_address(bp) : "?", bp ? proc_pid(bp) : -1,
                arm_ctx ? arm_ctx->pc : 0u, arm_ctx ? arm_ctx->far : 0u, arm_ctx ? arm_ctx->fsr : 0u);
#endif
        sleh_fatal_exception(arm_ctx, "sleh_abort: Abort in interrupt handler");
    }

    /*
     * See if the abort was in Kernel or User mode.
     */
    cpsr = arm_ctx->cpsr & 0x1F;

    /*
     * Kernel mode. (ARM Supervisor)
     */
    if (cpsr == 0x13) {
        switch (reason) {
            /*
             * Prefetch aborts always include the IFSR and IFAR.
             */
        case SLEH_ABORT_TYPE_PREFETCH_ABORT:{
                /*
                 * Die in a fire.
                 */
                vm_map_t map;
                kern_return_t code;

                /*
                 * Get the kernel thread map.
                 */
                map = kernel_map;

                /*
                 * Attempt to fault the page.
                 */
                __abort_count--;
                code =
                    vm_fault(map, vm_map_trunc_page(arm_ctx->pc),
                             (VM_PROT_EXECUTE | VM_PROT_READ), FALSE,
                             THREAD_UNINT, NULL, vm_map_trunc_page(0));

                if (code != KERN_SUCCESS) {

                    if (current_debugger) {
                        if (kdp_raise_exception(EXC_BREAKPOINT, 0, 0, arm_ctx))
                            return;
                    }

                    /*
                     * Still, die in a fire.
                     */
                    panic_context(0, (void *) arm_ctx,
                                  "Kernel prefetch abort. (faulting address: 0x%08x, saved state 0x%08x)\n"
                                  "  r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
                                  "  r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
                                  "  r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
                                  " r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
                                  "cpsr: 0x%08x fsr: 0x%08x far: 0x%08x\n",
                                  ifar, arm_ctx, arm_ctx->r[0], arm_ctx->r[1],
                                  arm_ctx->r[2], arm_ctx->r[3], arm_ctx->r[4],
                                  arm_ctx->r[5], arm_ctx->r[6], arm_ctx->r[7],
                                  arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10],
                                  arm_ctx->r[11], arm_ctx->r[12], arm_ctx->sp,
                                  arm_ctx->lr, arm_ctx->pc, arm_ctx->cpsr, ifsr,
                                  ifar);
                }
                return;
            }
        case SLEH_ABORT_TYPE_DATA_ABORT:{
                vm_map_t map;
                kern_return_t code;

                /*
                 * Get the current thread map.
                 */
                map = thread->map;

                /*
                 * Attempt to fault the page.
                 */
                __abort_count--;
                code =
                    vm_fault(map, vm_map_trunc_page(dfar),
                             (dfsr & 0x800) ? (VM_PROT_READ | VM_PROT_WRITE)
                             : (VM_PROT_READ), FALSE, THREAD_UNINT, NULL,
                             vm_map_trunc_page(0));

                if (code != KERN_SUCCESS) {
                    /*
                     * Still, die in a fire.
                     */
                    code =
                        vm_fault(kernel_map, vm_map_trunc_page(dfar),
                                 (dfsr & 0x800) ? (VM_PROT_READ | VM_PROT_WRITE)
                                 : (VM_PROT_READ), FALSE, THREAD_UNINT, NULL,
                                 vm_map_trunc_page(0));
                    if (code != KERN_SUCCESS) {
                        /*
                         * Attempt to fault the page against the kernel map.
                         */
                        if (!thread->recover) {
                            panic_context(0, (void *) arm_ctx,
                                          "Kernel data abort. (faulting address: 0x%08x, saved state 0x%08x)\n"
                                          "  r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
                                          "  r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
                                          "  r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
                                          " r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
                                          "cpsr: 0x%08x fsr: 0x%08x far: 0x%08x\n",
                                          dfar, arm_ctx, arm_ctx->r[0], arm_ctx->r[1],
                                          arm_ctx->r[2], arm_ctx->r[3],
                                          arm_ctx->r[4], arm_ctx->r[5],
                                          arm_ctx->r[6], arm_ctx->r[7],
                                          arm_ctx->r[8], arm_ctx->r[9],
                                          arm_ctx->r[10], arm_ctx->r[11],
                                          arm_ctx->r[12], arm_ctx->sp,
                                          arm_ctx->lr, arm_ctx->pc,
                                          arm_ctx->cpsr, dfsr, dfar);
                        } else {
                            /*
                             * If there's a recovery routine, use it.
                             */
                            if (thread->map == kernel_map)
                                panic
                                    ("Attempting to use a recovery routine on a kernel map thread");

                            if (!thread->map)
                                sleh_fatal_exception(arm_ctx,
                                                     "Current thread has no thread map, what?");

                            arm_ctx->pc = thread->recover;
                            arm_ctx->cpsr &= ~(1 << 5);
                            thread->recover = NULL;
                            return;
                        }
                    }
                }
                return;
            }
        default:
            panic("sleh_abort: unknown kernel mode abort, type %d\n", reason);
        }
        /*
         * User mode (ARM User)
         */
    } else if (cpsr == 0x10) {
        switch (reason) {
            /*
             * User prefetch abort
             */
        case SLEH_ABORT_TYPE_PREFETCH_ABORT:{
                /*
                 * ARMv7 BKPT instruction raises a prefetch abort with IFSR FS[4:0]=0x2 (debug event).
                 * Without checking IFSR, vm_fault() returns KERN_SUCCESS on the mapped page and
                 * retries BKPT in an infinite 100%-CPU loop! Deliver EXC_BREAKPOINT instead.
                 */
                if ((ifsr & 0x40fu) == 0x2u) {
                    __abort_count--;
                    exception_type = EXC_BREAKPOINT;
                    exception_subcode = 1; /* EXC_ARM_BREAKPOINT */
                    printf("%s[%d]: usermode BKPT pc=0x%08x lr=0x%08x\n",
                           proc_name_address(thread->task->bsd_info),
                           proc_pid(thread->task->bsd_info),
                           arm_ctx->pc, arm_ctx->lr);
                    break;
                }
                /*
                 * Attempt to fault it. Same as data except address comes from IFAR.
                 */
                vm_map_t map;
                kern_return_t code;

                /*
                 * Get the current thread map.
                 */
                map = thread->map;
                /*
                 * Attempt to fault the page.
                 */
                assert(get_preemption_level() == 0);
                __abort_count--;
                code =
                    vm_fault(map, vm_map_trunc_page(arm_ctx->pc),
                             (VM_PROT_EXECUTE | VM_PROT_READ), FALSE,
                             THREAD_UNINT, NULL, vm_map_trunc_page(0));

                /*
                 * Only prefault the next page when a 32-bit Thumb-2 instruction actually
                 * straddles a 4 KiB page boundary (Thumb bit set and offset == 0xffe).
                 * Calling vm_fault(..., VM_PROT_EXECUTE) unconditionally for >= 0xff0
                 * falsely triggers NX faults when an ARM stub at 0x...ffc sits right
                 * before a read-write __DATA segment (e.g. BTServer _write at 0x144ffc).
                 */
                if ((arm_ctx->cpsr & 0x20u) && ((arm_ctx->pc & 0xfffu) == 0xffeu))
                    vm_fault(map, vm_map_trunc_page(arm_ctx->pc) + PAGE_SIZE,
                             (VM_PROT_EXECUTE | VM_PROT_READ), FALSE,
                             THREAD_UNINT, NULL, vm_map_trunc_page(0));

                if ((code != KERN_SUCCESS) && (code != KERN_ABORTED)) {
                    exception_type = EXC_BAD_ACCESS;
                    exception_subcode = 0;
#if defined(BOARD_CONFIG_QSD8250_LEO)
                    ios7lab_exception_code = code;
#endif

                    /*
                     * Debug only.
                     */
                    printf
                        (ANSI_COLOR_RED "%s[%d]: " ANSI_COLOR_YELLOW "usermode prefetch abort, EXC_BAD_ACCESS at 0x%08x in map %p (pmap %p) (%s)" ANSI_COLOR_RESET" \n",
                         proc_name_address(thread->task->bsd_info),
                         proc_pid(thread->task->bsd_info), arm_ctx->pc, map,
                         map->pmap, ifsr_to_human(ifsr));
#if BOARD_CONFIG_QSD8250_LEO
                    {
                        const abort_information_context_t *diag =
                            (reason == SLEH_ABORT_TYPE_DATA_ABORT && leo037_data_snapshot.valid)
                            ? &leo037_data_snapshot.entry : arm_ctx;
                        printf("APPCTX057 EXC_BAD_ACCESS PID=%d SRC=%s PC=%08x LR=%08x SP=%08x R0_R3=%08x,%08x,%08x,%08x PSR=%08x FSR=%08x FAR=%08x RESULT=%x\n",
                            proc_pid(thread->task->bsd_info),
                            (reason == SLEH_ABORT_TYPE_DATA_ABORT && leo037_data_snapshot.valid) ? "ENTRY" : "CURRENT",
                            (unsigned)diag->pc,(unsigned)diag->lr,(unsigned)diag->sp,
                            (unsigned)diag->r[0],(unsigned)diag->r[1],(unsigned)diag->r[2],(unsigned)diag->r[3],
                            (unsigned)diag->cpsr,(unsigned)diag->fsr,(unsigned)diag->far,(unsigned)code);
                    }
#endif
                    printf("Thread has ARM register state:\n"
                           "    r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
                           "    r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
                           "    r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
                           "   r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
                           "  cpsr: 0x%08x\n", arm_ctx->r[0], arm_ctx->r[1],
                           arm_ctx->r[2], arm_ctx->r[3], arm_ctx->r[4],
                           arm_ctx->r[5], arm_ctx->r[6], arm_ctx->r[7],
                           arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10],
                           arm_ctx->r[11], arm_ctx->r[12], arm_ctx->sp,
                           arm_ctx->lr, arm_ctx->pc, arm_ctx->cpsr);
                    printf("dyld_all_image_info_addr: 0x%08x   dyld_all_image_info_size: 0x%08x\n",
                            thread->task->all_image_info_addr, thread->task->all_image_info_size);

                } else {
                    /*
                     * Retry execution of instruction.
                     */
                    ml_set_interrupts_enabled(TRUE);
                    return;
                }
                break;
            }
            /*
             * User Data Abort
             */
        case SLEH_ABORT_TYPE_DATA_ABORT:{
                /*
                 * Attempt to fault it. Same as instruction except address comes from DFAR.
                 */
                vm_map_t map;
                kern_return_t code;

                /*
                 * Get the current thread map.
                 */
                map = thread->map;

                /*
                 * Attempt to fault the page.
                 */
                assert(get_preemption_level() == 0);
                __abort_count--;
                if ((dfsr & 0x40fu) == 0x1u) {
                    /* User-mode alignment fault (e.g. ARMv6 unaligned LDM/STM/LDRD/STRD). */
                    ml_set_interrupts_enabled(TRUE);
                    if (arm_emulate_user_alignment_fault(arm_ctx, dfar)) {
                        return;
                    }
                    printf("%s[%d]: unhandled user alignment fault pc=0x%08x far=0x%08x fsr=0x%08x cpsr=0x%08x\n",
                           proc_name_address(thread->task->bsd_info),
                           proc_pid(thread->task->bsd_info),
                           arm_ctx->pc, dfar, dfsr, arm_ctx->cpsr);
                    exception_type = EXC_BAD_ACCESS;
                    exception_subcode = EXC_ARM_DA_ALIGN;
                    break;
                }
                code =
                    vm_fault(map, vm_map_trunc_page(dfar),
                             (dfsr & 0x800) ? (VM_PROT_READ | VM_PROT_WRITE)
                             : (VM_PROT_READ), FALSE, THREAD_UNINT, NULL,
                             vm_map_trunc_page(0));
                if ((code != KERN_SUCCESS) && (code != KERN_ABORTED)) {
#if BOARD_CONFIG_QSD8250_LEO
                    leo_installd_fault_result=code;
                    leo_installd_failed=TRUE;
                    leo037_data_error=code;
                    if(leo037_data_snapshot.valid)
                        ios7leo037_data_after_vm(&leo037_data_snapshot,arm_ctx,thread);
#endif
#if BOARD_CONFIG_ARMPBA8
                    /* Bounded ordinary crash backtrace for the lab's UI process.
                     * Copy only frame links from the faulting thread's own stack;
                     * preserve the original exception path and stop on any error. */
                    {
                        static unsigned ios7lab_ui_crash_traces;
                        if (!strncmp(proc_name_address(thread->task->bsd_info), "SpringBoard", 12) &&
                            ios7lab_ui_crash_traces < 2 && arm_ctx->sp < 0x3fff0000U) {
                            uint32_t frame = arm_ctx->r[7];
                            uint32_t ceiling = arm_ctx->sp + 65536U;
                            unsigned depth;
                            ++ios7lab_ui_crash_traces;
                            for (depth = 0; depth < 10; ++depth) {
                                uint32_t link[2];
                                if ((frame & 3U) || frame < arm_ctx->sp || frame > ceiling - sizeof(link)) break;
                                if (copyin((void *)(uintptr_t)frame, link, sizeof(link))) break;
                                printf("IOS7LAB UI crash frame=%u return=%08x\n", depth, link[1]);
                                if (link[0] <= frame) break;
                                frame = link[0];
                            }
                        }
                    }
#endif
                    exception_type = EXC_BAD_ACCESS;
                    exception_subcode = 0;

                    /*
                     * Only for debug.
                     */
                    printf
                        (ANSI_COLOR_RED "%s[%d]: " ANSI_COLOR_BLUE "usermode data abort, EXC_BAD_ACCESS at 0x%08x in map %p (pmap %p) (%s)" ANSI_COLOR_RESET "\n",
                         proc_name_address(thread->task->bsd_info),
                         proc_pid(thread->task->bsd_info), dfar, map, map->pmap,
                         ifsr_to_human(dfsr));
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                    {
                        extern void exy_kring_dump(int pid);
                        exy_kring_dump(proc_pid(thread->task->bsd_info));
                    }
#endif
#if BOARD_CONFIG_QSD8250_LEO
                    {
                        const abort_information_context_t *diag =
                            (reason == SLEH_ABORT_TYPE_DATA_ABORT && leo037_data_snapshot.valid)
                            ? &leo037_data_snapshot.entry : arm_ctx;
                        printf("APPCTX057 EXC_BAD_ACCESS PID=%d SRC=%s PC=%08x LR=%08x SP=%08x R0_R3=%08x,%08x,%08x,%08x PSR=%08x FSR=%08x FAR=%08x RESULT=%x\n",
                            proc_pid(thread->task->bsd_info),
                            (reason == SLEH_ABORT_TYPE_DATA_ABORT && leo037_data_snapshot.valid) ? "ENTRY" : "CURRENT",
                            (unsigned)diag->pc,(unsigned)diag->lr,(unsigned)diag->sp,
                            (unsigned)diag->r[0],(unsigned)diag->r[1],(unsigned)diag->r[2],(unsigned)diag->r[3],
                            (unsigned)diag->cpsr,(unsigned)diag->fsr,(unsigned)diag->far,(unsigned)code);
                    }
#endif
                    printf("Thread has ARM register state:\n"
                           "    r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
                           "    r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
                           "    r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
                           "   r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
                           "  cpsr: 0x%08x\n", arm_ctx->r[0], arm_ctx->r[1],
                           arm_ctx->r[2], arm_ctx->r[3], arm_ctx->r[4],
                           arm_ctx->r[5], arm_ctx->r[6], arm_ctx->r[7],
                           arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10],
                           arm_ctx->r[11], arm_ctx->r[12], arm_ctx->sp,
                           arm_ctx->lr, arm_ctx->pc, arm_ctx->cpsr);
                    printf("dyld_all_image_info_addr: 0x%08x   dyld_all_image_info_size: 0x%08x\n",
                            thread->task->all_image_info_addr, thread->task->all_image_info_size);
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
                    {   /* user frame chain (r7) for symbolization */
                        uint32_t fp = arm_ctx->r[7], fr[2];
                        int i;
                        printf("EXY fault bt:");
                        for (i = 0; i < 20 && fp && !(fp & 3); i++) {
                            if (copyin((user_addr_t)fp, (char *)fr, sizeof(fr)))
                                break;
                            printf(" %08x", fr[1]);
                            if (fr[0] <= fp)
                                break;
                            fp = fr[0];
                        }
                        printf("\n");
                    }
#endif
                } else {
                    /*
                     * Retry execution of instruction.
                     */
                    ml_set_interrupts_enabled(TRUE);
                    return;
                }
                break;
            }
        default:
            exception_type = EXC_BREAKPOINT;
            exception_subcode = 0;
            break;
        }
        /*
         * Unknown mode.
         */
    } else {
        panic("sleh_abort: Abort in unknown mode, cpsr: 0x%08x\n", cpsr);
    }

    /*
     * If there was a user exception, handle it.
     */
    if (exception_type) {
        ml_set_interrupts_enabled(TRUE);
#if BOARD_CONFIG_QSD8250_LEO
        if(leo_installd_failed)
            ios7leo_installd_fault(thread,arm_ctx,leo_installd_fault_result);
        if (exception_type == EXC_BAD_ACCESS &&
            reason == SLEH_ABORT_TYPE_DATA_ABORT &&
            leo037_data_snapshot.valid &&
            leo037_data_error != KERN_SUCCESS &&
            leo037_data_error != KERN_ABORTED) {
            /* Mach BAD_ACCESS code is the actual VM failure; subcode is the
             * original bad address saved before VM fault handling.  This
             * repairs delivery metadata, not the initial data access. */
            ios7leo037_failed_data_witness(thread,&leo037_data_snapshot,
                leo037_data_error,leo037_data_bad_address);
            ios7leo057_failed_app_data(thread,&leo037_data_snapshot,
                leo037_data_error,leo037_data_bad_address);
            ios7leo037_publish_exception_state(thread,arm_ctx,
                SLEH_ABORT_TYPE_DATA_ABORT,
                leo037_data_snapshot.entry.fsr,leo037_data_bad_address);
            doexception(exception_type,leo037_data_error,leo037_data_bad_address);
        } else if (exception_type == EXC_BAD_ACCESS &&
            reason == SLEH_ABORT_TYPE_PREFETCH_ABORT &&
            cpsr == 0x10U &&
            ios7lab_exception_code != KERN_SUCCESS &&
            ios7lab_exception_code != KERN_ABORTED) {
            /* EXC_BAD_ACCESS code is the kern_return_t and subcode is the
             * bad address.  Capture remains first-SB-only, but the proven
             * LEO user-prefetch exception contract is deterministic for all
             * failed user prefetches. */
            if ((arm_ctx->cpsr & 0x1fU) == 0x10U &&
                ios7lab_exception_code != KERN_SUCCESS &&
                ios7lab_exception_code != KERN_ABORTED &&
                ios7lab_fault_witness_is_springboard(thread, arm_ctx))
                (void)ios7lab_fault_witness_capture(thread, arm_ctx, ifsr, ifar,
                                                     ios7lab_exception_code,
                                                     0U, 0U);
            ios7leo037_publish_exception_state(thread,arm_ctx,
                SLEH_ABORT_TYPE_PREFETCH_ABORT,ifsr,ifar);
            doexception(exception_type, ios7lab_exception_code, leo037_prefetch_bad_address);
        } else
#endif
        doexception(exception_type, exception_subcode, 0);
    }

    /*
     * Done.
     */
    return;
}

/* Keep the 031 witness in the trap translation unit so its fixed BSS/ring ABI
 * is independently reviewed with trap.o and cannot drift as a second TU. */
#if defined(BOARD_CONFIG_QSD8250_LEO)
#include "ios7lab_fault_witness.c"
#endif

/**
 * irq_handler
 *
 * Handle irqs and pass them over to the platform expert.
 */
#if defined(BOARD_CONFIG_S5L8740_N31)
volatile uint32_t gN31IrqEnterCnt = 0;
volatile uint32_t gN31IrqExitCnt = 0;
#endif
boolean_t irq_handler(void *context)
{
    /*
     * Increase/decrease CPU interrupt level.
     */
    cpu_data_t *datap = current_cpu_datap();
    assert(datap);
#if defined(BOARD_CONFIG_QSD8250_LEO)
    ios7lab_irq_observe(context);
#endif
#if defined(BOARD_CONFIG_S5L8740_N31)
    gN31IrqEnterCnt++;
#endif
    datap->cpu_interrupt_level++;

    /*
     * Disable system preemption, dispatch the interrupt and go.
     */
    __disable_preemption();

    /*
     * Dispatch the interrupt.
     */
    boolean_t ret = pe_arm_dispatch_interrupt(context);

    /*
     * Go.
     */
    datap->cpu_interrupt_level--;
#if defined(BOARD_CONFIG_S5L8740_N31)
    gN31IrqExitCnt++;
#endif

    __enable_preemption();

    return ret;
}

void irq_iokit_dispatch(uint32_t irq)
{
    cpu_data_t *datap = current_cpu_datap();
    if(datap->handler) {
        datap->handler(datap->target, NULL, datap->nub, irq);
    }
}

#if defined(BOARD_CONFIG_S5L8740_N31)
extern uint32_t n31_vfp_get_fpexc(void);
extern uint32_t n31_vfp_get_fpscr(void);
extern void n31_vfp_set_fpscr(uint32_t fpscr);
extern uint32_t n31_vfp_scalar_f32_op(uint32_t op_id, uint32_t wd, uint32_t wn, uint32_t wm);
extern void n31_vfp_scalar_f64_op(uint32_t op_id, uint32_t *d_pair, const uint32_t *n_pair, const uint32_t *m_pair);

static boolean_t n31_eval_arm_cond(uint32_t cond, uint32_t cpsr)
{
    uint32_t N = (cpsr >> 31) & 1u;
    uint32_t Z = (cpsr >> 30) & 1u;
    uint32_t C = (cpsr >> 29) & 1u;
    uint32_t V = (cpsr >> 28) & 1u;
    switch (cond & 0xfu) {
    case 0x0: return Z != 0;
    case 0x1: return Z == 0;
    case 0x2: return C != 0;
    case 0x3: return C == 0;
    case 0x4: return N != 0;
    case 0x5: return N == 0;
    case 0x6: return V != 0;
    case 0x7: return V == 0;
    case 0x8: return (C != 0) && (Z == 0);
    case 0x9: return (C == 0) || (Z != 0);
    case 0xa: return N == V;
    case 0xb: return N != V;
    case 0xc: return (Z == 0) && (N == V);
    case 0xd: return (Z != 0) || (N != V);
    default:  return TRUE;
    }
}

static boolean_t n31_emulate_vfp_short_vector(thread_t thread, arm_saved_state_t *arm_ctx, uint32_t insn)
{
    if ((insn & 0x0f000e10u) != 0x0e000a00u)
        return FALSE;

    uint32_t cond = insn >> 28;
    if (cond == 0xfu)
        return FALSE;

    uint32_t fpscr = n31_vfp_get_fpscr();
    uint32_t vlen = ((fpscr >> 16) & 7u) + 1u;
    uint32_t vstride = (((fpscr >> 20) & 3u) == 3u) ? 2u : 1u;
    if (vlen <= 1u && vstride == 1u)
        return FALSE;

    if (!n31_eval_arm_cond(cond, arm_ctx->cpsr)) {
        arm_ctx->pc += 4u;
        return TRUE;
    }

    uint32_t sz   = (insn >> 8) & 1u;
    uint32_t opc1 = (((insn >> 23) & 1u) << 2) | ((insn >> 20) & 3u);
    uint32_t opc3 = (insn >> 6) & 1u;
    uint32_t opc2 = (insn >> 16) & 0xfu;
    uint32_t Nbit = (insn >> 7) & 1u;

    uint32_t raw_op = (opc1 << 1) | opc3;
    uint32_t op_id;
    if (raw_op <= 8u) {
        op_id = raw_op;
    } else if (raw_op == 15u && opc2 == 0u && Nbit == 0u) {
        op_id = 9u;
    } else if (raw_op == 15u && opc2 == 0u && Nbit == 1u) {
        op_id = 10u;
    } else if (raw_op == 15u && opc2 == 1u && Nbit == 0u) {
        op_id = 11u;
    } else if (raw_op == 15u && opc2 == 1u && Nbit == 1u) {
        op_id = 12u;
    } else {
        return FALSE;
    }

    vfp_context_save(&thread->machine.vfp_regs);
    n31_vfp_set_fpscr(fpscr & ~0x00370000u);

    if (!sz) {
        uint32_t vd = (((insn >> 12) & 0xfu) << 1) | ((insn >> 22) & 1u);
        uint32_t vn = (((insn >> 16) & 0xfu) << 1) | ((insn >> 7) & 1u);
        uint32_t vm = ((insn & 0xfu) << 1) | ((insn >> 5) & 1u);
        uint32_t count = (vd < 8u) ? 1u : vlen;
        uint32_t vd_bank = vd & ~7u, vn_bank = vn & ~7u, vm_bank = vm & ~7u;
        uint32_t d = vd, n = vn, m = vm;

        for (uint32_t k = 0; k < count; ++k) {
            thread->machine.vfp_regs.r[d] = n31_vfp_scalar_f32_op(
                op_id,
                thread->machine.vfp_regs.r[d],
                thread->machine.vfp_regs.r[n],
                thread->machine.vfp_regs.r[m]);
            d = vd_bank | ((d + vstride) & 7u);
            n = vn_bank | ((n + vstride) & 7u);
            if (vm >= 8u) m = vm_bank | ((m + vstride) & 7u);
        }
    } else {
        uint32_t vd = (((insn >> 22) & 1u) << 4) | ((insn >> 12) & 0xfu);
        uint32_t vn = (((insn >> 7) & 1u) << 4) | ((insn >> 16) & 0xfu);
        uint32_t vm = (((insn >> 5) & 1u) << 4) | (insn & 0xfu);
        if (vd < 16u && vn < 16u && vm < 16u) {
            uint32_t count = (vd < 4u) ? 1u : vlen;
            uint32_t vd_bank = vd & ~3u, vn_bank = vn & ~3u, vm_bank = vm & ~3u;
            uint32_t d = vd, n = vn, m = vm;
            for (uint32_t k = 0; k < count; ++k) {
                n31_vfp_scalar_f64_op(
                    op_id,
                    &thread->machine.vfp_regs.r[2u * d],
                    &thread->machine.vfp_regs.r[2u * n],
                    &thread->machine.vfp_regs.r[2u * m]);
                d = vd_bank | ((d + vstride) & 3u);
                n = vn_bank | ((n + vstride) & 3u);
                if (vm >= 4u) m = vm_bank | ((m + vstride) & 3u);
            }
        }
    }

    thread->machine.vfp_regs.fpscr = fpscr;
    vfp_context_load(&thread->machine.vfp_regs);
    arm_ctx->pc += 4u;
    return TRUE;
}
#endif

/**
 * sleh_undef
 *
 * Handle undefined instructions and VFP usage.
 */
#if defined(BOARD_CONFIG_S5L8740_N31)
static inline boolean_t
n31_arm_cond_passed(uint32_t cpsr, uint32_t cond)
{
    uint32_t n = (cpsr >> 31) & 1U;
    uint32_t z = (cpsr >> 30) & 1U;
    uint32_t c = (cpsr >> 29) & 1U;
    uint32_t v = (cpsr >> 28) & 1U;
    boolean_t pass;
    switch (cond >> 1) {
    case 0: pass = (z == 1U); break;               /* EQ / NE */
    case 1: pass = (c == 1U); break;               /* CS / CC */
    case 2: pass = (n == 1U); break;               /* MI / PL */
    case 3: pass = (v == 1U); break;               /* VS / VC */
    case 4: pass = (c == 1U && z == 0U); break;    /* HI / LS */
    case 5: pass = (n == v); break;                /* GE / LT */
    case 6: pass = (z == 0U && n == v); break;     /* GT / LE */
    default: return TRUE;                          /* AL */
    }
    return (cond & 1U) ? !pass : pass;
}

static inline uint32_t
n31_get_reg(const arm_saved_state_t *ctx, uint32_t reg)
{
    if (reg <= 12U) return ctx->r[reg];
    if (reg == 13U) return ctx->sp;
    if (reg == 14U) return ctx->lr;
    return ctx->pc;
}

static inline void
n31_set_reg(arm_saved_state_t *ctx, uint32_t reg, uint32_t val)
{
    if (reg <= 12U) ctx->r[reg] = val;
    else if (reg == 13U) ctx->sp = val;
    else if (reg == 14U) ctx->lr = val;
}

static boolean_t
n31_emulate_idiv(arm_saved_state_t *arm_ctx, boolean_t is_thumb, uint32_t raw_insn, uint16_t raw16_hi)
{
    boolean_t is_signed = FALSE;
    uint32_t rd = 0, rn = 0, rm = 0;
    boolean_t exec = TRUE;

    if (is_thumb) {
        uint16_t hw1 = (uint16_t)raw_insn;
        uint16_t hw2 = raw16_hi;
        if ((hw1 & 0xfff0U) == 0xfb90U && (hw2 & 0xf0f0U) == 0xf0f0U) {
            is_signed = TRUE;
        } else if ((hw1 & 0xfff0U) == 0xfbb0U && (hw2 & 0xf0f0U) == 0xf0f0U) {
            is_signed = FALSE;
        } else {
            return FALSE;
        }
        rn = hw1 & 0xfU;
        rd = (hw2 >> 8) & 0xfU;
        rm = hw2 & 0xfU;
        uint32_t cpsr = arm_ctx->cpsr;
        uint32_t it = ((cpsr >> 8) & 0xfcU) | ((cpsr >> 25) & 0x03U);
        if ((it & 0x1fU) != 0U) {
            exec = n31_arm_cond_passed(cpsr, it >> 4);
            /* ARMv7 ITAdvance(): if IT[2:0] == 0 (last insn in IT block), clear IT to 0;
             * otherwise shift IT[4:0] left by 1, preserving IT[7:5]. */
            uint32_t new_it = ((it & 0x07U) == 0U) ? 0U : ((it & 0xe0U) | ((it << 1) & 0x1fU));
            cpsr &= ~((0x3fU << 10) | (0x03U << 25));
            cpsr |= ((new_it & 0xfcU) << 8) | ((new_it & 0x03U) << 25);
            arm_ctx->cpsr = cpsr;
        }
    } else {
        if ((raw_insn & 0x0ff0f0f0U) == 0x0710f010U) {
            is_signed = TRUE;
        } else if ((raw_insn & 0x0ff0f0f0U) == 0x0730f010U) {
            is_signed = FALSE;
        } else {
            return FALSE;
        }
        exec = n31_arm_cond_passed(arm_ctx->cpsr, raw_insn >> 28);
        rd = (raw_insn >> 16) & 0xfU;
        rm = (raw_insn >> 8) & 0xfU;
        rn = raw_insn & 0xfU;
    }

    if (exec) {
        uint32_t vn = n31_get_reg(arm_ctx, rn);
        uint32_t vm = n31_get_reg(arm_ctx, rm);
        uint32_t res = 0U;
        if (vm != 0U) {
            if (is_signed) {
                int32_t sn = (int32_t)vn;
                int32_t sm = (int32_t)vm;
                if (sn == (int32_t)0x80000000U && sm == -1)
                    res = 0x80000000U;
                else
                    res = (uint32_t)(sn / sm);
            } else {
                res = vn / vm;
            }
        }
        n31_set_reg(arm_ctx, rd, res);
    }
    arm_ctx->pc += 4U;
    return TRUE;
}
#endif

void sleh_undef(arm_saved_state_t * state)
{
/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)
    boolean_t leo_dyld_match=FALSE,leo_dyld_skip_dump=FALSE;
    int leo_instruction_error=-1;
#endif
/* IOS7LEO_DYLD_END */

    uint32_t cpsr, exception_type = 0, exception_subcode = 0;
    arm_saved_state_t *arm_ctx = (arm_saved_state_t *) state;
    thread_t thread = current_thread();

    if (!thread) {
        panic("sleh_undef: current thread is NULL\n");
    }

    /*
     * See if the abort was in Kernel or User mode. 
     */
    cpsr = arm_ctx->cpsr & 0x1F;

    /*
     * Kernel mode. (ARM Supervisor) 
     */
    if (cpsr == 0x13) {
        /*
         * Fall through to bad kernel handler. 
         */
        panic_context(0, (void *) arm_ctx,
                      "Kernel undefined instruction. (saved state 0x%08x)\n"
                      "  r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
                      "  r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
                      "  r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
                      " r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
                      "cpsr: 0x%08x\n", arm_ctx, arm_ctx->r[0], arm_ctx->r[1],
                      arm_ctx->r[2], arm_ctx->r[3], arm_ctx->r[4],
                      arm_ctx->r[5], arm_ctx->r[6], arm_ctx->r[7],
                      arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10],
                      arm_ctx->r[11], arm_ctx->r[12], arm_ctx->sp, arm_ctx->lr,
                      arm_ctx->pc, arm_ctx->cpsr);
    } else if (cpsr == 0x10) {
        vm_map_t map;
        uint32_t instruction, thumb_offset;
        /*
         * Get the current thread map. 
         */
        map = thread->map;

        /*
         * Get the current instruction. Do not let the pmaps change.
         */
        spl_t spl = splhigh();
#if defined(BOARD_CONFIG_S5L8740_N31)
        boolean_t is_thumb = (arm_ctx->cpsr & (1 << 5)) ? TRUE : FALSE;
        uint32_t raw_insn = 0;
        uint16_t raw16_hi = 0;
        if (is_thumb) {
            uint16_t raw16 = 0;
            copyin((uint8_t *) (arm_ctx->pc & ~1U), &raw16, sizeof(raw16));
            if ((raw16 & 0xf800U) >= 0xe800U)
                copyin((uint8_t *) ((arm_ctx->pc & ~1U) + 2U), &raw16_hi, sizeof(raw16_hi));
            raw_insn = raw16;
            instruction = raw16;
        } else {
            copyin((uint8_t *) arm_ctx->pc, &raw_insn, sizeof(uint32_t));
            instruction = OSSwapInt32(raw_insn);
        }
        splx(spl);

        /* Emulate ARMv7s SDIV/UDIV before lazy VFP enable (Cortex-A5 lacks IDIV). */
        if (n31_emulate_idiv(arm_ctx, is_thumb, raw_insn, raw16_hi))
            return;

        boolean_t is_trap_insn = FALSE;
        if (is_thumb) {
            /* Thumb-16 UDF (0xde00..0xdeff, notably 0xdefe __builtin_trap) */
            if ((raw_insn & 0xff00U) == 0xde00U)
                is_trap_insn = TRUE;
        } else {
            /* ARM UDF / __builtin_trap (0xe7ffdefe -> swapped 0xfedeffe7) */
            if (instruction == 0xfedeffe7U || (raw_insn & 0x0ff000f0U) == 0x07f000f0U)
                is_trap_insn = TRUE;
        }

        if (!is_trap_insn)
        {
            boolean_t vfp_intr = ml_set_interrupts_enabled(FALSE);
            uint32_t cur_fpexc = n31_vfp_get_fpexc();
            if (!thread->machine.vfp_enable || !(cur_fpexc & (1U << 30)))
            {
                /*
                 * Lazy VFP/NEON enable on first FP/NEON instruction after context switch
                 * (or recover if hardware FPEXC.EN drifted out of sync with vfp_enable).
                 */
                if (thread->machine.vfp_enable && !(cur_fpexc & (1U << 30))) {
                    printf("N31 VFP desync recovered: vfp_en=1 fpexc=0x%08x pc=0x%08x\n",
                           cur_fpexc, arm_ctx->pc);
                }
                thread->machine.vfp_dirty = 0;
                vfp_enable_exception(TRUE);
                vfp_context_load(&thread->machine.vfp_regs);
                thread->machine.vfp_enable = TRUE;
                ml_set_interrupts_enabled(vfp_intr);
                return;
            }
            ml_set_interrupts_enabled(vfp_intr);
        }
        if (!is_trap_insn && !is_thumb && thread->machine.vfp_enable)
        {
            if (n31_emulate_vfp_short_vector(thread, arm_ctx, raw_insn))
                return;
        }
        {
            uint32_t dbg_fpexc = n31_vfp_get_fpexc();
            uint32_t dbg_fpscr = (dbg_fpexc & (1U << 30)) ? n31_vfp_get_fpscr() : 0U;
            uint32_t dbg_cpacr = 0;
            __asm__ volatile("mrc p15, 0, %0, c1, c0, 2" : "=r"(dbg_cpacr));
            printf("N31 undef: thumb=%d raw=0x%04x:%04x vfp_en=%d fpexc=0x%08x fpscr=0x%08x cpacr=0x%08x\n",
                   is_thumb ? 1 : 0, raw_insn, raw16_hi, thread->machine.vfp_enable,
                   dbg_fpexc, dbg_fpscr, dbg_cpacr);
        }
#else
        thumb_offset = (arm_ctx->cpsr & (1 << 5)) ? 1 : 0;

/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)
        leo_instruction_error =
#endif
/* IOS7LEO_DYLD_END */
        copyin((uint8_t *) (arm_ctx->pc + thumb_offset), &instruction,
               sizeof(uint32_t));
        splx(spl);

        /* i should really fix this crap properly........ */

        /*
         * Check the instruction encoding to see if it's a coprocessor instruction.
         */
        instruction = OSSwapInt32(instruction);

        /*
         * dyld's faulting one. I really just need to redo all of the VFP detection
         * code, which will happen one day... I just hate myself for this.
         */
        if(instruction != 0xfedeffe7)
        {
            /*
             * NEON instruction.
             */
            thread->machine.vfp_dirty = 0;
            if (!thread->machine.vfp_enable) {
                /*
                 * Enable VFP.
                 */
                vfp_enable_exception(TRUE);
                vfp_context_load(&thread->machine.vfp_regs);
                /*
                 * Continue user execution.
                 */
                thread->machine.vfp_enable = TRUE;
            }
            return;
        }
#endif


/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)
        leo_dyld_match=leo_instruction_error==0 && ios7leo_dyld_matches(thread,arm_ctx,instruction);
        leo_dyld_skip_dump=leo_dyld_match && ios7leo_dyld_repeat(thread->task,arm_ctx);
        if(!leo_dyld_skip_dump) {
#endif
/* IOS7LEO_DYLD_END */
        printf
            (ANSI_COLOR_RED "%s[%d]: " ANSI_COLOR_GREEN "usermode undefined instruction, EXC_BAD_INSTRUCTION at 0x%08x in map %p (pmap %p)" ANSI_COLOR_RESET "\n",
             proc_name_address(thread->task->bsd_info),
             proc_pid(thread->task->bsd_info), arm_ctx->pc, map, map->pmap);
        printf("Thread has ARM register state:\n"
               "    r0: 0x%08x  r1: 0x%08x  r2: 0x%08x  r3: 0x%08x\n"
               "    r4: 0x%08x  r5: 0x%08x  r6: 0x%08x  r7: 0x%08x\n"
               "    r8: 0x%08x  r9: 0x%08x r10: 0x%08x r11: 0x%08x\n"
               "   r12: 0x%08x  sp: 0x%08x  lr: 0x%08x  pc: 0x%08x\n"
               "  cpsr: 0x%08x\n", arm_ctx->r[0], arm_ctx->r[1], arm_ctx->r[2],
               arm_ctx->r[3], arm_ctx->r[4], arm_ctx->r[5], arm_ctx->r[6],
               arm_ctx->r[7], arm_ctx->r[8], arm_ctx->r[9], arm_ctx->r[10],
               arm_ctx->r[11], arm_ctx->r[12], arm_ctx->sp, arm_ctx->lr,
               arm_ctx->pc, arm_ctx->cpsr);
        printf("dyld_all_image_info_addr: 0x%08x   dyld_all_image_info_size: 0x%08x\n",
            thread->task->all_image_info_addr, thread->task->all_image_info_size);
#if defined(BOARD_CONFIG_S5L8740_N31)
        if ((instruction == 0xfedeffe7 || (is_thumb && (raw_insn & 0xff00U) == 0xde00U))) {
            char trap_msg[192];
            uint32_t stk[4] = {0, 0, 0, 0};
            if (arm_ctx->sp >= 0x1000 && arm_ctx->sp < 0x80000000)
                (void)copyin((user_addr_t)arm_ctx->sp, stk, sizeof(stk));
            uint32_t ptrs[6] = { arm_ctx->r[0], arm_ctx->r[4], stk[0], stk[1], stk[2], stk[3] };
            const char *names[6] = { "r0", "r4", "sp0", "sp1", "sp2", "sp3" };
            for (int ti = 0; ti < 6; ti++) {
                if (ptrs[ti] >= 0x1000 && ptrs[ti] < 0x80000000) {
                    bzero(trap_msg, sizeof(trap_msg));
                    if (copyin((user_addr_t)ptrs[ti], trap_msg, sizeof(trap_msg) - 1) == 0 &&
                        trap_msg[0] >= 0x20 && trap_msg[0] < 0x7f) {
                        printf("N31 trap_msg[%s]: %s\n", names[ti], trap_msg);
                    }
                }
            }
            uint32_t fp = arm_ctx->r[7];
            printf("N31 bt:");
            for (int fi = 0; fi < 6 && fp >= 0x1000 && fp < 0x80000000 && (fp & 3) == 0; fi++) {
                uint32_t frame[2] = {0, 0};
                if (copyin((user_addr_t)fp, frame, sizeof(frame)) != 0)
                    break;
                printf(" 0x%08x", frame[1]);
                if (frame[0] <= fp)
                    break;
                fp = frame[0];
            }
            printf("\n");
            if (arm_ctx->r[4] >= 0x1000 && arm_ctx->r[4] < 0x80000000 && (arm_ctx->r[4] & 0xfffU) == 0) {
                uint32_t pg[8] = {0};
                if (copyin((user_addr_t)arm_ctx->r[4], pg, sizeof(pg)) == 0) {
                    printf("N31 page[0x%08x]: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                           arm_ctx->r[4], pg[0], pg[1], pg[2], pg[3], pg[4], pg[5], pg[6], pg[7]);
                }
            }
        }
#endif
/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)
        }
#endif
/* IOS7LEO_DYLD_END */


        /*
         * xxx gate
         */
        exception_type = EXC_BAD_INSTRUCTION;
        exception_subcode = 0;
    } else if (cpsr == 0x17) {
        panic("sleh_undef: undefined instruction in system mode");
    }

    /*
     * If there was a user exception, handle it.
     */
    if (exception_type) {
        ml_set_interrupts_enabled(TRUE);
/* IOS7LEO_DYLD_BEGIN */
#if defined(BOARD_CONFIG_QSD8250_LEO)
        if(leo_dyld_match) ios7leo_dyld_witness(thread->task,arm_ctx);
#endif
/* IOS7LEO_DYLD_END */

        doexception(exception_type, exception_subcode, 0);
    }

    /*
     * Done.
     */
    return;
}
