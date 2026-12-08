/** @file
  Exynos5420 Cortex-A15 cluster DVFS: the operating points of Samsung's v1awifi kernel
  (drivers/cpufreq/exynos5420-cpufreq.c, mach/asv-exynos5420.h ASV group 0 + 25 mV, as CpuFreqDxe) and
  the level change sequence of exynos5420_set_frequency_CA15():
    up:   VDD_ARM, EMA, dividers, APLL
    down: APLL, dividers, EMA, VDD_ARM
  the APLL relock parks the core on MX_MSPLL_CPU (SPLL, 400 MHz); only S changing = no relock.
  Portable (UEFI test app now, exynospep later): MMIO through the caller's mapping, VDD_ARM through a
  callback (the PMIC belongs to whoever owns I2C bus 7).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#ifndef __A15_DVFS_H__
#define __A15_DVFS_H__

#include "Base.h"

typedef struct {
  UINT32  Mhz;
  UINT32  Pms;        // APLL_CON0 M << 16 | P << 8 | S
  UINT32  DivCpu0;    // CLK_DIV_CPU0 {CPUD, ATB, PCLK_DBG, APLL, ARM2}
  UINT32  Uv;         // VDD_ARM, ASV group 0 + 25 mV
} A15_OPP;

#define A15_OPP_COUNT  17                   // 1800 .. 200 MHz, index 0 = fastest
extern CONST A15_OPP  gA15Opp[A15_OPP_COUNT];

typedef struct {
  UINTN    Cmu;                             // CMU_CPU (0x10010000) as the caller sees it
  UINTN    CmuTop;                          // CMU_TOP (0x10020000)
  // VDD_ARM in microvolts; 0 = set and verified.  Called at most twice per change.
  INTN     (*SetVdd) (VOID *Context, UINT32 MicroVolts);
  VOID     (*Stall) (UINTN MicroSeconds);
  VOID     *Context;
  UINTN    Level;                           // current index into gA15Opp, or A15_OPP_COUNT = unknown
} A15_DVFS;

/**
  The current ARMCLK in Hz from the CMU (0 if the mux is in an unexpected state).
**/
UINT32
A15ArmClockHz (
  IN A15_DVFS  *Dvfs
  );

/**
  The table index whose APLL setting is programmed now, or A15_OPP_COUNT.
**/
UINTN
A15FindLevel (
  IN A15_DVFS  *Dvfs
  );

/**
  Change to gA15Opp[Level].  0 on success; < 0 = nothing or only the voltage raised (safe), the clock
  is where it was.
**/
INTN
A15SetLevel (
  IN OUT A15_DVFS  *Dvfs,
  IN     UINTN     Level
  );

#endif
