/** @file
  Exynos5420 Cortex-A15 cluster DVFS (see A15Dvfs.h).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include "Library/IoLib.h"
#include "A15Dvfs.h"

// CMU_CPU offsets
#define APLL_LOCK          0x0000
#define APLL_CON0          0x0100
#define CLK_SRC_CPU        0x0200
#define CLK_MUX_STAT_CPU   0x0400
#define CLK_DIV_CPU0       0x0500
#define CLK_DIV_CPU1       0x0504
#define CLK_DIV_STAT_CPU0  0x0600
#define CLK_DIV_STAT_CPU1  0x0604
#define ARM_EMA_CTRL       0x1008
#define   ARM_WAS_ENABLE     (1u << 12)

// CMU_TOP offsets: MX_MSPLL_CPU source and the PLLs it can pick
#define CLK_SRC_TOP7       0x021C
#define MX_MSPLL_CPU(s)    (((s) >> 12) & 0x3)
STATIC CONST UINT32  mMsPllCon0[4] = { 0x0120, 0x0128, 0x0180, 0x0160 };   // CPLL DPLL MPLL SPLL

#define PLL_PMS_MASK       ((0x3FFu << 16) | (0x3Fu << 8) | 0x7u)
#define PLL_M(c)           (((c) >> 16) & 0x3FF)
#define PLL_P(c)           (((c) >> 8) & 0x3F)
#define PLL_S(c)           ((c) & 0x7)
#define PLL_LOCKED         (1u << 29)
#define XTAL_HZ            24000000u

#define MUX_CPU_SEL        (1u << 16)
#define MUX_HPM_SEL        (1u << 20)
#define MUX_CPU_STAT(s)    (((s) >> 16) & 0x7)
#define MUX_STAT_APLL      1
#define MUX_STAT_MSPLL     2

#define DIV0(Cpud, Atb, PclkDbg, Apll, Arm2)  \
  (((Cpud) << 4) | ((Atb) << 16) | ((PclkDbg) << 20) | ((Apll) << 24) | ((Arm2) << 28))
#define DIV_CPU0_MASK      DIV0 (0x7u, 0x7u, 0x7u, 0x7u, 0x7u)
#define DIV_CPU1_MASK      ((0x7u << 0) | (0x7u << 4))
#define DIV_CPU1_VALUE     ((7u << 0) | (7u << 4))    // COPY 7, HPM 7 at every level
#define EMA_BASE_UV        950000u

#define PMS(m, p, s)       (((UINT32)(m) << 16) | ((UINT32)(p) << 8) | (UINT32)(s))
#define MARGIN_UV          25000u

CONST A15_OPP  gA15Opp[A15_OPP_COUNT] = {
  { 1800, PMS (225, 3, 0), DIV0 (4, 7, 7, 3, 0), 1225000 + MARGIN_UV },
  { 1700, PMS (425, 6, 0), DIV0 (3, 7, 7, 3, 0), 1187500 + MARGIN_UV },
  { 1600, PMS (200, 3, 0), DIV0 (3, 7, 7, 3, 0), 1150000 + MARGIN_UV },
  { 1500, PMS (250, 4, 0), DIV0 (3, 7, 7, 3, 0), 1112500 + MARGIN_UV },
  { 1400, PMS (175, 3, 0), DIV0 (3, 7, 7, 3, 0), 1087500 + MARGIN_UV },
  { 1300, PMS (325, 6, 0), DIV0 (2, 7, 7, 3, 0), 1062500 + MARGIN_UV },
  { 1200, PMS (200, 2, 1), DIV0 (2, 7, 7, 3, 0), 1037500 + MARGIN_UV },
  { 1100, PMS (275, 3, 1), DIV0 (2, 7, 7, 3, 0), 1012500 + MARGIN_UV },
  { 1000, PMS (250, 3, 1), DIV0 (2, 6, 6, 3, 0),  987500 + MARGIN_UV },
  {  900, PMS (150, 2, 1), DIV0 (2, 6, 6, 3, 0),  962500 + MARGIN_UV },
  {  800, PMS (200, 3, 1), DIV0 (2, 5, 5, 3, 0),  937500 + MARGIN_UV },
  {  700, PMS (175, 3, 1), DIV0 (2, 5, 5, 3, 0),  912500 + MARGIN_UV },
  {  600, PMS (200, 2, 2), DIV0 (2, 4, 4, 3, 0),  900000 + MARGIN_UV },
  {  500, PMS (250, 3, 2), DIV0 (2, 3, 3, 3, 0),  900000 + MARGIN_UV },
  {  400, PMS (200, 3, 2), DIV0 (2, 3, 3, 3, 0),  900000 + MARGIN_UV },
  {  300, PMS (200, 2, 3), DIV0 (2, 3, 3, 3, 0),  900000 + MARGIN_UV },
  {  200, PMS (200, 3, 3), DIV0 (2, 3, 3, 3, 0),  900000 + MARGIN_UV },
};

STATIC
UINT32
PllHz (
  IN UINT32  Con
  )
{
  if (PLL_P (Con) == 0) {
    return 0;
  }
  return (UINT32)(((UINT64)XTAL_HZ * PLL_M (Con)) / ((UINT64)PLL_P (Con) << PLL_S (Con)));
}

UINT32
A15ArmClockHz (
  IN A15_DVFS  *Dvfs
  )
{
  UINT32  Mux = MUX_CPU_STAT (MmioRead32 (Dvfs->Cmu + CLK_MUX_STAT_CPU));
  UINT32  Hz;
  UINT32  Div;

  if (Mux == MUX_STAT_APLL) {
    Hz = PllHz (MmioRead32 (Dvfs->Cmu + APLL_CON0));
  } else if (Mux == MUX_STAT_MSPLL) {
    Hz = PllHz (MmioRead32 (Dvfs->CmuTop + mMsPllCon0[MX_MSPLL_CPU (MmioRead32 (Dvfs->CmuTop + CLK_SRC_TOP7))]));
  } else {
    return 0;
  }
  Div = MmioRead32 (Dvfs->Cmu + CLK_DIV_CPU0);
  return Hz / ((Div & 0x7) + 1) / (((Div >> 28) & 0x7) + 1);
}

UINTN
A15FindLevel (
  IN A15_DVFS  *Dvfs
  )
{
  UINT32  Pms = MmioRead32 (Dvfs->Cmu + APLL_CON0) & PLL_PMS_MASK;
  UINTN   Index;

  for (Index = 0; Index < A15_OPP_COUNT; Index++) {
    if (gA15Opp[Index].Pms == Pms) {
      return Index;
    }
  }
  return A15_OPP_COUNT;
}

STATIC
INTN
WaitMux (
  IN A15_DVFS  *Dvfs,
  IN UINT32    Want
  )
{
  UINTN  Retry;

  for (Retry = 0; MUX_CPU_STAT (MmioRead32 (Dvfs->Cmu + CLK_MUX_STAT_CPU)) != Want; Retry++) {
    if (Retry > 100000) {
      return -1;
    }
  }
  return 0;
}

STATIC
VOID
SetDividers (
  IN A15_DVFS  *Dvfs,
  IN UINT32    DivCpu0
  )
{
  UINTN  Retry;

  MmioAndThenOr32 (Dvfs->Cmu + CLK_DIV_CPU0, ~DIV_CPU0_MASK, DivCpu0);
  for (Retry = 0; (Retry < 100000) && ((MmioRead32 (Dvfs->Cmu + CLK_DIV_STAT_CPU0) & 0x11111111) != 0); Retry++) {
  }
  MmioAndThenOr32 (Dvfs->Cmu + CLK_DIV_CPU1, ~DIV_CPU1_MASK, DIV_CPU1_VALUE);
  for (Retry = 0; (Retry < 100000) && ((MmioRead32 (Dvfs->Cmu + CLK_DIV_STAT_CPU1) & 0x111) != 0); Retry++) {
  }
}

/**
  New M/P/S: S only = direct write; otherwise relock with the core parked on MX_MSPLL_CPU.
**/
STATIC
INTN
SetApll (
  IN A15_DVFS  *Dvfs,
  IN UINT32    Pms
  )
{
  UINT32  Con = MmioRead32 (Dvfs->Cmu + APLL_CON0);
  UINTN   Retry;

  if ((Con & (PLL_PMS_MASK & ~0x7u)) == (Pms & ~0x7u)) {
    MmioAndThenOr32 (Dvfs->Cmu + APLL_CON0, ~0x7u, PLL_S (Pms));
    return 0;
  }
  MmioOr32 (Dvfs->Cmu + CLK_SRC_CPU, MUX_CPU_SEL | MUX_HPM_SEL);
  if (WaitMux (Dvfs, MUX_STAT_MSPLL) != 0) {
    MmioAnd32 (Dvfs->Cmu + CLK_SRC_CPU, ~(MUX_CPU_SEL | MUX_HPM_SEL));
    return -1;
  }
  MmioWrite32 (Dvfs->Cmu + APLL_LOCK, PLL_P (Pms) * 250);
  MmioAndThenOr32 (Dvfs->Cmu + APLL_CON0, ~PLL_PMS_MASK, Pms);
  for (Retry = 0; (MmioRead32 (Dvfs->Cmu + APLL_CON0) & PLL_LOCKED) == 0; Retry++) {
    if (Retry > 1000) {
      return -2;                          // stays on MX_MSPLL_CPU (400 MHz): safe at any of our voltages
    }
    Dvfs->Stall (10);
  }
  MmioAnd32 (Dvfs->Cmu + CLK_SRC_CPU, ~(MUX_CPU_SEL | MUX_HPM_SEL));
  return WaitMux (Dvfs, MUX_STAT_APLL);
}

STATIC
VOID
SetEma (
  IN A15_DVFS  *Dvfs,
  IN UINT32    Uv
  )
{
  // exynos5420_set_ema_CA15(): the write assist only at or below 950 mV
  if (Uv > EMA_BASE_UV) {
    MmioAnd32 (Dvfs->Cmu + ARM_EMA_CTRL, ~ARM_WAS_ENABLE);
  } else {
    MmioOr32 (Dvfs->Cmu + ARM_EMA_CTRL, ARM_WAS_ENABLE);
  }
}

INTN
A15SetLevel (
  IN OUT A15_DVFS  *Dvfs,
  IN     UINTN     Level
  )
{
  CONST A15_OPP  *New;
  UINTN          Old;
  INTN           Result;

  if (Level >= A15_OPP_COUNT) {
    return -10;
  }
  New = &gA15Opp[Level];
  Old = (Dvfs->Level < A15_OPP_COUNT) ? Dvfs->Level : A15FindLevel (Dvfs);
  if (Old == Level) {
    Dvfs->Level = Level;
    return 0;
  }
  if ((Old >= A15_OPP_COUNT) || (Level < Old)) {
    //
    // Faster (or from an unknown point: treat as faster, the voltage goes first).
    //
    if (Dvfs->SetVdd (Dvfs->Context, New->Uv) != 0) {
      return -11;
    }
    SetEma (Dvfs, New->Uv);
    SetDividers (Dvfs, New->DivCpu0);
    Result = SetApll (Dvfs, New->Pms);
    if (Result != 0) {
      Dvfs->Level = A15_OPP_COUNT;
      return Result;
    }
  } else {
    //
    // Slower: the clock first, the voltage last.
    //
    Result = SetApll (Dvfs, New->Pms);
    if (Result != 0) {
      Dvfs->Level = A15_OPP_COUNT;
      return Result;
    }
    SetDividers (Dvfs, New->DivCpu0);
    SetEma (Dvfs, New->Uv);
    if (Dvfs->SetVdd (Dvfs->Context, New->Uv) != 0) {
      Dvfs->Level = Level;                // clock is right, voltage still the old (higher) one: safe
      return -12;
    }
  }
  Dvfs->Level = Level;
  return 0;
}
