/* XNU shim environment for the shared A15 DVFS code (~/exynos5/uefi/Exynos5420Pkg/Drivers/CpuFreq/A15Dvfs.c) */
#ifndef __SHIM_BASE_H__
#define __SHIM_BASE_H__
#include <stdint.h>
typedef uint8_t UINT8; typedef uint16_t UINT16; typedef uint32_t UINT32; typedef uint64_t UINT64;
typedef int32_t INT32; typedef uintptr_t UINTN; typedef intptr_t INTN; typedef uint8_t BOOLEAN; typedef void VOID;
#define TRUE 1
#define FALSE 0
#define IN
#define OUT
#define CONST const
#define STATIC static
#endif
