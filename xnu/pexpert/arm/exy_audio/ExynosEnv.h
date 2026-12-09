/* XNU (nano kernel) environment for the shared audio cores, copied unchanged from
 * ~/exynos5/uefi/Exynos5420Pkg/Drivers/{SpiDxe/SpiCore.c, Audio/Wm5102Core.c, Audio/ExynosI2sCore.c}
 * (same code as xnushim5420/audiohw.c on iOS 9). Callers serialize (pe_exynos5420_audio.c lock). */
#ifndef __EXYNOS_ENV_H__
#define __EXYNOS_ENV_H__
#include <stdint.h>

typedef uint8_t UINT8; typedef uint16_t UINT16; typedef uint32_t UINT32; typedef uint64_t UINT64;
typedef int8_t INT8; typedef int16_t INT16; typedef int32_t INT32; typedef int64_t INT64;
typedef uintptr_t UINTN; typedef intptr_t INTN;
typedef uint8_t BOOLEAN; typedef void VOID; typedef char CHAR8;
#define TRUE 1
#define FALSE 0
#define IN
#define OUT
#define OPTIONAL
#define EFIAPI
#define CONST const
#define STATIC static
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#define ABS(a)    (((a) < 0) ? -(a) : (a))

static inline UINT32 MmioRead32(UINTN a) { return *(volatile UINT32 *)a; }
static inline UINT32 MmioWrite32(UINTN a, UINT32 v) { *(volatile UINT32 *)a = v; return v; }
static inline UINT32 MmioAnd32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) & m); }
static inline UINT32 MmioOr32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) | m); }
static inline UINT32 MmioAndThenOr32(UINTN a, UINT32 m, UINT32 o) { return MmioWrite32(a, (MmioRead32(a) & m) | o); }

extern void exy_audio_udelay(UINT32 us);     /* spin (any context) */
extern void exy_audio_msleep(UINT32 ms);     /* block (thread context) */
extern void kprintf(const char *fmt, ...);
#define MicroSecondDelay(us) exy_audio_udelay((UINT32)(us))
static inline VOID EnvSleepMs(UINTN ms) { exy_audio_msleep((UINT32)ms); }

#define DEBUG_INFO 0x40
#define DEBUG_ERROR 0x80000000
/* UEFI DEBUG(): "%a" (ASCII string) is rewritten to "%s" by exy_audio_log() */
extern void exy_audio_log(UINTN lvl, const char *fmt, ...);
#define DEBUG(x) exy_audio_log x
#endif
