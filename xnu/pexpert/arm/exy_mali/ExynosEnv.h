/* XNU shim environment for the shared Mali-T628 core (~/exynos5/uefi/Exynos5420Pkg/Drivers/Gpu/MaliCore.c,
 * copied unchanged). Register blocks and GPU memory are ml_io_map'ed (uncached), so cache maintenance is a
 * barrier only. DEBUG() prints into the shim's RAM log. */
#ifndef __EXYNOS_ENV_H__
#define __EXYNOS_ENV_H__
#include <stdint.h>

typedef uint8_t UINT8; typedef uint16_t UINT16; typedef uint32_t UINT32; typedef uint64_t UINT64;
typedef int32_t INT32; typedef int64_t INT64; typedef uintptr_t UINTN; typedef intptr_t INTN;
typedef uint8_t BOOLEAN; typedef void VOID; typedef char CHAR8;
#define TRUE 1
#define FALSE 0
#define IN
#define OUT
#define OPTIONAL
#define CONST const
#define STATIC static
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

static inline UINT32 MmioRead32(UINTN a) { return *(volatile UINT32 *)a; }
static inline UINT32 MmioWrite32(UINTN a, UINT32 v) { *(volatile UINT32 *)a = v; return v; }
static inline UINT32 MmioAnd32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) & m); }
static inline UINT32 MmioOr32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) | m); }

void exy_mali_udelay(UINT32 us);
void exy_mali_printf(const char *fmt, ...);
#define MicroSecondDelay(us) exy_mali_udelay((UINT32)(us))

static inline VOID *ZeroMem(VOID *p, UINTN n) { volatile UINT8 *b = p; while (n--) *b++ = 0; return p; }
static inline VOID EnvCacheClean(VOID *va, UINTN sz) { (void)va; (void)sz; __asm__ volatile("dsb" ::: "memory"); }
static inline VOID EnvCacheInvalidate(VOID *va, UINTN sz) { (void)va; (void)sz; __asm__ volatile("dsb" ::: "memory"); }

#define DEBUG_INFO 0x40
#define DEBUG_ERROR 0x80000000
#define DEBUG_VERBOSE 0x400000
#define DEBUG(x) exy_mali_dbg x
#define exy_mali_dbg(lvl, ...) exy_mali_printf(__VA_ARGS__)
#endif
