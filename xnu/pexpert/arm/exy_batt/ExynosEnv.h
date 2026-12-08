/* XNU shim environment for the shared battery code (~/exynos5/uefi/Exynos5420Pkg/Drivers/BatteryDxe/BatteryCore.c
 * and I2CDxe/GpioI2c.c, built unchanged from battery.c). Runs in one thread_call, so no locking. */
#ifndef __EXYNOS_ENV_H__
#define __EXYNOS_ENV_H__
#include <stdint.h>

typedef uint8_t UINT8; typedef uint16_t UINT16; typedef uint32_t UINT32; typedef uint64_t UINT64;
typedef int16_t INT16; typedef int32_t INT32; typedef int64_t INT64; typedef uintptr_t UINTN; typedef intptr_t INTN;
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

void exy_mali_udelay(UINT32 us);
void exy_mali_printf(const char *fmt, ...);
#define MicroSecondDelay(us) exy_mali_udelay((UINT32)(us))
static inline VOID EnvSleepMs(UINTN ms) { exy_mali_udelay((UINT32)ms * 1000u); }

#define EXYNOS_I2C_FIRST_GPIO_BUS 17
#define I2C_M_RD 0x0001
typedef struct { UINT16 Addr; UINT16 Flags; UINT16 Len; UINT8 *Buf; } EXYNOS_I2C_MSG;

extern UINTN exy_batt_gpio_va;            /* GPIO part 3 (PA 0x14010000): GPA2, GPB0, GPB3 */
#define EXYNOS_GPIO_B_BASE exy_batt_gpio_va

#define DEBUG_INFO 0x40
#define DEBUG_ERROR 0x80000000
#define DEBUG(x) exy_batt_dbg x
#define exy_batt_dbg(lvl, ...) exy_mali_printf(__VA_ARGS__)
#endif
