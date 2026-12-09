/* Nano-kernel environment for the shared DW-MMC host + Broadcom SDIO cores (UEFI Drivers/SdCardDxe/Dwmci.c,
 * Drivers/BcmWlan/BcmSdio.c + BcmWpa.c, copied unchanged; same as xnushim5420/wlan on iOS 9).
 * pe_exynos5420_wlan.c: one bus thread owns the chip, interrupt-driven (BCM_SDIO_IDMAC). */
#ifndef __MMC_ENV_H__
#define __MMC_ENV_H__
#include <stdint.h>
#include <sys/types.h>
#include <stdarg.h>
typedef uint8_t UINT8; typedef uint16_t UINT16; typedef uint32_t UINT32; typedef uint64_t UINT64;
typedef int16_t INT16; typedef int32_t INT32; typedef int64_t INT64; typedef uintptr_t UINTN; typedef intptr_t INTN;
typedef uint8_t BOOLEAN; typedef void VOID; typedef char CHAR8; typedef UINT64 EFI_LBA; typedef UINTN EFI_STATUS;
#define TRUE 1
#define FALSE 0
#define STATIC static
#define CONST const
#define IN
#define OUT
#define OPTIONAL
#define EFIAPI
#define ASSERT(x) ((void)0)
#define EFI_ENCODE_ERROR(x)    ((EFI_STATUS)(0x80000000u | (x)))
#define EFI_SUCCESS            ((EFI_STATUS)0)
#define EFI_INVALID_PARAMETER  EFI_ENCODE_ERROR (2)
#define EFI_UNSUPPORTED        EFI_ENCODE_ERROR (3)
#define EFI_BAD_BUFFER_SIZE    EFI_ENCODE_ERROR (4)
#define EFI_NOT_READY          EFI_ENCODE_ERROR (6)
#define EFI_DEVICE_ERROR       EFI_ENCODE_ERROR (7)
#define EFI_OUT_OF_RESOURCES   EFI_ENCODE_ERROR (9)
#define EFI_NO_MEDIA           EFI_ENCODE_ERROR (12)
#define EFI_NOT_FOUND          EFI_ENCODE_ERROR (14)
#define EFI_TIMEOUT            EFI_ENCODE_ERROR (18)
#define EFI_CRC_ERROR          EFI_ENCODE_ERROR (27)
#define EFI_ERROR(s)           (((INTN)(s)) < 0)
#define EFI_PAGE_SIZE          4096u
#define EFI_SIZE_TO_PAGES(n)   (((n) + 4095u) / 4096u)
#ifndef MIN
#define MIN(a, b)       (((a) < (b)) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b)       (((a) > (b)) ? (a) : (b))
#endif
#define ARRAY_SIZE(a)   (sizeof (a) / sizeof ((a)[0]))
static inline void ZeroMem(void *p, UINTN n) { volatile UINT8 *b = p; while (n--) *b++ = 0; }
static inline void CopyMem(void *d, const void *s, UINTN n) { UINT8 *a = d; const UINT8 *b = s; while (n--) *a++ = *b++; }
static inline void SetMem(void *p, UINTN n, UINT8 v) { UINT8 *b = p; while (n--) *b++ = v; }
static inline INTN CompareMem(const VOID *A, const VOID *B, UINTN n)
{ const UINT8 *p = A, *q = B; for (; n; n--, p++, q++) if (*p != *q) return (INTN)*p - (INTN)*q; return 0; }
/* the DMA pool is mapped uncached: nothing to maintain */
#define InvalidateDataCacheRange(p, n)  ((VOID)(p), (VOID)(n))
#define WriteBackDataCacheRange(p, n)   ((VOID)(p), (VOID)(n))
static inline UINT32 MmioRead32(UINTN a) { return *(volatile UINT32 *)a; }
static inline void MmioWrite32(UINTN a, UINT32 v) { *(volatile UINT32 *)a = v; }
static inline void MmioOr32(UINTN a, UINT32 v) { MmioWrite32(a, MmioRead32(a) | v); }
static inline void MmioAnd32(UINTN a, UINT32 v) { MmioWrite32(a, MmioRead32(a) & v); }
/* wlan.c: bump allocator over the reserved, uncached DMA pool (VA -> PA linear) */
VOID *exy_wlan_dma_alloc(UINTN pages);
UINT32 exy_wlan_dma_phys(const VOID *va);
#define DmaAllocatePages(n)  exy_wlan_dma_alloc(n)
#define DMA_ADDRESS(va)      exy_wlan_dma_phys(va)
void exy_wlan_udelay(UINT32 us);
void exy_wlan_log(UINTN lvl, const char *fmt, ...);   /* "%a" -> "%s" */
UINT64 exy_wlan_ticks(void);
typedef struct { VOID (*Stall)(UINTN us); } EFI_SHIM_BOOT_SERVICES;
void exy_wlan_stall(UINTN us);
static const EFI_SHIM_BOOT_SERVICES mEfiShimBs = { exy_wlan_stall };
#define gBS (&mEfiShimBs)
#define GetPerformanceCounter() exy_wlan_ticks()
#define DEBUG_INFO     0x00000040
#define DEBUG_VERBOSE  0x00400000
#define DEBUG_ERROR    0x80000000
#define DEBUG(x) exy_wlan_log x
#endif
