#ifndef __SHIM_IOLIB_H__
#define __SHIM_IOLIB_H__
static inline UINT32 MmioRead32(UINTN a) { return *(volatile UINT32 *)a; }
static inline UINT32 MmioWrite32(UINTN a, UINT32 v) { *(volatile UINT32 *)a = v; return v; }
static inline UINT32 MmioAnd32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) & m); }
static inline UINT32 MmioOr32(UINTN a, UINT32 m) { return MmioWrite32(a, MmioRead32(a) | m); }
static inline UINT32 MmioAndThenOr32(UINTN a, UINT32 m, UINT32 o) { return MmioWrite32(a, (MmioRead32(a) & m) | o); }
#endif
