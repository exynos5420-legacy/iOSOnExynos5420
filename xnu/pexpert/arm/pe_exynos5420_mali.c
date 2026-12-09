/*
 * chagallte Mali-T628 MP6 for the nano kernel: port of xnushim5420/gpu.c (iOS 9, IOAcceleratorES ABI v2)
 * to native kernel APIs. MaliCore.c (shared UEFI/Windows core) is compiled unchanged from exy_mali/.
 *
 * Memory (outside XNU RAM 0x20000000-0x5FFFFFFF, cpu1mon at 0x70000000, lk2nd FB at 0x67000000):
 *   pool   0x80000000 + 4 x 96 MiB client slices, identity-mapped in GPU AS0
 *   pt     0x98000000, 4 MiB GPU page tables
 *   snap   0x98400000, 16 MiB debug snapshot area (clientMemoryForType 1)
 * Imported user memory (IOSurfaces, wired): GPU VA window 0xA0000000 + client * 256 MiB.
 *
 * C API for the IOKit user client (iokit/.../ExynosMali.cpp): exy_mali_*.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include <kern/task.h>
#include <kern/locks.h>
#include <vm/pmap.h>
#include <stdarg.h>
#include "exy_mali/MaliCore.c"

extern void delay(int usec);
extern void IOSleep(unsigned milliseconds);
extern int vsnprintf(char *, size_t, const char *, va_list);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);

#define POOL_PA         0x80000000u
#define CLIENT_SLICE    0x06000000u
#define MAX_CLIENTS     4u
#define POOL_SIZE       (CLIENT_SLICE * MAX_CLIENTS)
#define GPU_PT_PA       (POOL_PA + POOL_SIZE)        /* 0x98000000 */
#define GPU_PT_SIZE     0x00400000u
#define SNAP_PA         (GPU_PT_PA + GPU_PT_SIZE)    /* 0x98400000 */
#define SNAP_SIZE       0x01000000u
#define GPU_ABI         2u

#define XNU_RAM_PA      0x20000000u
#define XNU_RAM_END     0x60000000u
#define IMP_WIN_BASE    0xA0000000u
#define IMP_WIN_SIZE    0x10000000u
#define IMP_MAX         256u
#define IMP_MAX_BYTES   0x02000000u

static EXYNOS_MALI mali;
static MALI_PT_POOL pool;
static lck_grp_t *gpu_grp;
static lck_mtx_t *gpu_mtx;
static int gpu_ready;
static void *gpu_clients[MAX_CLIENTS];
static uint32_t gpu_jobs, gpu_faults;
struct gpu_import { uint32_t va, size; };
static struct gpu_import gpu_imports[MAX_CLIENTS][IMP_MAX];
static uint32_t gpu_import_count[MAX_CLIENTS];

void exy_mali_udelay(UINT32 us) { delay((int)us); }

void exy_mali_printf(const char *fmt, ...)
{
	char b[256], f2[160];
	va_list ap;
	unsigned i = 0;
	for (const char *p = fmt; *p && i < sizeof(f2) - 1; p++)      /* EDK %a (ASCII string) -> %s */
		f2[i++] = (p > fmt && p[-1] == '%' && *p == 'a') ? 's' : *p;
	f2[i] = 0;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), f2, ap);
	va_end(ap);
	kprintf("%s", b);
}

/* Clean + invalidate all data caches by set/way (cpus=1). Mali-T628 is not IO-coherent. */
static void dcache_flush_all(void)
{
	uint32_t clidr;
	__asm__ volatile("dsb\n mrc p15, 1, %0, c0, c0, 1" : "=r"(clidr));
	uint32_t loc = (clidr >> 24) & 7u;
	for (uint32_t lvl = 0; lvl < loc; lvl++) {
		if (((clidr >> (lvl * 3u)) & 7u) < 2u)
			continue;
		uint32_t ccsidr;
		__asm__ volatile("mcr p15, 2, %1, c0, c0, 0\n isb\n mrc p15, 1, %0, c0, c0, 0"
		                 : "=r"(ccsidr) : "r"(lvl << 1));
		uint32_t lshift = (ccsidr & 7u) + 4u;
		uint32_t ways = (ccsidr >> 3) & 0x3FFu;
		uint32_t sets = (ccsidr >> 13) & 0x7FFFu;
		uint32_t wshift = ways ? (uint32_t)__builtin_clz(ways) : 0u;
		for (uint32_t w = 0; w <= ways; w++)
			for (uint32_t st = 0; st <= sets; st++) {
				uint32_t v = (w << wshift) | (st << lshift) | (lvl << 1);
				__asm__ volatile("mcr p15, 0, %0, c7, c14, 2" :: "r"(v));
			}
	}
	__asm__ volatile("dsb\n isb" ::: "memory");
}

static void gpu_lock(void) { if (gpu_mtx) lck_mtx_lock(gpu_mtx); }
static void gpu_unlock(void) { if (gpu_mtx) lck_mtx_unlock(gpu_mtx); }

void exy_mali_setup(void)
{
	if (!gpu_mtx) {
		gpu_grp = lck_grp_alloc_init("exy_mali", LCK_GRP_ATTR_NULL);
		gpu_mtx = lck_mtx_alloc_init(gpu_grp, LCK_ATTR_NULL);
	}
}

static void gpu_import_unmap_locked(int ci, uint32_t idx)
{
	struct gpu_import *im = &gpu_imports[ci][idx];
	if (!im->size) return;
	MaliPtUnmap(&pool, im->va, im->size >> 12);
	MaliAsFlush(&mali, 0, im->va, im->size);
	im->va = im->size = 0;
	gpu_import_count[ci]--;
}

static uint32_t gpu_import_locked(int ci, uint32_t uva, uint32_t size)
{
	if (!uva || (uva & 0xFFFu) || !size || (size & 0xFFFu) || size > IMP_MAX_BYTES || uva + size < uva)
		return 0;
	pmap_t pmap = get_task_pmap(current_task());
	if (!pmap) return 0;
	int slot = -1;
	for (uint32_t i = 0; i < IMP_MAX; i++)
		if (!gpu_imports[ci][i].size) { slot = (int)i; break; }
	if (slot < 0) return 0;
	uint32_t wbase = IMP_WIN_BASE + (uint32_t)ci * IMP_WIN_SIZE, va = wbase;
	for (;;) {
		int moved = 0;
		for (uint32_t i = 0; i < IMP_MAX; i++) {
			struct gpu_import *o = &gpu_imports[ci][i];
			if (o->size && va < o->va + o->size && o->va < va + size) { va = o->va + o->size; moved = 1; }
		}
		if (!moved) break;
	}
	if (va + size > wbase + IMP_WIN_SIZE) return 0;
	UINTN pfn[64];
	for (uint32_t off = 0; off < size; off += 64u * 0x1000u) {
		uint32_t n = (size - off) >> 12;
		if (n > 64u) n = 64u;
		for (uint32_t k = 0; k < n; k++) {
			uint32_t ppn = (uint32_t)pmap_find_phys(pmap, (addr64_t)(uva + off + k * 0x1000u));
			uint32_t pa = ppn << 12;
			if (!ppn || pa < XNU_RAM_PA || pa >= XNU_RAM_END) {
				if (off) { MaliPtUnmap(&pool, va, off >> 12); MaliAsFlush(&mali, 0, va, off); }
				exy_mali_printf("MALI: import %x+%x: page %x not RAM (%x)\n", uva, size, off + k * 0x1000u, pa);
				return 0;
			}
			pfn[k] = ppn;
		}
		if (MaliPtMapPages(&pool, va + off, pfn, n) != 0) {
			MaliPtUnmap(&pool, va, (off + n * 0x1000u) >> 12);
			MaliAsFlush(&mali, 0, va, off + n * 0x1000u);
			exy_mali_printf("MALI: import: page tables exhausted\n");
			return 0;
		}
	}
	MaliAsFlush(&mali, 0, va, size);
	gpu_imports[ci][slot].va = va;
	gpu_imports[ci][slot].size = size;
	gpu_import_count[ci]++;
	return va;
}

static int gpu_init_locked(void)
{
	if (gpu_ready)
		return gpu_ready > 0 ? 0 : -1;
	EXYNOS_MALI *m = &mali;
	gpu_ready = -1;
	m->Gpu = ml_io_map(MALI_GPU_PHYS, 0x5000);
	m->Cmu = ml_io_map(MALI_CMU_TOP_PHYS, 0x1000);
	m->Pmu = ml_io_map(MALI_PMU_G3D_PHYS, 0x1000);
	vm_offset_t pt = ml_io_map(GPU_PT_PA, GPU_PT_SIZE);
	if (!m->Gpu || !m->Cmu || !m->Pmu || !pt) {
		exy_mali_printf("MALI: map failed\n");
		return -1;
	}
	if (MaliPowerUp(m, 266) != 0) {
		exy_mali_printf("MALI: power-up failed at step %u\n", m->Step);
		return -1;
	}
	MaliLogState(m);
	pool.Va = (UINT8 *)pt;
	pool.Pa = GPU_PT_PA;
	pool.Size = GPU_PT_SIZE;
	if (MaliPtInit(&pool) || MaliPtMap(&pool, POOL_PA, POOL_PA, POOL_SIZE) || MaliAsEnable(m, 0, &pool)) {
		exy_mali_printf("MALI: AS0 setup failed (pt %u bytes)\n", (UINT32)pool.Used);
		return -1;
	}
	exy_mali_printf("MALI: ready, GPU_ID %08x shaders %x, pool %08x+%08x, pt %u bytes\n",
	                m->GpuId, m->ShaderPresent, POOL_PA, POOL_SIZE, (UINT32)pool.Used);
	gpu_ready = 1;
	return 0;
}

static int gpu_client(void *uc, int alloc)
{
	for (unsigned i = 0; i < MAX_CLIENTS; i++)
		if (gpu_clients[i] == uc)
			return (int)i;
	if (!alloc)
		return -1;
	for (unsigned i = 0; i < MAX_CLIENTS; i++)
		if (!gpu_clients[i]) {
			gpu_clients[i] = uc;
			exy_mali_printf("MALI: client %u = %p\n", i, uc);
			return (int)i;
		}
	return -1;
}

/* cpu1mon mirror (mon.py sym exy_gpu_dbg 32): 'MALI', jobs, faults, timeouts, last fault status, last fault jc,
 * start errors, last ok jc */
volatile uint32_t exy_gpu_dbg[8] __attribute__((aligned(32)));

static uint32_t gpu_run_locked(uint64_t jc, uint32_t req)
{
	exy_gpu_dbg[0] = 0x494C414Du;
	EXYNOS_MALI *m = &mali;
	uint32_t slot = (req & 1u) ? MALI_SLOT_FRAGMENT : MALI_SLOT_OTHER;
	if (MaliJobStart(m, slot, 0, jc) != 0) {
		exy_gpu_dbg[6]++;
		return 0xFFFFFFFEu;
	}
	for (uint32_t i = 0; i < 2200u; i++) {
		uint32_t raw = MmioRead32(m->Gpu + 0x1000);  /* JOB_INT_RAWSTAT */
		if (raw & (1u << (slot + 16))) {
			uint32_t st = MmioRead32(m->Gpu + 0x1800 + slot * 0x80 + 0x24);
			MmioWrite32(m->Gpu + 0x1004, 1u << (slot + 16));
			exy_gpu_dbg[2]++; exy_gpu_dbg[4] = st; exy_gpu_dbg[5] = (uint32_t)jc;
			if (gpu_faults++ < 16u) {
				exy_mali_printf("MALI: job fault jc %08x slot %u\n", (UINT32)jc, slot);
				MaliLogFault(m, slot, 0);
			}
			MmioWrite32(m->Gpu + 0x2004, 0xFFFFFFFFu);
			return st ? st : 0xFFFFFFFDu;
		}
		if (raw & (1u << slot)) {
			MmioWrite32(m->Gpu + 0x1004, 1u << slot);
			gpu_jobs++;
			exy_gpu_dbg[1]++; exy_gpu_dbg[7] = (uint32_t)jc;
			return 0;
		}
		if (i < 200u)
			delay(10);
		else
			IOSleep(1);
	}
	exy_gpu_dbg[3]++;
	exy_mali_printf("MALI: job timeout jc %08x slot %u\n", (UINT32)jc, slot);
	MaliLogFault(m, slot, 0);
	return 0xFFFFFFFFu;
}

/* ---- C API for ExynosMali.cpp -------------------------------------------------------------- */

struct exy_gpu_params {
	uint32_t gpu_id, l2_features, core_features, tiler_features, mem_features, mmu_features;
	uint32_t as_present, js_present, shader_present, tiler_present, l2_present, stack_present;
	uint32_t thread_max_threads, thread_max_workgroup_size, thread_max_barrier_size, thread_features;
	uint32_t texture_features[4];
	uint32_t js_features[16];
	uint32_t coherency_features, afbc_features, thread_tls_alloc, nr_core_groups;
	uint32_t pool_gpu_va, slice_size, abi, clock_hz;
};

uint32_t exy_mali_params_size(void) { return sizeof(struct exy_gpu_params); }

/* Bind (alloc) a client slot and make sure the GPU is up. Returns slot or -1/-2. */
int exy_mali_client_enter(void *uc)
{
	gpu_lock();
	int ci = gpu_client(uc, 1);
	if (ci >= 0 && gpu_init_locked() != 0)
		ci = -2;
	gpu_unlock();
	return ci;
}

void exy_mali_client_gone(void *uc)
{
	gpu_lock();
	int i = gpu_client(uc, 0);
	if (i >= 0) {
		for (uint32_t k = 0; k < IMP_MAX; k++)
			gpu_import_unmap_locked(i, k);
		gpu_clients[i] = 0;
		exy_mali_printf("MALI: client %u closed\n", (UINT32)i);
	}
	gpu_unlock();
}

void exy_mali_info(int ci, uint64_t *so, uint32_t *so_cnt, void *po, uint32_t *po_size)
{
	EXYNOS_MALI *m = &mali;
	uint32_t spa = POOL_PA + (uint32_t)ci * CLIENT_SLICE;
	if (so && *so_cnt >= 4u) {
		so[0] = m->GpuId; so[1] = spa; so[2] = CLIENT_SLICE; so[3] = GPU_ABI;
		*so_cnt = 4;
	}
	if (po && *po_size >= sizeof(struct exy_gpu_params)) {
		struct exy_gpu_params *p = po;
		uintptr_t g = m->Gpu;
		bzero(p, sizeof(*p));
		p->gpu_id = m->GpuId; p->l2_features = m->L2Features; p->core_features = m->CoreFeatures;
		p->tiler_features = m->TilerFeatures; p->mem_features = m->MemFeatures;
		p->mmu_features = m->MmuFeatures; p->as_present = m->AsPresent; p->js_present = m->JsPresent;
		p->shader_present = m->ShaderPresent; p->tiler_present = m->TilerPresent;
		p->l2_present = m->L2Present; p->stack_present = MmioRead32(g + 0xE00);
		p->thread_max_threads = MmioRead32(g + 0xA0);
		p->thread_max_workgroup_size = MmioRead32(g + 0xA4);
		p->thread_max_barrier_size = MmioRead32(g + 0xA8);
		p->thread_features = MmioRead32(g + 0xAC);
		for (unsigned i = 0; i < 4; i++) p->texture_features[i] = MmioRead32(g + 0xB0 + 4 * i);
		for (unsigned i = 0; i < 16; i++) p->js_features[i] = MmioRead32(g + 0xC0 + 4 * i);
		p->coherency_features = MmioRead32(g + 0x300);
		p->thread_tls_alloc = MmioRead32(g + 0x310);
		p->nr_core_groups = (m->L2Present & 0xFFFFu) == 0x11u ? 2u : 1u;
		p->pool_gpu_va = spa; p->slice_size = CLIENT_SLICE; p->abi = GPU_ABI; p->clock_hz = m->ClockHz;
		*po_size = sizeof(*p);
	}
}

/* SUBMIT: in = {jc lo, jc hi, req}. Returns kIOReturn-style 0 / bad arg via *bad. */
uint32_t exy_mali_submit(int ci, const uint32_t *in, int *bad)
{
	uint64_t jc = in[0] | (uint64_t)in[1] << 32;
	uint32_t spa = POOL_PA + (uint32_t)ci * CLIENT_SLICE;
	*bad = 0;
	if (jc < spa || jc >= (uint64_t)spa + CLIENT_SLICE) { *bad = 1; return 0; }
	gpu_lock();
	int coh = gpu_import_count[ci] != 0u;
	if (coh) dcache_flush_all();
	uint32_t st = gpu_run_locked(jc, in[2]);
	if (coh) dcache_flush_all();
	gpu_unlock();
	return st;
}

uint32_t exy_mali_import(int ci, uint32_t uva, uint32_t size)
{
	gpu_lock();
	uint32_t va = gpu_import_locked(ci, uva, size);
	gpu_unlock();
	return va;
}

int exy_mali_release(int ci, uint32_t va)
{
	int ok = 0;
	gpu_lock();
	for (uint32_t k = 0; k < IMP_MAX; k++)
		if (gpu_imports[ci][k].size && gpu_imports[ci][k].va == va) {
			gpu_import_unmap_locked(ci, k);
			ok = 1;
			break;
		}
	gpu_unlock();
	return ok;
}

uint32_t exy_mali_slice_pa(int ci) { return POOL_PA + (uint32_t)ci * CLIENT_SLICE; }
uint32_t exy_mali_slice_size(void) { return CLIENT_SLICE; }
uint32_t exy_mali_snap_pa(void) { return SNAP_PA; }
uint32_t exy_mali_snap_size(void) { return SNAP_SIZE; }
#endif
