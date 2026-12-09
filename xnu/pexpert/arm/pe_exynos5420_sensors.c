/*
 * chagallte sensors for the nano kernel (port of xnushim5420/sensors.c, iOS 9).
 * Legacy s3c I2C3 (0x12C90000, GPA1(2) SDA / GPA1(3) SCL, function 3), board-universal5420-sensor.c:
 * BMA255 accel 0x18 (feeds the nano accelerometer HID service through n31_accel_read_xyz), BMG160 gyro 0x68,
 * AK09911C compass 0x0C, CM3323 light 0x10 (probed and mirrored only, no iOS consumer yet).
 *
 * Axis mapping (boot-arg accel_map, default 0): bit0 swap X/Y, bit1 negate X, bit2 negate Y, bit3 negate Z.
 * Mirror for cpu1mon: mon.py sym exy_sensors 32.
 */
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>

#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)

extern void delay(int usec);

#define trd(a)       (*(volatile uint32_t *)(a))
#define twr(a, v)    (*(volatile uint32_t *)(a) = (v))

#define I2C3_PA      0x12C90000u
#define GPIO_B_PA    0x14010000u   /* GPA1 at +0x20 */
#define CMU_PA       0x10020000u
#define SYSREG_PA    0x10050000u
#define IICCON 0x00u
#define IICSTAT 0x04u
#define IICDS 0x0Cu
#define IICLC 0x10u
#define CON ((1u << 7) | (1u << 6) | (1u << 5) | 1u)    /* ~65 kHz */

struct exy_sensors_mirror {
	uint32_t magic, seq, present, errs;    /* present: 1 accel, 2 gyro, 4 compass, 8 light */
	int16_t accel[3], pad;                 /* raw, 1/1024 g */
	int32_t out[3];                        /* last value handed to HID, Q16.16 g */
	uint32_t map, init_r;
};
volatile struct exy_sensors_mirror exy_sensors __attribute__((aligned(64)));

static uintptr_t i2c;
static int state;   /* 0 = not probed, 1 = ok, -1 = failed */

static int i2c_wait(void)
{
	for (uint32_t i = 0; i < 5000u; i++) { if (trd(i2c + IICCON) & (1u << 4)) return 0; delay(1); }
	return -1;
}
static void i2c_stop(uint32_t mode)
{
	twr(i2c + IICSTAT, mode);
	twr(i2c + IICCON, CON);
	for (uint32_t i = 0; i < 1000u && (trd(i2c + IICSTAT) & (1u << 5)); i++) delay(1);
}
static int xfer(uint8_t addr, const uint8_t *w, uint32_t wn, uint8_t *r, uint32_t rn)
{
	if (wn) {
		twr(i2c + IICCON, CON);
		twr(i2c + IICSTAT, 0xD0u);
		twr(i2c + IICDS, (uint32_t)addr << 1);
		twr(i2c + IICSTAT, 0xF0u);
		if (i2c_wait()) { i2c_stop(0xD0u); return -1; }
		if (trd(i2c + IICSTAT) & 1u) { i2c_stop(0xD0u); return -2; }
		for (uint32_t i = 0; i < wn; i++) {
			twr(i2c + IICDS, w[i]);
			twr(i2c + IICCON, CON);
			if (i2c_wait()) { i2c_stop(0xD0u); return -3; }
			if (trd(i2c + IICSTAT) & 1u) { i2c_stop(0xD0u); return -4; }
		}
		if (!rn) { i2c_stop(0xD0u); return 0; }
	}
	twr(i2c + IICSTAT, 0x90u);
	twr(i2c + IICDS, ((uint32_t)addr << 1) | 1u);
	twr(i2c + IICSTAT, 0xB0u);
	twr(i2c + IICCON, CON);
	if (i2c_wait()) { i2c_stop(0x90u); return -5; }
	if (trd(i2c + IICSTAT) & 1u) { i2c_stop(0x90u); return -6; }
	for (uint32_t i = 0; i < rn; i++) {
		twr(i2c + IICCON, i == rn - 1u ? (CON & ~(1u << 7)) : CON);
		if (i2c_wait()) { i2c_stop(0x90u); return -7; }
		r[i] = (uint8_t)trd(i2c + IICDS);
	}
	i2c_stop(0x90u);
	return 0;
}
static int rreg(uint8_t a, uint8_t reg, uint8_t *v, uint32_t n) { return xfer(a, &reg, 1, v, n); }
static int wreg(uint8_t a, uint8_t reg, uint8_t v) { uint8_t b[2] = { reg, v }; return xfer(a, b, 2, 0, 0); }

static int sensors_probe(void)
{
	exy_sensors.magic = 0x534E5253u;   /* 'SRNS' */
	uint32_t map = 0;
	PE_parse_boot_argn("accel_map", &map, sizeof(map));
	exy_sensors.map = map;
	i2c = ml_io_map(I2C3_PA, 0x1000);
	uintptr_t gpb = ml_io_map(GPIO_B_PA, 0x1000), cmu = ml_io_map(CMU_PA, 0x1000), sys = ml_io_map(SYSREG_PA, 0x1000);
	if (!i2c || !gpb || !cmu || !sys) return -10;
	twr(sys + 0x234u, trd(sys + 0x234u) & ~(1u << 3));                 /* channel 3 = legacy I2C */
	twr(cmu + 0x950u, trd(cmu + 0x950u) | (1u << 9));                  /* gate I2C3 */
	twr(gpb + 0x20u, (trd(gpb + 0x20u) & ~0xFF00u) | 0x3300u);         /* GPA1(2,3) function 3 */
	twr(gpb + 0x28u, trd(gpb + 0x28u) & ~0xF0u);                       /* board pull-ups */
	twr(i2c + IICLC, 0);
	twr(i2c + IICCON, CON);
	twr(i2c + IICSTAT, 0x10u);
	uint8_t id = 0;
	int r = -1;
	for (int t = 0; t < 4 && r; t++) { r = rreg(0x18, 0x00, &id, 1); if (r) delay(2000); }
	if (!r && id == 0xFA) {                                             /* BMA255 */
		wreg(0x18, 0x14, 0xB6); delay(3000);                            /* soft reset */
		wreg(0x18, 0x0F, 0x03); wreg(0x18, 0x10, 0x0C); wreg(0x18, 0x11, 0x00);   /* +-2 g, 125 Hz, normal */
		exy_sensors.present |= 1u;
	}
	kprintf("SENSORS: bma255 r=%d id=%x map=%x\n", r, id, map);
	id = 0;
	if (!rreg(0x68, 0x00, &id, 1) && id == 0x0F) exy_sensors.present |= 2u;
	uint8_t id2 = 0;
	if (!rreg(0x0C, 0x00, &id, 1) && !rreg(0x0C, 0x01, &id2, 1) && id == 0x48 && id2 == 0x05) exy_sensors.present |= 4u;
	kprintf("SENSORS: present %x\n", exy_sensors.present);
	return (exy_sensors.present & 1u) ? 0 : (r ? r : -11);
}

/* Called by the nano accelerometer IOHIDEventService poll (IOS7LeoHIDTouch.cpp). Returns 1 with Q16.16 g. */
int n31_accel_read_xyz(int32_t *x, int32_t *y, int32_t *z)
{
	if (!state) {
		int r = sensors_probe();
		exy_sensors.init_r = (uint32_t)r;
		state = r ? -1 : 1;
	}
	if (state < 0) return 0;
	uint8_t d[6];
	if (rreg(0x18, 0x02, d, 6)) { exy_sensors.errs++; return 0; }
	int32_t v[3];
	for (int i = 0; i < 3; i++) {
		int16_t a = (int16_t)(((uint16_t)d[i * 2 + 1] << 8) | (d[i * 2] & 0xF0u)) >> 4;
		exy_sensors.accel[i] = a;
		v[i] = (int32_t)a << 6;                                         /* 1024 = 1 g -> 65536 */
	}
	uint32_t m = exy_sensors.map;
	if (m & 1u) { int32_t t = v[0]; v[0] = v[1]; v[1] = t; }
	if (m & 2u) v[0] = -v[0];
	if (m & 4u) v[1] = -v[1];
	if (m & 8u) v[2] = -v[2];
	exy_sensors.out[0] = v[0]; exy_sensors.out[1] = v[1]; exy_sensors.out[2] = v[2];
	exy_sensors.seq++;
	if (x) *x = v[0];
	if (y) *y = v[1];
	if (z) *z = v[2];
	return 1;
}

#endif /* BOARD_CONFIG_EXYNOS5420_CHAGALL */
