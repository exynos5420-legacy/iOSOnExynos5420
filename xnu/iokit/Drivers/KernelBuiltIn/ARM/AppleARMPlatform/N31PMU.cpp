#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * N31PMU.cpp -- Apple iPod nano 7G (S5L8740) PMU over I2C1 (0x3c900000, slave 0x73),
 * hardware buttons (Home, Power, Play/Pause, Vol+, Vol-), RTC wall-clock sync,
 * and native IOPMPowerSource battery/charger provider.
 *
 * Works identically on real S5L8740 silicon and NanoEmu (nano7_pmu.c / nano7_i2c.c).
 */
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>

extern "C" {
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
}

static bool n31_screenshot_bootarg(void)
{
    static int cached = -1;
    if (cached < 0) {
        uint32_t v = 0;
        cached = (PE_parse_boot_argn("n31_screenshot", &v, sizeof(v)) && v != 0) ? 1 : 0;
    }
    return cached != 0;
}

#define N31_I2C1_PHYS     0x3c900000u
#define N31_CLKCON_PHYS   0x3c500000u
#define N31_GPIO_PHYS     0x3cf00000u
#define N31_PMU_ADDR      0x73u
#define N31_ACCEL_ADDR    0x18u /* ST LIS3DH (WHO_AM_I 0x0F==0x33) or Bosch BMA250 (0x00==0x03) */

#define I2C_BYTE_DONE     0x100u
#define I2C_STOP_DONE     0x2000u

/* Hardware button masks */
#define N31_BTN_HOME      (1u << 0)
#define N31_BTN_POWER     (1u << 1)
#define N31_BTN_PLAY      (1u << 2)
#define N31_BTN_VOLUP     (1u << 3)
#define N31_BTN_VOLDOWN   (1u << 4)

struct N31BtnEvent {
    uint16_t usagePage;
    uint16_t usage;
    uint32_t down;
};

static IOLock *gPmuLock = NULL;
static volatile uint8_t *gI2c1Regs = NULL;
static volatile uint8_t *gClkconRegs = NULL;
static volatile uint8_t *gGpioRegs = NULL;
static bool gPmuReady = false;
static bool gIdleKnown = false;
static uint8_t gR7Idle = 0x30u;
static uint8_t gR8Idle = 0x02u;
static uint32_t gPrevBtns = 0;
static uint32_t gPollCounter = 0;
static uint32_t gStopsLost = 0;

static N31BtnEvent gBtnRing[16];
static uint32_t gBtnHead = 0, gBtnTail = 0;

static inline uint32_t r32(volatile uint8_t *base, uint32_t off)
{
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

static inline void w32(volatile uint8_t *base, uint32_t off, uint32_t val)
{
    *(volatile uint32_t *)(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint64_t now_us(void)
{
    return mach_absolute_time() / 1000ULL;
}

static void i2c1_ungate(void)
{
    if (!gClkconRegs) return;
    w32(gClkconRegs, 0x4cu, r32(gClkconRegs, 0x4cu) & ~0x40u);
    w32(gClkconRegs, 0x6cu, r32(gClkconRegs, 0x6cu) & ~0x1000u);
}

static void i2c1_init(void)
{
    if (!gI2c1Regs) return;
    i2c1_ungate();
    w32(gI2c1Regs, 0x08u, 0x40u);
    w32(gI2c1Regs, 0x14u, 1u);
    w32(gI2c1Regs, 0x18u, 0u);
    w32(gI2c1Regs, 0x04u, 0x80u);
    w32(gI2c1Regs, 0x00u, 0u);
    w32(gI2c1Regs, 0x04u, 0u);
    w32(gI2c1Regs, 0x0cu, 0x40u);
    w32(gI2c1Regs, 0x00u, 0x181u);
    w32(gI2c1Regs, 0x04u, 0x10u);
    w32(gI2c1Regs, 0x28u, 0u);
    w32(gI2c1Regs, 0x20u, I2C_BYTE_DONE | I2C_STOP_DONE);
}

static int i2c1_byte_done(void)
{
    uint64_t t0 = now_us();
    for (uint32_t i = 0; i < 65536u; i++) {
        if ((r32(gI2c1Regs, 0x20u) & I2C_BYTE_DONE) || !(r32(gI2c1Regs, 0x04u) & 0x20u))
            return 1;
        if (now_us() - t0 >= 5000ULL)
            break;
    }
    return 0;
}

static void i2c1_resume_ack(uint32_t ack)
{
    w32(gI2c1Regs, 0x00u, (r32(gI2c1Regs, 0x00u) & ~0x90u) | ack);
    w32(gI2c1Regs, 0x20u, I2C_BYTE_DONE);
    w32(gI2c1Regs, 0x00u, r32(gI2c1Regs, 0x00u));
}

static int i2c1_stop(uint32_t mode)
{
    uint32_t tries = (gStopsLost >= 4u) ? 1u : 10u;
    int done = 0;
    w32(gI2c1Regs, 0x20u, I2C_STOP_DONE);
    w32(gI2c1Regs, 0x00u, r32(gI2c1Regs, 0x00u) | 0x2000u);
    while (tries-- && !done) {
        w32(gI2c1Regs, 0x04u, mode);
        i2c1_resume_ack(0x80u);
        uint64_t t0 = now_us();
        for (uint32_t i = 0; i < 8192u; i++) {
            if ((r32(gI2c1Regs, 0x20u) & I2C_STOP_DONE) || !(r32(gI2c1Regs, 0x04u) & 0x20u)) {
                done = 1;
                break;
            }
            if (now_us() - t0 >= 1000ULL)
                break;
        }
    }
    if (!done) {
        gStopsLost++;
        i2c1_init();
        return 0;
    }
    gStopsLost = 0;
    w32(gI2c1Regs, 0x00u, r32(gI2c1Regs, 0x00u) & ~0x2010u);
    w32(gI2c1Regs, 0x20u, I2C_BYTE_DONE | I2C_STOP_DONE);
    w32(gI2c1Regs, 0x00u, r32(gI2c1Regs, 0x00u));
    return 1;
}

static int i2c1_start(uint32_t mode, uint8_t addr8)
{
    uint64_t t_pre = now_us();
    while (now_us() - t_pre < 30ULL)
        __asm__ volatile("nop");
    uint64_t t0 = now_us();
    while ((r32(gI2c1Regs, 0x04u) & 0x20u) && (now_us() - t0 < 1000ULL))
        ;
    w32(gI2c1Regs, 0x20u, I2C_BYTE_DONE | I2C_STOP_DONE);
    w32(gI2c1Regs, 0x00u, 0x181u);
    w32(gI2c1Regs, 0x04u, mode);
    w32(gI2c1Regs, 0x0cu, addr8);
    w32(gI2c1Regs, 0x04u, mode | 0x20u);
    if (!i2c1_byte_done())
        return 0;
    return (r32(gI2c1Regs, 0x04u) & 1u) == 0u;
}

static int i2c1_write_reg(uint8_t slave7, uint8_t reg, uint8_t val)
{
    if (!gI2c1Regs) return 0;
    if (!i2c1_start(0xd0u, (uint8_t)(slave7 << 1))) {
        i2c1_stop(0xd0u);
        return 0;
    }
    w32(gI2c1Regs, 0x0cu, reg);
    i2c1_resume_ack(0x80u);
    if (!i2c1_byte_done() || (r32(gI2c1Regs, 0x04u) & 1u)) {
        i2c1_stop(0xd0u);
        return 0;
    }
    w32(gI2c1Regs, 0x0cu, val);
    i2c1_resume_ack(0x80u);
    int ok = i2c1_byte_done() && !(r32(gI2c1Regs, 0x04u) & 1u);
    i2c1_stop(0xd0u);
    return ok;
}

static int i2c1_read_reg(uint8_t slave7, uint8_t reg)
{
    if (!gI2c1Regs) return -1;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (!i2c1_start(0xd0u, (uint8_t)(slave7 << 1))) {
            i2c1_stop(0xd0u);
            continue;
        }
        w32(gI2c1Regs, 0x0cu, reg);
        i2c1_resume_ack(0x80u);
        if (!i2c1_byte_done() || (r32(gI2c1Regs, 0x04u) & 1u)) {
            i2c1_stop(0xd0u);
            continue;
        }
        i2c1_stop(0xd0u);

        if (!i2c1_start(0x90u, (uint8_t)((slave7 << 1) | 1u))) {
            i2c1_stop(0x90u);
            continue;
        }
        i2c1_resume_ack(0x00u); /* NACK last byte */
        if (!i2c1_byte_done()) {
            i2c1_stop(0x90u);
            continue;
        }
        uint8_t val = (uint8_t)(r32(gI2c1Regs, 0x0cu) & 0xffu);
        i2c1_stop(0x90u);
        return (int)val;
    }
    return -1;
}

static int i2c1_read_regs(uint8_t slave7, uint8_t reg, uint8_t *out, uint32_t len)
{
    if (!gI2c1Regs || !out || len == 0) return 0;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (!i2c1_start(0xd0u, (uint8_t)(slave7 << 1))) {
            i2c1_stop(0xd0u);
            continue;
        }
        w32(gI2c1Regs, 0x0cu, reg);
        i2c1_resume_ack(0x80u);
        if (!i2c1_byte_done() || (r32(gI2c1Regs, 0x04u) & 1u)) {
            i2c1_stop(0xd0u);
            continue;
        }
        i2c1_stop(0xd0u);

        if (!i2c1_start(0x90u, (uint8_t)((slave7 << 1) | 1u))) {
            i2c1_stop(0x90u);
            continue;
        }
        int ok = 1;
        for (uint32_t i = 0; i < len; i++) {
            i2c1_resume_ack((i + 1u < len) ? 0x80u : 0x00u);
            if (!i2c1_byte_done()) {
                ok = 0;
                break;
            }
            out[i] = (uint8_t)(r32(gI2c1Regs, 0x0cu) & 0xffu);
        }
        i2c1_stop(0x90u);
        if (ok) return 1;
    }
    return 0;
}

static int pmu_write_reg(uint8_t reg, uint8_t val)
{
    return i2c1_write_reg(N31_PMU_ADDR, reg, val);
}

static int pmu_read_reg(uint8_t reg)
{
    return i2c1_read_reg(N31_PMU_ADDR, reg);
}

/* Thread-safe public PMU & LIS3DH/BMA250 Accelerometer helpers for BT/HID drivers */
static int      gAccelType    = 0;     /* 1=LIS3DH (0x33), 2=BMA250 (0x03) */
static bool     gAccelPowered = false; /* On-demand power state (auto-suspends after 2s idle) */
static uint32_t gAccelIdleMs  = 0;

static void accel_set_power_locked(bool on)
{
    if (gAccelType == 0 || gAccelPowered == on)
        return;
    if (gAccelType == 1) {
        /* ST LIS3DH CTRL_REG1 (0x20): 0x57 = 100 Hz XYZ active, 0x00 = Power-Down (~0.5 uA) */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x20u, on ? 0x57u : 0x00u);
    } else if (gAccelType == 2) {
        /* Bosch BMA250 PMU_LPW (0x11): 0x00 = normal, 0x80 = suspend */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x11u, on ? 0x00u : 0x80u);
    }
    gAccelPowered = on;
    if (on) gAccelIdleMs = 0;
}

extern "C" int n31_pmu_write_reg(uint8_t reg, uint8_t val)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs) return 0;
    IOLockLock(gPmuLock);
    int ok = pmu_write_reg(reg, val);
    IOLockUnlock(gPmuLock);
    return ok;
}

extern "C" int n31_pmu_read_reg(uint8_t reg)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs) return -1;
    IOLockLock(gPmuLock);
    int v = pmu_read_reg(reg);
    IOLockUnlock(gPmuLock);
    return v;
}

static void accel_init_locked(void)
{
    gAccelType = 0;
    gAccelPowered = false;
    gAccelIdleMs = 0;
    /* Ensure PMU reg 0x10 bit 3 (0x08) is set before probing I2C1 slave 0x18,
     * wait >= 15 ms for rail settle, probe WHO_AM_I, then park in ~0.5 uA power-down
     * until an iOS app actually polls n31_accel_read_xyz(). */
    int p10 = pmu_read_reg(0x10u);
    if (p10 >= 0 && !(p10 & 0x08)) {
        (void)pmu_write_reg(0x10u, (uint8_t)(p10 | 0x08));
        IODelay(15000);
    }
    int who = i2c1_read_reg(N31_ACCEL_ADDR, 0x0fu);
    if (who == 0x33) {
        gAccelType = 1; /* ST LIS3DH */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x20u, 0x57u); /* 100 Hz, normal mode, XYZ en */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x23u, 0x80u); /* BDU=1, +-2g */
        IODelay(15000);
        int xlo = i2c1_read_reg(N31_ACCEL_ADDR, 0x28u), xhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x29u);
        int ylo = i2c1_read_reg(N31_ACCEL_ADDR, 0x2au), yhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x2bu);
        int zlo = i2c1_read_reg(N31_ACCEL_ADDR, 0x2cu), zhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x2du);
        int16_t x = (int16_t)((xhi << 8) | (xlo & 0xff));
        int16_t y = (int16_t)((yhi << 8) | (ylo & 0xff));
        int16_t z = (int16_t)((zhi << 8) | (zlo & 0xff));
        IOLog("N31Accel: LIS3DH online (WHO_AM_I=0x33) raw=(%d,%d,%d) mG=(%d,%d,%d) [on-demand]\n",
              (int)x, (int)y, (int)z, (int)x * 1000 / 16384, (int)y * 1000 / 16384, (int)z * 1000 / 16384);
        /* Immediately enter ~0.5 uA power-down until a client requests samples */
        gAccelPowered = true;
        accel_set_power_locked(false);
        return;
    }
    int chip = i2c1_read_reg(N31_ACCEL_ADDR, 0x00u);
    if (chip == 0x03) {
        gAccelType = 2; /* Bosch BMA250 */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x0fu, 0x03u); /* +-2g */
        (void)i2c1_write_reg(N31_ACCEL_ADDR, 0x10u, 0x0cu); /* 125 Hz */
        IOLog("N31Accel: BMA250 online (CHIP_ID=0x03) [on-demand]\n");
        gAccelPowered = true;
        accel_set_power_locked(false);
        return;
    }
    IOLog("N31Accel: probe 0x18 none (who0f=0x%02x chip00=0x%02x)\n",
          (unsigned)(who >= 0 ? who : 0xff), (unsigned)(chip >= 0 ? chip : 0xff));
}

extern "C" int n31_accel_read_xyz(int32_t *out_x_16_16, int32_t *out_y_16_16, int32_t *out_z_16_16)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs || gAccelType == 0)
        return 0;
    IOLockLock(gPmuLock);
    if (!gAccelPowered) {
        accel_set_power_locked(true);
    }
    gAccelIdleMs = 0;
    int16_t x = 0, y = 0, z = 0;
    int ok = 0;
    if (gAccelType == 1) {
        /* 6-byte auto-increment burst read (reg 0x28 | 0x80): 6x faster than 6 single reads! */
        uint8_t raw[6];
        if (i2c1_read_regs(N31_ACCEL_ADDR, 0x28u | 0x80u, raw, 6u)) {
            x = (int16_t)(((uint16_t)raw[1] << 8) | raw[0]);
            y = (int16_t)(((uint16_t)raw[3] << 8) | raw[2]);
            z = (int16_t)(((uint16_t)raw[5] << 8) | raw[4]);
            /* LIS3DH +-2g left-justified 16-bit: 16384 = 1.0G -> shift left 2 for Q16.16 G.
             * PCB die orientation is rotated 180 deg around X -> negate X for iOS portrait UIAcceleration! */
            if (out_x_16_16) *out_x_16_16 = -((int32_t)x << 2);
            if (out_y_16_16) *out_y_16_16 = (int32_t)y << 2;
            if (out_z_16_16) *out_z_16_16 = (int32_t)z << 2;
            ok = 1;
        }
    } else if (gAccelType == 2) {
        int xlo = i2c1_read_reg(N31_ACCEL_ADDR, 0x02u), xhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x03u);
        int ylo = i2c1_read_reg(N31_ACCEL_ADDR, 0x04u), yhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x05u);
        int zlo = i2c1_read_reg(N31_ACCEL_ADDR, 0x06u), zhi = i2c1_read_reg(N31_ACCEL_ADDR, 0x07u);
        if (xlo >= 0 && xhi >= 0 && ylo >= 0 && yhi >= 0 && zlo >= 0 && zhi >= 0) {
            x = (int16_t)((xhi << 8) | (xlo & 0xc0));
            y = (int16_t)((yhi << 8) | (ylo & 0xc0));
            z = (int16_t)((zhi << 8) | (zlo & 0xc0));
            if (out_x_16_16) *out_x_16_16 = (int32_t)x << 2;
            if (out_y_16_16) *out_y_16_16 = (int32_t)y << 2;
            if (out_z_16_16) *out_z_16_16 = (int32_t)z << 2;
            ok = 1;
        }
    }
    IOLockUnlock(gPmuLock);
    return ok;
}

static void push_btn_event(uint16_t page, uint16_t usage, uint32_t down)
{
    uint32_t next = (gBtnTail + 1u) & 15u;
    if (next == gBtnHead) return;
    gBtnRing[gBtnTail].usagePage = page;
    gBtnRing[gBtnTail].usage = usage;
    gBtnRing[gBtnTail].down = down;
    gBtnTail = next;
}

extern "C" int n31_display_is_on(void);
extern "C" void n31_activity_kick(void);

extern "C" void n31_pmu_set_accel_power(int on)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs || gAccelType == 0)
        return;
    /* Only force power-down on display sleep; wake happens lazily on demand
     * inside n31_accel_read_xyz() so MEMS stays at ~0.5 uA whenever idle. */
    if (!on) {
        IOLockLock(gPmuLock);
        accel_set_power_locked(false);
        IOLockUnlock(gPmuLock);
    }
}

static void sample_buttons_locked(void)
{
    uint32_t cur = 0;

    /* Volume buttons: plain active-low GPIOs on bank 5 (0x3cf000a4) */
    if (gGpioRegs) {
        uint32_t v = r32(gGpioRegs, 0xa4u);
        if ((v & 1u) == 0u) cur |= N31_BTN_VOLUP;
        if ((v & 2u) == 0u) cur |= N31_BTN_VOLDOWN;
    }

    /* Poll PMU button registers (reg7: bit4=Home, bit5=Power; reg8: bit1=Play)
     * in ONE 2-byte I2C burst every 20 ms (2-sample debounce = crisp 20-40 ms both awake & asleep). */
    static uint32_t cached_pmu_btns = 0;
    static uint8_t last_r7 = 0xffu, last_r8 = 0xffu;
    static uint32_t pmu_chg_logs = 0;
    if (gI2c1Regs) {
        uint8_t r78[2] = { 0, 0 };
        if (i2c1_read_regs(N31_PMU_ADDR, 7, r78, 2)) {
            int r7 = (int)r78[0];
            int r8 = (int)r78[1];
            if (!gIdleKnown) {
                gR7Idle = (uint8_t)r7;
                gR8Idle = (uint8_t)r8;
                last_r7 = gR7Idle;
                last_r8 = gR8Idle;
                gIdleKnown = true;
                IOLog("N31PMU: buttons idle r7=0x%02x r8=0x%02x\n", (unsigned)gR7Idle, (unsigned)gR8Idle);
            } else if (((uint8_t)r7 != last_r7 || (uint8_t)r8 != last_r8) && pmu_chg_logs < 16u) {
                pmu_chg_logs++;
                IOLog("N31PMU: btn regs r7=0x%02x (xor=0x%02x) r8=0x%02x (xor=0x%02x)\n",
                      (unsigned)r7, (unsigned)((uint8_t)r7 ^ gR7Idle),
                      (unsigned)r8, (unsigned)((uint8_t)r8 ^ gR8Idle));
                last_r7 = (uint8_t)r7;
                last_r8 = (uint8_t)r8;
            }
            uint32_t next_pmu = 0;
            if (((uint8_t)r7 ^ gR7Idle) & 0x10u) next_pmu |= N31_BTN_HOME;
            if (((uint8_t)r7 ^ gR7Idle) & 0x20u) next_pmu |= N31_BTN_POWER;
            if (((uint8_t)r8 ^ gR8Idle) & 0x02u) next_pmu |= N31_BTN_PLAY;
            /* Require 2 consecutive matching samples (~25-50 ms) to reject any 1-tick I2C glitch. */
            static uint32_t pending_pmu = 0;
            static uint8_t  pending_cnt = 0;
            if (next_pmu == pending_pmu) {
                if (pending_cnt < 2u) pending_cnt++;
            } else {
                pending_pmu = next_pmu;
                pending_cnt = 1u;
            }
            if (pending_cnt >= 2u && next_pmu != cached_pmu_btns) {
                int ev3 = pmu_read_reg(3);
                if (ev3 > 0) (void)pmu_write_reg(3, (uint8_t)ev3);
                cached_pmu_btns = next_pmu;
            }
        }
    }
    cur |= cached_pmu_btns;
    gPollCounter++;

    uint32_t diff = cur ^ gPrevBtns;
    if (diff) {
        static const struct { uint32_t bit; uint16_t page; uint16_t usage; } map[5] = {
            { N31_BTN_HOME,    0x0cu, 0x0040u }, /* Menu / Home */
            { N31_BTN_POWER,   0x0cu, 0x0030u }, /* Power / Lock */
            { N31_BTN_PLAY,    0x0cu, 0x00cdu }, /* Play / Pause */
            { N31_BTN_VOLUP,   0x0cu, 0x00e9u }, /* Volume Up */
            { N31_BTN_VOLDOWN, 0x0cu, 0x00eau }, /* Volume Down */
        };
        for (unsigned i = 0; i < 5u; i++) {
            if (diff & map[i].bit) {
                uint32_t down = (cur & map[i].bit) ? 1u : 0u;
                if (down) n31_activity_kick();
                push_btn_event(map[i].page, map[i].usage, down);
            }
        }
        gPrevBtns = cur;
    }
}

extern "C" void n31_blk_service_usb_idle(void);

static int gR26Init = -1;
static uint16_t gLcdDuty = 0x500u;
static uint16_t gLastNonZeroBacklight = 0x500u;

extern "C" void n31_pmu_poweroff_rails(void)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs)
        return;
    IOLockLock(gPmuLock);
    /* Power down backlight, accelerometer, and Bluetooth; keep I2C1 powered for wake. */
    (void)pmu_write_reg(0x26, 0x00u);
    (void)pmu_write_reg(0x24, 0x00u);
    (void)pmu_write_reg(0x25, 0x00u);
    accel_set_power_locked(false);
    (void)pmu_write_reg(0x4b, 0x09u); /* hold BT chip in reset */
    /* Clear sticky PMU W1C event registers so fresh power-button edge registers cleanly */
    (void)pmu_write_reg(0x01, 0xffu);
    (void)pmu_write_reg(0x02, 0xffu);
    (void)pmu_write_reg(0x03, 0xffu);
    (void)pmu_write_reg(0x04, 0xffu);
    IOLockUnlock(gPmuLock);
}

/* Raw I2C1 read of PMU button registers for power-off wake polling. */
extern "C" int n31_pmu_power_btn_down_raw(void)
{
    if (!gPmuReady || !gI2c1Regs)
        return 0;
    i2c1_ungate();
    uint8_t r78[2] = { 0, 0 };
    if (!i2c1_read_regs(N31_PMU_ADDR, 7u, r78, 2u)) {
        i2c1_init();
        if (!i2c1_read_regs(N31_PMU_ADDR, 7u, r78, 2u))
            return 0;
    }
    return (((r78[0] ^ gR7Idle) & 0x20u) != 0u) ? 1 : 0;
}

/* Lock-free, IRQ-free raw I2C1 check of PMU reg 0x03 bit 1 (latched Power press edge). */
extern "C" int n31_pmu_power_btn_edge_raw(void)
{
    if (!gPmuReady || !gI2c1Regs)
        return 0;
    i2c1_ungate();
    int r3 = i2c1_read_reg(N31_PMU_ADDR, 0x03u);
    if (r3 > 0 && ((uint8_t)r3 & 0x02u)) {
        (void)i2c1_write_reg(N31_PMU_ADDR, 0x03u, 0x02u);
        return 1;
    }
    return 0;
}

extern "C" void n31_pmu_set_backlight(int on)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs)
        return;
    IOLockLock(gPmuLock);
    /* If turning backlight ON after PWM was zeroed (e.g. sleep/wake), restore
     * the last visible brightness first so backlight never wakes at 0% duty. */
    if (on && gLcdDuty == 0u) {
        uint16_t lvl = gLastNonZeroBacklight ? gLastNonZeroBacklight : 0x500u;
        (void)pmu_write_reg(0x24, (uint8_t)((lvl >> 3) & 0xffu));
        (void)pmu_write_reg(0x25, (uint8_t)(lvl & 0x07u));
        gLcdDuty = lvl;
    }
    /* PMU (I2C1 0x73) reg 0x26 bit 0 enables LCD backlight boost. */
    int cur = pmu_read_reg(0x26);
    if (cur >= 0) {
        uint8_t next = on ? (uint8_t)(cur | 0x01u) : (uint8_t)(cur & ~0x01u);
        if (next != (uint8_t)cur) {
            (void)pmu_write_reg(0x26, next);
            IOLog("N31PMU: LCD backlight %s (reg26 0x%02x -> 0x%02x)\n",
                  on ? "ON" : "OFF", (unsigned)cur, (unsigned)next);
        }
    }
    IOLockUnlock(gPmuLock);
}

extern "C" void n31_pmu_set_brightness(uint16_t level_11bit)
{
    if (!gPmuReady || !gPmuLock || !gI2c1Regs)
        return;
    if (level_11bit > 0x7ffu) level_11bit = 0x7ffu;
    IOLockLock(gPmuLock);
    /* PMU 11-bit backlight PWM duty: reg 0x24 = [10:3], reg 0x25 = [2:0] */
    (void)pmu_write_reg(0x24, (uint8_t)((level_11bit >> 3) & 0xffu));
    (void)pmu_write_reg(0x25, (uint8_t)(level_11bit & 0x07u));
    gLcdDuty = level_11bit;
    if (level_11bit > 0u) gLastNonZeroBacklight = level_11bit;
    IOLockUnlock(gPmuLock);
}

extern "C" void n31_pmu_inject_button(uint16_t usage_page, uint16_t usage, uint32_t down)
{
    if (!gPmuReady || !gPmuLock) return;
    IOLockLock(gPmuLock);
    push_btn_event(usage_page, usage, down);
    IOLockUnlock(gPmuLock);
}

extern "C" int n31_pmu_poll_button(uint16_t *usage_page, uint16_t *usage, uint32_t *down)
{
    if (!gPmuReady || !gPmuLock || !usage_page || !usage || !down)
        return 0;
    /* Pure non-blocking ring pop: ZERO I2C1 or USB polling on the touch workloop!
     * Hardware buttons are sampled on N31PowerSource's own 25 ms timer. */
    if (!IOLockTryLock(gPmuLock))
        return 0;
    int got = 0;
    if (gBtnHead != gBtnTail) {
        *usage_page = gBtnRing[gBtnHead].usagePage;
        *usage = gBtnRing[gBtnHead].usage;
        *down = gBtnRing[gBtnHead].down;
        gBtnHead = (gBtnHead + 1u) & 15u;
        got = 1;
    }
    IOLockUnlock(gPmuLock);
    return got;
}

class N31PowerSource : public IOPMPowerSource {
    OSDeclareDefaultStructors(N31PowerSource)
    IOMemoryDescriptor *dI2c1, *dClk, *dGpio;
    IOMemoryMap *mI2c1, *mClk, *mGpio;
    IOWorkLoop *fLoop;
    IOTimerEventSource *fTimer;
    uint32_t fTickCount;
    bool fLastExt;
    bool fLastChg;
    unsigned int fLastPct;
    void refreshBattery(bool verbose);
    void syncRTC(void);
    void onTick(void);
    static void pmuTick(OSObject *owner, IOTimerEventSource *src);
public:
    virtual bool start(IOService *provider);
    virtual void free(void);
};

OSDefineMetaClassAndStructors(N31PowerSource, IOPMPowerSource)

static int pmu_read_adc_locked(uint8_t ch)
{
    if (!pmu_write_reg(0x30, (uint8_t)(0x10u | (ch & 0x0fu))))
        return -1;
    IODelay(200);
    int r31 = pmu_read_reg(0x31);
    int r32 = pmu_read_reg(0x32);
    if (r31 < 0 || r32 < 0)
        return -1;
    return (int)(((unsigned int)r32 << 2) | ((unsigned int)r31 & 3u));
}

void N31PowerSource::syncRTC(void)
{
    if (!gI2c1Regs) return;
    int c0 = pmu_read_reg(0x40);
    int c1 = pmu_read_reg(0x41);
    int c2 = pmu_read_reg(0x42);
    int c3 = pmu_read_reg(0x43);
    int o0 = pmu_read_reg(0x74);
    int o1 = pmu_read_reg(0x75);
    int o2 = pmu_read_reg(0x76);
    int o3 = pmu_read_reg(0x77);
    uint32_t unix_sec = 0;
    if (c0 >= 0 && c1 >= 0 && c2 >= 0 && c3 >= 0 &&
        o0 >= 0 && o1 >= 0 && o2 >= 0 && o3 >= 0) {
        uint32_t cnt = (uint32_t)c0 | ((uint32_t)c1 << 8) | ((uint32_t)c2 << 16) | ((uint32_t)c3 << 24);
        uint32_t off = (uint32_t)o0 | ((uint32_t)o1 << 8) | ((uint32_t)o2 << 16) | ((uint32_t)o3 << 24);
        unix_sec = cnt + off;
    }
    /* Fallback to a valid modern epoch (2026-01-01 12:00:00 UTC) if PMU RTC wasn't initialized */
    if (unix_sec < 1500000000u)
        unix_sec = 1767268800u;
    if (n31_screenshot_bootarg()) {
        /* 2026-01-09 09:41:00 UTC (classic Apple marketing time) */
        unix_sec = 1767951660u;
    }
    clock_set_calendar_microtime((clock_sec_t)unix_sec, 0);
    IOLog("N31PMU: synced calendar clock to unix=%u\n", unix_sec);
}

static volatile int gN31ExtConnected = 1;

extern "C" int n31_pmu_is_ext_connected(void)
{
    return gN31ExtConnected ? 1 : 0;
}

void N31PowerSource::refreshBattery(bool verbose)
{
    unsigned int mv = 4180u;
    unsigned int pct = 100u;
    bool ext = true;
    bool chg = false;
    int32_t ma = -80;

    if (n31_screenshot_bootarg()) {
        mv = 4200u;
        pct = 100u;
        ext = false;
        chg = false;
        ma = -50;
    } else if (gI2c1Regs) {
        int st = pmu_read_reg(0x05);
        if (st >= 0) {
            ext = (st & 0x40) != 0;
            chg = ext && ((st & 0x08) != 0);
        }
        /* PMU ADC ch 4 = battery voltage (2500 + raw*2000/1023 mV) */
        int raw_v = pmu_read_adc_locked(4);
        if (raw_v >= 0) {
            unsigned int calc_mv = 2500u + ((unsigned int)raw_v * 2000u) / 1023u;
            if (calc_mv >= 3000u && calc_mv <= 4500u)
                mv = calc_mv;
        }
        ma = chg ? 150 : -80;
    }

    if (!n31_screenshot_bootarg()) {
        if (mv >= 4150u) pct = 100u;
        else if (mv <= 3450u) pct = 5u;
        else pct = 5u + ((mv - 3450u) * 95u) / (4150u - 3450u);
    }

    gN31ExtConnected = ext ? 1 : 0;
    setExternalConnected(ext);
    setExternalChargeCapable(ext);
    setBatteryInstalled(true);
    setIsCharging(chg && pct < 100u);
    setCurrentCapacity(pct);
    setMaxCapacity(100u);
    setVoltage(mv);
    setProperty("FullyCharged", (!n31_screenshot_bootarg() && ext && pct >= 100u) ? kOSBooleanTrue : kOSBooleanFalse);
    setProperty("RawCurrentCapacity", pct, 32);
    setProperty("RawMaxCapacity", 100, 32);
    setProperty("InstantAmperage", (unsigned long long)(uint32_t)ma, 32);
    setProperty("Temperature", 2970, 32); /* 24.0 C in 0.1K */
    updateStatus();

    if (verbose || ext != fLastExt || chg != fLastChg || pct != fLastPct) {
        fLastExt = ext; fLastChg = chg; fLastPct = pct;
        IOLog("N31PMU: battery %u%% (%umV %dmA) ext=%u chg=%u\n",
              pct, mv, (int)ma, (unsigned)ext, (unsigned)chg);
    }
}

void N31PowerSource::pmuTick(OSObject *owner, IOTimerEventSource *src)
{
    N31PowerSource *self = OSDynamicCast(N31PowerSource, owner);
    if (self) self->onTick();
    /* Keep constant 20 ms polling awake & asleep so quick Power/Home wake taps are never missed */
    if (src) src->setTimeoutMS(20);
}

void N31PowerSource::onTick(void)
{
    if (!gPmuReady || !gPmuLock) return;
    IOLockLock(gPmuLock);
    sample_buttons_locked();
    uint32_t dt_ms = 20u;
    fTickCount += dt_ms;
    /* Auto-suspend MEMS accelerometer after 2 seconds with no client reads (~0.5 uA) */
    if (gAccelPowered) {
        gAccelIdleMs += dt_ms;
        if (gAccelIdleMs >= 2000u)
            accel_set_power_locked(false);
    }
    /* Refresh live battery/charging every 15 seconds regardless of screen power state */
    if (fTickCount >= 15000u) {
        fTickCount = 0;
        refreshBattery(false);
    }
    IOLockUnlock(gPmuLock);
}

bool N31PowerSource::start(IOService *provider)
{
    if (!IOPMPowerSource::start(provider))
        return false;

    dI2c1 = dClk = dGpio = NULL;
    mI2c1 = mClk = mGpio = NULL;
    fLoop = NULL;
    fTimer = NULL;
    fTickCount = 0;
    fLastExt = true;
    fLastChg = false;
    fLastPct = 100u;
    if (!gPmuLock) gPmuLock = IOLockAlloc();

    dI2c1 = IOMemoryDescriptor::withPhysicalAddress(N31_I2C1_PHYS, 4096, kIODirectionInOut);
    dClk  = IOMemoryDescriptor::withPhysicalAddress(N31_CLKCON_PHYS, 4096, kIODirectionInOut);
    dGpio = IOMemoryDescriptor::withPhysicalAddress(N31_GPIO_PHYS, 4096, kIODirectionInOut);
    mI2c1 = dI2c1 ? dI2c1->map(kIOMapInhibitCache) : NULL;
    mClk  = dClk  ? dClk->map(kIOMapInhibitCache)  : NULL;
    mGpio = dGpio ? dGpio->map(kIOMapInhibitCache) : NULL;

    if (mI2c1 && mI2c1->getAddress()) gI2c1Regs   = (volatile uint8_t *)mI2c1->getAddress();
    if (mClk  && mClk->getAddress())  gClkconRegs = (volatile uint8_t *)mClk->getAddress();
    if (mGpio && mGpio->getAddress()) gGpioRegs   = (volatile uint8_t *)mGpio->getAddress();

    setName("AppleN31PMUPowerSource");

    IOLockLock(gPmuLock);
    i2c1_init();
    /* Capture initial idle button levels from PMU regs 7/8 and backlight reg 0x26 */
    int r7 = pmu_read_reg(7);
    int r8 = pmu_read_reg(8);
    int r26 = pmu_read_reg(0x26);
    if (r7 >= 0 && r8 >= 0) {
        gR7Idle = (uint8_t)r7;
        gR8Idle = (uint8_t)r8;
        gIdleKnown = true;
    }
    if (r26 >= 0)
        gR26Init = r26;
    IOLog("N31PMU: reg26=0x%02x r7=0x%02x r8=0x%02x\n",
          (unsigned)(r26 >= 0 ? r26 : 0),
          (unsigned)(r7 >= 0 ? r7 : 0),
          (unsigned)(r8 >= 0 ? r8 : 0));
    syncRTC();
    refreshBattery(true);
    accel_init_locked();
    gPmuReady = true;
    IOLockUnlock(gPmuLock);

    fLoop = IOWorkLoop::workLoop();
    fTimer = IOTimerEventSource::timerEventSource(this, pmuTick);
    if (fLoop && fTimer && fLoop->addEventSource(fTimer) == kIOReturnSuccess) {
        fTimer->setTimeoutMS(25);
    }

    registerService();
    return true;
}

void N31PowerSource::free(void)
{
    if (fTimer) fTimer->cancelTimeout();
    if (fLoop && fTimer) fLoop->removeEventSource(fTimer);
    if (fTimer) fTimer->release();
    if (fLoop) fLoop->release();
    if (mI2c1) mI2c1->release();
    if (dI2c1) dI2c1->release();
    if (mClk)  mClk->release();
    if (dClk)  dClk->release();
    if (mGpio) mGpio->release();
    if (dGpio) dGpio->release();
    IOPMPowerSource::free();
}

/* Native PMU backlight brightness provider for iOS Settings -> Brightness slider */
class AppleARMBacklight : public IOService {
    OSDeclareDefaultStructors(AppleARMBacklight)
    uint16_t fLevel;
    void publishParams(void);
public:
    virtual bool start(IOService *provider);
    virtual IOReturn setProperties(OSObject *properties);
};

OSDefineMetaClassAndStructors(AppleARMBacklight, IOService)

void AppleARMBacklight::publishParams(void)
{
    OSDictionary *params = OSDictionary::withCapacity(2);
    OSDictionary *br = OSDictionary::withCapacity(3);
    OSNumber *nMin = OSNumber::withNumber(0ULL, 32);
    OSNumber *nMax = OSNumber::withNumber(0x7ffULL, 32);
    OSNumber *nVal = OSNumber::withNumber((unsigned long long)fLevel, 32);
    if (params && br && nMin && nMax && nVal) {
        br->setObject("min", nMin);
        br->setObject("max", nMax);
        br->setObject("value", nVal);
        params->setObject("brightness", br);
        setProperty("IODisplayParameters", params);
        setProperty("brightness", (unsigned long long)fLevel, 32);
    }
    if (nVal) nVal->release();
    if (nMax) nMax->release();
    if (nMin) nMin->release();
    if (br) br->release();
    if (params) params->release();
}

bool AppleARMBacklight::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    fLevel = 0x500u;
    setName("AppleARMBacklight");
    /* Required by iOS 4.2.1 IOKit.framework IOHIDEventSystem DisplayBrightness matcher */
    setProperty("backlight-control", kOSBooleanTrue);
    publishParams();
    registerService();
    IOLog("AppleARMBacklight: published PMU backlight brightness (0..0x7ff, init=0x%x)\n", (unsigned)fLevel);
    return true;
}

#include <arm/ios7_compat.h>

IOReturn AppleARMBacklight::setProperties(OSObject *properties)
{
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) return kIOReturnBadArgument;
    OSNumber *n = OSDynamicCast(OSNumber, dict->getObject("brightness"));
    if (!n) n = OSDynamicCast(OSNumber, dict->getObject("backlight-level"));
    if (!n) {
        OSDictionary *p = OSDynamicCast(OSDictionary, dict->getObject("IODisplayParameters"));
        if (p) {
            OSDictionary *b = OSDynamicCast(OSDictionary, p->getObject("brightness"));
            if (b) n = OSDynamicCast(OSNumber, b->getObject("value"));
            if (!n) n = OSDynamicCast(OSNumber, p->getObject("brightness"));
        }
    }
    if (n) {
        uint32_t v = n->unsigned32BitValue();
        uint16_t lvl;
        if (v == 0u) {
            lvl = 0u;
        } else if (ios7_compat_ios_ver() == 1 && v <= 0xffu) {
            /* iOS 1.1.5 SpringBoard uses 0..255 brightness (default 0x66 = 40%);
             * boost floor so Auto-Brightness without an ALS never dims to unreadable. */
            lvl = (uint16_t)(0x280u + ((v * 0x57fu) / 0xffu));
        } else if (ios7_compat_ios_ver() == 1 && v <= 0x3ffu) {
            /* iOS 1.1.5 wake pulse (0x3ff): match current bright level smoothly */
            lvl = gLastNonZeroBacklight ? gLastNonZeroBacklight : 0x500u;
        } else {
            /* Support both 0..0x7ff (11-bit PWM) and 0..0x10000 (Q16 fixed-point) ranges */
            lvl = (v > 0x7ffu) ? (uint16_t)((v * 0x7ffu) / 0x10000u) : (uint16_t)v;
        }
        if (v > 0u && lvl < 0x180u) lvl = 0x180u; /* Minimum visible backlight duty */
        if (lvl > 0x7ffu) lvl = 0x7ffu;
        fLevel = lvl;
        n31_pmu_set_brightness(lvl);
        /* Do not re-enable LCD backlight boost while display_power is OFF (e.g. iOS 4.3.5
         * pre-staging wake brightness right after blanking the framebuffer). */
        if (lvl == 0u || n31_display_is_on())
            n31_pmu_set_backlight(lvl > 0 ? 1 : 0);
        publishParams();
        IOLog("AppleARMBacklight: set brightness raw=0x%x -> bl=0x%x\n", v, (unsigned)lvl);
        return kIOReturnSuccess;
    }
    return kIOReturnSuccess;
}

void n31_register_pmu(IOService *platform)
{
    N31PowerSource *pmu = new N31PowerSource;
    if (pmu) {
        if (pmu->init() && pmu->attach(platform)) {
            if (!pmu->start(platform))
                pmu->detach(platform);
        }
        pmu->release();
    }
    AppleARMBacklight *bl = new AppleARMBacklight;
    if (bl) {
        if (bl->init() && bl->attach(platform)) {
            if (!bl->start(platform))
                bl->detach(platform);
        }
        bl->release();
    }
}
#endif /* BOARD_CONFIG_S5L8740_N31 */
