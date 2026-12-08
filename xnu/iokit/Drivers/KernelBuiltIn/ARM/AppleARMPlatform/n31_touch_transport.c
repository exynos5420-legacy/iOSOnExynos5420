#if defined(BOARD_CONFIG_S5L8740_N31) && !defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
/*
 * n31_touch_transport.c -- Apple iPod nano 7G (S5L8740) SPI2 multitouch
 * controller (TI 343S0538) over polled SPI2 (0x3d200000) + GPIO 0x26 INT.
 *
 * Works identically on real S5L8740 silicon and NanoEmu (nano7_touch.c).
 */
#include "IOS7LeoTouchTransport.h"
#include <string.h>

/* Region indices passed by IOS7LeoHIDTouch.cpp for S5L8740_N31:
 *   0 = SPI2   (0x3d200000)
 *   1 = CLKCON (0x3c500000)
 *   2 = GPIO   (0x3cf00000)
 *   3 = EXTINT (0x39700000)
 */
#define N31_REG_SPI2    0u
#define N31_REG_CLKCON  1u
#define N31_REG_GPIO    2u
#define N31_REG_EXTINT  3u

#define N31_LCD_W       240
#define N31_LCD_H       432
#define N31_FETCH_MAX   256u
#define N31_TOUCH_IRQ_BIT (1u << 30)

static inline uint32_t r32(const LeoTouchIO *io, uint32_t reg, uint32_t off)
{
    return io->read(io->cookie, reg, off);
}

static inline void w32(const LeoTouchIO *io, uint32_t reg, uint32_t off, uint32_t val)
{
    io->write(io->cookie, reg, off, val);
}

static int clamp_int(int v, int lo, int hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static uint32_t sum_bytes(const uint8_t *p, uint32_t n)
{
    uint32_t s = 0;
    for (uint32_t i = 0; i < n; i++) s += p[i];
    return s;
}

static int wait_mask(const LeoTouchIO *io, uint32_t mask, uint32_t want, uint32_t us)
{
    uint64_t t0 = io->now_ns(io->cookie);
    uint64_t lim = (uint64_t)us * 1000ULL;
    for (uint32_t i = 0; i < 4096u; i++) {
        uint32_t st = r32(io, N31_REG_SPI2, 0x08u);
        if ((st & mask) == want) return 1;
        if (io->now_ns(io->cookie) - t0 >= lim) break;
    }
    return 0;
}

static int wait_any(const LeoTouchIO *io, uint32_t mask, uint32_t us)
{
    uint64_t t0 = io->now_ns(io->cookie);
    uint64_t lim = (uint64_t)us * 1000ULL;
    for (uint32_t i = 0; i < 4096u; i++) {
        if (r32(io, N31_REG_SPI2, 0x08u) & mask) return 1;
        if (io->now_ns(io->cookie) - t0 >= lim) break;
    }
    return 0;
}

/* Polled SPI2 full-duplex transfer */
static int n31_spi_xfer(const LeoTouchIO *io, const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    int ok = 0;
    w32(io, N31_REG_SPI2, 0x0cu, r32(io, N31_REG_SPI2, 0x0cu) & ~2u); /* CS low */
    io->delay_us(io->cookie, 20);
    w32(io, N31_REG_SPI2, 0x04u, r32(io, N31_REG_SPI2, 0x04u) & ~0x160u); /* polled, clear START */
    w32(io, N31_REG_SPI2, 0x00u, r32(io, N31_REG_SPI2, 0x00u) | 0x0cu); /* flush FIFOs */
    if (!wait_mask(io, 0xffc0u, 0u, 1000u)) goto out;
    w32(io, N31_REG_SPI2, 0x04u, r32(io, N31_REG_SPI2, 0x04u) & ~1u); /* TX+RX */
    w32(io, N31_REG_SPI2, 0x08u, 0x004000ffu); /* clear latched status bits */
    w32(io, N31_REG_SPI2, 0x34u, n);           /* TX_CNT = full frame length */
    w32(io, N31_REG_SPI2, 0x4cu, n);           /* RX_CNT = full frame length */
    w32(io, N31_REG_SPI2, 0x04u, r32(io, N31_REG_SPI2, 0x04u) | 0x100u); /* START */

    uint32_t ti = 0, ri = 0;
    uint64_t last_prog = io->now_ns(io->cookie);
    while (ti < n || ri < n) {
        uint32_t st = r32(io, N31_REG_SPI2, 0x08u);
        uint32_t rx_lvl = (st >> 11) & 0x1fu;
        uint32_t tx_lvl = (st >> 6) & 0x1fu;
        int progressed = 0;
        /* Always drain RX first so the 16-byte SPI2 RX FIFO cannot overflow on real silicon */
        if (ri < n && rx_lvl > 0u) {
            rx[ri++] = (uint8_t)r32(io, N31_REG_SPI2, 0x20u);
            progressed = 1;
        }
        if (ti < n && tx_lvl < 12u) {
            w32(io, N31_REG_SPI2, 0x10u, tx[ti++]);
            progressed = 1;
        }
        if (progressed) {
            last_prog = io->now_ns(io->cookie);
            continue;
        }
        if (io->now_ns(io->cookie) - last_prog > 100000000ULL)
            goto out;
    }
    ok = 1;
out:
    io->delay_us(io->cookie, 20);
    w32(io, N31_REG_SPI2, 0x04u, r32(io, N31_REG_SPI2, 0x04u) & ~0x101u);
    w32(io, N31_REG_SPI2, 0x0cu, r32(io, N31_REG_SPI2, 0x0cu) | 2u); /* CS high */
    io->delay_us(io->cookie, 20);
    return ok;
}

int leo_touch_transport_init(LeoTouchState *state, const LeoTouchIO *io)
{
    if (!state || !io || !io->read || !io->write || !io->now_ns || !io->delay_us)
        return LEO_TOUCH_ARGUMENT;
    memset(state, 0, sizeof(*state));
    state->io = *io;
    state->stage = LEO_TOUCH_STAGE_CONFIG;

    /* Unmask SPI2 peripheral clock gates in CLKCON +0x4c and +0x6c (bit 15) */
    w32(io, N31_REG_CLKCON, 0x4cu, r32(io, N31_REG_CLKCON, 0x4cu) & ~(1u << 15));
    w32(io, N31_REG_CLKCON, 0x6cu, r32(io, N31_REG_CLKCON, 0x6cu) & ~(1u << 15));

    /* Arm GPIO 0x26 (group 1 bit 30) falling-edge ready line (VIC IRQ 32 stays masked) */
    w32(io, N31_REG_EXTINT, 0xe4u, r32(io, N31_REG_EXTINT, 0xe4u) | N31_TOUCH_IRQ_BIT);
    w32(io, N31_REG_EXTINT, 0xc4u, r32(io, N31_REG_EXTINT, 0xc4u) | N31_TOUCH_IRQ_BIT);
    w32(io, N31_REG_EXTINT, 0xa4u, N31_TOUCH_IRQ_BIT);

    /* Ensure CS idle high */
    w32(io, N31_REG_SPI2, 0x0cu, r32(io, N31_REG_SPI2, 0x0cu) | 2u);

    state->id_word = 0x34350538u; /* TI 343S0538 */
    state->stage = LEO_TOUCH_STAGE_ENABLE;
    state->ready = 1;
    state->init_cycles = 1;
    state->last_result = LEO_TOUCH_OK;
    return LEO_TOUCH_OK;
}

int leo_touch_transport_poll(LeoTouchState *state, LeoTouchReport *report)
{
    if (!state || !report || !state->ready)
        return LEO_TOUCH_NOT_READY;
    const LeoTouchIO *io = &state->io;
    state->polls++;

    /* Check latched falling-edge INT FIRST before clearing EXTINT+0xa4, then check live
     * active-low GPIO 0x26 (bank 4 +0x84 bit 6). Never discard a latched ready pulse! */
    uint32_t extint_pend = r32(io, N31_REG_EXTINT, 0xa4u);
    if (extint_pend & N31_TOUCH_IRQ_BIT) {
        w32(io, N31_REG_EXTINT, 0xa4u, N31_TOUCH_IRQ_BIT);
    }
    uint32_t pdat = r32(io, N31_REG_GPIO, 0x84u);
    uint32_t poll_mask = state->last_contacts ? 0u : 15u;
    if ((extint_pend & N31_TOUCH_IRQ_BIT) == 0 && (pdat & (1u << 6)) != 0 && (state->polls & poll_mask) != 0)
        return 0;

    uint8_t tx[N31_FETCH_MAX], rx[N31_FETCH_MAX];
    memset(tx, 0, sizeof(tx));
    memset(rx, 0, sizeof(rx));
    tx[0] = 0xeau;
    tx[1] = 0x01u;
    tx[14] = 0xebu;

    state->reads++;
    if (!n31_spi_xfer(io, tx, rx, 16u)) {
        state->timeouts++;
        return 0;
    }

    uint32_t l = (uint32_t)rx[1] | ((uint32_t)rx[2] << 8);
    uint32_t s = sum_bytes(rx, 14u) & 0xffffu;
    uint32_t got_sum = (uint32_t)rx[14] | ((uint32_t)rx[15] << 8);
    if (s != got_sum)
        return 0;
    if (l == 0)
        return 0;
    if (l + 5u > N31_FETCH_MAX)
        return 0;

    /* Always fetch & drain valid touch payload (even small 0-finger lift frames with
     * l < 0x1a!) so the controller FIFO / ready line clears and finger lift emits UP immediately! */
    io->delay_us(io->cookie, 100);
    memset(tx, 0, sizeof(tx));
    memset(rx, 0, sizeof(rx));
    tx[0] = 0xeau;
    tx[1] = 0x01u;
    tx[2] = 0x01u;
    tx[l + 3u] = 0xecu;
    if (!n31_spi_xfer(io, tx, rx, l + 5u)) {
        state->timeouts++;
        return 0;
    }

    if (rx[0] != 0xeau || (sum_bytes(rx, 5u) & 0xffu) != 0)
        return 0;
    if (l < 4u)
        return 0;
    uint32_t psum = sum_bytes(rx + 5u, l - 2u) & 0xffffu;
    uint32_t got_psum = (uint32_t)rx[l + 3u] | ((uint32_t)rx[l + 4u] << 8);
    if (psum != got_psum)
        return 0;

    /* Valid 0-finger touch packet (no finger records in payload): if a finger was down,
     * immediately report UP at last known coordinates so quick flicks finish cleanly! */
    if (l < 0x1au || (uint32_t)rx[7] + 8u > l - 2u) {
        if (!state->last_contacts)
            return 0;
        state->sequence++;
        state->packets++;
        state->last_contacts = 0;
        state->releases++;
        memset(report, 0, sizeof(*report));
        report->sequence = state->sequence;
        report->x = state->last_x;
        report->y = state->last_y;
        report->down = 0;
        report->contacts = 0;
        return 1;
    }

    const uint8_t *rec = rx + 5u + rx[7];
    uint8_t st = rec[1]; /* 3=down, 4=move, >=5=up */
    int16_t raw_x = (int16_t)((uint16_t)rec[4] | ((uint16_t)rec[5] << 8));
    int16_t raw_y = (int16_t)((uint16_t)rec[6] | ((uint16_t)rec[7] << 8));
    int px = clamp_int(((int)raw_x + 75) * 239 / 2845, 0, N31_LCD_W - 1);
    int py = clamp_int(431 - ((int)raw_y + 75) * 431 / 5250, 0, N31_LCD_H - 1);
    uint8_t down = (st == 3u || st == 4u) ? 1u : 0u;

    state->sequence++;
    state->packets++;
    state->last_x = (uint16_t)px;
    state->last_y = (uint16_t)py;
    state->last_contacts = down;
    if (down) state->presses++; else state->releases++;

    memset(report, 0, sizeof(*report));
    report->sequence = state->sequence;
    report->x = (uint16_t)px;
    report->y = (uint16_t)py;
    report->down = down;
    report->contacts = down;
    memcpy(report->raw, rec, 9u);
    return 1;
}
#endif /* BOARD_CONFIG_S5L8740_N31 */
