/*
 * chagallte battery for the nano kernel: MAX17050 fuel gauge + MAX77888 charger over GPIO I2C, the tab's
 * UEFI/Windows cores built unchanged (port of xnushim5420/battery.c). BatteryCorePoll() runs the charger
 * policy (cable-based input/charge current, soft regulation, temperature hold, recharge), so the tab
 * charges while iOS runs. Polled every 5 s from lightning_bolt (exy_battery_tick); state mirrored in exy_batt for cpu1mon
 * (mon.py sym exy_batt 64) and pushed to the IOPMPowerSource in ExynosBattery.cpp.
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <machine/machine_routines.h>
#include "exy_batt/GpioI2c.c"
#include "exy_batt/BatteryCore.c"

UINTN exy_batt_gpio_va;

BOOLEAN EnvI2cRead(UINT32 Bus, UINT8 Addr, UINT8 Reg, UINT8 *Buf, UINTN Count)
{
	EXYNOS_I2C_MSG m[2] = { { Addr, 0, 1, &Reg }, { Addr, I2C_M_RD, (UINT16)Count, Buf } };
	return GpioI2cXfer(Bus, m, 2) == 2;
}

BOOLEAN EnvI2cWrite(UINT32 Bus, UINT8 Addr, UINT8 *Buf, UINTN Count)
{
	EXYNOS_I2C_MSG m = { Addr, 0, (UINT16)Count, Buf };
	return GpioI2cXfer(Bus, &m, 1) == 1;
}

/* cpu1mon mirror: 'BATT', polls, ok, soc 0.01%, mV, mA, avg mA, 0.1C, rem mAh, full mAh,
 * ext, chg dtls, vbus dtls, input mA, charge mA, temp hold, cable */
struct exy_batt_mirror {
	uint32_t magic, polls, ok, soc, mv; int32_t ma, avg_ma, deci_c;
	uint32_t rem_mah, full_mah, ext, chg_dtls, vbus_dtls, in_ma, chg_ma, hold; char cable[8];
};
volatile struct exy_batt_mirror exy_batt __attribute__((aligned(64)));

/* implemented in ExynosBattery.cpp */
extern void exy_batt_ps_update(uint32_t soc, uint32_t mv, int avg_ma, int ext, int chg, int full,
                               int trem, uint32_t in_ma);

static int batt_on;
static uint32_t last_soc = ~0u, last_ext = ~0u, last_chg = ~0u;

static void batt_publish(void)
{
	EXYNOS_BATTERY_STATUS s;
	if (!BatteryCoreGetStatus(&s)) { exy_batt.ok = 0; return; }
	uint32_t soc = (s.SocCentiPercent + 50u) / 100u;
	if (soc > 100u) soc = 100u;
	int ext = s.ExternalPower ? 1 : 0;
	int chg = ext && !s.TemperatureHold && s.ChargerDetails <= 3u;
	int full = ext && (s.ChargerDetails == 4u || soc >= 100u);
	exy_batt.ok = 1; exy_batt.soc = s.SocCentiPercent; exy_batt.mv = s.MilliVolts; exy_batt.ma = s.MilliAmps;
	exy_batt.avg_ma = s.AvgMilliAmps; exy_batt.deci_c = s.DeciCelsius; exy_batt.rem_mah = s.RemainingMah;
	exy_batt.full_mah = s.FullMah; exy_batt.ext = (uint32_t)ext; exy_batt.chg_dtls = s.ChargerDetails;
	exy_batt.vbus_dtls = s.VbusDetails; exy_batt.in_ma = s.InputLimitMa; exy_batt.chg_ma = s.ChargeCurrentMa;
	exy_batt.hold = s.TemperatureHold;
	for (int i = 0; i < 7; i++) { exy_batt.cable[i] = s.Cable ? s.Cable[i] : 0; if (!exy_batt.cable[i]) break; }
	if (soc != last_soc || (uint32_t)ext != last_ext || (uint32_t)chg != last_chg) {
		kprintf("BATT: %u%% %umV %s%dmA ext %u chg %u (dtls %u) cable %s in %umA chg %umA %d.%dC\n",
		        soc, s.MilliVolts, s.AvgMilliAmps < 0 ? "-" : "", (int)ABS(s.AvgMilliAmps), ext, chg,
		        s.ChargerDetails, s.Cable ? s.Cable : "?", s.InputLimitMa, s.ChargeCurrentMa,
		        s.DeciCelsius / 10, (int)ABS(s.DeciCelsius % 10));
		last_soc = soc; last_ext = (uint32_t)ext; last_chg = (uint32_t)chg;
	}
	int trem = 0;
	if (chg && s.AvgMilliAmps > 50 && s.FullMah > s.RemainingMah)
		trem = (int)((s.FullMah - s.RemainingMah) * 60u / (uint32_t)s.AvgMilliAmps);
	else if (!ext)
		trem = (int)s.TimeToEmptyMin;
	exy_batt_ps_update(soc, s.MilliVolts, s.AvgMilliAmps, ext, chg, full, trem, s.InputLimitMa);
}

/* called once a second from lightning_bolt (bsd_init.c); polls every 5 s as BatteryCorePoll() expects */
void exy_battery_tick(void)
{
	static uint32_t n;
	if (!batt_on || (++n % 5u))
		return;
	exy_batt.polls++;
	BatteryCorePoll();
	batt_publish();
}

void exy_battery_start(void)
{
	if (batt_on)
		return;
	exy_batt.magic = 0x54544142u;   /* 'BATT' */
	exy_batt_gpio_va = ml_io_map(0x14010000u, 0x1000);
	if (!exy_batt_gpio_va)
		return;
	if (!BatteryCoreInit())
		kprintf("BATT: gauge not answering\n");
	batt_publish();
	batt_on = 1;
}
#endif
