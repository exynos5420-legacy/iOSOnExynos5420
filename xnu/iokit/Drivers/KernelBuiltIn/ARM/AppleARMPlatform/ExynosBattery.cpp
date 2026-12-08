/*
 * chagallte IOPMPowerSource fed by pexpert/arm/pe_exynos5420_batt.c (MAX17050 gauge + MAX77888 charger).
 */
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>

extern "C" void exy_battery_start(void);

class ExynosPowerSource : public IOPMPowerSource {
    OSDeclareDefaultStructors(ExynosPowerSource);
public:
    void apply(uint32_t soc, uint32_t mv, int avg_ma, int ext, int chg, int full, int trem, uint32_t in_ma,
               const OSSymbol *fullSym)
    {
        setBatteryInstalled(true);
        setMaxCapacity(100);
        setCurrentCapacity(soc);
        setVoltage(mv);
        setAmperage(avg_ma);
        setExternalConnected(ext != 0);
        setExternalChargeCapable(ext != 0);
        setIsCharging(chg != 0);
        setAtWarnLevel(!ext && soc <= 15u);
        setAtCriticalLevel(!ext && soc <= 3u);
        setTimeRemaining(trem);
        setAdapterInfo(ext ? (int)(in_ma * 5u / 1000u) : 0);   /* watts at 5 V */
        if (fullSym) setPSProperty(fullSym, full ? kOSBooleanTrue : kOSBooleanFalse);
        updateStatus();
    }
};
OSDefineMetaClassAndStructors(ExynosPowerSource, IOPMPowerSource);

static ExynosPowerSource *gExyPS;
static const OSSymbol *gFullyCharged;

extern "C" void exy_batt_ps_update(uint32_t soc, uint32_t mv, int avg_ma, int ext, int chg, int full,
                                   int trem, uint32_t in_ma)
{
    if (gExyPS) gExyPS->apply(soc, mv, avg_ma, ext, chg, full, trem, in_ma, gFullyCharged);
}

extern "C" void exynos5420_register_battery(IOService *provider)
{
    if (!provider || gExyPS) return;
    gFullyCharged = OSSymbol::withCString("FullyCharged");
    ExynosPowerSource *ps = new ExynosPowerSource;
    if (ps && !ps->init()) { ps->release(); ps = 0; }
    if (ps && ps->attach(provider)) {
        gExyPS = ps;
    } else if (ps) {
        ps->release();
    }
    exy_battery_start();      /* first poll publishes into gExyPS */
    if (gExyPS) {
        gExyPS->setName("ExynosBattery");
        gExyPS->registerService();
    }
    IOLog("ExynosBattery: IOPMPowerSource %s\n", gExyPS ? "registered" : "MISSING");
}
#endif
