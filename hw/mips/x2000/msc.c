/*
 * Ingenic X2000 MSC controllers. The stock soc_msc.ko drives them as
 * standard SDHCI hosts ("ingenic,sdhci"), so each is QEMU's generic SDHCI
 * (spec 3.00, ADMA2) with an optional SD card from `-drive if=sd,index=N`.
 *
 * On the Q2 (module parameters in /module_driver/soc_msc.sh): MSC1 at
 * 0x13460000 is the Wi-Fi SDIO slot (mmc3), MSC2 at 0x13490000 the microSD
 * slot (mmc4, broken-cd so the driver polls, card power on PA12).
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "hw/sysbus.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "x2000.h"

void x2000_msc_create(hwaddr base, qemu_irq irq, int sd_index)
{
    DeviceState *dev = qdev_new(TYPE_SYSBUS_SDHCI);

    qdev_prop_set_uint8(dev, "sd-spec-version", 3);
    /* soc_msc.ko reads the write-protect bit inverted (1 = protected). */
    qdev_prop_set_bit(dev, "wp-inverted", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, irq);

    DriveInfo *di = sd_index >= 0 ? drive_get(IF_SD, 0, sd_index) : NULL;
    if (di) {
        DeviceState *card = qdev_new(TYPE_SD_CARD);

        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                               &error_fatal);
    }
}
