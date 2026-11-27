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

static SDHCIState *hosts[3];
static int sd_power_component;
static bool sd_rail;

static void msc_wire_activity(SDHCIState *s)
{
    if (!sd_rail || !sdbus_get_inserted(&s->sdbus)) {
        x2000_power_set(sd_power_component, "off", 0);
    } else if (!s->wire_hz || !(s->clkcon & BIT(2)) || !s->wire_phase) {
        x2000_power_set(sd_power_component, "idle",
                        x2000_power_param("sd_idle_ma"));
    } else {
        bool command = s->wire_phase == 1;
        double ma = x2000_power_param(command ? "sd_command_ma" :
                                               "sd_transfer_ma");

        x2000_power_set(sd_power_component, command ? "command" : "transfer",
                        ma < 0 ? x2000_power_param("sd_ma") : ma);
    }
}

void x2000_sd_card_power(bool on)
{
    if (sd_rail != on && hosts[2]) {
        sd_rail = on;
        msc_wire_activity(hosts[2]);
    }
}

static struct {
    unsigned kind; /* command timeout, data CRC, data timeout */
    bool once;
    uint64_t hits;
} sd_fault;

static uint16_t msc_inject_error(SDHCIState *s, bool data)
{
    unsigned cmd = s->cmdreg >> 8;
    unsigned kind = sd_fault.kind;

    if (s != hosts[2] || !kind ||
        (cmd != 17 && cmd != 18 && cmd != 24 && cmd != 25) ||
        data != (kind != 1)) {
        return 0;
    }
    sd_fault.hits++;
    if (sd_fault.once) {
        sd_fault.kind = 0;
    }
    /* SDHCI error bits: command timeout 0, data timeout 4, data CRC 5. */
    return kind == 1 ? BIT(0) : kind == 2 ? BIT(5) : BIT(4);
}

const char *x2000_sd_control(int argc, char **argv)
{
    static char reply[256];
    SDHCIState *s = hosts[2];
    unsigned kind;

    if (!s) {
        return "error: microSD controller unavailable";
    }
    if (!argc) {
        snprintf(reply, sizeof(reply), "ok {\"fault\":%u,\"hits\":%" PRIu64 "}",
                 sd_fault.kind, sd_fault.hits);
        return reply;
    }
    if (argc == 1 && !strcmp(argv[0], "clock")) {
        snprintf(reply, sizeof(reply),
                 "ok {\"input_hz\":%" PRIu64 ",\"wire_hz\":%" PRIu64
                 ",\"clkcon\":%u,\"hostctl1\":%u,\"hostctl2\":%u"
                 ",\"modeled_width\":%u,\"wire_phase\":%u}",
                 s->input_hz, s->wire_hz, s->clkcon, s->hostctl1, s->hostctl2,
                 (s->hostctl1 & BIT(1)) ? 4 : 1, s->wire_phase);
        return reply;
    }
    if (argc == 1 && !strcmp(argv[0], "clear")) {
        sd_fault.kind = 0;
        return "ok";
    }
    if (argc != 3 || strcmp(argv[0], "fault") ||
        (strcmp(argv[2], "once") && strcmp(argv[2], "on"))) {
        return "error: usage: sd clock|fault command-timeout|data-crc|data-timeout "
               "once|on; sd clear";
    }
    kind = !strcmp(argv[1], "command-timeout") ? 1 :
           !strcmp(argv[1], "data-crc") ? 2 :
           !strcmp(argv[1], "data-timeout") ? 3 : 0;
    if (!kind || (hosts[2]->prnsts & 3)) {
        return "error: unknown fault or microSD busy";
    }
    sd_fault.kind = kind;
    sd_fault.once = !strcmp(argv[2], "once");
    return "ok";
}

void x2000_msc_clock_update(void)
{
    for (unsigned n = 0; n < ARRAY_SIZE(hosts); n++) {
        if (hosts[n]) {
            sdhci_set_input_clock(hosts[n], x2000_cpm_storage_hz(n));
        }
    }
}

void x2000_msc_create(hwaddr base, qemu_irq irq, int sd_index)
{
    DeviceState *dev = qdev_new(TYPE_SYSBUS_SDHCI);

    qdev_prop_set_uint8(dev, "sd-spec-version", 3);
    /* soc_msc.ko reads the write-protect bit inverted (1 = protected). */
    qdev_prop_set_bit(dev, "wp-inverted", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    SDHCIState *host = (SDHCIState *)dev;
    unsigned index = (base - 0x13400000) / 0x30000 - 1;

    hosts[index] = host;
    host->clocked = true;
    host->inject_error = msc_inject_error;
    if (index == 2) {
        sd_power_component = x2000_power_component("sd", "off", 0);
        host->wire_activity = msc_wire_activity;
    }
    sdhci_set_input_clock(host, x2000_cpm_storage_hz(index));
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
