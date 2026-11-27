/*
 * X-Powers AXP2101 PMIC at I2C address 0x34 (bit-banged on PC23/PC24).
 *
 * A byte register file with an auto-incrementing pointer, preset to a
 * battery whose VBUS input follows the board's external USB cable. Defaults
 * otherwise follow the AXP2101
 * datasheet register map: 0x00/0x01 status, 0x03 chip ID, 0x34/0x35 battery
 * voltage (14-bit mV), 0xA4 state of charge. The first access to each
 * register is logged under `-d unimp` so the driver's use can be traced.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"
#include "system/runstate.h"
#include "x2000.h"

OBJECT_DECLARE_SIMPLE_TYPE(X2000Axp2101, X2000_AXP2101)

struct X2000Axp2101 {
    I2CSlave parent_obj;
    uint8_t reg[256];
    uint8_t ptr;
    bool have_ptr;
    uint8_t seen[256 / 8];
};

static void axp_trace(X2000Axp2101 *s, const char *op, uint8_t r, uint8_t v)
{
    if (!(s->seen[r / 8] & (1 << (r % 8)))) {
        s->seen[r / 8] |= 1 << (r % 8);
        qemu_log_mask(LOG_UNIMP, "axp2101: first %s reg 0x%02x = 0x%02x\n",
                      op, r, v);
    }
}

static void axp_set_vbat(X2000Axp2101 *s, unsigned mv)
{
    s->reg[0x34] = (mv >> 8) & 0x3f;
    s->reg[0x35] = mv & 0xff;
}

static void axp_update_charge_status(X2000Axp2101 *s)
{
    /* Digital fixture state, not a model of cell chemistry or input current.
     * REG18[1] inhibits cell charging while the USB/VSYS path remains online.
     * Clear stale charge phase/direction when either input changes, preserving
     * independent status bits. The enabled fixture uses constant-current phase.
     */
    uint8_t state = !(s->reg[0x00] & 0x20) ? 0x40 :
                    (s->reg[0x18] & 0x02) ? 0x22 : 0x00;

    s->reg[0x01] = (s->reg[0x01] & ~0x67) | state;
}

void x2000_axp2101_set_battery(I2CSlave *dev, unsigned mv, unsigned pct)
{
    X2000Axp2101 *s = X2000_AXP2101(dev);

    axp_set_vbat(s, mv);
    s->reg[0xa4] = MIN(pct, 100);
}

void x2000_axp2101_set_usb(I2CSlave *dev, bool present)
{
    X2000Axp2101 *s = X2000_AXP2101(dev);

    /* Status bits agree with stock axp210x_usb_ac_get_property and
     * axp210x_get_property. Charging is a test stimulus, not an analog model. */
    s->reg[0x00] = (s->reg[0x00] & ~0x20) | (present ? 0x20 : 0);
    axp_update_charge_status(s);
    s->reg[0x49] |= present ? 0x80 : 0x40;
}

bool x2000_axp2101_usb_present(I2CSlave *dev)
{
    return !!(X2000_AXP2101(dev)->reg[0x00] & 0x20);
}

static void axp_reset(DeviceState *dev)
{
    X2000Axp2101 *s = X2000_AXP2101(dev);
    bool usb = x2000_usb_cable_present();

    memset(s->reg, 0, sizeof(s->reg));
    /* A SoC/model reset does not unplug the external cable. Sample the same
     * board wire as DWC2, without inventing a new plug IRQ at reset. */
    s->reg[0x00] = 0x18 | (usb ? 0x20 : 0); /* battery present, BATFET on */
    s->reg[0x18] = 0x02;       /* fixture starts with automatic cell charging */
    axp_update_charge_status(s);
    s->reg[0x03] = 0x4a;        /* chip ID */
    axp_set_vbat(s, 3900);
    x2000_touchscreen_set_supply(false);
    s->reg[0xa4] = 80;          /* state of charge, % */
    s->ptr = 0;
    s->have_ptr = false;
}

static int axp_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Axp2101 *s = X2000_AXP2101(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static uint8_t axp_recv(I2CSlave *i2c)
{
    X2000Axp2101 *s = X2000_AXP2101(i2c);
    uint8_t v = s->reg[s->ptr];

    axp_trace(s, "read", s->ptr, v);
    s->ptr++;
    return v;
}

static int axp_send(I2CSlave *i2c, uint8_t data)
{
    X2000Axp2101 *s = X2000_AXP2101(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    axp_trace(s, "write", s->ptr, data);
    switch (s->ptr) {
    case 0x18:                 /* MODULE_EN, cell charger enable is bit 1 */
        s->reg[s->ptr] = data;
        axp_update_charge_status(s);
        break;
    case 0x10:                  /* COMM_CFG, stock axp20x_power_off */
        s->reg[s->ptr] = data;
        if (data & 1) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "x2000-axp2101: PMIC power-off request COMM_CFG=0x%02x\n",
                          data);
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        }
        break;
    case 0x90:                 /* LDO0 enable, ALDO3 supplies touchscreen */
        s->reg[s->ptr] = data;
        x2000_touchscreen_set_supply(data & (1 << 2));
        break;
    case 0x48 ... 0x4a:         /* IRQ status: write 1 to clear */
        s->reg[s->ptr] &= ~data;
        break;
    case 0x00 ... 0x03:
    case 0x34 ... 0x3f:
    case 0xa4:
        break;                  /* read-only status and ADC */
    default:
        s->reg[s->ptr] = data;
    }
    s->ptr++;
    return 0;
}

static void axp_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    device_class_set_legacy_reset(dc, axp_reset);
    isc->event = axp_event;
    isc->recv = axp_recv;
    isc->send = axp_send;
}

static void axp_init(Object *obj)
{
    axp_reset(DEVICE(obj));
}

static const TypeInfo axp_info = {
    .name = TYPE_X2000_AXP2101,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(X2000Axp2101),
    .instance_init = axp_init,
    .class_init = axp_class_init,
};

static void axp_register(void)
{
    type_register_static(&axp_info);
}

type_init(axp_register)
