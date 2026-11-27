/*
 * Hynitron CST816T capacitive slider: the Q2's scroll wheel, I2C2.
 *
 * Protocol from the stock hyn_slider.ko (Hynitron driver V2.9, cst8xxT_*):
 *
 * Boot mode, address 0x6A. Writes are big-endian command/register strings:
 *   A0 01 AB      enter boot mode; then A0 03 reads 0xC1
 *   A0 03 00      compute the firmware checksum; A0 00 then reads 1 (ready)
 *                 and A0 08 the checksum, little-endian
 *   CA 30         reads two bytes b0, b0 + 0x55
 *   A0 06 EE      leave boot mode
 * The boot address answers only while in boot mode or within 30 ms of the
 * reset line PB20 going high (cst8xxT_rst holds it low 11 ms); otherwise it
 * NACKs. This is why only hyn_slider.ko, which drives PB20, gets the chip:
 * hyn_touch.ko also binds "hyn,66xx" devices but resets with PA14.
 * The driver compares the checksum with the header of the firmware it
 * carries (0x56DC) and rewrites the chip's flash if they differ. This model
 * reports that checksum, so no update is attempted; flash programming is
 * not modelled.
 *
 * Normal mode, address 0x15, one-byte register pointer:
 *   0x21          position: 0 released, else 1-200 (ABS_X; the driver also
 *                 sets ABS_PRESSURE 1)
 *   0xA7-0xAA     chip ID 0xB6, project 0x02, firmware 0x01, 0x00 (from the
 *                 embedded firmware's info block)
 * Each change of position pulses the interrupt line PB21 low for 200 us.
 *
 * Host control (ctl.c): x2000_wheel_touch sets a position or releases;
 * x2000_wheel_spin moves from one position to another over a time at a
 * 10 ms scan interval, on the virtual clock.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"
#include "qapi/error.h"
#include "x2000.h"

#define WHEEL_INT_PORT  1
#define WHEEL_INT_PIN   21
#define FW_CHECKSUM     0x56dc
#define SCAN_NS         (10 * SCALE_MS)
#define PULSE_NS        (200 * SCALE_US)
#define BOOT_WINDOW_NS  (30 * SCALE_MS)

typedef struct {
    X2000Gpio *gpio;
    QEMUTimer pulse, scan;
    uint8_t pos;
    bool in_boot;
    bool reset_level;
    int64_t window_end;     /* boot address answers until then */
    /* Spin in progress. */
    int spin_from, spin_to;
    int64_t spin_start, spin_ns;
} WheelState;

static WheelState wheel;

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cst816, X2000_CST816)

struct X2000Cst816 {
    I2CSlave parent_obj;
    bool boot;              /* instance at the boot-mode address */
    uint8_t cmd[4];
    int ncmd;
    uint32_t ptr;           /* register pointer for reads */
    int nread;
};

static X2000Cst816 *app_endpoint, *boot_endpoint;

static void wheel_clear(void)
{
    X2000Cst816 *endpoints[] = { app_endpoint, boot_endpoint };

    timer_del(&wheel.pulse);
    timer_del(&wheel.scan);
    wheel.pos = 0;
    wheel.in_boot = false;
    wheel.window_end = 0;
    wheel.spin_from = wheel.spin_to = 0;
    wheel.spin_start = wheel.spin_ns = 0;
    for (int i = 0; i < ARRAY_SIZE(endpoints); i++) {
        endpoints[i]->ncmd = endpoints[i]->nread = endpoints[i]->ptr = 0;
        memset(endpoints[i]->cmd, 0, sizeof(endpoints[i]->cmd));
    }
    x2000_gpio_drive(wheel.gpio, WHEEL_INT_PORT, WHEEL_INT_PIN, 1);
}

static void wheel_machine_reset(void *opaque)
{
    wheel_clear();
    /* GPIO model's undriven PB20 is pulled high. Require an explicit
     * reset pulse for the boot-address window, as at initial creation.
     */
    wheel.reset_level = true;
}

static void wheel_pulse_end(void *opaque)
{
    x2000_gpio_drive(wheel.gpio, WHEEL_INT_PORT, WHEEL_INT_PIN, 1);
}

static void wheel_set(uint8_t pos)
{
    if (!wheel.reset_level || wheel.in_boot || pos == wheel.pos) {
        return;
    }
    wheel.pos = pos;
    x2000_gpio_drive(wheel.gpio, WHEEL_INT_PORT, WHEEL_INT_PIN, 0);
    timer_mod(&wheel.pulse, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PULSE_NS);
}

static void wheel_scan(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t t = now - wheel.spin_start;

    if (t >= wheel.spin_ns) {
        wheel_set(wheel.spin_to);
        return;
    }
    wheel_set(wheel.spin_from +
              (wheel.spin_to - wheel.spin_from) * t / wheel.spin_ns);
    timer_mod(&wheel.scan, now + SCAN_NS);
}

void x2000_wheel_touch(int pos)
{
    timer_del(&wheel.scan);
    wheel_set(pos < 0 ? 0 : MIN(MAX(pos, 1), 200));
}

void x2000_wheel_spin(int from, int to, int ms)
{
    timer_del(&wheel.scan);
    if (!wheel.reset_level || wheel.in_boot) {
        return;
    }
    wheel.spin_from = MIN(MAX(from, 1), 200);
    wheel.spin_to = MIN(MAX(to, 1), 200);
    wheel.spin_ns = MAX(ms, 1) * SCALE_MS;
    wheel.spin_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    wheel_scan(NULL);
}

static uint8_t app_reg(uint32_t r)
{
    switch (r) {
    case 0x21:
        return wheel.pos;
    case 0xa7:
        return 0xb6;
    case 0xa8:
        return 0x02;
    case 0xa9:
        return 0x01;
    }
    return 0;
}

static uint8_t boot_reg(X2000Cst816 *s)
{
    int i = s->nread++;

    switch (s->ptr) {
    case 0xa003:
        return wheel.in_boot ? 0xc1 : 0;
    case 0xa000:
        return 1;                           /* checksum ready */
    case 0xa008:
        return i ? FW_CHECKSUM >> 8 : FW_CHECKSUM & 0xff;
    case 0xca30:
        return i ? 0x20 + 0x55 : 0x20;
    }
    return 0;
}

void x2000_wheel_reset(int level)
{
    if (!!level == wheel.reset_level) {
        return;
    }
    wheel.reset_level = !!level;
    if (!level) {
        wheel_clear();
    } else {
        wheel.window_end = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                           BOOT_WINDOW_NS;
    }
}

static bool cst_present(X2000Cst816 *s)
{
    if (!wheel.reset_level) {
        return false;
    }
    if (s->boot) {
        return wheel.in_boot ||
               qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < wheel.window_end;
    }
    return !wheel.in_boot;
}

static int cst_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cst816 *s = X2000_CST816(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->ncmd = 0;
        return cst_present(s) ? 0 : -1;
    case I2C_START_RECV:
        s->nread = 0;
        return cst_present(s) ? 0 : -1;
    case I2C_FINISH:
        if (s->boot && s->ncmd == 3) {
            uint32_t c = s->cmd[0] << 16 | s->cmd[1] << 8 | s->cmd[2];

            if (c == 0xa001ab) {
                timer_del(&wheel.scan);
                timer_del(&wheel.pulse);
                wheel.pos = 0;
                x2000_gpio_drive(wheel.gpio, WHEEL_INT_PORT, WHEEL_INT_PIN, 1);
                wheel.in_boot = true;
            } else if (c == 0xa006ee) {
                wheel.in_boot = false;
            }
        }
        break;
    default:
        break;
    }
    return 0;
}

static uint8_t cst_recv(I2CSlave *i2c)
{
    X2000Cst816 *s = X2000_CST816(i2c);

    if (s->boot) {
        return boot_reg(s);
    }
    return app_reg(s->ptr++);
}

static int cst_send(I2CSlave *i2c, uint8_t data)
{
    X2000Cst816 *s = X2000_CST816(i2c);

    if (s->ncmd < ARRAY_SIZE(s->cmd)) {
        s->cmd[s->ncmd++] = data;
    }
    if (s->boot) {
        if (s->ncmd == 2) {
            s->ptr = s->cmd[0] << 8 | s->cmd[1];
        }
    } else if (s->ncmd == 1) {
        s->ptr = data;
    } else {
        qemu_log_mask(LOG_UNIMP, "cst816: write reg 0x%02x = 0x%02x\n",
                      s->cmd[0] + s->ncmd - 2, data);
    }
    return 0;
}

static void cst_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    isc->event = cst_event;
    isc->recv = cst_recv;
    isc->send = cst_send;
}

static const TypeInfo cst_info = {
    .name = TYPE_X2000_CST816,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(X2000Cst816),
    .class_init = cst_class_init,
};

static void cst_register(void)
{
    type_register_static(&cst_info);
}

type_init(cst_register)

void x2000_wheel_create(I2CBus *bus, X2000Gpio *gpio)
{
    I2CSlave *boot = i2c_slave_new(TYPE_X2000_CST816, 0x6a);

    wheel.gpio = gpio;
    x2000_power_component("wheel", "scan", x2000_power_param("wheel_ma"));
    timer_init_ns(&wheel.pulse, QEMU_CLOCK_VIRTUAL, wheel_pulse_end, NULL);
    timer_init_ns(&wheel.scan, QEMU_CLOCK_VIRTUAL, wheel_scan, NULL);
    boot_endpoint = X2000_CST816(boot);
    boot_endpoint->boot = true;
    i2c_slave_realize_and_unref(boot, bus, &error_fatal);
    app_endpoint = X2000_CST816(i2c_slave_create_simple(bus, TYPE_X2000_CST816, 0x15));
    qemu_register_reset(wheel_machine_reset, NULL);
    wheel_machine_reset(NULL);
}
