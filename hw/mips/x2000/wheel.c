/*
 * Hynitron CST816T capacitive slider: the Q2's scroll wheel, I2C2.
 *
 * Both Q2 Hynitron controllers use the CST8xxT boot protocol described
 * by the stock hyn_touch.ko and hyn_slider.ko. Address 0x6a answers only
 * after the controller's own reset is released, or while in boot mode.
 * Each endpoint reports its module's embedded firmware checksum so the
 * stock driver does not attempt flash programming.
 *
 * Application mode is at 0x15 on each bus. The I2C2 slider reports a
 * position at 0x21 and pulses PB21. The I2C3 touchscreen pulses PA15 and
 * serves the stock cst8xxT_report frame at register 0x00.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"
#include "qapi/error.h"
#include "x2000.h"

#define PANEL_REPORT_SIZE 15
#define SCAN_NS         (10 * SCALE_MS)
#define PULSE_NS        (200 * SCALE_US)
#define BOOT_WINDOW_NS  (30 * SCALE_MS)

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cst816, X2000_CST816)

typedef struct {
    X2000Gpio *gpio;
    X2000Cst816 *app, *boot;
    QEMUTimer pulse;
    int power;
    uint16_t checksum;
    int irq_port, irq_pin;
    bool touchscreen;
    bool normal_mode;
    bool powered;
    bool down;
    uint16_t x, y;
    uint8_t pos;
    bool in_boot;
    bool reset_level;
    int64_t window_end;     /* boot address answers until then */
} Cst816State;

static Cst816State wheel = { .checksum = 0x56dc, .irq_port = 1, .irq_pin = 21 };
static Cst816State panel = {
    .checksum = 0xb925, .irq_port = 0, .irq_pin = 15, .touchscreen = true,
};

static struct {
    QEMUTimer scan;
    int spin_from, spin_to;
    int64_t spin_start, spin_ns;
} spin;

struct X2000Cst816 {
    I2CSlave parent_obj;
    Cst816State *dev;
    uint8_t report[PANEL_REPORT_SIZE];
    bool boot;              /* instance at the boot-mode address */
    uint8_t cmd[4];
    int ncmd;
    uint32_t ptr;           /* register pointer for reads */
    int nread;
};

static void cst_power(Cst816State *dev)
{
    if (dev->touchscreen) {
        if (!dev->powered || !dev->reset_level) {
            x2000_power_set(dev->power, "reset",
                            x2000_power_param("touchscreen_reset_ma"));
        } else if (dev->down) {
            x2000_power_set(dev->power, "touch",
                            x2000_power_param("touchscreen_touch_ma"));
        } else {
            x2000_power_set(dev->power, "scan",
                            x2000_power_param("touchscreen_scan_ma"));
        }
    } else if (!dev->reset_level) {
        x2000_power_set(dev->power, "reset", 0);
    } else if (dev->in_boot) {
        x2000_power_set(dev->power, "boot", x2000_power_param("wheel_boot_ma"));
    } else if (dev->pos) {
        x2000_power_set(dev->power, "touch", x2000_power_param("wheel_touch_ma"));
    } else {
        x2000_power_set(dev->power, "scan", x2000_power_param("wheel_ma"));
    }
}

static void cst_pulse_end(void *opaque)
{
    Cst816State *dev = opaque;

    x2000_gpio_drive(dev->gpio, dev->irq_port, dev->irq_pin, 1);
}

static void cst_clear(Cst816State *dev)
{
    X2000Cst816 *endpoints[] = { dev->app, dev->boot };

    timer_del(&dev->pulse);
    if (!dev->touchscreen) {
        timer_del(&spin.scan);
    }
    dev->pos = 0;
    dev->down = false;
    dev->in_boot = false;
    dev->normal_mode = false;
    dev->window_end = 0;
    for (int i = 0; i < ARRAY_SIZE(endpoints); i++) {
        X2000Cst816 *endpoint = endpoints[i];

        endpoint->ncmd = endpoint->nread = endpoint->ptr = 0;
        memset(endpoint->cmd, 0, sizeof(endpoint->cmd));
    }
    cst_pulse_end(dev);
}

static void cst_machine_reset(void *opaque)
{
    Cst816State *dev = opaque;

    cst_clear(dev);
    /* Undriven reset pins are pulled high. The boot window requires a pulse. */
    dev->reset_level = true;
    dev->x = 160;
    dev->y = 187;
    cst_power(dev);
}

static void cst_pulse(Cst816State *dev)
{
    x2000_gpio_drive(dev->gpio, dev->irq_port, dev->irq_pin, 0);
    timer_mod(&dev->pulse, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PULSE_NS);
}

bool x2000_touchscreen_contact(bool down, int x, int y)
{
    bool moved = x >= 0 && (x != panel.x || y != panel.y);

    if (!panel.powered || !panel.reset_level || panel.in_boot || !panel.normal_mode) {
        return !down;
    }
    if (x >= 0) {
        panel.x = x;
        panel.y = y;
    }
    if (down != panel.down || (down && moved)) {
        panel.down = down;
        cst_power(&panel);
        cst_pulse(&panel);
    }
    return true;
}

static void wheel_set(uint8_t pos)
{
    if (!wheel.reset_level || wheel.in_boot || pos == wheel.pos) {
        return;
    }
    wheel.pos = pos;
    cst_power(&wheel);
    cst_pulse(&wheel);
}

static void wheel_scan(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t t = now - spin.spin_start;

    if (t >= spin.spin_ns) {
        wheel_set(spin.spin_to);
        return;
    }
    wheel_set(spin.spin_from +
              (spin.spin_to - spin.spin_from) * t / spin.spin_ns);
    timer_mod(&spin.scan, now + SCAN_NS);
}

void x2000_wheel_touch(int pos)
{
    timer_del(&spin.scan);
    wheel_set(pos < 0 ? 0 : MIN(MAX(pos, 1), 200));
}

void x2000_wheel_spin(int from, int to, int ms)
{
    timer_del(&spin.scan);
    if (!wheel.reset_level || wheel.in_boot) {
        return;
    }
    spin.spin_from = MIN(MAX(from, 1), 200);
    spin.spin_to = MIN(MAX(to, 1), 200);
    spin.spin_ns = MAX(ms, 1) * SCALE_MS;
    spin.spin_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    wheel_scan(NULL);
}

static void panel_report(X2000Cst816 *s)
{
    Cst816State *dev = s->dev;

    memset(s->report, 0, sizeof(s->report));
    s->report[2] = dev->down;
    s->report[3] = (dev->down ? 0 : 0x40) | dev->x >> 8;
    s->report[4] = dev->x;
    s->report[5] = dev->y >> 8;
    s->report[6] = dev->y;
    s->report[11] = 0xf0; /* Unused second contact slot. */
}

static uint8_t app_reg(X2000Cst816 *s)
{
    uint32_t reg = s->ptr++;

    if (s->dev->touchscreen && reg < sizeof(s->report)) {
        return s->report[reg];
    }
    switch (reg) {
    case 0x21:
        return s->dev->pos;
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
        return s->dev->in_boot ? 0xc1 : 0;
    case 0xa000:
        return 1;                           /* checksum ready */
    case 0xa008:
        return i ? s->dev->checksum >> 8 : s->dev->checksum & 0xff;
    case 0xca30:
        return i ? 0x20 + 0x55 : 0x20;
    }
    return 0;
}

static void cst_reset(Cst816State *dev, bool level)
{
    if (level == dev->reset_level) {
        return;
    }
    dev->reset_level = level;
    if (!level) {
        cst_clear(dev);
    } else {
        dev->window_end = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                           BOOT_WINDOW_NS;
    }
    cst_power(dev);
}

void x2000_wheel_reset(int level)
{
    cst_reset(&wheel, level);
}

void x2000_touchscreen_reset(int level)
{
    cst_reset(&panel, level);
}

void x2000_touchscreen_set_supply(bool powered)
{
    if (panel.powered == powered) {
        return;
    }
    panel.powered = powered;
    if (!powered && panel.app) {
        cst_clear(&panel);
    }
    if (panel.app) {
        cst_power(&panel);
    }
}

static bool cst_present(X2000Cst816 *s)
{
    Cst816State *dev = s->dev;

    if (!dev->reset_level || (dev->touchscreen && !dev->powered)) {
        return false;
    }
    if (s->boot) {
        return dev->in_boot ||
               qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < dev->window_end;
    }
    return !dev->in_boot;
}

static int cst_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cst816 *s = X2000_CST816(i2c);
    Cst816State *dev = s->dev;

    switch (event) {
    case I2C_START_SEND:
        s->ncmd = 0;
        return cst_present(s) ? 0 : -1;
    case I2C_START_RECV:
        s->nread = 0;
        if (dev->touchscreen && !s->boot) {
            if (!dev->normal_mode && s->ptr < PANEL_REPORT_SIZE) {
                return -1;
            }
            panel_report(s);
        }
        return cst_present(s) ? 0 : -1;
    case I2C_FINISH:
        if (dev->touchscreen && !s->boot && s->ncmd == 2 && s->cmd[0] == 0xe5) {
            dev->normal_mode = s->cmd[1] == 0;
            if (!dev->normal_mode) {
                dev->down = false;
                timer_del(&dev->pulse);
                cst_pulse_end(dev);
                cst_power(dev);
            }
        }
        if (s->boot && s->ncmd == 3) {
            uint32_t c = s->cmd[0] << 16 | s->cmd[1] << 8 | s->cmd[2];

            if (c == 0xa001ab) {
                cst_clear(dev);
                dev->in_boot = true;
                cst_power(dev);
            } else if (c == 0xa006ee) {
                dev->in_boot = false;
                cst_power(dev);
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
    return app_reg(s);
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
    } else if (!(s->dev->touchscreen && s->cmd[0] == 0xe5 && s->ncmd == 2)) {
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

static void cst_create(Cst816State *dev, I2CBus *bus, X2000Gpio *gpio)
{
    I2CSlave *boot = i2c_slave_new(TYPE_X2000_CST816, 0x6a);
    I2CSlave *app = i2c_slave_new(TYPE_X2000_CST816, 0x15);

    dev->gpio = gpio;
    dev->app = X2000_CST816(app);
    dev->boot = X2000_CST816(boot);
    dev->app->dev = dev;
    dev->boot->dev = dev;
    dev->boot->boot = true;
    i2c_slave_realize_and_unref(boot, bus, &error_fatal);
    i2c_slave_realize_and_unref(app, bus, &error_fatal);
    timer_init_ns(&dev->pulse, QEMU_CLOCK_VIRTUAL, cst_pulse_end, dev);
    qemu_register_reset(cst_machine_reset, dev);
    cst_machine_reset(dev);
}

void x2000_wheel_create(I2CBus *bus, X2000Gpio *gpio)
{
    wheel.power = x2000_power_component("wheel", "scan",
                                       x2000_power_param("wheel_ma"));
    timer_init_ns(&spin.scan, QEMU_CLOCK_VIRTUAL, wheel_scan, NULL);
    cst_create(&wheel, bus, gpio);
}

void x2000_touchscreen_create(I2CBus *bus, X2000Gpio *gpio)
{
    panel.power = x2000_power_component("touchscreen", "scan",
                                       x2000_power_param("touchscreen_scan_ma"));
    cst_create(&panel, bus, gpio);
}
