/*
 * I2C peripherals on the Q2's hardware I2C buses (bus numbers and addresses
 * from the scripts in /module_driver and the probe messages):
 *
 * - CW2015 fuel gauge, bus 0, 0x62. One-byte register pointer with
 *   auto-increment. 0x00 version, 0x02/0x03 VCELL (14 bits, 305 uV/LSB),
 *   0x04/0x05 SOC (%, 1/256 %), 0x06/0x07 remaining run time, 0x08 config,
 *   0x0A mode, 0x10-0x4F battery profile (CW2015 datasheet).
 * - Four CS43131 control endpoints, bus 5, 0x30..0x33 (stock module).
 *   Three address bytes, then an INCR control byte, then register data.
 *   Cirrus DS1155F2 sections 4.13 and 6; mainline cs43130 regmap pad_bits=8.
 *
 * Codec reset, ready delays and read-only/sticky status are modeled.
 * Analog conversion, supply sequencing and the external INT wire are not.
 * The first access to each register is logged under `-d unimp`.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"
#include "x2000.h"

/* CW2015 */

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cw2015, X2000_CW2015)

struct X2000Cw2015 {
    I2CSlave parent_obj;
    uint8_t reg[256];
    uint8_t ptr;
    bool have_ptr;
    uint8_t seen[32];
};

static void cw_trace(X2000Cw2015 *s, const char *op, uint8_t r, uint8_t v)
{
    if (!(s->seen[r / 8] & (1 << (r % 8)))) {
        s->seen[r / 8] |= 1 << (r % 8);
        qemu_log_mask(LOG_UNIMP, "cw2015: first %s reg 0x%02x = 0x%02x\n",
                      op, r, v);
    }
}

void x2000_cw2015_set_battery(I2CSlave *dev, unsigned mv, unsigned pct)
{
    X2000Cw2015 *s = X2000_CW2015(dev);
    unsigned vcell = mv * 1000 / 305;

    s->reg[0x02] = (vcell >> 8) & 0x3f;
    s->reg[0x03] = vcell & 0xff;
    s->reg[0x04] = MIN(pct, 100);
    s->reg[0x05] = 0;
}

static void cw_init(Object *obj)
{
    X2000Cw2015 *s = X2000_CW2015(obj);

    s->reg[0x00] = 0x6f;            /* version */
    x2000_cw2015_set_battery(I2C_SLAVE(obj), 3900, 80);
    s->reg[0x06] = 0x10;            /* run time, minutes */
    s->reg[0x08] = 0x02;            /* config: profile update flag */
}

static int cw_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);

    if (event == I2C_START_SEND) {
        s->have_ptr = false;
    }
    return 0;
}

static uint8_t cw_recv(I2CSlave *i2c)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);
    uint8_t v = s->reg[s->ptr];

    cw_trace(s, "read", s->ptr, v);
    s->ptr++;
    return v;
}

static int cw_send(I2CSlave *i2c, uint8_t data)
{
    X2000Cw2015 *s = X2000_CW2015(i2c);

    if (!s->have_ptr) {
        s->ptr = data;
        s->have_ptr = true;
        return 0;
    }
    cw_trace(s, "write", s->ptr, data);
    if (s->ptr != 0 && (s->ptr < 0x02 || s->ptr > 0x05)) {
        s->reg[s->ptr] = data;
    }
    s->ptr++;
    return 0;
}

static void cw_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    isc->event = cw_event;
    isc->recv = cw_recv;
    isc->send = cw_send;
}

/* CS43131 */

OBJECT_DECLARE_SIMPLE_TYPE(X2000Cs43131, X2000_CS43131)

struct X2000Cs43131 {
    I2CSlave parent_obj;
    GHashTable *reg;        /* address -> value */
    GHashTable *seen;
    uint32_t addr;
    int addr_bytes;
    uint8_t control;
    bool reset_high;
    int64_t ready_ns, xtal_ns, pll_ns;
    uint8_t ready_bits;
};

static GPtrArray *cs_devices;

static uint8_t cs_get(X2000Cs43131 *s, uint32_t a)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->reg, GUINT_TO_POINTER(a)));
}

static void cs_trace(X2000Cs43131 *s, const char *op, uint32_t a, uint8_t v)
{
    if (!g_hash_table_contains(s->seen, GUINT_TO_POINTER(a))) {
        g_hash_table_add(s->seen, GUINT_TO_POINTER(a));
        qemu_log_mask(LOG_UNIMP, "cs43131[%02x]: first %s reg 0x%06x = 0x%02x\n",
                      I2C_SLAVE(s)->address, op, a, v);
    }
}

/* Normal reference-clock fixture. DS1155F2 Tables 3-15/3-16 specify
 * maximum lock/startup times of 1 ms and 6.5 ms under their test conditions.
 * Those bounds are deterministic model delays, not measured Q2 timings.
 * Clock presence/quality and analog PLL parameters are not validated yet.
 */
static void cs_ready_update(X2000Cs43131 *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint8_t bits = 0;

    if (s->xtal_ns >= 0 && now >= s->xtal_ns) {
        bits |= 0x10;
        s->xtal_ns = -1;
    }
    if (s->pll_ns >= 0 && now >= s->pll_ns) {
        bits |= 0x04;
        s->pll_ns = -1;
    }
    s->ready_bits |= bits;
    g_hash_table_insert(s->reg, GUINT_TO_POINTER(0x0f0000),
                       GUINT_TO_POINTER(cs_get(s, 0x0f0000) | bits));
}

static void cs_clock_change(X2000Cs43131 *s, uint32_t addr, uint8_t old)
{
    uint8_t pdn = cs_get(s, 0x020000);
    uint8_t start = cs_get(s, 0x030001);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool was_pll, pll = !(pdn & 4) && (start & 1);

    if (addr == 0x020000) {
        if ((old & 8) && !(pdn & 8)) {
            s->xtal_ns = now + 6500 * SCALE_US;
        } else if (pdn & 8) {
            s->xtal_ns = -1;
            s->ready_bits &= ~0x10;
        }
        was_pll = !(old & 4) && (start & 1);
    } else if (addr == 0x030001) {
        was_pll = !(pdn & 4) && (old & 1);
    } else {
        return;
    }
    if (pll && !was_pll) {
        s->pll_ns = now + SCALE_MS;
    } else if (!pll) {
        s->pll_ns = -1;
        s->ready_bits &= ~4;
    }
}

/* Register reset values: Cirrus DS1155F2 section 6, cross-checked against
 * Cirrus Logic's Linux cs43130_reg_defaults (Li Xu, 2017).
 */
static void cs_register_reset(X2000Cs43131 *s)
{
    static const struct { uint32_t addr; uint8_t value; } defaults[] = {
        { 0x010000, 0x43 }, { 0x010001, 0x13 }, { 0x010002, 0x10 },
        { 0x010006, 0x06 },
        { 0x01000b, 0x01 },
        { 0x01000c, 0x05 },
        { 0x01000d, 0x03 },
        { 0x020000, 0xfe },
        { 0x020052, 0x04 },
        { 0x030001, 0x00 },
        { 0x030002, 0x00 },
        { 0x030003, 0x00 },
        { 0x030004, 0x00 },
        { 0x030005, 0x40 },
        { 0x030008, 0x10 },
        { 0x03000a, 0x80 },
        { 0x03001b, 0x03 },
        { 0x040002, 0x02 },
        { 0x040003, 0x02 },
        { 0x040004, 0x00 },
        { 0x040010, 0x01 },
        { 0x040011, 0x00 },
        { 0x040012, 0x08 },
        { 0x040013, 0x00 },
        { 0x040014, 0x1f },
        { 0x040015, 0x00 },
        { 0x040016, 0x3f },
        { 0x040017, 0x00 },
        { 0x040018, 0x0c },
        { 0x040019, 0x0a },
        { 0x040020, 0x01 },
        { 0x040021, 0x00 },
        { 0x040022, 0x02 },
        { 0x040023, 0x00 },
        { 0x040024, 0x1f },
        { 0x040025, 0x00 },
        { 0x040026, 0x3f },
        { 0x040027, 0x00 },
        { 0x040028, 0x0c },
        { 0x040029, 0x0a },
        { 0x050000, 0x00 },
        { 0x050001, 0x00 },
        { 0x05000a, 0x06 },
        { 0x05000b, 0x0e },
        { 0x060000, 0x00 },
        { 0x060001, 0x00 },
        { 0x06000a, 0x06 },
        { 0x06000b, 0x0e },
        { 0x070000, 0x78 },
        { 0x070001, 0x78 },
        { 0x070002, 0xa8 },
        { 0x070003, 0x00 },
        { 0x070004, 0x02 },
        { 0x070005, 0x00 },
        { 0x070006, 0x40 },
        { 0x080000, 0x30 },
        { 0x090000, 0x02 },
        { 0x090001, 0x78 },
        { 0x090002, 0x78 },
        { 0x090003, 0xa8 },
        { 0x090004, 0x00 },
        { 0x0b0000, 0x1e },
        { 0x0d0000, 0x04 },
        { 0x0e0000, 0x00 },
        { 0x0e0003, 0x00 },
        { 0x0e0004, 0x00 },
        { 0x0f0010, 0xff },
        { 0x0f0011, 0xff },
        { 0x0f0012, 0xff },
        { 0x0f0013, 0xff },
        { 0x0f0014, 0xff },
    };

    g_hash_table_remove_all(s->reg);
    g_hash_table_remove_all(s->seen);
    for (int i = 0; i < ARRAY_SIZE(defaults); i++) {
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(defaults[i].addr),
                           GUINT_TO_POINTER(defaults[i].value));
    }
    s->addr = 0;
    s->addr_bytes = 0;
    s->control = 0;
    s->xtal_ns = s->pll_ns = -1;
    s->ready_bits = 0;
}

static void cs_machine_reset(void *opaque)
{
    X2000Cs43131 *s = opaque;

    cs_register_reset(s);
    /* Q2 PB14 is high while the board reset is asserted. Stock pulses it
     * 0 -> 1 -> 0, holding each level 20 ms, before register programming.
     * This board-level polarity is distinct from the IC's active-low pin.
     */
    s->reset_high = true;
    s->ready_ns = 0;
}

void x2000_cs43131_reset(int level)
{
    if (!cs_devices) {
        return;
    }
    for (unsigned i = 0; i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);

        if (level && !s->reset_high) {
            cs_register_reset(s);
        } else if (!level && s->reset_high) {
            /* DS1155F2 Table 3-22: minimum delay before control access. */
            s->ready_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1500 * SCALE_US;
        }
        s->reset_high = level;
    }
}

static void cs_init(Object *obj)
{
    X2000Cs43131 *s = X2000_CS43131(obj);

    s->reg = g_hash_table_new(NULL, NULL);
    s->seen = g_hash_table_new(NULL, NULL);
    if (!cs_devices) {
        cs_devices = g_ptr_array_new();
    }
    g_ptr_array_add(cs_devices, s);
    qemu_register_reset(cs_machine_reset, s);
    cs_machine_reset(s);
}

static int cs_event(I2CSlave *i2c, enum i2c_event event)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);

    if (event == I2C_START_SEND || event == I2C_START_RECV) {
        if (s->reset_high ||
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->ready_ns) {
            return -1;
        }
    }
    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
    } else if (event == I2C_START_RECV &&
               s->addr_bytes > 0 && s->addr_bytes < 4) {
        return -1;
    }
    return 0;
}

static uint8_t cs_recv(I2CSlave *i2c)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);
    uint32_t a = s->addr;
    uint8_t v;

    cs_ready_update(s);
    v = cs_get(s, a);
    cs_trace(s, "read", a, v);
    if (a >= 0x0f0000 && a <= 0x0f0004) {
        /* Sticky read-clear, retaining a currently asserted condition. */
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(a),
                           GUINT_TO_POINTER(a == 0x0f0000 ? s->ready_bits : 0));
    }
    if (s->control & 1) {
        s->addr = (s->addr + 1) & 0xffffff;
    }
    return v;
}

static int cs_send(I2CSlave *i2c, uint8_t data)
{
    X2000Cs43131 *s = X2000_CS43131(i2c);

    if (s->addr_bytes < 3) {
        s->addr = (s->addr_bytes ? s->addr << 8 : 0) | data;
        s->addr_bytes++;
        return 0;
    }
    if (s->addr_bytes == 3) {
        /* SIZE[2:1] and [7:3] are reserved; only 8-bit transfers exist. */
        if (data & ~1) {
            return -1;
        }
        s->control = data;
        s->addr_bytes++;
        return 0;
    }
    uint32_t a = s->addr;
    cs_trace(s, "write", a, data);
    if (!((a >= 0x010000 && a <= 0x010005) ||
          (a >= 0x0f0000 && a <= 0x0f0004) || a == 0x0d0001 ||
          a == 0x0e000d || a == 0x0e000e || a == 0x0e0010 ||
          a == 0x0e0011 || a == 0x0e001a)) {
        uint8_t old = cs_get(s, a);

        cs_ready_update(s);
        g_hash_table_insert(s->reg, GUINT_TO_POINTER(a), GUINT_TO_POINTER(data));
        cs_clock_change(s, a, old);
    }
    if (s->control & 1) {
        s->addr = (s->addr + 1) & 0xffffff;
    }
    return 0;
}

void x2000_cs43131_stats(GString *out)
{
    g_string_append(out, "[");
    for (unsigned i = 0; cs_devices && i < cs_devices->len; i++) {
        X2000Cs43131 *s = g_ptr_array_index(cs_devices, i);

        cs_ready_update(s);
        g_string_append_printf(out,
            "%s{\"address\":%u,\"reset\":%s,\"power_down\":%u,"
            "\"clock_control\":%u,\"ready\":%u,\"pcm_path\":%u,"
            "\"volume_a\":%u,\"volume_b\":%u}",
            i ? "," : "", I2C_SLAVE(s)->address,
            s->reset_high ? "true" : "false", cs_get(s, 0x020000),
            cs_get(s, 0x010006), s->ready_bits, cs_get(s, 0x090004),
            cs_get(s, 0x090002), cs_get(s, 0x090001));
    }
    g_string_append(out, "]");
}

static void cs_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(oc);

    isc->event = cs_event;
    isc->recv = cs_recv;
    isc->send = cs_send;
}

static const TypeInfo i2cdev_types[] = {
    {
        .name = TYPE_X2000_CW2015,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(X2000Cw2015),
        .instance_init = cw_init,
        .class_init = cw_class_init,
    }, {
        .name = TYPE_X2000_CS43131,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(X2000Cs43131),
        .instance_init = cs_init,
        .class_init = cs_class_init,
    },
};

DEFINE_TYPES(i2cdev_types)
