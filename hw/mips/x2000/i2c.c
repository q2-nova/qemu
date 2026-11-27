/*
 * Ingenic X2000 I2C controllers (0x10050000 + n * 0x1000), a Synopsys
 * DesignWare core in the jz4780/X1000 layout (upstream i2c-jz4780.c), master
 * mode only, as driven by the stock soc_i2c.ko:
 *
 *   0x00 CTRL  0x04 TAR (target address)  0x10 DC: [7:0] data, bit 8 read,
 *   bit 9 STOP after this byte, bit 10 RESTART before it
 *   0x2C INTST (masked)  0x30 INTM  0x34 raw INTST  0x38 RXTL  0x3C TXTL
 *   0x40 CINTR (read clears all)  0x44..0x68 per-source clear on read
 *   0x6C ENB  0x70 STA  0x74 TXFLR  0x78 RXFLR  0x80 TXABRT source
 *   0x9C ENSTA
 *
 * Interrupt bits: 0 RX_UNDER, 1 RX_OVER, 2 RX_FULL (above RXTL), 3 TX_OVER,
 * 4 TX_EMPTY (at or below TXTL), 6 TX_ABRT, 7 RX_DONE, 8 ACTIVITY,
 * 9 STOP_DET, 10 START_DET.
 *
 * The TX FIFO advances at PCLK / (HCNT + LCNT + 9), matching the
 * jz4780 driver count corrections. Clock gates pause in-flight bytes.
 * A NACK aborts with TXABRT source bit 0 (address) or 3 (data).
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "x2000.h"

#define I2C_DC      0x10
#define I2C_INTST   0x2c
#define I2C_INTM    0x30
#define I2C_RAW     0x34
#define I2C_RXTL    0x38
#define I2C_TXTL    0x3c
#define I2C_CINTR   0x40
#define I2C_CTXABRT 0x54
#define I2C_ENB     0x6c
#define I2C_STA     0x70
#define I2C_TXFLR   0x74
#define I2C_RXFLR   0x78
#define I2C_TXABRT  0x80
#define I2C_ENSTA   0x9c

#define INT_RX_UNDER    (1 << 0)
#define INT_RX_OVER     (1 << 1)
#define INT_RX_FULL     (1 << 2)
#define INT_TX_EMPTY    (1 << 4)
#define INT_TX_ABRT     (1 << 6)
#define INT_ACTIVITY    (1 << 8)
#define INT_STOP_DET    (1 << 9)
#define INT_START_DET   (1 << 10)

#define FIFO_DEPTH  64

struct X2000I2c {
    MemoryRegion mr;
    qemu_irq irq;
    I2CBus *bus;
    uint32_t reg[0x100 / 4];
    uint32_t raw, abrt;
    uint8_t rx[FIFO_DEPTH];
    int rx_head, rx_count;
    bool active, reading;
    int index, tx_head, tx_count;
    uint16_t tx[FIFO_DEPTH];
    QEMUTimer timer;
    uint64_t hz, cycles, fraction;
    int64_t last_ns;
};

static X2000I2c *controllers[6];

static void i2c_update(X2000I2c *s)
{
    uint32_t raw = s->raw & ~(INT_RX_FULL | INT_TX_EMPTY);

    if (s->rx_count > (int)s->reg[I2C_RXTL >> 2]) {
        raw |= INT_RX_FULL;
    }
    if ((s->reg[I2C_ENB >> 2] & 1) &&
        s->tx_count <= s->reg[I2C_TXTL >> 2]) {
        raw |= INT_TX_EMPTY;
    }
    s->raw = raw;
    qemu_set_irq(s->irq, (s->raw & s->reg[I2C_INTM >> 2]) != 0);
}

static void i2c_abort(X2000I2c *s, uint32_t source)
{
    if (s->active) {
        i2c_end_transfer(s->bus);
    }
    s->active = false;
    s->tx_count = s->cycles = s->fraction = 0;
    timer_del(&s->timer);
    s->abrt |= source;
    s->raw |= INT_TX_ABRT | INT_STOP_DET;
}

static void i2c_dc_write(X2000I2c *s, uint32_t v)
{
    bool read = v & (1 << 8);
    uint8_t addr = s->reg[0x04 >> 2] & 0x7f;

    if (!(s->reg[I2C_ENB >> 2] & 1)) {
        return;
    }
    if (!s->active || (v & (1 << 10)) || read != s->reading) {
        if (i2c_start_transfer(s->bus, addr, read)) {
            i2c_abort(s, 1 << 0);           /* 7-bit address NACK */
            return;
        }
        s->active = true;
        s->reading = read;
        s->raw |= INT_START_DET | INT_ACTIVITY;
    }
    if (read) {
        uint8_t b = i2c_recv(s->bus);

        if (s->rx_count < FIFO_DEPTH) {
            s->rx[(s->rx_head + s->rx_count++) % FIFO_DEPTH] = b;
        } else {
            s->raw |= INT_RX_OVER;
        }
    } else if (i2c_send(s->bus, v & 0xff)) {
        i2c_abort(s, 1 << 3);               /* data NACK */
        return;
    }
    if (v & (1 << 9)) {
        i2c_end_transfer(s->bus);
        s->active = false;
        s->raw |= INT_STOP_DET;
    }
}

/*
 * Includes the address byte on START/RESTART and the byte's ACK clock.
 * Edge filtering, rise/fall times and analogue stretching remain unmodelled.
 */
static void i2c_begin(X2000I2c *s)
{
    unsigned off = ((s->reg[0] >> 1) & 3) == 1 ? 0x14 : 0x1c;
    uint32_t command = s->tx[s->tx_head];
    bool address = !s->active || (command & BIT(10)) ||
                   !!(command & BIT(8)) != s->reading;
    uint64_t period = (s->reg[off >> 2] & 0xffff) +
                      (s->reg[(off + 4) >> 2] & 0xffff) + 9;

    s->cycles = period * 9 * (address ? 2 : 1);
    s->fraction = 0;
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void i2c_sync(X2000I2c *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t delta = now - s->last_ns;
    uint64_t partial = delta % NANOSECONDS_PER_SECOND * s->hz + s->fraction;
    uint64_t cycles = delta / NANOSECONDS_PER_SECOND * s->hz +
                      partial / NANOSECONDS_PER_SECOND;

    s->last_ns = now;
    if (!s->tx_count) {
        return;
    }
    s->fraction = partial % NANOSECONDS_PER_SECOND;
    if (cycles >= s->cycles) {
        uint32_t command = s->tx[s->tx_head];

        s->tx_head = (s->tx_head + 1) % FIFO_DEPTH;
        s->tx_count--;
        s->cycles = 0;
        i2c_dc_write(s, command);
        if (s->tx_count) {
            i2c_begin(s);
        }
        i2c_update(s);
    } else {
        s->cycles -= cycles;
    }
}

static void i2c_arm(X2000I2c *s)
{
    if (s->hz && s->tx_count) {
        uint64_t remaining = s->cycles * NANOSECONDS_PER_SECOND - s->fraction;

        timer_mod(&s->timer, s->last_ns + DIV_ROUND_UP(remaining, s->hz));
    } else {
        timer_del(&s->timer);
    }
}

static void i2c_tick(void *opaque)
{
    X2000I2c *s = opaque;

    i2c_sync(s);
    i2c_arm(s);
}

void x2000_i2c_clock_update(void)
{
    for (int i = 0; i < ARRAY_SIZE(controllers); i++) {
        X2000I2c *s = controllers[i];

        if (s) {
            i2c_sync(s);
            s->hz = x2000_cpm_i2c_hz(i);
            i2c_arm(s);
        }
    }
}

static uint64_t i2c_read(void *opaque, hwaddr off, unsigned size)
{
    X2000I2c *s = opaque;
    uint32_t v = 0;

    switch (off) {
    case I2C_DC:
        if (s->rx_count) {
            v = s->rx[s->rx_head];
            s->rx_head = (s->rx_head + 1) % FIFO_DEPTH;
            s->rx_count--;
        } else {
            s->raw |= INT_RX_UNDER;
        }
        break;
    case I2C_INTST:
        v = s->raw & s->reg[I2C_INTM >> 2];
        break;
    case I2C_RAW:
        v = s->raw;
        break;
    case I2C_CINTR:
        s->raw &= INT_RX_FULL | INT_TX_EMPTY;
        s->abrt = 0;
        break;
    case 0x44 ... 0x68: {
        /* CRXUF, CRXOF, CTXOF, CRXREQ, CTXABRT, CRXDONE, CACT, CSTP, CSTT,
         * CGC: each clears one interrupt source. */
        static const uint8_t bit[] = { 0, 1, 3, 5, 6, 7, 8, 9, 10, 11 };
        s->raw &= ~(1u << bit[(off - 0x44) / 4]);
        if (off == I2C_CTXABRT) {
            s->abrt = 0;
        }
        break;
    }
    case I2C_STA:
        v = (s->active || s->tx_count ? 1 | (1 << 5) : 0) |
            (s->tx_count < FIFO_DEPTH ? 1 << 1 : 0) |
            (!s->tx_count ? 1 << 2 : 0) |
            (s->rx_count ? 1 << 3 : 0) | (s->rx_count == FIFO_DEPTH ? 1 << 4 : 0);
        break;
    case I2C_TXFLR:
        v = s->tx_count;
        break;
    case I2C_RXFLR:
        v = s->rx_count;
        break;
    case I2C_TXABRT:
        v = s->abrt;
        break;
    case I2C_ENSTA:
        v = s->reg[I2C_ENB >> 2] & 1;
        break;
    default:
        v = off < sizeof(s->reg) ? s->reg[off >> 2] : 0;
    }
    i2c_update(s);
    return v;
}

static void i2c_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000I2c *s = opaque;

    i2c_sync(s);
    if (off == I2C_DC) {
        if ((s->reg[I2C_ENB >> 2] & 1) && !(s->raw & INT_TX_ABRT)) {
            if (s->tx_count < FIFO_DEPTH) {
                s->tx[(s->tx_head + s->tx_count++) % FIFO_DEPTH] = v;
                if (s->tx_count == 1) {
                    i2c_begin(s);
                }
            } else {
                s->raw |= BIT(3); /* TX_OVER */
            }
        }
    } else if (off < sizeof(s->reg)) {
        s->reg[off >> 2] = v;
        if (off == I2C_ENB && !(v & 1)) {
            if (s->active) {
                i2c_end_transfer(s->bus);
            }
            s->active = false;
            s->rx_count = s->tx_count = 0;
            s->cycles = s->fraction = 0;
        }
    }
    i2c_update(s);
    i2c_arm(s);
}

static const MemoryRegionOps i2c_ops = {
    .read = i2c_read,
    .write = i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void i2c_reset(void *opaque)
{
    X2000I2c *s = opaque;

    if (s->active) {
        i2c_end_transfer(s->bus);
    }
    memset(s->reg, 0, sizeof(s->reg));
    s->raw = s->abrt = 0;
    s->rx_count = s->rx_head = s->tx_count = s->tx_head = 0;
    s->cycles = s->fraction = 0;
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->hz = x2000_cpm_i2c_hz(s->index);
    timer_del(&s->timer);
    s->active = false;
    i2c_update(s);
}

X2000I2c *x2000_i2c_create(MemoryRegion *sysmem, int n, qemu_irq irq)
{
    X2000I2c *s = g_new0(X2000I2c, 1);
    g_autofree char *name = g_strdup_printf("i2c%d", n);

    /* The bus needs a parent device; this model isn't a qdev. */
    DeviceState *host = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);
    qdev_prop_set_string(host, "name", name);
    qdev_prop_set_uint64(host, "size", 4);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(host), &error_fatal);
    s->bus = i2c_init_bus(host, name);
    s->irq = irq;
    s->index = n;
    controllers[n] = s;
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, i2c_tick, s);
    i2c_reset(s);
    qemu_register_reset(i2c_reset, s);
    memory_region_init_io(&s->mr, NULL, &i2c_ops, s, name, 0x1000);
    memory_region_add_subregion(sysmem, 0x10050000 + n * 0x1000, &s->mr);
    return s;
}

I2CBus *x2000_i2c_bus(X2000I2c *s)
{
    return s->bus;
}
