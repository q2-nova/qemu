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
 * Bytes move on the QEMU I2C bus as soon as DC is written, so the TX FIFO is
 * always empty. A NACK aborts with TXABRT source bit 0 (address) or 3 (data).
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
};

static void i2c_update(X2000I2c *s)
{
    uint32_t raw = s->raw & ~(INT_RX_FULL | INT_TX_EMPTY);

    if (s->rx_count > (int)s->reg[I2C_RXTL >> 2]) {
        raw |= INT_RX_FULL;
    }
    if (s->reg[I2C_ENB >> 2] & 1) {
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
        v = (s->active ? 1 | (1 << 5) : 0) | (1 << 1) | (1 << 2) |
            (s->rx_count ? 1 << 3 : 0) | (s->rx_count == FIFO_DEPTH ? 1 << 4 : 0);
        break;
    case I2C_TXFLR:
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

    if (off == I2C_DC) {
        i2c_dc_write(s, v);
    } else if (off < sizeof(s->reg)) {
        s->reg[off >> 2] = v;
        if (off == I2C_ENB && !(v & 1)) {
            if (s->active) {
                i2c_end_transfer(s->bus);
            }
            s->active = false;
            s->rx_count = 0;
        }
    }
    i2c_update(s);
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
    s->rx_count = s->rx_head = 0;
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
    qemu_register_reset(i2c_reset, s);
    memory_region_init_io(&s->mr, NULL, &i2c_ops, s, name, 0x1000);
    memory_region_add_subregion(sysmem, 0x10050000 + n * 0x1000, &s->mr);
    return s;
}

I2CBus *x2000_i2c_bus(X2000I2c *s)
{
    return s->bus;
}
