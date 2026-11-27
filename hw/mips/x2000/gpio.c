/*
 * Ingenic X2000 GPIO (pinctrl@0x10010000), five ports A-E at 0x100 stride.
 *
 * Layout from the stock kernel's ingenic_gpio_*: PxPIN +0x00; PxINT, PxMSK,
 * PxPAT1, PxPAT0 at +0x10/+0x20/+0x30/+0x40 and PxEDG (dual edge) at +0x70,
 * each with set (+4) and clear (+8) aliases; PxFLG +0x50 with clear +0x58.
 * Port Z at +0x700 is a shadow: its set/clear writes are recorded, and
 * writing N to +0x7F0 applies them to port N at once, then forgets them.
 * Only the bits written change, so other pins keep their configuration.
 *
 * Pin modes (INT, MSK, PAT1): 0,1,0 output at PAT0; 0,1,1 input; 0,0,x
 * device function; 1,m,x interrupt (PAT1 0 level / 1 edge, PAT0 0 low or
 * falling / 1 high or rising, EDG 1 both edges), masked by m.
 *
 * Inputs: qdev-less qemu_irq lines (x2000_gpio_input) set a pin's external
 * level; undriven pins read high (pulled up). Output changes are reported to
 * an optional per-pin callback, which the machine uses for the bit-banged
 * I2C bus to the AXP2101.
 */
#include "qemu/osdep.h"
#include "hw/core/cpu.h"
#include "qemu/log.h"
#include "x2000.h"

#define NPORT   5

/* Index = offset / 0x10 - 1; 0x50 (flags) and 0x60 are handled apart. */
enum { R_INT, R_MSK, R_PAT1, R_PAT0, R_FLG, R_6, R_EDG, NREG };

typedef struct {
    uint32_t r[NREG];
    uint32_t flag;
    uint32_t ext;       /* external level, 1 = high */
    uint32_t last;      /* last computed pin level, for edge detection */
} GpioPort;

struct X2000Gpio {
    MemoryRegion mr;
    GpioPort port[NPORT];
    uint64_t shadow_conflicts;
    int shadow_cpu;
    uint32_t zset[NREG], zclr[NREG];    /* pending shadow operations */
    qemu_irq irq[NPORT];
    qemu_irq *in;
    X2000GpioOut out_cb;
    X2000GpioPortChanged port_changed;
    void *out_opaque;
};

static X2000Gpio *the_gpio;

void x2000_gpio_stats(GString *out)
{
    g_string_append_printf(out, "{\"shadow_cross_cpu\":%" PRIu64 "}",
                           the_gpio->shadow_conflicts);
}

static bool is_output(GpioPort *p, int pin)
{
    uint32_t b = 1u << pin;
    return !(p->r[R_INT] & b) && (p->r[R_MSK] & b) && !(p->r[R_PAT1] & b);
}

int x2000_gpio_output_level(int port, int pin)
{
    if (!the_gpio || port < 0 || port >= NPORT || pin < 0 || pin >= 32 ||
        !is_output(&the_gpio->port[port], pin)) {
        return -1;
    }
    return !!(the_gpio->port[port].r[R_PAT0] & the_gpio->port[port].ext & (1u << pin));
}

int x2000_gpio_function(int port, int pin)
{
    if (!the_gpio || port < 0 || port >= NPORT || pin < 0 || pin >= 32) {
        return -1;
    }
    GpioPort *p = &the_gpio->port[port];
    uint32_t bit = 1u << pin;

    if ((p->r[R_INT] | p->r[R_MSK]) & bit) {
        return -1;
    }
    return (!!(p->r[R_PAT1] & bit) << 1) | !!(p->r[R_PAT0] & bit);
}

static uint32_t port_level(GpioPort *p)
{
    uint32_t out = 0;

    for (int pin = 0; pin < 32; pin++) {
        if (is_output(p, pin)) {
            out |= 1u << pin;
        }
    }
    /* Outputs are wired-AND with whatever drives the pin externally. */
    return (out & p->r[R_PAT0] & p->ext) | (~out & p->ext);
}

static void gpio_update(X2000Gpio *s, int n)
{
    GpioPort *p = &s->port[n];
    uint32_t level = port_level(p);
    uint32_t changed = level ^ p->last;
    uint32_t irqpins = p->r[R_INT];

    for (int pin = 0; pin < 32; pin++) {
        uint32_t b = 1u << pin;

        if (!(irqpins & b)) {
            continue;
        }
        bool high = level & b;
        bool want_high = p->r[R_PAT0] & b;
        /* PxEDG selects both edges independently of PxPAT1/PxPAT0.
         * Mainline uses EDG=1, PAT1=PAT0=0 for IRQ_TYPE_EDGE_BOTH. */
        if ((p->r[R_PAT1] | p->r[R_EDG]) & b) {
            if ((changed & b) && (high == want_high || (p->r[R_EDG] & b))) {
                p->flag |= b;
            }
        } else if (high == want_high) {
            p->flag |= b;
        }
    }
    p->last = level;
    qemu_set_irq(s->irq[n], p->flag & p->r[R_INT] & ~p->r[R_MSK]);
}

/* Level each pin drives: PAT0 for outputs; other pins are released (high). */
static uint32_t driven(GpioPort *p)
{
    uint32_t mask = 0;

    for (int pin = 0; pin < 32; pin++) {
        if (is_output(p, pin)) {
            mask |= 1u << pin;
        }
    }
    return (p->r[R_PAT0] & mask) | ~mask;
}

static void gpio_outputs_changed(X2000Gpio *s, int n, uint32_t before)
{
    uint32_t now = driven(&s->port[n]);

    if (n == 2) {
        x2000_pwm_gpio_changed();
    }

    if (s->out_cb && now != before) {
        for (int pin = 0; pin < 32; pin++) {
            if ((now ^ before) & (1u << pin)) {
                s->out_cb(s->out_opaque, n, pin, (now >> pin) & 1);
            }
        }
    }
    if (s->port_changed) {
        s->port_changed(n);
    }
    gpio_update(s, n);
}

/* Offsets of the set/clear register triples. */
static bool is_reg(hwaddr r)
{
    return (r >= 0x10 && r < 0x50) || (r >= 0x70 && r < 0x80);
}

static uint64_t gpio_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Gpio *s = opaque;
    int n = off >> 8;
    hwaddr r = off & 0xff;

    if (n >= NPORT) {
        return 0;
    }
    GpioPort *p = &s->port[n];
    if (r == 0x00) {
        return port_level(p);
    }
    if (is_reg(r) && (r & 0xf) == 0) {
        return p->r[(r >> 4) - 1];
    }
    if (r == 0x50) {
        return p->flag;
    }
    qemu_log_mask(LOG_UNIMP, "x2000-gpio: read 0x%" HWADDR_PRIx "\n", off);
    return 0;
}

static void reg_op(uint32_t *reg, hwaddr r, uint32_t v)
{
    switch (r & 0xf) {
    case 0x0:
        *reg = v;
        break;
    case 0x4:
        *reg |= v;
        break;
    case 0x8:
        *reg &= ~v;
        break;
    }
}

static void gpio_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Gpio *s = opaque;
    int n = off >> 8;
    hwaddr r = off & 0xff;

    if (n == 7) {
        if (is_reg(r)) {
            int cpu = current_cpu ? current_cpu->cpu_index : -1;

            if (s->shadow_cpu != -1 && cpu != s->shadow_cpu) {
                s->shadow_conflicts++;
                qemu_log_mask(LOG_GUEST_ERROR,
                              "x2000-gpio: shadow transaction CPU%d -> CPU%d at +0x%" HWADDR_PRIx "\n",
                              s->shadow_cpu, cpu, off);
            }
            s->shadow_cpu = cpu;
            int i = (r >> 4) - 1;

            switch (r & 0xf) {
            case 0x0:
                s->zset[i] = v;
                s->zclr[i] = ~v;
                break;
            case 0x4:
                s->zset[i] |= v;
                s->zclr[i] &= ~v;
                break;
            case 0x8:
                s->zclr[i] |= v;
                s->zset[i] &= ~v;
                break;
            }
        } else if (r == 0xf0 && v < NPORT) {
            GpioPort *p = &s->port[v];
            uint32_t before = driven(p);

            for (int i = 0; i < NREG; i++) {
                p->r[i] = (p->r[i] | s->zset[i]) & ~s->zclr[i];
            }
            s->shadow_cpu = -1;
            memset(s->zset, 0, sizeof(s->zset));
            memset(s->zclr, 0, sizeof(s->zclr));
            gpio_outputs_changed(s, v, before);
        }
        return;
    }
    if (n >= NPORT) {
        return;
    }
    GpioPort *p = &s->port[n];
    if (is_reg(r)) {
        uint32_t before = driven(p);

        reg_op(&p->r[(r >> 4) - 1], r, v);
        gpio_outputs_changed(s, n, before);
    } else if (r == 0x58) {
        p->flag &= ~v;
        gpio_update(s, n);
    } else {
        qemu_log_mask(LOG_UNIMP, "x2000-gpio: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, v);
    }
}

static void gpio_input(void *opaque, int line, int level)
{
    X2000Gpio *s = opaque;
    GpioPort *p = &s->port[line / 32];
    uint32_t b = 1u << (line % 32);

    p->ext = level ? p->ext | b : p->ext & ~b;
    gpio_update(s, line / 32);
}

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Reset state: inputs with interrupts masked. External levels persist. */
static void gpio_reset(void *opaque)
{
    X2000Gpio *s = opaque;

    for (int n = 0; n < NPORT; n++) {
        GpioPort *p = &s->port[n];

        memset(p->r, 0, sizeof(p->r));
        p->r[R_MSK] = p->r[R_PAT1] = 0xffffffff;
        p->flag = 0;
        p->last = p->ext;
        qemu_set_irq(s->irq[n], 0);
        if (s->port_changed) {
            s->port_changed(n);
        }
    }
    memset(s->zset, 0, sizeof(s->zset));
    memset(s->zclr, 0, sizeof(s->zclr));
    s->shadow_cpu = -1;
    s->shadow_conflicts = 0;
    x2000_pwm_gpio_changed();
}

X2000Gpio *x2000_gpio_create(MemoryRegion *sysmem, X2000Intc *intc,
                             X2000GpioOut out_cb, void *opaque,
                             X2000GpioPortChanged port_changed)
{
    X2000Gpio *s = the_gpio = g_new0(X2000Gpio, 1);

    s->shadow_cpu = -1;

    for (int n = 0; n < NPORT; n++) {
        s->port[n].ext = 0xffffffff;    /* undriven pins are pulled up */
        s->irq[n] = x2000_intc_irq(intc, 17 - n);
    }
    gpio_reset(s);
    qemu_register_reset(gpio_reset, s);
    s->out_cb = out_cb;
    s->port_changed = port_changed;
    s->out_opaque = opaque;
    s->in = qemu_allocate_irqs(gpio_input, s, NPORT * 32);
    memory_region_init_io(&s->mr, NULL, &gpio_ops, s, "x2000.gpio", 0x1000);
    memory_region_add_subregion(sysmem, 0x10010000, &s->mr);
    return s;
}

qemu_irq x2000_gpio_input(X2000Gpio *s, int port, int pin)
{
    return s->in[port * 32 + pin];
}

void x2000_gpio_drive(X2000Gpio *s, int port, int pin, int level)
{
    qemu_set_irq(s->in[port * 32 + pin], level);
}
