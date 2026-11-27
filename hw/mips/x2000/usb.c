/*
 * Ingenic X2000 USB OTG controller (Synopsys DWC2, 0x13500000) in device
 * mode, with a USB host emulated inside QEMU that enumerates the guest's
 * gadget, speaks RNDIS to it and moves the Ethernet frames to a QEMU network
 * backend (-nic user,...). This gives the stock kernel a network interface
 * (usb0) through its built-in RNDIS gadget function, configured from the
 * card harness with configfs.
 *
 * Controller: the register map and buffer-DMA behaviour expected by the
 * kernel's dwc2 gadget driver (Linux drivers/usb/dwc2/hw.h and gadget.c in
 * the Ingenic SDK). Identification fields that the Q2's dwc2 driver
 * reports are reproduced; the others are synthetic compatibility values.
 * Device buffer and non-isochronous descriptor DMA use the guarded system
 * address space. The device is a B-device with a valid session while the
 * cable is "plugged" (x2000_usb_plug). The machine is described in
 * docs/system/mips/shanling-q2.rst.
 *
 * Host: after the gadget connects (DCTL soft-disconnect cleared) it signals
 * bus reset and high-speed enumeration, then runs control transfers on EP0
 * (descriptors, address, configuration), finds the RNDIS interfaces, sends
 * INITIALIZE, queries the MAC address, sets the packet filter, and then
 * carries RNDIS_PACKET_MSG frames on the bulk endpoints. Transfers complete
 * immediately; the host works in 125 us steps on the virtual clock.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "x2000.h"
#include "usb-ddma.h"

/* Global registers */
#define GOTGCTL     0x000
#define GOTGINT     0x004
#define GAHBCFG     0x008
#define GUSBCFG     0x00c
#define GRSTCTL     0x010
#define GINTSTS     0x014
#define GINTMSK     0x018
#define GNPTXSTS    0x02c
#define GSNPSID     0x040
#define GHWCFG1     0x044
#define GHWCFG2     0x048
#define GHWCFG3     0x04c
#define GHWCFG4     0x050
/* Device registers */
#define DCFG        0x800
#define DCTL        0x804
#define DSTS        0x808
#define DIEPMSK     0x810
#define DOEPMSK     0x814
#define DAINT       0x818
#define DAINTMSK    0x81c
#define DIEPCTL(n)  (0x900 + 0x20 * (n))
#define DIEPINT(n)  (0x908 + 0x20 * (n))
#define DIEPTSIZ(n) (0x910 + 0x20 * (n))
#define DIEPDMA(n)  (0x914 + 0x20 * (n))
#define DTXFSTS(n)  (0x918 + 0x20 * (n))
#define DOEPCTL(n)  (0xb00 + 0x20 * (n))
#define DOEPINT(n)  (0xb08 + 0x20 * (n))
#define DOEPTSIZ(n) (0xb10 + 0x20 * (n))
#define DOEPDMA(n)  (0xb14 + 0x20 * (n))

#define GINT_OTGINT     (1u << 2)
#define GINT_GINNAKEFF  (1u << 6)
#define GINT_GOUTNAKEFF (1u << 7)
#define GINT_USBRST     (1u << 12)
#define GINT_ENUMDONE   (1u << 13)
#define GINT_IEPINT     (1u << 18)
#define GINT_OEPINT     (1u << 19)
#define GINT_DISCONN    (1u << 29)
#define GINT_SESSREQ    (1u << 30)
/* GINTSTS bits that are status, not write-1-to-clear */
#define GINT_RO         0x07fc00f5u

#define DCTL_GNPINNAKSTS (1u << 2)
#define DCTL_GOUTNAKSTS  (1u << 3)
#define DCTL_SGNPINNAK   (1u << 7)
#define DCTL_CGNPINNAK   (1u << 8)
#define DCTL_SGOUTNAK    (1u << 9)
#define DCTL_CGOUTNAK    (1u << 10)

#define EPCTL_EPENA     (1u << 31)
#define EPCTL_EPDIS     (1u << 30)
#define EPCTL_SETD1PID  (1u << 29)
#define EPCTL_SETD0PID  (1u << 28)
#define EPCTL_SNAK      (1u << 27)
#define EPCTL_CNAK      (1u << 26)
#define EPCTL_STALL     (1u << 21)
#define EPCTL_NAKSTS    (1u << 17)

#define EPINT_XFERCOMPL (1u << 0)
#define EPINT_EPDISBLD  (1u << 1)
#define EPINT_AHBERR    (1u << 2)
#define DCFG_DESCDMA    (1u << 23)
#define EPINT_SETUP     (1u << 3)
#define EPINT_STATUS    (1u << 5)

#define NEP             16
#define TICK_NS         (125 * SCALE_US)
#define RXQ_MAX         64
#define CTRL_MAX        4096
#define RNDIS_MAX       0x4000

typedef enum {
    H_DETACHED, H_RESET, H_RECOVERY, H_IDLE, H_SETUP, H_DATA_IN, H_DATA_OUT,
    H_STATUS_IN, H_STATUS_OUT,
} HostState;

typedef struct {
    uint8_t setup[8];
    uint8_t data[CTRL_MAX];
    int len;                    /* data out length, or data in received */
    int want;                   /* wLength */
    bool in;
    bool status_token;
} CtrlXfer;

typedef struct X2000Usb {
    MemoryRegion mr, phy_mr;
    uint32_t phy_reg[0x110 / 4];
    bool core_reset;
    qemu_irq irq;
    QEMUTimer tick;
    NICState *nic;
    NICConf conf;
    MemReentrancyGuard guard;   /* required by the net layer */
    uint32_t reg[0x1000 / 4];
    bool plugged;
    DdmaState ddma[2][NEP];

    HostState hs;
    int64_t state_until;        /* reset/enumeration delays */
    int step;                   /* host script position */
    CtrlXfer ctrl;
    uint8_t config[512];
    int config_len;
    int ep_bulk_in, ep_bulk_out, ep_intr;
    uint32_t rndis_reqid;
    bool rndis_up;
    uint8_t mac[6];

    GQueue rxq;                 /* RNDIS packets for the guest */
    uint8_t *bulk_in;           /* RNDIS stream from the guest */
    int bulk_in_len;
    uint64_t frames_in, frames_out;
} X2000Usb;

static X2000Usb *the_usb;
static bool external_cable;
static bool usb_debug;          /* X2000_USB_DEBUG set in the environment */

#define DPRINTF(...) do { \
        if (usb_debug) { \
            qemu_log("x2000-usb: " __VA_ARGS__); \
        } \
    } while (0)

static uint32_t *R(X2000Usb *s, hwaddr off)
{
    return &s->reg[off >> 2];
}

static bool dma_memory(void *opaque, uint32_t addr, void *buf, size_t len,
                       bool to_mem)
{
    return address_space_rw(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                            buf, len, to_mem) == MEMTX_OK;
}

static bool descriptor_dma(X2000Usb *s)
{
    return !!(*R(s, DCFG) & DCFG_DESCDMA);
}

/* Interrupts */

static uint32_t daint(X2000Usb *s)
{
    uint32_t v = 0;

    for (int n = 0; n < NEP; n++) {
        if (*R(s, DIEPINT(n)) & *R(s, DIEPMSK)) {
            v |= 1u << n;
        }
        if (*R(s, DOEPINT(n)) & *R(s, DOEPMSK)) {
            v |= 1u << (16 + n);
        }
    }
    return v;
}

static uint32_t gintsts(X2000Usb *s)
{
    uint32_t v = *R(s, GINTSTS) & ~(GINT_IEPINT | GINT_OEPINT | GINT_OTGINT |
                                   GINT_GINNAKEFF | GINT_GOUTNAKEFF);
    uint32_t d = daint(s) & *R(s, DAINTMSK);

    if (d & 0xffff) {
        v |= GINT_IEPINT;
    }
    if (d >> 16) {
        v |= GINT_OEPINT;
    }
    if (*R(s, GOTGINT)) {
        v |= GINT_OTGINT;
    }
    if (*R(s, DCTL) & DCTL_GNPINNAKSTS) {
        v |= GINT_GINNAKEFF;
    }
    if (*R(s, DCTL) & DCTL_GOUTNAKSTS) {
        v |= GINT_GOUTNAKEFF;
    }
    return v;
}

static void usb_update(X2000Usb *s)
{
    bool on = (*R(s, GAHBCFG) & 1) && (gintsts(s) & *R(s, GINTMSK));

    qemu_set_irq(s->irq, on);
}

static void kick(X2000Usb *s)
{
    if (!timer_pending(&s->tick)) {
        timer_mod(&s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TICK_NS);
    }
}

/* Endpoint transfers, as the host sees them. */

static bool descriptor_ready(X2000Usb *s, int n, bool in)
{
    if (!descriptor_dma(s) || s->ddma[in][n].active) { return true; }
    uint8_t raw[8];
    uint32_t addr = *R(s, in ? DIEPDMA(n) : DOEPDMA(n));
    if ((addr & 3) || addr > UINT32_MAX - 7 ||
        !dma_memory(NULL, addr, raw, sizeof(raw), false)) {
        *R(s, in ? DIEPCTL(n) : DOEPCTL(n)) &= ~EPCTL_EPENA;
        *R(s, in ? DIEPINT(n) : DOEPINT(n)) |= EPINT_AHBERR;
        usb_update(s);
        return false;
    }
    return !(ddma_get32(raw) & DDMA_OWNER);
}

static bool ep_ready(X2000Usb *s, hwaddr ctl)
{
    uint32_t c = *R(s, ctl);
    unsigned type = (c >> 18) & 3;
    uint32_t nak = ctl < DOEPCTL(0) ?
                   (type == 0 || type == 2 ? DCTL_GNPINNAKSTS : 0) :
                   DCTL_GOUTNAKSTS;

    return x2000_cpm_usb_enabled() && (c & EPCTL_EPENA) &&
           !(c & (EPCTL_NAKSTS | EPCTL_STALL)) &&
           !(*R(s, DCTL) & nak) &&
           descriptor_ready(s, (ctl - (ctl < DOEPCTL(0) ? 0x900 : 0xb00)) / 32,
                            ctl < DOEPCTL(0));
}

static bool ep_stalled(X2000Usb *s, hwaddr ctl)
{
    return *R(s, ctl) & EPCTL_STALL;
}

static int tsiz_size(X2000Usb *s, int n, bool in)
{
    if (descriptor_dma(s)) {
        DdmaState *d = &s->ddma[in][n];
        uint8_t raw[8];
        if (d->active) { return d->length - d->offset; }
        uint32_t addr = *R(s, in ? DIEPDMA(n) : DOEPDMA(n));
        if ((addr & 3) || !dma_memory(NULL, addr, raw, sizeof(raw), false)) {
            return 0;
        }
        return ddma_get32(raw) & DDMA_OWNER ? 0 :
               ddma_get32(raw) & DDMA_COUNT;
    }
    uint32_t t = *R(s, in ? DIEPTSIZ(n) : DOEPTSIZ(n));

    return n == 0 ? (t & 0x7f) : (t & 0x7ffff);
}

static void ep_complete(X2000Usb *s, int n, bool in, int left, uint32_t why)
{
    hwaddr tsiz = in ? DIEPTSIZ(n) : DOEPTSIZ(n);
    uint32_t keep = *R(s, tsiz) & (n == 0 ? 0x60000000 : 0x60000000);

    *R(s, tsiz) = keep | (left & (n == 0 ? 0x7f : 0x7ffff));
    *R(s, in ? DIEPCTL(n) : DOEPCTL(n)) &= ~EPCTL_EPENA;
    *R(s, in ? DIEPINT(n) : DOEPINT(n)) |= why;
    usb_update(s);
}

/* Both DMA modes use the system address space, never direct RAM pointers. */
static DdmaResult ep_descriptor_transfer(X2000Usb *s, int n, bool in,
                                          uint8_t *buf, int len, uint32_t why)
{
    uint32_t *cursor = R(s, in ? DIEPDMA(n) : DOEPDMA(n));
    uint32_t ctl = *R(s, in ? DIEPCTL(n) : DOEPCTL(n));
    unsigned maxpacket = n ? ctl & 0x7ff : 64 >> (ctl & 3);
    DdmaResult r = {0};
    if (((ctl >> 18) & 3) == 1) {
        /* Isochronous descriptors have a different format; not implemented. */
        r.error = true;
    } else {
        r = ddma_transfer(&s->ddma[in][n], cursor, dma_memory, NULL, buf,
                          len, maxpacket, in, !!(why & EPINT_SETUP));
    }
    if (r.error) {
        ep_complete(s, n, in, 0, EPINT_AHBERR);
    } else if (r.complete) {
        ep_complete(s, n, in, 0, why);
    } else if (r.interrupt) {
        *R(s, in ? DIEPINT(n) : DOEPINT(n)) |= EPINT_XFERCOMPL;
        usb_update(s);
    }
    return r;
}

/* Device -> host: take what the guest queued on IN endpoint n. */
static int ep_in_take(X2000Usb *s, int n, uint8_t *buf, int max)
{
    if (descriptor_dma(s)) {
        DdmaResult r = ep_descriptor_transfer(s, n, true, buf, max,
                                               EPINT_XFERCOMPL);
        return r.error || r.blocked ? -1 : r.bytes;
    }
    int size = tsiz_size(s, n, true);
    int len = MIN(size, max);
    hwaddr dma = *R(s, DIEPDMA(n));
    if (!dma_memory(NULL, dma, buf, len, false)) {
        ep_complete(s, n, true, size, EPINT_AHBERR);
        return -1;
    }
    *R(s, DIEPDMA(n)) = dma + size;
    ep_complete(s, n, true, 0, EPINT_XFERCOMPL);
    return len;
}

/* Host -> device: put data into the transfer primed on OUT endpoint n. */
static bool ep_out_put(X2000Usb *s, int n, const uint8_t *buf, int len,
                       uint32_t why)
{
    if (descriptor_dma(s)) {
        DdmaResult r = ep_descriptor_transfer(s, n, false, (uint8_t *)buf,
                                               len, why);
        return !r.error && !r.blocked && r.bytes == len;
    }
    int size = tsiz_size(s, n, false);
    hwaddr dma = *R(s, DOEPDMA(n));
    len = MIN(len, size);
    if (!dma_memory(NULL, dma, (void *)buf, len, true)) {
        ep_complete(s, n, false, size, EPINT_AHBERR);
        return false;
    }
    *R(s, DOEPDMA(n)) = dma + len;
    ep_complete(s, n, false, size - len, why);
    return true;
}

/* Control transfers on EP0 */

static void ctrl_start(X2000Usb *s, uint8_t type, uint8_t req, uint16_t value,
                       uint16_t index, const void *out, int len)
{
    CtrlXfer *c = &s->ctrl;

    DPRINTF("control %02x %02x %04x %04x len %d\n", type, req, value, index,
            len);

    c->setup[0] = type;
    c->setup[1] = req;
    stw_le_p(c->setup + 2, value);
    stw_le_p(c->setup + 4, index);
    stw_le_p(c->setup + 6, len);
    c->in = type & 0x80;
    c->status_token = false;
    c->want = len;
    c->len = 0;
    if (!c->in && len) {
        memcpy(c->data, out, len);
        c->len = len;
    }
    s->hs = H_SETUP;
}

/* Advance the control transfer; true when it has finished. */
static bool ctrl_run(X2000Usb *s, bool *failed)
{
    CtrlXfer *c = &s->ctrl;

    DPRINTF("state %d DOEPCTL0 %08x DOEPTSIZ0 %08x DIEPCTL0 %08x "
            "DIEPTSIZ0 %08x\n", s->hs, *R(s, DOEPCTL(0)),
            *R(s, DOEPTSIZ(0)), *R(s, DIEPCTL(0)), *R(s, DIEPTSIZ(0)));

    *failed = false;
    switch (s->hs) {
    case H_SETUP:
        if (!ep_ready(s, DOEPCTL(0)) && !(*R(s, DOEPCTL(0)) & EPCTL_EPENA)) {
            return false;
        }
        if (!x2000_cpm_usb_enabled() ||
            !(*R(s, DOEPCTL(0)) & EPCTL_EPENA) ||
            !descriptor_ready(s, 0, false)) {
            return false;
        }
        if (!ep_out_put(s, 0, c->setup, 8, EPINT_SETUP)) {
            *failed = true; s->hs = H_IDLE; return true;
        }
        s->hs = c->want ? (c->in ? H_DATA_IN : H_DATA_OUT)
                        : H_STATUS_IN;
        c->want = c->in ? c->want : c->len;
        if (!c->in) {
            c->len = 0;         /* bytes of OUT data sent so far */
        }
        return false;
    case H_DATA_IN:
        if (ep_stalled(s, DIEPCTL(0))) {
            *failed = true;
            s->hs = H_IDLE;
            return true;
        }
        if (!ep_ready(s, DIEPCTL(0))) {
            return false;
        }
        {
            int size = tsiz_size(s, 0, true);
            int got = ep_in_take(s, 0, c->data + c->len,
                                 MIN(size, CTRL_MAX - c->len));

            if (got < 0) { *failed = true; s->hs = H_IDLE; return true; }
            c->len += got;
            if (c->len >= c->want || size == 0 || size % 64) {
                s->hs = H_STATUS_OUT;
            }
        }
        return false;
    case H_DATA_OUT:
        if (ep_stalled(s, DOEPCTL(0))) {
            *failed = true;
            s->hs = H_IDLE;
            return true;
        }
        if (!ep_ready(s, DOEPCTL(0)) ||
            tsiz_size(s, 0, false) == 0) {
            return false;
        }
        {
            int n = MIN(tsiz_size(s, 0, false), c->want - c->len);

            if (!ep_out_put(s, 0, c->data + c->len, n, EPINT_XFERCOMPL)) {
                *failed = true; s->hs = H_IDLE; return true;
            }
            c->len += n;
            if (c->len >= c->want) {
                s->hs = H_STATUS_IN;
            }
        }
        return false;
    case H_STATUS_IN:
        /* DDMA control writes arm the IN status ZLP only after the core
         * reports the host's first status IN token (STSPHSERCVD on OUT0).
         * Report it once even when IN0 is not yet enabled. Buffer DMA and
         * two-stage requests use the driver's existing completion path.
         */
        if (descriptor_dma(s) && !c->in && c->want && !c->status_token) {
            c->status_token = true;
            *R(s, DOEPINT(0)) |= EPINT_STATUS;
            usb_update(s);
            return false;
        }
        if (ep_stalled(s, DIEPCTL(0))) {
            *failed = true;
            s->hs = H_IDLE;
            return true;
        }
        if (!ep_ready(s, DIEPCTL(0))) {
            return false;
        }
        {
            uint8_t dummy[64];

            if (ep_in_take(s, 0, dummy, sizeof(dummy)) < 0) {
                *failed = true; s->hs = H_IDLE; return true;
            }
        }
        s->hs = H_IDLE;
        return true;
    case H_STATUS_OUT:
        if (!ep_ready(s, DOEPCTL(0)) ||
            tsiz_size(s, 0, false) != 0) {
            return false;
        }
        if (!ep_out_put(s, 0, NULL, 0, EPINT_XFERCOMPL)) { *failed = true; }
        s->hs = H_IDLE;
        return true;
    default:
        return false;
    }
}

/* RNDIS */

#define RNDIS_PACKET_MSG        1
#define RNDIS_PACKET_HEADER_LEN 44
#define RNDIS_INITIALIZE_MSG    2
#define RNDIS_QUERY_MSG         4
#define RNDIS_SET_MSG           5
#define OID_802_3_PERM_ADDR     0x01010101
#define OID_GEN_PACKET_FILTER   0x0001010e

static int rndis_msg(X2000Usb *s, uint8_t *m, uint32_t type, uint32_t oid,
                     const void *info, int info_len)
{
    int len = type == RNDIS_INITIALIZE_MSG ? 24 : 28 + info_len;

    memset(m, 0, len);
    stl_le_p(m, type);
    stl_le_p(m + 4, len);
    stl_le_p(m + 8, ++s->rndis_reqid);
    if (type == RNDIS_INITIALIZE_MSG) {
        stl_le_p(m + 12, 1);            /* major version */
        stl_le_p(m + 16, 0);
        stl_le_p(m + 20, RNDIS_MAX);       /* max transfer size */
    } else {
        stl_le_p(m + 12, oid);
        stl_le_p(m + 16, info_len);
        stl_le_p(m + 20, info_len ? 20 : 0);    /* offset from byte 8 */
        if (info_len) {
            memcpy(m + 28, info, info_len);
        }
    }
    return len;
}

/* A malformed gadget response ends this host session until reconnect. */
static void host_abort(X2000Usb *s, const char *reason)
{
    qemu_log_mask(LOG_GUEST_ERROR, "x2000-usb: %s\n", reason);
    s->rndis_up = false;
    s->bulk_in_len = 0;
    s->step = 12;
    s->hs = H_IDLE;
}

/* Parse the configuration descriptor for the RNDIS endpoints. */
static bool parse_config(X2000Usb *s)
{
    int iface_class = -1;

    s->ep_bulk_in = s->ep_bulk_out = s->ep_intr = -1;
    for (int i = 0; i < s->config_len; i += s->config[i]) {
        uint8_t *d = s->config + i;

        if (s->config_len - i < 2 || d[0] < 2 ||
            d[0] > s->config_len - i) {
            return false;
        }
        if (d[1] == 4) {                        /* interface */
            if (d[0] < 9) {
                return false;
            }
            iface_class = d[5];
        } else if (d[1] == 5) {                 /* endpoint */
            if (d[0] < 7) {
                return false;
            }
            int ep = d[2] & 0xf, in = d[2] & 0x80, type = d[3] & 3;

            if (type == 3 && in) {
                s->ep_intr = ep;
            } else if (type == 2 && iface_class == 0x0a) {
                if (in) {
                    s->ep_bulk_in = ep;
                } else {
                    s->ep_bulk_out = ep;
                }
            }
        }
    }
    return s->ep_bulk_in > 0 && s->ep_bulk_out > 0;
}

/*
 * The host script: each step issues one control transfer when the previous
 * one has finished. Returns false when there is nothing more to issue.
 */
static bool host_next(X2000Usb *s)
{
    uint8_t m[64];
    uint32_t filter = cpu_to_le32(0x0f);

    switch (s->step++) {
    case 0:     /* GET_DESCRIPTOR device */
        ctrl_start(s, 0x80, 6, 0x0100, 0, NULL, 18);
        return true;
    case 1:     /* SET_ADDRESS 1 */
        ctrl_start(s, 0x00, 5, 1, 0, NULL, 0);
        return true;
    case 2:     /* GET_DESCRIPTOR configuration, header */
        ctrl_start(s, 0x80, 6, 0x0200, 0, NULL, 9);
        return true;
    case 3:     /* full configuration */
        if (s->ctrl.len < 9 || s->ctrl.data[0] != 9 ||
            s->ctrl.data[1] != 2 || lduw_le_p(s->ctrl.data + 2) < 9 ||
            lduw_le_p(s->ctrl.data + 2) > sizeof(s->config)) {
            host_abort(s, "invalid or oversized configuration header");
            return false;
        }
        ctrl_start(s, 0x80, 6, 0x0200, 0, NULL,
                   MIN(lduw_le_p(s->ctrl.data + 2), sizeof(s->config)));
        return true;
    case 4:     /* SET_CONFIGURATION 1 */
        if (s->ctrl.len != s->ctrl.want ||
            s->ctrl.len > sizeof(s->config)) {
            host_abort(s, "invalid configuration response length");
            return false;
        }
        memcpy(s->config, s->ctrl.data, s->ctrl.len);
        s->config_len = s->ctrl.len;
        if (!parse_config(s)) {
            host_abort(s, "invalid configuration or no RNDIS data endpoints");
            return false;
        }
        ctrl_start(s, 0x00, 9, 1, 0, NULL, 0);
        return true;
    case 5:     /* SEND_ENCAPSULATED_COMMAND: INITIALIZE */
        ctrl_start(s, 0x21, 0, 0, 0, m,
                   rndis_msg(s, m, RNDIS_INITIALIZE_MSG, 0, NULL, 0));
        return true;
    case 7:     /* QUERY permanent address */
        ctrl_start(s, 0x21, 0, 0, 0, m,
                   rndis_msg(s, m, RNDIS_QUERY_MSG, OID_802_3_PERM_ADDR,
                             NULL, 0));
        return true;
    case 9:     /* SET packet filter: directed, multicast, all, broadcast */
        ctrl_start(s, 0x21, 0, 0, 0, m,
                   rndis_msg(s, m, RNDIS_SET_MSG, OID_GEN_PACKET_FILTER,
                             &filter, 4));
        return true;
    case 6: case 8: case 10:    /* GET_ENCAPSULATED_RESPONSE */
        ctrl_start(s, 0xa1, 1, 0, 0, NULL, 0x400);
        return true;
    case 11:
        /* Response to QUERY: InformationBuffer at 8 + offset. */
        s->rndis_up = true;
        DPRINTF("rndis up: bulk in %d out %d intr %d\n", s->ep_bulk_in,
                s->ep_bulk_out, s->ep_intr);
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
        return false;
    default:
        s->step = 12;
        return false;
    }
}

static void host_control_done(X2000Usb *s)
{
    CtrlXfer *c = &s->ctrl;

    if (s->step == 9) {                       /* QUERY response */
        if (c->len < 24) {
            host_abort(s, "short RNDIS address response");
            return;
        }
        uint32_t off = ldl_le_p(c->data + 20), len = ldl_le_p(c->data + 16);
        uint32_t total = ldl_le_p(c->data + 4);

        if (ldl_le_p(c->data) != (RNDIS_QUERY_MSG | 0x80000000u) ||
            ldl_le_p(c->data + 12) || total < 24 || total > c->len ||
            off < 16 || off > total - 8 || len < 6 || len > total - 8 - off) {
            host_abort(s, "invalid RNDIS address response bounds");
            return;
        }
        memcpy(s->mac, c->data + 8 + off, 6);
    }
}

/* Bulk traffic */

static void bulk_in_process(X2000Usb *s)
{
    int pos = 0;

    while (pos < s->bulk_in_len) {
        uint8_t *m = s->bulk_in + pos;
        int remaining = s->bulk_in_len - pos;
        bool padding = true;

        /* RNDIS permits zero padding after the final message. */
        for (int i = 0; i < remaining; i++) {
            if (m[i]) {
                padding = false;
                break;
            }
        }
        if (padding) {
            break;
        }
        if (remaining < 8) {
            host_abort(s, "truncated RNDIS header");
            return;
        }
        uint32_t type = ldl_le_p(m), len = ldl_le_p(m + 4);

        if (len < 8 || len > RNDIS_MAX) {
            host_abort(s, "invalid RNDIS message length");
            return;
        }
        if (len > remaining || type != RNDIS_PACKET_MSG ||
            len < RNDIS_PACKET_HEADER_LEN) {
            host_abort(s, "invalid or truncated RNDIS data message");
            return;
        }
        {
            uint32_t off = ldl_le_p(m + 8), dlen = ldl_le_p(m + 12);

            if (off < 36 || off > len - 8 || dlen > len - 8 - off) {
                host_abort(s, "invalid RNDIS packet bounds");
                return;
            }
            qemu_send_packet(qemu_get_queue(s->nic), m + 8 + off, dlen);
            s->frames_out++;
            x2000_radio_packet(true, dlen);
        }
        pos += len;
    }
    s->bulk_in_len = 0;
}

static void host_bulk(X2000Usb *s)
{
    /* Device -> host frames. */
    if (s->ep_bulk_in > 0 && ep_ready(s, DIEPCTL(s->ep_bulk_in))) {
        int size = tsiz_size(s, s->ep_bulk_in, true);

        DPRINTF("bulk in ep%d size %d\n", s->ep_bulk_in, size);

        if (size > RNDIS_MAX - s->bulk_in_len) {
            host_abort(s, "RNDIS transfer exceeds advertised host limit");
            return;
        }
        s->bulk_in = g_realloc(s->bulk_in, s->bulk_in_len + size + 1);
        int got = ep_in_take(s, s->ep_bulk_in,
                             s->bulk_in + s->bulk_in_len, size);
        if (got < 0) { host_abort(s, "RNDIS IN DMA error"); return; }
        s->bulk_in_len += got;
        if (size == 0 || size % 512 || s->bulk_in_len == RNDIS_MAX) {
            bulk_in_process(s);
            if (!s->rndis_up) {
                return;
            }
        }
    }
    /* Notifications: read and drop; responses are fetched anyway. */
    if (s->ep_intr > 0 && ep_ready(s, DIEPCTL(s->ep_intr))) {
        uint8_t n[16];

        ep_in_take(s, s->ep_intr, n, sizeof(n));
    }
    /* Host -> device frames. */
    if (s->ep_bulk_out > 0 && !g_queue_is_empty(&s->rxq) &&
        ep_ready(s, DOEPCTL(s->ep_bulk_out))) {
        GByteArray *m = g_queue_pop_head(&s->rxq);

        DPRINTF("bulk out ep%d len %d room %d\n", s->ep_bulk_out, m->len,
                tsiz_size(s, s->ep_bulk_out, false));

        bool complete = descriptor_dma(s) ||
                        tsiz_size(s, s->ep_bulk_out, false) >= m->len;
        bool sent = ep_out_put(s, s->ep_bulk_out, m->data, m->len,
                                EPINT_XFERCOMPL);
        if (sent && complete) {
            x2000_radio_packet(false, m->len - RNDIS_PACKET_HEADER_LEN);
        }
        g_byte_array_unref(m);
        if (!sent) { host_abort(s, "RNDIS OUT DMA error"); return; }
        s->frames_in++;
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void host_tick(void *opaque)
{
    X2000Usb *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool connected = s->plugged && !(*R(s, DCTL) & 2);
    bool more = false;

    /*
     * A stopped PHY/controller clock cannot issue host-visible DMA.
     * The internal test host pauses here; this is not wire timeout modeling.
     */
    if (!x2000_cpm_usb_enabled()) {
        return;
    }
    if (!connected) {
        if (s->hs != H_DETACHED) {
            s->hs = H_DETACHED;
            s->rndis_up = false;
            s->bulk_in_len = 0;
            while (!g_queue_is_empty(&s->rxq)) {
                g_byte_array_unref(g_queue_pop_head(&s->rxq));
            }
            *R(s, GINTSTS) |= GINT_DISCONN;
            usb_update(s);
        }
        return;
    }
    switch (s->hs) {
    case H_DETACHED:
        s->hs = H_RESET;
        s->state_until = now + 10 * SCALE_MS;
        s->step = 0;
        *R(s, GINTSTS) |= GINT_USBRST;
        usb_update(s);
        more = true;
        break;
    case H_RESET:
        if (now < s->state_until) {
            more = true;
            break;
        }
        *R(s, GINTSTS) |= GINT_ENUMDONE;
        *R(s, DSTS) = 0;                /* high speed */
        /* USB 2.0 section 9.2.6.2: host allows 10 ms reset recovery. */
        s->hs = H_RECOVERY;
        s->state_until = now + 10 * SCALE_MS;
        usb_update(s);
        more = true;
        break;
    case H_RECOVERY:
        if (now >= s->state_until) {
            s->hs = H_IDLE;
        }
        more = true;
        break;
    case H_IDLE:
        more = host_next(s);
        break;
    default: {
        bool failed;

        if (ctrl_run(s, &failed)) {
            if (failed) {
                qemu_log_mask(LOG_GUEST_ERROR, "x2000-usb: control request "
                              "%02x/%02x stalled\n", s->ctrl.setup[0],
                              s->ctrl.setup[1]);
            } else {
                host_control_done(s);
                if (s->step == 2) {
                    /* USB 2.0 section 9.2.6.3: SET_ADDRESS recovery. */
                    s->hs = H_RECOVERY;
                    s->state_until = now + 2 * SCALE_MS;
                }
            }
        }
        more = true;
    }
    }
    if (s->rndis_up) {
        host_bulk(s);
        more |= !g_queue_is_empty(&s->rxq) || s->hs != H_IDLE;
    }
    /* Keep polling while connected so primed endpoints are serviced. */
    timer_mod(&s->tick, now + (more ? TICK_NS : SCALE_MS));
}

/* Network backend */

static bool usb_can_receive(NetClientState *nc)
{
    X2000Usb *s = qemu_get_nic_opaque(nc);

    return s->rndis_up && g_queue_get_length(&s->rxq) < RXQ_MAX;
}

static ssize_t usb_receive(NetClientState *nc, const uint8_t *buf, size_t len)
{
    X2000Usb *s = qemu_get_nic_opaque(nc);
    GByteArray *m;
    uint8_t hdr[RNDIS_PACKET_HEADER_LEN] = { 0 };

    if (!usb_can_receive(nc)) {
        return 0;
    }
    stl_le_p(hdr, RNDIS_PACKET_MSG);
    stl_le_p(hdr + 4, sizeof(hdr) + len);
    stl_le_p(hdr + 8, sizeof(hdr) - 8);         /* data offset from byte 8 */
    stl_le_p(hdr + 12, len);
    m = g_byte_array_sized_new(sizeof(hdr) + len);
    g_byte_array_append(m, hdr, sizeof(hdr));
    g_byte_array_append(m, buf, len);
    g_queue_push_tail(&s->rxq, m);
    kick(s);
    return len;
}

static NetClientInfo usb_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = usb_can_receive,
    .receive = usb_receive,
};

/* Registers */

static uint64_t usb_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Usb *s = opaque;

    switch (off) {
    case GOTGCTL:
        /* B-device; debounce done; session valid while plugged. */
        return (*R(s, off) & 0xffff) | (1 << 16) | (1 << 17) |
               (s->plugged ? (1 << 18) | (1 << 19) : 0);
    case GRSTCTL:
        return (*R(s, off) & ~0x31u) | (1u << 31);
    case GINTSTS:
        return gintsts(s);
    case GNPTXSTS:
        return 0x00080400;
    case GSNPSID:
        return 0x4f54300a; /* physically cached core3.00a */
    case GHWCFG1:
        return 0;
    case GHWCFG2:
        return 0x228fe050; /* internal DMA, 8 device EPs, 16 host channels */
    case GHWCFG3:
        return 0x0df800e8;
    case GHWCFG4:
        return 0x5ff08020; /* non-isoc device DDMA implemented below */
    case DSTS:
        return *R(s, off);
    case DAINT:
        return daint(s);
    }
    if (off >= 0x900 && off < 0xd00 && (off & 0x1f) == 0x18) {
        return 0x400;                           /* TX FIFO space, words */
    }
    return off < sizeof(s->reg) ? *R(s, off) : 0;
}

static void epctl_write(X2000Usb *s, hwaddr off, uint32_t v, bool in, int n)
{
    uint32_t c = *R(s, off);

    if (v & EPCTL_SNAK) {
        c |= EPCTL_NAKSTS;
    }
    if (v & EPCTL_CNAK) {
        c &= ~EPCTL_NAKSTS;
    }
    c = (c & (EPCTL_EPENA | EPCTL_NAKSTS)) |
        (v & ~(EPCTL_EPENA | EPCTL_EPDIS | EPCTL_SETD0PID | EPCTL_SETD1PID |
               EPCTL_SNAK | EPCTL_CNAK | EPCTL_NAKSTS));
    if (v & EPCTL_EPENA) {
        c |= EPCTL_EPENA;
    }
    if ((v & EPCTL_EPDIS) && (c & EPCTL_EPENA)) {
        c &= ~EPCTL_EPENA;
        memset(&s->ddma[in][n], 0, sizeof(s->ddma[in][n]));
        *R(s, in ? DIEPINT(n) : DOEPINT(n)) |= EPINT_EPDISBLD;
    }
    *R(s, off) = c;
}

static void usb_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Usb *s = opaque;

    if (off >= sizeof(s->reg)) {
        return;
    }
    switch (off) {
    case GOTGINT:
        *R(s, off) &= ~v;
        break;
    case GINTSTS:
        *R(s, off) &= ~(v & ~GINT_RO);
        break;
    case GRSTCTL:
        *R(s, off) = v & ~0x31u;                /* resets finish at once */
        break;
    case DCTL: {
        uint32_t status = *R(s, DCTL) & (DCTL_GNPINNAKSTS | DCTL_GOUTNAKSTS);

        /*
         * Transfers are atomic in this model, so NAK becomes effective
         * immediately. Command bits self-clear; status bits are read-only.
         */
        if (v & DCTL_SGNPINNAK) {
            status |= DCTL_GNPINNAKSTS;
        }
        if (v & DCTL_SGOUTNAK) {
            status |= DCTL_GOUTNAKSTS;
        }
        if (v & DCTL_CGNPINNAK) {
            status &= ~DCTL_GNPINNAKSTS;
        }
        if (v & DCTL_CGOUTNAK) {
            status &= ~DCTL_GOUTNAKSTS;
        }
        *R(s, DCTL) = status | (v & ~(DCTL_GNPINNAKSTS | DCTL_GOUTNAKSTS |
                                      DCTL_SGNPINNAK | DCTL_CGNPINNAK |
                                      DCTL_SGOUTNAK | DCTL_CGOUTNAK));
        kick(s);
        break;
    }
    case DAINT:
        break;
    default:
        if (off >= 0x900 && off < 0xd00) {
            bool in = off < 0xb00;
            int n = (off - (in ? 0x900 : 0xb00)) >> 5;

            switch (off & 0x1f) {
            case 0x00:
                epctl_write(s, off, v, in, n);
                kick(s);
                break;
            case 0x14:
                memset(&s->ddma[in][n], 0, sizeof(s->ddma[in][n]));
                *R(s, off) = v;
                break;
            case 0x08:
                *R(s, off) &= ~v;
                break;
            default:
                *R(s, off) = v;
            }
        } else {
            *R(s, off) = v;
        }
    }
    usb_update(s);
}

static const MemoryRegionOps usb_ops = {
    .read = usb_read,
    .write = usb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void usb_reset(void *opaque)
{
    X2000Usb *s = opaque;

    memset(s->reg, 0, sizeof(s->reg));
    memset(s->ddma, 0, sizeof(s->ddma));
    *R(s, DCTL) = 2;                            /* soft disconnect */
    *R(s, GINTSTS) = 0x04000020;                /* TX FIFOs empty */
    /*
     * FIFO sizes out of reset; the driver takes them as the maximum each
     * FIFO may be given. Total cached FIFO depth3576 (GHWCFG3).
     * Per-FIFO reset allocation below remains synthetic, not observed silicon.
     */
    *R(s, 0x024) = 774;                         /* GRXFSIZ */
    *R(s, 0x028) = 0x0100 << 16 | 774;          /* GNPTXFSIZ */
    for (int n = 1; n < NEP; n++) {
        *R(s, 0x100 + 4 * n) = 0x0300 << 16;    /* DPTXFSIZn */
    }
    s->hs = H_DETACHED;
    s->rndis_up = false;
    s->bulk_in_len = 0;
    while (!g_queue_is_empty(&s->rxq)) {
        g_byte_array_unref(g_queue_pop_head(&s->rxq));
    }
    usb_update(s);
    timer_mod(&s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
}

/*
 * CPM SRBC reset is independent of cable attachment. PHY register storage
 * follows vendor accesses; analog settling and PLL behavior are not modeled.
 */
void x2000_usb_clock_update(void)
{
    X2000Usb *s = the_usb;
    bool reset;

    if (!s) {
        x2000_usb_host_clock_update();
        return;
    }
    reset = x2000_cpm_usb_reset();
    if (reset && !s->core_reset) {
        usb_reset(s);
    }
    s->core_reset = reset;
    kick(s);
}

static uint64_t phy_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Usb *s = opaque;

    return s->phy_reg[off >> 2];
}

static void phy_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Usb *s = opaque;

    s->phy_reg[off >> 2] = v;
}

static const MemoryRegionOps phy_ops = {
    .read = phy_read,
    .write = phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void usb_system_reset(void *opaque)
{
    X2000Usb *s = opaque;

    memset(s->phy_reg, 0, sizeof(s->phy_reg));
    s->core_reset = false;
    usb_reset(s);
}

void x2000_usb_plug(bool plugged)
{
    X2000Usb *s = the_usb;

    external_cable = plugged;
    if (!s) { return; }
    if (plugged != s->plugged) {
        s->plugged = plugged;
        *R(s, GOTGINT) |= plugged ? 0 : (1 << 2);      /* session end */
        *R(s, GINTSTS) |= plugged ? GINT_SESSREQ : 0;
        usb_update(s);
        kick(s);
    }
}

bool x2000_usb_cable_present(void)
{
    return external_cable;
}

void x2000_usb_stats(GString *out)
{
    X2000Usb *s = the_usb;
    if (!s) {
        g_string_append_printf(out, "plugged=%d state=host-fixture clock=%d",
                               external_cable, x2000_cpm_usb_enabled());
        return;
    }

    g_string_append_printf(out, "plugged=%d state=%d rndis=%d mac=%02x:%02x:"
                           "%02x:%02x:%02x:%02x frames_to_guest=%" PRIu64
                           " frames_from_guest=%" PRIu64, s->plugged, s->hs,
                           s->rndis_up, s->mac[0], s->mac[1], s->mac[2],
                           s->mac[3], s->mac[4], s->mac[5], s->frames_in,
                           s->frames_out);
    g_string_append_printf(out, " step=%d rx_queue=%u clock=%d ctrl=%02x/%02x"
                           " bulk_in=%d bulk_out=%d", s->step,
                           g_queue_get_length(&s->rxq), x2000_cpm_usb_enabled(),
                           s->ctrl.setup[0], s->ctrl.setup[1],
                           s->ep_bulk_in, s->ep_bulk_out);
}

void x2000_usb_create(MemoryRegion *sysmem, qemu_irq irq)
{
    X2000Usb *s = the_usb = g_new0(X2000Usb, 1);
    usb_debug = getenv("X2000_USB_DEBUG");
    NICInfo *nd = qemu_find_nic_info("x2000-usb-rndis", true, NULL);

    s->irq = irq;
    g_queue_init(&s->rxq);
    timer_init_ns(&s->tick, QEMU_CLOCK_VIRTUAL, host_tick, s);
    if (nd) {
        nd->instantiated = 1;
        s->conf.macaddr = nd->macaddr;
        s->conf.peers.ncs[0] = nd->netdev;
        s->conf.peers.queues = 1;
        s->plugged = true;          /* a network was asked for */
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    external_cable = s->plugged;
    s->nic = qemu_new_nic(&usb_net_info, &s->conf, "x2000-usb-rndis",
                          "usb", &s->guard, s);
    qemu_register_reset(usb_system_reset, s);
    usb_system_reset(s);
    memory_region_init_io(&s->mr, NULL, &usb_ops, s, "x2000.usb", 0x40000);
    memory_region_add_subregion(sysmem, 0x13500000, &s->mr);
    memory_region_init_io(&s->phy_mr, NULL, &phy_ops, s,
                          "x2000.usb-phy", 0x110);
    memory_region_add_subregion(sysmem, 0x10078000, &s->phy_mr);
}
