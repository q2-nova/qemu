/* Experimental Q2 DWC2 host component fixture, not board role/VBUS emulation.
 * Reuses the pinned Synopsys host implementation at the Q2's actual base/IRQ
 * and guarded system DMA address space. Normal Q2 remains peripheral by default.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/usb/hcd-dwc2.h"
#include "system/reset.h"
#include "x2000.h"

typedef struct {
    DWC2State *core;
    bool reset;
    MemoryRegion phy;
    uint32_t phy_reg[0x110 / 4];
} Q2HostFixture;
static Q2HostFixture *the_host;

static bool host_clock(void *opaque)
{
    return x2000_cpm_usb_enabled();
}
static uint64_t host_phy_read(void *opaque, hwaddr off, unsigned size)
{
    Q2HostFixture *s = opaque;
    return s->phy_reg[off >> 2];
}
static void host_phy_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Q2HostFixture *s = opaque;
    s->phy_reg[off >> 2] = value;
}
static const MemoryRegionOps host_phy_ops = {
    .read = host_phy_read, .write = host_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};
void x2000_usb_host_clock_update(void)
{
    Q2HostFixture *s = the_host;
    if (!s) { return; }
    bool reset = x2000_cpm_usb_reset();
    if (reset && !s->reset) { device_cold_reset(DEVICE(s->core)); }
    s->reset = reset;
    dwc2_clock_update(s->core);
}
void x2000_usb_host_fixture_create(MemoryRegion *sysmem, qemu_irq irq, bool legacy)
{
    Q2HostFixture *s = the_host = g_new0(Q2HostFixture, 1);
    DeviceState *dev = qdev_new(TYPE_DWC2_USB);
    if (!legacy) {
        qdev_prop_set_uint32(dev, "channels", 16);
        qdev_prop_set_bit(dev, "q2-core", true);
    }
    object_property_add_const_link(OBJECT(dev), "dma-mr", OBJECT(sysmem));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    s->core = DWC2_USB(dev);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x13500000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, irq);
    if (!legacy) { dwc2_set_clock_gate(s->core, host_clock, s); }
    memory_region_init_io(&s->phy, NULL, &host_phy_ops, s,
                          "x2000.usb-host-fixture-phy", 0x110);
    memory_region_add_subregion(sysmem, 0x10078000, &s->phy);
}
