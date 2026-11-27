/* Deterministic generated USB device for controller ownership fault tests.
 * Explicit -device usb-q2-async-fixture only; never an automatically attached
 * DAC, a physical device model, or proof of audio formats/isochronous timing.
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/qdev-properties.h"
#include "hw/usb.h"
#include "hw/usb/desc.h"
#include "migration/vmstate.h"

#define TYPE_Q2_ASYNC_USB "usb-q2-async-fixture"
OBJECT_DECLARE_SIMPLE_TYPE(Q2AsyncUsb, Q2_ASYNC_USB)
struct Q2AsyncUsb {
    USBDevice parent_obj;
    QEMUTimer *timer;
    USBPacket *pending;
    uint32_t delay_ms;
    uint64_t submitted, completed, canceled, resets, received_checksum;
};

static const USBDescStrings fixture_strings = {
    [1] = "Generated controller fixture",
    [2] = "Virtual-clock asynchronous bulk endpoints",
    [3] = "generated-only",
};
static const USBDescDevice fixture_device = {
    .bcdUSB = 0x0110, .bMaxPacketSize0 = 64, .bNumConfigurations = 1,
    .confs = (USBDescConfig[]) {{
        .bNumInterfaces = 1, .bConfigurationValue = 1,
        .bmAttributes = USB_CFG_ATT_ONE | USB_CFG_ATT_SELFPOWER,
        .nif = 1, .ifs = (USBDescIface[]) {{
            .bInterfaceNumber = 0, .bNumEndpoints = 2,
            .bInterfaceClass = USB_CLASS_VENDOR_SPEC,
            .eps = (USBDescEndpoint[]) {
                { .bEndpointAddress = 0x81, .bmAttributes = USB_ENDPOINT_XFER_BULK,
                  .wMaxPacketSize = 64 },
                { .bEndpointAddress = 0x01, .bmAttributes = USB_ENDPOINT_XFER_BULK,
                  .wMaxPacketSize = 64 },
            },
        }},
    }},
};
static const USBDesc fixture_descriptor = {
    .id = { .idVendor = 0xffff, .idProduct = 1, .bcdDevice = 1,
            .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3 },
    .full = &fixture_device, .str = fixture_strings,
};
static void fixture_complete(void *opaque)
{
    Q2AsyncUsb *s = opaque;
    USBPacket *p = s->pending;
    uint8_t data[512];
    g_assert(p);
    s->pending = NULL;
    size_t count = p->iov.size;
    if (count > sizeof(data)) {
        p->status = USB_RET_BABBLE;
    } else {
        if (p->pid == USB_TOKEN_IN) {
            for (size_t i = 0; i < count; i++) { data[i] = i ^ 0x5a; }
        }
        usb_packet_copy(p, data, count);
        if (p->pid == USB_TOKEN_OUT) {
            for (size_t i = 0; i < count; i++) { s->received_checksum += data[i]; }
        }
        p->status = USB_RET_SUCCESS;
    }
    s->completed++;
    usb_packet_complete(USB_DEVICE(s), p);
}
static void fixture_data(USBDevice *dev, USBPacket *p)
{
    Q2AsyncUsb *s = Q2_ASYNC_USB(dev);
    if (p->ep->nr != 1) { p->status = USB_RET_STALL; return; }
    if (s->pending) { p->status = USB_RET_NAK; return; }
    s->pending = p; s->submitted++;
    p->status = USB_RET_ASYNC;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)s->delay_ms * SCALE_MS);
}
static void fixture_cancel(USBDevice *dev, USBPacket *p)
{
    Q2AsyncUsb *s = Q2_ASYNC_USB(dev);
    g_assert(s->pending == p);
    s->pending = NULL; s->canceled++;
    timer_del(s->timer);
}
static void fixture_control(USBDevice *dev, USBPacket *p, int request,
                             int value, int index, int length, uint8_t *data)
{
    if (usb_desc_handle_control(dev, p, request, value, index, length, data) < 0) {
        p->status = USB_RET_STALL;
    }
}
static void fixture_reset(USBDevice *dev)
{
    Q2AsyncUsb *s = Q2_ASYNC_USB(dev);
    /* Controller must cancel outstanding packets before resetting the port. */
    g_assert(!s->pending);
    s->resets++;
}
static void fixture_realize(USBDevice *dev, Error **errp)
{
    Q2AsyncUsb *s = Q2_ASYNC_USB(dev);
    if (!s->delay_ms || s->delay_ms > 1000) {
        error_setg(errp, "fixture delay-ms must be1..1000"); return;
    }
    usb_desc_create_serial(dev); usb_desc_init(dev);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fixture_complete, s);
    object_property_add_uint64_ptr(OBJECT(dev), "submitted", &s->submitted, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(dev), "completed", &s->completed, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(dev), "canceled", &s->canceled, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(dev), "resets", &s->resets, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(dev), "received-checksum", &s->received_checksum, OBJ_PROP_FLAG_READ);
}
static void fixture_unrealize(USBDevice *dev)
{
    Q2AsyncUsb *s = Q2_ASYNC_USB(dev);
    g_assert(!s->pending);
    if (s->timer) { timer_del(s->timer); timer_free(s->timer); }
}
static const Property fixture_properties[] = {
    DEFINE_PROP_UINT32("delay-ms", Q2AsyncUsb, delay_ms, 10),
};
static const VMStateDescription fixture_vmstate = {
    .name = TYPE_Q2_ASYNC_USB, .unmigratable = 1,
};
static void fixture_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);
    device_class_set_props(dc, fixture_properties); dc->vmsd = &fixture_vmstate;
    uc->usb_desc = &fixture_descriptor; uc->product_desc = "Generated asynchronous USB fixture";
    uc->realize = fixture_realize; uc->unrealize = fixture_unrealize;
    uc->handle_control = fixture_control; uc->handle_data = fixture_data;
    uc->cancel_packet = fixture_cancel; uc->handle_reset = fixture_reset;
}
static const TypeInfo fixture_info = {
    .name = TYPE_Q2_ASYNC_USB, .parent = TYPE_USB_DEVICE,
    .instance_size = sizeof(Q2AsyncUsb), .class_init = fixture_class_init,
};
static void fixture_register(void) { type_register_static(&fixture_info); }
type_init(fixture_register)
