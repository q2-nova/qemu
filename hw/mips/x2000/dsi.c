/*
 * X2000 Synopsys DSI host at 0x10075000 and PHY at 0x10077000.
 * Register addresses and packet path: stock soc_fb.ko dsi_write_cmd,
 * dsi_write_gen_data, jz_dsi_video_init and jzfb_blank; SDK jz_mipi_dsi.
 *
 * Commands complete synchronously. FIFO/PLL timing and the analog link are
 * not simulated. The panel tracks DCS sleep/display state and a digest of
 * every command, so tests can compare mainline initialization with stock.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "x2000.h"

typedef struct {
    MemoryRegion host, phy;
    uint32_t reg[0x200 / 4], phyreg[0x100 / 4];
    uint8_t payload[4096];
    unsigned used, commands, errors;
    bool asleep, display, reset_asserted;
    int pw_panel;
    GChecksum *digest;
} X2000Dsi;

static X2000Dsi *the_dsi;

static void panel_power(X2000Dsi *s)
{
    if (s->reset_asserted || s->asleep) {
        x2000_power_set(s->pw_panel, "off", 0);
    } else if (s->display) {
        x2000_power_set(s->pw_panel, "on", x2000_power_param("panel_ma"));
    } else {
        x2000_power_set(s->pw_panel, "blank",
                        x2000_power_param("panel_blank_ma"));
    }
}

void x2000_dsi_panel_reset(int level)
{
    X2000Dsi *s = the_dsi;

    s->reset_asserted = !level;
    if (s->reset_asserted) {
        s->asleep = true;
        s->display = false;
    }
    panel_power(s);
}

static uint64_t dsi_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Dsi *s = opaque;

    switch (off) {
    case 0: return 0x31333000; /* pre-1.31 timing layout used by stock */
    case 0x74: return 0x15;  /* command/payload write empty, read empty */
    case 0xb0: return (s->reg[0xa0 / 4] & 7) == 7 ? 0x95 : 0;
    }
    return s->reg[off / 4];
}

static void dsi_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    X2000Dsi *s = opaque;
    uint32_t v = value;

    if (off == 0x70) {
        if (s->used + 4 <= sizeof(s->payload)) {
            stl_le_p(s->payload + s->used, v);
            s->used += 4;
        } else {
            s->errors++;
        }
    } else if (off == 0x6c) {
        unsigned type = v & 0x3f, len;
        uint8_t small[2] = { v >> 8, v >> 16 }, header[3];
        const uint8_t *data = small;

        if (type == 0x39 || type == 0x29) {
            len = (v >> 8) & 0xffff;
            data = s->payload;
            if (len > s->used) {
                s->errors++;
                s->used = 0;
                return;
            }
        } else if (type == 0x05 || type == 0x15) {
            len = type == 0x05 ? 1 : 2;
        } else {
            s->errors++;
            s->used = 0;
            return;
        }
        header[0] = type;
        stw_le_p(header + 1, len);
        g_checksum_update(s->digest, header, 3);
        g_checksum_update(s->digest, data, len);
        s->commands++;
        if (len && type != 0x29 && !s->reset_asserted) {
            switch (data[0]) {
            case 0x01: s->asleep = true; s->display = false; break;
            case 0x10: s->asleep = true; break;
            case 0x11: s->asleep = false; break;
            case 0x28: s->display = false; break;
            case 0x29: s->display = true; break;
            }
            panel_power(s);
        }
        s->used = 0;
    }
    s->reg[off / 4] = v;
}

static uint64_t phy_read(void *opaque, hwaddr off, unsigned size)
{
    return ((X2000Dsi *)opaque)->phyreg[off / 4];
}

static void phy_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    ((X2000Dsi *)opaque)->phyreg[off / 4] = v;
}

static const MemoryRegionOps dsi_ops = {
    .read = dsi_read, .write = dsi_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps phy_ops = {
    .read = phy_read, .write = phy_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void x2000_dsi_stats(GString *out)
{
    X2000Dsi *s = the_dsi;
    GChecksum *copy = g_checksum_copy(s->digest);

    g_string_append_printf(out,
        "{\"commands\":%u,\"errors\":%u,\"asleep\":%s,\"display\":%s,"
        "\"pll\":%u,\"sha256\":\"%s\"}", s->commands, s->errors,
        s->asleep ? "true" : "false", s->display ? "true" : "false",
        s->phyreg[0x64 / 4], g_checksum_get_string(copy));
    g_checksum_free(copy);
}

static void dsi_reset(void *opaque)
{
    X2000Dsi *s = opaque;

    memset(s->reg, 0, sizeof(s->reg));
    memset(s->phyreg, 0, sizeof(s->phyreg));
    s->used = s->commands = s->errors = 0;
    s->asleep = true;
    s->display = false;
    s->reset_asserted = false;
    panel_power(s);
    g_checksum_reset(s->digest);
}

void x2000_dsi_create(MemoryRegion *sysmem)
{
    X2000Dsi *s = g_new0(X2000Dsi, 1);

    the_dsi = s;
    s->pw_panel = x2000_power_component("panel", "off", 0);
    s->digest = g_checksum_new(G_CHECKSUM_SHA256);
    memory_region_init_io(&s->host, NULL, &dsi_ops, s, "x2000.dsi", 0x200);
    memory_region_add_subregion(sysmem, 0x10075000, &s->host);
    memory_region_init_io(&s->phy, NULL, &phy_ops, s, "x2000.dsi-phy", 0x100);
    memory_region_add_subregion(sysmem, 0x10077000, &s->phy);
    qemu_register_reset(dsi_reset, s);
    dsi_reset(s);
}
