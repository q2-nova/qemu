/*
 * Ingenic X2000 SPI flash controller (SFC, 0x13440000) with a SPI NAND.
 *
 * Controller, from the stock kernel's ingenic_sfc_* / sfcnand_* drivers:
 *
 *   0x00 GLB0 (bit 6 OP_MODE: 1 = DMA)  0x2C TRAN_LEN   0x60 MEM_ADDR
 *   0x64 TRIG (bit 0 start, 1 stop, 2 flush FIFO)       0x68 SR
 *   0x6C SCR (write 1 to clear SR)      0x70 INTC (1 masks an SR bit)
 *   0x7C CMD_IDX: [5:0] first CDT entry, [30] write, [31] data phase
 *   0x80 COL_ADDR  0x84 ROW_ADDR  0x88 STA_ADDR0  0x8C STA_ADDR1
 *   0x90 DES_ADDR: physical address of the DMA descriptor chain
 *   0x800 CDT: 64 entries of 16 bytes   0x1000 FIFO (PIO mode)
 *
 * SR bits: 0 OVER, 1 UNDER, 2 RREQ, 3 TREQ, 4 END.
 *
 * CDT entry: word0 [31] LINK to next entry, [7:4] data-line mode, [3:0]
 * address source (0 COL, 1 ROW, 2 STA0, 3 STA1); word1 [31:26] address
 * bytes, [25] POLL (repeat until (byte & word3) == word2), [24] CMD_EN,
 * [22:17] dummy bits, [16] DATA_EN, [15:0] opcode.
 *
 * DMA descriptor: { next (phys), mem_addr (phys), len, link (1 = next) }.
 *
 * The default flash is a Dosilicon DS35Q2GA (MID 0xE5, DID 0x72), one of the
 * chips the stock driver knows: 2048 + 64 byte pages, 64 pages per block,
 * 2048 blocks. It is backed by `-drive if=mtd,format=raw` holding every
 * page followed by its OOB (2112 bytes per page); writes go back to it.
 * The q2 machine's nand-ds35q1ga option presents the Q2's DS35Q1GA (DID
 * 0x71, 1024 blocks, one plane) instead.
 * Flash operations use virtual-time completion; CDT polls wait for status.
 * Feature/protection behavior follows Dosilicon DS35X2GAXXX Rev.09.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/runstate.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "x2000.h"

#define SFC_GLB0        0x00
#define SFC_DEV_STA_EXP 0x08
#define SFC_DEV0_STA_RT 0x0c
#define SFC_DEV_STA_MSK 0x10
#define SFC_TRAN_CONF0(n) (0x14 + (n) * 4)
#define SFC_DEV_ADDR(n) (0x30 + (n) * 4)
#define SFC_TRAN_CONF1(n) (0x9c + (n) * 4)
#define GLB0_DES_EN     (1 << 15)
#define GLB0_CDT_EN     (1 << 14)
#define SFC_TRAN_LEN    0x2c
#define SFC_MEM_ADDR    0x60
#define SFC_TRIG        0x64
#define SFC_SR          0x68
#define SFC_SCR         0x6c
#define SFC_INTC        0x70
#define SFC_CMD_IDX     0x7c
#define SFC_COL_ADDR    0x80
#define SFC_ROW_ADDR    0x84
#define SFC_STA_ADDR0   0x88
#define SFC_STA_ADDR1   0x8c
#define SFC_DES_ADDR    0x90
#define SFC_CDT         0x800
#define SFC_FIFO        0x1000

#define SR_RREQ         (1 << 2)
#define SR_TREQ         (1 << 3)
#define SR_END          (1 << 4)

#define NAND_MID        0xe5
#define DS35Q1GA_DID    0x71
#define DS35Q2GA_DID    0x72
#define PAGE_DATA       2048
#define PAGE_OOB        64
#define PAGE_SIZE_RAW   (PAGE_DATA + PAGE_OOB)
#define PAGES_PER_BLOCK 64
#define NAND_PAGES      (2048 * PAGES_PER_BLOCK)

#define ST_OIP          (1 << 0)
#define ST_WEL          (1 << 1)
#define ST_EFAIL        (1 << 2)
#define ST_PFAIL        (1 << 3)
#define ST_ECC_MASK     (3 << 4)

typedef struct {
    MemoryRegion mr;
    qemu_irq irq;
    uint32_t reg[0x1000 / 4];
    uint32_t sr;

    /* Current transfer. */
    uint8_t *buf;
    uint32_t len, pos;
    bool pio_read, pio_write;
    bool write, dma, poll_waiting;
    unsigned chain_idx;
    QEMUTimer wire_timer;
    bool wire_pending, wire_ready, wire_data;
    uint64_t wire_hz, wire_cycles, wire_fraction;
    int64_t wire_last;

    /* SPI NAND. */
    BlockBackend *blk;
    uint8_t cache[PAGE_SIZE_RAW];
    uint8_t feature[256];
    QEMUTimer nand_timer;
    uint8_t pending_cmd;
    bool phase_mode;            /* GLB0.CDT_EN clear: TRAN_CONF phases */
    unsigned phases;
    uint32_t pending_row;
    unsigned pages;
    unsigned read_ecc_us;
    uint8_t id;
    /* Host fault fixtures survive resets; never guest registers. */
    uint8_t ecc_fault[NAND_PAGES];
    bool program_fault[NAND_PAGES];
    bool erase_fault[NAND_PAGES / PAGES_PER_BLOCK];
    int pw;
} X2000Sfc;

static X2000Sfc *flash;

static void sfc_continue(X2000Sfc *s);

static void sfc_update_irq(X2000Sfc *s)
{
    uint32_t sr = s->sr;

    if (s->pio_read && s->pos < s->len) {
        sr |= SR_RREQ;
    }
    if (s->pio_write && s->pos < s->len) {
        sr |= SR_TREQ;
    }
    qemu_set_irq(s->irq, sr & ~s->reg[SFC_INTC >> 2] & 0x1f);
}

static bool nand_read_page(X2000Sfc *s, uint32_t page)
{
    int64_t offset = (int64_t)page * PAGE_SIZE_RAW;
    int64_t available;

    memset(s->cache, 0xff, sizeof(s->cache));
    if (!s->blk) {
        return true;              /* configured as an erased, absent image */
    }
    available = blk_getlength(s->blk);
    if (available < 0) {
        return false;
    }
    if (offset >= available) {
        return true;              /* documented short-image erased tail */
    }
    if (blk_pread(s->blk, offset, MIN(PAGE_SIZE_RAW, available - offset),
                  s->cache, 0) < 0) {
        error_report("x2000-sfc: read of page %u failed", page);
        return false;
    }
    return true;
}

/*
 * BootROM model: copy `len` data bytes (OOB skipped) from linear NAND data
 * offset `off`. Used only by the machine's boot-source=nand reset path.
 */
bool x2000_sfc_boot_read(uint32_t off, void *buf, uint32_t len)
{
    uint8_t *out = buf;

    if (!flash) {
        return false;
    }
    while (len) {
        uint32_t page = off / PAGE_DATA, col = off % PAGE_DATA;
        uint32_t n = MIN(len, PAGE_DATA - col);

        if (page >= flash->pages || !nand_read_page(flash, page)) {
            return false;
        }
        memcpy(out, flash->cache + col, n);
        out += n;
        off += n;
        len -= n;
    }
    return true;
}

static bool nand_write_pages(X2000Sfc *s, uint32_t page, const uint8_t *data,
                             uint32_t npages)
{
    if (!s->blk || !blk_supports_write_perm(s->blk) ||
        page >= s->pages || npages > s->pages - page) {
        return false;
    }
    if (blk_pwrite(s->blk, (int64_t)page * PAGE_SIZE_RAW,
                   npages * PAGE_SIZE_RAW, data, 0) < 0) {
        error_report("x2000-sfc: write of page %u failed", page);
        return false;
    }
    return true;
}

/*
 * Block lock ranges are fractions of the device (DS35X2GAXXX Rev.09 and
 * DS35X1GAXXX Rev.03 Table 3.4), so they scale with the block count.
 */
static bool nand_locked(X2000Sfc *s, uint32_t page)
{
    unsigned bp = (s->feature[0xa0] >> 3) & 7;
    unsigned block = page / PAGES_PER_BLOCK;
    unsigned blocks = s->pages / PAGES_PER_BLOCK;
    bool invert = s->feature[0xa0] & 4;
    bool complement = s->feature[0xa0] & 2;
    unsigned count;
    bool locked;

    if (!bp || bp == 7) {
        return bp == 7;
    }
    /*
     * Table 3.4 explicitly names Block0 for BP=6,CMP=1, either INV.
     * Preserve that exceptional documented case rather than infer a half.
     */
    if (bp == 6 && complement) {
        return block == 0;
    }
    count = blocks >> (7 - bp);
    locked = invert ? block < count : block >= blocks - count;
    return locked != complement;
}

static void nand_program(X2000Sfc *s, uint32_t page)
{
    uint8_t old[PAGE_SIZE_RAW];

    if (!(s->feature[0xc0] & ST_WEL)) {
        return;
    }
    s->feature[0xc0] &= ~(ST_WEL | ST_PFAIL);
    /* OTP storage is not implemented; never alias it to the main array. */
    if (nand_locked(s, page) || (s->feature[0xb0] & 0x40) ||
        s->program_fault[page]) {
        s->feature[0xc0] |= ST_PFAIL;
        return;
    }
    memcpy(old, s->cache, sizeof(old));
    if (!nand_read_page(s, page)) {
        s->feature[0xc0] |= ST_PFAIL;
        memcpy(s->cache, old, sizeof(old));
        return;
    }
    for (int i = 0; i < PAGE_SIZE_RAW; i++) {
        s->cache[i] &= old[i];      /* programming only clears bits */
    }
    if (!nand_write_pages(s, page, s->cache, 1)) {
        s->feature[0xc0] |= ST_PFAIL;
    }
    memcpy(s->cache, old, sizeof(old));
}

static void nand_erase(X2000Sfc *s, uint32_t row)
{
    if (!(s->feature[0xc0] & ST_WEL)) {
        return;
    }
    s->feature[0xc0] &= ~(ST_WEL | ST_EFAIL);
    if (nand_locked(s, row) || (s->feature[0xb0] & 0x40) ||
        s->erase_fault[row / PAGES_PER_BLOCK]) {
        s->feature[0xc0] |= ST_EFAIL;
        return;
    }
    g_autofree uint8_t *ff = g_malloc(PAGES_PER_BLOCK * PAGE_SIZE_RAW);

    memset(ff, 0xff, PAGES_PER_BLOCK * PAGE_SIZE_RAW);
    if (!nand_write_pages(s, row & ~(PAGES_PER_BLOCK - 1), ff,
                          PAGES_PER_BLOCK)) {
        s->feature[0xc0] |= ST_EFAIL;
    }
}

/* The die may still be programming or erasing after SFC STOP/reset. A
 * concurrent status read shares its charge interval with the die operation. */
static void nand_power_update(X2000Sfc *s)
{
    const char *state;
    const char *parameter = "nand_ma";

    switch (s->pending_cmd) {
    case 0x13:
        state = "array_read";
        parameter = "nand_array_read_ma";
        break;
    case 0x10:
        state = "program";
        parameter = "nand_program_ma";
        break;
    case 0xd8:
        state = "erase";
        parameter = "nand_erase_ma";
        break;
    case 0xff:
        state = "reset";
        break;
    default:
        if (!(s->wire_pending && s->wire_hz)) {
            x2000_power_set(s->pw, "idle", x2000_power_param("nand_idle_ma"));
            return;
        }
        state = s->wire_data ? "transfer" : "command";
        parameter = s->wire_data ? "nand_transfer_ma" : "nand_command_ma";
        break;
    }
    double ma = x2000_power_param(parameter);

    x2000_power_set(s->pw, state, ma < 0 ? x2000_power_param("nand_ma") : ma);
}

static void nand_complete(void *opaque)
{
    X2000Sfc *s = opaque;

    s->feature[0xc0] &= ~ST_OIP;
    switch (s->pending_cmd) {
    case 0xff:
        s->feature[0xc0] = 0;
        break;
    case 0x13:
        s->feature[0xc0] &= ~ST_ECC_MASK;
        if (s->feature[0xb0] & 0x40) {
            memset(s->cache, 0xff, sizeof(s->cache));
            qemu_log_mask(LOG_UNIMP, "x2000-sfc: OTP/parameter-page read\n");
        } else if (!nand_read_page(s, s->pending_row)) {
            /* Backend I/O failure is uncorrectable, not valid zero data. */
            s->feature[0xc0] |= 2 << 4;
        } else {
            unsigned fault = s->ecc_fault[s->pending_row];
            bool ecc = s->feature[0xb0] & 0x10;

            /* Status/data injection, not a model of NAND parity storage. */
            if (ecc) {
                s->feature[0xc0] |= fault << 4;
            }
            if (fault == 2 || (fault == 1 && !ecc)) {
                s->cache[0] ^= fault == 1 ? 1 : 0x1f;
            }
        }
        break;
    case 0x10:
        nand_program(s, s->pending_row);
        break;
    case 0xd8:
        nand_erase(s, s->pending_row);
        break;
    }
    s->pending_cmd = 0;
    if (s->poll_waiting) {
        sfc_continue(s);
    }
    nand_power_update(s);
}

static void nand_begin(X2000Sfc *s, uint8_t cmd, uint32_t row, unsigned us)
{
    s->pending_cmd = cmd;
    s->pending_row = row & (s->pages - 1);
    s->feature[0xc0] |= ST_OIP;
    timer_mod(&s->nand_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + us * SCALE_US);
    nand_power_update(s);
}

/* One command; `data`/`len` is the data phase if this entry has one. */
static void nand_command(X2000Sfc *s, uint8_t cmd, uint32_t addr,
                         uint8_t *data, uint32_t len)
{
    /* Bit 12 selects the plane on the two-plane variant only. */
    uint32_t col = addr & (s->id == DS35Q1GA_DID ? 0x1fff : 0xfff);

    if ((s->feature[0xc0] & ST_OIP) && cmd != 0x0f && cmd != 0xff) {
        /*
         * Only status and reset are accepted while the array is busy.
         * Unsupported reads have deterministic erased output in this model.
         */
        if (data) {
            memset(data, 0xff, len);
        }
        return;
    }
    switch (cmd) {
    case 0xff: {                    /* reset */
        unsigned us = s->pending_cmd == 0xd8 ? 500 :
                      s->pending_cmd == 0x10 ? 10 : 5;

        /* Atomic abort is a model choice, not power-loss qualification. */
        s->feature[0xc0] = 0;
        nand_begin(s, cmd, 0, us);
        break;
    }
    case 0x9f:                      /* read ID */
        for (uint32_t i = 0; i < len; i++) {
            data[i] = (i & 1) ? s->id : NAND_MID;
        }
        break;
    case 0x0f:                      /* get feature */
        memset(data, s->feature[addr & 0xff], len);
        break;
    case 0x1f:                      /* set feature */
        if (len) {
            switch (addr & 0xff) {
            case 0xa0:
                s->feature[0xa0] = data[0] & 0xbe;
                break;
            case 0xb0:
                s->feature[0xb0] = data[0] & 0xd1;
                break;
            case 0xd0:
                s->feature[0xd0] = data[0] & 0x60;
                break;
            /* Status is read-only, including WEL (06h/04h only). */
            default:
                break;
            }
        }
        break;
    case 0x06:
        s->feature[0xc0] |= ST_WEL;
        break;
    case 0x04:
        s->feature[0xc0] &= ~ST_WEL;
        break;
    case 0x13:                      /* page read to cache */
        s->feature[0xc0] &= ~ST_ECC_MASK;
        /* Datasheet maxima for 3.3 V read, ECC on/off (table 4.6). */
        nand_begin(s, cmd, addr, s->feature[0xb0] & 0x10 ? s->read_ecc_us : 25);
        break;
    case 0x03: case 0x0b: case 0x3b: case 0x6b: case 0xbb: case 0xeb:
        if (col < PAGE_DATA) {
            x2000_power_add_read_bytes(s->pw, MIN(len, PAGE_DATA - col));
        }
        for (uint32_t i = 0; i < len; i++) {
            data[i] = col + i < PAGE_SIZE_RAW ? s->cache[col + i] : 0xff;
        }
        break;
    case 0x02: case 0x32:           /* program load */
        if (!(s->feature[0xc0] & ST_WEL)) {
            break;
        }
        memset(s->cache, 0xff, sizeof(s->cache));
        /* fall through */
    case 0x84: case 0x34:           /* random program load */
        if (!(s->feature[0xc0] & ST_WEL)) {
            break;
        }
        for (uint32_t i = 0; i < len && col + i < PAGE_SIZE_RAW; i++) {
            s->cache[col + i] = data[i];
        }
        break;
    case 0x10:                      /* program execute */
        if (s->feature[0xc0] & ST_WEL) {
            s->feature[0xc0] &= ~ST_PFAIL;
            /* Datasheet typical program time with/without ECC. */
            nand_begin(s, cmd, addr, s->feature[0xb0] & 0x10 ? 320 : 300);
        }
        break;
    case 0xd8:                      /* block erase */
        if (s->feature[0xc0] & ST_WEL) {
            s->feature[0xc0] &= ~ST_EFAIL;
            nand_begin(s, cmd, addr, 2000); /* datasheet typical */
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "x2000-sfc: SPI NAND command 0x%02x\n", cmd);
    }
}

static uint32_t sfc_addr_reg(X2000Sfc *s, unsigned src)
{
    static const hwaddr regs[] = {
        SFC_COL_ADDR, SFC_ROW_ADDR, SFC_STA_ADDR0, SFC_STA_ADDR1,
    };
    return src < 4 ? s->reg[regs[src] >> 2] : 0;
}

static void sfc_wire_arm(X2000Sfc *s)
{
    if (s->wire_pending && s->wire_hz) {
        uint64_t remaining = s->wire_cycles * NANOSECONDS_PER_SECOND -
                             s->wire_fraction;

        timer_mod(&s->wire_timer, s->wire_last +
                  DIV_ROUND_UP(remaining, s->wire_hz));
    } else {
        timer_del(&s->wire_timer);
    }
    nand_power_update(s);
}

static void sfc_wire_sync(X2000Sfc *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t delta = now - s->wire_last;
    uint64_t partial = delta % NANOSECONDS_PER_SECOND * s->wire_hz +
                       s->wire_fraction;
    uint64_t cycles = delta / NANOSECONDS_PER_SECOND * s->wire_hz +
                      partial / NANOSECONDS_PER_SECOND;

    s->wire_last = now;
    if (!s->wire_pending) {
        return;
    }
    s->wire_fraction = partial % NANOSECONDS_PER_SECOND;
    if (cycles >= s->wire_cycles) {
        s->wire_pending = false;
        s->wire_ready = true;
        sfc_continue(s);
    } else {
        s->wire_cycles -= cycles;
    }
}

static void sfc_wire_tick(void *opaque)
{
    X2000Sfc *s = opaque;

    sfc_wire_sync(s);
    sfc_wire_arm(s);
}

void x2000_sfc_clock_update(void)
{
    if (flash) {
        sfc_wire_sync(flash);
        flash->wire_hz = x2000_cpm_storage_hz(-1);
        sfc_wire_arm(flash);
    }
}

static void sfc_wire_start(X2000Sfc *s, uint32_t link, uint32_t xfer)
{
    unsigned mode = (link >> 4) & 15;
    unsigned data_width = mode >= 9 ? 8 : mode >= 5 ? 4 : mode >= 1 ? 2 : 1;
    unsigned addr_width = mode == 2 || mode == 6 || mode >= 10 ? data_width : 1;
    unsigned command_width = mode == 3 || mode == 7 || mode == 11 ?
                             data_width : 1;
    uint64_t data = xfer & BIT(25) ? 1 : xfer & BIT(16) ? s->len : 0;

    /*
     * SDR command/address/dummy/data clocks from the vendor CDT fields.
     * FIFO service is still transaction-granular; no analogue edge timing.
     */
    s->wire_cycles = 8 / command_width + ((xfer >> 26) & 7) * 8 / addr_width +
                     ((xfer >> 17) & 63) + data * 8 / data_width;
    s->wire_fraction = 0;
    s->wire_last = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->wire_data = data && !(xfer & BIT(25));
    s->wire_pending = true;
    sfc_wire_arm(s);
}

/* Run the CDT chain from CMD_IDX; the DATA_EN entry uses s->buf. */
static bool sfc_run_chain(X2000Sfc *s)
{
    s->poll_waiting = false;

    while (s->chain_idx < (s->phase_mode ? s->phases : 64)) {
        unsigned idx = s->chain_idx;
        uint32_t link, xfer, exp, msk, addr;
        uint8_t cmd;

        if (s->phase_mode) {
            /*
             * Vendor "phase" mode (soc-x2000/include/soc/sfc.h): TRAN_CONF0(n)
             * has the CDT transfer-word layout, TRAN_CONF1(n) bits 7:4 the
             * SPI mode, DEV_ADDR(n) the address; polls compare DEV_STA_EXP
             * under DEV_STA_MSK. The Q2's SPL drives the NAND this way.
             */
            link = (s->reg[SFC_TRAN_CONF1(idx) >> 2] & 0xf0) |
                   (idx + 1 < s->phases ? 1u << 31 : 0);
            xfer = s->reg[SFC_TRAN_CONF0(idx) >> 2];
            exp = s->reg[SFC_DEV_STA_EXP >> 2];
            msk = s->reg[SFC_DEV_STA_MSK >> 2];
            addr = s->reg[SFC_DEV_ADDR(idx) >> 2];
        } else {
            uint32_t *e = &s->reg[(SFC_CDT >> 2) + idx * 4];

            link = e[0];
            xfer = e[1];
            exp = e[2];
            msk = e[3];
            addr = (xfer >> 26) ? sfc_addr_reg(s, link & 0xf) : 0;
        }
        cmd = xfer & 0xff;

        if (!s->wire_ready) {
            if (!s->wire_pending) {
                sfc_wire_start(s, link, xfer);
            }
            return false;
        }
        s->wire_ready = false;
        if (xfer & (1 << 25)) {
            uint8_t st = 0xff;

            nand_command(s, cmd, addr, &st, 1);
            s->reg[SFC_DEV0_STA_RT >> 2] = st;
            if ((st & msk) != exp) {
                /*
                 * Flash completion retries this entry. An impossible match
                 * remains stalled until STOP/reset rather than invent END.
                 */
                s->poll_waiting = true;
                return false;
            }
        } else if (xfer & (1 << 24)) {
            bool data = xfer & (1 << 16);

            nand_command(s, cmd, addr, data ? s->buf : NULL,
                         data ? s->len : 0);
        }
        s->chain_idx++;
        if (!(link & (1u << 31))) {
            break;
        }
    }
    return true;
}

static void sfc_dma(X2000Sfc *s, bool to_mem)
{
    hwaddr desc = s->reg[SFC_DES_ADDR >> 2];
    uint32_t done = 0;

    if (s->phase_mode && !(s->reg[SFC_GLB0 >> 2] & GLB0_DES_EN)) {
        desc = 0;
    }

    if (!desc) {
        address_space_rw(&address_space_memory, s->reg[SFC_MEM_ADDR >> 2],
                         MEMTXATTRS_UNSPECIFIED, s->buf, s->len, to_mem);
        return;
    }
    for (int n = 0; n < 4096 && done < s->len; n++) {
        uint32_t d[4];

        address_space_read(&address_space_memory, desc,
                           MEMTXATTRS_UNSPECIFIED, d, sizeof(d));
        uint32_t len = MIN(le32_to_cpu(d[2]), s->len - done);
        address_space_rw(&address_space_memory, le32_to_cpu(d[1]),
                         MEMTXATTRS_UNSPECIFIED, s->buf + done, len, to_mem);
        done += len;
        if (!le32_to_cpu(d[3])) {
            break;
        }
        desc = le32_to_cpu(d[0]);
    }
}

static void sfc_continue(X2000Sfc *s)
{
    if (!sfc_run_chain(s)) {
        sfc_update_irq(s);
        return;
    }
    if (!s->write && s->len) {
        if (s->dma) {
            sfc_dma(s, true);
        } else {
            s->pos = 0;
            s->pio_read = true;
            sfc_update_irq(s);
            return;
        }
    }
    s->sr |= SR_END;
    sfc_update_irq(s);
}

static void sfc_start(X2000Sfc *s)
{
    uint32_t idx = s->reg[SFC_CMD_IDX >> 2];
    bool data = idx & (1u << 31);

    uint32_t glb0 = s->reg[SFC_GLB0 >> 2];

    s->phase_mode = !(glb0 & GLB0_CDT_EN);
    if (s->phase_mode) {
        /* PHASE_NUM 0 is taken as one phase: the SPL never sets it. */
        s->phases = MAX(1, MIN(6, (glb0 >> 3) & 7));
        data = true;            /* DATEEN in the phase decides */
        s->write = glb0 & (1 << 13);
        s->chain_idx = 0;
    } else {
        s->write = idx & (1 << 30);
        s->chain_idx = idx & 0x3f;
    }
    s->dma = glb0 & (1 << 6);
    s->poll_waiting = false;
    s->wire_pending = s->wire_ready = false;
    timer_del(&s->wire_timer);

    g_free(s->buf);
    s->len = data ? s->reg[SFC_TRAN_LEN >> 2] : 0;
    s->buf = g_malloc0((size_t)s->len + 4);
    s->pos = 0;
    s->pio_read = s->pio_write = false;
    nand_power_update(s);

    if (s->write && s->len) {
        if (s->dma) {
            sfc_dma(s, false);
        } else {
            s->pio_write = true;    /* run once the FIFO has all the data */
            sfc_update_irq(s);
            return;
        }
    }
    sfc_continue(s);
}

static uint64_t sfc_read(void *opaque, hwaddr off, unsigned size)
{
    X2000Sfc *s = opaque;

    if (off == SFC_SR) {
        uint32_t sr = s->sr;
        if (s->pio_read && s->pos < s->len) {
            sr |= SR_RREQ;
        }
        if (s->pio_write && s->pos < s->len) {
            sr |= SR_TREQ;
        }
        return sr;
    }
    if (off == SFC_FIFO) {
        uint32_t v = 0;

        if (s->pio_read && s->pos < s->len) {
            v = ldl_le_p(s->buf + s->pos);
            s->pos += 4;
            if (s->pos >= s->len) {
                s->pio_read = false;
                s->sr |= SR_END;
            }
            sfc_update_irq(s);
        }
        return v;
    }
    return off < sizeof(s->reg) ? s->reg[off >> 2] : 0;
}

static void sfc_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    X2000Sfc *s = opaque;

    if (getenv("X2000_SFC_TRACE") && off != SFC_FIFO) {
        qemu_log("x2000-sfc: write +0x%03" HWADDR_PRIx " = 0x%08" PRIx64 "\n",
                 off, v);
    }

    switch (off) {
    case SFC_TRIG:
        if (v & 2) {                /* stop */
            s->pio_read = s->pio_write = false;
            s->poll_waiting = false;
            s->wire_pending = s->wire_ready = false;
            timer_del(&s->wire_timer);
            nand_power_update(s);
            sfc_update_irq(s);
        }
        if (v & 1) {
            sfc_start(s);
        }
        return;
    case SFC_SCR:
        s->sr &= ~v;
        sfc_update_irq(s);
        return;
    case SFC_SR:
        return;
    case SFC_INTC:
        s->reg[off >> 2] = v;
        sfc_update_irq(s);
        return;
    case SFC_FIFO:
        if (s->pio_write && s->pos < s->len) {
            stl_le_p(s->buf + s->pos, v);
            s->pos += 4;
            if (s->pos >= s->len) {
                s->pio_write = false;
                sfc_continue(s);
            }
            sfc_update_irq(s);
        }
        return;
    }
    if (off < sizeof(s->reg)) {
        s->reg[off >> 2] = v;
    }
}

static const MemoryRegionOps sfc_ops = {
    .read = sfc_read,
    .write = sfc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sfc_reset(void *opaque)
{
    X2000Sfc *s = opaque;

    memset(s->reg, 0, sizeof(s->reg));
    /* Reset the SoC controller, not the independently powered SPI flash. */
    s->sr = 0;
    s->len = s->pos = 0;
    s->pio_read = s->pio_write = false;
    s->poll_waiting = false;
    s->wire_pending = s->wire_ready = false;
    s->wire_hz = x2000_cpm_storage_hz(-1);
    s->wire_last = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_del(&s->wire_timer);
    nand_power_update(s);
    sfc_update_irq(s);
}

/*
 * Synthetic power-loss policy: commit exactly the host-selected byte prefix,
 * then reset flash and SoC. This is not a measured NAND programming order.
 * It deliberately makes torn media durable, including partial OOB/erase data.
 */
static const char *nand_cut(X2000Sfc *s, const char *prefix)
{
    unsigned long count;
    uint32_t page = s->pending_row;
    bool program = s->pending_cmd == 0x10;
    unsigned limit = program ? PAGE_SIZE_RAW : PAGE_SIZE_RAW * PAGES_PER_BLOCK;
    g_autofree uint8_t *data = NULL;

    if ((!program && s->pending_cmd != 0xd8) ||
        qemu_strtoul(prefix, NULL, 0, &count) || count > limit) {
        return "error: cut requires a pending program/erase "
               "and bounded byte prefix";
    }
    if (!s->blk || !blk_supports_write_perm(s->blk) || nand_locked(s, page) ||
        (s->feature[0xb0] & 0x40)) {
        return "error: cut requires writable unprotected main-array media";
    }
    data = g_malloc(limit);
    if (program) {
        uint8_t desired[PAGE_SIZE_RAW];

        memcpy(desired, s->cache, PAGE_SIZE_RAW);
        if (!nand_read_page(s, page)) {
            memcpy(s->cache, desired, PAGE_SIZE_RAW);
            return "error: cut could not read original page";
        }
        for (unsigned i = 0; i < count; i++) {
            data[i] = desired[i] & s->cache[i];
        }
        memcpy(s->cache, desired, PAGE_SIZE_RAW);
    } else {
        page &= ~(PAGES_PER_BLOCK - 1);
        memset(data, 0xff, limit);
    }
    if (count && (blk_pwrite(s->blk, (int64_t)page * PAGE_SIZE_RAW,
                             count, data, 0) < 0 || blk_flush(s->blk) < 0)) {
        return "error: cut backing write failed";
    }
    timer_del(&s->nand_timer);
    s->pending_cmd = 0;
    memset(s->feature, 0, sizeof(s->feature));
    s->feature[0xa0] = 0x3e;
    s->feature[0xb0] = 0x10;
    nand_read_page(s, 0);
    sfc_reset(s);
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    return "ok";
}

/* Only the host control channel can configure media fault fixtures. */
const char *x2000_nand_control(int argc, char **argv)
{
    X2000Sfc *s = flash;
    unsigned long index;
    bool on;

    if (!s) {
        return "error: NAND unavailable";
    }
    if (argc == 1 && !strcmp(argv[0], "info")) {
        static char info[140];

        snprintf(info, sizeof(info),
                 "ok {\"manufacturer\":%u,\"id\":%u,\"pages\":%u,"
                 "\"ecc_read_us\":%u,\"features_b0\":%u}",
                 NAND_MID, s->id, s->pages, s->read_ecc_us, s->feature[0xb0]);
        return info;
    }
    if (argc == 2 && !strcmp(argv[0], "cut")) {
        return nand_cut(s, argv[1]);
    }
    if (s->pending_cmd) {
        return "error: NAND busy";
    }
    if (argc == 1 && !strcmp(argv[0], "clear")) {
        memset(s->ecc_fault, 0, sizeof(s->ecc_fault));
        memset(s->program_fault, 0, sizeof(s->program_fault));
        memset(s->erase_fault, 0, sizeof(s->erase_fault));
        return "ok";
    }
    if (argc < 2) {
        return "error: NAND fault requires an index";
    }
    if (qemu_strtoul(argv[1], NULL, 0, &index) || index >= s->pages) {
        return "error: NAND index out of range";
    }
    if (argc == 3 && !strcmp(argv[0], "ecc")) {
        int fault = !strcmp(argv[2], "clean") ? 0 :
                    !strcmp(argv[2], "corrected") ? 1 :
                    !strcmp(argv[2], "uncorrectable") ? 2 : -1;

        if (fault < 0) {
            return "error: NAND ECC must be clean|corrected|uncorrectable";
        }
        s->ecc_fault[index] = fault;
        return "ok";
    }
    if (argc == 2 && !strcmp(argv[0], "bad")) {
        uint8_t marker = 0;

        if (index >= s->pages / PAGES_PER_BLOCK || !s->blk ||
            !blk_supports_write_perm(s->blk)) {
            return "error: bad block requires a writable image and block index";
        }
        /*
         * Rev.09: first spare byte of the first or second page. This writes
         * actual media markers; a subsequent erase can destroy them.
         */
        for (unsigned page = 0; page < 2; page++) {
            int64_t off = (index * PAGES_PER_BLOCK + page) * PAGE_SIZE_RAW +
                          PAGE_DATA;

            if (blk_pwrite(s->blk, off, 1, &marker, 0) < 0) {
                return "error: bad-block marker write failed";
            }
        }
        return "ok";
    }
    if (argc != 3 || (strcmp(argv[2], "on") && strcmp(argv[2], "off"))) {
        return "error: usage: nand ecc PAGE STATE|program PAGE on/off|"
               "erase BLOCK on/off|bad BLOCK|cut BYTES|clear";
    }
    on = !strcmp(argv[2], "on");
    if (!strcmp(argv[0], "program")) {
        s->program_fault[index] = on;
        return "ok";
    }
    if (!strcmp(argv[0], "erase") && index < s->pages / PAGES_PER_BLOCK) {
        s->erase_fault[index] = on;
        return "ok";
    }
    return "error: invalid NAND fault or block index";
}

void x2000_sfc_create(MemoryRegion *sysmem, qemu_irq irq, bool ds35q1ga,
                      unsigned ecc_read_us)
{
    X2000Sfc *s = g_new0(X2000Sfc, 1);
    DriveInfo *dinfo = drive_get(IF_MTD, 0, 0);

    flash = s;
    s->irq = irq;
    s->pages = ds35q1ga ? NAND_PAGES / 2 : NAND_PAGES;
    s->id = ds35q1ga ? DS35Q1GA_DID : DS35Q2GA_DID;
    /* DS35Q1GA-IB Table 4.6 versus DS35Q2GA, 3.3 V ECC-on maxima. */
    s->read_ecc_us = ecc_read_us ? ecc_read_us : ds35q1ga ? 70 : 90;
    if (dinfo) {
        /* The backend must belong to a device; the SFC isn't a qdev. */
        DeviceState *owner = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);
        qdev_prop_set_string(owner, "name", "sfc-nand");
        qdev_prop_set_uint64(owner, "size", 4);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(owner), &error_fatal);
        s->blk = blk_by_legacy_dinfo(dinfo);
        blk_attach_dev(s->blk, owner);
        blk_set_perm(s->blk, BLK_PERM_CONSISTENT_READ |
                     (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0),
                     BLK_PERM_ALL, &error_fatal);
        if (blk_getlength(s->blk) < (int64_t)s->pages * PAGE_SIZE_RAW) {
            warn_report("x2000-sfc: NAND image is smaller than %u pages of "
                        "%u bytes; the rest reads as erased",
                        s->pages, PAGE_SIZE_RAW);
        }
    } else {
        warn_report("x2000-sfc: no -drive if=mtd; the NAND reads as erased");
    }
    s->feature[0xa0] = 0x3e;        /* power-on block protection, section 3.9 */
    s->feature[0xb0] = 0x10;        /* power-on ECC enable, section 3.12 */
    s->wire_hz = x2000_cpm_storage_hz(-1);
    timer_init_ns(&s->wire_timer, QEMU_CLOCK_VIRTUAL, sfc_wire_tick, s);
    timer_init_ns(&s->nand_timer, QEMU_CLOCK_VIRTUAL, nand_complete, s);
    nand_read_page(s, 0);           /* power-on read, section 3.3 */
    qemu_register_reset(sfc_reset, s);
    s->pw = x2000_power_component("nand", "idle",
                                 x2000_power_param("nand_idle_ma"));
    x2000_power_add_read_bytes(s->pw, 0);
    memory_region_init_io(&s->mr, NULL, &sfc_ops, s, "x2000.sfc", 0x10000);
    memory_region_add_subregion(sysmem, 0x13440000, &s->mr);
}
