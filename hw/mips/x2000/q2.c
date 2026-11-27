/*
 * Shanling Q2 (Ingenic X2000) machine.
 *
 * Boots the stock kernel uImage (`recovery-update/xImage`) as the vendor
 * u-boot would: the self-decompressing image at its load address, with
 * a0 = argc and a1 = argv holding the command line. The kernel then uses its
 * built-in device tree.
 *
 * Unmodelled SoC registers are mapped as unimplemented devices so that
 * `-d unimp` lists what the kernel touches.
 */
#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/clock.h"
#include "hw/i2c/bitbang_i2c.h"
#include "hw/i2c/i2c.h"
#include "hw/loader.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-clock.h"
#include "system/reset.h"
#include "system/system.h"
#include "cpu.h"
#include "x2000.h"

#define Q2_DEFAULT_CMDLINE \
    "console=ttyS3,115200n8 mem=128M@0x0 rootfstype=squashfs " \
    "root=/dev/mtdblock_bbt_ro2 ro rootwait"

/* Command line block near the top of RAM, clear of the decompressor. */
#define Q2_ARGV_ADDR    (124 * MiB)

/* i2c-gpio bus to the AXP2101: SDA PC24, SCL PC23 (stock DT `i2c@0`). */
#define PMU_PORT    2
#define PMU_SDA     24
#define PMU_SCL     23

typedef struct {
    MIPSCPU *cpu[X2000_NCPU];
    uint32_t entry;
    X2000Gpio *gpio;
    bitbang_i2c_interface pmu_i2c;
} Q2State;

static void q2_gpio_out(void *opaque, int port, int pin, int level)
{
    Q2State *q = opaque;

    if (port == 1 && pin == 14) {           /* shared codec board reset */
        x2000_cs43131_reset(level);
    }
    if (port == 1 && pin == 20) {           /* wheel reset, PB20 */
        x2000_wheel_reset(level);
    }
    if (port == PMU_PORT && (pin == PMU_SDA || pin == PMU_SCL)) {
        int sda = bitbang_i2c_set(&q->pmu_i2c, pin == PMU_SDA
                                  ? BITBANG_I2C_SDA : BITBANG_I2C_SCL, level);
        x2000_gpio_drive(q->gpio, PMU_PORT, PMU_SDA, sda);
    }
}

static void q2_write_argv(MachineState *ms)
{
    const char *cmdline = ms->kernel_cmdline && *ms->kernel_cmdline
                          ? ms->kernel_cmdline : Q2_DEFAULT_CMDLINE;
    uint32_t argv[3];
    hwaddr strings = Q2_ARGV_ADDR + sizeof(argv);

    /* argv[0] is the program name; prom_init joins argv[1..]. */
    argv[0] = cpu_to_le32(0x80000000 + strings);
    argv[1] = cpu_to_le32(0x80000000 + strings + 1);
    argv[2] = 0;
    rom_add_blob_fixed("q2.argv", argv, sizeof(argv), Q2_ARGV_ADDR);
    g_autofree char *s = g_strdup_printf("%c%s", 0, cmdline);
    rom_add_blob_fixed("q2.cmdline", s, strlen(cmdline) + 2, strings);
}

static Q2State *q2;
static char *q2_audio_wav;      /* machine property audio-wav */
static char *q2_power_trace;    /* machine property power-trace */
static char *q2_power_model;    /* machine property power-model */

#define Q2_STR_PROP(var) \
    static char *q2_get_##var(Object *obj, Error **errp) \
    { \
        return g_strdup(q2_##var); \
    } \
    static void q2_set_##var(Object *obj, const char *v, Error **errp) \
    { \
        g_free(q2_##var); \
        q2_##var = g_strdup(v); \
    }
Q2_STR_PROP(power_trace)
Q2_STR_PROP(power_model)

static char *q2_get_audio_wav(Object *obj, Error **errp)
{
    return g_strdup(q2_audio_wav);
}

static void q2_set_audio_wav(Object *obj, const char *value, Error **errp)
{
    g_free(q2_audio_wav);
    q2_audio_wav = g_strdup(value);
}

static void q2_cpu_start_work(CPUState *cs, run_on_cpu_data data)
{
    uint32_t pc = data.host_int;

    cpu_reset(cs);
    if (pc) {
        MIPS_CPU(cs)->env.active_tc.PC = (int32_t)pc;
        cs->halted = 0;
    } else {
        cs->halted = 1;
    }
    x2000_power_cpu_off(cs->cpu_index, !pc);
    x2000_ccu_refresh();
}

/* CCU callback: start core `c` at `pc`, or stop it when pc is 0. */
static void q2_cpu_start(void *opaque, int c, uint32_t pc)
{
    Q2State *q = opaque;

    async_run_on_cpu(CPU(q->cpu[c]), q2_cpu_start_work,
                     RUN_ON_CPU_HOST_INT(pc));
}

static bool q2_cpu_sleeping(void *opaque, int c)
{
    Q2State *q = opaque;

    return CPU(q->cpu[c])->halted;
}

/*
 * State the vendor boot loader leaves behind: CPU0 at the kernel entry with
 * argc/argv, CPU1 parked, UART3 configured (8N1) so the kernel's early
 * console (check_uart: first UART with a non-zero LCR) uses it, and the
 * boot-device marker in TCSM read by flash_type_auto_detect_from_tcsm.
 */
static void q2_reset(MachineState *ms, ResetType type)
{
    Q2State *q = q2;
    static const uint8_t nand_marker[] = { 0x55, 0xaa, 0x55, 0x00 };

    qemu_devices_reset(type);
    address_space_write(&address_space_memory, 0x12401005,
                        MEMTXATTRS_UNSPECIFIED, nand_marker,
                        sizeof(nand_marker));
    address_space_stl_le(&address_space_memory, 0x1003300c, 0x03,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    for (int c = 0; c < X2000_NCPU; c++) {
        CPUState *cs = CPU(q->cpu[c]);
        CPUMIPSState *env = &q->cpu[c]->env;

        cpu_reset(cs);
        if (c == 0) {
            env->active_tc.PC = (int32_t)q->entry;
            env->active_tc.gpr[4] = 2;                      /* argc */
            env->active_tc.gpr[5] = (int32_t)(0x80000000 + Q2_ARGV_ADDR);
            env->active_tc.gpr[6] = 0;
            env->active_tc.gpr[7] = 0;
        } else {
            /* Secondary cores wait for the CCU to release them. */
            cs->halted = 1;
        }
    }
}

static void q2_init(MachineState *ms)
{
    MemoryRegion *sysmem = get_system_memory();
    Q2State *q = q2 = g_new0(Q2State, 1);
    qemu_irq intc_out[X2000_NCPU], ost_out[X2000_NCPU], mbox_out[X2000_NCPU];

    if (!ms->kernel_filename) {
        error_report("q2: -kernel xImage is required");
        exit(1);
    }

    x2000_power_init(q2_power_trace, q2_power_model);

    Clock *cpuclk = clock_new(OBJECT(ms), "cpu-refclk");
    clock_set_hz(cpuclk, 1200000000);
    for (int c = 0; c < X2000_NCPU; c++) {
        q->cpu[c] = mips_cpu_create_with_clock(ms->cpu_type, cpuclk, false);
        cpu_mips_irq_init_cpu(q->cpu[c]);
        cpu_mips_clock_init(q->cpu[c]);
        intc_out[c] = q->cpu[c]->env.irq[X2000_IP_INTC];
        ost_out[c] = q->cpu[c]->env.irq[X2000_IP_OST];
        mbox_out[c] = q->cpu[c]->env.irq[X2000_IP_MBOX];
    }
    memory_region_add_subregion(sysmem, 0, ms->ram);
    MemoryRegion *tcsm = g_new(MemoryRegion, 1);
    memory_region_init_ram(tcsm, NULL, "x2000.tcsm", 64 * KiB, &error_fatal);
    memory_region_add_subregion(sysmem, 0x12400000, tcsm);

    /* Background: everything else on the APB and AHB buses. */
    create_unimplemented_device("x2000.apb", 0x10000000, 0x100000);
    create_unimplemented_device("x2000.core", 0x12000000, 0x400000);
    create_unimplemented_device("x2000.ahb", 0x13000000, 0x600000);

    X2000Ccu *ccu = x2000_ccu_create(sysmem, intc_out, mbox_out, ost_out,
                                     q2_cpu_start, q2_cpu_sleeping, q);
    for (int c = 0; c < X2000_NCPU; c++) {
        intc_out[c] = x2000_ccu_periph_irq(ccu, c);
        ost_out[c] = x2000_ccu_ost_irq(ccu, c);
    }
    X2000Intc *intc = x2000_intc_create(sysmem, intc_out);
    x2000_ost_create(sysmem, ost_out);
    x2000_cpm_create(sysmem);
    x2000_sfc_create(sysmem, x2000_intc_irq(intc, 7));
    x2000_rtc_create(sysmem, x2000_intc_irq(intc, 32));
    x2000_misc_create(sysmem, x2000_intc_irq(intc, 11));
    x2000_msc_create(0x13460000, x2000_intc_irq(intc, 36), -1);    /* SDIO */
    x2000_msc_create(0x13490000,                                   /* microSD */
                     x2000_power_irq_probe(x2000_intc_irq(intc, 48),
                         x2000_power_component("sd", "idle", 0)), 0);
    x2000_dsi_create(sysmem);
    x2000_dpu_create(sysmem, x2000_intc_irq(intc, 31));
    x2000_audio_create(sysmem, x2000_intc_irq(intc, 0), q2_audio_wav);
    x2000_usb_create(sysmem, x2000_intc_irq(intc, 1));

    /* Hardware I2C n at interrupt 61 - n; buses 1 and 4 are unused. */
    X2000I2c *i2c[6] = { NULL };
    for (int n = 0; n < 6; n++) {
        i2c[n] = x2000_i2c_create(sysmem, n, x2000_intc_irq(intc, 61 - n));
    }
    I2CSlave *cw = i2c_slave_create_simple(x2000_i2c_bus(i2c[0]),
                                           TYPE_X2000_CW2015, 0x62);
    /* codec_cs43131.ko programs independent endpoints 0x30..0x33. */
    for (int addr = 0x30; addr <= 0x33; addr++) {
        i2c_slave_create_simple(x2000_i2c_bus(i2c[5]), TYPE_X2000_CS43131, addr);
    }

    q->gpio = x2000_gpio_create(sysmem, intc, q2_gpio_out, q);
    /* The bus needs a parent device; the GPIO block isn't a qdev. */
    DeviceState *pmu_host = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);
    qdev_prop_set_string(pmu_host, "name", "pmu-i2c-gpio");
    qdev_prop_set_uint64(pmu_host, "size", 4);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(pmu_host), &error_fatal);
    I2CBus *pmu_bus = i2c_init_bus(pmu_host, "pmu-i2c");
    bitbang_i2c_init(&q->pmu_i2c, pmu_bus);
    I2CSlave *axp = i2c_slave_create_simple(pmu_bus, TYPE_X2000_AXP2101, 0x34);

    /* UART n at 0x10030000 + n * 0x1000, interrupt 47 - n. ttyS3 is the
     * console and takes the first -serial; ttyS0 takes the second. */
    for (int n = 0; n < 10; n++) {
        serial_mm_init(sysmem, 0x10030000 + n * 0x1000, 2,
                       x2000_intc_irq(intc, 47 - n), 115200,
                       n == 3 ? serial_hd(0) : n == 0 ? serial_hd(1) : NULL,
                       DEVICE_LITTLE_ENDIAN);
    }

    x2000_wheel_create(x2000_i2c_bus(i2c[2]), q->gpio);
    x2000_power_battery(axp, cw);
    x2000_ctl_create(q->gpio, axp, cw);
    CPUState *cpus[X2000_NCPU];
    for (int c = 0; c < X2000_NCPU; c++) {
        cpus[c] = CPU(q->cpu[c]);
    }
    x2000_prof_create(cpus);

    hwaddr entry, load;
    if (load_uimage(ms->kernel_filename, &entry, &load, NULL,
                    cpu_mips_kseg0_to_phys, NULL) < 0) {
        error_report("q2: cannot load uImage %s", ms->kernel_filename);
        exit(1);
    }
    q->entry = entry;
    q2_write_argv(ms);
}

static void q2_machine_init(MachineClass *mc)
{
    mc->desc = "Shanling Q2 (Ingenic X2000)";
    mc->init = q2_init;
    mc->reset = q2_reset;
    mc->min_cpus = X2000_NCPU;
    mc->max_cpus = X2000_NCPU;
    mc->default_cpus = X2000_NCPU;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("XBurst2");
    mc->default_ram_size = 128 * MiB;
    mc->default_ram_id = "q2.ram";
    object_class_property_add_str(OBJECT_CLASS(mc), "power-trace",
                                  q2_get_power_trace, q2_set_power_trace);
    object_class_property_set_description(OBJECT_CLASS(mc), "power-trace",
        "Write component power-state changes to this file");
    object_class_property_add_str(OBJECT_CLASS(mc), "power-model",
                                  q2_get_power_model, q2_set_power_model);
    object_class_property_set_description(OBJECT_CLASS(mc), "power-model",
        "Energy model parameters (name value lines) overriding the defaults");
    object_class_property_add_str(OBJECT_CLASS(mc), "audio-wav",
                                  q2_get_audio_wav, q2_set_audio_wav);
    object_class_property_set_description(OBJECT_CLASS(mc), "audio-wav",
        "Write the stream sent to the DAC to this WAV file");
}

DEFINE_MACHINE("q2", q2_machine_init)
