/*
 * Ingenic X2000 (Shanling Q2) machine: shared declarations.
 *
 * Register layouts follow the drivers of the kernel in Shanling's stock Q2
 * firmware (Linux 5.10, disassembled), not a datasheet. The machine is
 * described in docs/system/mips/shanling-q2.rst.
 */
#ifndef HW_MIPS_X2000_H
#define HW_MIPS_X2000_H

#include "system/memory.h"
#include "hw/irq.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "system/reset.h"

#define X2000_NCPU      2
#define X2000_NIRQ      64
#define X2000_EXT_HZ    24000000

/* MIPS CP0 interrupt lines used by the stock kernel. */
#define X2000_IP_INTC   2
#define X2000_IP_MBOX   3
#define X2000_IP_OST    4

typedef struct X2000Intc X2000Intc;
X2000Intc *x2000_intc_create(MemoryRegion *sysmem, qemu_irq *cpu_irq);
qemu_irq x2000_intc_irq(X2000Intc *s, int n);

void x2000_intc_mcu_refresh(void);
void x2000_mcu_intc_level(bool pending);
void x2000_mcu_set_clock(bool enabled);
struct ArchCPU;
void x2000_dma_cache_fixture_create(MachineState *ms, MemoryRegion *sysmem,
                                    struct ArchCPU **cpus, bool replay);
void x2000_mcu_create(MachineState *ms, MemoryRegion *sysmem, X2000Intc *intc,
                      unsigned wait_irq_insns);

typedef struct X2000Ost X2000Ost;
X2000Ost *x2000_ost_create(MemoryRegion *sysmem, qemu_irq *cpu_irq);

uint64_t x2000_cpm_storage_hz(int msc);
void x2000_sfc_clock_update(void);
void x2000_msc_clock_update(void);
uint64_t x2000_cpm_i2c_hz(unsigned n);
void x2000_i2c_clock_update(void);
uint64_t x2000_cpm_ost_hz(void);
void x2000_ost_clock_update(void);

struct SerialState;
void x2000_cpm_uart_register(unsigned n, struct SerialState *s);
void x2000_cpm_create(MemoryRegion *sysmem, qemu_irq soft_irq);
void x2000_cpm_bootrom_handoff(void);
void x2000_cpm_spl_handoff(void);
uint64_t x2000_cpm_i2s_hz(hwaddr cdr);
bool x2000_cpm_audio_enabled(void);

typedef struct X2000Gpio X2000Gpio;
typedef void (*X2000GpioOut)(void *opaque, int port, int pin, int level);
typedef void (*X2000GpioPortChanged)(int port);
X2000Gpio *x2000_gpio_create(MemoryRegion *sysmem, X2000Intc *intc,
                             X2000GpioOut out_cb, void *opaque,
                             X2000GpioPortChanged port_changed);
qemu_irq x2000_gpio_input(X2000Gpio *s, int port, int pin);
void x2000_gpio_drive(X2000Gpio *s, int port, int pin, int level);
int x2000_gpio_output_level(int port, int pin);
int x2000_gpio_function(int port, int pin);

#define TYPE_X2000_AXP2101 "x2000-axp2101"

const char *x2000_sd_control(int argc, char **argv);
const char *x2000_nand_control(int argc, char **argv);
void x2000_sfc_create(MemoryRegion *sysmem, qemu_irq irq, bool ds35q1ga,
                      unsigned ecc_read_us);
bool x2000_sfc_boot_read(uint32_t off, void *buf, uint32_t len);
void x2000_rtc_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_msc_create(hwaddr base, qemu_irq irq, int sd_index);
void x2000_sd_card_power(bool on);
uint64_t x2000_cpm_lcd_hz(void);
void x2000_gpio_stats(GString *out);
void x2000_wifi_stats(GString *out);
void x2000_dpu_stats(GString *out);
void x2000_dpu_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_dpu_backlight_changed(void);

typedef struct X2000I2c X2000I2c;
X2000I2c *x2000_i2c_create(MemoryRegion *sysmem, int n, qemu_irq irq);
I2CBus *x2000_i2c_bus(X2000I2c *s);

#define TYPE_X2000_CW2015 "x2000-cw2015"
#define TYPE_X2000_CS43131 "x2000-cs43131"
void x2000_cw2015_set_battery(I2CSlave *dev, unsigned mv, unsigned pct);
void x2000_axp2101_set_battery(I2CSlave *dev, unsigned mv, unsigned pct);
void x2000_axp2101_set_usb(I2CSlave *dev, bool present);
bool x2000_axp2101_usb_present(I2CSlave *dev);
void x2000_ctl_create(X2000Gpio *gpio, I2CSlave *axp, I2CSlave *cw);
void x2000_audio_create(MemoryRegion *sysmem, qemu_irq irq, const char *wav);
void x2000_audio_stats(GString *out);
const char *x2000_audio_capture_reset(void);
const char *x2000_audio_pointer_replay(int argc, char **argv);
void x2000_audio_sync(void);
void x2000_cs43131_reset(int level);
void x2000_cs43131_board_power(bool supply, bool unmuted);
void x2000_cs43131_streaming(bool active);
void x2000_cs43131_power_init(void);
void x2000_cs43131_stats(GString *out);
void x2000_cs43131_settings_json(GString *out, int64_t now);
void x2000_cs43131_transmitter_write(uint32_t old_ccr, uint32_t new_ccr);
void x2000_misc_create(MemoryRegion *sysmem, qemu_irq sadc_irq);
void x2000_ddr_exposure_json(GString *out, int64_t now);
void x2000_ddr_spl_handoff(void);
void x2000_ddr_create(MemoryRegion *sysmem, bool boot_via_spl);
void x2000_ddr_stats(GString *out);
void x2000_ddr_inspection(bool active);
bool x2000_ddr_ram_available(void);
bool x2000_ddr_prepare_wake(void);
bool x2000_cpm_sleep_selected(void);
bool x2000_cpm_wake_intc_enabled(void);
bool x2000_intc_wake_pending(void);
bool x2000_cpm_deep_sleep(void);
bool x2000_cpm_cpu_idle_pd(void);
bool x2000_cpm_ddr_reset_wake(void);
double x2000_pwm_duty(int channel);
double x2000_backlight_duty(void);
void x2000_pwm_gpio_changed(void);
void x2000_pwm_stats(GString *out, int channel);
void x2000_sadc_set(int channel, unsigned value);

#define TYPE_X2000_CST816 "x2000-cst816"
void x2000_wheel_create(I2CBus *bus, X2000Gpio *gpio);
void x2000_wheel_touch(int pos);
void x2000_wheel_spin(int from, int to, int ms);
void x2000_wheel_reset(int level);
void x2000_touchscreen_create(I2CBus *bus, X2000Gpio *gpio);
void x2000_touchscreen_reset(int level);
void x2000_touchscreen_set_supply(bool powered);
bool x2000_touchscreen_contact(bool down, int x, int y);

/* power.c */
void x2000_power_init(const char *trace, const char *model);
void x2000_power_battery(I2CSlave *axp, I2CSlave *cw);
void x2000_power_battery_manual(bool manual);
double x2000_power_param(const char *name);
int x2000_power_component(const char *name, const char *state, double ma);
void x2000_power_set(int id, const char *state, double ma);
void x2000_power_set_duty(int id, double duty, double full_ma);
void x2000_power_add_read_bytes(int id, uint64_t bytes);
typedef struct X2000I2SPcmCount {
    uint64_t zero_frames;
    uint64_t nonzero_frames;
    uint64_t underrun_attempts;
} X2000I2SPcmCount;
void x2000_power_i2s_dma0_pcm_add(unsigned code, unsigned channels,
                                  unsigned sample_bytes,
                                  const X2000I2SPcmCount *count);
void x2000_power_pulse(int id, const char *state, double ma, int64_t ns,
                       const char *idle, double idle_ma);
void x2000_power_cpu_off(int n, bool off);
void x2000_power_cpu_rate(uint64_t cpu_hz, uint64_t l2_hz);
void x2000_power_report(GString *out);
void x2000_power_json(GString *out);

/* radio-power.c */
void x2000_radio_init(void);
void x2000_radio_gpio(int wl_enable, int bt_enable);
void x2000_radio_bt_uart_tx(bool active, uint64_t character_ns);
void x2000_radio_packet(bool tx, size_t bytes);
const char *x2000_radio_control(int argc, char **argv, GString *out);

/* prof.c */
void x2000_prof_create(CPUState **cpus);
void x2000_prof_report(GString *out, bool reset);

/* usb.c */
void x2000_usb_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_usb_host_fixture_create(MemoryRegion *sysmem, qemu_irq irq, bool legacy);
void x2000_usb_host_clock_update(void);
void x2000_usb_plug(bool plugged);
bool x2000_usb_cable_present(void);
void x2000_usb_stats(GString *out);

typedef void (*X2000CpuStart)(void *opaque, int cpu, uint32_t pc);
typedef bool (*X2000CpuSleeping)(void *opaque, int cpu);
typedef struct X2000Ccu X2000Ccu;
X2000Ccu *x2000_ccu_create(MemoryRegion *sysmem, qemu_irq *periph_irq,
                           qemu_irq *mbox_irq, qemu_irq *ost_irq,
                           X2000CpuStart start, X2000CpuSleeping sleeping,
                           void *opaque);
qemu_irq x2000_ccu_periph_irq(X2000Ccu *s, int cpu);
qemu_irq x2000_ccu_ost_irq(X2000Ccu *s, int cpu);
void x2000_ccu_refresh(void);
void x2000_cpu_features(uint32_t value);
uint32_t x2000_ccu_features(void);
void x2000_ccu_stats(GString *out);

/* dsi.c */
void x2000_dsi_create(MemoryRegion *sysmem);
void x2000_dsi_panel_reset(int level);
void x2000_dsi_stats(GString *out);

/* Watchdog PCLK parent changes. */
void x2000_cpm_exposure_json(GString *out);
uint64_t x2000_cpm_pclk_hz(void);
uint64_t x2000_cpm_wdt_rtc_hz(void);
void x2000_wdt_clock_update(void);

/* USB CPM reset and operational clock state. */
bool x2000_cpm_usb_reset(void);
bool x2000_cpm_usb_enabled(void);
void x2000_usb_clock_update(void);

#endif
