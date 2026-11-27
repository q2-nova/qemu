/*
 * Ingenic X2000 (Shanling Q2) machine: shared declarations.
 *
 * Register layouts are taken from the stock Q2 V1.32 kernel's drivers
 * (disassembled; see docs/qemu.md), not from a datasheet.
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

typedef struct X2000Ost X2000Ost;
X2000Ost *x2000_ost_create(MemoryRegion *sysmem, qemu_irq *cpu_irq);

void x2000_cpm_create(MemoryRegion *sysmem);
uint64_t x2000_cpm_i2s_hz(hwaddr cdr);
bool x2000_cpm_audio_enabled(void);

typedef struct X2000Gpio X2000Gpio;
typedef void (*X2000GpioOut)(void *opaque, int port, int pin, int level);
X2000Gpio *x2000_gpio_create(MemoryRegion *sysmem, X2000Intc *intc,
                             X2000GpioOut out_cb, void *opaque);
qemu_irq x2000_gpio_input(X2000Gpio *s, int port, int pin);
void x2000_gpio_drive(X2000Gpio *s, int port, int pin, int level);

#define TYPE_X2000_AXP2101 "x2000-axp2101"

const char *x2000_nand_control(int argc, char **argv);
void x2000_sfc_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_rtc_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_msc_create(hwaddr base, qemu_irq irq, int sd_index);
uint64_t x2000_cpm_lcd_hz(void);
void x2000_gpio_stats(GString *out);
void x2000_dpu_stats(GString *out);
void x2000_dpu_create(MemoryRegion *sysmem, qemu_irq irq);

typedef struct X2000I2c X2000I2c;
X2000I2c *x2000_i2c_create(MemoryRegion *sysmem, int n, qemu_irq irq);
I2CBus *x2000_i2c_bus(X2000I2c *s);

#define TYPE_X2000_CW2015 "x2000-cw2015"
#define TYPE_X2000_CS43131 "x2000-cs43131"
void x2000_cw2015_set_battery(I2CSlave *dev, unsigned mv, unsigned pct);
void x2000_axp2101_set_battery(I2CSlave *dev, unsigned mv, unsigned pct);
void x2000_axp2101_set_usb(I2CSlave *dev, bool present);
void x2000_ctl_create(X2000Gpio *gpio, I2CSlave *axp, I2CSlave *cw);
void x2000_audio_create(MemoryRegion *sysmem, qemu_irq irq, const char *wav);
void x2000_audio_stats(GString *out);
void x2000_audio_sync(void);
void x2000_cs43131_reset(int level);
void x2000_cs43131_stats(GString *out);
void x2000_misc_create(MemoryRegion *sysmem, qemu_irq sadc_irq);
double x2000_pwm_duty(int channel);
void x2000_sadc_set(int channel, unsigned value);

#define TYPE_X2000_CST816 "x2000-cst816"
void x2000_wheel_create(I2CBus *bus, X2000Gpio *gpio);
void x2000_wheel_touch(int pos);
void x2000_wheel_spin(int from, int to, int ms);
void x2000_wheel_reset(int level);

/* power.c */
void x2000_power_init(const char *trace, const char *model);
void x2000_power_battery(I2CSlave *axp, I2CSlave *cw);
void x2000_power_battery_manual(bool manual);
double x2000_power_param(const char *name);
int x2000_power_component(const char *name, const char *state, double ma);
void x2000_power_set(int id, const char *state, double ma);
void x2000_power_pulse(int id, const char *state, double ma, int64_t ns,
                       const char *idle, double idle_ma);
void x2000_power_cpu_off(int n, bool off);
qemu_irq x2000_power_irq_probe(qemu_irq target, int comp);
void x2000_power_report(GString *out);

/* prof.c */
void x2000_prof_create(CPUState **cpus);
void x2000_prof_report(GString *out, bool reset);

/* usb.c */
void x2000_usb_create(MemoryRegion *sysmem, qemu_irq irq);
void x2000_usb_plug(bool plugged);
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
void x2000_ccu_stats(GString *out);

/* dsi.c */
void x2000_dsi_create(MemoryRegion *sysmem);
void x2000_dsi_stats(GString *out);

/* Watchdog PCLK parent changes. */
uint64_t x2000_cpm_pclk_hz(void);
void x2000_wdt_clock_update(void);

/* USB CPM reset and operational clock state. */
bool x2000_cpm_usb_reset(void);
bool x2000_cpm_usb_enabled(void);
void x2000_usb_clock_update(void);

#endif
