/*
 * Host-side control of the Q2's inputs and sensors, for scripted tests.
 *
 * Attach a chardev with id "q2ctl", e.g.
 *   -chardev socket,id=q2ctl,path=/w/ctl.sock,server=on,wait=off
 * and send newline-terminated commands; each gets "ok" or "error: ...":
 *
 *   key power|up|down|prev|next down|up    press or release a button
 *   jack 3.5|4.4 in|out                     headphone jack detect
 *   battery MV PERCENT                      AXP2101 and CW2015 readings
 *   battery model                           battery from the energy model again
 *   power                                   energy per component, wakeups
 *   profile [reset]                         CPU samples per thread
 *   usb in|out, usb                         USB cable; RNDIS host state
 *   nand ecc PAGE STATE|program PAGE on/off|erase BLOCK on/off|bad BLOCK|clear
 *   audio                                   playback state and counters
 *   ccu                                     CPU reset, sleep and IRQ routing
 *   gpio                                    shared-shadow interleaving count
 *   dpu                                     frames, descriptor and clock timing
 *   dsi                                     panel commands, state and digest
 *   pwm CHANNEL                             output duty fraction
 *   adc CHANNEL VALUE                       SADC input (0-1023)
 *   wheel POS | wheel up                    touch the wheel at 1-200, release
 *   wheel spin FROM TO MS                   slide FROM->TO over MS (10 ms scan)
 *
 * Buttons (keyboard_gpio_add.sh): PE31 power, PB17 down, PB16 previous,
 * PB18 up are active low; PE26 next is active high. Jacks (device.md): PA07
 * 3.5 mm and PA08 4.4 mm, 0 = plugged.
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "x2000.h"

typedef struct {
    const char *name;
    int port, pin;
    bool active_low;
} Q2Key;

static const Q2Key keys[] = {
    { "power", 4, 31, true },
    { "down", 1, 17, true },
    { "prev", 1, 16, true },
    { "up", 1, 18, true },
    { "next", 4, 26, false },
};

typedef struct {
    CharBackend chr;
    X2000Gpio *gpio;
    I2CSlave *axp, *cw;
    char line[256];
    int len;
} Q2Ctl;

static const char *ctl_exec(Q2Ctl *s, char **argv, int argc)
{
    static GString *reply;

    if (!reply) {
        reply = g_string_new(NULL);
    }
    if (argc >= 2 && !strcmp(argv[0], "nand")) {
        return x2000_nand_control(argc - 1, argv + 1);
    }
    if (argc == 2 && !strcmp(argv[0], "pwm")) {
        char *end;
        long channel = strtol(argv[1], &end, 10);

        if (!*argv[1] || *end || channel < 0 || channel >= 16) {
            return "error: usage: pwm CHANNEL(0-15)";
        }
        g_string_printf(reply, "ok %.9f", x2000_pwm_duty(channel));
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "ccu")) {
        g_string_assign(reply, "ok ");
        x2000_ccu_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "gpio")) {
        g_string_assign(reply, "ok ");
        x2000_gpio_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "dpu")) {
        g_string_assign(reply, "ok ");
        x2000_dpu_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "dsi")) {
        g_string_assign(reply, "ok ");
        x2000_dsi_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "dac")) {
        g_string_assign(reply, "ok ");
        x2000_cs43131_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "audio")) {
        g_string_assign(reply, "ok ");
        x2000_audio_stats(reply);
        return reply->str;
    }
    if (argc >= 1 && !strcmp(argv[0], "profile")) {
        g_string_assign(reply, "ok ");
        x2000_prof_report(reply, argc == 2 && !strcmp(argv[1], "reset"));
        return reply->str;
    }
    if (argc == 2 && !strcmp(argv[0], "usb")) {
        if (strcmp(argv[1], "in") && strcmp(argv[1], "out")) {
            return "error: usage: usb in|out";
        }
        x2000_usb_plug(!strcmp(argv[1], "in"));
        x2000_axp2101_set_usb(s->axp, !strcmp(argv[1], "in"));
        return "ok";
    }
    if (argc == 1 && !strcmp(argv[0], "usb")) {
        g_string_assign(reply, "ok ");
        x2000_usb_stats(reply);
        return reply->str;
    }
    if (argc == 1 && !strcmp(argv[0], "power")) {
        g_string_assign(reply, "ok ");
        x2000_power_report(reply);
        return reply->str;
    }
    if (argc == 2 && !strcmp(argv[0], "battery") &&
        !strcmp(argv[1], "model")) {
        x2000_power_battery_manual(false);
        return "ok";
    }
    if (argc == 3 && !strcmp(argv[0], "key")) {
        bool press = !strcmp(argv[2], "down");

        if (!press && strcmp(argv[2], "up")) {
            return "error: key state must be down or up";
        }
        for (int i = 0; i < ARRAY_SIZE(keys); i++) {
            if (!strcmp(argv[1], keys[i].name)) {
                x2000_gpio_drive(s->gpio, keys[i].port, keys[i].pin,
                                 press != keys[i].active_low);
                return "ok";
            }
        }
        return "error: unknown key";
    }
    if (argc == 3 && !strcmp(argv[0], "jack")) {
        int pin = !strcmp(argv[1], "3.5") ? 7 : !strcmp(argv[1], "4.4") ? 8 : -1;

        if (pin < 0 || (strcmp(argv[2], "in") && strcmp(argv[2], "out"))) {
            return "error: usage: jack 3.5|4.4 in|out";
        }
        x2000_gpio_drive(s->gpio, 0, pin, !strcmp(argv[2], "out"));
        return "ok";
    }
    if (argc == 2 && !strcmp(argv[0], "wheel")) {
        x2000_wheel_touch(!strcmp(argv[1], "up") ? -1 : atoi(argv[1]));
        return "ok";
    }
    if (argc == 5 && !strcmp(argv[0], "wheel") && !strcmp(argv[1], "spin")) {
        x2000_wheel_spin(atoi(argv[2]), atoi(argv[3]), atoi(argv[4]));
        return "ok";
    }
    if (argc == 3 && !strcmp(argv[0], "adc")) {
        x2000_sadc_set(atoi(argv[1]), strtoul(argv[2], NULL, 0));
        return "ok";
    }
    if (argc == 3 && !strcmp(argv[0], "battery")) {
        unsigned mv = strtoul(argv[1], NULL, 10);
        unsigned pct = strtoul(argv[2], NULL, 10);

        if (mv < 2500 || mv > 4500 || pct > 100) {
            return "error: usage: battery MV(2500-4500) PERCENT";
        }
        x2000_power_battery_manual(true);
        x2000_axp2101_set_battery(s->axp, mv, pct);
        x2000_cw2015_set_battery(s->cw, mv, pct);
        return "ok";
    }
    return "error: unknown command";
}

static int ctl_can_read(void *opaque)
{
    return 1;
}

static void ctl_read(void *opaque, const uint8_t *buf, int size)
{
    Q2Ctl *s = opaque;

    for (int i = 0; i < size; i++) {
        if (buf[i] == '\r') {
            continue;
        }
        if (buf[i] != '\n') {
            if (s->len < sizeof(s->line) - 1) {
                s->line[s->len++] = buf[i];
            }
            continue;
        }
        s->line[s->len] = 0;
        s->len = 0;
        g_auto(GStrv) argv = g_strsplit_set(s->line, " \t", -1);
        char *words[8];
        int argc = 0;
        for (int j = 0; argv[j] && argc < ARRAY_SIZE(words); j++) {
            if (*argv[j]) {
                words[argc++] = argv[j];
            }
        }
        if (!argc) {
            continue;
        }
        g_autofree char *reply = g_strdup_printf("%s\n",
                                                 ctl_exec(s, words, argc));
        qemu_chr_fe_write_all(&s->chr, (uint8_t *)reply, strlen(reply));
    }
}

void x2000_ctl_create(X2000Gpio *gpio, I2CSlave *axp, I2CSlave *cw)
{
    Q2Ctl *s = g_new0(Q2Ctl, 1);
    Chardev *chr = qemu_chr_find("q2ctl");

    s->gpio = gpio;
    s->axp = axp;
    s->cw = cw;
    /* Idle levels: buttons released, jacks empty. */
    for (int i = 0; i < ARRAY_SIZE(keys); i++) {
        x2000_gpio_drive(gpio, keys[i].port, keys[i].pin, keys[i].active_low);
    }
    if (chr) {
        qemu_chr_fe_init(&s->chr, chr, &error_fatal);
        qemu_chr_fe_set_handlers(&s->chr, ctl_can_read, ctl_read, NULL, NULL,
                                 s, NULL, true);
    }
}
