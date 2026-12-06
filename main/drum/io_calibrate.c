/**
 * @file      io_calibrate.c
 * @brief     Interactive wiring calibration over the USB serial console.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <limits.h>
#include <stdarg.h>
#include "io_calibrate.h"
#include "ext_i2c.h"
#include "pcf8575.h"
#include "ads1115.h"
#include "sd_card.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"

static const char *TAG = "io_cal";

#define NUM_BUTTONS     16          // drum pads
#define NUM_FUNC        4           // extra function buttons
#define NUM_LEDS        16
#define NUM_SLIDERS     4
#define NUM_POTS        4
#define NUM_SWITCH      8

#define MAX_EXP         8           // PCF8575 0x20-0x27
#define MAX_ADC         4           // ADS1115 0x48-0x4B
#define MAX_ANALOG      (MAX_ADC * 4)

#define POLL_MS         5
#define DEBOUNCE_MS     20          // a press must still read low after this long
#define RELEASE_MS      50          // ...and read high this long to count as released
#define MIN_SWEEP_MV    500         // smallest swing that counts as "this one moved"
#define END_TOLERANCE   10          // % of the swing: how close to an end "left at minimum" must be
#define TEST_POLL_MS    10
#define TEST_ANALOG_MS  100
#define TEST_PRINT_PCT  3           // print an analog value when it moves this many %

#define MAP_FILE        SD_MOUNT_POINT "/io_map.h"

typedef struct { int8_t exp; int8_t bit; } pin_ref_t;                    // exp -1 = not wired
typedef struct { int8_t adc; int8_t ch; int lo_mv; int hi_mv; } ana_ref_t; // adc -1 = not wired

static pcf8575_handle_t s_exp[MAX_EXP];
static int s_nexp;
static uint16_t s_latch[MAX_EXP];           // last value written; 1 = released (input / LED off)
static ads1115_handle_t s_adc[MAX_ADC];
static uint8_t s_adc_addr[MAX_ADC];
static int s_nadc;

static pin_ref_t s_buttons[NUM_BUTTONS];
static pin_ref_t s_func[NUM_FUNC];
static pin_ref_t s_switch_a[NUM_SWITCH];
static pin_ref_t s_switch_b[NUM_SWITCH];
static pin_ref_t s_leds[NUM_LEDS];
static ana_ref_t s_sliders[NUM_SLIDERS];
static ana_ref_t s_pots[NUM_POTS];

typedef struct { const char *name; pin_ref_t *pins; int count; } pin_group_t;
static const pin_group_t PIN_GROUPS[] = {
    { "Button", s_buttons, NUM_BUTTONS },
    { "Function button", s_func, NUM_FUNC },
    { "Switch A position", s_switch_a, NUM_SWITCH },
    { "Switch B position", s_switch_b, NUM_SWITCH },
    { "LED", s_leds, NUM_LEDS },
};
enum { GRP_BUTTONS, GRP_FUNC, GRP_SWITCH_A, GRP_SWITCH_B, GRP_LEDS, NUM_PIN_GROUPS };

typedef struct { const char *name; ana_ref_t *refs; int count; } ana_group_t;
static const ana_group_t ANA_GROUPS[] = {
    { "Slider", s_sliders, NUM_SLIDERS },
    { "Pot", s_pots, NUM_POTS },
};

// ---------------------------------------------------------------------------
// Console: raw key reads from the USB-Serial-JTAG driver, prompts via printf.
// ---------------------------------------------------------------------------
static bool s_last_cr;

static void console_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        cfg.rx_buffer_size = 256;
        ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    }
    usb_serial_jtag_vfs_use_driver();       // printf now goes through the same driver
}

/** One key, or -1 on timeout. CR, LF and CRLF all come back as a single '\n'. */
static int key_get(TickType_t wait)
{
    for (;;) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, wait) != 1) {
            return -1;
        }
        if (c == '\n' && s_last_cr) {      // second half of CRLF
            s_last_cr = false;
            continue;
        }
        s_last_cr = (c == '\r');
        return c == '\r' ? '\n' : c;
    }
}

static void key_flush(void)
{
    while (key_get(0) >= 0) {
    }
}

/** Blocking line read with echo and backspace. */
static void read_line(char *buf, size_t n)
{
    size_t len = 0;
    fflush(stdout);
    for (;;) {
        int c = key_get(portMAX_DELAY);
        if (c == '\n') {
            break;
        }
        if ((c == '\b' || c == 127) && len) {
            len--;
            printf("\b \b");
        } else if (isprint(c) && len + 1 < n) {
            buf[len++] = (char)c;
            putchar(c);
        }
        fflush(stdout);
    }
    buf[len] = '\0';
    printf("\n");
}

static void prompt(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void prompt(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    fflush(stdout);
}

// ---------------------------------------------------------------------------
// Expander pins
// ---------------------------------------------------------------------------
static const char *pin_name(pin_ref_t p, char *buf, size_t n)
{
    if (p.exp < 0) {
        snprintf(buf, n, "not wired");
    } else {
        snprintf(buf, n, "0x%02X P%d%d", pcf8575_address(s_exp[p.exp]), p.bit / 8, p.bit % 8);
    }
    return buf;
}

/** Which labelled control owns this pin (NULL if free); *num gets its 0-based index. */
static const pin_group_t *pin_owner(int e, int b, int *num)
{
    for (size_t g = 0; g < sizeof(PIN_GROUPS) / sizeof(PIN_GROUPS[0]); g++) {
        for (int i = 0; i < PIN_GROUPS[g].count; i++) {
            if (PIN_GROUPS[g].pins[i].exp == e && PIN_GROUPS[g].pins[i].bit == b) {
                *num = i;
                return &PIN_GROUPS[g];
            }
        }
    }
    return NULL;
}

static bool read_all(uint16_t in[MAX_EXP])
{
    for (int e = 0; e < s_nexp; e++) {
        if (pcf8575_read(s_exp[e], &in[e]) != ESP_OK) {
            return false;
        }
    }
    return true;
}

static void write_latches(void)
{
    for (int e = 0; e < s_nexp; e++) {
        pcf8575_write(s_exp[e], s_latch[e]);
    }
}

static void release_all(void)
{
    for (int e = 0; e < s_nexp; e++) {
        s_latch[e] = 0xFFFF;
    }
    write_latches();
}

/**
 * Wait for a pin that is high in `rest` to go low and stay low DEBOUNCE_MS.
 * Returns 0 with the pin in *out, or the (lower-case) key the user typed.
 */
static int wait_for_press(const uint16_t rest[MAX_EXP], pin_ref_t *out)
{
    uint16_t prev[MAX_EXP], cur[MAX_EXP];
    key_flush();
    while (!read_all(prev)) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
    for (;;) {
        int c = key_get(0);
        if (c >= 0 && c != '\n') {
            return tolower(c);
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        if (!read_all(cur)) {
            continue;
        }
        for (int e = 0; e < s_nexp; e++) {
            uint16_t fell = prev[e] & ~cur[e] & rest[e];
            if (!fell) {
                continue;
            }
            int b = __builtin_ctz(fell);
            vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
            uint16_t v;
            if (pcf8575_read(s_exp[e], &v) == ESP_OK && !(v & (1u << b))) {
                out->exp = (int8_t)e;
                out->bit = (int8_t)b;
                return 0;
            }
        }
        memcpy(prev, cur, sizeof(prev));
    }
}

static void wait_for_release(pin_ref_t p)
{
    int high_ms = 0;
    while (high_ms < RELEASE_MS) {
        uint16_t v;
        if (pcf8575_read(s_exp[p.exp], &v) == ESP_OK && (v & (1u << p.bit))) {
            high_ms += POLL_MS;
        } else {
            high_ms = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

// ---------------------------------------------------------------------------
// Analog channels (global index g = adc * 4 + channel)
// ---------------------------------------------------------------------------
static int read_mv(int g)
{
    int mv;
    return ads1115_read_mv(s_adc[g / 4], g % 4, &mv) == ESP_OK ? mv : -1;
}

static const char *ana_name(int g, char *buf, size_t n)
{
    snprintf(buf, n, "0x%02X AIN%d", s_adc_addr[g / 4], g % 4);
    return buf;
}

static const ana_group_t *ana_owner(int g, int *num)
{
    for (size_t k = 0; k < sizeof(ANA_GROUPS) / sizeof(ANA_GROUPS[0]); k++) {
        for (int i = 0; i < ANA_GROUPS[k].count; i++) {
            const ana_ref_t *r = &ANA_GROUPS[k].refs[i];
            if (r->adc >= 0 && r->adc * 4 + r->ch == g) {
                *num = i;
                return &ANA_GROUPS[k];
            }
        }
    }
    return NULL;
}

// ---------------------------------------------------------------------------
// Steps
// ---------------------------------------------------------------------------
static void calibrate_buttons(const pin_group_t *grp)
{
    char nb[24];
    uint16_t rest[MAX_EXP];
    while (!read_all(rest)) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }

    printf("\n==== %sS (%d) ====\n"
           "Press each one when asked. Don't touch the 8-position switches during this step.\n"
           "Keys: [s]kip this one, [b]ack one, [d]one with this group.\n", grp->name, grp->count);
    for (int e = 0; e < s_nexp; e++) {
        for (int b = 0; b < 16; b++) {
            int num;
            if (!(rest[e] & (1u << b)) && !pin_owner(e, b, &num)) {
                pin_ref_t p = { (int8_t)e, (int8_t)b };
                printf("  note: %s reads LOW at rest (switch position, or a short) - ignored here\n",
                       pin_name(p, nb, sizeof(nb)));
            }
        }
    }

    int i = 0;
    while (i < grp->count) {
        prompt("\n%s %d/%d: press it ... ", grp->name, i + 1, grp->count);
        pin_ref_t p;
        int r = wait_for_press(rest, &p);
        if (r == 's') {
            grp->pins[i] = (pin_ref_t){ -1, -1 };
            printf("skipped\n");
            i++;
        } else if (r == 'b') {
            if (i > 0) {
                i--;
                grp->pins[i] = (pin_ref_t){ -1, -1 };
            }
            printf("back to %s %d\n", grp->name, i + 1);
        } else if (r == 'd') {
            printf("done\n");
            break;
        } else if (r == 0) {
            int num;
            const pin_group_t *owner = pin_owner(p.exp, p.bit, &num);
            if (owner && !(owner->pins == grp->pins && num == i)) {
                printf("that's %s (already %s %d) - press %s %d\n",
                       pin_name(p, nb, sizeof(nb)), owner->name, num + 1, grp->name, i + 1);
                wait_for_release(p);
                continue;
            }
            grp->pins[i] = p;
            printf("-> %s\n", pin_name(p, nb, sizeof(nb)));
            wait_for_release(p);
            i++;
        }
    }
}

/**
 * Each position is found as the free pin that reads low when Enter is pressed.
 * The other switch also holds one free pin low, so prefer pins that changed
 * while the user was turning; if nothing changed, ask for a click away and back.
 */
static void calibrate_switch(const pin_group_t *grp)
{
    char nb[24];
    printf("\n==== %sS (8-position switch) ====\n"
           "Turn to the asked position, then press Enter. Keys: [s]kip this switch, [b]ack one.\n",
           grp->name);

    int k = 0;
    while (k < grp->count) {
        prompt("Position %d/%d: turn there, press Enter ... ", k + 1, grp->count);
        uint16_t first[MAX_EXP], in[MAX_EXP], changed[MAX_EXP] = {0};
        while (!read_all(first)) {
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
        key_flush();
        int c;
        for (;;) {
            if (read_all(in)) {
                for (int e = 0; e < s_nexp; e++) {
                    changed[e] |= first[e] ^ in[e];
                }
            }
            c = key_get(0);
            if (c >= 0) {
                c = tolower(c);
                if (c == '\n' || c == 's' || c == 'b') {
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
        if (c == 's') {
            printf("switch skipped\n");
            for (; k < grp->count; k++) {
                grp->pins[k] = (pin_ref_t){ -1, -1 };
            }
            return;
        }
        if (c == 'b') {
            if (k > 0) {
                k--;
                grp->pins[k] = (pin_ref_t){ -1, -1 };
            }
            printf("back to position %d\n", k + 1);
            continue;
        }

        pin_ref_t any = { -1, -1 }, moved = { -1, -1 };
        int n_any = 0, n_moved = 0;
        for (int e = 0; e < s_nexp; e++) {
            for (int b = 0; b < 16; b++) {
                int num;
                if ((in[e] & (1u << b)) || pin_owner(e, b, &num)) {
                    continue;
                }
                pin_ref_t p = { (int8_t)e, (int8_t)b };
                any = p;
                n_any++;
                if (changed[e] & (1u << b)) {
                    moved = p;
                    n_moved++;
                }
            }
        }
        pin_ref_t hit = n_moved == 1 ? moved : (n_moved == 0 && n_any == 1) ? any : (pin_ref_t){ -1, -1 };
        if (hit.exp >= 0) {
            grp->pins[k] = hit;
            printf("-> %s\n", pin_name(hit, nb, sizeof(nb)));
            k++;
        } else if (n_any == 0) {
            printf("\n  no free pin reads low - is the switch common wired to GND? try again\n");
        } else if (n_moved == 0) {
            printf("\n  can't tell which contact is this switch - click it one position away and back, then Enter\n");
        } else {
            printf("\n  %d contacts closed together - is a button held? try again\n", n_moved);
        }
    }
}

static void calibrate_analog(const ana_group_t *grp)
{
    char nb[24];
    printf("\n==== %sS ====\n"
           "Sweep the control end to end a couple of times, leave it at its MINIMUM\n"
           "(the end that should read 0%%), then press Enter. Keys: [s]kip, [b]ack.\n",
           grp->name);

    int i = 0;
    while (i < grp->count) {
        prompt("\n%s %d/%d: sweep, park at minimum, press Enter ... ", grp->name, i + 1, grp->count);
        int lo[MAX_ANALOG], hi[MAX_ANALOG], now[MAX_ANALOG];
        for (int g = 0; g < MAX_ANALOG; g++) {
            lo[g] = INT_MAX;
            hi[g] = INT_MIN;
            now[g] = -1;
        }
        key_flush();
        int c;
        for (;;) {
            for (int g = 0; g < s_nadc * 4; g++) {
                int v = read_mv(g);
                if (v >= 0) {
                    now[g] = v;
                    lo[g] = v < lo[g] ? v : lo[g];
                    hi[g] = v > hi[g] ? v : hi[g];
                }
            }
            c = key_get(0);
            if (c >= 0) {
                c = tolower(c);
                if (c == '\n' || c == 's' || c == 'b') {
                    break;
                }
            }
            vTaskDelay(1);
        }
        if (c == 's') {
            grp->refs[i] = (ana_ref_t){ -1, -1, 0, 0 };
            printf("skipped\n");
            i++;
            continue;
        }
        if (c == 'b') {
            if (i > 0) {
                i--;
                grp->refs[i] = (ana_ref_t){ -1, -1, 0, 0 };
            }
            printf("back to %s %d\n", grp->name, i + 1);
            continue;
        }

        int best = -1;
        for (int g = 0; g < s_nadc * 4; g++) {
            if (now[g] >= 0 && (best < 0 || hi[g] - lo[g] > hi[best] - lo[best])) {
                best = g;
            }
        }
        int span = best >= 0 ? hi[best] - lo[best] : 0;
        if (span < MIN_SWEEP_MV) {
            printf("\n  nothing moved enough (biggest swing %d mV) - try again\n", span);
            continue;
        }
        int num;
        const ana_group_t *owner = ana_owner(best, &num);
        if (owner && !(owner == grp && num == i)) {
            printf("\n  that's %s, already %s %d - move %s %d\n",
                   ana_name(best, nb, sizeof(nb)), owner->name, num + 1, grp->name, i + 1);
            continue;
        }
        int from_lo = now[best] - lo[best];
        int from_hi = hi[best] - now[best];
        if (from_lo > span * END_TOLERANCE / 100 && from_hi > span * END_TOLERANCE / 100) {
            printf("\n  %s moved, but it was mid-travel when you pressed Enter - park it at the minimum end\n",
                   ana_name(best, nb, sizeof(nb)));
            continue;
        }
        ana_ref_t r = { (int8_t)(best / 4), (int8_t)(best % 4), now[best], from_hi > from_lo ? hi[best] : lo[best] };
        grp->refs[i] = r;
        printf("\n  -> %s  min end %d mV, max end %d mV%s\n", ana_name(best, nb, sizeof(nb)),
               r.lo_mv, r.hi_mv, r.hi_mv < r.lo_mv ? "  (reversed, handled)" : "");
        i++;
    }
}

static void calibrate_leds(void)
{
    char line[16], nb[24];
    printf("\n==== LEDS ====\n"
           "Each free pin is pulled low in turn. Type the number of the LED that lit (1-%d)\n"
           "and press Enter. Enter alone = nothing lit, d + Enter = done with LEDs.\n", NUM_LEDS);

    int found = 0;
    for (int e = 0; e < s_nexp && found < NUM_LEDS; e++) {
        for (int b = 0; b < 16 && found < NUM_LEDS; b++) {
            int num;
            if (pin_owner(e, b, &num)) {
                continue;
            }
            pin_ref_t p = { (int8_t)e, (int8_t)b };
            s_latch[e] = (uint16_t)(0xFFFF & ~(1u << b));
            write_latches();
            bool stop = false;
            for (;;) {
                prompt("  %s low -> LED #? ", pin_name(p, nb, sizeof(nb)));
                read_line(line, sizeof(line));
                if (!line[0]) {
                    break;
                }
                if (tolower((unsigned char)line[0]) == 'd') {
                    stop = true;
                    break;
                }
                int n = atoi(line);
                if (n < 1 || n > NUM_LEDS) {
                    printf("  type 1-%d, Enter for nothing, or d\n", NUM_LEDS);
                } else if (s_leds[n - 1].exp >= 0) {
                    printf("  LED %d is already %s - type another number or Enter\n",
                           n, pin_name(s_leds[n - 1], nb, sizeof(nb)));
                } else {
                    s_leds[n - 1] = p;
                    found++;
                    break;
                }
            }
            release_all();
            if (stop) {
                e = s_nexp;
                break;
            }
        }
    }

    if (!found) {
        printf("  No LEDs found. The PCF8575 can only SINK current: wire 3.3V -> resistor -> LED anode,\n"
               "  LED cathode -> expander pin. An LED from the pin to GND will never light.\n");
    }
    for (int i = 0; i < NUM_LEDS; i++) {
        if (s_leds[i].exp < 0) {
            printf("  LED %d: not found\n", i + 1);
        }
    }
}

// ---------------------------------------------------------------------------
// Output
// ---------------------------------------------------------------------------
static void emit_pins(FILE *f, const char *name, const pin_ref_t *pins, int n)
{
    char nb[24];
    fprintf(f, "static const io_pin_t %s[%d] = {\n", name, n);
    for (int i = 0; i < n; i++) {
        uint8_t addr = pins[i].exp >= 0 ? pcf8575_address(s_exp[pins[i].exp]) : 0;
        int bit = pins[i].exp >= 0 ? pins[i].bit : 0;
        fprintf(f, "    {0x%02X, %2d},   // %2d: %s\n", addr, bit, i + 1, pin_name(pins[i], nb, sizeof(nb)));
    }
    fprintf(f, "};\n\n");
}

static void emit_analog(FILE *f, const char *name, const ana_ref_t *refs, int n)
{
    fprintf(f, "static const io_analog_t %s[%d] = {\n", name, n);
    for (int i = 0; i < n; i++) {
        const ana_ref_t *r = &refs[i];
        if (r->adc < 0) {
            fprintf(f, "    {0x00, 0,    0,    0},   // %d: not wired\n", i + 1);
        } else {
            fprintf(f, "    {0x%02X, %d, %4d, %4d},   // %d: AIN%d\n",
                    s_adc_addr[r->adc], r->ch, r->lo_mv, r->hi_mv, i + 1, r->ch);
        }
    }
    fprintf(f, "};\n\n");
}

static void emit_map(FILE *f)
{
    fprintf(f,
            "// io_map.h - generated by io_calibrate (CONFIG_DRUM_IO_CALIBRATION). Re-run to regenerate.\n"
            "#pragma once\n"
            "#include <stdint.h>\n\n"
            "// PCF8575 address + bit (0-7 = P00-P07, 8-15 = P10-P17). addr 0x00 = not wired.\n"
            "// Buttons and switch are active low; LEDs light when their bit is written 0.\n"
            "typedef struct { uint8_t addr; uint8_t bit; } io_pin_t;\n\n"
            "// ADS1115 address + channel, with the mV read at the control's min and max end.\n"
            "// max_mv < min_mv means the control is wired reversed. addr 0x00 = not wired.\n"
            "typedef struct { uint8_t addr; uint8_t ch; int16_t min_mv; int16_t max_mv; } io_analog_t;\n\n"
            "#define IO_NUM_BUTTONS %d\n#define IO_NUM_FUNC_BUTTONS %d\n#define IO_NUM_LEDS %d\n"
            "#define IO_NUM_SWITCH %d\n#define IO_NUM_SLIDERS %d\n#define IO_NUM_POTS %d\n\n",
            NUM_BUTTONS, NUM_FUNC, NUM_LEDS, NUM_SWITCH, NUM_SLIDERS, NUM_POTS);
    emit_pins(f, "IO_BUTTONS", s_buttons, NUM_BUTTONS);
    emit_pins(f, "IO_FUNC_BUTTONS", s_func, NUM_FUNC);
    emit_pins(f, "IO_LEDS", s_leds, NUM_LEDS);
    emit_pins(f, "IO_SWITCH_A", s_switch_a, NUM_SWITCH);
    emit_pins(f, "IO_SWITCH_B", s_switch_b, NUM_SWITCH);
    emit_analog(f, "IO_SLIDERS", s_sliders, NUM_SLIDERS);
    emit_analog(f, "IO_POTS", s_pots, NUM_POTS);
}

/** Print the map to the console, framed so it can be cut out of a monitor log. */
static void print_map(void)
{
    printf("\n----- BEGIN io_map.h -----\n");
    emit_map(stdout);
    printf("----- END io_map.h -----\n");
    fflush(stdout);
}

// ---------------------------------------------------------------------------
// Live test: button N lights LED N, switch and analog changes print.
// ---------------------------------------------------------------------------
static int analog_pct(const ana_ref_t *r, int mv)
{
    int span = r->hi_mv - r->lo_mv;
    if (!span) {
        return 0;
    }
    int pct = (mv - r->lo_mv) * 100 / span;
    return pct < 0 ? 0 : pct > 100 ? 100 : pct;
}

static bool pin_low(const uint16_t in[MAX_EXP], pin_ref_t p)
{
    return p.exp >= 0 && !(in[p.exp] & (1u << p.bit));
}

static void live_test(void)
{
    printf("\n==== LIVE TEST ====\n"
           "Press button N -> LED N lights. Function buttons, switches and sliders/pots print below.\n"
           "Type p to print io_map.h again.\n"
           "Reset the board to leave (turn CONFIG_DRUM_IO_CALIBRATION off for normal startup).\n\n");
    key_flush();

    uint32_t prev_buttons = 0, prev_func = 0;
    int prev_switch[2] = { -2, -2 };
    const pin_group_t *switches[2] = { &PIN_GROUPS[GRP_SWITCH_A], &PIN_GROUPS[GRP_SWITCH_B] };
    int prev_pct[NUM_SLIDERS + NUM_POTS];
    for (int i = 0; i < NUM_SLIDERS + NUM_POTS; i++) {
        prev_pct[i] = -100;
    }
    int analog_ms = 0;

    for (;;) {
        if (tolower(key_get(0)) == 'p') {
            print_map();
        }

        uint16_t in[MAX_EXP];
        if (read_all(in)) {
            uint32_t down = 0, func = 0;
            for (int i = 0; i < NUM_BUTTONS; i++) {
                down |= (uint32_t)pin_low(in, s_buttons[i]) << i;
            }
            for (int i = 0; i < NUM_FUNC; i++) {
                func |= (uint32_t)pin_low(in, s_func[i]) << i;
            }

            if (down != prev_buttons) {
                for (int e = 0; e < s_nexp; e++) {
                    s_latch[e] = 0xFFFF;
                }
                for (int i = 0; i < NUM_BUTTONS; i++) {
                    if ((down & (1u << i)) && s_leds[i].exp >= 0) {
                        s_latch[s_leds[i].exp] &= (uint16_t)~(1u << s_leds[i].bit);
                    }
                    if (down & ~prev_buttons & (1u << i)) {
                        printf("Button %d\n", i + 1);
                    }
                }
                write_latches();
                prev_buttons = down;
            }
            for (int i = 0; i < NUM_FUNC; i++) {
                if (func & ~prev_func & (1u << i)) {
                    printf("Function button %d\n", i + 1);
                }
            }
            prev_func = func;

            for (int s = 0; s < 2; s++) {
                int pos = -1;
                for (int k = 0; k < NUM_SWITCH; k++) {
                    if (pin_low(in, switches[s]->pins[k])) {
                        pos = k;
                    }
                }
                if (pos >= 0 && pos != prev_switch[s]) {
                    printf("%s %d\n", switches[s]->name, pos + 1);
                    prev_switch[s] = pos;
                }
            }
        }

        analog_ms += TEST_POLL_MS;
        if (analog_ms >= TEST_ANALOG_MS) {
            analog_ms = 0;
            int idx = 0;
            for (size_t k = 0; k < sizeof(ANA_GROUPS) / sizeof(ANA_GROUPS[0]); k++) {
                for (int i = 0; i < ANA_GROUPS[k].count; i++, idx++) {
                    const ana_ref_t *r = &ANA_GROUPS[k].refs[i];
                    int mv = r->adc >= 0 ? read_mv(r->adc * 4 + r->ch) : -1;
                    if (mv < 0) {
                        continue;
                    }
                    int pct = analog_pct(r, mv);
                    if (abs(pct - prev_pct[idx]) >= TEST_PRINT_PCT) {
                        printf("%s %d: %3d%%\n", ANA_GROUPS[k].name, i + 1, pct);
                        prev_pct[idx] = pct;
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(TEST_POLL_MS));
    }
}

// ---------------------------------------------------------------------------
// Entry
// ---------------------------------------------------------------------------
static void discover(void)
{
    for (uint8_t addr = 0x20; addr <= 0x27 && s_nexp < MAX_EXP; addr++) {
        if (ext_i2c_probe(addr) && pcf8575_open(addr, &s_exp[s_nexp]) == ESP_OK) {
            s_nexp++;
        }
    }
    for (uint8_t addr = 0x48; addr <= 0x4B && s_nadc < MAX_ADC; addr++) {
        if (ext_i2c_probe(addr) && ads1115_open(addr, &s_adc[s_nadc]) == ESP_OK) {
            s_adc_addr[s_nadc++] = addr;
        }
    }
}

static void calib_task(void *arg)
{
    (void)arg;
    console_init();

    // Output sent before the monitor attaches is lost, so wait for the user.
    do {
        printf("\n*** I/O calibration mode *** press Enter to start\n");
    } while (key_get(pdMS_TO_TICKS(3000)) != '\n');

    if (ext_i2c_init() != ESP_OK) {
        printf("External I2C bus not working - see the ext_i2c log above. Stopping.\n");
        vTaskDelete(NULL);
    }
    discover();
    printf("\nFound %d PCF8575 expander(s):", s_nexp);
    for (int e = 0; e < s_nexp; e++) {
        printf(" 0x%02X", pcf8575_address(s_exp[e]));
    }
    printf("\nFound %d ADS1115 ADC(s):", s_nadc);
    for (int a = 0; a < s_nadc; a++) {
        printf(" 0x%02X", s_adc_addr[a]);
    }
    printf("\n");
    if (s_nexp < 4 || s_nadc < 2) {
        printf("  (expected 4 expanders and 2 ADCs - check power/addresses on the missing ones)\n");
    }

    for (int g = 0; g < NUM_PIN_GROUPS; g++) {
        for (int i = 0; i < PIN_GROUPS[g].count; i++) {
            PIN_GROUPS[g].pins[i] = (pin_ref_t){ -1, -1 };
        }
    }
    for (int i = 0; i < NUM_SLIDERS; i++) s_sliders[i] = (ana_ref_t){ -1, -1, 0, 0 };
    for (int i = 0; i < NUM_POTS; i++) s_pots[i] = (ana_ref_t){ -1, -1, 0, 0 };

    if (s_nexp) {
        release_all();
        calibrate_buttons(&PIN_GROUPS[GRP_BUTTONS]);
        calibrate_buttons(&PIN_GROUPS[GRP_FUNC]);
        calibrate_switch(&PIN_GROUPS[GRP_SWITCH_A]);
        calibrate_switch(&PIN_GROUPS[GRP_SWITCH_B]);
    }
    if (s_nadc) {
        calibrate_analog(&ANA_GROUPS[0]);
        calibrate_analog(&ANA_GROUPS[1]);
    }
    if (s_nexp) {
        calibrate_leds();
    }

    print_map();

    if (sd_card_is_mounted()) {
        FILE *f = fopen(MAP_FILE, "w");
        if (f) {
            emit_map(f);
            fclose(f);
            printf("Saved to %s\n", MAP_FILE);
        } else {
            printf("Could not write %s\n", MAP_FILE);
        }
    } else {
        printf("No SD card mounted - copy the block above into main/drum/io_map.h (type p in the live test to reprint it)\n");
    }

    live_test();
}

void io_calibrate_run(void)
{
    ESP_LOGI(TAG, "Starting I/O calibration");
    xTaskCreate(calib_task, "io_cal", 8192, NULL, 5, NULL);
}
