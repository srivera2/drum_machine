/**
 * @file      panel.c
 * @brief     Front panel I/O laid out by io_map.h.
 */
#include <string.h>
#include "panel.h"
#include "ext_i2c.h"
#include "pcf8575.h"
#include "ads1115.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if __has_include("io_map.h")
#include "io_map.h"
#else
#error "main/drum/io_map.h is missing: copy it from the calibration run (/sdcard/io_map.h)"
#endif

static const char *TAG = "panel";

#define POLL_MS             2       // needs CONFIG_FREERTOS_HZ=1000 to actually be 2 ms
#define RELEASE_MS          20      // must read released this long before it can trigger again
#define POLL_TASK_PRIO      5       // above LVGL / app tasks so screen work can't delay polling
#define ANALOG_PERIOD_MS    10
#define ANALOG_TASK_PRIO    2

// LED wiring. 0 = LED lights when its pin is HIGH (this build's wiring);
// 1 = LED lights when the pin is pulled LOW (3.3V -> resistor -> LED -> pin).
#define LED_ACTIVE_LOW      0

#define MAX_EXP             8
#define MAX_ADC             4

typedef struct {
    uint8_t addr;
    pcf8575_handle_t h;
    uint16_t in;            // last read, valid if `ok`
    bool ok;
} exp_t;

typedef struct {
    int8_t exp;             // index into s_exp, -1 = not wired
    uint16_t mask;
} bit_t;

typedef struct {
    int8_t adc;             // index into s_adc, -1 = not wired
    uint8_t ch;
    int min_mv, max_mv;
} ana_t;

static exp_t s_exp[MAX_EXP];
static int s_nexp, s_nexp_ok;
static ads1115_handle_t s_adc[MAX_ADC];
static uint8_t s_adc_addr[MAX_ADC];
static int s_nadc, s_nadc_ok;

static bit_t s_btn[PANEL_NUM_BUTTONS];
static bit_t s_led[PANEL_NUM_LEDS];
static bit_t s_sw[PANEL_NUM_SWITCHES][IO_NUM_SWITCH];
static ana_t s_ana[PANEL_NUM_ANALOG];

static panel_button_cb_t s_cb;
static panel_switch_cb_t s_sw_cb;
static volatile uint16_t s_led_mask;
static volatile uint32_t s_flash_req;      // (request count << 8) | led; a new value starts a flash
static volatile uint32_t s_held;
static volatile int8_t s_sw_pos[PANEL_NUM_SWITCHES] = { -1, -1 };
static volatile int16_t s_ana_permille[PANEL_NUM_ANALOG];

// ---------------------------------------------------------------------------
// Setup: collect every address the map uses, open each once.
// ---------------------------------------------------------------------------
static int exp_find(uint8_t addr)
{
    for (int e = 0; e < s_nexp; e++) {
        if (s_exp[e].addr == addr) {
            return e;
        }
    }
    return -1;
}

static void exp_register(const io_pin_t *pins, int n)
{
    for (int i = 0; i < n; i++) {
        if (pins[i].addr && exp_find(pins[i].addr) < 0 && s_nexp < MAX_EXP) {
            s_exp[s_nexp++].addr = pins[i].addr;
        }
    }
}

static bit_t bit_resolve(const io_pin_t *p)
{
    int e = p->addr ? exp_find(p->addr) : -1;
    if (e < 0 || !s_exp[e].h) {
        return (bit_t){ -1, 0 };
    }
    return (bit_t){ (int8_t)e, (uint16_t)(1u << p->bit) };
}

static int adc_find_or_open(uint8_t addr)
{
    for (int a = 0; a < s_nadc; a++) {
        if (s_adc_addr[a] == addr) {
            return s_adc[a] ? a : -1;
        }
    }
    if (s_nadc >= MAX_ADC) {
        return -1;
    }
    int a = s_nadc++;
    s_adc_addr[a] = addr;
    if (ads1115_open(addr, &s_adc[a]) == ESP_OK) {
        s_nadc_ok++;
        return a;
    }
    ESP_LOGE(TAG, "ADS1115 0x%02X from io_map.h did not open", addr);
    return -1;
}

static ana_t ana_resolve(const io_analog_t *r)
{
    int a = r->addr ? adc_find_or_open(r->addr) : -1;
    if (a < 0 || r->min_mv == r->max_mv) {
        return (ana_t){ -1, 0, 0, 0 };
    }
    return (ana_t){ (int8_t)a, r->ch, r->min_mv, r->max_mv };
}

esp_err_t panel_init(void)
{
    esp_err_t ret = ext_i2c_init();
    if (ret != ESP_OK) {
        return ret;
    }

    exp_register(IO_BUTTONS, IO_NUM_BUTTONS);
    exp_register(IO_FUNC_BUTTONS, IO_NUM_FUNC_BUTTONS);
    exp_register(IO_LEDS, IO_NUM_LEDS);
    exp_register(IO_SWITCH_A, IO_NUM_SWITCH);
    exp_register(IO_SWITCH_B, IO_NUM_SWITCH);
    for (int e = 0; e < s_nexp; e++) {
        if (pcf8575_open(s_exp[e].addr, &s_exp[e].h) == ESP_OK) {
            s_nexp_ok++;
        } else {
            ESP_LOGE(TAG, "PCF8575 0x%02X from io_map.h did not open", s_exp[e].addr);
        }
    }

    for (int i = 0; i < PANEL_NUM_PADS; i++) {
        s_btn[i] = i < IO_NUM_BUTTONS ? bit_resolve(&IO_BUTTONS[i]) : (bit_t){ -1, 0 };
    }
    for (int i = 0; i < PANEL_NUM_FUNC; i++) {
        s_btn[PANEL_FUNC(i)] = i < IO_NUM_FUNC_BUTTONS ? bit_resolve(&IO_FUNC_BUTTONS[i]) : (bit_t){ -1, 0 };
    }
    for (int i = 0; i < PANEL_NUM_LEDS; i++) {
        s_led[i] = i < IO_NUM_LEDS ? bit_resolve(&IO_LEDS[i]) : (bit_t){ -1, 0 };
    }
    for (int k = 0; k < IO_NUM_SWITCH; k++) {
        s_sw[0][k] = bit_resolve(&IO_SWITCH_A[k]);
        s_sw[1][k] = bit_resolve(&IO_SWITCH_B[k]);
    }
    for (int i = 0; i < PANEL_NUM_ANALOG; i++) {
        const io_analog_t *r = i < IO_NUM_SLIDERS ? &IO_SLIDERS[i] : &IO_POTS[i - IO_NUM_SLIDERS];
        s_ana[i] = (i < IO_NUM_SLIDERS + IO_NUM_POTS) ? ana_resolve(r) : (ana_t){ -1, 0, 0, 0 };
        s_ana_permille[i] = -1;
    }

    ESP_LOGI(TAG, "%d/%d expander(s), %d/%d ADC(s) up", s_nexp_ok, s_nexp, s_nadc_ok, s_nadc);
    return s_nexp_ok ? ESP_OK : ESP_ERR_NOT_FOUND;
}

// ---------------------------------------------------------------------------
// Poll task: LEDs out, buttons + switches in.
// ---------------------------------------------------------------------------
static void apply_leds(uint16_t mask, bool force)
{
    static uint16_t written[MAX_EXP];
    uint16_t latch[MAX_EXP];
    for (int e = 0; e < s_nexp; e++) {
        latch[e] = 0xFFFF;              // 1 = released: button/switch inputs stay readable
    }
    for (int i = 0; i < PANEL_NUM_LEDS; i++) {
        if (s_led[i].exp < 0) {
            continue;
        }
        bool on = mask & (1u << i);
        if (on == (bool)LED_ACTIVE_LOW) {           // drive low = on (active low) or off (active high)
            latch[s_led[i].exp] &= (uint16_t)~s_led[i].mask;
        }
    }
    for (int e = 0; e < s_nexp; e++) {
        if (s_exp[e].h && (force || latch[e] != written[e]) &&
            pcf8575_write(s_exp[e].h, latch[e]) == ESP_OK) {
            written[e] = latch[e];
        }
    }
}

static bool bit_low(bit_t b)
{
    return b.exp >= 0 && s_exp[b.exp].ok && !(s_exp[b.exp].in & b.mask);
}

// Debounce tuned for drum triggers: a hit fires on the FIRST read that sees
// the button down (latency <= one poll), then it ignores bounce until it has
// read released for RELEASE_MS. No logging in here: a console write can block.
static void poll_task(void *arg)
{
    (void)arg;
    uint32_t held = 0;
    int64_t up_since[PANEL_NUM_BUTTONS] = {0};     // held buttons: when they started reading released
    uint16_t leds_applied = 0;
    bool first = true;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t flash_seen = 0;
    uint16_t flash_bit = 0;                     // LED being flashed, 0 = none
    int64_t flash_start = 0;

    for (;;) {
        uint32_t req = s_flash_req;
        if (req != flash_seen) {
            flash_seen = req;
            flash_bit = (uint16_t)(1u << (req & 0xFF));
            flash_start = esp_timer_get_time();
        }
        uint16_t leds = s_led_mask;
        if (flash_bit) {
            // toggled, back, toggled, then done: 3 equal phases
            int phase = (int)((esp_timer_get_time() - flash_start) / (PANEL_FLASH_MS * 1000));
            if (phase >= 3) {
                flash_bit = 0;
            } else if (phase != 1) {
                leds ^= flash_bit;
            }
        }
        if (first || leds != leds_applied) {
            apply_leds(leds, first);
            leds_applied = leds;
            first = false;
        }

        for (int e = 0; e < s_nexp; e++) {
            s_exp[e].ok = s_exp[e].h && pcf8575_read(s_exp[e].h, (uint16_t *)&s_exp[e].in) == ESP_OK;
        }
        int64_t now = esp_timer_get_time();

        for (int i = 0; i < PANEL_NUM_BUTTONS; i++) {
            uint32_t bit = 1u << i;
            bool down = bit_low(s_btn[i]);
            if (!(held & bit)) {
                if (down) {
                    held |= bit;
                    up_since[i] = 0;
                    s_held = held;
                    if (s_cb) {
                        s_cb(i, true);
                    }
                }
            } else if (down) {
                up_since[i] = 0;                        // still down, or bouncing
            } else if (up_since[i] == 0) {
                up_since[i] = now;                      // first released read
            } else if (now - up_since[i] >= RELEASE_MS * 1000) {
                held &= ~bit;                           // released for good: re-arm
                s_held = held;
                if (s_cb) {
                    s_cb(i, false);
                }
            }
        }

        // Switches: accept only a read with exactly one position closed;
        // between detents keep the last good position.
        for (int s = 0; s < PANEL_NUM_SWITCHES; s++) {
            int pos = -1, closed = 0;
            for (int k = 0; k < IO_NUM_SWITCH; k++) {
                if (bit_low(s_sw[s][k])) {
                    pos = k;
                    closed++;
                }
            }
            if (closed == 1 && pos != s_sw_pos[s]) {
                s_sw_pos[s] = (int8_t)pos;
                if (s_sw_cb) {
                    s_sw_cb(s, pos);
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POLL_MS));
    }
}

// Each conversion sleeps ~2 ms with the bus free, so this never delays a hit.
static void analog_task(void *arg)
{
    (void)arg;
    for (;;) {
        for (int i = 0; i < PANEL_NUM_ANALOG; i++) {
            const ana_t *a = &s_ana[i];
            int mv;
            if (a->adc < 0 || ads1115_read_mv(s_adc[a->adc], a->ch, &mv) != ESP_OK) {
                continue;
            }
            int p = (mv - a->min_mv) * 1000 / (a->max_mv - a->min_mv);   // handles reversed wiring
            s_ana_permille[i] = (int16_t)(p < 0 ? 0 : p > 1000 ? 1000 : p);
        }
        vTaskDelay(pdMS_TO_TICKS(ANALOG_PERIOD_MS));
    }
}

esp_err_t panel_start(panel_button_cb_t button_cb, panel_switch_cb_t switch_cb)
{
    s_cb = button_cb;
    s_sw_cb = switch_cb;
    if (s_nexp_ok && xTaskCreate(poll_task, "panel", 4096, NULL, POLL_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (s_nadc_ok && xTaskCreate(analog_task, "analog", 3072, NULL, ANALOG_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void panel_set_leds(uint16_t mask)
{
    s_led_mask = mask;
}

void panel_flash_led(int led)
{
    if (led >= 0 && led < PANEL_NUM_LEDS) {
        s_flash_req = ((s_flash_req >> 8) + 1) << 8 | (uint32_t)led;
    }
}

uint32_t panel_held(void)
{
    return s_held;
}

int panel_switch_pos(int sw)
{
    return (sw >= 0 && sw < PANEL_NUM_SWITCHES) ? s_sw_pos[sw] : -1;
}

int panel_analog_permille(int idx)
{
    return (idx >= 0 && idx < PANEL_NUM_ANALOG) ? s_ana_permille[idx] : -1;
}

int panel_expanders_ok(void)
{
    return s_nexp_ok;
}

int panel_adcs_ok(void)
{
    return s_nadc_ok;
}
