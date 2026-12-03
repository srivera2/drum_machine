/**
 * @file      main.cpp
 * @author    Lewis He (lewishe@outlook.com)
 * @license   MIT
 * @copyright Copyright (c) 2024  Shenzhen Xinyuan Electronic Technology Co., Ltd
 * @date      2024-01-07
 *
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lvgl.h"
#include "amoled_driver.h"
#include "touch_driver.h"
#include "i2c_driver.h"
#include "power_driver.h"
#include "demos/lv_demos.h"
#include "tft_driver.h"
#include "product_pins.h"
#include "sd_card.h"
#include "audio.h"
#include "panel.h"
#include "sequencer.h"
#include "io_calibrate.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include <dirent.h>
#include <strings.h>
#include <math.h>
#include <string.h>
#include <string>
#include <vector>
#include <utility>


static const char *TAG = "main";

#define EXAMPLE_LVGL_TICK_PERIOD_MS 2
#define EXAMPLE_LVGL_TASK_MAX_DELAY_MS 500
#define EXAMPLE_LVGL_TASK_MIN_DELAY_MS 1
#define EXAMPLE_LVGL_TASK_STACK_SIZE (4 * 1024)
#define EXAMPLE_LVGL_TASK_PRIORITY 2

static SemaphoreHandle_t lvgl_mux = NULL;

static lv_disp_draw_buf_t disp_buf; // contains internal graphic buffer(s) called draw buffer(s)

extern "C" {
    lv_disp_drv_t disp_drv;      // contains callback functions
}


static void example_lvgl_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map)
{
#if DISPLAY_FULLRESH
    uint32_t w = ( area->x2 - area->x1 + 1 );
    uint32_t h = ( area->y2 - area->y1 + 1 );
    display_push_colors(area->x1, area->y1, w, h, (uint16_t *)color_map);
    lv_disp_flush_ready( drv );
#else
    int offsetx1 = area->x1;
    int offsetx2 = area->x2;
    int offsety1 = area->y1;
    int offsety2 = area->y2;
    display_push_colors(offsetx1, offsety1, offsetx2 + 1, offsety2 + 1, (uint16_t *)color_map);
#endif
}


#if BOARD_HAS_TOUCH
static void example_lvgl_touch_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    int16_t touchpad_x[1] = {0};
    int16_t touchpad_y[1] = {0};
    uint8_t touchpad_cnt = 0;

    /* Get coordinates */
    touchpad_cnt = touch_get_data(touchpad_x, touchpad_y, 1);

    if (touchpad_cnt > 0) {
        data->point.x = touchpad_x[0];
        data->point.y = touchpad_y[0];
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}
#endif

static void example_increase_lvgl_tick(void *arg)
{
    /* Tell LVGL how many milliseconds has elapsed */
    lv_tick_inc(EXAMPLE_LVGL_TICK_PERIOD_MS);
}

bool example_lvgl_lock(int timeout_ms)
{
    // Convert timeout in milliseconds to FreeRTOS ticks
    // If `timeout_ms` is set to -1, the program will block until the condition is met
    const TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTakeRecursive(lvgl_mux, timeout_ticks) == pdTRUE;
}

void example_lvgl_unlock(void)
{
    xSemaphoreGiveRecursive(lvgl_mux);
}

static void example_lvgl_port_task(void *arg)
{
    ESP_LOGI(TAG, "Starting LVGL task");
    uint32_t task_delay_ms = EXAMPLE_LVGL_TASK_MAX_DELAY_MS;
    while (1) {
        // Lock the mutex due to the LVGL APIs are not thread-safe
        if (example_lvgl_lock(-1)) {
            task_delay_ms = lv_timer_handler();
            // Release the mutex
            example_lvgl_unlock();
        }
        if (task_delay_ms > EXAMPLE_LVGL_TASK_MAX_DELAY_MS) {
            task_delay_ms = EXAMPLE_LVGL_TASK_MAX_DELAY_MS;
        } else if (task_delay_ms < EXAMPLE_LVGL_TASK_MIN_DELAY_MS) {
            task_delay_ms = EXAMPLE_LVGL_TASK_MIN_DELAY_MS;
        }
        vTaskDelay(pdMS_TO_TICKS(task_delay_ms));
    }
}
extern "C" {
    void example_lvgl_demo_ui(lv_disp_t *disp);
}

// ---------------------------------------------------------------------------
// Drum machine: 16 pads with one sound each, a 16-step sequencer, three modes.
//   Accessory 1  sound select: a pad picks (and previews) the sound to edit
//   Accessory 2  sequencer:    a pad toggles that step for the chosen sound
//   Accessory 3  live:         pads play their sounds over the running sequence
//   Accessory 4  play / stop; hold 3 s to clear the whole arrangement
// Switch B picks one of 8 sound banks (themed kits loaded from the SD card).
// ---------------------------------------------------------------------------
#define NUM_PADS        PANEL_NUM_PADS
#define PAD_GAIN        255
#define UI_PERIOD_MS    30

enum app_mode_t { MODE_SOUND_SELECT, MODE_SEQUENCER, MODE_LIVE, NUM_MODES };

// Written only by the panel task (on_button), read by the UI.
static volatile int s_mode = MODE_SEQUENCER;
static volatile int s_sound = 0;            // selected sound = the sequencer track being edited

// Sounds: 8 banks (switch B) of themed kits from the Alesis SR-16 sample set
// on the SD card. Files are named "NNN NAME.wav" and picked by number, so
// the folder layout doesn't matter. Every bank keeps the same pad roles, so a
// pattern still makes sense after switching banks:
//    1 kick      2 snare     3 closed hat   4 open hat
//    5 clap      6 rim/side  7 hi tom       8 mid tom
//    9 low tom  10 crash    11 ride        12 shaker/tambourine
//   13 cowbell  14 perc 1   15 perc 2      16 FX / extra
// Only one bank fits in PSRAM, so turning the switch reloads the pads in the
// background, in pad order, while the beat keeps playing.
#define SAMPLE_DIR          SD_MOUNT_POINT "/SR-16"
#define SAMPLE_SCAN_DEPTH   3       // how many levels of subfolders to search
#define BANK_SWITCH         1       // switch B
#define NUM_BANKS           8
#define MAX_SAMPLE_NUM      999

struct kit_t {
    const char *name;
    uint16_t num[NUM_PADS];         // SR-16 sample number per pad role
};
static const kit_t KITS[NUM_BANKS] = {
    { "Studio",  {   1,  51, 109, 121, 222, 105, 140, 141, 142, 135, 128, 192, 209, 196, 197, 217 } },
    { "Room",    {  13,  56, 113, 123, 223,  87, 150, 151, 152, 134, 130, 193, 208, 205, 214, 226 } },
    { "Hall",    {  12,  58, 116, 122, 222, 106, 155, 156, 157, 136, 131, 225, 210, 203, 207, 224 } },
    { "Electro", {  33,  93, 112, 123, 222,  88, 173, 174, 175, 138, 132, 193, 212, 231, 233, 124 } },
    { "Hip-hop", {  24,  82, 114, 121, 223, 108, 165, 166, 167, 137, 129, 192, 211, 213, 217, 232 } },
    { "Rock",    {  26,  78, 110, 123, 222,  80, 160, 161, 162, 134, 129, 225, 208, 200, 201, 233 } },
    { "Flange",  {  49,  73, 115, 119, 222, 107, 189, 190, 191, 139, 133, 219, 221, 125, 127, 231 } },
    { "Latin",   {   9,  85, 111, 122, 223, 105, 196, 194, 197, 135, 132, 193, 209, 203, 205, 228 } },
};

static std::vector<std::string> s_sample_path;  // by SR-16 number; "" = not on the card

// Pad state, written only by the loader task.
static volatile int s_pad_slot[NUM_PADS];   // audio slot per pad, -1 = none
static char s_pad_name[NUM_PADS][24];       // sample name per pad
static volatile uint32_t s_names_version;   // bumped when the pads' sounds change, for the UI
static volatile int s_kit_loaded = 0;       // pads with a sound

// What each audio slot holds (loader task only): SR-16 number, 0 = free.
// Slots not on a pad are the next bank, staged while the current one plays.
static int s_slot_num[AUDIO_MAX_SAMPLES];
static char s_slot_name[AUDIO_MAX_SAMPLES][24];

static volatile int s_bank_target = -1;     // bank the switch asks for (-1 = not read yet)
static volatile int s_bank = -1;            // bank being loaded / on the pads
static volatile int s_bank_progress = 0;    // sounds ready for s_bank (NUM_PADS = on the pads)
static TaskHandle_t s_loader_task;

static bool is_wav_name(const char *name)
{
    size_t n = strlen(name);
    // Skip hidden files, incl. macOS "._name.wav" metadata files that aren't real WAVs.
    return name[0] != '.' && n > 4 && strcasecmp(name + n - 4, ".wav") == 0;
}

static void find_wavs(const std::string &dir, int depth, std::vector<std::string> &out)
{
    DIR *d = opendir(dir.c_str());
    if (!d) {
        return;
    }
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] == '.') {
            continue;
        }
        std::string path = dir + "/" + e->d_name;
        if (e->d_type == DT_DIR) {
            if (depth > 0) {
                find_wavs(path, depth - 1, out);
            }
        } else if (is_wav_name(e->d_name)) {
            out.push_back(path);
        }
    }
    closedir(d);
}

// Index every "NNN NAME.wav" under SAMPLE_DIR by its number.
static void index_samples(void)
{
    std::vector<std::string> files;
    find_wavs(SAMPLE_DIR, SAMPLE_SCAN_DEPTH, files);
    s_sample_path.assign(MAX_SAMPLE_NUM + 1, std::string());
    int indexed = 0;
    for (const std::string &path : files) {
        const char *base = path.c_str() + path.find_last_of('/') + 1;
        int num = atoi(base);
        if (num > 0 && num <= MAX_SAMPLE_NUM && s_sample_path[num].empty()) {
            s_sample_path[num] = path;
            indexed++;
        }
    }
    ESP_LOGI(TAG, "Found %u WAV file(s) under %s, %d numbered", (unsigned)files.size(), SAMPLE_DIR, indexed);
    if (files.empty()) {
        // Show what *is* there, so a misnamed folder or file layout is obvious.
        const char *dirs[] = {SD_MOUNT_POINT, SAMPLE_DIR};
        for (const char *dir : dirs) {
            DIR *d = opendir(dir);
            ESP_LOGW(TAG, "Contents of %s%s", dir, d ? ":" : " (can't open)");
            if (!d) {
                continue;
            }
            struct dirent *e;
            int shown = 0;
            while ((e = readdir(d)) != NULL && shown++ < 40) {
                ESP_LOGW(TAG, "  %s%s", e->d_name, e->d_type == DT_DIR ? "/" : "");
            }
            closedir(d);
        }
    }
}

static int slot_holding(int num)
{
    for (int i = 0; i < AUDIO_MAX_SAMPLES; i++) {
        if (s_slot_num[i] == num) {
            return i;
        }
    }
    return -1;
}

static bool on_a_pad(int slot)
{
    for (int p = 0; p < NUM_PADS; p++) {
        if (s_pad_slot[p] == slot) {
            return true;
        }
    }
    return false;
}

static void free_slot(int slot)
{
    audio_unload(slot);                 // cuts it if still ringing, then frees it
    s_slot_num[slot] = 0;
}

// Free staged sounds that neither the pads nor bank `bank` need.
static void drop_unneeded(int bank)
{
    for (int i = 0; i < AUDIO_MAX_SAMPLES; i++) {
        if (!s_slot_num[i] || on_a_pad(i)) {
            continue;
        }
        bool needed = false;
        for (int p = 0; p < NUM_PADS; p++) {
            needed |= KITS[bank].num[p] == s_slot_num[i];
        }
        if (!needed) {
            free_slot(i);
        }
    }
}

// Load sample `num` into a spare slot (without touching the pads). -1 on failure.
static int load_sample(int num)
{
    const std::string &path = s_sample_path[num];
    if (path.empty()) {
        ESP_LOGW(TAG, "Sample %03d not on the card", num);
        return -1;
    }
    int slot = audio_load_wav(path.c_str());
    if (slot < 0) {
        return -1;
    }
    std::string name = path.substr(path.find_last_of('/') + 1);
    name = name.substr(0, name.size() - 4);         // drop ".wav"
    strlcpy(s_slot_name[slot], name.c_str(), sizeof(s_slot_name[slot]));
    s_slot_num[slot] = num;
    return slot;
}

// Put `want` on the pads all at once (-1 = that pad keeps its sound), then
// free the sounds no pad uses any more.
static void swap_pads(const int *want)
{
    int old[NUM_PADS], slots[NUM_PADS], loaded = 0;
    for (int p = 0; p < NUM_PADS; p++) {
        old[p] = s_pad_slot[p];
        slots[p] = want[p] >= 0 ? want[p] : old[p];
        loaded += slots[p] >= 0;
    }
    seq_set_slots(slots);                           // the sequencer switches between two steps
    for (int p = 0; p < NUM_PADS; p++) {
        s_pad_slot[p] = slots[p];                   // live pads
        if (slots[p] >= 0) {
            strlcpy(s_pad_name[p], s_slot_name[slots[p]], sizeof(s_pad_name[p]));
        }
    }
    s_kit_loaded = loaded;
    s_names_version = s_names_version + 1;
    for (int p = 0; p < NUM_PADS; p++) {
        if (old[p] >= 0 && !on_a_pad(old[p]) && s_slot_num[old[p]]) {
            free_slot(old[p]);
        }
    }
}

// Loads whatever bank the switch asks for into spare slots while the current
// bank keeps playing, then swaps all 16 pads at once. A switch move mid-load
// starts on the new bank straight away, keeping anything already loaded that
// it shares. If PSRAM can't hold both banks, it swaps in what it has so far
// (freeing old sounds) and carries on: that bank then arrives in two steps.
static void bank_loader_task(void *arg)
{
    (void)arg;
    // Give the panel a moment to read switch B; unwired or unread = bank 1.
    for (int i = 0; i < 20 && s_bank_target < 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_bank_target < 0) {
        s_bank_target = 0;
    }
    for (;;) {
        int bank = s_bank_target;
        if (bank == s_bank && s_bank_progress == NUM_PADS) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        s_bank = bank;
        s_bank_progress = 0;
        drop_unneeded(bank);                        // staged sounds from a bank we turned past

        int want[NUM_PADS];
        int pad = 0;
        for (; pad < NUM_PADS && s_bank_target == bank; pad++) {
            int num = KITS[bank].num[pad];
            int slot = slot_holding(num);           // already loaded (kits share some sounds)
            if (slot < 0) {
                slot = load_sample(num);
            }
            if (slot < 0 && !s_sample_path[num].empty()) {
                // Out of memory or slots with both banks in: swap in what's
                // ready so the old sounds can go, then try again.
                ESP_LOGW(TAG, "Bank %d: no room for both banks, swapping in %d pad(s) early", bank + 1, pad);
                int part[NUM_PADS];
                for (int p = 0; p < NUM_PADS; p++) {
                    part[p] = p < pad ? want[p] : -1;
                }
                swap_pads(part);
                slot = load_sample(num);
            }
            want[pad] = slot;                       // -1: the pad keeps its old sound
            s_bank_progress = pad + 1 < NUM_PADS ? pad + 1 : NUM_PADS - 1;   // full only once swapped
        }
        if (pad < NUM_PADS) {
            continue;                               // switch moved: start on the new target
        }
        swap_pads(want);
        s_bank_progress = NUM_PADS;
        ESP_LOGI(TAG, "Bank %d (%s) on the pads, %u KB PSRAM free", bank + 1, KITS[bank].name,
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    }
}

// The bar knob (8-position switch A) picks what the 16 pads/LEDs edit:
//   position 1    whole 4-bar phrase, one pad per quarter note (the beat's first 16th)
//   positions 2-5 bar 1-4 zoomed in, one pad per 16th note
// Positions 6-8, or a knob that hasn't been read yet, show the whole phrase.
// Playback follows the knob too: a zoomed bar loops on its own, position 1
// plays all 4 bars.
#define BAR_KNOB        0
#define VIEW_PHRASE     (-1)

static int view_bar(void)
{
    int pos = panel_switch_pos(BAR_KNOB);
    return (pos >= 1 && pos <= SEQ_BARS) ? pos - 1 : VIEW_PHRASE;
}

// Sequencer step (16th, 0-63) that pad `pad` edits in the current view.
static int pad_to_step(int pad, int bar)
{
    return bar == VIEW_PHRASE ? pad * SEQ_STEPS_PER_BEAT : bar * SEQ_STEPS_PER_BAR + pad;
}

// Sliders: 1 = master volume, 2 = bitcrush (whole mix), 3 = tempo,
// 4 = reverb (whole mix).
// Pots: per-sound FX for the selected sound: 1 = low EQ, 2 = mid EQ,
// 3 = high EQ, 4 = saturation drive. Each sound keeps its own settings.
// Read by a low-priority task; a small deadband keeps ADC noise from nudging
// anything while it's untouched.
#define SLIDER_VOLUME       0       // panel analog index: sliders 0-3, pots 4-7
#define SLIDER_CRUSH        1
#define SLIDER_TEMPO        2
#define SLIDER_REVERB       3
#define POT_FIRST           4
#define NUM_FX_POTS         4
#define SLIDER_DEADBAND     5       // per mille (0.5% of travel)
#define EQ_CENTER_SNAP      40      // per mille either side of a pot's middle that reads as 0 dB
#define CONTROLS_PERIOD_MS  20
#define TEMPO_MIN_BPM       60      // slider bottom
#define TEMPO_MAX_BPM       180     // slider top (middle = 120)

// Hold Accessory 4 this long to clear the whole arrangement.
#define CLEAR_HOLD_MS       3000
static volatile int64_t s_stop_down_us;     // when Accessory 4 went down, 0 = not armed
static volatile bool s_stop_was_playing;    // transport before that press

static volatile int s_volume_pct = 100;     // for the screen
static volatile int s_crush_pct = 0;
static volatile int s_reverb_pct = 0;

// Per-sound FX, as pot positions in per mille: EQ 500 = flat, drive 0 = clean.
// Written only by controls_task; the UI reads it (a torn read just redraws next tick).
enum { FX_LOW, FX_MID, FX_HIGH, FX_DRIVE };
static int16_t s_fx[NUM_PADS][NUM_FX_POTS];
static volatile uint32_t s_fx_version;      // bumped on every FX change, for the UI

static float eq_db(int permille)
{
    int off = permille - 500;
    if (abs(off) <= EQ_CENTER_SNAP) {
        return 0.0f;                        // a dead zone round the middle so "flat" is easy to find
    }
    off += off > 0 ? -EQ_CENTER_SNAP : EQ_CENTER_SNAP;
    return off * AUDIO_EQ_MAX_DB / (500 - EQ_CENTER_SNAP);
}

static void fx_apply(int sound)
{
    const int16_t *f = s_fx[sound];
    audio_set_bus_fx(sound, eq_db(f[FX_LOW]), eq_db(f[FX_MID]), eq_db(f[FX_HIGH]), f[FX_DRIVE] / 1000.0f);
}

static void fx_init(void)
{
    for (int p = 0; p < NUM_PADS; p++) {
        s_fx[p][FX_LOW] = s_fx[p][FX_MID] = s_fx[p][FX_HIGH] = 500;
        s_fx[p][FX_DRIVE] = 0;
        fx_apply(p);
    }
}

// True when slider value `v` should replace `used`: moved past the deadband,
// or reached an end (so the full range is always reachable).
static bool slider_moved(int v, int used)
{
    return v >= 0 && v != used && (abs(v - used) >= SLIDER_DEADBAND || v == 0 || v == 1000);
}

static uint16_t leds_for_mode(void);

static void controls_task(void *arg)
{
    int used_volume = -100, used_tempo = -100, used_crush = -100, used_reverb = -100;
    int used_pot[NUM_FX_POTS] = { -100, -100, -100, -100 };     // -100 = not read yet
    for (;;) {
        // Pots set the selected sound's FX, but only once they move: switching
        // sounds keeps each sound's settings until a pot is actually turned.
        int sound = s_sound;
        for (int i = 0; i < NUM_FX_POTS; i++) {
            int p = panel_analog_permille(POT_FIRST + i);
            if (p >= 0 && used_pot[i] == -100) {
                used_pot[i] = p;            // first reading after boot: just note where it sits
            } else if (slider_moved(p, used_pot[i])) {
                s_fx[sound][i] = (int16_t)p;
                fx_apply(sound);
                s_fx_version = s_fx_version + 1;
                used_pot[i] = p;
            }
        }

        int v = panel_analog_permille(SLIDER_VOLUME);
        if (slider_moved(v, used_volume)) {
            // Squared curve: loudness feels even along the slider instead of
            // all happening in the bottom quarter.
            audio_set_volume((uint8_t)(v * v * 255 / (1000 * 1000)));
            s_volume_pct = (v + 5) / 10;
            used_volume = v;
        }
        int c = panel_analog_permille(SLIDER_CRUSH);
        int rv = panel_analog_permille(SLIDER_REVERB);
        if (slider_moved(c, used_crush) || slider_moved(rv, used_reverb)) {
            if (c >= 0) used_crush = c;
            if (rv >= 0) used_reverb = rv;
            audio_set_master_fx(used_crush > 0 ? used_crush / 1000.0f : 0.0f,
                                used_reverb > 0 ? used_reverb / 1000.0f : 0.0f);
            s_crush_pct = used_crush > 0 ? (used_crush + 5) / 10 : 0;
            s_reverb_pct = used_reverb > 0 ? (used_reverb + 5) / 10 : 0;
        }
        // Accessory 4 held long enough: wipe the arrangement and put the
        // transport back the way it was before the press toggled it.
        int64_t down = s_stop_down_us;
        if (down) {
            if (!(panel_held() & (1u << PANEL_FUNC(3)))) {
                s_stop_down_us = 0;
            } else if (esp_timer_get_time() - down >= CLEAR_HOLD_MS * 1000LL) {
                s_stop_down_us = 0;
                seq_clear_all();
                seq_set_playing(s_stop_was_playing);
                panel_set_leds(leds_for_mode());
                ESP_LOGI(TAG, "Arrangement cleared");
            }
        }

        int t = panel_analog_permille(SLIDER_TEMPO);
        if (slider_moved(t, used_tempo)) {
            seq_set_bpm(TEMPO_MIN_BPM + (t * (TEMPO_MAX_BPM - TEMPO_MIN_BPM) + 500) / 1000);
            used_tempo = t;
        }
        vTaskDelay(pdMS_TO_TICKS(CONTROLS_PERIOD_MS));
    }
}

// What the 16 LEDs show in each mode.
static uint16_t leds_for_mode(void)
{
    switch (s_mode) {
    case MODE_SOUND_SELECT:
        return (uint16_t)(1u << s_sound);           // the chosen sound's pad
    case MODE_SEQUENCER: {
        int bar = view_bar();                       // notes that are on for the chosen sound
        return bar == VIEW_PHRASE ? seq_beats(s_sound) : seq_bar(s_sound, bar);
    }
    default:
        return (uint16_t)(panel_held() & 0xFFFF);   // live: a pad lights while held
    }
}

// Sequencer task, every 16th. Double-flash the LED under the playhead: in the
// phrase view one LED per beat, so only on the beat's first 16th; zoomed into
// a bar, every 16th of that bar. Not in sound select, where the one lit LED
// marks the chosen sound.
static void on_step(int step)
{
    if (s_mode == MODE_SOUND_SELECT) {
        return;
    }
    int bar = view_bar();
    if (bar == VIEW_PHRASE) {
        if (step % SEQ_STEPS_PER_BEAT == 0) {
            panel_flash_led(step / SEQ_STEPS_PER_BEAT);
        }
    } else if (step / SEQ_STEPS_PER_BAR == bar) {
        panel_flash_led(step % SEQ_STEPS_PER_BAR);
    }
}

// Panel task, every debounced press/release. Sound goes out first: that's the
// latency that matters. Must not block (no LVGL, no logging).
static void on_button(int b, bool pressed)
{
    if (pressed && b < NUM_PADS) {
        switch (s_mode) {
        case MODE_SOUND_SELECT:
            audio_play(s_pad_slot[b], PAD_GAIN, b);
            s_sound = b;
            break;
        case MODE_SEQUENCER:
            // Holding Accessory 2 (Sequencer) while tapping a step ratchets it.
            if (panel_held() & (1u << PANEL_FUNC(1))) {
                seq_toggle_ratchet(s_sound, pad_to_step(b, view_bar()));
            } else {
                seq_toggle_step(s_sound, pad_to_step(b, view_bar()));
            }
            break;
        case MODE_LIVE:
            audio_play(s_pad_slot[b], PAD_GAIN, b);  // played over the sequence, never recorded into it
            break;
        }
    } else if (pressed) {
        // Switching modes never touches playback: the beat keeps running in
        // every mode, looping whatever the bar knob selects.
        switch (b - NUM_PADS) {
        case 0: s_mode = MODE_SOUND_SELECT; break;
        case 1: s_mode = MODE_SEQUENCER; break;
        case 2: s_mode = MODE_LIVE; break;
        case 3:
            s_stop_was_playing = seq_is_playing();
            s_stop_down_us = esp_timer_get_time();  // controls_task clears if it's held 3 s
            seq_set_playing(!s_stop_was_playing);
            break;
        }
    }
    panel_set_leds(leds_for_mode());
}

// Panel task, when a switch settles on a new position: the bar knob changes
// which bars play and what the LEDs show; switch B picks the sound bank.
static void on_switch(int sw, int pos)
{
    if (sw == BAR_KNOB) {
        seq_set_loop_bar(view_bar());
        panel_set_leds(leds_for_mode());
    } else if (sw == BANK_SWITCH && pos >= 0 && pos < NUM_BANKS) {
        s_bank_target = pos;
        if (s_loader_task) {
            xTaskNotifyGive(s_loader_task);
        }
    }
}

// ---------------------------------------------------------------------------
// Screen (320x170):
//   [MODE]                       > 120 BPM   (vol) 80%
//   SOUND 5                                  (loop) BAR 2 / ALL 4 BARS
//   Sample name                                        CRUSH 30%
//                                                         VERB 40%
//   hint for this mode
//   BAR 1 / BEAT 1  ...                       <- group labels follow the bar knob
//   [][][][]      [][][][]      [][][][]      [][][][]   <- the 16 notes the pads edit, playhead outlined
//   LOW +3dB   MID 0dB   HIGH -6dB   DRIVE 40%       <- the chosen sound's FX (pots 1-4)
// ---------------------------------------------------------------------------
#define STEP_W          16
#define STEP_H          26
#define STEP_GAP        3
#define BAR_GAP         10
#define GRID_Y          112
#define GRID_CELLS      NUM_PADS
#define COL_PARTIAL(c)  lv_color_mix(c, lv_color_black(), LV_OPA_40)   // beat with only off-beat 16ths
#define COL_RATCHET(c)  lv_color_mix(lv_color_white(), c, LV_OPA_60)   // ratcheted step: paler
#define COL_STEP_OFF    lv_palette_darken(LV_PALETTE_GREY, 4)
#define COL_DIM_TEXT    lv_palette_main(LV_PALETTE_GREY)

static const struct {
    const char *name;
    const char *hint;
    lv_palette_t color;
} MODE_INFO[NUM_MODES] = {
    { "SOUND SELECT", "Pick a sound with a pad",                  LV_PALETTE_ORANGE },
    { "SEQUENCER",    "",                                         LV_PALETTE_CYAN },   // hint depends on the view
    { "LIVE",         "Play the pads over the running beat",      LV_PALETTE_PINK },
};

static lv_obj_t *s_mode_chip, *s_mode_label, *s_transport_label;
static lv_obj_t *s_sound_num_label, *s_sound_name_label, *s_hint_label, *s_view_label;
static lv_obj_t *s_group_label[4];
static lv_obj_t *s_fx_label;
static lv_obj_t *s_master_fx_label;         // CRUSH / VERB, right of the sample name                // NULL when the panel is missing (footer shows the error)
static lv_obj_t *s_step_cell[GRID_CELLS];

static void drum_ui_timer_cb(lv_timer_t *timer);

static int step_x(int cell)
{
    int grid_w = GRID_CELLS * STEP_W + (GRID_CELLS - 4) * STEP_GAP + 3 * BAR_GAP;
    int group = cell / 4;
    return (LV_HOR_RES - grid_w) / 2 + cell * STEP_W + (cell - group) * STEP_GAP + group * BAR_GAP;
}

static lv_obj_t *small_label(lv_obj_t *parent, const char *text, lv_color_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_label_set_text(l, text);
    return l;
}

// Must be called with the LVGL lock held.
static void drum_screen_create(esp_err_t panel_result)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_clean(scr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_text_color(scr, lv_color_white(), 0);

    s_mode_chip = lv_obj_create(scr);
    lv_obj_remove_style_all(s_mode_chip);
    lv_obj_set_size(s_mode_chip, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_hor(s_mode_chip, 8, 0);
    lv_obj_set_style_pad_ver(s_mode_chip, 3, 0);
    lv_obj_set_style_radius(s_mode_chip, 4, 0);
    lv_obj_set_style_bg_opa(s_mode_chip, LV_OPA_COVER, 0);
    lv_obj_set_pos(s_mode_chip, 8, 6);
    s_mode_label = lv_label_create(s_mode_chip);
    lv_obj_set_style_text_font(s_mode_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_mode_label, lv_color_black(), 0);

    s_transport_label = lv_label_create(scr);
    lv_obj_set_style_text_font(s_transport_label, &lv_font_montserrat_14, 0);
    lv_obj_align(s_transport_label, LV_ALIGN_TOP_RIGHT, -8, 9);

    s_sound_num_label = small_label(scr, "", COL_DIM_TEXT);
    lv_obj_set_pos(s_sound_num_label, 8, 38);

    s_sound_name_label = lv_label_create(scr);
    lv_obj_set_style_text_font(s_sound_name_label, &lv_font_montserrat_22, 0);
    lv_obj_set_width(s_sound_name_label, LV_HOR_RES - 16 - 96);    // room for CRUSH / VERB on the right
    lv_label_set_long_mode(s_sound_name_label, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(s_sound_name_label, 8, 52);

    s_view_label = small_label(scr, "", lv_color_white());
    lv_obj_align(s_view_label, LV_ALIGN_TOP_RIGHT, -8, 38);

    s_master_fx_label = small_label(scr, "", COL_DIM_TEXT);
    lv_obj_set_style_text_align(s_master_fx_label, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_align(s_master_fx_label, LV_ALIGN_TOP_RIGHT, -8, 48);

    s_hint_label = small_label(scr, "", COL_DIM_TEXT);
    lv_obj_set_pos(s_hint_label, 8, 80);

    for (int g = 0; g < 4; g++) {
        s_group_label[g] = small_label(scr, "", COL_DIM_TEXT);
        lv_obj_set_pos(s_group_label[g], step_x(g * 4), GRID_Y - 16);
    }
    for (int i = 0; i < GRID_CELLS; i++) {
        lv_obj_t *cell = lv_obj_create(scr);
        lv_obj_remove_style_all(cell);
        lv_obj_set_size(cell, STEP_W, STEP_H);
        lv_obj_set_pos(cell, step_x(i), GRID_Y);
        lv_obj_set_style_radius(cell, 3, 0);
        lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(cell, COL_STEP_OFF, 0);
        lv_obj_set_style_border_color(cell, lv_color_white(), 0);
        lv_obj_set_style_border_width(cell, 0, 0);
        s_step_cell[i] = cell;
    }

    lv_obj_t *footer;
    if (panel_result == ESP_OK) {
        footer = s_fx_label = small_label(scr, "", COL_DIM_TEXT);
    } else {
        footer = small_label(scr, "", lv_palette_main(LV_PALETTE_RED));
        lv_label_set_text_fmt(footer, "Front panel not found (%s)", esp_err_to_name(panel_result));
    }
    lv_obj_align(footer, LV_ALIGN_BOTTOM_MID, 0, -6);

    lv_timer_create(drum_ui_timer_cb, UI_PERIOD_MS, NULL);
}

// Runs inside lv_timer_handler(), so the LVGL lock is already held.
// Redraws only what changed.
static void drum_ui_timer_cb(lv_timer_t *timer)
{
    static int shown_mode = -1, shown_sound = -1, shown_bpm = -1, shown_playing = -1, shown_paused = -1;
    static int shown_volume = -1;
    static uint32_t shown_fx_version = UINT32_MAX;
    static int shown_fx_sound = -1;
    static int shown_view = -2, shown_full = -1, shown_partial = -1, shown_cursor = -2, shown_ratchet = -1;
    static int shown_loop = -2;
    static uint32_t shown_names = UINT32_MAX;
    static int shown_bank = -2, shown_progress = -1;

    int mode = s_mode;
    int sound = s_sound;
    int step = seq_current_step();
    int bpm = seq_bpm();
    int playing = seq_is_playing();
    int paused = seq_is_paused();
    int volume = s_volume_pct;
    int bar = view_bar();
    lv_color_t accent = lv_palette_main(MODE_INFO[mode].color);

    // What the 16 cells show: full = note on, partial = (phrase view) only
    // off-beat 16ths in that beat, cursor = cell under the playhead.
    int full, partial, cursor, ratchet;
    if (bar == VIEW_PHRASE) {
        full = seq_beats(sound);
        partial = seq_beats_any(sound) & ~full;
        ratchet = seq_beats_ratchets(sound);
        cursor = step >= 0 ? step / SEQ_STEPS_PER_BEAT : -1;
    } else {
        full = seq_bar(sound, bar);
        partial = 0;
        ratchet = seq_bar_ratchets(sound, bar);
        cursor = (step >= 0 && step / SEQ_STEPS_PER_BAR == bar) ? step % SEQ_STEPS_PER_BAR : -1;
    }

    bool mode_changed = mode != shown_mode;
    bool view_changed = bar != shown_view;
    if (mode_changed) {
        lv_obj_set_style_bg_color(s_mode_chip, accent, 0);
        lv_label_set_text(s_mode_label, MODE_INFO[mode].name);
        shown_mode = mode;
    }
    if (mode_changed || view_changed) {
        if (mode != MODE_SEQUENCER) {
            lv_label_set_text(s_hint_label, MODE_INFO[mode].hint);
        } else if (bar == VIEW_PHRASE) {
            lv_label_set_text(s_hint_label, "Pads = quarter notes. Bar knob 2-5 zooms in");
        } else {
            lv_label_set_text_fmt(s_hint_label, "Pads = 16th notes in bar %d. Knob 1 = all bars", bar + 1);
        }
    }
    int loop = seq_loop_bar();                  // what plays: differs from the view in live mode
    if (loop != shown_loop) {
        if (loop < 0) {
            lv_label_set_text(s_view_label, "ALL 4 BARS");
        } else {
            lv_label_set_text_fmt(s_view_label, LV_SYMBOL_LOOP " BAR %d", loop + 1);
        }
        lv_obj_align(s_view_label, LV_ALIGN_TOP_RIGHT, -8, 38);
        shown_loop = loop;
    }
    if (view_changed) {
        for (int g = 0; g < 4; g++) {
            lv_label_set_text_fmt(s_group_label[g], bar == VIEW_PHRASE ? "BAR %d" : "BEAT %d", g + 1);
        }
        shown_view = bar;
    }

    int bank = s_bank, progress = s_bank_progress;
    uint32_t names = s_names_version;
    if (sound != shown_sound || bank != shown_bank || progress != shown_progress) {
        if (bank < 0) {
            lv_label_set_text_fmt(s_sound_num_label, "SOUND %d", sound + 1);
        } else if (progress < NUM_PADS) {
            lv_label_set_text_fmt(s_sound_num_label, "SOUND %d   BANK %d %s %d/%d",
                                  sound + 1, bank + 1, KITS[bank].name, progress, NUM_PADS);
        } else {
            lv_label_set_text_fmt(s_sound_num_label, "SOUND %d   BANK %d %s", sound + 1, bank + 1, KITS[bank].name);
        }
        shown_bank = bank;
        shown_progress = progress;
    }
    if (sound != shown_sound || names != shown_names) {
        if (s_kit_loaded) {
            lv_obj_set_style_text_color(s_sound_name_label, lv_color_white(), 0);
            lv_label_set_text(s_sound_name_label, s_pad_name[sound]);
        } else {
            lv_obj_set_style_text_color(s_sound_name_label, lv_palette_main(LV_PALETTE_RED), 0);
            lv_label_set_text(s_sound_name_label, "No samples loaded");
        }
        shown_sound = sound;
        shown_names = names;
    }

    static int shown_crush = -1, shown_reverb = -1;
    int crush = s_crush_pct, reverb = s_reverb_pct;
    if (crush != shown_crush || reverb != shown_reverb) {
        lv_label_set_text_fmt(s_master_fx_label, "CRUSH %d%%\nVERB %d%%", crush, reverb);
        lv_obj_set_style_text_color(s_master_fx_label, (crush || reverb) ? lv_color_white() : COL_DIM_TEXT, 0);
        lv_obj_align(s_master_fx_label, LV_ALIGN_TOP_RIGHT, -8, 48);
        shown_crush = crush;
        shown_reverb = reverb;
    }

    uint32_t fx_version = s_fx_version;
    if (s_fx_label && (fx_version != shown_fx_version || sound != shown_fx_sound)) {
        const int16_t *f = s_fx[sound];
        char db[3][8];
        for (int i = 0; i < 3; i++) {
            int v = (int)lroundf(eq_db(f[i]));
            snprintf(db[i], sizeof(db[i]), v ? "%+d" : "0", v);
        }
        lv_label_set_text_fmt(s_fx_label, "LOW %sdB    MID %sdB    HIGH %sdB    DRIVE %d%%",
                              db[0], db[1], db[2], (f[FX_DRIVE] + 5) / 10);
        lv_obj_align(s_fx_label, LV_ALIGN_BOTTOM_MID, 0, -6);
        shown_fx_version = fx_version;
        shown_fx_sound = sound;
    }

    if (playing != shown_playing || paused != shown_paused || bpm != shown_bpm || volume != shown_volume) {
        const char *sym = !playing ? LV_SYMBOL_STOP : paused ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY;
        lv_color_t col = !playing ? COL_DIM_TEXT
                         : paused ? lv_palette_main(LV_PALETTE_AMBER) : lv_palette_main(LV_PALETTE_GREEN);
        lv_obj_set_style_text_color(s_transport_label, col, 0);
        lv_label_set_text_fmt(s_transport_label, "%s %d BPM   " LV_SYMBOL_VOLUME_MAX " %d%%", sym, bpm, volume);
        lv_obj_align(s_transport_label, LV_ALIGN_TOP_RIGHT, -8, 9);   // re-anchor for new width
        shown_playing = playing;
        shown_paused = paused;
        shown_bpm = bpm;
        shown_volume = volume;
    }

    if (mode_changed || full != shown_full || partial != shown_partial || cursor != shown_cursor ||
        ratchet != shown_ratchet) {
        for (int i = 0; i < GRID_CELLS; i++) {
            lv_color_t c = (ratchet & (1 << i)) ? COL_RATCHET(accent)
                           : (full & (1 << i)) ? accent
                           : (partial & (1 << i)) ? COL_PARTIAL(accent) : COL_STEP_OFF;
            lv_obj_set_style_bg_color(s_step_cell[i], c, 0);
            lv_obj_set_style_border_width(s_step_cell[i], i == cursor ? 2 : 0, 0);
        }
        shown_full = full;
        shown_partial = partial;
        shown_cursor = cursor;
        shown_ratchet = ratchet;
    }
}


extern "C" void app_main(void)
{

    ESP_LOGI(TAG, "------ Initialize I2C.");
    i2c_driver_init();

    ESP_LOGI(TAG, "------ Initialize PMU.");
    if (!power_driver_init()) {
        ESP_LOGE(TAG, "ERROR :No find PMU ....");
    }

    ESP_LOGI(TAG, "------ Initialize TOUCH.");
    touch_init();

    ESP_LOGI(TAG, "------ Initialize DISPLAY.");
    display_init();

    ESP_LOGI(TAG, "------ Initialize SD CARD.");
    sd_card_init();     // mounted at /sdcard; result is logged by the driver

#if CONFIG_DRUM_IO_CALIBRATION
    io_calibrate_run();     // interactive over idf.py monitor; replaces the normal app
    return;
#endif

    ESP_LOGI(TAG, "------ Initialize SEQUENCER + AUDIO.");
    seq_init();                 // before the kit: loading it assigns each track its sound
    fx_init();                  // every sound starts flat and clean
    for (int p = 0; p < NUM_PADS; p++) {
        s_pad_slot[p] = -1;
    }
    bool can_load = audio_init() == ESP_OK && sd_card_is_mounted();
    if (can_load) {
        index_samples();        // the bank loader starts once the panel can report switch B
    }

    ESP_LOGI(TAG, "------ Initialize FRONT PANEL (expanders, ADCs).");
    esp_err_t panel_result = panel_init();


    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();


    // alloc draw buffers used by LVGL
    // it's recommended to choose the size of the draw buffer(s) to be at least 1/10 screen sized
#if CONFIG_SPIRAM

// #if CONFIG_LILYGO_T_RGB
//     // initialize LVGL draw buffers

//     extern void *buf1;
//     extern void *buf2;

//     lv_disp_draw_buf_init(&disp_buf, buf1, buf2, DISPLAY_BUFFER_SIZE);
// #else
    // Draw buffers in internal DMA RAM, not PSRAM. IDF 5.5.0's i80 driver starts
    // the LCD 1 us after the DMA; with the audio mixer keeping PSRAM busy that's
    // not enough for the DMA to fetch from PSRAM, the transfer stalls and the
    // screen freezes (logged as "gdma_link_mount_buffers: no more space for
    // buffer mounting"). Upstream fix: IDF commit d3bdd18 (5.5.x). Fall back to
    // PSRAM only if internal RAM is short.
    const uint32_t draw_caps = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;
    lv_color_t *buf1 = (lv_color_t *)heap_caps_malloc(DISPLAY_BUFFER_SIZE * sizeof(lv_color_t), draw_caps);
    lv_color_t *buf2 = (lv_color_t *)heap_caps_malloc(DISPLAY_BUFFER_SIZE * sizeof(lv_color_t), draw_caps);
    if (!buf1 || !buf2) {
        ESP_LOGW(TAG, "No internal RAM for LVGL draw buffers, using PSRAM (screen may stall under audio load)");
        heap_caps_free(buf1);
        heap_caps_free(buf2);
        buf1 = (lv_color_t *)heap_caps_malloc(DISPLAY_BUFFER_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
        buf2 = (lv_color_t *)heap_caps_malloc(DISPLAY_BUFFER_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    }
    assert(buf1);
    assert(buf2);
    ESP_LOGI(TAG, "LVGL draw buffers: 2 x %u bytes, %u KB internal RAM left",
             (unsigned)(DISPLAY_BUFFER_SIZE * sizeof(lv_color_t)),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));

    // initialize LVGL draw buffers
    lv_disp_draw_buf_init(&disp_buf, buf1, buf2, DISPLAY_BUFFER_SIZE);
// #endif
#else
    lv_color_t *buf1 = (lv_color_t *)heap_caps_malloc(AMOLED_HEIGHT * 20 * sizeof(lv_color_t), MALLOC_CAP_DMA);
    assert(buf1);
    lv_color_t *buf2 = (lv_color_t *) heap_caps_malloc(AMOLED_HEIGHT * 20 * sizeof(lv_color_t), MALLOC_CAP_DMA);
    assert(buf2);
    lv_disp_draw_buf_init(&disp_buf, buf1, buf2, AMOLED_HEIGHT * 20);
#endif

    ESP_LOGI(TAG, "Register display driver to LVGL");
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = AMOLED_HEIGHT;
    disp_drv.ver_res = AMOLED_WIDTH;
    disp_drv.flush_cb = example_lvgl_flush_cb;
    disp_drv.draw_buf = &disp_buf;
    disp_drv.full_refresh = DISPLAY_FULLRESH;
    lv_disp_drv_register(&disp_drv);

    ESP_LOGI(TAG, "Install LVGL tick timer");
    // Tick interface for LVGL (using esp_timer to generate 2ms periodic event)
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = &example_increase_lvgl_tick,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "lvgl_tick",
        .skip_unhandled_events = false
    };
    esp_timer_handle_t lvgl_tick_timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, EXAMPLE_LVGL_TICK_PERIOD_MS * 1000));

#if BOARD_HAS_TOUCH
    ESP_LOGI(TAG, "Register touch driver to LVGL");
    static lv_indev_drv_t indev_drv; // Input device driver (Touch)
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = example_lvgl_touch_cb;
    lv_indev_drv_register(&indev_drv);
#endif

    lvgl_mux = xSemaphoreCreateRecursiveMutex();
    assert(lvgl_mux);


    ESP_LOGI(TAG, "Display LVGL");
    // Lock the mutex due to the LVGL APIs are not thread-safe
    if (example_lvgl_lock(-1)) {

// #if   CONFIG_USE_DEMO_WIDGETS
        // lv_demo_widgets();
// #elif CONFIG_USE_DEMO_BENCHMARK
        // lv_demo_benchmark();
// #elif CONFIG_USE_DEMO_STRESS
//         lv_demo_stress();
// #elif CONFIG_USE_DEMO_MUSIC
        drum_screen_create(panel_result);
// #endif
        // Release the mutex
        example_lvgl_unlock();
    }
    // tskIDLE_PRIORITY,
    ESP_LOGI(TAG, "Create LVGL task");
    // xTaskCreate(example_lvgl_port_task, "LVGL", EXAMPLE_LVGL_TASK_STACK_SIZE, NULL, EXAMPLE_LVGL_TASK_PRIORITY, NULL);
    xTaskCreate(example_lvgl_port_task, "LVGL", EXAMPLE_LVGL_TASK_STACK_SIZE, NULL, tskIDLE_PRIORITY, NULL);

    panel_set_leds(leds_for_mode());
    if (panel_result == ESP_OK) {
        panel_start(on_button, on_switch);
        seq_set_step_cb(on_step);
        xTaskCreate(controls_task, "controls", 4096, NULL, 3, NULL);
    }
    if (can_load) {
        xTaskCreate(bank_loader_task, "banks", 6144, NULL, 2, &s_loader_task);
    }
    seq_set_playing(true);      // the beat runs from boot; Accessory 4 stops/starts it

}
