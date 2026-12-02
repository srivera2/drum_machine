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
//   Accessory 4  play / stop
// ---------------------------------------------------------------------------
#define NUM_PADS        PANEL_NUM_PADS
#define PAD_GAIN        255
#define UI_PERIOD_MS    30

enum app_mode_t { MODE_SOUND_SELECT, MODE_SEQUENCER, MODE_LIVE, NUM_MODES };

// Written only by the panel task (on_button), read by the UI.
static volatile int s_mode = MODE_SEQUENCER;
static volatile int s_sound = 0;            // selected sound = the sequencer track being edited

// Sounds: a random batch of WAVs from SAMPLE_DIR, one per pad.
#define SAMPLE_DIR          SD_MOUNT_POINT "/SR-16"
#define SAMPLE_SCAN_DEPTH   3       // how many levels of subfolders to search
static int s_pad_slot[NUM_PADS];            // audio slot per pad, -1 = none
static std::string s_pad_name[NUM_PADS];    // sample name per pad
static int s_kit_loaded = 0;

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

// Pick random WAVs from SAMPLE_DIR and load one per pad. Files the loader
// rejects (too long, odd format) are skipped. If the folder has fewer usable
// files than pads, they're repeated across the remaining pads.
static void load_random_kit(void)
{
    std::vector<std::string> files;
    find_wavs(SAMPLE_DIR, SAMPLE_SCAN_DEPTH, files);
    ESP_LOGI(TAG, "Found %u WAV file(s) under %s", (unsigned)files.size(), SAMPLE_DIR);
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

    for (size_t i = files.size(); i > 1; i--) {     // Fisher-Yates shuffle, hardware RNG
        std::swap(files[i - 1], files[esp_random() % i]);
    }

    int loaded = 0;
    for (const std::string &path : files) {
        if (loaded == NUM_PADS) {
            break;
        }
        int slot = audio_load_wav(path.c_str());
        if (slot < 0) {
            continue;
        }
        std::string name = path.substr(path.find_last_of('/') + 1);
        name = name.substr(0, name.size() - 4);     // drop ".wav"
        s_pad_slot[loaded] = slot;
        s_pad_name[loaded] = name;
        ESP_LOGI(TAG, "Pad %d -> %s", loaded + 1, path.c_str() + strlen(SAMPLE_DIR) + 1);
        loaded++;
    }

    for (int p = loaded; loaded > 0 && p < NUM_PADS; p++) {
        s_pad_slot[p] = s_pad_slot[p % loaded];
        s_pad_name[p] = s_pad_name[p % loaded];
    }
    for (int p = 0; p < NUM_PADS; p++) {
        seq_set_slot(p, s_pad_slot[p]);             // sequencer track N plays pad N's sound
    }
    s_kit_loaded = loaded;
    ESP_LOGI(TAG, "Kit: %d sample(s) loaded, %u KB PSRAM free", loaded,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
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
            seq_toggle_step(s_sound, pad_to_step(b, view_bar()));
            break;
        case MODE_LIVE:
            audio_play(s_pad_slot[b], PAD_GAIN, b);  // on top of the sequence, which keeps running
            break;
        }
    } else if (pressed) {
        // Sound select pauses the beat in place; leaving it resumes from there.
        switch (b - NUM_PADS) {
        case 0: s_mode = MODE_SOUND_SELECT; seq_set_paused(true); break;
        case 1: s_mode = MODE_SEQUENCER; seq_set_paused(false); break;
        case 2: s_mode = MODE_LIVE; seq_set_paused(false); break;
        case 3: seq_set_playing(!seq_is_playing()); break;
        }
    }
    panel_set_leds(leds_for_mode());
}

// Panel task, when a switch settles on a new position: the bar knob changes
// which bars play and what the LEDs show.
static void on_switch(int sw, int pos)
{
    (void)pos;
    if (sw == BAR_KNOB) {
        seq_set_loop_bar(view_bar());
        panel_set_leds(leds_for_mode());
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
#define COL_STEP_OFF    lv_palette_darken(LV_PALETTE_GREY, 4)
#define COL_DIM_TEXT    lv_palette_main(LV_PALETTE_GREY)

static const struct {
    const char *name;
    const char *hint;
    lv_palette_t color;
} MODE_INFO[NUM_MODES] = {
    { "SOUND SELECT", "Pick a sound with a pad. Beat paused",     LV_PALETTE_ORANGE },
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
    static int shown_view = -2, shown_full = -1, shown_partial = -1, shown_cursor = -2;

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
    int full, partial, cursor;
    if (bar == VIEW_PHRASE) {
        full = seq_beats(sound);
        partial = seq_beats_any(sound) & ~full;
        cursor = step >= 0 ? step / SEQ_STEPS_PER_BEAT : -1;
    } else {
        full = seq_bar(sound, bar);
        partial = 0;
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
    if (view_changed) {
        if (bar == VIEW_PHRASE) {
            lv_label_set_text(s_view_label, "ALL 4 BARS");
        } else {
            lv_label_set_text_fmt(s_view_label, LV_SYMBOL_LOOP " BAR %d", bar + 1);
        }
        lv_obj_align(s_view_label, LV_ALIGN_TOP_RIGHT, -8, 38);
        for (int g = 0; g < 4; g++) {
            lv_label_set_text_fmt(s_group_label[g], bar == VIEW_PHRASE ? "BAR %d" : "BEAT %d", g + 1);
        }
        shown_view = bar;
    }

    if (sound != shown_sound) {
        lv_label_set_text_fmt(s_sound_num_label, "SOUND %d", sound + 1);
        if (s_kit_loaded) {
            lv_obj_set_style_text_color(s_sound_name_label, lv_color_white(), 0);
            lv_label_set_text(s_sound_name_label, s_pad_name[sound].c_str());
        } else {
            lv_obj_set_style_text_color(s_sound_name_label, lv_palette_main(LV_PALETTE_RED), 0);
            lv_label_set_text(s_sound_name_label, "No samples loaded");
        }
        shown_sound = sound;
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

    if (mode_changed || full != shown_full || partial != shown_partial || cursor != shown_cursor) {
        for (int i = 0; i < GRID_CELLS; i++) {
            lv_color_t c = (full & (1 << i)) ? accent : (partial & (1 << i)) ? COL_PARTIAL(accent) : COL_STEP_OFF;
            lv_obj_set_style_bg_color(s_step_cell[i], c, 0);
            lv_obj_set_style_border_width(s_step_cell[i], i == cursor ? 2 : 0, 0);
        }
        shown_full = full;
        shown_partial = partial;
        shown_cursor = cursor;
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
    if (audio_init() == ESP_OK && sd_card_is_mounted()) {
        load_random_kit();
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
        xTaskCreate(controls_task, "controls", 3072, NULL, 3, NULL);
    }
    seq_set_playing(true);      // the beat runs from boot; Accessory 4 stops/starts it

}
