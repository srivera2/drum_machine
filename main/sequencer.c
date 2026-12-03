/**
 * @file      sequencer.c
 * @brief     Step sequencer clock and pattern storage.
 */
#include <string.h>
#include "sequencer.h"
#include "audio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SEQ_TASK_PRIO   6       // above the panel poller: the beat must not wait on button work
#define SEQ_GAIN        255

static uint16_t s_pattern[SEQ_TRACKS][SEQ_BARS];   // bit n = 16th n of that bar; atomics only
static uint16_t s_ratchet[SEQ_TRACKS][SEQ_BARS];   // same layout: step fires SEQ_RATCHET_HITS times
static int s_slot[SEQ_TRACKS];
static portMUX_TYPE s_slot_lock = portMUX_INITIALIZER_UNLOCKED;   // guards s_slot as a set
static volatile int s_bpm = SEQ_DEFAULT_BPM;
static volatile bool s_playing;
static volatile int s_step = -1;
static volatile uint32_t s_start_gen;           // bumped on every start: restart from the top
static volatile bool s_paused;
static volatile int s_loop_bar = -1;            // -1 = all 4 bars
static TaskHandle_t s_task;
static volatile seq_step_cb_t s_step_cb;

static int64_t step_us(void)
{
    return 60LL * 1000 * 1000 / s_bpm / SEQ_STEPS_PER_BEAT;     // one 16th note
}

static bool step_on(int track, int step)
{
    uint16_t bar = __atomic_load_n(&s_pattern[track][step / SEQ_STEPS_PER_BAR], __ATOMIC_RELAXED);
    return bar & (1u << (step % SEQ_STEPS_PER_BAR));
}

static bool step_ratchet(int track, int step)
{
    uint16_t bar = __atomic_load_n(&s_ratchet[track][step / SEQ_STEPS_PER_BAR], __ATOMIC_RELAXED);
    return bar & (1u << (step % SEQ_STEPS_PER_BAR));
}

static int first_step(void)
{
    int bar = s_loop_bar;
    return bar < 0 ? 0 : bar * SEQ_STEPS_PER_BAR;
}

// The step after `step` inside the current loop. Looping one bar keeps the
// 16th position, so moving the bar knob mid-bar continues at the same spot.
static int next_step(int step)
{
    int bar = s_loop_bar;
    if (bar < 0) {
        return (step + 1) % SEQ_STEPS;
    }
    return bar * SEQ_STEPS_PER_BAR + (step + 1) % SEQ_STEPS_PER_BAR;
}

// Sleep until esp_timer time `at`, waking early if playback stops, pauses or
// restarts. Returns how far past `at` we woke (<= 0 = on time or late by
// that much), or a positive value if interrupted before `at`.
static int64_t wait_until(int64_t at, uint32_t gen)
{
    int64_t wait = 0;
    while (s_playing && gen == s_start_gen && !s_paused &&
           (wait = at - esp_timer_get_time()) > 0) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((wait + 999) / 1000));   // woken early by stop/pause
    }
    return (s_playing && gen == s_start_gen && !s_paused) ? wait : 1;
}

// Steps are scheduled on an absolute timeline (next += step length), so
// sleep rounding never accumulates: jitter is <= 1 tick, drift is zero.
static void seq_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (!s_playing) {
            s_step = -1;
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        uint32_t gen = s_start_gen;
        int step = first_step();
        int64_t next = esp_timer_get_time();
        while (s_playing && gen == s_start_gen) {
            if (s_paused) {
                // Hold here (s_step keeps the last step played); on resume the
                // pending step plays straight away and the timeline restarts from now.
                while (s_paused && s_playing && gen == s_start_gen) {
                    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                }
                next = esp_timer_get_time();
                continue;
            }

            s_step = step;
            int slot[SEQ_TRACKS];                   // one consistent kit for the whole step
            taskENTER_CRITICAL(&s_slot_lock);
            memcpy(slot, s_slot, sizeof(slot));
            taskEXIT_CRITICAL(&s_slot_lock);
            int64_t start = next, len = step_us();
            uint32_t ratchets = 0;                  // tracks to re-fire inside this step
            for (int t = 0; t < SEQ_TRACKS; t++) {
                if (step_on(t, step)) {
                    audio_play(slot[t], SEQ_GAIN, t);       // track t = pad t's sound and FX bus
                    if (step_ratchet(t, step)) {
                        ratchets |= 1u << t;
                    }
                }
            }
            seq_step_cb_t cb = s_step_cb;
            if (cb) {
                cb(step);
            }
            next += len;

            // Ratchet hits at even fractions of the step.
            for (int hit = 1; ratchets && hit < SEQ_RATCHET_HITS; hit++) {
                if (wait_until(start + len * hit / SEQ_RATCHET_HITS, gen) > 0) {
                    break;                          // stopped / paused / restarted meanwhile
                }
                for (int t = 0; t < SEQ_TRACKS; t++) {
                    if (ratchets & (1u << t)) {
                        audio_play(slot[t], SEQ_GAIN, t);
                    }
                }
            }

            int64_t wait = wait_until(next, gen);
            step = next_step(step);             // after the wait: picks up a loop change made meanwhile
            if (-wait > step_us()) {
                next = esp_timer_get_time();    // fell a whole step behind: resync, don't burst
            }
        }
    }
}

void seq_init(void)
{
    for (int t = 0; t < SEQ_TRACKS; t++) {
        s_slot[t] = -1;
    }
    xTaskCreate(seq_task, "seq", 3072, NULL, SEQ_TASK_PRIO, &s_task);
}

void seq_set_step_cb(seq_step_cb_t cb)
{
    s_step_cb = cb;
}

void seq_set_slot(int track, int slot)
{
    if (track >= 0 && track < SEQ_TRACKS) {
        taskENTER_CRITICAL(&s_slot_lock);
        s_slot[track] = slot;
        taskEXIT_CRITICAL(&s_slot_lock);
    }
}

void seq_set_slots(const int *slots)
{
    taskENTER_CRITICAL(&s_slot_lock);
    memcpy(s_slot, slots, sizeof(s_slot));
    taskEXIT_CRITICAL(&s_slot_lock);
}

bool seq_toggle_step(int track, int step)
{
    if (track < 0 || track >= SEQ_TRACKS || step < 0 || step >= SEQ_STEPS) {
        return false;
    }
    uint16_t bit = (uint16_t)(1u << (step % SEQ_STEPS_PER_BAR));
    int bar = step / SEQ_STEPS_PER_BAR;
    bool on = __atomic_xor_fetch(&s_pattern[track][bar], bit, __ATOMIC_RELAXED) & bit;
    if (!on) {
        __atomic_and_fetch(&s_ratchet[track][bar], (uint16_t)~bit, __ATOMIC_RELAXED);
    }
    return on;
}

bool seq_toggle_ratchet(int track, int step)
{
    if (track < 0 || track >= SEQ_TRACKS || step < 0 || step >= SEQ_STEPS) {
        return false;
    }
    uint16_t bit = (uint16_t)(1u << (step % SEQ_STEPS_PER_BAR));
    int bar = step / SEQ_STEPS_PER_BAR;
    bool on = __atomic_xor_fetch(&s_ratchet[track][bar], bit, __ATOMIC_RELAXED) & bit;
    if (on) {
        __atomic_or_fetch(&s_pattern[track][bar], bit, __ATOMIC_RELAXED);
    }
    return on;
}

uint16_t seq_bar_ratchets(int track, int bar)
{
    if (track < 0 || track >= SEQ_TRACKS || bar < 0 || bar >= SEQ_BARS) {
        return 0;
    }
    return __atomic_load_n(&s_ratchet[track][bar], __ATOMIC_RELAXED);
}

uint16_t seq_beats_ratchets(int track)
{
    uint16_t out = 0;
    for (int bar = 0; bar < SEQ_BARS; bar++) {
        uint16_t r = seq_bar_ratchets(track, bar);
        for (int q = 0; q < 4; q++) {
            if (r & (1u << (q * SEQ_STEPS_PER_BEAT))) {
                out |= (uint16_t)(1u << (bar * 4 + q));
            }
        }
    }
    return out;
}

void seq_clear_all(void)
{
    for (int t = 0; t < SEQ_TRACKS; t++) {
        for (int b = 0; b < SEQ_BARS; b++) {
            __atomic_store_n(&s_pattern[t][b], 0, __ATOMIC_RELAXED);
            __atomic_store_n(&s_ratchet[t][b], 0, __ATOMIC_RELAXED);
        }
    }
}

uint16_t seq_bar(int track, int bar)
{
    if (track < 0 || track >= SEQ_TRACKS || bar < 0 || bar >= SEQ_BARS) {
        return 0;
    }
    return __atomic_load_n(&s_pattern[track][bar], __ATOMIC_RELAXED);
}

// Folds each bar's 16 sixteenths into its 4 beats. `any` = a beat counts if
// any of its 16ths is on; otherwise only its first 16th (the downbeat) counts.
static uint16_t beats(int track, bool any)
{
    uint16_t out = 0;
    for (int bar = 0; bar < SEQ_BARS; bar++) {
        uint16_t b = seq_bar(track, bar);
        for (int q = 0; q < 4; q++) {
            uint16_t sixteenths = (b >> (q * SEQ_STEPS_PER_BEAT)) & 0xF;
            if (any ? sixteenths : (sixteenths & 1)) {
                out |= (uint16_t)(1u << (bar * 4 + q));
            }
        }
    }
    return out;
}

uint16_t seq_beats(int track)
{
    return beats(track, false);
}

uint16_t seq_beats_any(int track)
{
    return beats(track, true);
}

void seq_set_playing(bool playing)
{
    if (playing) {
        s_start_gen++;
    }
    s_playing = playing;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool seq_is_playing(void)
{
    return s_playing;
}

void seq_set_paused(bool paused)
{
    s_paused = paused;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool seq_is_paused(void)
{
    return s_paused;
}

void seq_set_loop_bar(int bar)
{
    s_loop_bar = (bar >= 0 && bar < SEQ_BARS) ? bar : -1;
}

int seq_loop_bar(void)
{
    return s_loop_bar;
}

int seq_current_step(void)
{
    return s_step;
}

void seq_set_bpm(int bpm)
{
    s_bpm = bpm < SEQ_MIN_BPM ? SEQ_MIN_BPM : bpm > SEQ_MAX_BPM ? SEQ_MAX_BPM : bpm;
}

int seq_bpm(void)
{
    return s_bpm;
}
