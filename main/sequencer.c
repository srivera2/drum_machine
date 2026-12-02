/**
 * @file      sequencer.c
 * @brief     Step sequencer clock and pattern storage.
 */
#include "sequencer.h"
#include "audio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SEQ_TASK_PRIO   6       // above the panel poller: the beat must not wait on button work
#define SEQ_GAIN        255

static uint16_t s_pattern[SEQ_TRACKS][SEQ_BARS];   // bit n = 16th n of that bar; atomics only
static int s_slot[SEQ_TRACKS];
static volatile int s_bpm = SEQ_DEFAULT_BPM;
static volatile bool s_playing;
static volatile int s_step = -1;
static volatile uint32_t s_start_gen;           // bumped on every start: restart from the top
static volatile bool s_paused;
static volatile int s_loop_bar = -1;            // -1 = all 4 bars
static TaskHandle_t s_task;

static int64_t step_us(void)
{
    return 60LL * 1000 * 1000 / s_bpm / SEQ_STEPS_PER_BEAT;     // one 16th note
}

static bool step_on(int track, int step)
{
    uint16_t bar = __atomic_load_n(&s_pattern[track][step / SEQ_STEPS_PER_BAR], __ATOMIC_RELAXED);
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
            for (int t = 0; t < SEQ_TRACKS; t++) {
                if (step_on(t, step)) {
                    audio_play(s_slot[t], SEQ_GAIN, t);     // track t = pad t's sound and FX bus
                }
            }
            next += step_us();

            int64_t wait = 0;
            while (s_playing && gen == s_start_gen && !s_paused &&
                   (wait = next - esp_timer_get_time()) > 0) {
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((wait + 999) / 1000));   // woken early by stop/pause
            }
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

void seq_set_slot(int track, int slot)
{
    if (track >= 0 && track < SEQ_TRACKS) {
        s_slot[track] = slot;
    }
}

bool seq_toggle_step(int track, int step)
{
    if (track < 0 || track >= SEQ_TRACKS || step < 0 || step >= SEQ_STEPS) {
        return false;
    }
    uint16_t bit = (uint16_t)(1u << (step % SEQ_STEPS_PER_BAR));
    return __atomic_xor_fetch(&s_pattern[track][step / SEQ_STEPS_PER_BAR], bit, __ATOMIC_RELAXED) & bit;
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
