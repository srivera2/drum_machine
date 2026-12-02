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

static uint16_t s_pattern[SEQ_TRACKS];          // bit n = step n; atomics only
static int s_slot[SEQ_TRACKS];
static volatile int s_bpm = SEQ_DEFAULT_BPM;
static volatile bool s_playing;
static volatile int s_step = -1;
static volatile uint32_t s_start_gen;           // bumped on every start: restart from step 1
static TaskHandle_t s_task;

static int64_t step_us(void)
{
    return 60LL * 1000 * 1000 / s_bpm;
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

        int step = 0;
        uint32_t gen = s_start_gen;
        int64_t next = esp_timer_get_time();
        while (s_playing && gen == s_start_gen) {
            s_step = step;
            for (int t = 0; t < SEQ_TRACKS; t++) {
                if (__atomic_load_n(&s_pattern[t], __ATOMIC_RELAXED) & (1u << step)) {
                    audio_trigger(s_slot[t], SEQ_GAIN);
                }
            }
            step = (step + 1) % SEQ_STEPS;
            next += step_us();

            int64_t wait = 0;
            while (s_playing && gen == s_start_gen && (wait = next - esp_timer_get_time()) > 0) {
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((wait + 999) / 1000));   // woken early by stop
            }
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

bool seq_toggle(int track, int step)
{
    if (track < 0 || track >= SEQ_TRACKS || step < 0 || step >= SEQ_STEPS) {
        return false;
    }
    uint16_t bit = (uint16_t)(1u << step);
    return __atomic_xor_fetch(&s_pattern[track], bit, __ATOMIC_RELAXED) & bit;
}

uint16_t seq_track(int track)
{
    return (track >= 0 && track < SEQ_TRACKS) ? __atomic_load_n(&s_pattern[track], __ATOMIC_RELAXED) : 0;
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
