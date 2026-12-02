/**
 * @file      sequencer.h
 * @brief     Step sequencer: 16 tracks (one per pad sound) x 16 steps.
 *
 * A step is a quarter note, so 16 steps = 4 bars of 4/4. A dedicated task
 * keeps time from esp_timer (no drift) and fires audio_trigger() for every
 * track that has the current step on. All calls are safe from any task.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SEQ_STEPS        16
#define SEQ_TRACKS       16
#define SEQ_DEFAULT_BPM  120
#define SEQ_MIN_BPM      30
#define SEQ_MAX_BPM      300

/** Start the clock task (stopped). */
void seq_init(void);

/** Audio slot a track plays (-1 = silent). */
void seq_set_slot(int track, int slot);

/** Flip one step of one track; returns the new state. */
bool seq_toggle(int track, int step);

/** Steps of a track, bit n = step n on. */
uint16_t seq_track(int track);

/** Start from step 1, or stop. */
void seq_set_playing(bool playing);
bool seq_is_playing(void);

/** Step being played (0-15), -1 while stopped. */
int seq_current_step(void);

/** Tempo in quarter notes per minute; takes effect from the next step. */
void seq_set_bpm(int bpm);
int seq_bpm(void);

#ifdef __cplusplus
}
#endif
