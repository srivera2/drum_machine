/**
 * @file      sequencer.h
 * @brief     Step sequencer: 16 tracks (one per pad sound) x 4 bars of 16th notes.
 *
 * The pattern is stored at 16th-note resolution: 4 bars x 16 = 64 steps per
 * track, step = bar * 16 + sixteenth. Beat n (quarter note, 0-15) starts at
 * step n * 4. A dedicated task keeps time from esp_timer (no drift) and fires
 * audio_trigger() for every track that has the current step on.
 * Playback can loop all 4 bars or a single bar (seq_set_loop_bar), and can be
 * paused in place (seq_set_paused) without losing its position.
 * All calls are safe from any task.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SEQ_BARS            4
#define SEQ_STEPS_PER_BAR   16                          // 16th notes per bar (4/4)
#define SEQ_STEPS_PER_BEAT  4                           // 16th notes per quarter note
#define SEQ_STEPS           (SEQ_BARS * SEQ_STEPS_PER_BAR)  // 64
#define SEQ_BEATS           (SEQ_STEPS / SEQ_STEPS_PER_BEAT) // 16 quarter notes
#define SEQ_TRACKS          16
#define SEQ_DEFAULT_BPM     120
#define SEQ_MIN_BPM         30
#define SEQ_MAX_BPM         300
#define SEQ_RATCHET_HITS    3                           // a ratcheted step fires this many even hits

/** Start the clock task (stopped). */
void seq_init(void);

/** Audio slot a track plays (-1 = silent). */
void seq_set_slot(int track, int slot);

/**
 * Set every track's slot in one go (SEQ_TRACKS entries). A step never sees a
 * mix of old and new slots: it plays either all old sounds or all new ones.
 */
void seq_set_slots(const int *slots);

/** Flip one 16th-note step (0-63) of one track; returns the new state. */
bool seq_toggle_step(int track, int step);

/**
 * Flip a step's ratchet (SEQ_RATCHET_HITS quick hits inside the step instead
 * of one). Ratcheting a step that is off also turns it on; turning a step off
 * with seq_toggle_step() drops its ratchet. Returns the new ratchet state.
 */
bool seq_toggle_ratchet(int track, int step);

/** Ratcheted 16ths of one bar (0-3), bit n = 16th n ratcheted. */
uint16_t seq_bar_ratchets(int track, int bar);

/** Quarter-note view: bit n = the 16th on beat n is ratcheted. */
uint16_t seq_beats_ratchets(int track);

/** Wipe every step and ratchet of every track. Sounds, tempo and transport are untouched. */
void seq_clear_all(void);

/** The 16 sixteenth notes of one bar (0-3), bit n = 16th n on. */
uint16_t seq_bar(int track, int bar);

/** Quarter-note view: bit n = the 16th on beat n (step n * 4) is on. */
uint16_t seq_beats(int track);

/** Quarter-note view: bit n = any 16th within beat n is on. */
uint16_t seq_beats_any(int track);

/** Start from the top of the loop, or stop. */
void seq_set_playing(bool playing);
bool seq_is_playing(void);

/**
 * Hold playback where it is (pause) or carry on from there (resume).
 * Independent of play/stop: pausing a stopped sequencer just keeps it silent
 * until it is both playing and unpaused.
 */
void seq_set_paused(bool paused);
bool seq_is_paused(void);

/**
 * Loop one bar (0-3) on repeat, or all 4 bars (-1). Takes effect at the next
 * 16th and keeps the position within the bar, so switching never breaks the groove.
 */
void seq_set_loop_bar(int bar);
int seq_loop_bar(void);

/** 16th-note step being played (0-63; held while paused), -1 while stopped. */
int seq_current_step(void);

/**
 * Called from the sequencer task each time a step (0-63) starts playing, right
 * after its sounds are triggered. Runs at high priority: keep it short, never block.
 */
typedef void (*seq_step_cb_t)(int step);
void seq_set_step_cb(seq_step_cb_t cb);

/** Tempo in quarter notes per minute; takes effect from the next step. */
void seq_set_bpm(int bpm);
int seq_bpm(void);

#ifdef __cplusplus
}
#endif
