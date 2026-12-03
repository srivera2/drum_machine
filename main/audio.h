/**
 * @file      audio.h
 * @brief     Sample playback engine: WAV loader + polyphonic mixer -> I2S out.
 *
 * Samples are loaded once from the SD card into PSRAM (converted to mono
 * 16-bit at AUDIO_SAMPLE_RATE). A high-priority mixer task sums up to
 * AUDIO_NUM_VOICES playing samples and streams them to the I2S amp.
 *
 *   audio_init();
 *   int kick = audio_load_wav("/sdcard/samples/kick.wav");
 *   audio_trigger(kick, 255);      // from any task, returns immediately
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AUDIO_SAMPLE_RATE   44100
#define AUDIO_MAX_SAMPLES   32      // sample slots
#define AUDIO_NUM_VOICES    16      // sounds that can play at once (a full sequencer step + live pads)
#define AUDIO_MAX_SECONDS   10      // longest sample accepted
#define AUDIO_NUM_BUSES     16      // FX buses (one per pad sound): EQ + saturation each
#define AUDIO_EQ_MAX_DB     12.0f   // EQ band gain range is +/- this

/**
 * Set up I2S on BOARD_I2S_* pins and start the mixer task.
 * ESP_ERR_NOT_SUPPORTED if the board has no I2S pins defined.
 */
esp_err_t audio_init(void);

/**
 * Load a WAV file into a free slot (one freed by audio_unload() is reused).
 * Call from one task at a time; it blocks on the SD card for a few hundred ms.
 * Accepts PCM 16/24/32-bit int or 32-bit float, mono or stereo, any sample
 * rate (resampled to AUDIO_SAMPLE_RATE on load).
 * Returns the slot (>= 0), or a negative esp_err_t on failure.
 */
int audio_load_wav(const char *path);

/**
 * Free a slot: any voice still playing it is cut first, so its memory can
 * go. Blocks for about one mixer block (~2 ms). Not from the mixer or an ISR.
 */
void audio_unload(int slot);

/**
 * Start playing a slot through FX bus `bus` (0..AUDIO_NUM_BUSES-1), or dry
 * (bus -1). gain 0-255 (255 = full level).
 * Non-blocking and safe from any task (not from an ISR); if the trigger
 * queue is full the hit is dropped rather than stalling the caller.
 */
void audio_play(int slot, uint8_t gain, int bus);

/** Same as audio_play(slot, gain, -1): no FX. */
void audio_trigger(int slot, uint8_t gain);

/**
 * Set one bus's FX: 3-band EQ (low shelf 120 Hz, mid peak 1 kHz, high shelf
 * 6 kHz) in dB, clamped to +/-AUDIO_EQ_MAX_DB, and saturation drive 0-1
 * (0 = clean). All zero = bypass. Coefficients are computed here, in the
 * caller's task; the mixer picks them up at its next block. Safe from any task.
 */
void audio_set_bus_fx(int bus, float low_db, float mid_db, float high_db, float drive);

/**
 * 3-band EQ on the whole mix (same bands and range as the per-bus EQ), in dB.
 * Sits after the reverb, before the bitcrush. All zero = bypass. Safe from any task.
 */
void audio_set_master_eq(float low_db, float mid_db, float high_db);

/**
 * Saturation on the whole mix, drive 0-1 (0 = clean), same curve as the
 * per-bus drive. Sits after the master EQ, before the bitcrush. Safe from any task.
 */
void audio_set_master_drive(float drive);

/**
 * Master volume 0-255 (255 = full, the default). Applied to the final mix and
 * ramped over one audio block, so moving it doesn't click. Safe from any task.
 */
void audio_set_volume(uint8_t volume);

/**
 * Whole-mix FX, each 0-1 (0 = off): `crush` lowers bit depth (16 -> 4 bits)
 * and sample rate (down to ~1/24) together; `reverb` sets how wet and how long
 * the hall reverb is. Chain: sounds -> reverb -> master EQ -> saturation -> bitcrush -> volume.
 * Safe from any task.
 */
void audio_set_master_fx(float crush, float reverb);

/** Times the I2S output ran dry (should stay 0; non-zero = mixer starved). */
uint32_t audio_underruns(void);

/** Triggers dropped because the queue was full. */
uint32_t audio_dropped_triggers(void);

#ifdef __cplusplus
}
#endif
