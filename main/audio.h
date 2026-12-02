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

/**
 * Set up I2S on BOARD_I2S_* pins and start the mixer task.
 * ESP_ERR_NOT_SUPPORTED if the board has no I2S pins defined.
 */
esp_err_t audio_init(void);

/**
 * Load a WAV file into the next free slot.
 * Accepts PCM 16/24/32-bit int or 32-bit float, mono or stereo, any sample
 * rate (resampled to AUDIO_SAMPLE_RATE on load).
 * Returns the slot (>= 0), or a negative esp_err_t on failure.
 */
int audio_load_wav(const char *path);

/**
 * Start playing a slot. gain 0-255 (255 = full level).
 * Non-blocking and safe from any task (not from an ISR); if the trigger
 * queue is full the hit is dropped rather than stalling the caller.
 */
void audio_trigger(int slot, uint8_t gain);

/** Times the I2S output ran dry (should stay 0; non-zero = mixer starved). */
uint32_t audio_underruns(void);

/** Triggers dropped because the queue was full. */
uint32_t audio_dropped_triggers(void);

#ifdef __cplusplus
}
#endif
