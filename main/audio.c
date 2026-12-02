/**
 * @file      audio.c
 * @brief     Sample playback engine: WAV loader + polyphonic mixer -> I2S out.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include "audio.h"
#include "product_pins.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "audio";

// ---------------------------------------------------------------------------
// Sample bank (shared by loader and mixer)
// ---------------------------------------------------------------------------
typedef struct {
    int16_t *data;      // mono, AUDIO_SAMPLE_RATE, in PSRAM
    uint32_t len;       // frames
} sample_t;

static sample_t s_samples[AUDIO_MAX_SAMPLES];
static volatile int s_num_samples = 0;

// ---------------------------------------------------------------------------
// WAV loader
// ---------------------------------------------------------------------------
#define WAV_FMT_PCM         1
#define WAV_FMT_FLOAT       3
#define WAV_FMT_EXTENSIBLE  0xFFFE

static void *alloc_audio(size_t bytes)
{
    void *p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(bytes);
}

static uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

// One channel value -> int32 in 16-bit range.
static int32_t decode_one(const uint8_t *p, int format, int bits)
{
    if (format == WAV_FMT_FLOAT) {
        float f;
        memcpy(&f, p, sizeof(f));
        if (f > 1.0f) f = 1.0f;
        if (f < -1.0f) f = -1.0f;
        return (int32_t)(f * 32767.0f);
    }
    switch (bits) {
    case 16:
        return (int16_t)rd16(p);
    case 24: {
        int32_t v = p[0] | (p[1] << 8) | (p[2] << 16);
        if (v & 0x800000) {
            v |= (int32_t)0xFF000000;
        }
        return v >> 8;
    }
    case 32:
        return (int32_t)rd32(p) >> 16;
    default:
        return 0;
    }
}

int audio_load_wav(const char *path)
{
    if (s_num_samples >= AUDIO_MAX_SAMPLES) {
        ESP_LOGE(TAG, "No free sample slots");
        return -ESP_ERR_NO_MEM;
    }

    FILE *f = fopen(path, "rb");
    if (!f) {
        ESP_LOGE(TAG, "Can't open %s", path);
        return -ESP_ERR_NOT_FOUND;
    }

    int err = -ESP_ERR_INVALID_ARG;
    int16_t *mono = NULL;
    uint8_t *buf = NULL;
    uint8_t hdr[40];

    if (fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) || memcmp(hdr + 8, "WAVE", 4)) {
        ESP_LOGE(TAG, "%s: not a WAV file", path);
        goto out;
    }

    // Walk chunks: need "fmt " then "data"; skip anything else (LIST, etc.).
    int format = 0, channels = 0, bits = 0;
    uint32_t rate = 0, data_size = 0;
    bool have_fmt = false, have_data = false;
    while (!have_data && fread(hdr, 1, 8, f) == 8) {
        uint32_t size = rd32(hdr + 4);
        long skip = size + (size & 1);              // chunks are word aligned
        if (!memcmp(hdr, "fmt ", 4)) {
            uint32_t n = size < sizeof(hdr) ? size : sizeof(hdr);
            if (n < 16 || fread(hdr, 1, n, f) != n) {
                break;
            }
            format = rd16(hdr);
            channels = rd16(hdr + 2);
            rate = rd32(hdr + 4);
            bits = rd16(hdr + 14);
            if (format == WAV_FMT_EXTENSIBLE && n >= 26) {
                format = rd16(hdr + 24);            // first 2 bytes of the SubFormat GUID
            }
            have_fmt = true;
            skip -= n;
        } else if (!memcmp(hdr, "data", 4)) {
            data_size = size;
            have_data = true;
            break;
        }
        if (skip && fseek(f, skip, SEEK_CUR)) {
            break;
        }
    }

    if (!have_fmt || !have_data) {
        ESP_LOGE(TAG, "%s: missing fmt/data chunk", path);
        goto out;
    }
    bool ok_int = format == WAV_FMT_PCM && (bits == 16 || bits == 24 || bits == 32);
    bool ok_flt = format == WAV_FMT_FLOAT && bits == 32;
    if ((!ok_int && !ok_flt) || channels < 1 || channels > 2 || rate == 0) {
        ESP_LOGE(TAG, "%s: unsupported format %d, %d-bit, %d ch, %lu Hz", path,
                 format, bits, channels, (unsigned long)rate);
        goto out;
    }

    int frame_bytes = channels * bits / 8;
    uint32_t frames = data_size / frame_bytes;
    uint32_t out_frames = (uint32_t)((uint64_t)frames * AUDIO_SAMPLE_RATE / rate);
    if (frames == 0 || out_frames > AUDIO_MAX_SECONDS * AUDIO_SAMPLE_RATE) {
        ESP_LOGE(TAG, "%s: length %lu frames not accepted (max %d s)", path,
                 (unsigned long)frames, AUDIO_MAX_SECONDS);
        err = -ESP_ERR_INVALID_SIZE;
        goto out;
    }

    // Decode to mono int16 at the file's rate.
    mono = alloc_audio(frames * sizeof(int16_t));
    const int chunk_frames = 1024;
    buf = malloc(chunk_frames * frame_bytes);
    if (!mono || !buf) {
        err = -ESP_ERR_NO_MEM;
        goto out;
    }
    uint32_t done = 0;
    while (done < frames) {
        uint32_t want = frames - done < (uint32_t)chunk_frames ? frames - done : (uint32_t)chunk_frames;
        size_t got = fread(buf, frame_bytes, want, f);
        for (size_t i = 0; i < got; i++) {
            const uint8_t *p = buf + i * frame_bytes;
            int32_t v = decode_one(p, format, bits);
            if (channels == 2) {
                v = (v + decode_one(p + bits / 8, format, bits)) / 2;
            }
            mono[done + i] = (int16_t)v;
        }
        done += got;
        if (got < want) {
            break;                  // truncated file: keep what we have
        }
    }
    frames = done;
    if (frames == 0) {
        ESP_LOGE(TAG, "%s: no audio data could be read", path);
        goto out;
    }

    // Resample (linear) if the file isn't at the engine rate.
    int16_t *final = mono;
    if (rate != AUDIO_SAMPLE_RATE) {
        out_frames = (uint32_t)((uint64_t)frames * AUDIO_SAMPLE_RATE / rate);
        final = alloc_audio(out_frames * sizeof(int16_t));
        if (!final) {
            err = -ESP_ERR_NO_MEM;
            goto out;
        }
        uint64_t step = ((uint64_t)rate << 16) / AUDIO_SAMPLE_RATE;   // 16.16 fixed point
        uint64_t pos = 0;
        for (uint32_t i = 0; i < out_frames; i++, pos += step) {
            uint32_t idx = pos >> 16;
            int32_t frac = pos & 0xFFFF;
            int32_t a = mono[idx];
            int32_t b = idx + 1 < frames ? mono[idx + 1] : a;
            final[i] = (int16_t)(a + (((b - a) * frac) >> 16));
        }
        free(mono);
        mono = NULL;
    } else {
        out_frames = frames;
        mono = NULL;                // ownership moves to the sample bank
    }

    int slot = s_num_samples;
    s_samples[slot].data = final;
    s_samples[slot].len = out_frames;
    s_num_samples = slot + 1;       // publish last, so the mixer never sees a half-filled slot
    ESP_LOGI(TAG, "Loaded %s -> slot %d (%d-bit %s, %d ch, %lu Hz, %lu ms)", path, slot,
             bits, format == WAV_FMT_FLOAT ? "float" : "int", channels, (unsigned long)rate,
             (unsigned long)(out_frames * 1000ULL / AUDIO_SAMPLE_RATE));
    err = slot;

out:
    free(buf);
    free(mono);
    fclose(f);
    return err;
}

#if defined(BOARD_I2S_BCLK) && defined(BOARD_I2S_WS) && defined(BOARD_I2S_DOUT)

#include "driver/i2s_std.h"

// ---------------------------------------------------------------------------
// Mixer + I2S
//
// Latency = DMA_DESC_NUM * DMA_FRAME_NUM frames queued ahead of the speaker:
// 4 * 96 = 384 frames = ~8.7 ms at 44.1 kHz. Lower = snappier but less margin
// against the mixer being starved (watch audio_underruns()).
// ---------------------------------------------------------------------------
#define DMA_DESC_NUM        4
#define DMA_FRAME_NUM       96      // frames per DMA buffer = mixer block size
#define MIXER_TASK_PRIO     10      // above everything else in the app
#define MIXER_TASK_CORE     1       // own core, away from LVGL/SD/Wi-Fi work
#define TRIGGER_QUEUE_LEN   32

typedef struct {
    const int16_t *data;
    uint32_t len;
    uint32_t pos;
    int32_t gain;       // 1..256 (Q8)
    bool active;
} voice_t;

typedef struct {
    uint8_t slot;
    uint8_t gain;
} trigger_t;

static i2s_chan_handle_t s_tx = NULL;
static QueueHandle_t s_triggers = NULL;
static voice_t s_voices[AUDIO_NUM_VOICES];     // touched only by the mixer task
static volatile uint32_t s_underruns = 0;
static volatile uint32_t s_dropped = 0;

static bool IRAM_ATTR on_send_q_ovf(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
    s_underruns = s_underruns + 1;      // DMA had nothing new to send -> output silence
    return false;
}

static void start_voice(const trigger_t *t)
{
    if (t->slot >= s_num_samples) {
        return;
    }
    // Free voice, else steal the one that has played the longest.
    voice_t *v = NULL;
    for (int i = 0; i < AUDIO_NUM_VOICES; i++) {
        if (!s_voices[i].active) {
            v = &s_voices[i];
            break;
        }
        if (!v || s_voices[i].pos > v->pos) {
            v = &s_voices[i];
        }
    }
    v->data = s_samples[t->slot].data;
    v->len = s_samples[t->slot].len;
    v->pos = 0;
    v->gain = (int32_t)t->gain + 1;
    v->active = true;
}

static void mixer_task(void *arg)
{
    static int32_t acc[DMA_FRAME_NUM];
    static int16_t out[DMA_FRAME_NUM * 2];      // interleaved L/R

    while (1) {
        trigger_t t;
        while (xQueueReceive(s_triggers, &t, 0) == pdTRUE) {
            start_voice(&t);
        }

        memset(acc, 0, sizeof(acc));
        for (int i = 0; i < AUDIO_NUM_VOICES; i++) {
            voice_t *v = &s_voices[i];
            if (!v->active) {
                continue;
            }
            uint32_t n = v->len - v->pos;
            if (n > DMA_FRAME_NUM) {
                n = DMA_FRAME_NUM;
            }
            const int16_t *src = v->data + v->pos;
            for (uint32_t k = 0; k < n; k++) {
                acc[k] += src[k] * v->gain;
            }
            v->pos += n;
            if (v->pos >= v->len) {
                v->active = false;
            }
        }

        for (int k = 0; k < DMA_FRAME_NUM; k++) {
            int32_t s = acc[k] >> 8;
            if (s > INT16_MAX) s = INT16_MAX;       // hard clip when many voices stack up
            if (s < INT16_MIN) s = INT16_MIN;
            out[2 * k] = out[2 * k + 1] = (int16_t)s;
        }

        // Blocks until a DMA buffer frees up -> this paces the loop to real time.
        size_t written;
        i2s_channel_write(s_tx, out, sizeof(out), &written, portMAX_DELAY);
    }
}

esp_err_t audio_init(void)
{
    if (s_tx) {
        return ESP_OK;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = DMA_DESC_NUM;
    chan_cfg.dma_frame_num = DMA_FRAME_NUM;
    chan_cfg.auto_clear = true;         // on underrun send silence, not stale audio
    esp_err_t ret = i2s_new_channel(&chan_cfg, &s_tx, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel failed: %s", esp_err_to_name(ret));
        return ret;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = BOARD_I2S_BCLK,
            .ws = BOARD_I2S_WS,
            .dout = BOARD_I2S_DOUT,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    ret = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (ret == ESP_OK) {
        i2s_event_callbacks_t cbs = { .on_send_q_ovf = on_send_q_ovf };
        ret = i2s_channel_register_event_callback(s_tx, &cbs, NULL);
    }
    if (ret == ESP_OK) {
        ret = i2s_channel_enable(s_tx);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S setup failed: %s", esp_err_to_name(ret));
        i2s_del_channel(s_tx);
        s_tx = NULL;
        return ret;
    }

    s_triggers = xQueueCreate(TRIGGER_QUEUE_LEN, sizeof(trigger_t));
    if (!s_triggers ||
        xTaskCreatePinnedToCore(mixer_task, "mixer", 4096, NULL, MIXER_TASK_PRIO, NULL, MIXER_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start mixer");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "I2S out: BCLK=%d WS=%d DOUT=%d, %d Hz, %d voices, ~%d ms buffer",
             BOARD_I2S_BCLK, BOARD_I2S_WS, BOARD_I2S_DOUT, AUDIO_SAMPLE_RATE, AUDIO_NUM_VOICES,
             DMA_DESC_NUM * DMA_FRAME_NUM * 1000 / AUDIO_SAMPLE_RATE);
    return ESP_OK;
}

void audio_trigger(int slot, uint8_t gain)
{
    if (!s_triggers || slot < 0) {
        return;
    }
    trigger_t t = { .slot = (uint8_t)slot, .gain = gain };
    if (xQueueSend(s_triggers, &t, 0) != pdTRUE) {
        s_dropped = s_dropped + 1;
    }
}

uint32_t audio_underruns(void)
{
    return s_underruns;
}

uint32_t audio_dropped_triggers(void)
{
    return s_dropped;
}

#else  // no I2S pins on this board

esp_err_t audio_init(void)
{
    ESP_LOGW(TAG, "No I2S pins defined for this board");
    return ESP_ERR_NOT_SUPPORTED;
}

void audio_trigger(int slot, uint8_t gain)
{
    (void)slot;
    (void)gain;
}

uint32_t audio_underruns(void)
{
    return 0;
}

uint32_t audio_dropped_triggers(void)
{
    return 0;
}

#endif
