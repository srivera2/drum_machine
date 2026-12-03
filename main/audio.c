/**
 * @file      audio.c
 * @brief     Sample playback engine: WAV loader + polyphonic mixer -> I2S out.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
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
    int16_t *data;      // mono, AUDIO_SAMPLE_RATE, in PSRAM; NULL = free slot
    uint32_t len;       // frames
} sample_t;

// A slot is published by storing `data` last (release) and read by loading
// `data` first (acquire), so a non-NULL data always comes with its own len.
static sample_t s_samples[AUDIO_MAX_SAMPLES];

static int free_slot(void)
{
    for (int i = 0; i < AUDIO_MAX_SAMPLES; i++) {
        if (!__atomic_load_n(&s_samples[i].data, __ATOMIC_ACQUIRE)) {
            return i;
        }
    }
    return -1;
}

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
    if (free_slot() < 0) {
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

    int slot = free_slot();
    s_samples[slot].len = out_frames;
    __atomic_store_n(&s_samples[slot].data, final, __ATOMIC_RELEASE);   // publish last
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
    float gain;         // 0..1
    int8_t bus;         // FX bus, -1 = dry
    bool active;
} voice_t;

typedef struct {
    uint8_t slot;
    uint8_t gain;
    int8_t bus;
} trigger_t;

static i2s_chan_handle_t s_tx = NULL;
static QueueHandle_t s_triggers = NULL;
static voice_t s_voices[AUDIO_NUM_VOICES];     // touched only by the mixer task
static volatile uint32_t s_underruns = 0;
// audio_unload() -> mixer: cut voices playing `s_kill_data`, then ack.
static const int16_t *volatile s_kill_data;
static volatile uint32_t s_kill_req, s_kill_ack;
static volatile uint32_t s_dropped = 0;
static volatile int32_t s_master = 256;         // Q8 master gain target, 0..256

static bool IRAM_ATTR on_send_q_ovf(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
    s_underruns = s_underruns + 1;      // DMA had nothing new to send -> output silence
    return false;
}

// ---------------------------------------------------------------------------
// Per-bus FX: 3 biquads (RBJ cookbook) in series, then a soft-clip saturator.
// Runs in float on the mixer's core. A bus is only processed while it has
// voices, plus a short tail so the filters ring out instead of cutting off.
// ---------------------------------------------------------------------------
#define EQ_LOW_HZ           120.0f
#define EQ_MID_HZ           1000.0f
#define EQ_MID_Q            0.8f
#define EQ_HIGH_HZ          6000.0f
#define SAT_MAX_DRIVE       16.0f   // drive 1.0 -> x16 into the clipper
#define BUS_TAIL_BLOCKS     16      // ~35 ms of ring-out after the last voice ends
#define PCM_FULL_SCALE      32768.0f

typedef struct { float b0, b1, b2, a1, a2; } biquad_t;
typedef struct { float z1, z2; } biquad_state_t;

typedef struct {
    biquad_t eq[3];
    float drive;        // input gain into the clipper, 1 = off
    float sat_norm;     // 1 / clip(drive): keeps full-scale peaks at full scale
    bool bypass;
} fx_params_t;

typedef struct {
    fx_params_t p;
    biquad_state_t st[3];
    int tail;           // blocks left to process after the last voice
} bus_t;

static bus_t s_bus[AUDIO_NUM_BUSES];                // mixer task only
static fx_params_t s_fx_pending[AUDIO_NUM_BUSES];   // written by audio_set_bus_fx
static volatile uint32_t s_fx_dirty;                // bit per bus with new params
// Master EQ: written by audio_set_master_eq (under s_fx_lock), picked up by the mixer.
static biquad_t s_master_eq_pending[3];
static volatile bool s_master_eq_dirty;
// Master saturation: input gain into the clipper (1 = off) and its output normaliser.
static float s_master_drive_pending = 1.0f, s_master_sat_norm_pending = 1.0f;
static portMUX_TYPE s_fx_lock = portMUX_INITIALIZER_UNLOCKED;

static biquad_t biquad_identity(void)
{
    return (biquad_t){ 1.0f, 0.0f, 0.0f, 0.0f, 0.0f };
}

// type: 0 = low shelf, 1 = peaking, 2 = high shelf (shelf slope S = 1).
static biquad_t biquad_design(int type, float hz, float q, float db)
{
    if (fabsf(db) < 0.05f) {
        return biquad_identity();
    }
    float A = powf(10.0f, db / 40.0f);
    float w0 = 2.0f * (float)M_PI * hz / AUDIO_SAMPLE_RATE;
    float cw = cosf(w0), sw = sinf(w0);
    float b0, b1, b2, a0, a1, a2;
    if (type == 1) {
        float alpha = sw / (2.0f * q);
        b0 = 1.0f + alpha * A;
        b1 = -2.0f * cw;
        b2 = 1.0f - alpha * A;
        a0 = 1.0f + alpha / A;
        a1 = -2.0f * cw;
        a2 = 1.0f - alpha / A;
    } else {
        float k = 2.0f * sqrtf(A) * (sw / 2.0f * sqrtf(2.0f));     // 2*sqrt(A)*alpha
        float sign = type == 0 ? 1.0f : -1.0f;                     // low vs high shelf
        b0 = A * ((A + 1) - sign * (A - 1) * cw + k);
        b1 = sign * 2 * A * ((A - 1) - sign * (A + 1) * cw);
        b2 = A * ((A + 1) - sign * (A - 1) * cw - k);
        a0 = (A + 1) + sign * (A - 1) * cw + k;
        a1 = -sign * 2 * ((A - 1) + sign * (A + 1) * cw);
        a2 = (A + 1) + sign * (A - 1) * cw - k;
    }
    return (biquad_t){ b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0 };
}

// Fast tanh approximation (Pade), exact enough for a saturator, flat at +/-1 past |x| = 3.
static inline float soft_clip(float x)
{
    if (x > 3.0f) return 1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float biquad_run(const biquad_t *c, biquad_state_t *s, float x)
{
    float y = c->b0 * x + s->z1;          // transposed direct form II
    s->z1 = c->b1 * x - c->a1 * y + s->z2;
    s->z2 = c->b2 * x - c->a2 * y;
    return y;
}

static void bus_process(bus_t *b, const float *in, float *mix)
{
    const fx_params_t *p = &b->p;
    for (int k = 0; k < DMA_FRAME_NUM; k++) {
        float y = in[k];
        for (int f = 0; f < 3; f++) {
            y = biquad_run(&p->eq[f], &b->st[f], y);
        }
        if (p->drive > 1.0f) {
            y = soft_clip(y * (p->drive / PCM_FULL_SCALE)) * p->sat_norm * PCM_FULL_SCALE;
        }
        mix[k] += y;
    }
}

// ---------------------------------------------------------------------------
// Master FX on the summed mix.
//
// Reverb: mono Freeverb (Jezar's public-domain design): 8 parallel damped
// combs into 4 series allpasses. ~50 KB of delay lines, in internal RAM if it
// fits. The amount sets both wet level and room size.
//
// Bitcrush: sample-and-hold (rate reduction) + quantizer (bit reduction).
// ---------------------------------------------------------------------------
#define REVERB_COMBS        8
#define REVERB_ALLPASSES    4
#define REVERB_INPUT_GAIN   0.015f      // Freeverb's fixed input gain (keeps the combs in range)
#define REVERB_DAMP         0.2f        // high-frequency damping in the combs (Freeverb damp 0.5)
#define REVERB_ALLPASS_FB   0.5f
#define REVERB_MAX_WET      1.2f        // wet gain at amount 1 (dry stays at 1)
#define REVERB_ROOM_MIN     0.5f        // room size at a small amount ...
#define REVERB_ROOM_MAX     0.85f       // ... and at full: longer tail as you turn it up
#define CRUSH_MIN_BITS      4.0f
#define CRUSH_MAX_DOWNSAMPLE 24.0f

static const uint16_t COMB_LEN[REVERB_COMBS] = { 1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617 };
static const uint16_t ALLPASS_LEN[REVERB_ALLPASSES] = { 556, 441, 341, 225 };

typedef struct { float *buf; uint16_t len, idx; float store; } comb_t;
typedef struct { float *buf; uint16_t len, idx; } allpass_t;

static comb_t s_comb[REVERB_COMBS];
static allpass_t s_allpass[REVERB_ALLPASSES];
static float *s_reverb_mem;                 // all delay lines, one allocation
static size_t s_reverb_mem_len;             // floats
static volatile float s_crush_amt, s_reverb_amt;

static void reverb_alloc(void)
{
    size_t n = 0;
    for (int i = 0; i < REVERB_COMBS; i++) n += COMB_LEN[i];
    for (int i = 0; i < REVERB_ALLPASSES; i++) n += ALLPASS_LEN[i];
    s_reverb_mem = heap_caps_calloc(n, sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_reverb_mem) {
        s_reverb_mem = heap_caps_calloc(n, sizeof(float), MALLOC_CAP_SPIRAM);
        ESP_LOGW(TAG, "Reverb delay lines in PSRAM (internal RAM short)");
    }
    if (!s_reverb_mem) {
        ESP_LOGE(TAG, "No memory for reverb - reverb disabled");
        return;
    }
    s_reverb_mem_len = n;
    float *p = s_reverb_mem;
    for (int i = 0; i < REVERB_COMBS; i++) {
        s_comb[i] = (comb_t){ p, COMB_LEN[i], 0, 0.0f };
        p += COMB_LEN[i];
    }
    for (int i = 0; i < REVERB_ALLPASSES; i++) {
        s_allpass[i] = (allpass_t){ p, ALLPASS_LEN[i], 0 };
        p += ALLPASS_LEN[i];
    }
}

static void reverb_clear(void)
{
    if (s_reverb_mem) {
        memset(s_reverb_mem, 0, s_reverb_mem_len * sizeof(float));
        for (int i = 0; i < REVERB_COMBS; i++) {
            s_comb[i].store = 0.0f;
        }
    }
}

// One sample in, wet signal out (no dry).
static inline float reverb_run(float x, float feedback)
{
    float in = x * REVERB_INPUT_GAIN;
    float out = 0.0f;
    for (int i = 0; i < REVERB_COMBS; i++) {
        comb_t *c = &s_comb[i];
        float y = c->buf[c->idx];
        c->store = y * (1.0f - REVERB_DAMP) + c->store * REVERB_DAMP;
        c->buf[c->idx] = in + c->store * feedback;
        if (++c->idx >= c->len) c->idx = 0;
        out += y;
    }
    for (int i = 0; i < REVERB_ALLPASSES; i++) {
        allpass_t *a = &s_allpass[i];
        float b = a->buf[a->idx];
        a->buf[a->idx] = out + b * REVERB_ALLPASS_FB;
        if (++a->idx >= a->len) a->idx = 0;
        out = b - out;
    }
    return out;
}

static void start_voice(const trigger_t *t)
{
    const int16_t *data = t->slot < AUDIO_MAX_SAMPLES
                          ? __atomic_load_n(&s_samples[t->slot].data, __ATOMIC_ACQUIRE) : NULL;
    if (!data) {
        return;                             // free slot, or unloaded after it was queued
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
    v->data = data;
    v->len = s_samples[t->slot].len;
    v->pos = 0;
    v->gain = ((int32_t)t->gain + 1) / 256.0f;
    v->bus = t->bus;
    v->active = true;
}

static void mixer_task(void *arg)
{
    static float bus_in[AUDIO_NUM_BUSES][DMA_FRAME_NUM];
    static float mix[DMA_FRAME_NUM];
    static int16_t out[DMA_FRAME_NUM * 2];      // interleaved L/R
    int32_t master = s_master;                  // gain at the end of the last block
    float wet = 0.0f;                           // reverb wet gain at the end of the last block
    bool reverb_live = false;                   // delay lines hold a tail that must keep running
    biquad_t master_eq[3] = { biquad_identity(), biquad_identity(), biquad_identity() };
    biquad_state_t master_eq_st[3] = {};
    bool master_eq_on = false;
    float master_drive = 1.0f, master_sat_norm = 1.0f;
    float hold = 0.0f, hold_phase = 1.0f;       // bitcrush sample-and-hold

    for (int b = 0; b < AUDIO_NUM_BUSES; b++) {
        s_bus[b].p.bypass = true;
    }

    while (1) {
        trigger_t t;
        while (xQueueReceive(s_triggers, &t, 0) == pdTRUE) {
            start_voice(&t);
        }
        uint32_t kill = __atomic_load_n(&s_kill_req, __ATOMIC_ACQUIRE);
        if (kill != s_kill_ack) {
            for (int i = 0; i < AUDIO_NUM_VOICES; i++) {
                if (s_voices[i].active && s_voices[i].data == s_kill_data) {
                    s_voices[i].active = false;
                }
            }
            __atomic_store_n(&s_kill_ack, kill, __ATOMIC_RELEASE);
        }

        if (s_fx_dirty) {                       // new FX settings from audio_set_bus_fx()
            taskENTER_CRITICAL(&s_fx_lock);
            uint32_t dirty = s_fx_dirty;
            s_fx_dirty = 0;
            for (int b = 0; b < AUDIO_NUM_BUSES; b++) {
                if (dirty & (1u << b)) {
                    s_bus[b].p = s_fx_pending[b];
                }
            }
            taskEXIT_CRITICAL(&s_fx_lock);
        }
        if (s_master_eq_dirty) {
            taskENTER_CRITICAL(&s_fx_lock);
            memcpy(master_eq, s_master_eq_pending, sizeof(master_eq));
            master_drive = s_master_drive_pending;
            master_sat_norm = s_master_sat_norm_pending;
            s_master_eq_dirty = false;
            taskEXIT_CRITICAL(&s_fx_lock);
            bool on = false;
            for (int f = 0; f < 3; f++) {
                on |= master_eq[f].b0 != 1.0f || master_eq[f].b1 != 0.0f || master_eq[f].b2 != 0.0f;
            }
            if (!on) {
                memset(master_eq_st, 0, sizeof(master_eq_st));   // flat again: start clean next time
            }
            master_eq_on = on;
        }

        // Voices -> their bus (or straight to the mix when dry / bus bypassed).
        memset(mix, 0, sizeof(mix));
        uint32_t fed = 0;                       // buses that got audio this block
        for (int i = 0; i < AUDIO_NUM_VOICES; i++) {
            voice_t *v = &s_voices[i];
            if (!v->active) {
                continue;
            }
            float *dst = mix;
            if (v->bus >= 0 && !s_bus[v->bus].p.bypass) {
                dst = bus_in[v->bus];
                if (!(fed & (1u << v->bus))) {
                    memset(dst, 0, sizeof(bus_in[0]));
                    fed |= 1u << v->bus;
                }
            }
            uint32_t n = v->len - v->pos;
            if (n > DMA_FRAME_NUM) {
                n = DMA_FRAME_NUM;
            }
            const int16_t *src = v->data + v->pos;
            for (uint32_t k = 0; k < n; k++) {
                dst[k] += src[k] * v->gain;
            }
            v->pos += n;
            if (v->pos >= v->len) {
                v->active = false;
            }
        }

        // FX buses -> mix.
        for (int b = 0; b < AUDIO_NUM_BUSES; b++) {
            bus_t *bus = &s_bus[b];
            if (fed & (1u << b)) {
                bus->tail = BUS_TAIL_BLOCKS;
            } else if (bus->tail > 0 && !bus->p.bypass) {
                bus->tail--;
                memset(bus_in[b], 0, sizeof(bus_in[0]));     // ring out on silence
            } else {
                memset(bus->st, 0, sizeof(bus->st));        // idle: start clean next time
                bus->tail = 0;
                continue;
            }
            bus_process(bus, bus_in[b], mix);
        }

        // Master chain: reverb -> EQ -> saturation -> bitcrush -> volume. Wet level and volume are
        // ramped linearly across the block (no zipper noise when a slider moves).
        float rv = s_reverb_amt;
        float wet_target = s_reverb_mem ? rv * REVERB_MAX_WET : 0.0f;
        float feedback = (REVERB_ROOM_MIN + (REVERB_ROOM_MAX - REVERB_ROOM_MIN) * rv) * 0.28f + 0.7f;
        bool do_reverb = wet_target > 0.0f || wet > 0.0f;
        if (do_reverb) {
            reverb_live = true;
        } else if (reverb_live) {
            reverb_clear();                     // turned off: drop the tail so it can't resurface later
            reverb_live = false;
        }

        float cr = s_crush_amt;
        bool do_crush = cr > 0.0f;
        float crush_step = powf(2.0f, (16.0f - CRUSH_MIN_BITS) * cr);            // quantizer step, PCM units
        float hold_inc = 1.0f / (1.0f + (CRUSH_MAX_DOWNSAMPLE - 1.0f) * cr * cr); // gentle at first

        int32_t target = s_master;
        for (int k = 0; k < DMA_FRAME_NUM; k++) {
            float frac = (k + 1) / (float)DMA_FRAME_NUM;
            float x = mix[k];
            if (do_reverb) {
                x += reverb_run(x, feedback) * (wet + (wet_target - wet) * frac);
            }
            if (master_eq_on) {
                for (int f = 0; f < 3; f++) {
                    x = biquad_run(&master_eq[f], &master_eq_st[f], x);
                }
            }
            if (master_drive > 1.0f) {
                x = soft_clip(x * (master_drive / PCM_FULL_SCALE)) * master_sat_norm * PCM_FULL_SCALE;
            }
            if (do_crush) {
                hold_phase += hold_inc;
                if (hold_phase >= 1.0f) {
                    hold_phase -= 1.0f;
                    hold = roundf(x / crush_step) * crush_step;
                }
                x = hold;
            }
            float g = (master + (target - master) * frac) / 256.0f;
            float s = x * g;
            if (s > INT16_MAX) s = INT16_MAX;       // hard clip when many voices stack up
            if (s < INT16_MIN) s = INT16_MIN;
            out[2 * k] = out[2 * k + 1] = (int16_t)s;
        }
        master = target;
        wet = wet_target;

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

    reverb_alloc();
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

void audio_play(int slot, uint8_t gain, int bus)
{
    if (!s_triggers || slot < 0) {
        return;
    }
    trigger_t t = {
        .slot = (uint8_t)slot,
        .gain = gain,
        .bus = (int8_t)((bus >= 0 && bus < AUDIO_NUM_BUSES) ? bus : -1),
    };
    if (xQueueSend(s_triggers, &t, 0) != pdTRUE) {
        s_dropped = s_dropped + 1;
    }
}

void audio_trigger(int slot, uint8_t gain)
{
    audio_play(slot, gain, -1);
}

void audio_unload(int slot)
{
    if (slot < 0 || slot >= AUDIO_MAX_SAMPLES) {
        return;
    }
    int16_t *data = __atomic_exchange_n(&s_samples[slot].data, NULL, __ATOMIC_ACQ_REL);
    if (!data) {
        return;
    }
    // From here no new voice can start on it; ask the mixer to cut the ones
    // already playing and wait for it to say so before freeing.
    s_kill_data = data;
    uint32_t req = s_kill_req + 1;
    __atomic_store_n(&s_kill_req, req, __ATOMIC_RELEASE);
    for (int i = 0; i < 100 && __atomic_load_n(&s_kill_ack, __ATOMIC_ACQUIRE) != req; i++) {
        vTaskDelay(1);
    }
    if (__atomic_load_n(&s_kill_ack, __ATOMIC_ACQUIRE) != req) {
        ESP_LOGE(TAG, "Mixer didn't release slot %d; leaking it rather than freeing in use", slot);
        return;
    }
    free(data);
}

static float clamp_db(float db)
{
    return db > AUDIO_EQ_MAX_DB ? AUDIO_EQ_MAX_DB : db < -AUDIO_EQ_MAX_DB ? -AUDIO_EQ_MAX_DB : db;
}

void audio_set_bus_fx(int bus, float low_db, float mid_db, float high_db, float drive)
{
    if (bus < 0 || bus >= AUDIO_NUM_BUSES) {
        return;
    }
    fx_params_t p;
    p.eq[0] = biquad_design(0, EQ_LOW_HZ, 0, clamp_db(low_db));
    p.eq[1] = biquad_design(1, EQ_MID_HZ, EQ_MID_Q, clamp_db(mid_db));
    p.eq[2] = biquad_design(2, EQ_HIGH_HZ, 0, clamp_db(high_db));
    drive = drive < 0 ? 0 : drive > 1 ? 1 : drive;
    p.drive = powf(SAT_MAX_DRIVE, drive);           // 0 -> 1 (off), 1 -> SAT_MAX_DRIVE
    p.sat_norm = p.drive > 1.0f ? 1.0f / soft_clip(p.drive) : 1.0f;
    p.bypass = true;
    for (int f = 0; f < 3; f++) {
        if (p.eq[f].b0 != 1.0f || p.eq[f].b1 != 0.0f || p.eq[f].b2 != 0.0f) {
            p.bypass = false;
        }
    }
    if (p.drive > 1.001f) {
        p.bypass = false;
    } else {
        p.drive = 1.0f;
    }

    taskENTER_CRITICAL(&s_fx_lock);
    s_fx_pending[bus] = p;
    s_fx_dirty |= 1u << bus;
    taskEXIT_CRITICAL(&s_fx_lock);
}

void audio_set_master_eq(float low_db, float mid_db, float high_db)
{
    biquad_t eq[3] = {
        biquad_design(0, EQ_LOW_HZ, 0, clamp_db(low_db)),
        biquad_design(1, EQ_MID_HZ, EQ_MID_Q, clamp_db(mid_db)),
        biquad_design(2, EQ_HIGH_HZ, 0, clamp_db(high_db)),
    };
    taskENTER_CRITICAL(&s_fx_lock);
    memcpy(s_master_eq_pending, eq, sizeof(eq));
    s_master_eq_dirty = true;
    taskEXIT_CRITICAL(&s_fx_lock);
}

void audio_set_master_drive(float drive)
{
    drive = drive < 0 ? 0 : drive > 1 ? 1 : drive;
    float d = powf(SAT_MAX_DRIVE, drive);           // 0 -> 1 (off), 1 -> SAT_MAX_DRIVE
    if (d <= 1.001f) {
        d = 1.0f;
    }
    float norm = d > 1.0f ? 1.0f / soft_clip(d) : 1.0f;
    taskENTER_CRITICAL(&s_fx_lock);
    s_master_drive_pending = d;
    s_master_sat_norm_pending = norm;
    s_master_eq_dirty = true;                       // picked up with the EQ
    taskEXIT_CRITICAL(&s_fx_lock);
}

uint32_t audio_underruns(void)
{
    return s_underruns;
}

uint32_t audio_dropped_triggers(void)
{
    return s_dropped;
}

void audio_set_volume(uint8_t volume)
{
    s_master = volume + (volume >> 7);      // 0..255 -> 0..256 (255 = unity)
}

void audio_set_master_fx(float crush, float reverb)
{
    s_crush_amt = crush < 0 ? 0 : crush > 1 ? 1 : crush;
    s_reverb_amt = reverb < 0 ? 0 : reverb > 1 ? 1 : reverb;
}

#else  // no I2S pins on this board

void audio_unload(int slot)
{
    if (slot >= 0 && slot < AUDIO_MAX_SAMPLES) {
        free(__atomic_exchange_n(&s_samples[slot].data, NULL, __ATOMIC_ACQ_REL));
    }
}

esp_err_t audio_init(void)
{
    ESP_LOGW(TAG, "No I2S pins defined for this board");
    return ESP_ERR_NOT_SUPPORTED;
}

void audio_play(int slot, uint8_t gain, int bus)
{
    (void)slot;
    (void)gain;
    (void)bus;
}

void audio_trigger(int slot, uint8_t gain)
{
    (void)slot;
    (void)gain;
}

void audio_set_bus_fx(int bus, float low_db, float mid_db, float high_db, float drive)
{
    (void)bus;
    (void)low_db;
    (void)mid_db;
    (void)high_db;
    (void)drive;
}

uint32_t audio_underruns(void)
{
    return 0;
}

uint32_t audio_dropped_triggers(void)
{
    return 0;
}

void audio_set_volume(uint8_t volume)
{
    (void)volume;
}

void audio_set_master_eq(float low_db, float mid_db, float high_db)
{
    (void)low_db;
    (void)mid_db;
    (void)high_db;
}

void audio_set_master_drive(float drive)
{
    (void)drive;
}

void audio_set_master_fx(float crush, float reverb)
{
    (void)crush;
    (void)reverb;
}

#endif
