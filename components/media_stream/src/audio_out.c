/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "sdkconfig.h"

#include "audio_out.h"

/* bsp_selector is gated out on the C5/C6 co-processor targets; without the
 * BSP header the BSP_CAPS_* macros are undefined (= 0) and the stubs below
 * are compiled instead. */
#if !CONFIG_IDF_TARGET_ESP32C5 && !CONFIG_IDF_TARGET_ESP32C6
#include "bsp/esp-bsp.h"
#if CONFIG_IDF_TARGET_ESP32P4
#include "esp_codec_dev.h"
#endif
#endif

static const char *TAG = "audio_out";

#if CONFIG_IDF_TARGET_ESP32P4 && BSP_CAPS_AUDIO_SPEAKER

/* 20 ms of 16 kHz mono s16. Clips are written in pieces this size so the
 * real-time WebRTC writer never waits for more than one chunk. */
#define CLIP_CHUNK_SAMPLES      (AUDIO_OUT_SAMPLE_RATE / 1000 * 20)
#define CLIP_QUEUE_DEPTH        6
#define CLIP_TASK_STACK         (4 * 1024)
#define CLIP_TASK_PRIO          (8)     /* below the WebRTC playback task (9) */
#define DEFAULT_VOLUME          90

typedef struct {
    const int16_t *pcm;
    size_t samples;
    bool free_after;            /* heap buffer owned by the queue item */
    SemaphoreHandle_t done;     /* optional: given when the clip finished */
} clip_item_t;

static esp_codec_dev_handle_t s_spk = NULL;
static SemaphoreHandle_t s_write_lock = NULL;
static QueueHandle_t s_clip_queue = NULL;
static int s_volume = -1;
static volatile bool s_clip_active = false;

static void clip_task(void *arg)
{
    clip_item_t item;
    while (1) {
        if (xQueueReceive(s_clip_queue, &item, portMAX_DELAY) != pdTRUE) {
            s_clip_active = false;
            continue;
        }
        s_clip_active = true;
        size_t off = 0;
        while (off < item.samples) {
            size_t n = item.samples - off;
            if (n > CLIP_CHUNK_SAMPLES) {
                n = CLIP_CHUNK_SAMPLES;
            }
            if (audio_out_write_pcm(item.pcm + off, n * sizeof(int16_t)) != ESP_OK) {
                break;
            }
            off += n;
        }
        if (item.free_after) {
            heap_caps_free((void *)item.pcm);
        }
        if (item.done) {
            xSemaphoreGive(item.done);
        }
        /* Stays set across clips queued back to back. */
        s_clip_active = uxQueueMessagesWaiting(s_clip_queue) > 0;
    }
}

esp_err_t audio_out_init(void)
{
    if (s_spk) {
        return ESP_OK;
    }

    s_write_lock = xSemaphoreCreateMutex();
    s_clip_queue = xQueueCreate(CLIP_QUEUE_DEPTH, sizeof(clip_item_t));
    if (!s_write_lock || !s_clip_queue) {
        return ESP_ERR_NO_MEM;
    }

    /* bsp_audio_codec_speaker_init() brings up I2C and the I2S TX channel
     * itself (both idempotent inside the BSP). */
    esp_codec_dev_handle_t spk = bsp_audio_codec_speaker_init();
    if (!spk) {
        ESP_LOGE(TAG, "Speaker codec init failed (ES8311 subboard missing or I2C error)");
        return ESP_FAIL;
    }

    /* ES8311 is mono. channel_mask selects slot 0 explicitly: with the mask
     * left at 0 esp_codec_dev enables both I2S slots and every sample is
     * consumed twice as fast (audio plays at 2x). */
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = AUDIO_OUT_SAMPLE_RATE,
        .channel = AUDIO_OUT_CHANNELS,
        .bits_per_sample = AUDIO_OUT_BITS,
        .channel_mask = ESP_CODEC_DEV_MAKE_CHANNEL_MASK(0),
    };
    esp_err_t ret = esp_codec_dev_open(spk, &fs);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Speaker codec open failed: %s", esp_err_to_name(ret));
        return ret;
    }
    /* Volume must be set after open: the driver unmutes and enables the PA
     * during the open sequence. */
    esp_codec_dev_set_out_vol(spk, DEFAULT_VOLUME);
    s_volume = DEFAULT_VOLUME;
    s_spk = spk;

    /* Internal-RAM stack: the clip task reads const PCM from flash and we do
     * not want a PSRAM-stack task around during any cache-disabled window. */
    if (xTaskCreate(clip_task, "audio_clip", CLIP_TASK_STACK, NULL, CLIP_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create clip task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Speaker ready: ES8311, %d Hz mono s16, volume %d", AUDIO_OUT_SAMPLE_RATE, DEFAULT_VOLUME);
    return ESP_OK;
}

bool audio_out_available(void)
{
    return s_spk != NULL;
}

bool audio_out_clip_active(void)
{
    return s_clip_active;
}

esp_err_t audio_out_write_pcm(const void *pcm, size_t bytes)
{
    if (!s_spk) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!pcm || bytes == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_write_lock, portMAX_DELAY);
    /* esp_codec_dev_write takes a non-const pointer but does not modify the data. */
    esp_err_t ret = esp_codec_dev_write(s_spk, (void *)pcm, (int)bytes);
    xSemaphoreGive(s_write_lock);
    return ret;
}

static esp_err_t enqueue_clip(const int16_t *pcm, size_t samples, bool free_after, bool wait)
{
    if (!s_spk) {
        if (free_after) {
            heap_caps_free((void *)pcm);
        }
        return ESP_ERR_INVALID_STATE;
    }
    clip_item_t item = {
        .pcm = pcm,
        .samples = samples,
        .free_after = free_after,
        .done = wait ? xSemaphoreCreateBinary() : NULL,
    };
    if (wait && !item.done) {
        if (free_after) {
            heap_caps_free((void *)pcm);
        }
        return ESP_ERR_NO_MEM;
    }
    if (xQueueSend(s_clip_queue, &item, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGW(TAG, "Clip queue full, dropping clip");
        if (item.done) {
            vSemaphoreDelete(item.done);
        }
        if (free_after) {
            heap_caps_free((void *)pcm);
        }
        return ESP_ERR_TIMEOUT;
    }
    if (item.done) {
        xSemaphoreTake(item.done, portMAX_DELAY);
        vSemaphoreDelete(item.done);
    }
    return ESP_OK;
}

esp_err_t audio_out_play_clip(const int16_t *pcm, size_t samples, bool wait)
{
    if (!pcm || samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return enqueue_clip(pcm, samples, false, wait);
}

esp_err_t audio_out_play_tone(uint32_t freq_hz, uint32_t duration_ms, int16_t amplitude, bool wait)
{
    if (!s_spk) {
        return ESP_ERR_INVALID_STATE;
    }
    if (freq_hz == 0 || duration_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t samples = (size_t)AUDIO_OUT_SAMPLE_RATE * duration_ms / 1000;
    int16_t *buf = heap_caps_malloc(samples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }
    const size_t fade = AUDIO_OUT_SAMPLE_RATE * 5 / 1000;   /* 5 ms */
    const float w = 2.0f * (float)M_PI * (float)freq_hz / (float)AUDIO_OUT_SAMPLE_RATE;
    for (size_t i = 0; i < samples; i++) {
        float env = 1.0f;
        if (i < fade) {
            env = (float)i / (float)fade;
        } else if (samples - i <= fade) {
            env = (float)(samples - i) / (float)fade;
        }
        buf[i] = (int16_t)(sinf(w * (float)i) * (float)amplitude * env);
    }
    return enqueue_clip(buf, samples, true, wait);
}

esp_err_t audio_out_set_volume(int percent)
{
    if (!s_spk) {
        return ESP_ERR_INVALID_STATE;
    }
    if (percent < 0) {
        percent = 0;
    }
    if (percent > 100) {
        percent = 100;
    }
    esp_err_t ret = esp_codec_dev_set_out_vol(s_spk, percent);
    if (ret == ESP_OK) {
        s_volume = percent;
    }
    return ret;
}

int audio_out_get_volume(void)
{
    return s_volume;
}

#else /* no speaker on this board / target */

esp_err_t audio_out_init(void)
{
    ESP_LOGW(TAG, "No speaker on this board; audio output disabled");
    return ESP_ERR_NOT_SUPPORTED;
}

bool audio_out_available(void)
{
    return false;
}

bool audio_out_clip_active(void)
{
    return false;
}

esp_err_t audio_out_write_pcm(const void *pcm, size_t bytes)
{
    (void)pcm;
    (void)bytes;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t audio_out_play_clip(const int16_t *pcm, size_t samples, bool wait)
{
    (void)pcm;
    (void)samples;
    (void)wait;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t audio_out_play_tone(uint32_t freq_hz, uint32_t duration_ms, int16_t amplitude, bool wait)
{
    (void)freq_hz;
    (void)duration_ms;
    (void)amplitude;
    (void)wait;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t audio_out_set_volume(int percent)
{
    (void)percent;
    return ESP_ERR_NOT_SUPPORTED;
}

int audio_out_get_volume(void)
{
    return -1;
}

#endif
