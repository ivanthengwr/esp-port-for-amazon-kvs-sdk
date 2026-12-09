/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file audio_out.h
 * @brief Shared speaker output.
 *
 * One owner for the board's speaker codec so that several producers can
 * share it without stepping on each other:
 *   - the WebRTC receive path (OpusAudioPlayer) writing decoded 20 ms frames,
 *   - UI sounds (shutter click, chimes) played from PCM clips or generated tones,
 *   - streamed speech (text-to-speech replies).
 *
 * Fixed output format: 16 kHz, mono, signed 16-bit PCM. Writers are
 * serialised with a mutex per write; clips are chunked into 20 ms pieces so a
 * long clip cannot starve the real-time WebRTC writer for more than one chunk.
 *
 * On boards without a speaker every call returns ESP_ERR_NOT_SUPPORTED and
 * audio_out_available() is false; callers can treat that as "silently skip".
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AUDIO_OUT_SAMPLE_RATE   16000
#define AUDIO_OUT_CHANNELS      1
#define AUDIO_OUT_BITS          16

/**
 * @brief Open the speaker codec and start the clip player task. Idempotent.
 *
 * @return ESP_OK, ESP_ERR_NOT_SUPPORTED when the BSP has no speaker,
 *         or the codec error.
 */
esp_err_t audio_out_init(void);

/** @brief True once audio_out_init() succeeded. */
bool audio_out_available(void);

/**
 * @brief Whether a clip or tone (a UI sound, a voice reply) is on the speaker now.
 *
 * The speaker has one voice. A real-time writer that sees this set should hold
 * its own audio back: two writers taking turns at the codec in 20 ms pieces
 * play both at half speed, and the real-time one is left with a backlog.
 */
bool audio_out_clip_active(void);

/**
 * @brief Write raw PCM (16 kHz mono s16) to the speaker. Blocks until the
 *        I2S DMA accepted the data. Safe to call from any task.
 */
esp_err_t audio_out_write_pcm(const void *pcm, size_t bytes);

/**
 * @brief Queue a PCM clip (16 kHz mono s16) for playback.
 *
 * @param pcm      Sample data; must stay valid until playback ends (flash const is fine).
 * @param samples  Number of samples.
 * @param wait     true = return after the clip finished, false = return immediately.
 */
esp_err_t audio_out_play_clip(const int16_t *pcm, size_t samples, bool wait);

/**
 * @brief Queue a sine tone.
 *
 * @param freq_hz     Frequency.
 * @param duration_ms Length; a 5 ms fade in/out is applied to avoid clicks.
 * @param amplitude   0..32767 peak.
 * @param wait        As for audio_out_play_clip().
 */
esp_err_t audio_out_play_tone(uint32_t freq_hz, uint32_t duration_ms, int16_t amplitude, bool wait);

/** @brief Set output volume, 0..100. */
esp_err_t audio_out_set_volume(int percent);

/** @brief Get output volume, 0..100 (-1 when unavailable). */
int audio_out_get_volume(void);

#ifdef __cplusplus
}
#endif
