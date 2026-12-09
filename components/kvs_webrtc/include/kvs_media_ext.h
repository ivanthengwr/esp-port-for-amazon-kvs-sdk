/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tap on the outbound media: every encoded video and audio frame the
 *        global senders hand to WebRTC is also passed here, before sending.
 *
 * Runs on the sender threads: copy and return, never block.
 *
 * @param is_video  true for H.264 (Annex-B access unit), false for Opus.
 * @param data      Frame bytes, valid only for the duration of the call.
 * @param len       Frame length.
 * @param keyframe  Video only: the frame is an I/IDR frame.
 * @param pts_us    Capture-side monotonic timestamp (esp_timer), microseconds.
 * @param ctx       Value given to kvs_media_set_frame_sink().
 */
typedef void (*kvs_media_frame_sink_t)(bool is_video, const uint8_t *data, uint32_t len,
                                       bool keyframe, uint64_t pts_us, void *ctx);

/** @brief Install (or clear with NULL) the outbound frame tap. */
void kvs_media_set_frame_sink(kvs_media_frame_sink_t sink, void *ctx);

/**
 * @brief Take one viewer off the live fan-out (or put it back).
 *
 * While active the session receives nothing from the global senders; the
 * caller feeds it with kvs_media_session_write_frame(). Returns
 * ESP_ERR_NOT_FOUND when no connected session has that peer id.
 */
esp_err_t kvs_media_session_set_playback(const char *peer_id, bool active);

/**
 * @brief Receiver-side buffer asked for while a session plays a recording.
 *
 * Sent as the playout-delay RTP header extension: the viewer holds video
 * this long before rendering, which absorbs jitter on a remote path. This is
 * the value for a relayed path; direct internet paths get half of it and the
 * LAN a fixed 300 ms. Default 2000 ms. Every ms of buffer is a ms of delay
 * before a seek, pause or resume is visible, so keep it as small as the
 * path allows.
 */
void kvs_media_set_playback_buffer_ms(uint32_t ms);

/**
 * @brief Buffer (ms) a session is asked to keep while it plays a recording,
 * given the path its connection took; 0 when the peer is unknown. Lets the
 * app hold its playback clock until the viewer's first frame is on screen.
 */
uint32_t kvs_media_session_playback_buffer_ms(const char *peer_id);

/**
 * @brief Send one frame to a single session's video or audio track.
 *
 * @param pts_100ns Presentation time on the media clock (see
 *                  kvs_media_now_100ns()); must increase monotonically per track.
 */
esp_err_t kvs_media_session_write_frame(const char *peer_id, bool is_video, const uint8_t *data,
                                        uint32_t len, bool keyframe, uint64_t pts_100ns);

/** @brief Current time on the clock the live senders stamp frames with (100 ns units). */
uint64_t kvs_media_now_100ns(void);

/**
 * @brief Copy the peer id of any connected, media-started session.
 * @return ESP_OK, or ESP_ERR_NOT_FOUND when nobody is connected.
 */
esp_err_t kvs_media_get_any_session_peer(char *out, size_t out_size);

#ifdef __cplusplus
}
#endif
