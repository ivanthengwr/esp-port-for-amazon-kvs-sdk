/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __KVS_WEBRTC_INTERNAL_H__
#define __KVS_WEBRTC_INTERNAL_H__

/**
 * @file kvs_webrtc_internal.h
 * @brief Internal definitions for KVS WebRTC implementation
 *
 * This file contains internal structures and definitions shared between
 * kvs_webrtc.c and kvs_media.c components. It should not be included
 * by external components.
 */

#include "kvs_peer_connection.h"
#include "media_stream.h"
#include "WebRtcLogging.h"
#include <com/amazonaws/kinesis/video/webrtcclient/Include.h>

#ifdef __cplusplus
extern "C" {
#endif

// Check if data channel support is enabled
#if defined(CONFIG_ENABLE_DATA_CHANNEL)
#define KVS_ENABLE_DATA_CHANNEL 1
#else
#define KVS_ENABLE_DATA_CHANNEL 0
#endif

// Constants
#define MAX_DATA_CHANNEL_MESSAGE_SIZE 1024

/**
 * @brief KVS peer connection client data
 * Contains the KVS-specific configuration and state
 */
/* How the selected candidate pair reaches the viewer. */
#define KVS_ICE_PATH_UNKNOWN 0
#define KVS_ICE_PATH_HOST    1   /* same LAN */
#define KVS_ICE_PATH_DIRECT  2   /* srflx/prflx: over the internet, no relay */
#define KVS_ICE_PATH_RELAY   3   /* TURN */

/* Ceiling on the viewer's jitter buffer for LIVE video (playout-delay RTP header
 * extension, max field). libwebrtc sizes that buffer from how much later large
 * frames land than small ones, ratchets it up on any burst and lets it decay
 * only slowly: a LAN session sat at 270 ms of buffer with 10 ms
 * of jitter for its whole life. A hard ceiling bounds the glass-to-glass
 * delay; a frame later than this is dropped instead of waited for. */
#define KVS_LIVE_MAX_DELAY_LAN_MS 150
#define KVS_LIVE_MAX_DELAY_WAN_MS 300
/* Off the LAN the ceiling follows the round-trip. A NACK repair lands about one
 * RTT after the loss, so a ceiling at or under the RTT drops every repaired frame
 * and the picture stalls until the next keyframe. 300 ms was set where relayed
 * RTTs were 24-126 ms; a viewer reaching the camera through a relay in another
 * country ran 140-236 ms. The ceiling becomes the sustained RTT (lower of two consecutive
 * receiver-report windows, so one spike does not count) plus this margin, rounded
 * up to 50 ms, between the path default and the cap.
 * It comes back down too: after KVS_LIVE_LOWER_REPORTS windows in a row that each
 * want less, it drops to the highest of them. The same day a two-way session on
 * our rig pushed the RTT to 235-601 ms for ~6 s (camera CPU-bound, phone feed on)
 * and a rise-only ceiling sat at 700 ms for the rest of the session at 28-50 ms. */
#define KVS_LIVE_RTT_MARGIN_MS       200
#define KVS_LIVE_MAX_DELAY_WAN_CAP_MS 800
#define KVS_LIVE_LOWER_REPORTS       5     /* 2 s windows: ~10 s */

typedef struct {
    kvs_peer_connection_config_t config;
    bool initialized;
    bool trickleIce;  // Trickle ICE configuration

    // KVS SDK objects
    RtcConfiguration rtc_configuration;
    TIMER_QUEUE_HANDLE timer_queue;

    // Certificate pre-generation
    PStackQueue pregeneratedCertificates;   // Max MAX_RTCCONFIGURATION_CERTIFICATES certificates
    UINT32 pregenerateCertTimerId;
    MUTEX certificateLock;

    // ICE candidate pair statistics
    UINT32 iceCandidatePairStatsTimerId;
    RtcStats rtcIceCandidatePairMetrics;
    MUTEX statsLock;

    // Internal session tracking for metrics collection (independent of app_webrtc.c)
    PHashTable activeSessions;

    // Statistics tracking
    bool enable_metrics;

    // Global media management (KVS official pattern)
    bool global_media_started;           // Global media threads running
    UINT32 session_count;                // Active session count
    MUTEX session_count_mutex;           // Protects session count
    MUTEX ice_state_cleanup_mutex;       // Ensures ICE agent state cleanup atomicity

    // Event handler callback
    void (*event_handler)(app_webrtc_event_t event_id, UINT32 status_code, PCHAR peer_id, PCHAR message);

    // Client-level data channel configuration (defaults for all sessions)
    webrtc_data_channel_config_t client_dc_config;
    bool has_client_dc_config;

    /* true only after set_ice_servers(client, NULL, 0) deliberately cleared the
     * ICE configuration. */
    bool ice_servers_cleared;
} kvs_pc_client_t;

/**
 * @brief KVS peer connection session data
 * Contains per-session KVS peer connection state
 */
typedef struct kvs_pc_session_s {
    kvs_pc_client_t *client;
    char peer_id[64];
    bool is_initiator;
    bool terminated;
    bool needs_offer;      // Flag to indicate an offer needs to be created after callbacks are set

    // Callbacks from app_webrtc
    uint64_t custom_data;
    WEBRTC_STATUS (*on_message_received)(uint64_t, webrtc_message_t*);
    WEBRTC_STATUS (*on_peer_state_changed)(uint64_t, webrtc_peer_state_t);

    // KVS SDK peer connection objects
    PRtcPeerConnection peer_connection;
    PRtcRtpTransceiver video_transceiver;
    PRtcRtpTransceiver audio_transceiver;

    // Media capture handles for dynamic reconfiguration
    video_capture_handle_t video_handle;
    audio_capture_handle_t audio_handle;

    // Media player handles for reception
    video_player_handle_t video_player_handle;
    audio_player_handle_t audio_player_handle;
    bool media_players_initialized;

    // Sample file fallback buffers and state
    PBYTE video_frame_buffer;
    UINT32 video_buffer_size;
    PBYTE audio_frame_buffer;
    UINT32 audio_buffer_size;
    volatile SIZE_T frame_index;  // For video frame sequencing

#if KVS_ENABLE_DATA_CHANNEL
    // Data channel objects and callbacks
    PRtcDataChannel data_channel;
    RtcOnOpen on_data_channel_open;
    RtcOnMessage on_data_channel_message;
    bool data_channel_ready;
    char data_channel_message[MAX_DATA_CHANNEL_MESSAGE_SIZE];
#endif

    // Session-specific data channel configuration (overrides client defaults)
    webrtc_data_channel_config_t session_dc_config;
    bool has_session_dc_config;

    // Final effective config (computed from client + session)
    webrtc_data_channel_config_t effective_dc_config;

    // Session description for answers
    RtcSessionDescriptionInit answer_session_description;

    // ICE state
    bool remote_can_trickle_ice;
    bool candidate_gathering_done;

    // Media streaming state
    volatile ATOMIC_BOOL media_started;
    /* Set while this viewer plays a recording: the live fan-out skips it and
     * a player task writes recorded frames to its transceivers instead. */
    volatile bool playback_active;
    /* Selected ICE path, known once CONNECTED: sizes the playback buffer. */
    volatile uint8_t ice_path;       /* KVS_ICE_PATH_* */
    /* Live playout-delay ceiling for this viewer: set at CONNECTED from the path,
     * raised with the round-trip off the LAN (under the client's statsLock). */
    volatile uint16_t live_max_delay_ms;
    volatile INT32 last_kvs_state;  // Last RTC_PEER_CONNECTION_STATE seen (diagnostic)
    bool media_threads_started;
    uint64_t audio_timestamp;
    uint64_t video_timestamp;

    // Thread management
    TID receive_audio_video_tid;
    bool receive_thread_started;
    TID media_sender_tid;              // Main media sender thread
    bool media_sender_thread_started;  // Track if media sender thread is running

    // TWCC metadata for bandwidth estimation
    struct {
        MUTEX update_lock;
        DOUBLE average_packet_loss;
        UINT64 current_video_bitrate;
        UINT64 current_audio_bitrate;
        UINT64 last_adjustment_time_ms;
        UINT64 last_viewer_report;        // reportsReceived of the RR last acted on
        UINT32 min_rtt_ms;                // lowest RR round-trip seen this session (delay-based backoff baseline)
        UINT32 rtt_strikes;               // consecutive fresh reports with a bloated round-trip
        UINT32 prev_rtt_ms;               // RR round-trip of the previous fresh report (live delay ceiling)
        UINT32 live_low_streak;           // consecutive fresh reports wanting a lower live ceiling
        UINT16 live_low_want;             // highest ceiling those reports wanted
    } twcc_metadata;

    // Metrics
    uint64_t start_time;
    uint64_t answer_time;       // initiator: when the remote answer was applied
    bool answer_applied;        // set with release after answer_time; read with acquire
                                // Set once, by the first answer: it starts the connect clock
                                // of the initial negotiation. A later renegotiation happens on
                                // a session that already connected, so the clock no longer applies.
    PeerConnectionMetrics pc_metrics;
    KvsIceAgentMetrics ice_metrics;

    // Liveness watchdog: track advancement of the selected pair's byte counters so
    // a dead-but-CONNECTED peer (SDK never fires DISCONNECTED) can be evicted.
    uint64_t wd_last_sent;            // last observed selected-pair bytesSent
    uint64_t wd_last_recvd;           // last observed selected-pair bytesReceived
    uint64_t wd_last_send_time;       // GETTIME when bytesSent last advanced
    uint64_t wd_last_recv_time;       // GETTIME when bytesReceived last advanced
    bool wd_ever_connected;           // latched once CONNECTED is seen (never cleared)
    bool wd_ever_sent;                // latched once bytesSent advances
    bool wd_ever_recvd;               // latched once bytesReceived advances
    // One-shot guard for the disconnect teardown, so a watchdog eviction and an
    // SDK-delivered DISCONNECTED for the same session can't both run it.
    volatile ATOMIC_BOOL wd_disconnect_done;

    // RTC Stats and Metrics History for comprehensive metrics tracking
    RtcStats rtc_stats;
    RtcMetricsHistory rtc_metrics_history;

    // Frame transmission statistics for monitoring performance
    uint64_t video_frames_sent;
    uint64_t video_frames_dropped;
    uint64_t video_frames_failed;
    uint64_t audio_frames_sent;
    uint64_t audio_frames_dropped;
    uint64_t audio_frames_failed;
    uint64_t first_video_frame_sent;  // Timestamp of first successful video frame
    uint64_t first_audio_frame_sent;  // Timestamp of first successful audio frame

    // Correlation ID counter for messages
    SIZE_T correlation_id_postfix;

    // Held around handing a received frame to the player and around the player
    // teardown, so a teardown can't free the player under a frame in flight.
    MUTEX media_lock;

    // A key-frame request from the player. The frame handler sends the PLI after it
    // releases media_lock: the send waits for the ICE agent lock, which a teardown
    // holds while it waits for media_lock.
    volatile ATOMIC_BOOL pli_pending;
} kvs_pc_session_t;

#ifdef __cplusplus
}
#endif

#endif /* __KVS_WEBRTC_INTERNAL_H__ */
