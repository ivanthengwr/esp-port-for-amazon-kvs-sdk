/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Local change to the ESP32-P4 hardware encoder's rate control (see
 * ../../README-LOCAL.md): I-frame budgeting.
 *
 * What the hardware does: the single-stream encoder never enables the encoder's
 * macroblock-level rate control (`cfg_ch[0].rc_ena` stays 0, the HAL writes "RC
 * disabled"), so every frame is coded at exactly the one QP the software hands it
 * before the frame; the `rate` / `pred_mad` registers have no effect. Rate control is
 * therefore this file's per-frame QP choice.
 *
 * Upstream codes every I-frame at the P-frames' running QP (`qp_average_frame +
 * eqp`) with no size target of its own. In a static scene the P-frame QP sits near
 * qp_min, so the I-frame is coded near qp_min too: 45-50 KB at 720p, which at ~1 Mbps
 * is 350+ ms of uplink time per GOP and what WebRTC viewers size their jitter buffer
 * to. The I-frame then also pollutes the 4-frame history, so the P-frames right after
 * it get a near-zero target.
 *
 * This version gives the I-frame its own budget, I_FRAME_BUDGET_FRAMES times the
 * per-frame budget (a bound in link time, independent of GOP and scene), and its own
 * QP (`i_qp`), steered from the size of the previous I-frame. The I-frame QP is
 * deliberately not derived from the P-frame QP: that one swings with motion, while an
 * I-frame's size at a given QP depends only on scene detail. P-frames keep upstream's
 * controller, fed the remainder of the GOP budget, and I-frames are kept out of its
 * history (bits, MAD, average QP).
 *
 * Measured on the P4X-EYE at 720p25 / 1 Mbps, daylight, static scene: keyframes
 * 46-50 KB -> 16-18 KB, viewer jitter buffer 540 ms -> 90-220 ms.
 */

#include "esp_h264_alloc.h"
#include "h264_rc.h"
#include "esp_log.h"

static const char *TAG = "h264_rc";

typedef struct esp_h264_rc {
    uint8_t  qp_max;
    uint8_t  qp_min;
    int8_t   qpm;
    int8_t   eqp;
    uint8_t  qp_average_frame;
    uint32_t target_frame_bits;
    uint32_t bits_per_frame;      /* bitrate / fps: the average budget */
    uint32_t p_bits_per_frame;    /* P-frame budget once the I-frame has taken its share */
    uint32_t i_target_bits;       /* I-frame budget */
    uint8_t  gop;                 /* 0 = unknown */
    uint8_t  i_qp;                /* I-frame QP, steered from the I-frame size */
    bool     cur_iframe;          /* frame between rc_start and rc_end is an I-frame */
    uint32_t frame_bits_last[4];
    uint32_t frame_bits_last4_average;
    float    mad[4];
    float    mad_last4_average;
    float    mad_frame_pred;
    uint16_t mb_cnt;
    int64_t  ebits;
    int64_t  ebits_sat_clip;
    float    err_sum;
    uint8_t  frame_num;
    uint8_t  boost_qp;            /* one-frame QP step after a P-frame overshot its budget */
    /* 5 s summary window for the console */
    uint32_t win_frames;
    uint32_t win_boosts;
    uint32_t win_i_bits_max;
    uint32_t win_p_bits_max;
    uint64_t win_bits;
    uint8_t  win_p_qp_min;
    uint8_t  win_p_qp_max;
} esp_h264_rc_t;

static const int init_mad[] = { 1, 3, 4, 5, 6, 7, 8, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9 };
#define INIT_MAD_MAX_IDX ((int)(sizeof(init_mad) / sizeof(init_mad[0]) - 1))

#define CLIP3(min, max, v) ((v) > (max) ? (max) : ((v) < (min) ? (min) : (v)))

/* I-frame budget in units of the average per-frame budget. 4 frames = 160 ms of link
 * time at 25 fps whatever the bitrate; at 1 Mbps / 25 fps that is ~21 KB. */
#define I_FRAME_BUDGET_FRAMES   4
/* Absolute cap on the I-frame budget. The 4-frame rule scales with the bitrate, and at
 * the 2 Mbps ceiling (2026-11-05) it allowed 40-45 KB keyframes: 100 ms on the air for
 * one frame, which the viewer's jitter buffer answered by holding every later frame
 * half a second. 24 KB is ~60 ms of link time at the rates seen on the 2.4 GHz uplink
 * and costs the keyframe a few QP steps of sharpness, which the P-frames repair. */
#define I_FRAME_MAX_BITS        (24 * 1024 * 8)
/* One summary line per this many frames (5 s at 25 fps). */
#define RC_SUMMARY_FRAMES       125

static void rc_split_budget(esp_h264_rc_t *prc)
{
    prc->i_target_bits = prc->bits_per_frame * I_FRAME_BUDGET_FRAMES;
    if (prc->i_target_bits > I_FRAME_MAX_BITS) {
        prc->i_target_bits = I_FRAME_MAX_BITS;
    }
    if (prc->gop > I_FRAME_BUDGET_FRAMES) {
        /* The GOP budget minus the I-frame, spread over the P-frames. */
        uint64_t gop_bits = (uint64_t)prc->bits_per_frame * prc->gop;
        prc->p_bits_per_frame = (uint32_t)((gop_bits - prc->i_target_bits) / (prc->gop - 1));
    } else {
        prc->p_bits_per_frame = prc->bits_per_frame;
    }
    if (prc->p_bits_per_frame < prc->bits_per_frame / 4) {
        prc->p_bits_per_frame = prc->bits_per_frame / 4;
    }
    if (prc->p_bits_per_frame == 0) {
        prc->p_bits_per_frame = 1;
    }
}

void esp_h264_enc_hw_rc_del(esp_h264_rc_hd_t rc_hd)
{
    if (rc_hd) {
        esp_h264_free(rc_hd);
    }
}

esp_h264_rc_hd_t esp_h264_enc_hw_rc_new(uint8_t qp_max, uint8_t qp_min, uint32_t bitrate, uint8_t fps, uint8_t mb_width, uint8_t mb_height)
{
    uint32_t actual_size;
    uint16_t mb_cnt;
    int mad_idx;
    float mad;

    if (fps == 0 || mb_width == 0 || mb_height == 0 || qp_max < qp_min) {
        return NULL;
    }
    mb_cnt = (uint16_t)mb_width * mb_height;
    if (mb_cnt == 0) {
        return NULL;
    }

    esp_h264_rc_t *prc = esp_h264_calloc_prefer(1, sizeof(esp_h264_rc_t), &actual_size, ESP_H264_MEM_INTERNAL, ESP_H264_MEM_SPIRAM);
    if (prc == NULL) {
        return NULL;
    }
    prc->frame_num = 0;
    prc->qp_max = qp_max;
    prc->qp_min = qp_min;
    prc->qpm = (qp_max + qp_min) >> 1;
    prc->qp_average_frame = (uint8_t)prc->qpm;
    prc->bits_per_frame = bitrate / fps;
    if (prc->bits_per_frame == 0) {
        prc->bits_per_frame = 1;
    }
    /* Limit cumulative error correction to one second of the bitrate budget. */
    prc->ebits_sat_clip = bitrate;
    prc->mb_cnt = mb_cnt;
    prc->gop = 0;
    prc->i_qp = (uint8_t)prc->qpm;
    rc_split_budget(prc);
    mad_idx = CLIP3(0, INIT_MAD_MAX_IDX, 53 / (prc->qpm + 1));
    mad = 8.0f / init_mad[mad_idx];
    for (uint8_t i = 0; i < 4; i++) {
        prc->frame_bits_last[i] = prc->p_bits_per_frame;
        prc->mad[i] = mad;
    }
    prc->frame_bits_last4_average = prc->p_bits_per_frame;
    prc->mad_last4_average = mad;
    return prc;
}

void esp_h264_enc_hw_rc_set_qp(esp_h264_rc_hd_t rc_hd, uint8_t qp_max, uint8_t qp_min)
{
    esp_h264_rc_t *prc = (esp_h264_rc_t *)rc_hd;
    if (prc == NULL || qp_max < qp_min) {
        return;
    }
    prc->qp_max = qp_max;
    prc->qp_min = qp_min;
}

void esp_h264_enc_hw_rc_set_bt_fps(esp_h264_rc_hd_t rc_hd, uint32_t bitrate, uint8_t fps)
{
    esp_h264_rc_t *prc = (esp_h264_rc_t *)rc_hd;
    if (prc == NULL || fps == 0) {
        return;
    }
    prc->bits_per_frame = bitrate / fps;
    if (prc->bits_per_frame == 0) {
        prc->bits_per_frame = 1;
    }
    prc->ebits_sat_clip = bitrate;
    rc_split_budget(prc);
}

void esp_h264_enc_hw_rc_set_gop(esp_h264_rc_hd_t rc_hd, uint8_t gop)
{
    esp_h264_rc_t *prc = (esp_h264_rc_t *)rc_hd;
    if (prc == NULL) {
        return;
    }
    prc->gop = gop;
    rc_split_budget(prc);
}

void esp_h264_rc_start(esp_h264_rc_hd_t rc_hd, bool is_iframe, uint32_t *rate, uint32_t *pred_mad, uint8_t *qp)
{
    esp_h264_rc_t *prc = (esp_h264_rc_t *)rc_hd;
    float mad_pred;
    int target_frame_bits;
    int target_mb_bits = 0;

    if (prc == NULL || rate == NULL || pred_mad == NULL || qp == NULL) {
        return;
    }

    prc->cur_iframe = is_iframe;
    mad_pred = prc->mad_last4_average;
    target_frame_bits = (int)((prc->p_bits_per_frame * 10 - 4 * prc->frame_bits_last4_average) / 6);
    if (target_frame_bits < 1) {
        target_frame_bits = 1;
    }
    prc->target_frame_bits = (uint32_t)target_frame_bits;
    if (prc->frame_bits_last4_average == 0) {
        prc->mad_frame_pred = mad_pred;
    } else {
        prc->mad_frame_pred = (mad_pred * prc->target_frame_bits) / prc->frame_bits_last4_average;
    }
    if (prc->mad_frame_pred < 1) {
        prc->mad_frame_pred = 1;
    }
    prc->qpm = (int8_t)((int)prc->qp_average_frame + (int)prc->eqp + (int)prc->boost_qp);
    if (is_iframe) {
        /* The hardware codes an I-frame at one QP; i_qp is what holds it to
         * i_target_bits (steered in rc_end from the previous I-frame's size). */
        *qp = CLIP3(prc->qp_min, prc->qp_max, prc->i_qp);
    } else {
        *qp = CLIP3(prc->qp_min, prc->qp_max, prc->qpm);
    }
    /* No macroblock-level target for I-frames (rate 0, as in 1.0.4). */
    *rate = 0;
    *pred_mad = 0;
    if (!is_iframe) {
        *pred_mad = (uint32_t)prc->mad_frame_pred;
        target_mb_bits = (int)(prc->target_frame_bits / prc->mb_cnt);
        *rate = (uint32_t)(256.0f * target_mb_bits / prc->mad_frame_pred / 15);
        if (*rate < 1) {
            *rate = 1;
        }
    }
}

void esp_h264_rc_end(esp_h264_rc_hd_t rc_hd, uint32_t total_enc_bits, uint32_t frame_qp_sum, uint32_t frame_mad_sum)
{
    esp_h264_rc_t *prc = (esp_h264_rc_t *)rc_hd;
    float bits_err;
    float mad_cur;
    float err_bit_per_frame;
    int64_t frame_err;

    if (prc == NULL || prc->mb_cnt == 0 || prc->bits_per_frame == 0) {
        return;
    }

    /* Periodic one-line summary: what the encoder is actually producing. */
    prc->win_bits += total_enc_bits;
    if (prc->cur_iframe) {
        if (total_enc_bits > prc->win_i_bits_max) {
            prc->win_i_bits_max = total_enc_bits;
        }
    } else {
        uint8_t pq = (uint8_t)(frame_qp_sum / prc->mb_cnt);
        if (total_enc_bits > prc->win_p_bits_max) {
            prc->win_p_bits_max = total_enc_bits;
        }
        if (prc->win_frames == 0 || pq < prc->win_p_qp_min) {
            prc->win_p_qp_min = pq;
        }
        if (prc->win_frames == 0 || pq > prc->win_p_qp_max) {
            prc->win_p_qp_max = pq;
        }
    }
    if (++prc->win_frames >= RC_SUMMARY_FRAMES) {
        ESP_LOGI(TAG, "rc: I qp %u max %u KB | P qp %u..%u max %u KB | avg %u KB/frame (budget %u) ebits %d KB boosts %u",
                 prc->i_qp, (unsigned)(prc->win_i_bits_max >> 13), prc->win_p_qp_min, prc->win_p_qp_max,
                 (unsigned)(prc->win_p_bits_max >> 13), (unsigned)((prc->win_bits / prc->win_frames) >> 13),
                 (unsigned)(prc->bits_per_frame >> 13), (int)(prc->ebits >> 13), (unsigned)prc->win_boosts);
        prc->win_frames = 0;
        prc->win_boosts = 0;
        prc->win_i_bits_max = 0;
        prc->win_p_bits_max = 0;
        prc->win_bits = 0;
    }

    if (prc->cur_iframe) {
        /* Steer the I-frame QP from how far this I-frame missed its budget (fast
         * up, slow down: an oversized keyframe costs the viewer latency, a small one
         * only a little sharpness), and keep the I-frame out of the P-frame
         * statistics. Its overshoot still counts against the cumulative budget. */
        uint64_t t = prc->i_target_bits;
        int q = prc->i_qp;
        if (total_enc_bits > t * 2) {
            q += 4;
        } else if (total_enc_bits > t * 13 / 10) {
            q += 2;
        } else if (total_enc_bits > t * 11 / 10) {
            q += 1;
        } else if (total_enc_bits < t * 7 / 10) {
            q -= 1;
        }
        ESP_LOGD(TAG, "I-frame %u KB at qp %u (target %u KB) -> qp %d", (unsigned)(total_enc_bits >> 13),
                 prc->i_qp, (unsigned)(t >> 13), CLIP3(prc->qp_min, prc->qp_max, q));
        prc->i_qp = (uint8_t)CLIP3(prc->qp_min, prc->qp_max, q);
        frame_err = (int64_t)total_enc_bits - (int64_t)prc->i_target_bits;
        prc->ebits = CLIP3(-prc->ebits_sat_clip, prc->ebits_sat_clip, prc->ebits + frame_err);
        prc->cur_iframe = false;
        return;
    }

    mad_cur = 1.0f * frame_mad_sum / prc->mb_cnt;
    prc->qp_average_frame = frame_qp_sum / prc->mb_cnt;
    frame_err = (int64_t)total_enc_bits - (int64_t)prc->p_bits_per_frame;
    prc->ebits = CLIP3(-prc->ebits_sat_clip, prc->ebits_sat_clip, prc->ebits + frame_err);

    /* A P-frame that blew through its budget (a scene cut, the camera being moved)
     * used to take ~10 frames to tame: eqp moves at most 5 per frame and the hardware
     * only adjusts per-macroblock around the frame QP, so a 42 KB P-frame at 1.6 Mbps
     * was followed by nine more of 20-40 KB, each 60-150 ms to send - which the rate
     * ladder read as congestion (2026-11-05, hotspot path: 5 rungs in 0.6 s, 75 s to
     * climb back). +6 QP halves the bits, so the next frame is seeded with the step
     * that undoes the overshoot. One coarse frame beats ten late ones. */
    if (total_enc_bits >= prc->p_bits_per_frame * 4) {
        prc->boost_qp = 12;
    } else if (total_enc_bits >= prc->p_bits_per_frame * 2) {
        prc->boost_qp = 6;
    } else {
        prc->boost_qp = 0;
    }
    if (prc->boost_qp) {
        prc->win_boosts++;
    }

    prc->mad[(prc->frame_num & 0x3)] = mad_cur;
    prc->frame_bits_last[(prc->frame_num & 0x3)] = total_enc_bits;
    prc->frame_bits_last4_average = 0;
    prc->mad_last4_average = 0.0f;
    for (uint8_t i = 0; i < 4; i++) {
        prc->frame_bits_last4_average += prc->frame_bits_last[i];
        prc->mad_last4_average += prc->mad[i];
    }
    prc->frame_bits_last4_average >>= 2;
    prc->mad_last4_average /= 4;

    bits_err = 1.0f * prc->frame_bits_last4_average / prc->p_bits_per_frame - 1.0f;
    if (prc->err_sum > 10.0f) {
        prc->err_sum = prc->err_sum * 0.85f + bits_err;
    } else {
        prc->err_sum += bits_err;
    }
    prc->eqp = (int8_t)CLIP3(-5, 5, (int)prc->err_sum);
    /* Enforce a minimum step of 1 when cumulative bit error is large, without capping the [-5, 5] range */
    err_bit_per_frame = 1.0f * prc->ebits / prc->bits_per_frame;
    if (err_bit_per_frame > 0.2f && prc->eqp < 1) {
        prc->eqp = 1;
    } else if (err_bit_per_frame < -0.2f && prc->eqp > -1) {
        prc->eqp = -1;
    }
    prc->frame_num++;
}
