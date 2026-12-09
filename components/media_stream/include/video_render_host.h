/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file video_render_host.h
 * @brief Lets the application own where inbound video is drawn.
 *
 * Without a host the render backend drops its canvas onto whatever LVGL
 * screen is active when the first viewer connects and draws its own fps
 * label. An application with a screen manager registers a host instead: it
 * supplies the LVGL object that should hold the canvas and gets told when
 * frames flow, so it can switch screens and show its own overlay.
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /**
     * Object to create the video canvas in (an `lv_obj_t *`). Called under
     * the display lock when a receive session starts. Return NULL to fall
     * back to the active screen.
     */
    void *(*get_parent)(void *ctx);
    /** One decoded frame reached the canvas. Runs on the decode task. */
    void (*on_frame)(uint16_t width, uint16_t height, void *ctx);
    /** The canvas has been deleted (viewer gone). Runs on the caller of deinit. */
    void (*on_stop)(void *ctx);
    void *ctx;
} video_render_host_t;

/** @brief Register (or clear with NULL) the render host. Call before streaming starts. */
void video_render_display_set_host(const video_render_host_t *host);

#ifdef __cplusplus
}
#endif
