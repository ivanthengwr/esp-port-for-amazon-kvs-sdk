/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Allocator shims for the prebuilt tinyh264 decoder on the ESP32-P4.
 *
 * libtinyh264.a asks for its storage and macroblock buffers with
 * heap_caps_calloc_prefer(.., MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT first,
 * MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT second) and for small objects with plain
 * malloc(). On the ESP32-P4 "internal" also covers the LP SRAM heap region
 * (RTCRAM, 0x50108000) and the SPM, and neither supports the 128-bit accesses
 * of the PIE instructions in the P4 deblocking filter (esp.vldext.u8.xp in
 * esp_h264_deblocking.S). A buffer that lands there, which happens as soon as
 * the L2 heap is fragmented, load-faults the first time the filter reads it.
 *
 * The heap describes exactly this distinction with MALLOC_CAP_SIMD (set on the
 * L2 memory and on PSRAM, not on RTCRAM/SPM). CMakeLists.txt redirects the
 * archive's allocator imports to the functions below (objcopy --redefine-sym),
 * and every request gains that capability while keeping the library's own
 * preference order.
 */

#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32P4

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_heap_caps.h"

void *tinyh264_malloc_prefer(size_t size, size_t num, ...)
{
    void *ptr = NULL;
    va_list ap;
    va_start(ap, num);
    for (size_t i = 0; i < num && ptr == NULL; i++) {
        uint32_t caps = va_arg(ap, uint32_t) | MALLOC_CAP_SIMD;
        ptr = heap_caps_malloc(size, caps);
    }
    va_end(ap);
    return ptr;
}

void *tinyh264_calloc_prefer(size_t n, size_t size, size_t num, ...)
{
    void *ptr = NULL;
    va_list ap;
    va_start(ap, num);
    for (size_t i = 0; i < num && ptr == NULL; i++) {
        uint32_t caps = va_arg(ap, uint32_t) | MALLOC_CAP_SIMD;
        ptr = heap_caps_calloc(n, size, caps);
    }
    va_end(ap);
    return ptr;
}

/* Same placement policy as malloc() (heap_caps_malloc_default), plus SIMD. */
void *tinyh264_malloc(size_t size)
{
    void *ptr = NULL;
#if CONFIG_SPIRAM_USE_MALLOC
    if (size <= CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL) {
        ptr = heap_caps_malloc(size, MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL | MALLOC_CAP_SIMD);
        if (ptr == NULL) {
            ptr = heap_caps_malloc(size, MALLOC_CAP_DEFAULT | MALLOC_CAP_SIMD);
        }
        return ptr;
    }
    ptr = heap_caps_malloc(size, MALLOC_CAP_DEFAULT | MALLOC_CAP_SPIRAM | MALLOC_CAP_SIMD);
    if (ptr != NULL) {
        return ptr;
    }
#endif
    return heap_caps_malloc(size, MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL | MALLOC_CAP_SIMD);
}

#endif /* CONFIG_IDF_TARGET_ESP32P4 */
