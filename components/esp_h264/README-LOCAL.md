# esp_h264 (local copy of espressif/esp_h264 1.4.1)

Why this is here and not pulled from the component registry: `espressif/esp_video`
2.0.x (which this port pins, see `media_stream/idf_component.yml`) requires
`esp_h264` **exactly 1.0.4**, and 1.0.4's ESP32-P4 hardware rate control is broken
in a way that matters for live streaming over a ~1 Mbps uplink:

- `h264_rc.c` calls `CLIP3(err_sum, -5, 5)` with the macro's `(min, max, v)` argument
  order, so the QP correction `eqp` is a constant **-5**. Every I-frame is therefore
  coded five QP steps below the P-frame average, floored at `qp_min` (fixed in 1.3.7).
  At 720p / 1 Mbps in a bright scene that is a 48 KB keyframe every GOP (~350 ms on
  the uplink), and WebRTC viewers size their jitter buffer to it (500+ ms).
- 1.3.8 also fixed the first-frame QP, the target-bit clamp (negative targets after a
  large frame), cumulative bit-error saturation, and Annex-B emulation prevention in
  the HW-generated headers.
- 1.3.7 added `esp_h264_enc_force_idr()`; `media_stream/src/esp_h264_hw_enc.c` uses
  it for PLI handling instead of the GOP=1-then-restore trick. The reference is weak,
  so a project without the override below (all examples in this repo) still builds
  against the registry 1.0.4 and keeps the GOP trick.

`media_stream/idf_component.yml` keeps the registry dependency (so the solver can
satisfy esp_video). The **project** manifest (the firmware's `main/idf_component.yml`)
adds

```yaml
  espressif/esp_h264:
    override_path: ${KVS_SDK_PATH}/components/esp_h264
    version: "*"
    rules:
      - if: "target in [esp32p4]"
```

so every dependent (media_stream and esp_video alike) is built against this tree. The
override must be in the project manifest: placed in media_stream's manifest it registers
a second `esp_h264` next to esp_video's and CMake refuses the duplicate requirement.
The firmware does not enable esp_video's H.264 M2M device
(`CONFIG_ESP_VIDEO_ENABLE_HW_H264_VIDEO_DEVICE`), so esp_video never links esp_h264
itself.

## What was removed from the upstream tree

Source: https://github.com/espressif/esp-h264-component, `esp_h264/`, commit
`afff884` (version 1.4.1).

- `examples/`, `test_apps/`
- the openh264-based **software encoder** (`sw/src/esp_h264_enc_single_sw.c`,
  `esp_h264_enc_sw_param.*`, `h264_color_convert.*`, `sw/src/asm/`,
  `sw/libs/*/libopenh264.a`, `sw/libs/openh264_inc`): nothing in this port uses it, and
  the prebuilt libraries are 15 MB per target.
- prebuilt libraries for targets this port never builds (`esp32s31*`).

Kept: the ESP32-P4 hardware encoder (`hw/`), the tinyh264 software decoder used by
`media_stream/src/video_player_adapter.c` (`sw/libs/esp32p4`, `esp32p4_less_v3`,
`esp32s3`), `port/`, `interface/`, `Kconfig`, `linker.lf`.

`CMakeLists.txt` differs from upstream only in dropping the openh264 library and the
S3 assembly directory.

## Local change: I-frame budgeting in `hw/src/h264_rc.c`

Upgrading alone was not enough. The P4 single-stream encoder never enables the
hardware's macroblock-level rate control (`cfg_ch[0].rc_ena` stays 0), so each frame
is coded at the one QP the software picks, and upstream picks the I-frame QP from the
P-frame QP. In a static scene the P-frame QP sits at `qp_min` and the keyframes come
out at 45-50 KB whatever the version. The local rate controller gives I-frames their
own QP (`i_qp`) and budget (4 average frames, ~21 KB at 1 Mbps / 25 fps, i.e. ~160 ms of
uplink time), steered from the previous I-frame's size, keeps I-frames out of the
P-frame history, and splits the GOP budget so the P-frames get the remainder
(`esp_h264_enc_hw_rc_set_gop()`, wired from the parameter layer's `set_gop`). A
summary line (`h264_rc: rc: I qp .. | P qp .. | avg ..`) prints every 5 s.

Measured on the P4X-EYE, 720p25, 1 Mbps, daylight static scene: keyframes 46-50 KB ->
16-18 KB, viewer jitter buffer 540 ms -> 90-220 ms, 25 fps, no extra loss.

Known remainder: P-frames right after a keyframe can still reach 25-33 KB (the P QP
drifts to `qp_min` and re-codes the coarser keyframe's picture). A per-frame P-QP
controller whose floor tracks `i_qp` was written but not tested on the camera, and is
not part of this tree.

## Local change: tinyh264 buffers must be SIMD-capable on the P4

The prebuilt `libtinyh264.a` allocates its storage and macroblock buffers with
`heap_caps_calloc_prefer(.., MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, MALLOC_CAP_SPIRAM | ..)`
(internal first) and small objects with plain `malloc()`. On the ESP32-P4 "internal"
includes the LP SRAM heap region (RTCRAM, 0x50108000, 31 KB) and the SPM, and neither
supports the 128-bit accesses of the PIE instructions in the P4 deblocking filter
(`esp.vldext.u8.xp` in `esp_h264_deblocking.S`). Once the L2 heap is fragmented, a
decoder buffer lands in LP SRAM and the first deblocking pass over it panics with a load
access fault at `0x5010xxxx` (seen on the P4X-EYE on the third phone-camera-feed session
of a boot, `_FilterHorLuma_start` <- `h264bsdDecodeSliceData`). IDF marks the regions
that can take such accesses with `MALLOC_CAP_SIMD` (L2 RAM, PSRAM; never RTCRAM/SPM).

`CMakeLists.txt` therefore builds `libtinyh264_simd.a` from the archive with
`objcopy --redefine-sym` (`malloc`, `heap_caps_malloc_prefer`, `heap_caps_calloc_prefer`
-> `tinyh264_*`) and links that on the P4; `port/src/esp_h264_tinyh264_mem.c` provides
the shims, which keep the library's preference order and add `MALLOC_CAP_SIMD` to every
request. `-u tinyh264_*` on the link line pulls the shims in before the prebuilt archive
(it is the last archive on the line and there is no `--start-group`). Other targets link
the archive unchanged. The upstream fix would be to pass `MALLOC_CAP_SIMD` inside tinyh264.

## Refreshing

Copy a newer `esp_h264/` from upstream over this directory, re-apply the removals
above, check that the P4 archive still imports only `malloc`, `heap_caps_malloc_prefer`,
`heap_caps_calloc_prefer` and `heap_caps_free` (`riscv32-esp-elf-nm -u`), and re-run the P4 stream check (`enc_fps: ... max=NNK` on the camera console:
keyframes at 720p / 1 Mbps should stay in the 15-25 KB range in daylight). Drop this
directory and the `override_path` once esp_video is bumped to a release whose
`esp_h264` requirement is >= 1.3.8.
