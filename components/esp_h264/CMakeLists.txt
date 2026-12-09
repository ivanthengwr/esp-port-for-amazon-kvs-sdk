set(public_include_dirs "./interface/include"
                        "./sw/include"
                        "./port/include/")
set(private_include_dirs  "./port/inc/"
                          "./sw/libs/tinyh264_inc"
                          "./sw/src/")
set(src_dirs "./port/src/"
             "./interface/src"
             "./sw/src")
set(target_lib_path "${IDF_TARGET}")

IF ("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_LESS "5.3" )

set(exclude_srcs "./port/src/esp_h264_alloc.c"
                 "./port/src/esp_h264_cache.c")

ELSE()

set(exclude_srcs "./port/src/esp_h264_alloc_less_than_5_3.c")
list(APPEND public_requires esp_mm)

ENDIF ()

IF (${IDF_TARGET} STREQUAL "esp32p4")

list(APPEND public_include_dirs "./hw/include")
list(APPEND private_include_dirs  "./hw/hal/esp32p4" "./hw/soc/esp32p4")

if(CONFIG_ESP32P4_SELECTS_REV_LESS_V3)
    set(target_lib_path "esp32p4_less_v3")
endif()
message(STATUS "esp_h264: ESP32-P4 prebuilt library profile: ${target_lib_path}")

idf_build_get_property(p4_rev CONFIG_ESP32P4_REV_MIN_FULL)

if(p4_rev)
    if(p4_rev GREATER_EQUAL 300)
        list(APPEND private_include_dirs "./hw/soc/esp32p4/hw_ver3")
    else()
        list(APPEND private_include_dirs "./hw/soc/esp32p4/hw_ver1")
    endif()
else()
    message(STATUS "CONFIG_ESP32P4_REV_MIN_FULL not defined, using default version")
    list(APPEND private_include_dirs "./hw/soc/esp32p4/hw_ver1")
endif()

list(APPEND src_dirs "./hw/src"
                     "./hw/hal/esp32p4" )

ENDIF ()

IF (${IDF_TARGET} STREQUAL "esp32s31" AND NOT CONFIG_ESP_H264_S31_USE_ASM)

set(target_lib_path "esp32s31_esp_c")

ENDIF ()

IF (${IDF_TARGET} STREQUAL "esp32s31")

message(STATUS "esp_h264: ESP32-S31 prebuilt library profile: ${target_lib_path}")

ENDIF ()

set(private_requires esp_hw_support efuse)
IF ("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_LESS "6.0")
    list(APPEND private_requires bootloader_support)
ENDIF ()

idf_component_register(SRC_DIRS "${src_dirs}"
                       EXCLUDE_SRCS "${exclude_srcs}"
                       INCLUDE_DIRS "${public_include_dirs}"
                       PRIV_INCLUDE_DIRS "${private_include_dirs}"
                       REQUIRES "${public_requires}"
                       PRIV_REQUIRES "${private_requires}"
                       LDFRAGMENTS "linker.lf")

# Local copy (see README-LOCAL.md): the openh264-based software encoder is not
# shipped, only the tinyh264 software decoder and the ESP32-P4 hardware encoder.
set(tinyh264_lib "${CMAKE_CURRENT_LIST_DIR}/sw/libs/${target_lib_path}/libtinyh264.a")

IF (${IDF_TARGET} STREQUAL "esp32p4")

# Local change (see README-LOCAL.md): the archive's allocator imports are
# redirected to port/src/esp_h264_tinyh264_mem.c so every tinyh264 buffer gets
# MALLOC_CAP_SIMD and stays out of LP SRAM / SPM, which the PIE deblocking
# filter cannot read.
set(tinyh264_simd_lib "${CMAKE_CURRENT_BINARY_DIR}/libtinyh264_simd.a")
add_custom_command(OUTPUT "${tinyh264_simd_lib}"
                   COMMAND "${CMAKE_OBJCOPY}"
                           --redefine-sym malloc=tinyh264_malloc
                           --redefine-sym heap_caps_malloc_prefer=tinyh264_malloc_prefer
                           --redefine-sym heap_caps_calloc_prefer=tinyh264_calloc_prefer
                           "${tinyh264_lib}" "${tinyh264_simd_lib}"
                   DEPENDS "${tinyh264_lib}"
                   COMMENT "esp_h264: redirecting tinyh264 allocator imports to the SIMD-capable shims"
                   VERBATIM)
add_custom_target(esp_h264_tinyh264_simd DEPENDS "${tinyh264_simd_lib}")
add_dependencies(${COMPONENT_LIB} esp_h264_tinyh264_simd)
set(tinyh264_lib "${tinyh264_simd_lib}")
# The prebuilt archive is the last one on the link line, so make the linker
# pull the shims out of this component's archive on its first pass.
target_link_libraries(${COMPONENT_LIB} INTERFACE
                      "-u tinyh264_malloc" "-u tinyh264_malloc_prefer" "-u tinyh264_calloc_prefer")

ENDIF ()

add_prebuilt_library(tinyh264 "${tinyh264_lib}" REQUIRES freertos)
target_link_libraries(${COMPONENT_LIB} INTERFACE tinyh264)

IF (${IDF_TARGET} STREQUAL "esp32s3")

add_definitions(-DHAVE_ESP32S3 )

ENDIF ()
