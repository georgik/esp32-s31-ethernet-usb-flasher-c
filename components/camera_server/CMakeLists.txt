#
# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0
#
# The on-board DVP camera server.  Only meaningful on the ESP32-S31 Korvo-1
# board (CONFIG_FEA_CAMERA=y); the coreboard (Ethernet) build leaves it inert.
#
# The camera stack is self-contained: it drives the low-level, esp32s31-capable
# drivers esp_driver_cam (DVP capture, SOC_LCDCAM_CAM_SUPPORTED) and
# esp_driver_jpeg (JPEG encode, SOC_JPEG_ENCODE_SUPPORTED) directly.  The
# managed espressif/esp_camera + espressif/esp_video components do NOT support
# esp32s31 in the component resolver, so they are deliberately avoided.
# See wiki/s31-korvo-camera-integration-plan.md for the full rationale.
#
# NOTE ON GATING STRATEGY
# -----------------------
# Sources and REQUIRES are listed UNCONDITIONALLY here (not guarded by
# if(CONFIG_FEA_CAMERA)).  ESP-IDF's configure runs in two passes: the object
# compile flags (-I include dirs) are locked in during the first pass, before
# the CONFIG_* variables are available, so a conditional idf_component_register
# silently drops the camera drivers' include dirs and breaks the build.  The
# proven pattern already used by the flasher_net component is to always compile
# and always require, then gate the actual code in the C source with #if
# CONFIG_FEA_CAMERA.  On the coreboard camera_server.c therefore compiles to an
# empty translation unit, and the esp_driver_cam / esp_driver_jpeg code is
# dropped by the linker's garbage collection (--gc-sections) — the coreboard
# image stays lean and NO camera symbols are linked.
#
idf_component_register(
    SRCS "main/camera_server.c"
    INCLUDE_DIRS "include"
    REQUIRES "esp_http_server" "driver" "flasher_net"
             "esp_driver_i2c" "esp_driver_cam" "esp_driver_jpeg" "esp_psram" "esp_timer" "esp_mm"
)
