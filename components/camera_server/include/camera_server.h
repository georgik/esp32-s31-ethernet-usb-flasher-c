/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bring up the on-board DVP camera and register the espbrew camera
 *        endpoints (/api/v1/cameras, /api/v1/cameras/capture) on the running
 *        flasher HTTP server.
 *
 * Only meaningful when CONFIG_FEA_CAMERA=y (ESP32-S31 Korvo-1).  The camera is
 * a DVP OV3660 / SC101IOT sensor; frames are captured via the esp_driver_cam
 * DVP controller and encoded to JPEG with esp_driver_jpeg, then served so the
 * espbrew cluster client can list and capture from this board.
 *
 * Call once from app_main AFTER flasher_net_init() has started the shared
 * esp_http_server (the URI handlers are registered on that server).
 *
 * @return ESP_OK on success, an esp_err_t otherwise.  A non-ESP_OK return does
 *         not abort boot — the flasher relay keeps working without a camera.
 */
esp_err_t camera_server_init(void);

/**
 * @brief Capture one frame on demand and return it as a base64-encoded JPEG.
 *
 * Triggers the background capture task to encode the next DVP frame at the
 * requested quality, then returns the JPEG as a NUL-terminated base64 string
 * in the caller-provided buffer.  Used by the espbrew snap endpoint
 * (POST /api/v1/devices/snap) so a client can take a screenshot from this
 * board over the network.
 *
 * Only meaningful when CONFIG_FEA_CAMERA=y (ESP32-S31 Korvo-1).  Must be called
 * AFTER camera_server_init() has brought the camera up.
 *
 * @param[out] out     buffer to receive the base64 JPEG (must hold the whole
 *                     payload plus a NUL terminator — size it from the JPEG
 *                     length with 4*(len+2)/3+1, as the capture handler does).
 * @param[in]  out_sz  size of `out` in bytes.
 * @param[in]  quality JPEG quality (0..100); 0 means "use the board default".
 *
 * @return true on success (a valid base64 JPEG is in `out`), false otherwise
 *         (camera not up, capture timed out, or `out` too small).
 */
bool camera_server_capture_b64(char *out, size_t out_sz, int quality);

#ifdef __cplusplus
}
#endif
