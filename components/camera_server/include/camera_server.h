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

#ifdef __cplusplus
}
#endif
