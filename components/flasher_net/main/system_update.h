/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Board self firmware update — the `/system` URL prefix.
 *
 * Serves the SAME espbrew API shape as the flasher relay, but under the
 * `/system` path prefix, routed to the ESP-IDF OTA path instead of the USB
 * flash worker:
 *
 *   GET  /system/api/v1/devices                 -> identity + firmware_version
 *   POST /system/api/v1/flash/upload            -> stage image in PSRAM
 *   POST /system/api/v1/flash                   -> OTA write job (app image only)
 *   GET  /system/api/v1/flash/{job}/progress    -> WebSocket progress stream
 *   GET  /system/api/v1/system/status           -> slot / rollback state
 *
 * The distinction between "flash a connected target" and "update this board
 * itself" is carried purely by the URL — espbrew needs no changes:
 * `espbrew flash --cluster http://<board>/system` inside the project directory.
 *
 * The espbrew client's auto-detect flow uploads bootloader + partition-table +
 * app as separate jobs (flash_args order).  Only the APP image (recognised by
 * its esp_app_desc magic) triggers an OTA write; bootloader/partition images
 * are acknowledged as no-ops (v1 scope = app image only).
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Register the /system self-update API on the flasher HTTP server.
 *
 * Call once from app_main AFTER flasher_net_init() has started the server.
 * A no-op (with a warning) if called too early.
 */
esp_err_t system_update_init(void);

#ifdef __cplusplus
}
#endif