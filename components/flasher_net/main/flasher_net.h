/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include "esp_http_server.h"   /* httpd_uri_t: used by flasher_net_register_uri_handler() */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bring up the S31 coreboard cluster-comms stack.
 *
 * Initialises:
 *  - Gigabit Ethernet (RGMII EMAC + Generic PHY + DHCP) using the S31
 *    coreboard pinmap,
 *  - the TCP/IP stack,
 *  - an esp_http_server exposing:
 *      - `/`          index + link status
 *      - `/logs`      the S31's own esp_log output (real-time),
 *      - `/c3logs`    the C3 serial output relayed over the USB CDC-ACM link,
 *  - and redirects `esp_log` `vprintf` into a ring buffer that `/logs` serves.
 *
 * Safe to call once from app_main.
 *
 * @return ESP_OK on success, an esp_err_t otherwise.
 */
esp_err_t flasher_net_init(void);

/**
 * @brief Feed a chunk of the C3's serial output into the `/c3logs` buffer.
 *
 * Call this from the USB CDC-ACM read path (or any place that observes the
 * C3's console) so it can be relayed to the cluster.
 *
 * @param[in] buf   data received from the C3.
 * @param[in] len   number of bytes in `buf`.
 */
void flasher_net_c3log_write(const uint8_t *buf, size_t len);

/**
 * @brief Reset the `/c3logs` buffer (e.g. at the start of a fresh flash).
 */
void flasher_net_c3log_reset(void);

/**
 * @brief Install a hook invoked for every inbound CDC-ACM byte from the C3.
 *
 * The esp-serial-flasher CDC-ACM port calls this for each chunk of data it
 * reads from the C3's USB device, so it can relay the C3's serial console to
 * `/c3logs`.  Pass NULL to disable.
 *
 * @param[in] hook  function called with the received bytes; may be NULL.
 */
void flasher_net_c3log_set_capture_hook(void (*hook)(const uint8_t *data, size_t len));

/**
 * @brief Install a hook invoked once when the Ethernet DHCP lease is obtained.
 *
 * Called from the IP_EVENT_ETH_GOT_IP handler, i.e. once the S31 has an IP
 * address and the board is operational.  Pass NULL to disable.
 *
 * @param[in] hook  function called with no arguments; may be NULL.
 */
void flasher_net_register_ip_hook(void (*hook)(void));

/**
 * @brief Register an extra URI handler on the running flasher HTTP server.
 *
 * Lets a feature-gated companion component (e.g. the camera_server on the
 * Korvo board) add its own endpoints to the SAME esp_http_server instance that
 * serves the flasher relay, so one server serves every board regardless of
 * transport.  Safe to call once, after flasher_net_init() has started the
 * server; a no-op (with a warning) if called too early.
 *
 * @param[in] uri  the handler to register (see esp_http_server httpd_uri_t).
 */
void flasher_net_register_uri_handler(const httpd_uri_t *uri);

/*
 * espbrew cluster flash API.
 *
 * The standalone flasher is normally driven by the `espbrew` Go client over the
 * board's Gigabit Ethernet.  The client speaks a small HTTP + WebSocket API
 * (mirroring the Rust `spi-slave` cluster node) and, once the S31 implements
 * it, can upload a firmware image and flash it onto the C3 that is attached to
 * the S31's USB port:
 *
 *   GET  /api/v1/devices            -> JSON list of available devices
 *   POST /api/v1/flash/upload       -> multipart 'firmware' field, {file_id,size}
 *   POST /api/v1/flash              -> JSON submit, {job_id,status,device_path}
 *   GET  /api/v1/flash/{job_id}/progress  -> WebSocket progress stream
 *
 * The upload handler stages the firmware in PSRAM keyed by a generated
 * `file_id`.  The submit handler queues a flash job.  A flash worker task
 * (created by the app) pulls jobs off the queue, flashes the staged firmware
 * onto the C3 over the USB CDC-ACM link, and reports progress through
 * flasher_net_flash_set_state() which the WebSocket progress endpoint relays.
 */

/** Flash job queued by a `POST /api/v1/flash` request. */
typedef struct {
    char     file_id[32];   /* staged firmware id (see flasher_net_flash_get_upload) */
    uint32_t offset;        /* flash offset in the C3 image                        */
    bool     erase;         /* erase before flash                                  */
    char     device_path[128]; /* selector advertised by /api/v1/devices           */
} flasher_net_flash_job_t;

/**
 * @brief Fetch the next queued flash job.
 *
 * Blocks until a job has been submitted via `POST /api/v1/flash`.  Called by the
 * application's flash worker task.
 *
 * @param[out] job   filled with the queued job.
 * @return ESP_OK with `job` populated, ESP_ERR_TIMEOUT if the queue is empty and
 *         a timeout elapsed (never, with portMAX_DELAY).
 */
esp_err_t flasher_net_flash_next_job(flasher_net_flash_job_t *job);

/**
 * @brief Fetch the next queued flash job, with a timeout.
 *
 * Like flasher_net_flash_next_job(), but returns ESP_ERR_TIMEOUT (instead of
 * blocking) if no job arrives within `timeout`.  Used by the flash worker to
 * detect end-of-session (the job queue going quiet after the last partition).
 *
 * @param[out] job   filled with the queued job.
 * @param[in]  timeout  max time to wait (TickType_t).
 * @return ESP_OK with `job` populated, ESP_ERR_TIMEOUT if the timeout elapsed,
 *         ESP_ERR_INVALID_STATE if the queue is uninitialised.
 */
esp_err_t flasher_net_flash_next_job_timeout(flasher_net_flash_job_t *job, TickType_t timeout);

/**
 * @brief Look up staged firmware uploaded via `POST /api/v1/flash/upload`.
 *
 * @param[in]  file_id  id returned by the upload handler.
 * @param[out] size     number of bytes in the staged image.
 * @return pointer to the staged bytes (valid until the next upload evicts it),
 *         or NULL if `file_id` is unknown.
 */
const uint8_t *flasher_net_flash_get_upload(const char *file_id, size_t *size);

/**
 * @brief Report flash progress to the WebSocket progress endpoint.
 *
 * Called by the flash worker task as the flash progresses.  The `/progress`
 * WebSocket endpoint reads this state and relays it to the espbrew client.
 *
 * @param[in] progress  completion percentage (0-100).
 * @param[in] error     human-readable error, or NULL.
 */
void flasher_net_flash_set_state(uint32_t progress, const char *error);

/**
 * @brief Signal that the flash job has fully completed.
 *
 * Sets the terminal flash state that the `/progress` WebSocket relays as the
 * final `complete` message (and closes the connection).  Call this only after
 * the write loop, flash_finish and the port teardown are all done — NOT when a
 * mid-flash phase (e.g. erase) merely reaches 100% progress.  See
 * flasher_net_flash_set_state().
 */
void flasher_net_flash_complete(void);

#ifdef __cplusplus
}
#endif
