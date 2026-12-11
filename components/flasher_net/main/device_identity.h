/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Runtime device identity for the S31 flasher relay.
 *
 * GET /api/v1/devices advertises the identity of the target the S31 relays over
 * USB to the espbrew client.  Historically those values (node_id, device_id,
 * path, vid, pid, chip_type, board_model, tags, aliases) came straight from the
 * CONFIG_ESPBREW_* Kconfig strings, so pointing a node at a different target
 * required rebuilding the firmware.
 *
 * This module keeps a MUTABLE copy of that identity in RAM, seeded from the
 * Kconfig defaults at boot and persisted to NVS so a runtime update survives a
 * reboot.  An esp_http_server handler (registered in flasher_net.c) lets an
 * operator change any field over the wire — no rebuild, no reflash:
 *
 *     POST /api/v1/devices  {"board_model":"ESP32-S3-BOX-3","chip_type":"esp32s3",
 *                            "tags":["lab","usb"]}
 *
 * The flash path itself auto-detects the target chip at runtime, so these fields
 * are purely for espbrew client-side selection/display — but keeping them
 * mutable lets an operator re-target a node in the field.
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>

/* Bounded identity strings.  Matches the CONFIG_ESPBREW_* defaults in
 * Kconfig.projbuild (all well under 64 chars). */
#define DEV_STR_MAX    (64)
/* Tags / aliases: small fixed sets, each element bounded. */
#define DEV_TAGS_MAX   (8)
#define DEV_TAG_MAX    (32)

/* The full advertised identity.  `tags` / `aliases` are fixed-size sets; a
 * count of 0 means "no entries". */
typedef struct {
    char device_id[DEV_STR_MAX];
    char path[DEV_STR_MAX];
    char vid[DEV_STR_MAX];
    char pid[DEV_STR_MAX];
    char node_id[DEV_STR_MAX];
    char chip_type[DEV_STR_MAX];
    char board_model[DEV_STR_MAX];
    char aliases[DEV_TAGS_MAX][DEV_TAG_MAX];
    int  alias_count;
    char tags[DEV_TAGS_MAX][DEV_TAG_MAX];
    int  tag_count;
} device_identity_t;

/*
 * Load the identity at boot.  Starts from the CONFIG_ESPBREW_* Kconfig defaults
 * then overlays any values persisted in NVS by a previous runtime update.  Call
 * ONCE during flasher_net_init(), before the HTTP server serves /api/v1/devices.
 *
 * Returns ESP_OK normally.  A missing/failed NVS region degrades gracefully to
 * the Kconfig defaults (never blocks boot on a bad sector).
 */
esp_err_t device_identity_init(void);

/* Copy the current identity into *out.  Thread-safe. */
void device_identity_get(device_identity_t *out);

/*
 * Persist the current in-memory identity to NVS so it survives a reboot.  The
 * caller MUST hold the identity mutex (device_identity_update_from_json does);
 * persist() only reads s_identity and writes NVS, so it must not take the mutex
 * itself or it would deadlock on the non-recursive mutex.  Best-effort: logs
 * but does not abort on NVS write failure.  Returns the NVS error, or ESP_OK.
 */
esp_err_t device_identity_persist(void);

/*
 * Apply a partial JSON update to the identity and persist it.  Accepts any
 * subset of: device_id, path, vid, pid, node_id, chip_type, board_model (each a
 * JSON string; absent/empty leaves the field unchanged) and tags[], aliases[]
 * (each a JSON string array; present replaces the set wholesale, so "tags":[]
 * clears them).  The parser is loose (no full JSON parse): a malformed/absent
 * field is simply ignored, never an error.
 *
 * Returns ESP_OK on success, ESP_ERR_INVALID_ARG if body is NULL, ESP_ERR_INVALID_STATE
 * if the mutex is unavailable, or an esp_err_t if the NVS persist step failed.
 */
esp_err_t device_identity_update_from_json(const uint8_t *body, size_t len);

/*
 * Return the runtime device path used by the flash path (never NULL, never
 * empty — falls back to "" only if unset).  The flash submit handler reads this
 * instead of the CONFIG_ESPBREW_DEVICE_PATH default so a runtime path change is
 * honoured.
 */
const char *device_identity_path(void);
