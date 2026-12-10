/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"

#include "flasher_net.h"
#include "system_update.h"

static const char *TAG = "system_update";

#define SU_JOB_ID_LEN 32
#define SU_WRITE_CHUNK 4096

/* ─── OTA job state (relayed to the /system progress WebSocket) ─────────── */

typedef enum {
    SU_IDLE = 0,      /* no job                                            */
    SU_WRITING,       /* esp_ota_write loop running                        */
    SU_VERIFYING,     /* esp_ota_end verifying the image                   */
    SU_REBOOTING,     /* boot partition set; rebooting into the new app    */
    SU_DONE,          /* terminal success (no-op job or completed update)  */
    SU_FAILED,        /* terminal failure                                  */
} su_status_t;

static SemaphoreHandle_t s_su_mutex;
static su_status_t       s_su_status;
static uint32_t          s_su_progress;
static char              s_su_error[128];
static char              s_su_job_id[SU_JOB_ID_LEN];
static uint32_t          s_su_counter;

static void su_set_state(su_status_t st, uint32_t progress, const char *error)
{
    if (s_su_mutex == NULL) {
        return;
    }
    if (xSemaphoreTake(s_su_mutex, portMAX_DELAY) == pdTRUE) {
        s_su_status = st;
        s_su_progress = progress > 100 ? 100 : progress;
        if (error != NULL) {
            snprintf(s_su_error, sizeof(s_su_error), "%s", error);
        }
        xSemaphoreGive(s_su_mutex);
    }
}

static void su_get_state(su_status_t *st, uint32_t *progress, char *err, size_t err_sz)
{
    if (s_su_mutex == NULL || xSemaphoreTake(s_su_mutex, portMAX_DELAY) != pdTRUE) {
        *st = SU_IDLE;
        *progress = 0;
        if (err_sz) err[0] = 0;
        return;
    }
    *st = s_su_status;
    *progress = s_su_progress;
    if (err_sz && err) {
        snprintf(err, err_sz, "%s", s_su_error);
    }
    xSemaphoreGive(s_su_mutex);
}

/*
 * An APP image (as opposed to a bootloader / partition-table blob): starts with
 * the 0xE9 image magic and carries an esp_app_desc_t (magic 0xABCD5432) right
 * after the 32-byte image header.  esp_ota_end() re-verifies magic + chip +
 * SHA256 before the boot partition switches, so this check only routes the
 * job — it is not the security boundary.
 */
static bool su_is_app_image(const uint8_t *data, size_t len)
{
    if (data == NULL || len < 0x20 + sizeof(esp_app_desc_t)) {
        return false;
    }
    if (data[0] != 0xE9) {
        return false;
    }
    uint32_t magic;
    memcpy(&magic, data + 0x20, sizeof(magic));
    return magic == ESP_APP_DESC_MAGIC_WORD;
}

/* ─── HTTP handlers ─────────────────────────────────────────────────────── */

/* GET /system/api/v1/devices — same identity JSON as the root endpoint
 * (including firmware_version / app_date), so espbrew can select the board and
 * confirm which version is running. */
static esp_err_t su_handler_devices(httpd_req_t *r)
{
    char json[768];
    if (flasher_net_build_devices_json(json, sizeof(json)) != ESP_OK) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "device list too long");
    }
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    httpd_resp_sendstr(r, json);
    return ESP_OK;
}

/* POST /system/api/v1/flash/upload — stage the image in PSRAM (same table as
 * the root upload endpoint; the OTA submit looks it up from there). */
static esp_err_t su_handler_upload(httpd_req_t *r)
{
    char file_id[SU_JOB_ID_LEN];
    size_t fw_size = 0;
    esp_err_t err = flasher_net_upload_stage(r, file_id, sizeof(file_id), &fw_size);
    if (err == ESP_ERR_INVALID_ARG) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad multipart upload");
    }
    if (err != ESP_OK) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "upload staging failed");
    }
    char resp[160];
    int rn = snprintf(resp, sizeof(resp),
                      "{\"file_id\":\"%s\",\"size\":%u}", file_id, (unsigned)fw_size);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    if (rn > 0) {
        httpd_resp_sendstr(r, resp);
        return ESP_OK;
    }
    return httpd_resp_send_500(r);
}

/* GET /system/api/v1/system/status — monitoring: running app version, active
 * partition, next OTA slot, rollback state. */
static esp_err_t su_handler_status(httpd_req_t *r)
{
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);

    const char *ota_state = "unknown";
    esp_ota_img_states_t st;
    if (running != NULL &&
        esp_ota_get_state_partition(running, &st) == ESP_OK) {
        switch (st) {
        case ESP_OTA_IMG_NEW:           ota_state = "new";           break;
        case ESP_OTA_IMG_PENDING_VERIFY: ota_state = "pending_verify"; break;
        case ESP_OTA_IMG_VALID:         ota_state = "valid";         break;
        case ESP_OTA_IMG_INVALID:       ota_state = "invalid";       break;
        case ESP_OTA_IMG_ABORTED:       ota_state = "aborted";       break;
        case ESP_OTA_IMG_UNDEFINED:     ota_state = "undefined";     break;
        default: break;
        }
    }

    char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"firmware_version\":\"%s\",\"app_date\":\"%s\",\"idf_version\":\"%s\","
        "\"active_partition\":\"%s\",\"next_partition\":\"%s\","
        "\"ota_state\":\"%s\",\"job_status\":\"%s\",\"job_progress\":%u}",
        app->version, app->date, app->idf_ver,
        running ? running->label : "?",
        next ? next->label : "none",
        ota_state,
        s_su_status == SU_WRITING ? "writing" :
        s_su_status == SU_VERIFYING ? "verifying" :
        s_su_status == SU_REBOOTING ? "rebooting" :
        s_su_status == SU_DONE ? "done" :
        s_su_status == SU_FAILED ? "failed" : "idle",
        (unsigned)s_su_progress);
    if (n < 0 || (size_t)n >= sizeof(json)) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "status json too long");
    }
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    httpd_resp_sendstr(r, json);
    return ESP_OK;
}

/* ─── OTA worker ────────────────────────────────────────────────────────── */

typedef struct {
    char file_id[SU_JOB_ID_LEN];
    char job_id[SU_JOB_ID_LEN];
} su_job_arg_t;

static void su_fail(const char *job_id, const char *why)
{
    ESP_LOGE(TAG, "OTA job %s FAILED: %s", job_id, why);
    su_set_state(SU_FAILED, 0, why);
}

/*
 * Write the staged image to the INACTIVE OTA slot via the ESP-IDF OTA API,
 * verify it (esp_ota_end checks magic + chip + SHA256), point the bootloader
 * at it, and reboot.  The factory partition is never touched — it stays as the
 * recovery baseline, and CONFIG_BOOTLOADER_APP_ROLLBACK reverts to the previous
 * slot if the new app never confirms itself.
 */
static void su_ota_task(void *arg)
{
    su_job_arg_t *a = arg;
    const char *job_id = a->job_id;

    size_t img_size = 0;
    const uint8_t *img = flasher_net_flash_get_upload(a->file_id, &img_size);
    if (img == NULL || img_size == 0) {
        su_fail(job_id, "staged image not found");
        goto done;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        su_fail(job_id, "no OTA update partition (check partition table)");
        goto done;
    }
    if (img_size > part->size) {
        su_fail(job_id, "image larger than OTA slot");
        goto done;
    }

    ESP_LOGI(TAG, "OTA job %s: %u bytes -> %s (%s)", job_id,
             (unsigned)img_size, part->label, part->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_0 ? "ota_0" : "ota_1");

    su_set_state(SU_WRITING, 0, NULL);

    esp_ota_handle_t ota = 0;
    esp_err_t err = esp_ota_begin(part, OTA_SIZE_UNKNOWN, &ota);
    if (err != ESP_OK) {
        su_fail(job_id, "esp_ota_begin failed");
        goto done;
    }

    for (size_t off = 0; off < img_size; ) {
        size_t chunk = img_size - off;
        if (chunk > SU_WRITE_CHUNK) {
            chunk = SU_WRITE_CHUNK;
        }
        err = esp_ota_write(ota, img + off, chunk);
        if (err != ESP_OK) {
            esp_ota_abort(ota);
            su_fail(job_id, "esp_ota_write failed");
            goto done;
        }
        off += chunk;
        su_set_state(SU_WRITING, 5 + (uint32_t)((off * 85) / img_size), NULL);
    }

    su_set_state(SU_VERIFYING, 95, NULL);
    err = esp_ota_end(ota);   /* verifies image magic + chip + SHA256 */
    if (err != ESP_OK) {
        su_fail(job_id, "image verification failed (esp_ota_end)");
        goto done;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        su_fail(job_id, "esp_ota_set_boot_partition failed");
        goto done;
    }

    ESP_LOGI(TAG, "OTA job %s: image staged on %s, rebooting", job_id, part->label);
    su_set_state(SU_REBOOTING, 100, NULL);

    /* Give the progress WebSocket a moment to deliver the final frame before
     * the board disappears under the client. */
    vTaskDelay(pdMS_TO_TICKS(3000));
    esp_restart();
    /* not reached */

done:
    free(a);
    vTaskDelete(NULL);
}

/* POST /system/api/v1/flash — OTA submit.  Same request shape as the root
 * endpoint ({file_id, ...}); the offset/erase/device_path fields are ignored —
 * the board always writes the inactive OTA slot itself. */
static esp_err_t su_handler_submit(httpd_req_t *r)
{
    size_t clen = 0;
    uint8_t *body = flasher_net_read_body(r, &clen);
    if (body == NULL) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    }

    char file_id[SU_JOB_ID_LEN];
    file_id[0] = 0;
    flasher_net_json_get_str((const char *)body, "file_id", file_id, sizeof(file_id));
    free(body);

    if (file_id[0] == 0) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "missing file_id");
    }

    /* Concurrency guard: one flash worker — never OTA while a target flash
     * job is running (and vice versa: a running OTA job rejects new submits). */
    if (flasher_net_flash_busy()) {
        httpd_resp_set_status(r, "409 Conflict");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"target flash job in progress\"}");
        return ESP_FAIL;
    }
    su_status_t st;
    uint32_t prog;
    su_get_state(&st, &prog, NULL, 0);
    if (st == SU_WRITING || st == SU_VERIFYING) {
        httpd_resp_set_status(r, "409 Conflict");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"self-update already in progress\"}");
        return ESP_FAIL;
    }

    size_t img_size = 0;
    const uint8_t *img = flasher_net_flash_get_upload(file_id, &img_size);
    if (img == NULL) {
        httpd_resp_set_status(r, "404 Not Found");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"unknown file_id\"}");
        return ESP_FAIL;
    }

    char job_id[SU_JOB_ID_LEN];
    snprintf(job_id, sizeof(job_id), "sujob_%08x", (unsigned)(s_su_counter++));
    snprintf(s_su_job_id, sizeof(s_su_job_id), "%s", job_id);

    if (!su_is_app_image(img, img_size)) {
        /* Bootloader / partition-table image: v1 scope is the app image only.
         * Acknowledge the job as a successful no-op so the client's multi-image
         * flow (bootloader -> partitions -> app) proceeds to the app image. */
        ESP_LOGW(TAG, "job %s: non-app image (%u bytes) — no-op (v1: app image only)",
                 job_id, (unsigned)img_size);
        su_set_state(SU_DONE, 100, NULL);
    } else {
        su_job_arg_t *a = malloc(sizeof(*a));
        if (a == NULL) {
            return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                       "out of memory");
        }
        snprintf(a->file_id, sizeof(a->file_id), "%s", file_id);
        snprintf(a->job_id, sizeof(a->job_id), "%s", job_id);
        if (xTaskCreate(su_ota_task, "su_ota", 4096, a, 5, NULL) != pdPASS) {
            free(a);
            return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                       "cannot create OTA task");
        }
    }

    char resp[320];
    int rn = snprintf(resp, sizeof(resp),
                      "{\"job_id\":\"%s\",\"status\":\"pending\"}", job_id);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    if (rn > 0) {
        httpd_resp_sendstr(r, resp);
        return ESP_OK;
    }
    return httpd_resp_send_500(r);
}

/* ─── progress WebSocket ────────────────────────────────────────────────── */

/* Same no-op handler as the root progress endpoint: esp_http_server only
 * invokes a WS handler when the client sends a frame, which espbrew never
 * does — streaming is driven from the post-handshake callback instead. */
static esp_err_t su_handler_progress(httpd_req_t *r)
{
    (void)r;
    return ESP_OK;
}

typedef struct {
    httpd_handle_t hd;
    int            fd;
    char           job_id[SU_JOB_ID_LEN];
} su_stream_arg_t;

/* Stream OTA progress until a terminal state (or the ~5-min safety cap).
 * Mirrors the root progress_stream_task(), driven by the su_* state. */
static void su_progress_stream_task(void *arg)
{
    su_stream_arg_t *a = arg;
    char msg[192];
    char err[128];
    su_status_t st;
    uint32_t prog = 0;
    const uint32_t MAX_TICKS = 1200;   /* ~5 min safety cap at 250 ms/poll */
    uint32_t ticks = 0;
    int closed = 0;
    int n;

    n = snprintf(msg, sizeof(msg),
                 "{\"type\":\"init\",\"job_id\":\"%s\",\"progress\":0,\"status\":\"writing\"}",
                 a->job_id);
    if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
        free(a);
        vTaskDelete(NULL);
    }

    while (ticks < MAX_TICKS) {
        vTaskDelay(pdMS_TO_TICKS(250));
        ++ticks;

        su_get_state(&st, &prog, err, sizeof(err));

        if (st == SU_DONE) {
            n = snprintf(msg, sizeof(msg),
                         "{\"type\":\"complete\",\"job_id\":\"%s\",\"progress\":100,\"status\":\"completed\"}",
                         a->job_id);
            if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
                ESP_LOGV(TAG, "progress: failed to send complete message");
            }
            flasher_net_ws_close(a->hd, a->fd);
            (void)httpd_sess_trigger_close(a->hd, a->fd);
            closed = 1;
            break;
        }
        if (st == SU_REBOOTING) {
            /* The board is about to reboot into the new image — report the
             * job as completed (the write + verification already succeeded). */
            n = snprintf(msg, sizeof(msg),
                         "{\"type\":\"complete\",\"job_id\":\"%s\",\"progress\":100,\"status\":\"completed\"}",
                         a->job_id);
            if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
                ESP_LOGV(TAG, "progress: failed to send complete message");
            }
            flasher_net_ws_close(a->hd, a->fd);
            closed = 1;
            break;
        }
        if (st == SU_FAILED) {
            n = snprintf(msg, sizeof(msg),
                         "{\"type\":\"complete\",\"job_id\":\"%s\",\"progress\":0,\"status\":\"failed\",\"error\":\"%s\"}",
                         a->job_id, err);
            if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
                ESP_LOGV(TAG, "progress: failed to send failed message");
            }
            flasher_net_ws_close(a->hd, a->fd);
            (void)httpd_sess_trigger_close(a->hd, a->fd);
            closed = 1;
            break;
        }

        const char *status_str = (st == SU_VERIFYING) ? "verifying" : "writing";
        n = snprintf(msg, sizeof(msg),
                     "{\"type\":\"progress\",\"job_id\":\"%s\",\"progress\":%u,\"status\":\"%s\"}",
                     a->job_id, (unsigned)prog, status_str);
        if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
            break;
        }
    }

    if (!closed) {   /* safety cap reached with no terminal state */
        n = snprintf(msg, sizeof(msg),
                     "{\"type\":\"complete\",\"job_id\":\"%s\",\"progress\":0,\"status\":\"failed\",\"error\":\"timed out\"}",
                     a->job_id);
        if (n > 0) flasher_net_ws_send_text(a->hd, a->fd, msg);
        flasher_net_ws_close(a->hd, a->fd);
        (void)httpd_sess_trigger_close(a->hd, a->fd);
    }

    free(a);
    vTaskDelete(NULL);
}

/* Post-handshake hook for /system/api/v1/flash/{job_id}/progress: capture the
 * socket and spawn the stream task (the client sends no WS frames). */
static esp_err_t su_progress_post_handshake_cb(httpd_req_t *req)
{
    char job_id[SU_JOB_ID_LEN];
    job_id[0] = 0;
    const char *p = strstr(req->uri, "/api/v1/flash/");
    if (p != NULL) {
        p += strlen("/api/v1/flash/");
        size_t i = 0;
        while (p[i] && p[i] != '/' && i + 1 < sizeof(job_id)) {
            job_id[i] = p[i];
            i++;
        }
        job_id[i] = 0;
    }

    su_stream_arg_t *arg = malloc(sizeof(*arg));
    if (arg == NULL) {
        return ESP_FAIL;
    }
    arg->hd = req->handle;
    arg->fd = httpd_req_to_sockfd(req);
    snprintf(arg->job_id, sizeof(arg->job_id), "%s", job_id);

    if (xTaskCreate(su_progress_stream_task, "su_prog", 4096, arg, 5, NULL) != pdPASS) {
        free(arg);
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* ─── init ──────────────────────────────────────────────────────────────── */

esp_err_t system_update_init(void)
{
    if (s_su_mutex == NULL) {
        s_su_mutex = xSemaphoreCreateMutex();
        if (s_su_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    static const httpd_uri_t devices = {
        .uri = "/system/api/v1/devices", .method = HTTP_GET,
        .handler = su_handler_devices,
    };
    static const httpd_uri_t upload = {
        .uri = "/system/api/v1/flash/upload", .method = HTTP_POST,
        .handler = su_handler_upload,
    };
    static const httpd_uri_t submit = {
        .uri = "/system/api/v1/flash", .method = HTTP_POST,
        .handler = su_handler_submit,
    };
    static const httpd_uri_t progress = {
        .uri = "/system/api/v1/flash/*/progress", .method = HTTP_GET,
        .handler = su_handler_progress, .is_websocket = true,
        .ws_post_handshake_cb = su_progress_post_handshake_cb,
    };
    static const httpd_uri_t status = {
        .uri = "/system/api/v1/system/status", .method = HTTP_GET,
        .handler = su_handler_status,
    };

    const httpd_uri_t *uris[] = { &devices, &upload, &submit, &progress, &status };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); ++i) {
        flasher_net_register_uri_handler(uris[i]);
    }

    ESP_LOGI(TAG, "system update API up under /system "
                  "(espbrew flash --cluster http://<board>/system)");
    return ESP_OK;
}