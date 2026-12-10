/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Runtime device identity — implementation.  See device_identity.h.
 *
 * The identity lives in a single static struct guarded by a mutex.  It is
 * seeded from the CONFIG_ESPBREW_* Kconfig defaults at boot and mutated by the
 * POST /api/v1/devices handler.  Every mutation is persisted to an NVS namespace
 * ("espbrew_dev") so it survives a reboot.  Reads happen from the esp_http_server
 * task, writes from the same task, so the mutex only ever serialises init vs.
 * update — but it is cheap insurance and keeps the API safe to call from anywhere.
 */

#include "device_identity.h"

#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "flasher_net.h"   /* CONFIG_ESPBREW_* Kconfig defaults */

static const char *TAG = "device_identity";

/* NVS namespace holding the runtime-overridden identity fields. */
#define DEV_ID_NVS_NAMESPACE   "espbrew_dev"
/* NVS keys (each a string). */
#define DEV_ID_NVS_K_DEV_ID    "dev_id"
#define DEV_ID_NVS_K_PATH      "dev_path"
#define DEV_ID_NVS_K_VID       "vid"
#define DEV_ID_NVS_K_PID       "pid"
#define DEV_ID_NVS_K_NODE_ID   "node_id"
#define DEV_ID_NVS_K_CHIP      "chip"
#define DEV_ID_NVS_K_BOARD     "board"
#define DEV_ID_NVS_K_TAGS      "tags"       /* stored as a JSON array string  */
#define DEV_ID_NVS_K_ALIASES   "aliases"    /* stored as a JSON array string   */

/* The single source of truth. */
static device_identity_t s_identity;
static SemaphoreHandle_t s_identity_mutex = NULL;
/* Stable pointer to the current path, for device_identity_path().  Kept in
 * sync with s_identity.path so the returned pointer never dangles. */
static char s_path_static[DEV_STR_MAX];

/* ─── small helpers ─────────────────────────────────────────────────────── */

/* Copy a NUL-terminated string into dst, always NUL-terminating. */
static void dev_strncpy(char *dst, const char *src, size_t sz)
{
    if (dst == NULL || sz == 0) {
        return;
    }
    if (src == NULL) {
        dst[0] = 0;
        return;
    }
    strncpy(dst, src, sz - 1);
    dst[sz - 1] = 0;
}

/* Mirror s_identity.path into the static buffer returned by device_identity_path(). */
static void dev_sync_path(void)
{
    dev_strncpy(s_path_static, s_identity.path, sizeof(s_path_static));
}

/*
 * Pull a JSON string value for `key` out of `body` (espbrew-style loose parse).
 * Returns true and fills `out` when the key is present with a quoted value;
 * leaves `out` untouched otherwise.  Escaped quotes/newlines are decoded.
 */
static bool dev_get_str(const char *body, const char *key, char *out, size_t out_sz)
{
    if (body == NULL || key == NULL || out == NULL) {
        return false;
    }
    char pat[64];
    int pn = snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(body, pat);
    if (p == NULL) {
        return false;
    }
    p += pn;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ':') {
        ++p;
    }
    if (*p != '"') {
        return false;
    }
    ++p;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < out_sz) {
        if (*p == '\\' && i + 2 < out_sz) {
            char n = p[1];
            if (n == '"')      { out[i++] = '"';    p += 2; continue; }
            if (n == '\\')     { out[i++] = '\\';   p += 2; continue; }
            if (n == 'n')      { out[i++] = '\n';   p += 2; continue; }
            if (n == 'r')      { out[i++] = '\r';   p += 2; continue; }
            if (n == 't')      { out[i++] = '\t';   p += 2; continue; }
            out[i++] = *p++;
            continue;
        }
        out[i++] = *p++;
    }
    out[i] = 0;
    return true;
}

/*
 * Parse a JSON string array into `arr[0..max)`.
 *
 *   returns -1  : key absent (caller leaves the set unchanged), or malformed
 *   returns >= 0: number of elements parsed (0 = cleared array)
 *
 * With `key` set, the array is looked up as "<key>": [...] inside `body` (the
 * POST /api/v1/devices request body).  With `key == NULL`, `body` is parsed as
 * a bare array [...] — the form dev_build_str_array() writes to NVS, so this
 * also decodes the persisted value on load.  (The two forms differ: the NVS
 * value carries no key, so a keyed parse of it always failed and tags/aliases
 * were silently dropped at every boot — found by the esp-emu NVS dry-run.)
 *
 * Malformed elements abort the parse at that point (elements parsed so far are
 * kept).
 */
static int dev_get_str_array(const char *body, const char *key,
                             char arr[][DEV_TAG_MAX], int max)
{
    if (body == NULL || arr == NULL) {
        return -1;
    }
    const char *p = body;
    if (key != NULL) {
        char pat[64];
        int pn = snprintf(pat, sizeof(pat), "\"%s\"", key);
        p = strstr(body, pat);
        if (p == NULL) {
            return -1;
        }
        p += pn;
    }
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ':') {
        ++p;
    }
    if (*p != '[') {
        return -1;
    }
    ++p;

    int count = 0;
    while (*p && count < max) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ',') {
            ++p;
        }
        if (*p == ']' || *p == 0) {
            break;
        }
        if (*p != '"') {
            break; /* malformed element */
        }
        ++p;
        int i = 0;
        while (*p && *p != '"' && i + 1 < DEV_TAG_MAX) {
            if (*p == '\\' && i + 2 < DEV_TAG_MAX) {
                char n = p[1];
                switch (n) {
                    case '"':  arr[count][i++] = '"';  break;
                    case '\\': arr[count][i++] = '\\'; break;
                    case 'n':  arr[count][i++] = '\n'; break;
                    case 'r':  arr[count][i++] = '\r'; break;
                    case 't':  arr[count][i++] = '\t'; break;
                    default:   arr[count][i++] = *p;   break;
                }
                p += 2;
                continue;
            }
            arr[count][i++] = *p++;
        }
        arr[count][i] = 0;
        ++count;
        if (*p == '"') {
            ++p;
        }
    }
    return count;
}

/* Build a JSON array string from the given elements into `out` (bounded). */
static void dev_build_str_array(const char src[][DEV_TAG_MAX], int count,
                                char *out, size_t out_sz)
{
    size_t o = 0;
    int n = count < DEV_TAGS_MAX ? count : DEV_TAGS_MAX;
    out[o++] = '[';
    out[o] = 0;
    for (int i = 0; i < n; ++i) {
        char tok[DEV_TAG_MAX * 3];
        int tn = snprintf(tok, sizeof(tok), "\"%s\"", src[i]);
        if (tn < 0) {
            continue;
        }
        /* ",\"value\"" with a trailing comma after the last element is valid
         * JSON for our loose parser, so keep it simple: ",\"v1\",\"v2\",..." */
        if (o + (size_t)tn + 2 >= out_sz) {
            break;
        }
        if (i > 0) {
            out[o++] = ',';
            out[o] = 0;
        }
        memcpy(out + o, tok, (size_t)tn);
        o += (size_t)tn;
        out[o] = 0;
    }
    if (o < out_sz) {
        if (o > 0) { out[o++] = ']'; out[o] = 0; }
    }
}

/* ─── public API ────────────────────────────────────────────────────────── */

esp_err_t device_identity_init(void)
{
    /* Seed from the Kconfig defaults.  These are the values each board picks at
     * build time; a runtime update overlays them via NVS. */
    dev_strncpy(s_identity.device_id, CONFIG_ESPBREW_DEVICE_ID, sizeof(s_identity.device_id));
    dev_strncpy(s_identity.path,      CONFIG_ESPBREW_DEVICE_PATH, sizeof(s_identity.path));
    dev_strncpy(s_identity.vid,       CONFIG_ESPBREW_DEVICE_VID,  sizeof(s_identity.vid));
    dev_strncpy(s_identity.pid,       CONFIG_ESPBREW_DEVICE_PID,  sizeof(s_identity.pid));
    dev_strncpy(s_identity.node_id,   CONFIG_ESPBREW_NODE_ID,     sizeof(s_identity.node_id));
    dev_strncpy(s_identity.chip_type, CONFIG_ESPBREW_DEVICE_CHIP, sizeof(s_identity.chip_type));
    dev_strncpy(s_identity.board_model, CONFIG_ESPBREW_DEVICE_BOARD, sizeof(s_identity.board_model));
    s_identity.alias_count = 0;
    s_identity.tag_count   = 0;

    /* Create the guarding mutex.  A recursive take would deadlock the httpd
     * task (init runs before the server, updates from it), but a plain mutex is
     * fine: init happens once, before any request is served. */
    s_identity_mutex = xSemaphoreCreateMutex();
    if (s_identity_mutex == NULL) {
        ESP_LOGE(TAG, "failed to create identity mutex");
        return ESP_FAIL;
    }

    /* Best-effort: try to load any previously-persisted overlay.  A missing or
     * corrupt namespace just leaves the Kconfig defaults in place. */
    nvs_handle_t handle;
    esp_err_t err = nvs_open(DEV_ID_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        char v[DEV_STR_MAX];
        size_t vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_DEV_ID,   v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.device_id, v, sizeof(s_identity.device_id));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_PATH,     v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.path, v, sizeof(s_identity.path));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_VID,      v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.vid, v, sizeof(s_identity.vid));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_PID,      v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.pid, v, sizeof(s_identity.pid));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_NODE_ID,  v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.node_id, v, sizeof(s_identity.node_id));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_CHIP,     v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.chip_type, v, sizeof(s_identity.chip_type));
        }
        vlen = sizeof(v);
        if (nvs_get_str(handle, DEV_ID_NVS_K_BOARD,    v, &vlen) == ESP_OK && v[0]) {
            dev_strncpy(s_identity.board_model, v, sizeof(s_identity.board_model));
        }

        /* Tags / aliases are stored as bare JSON array strings (what
         * dev_build_str_array() writes), so parse them keyless.  The buffer
         * size must be the malloc'd size — `sizeof(tags_buf)` on the pointer
         * is 8, which made nvs_get_str() fail for any stored array longer
         * than a few bytes (both bugs found by the esp-emu NVS dry-run). */
        const size_t arr_buf_sz = DEV_TAGS_MAX * (DEV_TAG_MAX * 3 + 4);
        char *tags_buf = malloc(arr_buf_sz);
        char *alib_buf = malloc(arr_buf_sz);
        if (tags_buf) {
            vlen = arr_buf_sz;
            if (nvs_get_str(handle, DEV_ID_NVS_K_TAGS, tags_buf, &vlen) == ESP_OK) {
                int tc = dev_get_str_array(tags_buf, NULL, s_identity.tags, DEV_TAGS_MAX);
                if (tc >= 0) {
                    s_identity.tag_count = tc;
                }
            }
        }
        if (alib_buf) {
            vlen = arr_buf_sz;
            if (nvs_get_str(handle, DEV_ID_NVS_K_ALIASES, alib_buf, &vlen) == ESP_OK) {
                int ac = dev_get_str_array(alib_buf, NULL, s_identity.aliases, DEV_TAGS_MAX);
                if (ac >= 0) {
                    s_identity.alias_count = ac;
                }
            }
        }
        free(tags_buf);
        free(alib_buf);

        nvs_close(handle);
    } else {
        ESP_LOGV(TAG, "no persisted identity (nvs open 0x%X); using Kconfig defaults", (unsigned)err);
    }

    dev_sync_path();

    ESP_LOGI(TAG, "identity loaded: node_id=%s chip=%s board=%s",
             s_identity.node_id, s_identity.chip_type, s_identity.board_model);
    return ESP_OK;
}

void device_identity_get(device_identity_t *out)
{
    if (out == NULL || s_identity_mutex == NULL) {
        return;
    }
    if (xSemaphoreTake(s_identity_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        memcpy(out, &s_identity, sizeof(s_identity));
        xSemaphoreGive(s_identity_mutex);
    }
}

const char *device_identity_path(void)
{
    return s_path_static;
}

esp_err_t device_identity_persist(void)
{
    /* NB: caller must hold the identity mutex (device_identity_update_from_json
     * does).  persist() only reads s_identity and writes NVS, so it must not
     * take the mutex itself or it would deadlock on the non-recursive mutex. */
    if (s_identity_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle;
    /* READWRITE opens (and, on first use, creates) the namespace.  A missing
     * namespace degrades gracefully to the Kconfig defaults on the next boot. */
    esp_err_t err = nvs_open(DEV_ID_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs open failed (0x%X): identity not persisted", (unsigned)err);
        return err;
    }

    /* Heap-allocate the JSON scratch buffers.  persist() runs inside the
     * POST /api/v1/devices handler on the esp_http_server task, whose stack is
     * only CONFIG_HTTPD_TASK_STACK_SIZE (4 KB); two 800-byte stack buffers here
     * overflowed it (Stack protection fault — caught in esp-emu).  malloc keeps
     * the handler's stack frame small. */
    const size_t buf_sz = DEV_TAGS_MAX * (DEV_TAG_MAX * 3 + 4);
    char *tags_buf = malloc(buf_sz);
    char *alib_buf = malloc(buf_sz);
    if (tags_buf == NULL || alib_buf == NULL) {
        ESP_LOGW(TAG, "persist: out of memory for identity JSON");
        free(tags_buf);
        free(alib_buf);
        nvs_close(handle);
        return ESP_ERR_NO_MEM;
    }

    dev_build_str_array(s_identity.tags,   s_identity.tag_count,   tags_buf, buf_sz);
    dev_build_str_array(s_identity.aliases, s_identity.alias_count, alib_buf, buf_sz);

    nvs_set_str(handle, DEV_ID_NVS_K_DEV_ID,   s_identity.device_id);
    nvs_set_str(handle, DEV_ID_NVS_K_PATH,     s_identity.path);
    nvs_set_str(handle, DEV_ID_NVS_K_VID,      s_identity.vid);
    nvs_set_str(handle, DEV_ID_NVS_K_PID,      s_identity.pid);
    nvs_set_str(handle, DEV_ID_NVS_K_NODE_ID,  s_identity.node_id);
    nvs_set_str(handle, DEV_ID_NVS_K_CHIP,     s_identity.chip_type);
    nvs_set_str(handle, DEV_ID_NVS_K_BOARD,    s_identity.board_model);
    nvs_set_str(handle, DEV_ID_NVS_K_TAGS,     tags_buf);
    nvs_set_str(handle, DEV_ID_NVS_K_ALIASES,  alib_buf);
    err = nvs_commit(handle);
    nvs_close(handle);

    free(tags_buf);
    free(alib_buf);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs commit failed (0x%X): identity not persisted", (unsigned)err);
    } else {
        ESP_LOGI(TAG, "identity persisted to NVS (node_id=%s, chip=%s, board=%s)",
                 s_identity.node_id, s_identity.chip_type, s_identity.board_model);
    }
    return err;
}

esp_err_t device_identity_update_from_json(const uint8_t *body, size_t len)
{
    (void)len;
    if (body == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_identity_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_identity_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Apply each supplied field to the live identity. */
    char v[DEV_STR_MAX];
    if (dev_get_str((const char *)body, "device_id",   v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.device_id, v, sizeof(s_identity.device_id));
    }
    if (dev_get_str((const char *)body, "path",        v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.path, v, sizeof(s_identity.path));
    }
    if (dev_get_str((const char *)body, "vid",         v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.vid, v, sizeof(s_identity.vid));
    }
    if (dev_get_str((const char *)body, "pid",         v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.pid, v, sizeof(s_identity.pid));
    }
    if (dev_get_str((const char *)body, "node_id",     v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.node_id, v, sizeof(s_identity.node_id));
    }
    if (dev_get_str((const char *)body, "chip_type",   v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.chip_type, v, sizeof(s_identity.chip_type));
    }
    if (dev_get_str((const char *)body, "board_model", v, sizeof(v)) && v[0]) {
        dev_strncpy(s_identity.board_model, v, sizeof(s_identity.board_model));
    }

    int c = dev_get_str_array((const char *)body, "tags",   s_identity.tags,   DEV_TAGS_MAX);
    if (c >= 0) {
        s_identity.tag_count = c;
    }
    c = dev_get_str_array((const char *)body, "aliases", s_identity.aliases, DEV_TAGS_MAX);
    if (c >= 0) {
        s_identity.alias_count = c;
    }

    dev_sync_path();

    esp_err_t err = device_identity_persist();
    xSemaphoreGive(s_identity_mutex);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "identity updated (node_id=%s, chip=%s, board=%s, tags=%d)",
                 s_identity.node_id, s_identity.chip_type, s_identity.board_model,
                 s_identity.tag_count);
    }
    return err;
}
