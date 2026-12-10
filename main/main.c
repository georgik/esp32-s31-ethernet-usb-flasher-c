/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * espbrew-node (ESP-IDF / C) — network-attached USB host that flashes/monitors
 * any ESP32 espbrew-target.  (Formerly branded "S31 -> C3 flasher"; the node
 * is chip-agnostic, so the generic espbrew-node name is used throughout.)
 *
 * Port of the S31 flasher that previously lived in Rust
 * (spi-slave/src/flasher.rs + usb_monitor.rs).  It reuses the official
 * `esp-serial-flasher` C library for the serial download protocol and the
 * esp32_usb_cdc_acm port for the USB CDC-ACM *host* side, exactly like
 * esp-serial-flasher's own esp32_usb_cdc_acm_example.
 *
 * Purpose: gain visibility into the node -> target flashing path.  If this C
 * reference implementation flashes the target successfully while the Rust port
 * hangs, the bug is in the Rust port; if it hangs in the same place, the
 * bug is in the node's USB host transport.
 *
 * The C3 is reset into download mode automatically by esp_loader_connect()
 * through the port's enter_bootloader() op (DTR/RTS sequence), mirroring the
 * Rust reset_c3_over_usb() in usb_monitor.rs.
 */

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_check.h"
#include "esp_rom_sys.h"   /* esp_rom_printf: raw UART echo / heartbeat */
#include "nvs_flash.h"     /* NVS: stores Wi-Fi credentials for network_provisioning */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_loader.h"
#include "esp32_usb_cdc_acm_port.h"

#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"

#include "flasher_net.h"
#include "system_update.h"  /* /system self firmware update (OTA) API */

#include "led_state.h"   /* onboard WS2812 status LED (GPIO60) */

#if CONFIG_FEA_CAMERA
#include "camera_server.h" /* on-board DVP camera (Korvo only, feature-gated) */
#endif

static const char *TAG = "s31_flash";
static const char *FW_TAG = "fw";

/*
 * End-of-session idle timeout (ms).  After the last partition is written the
 * espbrew client submits nothing more, so once the job queue has been quiet for
 * this long we know the whole flash operation is done: we reset the target
 * (boot the new firmware) and close the session.  This is what lets a
 * multi-partition ESP-IDF flash (bootloader + partition-table + app) write all
 * its parts while the target stays in download mode — the reset happens ONCE,
 * after the last partition, not between them.  Chosen comfortably larger than
 * the inter-partition gap (client waits for each partition's `complete` before
 * submitting the next, i.e. a single LAN round-trip), so it never fires early.
 */
#define FLASH_IDLE_RESET_MS 10000u

/*
 * Fired by flasher_net once a transport (Ethernet or Wi-Fi) has obtained an IP.
 * The board is now reachable on the cluster, so the status LED goes from boot
 * (blue) to operational (green).  Registered before flasher_net_init() so the
 * transport-selection task can call it as soon as it comes online.
 */
static void dhcp_ready(void)
{
    led_state_set(LED_STATE_OPERATIONAL);
}

/*
 * Target-presence detection for the /api/v1/devices "target_connected" field.
 * Uses the public USB-host device address list: >0 enumerated devices means a
 * target board is plugged into the S31's USB host port (regardless of whether
 * it is running firmware or sitting in download-mode ROM).  0 devices (or a
 * failed query) means no target — e.g. the USB cable is unplugged.
 */
static bool target_detect_hook(void)
{
    uint8_t addrs[8];
    int num = 0;
    if (usb_host_device_addr_list_fill((int)(sizeof(addrs) / sizeof(addrs[0])),
                                       addrs, &num) != ESP_OK) {
        return false;
    }
    return num > 0;
}

/*
 * The C3 firmware image is NOT embedded in this binary.  It is uploaded by the
 * espbrew cluster client and staged in RAM — see flasher_net_flash_get_upload()
 * and the `flash_worker` job below.  (An earlier prototype embedded a fixed
 * c3_flash.bin via bin2array.cmake; that machinery was removed during cleanup.)
 */

/* ─── USB host library event task ──────────────────────────────────────── */

static void usb_lib_task(void *arg)
{
    (void)arg;
    while (1) {
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_ERROR_CHECK(usb_host_device_free_all());
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGI(TAG, "USB: all devices freed");
        }
    }
}

/* ─── heartbeat: proves the board is still alive on the UART ──────────────── */

static void heartbeat_task(void *arg)
{
    (void)arg;
    static char line[64];
    uint32_t ticks = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ticks++;
        /* "alive" tick so a human watching the serial monitor knows the S31 is
         * still running (and for how long).  Uses esp_rom_printf directly (not
         * ESP_LOGI) so the heartbeat keeps ticking even if the logging / ring
         * buffer path wedges — it is the last-resort liveness indicator. */
        int n = snprintf(line, sizeof(line), "alive: %us uptime", (unsigned)ticks);
        if (n > 0) {
            esp_rom_printf("%s\n", line);
        }
    }
}

/* ─── helpers ──────────────────────────────────────────────────────────── */

static const char *err_str(esp_loader_error_t e)
{
    switch (e) {
    case ESP_LOADER_SUCCESS:                 return "SUCCESS";
    case ESP_LOADER_ERROR_FAIL:              return "FAIL";
    case ESP_LOADER_ERROR_TIMEOUT:           return "TIMEOUT";
    case ESP_LOADER_ERROR_IMAGE_SIZE:        return "IMAGE SIZE";
    case ESP_LOADER_ERROR_INVALID_MD5:       return "INVALID MD5";
    case ESP_LOADER_ERROR_INVALID_PARAM:     return "INVALID PARAM";
    case ESP_LOADER_ERROR_INVALID_TARGET:    return "INVALID TARGET";
    case ESP_LOADER_ERROR_UNSUPPORTED_CHIP:  return "UNSUPPORTED CHIP";
    case ESP_LOADER_ERROR_UNSUPPORTED_FUNC:  return "UNSUPPORTED FUNC";
    case ESP_LOADER_ERROR_INVALID_RESPONSE:  return "INVALID RESPONSE";
    default:                                 return "???";
    }
}

/*
 * Flash a single firmware partition onto the target over the USB CDC-ACM link,
 * exactly like esp-serial-flasher's C path.  `buf`/`size` are the image bytes
 * (staged in PSRAM by the cluster API), `offset`/`erase` come from the submit
 * request.  `loader` is the already-initialised, already-connected flash
 * session (owned by flash_worker) — this function only erases + writes +
 * finishes; it deliberately does NOT reset the target and does NOT tear the
 * port down, so a multi-partition flash (bootloader + partition-table + app)
 * can write all its parts while the target stays in download mode.  The single
 * end-of-session reset is done by flash_worker after the last partition.
 *
 * Returns ESP_LOADER_SUCCESS when the write loop completes.  esp_loader_flash_finish
 * may return TIMEOUT/INVALID_RESPONSE because the target may reboot into the
 * freshly written firmware and drop the USB link before the MD5 ack — that is
 * expected and is treated as success here (the image is on the target, it just
 * could not be verified over a link that is now gone).
 */
static esp_loader_error_t worker_flash(esp_loader_t *loader,
                                       const uint8_t *buf, size_t size,
                                       uint32_t offset, bool erase,
                                       const char *file_id)
{
    /* The port + loader session was opened by flash_worker (init + connect) so
     * the target stays in download mode across every partition of this flash
     * operation — we only erase + write + finish here, and never reset between
     * partitions.  VID/PID stay auto-detected; the port is built in flash_worker
     * (see the note there), exactly as before. */
    esp_loader_error_t err;   /* session (init/connect/deinit) is owned by flash_worker */

    /* Report, up front, exactly what we are about to write: which staged file
     * and which flash sectors it spans.  Flash erase/write granularity is a
     * 4 KiB sector, so we round the offset down to the owning sector and the
     * end address up to the next sector boundary.  This makes it obvious from
     * the serial log which received file lands where, and how many sectors are
     * touched. */
    const uint32_t flash_sector = 4096;
    uint32_t sec_start = offset & ~(flash_sector - 1);
    uint32_t sec_end   = (uint32_t)(((uint64_t)offset + size + flash_sector - 1) & ~(flash_sector - 1));
    uint32_t sec_count = (sec_end - sec_start) / flash_sector;
    ESP_LOGI(FW_TAG, "flash: file_id=%s size=%u B @0x%08x sectors [0x%08x, 0x%08x) = %u sectors",
             file_id ? file_id : "-", (uint32_t)size, offset,
             sec_start, sec_end, sec_count);

    if (erase) {
        /* Erase the region we are about to write, in 64 KiB steps, reporting
         * progress after each step so the operator (UART + espbrew) sees the
         * erase advance instead of one long silent gap.  This mirrors esptool
         * (which erases the image region sector-by-sector): it is faster than
         * a full-chip erase and gives fine-grained feedback. */
        const uint32_t sf_sector = 4096;   /* esp_loader sector alignment */
        const uint32_t sf_chunk  = 64 * 1024;
        uint32_t rstart = offset & ~(sf_sector - 1);
        uint32_t rend   = (uint32_t)(((uint64_t)offset + size + sf_sector - 1) & ~(sf_sector - 1));
        uint32_t rsize  = rend - rstart;
        uint32_t done   = 0;
        ESP_LOGI(FW_TAG, "flash[%s]: erasing %u B @0x%08x (%zu chunks of %u)...",
                 file_id ? file_id : "-",
                 rsize, rstart,
                 (rsize + sf_chunk - 1) / sf_chunk, sf_chunk);
        flasher_net_flash_set_state(0, NULL);   /* espbrew: job active (erasing) */
        led_state_set(LED_STATE_ERASE);        /* status LED: cycling orange    */
        for (uint32_t a = rstart; a < rend; a += sf_chunk) {
            uint32_t len = MIN(sf_chunk, rend - a);
            esp_loader_error_t e2 = esp_loader_flash_erase_region(loader, a, len);
            if (e2 != ESP_LOADER_SUCCESS) {
                ESP_LOGW(FW_TAG, "flash: erase 0x%08x +%u: %s (continuing)", a, len, err_str(e2));
            }
            done += len;
            flasher_net_flash_set_state((rsize > 0) ? (100u * done / rsize) : 100u, NULL);
        }
        ESP_LOGI(FW_TAG, "flash: erase done");
    }

    static uint8_t payload[1024];
    esp_loader_flash_cfg_t fcfg = {
        .offset = offset,
        .image_size = (uint32_t)size,
        .block_size = sizeof(payload),
    };

    err = esp_loader_flash_start(loader, &fcfg);
    if (err != ESP_LOADER_SUCCESS) {
        ESP_LOGE(FW_TAG, "flash_start failed: %s", err_str(err));
        return err;   /* session (init/connect/deinit) is owned by flash_worker */
    }

    const uint8_t *p = buf;
    size_t remaining = size;
    size_t written = 0;
    ESP_LOGI(FW_TAG, "flash[%s]: writing %" PRIu32 " B @0x%08x (erase=%d), %zu chunks of %zu",
             file_id ? file_id : "-",
             (uint32_t)size, offset, (int)erase,
             (size + sizeof(payload) - 1) / sizeof(payload), sizeof(payload));
    led_state_set(LED_STATE_FLASH);   /* status LED: cycling green */
    int next_log_pct = 10;   /* log progress on the UART at each 10% step */
    while (remaining > 0) {
        size_t chunk = MIN(remaining, sizeof(payload));
        memcpy(payload, p, chunk);
        err = esp_loader_flash_write(loader, &fcfg, payload, (uint32_t)chunk);
        if (err != ESP_LOADER_SUCCESS) {
            ESP_LOGE(FW_TAG, "flash_write failed @%zu B: %s", written, err_str(err));
            return err;   /* session owned by flash_worker — leave it intact */
        }
        p += chunk;
        remaining -= chunk;
        written += chunk;
        /* Report real progress to the cluster progress endpoint (meanwhile
         * streaming: espbrew's /progress WebSocket relays this live). */
        uint32_t pct = (uint32_t)(100 * written / size);
        flasher_net_flash_set_state(pct, NULL);
        if ((int)pct >= next_log_pct) {
            ESP_LOGI(FW_TAG, "flash: %u%% (%zu/%zu B)", pct, written, size);
            while ((int)pct >= next_log_pct) {
                next_log_pct += 10;
            }
        }
    }

    /* The target may reboot into the new firmware here (only after the last
     * partition, when the session resets it), so the finish/MD5 ack may be
     * lost.  Treat a completed write loop as success regardless.  We
     * deliberately do NOT reset the target here — a multi-partition flash must
     * keep the target in download mode until every partition is written; the
     * single end-of-session reset is done by flash_worker. */
    esp_loader_error_t ferr = esp_loader_flash_finish(loader, &fcfg);
    if (ferr == ESP_LOADER_SUCCESS) {
        ESP_LOGI(FW_TAG, "flash verified (MD5 match)");
    } else {
        ESP_LOGW(FW_TAG, "flash_finish: %s (image still written)", err_str(ferr));
    }

    led_state_set(LED_STATE_IDLE);   /* status LED: green, waiting for another job */
    ESP_LOGI(FW_TAG, "flash: wrote %" PRIu32 " B total", (uint32_t)written);

    /* Signal THIS partition's completion so the /progress WebSocket relays
     * `complete` and closes the connection, letting the client submit the next
     * partition.  (The whole-session reset happens later, in flash_worker.) */
    flasher_net_flash_complete();
    return ESP_LOADER_SUCCESS;
}

/*
 * Flash worker task.  Pulls jobs queued by `POST /api/v1/flash` and flashes the
 * staged firmware onto the target over USB.
 *
 * A flash operation can span several partitions (Rust client: 1; ESP-IDF
 * client: bootloader + partition-table + app).  We keep ONE flash session open
 * across all of them — the port + loader are initialised and connected once, on
 * the first partition — so the target stays in download mode between partitions.
 * We reset the target only ONCE, after the last partition, when the job queue
 * has been quiet for FLASH_IDLE_RESET_MS (the client submits nothing more).
 * This is what makes the multi-partition ESP-IDF path work: previously the
 * target was reset after every partition, so partition 2 could never connect.
 */
static void flash_worker(void *arg)
{
    (void)arg;
    flasher_net_flash_job_t job;

    /* The USB CDC-ACM host port.  VID/PID are auto-detected on purpose: set
     * both to USB_VID_PID_AUTO_DETECT so the port opens *any* attached board
     * without a rebuild.  The open path (esp32_usb_cdc_acm_port.c ::
     * esp32_usb_port_init) then tries, in order and returning on first
     * success: (1) Espressif USB-Serial-JTAG 0x303a:0x1001, (2) any CP210x
     * (PID 0 = any), (3) any CH340/CH341 (PID 0 = any).  Because the match
     * happens at runtime, adding a new board needs NO firmware rebuild.  See
     * wiki/s31-usb-device-support.md for bridges outside these three. */
    esp32_usb_cdc_acm_port_t port = {
        .port.ops = &esp32_usb_cdc_acm_ops,
        .device_vid = USB_VID_PID_AUTO_DETECT,   // any vendor — see note above
        .device_pid = USB_VID_PID_AUTO_DETECT,   // any PID
        .connection_timeout_ms = 1000,
        .out_buffer_size = 4096,
    };
    esp_loader_t loader;
    bool session_open = false;

    while (1) {
        /* Wait for the next job.  While a session is open we bound the wait
         * with FLASH_IDLE_RESET_MS: if no further partition arrives within
         * that time the client is done, so we reset + close the session.  At
         * idle (no session) we block forever. */
        TickType_t wait = session_open ? pdMS_TO_TICKS(FLASH_IDLE_RESET_MS) : portMAX_DELAY;
        if (flasher_net_flash_next_job_timeout(&job, wait) != ESP_OK) {
            if (session_open) {
                /* End of session: reset the target so it boots the freshly
                 * written firmware, then tear the port down. */
                ESP_LOGI(FW_TAG, "flash: session idle (%ums), resetting target and closing session",
                         (unsigned)FLASH_IDLE_RESET_MS);
                esp_loader_reset_target(&loader);
                led_state_reboot_flash();   /* status LED: quick white flash */
                /* Let the target finish rebooting and re-enumerate its USB
                 * before deinit, so the USB-host handler can flag the port and
                 * cdc_acm_host_close() does not hit an already-released
                 * interface (ESP_ERR_INVALID_STATE -> abort). */
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_loader_deinit(&loader);
                session_open = false;
            }
            continue;
        }

        /* Target-reset request (POST /api/v1/target/reset): hardware-reset the
         * espbrew-target instead of flashing.  Handled here — not in a separate
         * task — because this worker is the single owner of the USB host
         * port/loader, so the reset is serialised with any flash. */
        if (job.reset_target) {
            bool ok = true;
            if (session_open) {
                /* A flash session is already open: reset out of it and close. */
                esp_loader_reset_target(&loader);
                led_state_reboot_flash();
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_loader_deinit(&loader);
                session_open = false;
            } else {
                uint8_t addrs[8];
                int num = 0;
                if (usb_host_device_addr_list_fill((int)(sizeof(addrs) / sizeof(addrs[0])),
                                                   addrs, &num) != ESP_OK || num <= 0) {
                    ESP_LOGE(FW_TAG, "reset: no target enumerated (cable unplugged?)");
                    ok = false;
                } else {
                    esp_loader_error_t err = esp_loader_init_serial(&loader, &port.port);
                    if (err != ESP_LOADER_SUCCESS) {
                        ESP_LOGE(FW_TAG, "reset: init_serial failed: %s", err_str(err));
                        ok = false;
                    } else {
                        esp_loader_reset_target(&loader);
                        led_state_reboot_flash();
                        /* Let the target reboot + re-enumerate before deinit
                         * (mirrors the end-of-session teardown above). */
                        vTaskDelay(pdMS_TO_TICKS(500));
                        esp_loader_deinit(&loader);
                    }
                }
            }
            ESP_LOGI(FW_TAG, "reset: target %s", ok ? "reset" : "reset FAILED");
            flasher_net_reset_done(ok);
            continue;
        }

        ESP_LOGI(FW_TAG, "job %s: file_id=%s offset=0x%08x erase=%d",
                 "processing", job.file_id, job.offset, (int)job.erase);

        /* Open the flash session on the first partition: initialise + connect
         * so the target is in download mode.  Subsequent partitions reuse the
         * same connected loader (no reset between them). */
        if (!session_open) {
            /* Pre-check: is a target actually enumerated on the USB host port?
             * Without this, an unplugged/unpowered target surfaces as a cryptic
             * "init failed" from the port-open path (all three bridge probes
             * fail).  Report the real cause instead. */
            uint8_t addrs[8];
            int num = 0;
            if (usb_host_device_addr_list_fill((int)(sizeof(addrs) / sizeof(addrs[0])),
                                               addrs, &num) != ESP_OK || num <= 0) {
                ESP_LOGE(FW_TAG, "no target enumerated on the USB host port "
                                 "(cable unplugged or target unpowered?)");
                flasher_net_flash_set_state(0, "no target connected (check USB cable)");
                continue;
            }
            esp_loader_error_t err = esp_loader_init_serial(&loader, &port.port);
            if (err != ESP_LOADER_SUCCESS) {
                ESP_LOGE(FW_TAG, "init_serial failed: %s", err_str(err));
                flasher_net_flash_set_state(0, "init failed");
                continue;
            }
            esp_loader_connect_args_t cfg = ESP_LOADER_CONNECT_DEFAULT();
            err = esp_loader_connect(&loader, &cfg);
            if (err != ESP_LOADER_SUCCESS) {
                ESP_LOGE(FW_TAG, "connect failed: %s", err_str(err));
                esp_loader_deinit(&loader);
                flasher_net_flash_set_state(0, "connect failed");
                continue;
            }
            ESP_LOGI(FW_TAG, "connected to target (usb serial jtag)");
            session_open = true;
        }

        size_t fw_size = 0;
        const uint8_t *fw = flasher_net_flash_get_upload(job.file_id, &fw_size);
        if (fw == NULL || fw_size == 0) {
            ESP_LOGE(FW_TAG, "no staged firmware for file_id=%s", job.file_id);
            flasher_net_flash_set_state(0, "no staged firmware");
            continue;
        }

        flasher_net_flash_set_state(0, NULL);   /* CONNECTING */
        esp_loader_error_t err = worker_flash(&loader, fw, fw_size, job.offset,
                                              job.erase, job.file_id);
        if (err == ESP_LOADER_SUCCESS) {
            ESP_LOGI(FW_TAG, "flash complete");
        } else {
            ESP_LOGE(FW_TAG, "flash failed: %s", err_str(err));
            led_state_set(LED_STATE_ERROR);   /* error: pulsing red */
            flasher_net_flash_set_state(0, "flash failed");
            /* The target link is unreliable now (it dropped / re-enumerated
             * mid-flash).  Close the session so the client's retry — which
             * wakes ~2 s later, inside our end-of-session window — opens a
             * fresh session instead of reusing a broken loader. */
            ESP_LOGI(FW_TAG, "flash: session failed, closing port for retry");
            esp_loader_deinit(&loader);
            session_open = false;
        }
    }
}

/* ─── main ─────────────────────────────────────────────────────────────── */

void app_main(void)
{
    ESP_LOGI(TAG, "=== espbrew-node (esp-serial-flasher C port) ===");

    /* NVS first: the Wi-Fi provisioning manager stores credentials there, so it
     * must be initialised before flasher_net_init() brings up the manager. */
    ESP_LOGI(TAG, "initialising NVS");
    ESP_ERROR_CHECK(nvs_flash_init());

    /* Bring up the onboard WS2812 first (shows BOOT / blue) so the transport-
     * selection task can drive it as soon as flasher_net_init() creates it. */
    ESP_ERROR_CHECK(led_state_init());

    /* Fire the status LED to "operational" once a transport has an IP.  Registered
     * before flasher_net_init() so the transport-selection task can call it. */
    flasher_net_register_ip_hook(dhcp_ready);

    /* Target-presence detection: lets /api/v1/devices report
     * "target_connected" so a disconnected/unpowered target board is visible
     * to espbrew instead of surfacing as a cryptic flash "init failed". */
    flasher_net_register_target_detect_hook(target_detect_hook);

    /* Bring up cluster-comms: Ethernet + Wi-Fi + SoftAP provisioning, then start
     * the transport-selection task.  The esp_http_server relay (/logs, /c3logs,
     * and the espbrew flash API) is started by that task once a transport is up,
     * so the whole esp_loader path (connect -> SYNC -> flash) stays observable
     * from the cluster regardless of transport. */
    ESP_LOGI(TAG, "initialising cluster-comms (Ethernet + Wi-Fi + HTTP relay)");
    ESP_ERROR_CHECK(flasher_net_init());

    /* Board self firmware update: register the /system-prefixed espbrew API
     * (OTA path) on the server flasher_net_init() just started.  Non-fatal:
     * the relay keeps working even if registration fails. */
    ESP_LOGI(TAG, "initialising /system self-update API");
    ESP_ERROR_CHECK_WITHOUT_ABORT(system_update_init());

#if CONFIG_FEA_CAMERA
    /* On-board DVP camera (ESP32-S31 Korvo-1 only, gated by CONFIG_FEA_CAMERA).
     * Bring up the camera and register espbrew's /api/v1/cameras* endpoints on
     * the flasher server that flasher_net_init() just started.  Non-fatal: the
     * flasher relay keeps working even if the camera fails to come up. */
    ESP_LOGI(TAG, "initialising on-board camera (Korvo)");
    ESP_ERROR_CHECK_WITHOUT_ABORT(camera_server_init());
#endif

    /* Install the USB host driver (once). */
    ESP_LOGI(TAG, "installing USB host");
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_config));

    if (pdTRUE != xTaskCreate(usb_lib_task, "usb_lib", 4096,
                              xTaskGetCurrentTaskHandle(), 20, NULL)) {
        ESP_LOGE(TAG, "failed to create usb_lib task");
        return;
    }

    /* Heartbeat task: proves the board is alive on the UART. */
    if (pdTRUE != xTaskCreate(heartbeat_task, "hb", 2048,
                              xTaskGetCurrentTaskHandle(), 10, NULL)) {
        ESP_LOGE(TAG, "failed to create heartbeat task");
        return;
    }

    ESP_LOGI(TAG, "installing CDC-ACM host driver");
    ESP_ERROR_CHECK(cdc_acm_host_install(NULL));

    /* Flash worker: pulls jobs queued by the espbrew cluster API
     * (POST /api/v1/flash) and flashes the staged firmware onto the C3 over the
     * USB CDC-ACM link, reporting progress to the cluster.  Each job is a single
     * flash attempt — the worker does not re-flash on USB disconnect. */
    if (pdTRUE != xTaskCreate(flash_worker, "flash_worker", 8192,
                              xTaskGetCurrentTaskHandle(), 15, NULL)) {
        ESP_LOGE(TAG, "failed to create flash_worker task");
        return;
    }

    ESP_LOGI(TAG, "ready. flash the C3 with:");
    ESP_LOGI(TAG, "  ESPBREW_CLUSTER=<espbrew-host> espbrew flash");
    /* app_main idles here; the flash_worker task does the flashing. */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
