/*
 * SPDX-FileCopyrightText: 2020-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <unistd.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/cdc_acm_host.h"
#include "usb/vcp_cp210x.h"
#include "usb/vcp_ch34x.h"
#include "esp32_usb_cdc_acm_port.h"
#include "loader_port_stdio_log.h"

static const char *TAG = "usb_cdc_acm_port";

/* Active port instance.  Referenced by handle_new_dev() so we can tell a
 * re-enumeration of THIS device apart from any other USB device that may
 * appear on the bus.  The port has a static/long lifetime (see the header), so
 * a plain pointer is safe.  Declared up front so usb_port_deinit_impl() (defined
 * above handle_new_dev()) can see it. */
static esp32_usb_cdc_acm_port_t *g_usb_port = NULL;

LOADER_PORT_STDIO_LOG_CALLBACK(esp32_usb_log, "esf-usb");

/* ─── TRACE: byte-level USB pacing ─────────────────────────────────────────
 * When ESP_LOADER_TRACE_BYTES is defined, every bulk transfer is stamped with
 * a microsecond timestamp so the raw host→target / target→host pacing can be
 * diffed against the Rust flasher's `[trace] ... TX/RX` lines on real HW.
 * Opt-in on purpose: stamping the hot path must not perturb the pacing.
 */
#ifndef ESP_LOADER_TRACE_BYTES
#define ESP_LOADER_TRACE_BYTES 0
#endif
static int64_t g_trace_t0 = 0;
static inline int64_t trace_now_us(void)
{
    if (g_trace_t0 == 0) {
        g_trace_t0 = esp_timer_get_time();
    }
    return esp_timer_get_time() - g_trace_t0;
}

/* ─── internal deinit (shared by ops->deinit and the disconnect handler) ─── */

/* Records the USB device address we opened the target at, so usb_port_deinit_impl()
 * can later tell a live device apart from one that re-enumerated (or vanished)
 * during the flash.  The S31's host port carries a single target, so the first
 * entry of the address list is our device.  Uses only the public host API so it
 * works without reaching into the CDC-ACM component's private handle. */
static void capture_opened_addr(esp32_usb_cdc_acm_port_t *p)
{
    uint8_t addrs[8];
    int num = 0;
    const int list_len = (int)(sizeof(addrs) / sizeof(addrs[0]));
    if (usb_host_device_addr_list_fill(list_len, addrs, &num) == ESP_OK && num > 0) {
        p->_opened_addr = addrs[0];
        ESP_LOGI(TAG, "target USB address at open = %u", (unsigned)p->_opened_addr);
    } else {
        /* Fall back to 0 (unknown) — deinit will then treat the device as gone. */
        p->_opened_addr = 0;
    }
}

static void usb_port_deinit_impl(esp32_usb_cdc_acm_port_t *p)
{
    /* Idempotency guard: shared by the USB disconnect handler (runs in the
     * USB-host event task) and by esp32_usb_port_deinit (called from
     * esp_loader_deinit on the flash task).  Whoever runs first marks the port
     * deinit'd; any later caller bails. */
    if (p->_is_deinit) {
        return;
    }
    p->_is_deinit = true;
    g_usb_port = NULL;   /* stop re-enumeration detection once the port is torn down */

    p->acm_host_error_callback        = NULL;
    p->device_disconnected_callback   = NULL;
    p->acm_host_serial_state_callback = NULL;
    p->_is_usb_serial_jtag            = false;

    if (p->_rx_stream_buffer != NULL) {
        vStreamBufferDelete(p->_rx_stream_buffer);
        p->_rx_stream_buffer = NULL;
    }

    if (p->_acm_device != NULL) {
        /* Decide whether it is safe to call cdc_acm_host_close().
         *
         * The download path works for both C3 and S3. The crash only happens at
         * deinit: after the flash the S3 reboots and its USB re-enumerates with
         * a SILENT bus reset — no DEV_GONE / NEW_DEV event reaches us, so
         * `_disconnected` stays false and handle_new_dev() never fires. The
         * handle we still hold no longer matches a live, opened device, so
         * cdc_acm_host_close() -> usb_host_interface_release() returns
         * ESP_ERR_INVALID_STATE and aborts.
         *
         * Detect that with the public, timing-independent device address list:
         * if our device is no longer enumerated at the address we opened it at,
         * the USB host library has already torn the interface down (or the
         * target re-enumerated elsewhere), so skip the close — the host library
         * cleans up on its own. On C3 over USB-Serial-JTAG the device stays
         * enumerated at the same address, so the normal close path runs
         * unchanged. */
        bool skip_close = false;
        if (p->_disconnected) {
            ESP_LOGW(TAG, "device flagged disconnected; skipping cdc_acm_host_close");
            skip_close = true;
        } else if (p->_opened_addr == 0) {
            /* Unknown address (could not enumerate at open) — be safe and let
             * the host library finish any teardown rather than abort. */
            ESP_LOGW(TAG, "target USB address unknown; skipping cdc_acm_host_close");
            skip_close = true;
        } else {
            uint8_t addrs[8];
            int num = 0;
            const int list_len = (int)(sizeof(addrs) / sizeof(addrs[0]));
            if (usb_host_device_addr_list_fill(list_len, addrs, &num) != ESP_OK || num <= 0) {
                ESP_LOGW(TAG, "cannot enumerate USB devices; skipping cdc_acm_host_close");
                skip_close = true;
            } else {
                bool still_here = false;
                for (int i = 0; i < num; i++) {
                    if (addrs[i] == p->_opened_addr) {
                        still_here = true;
                        break;
                    }
                }
                if (!still_here) {
                    ESP_LOGW(TAG, "target re-enumerated (was addr %u); skipping cdc_acm_host_close",
                             (unsigned)p->_opened_addr);
                    skip_close = true;
                }
            }
        }

        if (!skip_close && cdc_acm_host_close(p->_acm_device) != ESP_OK) {
            ESP_LOGE(TAG, "Could not close device");
        }
        p->_acm_device = NULL;
    }
}

/* ─── USB event / data callbacks ─────────────────────────────────────────── */

/* Optional application-provided capture hook, registered by flasher_net_init().
 * Lets the flasher relay the C3's serial console to /c3logs without making this
 * port depend on the flasher_net component at compile time. */
extern void (*esp_c3log_capture_hook)(const uint8_t *, size_t);

static bool handle_usb_data(const uint8_t *data, size_t data_len, void *arg)
{
    esp32_usb_cdc_acm_port_t *p = (esp32_usb_cdc_acm_port_t *)arg;
    size_t sent = xStreamBufferSend(p->_rx_stream_buffer, data, data_len, 0);
    if (sent != data_len) {
        ESP_LOGW(TAG, "RX stream buffer full: dropped %u bytes", (unsigned)(data_len - sent));
        return false;
    }
    /* Relay inbound bytes (C3 console, after flash) to the cluster. */
    if (esp_c3log_capture_hook != NULL && data_len > 0) {
        esp_c3log_capture_hook(data, data_len);
    }
    return true;
}

static void handle_usb_event(const cdc_acm_host_dev_event_data_t *event, void *user_ctx)
{
    esp32_usb_cdc_acm_port_t *p = (esp32_usb_cdc_acm_port_t *)user_ctx;

    switch (event->type) {
    case CDC_ACM_HOST_ERROR:
        ESP_LOGE(TAG, "CDC-ACM error has occurred, err_no = %i", event->data.error);
        if (p->acm_host_error_callback != NULL) {
            p->acm_host_error_callback();
        }
        break;

    case CDC_ACM_HOST_DEVICE_DISCONNECTED:
        ESP_LOGI(TAG, "Device disconnected");
        /* Flag before anything else so usb_port_deinit_impl() (called below,
         * and by any concurrent esp_loader_deinit) skips the panicking
         * cdc_acm_host_close — the host library is tearing the interface down. */
        p->_disconnected = true;
        if (p->device_disconnected_callback != NULL) {
            p->device_disconnected_callback();
        }
        usb_port_deinit_impl(p);
        break;

    case CDC_ACM_HOST_SERIAL_STATE:
        ESP_LOGI(TAG, "Serial state notif 0x%04X", event->data.serial_state.val);
        if (p->acm_host_serial_state_callback != NULL) {
            p->acm_host_serial_state_callback();
        }
        break;

    default:
        ESP_LOGW(TAG, "Unsupported CDC event: %i", event->type);
        break;
    }
}

/* ─── re-enumeration detection ──────────────────────────────────────────── */

/* Called from the USB-host event task when a new device appears.
 *
 * On targets whose USB re-enumerates after a flash (e.g. the ESP32-S3-BOX-3
 * rebooting via esp_loader_reset_target(), or one that exits download mode on
 * its own), the CDC handle we hold goes stale: the host library has already
 * torn down the old interface, so the normal deinit's cdc_acm_host_close()
 * would abort inside usb_host_interface_release() with ESP_ERR_INVALID_STATE.
 * Detect our device re-enumerating and flag it like a disconnect so
 * usb_port_deinit_impl() skips the stale close.
 *
 * On C3 over USB-Serial-JTAG the device stays enumerated across the reboot, so
 * this never fires and the normal close path is unchanged. */
static void handle_new_dev(usb_device_handle_t new_dev)
{
    if (g_usb_port == NULL || g_usb_port->_acm_device == NULL) {
        return;   /* port not opened yet / already torn down */
    }

    const usb_device_desc_t *desc = NULL;
    bool match = false;
    if (usb_host_get_device_descriptor(new_dev, &desc) == ESP_OK && desc != NULL) {
        if (g_usb_port->device_vid == USB_VID_PID_AUTO_DETECT ||
            g_usb_port->device_pid == USB_VID_PID_AUTO_DETECT) {
            match = true;   /* auto-detect: any new device is ours */
        } else if (desc->idVendor == g_usb_port->device_vid &&
                   desc->idProduct == g_usb_port->device_pid) {
            match = true;   /* precise match: our device re-enumerated */
        }
    }

    if (match) {
        g_usb_port->_disconnected = true;
        ESP_LOGI(TAG, "target USB re-enumerated; treating as disconnected for deinit");
    }
}

/* ─── port ops ───────────────────────────────────────────────────────────── */

/* Returns true while the port can service a data transfer.
 *
 * When the target re-enumerates mid-flash (e.g. the S3 rebooting on USB), the
 * CDC-ACM host fires CDC_ACM_HOST_DEVICE_DISCONNECTED, which sets _disconnected
 * and runs usb_port_deinit_impl() from the USB-host task.  That reaps
 * p->_acm_device (NULLs it) and deletes p->_rx_stream_buffer.  The flash task
 * can still call the ops (a race, or a queued write), so instead of asserting
 * and aborting the whole S31 the ops must return an error.  esp-loader's write
 * retry loop then exhausts its attempts and returns the error; worker_flash
 * deinit's and reports the flash as failed — graceful, no abort.
 *
 * On C3 over USB-Serial-JTAG the device stays enumerated across the flash, so
 * _disconnected/_is_deinit stay false and this check never trips: behaviour is
 * identical to before (the ops only differ from the old asserts when the link
 * is actually gone). */
static inline bool esp32_usb_port_usable(esp32_usb_cdc_acm_port_t *p)
{
    return !p->_is_deinit && !p->_disconnected &&
           p->_acm_device != NULL && p->_rx_stream_buffer != NULL;
}

static esp_loader_error_t esp32_usb_port_init(esp_loader_port_t *port)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);

    /* Reset the deinit/disconnect state left over from a previous
     * esp_loader_deinit() (or a USB disconnect) so the port can be reopened.
     *
     * This is the documented contract of the port ("The port can be reused
     * after a device disconnect: call esp_loader_init_serial() again to
     * reopen the device").  _is_deinit / _disconnected were only ever SET by
     * usb_port_deinit_impl() (on deinit / USB disconnect) and never cleared,
     * so a second espbrew flash after the end-of-session reset saw the port as
     * permanently deinit'd: esp_loader_init_serial() opened the device fine
     * ("target USB address at open = 1") but every op then aborted with
     * "port not usable (deinit/disconnected)" and connect FAILED — forcing a
     * power cycle to get a fresh port struct.  Resetting them here makes the
     * port reusable across flash sessions. */
    p->_is_deinit      = false;
    p->_disconnected   = false;

    p->_rx_stream_buffer = xStreamBufferCreate(1024, 1);
    if (p->_rx_stream_buffer == NULL) {
        ESP_LOGE(TAG, "Could not create the stream buffer for USB data reception");
        return ESP_LOADER_ERROR_FAIL;
    }

    /* Register re-enumeration detection so a target whose USB re-numerates on
     * reboot is flagged as disconnected before we tear the port down. */
    g_usb_port = p;
    cdc_acm_host_register_new_dev_callback(handle_new_dev);

    const cdc_acm_host_device_config_t dev_config = {
        .connection_timeout_ms = p->connection_timeout_ms,
        .out_buffer_size       = p->out_buffer_size,
        .in_buffer_size        = 512,
        .event_cb              = handle_usb_event,
        .data_cb               = handle_usb_data,
        .user_arg             = p,
    };

    const bool auto_detect = (p->device_vid == USB_VID_PID_AUTO_DETECT ||
                              p->device_pid == USB_VID_PID_AUTO_DETECT);

    if (auto_detect) {
        if (cdc_acm_host_open(ESPRESSIF_VID, ESP_SERIAL_JTAG_PID, 0, &dev_config, &p->_acm_device) == ESP_OK) {
            p->_is_usb_serial_jtag = true;
            capture_opened_addr(p);
            return ESP_LOADER_SUCCESS;
        }
        if (cp210x_vcp_open(CP210X_PID_AUTO, 0, &dev_config, &p->_acm_device) == ESP_OK) {
            p->_is_usb_serial_jtag = false;
            capture_opened_addr(p);
            return ESP_LOADER_SUCCESS;
        }
        if (ch34x_vcp_open(CH34X_PID_AUTO, 0, &dev_config, &p->_acm_device) == ESP_OK) {
            p->_is_usb_serial_jtag = false;
            capture_opened_addr(p);
            return ESP_LOADER_SUCCESS;
        }
    } else {
        esp_err_t err;
        if (p->device_vid == SILICON_LABS_VID) {
            err = cp210x_vcp_open(p->device_pid, 0, &dev_config, &p->_acm_device);
        } else if (p->device_vid == NANJING_QINHENG_MICROE_VID) {
            err = ch34x_vcp_open(p->device_pid, 0, &dev_config, &p->_acm_device);
        } else {
            err = cdc_acm_host_open(p->device_vid, p->device_pid, 0, &dev_config, &p->_acm_device);
        }

        if (err == ESP_OK) {
            p->_is_usb_serial_jtag = (p->device_vid == ESPRESSIF_VID);
            capture_opened_addr(p);
            return ESP_LOADER_SUCCESS;
        }
    }

    ESP_LOGE(TAG, "Failed to open any USB device");
    usb_port_deinit_impl(p);
    return ESP_LOADER_ERROR_FAIL;
}

static void esp32_usb_port_deinit(esp_loader_port_t *port)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    usb_port_deinit_impl(p);
}

static void usb_delay_ms_raw(uint32_t ms)
{
    usleep(ms * 1000);
}

static void esp32_usb_delay_ms(esp_loader_port_t *port, uint32_t ms)
{
    (void)port;
    usb_delay_ms_raw(ms);
}

static void usb_serial_jtag_reset_target(esp32_usb_cdc_acm_port_t *p)
{
    xStreamBufferReset(p->_rx_stream_buffer);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, true);
    usb_delay_ms_raw(SERIAL_FLASHER_RESET_HOLD_TIME_MS);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, false);
}

static void usb_serial_jtag_enter_bootloader(esp32_usb_cdc_acm_port_t *p)
{
    cdc_acm_host_set_control_line_state(p->_acm_device, true, false);
    usb_delay_ms_raw(SERIAL_FLASHER_BOOT_HOLD_TIME_MS);
    cdc_acm_host_set_control_line_state(p->_acm_device, true, true);
    usb_serial_jtag_reset_target(p);
}

static void usb_serial_converter_reset_target(esp32_usb_cdc_acm_port_t *p)
{
    xStreamBufferReset(p->_rx_stream_buffer);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, true);
    usb_delay_ms_raw(SERIAL_FLASHER_RESET_HOLD_TIME_MS);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, false);
}

static void usb_serial_converter_enter_bootloader(esp32_usb_cdc_acm_port_t *p)
{
    xStreamBufferReset(p->_rx_stream_buffer);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, true);
    usb_delay_ms_raw(SERIAL_FLASHER_BOOT_HOLD_TIME_MS);
    cdc_acm_host_set_control_line_state(p->_acm_device, true, false);
    usb_delay_ms_raw(SERIAL_FLASHER_RESET_HOLD_TIME_MS);
    cdc_acm_host_set_control_line_state(p->_acm_device, false, false);
}

static void esp32_usb_enter_bootloader(esp_loader_port_t *port)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    if (!esp32_usb_port_usable(p)) {
        /* Target re-enumerated / port deinit'd: nothing to toggle. */
        ESP_LOGW(TAG, "enter_bootloader aborted: port not usable (deinit/disconnected)");
        return;
    }

    if (p->_is_usb_serial_jtag) {
        usb_serial_jtag_enter_bootloader(p);
    } else {
        usb_serial_converter_enter_bootloader(p);
    }
}

static void esp32_usb_reset_target(esp_loader_port_t *port)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    if (!esp32_usb_port_usable(p)) {
        /* Target re-enumerated / port deinit'd: nothing to toggle. */
        ESP_LOGW(TAG, "reset_target aborted: port not usable (deinit/disconnected)");
        return;
    }

    if (p->_is_usb_serial_jtag) {
        usb_serial_jtag_reset_target(p);
    } else {
        usb_serial_converter_reset_target(p);
    }
}

static void esp32_usb_start_timer(esp_loader_port_t *port, uint32_t ms)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    p->_time_end = esp_timer_get_time() + (int64_t)ms * 1000;
}

static uint32_t esp32_usb_remaining_time(esp_loader_port_t *port)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    int64_t remaining = (p->_time_end - esp_timer_get_time()) / 1000;
    return (remaining > 0) ? (uint32_t)remaining : 0;
}

static esp_loader_error_t esp32_usb_write(esp_loader_port_t *port, const uint8_t *data, const uint16_t size,
        const uint32_t timeout)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    assert(data != NULL);
    if (!esp32_usb_port_usable(p)) {
        /* Target re-enumerated mid-flash: the USB-host task already reaped the
         * handle/buffer.  Report the failure so esp-loader's retry loop and
         * worker_flash handle it instead of aborting the S31. */
        ESP_LOGW(TAG, "write aborted: port not usable (deinit/disconnected)");
        return ESP_LOADER_ERROR_FAIL;
    }

    esp_err_t err = cdc_acm_host_data_tx_blocking(p->_acm_device,
                    (uint8_t *)data, size, timeout);

#if ESP_LOADER_TRACE_BYTES
    ESP_LOGD(TAG, "[trace] %ldus TX %ub", (long)trace_now_us(), (unsigned)size);
#endif

    if (err == ESP_OK) {
        return ESP_LOADER_SUCCESS;
    } else if (err == ESP_ERR_TIMEOUT) {
        return ESP_LOADER_ERROR_TIMEOUT;
    } else {
        return ESP_LOADER_ERROR_FAIL;
    }
}

static esp_loader_error_t esp32_usb_read(esp_loader_port_t *port, uint8_t *data, const uint16_t size, const uint32_t timeout)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    assert(data != NULL);
    if (!esp32_usb_port_usable(p)) {
        ESP_LOGW(TAG, "read aborted: port not usable (deinit/disconnected)");
        return ESP_LOADER_ERROR_TIMEOUT;
    }

    size_t received = xStreamBufferReceive(p->_rx_stream_buffer, data, size, pdMS_TO_TICKS(timeout));

#if ESP_LOADER_TRACE_BYTES
    ESP_LOGD(TAG, "[trace] %ldus RX %ub", (long)trace_now_us(), (unsigned)received);
#endif

    if (received == size) {
        return ESP_LOADER_SUCCESS;
    } else {
        return ESP_LOADER_ERROR_TIMEOUT;
    }
}

static esp_loader_error_t esp32_usb_change_rate(esp_loader_port_t *port, uint32_t baudrate)
{
    esp32_usb_cdc_acm_port_t *p = container_of(port, esp32_usb_cdc_acm_port_t, port);
    if (!esp32_usb_port_usable(p)) {
        ESP_LOGW(TAG, "change_rate aborted: port not usable (deinit/disconnected)");
        return ESP_LOADER_ERROR_FAIL;
    }

    cdc_acm_line_coding_t line_coding;
    if (cdc_acm_host_line_coding_get(p->_acm_device, &line_coding) != ESP_OK) {
        return ESP_LOADER_ERROR_FAIL;
    }

    line_coding.dwDTERate = baudrate;

    if (cdc_acm_host_line_coding_set(p->_acm_device, &line_coding) != ESP_OK) {
        return ESP_LOADER_ERROR_FAIL;
    }

    return ESP_LOADER_SUCCESS;
}

const esp_loader_port_ops_t esp32_usb_cdc_acm_ops = {
    .init                     = esp32_usb_port_init,
    .deinit                   = esp32_usb_port_deinit,
    .enter_bootloader         = esp32_usb_enter_bootloader,
    .reset_target             = esp32_usb_reset_target,
    .start_timer              = esp32_usb_start_timer,
    .remaining_time           = esp32_usb_remaining_time,
    .delay_ms                 = esp32_usb_delay_ms,
    .log                      = esp32_usb_log,
    .log_hex                  = loader_port_stdio_log_hex,
    .change_transmission_rate = esp32_usb_change_rate,
    .write                    = esp32_usb_write,
    .read                     = esp32_usb_read,
};
