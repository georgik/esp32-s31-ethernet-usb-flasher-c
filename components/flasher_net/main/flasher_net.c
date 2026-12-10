/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Cluster-comms for the espbrew-node (network-attached USB host flasher).
 *
 * The standalone flasher is invisible to the espbrew cluster unless it relays
 * its logs out over the board's Gigabit Ethernet.  This component wires up the
 * S31 coreboard Ethernet (RGMII EMAC + Generic PHY + DHCP) and serves the
 * flasher's progress over an embedded esp_http_server:
 *
 *   /        index + link / IP status
 *   /logs    the S31's own esp_log output, captured via esp_log_set_vprintf
 *   /c3logs  the C3's serial output, relayed over the USB CDC-ACM link
 *
 * This is what lets an operator watch the esp-serial-flasher C path
 * (connect -> SYNC -> flash) from the cluster while it runs on real S31 HW.
 */

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_wifi.h"      /* Wi-Fi STA / SoftAP provisioning transport */
#include "esp_http_server.h"
#include "esp_psram.h"      /* PSRAM staging for uploaded firmware */
#include "esp_heap_caps.h"  /* heap_caps_get_free_heap_size: free PSRAM specifically */
#include "esp_rom_sys.h"   /* esp_rom_printf: raw UART, bypasses esp_log_set_vprintf */
#include "nvs_flash.h"     /* NVS: stores Wi-Fi credentials used by network_provisioning */
#include "esp_timer.h"     /* esp_timer_get_time: wall-clock-ish timestamps for logs */
#include "flasher_net.h"   /* public cluster-API declarations */
#include "led_state.h"     /* led_state_set() + LED_STATE_* (transport feedback) */
#include "framebuffer.h"   /* esp_lcd_screenshot framebuffer collector + PNG */
#include "camera_server.h" /* on-board camera capture (CONFIG_FEA_CAMERA) */
#include "device_identity.h" /* runtime device identity (GET/POST /api/v1/devices) */
#include "esp_app_desc.h"    /* esp_app_get_description(): firmware_version in device JSON */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "network_provisioning/manager.h"   /* network_prov_mgr_* */
#if defined(CONFIG_FEA_BLE_PROVISIONING)
#include "network_provisioning/scheme_ble.h"   /* network_prov_scheme_ble */
#include "protocomm_ble.h"   /* PROTOCOMM_TRANSPORT_BLE_EVENT / SECURITY_SESSION_EVENT */
#else
#include "network_provisioning/scheme_softap.h"   /* network_prov_scheme_softap */
#endif

static const char *TAG = "flasher_net";

/* Optional application hook fired once a transport has an IP (see the transport-
 * selection task below).  Used, for example, to flip the onboard status LED to
 * "operational". */
static void (*s_ip_hook)(void) = NULL;
/* Optional hook answering "is a target board enumerated on the USB host
 * port?" — registered by the app (main.c) once the USB host stack is up.
 * Drives the "target_connected" field in the /api/v1/devices JSON so a
 * disconnected/unpowered target is visible to clients instead of surfacing
 * as a cryptic flash "init failed". */
static bool (*s_target_detect_hook)(void) = NULL;

/*
 * True while the provisioning manager is driving the Wi-Fi STA.  While it is
 * active the manager owns the STA lifecycle (it starts the STA once the
 * credentials arrive over the provisioning transport, then scans/connects), so
 * the WIFI_EVENT handler must NOT call esp_wifi_connect() itself — doing so
 * against a STA with no SSID configured returns ESP_ERR_WIFI_SSID and, guarded
 * by ESP_ERROR_CHECK, aborts the whole board.  Cleared again once provisioning
 * stops (NETWORK_PROV_END) so a later drop re-triggers a normal reconnect.
 */
static bool s_prov_running = false;

/*
 * Transport-selection state.  The board prefers Ethernet (the cable is plug-and-
 * play and matches the espbrew cluster design) but, when no link is present,
 * falls back to Wi-Fi: join stored creds if already provisioned, otherwise enter
 * SoftAP provisioning mode.  Each transport raises its own bit in this event
 * group once it has an IP; the transport-selection task (see below) waits on
 * them.  The first transport to come up wins and is sticky (no hot-swapping),
 * which keeps a single active IP and avoids netif churn.
 */
#define TRANSPORT_ETH_CONNECTED  BIT0   /* IP_EVENT_ETH_GOT_IP                     */
#define TRANSPORT_STA_CONNECTED  BIT1   /* IP_EVENT_STA_GOT_IP / prov success      */

/* How long (ms) the bootstrap waits for an Ethernet link before falling back to
 * Wi-Fi.  ~8 s: long enough to catch a link that comes up on power-up, short
 * enough that a cable-less board reaches provisioning mode quickly. */
#define ETH_LINK_TIMEOUT_MS  (8000)

static EventGroupHandle_t s_transport_group;

/* The running flasher HTTP server.  Remembered so the feature-gated
 * camera_server component can register its /api/v1/cameras* handlers on the
 * same esp_http_server instance. */
static httpd_handle_t s_httpd = NULL;

/* ─── S31 coreboard RGMII / MDIO pinmap ──────────────────────────────────── */
/* Source of truth: esp32-s31-coreboard/src/ethernet.rs (rgmii_pins!). */
/*
 * Core-board ONLY.  The ESP32-S31 Korvo-1 has no Ethernet, so when
 * CONFIG_FEA_TRANSPORT_ETH is off these defines are unused and the whole EMAC
 * path (eth_init, the netif glue, esp_eth_start, the transport-selection ETH
 * wait) is compiled out — see flasher_net_init() and transport_selection_task().
 */
#if defined(CONFIG_FEA_TRANSPORT_ETH)
#define ETH_RX_CLK_GPIO   14   /* RX_CLK  */
#define ETH_TX_CLK_GPIO   13   /* TX_CLK  */
#define ETH_RX_CTL_GPIO   15   /* RX_CTL  */
#define ETH_TX_CTL_GPIO   12   /* TX_CTL  */
#define ETH_RXD0_GPIO     19   /* RXD0    */
#define ETH_RXD1_GPIO     18   /* RXD1    */
#define ETH_RXD2_GPIO     17   /* RXD2    */
#define ETH_RXD3_GPIO     16   /* RXD3    */
#define ETH_TXD0_GPIO      8   /* TXD0    */
#define ETH_TXD1_GPIO      9   /* TXD1    */
#define ETH_TXD2_GPIO     10   /* TXD2    */
#define ETH_TXD3_GPIO     11   /* TXD3    */
#define ETH_MDC_GPIO       5   /* MDC     */
#define ETH_MDIO_GPIO      6   /* MDIO    */
#define ETH_PHY_RST_GPIO   7   /* PHY reset, active low */
#endif /* CONFIG_FEA_TRANSPORT_ETH */

/* Ring-buffer capacity for the two relayed log streams. */
#define LOG_RING_SIZE   (64 * 1024)

/* Forward */
static int  log_vprintf(const char *fmt, va_list args);
static esp_err_t httpd_handler_logs(httpd_req_t *r);
static esp_err_t httpd_handler_c3logs(httpd_req_t *r);
static esp_err_t httpd_handler_index(httpd_req_t *r);
static esp_err_t httpd_handler_devices(httpd_req_t *r);
static esp_err_t httpd_handler_devices_update(httpd_req_t *r);
static esp_err_t httpd_handler_upload(httpd_req_t *r);
static esp_err_t httpd_handler_submit(httpd_req_t *r);
static esp_err_t httpd_handler_progress(httpd_req_t *r);
static esp_err_t progress_post_handshake_cb(httpd_req_t *r);
static bool progress_uri_match(const char *reference_uri, const char *uri, size_t len);
static esp_err_t httpd_handler_snap(httpd_req_t *r);
static esp_err_t httpd_handler_target_reset(httpd_req_t *r);

/* ─── S31 log ring buffer (served by /logs) ─────────────────────────────── */
static uint8_t  s_s31_ring[LOG_RING_SIZE];
static size_t   s_s31_head;
static size_t   s_s31_count;
static SemaphoreHandle_t s_s31_mutex;

/* ─── C3 serial ring buffer (served by /c3logs) ──────────────────────────── */
static uint8_t  s_c3_ring[LOG_RING_SIZE];
static size_t   s_c3_head;
static size_t   s_c3_count;
static SemaphoreHandle_t s_c3_mutex;

/* ─── espbrew cluster flash API ──────────────────────────────────────────── */
/*
 * The espbrew Go client drives the flasher over Ethernet: it lists devices,
 * uploads a firmware image (multipart), submits a flash job, then streams
 * progress over a WebSocket.  This section implements that API so the C port
 * is a second, independent reference implementation next to the Rust
 * `spi-slave` cluster node.
 *
 *   GET  /api/v1/devices            -> JSON device list
 *   POST /api/v1/flash/upload       -> stage firmware in PSRAM, {file_id,size}
 *   POST /api/v1/flash              -> queue a flash job, {job_id,status,...}
 *   GET  /api/v1/flash/{job_id}/progress -> WebSocket progress stream
 *
 * The actual flashing runs in an application flash-worker task that pulls jobs
 * off `s_job_queue`, flashes the staged firmware onto the C3 over USB, and
 * reports progress through the flash state below.
 */

#define MAX_UPLOADS   8      /* staged firmware slots                    */
#define JOB_QUEUE_LEN 8      /* queued flash jobs                        */
#define JOB_ID_LEN    32

/* Staged firmware image (held in PSRAM). */
typedef struct {
    char     file_id[JOB_ID_LEN];
    uint8_t *data;   /* esp_psram_malloc'd, or NULL                    */
    size_t   size;
} upload_t;

static upload_t       s_uploads[MAX_UPLOADS];
static uint8_t        s_upload_count;
static SemaphoreHandle_t s_upload_mutex;
static uint32_t       s_job_counter;

/* Flash job queue shared with the application flash-worker task. */
static QueueHandle_t  s_job_queue;

/* Flash progress state, relayed to the WebSocket progress endpoint. */
typedef enum {
    FS_IDLE = 0,
    FS_CONNECTING,
    FS_RUNNING,
    FS_COMPLETED,
    FS_FAILED,
} flash_status_t;

static SemaphoreHandle_t s_flash_mutex;
static flash_status_t    s_flash_status;
static uint32_t          s_flash_progress;
static char              s_flash_error[128];

/* ─── target-reset (restart the espbrew-target) state ────────────────────── */
/*
 * `POST /api/v1/target/reset` queues a reset job on the same queue the flash
 * worker drains (the worker is the single owner of the USB host port/loader),
 * then blocks here until the worker signals completion, so the HTTP caller gets
 * a synchronous ok/error instead of a fire-and-forget job id.
 */
#define RESET_DONE_BIT        (1 << 0)
#define RESET_RESULT_TIMEOUT_MS 10000
static EventGroupHandle_t s_reset_group;
static volatile bool      s_reset_ok;

/* ─── helpers ────────────────────────────────────────────────────────────── */

static void ring_append(uint8_t *ring, size_t *head, size_t *count,
                        const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        ring[*head] = data[i];
        *head = (*head + 1) % LOG_RING_SIZE;
        if (*count < LOG_RING_SIZE) {
            (*count)++;
        }
    }
}

/*
 * Redirect esp_log output into the S31 ring buffer, then forward to the UART
 * so the local serial monitor keeps working too.  We format into a local
 * buffer with vsnprintf (reentrant-ish) and copy the result into the ring.
 */
static int log_vprintf(const char *fmt, va_list args)
{
    char tmp[512];
    va_list args_copy;
    va_copy(args_copy, args);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, args_copy);
    va_end(args_copy);

    if (n > 0) {
        size_t to_write = (size_t)MIN(n, (int)sizeof(tmp) - 1);
        /* Echo to the raw UART too: after esp_log_set_vprintf() all ESP_LOG*
         * output is redirected into the ring buffer (served by /logs), which
         * silences the serial monitor.  esp_rom_printf() bypasses esp_log so a
         * human watching the UART still sees the heartbeat and flash progress. */
        esp_rom_printf("%s\n", tmp);
        if (xSemaphoreTake(s_s31_mutex, portMAX_DELAY) == pdTRUE) {
            ring_append(s_s31_ring, &s_s31_head, &s_s31_count,
                        (const uint8_t *)tmp, to_write);
            xSemaphoreGive(s_s31_mutex);
        }
        return (int)to_write;
    }
    return n;
}

/* ─── Ethernet ───────────────────────────────────────────────────────────── */
#if defined(CONFIG_FEA_TRANSPORT_ETH)
static esp_err_t eth_init(esp_eth_handle_t *eth_handle_out)
{
    ESP_LOGI(TAG, "diag: eth_init entry (RGMII)");

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num = ETH_PHY_RST_GPIO;

    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_emac_config.smi_gpio.mdc_num = ETH_MDC_GPIO;
    esp32_emac_config.smi_gpio.mdio_num = ETH_MDIO_GPIO;

    /* RGMII data interface.  esp32s31 defines SOC_EMAC_USE_MULTI_IO_MUX, so the
     * datapane GPIOs must be configured explicitly (see the basic ethernet
     * example). */
    esp32_emac_config.interface = EMAC_DATA_INTERFACE_RGMII;
    esp32_emac_config.clock_config.rgmii.clock_rx_gpio = ETH_RX_CLK_GPIO;
    esp32_emac_config.clock_config.rgmii.clock_tx_gpio = ETH_TX_CLK_GPIO;
    esp32_emac_config.clock_config.rgmii.clock_phy_ref_gpio = -1; /* not used */
    esp32_emac_config.emac_dataif_gpio.rgmii.tx_ctl_num = ETH_TX_CTL_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.txd0_num = ETH_TXD0_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.txd1_num = ETH_TXD1_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.txd2_num = ETH_TXD2_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.txd3_num = ETH_TXD3_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.rx_ctl_num = ETH_RX_CTL_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.rxd0_num = ETH_RXD0_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.rxd1_num = ETH_RXD1_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.rxd2_num = ETH_RXD2_GPIO;
    esp32_emac_config.emac_dataif_gpio.rgmii.rxd3_num = ETH_RXD3_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);
    ESP_LOGI(TAG, "diag: mac_new -> %p", (void*)mac);
    if (mac == NULL) {
        ESP_LOGE(TAG, "create MAC instance failed");
        return ESP_FAIL;
    }

    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phy_config);
    ESP_LOGI(TAG, "diag: phy_new -> %p", (void*)phy);
    if (phy == NULL) {
        ESP_LOGE(TAG, "create PHY instance failed");
        mac->del(mac);
        return ESP_FAIL;
    }

    esp_eth_config_t config = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_LOGI(TAG, "diag: esp_eth_driver_install");
    esp_err_t ret = esp_eth_driver_install(&config, eth_handle_out);
    ESP_LOGI(TAG, "diag: esp_eth_driver_install ret=%d", (int)ret);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "eth driver install failed");
        mac->del(mac);
        phy->del(phy);
        return ret;
    }

    ESP_LOGI(TAG, "Ethernet EMAC + Generic PHY initialised");
    return ESP_OK;
}

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    (void)event_base;
    if (event_base == ETH_EVENT) {
        esp_eth_handle_t eth_handle = *(esp_eth_handle_t *)event_data;
        if (event_id == ETHERNET_EVENT_CONNECTED) {
            uint8_t mac[6] = {0};
            esp_eth_ioctl(eth_handle, ETH_CMD_G_MAC_ADDR, mac);
            ESP_LOGI(TAG, "Ethernet link up  %02x:%02x:%02x:%02x:%02x:%02x",
                     mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        } else if (event_id == ETHERNET_EVENT_DISCONNECTED) {
            ESP_LOGI(TAG, "Ethernet link down");
        } else if (event_id == ETHERNET_EVENT_START) {
            ESP_LOGI(TAG, "Ethernet started");
        } else if (event_id == ETHERNET_EVENT_STOP) {
            ESP_LOGI(TAG, "Ethernet stopped");
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Ethernet got IP  IPSTR", IP2STR(&ev->ip_info.ip));
        /* Tell the transport-selection task the Ethernet transport is up. */
        xEventGroupSetBits(s_transport_group, TRANSPORT_ETH_CONNECTED);
    }
}
#endif /* CONFIG_FEA_TRANSPORT_ETH */

/*
 * Wi-Fi / provisioning event handler.  Covers three bases:
 *   - WIFI_EVENT for the already-provisioned path (connect the stored AP).
 *   - IP_EVENT_STA_GOT_IP for the same path (raise the STA transport bit).
 *   - NETWORK_PROV_EVENT for the provisioning path (log + drive the LED via the
 *     transport-selection task, retry on credential failure).
 *
 * The provisioning manager runs its own STA under the hood once the
 * credentials arrive (over whichever transport is selected via
 * CONFIG_FEA_BLE_PROVISIONING), so during provisioning we do NOT call
 * esp_wifi_connect() ourselves — the manager drives the connect and
 * IP_EVENT_STA_GOT_IP still fires on success.
 */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            /* Only the already-provisioned (pure STA) path connects here.  In
             * provisioning mode the manager owns the STA, so we must not call
             * esp_wifi_connect() — with no SSID set it returns
             * ESP_ERR_WIFI_SSID, which ESP_ERROR_CHECK turns into an abort. */
            if (!s_prov_running) {
                /* esp_wifi_connect() may race with esp_wifi_start()'s own
                 * auto-connect (stored creds): the STA is already connecting,
                 * so the call returns ESP_ERR_WIFI_CONN.  That is not an error
                 * — treat it as "already on it" and only abort on a genuinely
                 * unexpected failure. */
                esp_err_t ret = esp_wifi_connect();
                if (ret != ESP_OK && ret != ESP_ERR_WIFI_CONN) {
                    ESP_ERROR_CHECK(ret);
                }
            }
        } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            /* (Re)connect on drop / after the manager hands off after prov.
             * Skip while provisioning: the manager drives reconnect. */
            if (!s_prov_running) {
                esp_err_t ret = esp_wifi_connect();
                if (ret != ESP_OK && ret != ESP_ERR_WIFI_CONN) {
                    ESP_ERROR_CHECK(ret);
                }
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi STA got IP  IPSTR", IP2STR(&ev->ip_info.ip));
        xEventGroupSetBits(s_transport_group, TRANSPORT_STA_CONNECTED);
    } else if (event_base == NETWORK_PROV_EVENT) {
        switch (event_id) {
        case NETWORK_PROV_START:
#if defined(CONFIG_FEA_BLE_PROVISIONING)
            ESP_LOGI(TAG, "BLE provisioning started");
#else
            ESP_LOGI(TAG, "SoftAP provisioning started");
#endif
            break;
        case NETWORK_PROV_WIFI_CRED_RECV: {
            const wifi_sta_config_t *cfg = event_data;
            ESP_LOGI(TAG, "Received Wi-Fi credentials"
                     "\n\tSSID     : %.*s\n\tPassword : %.*s",
                     (int)sizeof(cfg->ssid), (const char *)cfg->ssid,
                     (int)sizeof(cfg->password), (const char *)cfg->password);
            break;
        }
        case NETWORK_PROV_WIFI_CRED_SUCCESS:
            ESP_LOGI(TAG, "Wi-Fi provisioning successful");
            break;
        case NETWORK_PROV_WIFI_CRED_FAIL: {
            network_prov_wifi_sta_fail_reason_t *reason = event_data;
            const char *why = (*reason == NETWORK_PROV_WIFI_STA_AUTH_ERROR)
                              ? "AP authentication failed"
                              : "AP not found";
            ESP_LOGE(TAG, "Provisioned AP connection failed (%s); retrying", why);
            /* Restart the provisioning state machine (keeps the LED on the
             * red/blue provisioning blink the task already set). */
            network_prov_mgr_reset_wifi_sm_state_on_failure();
            break;
        }
        case NETWORK_PROV_END:
            /* Provisioning has stopped (success or the manager was stopped):
             * hand the STA back to the normal reconnect path. */
            s_prov_running = false;
            ESP_LOGI(TAG, "Provisioning stopped");
            break;
        default:
            break;
        }
    }
}

/* ─── HTTP server ────────────────────────────────────────────────────────── */
static void flasher_net_httpd_send(httpd_req_t *r, const char *ctype,
                       const uint8_t *body, size_t len)
{
    httpd_resp_set_type(r, ctype);
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    httpd_resp_sendstr(r, (const char *)body);
    (void)len;
}

/*
 * Copy up to `dst_cap` bytes of ring-buffer contents into `dst`.  The ring may
 * have wrapped, so we copy the tail (head..end) followed by the lead (0..head).
 * Returns the number of bytes written.  All copy sizes are bounded by the
 * ring capacity and the destination size, so the copies are always in-bounds.
 */
static size_t ring_copy(const uint8_t *ring, size_t head, size_t count,
                        uint8_t *dst, size_t dst_cap)
{
    size_t n = count;
    if (n > LOG_RING_SIZE) {
        n = LOG_RING_SIZE;   /* never read past the ring */
    }
    if (n > dst_cap) {
        n = dst_cap;         /* never write past dst     */
    }
    if (n == 0) {
        return 0;
    }
    if (count >= LOG_RING_SIZE) {
        /* buffer wrapped: tail (head..end) then lead (0..head) */
        size_t tail = LOG_RING_SIZE - head;
        memcpy(dst, ring + head, tail);
        memcpy(dst + tail, ring, n - tail);
    } else {
        memcpy(dst, ring + head, n);
    }
    return n;
}

/* ─── HTTP handlers ──────────────────────────────────────────────────────── */

static esp_err_t httpd_handler_logs(httpd_req_t *r)
{
    char header[128];
    int n = snprintf(header, sizeof(header),
                     "-- S31 logs (esp32s31) @ %ums --\n\n",
                     (unsigned int)esp_log_timestamp());

    const size_t out_cap = LOG_RING_SIZE + 256;
    uint8_t *out = malloc(out_cap);
    if (out == NULL) {
        return httpd_resp_send_500(r);
    }

    size_t out_len = 0;
    if (n > 0) {
        out_len = ring_copy((const uint8_t *)header, 0,
                            (size_t)MIN(n, (int)sizeof(header) - 1), out, out_cap);
    }

    if (xSemaphoreTake(s_s31_mutex, portMAX_DELAY) == pdTRUE) {
        out_len += ring_copy(s_s31_ring, s_s31_head, s_s31_count,
                             out + out_len, out_cap - out_len);
        xSemaphoreGive(s_s31_mutex);
    }

    flasher_net_httpd_send(r, "text/plain; charset=utf-8", out, out_len);
    free(out);
    return ESP_OK;
}

static esp_err_t httpd_handler_c3logs(httpd_req_t *r)
{
    char header[128];
    int n = snprintf(header, sizeof(header),
                     "-- espbrew-target console @ %ums --\n\n",
                     (unsigned int)esp_log_timestamp());

    const size_t out_cap = LOG_RING_SIZE + 256;
    uint8_t *out = malloc(out_cap);
    if (out == NULL) {
        return httpd_resp_send_500(r);
    }

    size_t out_len = 0;
    if (n > 0) {
        out_len = ring_copy((const uint8_t *)header, 0,
                            (size_t)MIN(n, (int)sizeof(header) - 1), out, out_cap);
    }

    if (xSemaphoreTake(s_c3_mutex, portMAX_DELAY) == pdTRUE) {
        out_len += ring_copy(s_c3_ring, s_c3_head, s_c3_count,
                             out + out_len, out_cap - out_len);
        xSemaphoreGive(s_c3_mutex);
    }

    flasher_net_httpd_send(r, "text/plain; charset=utf-8", out, out_len);
    free(out);
    return ESP_OK;
}

static esp_err_t httpd_handler_index(httpd_req_t *r)
{
    /* Report the first IPv4 we can find, preferring the "real" transports
     * (Ethernet, then Wi-Fi STA) over the provisioning SoftAP, so the page
     * shows the address the board is actually reachable on. */
    char ip[64] = "no-ip";
    static const char *ifkeys[] = {"ETH_DEF", "sta", "TCPAP_IF"};
    for (size_t i = 0; i < sizeof(ifkeys) / sizeof(ifkeys[0]); i++) {
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey(ifkeys[i]);
        if (netif == NULL) {
            continue;
        }
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
            snprintf(ip, sizeof(ip), IPSTR, IP2STR(&ip_info.ip));
            break;
        }
    }

    /* Target-presence for the status line (same hook /api/v1/devices uses). */
    bool target_up = (s_target_detect_hook != NULL) && s_target_detect_hook();

    const char *html =
        "<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
        "<title>espbrew-node</title>"
        "<style>body{font-family:sans-serif;margin:2rem;max-width:40rem}"
        "button{padding:.5rem 1rem;font-size:1rem;cursor:pointer}"
        "#reset-result{margin-top:.5rem;font-family:monospace}</style>"
        "</head><body>"
        "<h1>espbrew-node</h1>"
        "<p>Remote ESP32 flasher &mdash; this node hosts an <strong>espbrew-target</strong>.</p>"
        "<p>Ethernet IP: <strong>%s</strong><br>"
        "Target: <strong>%s</strong></p>"
        "<h2>Target</h2>"
        "<button id=\"reset\" onclick=\"resetTarget()\">Restart target</button>"
        "<div id=\"reset-result\"></div>"
        "<h2>Logs</h2>"
        "<ul>"
        "<li><a href=\"/logs\">/logs</a> &mdash; node (esp_log) output</li>"
        "<li><a href=\"/targetlogs\">/targetlogs</a> &mdash; target console "
        "(<a href=\"/c3logs\">/c3logs</a> legacy)</li>"
        "</ul>"
        "<script>"
        "function resetTarget(){var el=document.getElementById('reset-result');"
        "el.textContent='restarting...';"
        "fetch('/api/v1/target/reset',{method:'POST'}).then(function(r){return r.text().then(function(t){"
        "el.textContent=(r.ok?'OK: ':'ERROR: ')+t;});}).catch(function(e){"
        "el.textContent='ERROR: '+e;});}"
        "</script>"
        "</body></html>";

    char *buf = malloc(2048);
    if (buf == NULL) {
        return httpd_resp_send_500(r);
    }
    snprintf(buf, 2048, html, ip, target_up ? "connected" : "not connected");
    httpd_resp_set_type(r, "text/html");
    httpd_resp_sendstr(r, buf);
    free(buf);
    return ESP_OK;
}

/*
 * Start the flasher's esp_http_server.  Called ONCE, at board init, in
 * flasher_net_init() (see the call site there) — NOT deferred to
 * transport_selection_task().  esp_http_server binds to INADDR_ANY (all
 * interfaces) at install time, so it serves the espbrew REST API regardless of
 * which transport later wins.  (Deferring the start until a transport had an IP
 * crashed: httpd_server_init: error in listen, errno 112 = EHOSTDOWN, because
 * listen() on a freshly-joined Wi-Fi STA netif fails.  See the wiki.)
 */
static httpd_handle_t start_flasher_httpd(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true; /* keep serving long-running /logs fetches */
    /*
     * Default max_uri_handlers is only 8.  The flasher relay registers 7 of its
     * own handlers here, the camera_server adds /api/v1/cameras* on Korvo, and
     * the network_provisioning SoftAP scheme registers ~5 endpoints
     * (/session, /prov/scan, /prov/config, /prov/ctrl, version) onto the SAME
     * shared server (see the &s_httpd glue in transport_selection_task). 8 is
     * far too few -> ESP_ERR_HTTPD_HANDLERS_FULL -> prov aborts.  Bump it with
     * headroom so all three coexist on one port-80 listener.  The /system
     * self-update API (system_update.c) adds 5 more; 32 keeps headroom.
     */
    config.max_uri_handlers = 32;
    /* Enable custom URI matching so the /api/v1/flash/{job_id}/progress
     * endpoint (opaque job id) can be matched alongside the exact handlers. */
    config.uri_match_fn = progress_uri_match;

    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &config));
    /* Remember the handle so the feature-gated camera_server component can
     * register its /api/v1/cameras* handlers on the same server. */
    s_httpd = server;

    static const httpd_uri_t logs = {
        .uri = "/logs", .method = HTTP_GET, .handler = httpd_handler_logs,
    };
    static const httpd_uri_t c3logs = {
        .uri = "/c3logs", .method = HTTP_GET, .handler = httpd_handler_c3logs,
    };
    static const httpd_uri_t index = {
        .uri = "/", .method = HTTP_GET, .handler = httpd_handler_index,
    };
    static const httpd_uri_t devices = {
        .uri = "/api/v1/devices", .method = HTTP_GET, .handler = httpd_handler_devices,
    };
    /* Same URI as the GET handler, but POST updates the runtime identity. */
    static const httpd_uri_t devices_update = {
        .uri = "/api/v1/devices", .method = HTTP_POST, .handler = httpd_handler_devices_update,
    };
    static const httpd_uri_t upload = {
        .uri = "/api/v1/flash/upload", .method = HTTP_POST, .handler = httpd_handler_upload,
    };
    static const httpd_uri_t submit = {
        .uri = "/api/v1/flash", .method = HTTP_POST, .handler = httpd_handler_submit,
    };
    static const httpd_uri_t progress = {
        .uri = "/api/v1/flash/*/progress", .method = HTTP_GET,
        .handler = httpd_handler_progress, .is_websocket = true,
        .ws_post_handshake_cb = progress_post_handshake_cb,   /* stream w/o a client frame */
    };
    static const httpd_uri_t snap = {
        .uri = "/api/v1/devices/snap", .method = HTTP_POST,
        .handler = httpd_handler_snap,
    };
    /* Restart the espbrew-target attached to this espbrew-node. */
    static const httpd_uri_t target_reset = {
        .uri = "/api/v1/target/reset", .method = HTTP_POST,
        .handler = httpd_handler_target_reset,
    };
    /* Generic alias for the target-console log stream.  /c3logs is kept for
     * backward compatibility (espbrew + existing tooling); /targetlogs is the
     * chip-neutral name.  Both serve the same handler. */
    static const httpd_uri_t targetlogs = {
        .uri = "/targetlogs", .method = HTTP_GET, .handler = httpd_handler_c3logs,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &index));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &logs));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &c3logs));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &targetlogs));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &devices));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &devices_update));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &upload));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &submit));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &progress));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &snap));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &target_reset));

    ESP_LOGI(TAG, "HTTP server up on port %d", config.server_port);
    return server;
}

/*
 * Register an extra URI handler on the running flasher HTTP server.
 *
 * Used by the feature-gated camera_server component to add its
 * /api/v1/cameras and /api/v1/cameras/capture endpoints to the SAME
 * esp_http_server instance that serves the flasher relay, so a single server
 * (bound to INADDR_ANY) serves every board regardless of transport.  Safe to
 * call once, after flasher_net_init() has started the server.  No-op (with a
 * warning) if called before the server exists.
 */
void flasher_net_register_uri_handler(const httpd_uri_t *uri)
{
    if (uri == NULL) {
        return;
    }
    if (s_httpd == NULL) {
        ESP_LOGE(TAG, "register_uri_handler: httpd not started yet");
        return;
    }
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_httpd, uri));
    ESP_LOGI(TAG, "registered extra handler %s", uri->uri);
}

/* ─── espbrew cluster API: helpers ──────────────────────────────────────── */

/* Find `needle` in `haystack[0..haylen]`; returns an into-haystack pointer or
 * NULL.  Used to parse the multipart/form-data body. */
static const uint8_t *memsearch(const uint8_t *haystack, size_t haylen,
                                const uint8_t *needle, size_t nlen)
{
    if (nlen == 0 || haystack == NULL || haylen < nlen) {
        return NULL;
    }
    for (size_t i = 0; i + nlen <= haylen; ++i) {
        if (memcmp(haystack + i, needle, nlen) == 0) {
            return haystack + i;
        }
    }
    return NULL;
}

/* Exact-URI match fallback for the custom progress matcher below. */
static bool uri_exact_match(const char *ref, const char *uri, size_t len)
{
    return strlen(ref) == len && strncmp(ref, uri, len) == 0;
}

/*
 * Custom URI matcher.  The espbrew progress endpoint is
 * `/api/v1/flash/{job_id}/progress` where `{job_id}` is an opaque id, so the
 * built-in exact matcher cannot match it.  We match that one template here and
 * fall back to exact matching for every other registered URI.
 */
/* Match `/api/v1/flash/{job_id}/progress` (or the `/system`-prefixed twin used
 * by the board self-update API) against an incoming URI.  `{job_id}` is an
 * opaque [0-9a-z_] token. */
static bool progress_uri_match_typed(const char *uri, size_t len,
                                     const char *pfx, size_t pfxlen,
                                     const char *trail, size_t traillen)
{
    if (len <= pfxlen + traillen) {
        return false;   /* need at least one job-id char */
    }
    if (strncmp(uri, pfx, pfxlen) != 0) {
        return false;
    }
    if (strncmp(uri + len - traillen, trail, traillen) != 0) {
        return false;
    }
    const size_t joblen = len - pfxlen - traillen;
    for (size_t i = 0; i < joblen; ++i) {
        char c = uri[pfxlen + i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || c == '_')) {
            return false;
        }
    }
    return true;
}

static bool progress_uri_match(const char *reference_uri, const char *uri, size_t len)
{
    static const char kTrail[] = "/progress";
    if (strcmp(reference_uri, "/api/v1/flash/*/progress") == 0) {
        return progress_uri_match_typed(uri, len, "/api/v1/flash/", 14,
                                        kTrail, sizeof(kTrail) - 1);
    }
    if (strcmp(reference_uri, "/system/api/v1/flash/*/progress") == 0) {
        return progress_uri_match_typed(uri, len, "/system/api/v1/flash/", 21,
                                        kTrail, sizeof(kTrail) - 1);
    }
    return uri_exact_match(reference_uri, uri, len);
}

/* Read the whole request body into a PSRAM buffer (NUL-terminated). */
uint8_t *flasher_net_read_body(httpd_req_t *r, size_t *out_len)
{
    size_t clen = r->content_len;
    uint8_t *body = malloc(clen + 1);
    if (body == NULL) {
        return NULL;
    }
    size_t total = 0;
    while (total < clen) {
        ssize_t n = httpd_req_recv(r, (char *)(body + total), clen - total);
        if (n <= 0) {
            break;
        }
        total += (size_t)n;
    }
    body[total] = 0;
    *out_len = total;
    return body;
}

/* Minimal JSON helpers: pull a string / uint / bool value out of a request body.
 * These are deliberately loose (no full parse) — the espbrew payloads are
 * small and well-formed. */
static const char *json_after_key(const char *body, const char *key)
{
    char pat[64];
    int pn = snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(body, pat);
    if (p == NULL) {
        return NULL;
    }
    p += pn;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ':') {
        ++p;
    }
    return p;
}

void flasher_net_json_get_str(const char *body, const char *key, char *out, size_t out_sz)
{
    out[0] = 0;
    const char *p = json_after_key(body, key);
    if (p == NULL || *p != '"') {
        return;
    }
    ++p;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < out_sz) {
        if (*p == '\\' && i + 2 < out_sz) {
            char n = p[1];
            if (n == '"')      { out[i++] = '"';   p += 2; continue; }
            if (n == '\\')     { out[i++] = '\\';  p += 2; continue; }
            if (n == 'n')      { out[i++] = '\n';  p += 2; continue; }
            if (n == 'r')      { out[i++] = '\r';  p += 2; continue; }
            if (n == 't')      { out[i++] = '\t';  p += 2; continue; }
            out[i++] = *p++;
            continue;
        }
        out[i++] = *p++;
    }
    out[i] = 0;
}

static uint32_t json_get_u32(const char *body, const char *key, uint32_t def)
{
    const char *p = json_after_key(body, key);
    if (p == NULL || (*p != '-' && (*p < '0' || *p > '9'))) {
        return def;
    }
    return (uint32_t)strtoul(p, NULL, 10);
}

static bool json_get_bool(const char *body, const char *key, bool def)
{
    const char *p = json_after_key(body, key);
    if (p == NULL) {
        return def;
    }
    return (strncmp(p, "true", 4) == 0);
}

/*
 * fd-based WS send helpers.  The progress-stream task runs OUTSIDE the httpd
 * task, so it has no httpd_req_t — only the socket fd.  esp_http_server has
 * already performed the RFC-6455 handshake (is_websocket == true) by the time
 * we get here.  Transfers are queued into the httpd task via httpd_queue_work()
 * (see ws_async_send_fn) because esp_http_server only allows transmitting on a
 * WS socket from its own task context.
 */
/*
 * Async WS-transfer work item.  esp_http_server only permits transmitting on a
 * WS socket from inside its own task, so a payload handed to it must outlive the
 * httpd_queue_work() call — we keep it inside this struct and free it once the
 * transfer has actually run.
 */
typedef struct {
    httpd_handle_t hd;
    int            fd;
    httpd_ws_frame_t pkt;
} ws_async_send_arg_t;

/* Runs inside the httpd task (queued via httpd_queue_work).  This is the
 * supported way to transmit on a WS socket from outside that task — the
 * alternative (calling httpd_ws_send_frame_async directly from another task)
 * races on session state. */
static void ws_async_send_fn(void *arg)
{
    ws_async_send_arg_t *a = arg;
    (void)httpd_ws_send_frame_async(a->hd, a->fd, &a->pkt);
    free(a->pkt.payload);
    free(a);
}

/* Send a WS TEXT frame over an explicit (handle, fd), from outside the httpd
 * task.  Queued into the httpd task so the transfer runs in its own context. */
esp_err_t flasher_net_ws_send_text(httpd_handle_t hd, int fd, const char *json)
{
    ws_async_send_arg_t *a = malloc(sizeof(*a));
    if (a == NULL) {
        return ESP_ERR_NO_MEM;
    }
    a->hd  = hd;
    a->fd  = fd;
    memset(&a->pkt, 0, sizeof(a->pkt));
    a->pkt.final = true;
    a->pkt.type  = HTTPD_WS_TYPE_TEXT;
    a->pkt.len   = strlen(json);
    a->pkt.payload = malloc(a->pkt.len ? a->pkt.len : 1);
    if (a->pkt.payload == NULL) {
        free(a);
        return ESP_ERR_NO_MEM;
    }
    memcpy(a->pkt.payload, json, a->pkt.len);
    return httpd_queue_work(hd, ws_async_send_fn, a);
}

/* Send a WebSocket CLOSE frame over an explicit (handle, fd). */
void flasher_net_ws_close(httpd_handle_t hd, int fd)
{
    ws_async_send_arg_t *a = malloc(sizeof(*a));
    if (a == NULL) {
        return;
    }
    a->hd  = hd;
    a->fd  = fd;
    memset(&a->pkt, 0, sizeof(a->pkt));
    a->pkt.type = HTTPD_WS_TYPE_CLOSE;
    (void)httpd_queue_work(hd, ws_async_send_fn, a);
}

/* ─── espbrew cluster API: HTTP handlers ────────────────────────────────── */

/* Render a small fixed set of strings as a comma-joined JSON fragment, e.g.
 * "\"lab\",\"usb\"" — NO surrounding brackets (the caller's format string
 * supplies the [ ]).  An empty set yields "".  Writes into the caller-provided
 * buffer `out` (bounded by out_sz).  Caller-provided rather than a shared
 * static so a handler can render tags AND aliases independently in one
 * snprintf (a single static buffer made the two calls clobber each other). */
static void devices_json_str_array(char set[][DEV_TAG_MAX], int count,
                                   char *out, size_t out_sz)
{
    if (out == NULL || out_sz == 0) {
        return;
    }
    out[0] = 0;
    size_t o = 0;
    int n = count < DEV_TAGS_MAX ? count : DEV_TAGS_MAX;
    for (int i = 0; i < n; ++i) {
        char elem[DEV_TAG_MAX + 2]; /* "\"value\"" */
        int en = snprintf(elem, sizeof(elem), "\"%s\"", set[i]);
        if (en <= 0) {
            continue;
        }
        size_t need = (size_t)en + (i > 0 ? 1 : 0); /* element + optional comma */
        if (o + need + 1 > out_sz) {
            break; /* no room for this element (and the NUL) */
        }
        if (i > 0) {
            out[o++] = ',';
        }
        memcpy(out + o, elem, (size_t)en);
        o += (size_t)en;
        out[o] = 0;
    }
}

/*
 * GET /api/v1/devices — advertise the relayed target so the espbrew client can
 * select it.  The client filters on status=="available" and uses `path` as the
 * selector in the subsequent flash request.
 *
 * The advertised identity (node_id, device_id, chip_type, board_model, vid/pid,
 * tags, aliases) is the RUNTIME identity from device_identity.c: seeded from the
 * CONFIG_ESPBREW_* Kconfig defaults at boot, overridable at runtime via
 * POST /api/v1/devices, and persisted to NVS.  The flash relay itself
 * auto-detects the target chip at runtime, so these fields are only for espbrew
 * client-side selection/display, never for the flash path. */
esp_err_t flasher_net_build_devices_json(char *out, size_t cap)
{
    device_identity_t id;
    device_identity_get(&id);

    char tags_frag[DEV_TAGS_MAX * (DEV_TAG_MAX + 4)];
    char alib_frag[DEV_TAGS_MAX * (DEV_TAG_MAX + 4)];
    devices_json_str_array(id.tags,    id.tag_count,   tags_frag, sizeof(tags_frag));
    devices_json_str_array(id.aliases, id.alias_count, alib_frag, sizeof(alib_frag));

    /* The running app's version/date (esp_app_desc_t) so espbrew can tell
     * whether an update is needed and confirm a new one landed. */
    const esp_app_desc_t *app = esp_app_get_description();

    /* Whether a target board is currently enumerated on the USB host port
     * (only when the app registered the detect hook — otherwise the field
     * is omitted, keeping the JSON backward compatible). */
    char tc_buf[32];
    const char *tc_frag = "";
    if (s_target_detect_hook != NULL) {
        snprintf(tc_buf, sizeof(tc_buf), ",\"target_connected\":%s",
                 s_target_detect_hook() ? "true" : "false");
        tc_frag = tc_buf;
    }

    int n = snprintf(out, cap,
        "[{\"device_id\":\"%s\",\"path\":\"%s\","
        "\"real_path\":\"%s\",\"vid\":\"%s\","
        "\"pid\":\"%s\",\"status\":\"available\","
        "\"connected\":true,\"node_id\":\"%s\","
        "\"chip_type\":\"%s\",\"board_model\":\"%s\","
        "\"tags\":[%s],\"aliases\":[%s],\"reserved_by\":\"\","
        "\"firmware_version\":\"%s\",\"app_date\":\"%s\"%s}]",
        id.device_id,
        id.path,
        id.path,
        id.vid,
        id.pid,
        id.node_id,
        id.chip_type,
        id.board_model,
        tags_frag,
        alib_frag,
        app->version,
        app->date,
        tc_frag);
    if (n < 0 || (size_t)n >= cap) {
        return ESP_ERR_INVALID_SIZE;
    }
    return ESP_OK;
}

static esp_err_t httpd_handler_devices(httpd_req_t *r)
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

/*
 * POST /api/v1/devices — update the runtime device identity.  Body is JSON; any
 * subset of the following fields is accepted and applied:
 *
 *   device_id, path, vid, pid, node_id, chip_type, board_model  (JSON strings)
 *   tags[], aliases[]                                            (JSON arrays)
 *
 * A present "tags"/"aliases" array replaces the set wholesale (so "tags":[]
 * clears them); absent keys leave their field unchanged.  The result is
 * persisted to NVS so it survives a reboot.  Returns {"ok":true} on success or
 * a 400/500 error string. */
static esp_err_t httpd_handler_devices_update(httpd_req_t *r)
{
    char ctype[256];
    if (httpd_req_get_hdr_value_str(r, "Content-Type", ctype, sizeof(ctype)) != ESP_OK) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "missing content-type");
    }

    size_t clen = 0;
    uint8_t *body = flasher_net_read_body(r, &clen);
    if (body == NULL) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    }

    esp_err_t err = device_identity_update_from_json(body, clen);
    free(body);

    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    if (err != ESP_OK) {
        char resp[128];
        int rn = snprintf(resp, sizeof(resp),
                          "{\"ok\":false,\"error\":\"0x%X\"}", (unsigned)err);
        httpd_resp_sendstr(r, rn > 0 ? resp : "{\"ok\":false}");
        return err;
    }

    device_identity_t id;
    device_identity_get(&id);
    char tags_frag[DEV_TAGS_MAX * (DEV_TAG_MAX + 4)];
    devices_json_str_array(id.tags, id.tag_count, tags_frag, sizeof(tags_frag));
    char resp[400];
    int rn = snprintf(resp, sizeof(resp),
        "{\"ok\":true,\"node_id\":\"%s\",\"chip_type\":\"%s\","
        "\"board_model\":\"%s\",\"tags\":[%s]}",
        id.node_id, id.chip_type, id.board_model,
        tags_frag);
    httpd_resp_sendstr(r, rn > 0 ? resp : "{\"ok\":true}");
    return ESP_OK;
}

/* Stage the multipart 'firmware' part of an upload request in PSRAM.
 *
 * Shared by POST /api/v1/flash/upload (target flashing) and
 * POST /system/api/v1/flash/upload (board self-update) — both stage into the
 * SAME s_uploads table, so the OTA submit handler can look the image up with
 * flasher_net_flash_get_upload().
 *
 * @return ESP_OK on success (*file_id_out / *size_out filled),
 *         ESP_ERR_INVALID_ARG on a malformed request,
 *         ESP_ERR_INVALID_SIZE on a bogus computed size,
 *         ESP_ERR_NO_MEM  on allocation failure. */
esp_err_t flasher_net_upload_stage(httpd_req_t *r, char *file_id_out,
                                   size_t fid_cap, size_t *size_out)
{
    char ctype[256];
    if (httpd_req_get_hdr_value_str(r, "Content-Type", ctype, sizeof(ctype)) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t clen = 0;
    uint8_t *body = flasher_net_read_body(r, &clen);
    if (body == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* Extract the multipart boundary from Content-Type. */
    const char *bpos = strstr(ctype, "boundary=");
    if (bpos == NULL) {
        free(body);
        return ESP_ERR_INVALID_ARG;
    }
    bpos += strlen("boundary=");
    char boundary[128];
    size_t bi = 0;
    while (bpos[bi] && bpos[bi] != ' ' && bpos[bi] != '\r' &&
           bpos[bi] != '\n' && bi + 1 < sizeof(boundary)) {
        boundary[bi] = bpos[bi];
        bi++;
    }
    boundary[bi] = 0;

    /* Firmware bytes run from the end of the part headers (\r\n\r\n) up to the
     * closing delimiter `--boundary--`. */
    const uint8_t *fname = memsearch(body, clen, (const uint8_t *)"filename=", 9);
    if (fname == NULL) {
        free(body);
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t *hend = memsearch(fname, clen - (size_t)(fname - body),
                                    (const uint8_t *)"\r\n\r\n", 4);
    if (hend == NULL) {
        free(body);
        return ESP_ERR_INVALID_ARG;
    }
    hend += 4;

    char closing[140];
    int cn = snprintf(closing, sizeof(closing), "--%s--", boundary);
    if (cn <= 0) {
        free(body);
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t *cpos = memsearch(hend, clen - (size_t)(hend - body),
                                    (const uint8_t *)closing, (size_t)cn);
    if (cpos == NULL) {
        free(body);
        return ESP_ERR_INVALID_ARG;
    }
    size_t end = (size_t)(cpos - body);
    if (end >= 2 && body[end - 2] == '\r' && body[end - 1] == '\n') {
        end -= 2;
    }
    /* fw_size is the byte span from the hend *offset* up to the end offset.
     * NB: `end` is an offset measured from `body`; `hend` is a *pointer*.
     * We must subtract the hend *offset* (hend - body) — never the raw pointer
     * address. Casting the pointer to size_t and subtracting it turns the small
     * offset `end` into a garbage ~4 GB size, so malloc() fails with
     * "out of PSRAM" even though 16 MB is free. */
    size_t hend_off = (size_t)(hend - body);
    size_t fw_size = end - hend_off;

    free(body);
    if (fw_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Sanity guard: a staged size larger than the request body (or larger than
     * the whole PSRAM) means the span was miscomputed. Reject loudly instead of
     * handing a bogus size to malloc()/memcpy(). */
    if (fw_size > clen || fw_size > esp_psram_get_size()) {
        ESP_LOGE(TAG, "upload: bogus fw_size=%u (clen=%u psram=%u)",
                 (unsigned)fw_size, (unsigned)clen, (unsigned)esp_psram_get_size());
        return ESP_ERR_INVALID_SIZE;
    }

    ESP_LOGI(TAG, "upload: clen=%u fw_size=%u free_heap=%u psram_size=%u",
             (unsigned)clen, (unsigned)fw_size,
             (unsigned)esp_get_free_heap_size(),
             (unsigned)esp_psram_get_size());

    /* Stage the image in PSRAM. */
    uint8_t *data = malloc(fw_size);
    if (data == NULL) {
        ESP_LOGE(TAG, "staging malloc(%u) FAILED: free_heap=%u free_psram=%u",
                 (unsigned)fw_size, (unsigned)esp_get_free_heap_size(),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        return ESP_ERR_NO_MEM;
    }
    memcpy(data, hend, fw_size);

    char file_id[JOB_ID_LEN];
    snprintf(file_id, sizeof(file_id), "%08x", (unsigned)(s_job_counter++));

    if (xSemaphoreTake(s_upload_mutex, portMAX_DELAY) == pdTRUE) {
        if (s_upload_count >= MAX_UPLOADS) {
            /* Table full: evict the OLDEST staged image to make room instead of
             * dropping the new one.  Dropping used to surface as "unknown file_id"
             * on submit (the returned file_id was never stored), which broke
             * multi-image /system updates once the 8 slots filled up.  Staged
             * images are consumed in upload order, so the oldest is the safest to
             * evict. */
            if (s_uploads[0].data != NULL) {
                free(s_uploads[0].data);
            }
            for (uint8_t i = 1; i < s_upload_count; i++) {
                s_uploads[i - 1] = s_uploads[i];
            }
            s_upload_count--;
        }
        upload_t *u = &s_uploads[s_upload_count++];
        snprintf(u->file_id, sizeof(u->file_id), "%s", file_id);
        u->data = data;
        u->size = fw_size;
        xSemaphoreGive(s_upload_mutex);
    }

    snprintf(file_id_out, fid_cap, "%s", file_id);
    if (size_out != NULL) {
        *size_out = fw_size;
    }
    return ESP_OK;
}

/* POST /api/v1/flash/upload — stage the multipart 'firmware' part in PSRAM and
 * return {file_id,size}. */
static esp_err_t httpd_handler_upload(httpd_req_t *r)
{
    char file_id[JOB_ID_LEN];
    size_t fw_size = 0;
    esp_err_t err = flasher_net_upload_stage(r, file_id, sizeof(file_id), &fw_size);
    if (err == ESP_ERR_INVALID_ARG) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "bad multipart upload");
    }
    if (err != ESP_OK) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "upload staging failed");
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

/* POST /api/v1/flash — parse the submit JSON and queue a flash job. */
static esp_err_t httpd_handler_submit(httpd_req_t *r)
{
    size_t clen = 0;
    uint8_t *body = flasher_net_read_body(r, &clen);
    if (body == NULL) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    }

    char file_id[JOB_ID_LEN];
    char device_path[128];
    flasher_net_json_get_str((const char *)body, "file_id", file_id, sizeof(file_id));
    flasher_net_json_get_str((const char *)body, "device_path", device_path, sizeof(device_path));
    uint32_t offset = json_get_u32((const char *)body, "offset", 0);
    bool erase = json_get_bool((const char *)body, "erase", false);
    free(body);

    if (file_id[0] == 0) {
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "missing file_id");
    }

    flasher_net_flash_job_t job;
    memset(&job, 0, sizeof(job));
    snprintf(job.file_id, sizeof(job.file_id), "%s", file_id);
    job.offset = offset;
    job.erase = erase;
    snprintf(job.device_path, sizeof(job.device_path),
             "%s", device_path[0] ? device_path : device_identity_path());

    if (xQueueSend(s_job_queue, &job, pdMS_TO_TICKS(10000)) != pdTRUE) {
        httpd_resp_set_status(r, "503 Service Unavailable");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"queue full\"}");
        return ESP_FAIL;
    }

    char job_id[JOB_ID_LEN];
    snprintf(job_id, sizeof(job_id), "job_%08x", (unsigned)(s_job_counter++));

    char resp[320];
    int rn = snprintf(resp, sizeof(resp),
                      "{\"job_id\":\"%s\",\"status\":\"pending\",\"device_path\":\"%s\"}",
                      job_id, job.device_path);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    if (rn > 0) {
        httpd_resp_sendstr(r, resp);
        return ESP_OK;
    }
    return httpd_resp_send_500(r);
}

/*
 * POST /api/v1/target/reset — hardware-reset (restart) the espbrew-target board
 * attached to this espbrew-node's USB host port.
 *
 * Queues a reset job on the flash job queue (the flash worker is the single
 * owner of the USB host port/loader, so the reset is serialised with any flash)
 * and then blocks until the worker signals the result, returning a synchronous
 * ok/error.  Rejected with 409 while a flash job is in progress.
 */
static esp_err_t httpd_handler_target_reset(httpd_req_t *r)
{
    (void)r;

    if (flasher_net_flash_busy()) {
        httpd_resp_set_status(r, "409 Conflict");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"target flash job in progress\"}");
        return ESP_FAIL;
    }
    if (s_reset_group == NULL) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "reset not ready");
    }

    /* Clear any stale completion bit from a previous reset before queueing. */
    xEventGroupClearBits(s_reset_group, RESET_DONE_BIT);

    flasher_net_flash_job_t job;
    memset(&job, 0, sizeof(job));
    job.reset_target = true;
    snprintf(job.device_path, sizeof(job.device_path), "%s", device_identity_path());

    if (xQueueSend(s_job_queue, &job, pdMS_TO_TICKS(10000)) != pdTRUE) {
        httpd_resp_set_status(r, "503 Service Unavailable");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"queue full\"}");
        return ESP_FAIL;
    }

    /* Wait for the flash worker to finish the reset. */
    EventBits_t bits = xEventGroupWaitBits(s_reset_group, RESET_DONE_BIT,
                                           pdTRUE, pdFALSE,
                                           pdMS_TO_TICKS(RESET_RESULT_TIMEOUT_MS));
    if ((bits & RESET_DONE_BIT) == 0) {
        httpd_resp_set_status(r, "504 Gateway Timeout");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        httpd_resp_sendstr(r, "{\"error\":\"target reset timed out\"}");
        return ESP_FAIL;
    }

    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
    if (s_reset_ok) {
        httpd_resp_sendstr(r, "{\"status\":\"ok\",\"message\":\"target reset\"}");
        return ESP_OK;
    }
    httpd_resp_set_status(r, "500 Internal Server Error");
    httpd_resp_sendstr(r, "{\"error\":\"target reset failed (no target connected?)\"}");
    return ESP_FAIL;
}

/*
 * Signal target-reset completion from the flash worker (see flasher_net.h).
 * Stores the result, then raises the bit the HTTP handler is waiting on.
 */
void flasher_net_reset_done(bool ok)
{
    s_reset_ok = ok;
    if (s_reset_group != NULL) {
        xEventGroupSetBits(s_reset_group, RESET_DONE_BIT);
    }
}

/*
 * GET /api/v1/flash/{job_id}/progress — WebSocket progress stream.
 *
 * The handler below is intentionally a no-op.  esp_http_server only invokes a
 * WS handler when the client *sends a frame*, but the espbrew client sends
 * none (it only reads), so this handler never runs — `init` was never sent and
 * the client blocked on its first ReadJSON.  Streaming is instead driven from
 * progress_post_handshake_cb() (spawned during the handshake), so keeping the
 * handler busy would double-stream if a frame ever arrived. */
static esp_err_t httpd_handler_progress(httpd_req_t *r)
{
    (void)r;
    return ESP_OK;
}

/* Arg block handed to the progress-stream task: the httpd handle + socket fd of
 * the connected client, plus the echoed job id. */
typedef struct {
    httpd_handle_t hd;
    int            fd;
    char           job_id[JOB_ID_LEN];
} progress_stream_arg_t;

/*
 * Stream flash progress to the espbrew client until the flash reaches a terminal
 * state (or the ~2-min safety cap).  Driven purely by s_flash_status, so it
 * needs NO client frame to run.  This mirrors the Go leader's goroutine handler
 * (it writes `init` immediately, then streams) — which is why the client,
 * expecting a server-initiated stream, finally receives frames and a clean
 * close.  Runs OUTSIDE the httpd task, so it uses the fd-based ws_*_fd() sends.
 */
static void progress_stream_task(void *arg)
{
    progress_stream_arg_t *a = arg;
    char msg[192];
    char err[128];
    flash_status_t st;
    uint32_t prog = 0;
    const uint32_t MAX_TICKS = 800;   /* ~2 min safety cap at 250 ms/poll */
    uint32_t ticks = 0;
    int closed = 0;
    int n;

    /* Announce the job, then stream progress until a terminal state. */
    n = snprintf(msg, sizeof(msg),
                 "{\"type\":\"init\",\"job_id\":\"%s\",\"progress\":0,\"status\":\"connecting\"}",
                 a->job_id);
    if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
        free(a);
        vTaskDelete(NULL);
    }

    while (ticks < MAX_TICKS) {
        vTaskDelay(pdMS_TO_TICKS(250));
        ++ticks;

        if (xSemaphoreTake(s_flash_mutex, portMAX_DELAY) == pdTRUE) {
            st = s_flash_status;
            prog = s_flash_progress;
            snprintf(err, sizeof(err), "%s", s_flash_error);
            xSemaphoreGive(s_flash_mutex);
        } else {
            continue;
        }

        if (st == FS_COMPLETED) {
            ESP_LOGI(TAG, "progress: job %s done -> sending complete + close to client", a->job_id);
            n = snprintf(msg, sizeof(msg),
                         "{\"type\":\"complete\",\"job_id\":\"%s\",\"progress\":100,\"status\":\"completed\"}",
                         a->job_id);
            if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) {
                ESP_LOGV(TAG, "progress: failed to send complete message");
            }
            flasher_net_ws_close(a->hd, a->fd);
            /* Tear the session down from the httpd task's context so it never
             * blocks reading another frame once we've signalled completion.
             * Without this the client's raw TCP close (gorilla's Conn.Close()
             * sends no WS CLOSE frame) is read as a failed frame header and
             * logs "Failed to read header byte (socket FD invalid)". */
            (void)httpd_sess_trigger_close(a->hd, a->fd);
            closed = 1;
            break;
        }
        if (st == FS_FAILED) {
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

        /* IDLE / CONNECTING / RUNNING: keep streaming progress. */
        const char *status_str = (st == FS_RUNNING) ? "running" : "connecting";
        n = snprintf(msg, sizeof(msg),
                     "{\"type\":\"progress\",\"job_id\":\"%s\",\"progress\":%u,\"status\":\"%s\"}",
                     a->job_id, (unsigned)prog, status_str);
        if (n > 0 && flasher_net_ws_send_text(a->hd, a->fd, msg) != ESP_OK) { break; }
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

/*
 * Post-handshake hook.  esp_http_server invokes the registered WS *handler* only
 * when the client sends a frame (which the espbrew client never does), so here,
 * during the handshake, we capture the socket and spawn progress_stream_task(),
 * which drives progress purely from flash state.  Returns ESP_OK so the
 * handshake proceeds normally.
 */
static esp_err_t progress_post_handshake_cb(httpd_req_t *req)
{
    /* Pull {job_id} out of the request URI for echoing back in messages. */
    char job_id[JOB_ID_LEN];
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

    progress_stream_arg_t *arg = malloc(sizeof(*arg));
    if (arg == NULL) {
        return ESP_OK;   /* no memory to stream; connection is still valid */
    }
    arg->hd = req->handle;
    arg->fd = httpd_req_to_sockfd(req);
    snprintf(arg->job_id, sizeof(arg->job_id), "%s", job_id);

    if (xTaskCreate(progress_stream_task, "prog_stream", 4096, arg,
                    1, NULL) != pdTRUE) {
        free(arg);
    }
    return ESP_OK;
}

/* ─── espbrew cluster API: snap (monitor + capture) ─────────────────────── */
/*
 * POST /api/v1/devices/snap?device_id=<id>
 *
 * Mirrors the espbrew leader's snap: monitor the relayed serial for a fixed
 * duration, extract the esp_lcd_screenshot framebuffer dump from it (PNG), and
 * optionally capture the on-board camera (JPEG).  The client (espbrew-go
 * internal/cluster) decodes:
 *
 *     result.metadata{...}, result.logs[], result.image_base64,
 *     result.framebuffer.framebuffer_base64
 *
 * The httpd handler parses the request, spawns snap_task() which does the
 * (potentially long) monitor+capture and builds the response JSON, then waits
 * on a semaphore before replying.  This mirrors the leader, whose handler also
 * blocks for the whole monitor window.  Only one snap runs at a time.
 */

#define SNAP_MAX_LOG_BYTES  (256 * 1024)  /* cap accumulated serial logs  */
#define SNAP_DRAIN_BUF      (16 * 1024)   /* per-poll ring drain chunk     */
#define SNAP_POLL_MS        50
#define SNAP_BAUD           115200

/* Large, snap-only staging buffers (camera JPEG base64, PNG image, framebuffer
 * base64).  These are too big for the ~488 KB on-chip SRAM, so they live in
 * PSRAM via heap_caps_malloc(MALLOC_CAP_SPIRAM) and are freed at task exit. */
#define SNAP_CAM_B64_SIZE   (200 * 1024)
#define SNAP_PNG_SIZE       (64 * 1024)
#define SNAP_FB_B64_SIZE    (128 * 1024)

/* Allocate a staging buffer, preferring PSRAM; fall back to internal SRAM.
 * Returns NULL if neither pool has room. */
static void *snap_alloc(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    if (p == NULL) {
        p = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    }
    return p;
}

/* Inbound snap request flags, set by the handler and read by the task. */
static int    s_snap_duration = 10;
static bool   s_snap_skip_capture = false;
static bool   s_snap_skip_monitor = false;
static bool   s_snap_framebuffer = false;
static bool   s_snap_skip_flash = false;
static char   s_snap_camera_id[64];

/* Serial drain state (single active snap). */
typedef struct {
    framebuffer_t fb;
    size_t        s_next;   /* ring offset of next byte to consume */
    size_t        log_len;  /* bytes used in log_lines */
    size_t        log_cap;  /* bytes allocated for log_lines */
    char        *log_lines; /* accumulated raw log lines ('\n'-joined) */
    int           log_count;
    char          pending[512];
    size_t        pending_len;
} snap_ctx_t;

/* Response + synchronization handed to snap_task(). */
typedef struct {
    httpd_handle_t  hd;
    int             fd;
    SemaphoreHandle_t done_sem;
    char         *resp;
    size_t        resp_len;
    size_t        resp_cap;
    int           status;   /* 0 = 200, non-zero = http error code */
} snap_state_t;

static snap_ctx_t  *s_snap_ctx = NULL;
static snap_state_t *s_snap_state = NULL;
static char         s_snap_counter;

/* Grow `st->resp` to fit n more bytes, then return a pointer into it. */
static char *snap_grow(snap_state_t *st, size_t n)
{
    if (st->resp_len + n + 1 > st->resp_cap) {
        size_t newcap = st->resp_cap ? st->resp_cap : 8192;
        while (newcap < st->resp_len + n + 1) {
            newcap *= 2;
        }
        char *nb = malloc(newcap);
        if (nb == NULL) {
            return NULL;
        }
        if (st->resp_len > 0) {
            memcpy(nb, st->resp, st->resp_len);
        }
        free(st->resp);
        st->resp = nb;
        st->resp_cap = (int)newcap;
    }
    return st->resp + st->resp_len;
}

/* Append a formatted chunk to the response buffer. Returns 0 on success. */
static int snap_append(snap_state_t *st, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int need = vsnprintf(NULL, 0, fmt, ap);
    va_end(ap);
    if (need < 0) {
        return -1;
    }
    char *p = snap_grow(st, (size_t)need);
    if (p == NULL) {
        return -1;
    }
    va_start(ap, fmt);
    int n = vsnprintf(p, (size_t)need + 1, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return -1;
    }
    st->resp_len += (size_t)n;
    return 0;
}

/* Append a JSON-escaped string literal (with surrounding quotes). */
static void snap_json_str(snap_state_t *st, const char *s, size_t n)
{
    snap_append(st, "\"");
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        switch (c) {
        case '"':  snap_append(st, "\\\""); break;
        case '\\': snap_append(st, "\\\\"); break;
        case '\b': snap_append(st, "\\b");  break;
        case '\f': snap_append(st, "\\f");  break;
        case '\n': snap_append(st, "\\n");  break;
        case '\r': snap_append(st, "\\r");  break;
        case '\t': snap_append(st, "\\t");  break;
        default:
            if (c < 0x20) {
                snap_append(st, "\\u%04x", c);
            } else {
                snap_append(st, "%c", c);
            }
        }
    }
    snap_append(st, "\"");
}

/* RFC3339-ish timestamp anchored at the 1970 epoch using boot time. */
static void snap_timestamp(char *buf, size_t n)
{
    int64_t us = esp_timer_get_time();
    uint64_t sec = (uint64_t)(us / 1000000);
    uint64_t frac = (uint64_t)(us % 1000000);
    snprintf(buf, n, "1970-01-01T%02llu:%02llu:%02llu.%06lluZ",
             (unsigned long long)(sec / 3600),
             (unsigned long long)((sec % 3600) / 60),
             (unsigned long long)(sec % 60),
             frac);
}

/* Append one raw serial line to the accumulated log buffer (byte-capped). */
static void snap_add_log_line(snap_ctx_t *ctx, const char *line)
{
    size_t n = strlen(line);
    if (n == 0) {
        return;
    }
    if (ctx->log_len + n + 1 > (size_t)SNAP_MAX_LOG_BYTES) {
        return;   /* keep the accumulated log bounded */
    }
    if (ctx->log_len + n + 1 > ctx->log_cap) {
        size_t newcap = ctx->log_cap ? ctx->log_cap : 4096;
        while (newcap < ctx->log_len + n + 1) {
            newcap *= 2;
        }
        char *nb = realloc(ctx->log_lines, newcap);
        if (nb == NULL) {
            return;
        }
        ctx->log_lines = nb;
        ctx->log_cap = newcap;
    }
    memcpy(ctx->log_lines + ctx->log_len, line, n);
    ctx->log_len += n;
    ctx->log_lines[ctx->log_len++] = '\n';
    ctx->log_count++;
}

/* Emit the accumulated logs as the result.logs JSON array. */
static void snap_emit_logs(snap_state_t *st, snap_ctx_t *ctx)
{
    snap_append(st, ",\"logs\":[");
    int first = 1;
    size_t i = 0;
    while (i < ctx->log_len) {
        size_t start = i;
        while (i < ctx->log_len && ctx->log_lines[i] != '\n') {
            i++;
        }
        size_t len = (i < ctx->log_len) ? (i - start) : (ctx->log_len - start);
        while (len > 0 && ctx->log_lines[start + len - 1] == '\r') {
            len--;
        }
        if (!first) {
            snap_append(st, ",");
        }
        first = 0;
        char ts[48];
        snap_timestamp(ts, sizeof(ts));
        snap_append(st, "{\"timestamp\":");
        snap_json_str(st, ts, strlen(ts));
        snap_append(st, ",\"message\":");
        snap_json_str(st, ctx->log_lines + start, len);
        snap_append(st, ",\"level\":\"\",\"source\":\"serial\"}");
        if (i < ctx->log_len) {
            i++;
        }
    }
    snap_append(st, "]");
}

/* Process one complete serial line: feed the framebuffer collector, and keep
 * it in the log only if the collector did not consume it. */
static void snap_process_line(snap_ctx_t *ctx);

/*
 * Drain newly-arrived bytes from the C3 relay ring and feed them to the
 * framebuffer collector / log accumulator.  We track the consumed ring offset
 * (`s_next`) so only bytes written since the previous poll are processed; the
 * ring overwrites old data, so we cap to what is still valid.
 */
static void snap_drain(snap_ctx_t *ctx)
{
    size_t head, count;
    if (xSemaphoreTake(s_c3_mutex, 0) == pdTRUE) {
        head = s_c3_head;
        count = s_c3_count;
        xSemaphoreGive(s_c3_mutex);
    } else {
        return;
    }

    size_t new_count;
    if (head >= ctx->s_next) {
        new_count = head - ctx->s_next;
    } else {
        new_count = LOG_RING_SIZE - ctx->s_next + head;
    }
    if (new_count > count) {
        new_count = count;   /* fell behind: take what is still valid */
    }
    if (new_count == 0) {
        return;
    }

    size_t to_read = new_count;
    if (to_read > SNAP_DRAIN_BUF) {
        to_read = SNAP_DRAIN_BUF;
    }

    uint8_t *tmp = (uint8_t *)snap_alloc((size_t)SNAP_DRAIN_BUF);
    if (tmp == NULL) {
        return;   /* out of memory: retry on next poll */
    }
    size_t off = ctx->s_next;
    size_t first = (off + to_read <= LOG_RING_SIZE) ? to_read
                                                    : (LOG_RING_SIZE - off);
    memcpy(tmp, s_c3_ring + off, first);
    if (to_read > first) {
        memcpy(tmp + first, s_c3_ring, to_read - first);
    }

    for (size_t i = 0; i < to_read; i++) {
        char ch = (char)tmp[i];
        if (ch == '\n') {
            ctx->pending[ctx->pending_len] = 0;
            snap_process_line(ctx);
            ctx->pending_len = 0;
        } else if (ctx->pending_len < sizeof(ctx->pending) - 1) {
            ctx->pending[ctx->pending_len++] = ch;
        }
    }
    /* Advance only what we actually consumed; the remainder is retried next
     * poll (bounded, since the ring writes far slower than we drain). */
    ctx->s_next = (ctx->s_next + to_read) % LOG_RING_SIZE;
    free(tmp);
}

/* Process one complete serial line: feed the framebuffer collector, and keep
 * it in the log only if the collector did not consume it. */
static void snap_process_line(snap_ctx_t *ctx)
{
    char line[512];
    size_t n = ctx->pending_len;
    while (n > 0 && (ctx->pending[n - 1] == '\r' || ctx->pending[n - 1] == '\n')) {
        n--;
    }
    if (n >= sizeof(line)) {
        n = sizeof(line) - 1;
    }
    memcpy(line, ctx->pending, n);
    line[n] = 0;

    if (!framebuffer_feed(&ctx->fb, line)) {
        snap_add_log_line(ctx, line);
    }
}

/*
 * Snap worker task.  Monitors the relayed serial, extracts the framebuffer,
 * optionally captures the camera, then builds the espbrew snap response into
 * `st->resp` and signals `st->done_sem`.  Runs outside the httpd task.
 */
static void snap_task(void *arg)
{
    snap_state_t *st = (snap_state_t *)arg;
    snap_ctx_t ctx;
    framebuffer_new(&ctx.fb);
    ctx.s_next = 0;
    ctx.log_len = 0;
    ctx.log_cap = 0;
    ctx.log_lines = NULL;
    ctx.log_count = 0;
    ctx.pending_len = 0;
    s_snap_ctx = &ctx;

    uint64_t t0 = esp_timer_get_time();
    int total_ms = s_snap_duration * 1000;

    if (!s_snap_skip_monitor) {
        /* Poll the relay ring until the monitor window elapses. */
        int elapsed_ms = 0;
        while (elapsed_ms < total_ms) {
            snap_drain(&ctx);
            vTaskDelay(pdMS_TO_TICKS(SNAP_POLL_MS));
            elapsed_ms += SNAP_POLL_MS;
        }
        /* Final drain so the tail of the window is included. */
        snap_drain(&ctx);
    }

    /* Framebuffer (requires the serial we just monitored). */
    int fb_w = 0, fb_h = 0, fb_png_size = 0;
    uint8_t *png_buf = NULL;
    uint8_t *png_ptr = NULL;

    png_buf = (uint8_t *)snap_alloc(SNAP_PNG_SIZE);
    if (s_snap_framebuffer && !s_snap_skip_monitor &&
        ctx.fb.state == FB_STATE_DONE) {
        size_t png_size = framebuffer_png(&ctx.fb, png_buf, SNAP_PNG_SIZE);
        if (png_size > 0) {
            png_ptr = png_buf;
            fb_png_size = (int)png_size;
            fb_w = ctx.fb.width;
            fb_h = ctx.fb.height;
        }
    }

    /* Camera capture (JPEG, base64). */
    char *cam_buf = NULL;
    size_t cam_b64_len = 0;
    bool capture_ok = false;

    cam_buf = (char *)snap_alloc(SNAP_CAM_B64_SIZE);
    if (!s_snap_skip_capture) {
        if (cam_buf != NULL &&
            camera_server_capture_b64(cam_buf, SNAP_CAM_B64_SIZE, 75)) {
            cam_b64_len = strlen(cam_buf);
            capture_ok = true;
        }
    }

    uint64_t dur_ms = (esp_timer_get_time() - t0) / 1000;

    char snap_id[32];
    snprintf(snap_id, sizeof(snap_id), "snap_%08x",
             (unsigned)((esp_timer_get_time() ^ (++s_snap_counter)) &
                        0xffffffff));

    /* result.metadata */
    snap_append(st, "{\"metadata\":{");
    snap_append(st, "\"snap_id\":");
    snap_json_str(st, snap_id, strlen(snap_id));
    snap_append(st, ",\"timestamp\":");
    {
        char ts[48];
        snap_timestamp(ts, sizeof(ts));
        snap_json_str(st, ts, strlen(ts));
    }
    snap_append(st, ",\"duration_ms\":%llu", (unsigned long long)dur_ms);
    snap_append(st, ",\"device_path\":\"%s\"", device_identity_path());
    snap_append(st, ",\"flash_enabled\":false");
    snap_append(st, ",\"flash_skipped\":%s",
                s_snap_skip_flash ? "true" : "false");
    snap_append(st, ",\"monitor_enabled\":%s",
                !s_snap_skip_monitor ? "true" : "false");
    snap_append(st, ",\"monitor_baud\":%d", SNAP_BAUD);
    snap_append(st, ",\"log_entry_count\":%d", ctx.log_count);
    snap_append(st, ",\"capture_enabled\":%s", capture_ok ? "true" : "false");
    snap_append(st, ",\"camera_id\":");
    snap_json_str(st, s_snap_camera_id, strlen(s_snap_camera_id));
    snap_append(st, ",\"image_format\":%s",
                capture_ok ? "\"jpeg\"" : "null");
    snap_append(st, ",\"image_size\":%d", capture_ok ? (int)cam_b64_len : 0);
    snap_append(st, ",\"framebuffer_width\":%d", fb_w);
    snap_append(st, ",\"framebuffer_height\":%d", fb_h);
    snap_append(st, ",\"framebuffer_fourcc\":%s",
                fb_png_size ? "\"RGBL\"" : "null");
    snap_append(st, ",\"framebuffer_png_size\":%d", fb_png_size);
    snap_append(st, ",\"status\":\"success\"}");

    /* result.logs */
    snap_emit_logs(st, &ctx);

    /* result.image_base64 */
    if (capture_ok) {
        snap_append(st, ",\"image_base64\":");
        snap_json_str(st, cam_buf, cam_b64_len);
    }

    /* result.framebuffer */
    if (png_ptr != NULL) {
        char *fb_b64 = NULL;
        size_t fb_b64_len = 0;
        fb_b64 = (char *)snap_alloc(SNAP_FB_B64_SIZE);
        if (fb_b64 != NULL) {
            fb_b64_len = fb_b64_encode(png_ptr, (size_t)fb_png_size,
                                       fb_b64, SNAP_FB_B64_SIZE);
        }
        if (fb_b64_len == 0) {
            st->status = 500;
        } else {
            snap_append(st, ",\"framebuffer\":{");
            snap_append(st, "\"width\":%d,\"height\":%d,\"fourcc\":\"RGBL\"",
                        fb_w, fb_h);
            snap_append(st, ",\"png_size\":%d", fb_png_size);
            snap_append(st, ",\"framebuffer_base64\":");
            snap_json_str(st, fb_b64, fb_b64_len);
            snap_append(st, "}");
        }
        free(fb_b64);
    }

    snap_append(st, "}");   /* close result */

    framebuffer_free(&ctx.fb);
    free(png_buf);
    free(cam_buf);
    free(ctx.log_lines);
    s_snap_ctx = NULL;

    if (st->done_sem != NULL) {
        xSemaphoreGive(st->done_sem);
    }
    vTaskDelete(NULL);
}

/* POST /api/v1/devices/snap — parse the request, kick off snap_task(), and
 * wait for it before replying.  See the block comment above. */
static esp_err_t httpd_handler_snap(httpd_req_t *r)
{
    size_t clen = 0;
    uint8_t *body = flasher_net_read_body(r, &clen);
    if (body == NULL) {
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }

    /* Reset the shared request state, then parse the inbound JSON. */
    s_snap_duration = (int)json_get_u32((const char *)body, "duration", 10);
    if (s_snap_duration <= 0) {
        s_snap_duration = 10;
    }
    s_snap_skip_capture   = !json_get_bool((const char *)body, "skip_capture", false);
    s_snap_skip_monitor   = json_get_bool((const char *)body, "skip_monitor", false);
    s_snap_framebuffer    = json_get_bool((const char *)body, "framebuffer", false);
    s_snap_skip_flash     = json_get_bool((const char *)body, "skip_flash", true);
    flasher_net_json_get_str((const char *)body, "camera_id", s_snap_camera_id,
                 sizeof(s_snap_camera_id));

    uint64_t wait_ms = (uint64_t)s_snap_duration * 1000 + 15000;

    snap_state_t *st = calloc(1, sizeof(*st));
    if (st == NULL) {
        free(body);
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }
    st->done_sem = xSemaphoreCreateBinary();
    if (st->done_sem == NULL) {
        free(st);
        free(body);
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }
    /* Binary semaphore starts "not given"; the task gives it when done. */
    s_snap_state = st;

    if (xTaskCreate(snap_task, "snap", 16384, st, 8, NULL) != pdTRUE) {
        vSemaphoreDelete(st->done_sem);
        free(st);
        free(body);
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "cannot start snap task");
    }
    free(body);

    /* Wait for the worker (bounded by the monitor window + margin). */
    if (xSemaphoreTake(st->done_sem, pdMS_TO_TICKS((size_t)wait_ms)) != pdTRUE) {
        vSemaphoreDelete(st->done_sem);
        free(st);
        httpd_resp_set_status(r, "504 Gateway Timeout");
        httpd_resp_set_type(r, "application/json");
        httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");
        return httpd_resp_sendstr(r, "{\"error\":\"snap timed out\"}");
    }

    /* A non-zero st->status means the worker hit an internal error. */
    if (st->status != 0) {
        char status[32];
        snprintf(status, sizeof(status), "%d", st->status);
        httpd_resp_set_status(r, status);
    }
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*");

    esp_err_t ret = httpd_resp_sendstr(r, st->resp ? st->resp : "{}");
    free(st->resp);
    vSemaphoreDelete(st->done_sem);
    free(st);
    return ret;
}

/* ─── espbrew cluster API: public API (state + queue) ───────────────────── */

void flasher_net_flash_set_state(uint32_t progress, const char *error)
{
    if (s_flash_mutex == NULL) {
        return;
    }
    if (progress > 100) {
        progress = 100;
    }
    if (xSemaphoreTake(s_flash_mutex, portMAX_DELAY) == pdTRUE) {
        s_flash_progress = progress;
        if (error != NULL && *error != 0) {
            snprintf(s_flash_error, sizeof(s_flash_error), "%s", error);
            s_flash_status = FS_FAILED;
        } else if (progress > 0) {
            /* Mid-flash progress: the job is running.  Completion is signalled
             * EXPLICITLY via flasher_net_flash_complete() once the write loop,
             * flash_finish and the port teardown are all done, so a phase that
             * legitimately reaches 100% (notably the ERASE step) is never
             * mistaken for job completion and never closes the connection early. */
            s_flash_status = FS_RUNNING;
        } else {
            s_flash_status = FS_CONNECTING;
        }
        xSemaphoreGive(s_flash_mutex);
    }
}

/*
 * Signal that the flash job has FULLY completed: the write loop finished,
 * flash_finish returned, and the port has been torn down.  The progress
 * WebSocket relays this as the terminal `complete` message and closes the
 * connection.  Kept separate from flasher_net_flash_set_state() so that any
 * 100% progress reported mid-flash (the erase step reaches 100% before the
 * write begins) cannot prematurely close the progress connection.
 */
void flasher_net_flash_complete(void)
{
    if (s_flash_mutex == NULL) {
        return;
    }
    if (xSemaphoreTake(s_flash_mutex, portMAX_DELAY) == pdTRUE) {
        s_flash_status = FS_COMPLETED;
        xSemaphoreGive(s_flash_mutex);
    }
}

bool flasher_net_flash_busy(void)
{
    if (s_flash_mutex == NULL) {
        return false;
    }
    bool busy;
    if (xSemaphoreTake(s_flash_mutex, portMAX_DELAY) == pdTRUE) {
        busy = (s_flash_status == FS_CONNECTING || s_flash_status == FS_RUNNING);
        xSemaphoreGive(s_flash_mutex);
    } else {
        busy = false;
    }
    return busy;
}

const uint8_t *flasher_net_flash_get_upload(const char *file_id, size_t *size)
{
    if (file_id == NULL || size == NULL) {
        return NULL;
    }
    *size = 0;
    if (xSemaphoreTake(s_upload_mutex, portMAX_DELAY) == pdTRUE) {
        for (uint8_t i = 0; i < s_upload_count; ++i) {
            if (strcmp(s_uploads[i].file_id, file_id) == 0) {
                *size = s_uploads[i].size;
                xSemaphoreGive(s_upload_mutex);
                return s_uploads[i].data;
            }
        }
        xSemaphoreGive(s_upload_mutex);
    }
    return NULL;
}

esp_err_t flasher_net_flash_next_job(flasher_net_flash_job_t *job)
{
    return flasher_net_flash_next_job_timeout(job, portMAX_DELAY);
}

/*
 * Timeout variant of flasher_net_flash_next_job().  Returns ESP_ERR_TIMEOUT if
 * no job arrives within `timeout` ticks.  The flash worker uses this to detect
 * end-of-session: once the job queue has been quiet for that long the espbrew
 * client has submitted every partition, so the worker resets the target once
 * and closes the flash session (see flash_worker in main/main.c).
 */
esp_err_t flasher_net_flash_next_job_timeout(flasher_net_flash_job_t *job, TickType_t timeout)
{
    if (job == NULL || s_job_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xQueueReceive(s_job_queue, job, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

/* ─── public API ─────────────────────────────────────────────────────────── */
void flasher_net_c3log_write(const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    if (xSemaphoreTake(s_c3_mutex, portMAX_DELAY) == pdTRUE) {
        ring_append(s_c3_ring, &s_c3_head, &s_c3_count, buf, len);
        xSemaphoreGive(s_c3_mutex);
    }
}

void flasher_net_c3log_reset(void)
{
    s_c3_head = 0;
    s_c3_count = 0;
}

/*
 * Application-provided capture hook.  Defined here so the esp-serial-flasher
 * CDC-ACM port can reference it via an extern without depending on this
 * component at compile time.  flasher_net_init() installs the real writer.
 */
void (*esp_c3log_capture_hook)(const uint8_t *, size_t) = NULL;

static void c3log_capture(const uint8_t *data, size_t len)
{
    flasher_net_c3log_write(data, len);
}

void flasher_net_c3log_set_capture_hook(void (*hook)(const uint8_t *data, size_t len))
{
    esp_c3log_capture_hook = hook;
}

/*
 * Optional application hook fired once the Ethernet DHCP lease is obtained
 * (see the IP_EVENT_ETH_GOT_IP handler).  Used, for example, to flip the
 * onboard status LED to "operational".  The variable itself is declared up top
 * (see TAG) so the ETH event handler can reference it.
 */
void flasher_net_register_target_detect_hook(bool (*hook)(void))
{
    s_target_detect_hook = hook;
}

void flasher_net_register_ip_hook(void (*hook)(void))
{
    s_ip_hook = hook;
}

/*
 * Build the provisioning service name.  For both transports this is what the
 * phone app discovers: the BLE device name advertised during provisioning, and
 * the SoftAP access-point SSID.  It starts with the "PROV_" prefix the ESP
 * provisioning app expects when scanning for the board, then the last three MAC
 * bytes so several boards on a bench each get a distinct name, e.g.
 * "PROV_1A2B3C".
 */
static void get_prov_service_name(char *name, size_t max)
{
    uint8_t mac[6] = {0};
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        snprintf(name, max, "PROV_%02X%02X%02X", mac[3], mac[4], mac[5]);
    } else {
        snprintf(name, max, "PROV-prov");
    }
}

/*
 * Bring up the Wi-Fi stack used by the fallback transport: the STA netif (to
 * join the provisioned AP) and, for the SoftAP transport, the AP netif (which
 * owns the SoftAP DHCP server that hands the provisioning phone its address —
 * see the note below).  We do NOT call esp_wifi_start() here; the
 * transport-selection task starts Wi-Fi once it has decided which path to take.
 *
 * The AP netif is created unconditionally because it is harmless for the BLE
 * path (which ignores it) and dormant in pure STA mode, but it is REQUIRED for
 * SoftAP: the network_provisioning SoftAP scheme only calls
 * esp_wifi_set_mode(WIFI_MODE_APSTA) + esp_wifi_set_config(WIFI_IF_AP); it never
 * starts the DHCP server, which the esp-netif layer starts only for a netif
 * carrying the ESP_NETIF_DHCP_SERVER flag (set by esp_netif_create_default_wifi_ap).
 * Omitting the AP netif made phones associate but get no lease (fixed 2026-12-02).
 */
static void flasher_net_wifi_init(void)
{
    /* STA netif: join a stored AP when already provisioned. */
    esp_netif_create_default_wifi_sta();

    /*
     * AP netif: REQUIRED for SoftAP provisioning.  The network_provisioning
     * SoftAP scheme brings up the access point, but the SoftAP DHCP server
     * that hands the phone an address is bound to the AP netif.  Without it
     * the AP comes up (phones can associate) yet hands out no lease, so the
     * provisioning app never gets an address and gives up.  Harmless for the
     * BLE path, and dormant while the device is in pure STA mode.
     */
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));
    ESP_LOGI(TAG, "Wi-Fi stack initialised (STA)");
}

/*
 * Called once a transport has an IP.  Moves the status LED to operational green
 * and fires the application IP hook.  The flasher HTTP server is started once,
 * at boot, in flasher_net_init() (see below) — NOT here — because esp_http_server
 * binds to INADDR_ANY (all interfaces) and listening on a freshly-joined Wi-Fi
 * netif fails with EHOSTDOWN.  The espbrew endpoints therefore come online
 * regardless of which transport wins, before the transport is even selected.
 */
static void transport_up(void)
{
    ESP_LOGI(TAG, "transport up");
    led_state_set(LED_STATE_OPERATIONAL);
    if (s_ip_hook != NULL) {
        s_ip_hook();
    }
}

/*
 * Transport-selection task.  The board's single entry to "get online":
 *
 *   1. Wait up to ETH_LINK_TIMEOUT_MS for an Ethernet link.  If it arrives, the
 *      board behaves exactly as before (Ethernet -> DHCP -> HTTP -> flash).
 *   2. Otherwise pick Wi-Fi:
 *        - already provisioned (creds in NVS) -> join the stored AP, or
 *        - not provisioned                     -> provisioning mode, with the
 *              status LED alternating red/blue to tell the operator to
 *              supply credentials via the phone app (phone stays on its own
 *              Wi-Fi network while provisioning happens over the selected
 *              transport: BLE or SoftAP).
 *   3. On IP obtained from whichever path, bring the flasher HTTP server online
 *      (transport_up) and fire the IP hook.
 *
 * The first transport to come up is sticky; we never hot-swap transports, which
 * keeps a single active IP and avoids netif churn.
 */
static void transport_selection_task(void *arg)
{
    (void)arg;

#if defined(CONFIG_FEA_TRANSPORT_ETH)
    /* Prefer Ethernet: wait for its link within the timeout window. */
    int bits = xEventGroupWaitBits(s_transport_group, TRANSPORT_ETH_CONNECTED,
                                   pdTRUE, pdFALSE, pdMS_TO_TICKS(ETH_LINK_TIMEOUT_MS));
    if (bits & TRANSPORT_ETH_CONNECTED) {
        ESP_LOGI(TAG, "Ethernet link up; using Ethernet transport");
        transport_up();
        /* Bootstrap task: nothing else to do once a transport is up.  We must
         * not return here (FreeRTOS aborts a task that does), so delete
         * ourselves and free the stack. */
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "No Ethernet link; falling back to Wi-Fi");
#else
    /* Korvo has no Ethernet (CONFIG_FEA_TRANSPORT_ETH=n): skip straight to the
     * Wi-Fi / provisioning transport. */
    (void)TRANSPORT_ETH_CONNECTED;
    (void)ETH_LINK_TIMEOUT_MS;
    (void)s_transport_group;
    ESP_LOGI(TAG, "No Ethernet on this board; using Wi-Fi transport");
#endif

    /* Wi-Fi path: join stored creds if provisioned, else enter provisioning. */
    bool provisioned = false;
    esp_err_t ret = network_prov_mgr_is_wifi_provisioned(&provisioned);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "is_wifi_provisioned failed (%s); assuming unprovisioned",
                 esp_err_to_name(ret));
        provisioned = false;
    }

    if (provisioned) {
        ESP_LOGI(TAG, "Wi-Fi already provisioned; joining stored AP");
        /* The manager is not needed when already provisioned: release its
         * resources and run pure STA. */
        network_prov_mgr_deinit();
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        /* NB: no esp_wifi_connect() here — the WIFI_EVENT_STA_START handler
         * owns the connect, avoiding a double-connect ESP_ERR_WIFI_CONN abort. */
    } else {
#if defined(CONFIG_FEA_BLE_PROVISIONING)
        ESP_LOGI(TAG, "Not provisioned; entering BLE provisioning mode");
#else
        ESP_LOGI(TAG, "Not provisioned; entering SoftAP provisioning mode");
#endif
        /* Tell the operator the board can be provisioned: red <=> blue. */
        led_state_set(LED_STATE_PROVISION);

        char device_name[32];
        get_prov_service_name(device_name, sizeof(device_name));

        /* SECURITY_1: X25519 key exchange + AES-CTR + a proof-of-possession
         * (the pop string below).  It stops neighbours from eavesdropping the
         * password or injecting their own creds during provisioning. */
        const char *pop = "s31";

        /* Tell the WIFI_EVENT handler that the manager now owns the STA, so it
         * stops calling esp_wifi_connect() (which would abort on ESP_ERR_WIFI_SSID). */
        s_prov_running = true;

        /* The main flasher HTTP relay already owns port 80 — it was started once
         * at boot in start_flasher_httpd() and its handle is held in s_httpd —
         * and esp_http_server cannot run two listeners on the same port.  On the
         * Ethernet coreboard this provisioning path is normally never reached,
         * but the ethernet-less Korvo-1 board enters SoftAP provisioning on every
         * boot, so the network_provisioning SoftAP scheme would try to open a
         * SECOND port-80 listener and fail (that ESP_FAIL was aborting here).
         * Hand it the existing flasher httpd handle so its provisioning endpoints
         * (/session, /prov/…) register on the SAME server instead — no second
         * listener, no port clash.  The BLE scheme ignores this (it uses GATT,
         * not HTTP).  This API must be called before
         * network_prov_mgr_start_provisioning(). */
#if !defined(CONFIG_FEA_BLE_PROVISIONING)
        if (s_httpd != NULL) {
            /*
             * The network_provisioning SoftAP scheme registers its /session,
             * /prov/... endpoints via protocomm_httpd. protocomm_httpd_start()
             * runs in the ext_handle_provided path here, which sets
             *     pc->priv = config->data.handle;
             * but protocomm_httpd_add_endpoint() DEREFERENCES pc->priv:
             *     httpd_handle_t *server = (httpd_handle_t *) pc_httpd->priv;
             *     httpd_register_uri_handler(*server, ...);
             * so pc->priv MUST be a pointer-to-slot whose contents are the
             * actual handle. Passing the handle value directly makes the
             * dereference read 8 bytes at address s_httpd -> garbage handle
             * (0x5 here) -> "Load address misaligned" panic. Hence &s_httpd.
             */
            network_prov_scheme_softap_set_httpd_handle(&s_httpd);
        }
#endif

        /* Bring up the provisioning transport (BLE GATT or SoftAP HTTP,
         * selected by CONFIG_FEA_BLE_PROVISIONING).  The transport host stack
         * is brought up automatically by the manager once we get here, so no
         * explicit esp_bt / esp_wifi start is required during provisioning. */
        ESP_ERROR_CHECK(network_prov_mgr_start_provisioning(
            NETWORK_PROV_SECURITY_1, (const void *)pop, device_name, NULL));
    }

    /* Block until the STA transport has an IP (either the joined AP or the
     * freshly-provisioned one). */
    xEventGroupWaitBits(s_transport_group, TRANSPORT_STA_CONNECTED,
                        pdTRUE, pdFALSE, portMAX_DELAY);
    transport_up();
    /* Bootstrap task: delete ourselves once the transport is up (see the
     * Ethernet branch above). */
    vTaskDelete(NULL);
}

esp_err_t flasher_net_init(void)
{
    /* Runtime device identity: seed from Kconfig defaults + NVS overlay, before
     * the HTTP server serves /api/v1/devices.  NVS is initialised in app_main
     * before this call, so the NVS-backed overlay loads cleanly. */
    ESP_LOGI(TAG, "diag: loading device identity");
    ESP_ERROR_CHECK(device_identity_init());

    /* Ring-buffer locks. */
    ESP_LOGI(TAG, "diag: creating log mutexes");
    s_s31_mutex = xSemaphoreCreateMutex();
    s_c3_mutex = xSemaphoreCreateMutex();
    if (s_s31_mutex == NULL || s_c3_mutex == NULL) {
        ESP_LOGE(TAG, "failed to create log mutexes");
        if (s_s31_mutex) vSemaphoreDelete(s_s31_mutex);
        if (s_c3_mutex) vSemaphoreDelete(s_c3_mutex);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "diag: log mutexes created");

    /* Cluster flash API: firmware-storage lock, job queue, flash state. */
    ESP_LOGI(TAG, "diag: creating cluster state");
    s_upload_mutex = xSemaphoreCreateMutex();
    s_flash_mutex = xSemaphoreCreateMutex();
    s_job_queue = xQueueCreate(JOB_QUEUE_LEN, sizeof(flasher_net_flash_job_t));
    if (s_upload_mutex == NULL || s_flash_mutex == NULL || s_job_queue == NULL) {
        ESP_LOGE(TAG, "failed to create cluster state");
        if (s_upload_mutex) vSemaphoreDelete(s_upload_mutex);
        if (s_flash_mutex) vSemaphoreDelete(s_flash_mutex);
        return ESP_FAIL;
    }
    s_upload_count = 0;
    s_job_counter = 0;

    /* Target-reset completion signalling (POST /api/v1/target/reset). */
    s_reset_group = xEventGroupCreate();
    if (s_reset_group == NULL) {
        ESP_LOGE(TAG, "failed to create reset event group");
        return ESP_FAIL;
    }
    s_flash_status = FS_IDLE;
    s_flash_progress = 0;
    s_flash_error[0] = 0;

    /* 1. esp_log -> ring buffer. */
    esp_log_set_vprintf(log_vprintf);
    ESP_LOGI(TAG, "diag: esp_log vprintf installed");

    /* 2. TCP/IP stack + event loop. */
    ESP_LOGI(TAG, "diag: esp_netif_init");
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_LOGI(TAG, "diag: esp_event_loop_create_default");
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* 2b. Flasher HTTP relay, started ONCE at boot.  esp_http_server binds to
     * INADDR_ANY (every interface), so it serves the espbrew REST API (/logs,
     * /c3logs, flash endpoints) regardless of which transport later wins.  It
     * MUST be started here, before any netif comes up: listening on a
     * freshly-joined Wi-Fi STA netif fails with EHOSTDOWN (see the transport_up
     * comment).  This is the original always-on web server, kept over the
     * deferred design. */
    start_flasher_httpd();

#if defined(CONFIG_FEA_TRANSPORT_ETH)
    /* 3. Ethernet driver. */
    ESP_LOGI(TAG, "diag: eth_init entry");
    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(eth_init(&eth_handle));

    /* 4. Attach to the TCP/IP stack. */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);
    if (eth_netif == NULL) {
        ESP_LOGE(TAG, "esp_netif_new failed");
        return ESP_FAIL;
    }
    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(eth_handle);
    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, glue));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                                      eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                                      eth_event_handler, NULL));

    /* 5. Start DHCP + link. */
    ESP_ERROR_CHECK(esp_eth_start(eth_handle));
#else
    /* Korvo has no Ethernet (CONFIG_FEA_TRANSPORT_ETH=n): the transport-
     * selection task goes straight to the Wi-Fi / provisioning path, so there
     * is nothing to bring up here. */
    ESP_LOGI(TAG, "Ethernet disabled (CONFIG_FEA_TRANSPORT_ETH=n); skipping EMAC");
#endif

    /* 6. Wi-Fi fallback transport + provisioning manager.  The HTTP relay
     * server was already started once, at boot, in step 2b (esp_http_server
     * binds INADDR_ANY, so it serves on whichever interface later comes up).
     * The SoftAP scheme needs the AP netif created in
     * flasher_net_wifi_init() (it owns the SoftAP DHCP server that gives the
     * phone its address); the BLE scheme ignores it.  Either transport is
     * transport-agnostic protocomm under the hood. */
    s_transport_group = xEventGroupCreate();
    if (s_transport_group == NULL) {
        ESP_LOGE(TAG, "failed to create transport event group");
        return ESP_FAIL;
    }

    flasher_net_wifi_init();

#if defined(CONFIG_FEA_BLE_PROVISIONING)
    /* BLE provisioning scheme (transport-agnostic protocomm under the hood).
     * The BLE host is initialised automatically by the manager (via
     * protocomm_ble -> simple_ble) the first time provisioning starts.
     *
     * We let the scheme own the BLE lifecycle via
     * NETWORK_PROV_SCHEME_BLE_EVENT_HANDLER_FREE_BTDM (it releases classic BT
     * at init and the whole BLE stack at deinit) and handle the
     * NETWORK_PROV_EVENT events in wifi_event_handler().  The two protocomm
     * BLE events are routed to the same handler so provisioning progress and
     * security-session changes are logged. */
    network_prov_mgr_config_t prov_config = {
        .scheme = network_prov_scheme_ble,
        .scheme_event_handler = NETWORK_PROV_SCHEME_BLE_EVENT_HANDLER_FREE_BTDM,
    };
#else
    /* SoftAP provisioning scheme (transport-agnostic protocomm under the hood).
     * The manager brings up a SoftAP access point and starts an embedded HTTP
     * server; no BT host is required.  This is the default transport. */
    network_prov_mgr_config_t prov_config = {
        .scheme = network_prov_scheme_softap,
        .scheme_event_handler = NETWORK_PROV_EVENT_HANDLER_NONE,
    };
#endif
    ESP_ERROR_CHECK(network_prov_mgr_init(prov_config));
    ESP_ERROR_CHECK(esp_event_handler_register(NETWORK_PROV_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
#if defined(CONFIG_FEA_BLE_PROVISIONING)
    ESP_ERROR_CHECK(esp_event_handler_register(PROTOCOMM_TRANSPORT_BLE_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(PROTOCOMM_SECURITY_SESSION_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
#endif

    /* 7. Relay the CDC-ACM inbound stream (C3 console) to /c3logs. */
    flasher_net_c3log_set_capture_hook(c3log_capture);

    /* 8. Transport-selection task: prefer Ethernet, else Wi-Fi (join or
     * provision).  Created last so all the stacks above are ready. */
    if (pdTRUE != xTaskCreate(transport_selection_task, "transport_sel", 6144,
                              NULL, 8, NULL)) {
        ESP_LOGE(TAG, "failed to create transport-selection task");
        return ESP_FAIL;
    }

#if defined(CONFIG_FEA_BLE_PROVISIONING)
    ESP_LOGI(TAG, "cluster-comms up (eth + wifi + BLE provisioning; HTTP up at boot)");
#else
    ESP_LOGI(TAG, "cluster-comms up (eth + wifi + SoftAP provisioning; HTTP up at boot)");
#endif
    return ESP_OK;
}
