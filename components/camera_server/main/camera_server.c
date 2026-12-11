/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * On-board DVP camera server for the ESP32-S31 Korvo-1 board.
 *
 * This is the espbrew "camera server" role, mirroring the flasher-relay
 * pattern: it registers extra URI handlers on the SAME esp_http_server that
 * flasher_net() already started, so one server serves the flash API *and* the
 * camera API regardless of transport.
 *
 *   GET  /api/v1/cameras            -> JSON list of cameras
 *   POST /api/v1/cameras/capture    -> JSON {path,data(64),format,width,height,size}
 *
 * Camera stack (self-contained, all esp32s31-capable, NO managed components):
 *   - capture : esp_driver_cam DVP controller  (SOC_LCDCAM_CAM_SUPPORTED = 1)
 *   - encode  : esp_driver_jpeg                (SOC_JPEG_ENCODE_SUPPORTED = 1)
 *
 * The managed espressif/esp_camera + espressif/esp_video components reject the
 * esp32s31 target in the component resolver, so this component drives the low
 * level drivers directly.  The sensor bring-up follows the same ordering the
 * board-pack uses: XCLK settle -> SCCB init -> (optional soft reset) ->
 * auto-detect sensor.
 *
 * SENSOR: the esp32-s31-korvo-1 board ships with EITHER an OV3660 (0x3C) or an
 * SC101IOT (0x68) — the silkscreen "OV3660" is misleading; the unit in hand is
 * the SC101IOT.  sensor_probe() therefore auto-detects: it probes OV3660 (0x3C)
 * first, then falls back to SC101IOT (0x68).  The init table + soft-reset /
 * stream-start registers are selected per sensor at runtime.
 *
 * WRITE PATH: the two sensors use different SCCB transfer formats.  sensor_write_reg()
 * selects OV3660's 16-bit [hi][lo][val] 3-byte transfer, or SC101IOT's I2C
 * PAGING MODE (latch the high byte via 0xF0, then 2-byte [lo][val]).
 *
 * NOTE: the SC101IOT table is the authoritative esp_cam_sensor
 * 640x480 YUV422 (UYVY) 15fps sequence (it sets reg 0x79 = UYVY).  The board
 * ships the SC101IOT (0x68), which emits UYVY; the OV3660 fallback path stays
 * YUYV.  Bring-up + on-demand capture are validated on a real Korvo-1 board.
 */

#include "sdkconfig.h"
#if CONFIG_FEA_CAMERA

#include <string.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_check.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_cache.h"        /* esp_cache_msync: flush PSRAM writes back to the CPU cache */
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_dvp.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_encode.h"

#include "camera_server.h"
#include "flasher_net.h"

static const char *TAG = "camera_server";

static esp_err_t httpd_handler_cameras(httpd_req_t *r);
static esp_err_t httpd_handler_capture(httpd_req_t *r);

/* ------------------------------------------------------------------ */
/* Korvo-1 DVP pinmap (the esp32s31 branch of esp_driver_cam's test    */
/* board header — the source of truth for this board's camera pins).   */
/* ------------------------------------------------------------------ */
#define CAM_SCCB_SDA_GPIO  GPIO_NUM_0    /* shared SCCB with GT1151 + ES8389   */
#define CAM_SCCB_SCL_GPIO  GPIO_NUM_1
/* Korvo-1 wires NO reset or PWDN pin to the sensor (BSP_CAMERA_RST = GPIO_NUM_NC,
 * pwdn = -1); the sensor is reset in software over SCCB (0x3103 bit0, see
 * sensor_bringup).  The DVP config below therefore carries no reset/pwdn field. */
#define CAM_XCLK_GPIO      GPIO_NUM_55
#define CAM_PCLK_GPIO      GPIO_NUM_54
#define CAM_VSYNC_GPIO     GPIO_NUM_56
#define CAM_DE_GPIO        GPIO_NUM_57
static const gpio_num_t CAM_DIO[8] = {
    GPIO_NUM_46, GPIO_NUM_47, GPIO_NUM_48, GPIO_NUM_49,
    GPIO_NUM_50, GPIO_NUM_51, GPIO_NUM_52, GPIO_NUM_53,
};

#define CAM_W         640
#define CAM_H         480
#define CAM_XCLK_HZ   20000000u
/* YUV422 (YUYV/UYVY interleaved) is 2 bytes per pixel, so a frame is W*H*2 bytes. */
#define CAM_FRAME_BYTES (CAM_W * CAM_H * 2)

/* Sensor SCCB 7-bit addresses. */
#define CAM_ADDR_OV3660     0x3C
#define CAM_ADDR_SC101IOT   0x68
/* OV3660 system-control / soft-reset register (0x3008), reset bit 0x82. */
#define OV3660_RESET_REG    0x3008
#define OV3660_RESET_VALUE  0x82

/* JPEG quality used when the client does not ask for a specific one. */
#define CAM_DEFAULT_QUALITY  50

/* ------------------------------------------------------------------ */
/* Global state                                                        */
/* ------------------------------------------------------------------ */
static esp_cam_ctlr_handle_t    s_cam;
static i2c_master_bus_handle_t  s_i2c_bus;
static i2c_master_dev_handle_t  s_i2c_dev;
static size_t                   s_frame_size;
/*
 * DVP capture uses the driver's interrupt/callback model (NOT the blocking
 * esp_cam_ctlr_receive(), which the DVP controller does not implement — it
 * always returns ESP_ERR_NOT_SUPPORTED).  The DMA writes into two alternating
 * buffers; on_get_new_trans hands the controller the next slot, and
 * on_trans_finished is signalled from the ISR with the just-finished buffer.
 * The task encodes whichever buffer is not currently being filled, so the two
 * never clobber each other.
 */
static uint8_t *s_cam_bufs[2];   /* double-buffered DVP capture buffers (PSRAM+DMA) */
static volatile uint8_t *s_finished_buf;  /* finished buffer handed to the task by the ISR */
static volatile size_t   s_finished_size;
static jpeg_encoder_handle_t    s_jpeg;
static uint8_t                 *s_jpeg_out;   /* encoder output (PSRAM)          */
static size_t                   s_jpeg_out_size;
static uint8_t                 *s_last_jpeg;  /* copy of the latest JPEG (CPU)   */
static size_t                   s_last_jpeg_len;
static bool                     s_started;
static SemaphoreHandle_t        s_new_frame;  /* given by the ISR for each finished frame */
static bool                     s_capture_requested;  /* set by the handler; the task encodes one frame when set */
static SemaphoreHandle_t        s_capture_done;   /* given by the task after it encodes a requested frame */
static int                      s_sensor_addr;
static int                      s_sensor_is_ov3660;
/* SC101IOT I2C page currently latched via register 0xF0 (0xFF = unknown, forces
 * a latch on the first write).  Ignored on the OV3660 path. */
static int                      s_cur_page = 0xFF;
static int                      s_requested_quality = CAM_DEFAULT_QUALITY;

/* ------------------------------------------------------------------ */
/* Tiny base64 encoder (no managed dependency).  Output is NUL-free,   */
/* padded, and fits in the caller-provided buffer.                     */
/* ------------------------------------------------------------------ */
static const char b64_tbl[65] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static size_t b64_encode(const uint8_t *in, size_t in_len, char *out, size_t out_cap)
{
    size_t need = 4 * ((in_len + 2) / 3);
    if (out_cap < need + 1) {
        return 0;
    }
    size_t o = 0;
    size_t i = 0;
    while (i + 2 < in_len) {
        uint32_t n = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
        out[o++] = b64_tbl[(n >> 18) & 63];
        out[o++] = b64_tbl[(n >> 12) & 63];
        out[o++] = b64_tbl[(n >> 6) & 63];
        out[o++] = b64_tbl[n & 63];
        i += 3;
    }
    if (i < in_len) {
        uint32_t n = (uint32_t)in[i] << 16;
        if (i + 1 < in_len) {
            n |= (uint32_t)in[i + 1] << 8;
        }
        out[o++] = b64_tbl[(n >> 18) & 63];
        out[o++] = b64_tbl[(n >> 12) & 63];
        out[o++] = (i + 1 < in_len) ? b64_tbl[(n >> 6) & 63] : '=';
        out[o++] = '=';
    }
    out[o] = '\0';
    return o;
}

/* ------------------------------------------------------------------ */
/* Minimal JSON request parsing (mirrors flasher_net's hand-rolled     */
/* helpers — no cJSON dependency).                                     */
/* ------------------------------------------------------------------ */
static bool json_find(const char *body, const char *key, const char **val, size_t *len)
{
    const char *p = strstr(body, key);
    if (!p) {
        return false;
    }
    p += strlen(key);
    while (*p && *p != ':' && *p != '"') {
        p++;
    }
    if (*p != ':') {
        return false;
    }
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
        p++;
    }
    if (*p == '"') {
        p++;
        *val = p;
        while (*p && *p != '"') {
            p++;
        }
        *len = (size_t)(p - *val);
        return true;
    }
    /* numeric / literal */
    *val = p;
    while (*p && *p != ',' && *p != '}' && *p != ' ' && *p != '\t') {
        p++;
    }
    *len = (size_t)(p - *val);
    return true;
}

/* ------------------------------------------------------------------ */
/* SCCB / sensor bring-up                                              */
/* ------------------------------------------------------------------ */

/*
 * Write a single register over SCCB.  The transfer format depends on the
 * detected sensor:
 *
 *   - OV3660 : 16-bit register address, 3-byte transfer  [hi][lo][val].
 *   - SC101IOT: I2C PAGING MODE.  The high byte of the 16-bit address is latched
 *               via register 0xF0 first, then the low byte + value are written
 *               as a 2-byte transfer  [lo][val].  (The board-pack calls this
 *               "paging 8-bit SCCB".)  We only re-latch the page when it changes.
 *
 * Returns the transfer status; a NACK (writing the wrong sensor) is tolerated
 * by callers, so the OV3660 bring-up path is not aborted by an SC101IOT.
 */
static esp_err_t sensor_write_reg(uint16_t reg, uint8_t val)
{
    if (s_sensor_is_ov3660) {
        uint8_t buf[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, val };
        esp_err_t r = i2c_master_transmit(s_i2c_dev, buf, sizeof(buf), 100);
        if (r != ESP_OK) {
            ESP_LOGV(TAG, "sccb 0x%04x=0x%02x NACK", reg, val);
        }
        return r;
    }

    /* SC101IOT — I2C paging mode. */
    uint8_t reg_hi = (uint8_t)(reg >> 8);
    if (reg_hi != (uint8_t)s_cur_page) {
        uint8_t pg[2] = { 0xF0, reg_hi };
        esp_err_t r = i2c_master_transmit(s_i2c_dev, pg, sizeof(pg), 100);
        if (r != ESP_OK) {
            ESP_LOGV(TAG, "sccb page 0x%02x NACK", reg_hi);
            return r;
        }
        s_cur_page = reg_hi;
    }
    uint8_t lv[2] = { (uint8_t)reg, val };
    esp_err_t r = i2c_master_transmit(s_i2c_dev, lv, sizeof(lv), 100);
    if (r != ESP_OK) {
        ESP_LOGV(TAG, "sccb 0x%04x=0x%02x NACK", reg, val);
    }
    return r;
}

/*
 * Read-modify-write a bit-field over SCCB, matching esp_cam_sensor's
 * sc101iot_write_reg_bits_a16v8() (used for the SC101IOT soft-reset and
 * stream-enable) and the OV3660 bit-set convention.  It reads the current
 * register, sets the [offset, offset+length) bits to `value`, then writes the
 * whole byte back via sensor_write_reg().
 *
 * A plain sensor_write_reg(reg, 1) would clobber the register's other bits; the
 * soft-reset (0x3103) and stream (0x3100) registers keep meaningful values in
 * the remaining bits, so the RMW is required.
 */
static esp_err_t sensor_write_reg_bits(uint16_t reg, uint8_t offset,
        uint8_t length, uint8_t value)
{
    uint8_t cur = 0;
    esp_err_t r;

    if (s_sensor_is_ov3660) {
        /* OV3660: 16-bit addr (2-byte write) then read 1 byte back. */
        uint8_t addr[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
        uint8_t rd[1];
        r = i2c_master_transmit_receive(s_i2c_dev, addr, sizeof(addr), rd, sizeof(rd), 100);
        if (r != ESP_OK) {
            return r;
        }
        cur = rd[0];
    } else {
        /* SC101IOT paging: latch 0xF0+hi, then reg_lo acts as the read pointer. */
        uint8_t reg_hi = (uint8_t)(reg >> 8);
        if (reg_hi != (uint8_t)s_cur_page) {
            uint8_t pg[2] = { 0xF0, reg_hi };
            r = i2c_master_transmit(s_i2c_dev, pg, sizeof(pg), 100);
            if (r != ESP_OK) {
                return r;
            }
            s_cur_page = reg_hi;
        }
        uint8_t reg_lo = (uint8_t)reg;
        uint8_t rd[1];
        r = i2c_master_transmit_receive(s_i2c_dev, &reg_lo, 1, rd, sizeof(rd), 100);
        if (r != ESP_OK) {
            return r;
        }
        cur = rd[0];
    }

    uint8_t mask = (uint8_t)(((1u << length) - 1u) << offset);
    uint8_t nv = (uint8_t)((cur & ~mask) | (((uint32_t)value << offset) & mask));
    return sensor_write_reg(reg, nv);
}

/*
 * Apply a register table.  Each entry is a {reg, val} pair; the actual SCCB
 * transfer is delegated to sensor_write_reg(), which picks the right format
 * (OV3660 3-byte vs SC101IOT paging) based on the detected sensor.
 */
static esp_err_t sensor_write_tbl(const uint16_t tbl[][2], size_t n)
{
    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < n; i++) {
        ret = sensor_write_reg(tbl[i][0], tbl[i][1]);
        if (ret != ESP_OK) {
            break;
        }
    }
    return ret;
}

/*
 * OV3660 initialisation — the standard esp-camera sequence that configures the
 * OV3660 for 640x480 YUV422 (YUYV) output.  The Korvo-1 board ships the
 * SC101IOT, so this fallback path is only exercised on an OV3660 variant; if a
 * captured image is corrupted on such a board, check this table first.
 */
static const uint16_t ov3660_init[][2] = {
    {0x11, 0x05},
    {0x3008, 0x78},
    {0x300a, 0x00},
    {0x3000, 0x11},
    {0x3001, 0x01},
    {0x300c, 0x84},
    {0x300e, 0x71},
    {0x3101, 0x03},
    {0x3106, 0x03},
    {0x3600, 0x36},
    {0x3601, 0x0e},
    {0x3602, 0x22},
    {0x3630, 0x27},
    {0x3631, 0x1e},
    {0x3632, 0x0c},
    {0x3634, 0x3c},
    {0x3660, 0xb8},
    {0x3661, 0x70},
    {0x3670, 0x12},
    {0x3671, 0x02},
    {0x3672, 0x2a},
    {0x3673, 0x01},
    {0x3704, 0x52},
    {0x3706, 0x82},
    {0x370b, 0x40},
    {0x3730, 0x20},
    {0x3792, 0x80},
    {0x3793, 0x20},
    {0x3a10, 0x23},
    {0x3a14, 0x00},
    {0x3a16, 0x03},
    {0x3a1e, 0x03},
    {0x3a20, 0x0b},
    {0x3a21, 0x28},
    {0x3b00, 0x00},
    {0x3b01, 0x04},
    {0x3b02, 0x00},
    {0x3b03, 0x22},
    {0x3b04, 0x00},
    {0x3b05, 0x2a},
    {0x3b06, 0x00},
    {0x3b07, 0x16},
    {0x3b08, 0x00},
    {0x3b09, 0x04},
    {0x3b0a, 0x00},
    {0x3b0b, 0x22},
    {0x3b0c, 0x00},
    {0x3b0d, 0x2a},
    {0x3b0e, 0x00},
    {0x3b0f, 0x16},
    {0x3c01, 0x04},
    {0x3c03, 0x14},
    {0x3c07, 0x02},
    {0x3c08, 0x01},
    {0x3c09, 0x0a},
    {0x4001, 0x08},
    {0x4004, 0x01},
    {0x4300, 0x11},
    {0x4301, 0x20},
    {0x4302, 0x20},
    {0x4501, 0x3c},
    {0x4520, 0x03},
    {0x4530, 0x20},
    {0x4538, 0x06},
    {0x4561, 0x00},
    {0x4600, 0x22},
    {0x4601, 0x22},
    {0x4602, 0x22},
    {0x4701, 0x0b},
    {0x4740, 0x0a},
    {0x4741, 0x20},
    {0x47a0, 0x10},
    {0x4837, 0x00},
    {0x4838, 0x18},
    {0x5f03, 0x00},
    {0x3406, 0x11},
    {0x3407, 0x11},
    {0x3651, 0x47},
    {0x3652, 0x02},
    {0x3750, 0x11},
    {0x3751, 0x22},
    {0x3752, 0x0a},
    {0x3758, 0x09},
    {0x375f, 0x1c},
    {0x3902, 0x14},
    {0x3903, 0x14},
    {0x3900, 0x08},
    {0x3901, 0x0b},
    {0x3905, 0x06},
    {0x3906, 0x06},
    {0x3907, 0x0c},
    {0x3909, 0x02},
    {0x390a, 0x03},
    {0x390b, 0x2a},
    {0x390c, 0x2a},
    {0x390d, 0x03},
    {0x390f, 0x07},
    {0x3911, 0x01},
    {0x3912, 0x01},
    {0x3980, 0x28},
    {0x3981, 0x80},
    {0x3982, 0x18},
    {0x3983, 0x18},
    {0x3984, 0x18},
    {0x3985, 0x18},
    {0x3986, 0x04},
    {0x3987, 0x04},
    {0x3989, 0x02},
    {0x398a, 0x02},
    {0x398b, 0x22},
    {0x398c, 0x22},
    {0x398d, 0x22},
    {0x398f, 0x22},
    {0x3990, 0x1a},
    {0x3991, 0x1a},
    {0x3993, 0x08},
    {0x3994, 0x04},
    {0x3995, 0x0a},
    {0x3996, 0x0a},
    {0x3998, 0x1a},
    {0x3999, 0x1a},
    {0x399b, 0x08},
    {0x399c, 0x04},
    {0x399d, 0x0a},
    {0x399f, 0x0a},
    {0x39a0, 0x30},
    {0x39a1, 0x30},
    {0x39a3, 0x18},
    {0x39a4, 0x18},
    {0x39a5, 0x1a},
    {0x39a6, 0x1a},
    {0x39a8, 0x36},
    {0x39a9, 0x36},
    {0x39aa, 0x08},
    {0x39ab, 0x04},
    {0x39ac, 0x0a},
    {0x39ad, 0x0a},
    {0x3d00, 0xc0},
    {0x3d01, 0x18},
    {0x3d07, 0x08},
    {0x3d08, 0x30},
    {0x3f01, 0x0a},
    {0xafd0, 0x44},
    {0xafd1, 0x40},
    {0xafd2, 0x60},
    {0xafd3, 0x20},
    {0xafd4, 0x08},
    {0xafd5, 0x00},
    {0xafd6, 0x00},
    {0xafd7, 0x00},
    {0xafd8, 0x00},
    {0xafd9, 0x00},
    {0xafda, 0x08},
    {0xafdb, 0x00},
    {0xafdc, 0x00},
    {0xafdd, 0x00},
    {0xafde, 0x00},
    {0xafdf, 0x00},
    {0x382e, 0x15},
    {0x3840, 0x01},
    {0x3841, 0x80},
    {0x3842, 0x01},
    {0x3843, 0x3f},
    {0x3844, 0x00},
    {0x3845, 0x7f},
    {0x3846, 0x01},
    {0x3847, 0xbf},
    {0x3848, 0x01},
    {0x3849, 0x3f},
    {0x384a, 0x00},
    {0x384b, 0x7f},
    {0x384c, 0x00},
    {0x384d, 0x40},
    {0x384f, 0x00},
    {0x3853, 0x00},
    {0x3855, 0x00},
    {0x3857, 0x01},
    {0x3859, 0x01},
    {0x3863, 0x12},
    {0x3864, 0x02},
    {0x3865, 0x20},
    {0x3866, 0x20},
    {0x3872, 0x01},
    {0x3873, 0x01},
    {0x3874, 0x01},
    {0x3875, 0x01},
    {0x3876, 0x20},
    {0x3877, 0x20},
    {0x3908, 0x02},
    {0x3909, 0x1a},
    {0x390a, 0x02},
    {0x390b, 0x1a},
    {0x390c, 0x0a},
    {0x390d, 0x0a},
    {0x390e, 0x11},
    {0x390f, 0x11},
    {0x3988, 0x01},
    {0x398b, 0x01},
    {0x3c00, 0x22},
    {0x3c01, 0x00},
    {0x3c02, 0x00},
    {0x3c03, 0x00},
    {0x3c04, 0x00},
    {0x3c05, 0x00},
    {0x3c06, 0x00},
    {0x3c07, 0x00},
    {0x3c08, 0x01},
    {0x3c09, 0x01},
    {0x3c0a, 0x01},
    {0x3c0b, 0x01},
    {0x3c0c, 0x00},
    {0x3c0d, 0x00},
    {0x3c0e, 0x00},
    {0x3c0f, 0x00},
    {0x3c10, 0x22},
    {0x3c11, 0x00},
    {0x3c12, 0x00},
    {0x3c13, 0x00},
    {0x3c14, 0x22},
    {0x3c15, 0x00},
    {0x3c16, 0x00},
    {0x3c17, 0x00},
    {0x3c18, 0x22},
    {0x3c19, 0x00},
    {0x3c1a, 0x00},
    {0x3c1b, 0x00},
    {0x3c1c, 0x22},
    {0x3c1d, 0x00},
    {0x3c1e, 0x00},
    {0x3c1f, 0x00},
    {0x3d10, 0x00},
    {0x3d11, 0x00},
    {0x3d12, 0x00},
    {0x3d13, 0x00},
    {0x3d14, 0x00},
    {0x3d15, 0x00},
    {0x3d16, 0x00},
    {0x3d17, 0x00},
    {0x3d18, 0x01},
    {0x3d19, 0x01},
    {0x3d1a, 0x01},
    {0x3d1b, 0x01},
    {0x3d1c, 0x00},
    {0x3d1d, 0x00},
    {0x3d1e, 0x00},
    {0x3d1f, 0x00},
    {0x3d20, 0x00},
    {0x3d21, 0x00},
    {0x3d22, 0x00},
    {0x3d23, 0x00},
    {0x3d24, 0x00},
    {0x3d25, 0x00},
    {0x3d26, 0x00},
    {0x3d27, 0x00},
    {0x3d28, 0x00},
    {0x3d29, 0x00},
    {0x3d2a, 0x00},
    {0x3d2b, 0x00},
    {0x3d2c, 0x00},
    {0x3d2d, 0x00},
    {0x3d2e, 0x00},
    {0x3d2f, 0x00},
    {0x5985, 0x20},
    {0x5987, 0x01},
    {0x5989, 0x10},
    {0x598f, 0x00},
    {0x5990, 0x08},
    {0x5991, 0x02},
    {0x5995, 0x02},
};

/*
 * Authoritative SC101IOT 640x480 YUV422 (UYVY) 15fps register table, from the
 * espressif/esp-video-components esp_cam_sensor driver
 * (sc101iot_dvp_8bit_20Minput_640x480_yuv422_uyvy_15fps).  It is a windowed
 * crop of the sensor's native 1280x720 array (see the table's own comments).
 *
 * It sets register 0x79 = 0x02 (SC101IOT_YUV422_FMT_UYVY) so the sensor emits
 * UYVY, matching the Korvo BSP (BSP_CAMERA_PIXEL_FORMAT_YUV422_UYVY) and the
 * esp_driver_cam / DMA2D "YUV422-MIPI" default.
 *
 * CRITICAL: SC101IOT uses I2C PAGING MODE — sensor_write_reg() latches the high
 * byte via register 0xF0 before each 2-byte [lo][val] transfer.  The table is
 * page-aware: each 0xF0 entry re-latches the page for the following bytes.
 */
static const uint16_t sc101_init[][2] = {
    {0xf0, 0x30},
    {0x01, 0xff},
    {0x02, 0xe0},
    {0x30, 0x10},
    {0x3f, 0x81},
    {0xf0, 0x00},
    {0x70, 0x6b},
    {0x72, 0x30},
    {0x84, 0xb4},
    {0x8b, 0x00},
    {0x8c, 0x20},
    {0x8d, 0x02},
    {0x8e, 0xec},
    {0x9e, 0x10},
    {0xb0, 0xc1},
    {0xc8, 0x10},
    {0xc9, 0x10},
    {0xc6, 0x00},
    {0xe0, 0x0f},
    {0xb5, 0xf0},
    {0xde, 0x80},
    {0xb5, 0xf0},
    {0xde, 0x80},
    {0xb2, 0x50},
    {0xb3, 0xfc},
    {0xb4, 0x40},
    {0xb5, 0xc0},
    {0xb6, 0x50},
    {0xb7, 0xfc},
    {0xb8, 0x40},
    {0xb9, 0xc0},
    {0xba, 0xff},
    {0xbb, 0xcc},
    {0xbc, 0xa9},
    {0xbd, 0x7d},
    {0xc1, 0x77},
    {0xf0, 0x01},
    {0x70, 0x40},
    {0x71, 0xc0},
    {0x72, 0x31},
    {0x73, 0x78},
    {0x74, 0x58},
    {0x75, 0x20},
    {0x76, 0x81},
    {0x77, 0x8c},
    {0x78, 0x81},
    {0xf4, 0x01},
    {0xf5, 0x00},
    {0xf6, 0x00},
    {0xf0, 0x36},
    {0x40, 0x03},
    {0x41, 0x01},
    {0xf0, 0x39},
    {0x02, 0x70},
    {0xf0, 0x32},
    {0x41, 0x00},
    {0x43, 0x01},
    {0x48, 0x02},
    {0xf0, 0x45},
    {0x09, 0x20},
    {0xf0, 0x33},
    {0x33, 0x10},
    {0xf0, 0x30},
    {0x38, 0x44},
    {0xf0, 0x39},
    {0x07, 0x00},
    {0x08, 0x19},
    {0x47, 0x00},
    {0x48, 0x00},
    {0xf0, 0x37},
    {0x24, 0x31},
    {0xf0, 0x34},
    {0x9f, 0x02},
    {0xa6, 0x51},
    {0xa7, 0x57},
    {0xe8, 0x5f},
    {0xa8, 0x50},
    {0xa9, 0x50},
    {0xe9, 0x50},
    {0xf0, 0x33},
    {0xb3, 0x58},
    {0xb2, 0x78},
    {0xf0, 0x34},
    {0x9f, 0x03},
    {0xa6, 0x51},
    {0xa7, 0x57},
    {0xaa, 0x01},
    {0xab, 0x28},
    {0xac, 0x01},
    {0xad, 0x38},
    {0xf0, 0x33},
    {0x0a, 0x01},
    {0x0b, 0x28},
    {0xf0, 0x33},
    {0x64, 0x0f},
    {0xec, 0x51},
    {0xed, 0x57},
    {0x06, 0x58},
    {0xe9, 0x58},
    {0xeb, 0x68},
    {0xf0, 0x33},
    {0x64, 0x0f},
    {0xf0, 0x36},
    {0x70, 0xdf},
    {0xb6, 0x40},
    {0xb7, 0x51},
    {0xb8, 0x53},
    {0xb9, 0x57},
    {0xba, 0x5f},
    {0xb0, 0x84},
    {0xb1, 0x82},
    {0xb2, 0x84},
    {0xb3, 0x88},
    {0xb4, 0x90},
    {0xb5, 0x90},
    {0xf0, 0x36},
    {0x7e, 0x50},
    {0x7f, 0x51},
    {0x77, 0x81},
    {0x78, 0x86},
    {0x79, 0x89},
    {0xf0, 0x36},
    {0x70, 0xdf},
    {0x9c, 0x51},
    {0x9d, 0x57},
    {0x90, 0x54},
    {0x91, 0x54},
    {0x92, 0x56},
    {0xf0, 0x36},
    {0xa0, 0x51},
    {0xa1, 0x57},
    {0x96, 0x33},
    {0x97, 0x43},
    {0x98, 0x43},
    {0xf0, 0x36},
    {0x70, 0xdf},
    {0x7c, 0x40},
    {0x7d, 0x53},
    {0x74, 0xd0},
    {0x75, 0xf0},
    {0x76, 0xf0},
    {0xf0, 0x37},
    {0x0f, 0xd5},
    {0x7a, 0x40},
    {0x7b, 0x57},
    {0x71, 0x09},
    {0x72, 0x09},
    {0x73, 0x05},
    {0xf0, 0x33},
    {0x01, 0x44},
    {0xf0, 0x36},
    {0x37, 0xfb},
    {0xf0, 0x36},
    {0x3c, 0x0d},
    {0xf0, 0x33},
    {0x14, 0x95},
    {0xf0, 0x33},
    {0x8f, 0x80},
    {0xf0, 0x37},
    {0x27, 0x14},
    {0x28, 0x03},
    {0xf0, 0x36},
    {0x37, 0xf4},
    {0xf0, 0x33},
    {0x01, 0x44},
    {0xf0, 0x36},
    {0x79, 0x89},
    {0xf0, 0x34},
    {0xac, 0x01},
    {0xad, 0x40},
    {0xf0, 0x33},
    {0xeb, 0x70},
    {0xf0, 0x34},
    {0xa8, 0x50},
    {0xa9, 0x50},
    {0xf0, 0x33},
    {0xb3, 0x58},
    {0xf0, 0x36},
    {0x11, 0x80},
    {0xf0, 0x36},
    {0x41, 0x51},
    {0xf0, 0x3f},
    {0x03, 0x09},
    {0xf0, 0x32},
    {0x0c, 0x06},
    {0x0d, 0x82},
    {0x0e, 0x02},
    {0x0f, 0xee},
    {0xf0, 0x36},
    {0xea, 0x09},
    {0xeb, 0xf5},
    {0xec, 0x11},
    {0xed, 0x27},
    {0xe9, 0x20},
    {0xf0, 0x01},
    {0x79, 0x02},
    {0xf0, 0x31},
    {0x00, 0x00},
};

/*
 * Auto-detect the attached sensor.  OV3660 (0x3C) is probed first; the
 * SC101IOT (0x68) fallback covers the sensor actually populated on the Korvo-1
 * board.  Returns the detected address, or 0 if neither answers.
 */
static int sensor_probe(void)
{
    if (i2c_master_probe(s_i2c_bus, CAM_ADDR_OV3660, 100) == ESP_OK) {
        ESP_LOGI(TAG, "camera: OV3660 detected at 0x%02x", CAM_ADDR_OV3660);
        return CAM_ADDR_OV3660;
    }
    if (i2c_master_probe(s_i2c_bus, CAM_ADDR_SC101IOT, 100) == ESP_OK) {
        ESP_LOGI(TAG, "camera: SC101IOT detected at 0x%02x", CAM_ADDR_SC101IOT);
        return CAM_ADDR_SC101IOT;
    }
    ESP_LOGE(TAG, "camera: no sensor at 0x%02x or 0x%02x",
             CAM_ADDR_OV3660, CAM_ADDR_SC101IOT);
    return 0;
}

/*
 * Bring up the SCCB bus, add the sensor device, issue the sensor-specific soft
 * reset, apply the per-sensor init table, then start the stream.  Follows the
 * board-pack ordering: XCLK is already running (started by esp_cam_new_dvp_ctlr),
 * we settle, then touch SCCB.
 *
 * Soft reset / stream-start are sensor specific (both via read-modify-write so
 * the other bits in these registers are preserved):
 *   - OV3660 : reset 0x3008 = 0x82, stream 0x3002 = 0x08 (SYS_STREAM_ON).
 *   - SC101IOT: reset 0x3103 bit0, stream 0x3100 bit0 (SC101IOT_REG_SLEEP_MODE).
 */
static esp_err_t sensor_bringup(void)
{
    s_sensor_addr = sensor_probe();
    if (s_sensor_addr == 0) {
        return ESP_ERR_NOT_FOUND;
    }
    s_sensor_is_ov3660 = (s_sensor_addr == CAM_ADDR_OV3660);
    /* A fresh bring-up must start with an unknown page so the first SC101IOT
     * write latches its page via 0xF0. */
    s_cur_page = 0xFF;

    const i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = s_sensor_addr,
        .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_i2c_bus, &dev, &s_i2c_dev),
                        TAG, "add SCCB device");

    /* Soft reset — sensor specific.  A NACK from the wrong sensor is tolerated.
     *
     *   - OV3660 : full-byte write 0x3008 = 0x82 (SYSTEM_CONTROL1, the OV3660
     *              soft-reset register).
     *   - SC101IOT: read-modify-write bit0 of 0x3103 (SC101IOT software reset).
     */
    if (s_sensor_is_ov3660) {
        sensor_write_reg(OV3660_RESET_REG, OV3660_RESET_VALUE);
    } else {
        sensor_write_reg_bits(0x3103, 0, 1, 0x01);
    }

    /* Settle after soft reset before SCCB writes. */
    vTaskDelay(pdMS_TO_TICKS(10));

    esp_err_t ret;
    if (s_sensor_is_ov3660) {
        ret = sensor_write_tbl(ov3660_init, sizeof(ov3660_init) / sizeof(ov3660_init[0]));
    } else {
        ret = sensor_write_tbl(sc101_init, sizeof(sc101_init) / sizeof(sc101_init[0]));
    }
    ESP_RETURN_ON_ERROR(ret, TAG, "sensor init table failed");

    /* Settle, then start the stream — sensor specific.  A NACK is tolerated. */
    vTaskDelay(pdMS_TO_TICKS(50));
    if (s_sensor_is_ov3660) {
        ret = sensor_write_reg(0x3002, 0x08);       /* OV3660 SYS_STREAM_ON */
    } else {
        /* SC101IOT: read-modify-write bit0 of 0x3100 (SC101IOT_REG_SLEEP_MODE) to 1
         * to enable the stream. */
        ret = sensor_write_reg_bits(0x3100, 0, 1, 0x01);
    }
    if (ret != ESP_OK) {
        ESP_LOGV(TAG, "camera: stream-start write NACKed");
    }

    ESP_LOGI(TAG, "camera: sensor bring-up done (%s)",
             s_sensor_is_ov3660 ? "OV3660" : "SC101IOT");
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* JPEG encode                                                         */
/* ------------------------------------------------------------------ */
static bool encode_frame(const uint8_t *yuv, size_t yuv_len, int quality)
{
    if (quality < 1) {
        quality = CAM_DEFAULT_QUALITY;
    }
    if (quality > 100) {
        quality = 100;
    }

    jpeg_encode_cfg_t cfg = {
        .src_type = JPEG_ENCODE_IN_FORMAT_YUV422,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
        .image_quality = (uint32_t)quality,
        .width = CAM_W,
        .height = CAM_H,
    };

    uint32_t out_size = 0;
    /* The finished YUV422 (UYVY) buffer was DMA-written into PSRAM by the DVP
     * controller.  Refresh the CPU cache from memory before the encoder reads
     * it, otherwise it may encode stale cache lines.  The frame buffer is
     * 64-byte aligned and a whole number of cache lines, so this needs no tweak. */
    esp_cache_msync((void *)yuv, yuv_len,
                    ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);

    esp_err_t ret = jpeg_encoder_process(s_jpeg, &cfg, yuv, yuv_len,
                                         s_jpeg_out, s_jpeg_out_size, &out_size);
    if (ret != ESP_OK || out_size == 0 || out_size > s_jpeg_out_size) {
        ESP_LOGW(TAG, "jpeg encode failed: %d", ret);
        return false;
    }

    /* Flush the PSRAM write the encoder made back to the CPU cache so the
     * base64 read below sees the fresh bytes.  The JPEG output length is
     * arbitrary (not a whole number of cache lines), so we pass
     * ESP_CACHE_MSYNC_FLAG_UNALIGNED, which esp_cache_msync() supports for the
     * C2M (writeback) direction and uses to flush the partial final line. */
    esp_cache_msync(s_jpeg_out, out_size,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA |
                    ESP_CACHE_MSYNC_FLAG_UNALIGNED);

    if (s_last_jpeg == NULL || s_last_jpeg_len < out_size) {
        free(s_last_jpeg);
        s_last_jpeg = malloc(out_size);
    }
    if (s_last_jpeg == NULL) {
        ESP_LOGE(TAG, "jpeg: cannot copy output (%u B)", out_size);
        return false;
    }
    memcpy(s_last_jpeg, s_jpeg_out, out_size);
    s_last_jpeg_len = out_size;

    /* No semaphore is signalled here: the capture task gives s_capture_done
     * after encode_frame() returns, which is what wakes the handler. */
    ESP_LOGD(TAG, "captured %u-byte JPEG", out_size);
    return true;
}

/* ------------------------------------------------------------------ */
/* Capture task                                                        */
/* ------------------------------------------------------------------ */
static int s_cam_next = 0;

/*
 * ISR: asked for the buffer to DMA the NEXT frame into.  Hand it the other
 * buffer so the one we are about to hand the task (the just-finished one) is
 * never overwritten before the task has encoded it.  Flip the slot each call.
 */
static bool IRAM_ATTR cam_on_get_new_trans(esp_cam_ctlr_handle_t handle,
        esp_cam_ctlr_trans_t *trans, void *user_data)
{
    (void)handle; (void)user_data;
    trans->buffer = s_cam_bufs[s_cam_next];
    trans->buflen = s_frame_size;
    s_cam_next = 1 - s_cam_next;
    return false;
}

/*
 * ISR: one frame finished DMA-ing into `trans->buffer`.  Record it and wake the
 * capture task, which encodes that buffer (it is no longer being written, since
 * on_get_new_trans already pointed DMA at the sibling buffer).
 */
static bool IRAM_ATTR cam_on_trans_finished(esp_cam_ctlr_handle_t handle,
        esp_cam_ctlr_trans_t *trans, void *user_data)
{
    (void)handle; (void)user_data;
    s_finished_buf = trans->buffer;
    s_finished_size = trans->received_size;
    if (s_new_frame != NULL) {
        xSemaphoreGiveFromISR(s_new_frame, NULL);
    }
    return false;
}

static void cam_capture_task(void *arg)
{
    (void)arg;
    while (1) {
        /* Frames arrive via the on_trans_finished ISR callback (see above) — the
         * DVP controller has no blocking esp_cam_ctlr_receive().  Block on the
         * semaphore until a finished buffer is handed to us, then (only if a
         * capture was requested) encode it.  We keep the sensor streaming in the
         * background but only burn CPU/PSRAM encoding a JPEG when a client asks
         * for one, so an idle board does no work. */
        if (xSemaphoreTake(s_new_frame, portMAX_DELAY) == pdTRUE) {
            if (s_capture_requested) {
                s_capture_requested = false;
                encode_frame((const uint8_t *)s_finished_buf, s_finished_size,
                             s_requested_quality);
                if (s_capture_done != NULL) {
                    xSemaphoreGive(s_capture_done);
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Bring-up                                                            */
/* ------------------------------------------------------------------ */
esp_err_t camera_server_init(void)
{
    /* 1) SCCB bus (created before the DVP controller so the pins are ready). */
    const i2c_master_bus_config_t bus = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .sda_io_num = CAM_SCCB_SDA_GPIO,
        .scl_io_num = CAM_SCCB_SCL_GPIO,
        .i2c_port = I2C_NUM_0,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus, &s_i2c_bus), TAG, "sccb bus");

    /* 2) DVP controller — esp_cam_new_dvp_ctlr starts the 20 MHz XCLK. */
    const esp_cam_ctlr_dvp_pin_config_t pins = {
        .data_width = 8,
        .data_io = { CAM_DIO[0], CAM_DIO[1], CAM_DIO[2], CAM_DIO[3],
                     CAM_DIO[4], CAM_DIO[5], CAM_DIO[6], CAM_DIO[7] },
        .vsync_io = CAM_VSYNC_GPIO,
        .de_io = CAM_DE_GPIO,
        .pclk_io = CAM_PCLK_GPIO,
        .xclk_io = CAM_XCLK_GPIO,
    };
    const esp_cam_ctlr_dvp_config_t dvp = {
        .ctlr_id = 0,
        .clk_src = CAM_CLK_SRC_DEFAULT,
        .h_res = CAM_W,
        .v_res = CAM_H,
        .input_data_color_type = CAM_CTLR_COLOR_YUV422_UYVY,
        .output_data_color_type = CAM_CTLR_COLOR_YUV422_UYVY,
        .dma_burst_size = 64,
        .cam_data_width = 8,
        .xclk_freq = CAM_XCLK_HZ,
        .pin = &pins,
        .bk_buffer_dis = 1,
        .byte_swap_en = false,
        .bit_swap_en = false,
        .external_xtal = false,
    };
    ESP_RETURN_ON_ERROR(esp_cam_new_dvp_ctlr(&dvp, &s_cam), TAG, "new dvp ctlr");

    /* 3) XCLK settle, then SCCB bring-up + sensor init (board-pack ordering). */
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(sensor_bringup(), TAG, "sensor bringup");

    /* 4) Two capture buffers in PSRAM + DMA for the double-buffered callback
     * model.  We allocate our own (not esp_cam_ctlr_alloc_buffer) so we can
     * hand one to the controller via on_get_new_trans and encode the other. */
    s_frame_size = CAM_FRAME_BYTES;
    for (int i = 0; i < 2; i++) {
        s_cam_bufs[i] = (uint8_t *)heap_caps_malloc(s_frame_size,
                        MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM);
        if (s_cam_bufs[i] == NULL) {
            ESP_LOGE(TAG, "camera: capture buffer %d alloc failed", i);
            return ESP_ERR_NO_MEM;
        }
    }

    /* 5) JPEG encoder output buffer (PSRAM).
     *
     * The encoder requires the bit-stream buffer to be aligned to the DMA2D /
     * cache-line boundary, so it must be allocated with jpeg_alloc_encoder_mem()
     * (a plain heap_caps_malloc is not guaranteed aligned -> "bit stream is not
     * aligned" / ESP_ERR_INVALID_ARG). The call also rounds the size up to the
     * alignment, so we adopt the returned size back into s_jpeg_out_size. */
    jpeg_encode_memory_alloc_cfg_t out_mem_cfg = {
        .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER,
    };
    s_jpeg_out_size = CAM_FRAME_BYTES;   /* worst-case upper bound */
    s_jpeg_out = (uint8_t *)jpeg_alloc_encoder_mem(s_jpeg_out_size, &out_mem_cfg, &s_jpeg_out_size);
    if (s_jpeg_out == NULL) {
        ESP_LOGE(TAG, "camera: jpeg out buffer alloc failed");
        return ESP_ERR_NO_MEM;
    }
    s_last_jpeg = malloc(s_jpeg_out_size);
    s_new_frame = xSemaphoreCreateBinary();
    /* A fresh binary semaphore starts "not given".  The task gives it only
     * after it encodes a requested frame, so the handler blocks until a real
     * JPEG is ready. */
    s_capture_done = xSemaphoreCreateBinary();

    jpeg_encode_engine_cfg_t enc_cfg = {
        .intr_priority = 0,
        .timeout_ms = 100,
    };
    ESP_RETURN_ON_ERROR(jpeg_new_encoder_engine(&enc_cfg, &s_jpeg), TAG, "jpeg enc");

    /* 6) Register the DVP event callbacks and start the stream.  Frames arrive
     * via on_trans_finished (ISR) -> s_new_frame semaphore -> capture task.
     * The callbacks take no user_data. */
    const esp_cam_ctlr_evt_cbs_t cbs = {
        .on_get_new_trans = cam_on_get_new_trans,
        .on_trans_finished = cam_on_trans_finished,
    };
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_register_event_callbacks(s_cam, &cbs, NULL),
                        TAG, "reg cbs");
    ESP_ERROR_CHECK(esp_cam_ctlr_enable(s_cam));
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_start(s_cam), TAG, "cam start");
    s_started = true;

    if (pdTRUE != xTaskCreate(cam_capture_task, "cam_rx", 4096, NULL, 8, NULL)) {
        ESP_LOGE(TAG, "camera: cannot create capture task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "camera: up (%dx%d UYVY -> JPEG)", CAM_W, CAM_H);

    /* 7) Register the espbrew camera endpoints on the shared flasher server. */
    static const httpd_uri_t cameras = {
        .uri = "/api/v1/cameras",
        .method = HTTP_GET,
        .handler = httpd_handler_cameras,
    };
    static const httpd_uri_t capture = {
        .uri = "/api/v1/cameras/capture",
        .method = HTTP_POST,
        .handler = httpd_handler_capture,
    };
    flasher_net_register_uri_handler(&cameras);
    flasher_net_register_uri_handler(&capture);

    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* HTTP handlers                                                       */
/* ------------------------------------------------------------------ */

/* GET /api/v1/cameras */
static esp_err_t httpd_handler_cameras(httpd_req_t *r)
{
    /* Reflect the sensor that sensor_bringup() actually detected at boot. */
    const char *sensor = s_sensor_is_ov3660 ? "OV3660" : "SC101IOT";
    char json[256];
    int n = snprintf(json, sizeof(json),
        "{\"cameras\":["
        "{\"id\":\"s31-korvo-cam-1\","
        "\"name\":\"ESP32-S31 Korvo DVP Camera\","
        "\"backend\":\"esp_driver_cam\","
        "\"status\":\"available\","
        "\"device_path\":\"/dev/camera0\","
        "\"description\":\"%dx%d UYVY %s (Korvo-1) on esp_driver_cam\"}"
        "],\"count\":1}",
        CAM_W, CAM_H, sensor);
    if (n < 0 || n >= (int)sizeof(json)) {
        httpd_resp_set_status(r, "500 JSON overflow");
        return httpd_resp_sendstr(r, "{\"error\":\"json overflow\"}");
    }
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, json);
}

/* POST /api/v1/cameras/capture */
static esp_err_t httpd_handler_capture(httpd_req_t *r)
{
    int quality = s_requested_quality;

    if (r->content_len > 0) {
        char body[128];
        int n = httpd_req_recv(r, body, sizeof(body) - 1);
        if (n > 0) {
            body[n] = '\0';
            const char *v;
            size_t l;
            if (json_find(body, "\"quality\"", &v, &l) && l < sizeof(body)) {
                body[l] = '\0';
                quality = atoi(v);
                s_requested_quality = quality;
            }
        }
    }

    /* Ask the background task to encode the next frame, then wait for it.  We
     * wait on our own s_capture_done semaphore (given by the task only after it
     * actually encodes), not s_new_frame, so we never wake on a frame we did not
     * encode. */
    s_capture_requested = true;
    if (s_capture_done != NULL && xSemaphoreTake(s_capture_done, pdMS_TO_TICKS(3000)) != pdTRUE) {
        httpd_resp_set_status(r, "503 Camera not ready");
        return httpd_resp_sendstr(r, "{\"error\":\"camera not ready\"}");
    }

    if (s_last_jpeg == NULL || s_last_jpeg_len == 0) {
        httpd_resp_set_status(r, "503 No frame");
        return httpd_resp_sendstr(r, "{\"error\":\"no frame\"}");
    }

    /* base64 of the JPEG, sized exactly to the image (raw-frame size would be
     * 300 KB and waste ~600 KB of stack — size it to the JPEG instead). */
    size_t b64_cap = 4 * (s_last_jpeg_len + 2) / 3 + 1;
    char *b64 = malloc(b64_cap);
    if (b64 == NULL) {
        httpd_resp_set_status(r, "500 Base64 alloc");
        return httpd_resp_sendstr(r, "{\"error\":\"base64 alloc\"}");
    }
    size_t b64_len = b64_encode(s_last_jpeg, s_last_jpeg_len, b64, b64_cap);
    if (b64_len == 0) {
        free(b64);
        httpd_resp_set_status(r, "500 Base64 overflow");
        return httpd_resp_sendstr(r, "{\"error\":\"base64 overflow\"}");
    }

    /* RFC3339-ish timestamp from the free-running microsecond timer. */
    int64_t us = esp_timer_get_time();
    char ts[32];
    snprintf(ts, sizeof(ts), "%lld", (long long)(us / 1000000));

    /* Full JSON response, heap-sized to the base64 payload so a real JPEG
     * (often tens of KB) is never truncated to the old 512-byte buffer. */
    size_t total = b64_len + 256;
    char *resp = malloc(total);
    if (resp == NULL) {
        free(b64);
        httpd_resp_set_status(r, "500 Response alloc");
        return httpd_resp_sendstr(r, "{\"error\":\"response alloc\"}");
    }
    int n = snprintf(resp, total,
        "{\"path\":\"/capture/%lld.jpg\",\"data\":\"%s\",\"format\":\"jpeg\","
        "\"width\":%d,\"height\":%d,\"size\":%zu,\"timestamp\":%lld}",
        (long long)(us / 1000000), b64, CAM_W, CAM_H, s_last_jpeg_len, (long long)(us / 1000000));
    free(b64);
    if (n < 0 || n >= (int)total) {
        free(resp);
        httpd_resp_set_status(r, "500 Response overflow");
        return httpd_resp_sendstr(r, "{\"error\":\"response overflow\"}");
    }
    httpd_resp_set_type(r, "application/json");
    esp_err_t ret = httpd_resp_sendstr(r, resp);
    free(resp);
    return ret;
}

/*
 * Public capture entry point (see camera_server.h).  Shared by the espbrew
 * snap endpoint: it asks the background task to encode one frame and returns the
 * result as a base64 JPEG in the caller's buffer.  Returns false if the camera
 * is not up, the capture timed out, or `out` is too small.
 */
bool camera_server_capture_b64(char *out, size_t out_sz, int quality)
{
    if (!s_started) {
        return false;
    }

    if (quality <= 0) {
        quality = s_requested_quality;
    }
    s_requested_quality = quality;

    /* Ask the background task to encode the next frame, then wait for it.  We
     * wait on s_capture_done (given by the task only after it actually encodes),
     * not s_new_frame, so we never wake on a frame we did not encode. */
    s_capture_requested = true;
    if (s_capture_done != NULL && xSemaphoreTake(s_capture_done, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return false;
    }

    if (s_last_jpeg == NULL || s_last_jpeg_len == 0) {
        return false;
    }

    size_t b64_cap = 4 * (s_last_jpeg_len + 2) / 3 + 1;
    if (b64_cap > out_sz) {
        return false;   /* caller buffer too small */
    }
    size_t b64_len = b64_encode(s_last_jpeg, s_last_jpeg_len, out, b64_cap);
    return (b64_len != 0);
}

#else /* !CONFIG_FEA_CAMERA */

/*
 * Coreboard (Ethernet, no DVP camera): stub so the flasher_net snap path
 * (POST /api/v1/devices/snap) links without the camera stack.  Always reports
 * "no camera" — the snap endpoint degrades gracefully.
 */
#include <stdbool.h>
#include <stddef.h>

bool camera_server_capture_b64(char *out, size_t out_sz, int quality)
{
    (void)out;
    (void)out_sz;
    (void)quality;
    return false;
}

#endif /* CONFIG_FEA_CAMERA */
