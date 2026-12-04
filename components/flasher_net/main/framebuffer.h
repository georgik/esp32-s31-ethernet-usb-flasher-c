/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * esp_lcd_screenshot framebuffer collector + a dependency-free PNG encoder.
 *
 * The target board under test dumps its framebuffer over serial using the
 * esp_lcd_screenshot text protocol (the same one the espbrew Go client decodes,
 * see espbrew-go/internal/snap/framebuffer.go):
 *
 *     FRAMEBUFFER_BEGIN <width> <height> <fourcc>
 *     FB_BASE64 <base64 payload chunk>
 *     ...
 *     FRAMEBUFFER_END
 *
 * The payload is raw RGB565 little-endian (fourcc "RGBL").  framebuffer_feed()
 * consumes those lines from the relayed serial stream; on FRAMEBUFFER_END it
 * decodes the payload and framebuffer_png() turns it into a self-contained PNG
 * (8-bit RGB, uncompressed "stored" deflate block) so the espbrew client can
 * write a viewable .png without needing a zlib on the board.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FB_STATE_IDLE = 0,    /* not inside a block */
    FB_STATE_COLLECT,     /* inside a block, accumulating the base64 payload */
    FB_STATE_DONE,        /* a full framebuffer was collected */
} framebuffer_state_t;

typedef struct {
    framebuffer_state_t state;
    int        width;
    int        height;
    char       fourcc[16];
    /* Accumulated base64 payload text (heap, allocated on BEGIN). */
    char      *b64;
    size_t     b64_len;
    size_t     b64_cap;
    /* Decoded RGB565 payload (heap, allocated on BEGIN). */
    uint8_t   *raw;
    size_t     raw_len;
    int        err;   /* non-zero if collection aborted */
} framebuffer_t;

/* Initialise a collector to the idle state. */
void framebuffer_new(framebuffer_t *fb);

/*
 * Feed one serial log line.  Returns true when the line belongs to the
 * framebuffer protocol (the caller must NOT store it in the serial log), false
 * otherwise (the caller should keep the line).  A line inside a payload block
 * that is not FB_BASE64 / FRAMEBUFFER_END aborts the collection.
 */
bool framebuffer_feed(framebuffer_t *fb, const char *line);

/*
 * If a full framebuffer has been collected, encode it as a PNG into `png`
 * (capacity `png_cap`) and return the PNG size.  Returns 0 if nothing was
 * collected or encoding failed.  The PNG is 8-bit colour-type-2 (RGB); the
 * RGB565 payload is expanded to RGB888, matching the espbrew client decoder.
 */
size_t framebuffer_png(framebuffer_t *fb, uint8_t *png, size_t png_cap);

/* Free the collector's heap buffers. */
void framebuffer_free(framebuffer_t *fb);

/*
 * Base64-encode (RFC 4648) `in[0..in_len]` into `out` (capacity `out_cap`).
 * Returns the number of bytes written including the NUL terminator, or 0 if
 * `out_cap` is too small.  Output is padded.
 */
size_t fb_b64_encode(const uint8_t *in, size_t in_len, char *out, size_t out_cap);

#ifdef __cplusplus
}
#endif
