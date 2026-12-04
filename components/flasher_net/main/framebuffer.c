/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * See framebuffer.h for the protocol and design.  This file is intentionally
 * self-contained: it has NO managed-component dependency (no zlib), because the
 * PNG it emits uses "stored" (uncompressed) deflate blocks, which every PNG
 * decoder accepts.
 */

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#include "framebuffer.h"

/*
 * Bound the framebuffer we are willing to buffer + decode.  A display
 * screenshot is small; this cap (400x300 RGB565 == 240 KiB raw) comfortably
 * covers any on-board panel while keeping a malformed/oversized BEGIN from
 * exhausting PSRAM.
 */
#define FB_MAX_RAW_BYTES  (400 * 300 * 2)

/* ─── base64 decode ─────────────────────────────────────────────────────── */

static int b64_val(int c)
{
    if      (c >= 'A' && c <= 'Z') return c - 'A';
    else if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    else if (c >= '0' && c <= '9') return c - '0' + 52;
    else if (c == '+') return 62;
    else if (c == '/') return 63;
    return -1;
}

/*
 * Decode base64 (RFC 4648, with or without padding) into `out`.  Returns the
 * number of bytes written, or (size_t)-1 on a malformed input.  Whitespace is
 * skipped.  `out` must be large enough for len/3*3 bytes.
 */
static size_t b64_decode(const char *in, size_t in_len, uint8_t *out, size_t out_cap)
{
    int buf = 0, nbits = 0;
    size_t o = 0;
    size_t i = 0;
    while (i < in_len) {
        int c = (unsigned char)in[i++];
        if (c == '=' || c == '\n' || c == '\r' || c == ' ' || c == '\t') {
            continue;
        }
        int v = b64_val(c);
        if (v < 0) {
            continue;   /* ignore stray chars */
        }
        buf = (buf << 6) | v;
        nbits += 6;
        if (nbits >= 8) {
            nbits -= 8;
            if (o < out_cap) {
                out[o++] = (uint8_t)((buf >> nbits) & 0xFF);
            } else {
                return (size_t)-1;   /* overflow */
            }
        }
    }
    return o;
}

/* ─── base64 encode (RFC 4648) ──────────────────────────────────────────── */

static const char s_b64_tbl[65] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

size_t fb_b64_encode(const uint8_t *in, size_t in_len, char *out, size_t out_cap)
{
    size_t need = 4 * ((in_len + 2) / 3) + 1;
    if (out_cap < need) {
        return 0;
    }
    size_t o = 0;
    size_t i = 0;
    while (i + 2 < in_len) {
        uint32_t n = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
        out[o++] = s_b64_tbl[(n >> 18) & 63];
        out[o++] = s_b64_tbl[(n >> 12) & 63];
        out[o++] = s_b64_tbl[(n >> 6) & 63];
        out[o++] = s_b64_tbl[n & 63];
        i += 3;
    }
    if (i < in_len) {
        uint32_t n = (uint32_t)in[i] << 16;
        if (i + 1 < in_len) {
            n |= (uint32_t)in[i + 1] << 8;
        }
        out[o++] = s_b64_tbl[(n >> 18) & 63];
        out[o++] = s_b64_tbl[(n >> 12) & 63];
        out[o++] = (i + 1 < in_len) ? s_b64_tbl[(n >> 6) & 63] : '=';
        out[o++] = '=';
    }
    out[o] = 0;
    return o + 1;
}

/* ─── CRC-32 (PNG / zlib polynomial 0xEDB88320) ─────────────────────────── */

static uint32_t s_crc_table[256];
static bool s_crc_init;

static void crc_init(void)
{
    if (s_crc_init) {
        return;
    }
    for (uint32_t i = 0, r; i < 256; i++) {
        r = i;
        for (int k = 0; k < 8; k++) {
            r = (r & 1) ? (0xEDB88320u ^ (r >> 1)) : (r >> 1);
        }
        s_crc_table[i] = r;
    }
    s_crc_init = true;
}

static uint32_t crc32_calc(const uint8_t *data, size_t len)
{
    crc_init();
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc = s_crc_table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

/* ─── Adler-32 (zlib trailer) ────────────────────────────────────────────── */

static uint32_t adler32_calc(const uint8_t *data, size_t len)
{
    uint32_t a = 1, b = 0;
    const uint32_t MOD = 65521u;
    for (size_t i = 0; i < len; i++) {
        a = (a + data[i]) % MOD;
        b = (b + a) % MOD;
    }
    return (b << 16) | a;
}

/*
 * Write the uncompressed ("stored") deflate representation of `in` into `out`.
 * Each output chunk carries a 5-byte block header and is limited to 65535
 * bytes; the stream is terminated by an empty final block.  Returns the number
 * of bytes written, or 0 if `out_cap` is too small.
 */
static size_t deflate_stored(const uint8_t *in, size_t in_len,
                             uint8_t *out, size_t out_cap)
{
    size_t o = 0;
    size_t pos = 0;
    const size_t MAXCHUNK = 65535;

    while (pos < in_len) {
        size_t chunk = in_len - pos;
        if (chunk > MAXCHUNK) {
            chunk = MAXCHUNK;
        }
        bool last = (pos + chunk >= in_len);
        uint8_t bfinal = last ? 0x01 : 0x00;
        uint16_t len = (uint16_t)chunk;
        uint16_t nlen = (uint16_t)(~len);
        if (o + 5 + chunk > out_cap) {
            return (size_t)-1;
        }
        out[o++] = bfinal;
        out[o++] = (uint8_t)(len & 0xFF);
        out[o++] = (uint8_t)((len >> 8) & 0xFF);
        out[o++] = (uint8_t)(nlen & 0xFF);
        out[o++] = (uint8_t)((nlen >> 8) & 0xFF);
        memcpy(out + o, in + pos, chunk);
        o += chunk;
        pos += chunk;
    }

    /* Empty final block: BFINAL=1, LEN=0, NLEN=0xFFFF. */
    if (o + 5 > out_cap) {
        return (size_t)-1;
    }
    out[o++] = 0x01;
    out[o++] = 0x00;
    out[o++] = 0x00;
    out[o++] = 0xFF;
    out[o++] = 0x00;
    return o;
}

/*
 * Write a complete PNG (8-bit RGB, stored deflate) for `raw_rgb565`
 * (width*height*2 bytes, little-endian RGB565) into `png`.  Returns the PNG
 * size, or 0 on error.  `png_cap` must be large enough; a safe upper bound is
 * height*(width*3+1) + 128.
 */
static size_t encode_png_rgb565(int width, int height,
                                const uint8_t *raw, size_t raw_len,
                                uint8_t *png, size_t png_cap)
{
    if (raw_len != (size_t)width * height * 2) {
        return 0;
    }

    /* Build the filtered scanlines: [filter=0][R][G][B] per pixel, per row. */
    size_t row_bytes = (size_t)width * 3 + 1;
    size_t total = (size_t)row_bytes * height;
    uint8_t *scan = malloc(total ? total : 1);
    if (scan == NULL) {
        return 0;
    }
    for (int y = 0; y < height; y++) {
        uint8_t *p = scan + (size_t)y * row_bytes;
        p[0] = 0;   /* filter type: None */
        uint8_t *px = p + 1;
        const uint8_t *src = raw + (size_t)y * width * 2;
        for (int x = 0; x < width; x++) {
            uint16_t v = (uint16_t)src[0] | ((uint16_t)src[1] << 8);  /* LE RGB565 */
            uint8_t r = (uint8_t)((v >> 11) & 0x1F) << 3;
            uint8_t g = (uint8_t)((v >> 5) & 0x3F) << 2;
            uint8_t b = (uint8_t)(v & 0x1F) << 3;
            *px++ = r; *px++ = g; *px++ = b;
            src += 2;
        }
    }

    /* zlib stream = header + stored deflate + adler32 trailer.  Compute the
     * adler32 of the uncompressed scanlines before `scan` is freed. */
    uint32_t adler = adler32_calc(scan, total);
    size_t def_cap = total + 64;
    uint8_t *def = malloc(def_cap ? def_cap : 1);
    if (def == NULL) {
        free(scan);
        return 0;
    }
    size_t def_len = deflate_stored(scan, total, def, def_cap);
    free(scan);
    if (def_len == (size_t)-1 || def_len == 0) {
        free(def);
        return 0;
    }

    /* Assemble chunks. */
    uint8_t ihdr[13] = {
        (uint8_t)(width >> 24), (uint8_t)(width >> 16), (uint8_t)(width >> 8), (uint8_t)width,
        (uint8_t)(height >> 24), (uint8_t)(height >> 16), (uint8_t)(height >> 8), (uint8_t)height,
        8,   /* bit depth */
        2,   /* color type: RGB */
        0,   /* compression */
        0,   /* filter method */
        0,   /* interlace */
    };

    /* Signature + IHDR */
    static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    size_t o = 0;
    if (o + 8 + 13 + 12 > png_cap) { return (size_t)-1; }
    memcpy(png + o, sig, 8); o += 8;
    memcpy(png + o, ihdr, 13); o += 13;
    {
        uint32_t c = crc32_calc(ihdr, 13);
        png[o++] = (uint8_t)(c >> 24); png[o++] = (uint8_t)(c >> 16);
        png[o++] = (uint8_t)(c >> 8);  png[o++] = (uint8_t)c;
    }

    /* IDAT (zlib stream = stored deflate + adler32 trailer). */
    if (o + 4 + def_len + 4 + 12 > png_cap) { return (size_t)-1; }
    png[o++] = (uint8_t)((def_len + 4) >> 24); png[o++] = (uint8_t)((def_len + 4) >> 16);
    png[o++] = (uint8_t)((def_len + 4) >> 8);  png[o++] = (uint8_t)(def_len + 4);
    memcpy(png + o, "IDAT", 4); o += 4;
    memcpy(png + o, def, def_len); o += def_len;
    /* adler32 trailer of the uncompressed scanlines (big-endian). */
    png[o++] = (uint8_t)(adler >> 24); png[o++] = (uint8_t)(adler >> 16);
    png[o++] = (uint8_t)(adler >> 8);  png[o++] = (uint8_t)adler;
    {
        uint32_t c = crc32_calc(png + o - def_len - 8, 4 + def_len + 4);
        png[o++] = (uint8_t)(c >> 24); png[o++] = (uint8_t)(c >> 16);
        png[o++] = (uint8_t)(c >> 8);  png[o++] = (uint8_t)c;
    }

    free(def);

    /* IEND. */
    if (o + 12 > png_cap) { return (size_t)-1; }
    png[o++] = 0; png[o++] = 0; png[o++] = 0; png[o++] = 0;
    memcpy(png + o, "IEND", 4); o += 4;
    {
        uint32_t c = crc32_calc(png + o - 4, 4);
        png[o++] = (uint8_t)(c >> 24); png[o++] = (uint8_t)(c >> 16);
        png[o++] = (uint8_t)(c >> 8);  png[o++] = (uint8_t)c;
    }

    return o;
}

/* ─── collector ──────────────────────────────────────────────────────────── */

void framebuffer_new(framebuffer_t *fb)
{
    memset(fb, 0, sizeof(*fb));
    fb->state = FB_STATE_IDLE;
}

static bool starts_with(const char *s, const char *prefix)
{
    size_t n = strlen(prefix);
    return strncmp(s, prefix, n) == 0;
}

/* Append one line to the accumulated base64 buffer (heap-grown). */
static bool b64_append(framebuffer_t *fb, const char *line)
{
    size_t len = strlen(line);
    if (fb->b64_cap - fb->b64_len < len + 1) {
        size_t newcap = fb->b64_cap ? fb->b64_cap * 2 : 4096;
        while (newcap < fb->b64_len + len + 1) {
            newcap *= 2;
        }
        char *nb = realloc(fb->b64, newcap);
        if (nb == NULL) {
            return false;
        }
        fb->b64 = nb;
        fb->b64_cap = newcap;
    }
    memcpy(fb->b64 + fb->b64_len, line, len);
    fb->b64_len += len;
    fb->b64[fb->b64_len] = 0;
    return true;
}

bool framebuffer_feed(framebuffer_t *fb, const char *line)
{
    switch (fb->state) {
    case FB_STATE_IDLE:
        if (starts_with(line, "FRAMEBUFFER_BEGIN ")) {
            const char *rest = line + strlen("FRAMEBUFFER_BEGIN ");
            /* Parse "<width> <height> <fourcc>". */
            int w = 0, h = 0;
            const char *p = rest;
            char *endp = NULL;
            w = (int)strtol(p, &endp, 10);
            if (endp == p) { fb->err = 1; return true; }
            p = endp;
            h = (int)strtol(p, &endp, 10);
            if (endp == p) { fb->err = 1; return true; }
            if (w <= 0 || h <= 0 || (size_t)w * h * 2 > FB_MAX_RAW_BYTES) {
                fb->err = 1;
                return true;
            }
            fb->width = w;
            fb->height = h;
            fb->raw_len = (size_t)w * h * 2;
            fb->raw = malloc(fb->raw_len);
            /* Parse fourcc (rest of line). */
            {
                const char *q = endp;
                while (*q == ' ' || *q == '\t') { q++; }
                size_t fi = 0;
                while (*q && fi < sizeof(fb->fourcc) - 1 &&
                       *q != '\n' && *q != '\r') {
                    fb->fourcc[fi++] = *q++;
                }
                fb->fourcc[fi] = 0;
            }
            fb->state = FB_STATE_COLLECT;
        }
        return false;   /* idle line is a normal log line */

    case FB_STATE_COLLECT:
        if (starts_with(line, "FB_BASE64 ")) {
            if (!b64_append(fb, line + strlen("FB_BASE64 "))) {
                fb->err = 1;
                fb->state = FB_STATE_IDLE;
                return true;
            }
            return true;
        }
        if (strncmp(line, "FRAMEBUFFER_END", 13) == 0) {
            fb->state = FB_STATE_DONE;
            return true;
        }
        /* Any other line inside the block aborts the collection. */
        fb->err = 1;
        fb->state = FB_STATE_IDLE;
        return true;

    case FB_STATE_DONE:
        return false;
    }
    return false;
}

size_t framebuffer_png(framebuffer_t *fb, uint8_t *png, size_t png_cap)
{
    if (fb->state != FB_STATE_DONE || fb->raw == NULL) {
        return 0;
    }
    /* Decode the accumulated base64 into raw RGB565. */
    size_t got = b64_decode(fb->b64, fb->b64_len, fb->raw, fb->raw_len);
    if (got == (size_t)-1 || got != fb->raw_len) {
        fb->err = 1;
        framebuffer_free(fb);
        return 0;
    }
    size_t png_cap_needed = (size_t)fb->height * ((size_t)fb->width * 3 + 1) + 128;
    if (png_cap < png_cap_needed) {
        png_cap = png_cap_needed;   /* caller gave too little; best effort */
    }
    uint8_t *tmp = malloc(png_cap ? png_cap : 1);
    if (tmp == NULL) {
        return 0;
    }
    size_t n = encode_png_rgb565(fb->width, fb->height, fb->raw, fb->raw_len,
                                 tmp, png_cap);
    if (n == 0 || n > png_cap) {
        free(tmp);
        framebuffer_free(fb);
        return 0;
    }
    memcpy(png, tmp, n);
    free(tmp);
    framebuffer_free(fb);
    return n;
}

void framebuffer_free(framebuffer_t *fb)
{
    if (fb->b64) {
        free(fb->b64);
        fb->b64 = NULL;
    }
    if (fb->raw) {
        free(fb->raw);
        fb->raw = NULL;
    }
    fb->b64_len = 0;
    fb->b64_cap = 0;
    fb->raw_len = 0;
    fb->state = FB_STATE_IDLE;
    fb->err = 0;
}
