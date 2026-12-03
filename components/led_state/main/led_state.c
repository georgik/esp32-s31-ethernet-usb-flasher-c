/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Onboard status LED for the S31 -> C3 flasher.
 *
 * A single WS2812 RGB pixel (on a board-specific GPIO via RMT channel 0,
 * selected at compile time via CONFIG_FEA_CAMERA — see LED_GPIO below) shows the
 * flasher's state at a low brightness so it does not blind an operator sitting
 * next to the board:
 *
 *   - Korvo-1        : GPIO37
 *   - S31 coreboard  : GPIO60 (via a BSS138 level shifter)
 *
 *   blue   - boot
 *   green  - operational (DHCP acquired) / idle after a flash
 *   orange - erase (breathing)
 *   rainbow- flashing (colour rotation)
 *   white  - quick flash on target reboot
 *   red    - panic / crash
 *
 * The rendering lives in its own low-priority task so the animations
 * (breathing / reboot flash) do not have to be driven from the flash worker.
 */

#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"

#include "led_strip.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "led_state.h"   /* component's own public API */

/* Panic hook (link-time registered).  Private header in IDF 6.x. */
#include "esp_private/esp_sys_event_panic.h"

#define LED_TAG "led_state"

/* ─── hardware ──────────────────────────────────────────────────────────── */
/* WS2812 data line.  The pixel sits on a different pin per board, selected at
 * compile time so a single source tree builds both:
 *   - Korvo-1   -> GPIO37  (CONFIG_FEA_CAMERA is the Korvo-only feature gate)
 *   - S31 coreboard -> GPIO60 (via a BSS138 shifter)
 */
#if defined(CONFIG_FEA_CAMERA)
#define LED_GPIO 37   /* WS2812 data line (ESP32-S31 Korvo-1) */
#else
#define LED_GPIO 60   /* WS2812 data line (S31 coreboard, via BSS138 shifter) */
#endif
#define LED_LED_COUNT    1    /* single pixel                                          */

/* Peak brightness.  ~5% of full (255) — the onboard WS2812 is a very bright LED,
 * so it was halved twice: from the original ~20% down to ~10% and again to ~5%. */
#define LED_BRIGHT_MAX   12

/* Quick white-flash animation timing.  A "flash" is a brief on/off burst; the
 * brightness is kept at LED_BRIGHT_MAX to respect the low-brightness rule, the
 * "flash" being conveyed by the on/off motion rather than by intensity. */
#define LED_REFRESH_MS       20    /* rendering frame period          */
#define LED_FLASH_STEP_MS    60    /* on/off step during reboot flash */
#define LED_FLASH_BLINKS     3     /* number of white pulses          */

/* Breathing period for the erase state (the flash state now rotates rainbow). */
#define LED_CYCLE_PERIOD_ITERS 50  /* ~1 s at LED_REFRESH_MS/frame    */

/* Hue advance per render frame for the flash-state rainbow rotation.  At
 * LED_REFRESH_MS/frame a step of 4 sweeps the full 256-step wheel in ~1 s. */
#define LED_FLASH_HUE_STEP 4

/* ─── colours (full intensity, scaled by the brightness factor) ─────────── */
typedef struct { uint8_t r, g, b; } rgb_t;

static const rgb_t C_BOOT    = {  12,  12, 90 }; /* blue   */
static const rgb_t C_OPER    = {   0,  55,  0 }; /* green  (halved: green LED chip is the brightest) */
static const rgb_t C_ERASE   = { 160,  74,  0 }; /* orange */
static const rgb_t C_REBOOT  = {  95,  95, 95 }; /* white  */
static const rgb_t C_PANIC   = { 120,  10,  0 }; /* red    */
static const rgb_t C_OFF     = {   0,   0,  0 }; /* off    */

/* Provisioning-mode blink colours.  The pixel alternates between red and blue
 * so an operator walking up to an unprovisioned board can immediately see that
 * it needs Wi-Fi credentials supplied. */
static const rgb_t C_PROV_RED  = { 120,  10,   0 }; /* red    */
static const rgb_t C_PROV_BLUE = {  12,  12,  90 }; /* blue   */

/* Alternate the red/blue provisioning blink every this many render frames.
 * At LED_REFRESH_MS/frame a step of 10 is ~200 ms per colour. */
#define LED_PROV_TOGGLE_ITERS 10

/* ─── state ─────────────────────────────────────────────────────────────── */
static led_strip_handle_t s_led = NULL;
static SemaphoreHandle_t  s_lock = NULL;

static led_state_t s_state = LED_STATE_BOOT;

/* Reboot flash transient.  While active the renderer shows white pulses and
 * ignores state changes; when the counter runs out it reverts to s_state. */
static bool       s_reboot_active = false;
static uint32_t   s_reboot_left   = 0;

/* Last applied pixel, so solid states only refresh when they actually change. */
static uint8_t s_last_r = 0, s_last_g = 0, s_last_b = 0;

/* Set by the panic hook.  The renderer cannot be relied upon to run while the
 * CPU is in the panic handler, so the hook drives the pixel directly. */
static volatile uint8_t s_panic = 0;

/* ─── helpers ───────────────────────────────────────────────────────────── */

/* Triangle wave in [min, max] so the breathing never fully dies out. */
static uint8_t cycle_brightness(uint32_t iter)
{
    const uint32_t half = LED_CYCLE_PERIOD_ITERS / 2;
    uint32_t p = iter % LED_CYCLE_PERIOD_ITERS;
    float f = (p < half) ? (float)p / (float)half
                         : 1.0f - (float)(p - half) / (float)half;
    const uint8_t min_b = LED_BRIGHT_MAX / 5;   /* ~20% of peak */
    return (uint8_t)(min_b + (LED_BRIGHT_MAX - min_b) * f);
}

/* 6-segment HSV colour wheel.  `hue` sweeps red -> yellow -> green -> cyan ->
 * blue -> magenta -> red over its 256 steps.  Returns a full-intensity colour;
 * the caller scales it by the brightness factor.  Drives the flash-state
 * rotation so the pixel visibly cycles through the rainbow while flashing. */
static rgb_t rainbow_hue(uint8_t hue)
{
    const uint16_t x   = (uint16_t)hue * 6;          /* 0..1530 */
    const uint8_t  seg = (uint8_t)(x / 256);         /* 0..5    */
    const uint8_t  up  = (uint8_t)(x % 256);         /* rising  */
    const uint8_t  dn  = (uint8_t)(255 - (x % 256)); /* falling */
    uint8_t r = 0, g = 0, b = 0;
    switch (seg) {
        case 0: r = 255; g = up;   b = 0;    break; /* red   -> yellow  */
        case 1: r = dn;  g = 255;  b = 0;    break; /* yellow -> green  */
        case 2: r = 0;   g = 255;  b = up;   break; /* green -> cyan    */
        case 3: r = 0;   g = dn;   b = 255;  break; /* cyan  -> blue    */
        case 4: r = up;  g = 0;    b = 255;  break; /* blue  -> magenta */
        default: r = 255; g = 0;   b = dn;   break; /* magenta -> red   */
    }
    return (rgb_t){ r, g, b };
}

/* Set the pixel to `c` at the given brightness (0-255), refreshing only when the
 * effective colour actually changes. */
static void led_set(rgb_t c, uint8_t bright)
{
    uint8_t r = (uint16_t)c.r * bright / 255;
    uint8_t g = (uint16_t)c.g * bright / 255;
    uint8_t b = (uint16_t)c.b * bright / 255;

    if (r == s_last_r && g == s_last_g && b == s_last_b) {
        return;
    }
    s_last_r = r; s_last_g = g; s_last_b = b;

    led_strip_set_pixel(s_led, 0, r, g, b);
    if (led_strip_refresh(s_led) != ESP_OK) {
        ESP_LOGW(LED_TAG, "refresh failed");
    }
}

static void lock(void)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void unlock(void)
{
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

/* ─── renderer ──────────────────────────────────────────────────────────── */
static void led_render_task(void *arg)
{
    (void)arg;
    uint32_t iter = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(LED_REFRESH_MS));
        iter++;

        led_state_t state;
        bool reboot;
        lock();
        state = s_state;
        reboot = s_reboot_active;
        unlock();

        /* Panic takes precedence over everything.  The panic hook drives the
         * pixel directly, but the renderer re-asserts red here too, as a safety
         * net in case it gets scheduled after a panic that did not reset. */
        if (s_panic) {
            led_set(C_PANIC, LED_BRIGHT_MAX);
            continue;
        }

        if (reboot) {
            /* Quick white pulse: on for one step, off for the next. */
            bool on = ((iter / (LED_FLASH_STEP_MS / LED_REFRESH_MS)) % 2) != 0;
            led_set(on ? C_REBOOT : C_OFF, on ? LED_BRIGHT_MAX : 0);

            /* Count down one step (LED_FLASH_STEP_MS) at a time; LED_BLINKS * 2
             * steps (on + off per blink) keeps the flash short (~360 ms). */
            if ((iter % (LED_FLASH_STEP_MS / LED_REFRESH_MS)) == 0 && s_reboot_left > 0) {
                lock();
                if (s_reboot_left > 0) {
                    s_reboot_left--;
                    if (s_reboot_left == 0) {
                        s_reboot_active = false; /* revert to s_state */
                    }
                }
                unlock();
            }
            continue;
        }

        const uint8_t breath = cycle_brightness(iter);
        switch (state) {
            case LED_STATE_BOOT:      led_set(C_BOOT,    breath); break;   /* pulsating blue */
            case LED_STATE_OPERATIONAL: led_set(C_OPER,  LED_BRIGHT_MAX); break;
            case LED_STATE_IDLE:      led_set(C_OPER,    LED_BRIGHT_MAX); break;
            case LED_STATE_PROVISION:   /* alternating red <=> blue */
                led_set((iter / LED_PROV_TOGGLE_ITERS) % 2
                            ? C_PROV_RED : C_PROV_BLUE, LED_BRIGHT_MAX);
                break;

            case LED_STATE_ERROR:     led_set(C_PANIC,   cycle_brightness(iter)); break;  /* pulsing red */
            case LED_STATE_PANIC:     led_set(C_PANIC,   LED_BRIGHT_MAX); break;
            case LED_STATE_ERASE:     led_set(C_ERASE,   breath);         break;
            case LED_STATE_FLASH: /* rotating rainbow */
                led_set(rainbow_hue((uint8_t)((iter * LED_FLASH_HUE_STEP) & 0xFF)),
                        LED_BRIGHT_MAX);
                break;
            case LED_STATE_REBOOT:
            default:                  led_set(C_OPER,    LED_BRIGHT_MAX); break;
        }
    }
}

/* ─── public API ────────────────────────────────────────────────────────── */
esp_err_t led_state_init(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_GPIO,
        .max_leds       = LED_LED_COUNT,
        .led_model      = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags          = { .invert_out = false },
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src        = RMT_CLK_SRC_DEFAULT,
        .resolution_hz  = 10 * 1000 * 1000, /* 10 MHz tick */
        .mem_block_symbols = 0,             /* driver default */
        .flags          = { .with_dma = false },
    };

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &s_led));

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(LED_TAG, "mutex create failed");
        led_strip_del(s_led);
        s_led = NULL;
        return ESP_FAIL;
    }

    s_state = LED_STATE_BOOT;
    s_last_r = s_last_g = s_last_b = 0;

    BaseType_t ret = xTaskCreate(led_render_task, "led_state", 3072,
                                 NULL, 6, NULL);
    if (ret != pdTRUE) {
        ESP_LOGE(LED_TAG, "render task create failed");
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        led_strip_del(s_led);
        s_led = NULL;
        return ESP_FAIL;
    }

    /* Show boot immediately (the render task may not have run yet). */
    led_set(C_BOOT, LED_BRIGHT_MAX);
    ESP_LOGI(LED_TAG, "status LED on GPIO%d ready", LED_GPIO);
    return ESP_OK;
}

void led_state_set(led_state_t state)
{
    lock();
    s_state = state;
    unlock();
}

void led_state_reboot_flash(void)
{
    lock();
    /* Revert to the current state once the flash finishes. */
    s_reboot_active = true;
    s_reboot_left = LED_FLASH_BLINKS * 2;
    unlock();
}

/* ─── panic hook ────────────────────────────────────────────────────────── */
/*
 * Runs in the restricted panic context (interrupts cleared, no malloc /
 * FreeRTOS).  We only flip a flag and drive the pixel directly, since the
 * renderer task cannot be counted on to run while the CPU is panicking.  The
 * RMT transfer of a single pixel is quick and the panic handler feeds the WDT
 * around us, so this is safe.
 */
static esp_err_t led_state_panic_handler(void *user_arg, void *ctx)
{
    (void)user_arg;
    (void)ctx;

    s_panic = 1;
    if (s_led != NULL) {
        led_strip_set_pixel(s_led, 0,
                            (uint16_t)C_PANIC.r * LED_BRIGHT_MAX / 255,
                            (uint16_t)C_PANIC.g * LED_BRIGHT_MAX / 255,
                            (uint16_t)C_PANIC.b * LED_BRIGHT_MAX / 255);
        led_strip_refresh(s_led);
    }
    return ESP_OK;
}
ESP_PANIC_HANDLER_REGISTER(led_state_panic_handler, 10);
