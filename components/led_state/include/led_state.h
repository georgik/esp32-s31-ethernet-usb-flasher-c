/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Onboard status LED (single WS2812 RGB pixel on GPIO60) states.
 *
 * The LED is a single addressable pixel driven by RMT.  All colours are kept at
 * a low brightness (~20%) because the S31 coreboard pixel is quite bright.
 *
 *  - LED_STATE_BOOT        solid blue    - initial boot, cluster-comms not up yet
 *  - LED_STATE_OPERATIONAL solid green   - DHCP acquired, board is operational
 *  - LED_STATE_ERASE       cycling orange- erasing the target flash region
 *  - LED_STATE_FLASH       cycling green - writing firmware to the target
 *  - LED_STATE_REBOOT      quick white flash - target reboot requested
 *  - LED_STATE_IDLE        solid green   - flashed, idle, waiting for another job
 *  - LED_STATE_ERROR       pulsing red   - a flash job failed (target/link error)
 *  - LED_STATE_PANIC       solid red     - panic / crash
 *  - LED_STATE_PROVISION   alternating   - no Ethernet + not provisioned; the operator
 *                                          should supply Wi-Fi credentials via the
 *                                          ESP SoftAP Prov app (red <=> blue)
 *                                          alternating red/blue
 */
typedef enum {
    LED_STATE_BOOT,
    LED_STATE_OPERATIONAL,
    LED_STATE_ERASE,
    LED_STATE_FLASH,
    LED_STATE_REBOOT,
    LED_STATE_IDLE,
    LED_STATE_ERROR,
    LED_STATE_PANIC,
    LED_STATE_PROVISION,
} led_state_t;

/**
 * @brief Initialise the status LED and start its rendering task.
 *
 * Configures the RMT-driven WS2812 on GPIO60 and starts a low-priority task
 * that continuously renders the current state.  On entry the LED shows BOOT
 * (solid blue) until the caller moves it to a later state.
 *
 * @return
 *      - ESP_OK               on success
 *      - ESP_ERR_NO_MEM       if the RMT device could not be created
 *      - ESP_ERR_INVALID_ARG  if the pin is not RMT-capable
 */
esp_err_t led_state_init(void);

/**
 * @brief Set the persistent status-LED state.
 *
 * Thread-safe: may be called from any task (for example the flash worker).  The
 * rendering task picks the new state up on its next frame.
 *
 * @param state  the state to show.
 */
void led_state_set(led_state_t state);

/**
 * @brief Trigger the "target reboot" white-flash animation.
 *
 * A short, self-contained white flash that reverts to the previously set state
 * once it finishes.  Call this right after issuing the target reset so the
 * operator sees the target reboot.
 */
void led_state_reboot_flash(void);

#ifdef __cplusplus
}
#endif
