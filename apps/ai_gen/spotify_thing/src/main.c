/*
 * Copyright (c) 2026 Milind Singh
 *
 * SPDX-License-Identifier: MIT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/**
 * @file main.c
 * @brief Spotify Thing: now playing with album art and touch controls.
 *
 * The board joins Wi-Fi and talks to the Spotify Web API over TLS itself.
 * Login details live in flash and are entered on the serial shell; see
 * creds.h. The LVGL screen runs on this thread, the API client on its own.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <lvgl.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#include "creds.h"
#include "https.h"
#include "invert.h"
#include "spotify.h"
#include "ui.h"
#include "wifi.h"

/* ========================================================================= */
/* Configuration */
/* ========================================================================= */

/* Panel brightness, 0-255 */
#define BRIGHTNESS_ACTIVE  204 /* 80 % */
#define BRIGHTNESS_IDLE    128 /* 50 % */
#define BRIGHTNESS_AWAY    77  /* 30 % */
#define IDLE_AFTER_MS      15000
#define AWAY_AFTER_MS      (5 * 60 * 1000)

#define FADE_PERIOD_MS     20
#define FADE_DOWN_STEP     2  /* dims over about 0.8 s */
#define FADE_UP_STEP       16 /* wakes in about 0.1 s */

#define UI_PERIOD_MS       10

/* ========================================================================= */
/* Brightness */
/* ========================================================================= */

/**
 * @brief Fade towards the brightness that suits how long it has been idle.
 *
 * @param[in]   t           timer, with the display device as its user data
 */
static void on_fade_timer(lv_timer_t* t)
{
    static int level = BRIGHTNESS_ACTIVE;
    uint32_t   idle_ms = lv_display_get_inactive_time(NULL);
    int        target;

    if (idle_ms < IDLE_AFTER_MS) {
        target = BRIGHTNESS_ACTIVE;
    } else {
        target = (idle_ms < AWAY_AFTER_MS) ? BRIGHTNESS_IDLE : BRIGHTNESS_AWAY;
    }
    if (level == target) {
        return;
    }

    level = (level < target) ? MIN(level + FADE_UP_STEP, target)
                             : MAX(level - FADE_DOWN_STEP, target);
    display_set_brightness(lv_timer_get_user_data(t), (uint8_t)level);
}

/* ========================================================================= */
/* Application */
/* ========================================================================= */

/**
 * @brief Bring up storage, networking and the client, then run the UI.
 *
 * @return 0 when the display is missing, otherwise never returns
 */
int main(void)
{
    const struct device* disp = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

    if (!device_is_ready(disp)) {
        LOG_ERR("Display not ready");
        return 0;
    }

    if (creds_init() < 0) {
        LOG_WRN("Stored login details unavailable");
    }
    if (https_init() < 0 || wifi_init() < 0) {
        LOG_ERR("Network setup failed");
    }

    invert_init();
    ui_init();
    lv_timer_handler();
    display_set_brightness(disp, BRIGHTNESS_ACTIVE);
    display_blanking_off(disp);
    lv_timer_create(on_fade_timer, FADE_PERIOD_MS, (void*)disp);

    spotify_start();
    LOG_INF("Ready. Type 'spotify' on the shell to set up.");

    while (true) {
        uint32_t next;

        ui_update();
        next = lv_timer_handler();
        k_msleep(MIN(next, UI_PERIOD_MS));
    }

    return 0;
}
