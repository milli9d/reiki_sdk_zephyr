/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(buttons, LOG_LEVEL_INF);

#include "buttons.h"

#define USER_NODE DT_PATH(zephyr_user)

/** In the order of the BUTTON_* bits. */
static const struct gpio_dt_spec keys[] = {
    GPIO_DT_SPEC_GET(USER_NODE, shuffle_button_gpios),
    GPIO_DT_SPEC_GET(USER_NODE, repeat_button_gpios),
};

static uint32_t last_sample;
static uint32_t debounced;

/**
 * @brief Read all keys; a key that cannot be read counts as released.
 */
static uint32_t sample(void)
{
    uint32_t bits = 0;

    for (int i = 0; i < ARRAY_SIZE(keys); i++) {
        if (gpio_is_ready_dt(&keys[i]) && gpio_pin_get_dt(&keys[i]) > 0) {
            bits |= BIT(i);
        }
    }
    return bits;
}

void buttons_init(void)
{
    for (int i = 0; i < ARRAY_SIZE(keys); i++) {
        if (!gpio_is_ready_dt(&keys[i]) || gpio_pin_configure_dt(&keys[i], GPIO_INPUT) < 0) {
            LOG_WRN("Key %d unavailable", i);
        }
    }

    /* A key held now is not a press */
    last_sample = sample();
    debounced   = last_sample;
    if (debounced != 0) {
        LOG_WRN("Keys read as pressed at start: 0x%x", debounced);
    }
}

uint32_t buttons_poll(void)
{
    uint32_t now     = sample();
    uint32_t pressed = 0;

    /* Two equal samples in a row are a settled level */
    if (now == last_sample) {
        pressed   = now & ~debounced;
        debounced = now;
    }
    last_sample = now;

    return pressed;
}
