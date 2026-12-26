/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file buttons.h
 * @brief The board's two keys, polled and debounced.
 *
 * BOOT is on GPIO0. PWR goes to the power chip and is mirrored on the IO
 * expander, which has no interrupt line here, so both are polled.
 */

#pragma once

#include <stdint.h>

#define BUTTON_SHUFFLE BIT(0) /**< BOOT key */
#define BUTTON_REPEAT  BIT(1) /**< PWR key */

/**
 * @brief Configure the key inputs.
 */
void buttons_init(void);

/**
 * @brief Sample the keys; call every few tens of milliseconds.
 *
 * @return BUTTON_* bits of keys newly pressed
 */
uint32_t buttons_poll(void);
