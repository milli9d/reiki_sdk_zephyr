/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file invert.h
 * @brief Upside-down screen, kept in flash and set with `spotify invert`.
 *
 * Either fixed, or following the accelerometer.
 *
 * The panel cannot turn the picture by itself, so pixels are turned as they
 * are flushed; LVGL turns the touches.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/** How the orientation is chosen; the values are what flash holds. */
enum invert_mode {
    INVERT_OFF,
    INVERT_ON,
    INVERT_AUTO, /**< whichever way up the board is held */
};

/**
 * @brief Apply the stored setting and follow later changes.
 *
 * Call on the LVGL thread, after settings are initialised.
 */
void invert_init(void);

/**
 * @brief The mode asked for.
 */
enum invert_mode invert_get(void);

/**
 * @brief Whether the screen is upside down now.
 */
bool invert_active(void);

/**
 * @brief The last accelerometer reading, in mm/s^2.
 *
 * @param[out]  mm_s2       X, Y and Z
 *
 * @return false if the sensor has not been read
 */
bool invert_gravity(int32_t mm_s2[3]);

/**
 * @brief Change and store the mode; safe from any thread.
 *
 * @param[in]   mode        how to choose the orientation
 *
 * @return 0 on success, negative errno if it was not saved
 */
int invert_set(enum invert_mode mode);
