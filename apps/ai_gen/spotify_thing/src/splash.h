/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file splash.h
 * @brief Boot animation: the Spotify mark drawn from LVGL shapes.
 */

#pragma once

/**
 * @brief Play the animation over the screen; it removes itself when done.
 *
 * Runs from the LVGL timer handler, so it returns at once.
 */
void splash_show(void);
