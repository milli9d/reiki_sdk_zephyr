/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file ui.h
 * @brief LVGL now-playing screen. Call only from the LVGL thread.
 */

#pragma once

/**
 * @brief Build the screen.
 */
void ui_init(void);

/**
 * @brief Pull the latest player state and refresh the widgets.
 */
void ui_update(void);
