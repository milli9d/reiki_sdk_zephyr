/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file cover_store.h
 * @brief Cover JPEGs cached in flash, evicting the least recently used.
 *
 * Survives reboots. Use order is kept in RAM, so after a reboot it starts from
 * the order the covers were written; recording every use would wear the flash.
 *
 * Not thread safe: call from one thread.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Open the partition and index what it holds.
 *
 * @return 0 on success, negative errno otherwise (the other calls then do nothing)
 */
int cover_store_init(void);

/**
 * @brief Forget every cached cover.
 *
 * @return how many were erased
 */
int cover_store_clear(void);

/**
 * @brief Whether a cover is cached, without reading it or counting it as used.
 */
bool cover_store_has(const char* url);

/**
 * @brief Read a cached cover.
 *
 * @param[in]   url         image URL
 * @param[out]  buf         receives the JPEG
 * @param[in]   cap         size of @p buf
 *
 * @return length of the JPEG, 0 when not cached
 */
size_t cover_store_load(const char* url, uint8_t* buf, size_t cap);

/**
 * @brief Cache a cover.
 *
 * Erasing and writing flash stalls PSRAM for short stretches, so call this
 * after the cover is on screen.
 *
 * @param[in]   url         image URL
 * @param[in]   data        JPEG
 * @param[in]   len         length of @p data; too large for a slot is ignored
 */
void cover_store_save(const char* url, const uint8_t* data, size_t len);
