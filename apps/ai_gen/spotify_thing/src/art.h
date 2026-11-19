/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file art.h
 * @brief Album art: baseline JPEG decode to RGB565 with an average colour.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

/** Edge length of the square art the UI shows; Spotify's middle image size. */
#define ART_SIZE 300

/** A decoded cover. */
struct art_image {
    uint16_t* pixels;  /**< ART_SIZE x ART_SIZE RGB565, row-major */
    uint32_t  avg_rgb; /**< average colour, 0xRRGGBB */
};

/**
 * @brief Decode a JPEG into @p out, centred and cropped to ART_SIZE.
 *
 * Progressive JPEGs are not supported.
 *
 * @param[in]   jpeg        JPEG data
 * @param[in]   len         length of @p jpeg
 * @param[out]  out         pixels (caller allocated) and average colour
 *
 * @return 0 on success, -EINVAL if the image cannot be decoded
 */
int art_decode(const uint8_t* jpeg, size_t len, struct art_image* out);
