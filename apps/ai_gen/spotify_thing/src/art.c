/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <libs/tjpgd/tjpgd.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(art, LOG_LEVEL_INF);

#include "art.h"

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

/* TJpgDec work area; JD_FASTDECODE needs about 10 KB */
#define WORK_POOL_SIZE 10240

/** Decode session state handed to the TJpgDec callbacks. */
struct art_session {
    const uint8_t*    src;   /**< JPEG data */
    size_t            len;   /**< JPEG length */
    size_t            pos;   /**< read position */
    struct art_image* out;   /**< destination */
    int               off_x; /**< crop offset into the source */
    int               off_y;
    uint64_t          sum[3]; /**< RGB sums for the average colour */
    uint32_t          count;  /**< pixels summed */
};

static uint8_t work_pool[WORK_POOL_SIZE] __aligned(4);

/* ========================================================================= */
/* TJpgDec Callbacks */
/* ========================================================================= */

/**
 * @brief TJpgDec input: read or skip bytes of the JPEG stream.
 *
 * @param[in]   jd          decoder; device points at struct art_session
 * @param[out]  buf         destination, or NULL to skip
 * @param[in]   n           bytes wanted
 *
 * @return bytes read or skipped
 */
static size_t art_in(JDEC* jd, uint8_t* buf, size_t n)
{
    struct art_session* s = jd->device;

    n = MIN(n, s->len - s->pos);
    if (buf != NULL) {
        memcpy(buf, s->src + s->pos, n);
    }
    s->pos += n;

    return n;
}

/**
 * @brief TJpgDec output: store one decoded BGR888 block as RGB565.
 *
 * LVGL's copy of TJpgDec writes blue first, matching its own RGB888 layout.
 *
 * @param[in]   jd          decoder; device points at struct art_session
 * @param[in]   bitmap      BGR888 pixels of @p rect
 * @param[in]   rect        block position in the source image
 *
 * @return 1 to continue decoding
 */
static int art_out(JDEC* jd, void* bitmap, JRECT* rect)
{
    struct art_session* s   = jd->device;
    const uint8_t*      bgr = bitmap;

    for (int y = rect->top; y <= rect->bottom; y++) {
        int dy = y - s->off_y;

        for (int x = rect->left; x <= rect->right; x++, bgr += 3) {
            int     dx = x - s->off_x;
            uint8_t r = bgr[2], g = bgr[1], b = bgr[0];

            if (dx < 0 || dy < 0 || dx >= ART_SIZE || dy >= ART_SIZE) {
                continue;
            }

            s->out->pixels[dy * ART_SIZE + dx] =
                ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);

            /* Every 4th pixel is plenty for the average */
            if (((dx | dy) & 3) == 0) {
                s->sum[0] += r;
                s->sum[1] += g;
                s->sum[2] += b;
                s->count++;
            }
        }
    }

    return 1;
}

/* ========================================================================= */
/* Public API */
/* ========================================================================= */

int art_decode(const uint8_t* jpeg, size_t len, struct art_image* out)
{
    struct art_session s = {
        .src = jpeg,
        .len = len,
        .out = out,
    };
    JDEC    jd;
    JRESULT res;

    res = jd_prepare(&jd, art_in, work_pool, sizeof(work_pool), &s);
    if (res != JDR_OK) {
        LOG_WRN("JPEG header rejected (%d); progressive?", res);
        return -EINVAL;
    }

    /* Centre-crop larger images, letterbox smaller ones on black */
    s.off_x = ((int)jd.width - ART_SIZE) / 2;
    s.off_y = ((int)jd.height - ART_SIZE) / 2;
    if (jd.width < ART_SIZE || jd.height < ART_SIZE) {
        memset(out->pixels, 0, ART_SIZE * ART_SIZE * sizeof(uint16_t));
    }

    res = jd_decomp(&jd, art_out, 0);
    if (res != JDR_OK) {
        LOG_WRN("JPEG decode failed (%d)", res);
        return -EINVAL;
    }

    if (s.count > 0) {
        out->avg_rgb = ((uint32_t)(s.sum[0] / s.count) << 16) |
                       ((uint32_t)(s.sum[1] / s.count) << 8) | (uint32_t)(s.sum[2] / s.count);
    } else {
        out->avg_rgb = 0x202020;
    }

    LOG_INF("Decoded %ux%u cover, average #%06x", jd.width, jd.height, out->avg_rgb);
    return 0;
}
