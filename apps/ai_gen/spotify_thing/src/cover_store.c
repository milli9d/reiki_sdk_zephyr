/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(cover_store, LOG_LEVEL_INF);

#include "cover_store.h"

/* ========================================================================= */
/* Configuration */
/* ========================================================================= */

#define SLOT_SIZE   (96 * 1024)
#define SLOT_COUNT  (PARTITION_SIZE(covers_partition) / SLOT_SIZE)
#define SECTOR_SIZE 4096
#define DATA_OFFSET 256 /* the header sits in front of the JPEG */
#define MAGIC       0x52564F43 /* "COVR" */
#define URL_MAX     160

/** On flash, written after the data so a cut-off write leaves no entry. */
struct header {
    uint32_t magic;
    uint32_t seq; /**< write order */
    uint32_t len;
    uint32_t crc; /**< of the JPEG */
    char     url[URL_MAX];
};

BUILD_ASSERT(sizeof(struct header) <= DATA_OFFSET);

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

static const struct flash_area* area;

/** Per slot: hash of the URL, and when it was last used (0: empty). */
static struct {
    uint32_t hash;
    uint32_t used;
} slots[SLOT_COUNT];

static uint32_t use_clock;

/* ========================================================================= */
/* Helpers */
/* ========================================================================= */

static uint32_t hash_of(const char* url)
{ return crc32_ieee((const uint8_t*)url, strlen(url)); }

static int read_header(int i, struct header* h)
{
    int ret = flash_area_read(area, i * SLOT_SIZE, h, sizeof(*h));

    if (ret < 0) {
        return ret;
    }
    h->url[URL_MAX - 1] = '\0';

    return (h->magic == MAGIC && h->len <= SLOT_SIZE - DATA_OFFSET) ? 0 : -ENOENT;
}

/**
 * @brief Slot holding @p url, or -1. Fills @p h when found.
 */
static int find(const char* url, struct header* h)
{
    uint32_t hash = hash_of(url);

    for (int i = 0; i < SLOT_COUNT; i++) {
        if (slots[i].used != 0 && slots[i].hash == hash && read_header(i, h) == 0 &&
            strcmp(h->url, url) == 0) {
            return i;
        }
    }
    return -1;
}

/* ========================================================================= */
/* Public API */
/* ========================================================================= */

int cover_store_init(void)
{
    struct header h;
    int           count = 0;
    int           ret   = flash_area_open(PARTITION_ID(covers_partition), &area);

    if (ret < 0) {
        LOG_WRN("No flash cache (%d)", ret);
        area = NULL;
        return ret;
    }

    for (int i = 0; i < SLOT_COUNT; i++) {
        if (read_header(i, &h) == 0) {
            slots[i].hash = hash_of(h.url);
            slots[i].used = h.seq;
            use_clock     = MAX(use_clock, h.seq);
            count++;
        }
    }
    LOG_INF("%d of %d covers cached in flash", count, (int)SLOT_COUNT);

    return 0;
}

int cover_store_clear(void)
{
    int count = 0;

    for (int i = 0; area != NULL && i < SLOT_COUNT; i++) {
        if (slots[i].used == 0) {
            continue;
        }
        /* Erasing the sector with the header is enough to drop the entry */
        if (flash_area_erase(area, i * SLOT_SIZE, SECTOR_SIZE) < 0) {
            LOG_WRN("Flash erase failed");
            continue;
        }
        slots[i].used = 0;
        count++;
        k_msleep(5);
    }

    return count;
}

bool cover_store_has(const char* url)
{
    struct header h;

    return area != NULL && find(url, &h) >= 0;
}

size_t cover_store_load(const char* url, uint8_t* buf, size_t cap)
{
    struct header h;
    int           i = (area != NULL) ? find(url, &h) : -1;

    if (i < 0 || h.len > cap ||
        flash_area_read(area, i * SLOT_SIZE + DATA_OFFSET, buf, h.len) < 0) {
        return 0;
    }
    if (crc32_ieee(buf, h.len) != h.crc) {
        LOG_WRN("Cached cover is corrupt");
        slots[i].used = 0;
        return 0;
    }
    slots[i].used = ++use_clock;

    return h.len;
}

void cover_store_save(const char* url, const uint8_t* data, size_t len)
{
    /* The source is in PSRAM, unreachable while the flash is being written */
    static uint8_t chunk[512] __aligned(4);
    struct header  h      = { .magic = MAGIC, .len = len };
    int            victim = 0;
    off_t          base;

    if (area == NULL || len > SLOT_SIZE - DATA_OFFSET || strlen(url) >= URL_MAX ||
        find(url, &h) >= 0) {
        return;
    }

    for (int i = 1; i < SLOT_COUNT; i++) {
        if (slots[i].used < slots[victim].used) {
            victim = i;
        }
    }
    base               = victim * SLOT_SIZE;
    slots[victim].used = 0;

    /* A sector at a time, with a pause so the screen and touch keep going */
    for (size_t at = 0; at < DATA_OFFSET + len; at += SECTOR_SIZE) {
        if (flash_area_erase(area, base + at, SECTOR_SIZE) < 0) {
            LOG_WRN("Flash erase failed");
            return;
        }
        k_msleep(5);
    }

    for (size_t at = 0; at < len; at += sizeof(chunk)) {
        size_t n = MIN(sizeof(chunk), len - at);

        memset(chunk, 0xFF, sizeof(chunk));
        memcpy(chunk, data + at, n);
        if (flash_area_write(area, base + DATA_OFFSET + at, chunk, ROUND_UP(n, 4)) < 0) {
            LOG_WRN("Flash write failed");
            return;
        }
    }

    h     = (struct header){ .magic = MAGIC, .seq = ++use_clock, .len = len };
    h.crc = crc32_ieee(data, len);
    strcpy(h.url, url);
    memcpy(chunk, &h, sizeof(h));
    if (flash_area_write(area, base, chunk, ROUND_UP(sizeof(h), 4)) < 0) {
        LOG_WRN("Flash write failed");
        return;
    }

    slots[victim].hash = hash_of(url);
    slots[victim].used = use_clock;
}
