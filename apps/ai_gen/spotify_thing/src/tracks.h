/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file tracks.h
 * @brief The current track and its neighbours, so a skip can be shown at once.
 *
 * The tracks ahead come from Spotify's queue. Spotify has no call for the
 * previous one, so it is remembered from what has played since boot.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/** Tracks that can be stepped back through. */
#define TRACKS_HISTORY_LEN 8

/** Tracks known ahead of the current one. */
#define TRACKS_AHEAD_LEN 4

/** What is needed to show a track; an empty id means "not known". */
struct track {
    char     id[64];
    char     title[128];
    char     artist[128];
    char     album[128];
    char     art_url[160];
    uint32_t duration_ms;
};

/** The player's neighbourhood. */
struct tracks {
    struct track current;
    struct track next[TRACKS_AHEAD_LEN];      /**< soonest first */
    int          ahead;                       /**< used entries of @ref next */
    struct track history[TRACKS_HISTORY_LEN]; /**< oldest first */
    int          count;                       /**< used entries of @ref history */
};

/**
 * @brief Forget everything.
 */
void tracks_reset(struct tracks* t);

/**
 * @brief Record the track Spotify says is current.
 *
 * @param[in,out] t         neighbourhood
 * @param[in]   now         the reported track
 */
void tracks_observe(struct tracks* t, const struct track* now);

/**
 * @brief Replace the tracks ahead, e.g. from a freshly read queue.
 *
 * @param[in,out] t         neighbourhood
 * @param[in]   next        soonest first
 * @param[in]   n           entries in @p next; extras are ignored
 */
void tracks_set_next(struct tracks* t, const struct track* next, int n);

/**
 * @brief Step to the next track.
 *
 * @return false, leaving @p t unchanged, when the next track is not known
 */
bool tracks_skip_next(struct tracks* t);

/**
 * @brief Step back to the previous track.
 *
 * @return false, leaving @p t unchanged, when there is no history
 */
bool tracks_skip_previous(struct tracks* t);

/**
 * @brief The track a step back would show.
 *
 * @return the track, or NULL when there is no history
 */
const struct track* tracks_previous(const struct tracks* t);
