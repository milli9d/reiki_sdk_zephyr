/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file spotify.h
 * @brief Spotify Web API client thread and the now-playing state it publishes.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "art.h"

/** What the device is doing, for the UI to explain. */
enum spotify_status {
    SPOTIFY_NEED_WIFI,  /**< no Wi-Fi details stored */
    SPOTIFY_CONNECTING, /**< joining Wi-Fi */
    SPOTIFY_NEED_LOGIN, /**< no app or user token stored */
    SPOTIFY_IDLE,       /**< logged in, nothing playing */
    SPOTIFY_PLAYING,    /**< a track is loaded (playing or paused) */
    SPOTIFY_ERROR,      /**< see status_text */
};

/** Player controls the UI can send. */
enum spotify_cmd {
    SPOTIFY_CMD_TOGGLE,   /**< play if paused, pause if playing */
    SPOTIFY_CMD_NEXT,     /**< skip to the next track */
    SPOTIFY_CMD_PREVIOUS, /**< back to the previous track */
    SPOTIFY_CMD_VOL_UP,   /**< volume up one step */
    SPOTIFY_CMD_VOL_DOWN, /**< volume down one step */
    SPOTIFY_CMD_SHUFFLE,  /**< turn shuffle on or off */
    SPOTIFY_CMD_REPEAT,   /**< repeat off, then all, then one */
};

/** Repeat mode, in the order the control steps through. */
enum spotify_repeat {
    SPOTIFY_REPEAT_OFF,
    SPOTIFY_REPEAT_ALL, /**< the playlist or album */
    SPOTIFY_REPEAT_ONE, /**< the current track */
};

/** Volume change per swipe, in percent. */
#define SPOTIFY_VOLUME_STEP 10

/** Snapshot of the player, copied out for the UI. */
struct now_playing {
    uint32_t                version;         /**< bumps on every change */
    enum spotify_status     status;          /**< overall state */
    char                    status_text[96]; /**< detail for errors and setup hints */
    char                    title[128];      /**< track name */
    char                    artist[128];     /**< artists, comma separated */
    char                    album[128];      /**< album name */
    bool                    is_playing;      /**< playback running */
    uint32_t                progress_ms;     /**< position at @ref stamp_ms */
    uint32_t                duration_ms;     /**< track length */
    int64_t                 stamp_ms;        /**< k_uptime_get() when progress was read */
    int                     volume;          /**< device volume 0-100, -1 if unknown */
    bool                    supports_volume; /**< the device accepts volume changes */
    bool                    shuffle;         /**< shuffle is on */
    enum spotify_repeat     repeat;          /**< repeat mode */
    uint32_t                art_version;     /**< bumps when the cover changes */
    const struct art_image* art;             /**< current cover, NULL if none */
};

/**
 * @brief Start the client thread.
 */
void spotify_start(void);

/**
 * @brief Copy the current state if it changed since @p since.
 *
 * @param[out]  out         receives the state
 * @param[in]   since       version the caller already has
 *
 * @return true if @p out was updated
 */
bool spotify_get(struct now_playing* out, uint32_t since);

/**
 * @brief Drop all cached album art, in flash and in memory.
 *
 * Done by the client thread, so this returns before it happens.
 */
void spotify_clear_art_cache(void);

/**
 * @brief Jump to a position in the current track; the UI is updated at once.
 *
 * @param[in]   position_ms where to play from
 */
void spotify_seek(uint32_t position_ms);

/**
 * @brief Queue a player control; the UI is updated optimistically.
 *
 * @param[in]   cmd         control to send
 */
void spotify_send(enum spotify_cmd cmd);
