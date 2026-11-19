/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file creds.h
 * @brief Wi-Fi and Spotify login details, kept in flash via Zephyr settings.
 *
 * Set from the serial shell:
 *
 *   spotify wifi <ssid> <password>
 *   spotify app <client_id> <client_secret>
 *   spotify login                 (prints the authorisation URL)
 *   spotify code <redirected URL or code>
 *   spotify status | logout | forget
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>

#define CREDS_SSID_MAX     32
#define CREDS_PSK_MAX      64
#define CREDS_ID_MAX       64
#define CREDS_SECRET_MAX   64
#define CREDS_TOKEN_MAX    320
#define CREDS_URI_MAX      128
#define CREDS_AUTHCODE_MAX 512

/** Default redirect URI; must match the Spotify developer dashboard exactly. */
#define SPOTIFY_REDIRECT_URI "http://127.0.0.1:8888/callback"

/** Snapshot of all stored login details. */
struct creds {
    char ssid[CREDS_SSID_MAX + 1];            /**< Wi-Fi network name */
    char psk[CREDS_PSK_MAX + 1];              /**< Wi-Fi password, empty for open */
    char client_id[CREDS_ID_MAX + 1];         /**< Spotify app client ID */
    char client_secret[CREDS_SECRET_MAX + 1]; /**< Spotify app client secret */
    char refresh_token[CREDS_TOKEN_MAX + 1];  /**< long-lived user token */
    char redirect_uri[CREDS_URI_MAX + 1];     /**< empty for SPOTIFY_REDIRECT_URI */
};

/**
 * @brief Load the stored details from flash.
 *
 * @return 0 on success, negative errno otherwise
 */
int creds_init(void);

/**
 * @brief Copy the current details.
 *
 * @param[out]  out         filled with the stored details
 */
void creds_get(struct creds* out);

/**
 * @brief Store a new refresh token, as rotated by Spotify.
 *
 * @param[in]   token       refresh token, empty to clear
 *
 * @return 0 on success, negative errno otherwise
 */
int creds_set_refresh_token(const char* token);

/**
 * @brief Register a function called whenever the details change.
 *
 * Called from the shell thread or the caller of creds_set_refresh_token();
 * keep it short.
 *
 * @param[in]   fn          listener, or NULL
 */
void creds_set_listener(void (*fn)(void));

/**
 * @brief The redirect URI in effect.
 *
 * @param[in]   c           stored details
 *
 * @return the stored URI, or SPOTIFY_REDIRECT_URI when none is stored
 */
const char* creds_redirect_uri(const struct creds* c);

/**
 * @brief Percent-encode @p in for use in a query string or form body.
 *
 * @param[out]  out         destination, always NUL terminated
 * @param[in]   len         size of @p out
 * @param[in]   in          text to encode
 *
 * @return 0 on success, -ENOMEM if @p out is too small
 */
int creds_url_encode(char* out, size_t len, const char* in);

/**
 * @brief Take a pending authorisation code entered with `spotify code`.
 *
 * @param[out]  code        receives the code, NUL terminated
 * @param[in]   len         size of @p code
 *
 * @return true if a code was pending
 */
bool creds_take_auth_code(char* code, size_t len);
