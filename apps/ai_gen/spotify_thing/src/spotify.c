/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/multi_heap/shared_multi_heap.h>
#include <zephyr/sys/base64.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(spotify, LOG_LEVEL_INF);

#include "art.h"
#include "cover_store.h"
#include "creds.h"
#include "https.h"
#include "mjson.h"
#include "spotify.h"
#include "tracks.h"
#include "wifi.h"

/* ========================================================================= */
/* Configuration */
/* ========================================================================= */

#define ACCOUNTS_HOST "accounts.spotify.com"
#define API_HOST      "api.spotify.com"
#define FORM_CTYPE    "application/x-www-form-urlencoded"

#define POLL_PLAYING_MS 500   /* poll while a track plays */
#define POLL_IDLE_MS    1000  /* poll while paused or idle */
#define POLL_AFTER_CMD  100   /* re-read the player shortly after a control */
#define RETRY_WIFI_MS   1000  /* wait after a failed Wi-Fi join */
#define RETRY_ERROR_MS  2000  /* wait after server or network errors */
#define RETRY_LIMIT_MS  5000  /* back off when rate limited */
#define WIFI_TIMEOUT_MS 20000
#define TOKEN_MARGIN_MS 60000 /* refresh this long before the token expires */
#define VOLUME_HOLD_MS  1500  /* keep a swiped volume over stale poll results */

#define SKIP_HOLD_MS    2500  /* keep a skipped-to track over stale poll results */
#define SEEK_HOLD_MS    2000  /* likewise a sought-to position */
#define QUEUE_PERIOD_MS 10000 /* re-read the queue, it can be edited any time */

/* The queue response lists 20 full tracks, each naming every market */
#define JSON_BUF_SIZE (256 * 1024)
#define JPEG_BUF_SIZE (160 * 1024)
#define JSON_TOKENS   20000
/* Covers kept ready on each side of the current track */
#define COVER_WINDOW  4
/* The window, the current cover and two spare to decode into */
#define COVER_SLOTS   (2 * COVER_WINDOW + 3)
/* Queue entries whose covers are saved to flash ahead of time */
#define BACKLOG_LEN   20

#define THREAD_STACK_SIZE 16384
#define THREAD_PRIORITY   7

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

/** Message for the client thread: a control, or just a wake-up. */
enum spotify_msg {
    MSG_TOGGLE   = SPOTIFY_CMD_TOGGLE,
    MSG_NEXT     = SPOTIFY_CMD_NEXT,
    MSG_PREVIOUS = SPOTIFY_CMD_PREVIOUS,
    MSG_VOL_UP   = SPOTIFY_CMD_VOL_UP,
    MSG_VOL_DOWN = SPOTIFY_CMD_VOL_DOWN,
    MSG_SHUFFLE  = SPOTIFY_CMD_SHUFFLE,
    MSG_REPEAT   = SPOTIFY_CMD_REPEAT,
    MSG_SEEK,
    MSG_WAKE,
};

K_MSGQ_DEFINE(spotify_msgq, sizeof(uint8_t), 8, 1);
K_THREAD_STACK_DEFINE(spotify_stack, THREAD_STACK_SIZE);
static struct k_thread spotify_thread;

/** Published state; guarded by state_lock. */
static struct now_playing state;
static K_MUTEX_DEFINE(state_lock);

/** Buffers in PSRAM. */
static char*             json_buf;
static uint8_t*          jpeg_buf;
static struct mjson_tok* json_toks;

/** Decoded covers, keyed by URL. Written by the client thread under state_lock. */
static struct cover {
    struct art_image image;
    char             url[sizeof(((struct track*)0)->art_url)]; /**< empty while unused */
    int64_t          used_ms;                                  /**< last shown or loaded */
} covers[COVER_SLOTS];

/** A downloaded JPEG, still in jpeg_buf, waiting to be written to flash. */
static char   unsaved_url[sizeof(((struct track*)0)->art_url)];
static size_t unsaved_len;

/** Covers of everything in the queue, for filling the flash cache. In PSRAM. */
static char (*backlog)[sizeof(((struct track*)0)->art_url)];
static int backlog_len;

/** Session. */
static char    access_token[512];
static int64_t token_expiry_ms;
static char    wifi_ssid[CREDS_SSID_MAX + 1];

/**
 * Neighbouring tracks, guarded by state_lock. `confirmed` is what Spotify has
 * reported; `view` is that plus any skips shown before Spotify confirms them.
 */
static struct tracks confirmed;
static struct tracks view;

/** Uptime until which a skipped-to track wins over polled values. */
static int64_t skip_hold_until;

/** The track last skipped away from; Spotify may still report it for a while. */
static char    stale_id[sizeof(((struct track*)0)->id)];
static int64_t stale_until;

/** Which track the queue was last read for, and when to read it again. */
static char    queue_for[sizeof(((struct track*)0)->id)];
static int64_t queue_due_ms;

/** Uptime until which the locally set volume wins over polled values. */
static int64_t volume_hold_until;

/** Likewise for a shuffle or repeat set with a key. */
static int64_t mode_hold_until;

/**
 * The last seek, guarded by state_lock: the track it was in, where to, and
 * until when that position wins over polled ones.
 */
static char     seek_id[sizeof(((struct track*)0)->id)];
static uint32_t seek_ms;
static int64_t  seek_hold_until;

/** Set from the shell, acted on by the client thread. */
static atomic_t clear_art_requested;

/** Spotify's names for enum spotify_repeat. */
static const char* const repeat_names[] = { "off", "context", "track" };

/* ========================================================================= */
/* State Publishing */
/* ========================================================================= */

/**
 * @brief Set the status and its explanation, then publish.
 *
 * @param[in]   status      new status
 * @param[in]   fmt         printf format for status_text
 */
static void set_status(enum spotify_status status, const char* fmt, ...)
{
    va_list ap;

    k_mutex_lock(&state_lock, K_FOREVER);
    /* Errors keep the track on screen; setup states clear it */
    if (status != SPOTIFY_PLAYING && status != SPOTIFY_ERROR) {
        state.title[0]   = '\0';
        state.artist[0]  = '\0';
        state.album[0]   = '\0';
        state.is_playing = false;
    }
    state.status = status;
    va_start(ap, fmt);
    vsnprintf(state.status_text, sizeof(state.status_text), fmt, ap);
    va_end(ap);
    state.version++;
    k_mutex_unlock(&state_lock);
}

/**
 * @brief Forget the tracks, e.g. after logging out.
 */
static void forget_tracks(void)
{
    k_mutex_lock(&state_lock, K_FOREVER);
    tracks_reset(&confirmed);
    tracks_reset(&view);
    skip_hold_until = 0;
    queue_for[0]    = '\0';
    k_mutex_unlock(&state_lock);
}

/* ========================================================================= */
/* Requests */
/* ========================================================================= */

/**
 * @brief Make an API request with the bearer token.
 *
 * @param[in]   method      HTTP method
 * @param[in]   path        API path
 * @param[out]  rsp         response; body goes to json_buf
 *
 * @return 0 when a response arrived, negative errno otherwise
 */
static int api_request(enum http_method method, const char* path, struct https_response* rsp)
{
    static char auth[sizeof(access_token) + 32];
    const char* headers[] = { auth, NULL, NULL };
    bool        bodyless  = (method == HTTP_PUT || method == HTTP_POST);

    snprintf(auth, sizeof(auth), "Authorization: Bearer %s\r\n", access_token);
    if (bodyless) {
        /* Spotify answers 411 to body-less PUT/POST without it */
        headers[1] = "Content-Length: 0\r\n";
    }

    rsp->body = (uint8_t*)json_buf;
    rsp->cap  = JSON_BUF_SIZE - 1;

    return https_request(method, API_HOST, path, headers, NULL, NULL, 0, rsp);
}

/**
 * @brief POST a form to the accounts service and parse the token response.
 *
 * @param[in]   c           stored details (client id and secret)
 * @param[in]   form        url-encoded form body
 *
 * @return 0 on success, -EACCES if the grant was rejected, negative errno otherwise
 */
static int token_request(const struct creds* c, const char* form)
{
    static char           auth[256];
    char                  idsec[CREDS_ID_MAX + CREDS_SECRET_MAX + 2];
    size_t                olen;
    const char*           headers[] = { auth, NULL };
    struct https_response rsp       = { .body = (uint8_t*)json_buf, .cap = JSON_BUF_SIZE - 1 };
    struct mjson_doc      doc;
    char                  new_refresh[CREDS_TOKEN_MAX + 1];
    int64_t               expires_in = 3600;
    int                   ret;

    snprintf(idsec, sizeof(idsec), "%s:%s", c->client_id, c->client_secret);
    strcpy(auth, "Authorization: Basic ");
    olen = strlen(auth);
    ret  = base64_encode((uint8_t*)auth + olen, sizeof(auth) - olen - 3, &olen,
                         (const uint8_t*)idsec, strlen(idsec));
    if (ret < 0) {
        return ret;
    }
    strcat(auth, "\r\n");

    ret = https_request(HTTP_POST, ACCOUNTS_HOST, "/api/token", headers, FORM_CTYPE, form,
                        strlen(form), &rsp);
    if (ret < 0) {
        return ret;
    }

    json_buf[rsp.len] = '\0';
    if (rsp.status != 200) {
        LOG_ERR("Token request: HTTP %u %s", rsp.status, json_buf);
        return (rsp.status == 400 || rsp.status == 401) ? -EACCES : -EIO;
    }

    if (mjson_parse(&doc, json_buf, rsp.len, json_toks, JSON_TOKENS) < 0 ||
        !mjson_get_str(&doc, "access_token", access_token, sizeof(access_token))) {
        LOG_ERR("Token response not understood");
        return -EIO;
    }
    mjson_get_int(&doc, "expires_in", &expires_in);
    token_expiry_ms = k_uptime_get() + expires_in * 1000;

    /* Spotify may rotate the refresh token; keep the newest in flash */
    if (mjson_get_str(&doc, "refresh_token", new_refresh, sizeof(new_refresh)) &&
        strcmp(new_refresh, c->refresh_token) != 0) {
        creds_set_refresh_token(new_refresh);
        LOG_INF("Refresh token saved to flash");
    }

    LOG_INF("Access token valid for %lld s", expires_in);
    return 0;
}

/**
 * @brief Exchange an authorisation code from `spotify code` for tokens.
 *
 * @param[in]   c           stored details
 * @param[in]   code        authorisation code
 *
 * @return 0 on success, negative errno otherwise
 */
static int exchange_code(const struct creds* c, const char* code)
{
    static char form[CREDS_AUTHCODE_MAX + CREDS_URI_MAX * 3 + 64];
    char        uri[CREDS_URI_MAX * 3 + 1];

    /* Must be the same redirect URI the login URL used */
    creds_url_encode(uri, sizeof(uri), creds_redirect_uri(c));
    snprintf(form, sizeof(form), "grant_type=authorization_code&code=%s&redirect_uri=%s", code,
             uri);
    return token_request(c, form);
}

/**
 * @brief Get a fresh access token from the stored refresh token.
 *
 * @param[in]   c           stored details
 *
 * @return 0 on success, -EACCES if the refresh token was revoked
 */
static int refresh_token(const struct creds* c)
{
    static char form[CREDS_TOKEN_MAX + 64];

    snprintf(form, sizeof(form), "grant_type=refresh_token&refresh_token=%s", c->refresh_token);
    return token_request(c, form);
}

/* ========================================================================= */
/* Album Art */
/* ========================================================================= */

/**
 * @brief Find a decoded cover. Call with state_lock held.
 *
 * @return the slot, or NULL if @p url is not cached
 */
static struct cover* find_cover(const char* url)
{
    if (url[0] == '\0') {
        return NULL;
    }
    for (int i = 0; i < COVER_SLOTS; i++) {
        if (strcmp(covers[i].url, url) == 0) {
            return &covers[i];
        }
    }
    return NULL;
}

/**
 * @brief Show a cover if it is cached. Call with state_lock held.
 */
static void publish_cover(const char* url)
{
    struct cover* c = find_cover(url);

    if (c == NULL) {
        return;
    }
    c->used_ms = k_uptime_get();
    if (state.art != &c->image) {
        state.art = &c->image;
        state.art_version++;
        state.version++;
    }
}

/**
 * @brief URL of a cover in the window around the current track. Call with
 *        state_lock held.
 *
 * @param[in]   i           0 for the current track, then +1, -1, +2, -2 ...
 *
 * @return the URL, empty when that track is not known
 */
static const char* window_url(int i)
{
    int step = (i + 1) / 2;

    if (i == 0) {
        return view.current.art_url;
    }
    if (i % 2 != 0) {
        return (step <= view.ahead) ? view.next[step - 1].art_url : "";
    }
    return (step <= view.count) ? view.history[view.count - step].art_url : "";
}

/**
 * @brief Pick the slot to overwrite: the least recently used one that is
 *        neither on screen nor in the window. Call with state_lock held.
 */
static struct cover* claim_cover(void)
{
    struct cover* best = NULL;

    for (int i = 0; i < COVER_SLOTS; i++) {
        struct cover* c      = &covers[i];
        bool          wanted = (state.art == &c->image);

        for (int k = 0; k <= 2 * COVER_WINDOW && c->url[0] != '\0'; k++) {
            wanted = wanted || strcmp(c->url, window_url(k)) == 0;
        }
        if (c->image.pixels != NULL && !wanted && (best == NULL || c->used_ms < best->used_ms)) {
            best = c;
        }
    }
    if (best != NULL) {
        /* Hidden from the UI thread until the new pixels are complete */
        best->url[0] = '\0';
    }
    return best;
}

/**
 * @brief Write the last download to flash, once it is on screen.
 */
static void save_cover(void)
{
    if (unsaved_len != 0) {
        cover_store_save(unsaved_url, jpeg_buf, unsaved_len);
        unsaved_len = 0;
    }
}

/**
 * @brief Read a cover from the server into jpeg_buf.
 *
 * @return length of the JPEG, 0 on failure
 */
static size_t download_cover(const char* url)
{
    char                  host[64];
    const char*           path;
    const char*           p;
    struct https_response rsp = { .body = jpeg_buf, .cap = JPEG_BUF_SIZE };
    int                   ret;

    if (strncmp(url, "https://", 8) != 0) {
        return 0;
    }

    p    = url + strlen("https://");
    path = strchr(p, '/');
    if (path == NULL || (size_t)(path - p) >= sizeof(host)) {
        return 0;
    }
    memcpy(host, p, path - p);
    host[path - p] = '\0';

    ret = https_request(HTTP_GET, host, path, NULL, NULL, NULL, 0, &rsp);
    if (ret < 0) {
        /* A handshake now and then fails; one more try usually works */
        ret = https_request(HTTP_GET, host, path, NULL, NULL, NULL, 0, &rsp);
    }
    if (ret < 0 || rsp.status != 200 || rsp.overflow) {
        LOG_WRN("Cover download failed (%d, HTTP %u%s)", ret, rsp.status,
                rsp.overflow ? ", too large" : "");
        return 0;
    }

    return rsp.len;
}

/**
 * @brief Decode a cover into the PSRAM cache, unless it is there, from flash
 *        when stored and from the server otherwise.
 *
 * @param[in]   url         https://i.scdn.co/... image URL
 *
 * @return true if the cover is cached on return
 */
static bool load_cover(const char* url)
{
    struct cover* c;
    int64_t       start;
    int64_t       fetched;
    size_t        len;
    bool          stored;

    k_mutex_lock(&state_lock, K_FOREVER);
    c = find_cover(url);
    k_mutex_unlock(&state_lock);
    if (c != NULL) {
        return true;
    }

    if (jpeg_buf == NULL || url[0] == '\0') {
        return false;
    }

    unsaved_len = 0;
    start       = k_uptime_get();
    len         = cover_store_load(url, jpeg_buf, JPEG_BUF_SIZE);
    stored      = len != 0;
    if (!stored) {
        len = download_cover(url);
    }
    if (len == 0) {
        return false;
    }
    fetched = k_uptime_get();

    k_mutex_lock(&state_lock, K_FOREVER);
    c = claim_cover();
    k_mutex_unlock(&state_lock);
    if (c == NULL || art_decode(jpeg_buf, len, &c->image) < 0) {
        return false;
    }

    LOG_INF("Cover: %u kB from %s in %lld ms, decoded in %lld ms", (unsigned)(len / 1024),
            stored ? "flash" : "network", fetched - start, k_uptime_get() - fetched);

    k_mutex_lock(&state_lock, K_FOREVER);
    snprintf(c->url, sizeof(c->url), "%s", url);
    c->used_ms = k_uptime_get();
    k_mutex_unlock(&state_lock);

    if (!stored) {
        snprintf(unsaved_url, sizeof(unsaved_url), "%s", url);
        unsaved_len = len;
    }

    return true;
}

/* ========================================================================= */
/* Player */
/* ========================================================================= */

/**
 * @brief Pick the image closest to ART_SIZE from an images array.
 *
 * @param[in]   doc         parsed response
 * @param[in]   images      path of the images array
 * @param[out]  url         chosen URL
 * @param[in]   len         size of @p url
 */
static void pick_image(const struct mjson_doc* doc, const char* images, char* url, size_t len)
{
    int     arr  = mjson_find(doc, images);
    int     n    = mjson_size(doc, arr);
    int64_t best = INT64_MAX;
    char    path[64];

    url[0] = '\0';
    for (int i = 0; i < n; i++) {
        int64_t w = 0;

        snprintf(path, sizeof(path), "%s.%d.width", images, i);
        mjson_get_int(doc, path, &w);
        /* Prefer the smallest image at least ART_SIZE wide */
        int64_t score = (w >= ART_SIZE) ? w - ART_SIZE : 100000 + (ART_SIZE - w);

        if (score < best) {
            best = score;
            snprintf(path, sizeof(path), "%s.%d.url", images, i);
            mjson_get_str(doc, path, url, len);
        }
    }
}

/**
 * @brief Read a track or episode object.
 *
 * @param[in]   doc         parsed response
 * @param[in]   at          path of the object, e.g. "item"
 * @param[out]  t           the track
 *
 * @return true if there is a track at @p at
 */
static bool parse_track(const struct mjson_doc* doc, const char* at, struct track* t)
{
    char    path[64];
    char    type[16] = "";
    int64_t v;

    memset(t, 0, sizeof(*t));

#define AT(suffix) (snprintf(path, sizeof(path), "%s." suffix, at), path)
    if (mjson_find(doc, AT("name")) < 0) {
        return false;
    }
    mjson_get_str(doc, path, t->title, sizeof(t->title));
    mjson_get_str(doc, AT("type"), type, sizeof(type));
    mjson_get_str(doc, AT("id"), t->id, sizeof(t->id));
    if (mjson_get_int(doc, AT("duration_ms"), &v)) {
        t->duration_ms = (uint32_t)v;
    }

    if (strcmp(type, "episode") == 0) {
        mjson_get_str(doc, AT("show.name"), t->artist, sizeof(t->artist));
        mjson_get_str(doc, AT("show.publisher"), t->album, sizeof(t->album));
        pick_image(doc, AT("images"), t->art_url, sizeof(t->art_url));
    } else {
        int n = MIN(mjson_size(doc, mjson_find(doc, AT("artists"))), 3);

        for (int i = 0; i < n; i++) {
            char   name[64];
            size_t used = strlen(t->artist);

            snprintf(path, sizeof(path), "%s.artists.%d.name", at, i);
            mjson_get_str(doc, path, name, sizeof(name));
            snprintf(t->artist + used, sizeof(t->artist) - used, "%s%s", i ? ", " : "", name);
        }
        mjson_get_str(doc, AT("album.name"), t->album, sizeof(t->album));
        pick_image(doc, AT("album.images"), t->art_url, sizeof(t->art_url));
    }
#undef AT

    return true;
}

/**
 * @brief Copy a track's details into a player snapshot.
 */
static void show_track(struct now_playing* np, const struct track* t)
{
    snprintf(np->title, sizeof(np->title), "%s", t->title);
    snprintf(np->artist, sizeof(np->artist), "%s", t->artist);
    snprintf(np->album, sizeof(np->album), "%s", t->album);
    np->duration_ms = t->duration_ms;
}

/**
 * @brief Drop what is known about the tracks ahead and read the queue again,
 *        after a change of order. Call with state_lock held.
 */
static void forget_ahead(void)
{
    confirmed.ahead = 0;
    view.ahead      = 0;
    queue_for[0]    = '\0';
}

/**
 * @brief Parse the response in json_buf.
 *
 * @return 0 on success, negative errno otherwise
 */
static int parse_response(struct mjson_doc* doc, const struct https_response* rsp)
{
    int ret;

    if (rsp->overflow) {
        LOG_WRN("Response larger than %d bytes", JSON_BUF_SIZE);
        return -ENOMEM;
    }

    json_buf[rsp->len] = '\0';
    ret                = mjson_parse(doc, json_buf, rsp->len, json_toks, JSON_TOKENS);
    if (ret < 0) {
        LOG_WRN("Response not understood (%d)", ret);
        return -EIO;
    }
    return 0;
}

/**
 * @brief Read the current playback and publish it.
 *
 * @return HTTP status, or negative errno
 */
static int poll_player(void)
{
    struct https_response rsp;
    struct mjson_doc      doc;
    struct now_playing    np = { 0 };
    static struct track   item;
    char                  type[16] = "";
    int64_t               v;
    int                   ret;

    ret = api_request(HTTP_GET,
                      "/v1/me/player?market=from_token"
                      "&additional_types=episode",
                      &rsp);
    if (ret < 0) {
        return ret;
    }

    if (rsp.status == 204) {
        set_status(SPOTIFY_IDLE, "Play something on Spotify");
        return 204;
    }
    if (rsp.status != 200) {
        return rsp.status;
    }
    ret = parse_response(&doc, &rsp);
    if (ret < 0) {
        return ret;
    }

    if (!parse_track(&doc, "item", &item)) {
        mjson_get_str(&doc, "currently_playing_type", type, sizeof(type));
        set_status(SPOTIFY_IDLE, strcmp(type, "ad") == 0 ? "Advertisement" : "Nothing playing");
        return 200;
    }

    mjson_get_bool(&doc, "is_playing", &np.is_playing);
    if (mjson_get_int(&doc, "progress_ms", &v)) {
        np.progress_ms = (uint32_t)v;
    }
    np.volume          = mjson_get_int(&doc, "device.volume_percent", &v) ? (int)v : -1;
    np.supports_volume = false;
    mjson_get_bool(&doc, "device.supports_volume", &np.supports_volume);
    mjson_get_bool(&doc, "shuffle_state", &np.shuffle);
    mjson_get_str(&doc, "repeat_state", type, sizeof(type));
    for (int i = 0; i < ARRAY_SIZE(repeat_names); i++) {
        if (strcmp(type, repeat_names[i]) == 0) {
            np.repeat = (enum spotify_repeat)i;
        }
    }
    show_track(&np, &item);

    k_mutex_lock(&state_lock, K_FOREVER);
    if ((k_uptime_get() < skip_hold_until && strcmp(item.id, view.current.id) != 0) ||
        (k_uptime_get() < stale_until && strcmp(item.id, stale_id) == 0)) {
        /* Spotify has not caught up with the skip yet */
        k_mutex_unlock(&state_lock);
        return 200;
    }
    skip_hold_until = 0;

    if (strcmp(item.id, view.current.id) == 0) {
        /* Any skip shown early turned out right */
        confirmed = view;
    } else if (strcmp(view.current.id, confirmed.current.id) != 0) {
        LOG_WRN("Skip showed \"%s\" but Spotify plays \"%s\"", view.current.title, item.title);
    }
    if (strcmp(item.id, confirmed.current.id) != 0) {
        LOG_INF("Now playing: %s - %s", np.artist, np.title);
    }
    tracks_observe(&confirmed, &item);
    view = confirmed;

    np.version     = state.version + 1;
    np.art_version = state.art_version;
    np.art         = state.art;
    np.status      = SPOTIFY_PLAYING;
    np.stamp_ms    = k_uptime_get();
    if (np.stamp_ms < volume_hold_until) {
        np.volume = state.volume;
    }
    if (np.stamp_ms < mode_hold_until) {
        np.shuffle = state.shuffle;
        np.repeat  = state.repeat;
    } else if (np.shuffle != state.shuffle || np.repeat != state.repeat) {
        /* Changed on another device */
        forget_ahead();
    }
    if (np.stamp_ms < seek_hold_until && strcmp(item.id, seek_id) == 0) {
        /* Spotify may still report the position from before the seek */
        np.progress_ms = state.progress_ms;
        np.stamp_ms    = state.stamp_ms;
    }
    state = np;
    publish_cover(item.art_url);
    k_mutex_unlock(&state_lock);

    if (load_cover(item.art_url)) {
        k_mutex_lock(&state_lock, K_FOREVER);
        /* A swipe during the download may have moved on */
        if (strcmp(view.current.id, item.id) == 0) {
            publish_cover(item.art_url);
        }
        k_mutex_unlock(&state_lock);
        save_cover();
    }

    return 200;
}

/* ========================================================================= */
/* Prefetch */
/* ========================================================================= */

/**
 * @brief Read the queue to learn what comes next.
 */
static void fetch_queue(void)
{
    struct https_response rsp = { 0 };
    struct mjson_doc      doc;
    static struct track   next[TRACKS_AHEAD_LEN];
    char                  playing[sizeof(next[0].id)] = "";
    int                   n                           = 0;

    if (api_request(HTTP_GET, "/v1/me/player/queue", &rsp) < 0 || rsp.status != 200 ||
        parse_response(&doc, &rsp) < 0) {
        LOG_WRN("Queue not available (HTTP %u)", rsp.status);
        return;
    }

    mjson_get_str(&doc, "currently_playing.id", playing, sizeof(playing));
    while (n < TRACKS_AHEAD_LEN) {
        char at[16];

        snprintf(at, sizeof(at), "queue.%d", n);
        if (!parse_track(&doc, at, &next[n])) {
            break;
        }
        n++;
    }

    backlog_len = 0;
    for (int i = 0; backlog != NULL && i < BACKLOG_LEN; i++) {
        char images[32];

        snprintf(images, sizeof(images), "queue.%d.album.images", i);
        if (mjson_find(&doc, images) < 0) {
            /* Episodes carry their own images */
            snprintf(images, sizeof(images), "queue.%d.images", i);
        }
        pick_image(&doc, images, backlog[backlog_len], sizeof(backlog[0]));
        if (backlog[backlog_len][0] != '\0') {
            backlog_len++;
        }
    }

    k_mutex_lock(&state_lock, K_FOREVER);
    /* Only if the queue describes the track we think is playing */
    if (strcmp(playing, view.current.id) == 0 && skip_hold_until == 0) {
        tracks_set_next(&confirmed, next, n);
        tracks_set_next(&view, next, n);
    }
    k_mutex_unlock(&state_lock);
}

/**
 * @brief Fill the window of covers around the current track, nearest first.
 *
 * Stops when the next poll is due or a control is waiting; what is left is
 * picked up next time.
 *
 * @param[in]   until_ms    uptime at which to stop starting downloads
 */
static void prefetch(int64_t until_ms)
{
    static char url[sizeof(((struct track*)0)->art_url)];
    static char    failed[sizeof(url)];
    static int64_t failed_retry_ms;
    bool           due;

    if (k_msgq_num_used_get(&spotify_msgq) > 0) {
        return;
    }

    k_mutex_lock(&state_lock, K_FOREVER);
    due = strcmp(queue_for, view.current.id) != 0 || k_uptime_get() >= queue_due_ms;
    if (due) {
        strcpy(queue_for, view.current.id);
        queue_due_ms = k_uptime_get() + QUEUE_PERIOD_MS;
    }
    k_mutex_unlock(&state_lock);

    if (due) {
        fetch_queue();
    }

    for (int i = 1; i <= 2 * COVER_WINDOW; i++) {
        bool missing;

        if (k_msgq_num_used_get(&spotify_msgq) > 0 || k_uptime_get() >= until_ms) {
            return;
        }

        k_mutex_lock(&state_lock, K_FOREVER);
        strcpy(url, window_url(i));
        missing = url[0] != '\0' && find_cover(url) == NULL;
        k_mutex_unlock(&state_lock);

        /* A failed cover waits a little, so it does not hold up the rest */
        if (missing && (strcmp(url, failed) != 0 || k_uptime_get() >= failed_retry_ms) &&
            !load_cover(url)) {
            strcpy(failed, url);
            failed_retry_ms = k_uptime_get() + RETRY_ERROR_MS;
        }
        /* The UI thread runs first, so a swipe shows before the write */
        save_cover();
    }
}

/**
 * @brief Save one more queued cover to flash, without decoding it.
 *
 * One per poll keeps the flash stalls spread out.
 */
static void fill_store(void)
{
    static int failures;
    int64_t    start = k_uptime_get();

    if (k_msgq_num_used_get(&spotify_msgq) > 0 || jpeg_buf == NULL) {
        return;
    }
    /* jpeg_buf may still hold a download waiting to be written */
    save_cover();

    for (int i = 0; i < backlog_len; i++) {
        size_t len;

        if (backlog[i][0] == '\0' || cover_store_has(backlog[i])) {
            continue;
        }
        len = download_cover(backlog[i]);
        if (len == 0) {
            /* Give up on an image that keeps failing, so it blocks no others */
            if (++failures >= 3) {
                backlog[i][0] = '\0';
                failures      = 0;
            }
            return;
        }
        failures = 0;
        cover_store_save(backlog[i], jpeg_buf, len);
        LOG_INF("Queued cover saved to flash in %lld ms", k_uptime_get() - start);
        return;
    }
}

/**
 * @brief Send a player control.
 *
 * @param[in]   cmd         control
 *
 * @return HTTP status, or negative errno
 */
static int send_control(enum spotify_msg cmd)
{
    struct https_response rsp;
    enum http_method      method = HTTP_POST;
    const char*           path;
    char                  query[48];
    bool                  playing;
    bool                  shuffle;
    enum spotify_repeat   repeat;
    int                   volume;
    uint32_t              position;
    int                   ret;

    k_mutex_lock(&state_lock, K_FOREVER);
    playing = state.is_playing;
    volume  = state.volume;
    shuffle = state.shuffle;
    repeat  = state.repeat;
    position = seek_ms;
    k_mutex_unlock(&state_lock);

    switch (cmd) {
        case MSG_TOGGLE:
            /* spotify_send() already flipped is_playing to the wanted state */
            method = HTTP_PUT;
            path   = playing ? "/v1/me/player/play" : "/v1/me/player/pause";
            break;
        case MSG_NEXT:
            path = "/v1/me/player/next";
            break;
        case MSG_VOL_UP:
        case MSG_VOL_DOWN:
            /* spotify_send() already stepped the volume */
            if (volume < 0) {
                return 0;
            }
            method = HTTP_PUT;
            snprintf(query, sizeof(query), "/v1/me/player/volume?volume_percent=%d", volume);
            path = query;
            break;
        case MSG_SHUFFLE:
            /* spotify_send() already set the wanted mode, as for repeat */
            method = HTTP_PUT;
            snprintf(query, sizeof(query), "/v1/me/player/shuffle?state=%s",
                     shuffle ? "true" : "false");
            path = query;
            break;
        case MSG_REPEAT:
            method = HTTP_PUT;
            snprintf(query, sizeof(query), "/v1/me/player/repeat?state=%s", repeat_names[repeat]);
            path = query;
            break;
        case MSG_SEEK:
            method = HTTP_PUT;
            snprintf(query, sizeof(query), "/v1/me/player/seek?position_ms=%u", position);
            path = query;
            break;
        default:
            path = "/v1/me/player/previous";
            break;
    }

    ret = api_request(method, path, &rsp);
    if (ret < 0) {
        return ret;
    }

    json_buf[rsp.len] = '\0';
    if (rsp.status >= 300 && (cmd == MSG_NEXT || cmd == MSG_PREVIOUS)) {
        /* The skip did not happen; let the next poll put the track back */
        k_mutex_lock(&state_lock, K_FOREVER);
        view            = confirmed;
        skip_hold_until = 0;
        stale_until     = 0;
        k_mutex_unlock(&state_lock);
    }
    if (rsp.status >= 300 && (cmd == MSG_SHUFFLE || cmd == MSG_REPEAT)) {
        /* Let the next poll show the real mode again */
        mode_hold_until = 0;
    }
    if (rsp.status >= 300 && cmd == MSG_SEEK) {
        seek_hold_until = 0;
    }
    if (rsp.status == 403 && (cmd == MSG_VOL_UP || cmd == MSG_VOL_DOWN)) {
        LOG_WRN("This device does not allow volume control");
    } else if (rsp.status == 403) {
        set_status(SPOTIFY_ERROR, "Controls need Spotify Premium");
    } else if (rsp.status == 404) {
        set_status(SPOTIFY_ERROR, "Open Spotify on a device first");
    } else if (rsp.status >= 300) {
        LOG_WRN("Control %s: HTTP %u %s", path, rsp.status, json_buf);
    }

    return rsp.status;
}

/* ========================================================================= */
/* Thread */
/* ========================================================================= */

/**
 * @brief Make sure Wi-Fi is up with the stored network.
 *
 * @param[in]   c           stored details
 *
 * @return true when online
 */
static bool ensure_wifi(const struct creds* c)
{
    int ret;

    if (c->ssid[0] == '\0') {
        set_status(SPOTIFY_NEED_WIFI, "spotify wifi <ssid> <password>");
        return false;
    }
    if (wifi_is_online() && strcmp(wifi_ssid, c->ssid) == 0) {
        return true;
    }

    https_close();
    set_status(SPOTIFY_CONNECTING, "Joining %s", c->ssid);
    ret = wifi_connect(c->ssid, c->psk, WIFI_TIMEOUT_MS);
    if (ret < 0) {
        set_status(SPOTIFY_ERROR, "Could not join %s (%d)", c->ssid, ret);
        wifi_ssid[0] = '\0';
        return false;
    }

    strcpy(wifi_ssid, c->ssid);
    return true;
}

/**
 * @brief Make sure there is a valid access token.
 *
 * @param[in]   c           stored details
 *
 * @return true when logged in
 */
static bool ensure_token(const struct creds* c)
{
    char code[CREDS_AUTHCODE_MAX + 1];
    int  ret;

    if (c->client_id[0] == '\0' || c->client_secret[0] == '\0') {
        set_status(SPOTIFY_NEED_LOGIN, "spotify app <id> <secret>");
        return false;
    }

    if (creds_take_auth_code(code, sizeof(code))) {
        set_status(SPOTIFY_CONNECTING, "Logging in");
        ret = exchange_code(c, code);
        if (ret < 0) {
            set_status(SPOTIFY_NEED_LOGIN, "Login failed, try spotify login again");
            return false;
        }
        LOG_INF("Logged in");
        return true;
    }

    if (c->refresh_token[0] == '\0') {
        set_status(SPOTIFY_NEED_LOGIN, "spotify login");
        return false;
    }

    if (access_token[0] != '\0' && k_uptime_get() < token_expiry_ms - TOKEN_MARGIN_MS) {
        return true;
    }

    ret = refresh_token(c);
    if (ret == -EACCES) {
        creds_set_refresh_token("");
        set_status(SPOTIFY_NEED_LOGIN, "Session expired: spotify login");
        return false;
    }
    if (ret < 0) {
        set_status(SPOTIFY_ERROR, "Could not reach Spotify (%d)", ret);
        return false;
    }

    return true;
}

/**
 * @brief Wake the thread when login details change.
 */
static void on_creds_changed(void)
{
    uint8_t msg = MSG_WAKE;

    (void)k_msgq_put(&spotify_msgq, &msg, K_NO_WAIT);
}

/**
 * @brief Allocate the large buffers in PSRAM.
 */
static void alloc_buffers(void)
{
    json_buf  = shared_multi_heap_aligned_alloc(SMH_REG_ATTR_EXTERNAL, 4, JSON_BUF_SIZE);
    json_toks = shared_multi_heap_aligned_alloc(SMH_REG_ATTR_EXTERNAL, 4,
                                                JSON_TOKENS * sizeof(struct mjson_tok));
    jpeg_buf  = shared_multi_heap_aligned_alloc(SMH_REG_ATTR_EXTERNAL, 4, JPEG_BUF_SIZE);
    for (int i = 0; i < COVER_SLOTS; i++) {
        covers[i].image.pixels = shared_multi_heap_aligned_alloc(
            SMH_REG_ATTR_EXTERNAL, 4, ART_SIZE * ART_SIZE * sizeof(uint16_t));
    }

    backlog = shared_multi_heap_aligned_alloc(SMH_REG_ATTR_EXTERNAL, 4,
                                              BACKLOG_LEN * sizeof(backlog[0]));

    if (json_buf == NULL || json_toks == NULL) {
        LOG_ERR("PSRAM allocation failed");
        k_panic();
    }
    if (jpeg_buf == NULL || covers[COVER_SLOTS - 1].image.pixels == NULL) {
        LOG_WRN("No memory for album art");
    }
}

/**
 * @brief Drop all cached covers. The one on screen stays until it is replaced.
 */
static void clear_art_cache(void)
{
    k_mutex_lock(&state_lock, K_FOREVER);
    for (int i = 0; i < COVER_SLOTS; i++) {
        covers[i].url[0]  = '\0';
        covers[i].used_ms = 0;
    }
    k_mutex_unlock(&state_lock);
    unsaved_len = 0;
    /* Read the queue again before filling */
    backlog_len = 0;

    LOG_INF("Cleared %d covers from flash", cover_store_clear());
}

/**
 * @brief Client thread: keep Wi-Fi and the token alive, poll, run controls.
 */
static void spotify_main(void* a, void* b, void* c_)
{
    struct creds c;
    int          wait_ms = 0;

    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c_);

    alloc_buffers();
    (void)cover_store_init();
    creds_set_listener(on_creds_changed);

    while (true) {
        uint8_t msg;
        bool    have_cmd = k_msgq_get(&spotify_msgq, &msg, SYS_TIMEOUT_MS(wait_ms)) == 0;
        int     ret;

        if (atomic_cas(&clear_art_requested, 1, 0)) {
            clear_art_cache();
        }

        creds_get(&c);
        if (!ensure_wifi(&c)) {
            wait_ms = (c.ssid[0] == '\0') ? SYS_FOREVER_MS : RETRY_WIFI_MS;
            continue;
        }
        if (!ensure_token(&c)) {
            access_token[0] = '\0';
            forget_tracks();
            wait_ms = SYS_FOREVER_MS;
            continue;
        }

        if (have_cmd && msg != MSG_WAKE) {
            ret = send_control((enum spotify_msg)msg);
            if (ret == 401) {
                access_token[0] = '\0';
            }
            wait_ms = POLL_AFTER_CMD;
            continue;
        }

        ret = poll_player();
        switch (ret) {
            case 200:
                if (skip_hold_until != 0) {
                    wait_ms = POLL_AFTER_CMD;
                    break;
                }
                wait_ms = state.is_playing ? POLL_PLAYING_MS : POLL_IDLE_MS;
                if (state.status == SPOTIFY_PLAYING) {
                    /* Downloads use the wait before the next poll */
                    int64_t next_poll = k_uptime_get() + wait_ms;

                    prefetch(next_poll);
                    fill_store();
                    wait_ms = (int)MAX(next_poll - k_uptime_get(), 0);
                }
                break;
            case 204:
                wait_ms = POLL_IDLE_MS;
                break;
            case 401:
                /* Token expired early; refresh on the next pass */
                access_token[0] = '\0';
                wait_ms         = 0;
                break;
            case 429:
                LOG_WRN("Rate limited by Spotify");
                set_status(SPOTIFY_ERROR, "Rate limited, backing off");
                wait_ms = RETRY_LIMIT_MS;
                break;
            default:
                set_status(SPOTIFY_ERROR, "Spotify error (%d)", ret);
                wait_ms = RETRY_ERROR_MS;
                break;
        }
    }
}

/* ========================================================================= */
/* Public API */
/* ========================================================================= */

void spotify_start(void)
{
    k_thread_create(&spotify_thread, spotify_stack, K_THREAD_STACK_SIZEOF(spotify_stack),
                    spotify_main, NULL, NULL, NULL, THREAD_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(&spotify_thread, "spotify");
}

void spotify_clear_art_cache(void)
{
    atomic_set(&clear_art_requested, 1);
    /* Same wake-up as for changed login details */
    on_creds_changed();
}

bool spotify_get(struct now_playing* out, uint32_t since)
{
    bool changed;

    k_mutex_lock(&state_lock, K_FOREVER);
    changed = state.version != since;
    if (changed) {
        *out = state;
    }
    k_mutex_unlock(&state_lock);

    return changed;
}

void spotify_seek(uint32_t position_ms)
{
    uint8_t msg = MSG_SEEK;

    k_mutex_lock(&state_lock, K_FOREVER);
    if (state.status != SPOTIFY_PLAYING) {
        k_mutex_unlock(&state_lock);
        return;
    }
    strcpy(seek_id, view.current.id);
    seek_ms           = position_ms;
    state.progress_ms = position_ms;
    state.stamp_ms    = k_uptime_get();
    seek_hold_until   = state.stamp_ms + SEEK_HOLD_MS;
    state.version++;
    k_mutex_unlock(&state_lock);

    (void)k_msgq_put(&spotify_msgq, &msg, K_NO_WAIT);
}

void spotify_send(enum spotify_cmd cmd)
{
    uint8_t msg = (uint8_t)cmd;

    k_mutex_lock(&state_lock, K_FOREVER);
    if (cmd == SPOTIFY_CMD_TOGGLE && state.status == SPOTIFY_PLAYING) {
        /* Optimistic: flip now, the next poll confirms */
        int64_t now = k_uptime_get();

        if (state.is_playing) {
            state.progress_ms += (uint32_t)(now - state.stamp_ms);
        }
        state.stamp_ms   = now;
        state.is_playing = !state.is_playing;
        state.version++;
    } else if ((cmd == SPOTIFY_CMD_NEXT || cmd == SPOTIFY_CMD_PREVIOUS) &&
               state.status == SPOTIFY_PLAYING) {
        strcpy(stale_id, view.current.id);
        seek_hold_until = 0;
        bool known = (cmd == SPOTIFY_CMD_NEXT) ? tracks_skip_next(&view)
                                               : tracks_skip_previous(&view);
        stale_until = k_uptime_get() + SKIP_HOLD_MS;

        if (known) {
            /* Optimistic: show the neighbour now, the polls confirm */
            show_track(&state, &view.current);
            state.progress_ms = 0;
            state.stamp_ms    = k_uptime_get();
            state.is_playing  = true;
            state.version++;
            publish_cover(view.current.art_url);
            skip_hold_until = state.stamp_ms + SKIP_HOLD_MS;
        } else {
            /* Keep earlier skips and take whatever Spotify reports next */
            confirmed       = view;
            skip_hold_until = 0;
        }
    } else if ((cmd == SPOTIFY_CMD_VOL_UP || cmd == SPOTIFY_CMD_VOL_DOWN) &&
               state.status == SPOTIFY_PLAYING && state.supports_volume && state.volume >= 0) {
        int step = (cmd == SPOTIFY_CMD_VOL_UP) ? SPOTIFY_VOLUME_STEP : -SPOTIFY_VOLUME_STEP;

        /* Optimistic: show the new level now and keep it over stale polls */
        state.volume      = CLAMP(state.volume + step, 0, 100);
        volume_hold_until = k_uptime_get() + VOLUME_HOLD_MS;
        state.version++;
    } else if ((cmd == SPOTIFY_CMD_SHUFFLE || cmd == SPOTIFY_CMD_REPEAT) &&
               state.status == SPOTIFY_PLAYING) {
        if (cmd == SPOTIFY_CMD_SHUFFLE) {
            state.shuffle = !state.shuffle;
        } else {
            state.repeat = (enum spotify_repeat)((state.repeat + 1) % ARRAY_SIZE(repeat_names));
        }
        mode_hold_until = k_uptime_get() + VOLUME_HOLD_MS;
        state.version++;
        forget_ahead();
    }
    k_mutex_unlock(&state_lock);

    (void)k_msgq_put(&spotify_msgq, &msg, K_NO_WAIT);
}
