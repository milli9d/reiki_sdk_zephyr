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

#define POLL_PLAYING_MS 2000  /* poll while a track plays */
#define POLL_IDLE_MS    5000  /* poll while paused or idle */
#define POLL_AFTER_CMD  400   /* re-read the player shortly after a control */
#define RETRY_WIFI_MS   10000 /* wait after a failed Wi-Fi join */
#define RETRY_ERROR_MS  10000 /* wait after rate limiting or server errors */
#define WIFI_TIMEOUT_MS 20000
#define TOKEN_MARGIN_MS 60000 /* refresh this long before the token expires */
#define VOLUME_HOLD_MS  1500  /* keep a swiped volume over stale poll results */

#define SKIP_HOLD_MS    2500  /* keep a skipped-to track over stale poll results */
#define QUEUE_PERIOD_MS 30000 /* re-read the queue, it can be edited any time */

/* The queue response lists 20 full tracks, each naming every market */
#define JSON_BUF_SIZE (256 * 1024)
#define JPEG_BUF_SIZE (160 * 1024)
#define JSON_TOKENS   20000
/* Current, previous and next, plus a few more for stepping back further */
#define COVER_SLOTS   6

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

/** Which track the queue was last read for, and when to read it again. */
static char    queue_for[sizeof(((struct track*)0)->id)];
static int64_t queue_due_ms;

/** Uptime until which the locally set volume wins over polled values. */
static int64_t volume_hold_until;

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
    /* Keep only one TLS session open; the API host is next */
    https_close();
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
 * @brief Pick the slot to overwrite: the least recently used one that is
 *        neither on screen nor a neighbour. Call with state_lock held.
 */
static struct cover* claim_cover(void)
{
    const struct track* prev   = tracks_previous(&view);
    const char*         keep[] = { view.current.art_url, view.next.art_url,
                                   prev != NULL ? prev->art_url : "" };
    struct cover*       best   = NULL;

    for (int i = 0; i < COVER_SLOTS; i++) {
        struct cover* c      = &covers[i];
        bool          wanted = (state.art == &c->image);

        for (int k = 0; k < (int)ARRAY_SIZE(keep); k++) {
            wanted = wanted || (c->url[0] != '\0' && strcmp(c->url, keep[k]) == 0);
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
 * @brief Download and decode a cover into the cache, unless it is there.
 *
 * @param[in]   url         https://i.scdn.co/... image URL
 *
 * @return true if the cover is cached on return
 */
static bool load_cover(const char* url)
{
    char                  host[64];
    const char*           path;
    const char*           p;
    struct https_response rsp = { .body = jpeg_buf, .cap = JPEG_BUF_SIZE };
    struct cover*         c;
    int                   ret;

    k_mutex_lock(&state_lock, K_FOREVER);
    c = find_cover(url);
    k_mutex_unlock(&state_lock);
    if (c != NULL) {
        return true;
    }

    if (jpeg_buf == NULL || strncmp(url, "https://", 8) != 0) {
        return false;
    }

    p    = url + strlen("https://");
    path = strchr(p, '/');
    if (path == NULL || (size_t)(path - p) >= sizeof(host)) {
        return false;
    }
    memcpy(host, p, path - p);
    host[path - p] = '\0';

    ret = https_request(HTTP_GET, host, path, NULL, NULL, NULL, 0, &rsp);
    https_close();
    if (ret < 0 || rsp.status != 200 || rsp.overflow) {
        LOG_WRN("Cover download failed (%d, HTTP %u%s)", ret, rsp.status,
                rsp.overflow ? ", too large" : "");
        return false;
    }

    k_mutex_lock(&state_lock, K_FOREVER);
    c = claim_cover();
    k_mutex_unlock(&state_lock);
    if (c == NULL || art_decode(jpeg_buf, rsp.len, &c->image) < 0) {
        return false;
    }

    k_mutex_lock(&state_lock, K_FOREVER);
    snprintf(c->url, sizeof(c->url), "%s", url);
    c->used_ms = k_uptime_get();
    k_mutex_unlock(&state_lock);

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
    show_track(&np, &item);

    k_mutex_lock(&state_lock, K_FOREVER);
    if (k_uptime_get() < skip_hold_until && strcmp(item.id, view.current.id) != 0) {
        /* Spotify has not caught up with the skip yet */
        k_mutex_unlock(&state_lock);
        return 200;
    }
    skip_hold_until = 0;

    if (strcmp(item.id, view.current.id) == 0) {
        /* Any skip shown early turned out right */
        confirmed = view;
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
    static struct track   next;
    char                  playing[sizeof(next.id)] = "";

    if (api_request(HTTP_GET, "/v1/me/player/queue", &rsp) < 0 || rsp.status != 200 ||
        parse_response(&doc, &rsp) < 0) {
        LOG_WRN("Queue not available (HTTP %u)", rsp.status);
        return;
    }

    mjson_get_str(&doc, "currently_playing.id", playing, sizeof(playing));
    (void)parse_track(&doc, "queue.0", &next);

    k_mutex_lock(&state_lock, K_FOREVER);
    /* Only if the queue describes the track we think is playing */
    if (strcmp(playing, view.current.id) == 0 && skip_hold_until == 0) {
        confirmed.next = next;
        view.next      = next;
    }
    k_mutex_unlock(&state_lock);
}

/**
 * @brief Fetch the neighbours' covers ahead of a skip.
 *
 * Gives way to any control waiting in the queue; what is left is picked up
 * after the next poll.
 */
static void prefetch(void)
{
    static char         urls[2][sizeof(((struct track*)0)->art_url)];
    static char         failed[sizeof(urls[0])];
    const struct track* prev;
    bool                due;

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

    k_mutex_lock(&state_lock, K_FOREVER);
    prev = tracks_previous(&view);
    strcpy(urls[0], view.next.id[0] != '\0' ? view.next.art_url : "");
    strcpy(urls[1], prev != NULL ? prev->art_url : "");
    k_mutex_unlock(&state_lock);

    for (int i = 0; i < 2; i++) {
        if (k_msgq_num_used_get(&spotify_msgq) > 0) {
            return;
        }
        if (urls[i][0] != '\0' && strcmp(urls[i], failed) != 0 && !load_cover(urls[i])) {
            strcpy(failed, urls[i]);
        }
    }
}

/**
 * @brief Send a player control.
 *
 * @param[in]   cmd         control
 *
 * @return HTTP status, or negative errno
 */
static int send_control(enum spotify_cmd cmd)
{
    struct https_response rsp;
    enum http_method      method = HTTP_POST;
    const char*           path;
    char                  vol_path[48];
    bool                  playing;
    int                   volume;
    int                   ret;

    k_mutex_lock(&state_lock, K_FOREVER);
    playing = state.is_playing;
    volume  = state.volume;
    k_mutex_unlock(&state_lock);

    switch (cmd) {
        case SPOTIFY_CMD_TOGGLE:
            /* spotify_send() already flipped is_playing to the wanted state */
            method = HTTP_PUT;
            path   = playing ? "/v1/me/player/play" : "/v1/me/player/pause";
            break;
        case SPOTIFY_CMD_NEXT:
            path = "/v1/me/player/next";
            break;
        case SPOTIFY_CMD_VOL_UP:
        case SPOTIFY_CMD_VOL_DOWN:
            /* spotify_send() already stepped the volume */
            if (volume < 0) {
                return 0;
            }
            method = HTTP_PUT;
            snprintf(vol_path, sizeof(vol_path), "/v1/me/player/volume?volume_percent=%d", volume);
            path = vol_path;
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
    if (rsp.status >= 300 && (cmd == SPOTIFY_CMD_NEXT || cmd == SPOTIFY_CMD_PREVIOUS)) {
        /* The skip did not happen; let the next poll put the track back */
        k_mutex_lock(&state_lock, K_FOREVER);
        view            = confirmed;
        skip_hold_until = 0;
        k_mutex_unlock(&state_lock);
    }
    if (rsp.status == 403 && (cmd == SPOTIFY_CMD_VOL_UP || cmd == SPOTIFY_CMD_VOL_DOWN)) {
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

    if (json_buf == NULL || json_toks == NULL) {
        LOG_ERR("PSRAM allocation failed");
        k_panic();
    }
    /* Current, previous, next and one to decode into */
    if (jpeg_buf == NULL || covers[3].image.pixels == NULL) {
        LOG_WRN("No memory for album art");
    }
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
    creds_set_listener(on_creds_changed);

    while (true) {
        uint8_t msg;
        bool    have_cmd = k_msgq_get(&spotify_msgq, &msg, SYS_TIMEOUT_MS(wait_ms)) == 0;
        int     ret;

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
            ret = send_control((enum spotify_cmd)msg);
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
                    prefetch();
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
                set_status(SPOTIFY_ERROR, "Rate limited, backing off");
                wait_ms = RETRY_ERROR_MS;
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
        bool known = (cmd == SPOTIFY_CMD_NEXT) ? tracks_skip_next(&view)
                                               : tracks_skip_previous(&view);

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
    }
    k_mutex_unlock(&state_lock);

    (void)k_msgq_put(&spotify_msgq, &msg, K_NO_WAIT);
}
