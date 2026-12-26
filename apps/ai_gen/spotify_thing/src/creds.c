/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/shell/shell.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(creds, LOG_LEVEL_INF);

#include "creds.h"
#include "invert.h"
#include "spotify.h"

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

#define SETTINGS_ROOT "spot"

#define AUTH_URL                                                    \
    "https://accounts.spotify.com/authorize?response_type=code"     \
    "&scope=user-read-currently-playing%20user-read-playback-state" \
    "%20user-modify-playback-state"

/** Stored details; guarded by creds_lock. */
static struct creds creds;
static K_MUTEX_DEFINE(creds_lock);

/** Called whenever the details change. */
static void (*creds_listener)(void);

/** Authorisation code waiting to be exchanged by the Spotify thread. */
static char auth_code[CREDS_AUTHCODE_MAX + 1];

/* ========================================================================= */
/* Settings Backend */
/* ========================================================================= */

/**
 * @brief Settings loader: copy one stored value into its field.
 *
 * @param[in]   key         key below SETTINGS_ROOT
 * @param[in]   len         stored value length
 * @param[in]   read_cb     reads the stored value
 * @param[in]   cb_arg      argument for @p read_cb
 *
 * @return 0 on success, negative errno otherwise
 */
static int creds_settings_set(const char* key, size_t len, settings_read_cb read_cb, void* cb_arg)
{
    static const struct {
        const char* key;
        size_t      offset;
        size_t      size;
    } fields[] = {
        { "ssid", offsetof(struct creds, ssid),          sizeof(creds.ssid)          },
        { "psk",  offsetof(struct creds, psk),           sizeof(creds.psk)           },
        { "cid",  offsetof(struct creds, client_id),     sizeof(creds.client_id)     },
        { "csec", offsetof(struct creds, client_secret), sizeof(creds.client_secret) },
        { "rtok", offsetof(struct creds, refresh_token), sizeof(creds.refresh_token) },
        { "ruri", offsetof(struct creds, redirect_uri),  sizeof(creds.redirect_uri)  },
    };

    for (size_t i = 0; i < ARRAY_SIZE(fields); i++) {
        if (strcmp(key, fields[i].key) != 0) {
            continue;
        }

        char*   dst = (char*)&creds + fields[i].offset;
        ssize_t n;

        if (len >= fields[i].size) {
            return -EINVAL;
        }
        n = read_cb(cb_arg, dst, len);
        if (n < 0) {
            return (int)n;
        }
        dst[n] = '\0';
        return 0;
    }

    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(spot, SETTINGS_ROOT, NULL, creds_settings_set, NULL, NULL);

/**
 * @brief Tell the listener the details changed.
 */
static void creds_notify(void)
{
    if (creds_listener != NULL) {
        creds_listener();
    }
}

/**
 * @brief Save one value to flash.
 *
 * @param[in]   key         key below SETTINGS_ROOT
 * @param[in]   value       NUL-terminated value; empty deletes the key
 *
 * @return 0 on success, negative errno otherwise
 */
static int creds_save(const char* key, const char* value)
{
    char path[32];
    int  ret;

    snprintf(path, sizeof(path), SETTINGS_ROOT "/%s", key);
    if (value[0] == '\0') {
        ret = settings_delete(path);
    } else {
        ret = settings_save_one(path, value, strlen(value));
    }
    if (ret < 0) {
        LOG_ERR("Saving %s failed (%d)", path, ret);
    }

    return ret;
}

/**
 * @brief Copy @p value into a field and persist it.
 *
 * @param[out]  field       field inside creds
 * @param[in]   size        size of @p field
 * @param[in]   key         settings key
 * @param[in]   value       new value
 *
 * @return 0 on success, -EINVAL if too long, negative errno otherwise
 */
static int creds_store(char* field, size_t size, const char* key, const char* value)
{
    if (strlen(value) >= size) {
        return -EINVAL;
    }

    k_mutex_lock(&creds_lock, K_FOREVER);
    strcpy(field, value);
    k_mutex_unlock(&creds_lock);

    return creds_save(key, value);
}

/* ========================================================================= */
/* Public API */
/* ========================================================================= */

int creds_init(void)
{
    int ret = settings_subsys_init();

    if (ret < 0) {
        LOG_ERR("Settings init failed (%d)", ret);
        return ret;
    }

    return settings_load_subtree(SETTINGS_ROOT);
}

void creds_get(struct creds* out)
{
    k_mutex_lock(&creds_lock, K_FOREVER);
    *out = creds;
    k_mutex_unlock(&creds_lock);
}

int creds_set_refresh_token(const char* token)
{
    int ret = creds_store(creds.refresh_token, sizeof(creds.refresh_token), "rtok", token);

    creds_notify();
    return ret;
}

void creds_set_listener(void (*fn)(void))
{ creds_listener = fn; }

const char* creds_redirect_uri(const struct creds* c)
{ return (c->redirect_uri[0] != '\0') ? c->redirect_uri : SPOTIFY_REDIRECT_URI; }

int creds_url_encode(char* out, size_t len, const char* in)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t            o     = 0;

    for (; *in != '\0'; in++) {
        unsigned char c = (unsigned char)*in;

        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
            if (o + 1 >= len) {
                return -ENOMEM;
            }
            out[o++] = (char)c;
        } else {
            if (o + 3 >= len) {
                return -ENOMEM;
            }
            out[o++] = '%';
            out[o++] = hex[c >> 4];
            out[o++] = hex[c & 0xF];
        }
    }
    out[o] = '\0';

    return 0;
}

bool creds_take_auth_code(char* code, size_t len)
{
    bool pending;

    k_mutex_lock(&creds_lock, K_FOREVER);
    pending = auth_code[0] != '\0';
    if (pending) {
        strncpy(code, auth_code, len - 1);
        code[len - 1] = '\0';
        auth_code[0]  = '\0';
    }
    k_mutex_unlock(&creds_lock);

    return pending;
}

/* ========================================================================= */
/* Shell Commands */
/* ========================================================================= */

/**
 * @brief Print a secret as its first and last characters only.
 *
 * @param[in]   sh          shell
 * @param[in]   name        label
 * @param[in]   value       secret
 */
static void print_masked(const struct shell* sh, const char* name, const char* value)
{
    size_t n = strlen(value);

    if (n == 0) {
        shell_print(sh, "  %-14s <not set>", name);
    } else if (n <= 8) {
        shell_print(sh, "  %-14s ****", name);
    } else {
        shell_print(sh, "  %-14s %.4s…%s (%zu chars)", name, value, value + n - 4, n);
    }
}

/**
 * @brief `spotify wifi <ssid> [password]`: store the Wi-Fi network.
 */
static int cmd_wifi(const struct shell* sh, size_t argc, char** argv)
{
    const char* psk = (argc > 2) ? argv[2] : "";

    if (psk[0] != '\0' && strlen(psk) < 8) {
        shell_error(sh, "WPA passwords are at least 8 characters");
        return -EINVAL;
    }
    if (creds_store(creds.ssid, sizeof(creds.ssid), "ssid", argv[1]) < 0 ||
        creds_store(creds.psk, sizeof(creds.psk), "psk", psk) < 0) {
        shell_error(sh, "Could not store Wi-Fi details");
        return -EINVAL;
    }

    creds_notify();
    shell_print(sh, "Wi-Fi set to \"%s\"; connecting", argv[1]);
    return 0;
}

/**
 * @brief `spotify app <client_id> <client_secret>`: store the developer app.
 */
static int cmd_app(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);

    if (creds_store(creds.client_id, sizeof(creds.client_id), "cid", argv[1]) < 0 ||
        creds_store(creds.client_secret, sizeof(creds.client_secret), "csec", argv[2]) < 0) {
        shell_error(sh, "Could not store app details");
        return -EINVAL;
    }

    creds_notify();
    shell_print(sh, "App stored. Next: spotify login");
    return 0;
}

/**
 * @brief `spotify login`: print the authorisation URL to open in a browser.
 */
static int cmd_login(const struct shell* sh, size_t argc, char** argv)
{
    struct creds c;
    char         uri[CREDS_URI_MAX * 3 + 1];

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    creds_get(&c);
    if (c.client_id[0] == '\0') {
        shell_error(sh, "Set the app first: spotify app <client_id> <client_secret>");
        return -EINVAL;
    }
    creds_url_encode(uri, sizeof(uri), creds_redirect_uri(&c));

    shell_print(sh, "Redirect URI (must match the dashboard exactly): %s\n",
                creds_redirect_uri(&c));
    shell_print(sh, "1. Open this URL in a browser and approve (copy it as one line):\n");
    shell_print(sh, "%s&client_id=%s&redirect_uri=%s\n", AUTH_URL, c.client_id, uri);
    shell_print(sh, "2. The browser lands on %s?code=... which may not", creds_redirect_uri(&c));
    shell_print(sh, "   load. Copy that whole address and run:\n");
    shell_print(sh, "   spotify code <address>");
    return 0;
}

/**
 * @brief `spotify code <url|code>`: hand an authorisation code to the client.
 */
static int cmd_code(const struct shell* sh, size_t argc, char** argv)
{
    const char* code = argv[1];
    const char* p    = strstr(code, "code=");
    size_t      len;

    ARG_UNUSED(argc);

    if (p != NULL) {
        code = p + strlen("code=");
    }
    len = strcspn(code, "&#");
    if (len == 0 || len > CREDS_AUTHCODE_MAX) {
        shell_error(sh, "That does not look like an authorisation code");
        return -EINVAL;
    }

    k_mutex_lock(&creds_lock, K_FOREVER);
    memcpy(auth_code, code, len);
    auth_code[len] = '\0';
    k_mutex_unlock(&creds_lock);

    creds_notify();
    shell_print(sh, "Code received; exchanging it for tokens (watch the log)");
    return 0;
}

/**
 * @brief `spotify redirect [uri|default]`: show or set the redirect URI.
 */
static int cmd_redirect(const struct shell* sh, size_t argc, char** argv)
{
    struct creds c;
    const char*  uri;

    if (argc < 2) {
        creds_get(&c);
        shell_print(sh, "%s", creds_redirect_uri(&c));
        return 0;
    }

    uri = (strcmp(argv[1], "default") == 0) ? "" : argv[1];
    if (creds_store(creds.redirect_uri, sizeof(creds.redirect_uri), "ruri", uri) < 0) {
        shell_error(sh, "Redirect URI too long (max %d)", CREDS_URI_MAX);
        return -EINVAL;
    }

    creds_get(&c);
    shell_print(sh, "Redirect URI: %s. Run spotify login again.", creds_redirect_uri(&c));
    return 0;
}

/**
 * @brief `spotify status`: show what is stored, secrets masked.
 */
static int cmd_status(const struct shell* sh, size_t argc, char** argv)
{
    struct creds c;

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    creds_get(&c);
    shell_print(sh, "  %-14s %s", "wifi ssid", c.ssid[0] ? c.ssid : "<not set>");
    print_masked(sh, "wifi password", c.psk);
    shell_print(sh, "  %-14s %s", "client id", c.client_id[0] ? c.client_id : "<not set>");
    print_masked(sh, "client secret", c.client_secret);
    print_masked(sh, "refresh token", c.refresh_token);
    shell_print(sh, "  %-14s %s", "redirect uri", creds_redirect_uri(&c));
    return 0;
}

/**
 * @brief `spotify logout`: forget the Spotify user token.
 */
static int cmd_logout(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    creds_set_refresh_token("");
    shell_print(sh, "Logged out");
    return 0;
}

/**
 * @brief `spotify forget`: erase every stored detail.
 */
static int cmd_forget(const struct shell* sh, size_t argc, char** argv)
{
    static const char* const keys[] = { "ssid", "psk", "cid", "csec", "rtok", "ruri" };

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    k_mutex_lock(&creds_lock, K_FOREVER);
    memset(&creds, 0, sizeof(creds));
    k_mutex_unlock(&creds_lock);

    for (size_t i = 0; i < ARRAY_SIZE(keys); i++) {
        creds_save(keys[i], "");
    }

    creds_notify();
    shell_print(sh, "All login details erased");
    return 0;
}

/**
 * @brief Shell: `spotify cache clear`.
 */
static int cmd_cache_clear(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    spotify_clear_art_cache();
    shell_print(sh, "Clearing the album art cache");

    return 0;
}

/**
 * @brief Shell: `spotify invert [on|off|auto]`.
 */
static int cmd_invert(const struct shell* sh, size_t argc, char** argv)
{
    static const char* const names[] = {
        [INVERT_OFF]  = "off",
        [INVERT_ON]   = "on",
        [INVERT_AUTO] = "auto",
    };
    int32_t g[3];

    if (argc < 2) {
        shell_print(sh, "Screen invert: %s, now %s", names[invert_get()],
                    invert_active() ? "upside down" : "normal");
        if (invert_gravity(g)) {
            shell_print(sh, "Accelerometer (mm/s^2): x=%d y=%d z=%d", g[0], g[1], g[2]);
        }
        return 0;
    }

    for (int i = 0; i < ARRAY_SIZE(names); i++) {
        if (strcmp(argv[1], names[i]) == 0) {
            int ret = invert_set((enum invert_mode)i);

            if (ret < 0) {
                shell_error(sh, "Changed, but saving failed (%d)", ret);
            } else {
                shell_print(sh, "Screen invert: %s", names[i]);
            }
            return ret;
        }
    }

    shell_error(sh, "Use on, off or auto");
    return -EINVAL;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    cache_cmds, SHELL_CMD_ARG(clear, NULL, "Erase all cached album art", cmd_cache_clear, 1, 0),
    SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(
    spotify_cmds, SHELL_CMD_ARG(wifi, NULL, "Set Wi-Fi: wifi <ssid> [password]", cmd_wifi, 2, 1),
    SHELL_CMD_ARG(app, NULL, "Set developer app: app <client_id> <client_secret>", cmd_app, 3, 0),
    SHELL_CMD_ARG(login, NULL, "Print the authorisation URL", cmd_login, 1, 0),
    SHELL_CMD_ARG(code, NULL, "Finish login: code <redirected URL or code>", cmd_code, 2, 0),
    SHELL_CMD_ARG(redirect, NULL, "Show or set the redirect URI: redirect [uri|default]",
                  cmd_redirect, 1, 1),
    SHELL_CMD_ARG(status, NULL, "Show stored details", cmd_status, 1, 0),
    SHELL_CMD_ARG(logout, NULL, "Forget the Spotify user token", cmd_logout, 1, 0),
    SHELL_CMD_ARG(forget, NULL, "Erase all stored details", cmd_forget, 1, 0),
    SHELL_CMD_ARG(invert, NULL, "Turn the screen upside down: invert [on|off|auto]", cmd_invert, 1, 1),
    SHELL_CMD(cache, &cache_cmds, "Album art cache", NULL),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(spotify, &spotify_cmds, "Spotify login and Wi-Fi setup", NULL);
