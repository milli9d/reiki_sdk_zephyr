/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/net/http/client.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/tls_credentials.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(https, LOG_LEVEL_INF);

#include "https.h"

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

#define CA_TAG          1
#define HOST_MAX        64
#define CONN_COUNT      2
#define RECV_BUF_SIZE   2048
#define REQ_TIMEOUT_MS  15000
#define SOCK_TIMEOUT_MS 15000

/** Root CAs, NUL terminated as mbedTLS wants for PEM. */
static const char ca_roots[] = {
#include "spotify_roots.pem.inc"
    0x00
};

/*
 * One connection for the API and one for images, so neither pays for a new
 * handshake after the other has been used.
 */
static struct conn {
    int     sock;
    char    host[HOST_MAX]; /**< empty while closed */
    int64_t used_ms;
} conns[CONN_COUNT] = { { .sock = -1 }, { .sock = -1 } };

static uint8_t recv_buf[RECV_BUF_SIZE];

/* ========================================================================= */
/* Connection */
/* ========================================================================= */

/**
 * @brief Open a TLS connection to @p host on port 443.
 *
 * @param[out]  c           slot to use, closed
 * @param[in]   host        server name
 *
 * @return 0 on success, negative errno otherwise
 */
static int https_connect(struct conn* c, const char* host)
{
    static const sec_tag_t tags[] = { CA_TAG };
    struct zsock_addrinfo  hints  = {
        .ai_family   = AF_INET,
        .ai_socktype = SOCK_STREAM,
    };
    struct zsock_addrinfo* res    = NULL;
    struct zsock_timeval   tv     = { .tv_sec = SOCK_TIMEOUT_MS / 1000 };
    int                    verify = ZSOCK_TLS_PEER_VERIFY_REQUIRED;
    int                    ret;

    ret = zsock_getaddrinfo(host, "443", &hints, &res);
    if (ret != 0 || res == NULL) {
        LOG_ERR("DNS lookup for %s failed (%d)", host, ret);
        return -EHOSTUNREACH;
    }

    int sock = zsock_socket(res->ai_family, SOCK_STREAM, IPPROTO_TLS_1_2);
    if (sock < 0) {
        ret = -errno;
        goto out;
    }

    if (zsock_setsockopt(sock, ZSOCK_SOL_TLS, ZSOCK_TLS_SEC_TAG_LIST, tags, sizeof(tags)) < 0 ||
        zsock_setsockopt(sock, ZSOCK_SOL_TLS, ZSOCK_TLS_HOSTNAME, host, strlen(host) + 1) < 0 ||
        zsock_setsockopt(sock, ZSOCK_SOL_TLS, ZSOCK_TLS_PEER_VERIFY, &verify, sizeof(verify)) < 0 ||
        zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_RCVTIMEO, &tv, sizeof(tv)) < 0 ||
        zsock_setsockopt(sock, ZSOCK_SOL_SOCKET, ZSOCK_SO_SNDTIMEO, &tv, sizeof(tv)) < 0) {
        ret = -errno;
        LOG_ERR("TLS socket options failed (%d)", ret);
        goto fail;
    }

    if (zsock_connect(sock, res->ai_addr, res->ai_addrlen) < 0) {
        ret = -errno;
        LOG_ERR("TLS connect to %s failed (%d)", host, ret);
        goto fail;
    }

    c->sock = sock;
    strncpy(c->host, host, sizeof(c->host) - 1);
    ret = 0;
    goto out;

fail:
    zsock_close(sock);
out:
    zsock_freeaddrinfo(res);
    return ret;
}

/**
 * @brief Close one connection, if open.
 */
static void conn_close(struct conn* c)
{
    if (c->sock >= 0) {
        zsock_close(c->sock);
        c->sock    = -1;
        c->host[0] = '\0';
    }
}

void https_close(void)
{
    for (int i = 0; i < CONN_COUNT; i++) {
        conn_close(&conns[i]);
    }
}

/* ========================================================================= */
/* Request */
/* ========================================================================= */

/**
 * @brief HTTP client callback: collect the status and body.
 *
 * @param[in]   hrsp        response fragment
 * @param[in]   final_data  whether this is the last fragment
 * @param[in]   user_data   struct https_response
 *
 * @return 0 to keep receiving
 */
static int https_response_cb(struct http_response* hrsp, enum http_final_call final_data,
                             void* user_data)
{
    struct https_response* rsp = user_data;

    ARG_UNUSED(final_data);

    rsp->status = hrsp->http_status_code;

    if (hrsp->body_frag_start != NULL && hrsp->body_frag_len > 0) {
        size_t room = rsp->cap - rsp->len;
        size_t n    = MIN(room, hrsp->body_frag_len);

        memcpy(rsp->body + rsp->len, hrsp->body_frag_start, n);
        rsp->len += n;
        if (n < hrsp->body_frag_len) {
            rsp->overflow = true;
        }
    }

    return 0;
}

/**
 * @brief Send one request on the open connection.
 *
 * @return as https_request()
 */
static int https_send(int sock, enum http_method method, const char* host, const char* path,
                      const char* const* headers, const char* ctype, const char* body,
                      size_t body_len, struct https_response* rsp)
{
    struct http_request req = {
        .method             = method,
        .url                = path,
        .host               = host,
        .protocol           = "HTTP/1.1",
        .header_fields      = headers,
        .content_type_value = ctype,
        .payload            = body,
        .payload_len        = body_len,
        .response           = https_response_cb,
        .recv_buf           = recv_buf,
        .recv_buf_len       = sizeof(recv_buf),
    };
    int ret;

    rsp->len      = 0;
    rsp->overflow = false;
    rsp->status   = 0;

    ret = http_client_req(sock, &req, REQ_TIMEOUT_MS, rsp);
    if (ret < 0) {
        return ret;
    }

    return (rsp->status == 0) ? -ECONNRESET : 0;
}

int https_init(void)
{
    int ret = tls_credential_add(CA_TAG, TLS_CREDENTIAL_CA_CERTIFICATE, ca_roots, sizeof(ca_roots));

    if (ret < 0 && ret != -EEXIST) {
        LOG_ERR("Adding root CAs failed (%d)", ret);
        return ret;
    }

    return 0;
}

int https_request(enum http_method method, const char* host, const char* path,
                  const char* const* headers, const char* ctype, const char* body, size_t body_len,
                  struct https_response* rsp)
{
    struct conn* c      = &conns[0];
    bool         reused = false;
    int          ret    = 0;

    /* The open connection to this host, else the longest unused slot */
    for (int i = 0; i < CONN_COUNT; i++) {
        if (conns[i].sock >= 0 && strcmp(conns[i].host, host) == 0) {
            c      = &conns[i];
            reused = true;
            break;
        }
        if (conns[i].used_ms < c->used_ms) {
            c = &conns[i];
        }
    }

    if (!reused) {
        conn_close(c);
        ret = https_connect(c, host);
        if (ret < 0) {
            return ret;
        }
    }
    c->used_ms = k_uptime_get();

    ret = https_send(c->sock, method, host, path, headers, ctype, body, body_len, rsp);
    if (ret < 0 && reused) {
        /* The server closed the kept-alive connection; try once more */
        conn_close(c);
        ret = https_connect(c, host);
        if (ret == 0) {
            ret = https_send(c->sock, method, host, path, headers, ctype, body, body_len, rsp);
        }
    }

    if (ret < 0) {
        LOG_WRN("%s %s%s failed (%d)", http_method_str(method), host, path, ret);
        conn_close(c);
    }

    return ret;
}
