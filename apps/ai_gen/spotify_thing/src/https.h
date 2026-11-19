/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file https.h
 * @brief Minimal HTTPS client: one kept-alive TLS connection at a time.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/net/http/method.h>

/** Response collected into a caller buffer. */
struct https_response {
    uint8_t* body;     /**< where the body is written */
    size_t   cap;      /**< size of @ref body */
    size_t   len;      /**< bytes of body received */
    bool     overflow; /**< the body did not fit */
    uint16_t status;   /**< HTTP status code, 0 if none */
};

/**
 * @brief Register the root CAs with the TLS stack.
 *
 * @return 0 on success, negative errno otherwise
 */
int https_init(void);

/**
 * @brief Make one request, reusing the open connection when the host matches.
 *
 * Retries once on a fresh connection when a reused one turns out closed.
 *
 * @param[in]   method      HTTP method
 * @param[in]   host        server name, also used for SNI and certificate checks
 * @param[in]   path        request target, e.g. "/v1/me/player"
 * @param[in]   headers     extra header lines ending in "\r\n", NULL terminated
 * @param[in]   ctype       Content-Type of @p body, or NULL
 * @param[in]   body        request body, or NULL
 * @param[in]   body_len    length of @p body
 * @param[out]  rsp         status and body
 *
 * @return 0 when a response arrived (check rsp->status), negative errno otherwise
 */
int https_request(enum http_method method, const char* host, const char* path,
                  const char* const* headers, const char* ctype, const char* body, size_t body_len,
                  struct https_response* rsp);

/**
 * @brief Close the open connection, if any.
 */
void https_close(void);
