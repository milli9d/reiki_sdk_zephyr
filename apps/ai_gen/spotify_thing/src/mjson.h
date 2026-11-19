/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

/**
 * @file mjson.h
 * @brief Tiny JSON tokenizer with path lookup, enough for Spotify responses.
 *
 * The document is tokenised once; values are then found by paths such as
 * "item.album.images.1.url" (object keys and array indices separated by dots).
 * Strings are returned unescaped into caller buffers.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Token types. */
enum mjson_type {
    MJSON_OBJECT,
    MJSON_ARRAY,
    MJSON_STRING,
    MJSON_PRIMITIVE, /**< number, true, false or null */
};

/** One token: a span of the source text. */
struct mjson_tok {
    uint8_t  type; /**< enum mjson_type */
    uint32_t start;
    uint32_t end;
    uint16_t size; /**< children: members of an object, items of an array */
};

/** A tokenised document. */
struct mjson_doc {
    const char*       src;
    struct mjson_tok* toks;
    int               count;
};

/**
 * @brief Tokenise @p len bytes of @p src.
 *
 * @param[out]  doc         document, referencing @p src and @p toks
 * @param[in]   src         JSON text
 * @param[in]   len         length of @p src
 * @param[in]   toks        token storage
 * @param[in]   max_toks    capacity of @p toks
 *
 * @return number of tokens, or -EINVAL on malformed input, -ENOMEM when full
 */
int mjson_parse(struct mjson_doc* doc, const char* src, size_t len, struct mjson_tok* toks,
                int max_toks);

/**
 * @brief Find the token at a dotted path from the root.
 *
 * @param[in]   doc         parsed document
 * @param[in]   path        e.g. "item.artists.0.name"
 *
 * @return token index, or -1 if absent
 */
int mjson_find(const struct mjson_doc* doc, const char* path);

/**
 * @brief Find a dotted path below token @p from.
 *
 * @param[in]   doc         parsed document
 * @param[in]   from        token to start at
 * @param[in]   path        relative path
 *
 * @return token index, or -1 if absent
 */
int mjson_find_from(const struct mjson_doc* doc, int from, const char* path);

/**
 * @brief Copy a string value, unescaped, into @p out.
 *
 * @param[in]   doc         parsed document
 * @param[in]   path        dotted path
 * @param[out]  out         destination, always NUL terminated
 * @param[in]   len         size of @p out
 *
 * @return true if a string was found
 */
bool mjson_get_str(const struct mjson_doc* doc, const char* path, char* out, size_t len);

/**
 * @brief Read an integer value.
 *
 * @param[in]   doc         parsed document
 * @param[in]   path        dotted path
 * @param[out]  out         the value
 *
 * @return true if a number was found
 */
bool mjson_get_int(const struct mjson_doc* doc, const char* path, int64_t* out);

/**
 * @brief Read a boolean value.
 *
 * @param[in]   doc         parsed document
 * @param[in]   path        dotted path
 * @param[out]  out         the value
 *
 * @return true if true/false was found
 */
bool mjson_get_bool(const struct mjson_doc* doc, const char* path, bool* out);

/**
 * @brief Number of children of an object or array token.
 *
 * @param[in]   doc         parsed document
 * @param[in]   tok         token index
 *
 * @return child count, 0 for scalars or tok < 0
 */
int mjson_size(const struct mjson_doc* doc, int tok);
