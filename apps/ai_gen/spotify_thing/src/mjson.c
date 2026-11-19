/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/sys/util.h>

#include "mjson.h"

/* ========================================================================= */
/* Tokenizer */
/* ========================================================================= */

/**
 * @brief Allocate the next token.
 *
 * @param[in,out] doc       document being built
 * @param[in]   max         capacity
 * @param[in]   type        token type
 * @param[in]   start       start offset in the source
 *
 * @return token index, or -ENOMEM
 */
static int tok_new(struct mjson_doc* doc, int max, enum mjson_type type, uint32_t start)
{
    struct mjson_tok* t;

    if (doc->count >= max) {
        return -ENOMEM;
    }
    t        = &doc->toks[doc->count];
    t->type  = type;
    t->start = start;
    t->end   = start;
    t->size  = 0;

    return doc->count++;
}

int mjson_parse(struct mjson_doc* doc, const char* src, size_t len, struct mjson_tok* toks,
                int max_toks)
{
    /* Open containers; JSON from Spotify nests well under this */
    int    stack[24];
    int    depth = 0;
    size_t i;

    doc->src   = src;
    doc->toks  = toks;
    doc->count = 0;

    for (i = 0; i < len; i++) {
        char c = src[i];
        int  t;

        switch (c) {
            case '{':
            case '[':
                t = tok_new(doc, max_toks, (c == '{') ? MJSON_OBJECT : MJSON_ARRAY, i);
                if (t < 0) {
                    return t;
                }
                /* In an object the key was already counted */
                if (depth > 0 && toks[stack[depth - 1]].type == MJSON_ARRAY) {
                    toks[stack[depth - 1]].size++;
                }
                if (depth >= (int)ARRAY_SIZE(stack)) {
                    return -EINVAL;
                }
                stack[depth++] = t;
                break;

            case '}':
            case ']':
                if (depth == 0) {
                    return -EINVAL;
                }
                toks[stack[--depth]].end = i + 1;
                break;

            case '"': {
                size_t s = ++i;

                while (i < len && src[i] != '"') {
                    if (src[i] == '\\') {
                        i++;
                    }
                    i++;
                }
                if (i >= len) {
                    return -EINVAL;
                }
                t = tok_new(doc, max_toks, MJSON_STRING, s);
                if (t < 0) {
                    return t;
                }
                toks[t].end = i;
                /* Objects count their keys, arrays their items */
                if (depth > 0) {
                    struct mjson_tok* parent = &toks[stack[depth - 1]];
                    size_t            k      = i + 1;

                    while (k < len &&
                           (src[k] == ' ' || src[k] == '\n' || src[k] == '\r' || src[k] == '\t')) {
                        k++;
                    }
                    if (parent->type == MJSON_ARRAY || (k < len && src[k] == ':')) {
                        parent->size++;
                    }
                }
                break;
            }

            case ' ':
            case '\t':
            case '\n':
            case '\r':
            case ':':
            case ',':
                break;

            default: {
                size_t s = i;

                while (i < len && strchr(" \t\r\n,]}", src[i]) == NULL) {
                    i++;
                }
                t = tok_new(doc, max_toks, MJSON_PRIMITIVE, s);
                if (t < 0) {
                    return t;
                }
                toks[t].end = i;
                if (depth > 0 && toks[stack[depth - 1]].type == MJSON_ARRAY) {
                    toks[stack[depth - 1]].size++;
                }
                i--;
                break;
            }
        }
    }

    return (depth == 0) ? doc->count : -EINVAL;
}

/* ========================================================================= */
/* Lookup */
/* ========================================================================= */

/**
 * @brief Index of the token following @p tok and all its children.
 *
 * @param[in]   doc         parsed document
 * @param[in]   tok         token index
 *
 * @return index of the next sibling position
 */
static int tok_skip(const struct mjson_doc* doc, int tok)
{
    uint32_t end = doc->toks[tok].end;

    tok++;
    while (tok < doc->count && doc->toks[tok].start < end) {
        tok++;
    }

    return tok;
}

/**
 * @brief Whether string token @p tok equals @p key (length @p klen).
 */
static bool tok_eq(const struct mjson_doc* doc, int tok, const char* key, size_t klen)
{
    const struct mjson_tok* t = &doc->toks[tok];

    return t->type == MJSON_STRING && t->end - t->start == klen &&
           memcmp(doc->src + t->start, key, klen) == 0;
}

int mjson_find_from(const struct mjson_doc* doc, int from, const char* path)
{
    int tok = from;

    while (tok >= 0 && tok < doc->count && *path != '\0') {
        const struct mjson_tok* t    = &doc->toks[tok];
        size_t                  klen = strcspn(path, ".");
        int                     child;

        child = tok + 1;
        if (t->type == MJSON_OBJECT) {
            int found = -1;

            for (int m = 0; m < t->size && child < doc->count; m++) {
                int value = child + 1;

                if (tok_eq(doc, child, path, klen)) {
                    found = value;
                    break;
                }
                child = tok_skip(doc, value);
            }
            tok = found;
        } else if (t->type == MJSON_ARRAY) {
            long idx = strtol(path, NULL, 10);

            if (idx < 0 || idx >= t->size) {
                return -1;
            }
            for (long n = 0; n < idx; n++) {
                child = tok_skip(doc, child);
            }
            tok = child;
        } else {
            return -1;
        }

        path += klen;
        if (*path == '.') {
            path++;
        }
    }

    return (tok < doc->count) ? tok : -1;
}

int mjson_find(const struct mjson_doc* doc, const char* path)
{ return (doc->count > 0) ? mjson_find_from(doc, 0, path) : -1; }

int mjson_size(const struct mjson_doc* doc, int tok)
{
    if (tok < 0 || tok >= doc->count) {
        return 0;
    }
    return doc->toks[tok].size;
}

/* ========================================================================= */
/* Values */
/* ========================================================================= */

/**
 * @brief Append one UTF-8 encoded code point.
 *
 * @return bytes written, 0 if it does not fit
 */
static size_t put_utf8(char* out, size_t room, uint32_t cp)
{
    if (cp < 0x80 && room >= 1) {
        out[0] = (char)cp;
        return 1;
    }
    if (cp < 0x800 && room >= 2) {
        out[0] = (char)(0xC0 | (cp >> 6));
        out[1] = (char)(0x80 | (cp & 0x3F));
        return 2;
    }
    if (room >= 3) {
        out[0] = (char)(0xE0 | (cp >> 12));
        out[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        out[2] = (char)(0x80 | (cp & 0x3F));
        return 3;
    }
    return 0;
}

bool mjson_get_str(const struct mjson_doc* doc, const char* path, char* out, size_t len)
{
    int                     tok = mjson_find(doc, path);
    const struct mjson_tok* t;
    size_t                  o = 0;

    if (len == 0) {
        return false;
    }
    out[0] = '\0';
    if (tok < 0 || doc->toks[tok].type != MJSON_STRING) {
        return false;
    }

    t = &doc->toks[tok];
    for (uint32_t i = t->start; i < t->end && o + 1 < len; i++) {
        char c = doc->src[i];

        if (c != '\\' || i + 1 >= t->end) {
            out[o++] = c;
            continue;
        }

        c = doc->src[++i];
        switch (c) {
            case 'n':
                out[o++] = '\n';
                break;
            case 't':
                out[o++] = '\t';
                break;
            case 'r':
            case 'b':
            case 'f':
                break;
            case 'u':
                if (i + 4 < t->end) {
                    char     hex[5];
                    uint32_t cp;

                    memcpy(hex, doc->src + i + 1, 4);
                    hex[4] = '\0';
                    cp     = (uint32_t)strtoul(hex, NULL, 16);
                    i += 4;
                    /* Surrogate pairs (emoji) are outside the fonts; skip them */
                    if (cp >= 0xD800 && cp <= 0xDFFF) {
                        break;
                    }
                    o += put_utf8(out + o, len - 1 - o, cp);
                }
                break;
            default:
                out[o++] = c;
                break;
        }
    }
    out[o] = '\0';

    return true;
}

bool mjson_get_int(const struct mjson_doc* doc, const char* path, int64_t* out)
{
    int tok = mjson_find(doc, path);

    if (tok < 0 || doc->toks[tok].type != MJSON_PRIMITIVE) {
        return false;
    }

    char c = doc->src[doc->toks[tok].start];

    if (c != '-' && (c < '0' || c > '9')) {
        return false;
    }
    *out = strtoll(doc->src + doc->toks[tok].start, NULL, 10);

    return true;
}

bool mjson_get_bool(const struct mjson_doc* doc, const char* path, bool* out)
{
    int tok = mjson_find(doc, path);

    if (tok < 0 || doc->toks[tok].type != MJSON_PRIMITIVE) {
        return false;
    }

    switch (doc->src[doc->toks[tok].start]) {
        case 't':
            *out = true;
            return true;
        case 'f':
            *out = false;
            return true;
        default:
            return false;
    }
}
