/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <string.h>

#include "tracks.h"

/**
 * @brief Append the current track to the history, dropping the oldest if full.
 */
static void push_current(struct tracks* t)
{
    if (t->current.id[0] == '\0') {
        return;
    }
    if (t->count == TRACKS_HISTORY_LEN) {
        memmove(&t->history[0], &t->history[1], sizeof(t->history[0]) * (TRACKS_HISTORY_LEN - 1));
        t->count--;
    }
    t->history[t->count++] = t->current;
}

void tracks_reset(struct tracks* t)
{ memset(t, 0, sizeof(*t)); }

const struct track* tracks_previous(const struct tracks* t)
{ return (t->count > 0) ? &t->history[t->count - 1] : NULL; }

void tracks_observe(struct tracks* t, const struct track* now)
{
    const struct track* prev = tracks_previous(t);

    if (strcmp(now->id, t->current.id) != 0) {
        if (prev != NULL && strcmp(now->id, prev->id) == 0) {
            /* Went back: what was playing is now next */
            t->next = t->current;
            t->count--;
        } else {
            push_current(t);
            t->next.id[0] = '\0';
        }
    }
    t->current = *now;
}

bool tracks_skip_next(struct tracks* t)
{
    /* On repeat the queue lists the current track again; a skip will not */
    if (t->next.id[0] == '\0' || strcmp(t->next.id, t->current.id) == 0) {
        return false;
    }
    push_current(t);
    t->current    = t->next;
    t->next.id[0] = '\0';

    return true;
}

bool tracks_skip_previous(struct tracks* t)
{
    if (t->count == 0) {
        return false;
    }
    t->next    = t->current;
    t->current = t->history[--t->count];

    return true;
}
