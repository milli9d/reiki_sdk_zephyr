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

void tracks_set_next(struct tracks* t, const struct track* next, int n)
{
    t->ahead = (n < TRACKS_AHEAD_LEN) ? n : TRACKS_AHEAD_LEN;
    memcpy(t->next, next, sizeof(t->next[0]) * t->ahead);
}

/**
 * @brief Drop the first @p n tracks ahead.
 */
static void drop_next(struct tracks* t, int n)
{
    t->ahead -= n;
    memmove(&t->next[0], &t->next[n], sizeof(t->next[0]) * t->ahead);
}

/**
 * @brief Put the current track at the front of the tracks ahead.
 */
static void unshift_current(struct tracks* t)
{
    int keep = (t->ahead < TRACKS_AHEAD_LEN) ? t->ahead : TRACKS_AHEAD_LEN - 1;

    memmove(&t->next[1], &t->next[0], sizeof(t->next[0]) * keep);
    t->next[0] = t->current;
    t->ahead   = keep + 1;
}

void tracks_observe(struct tracks* t, const struct track* now)
{
    const struct track* prev = tracks_previous(t);

    if (strcmp(now->id, t->current.id) != 0) {
        if (prev != NULL && strcmp(now->id, prev->id) == 0) {
            /* Went back: what was playing is now next */
            unshift_current(t);
            t->count--;
        } else {
            int found = 0;

            while (found < t->ahead && strcmp(now->id, t->next[found].id) != 0) {
                found++;
            }
            if (t->ahead > 0 && found == t->ahead) {
                /* Jumped elsewhere: stepping back would not retrace what was heard */
                t->count = 0;
                t->ahead = 0;
            } else {
                push_current(t);
                drop_next(t, (found < t->ahead) ? found + 1 : t->ahead);
            }
        }
    }
    t->current = *now;
}

bool tracks_skip_next(struct tracks* t)
{
    /* On repeat the queue lists the current track again; a skip will not */
    if (t->ahead == 0 || strcmp(t->next[0].id, t->current.id) == 0) {
        return false;
    }
    push_current(t);
    t->current = t->next[0];
    drop_next(t, 1);

    return true;
}

bool tracks_skip_previous(struct tracks* t)
{
    if (t->count == 0) {
        return false;
    }
    unshift_current(t);
    t->current = t->history[--t->count];

    return true;
}
