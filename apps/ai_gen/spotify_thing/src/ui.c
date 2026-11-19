/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <stdio.h>

#include <zephyr/kernel.h>
#include <lvgl.h>

#include "art.h"
#include "spotify.h"
#include "ui.h"

/* ========================================================================= */
/* Layout */
/* ========================================================================= */

#define ART_Y      14
#define TITLE_Y    326
#define ARTIST_Y   352
#define BAR_Y      382
#define TIME_Y     390
#define BUTTONS_Y  406
#define TEXT_W     320
#define BUTTON_GAP 84
#define PLAY_SIZE  40
#define ART_RADIUS 14

#define COLOR_TEXT   0xFFFFFF
#define COLOR_SUBTLE 0xB3B3B3
#define COLOR_TRACK  0x404040
#define COLOR_ACCENT 0x1DB954 /* until a cover provides one */

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

static lv_obj_t* scr;
static lv_obj_t* art_img;
static lv_obj_t* art_placeholder;
static lv_obj_t* paused_overlay;
static lv_obj_t* title_lbl;
static lv_obj_t* artist_lbl;
static lv_obj_t* bar;
static lv_obj_t* elapsed_lbl;
static lv_obj_t* total_lbl;
static lv_obj_t* controls;
static lv_obj_t* play_lbl;

/** Last state pulled from the client. */
static struct now_playing np;
static uint32_t           shown_art_version;
static uint32_t           shown_elapsed_s = UINT32_MAX;

/** Cover header shared by both descriptors. */
#define ART_DSC_INIT \
    {                                                                                              \
        .header =                                                                                  \
            {                                                                                      \
                .magic  = LV_IMAGE_HEADER_MAGIC,                                                   \
                .cf     = LV_COLOR_FORMAT_RGB565,                                                  \
                .w      = ART_SIZE,                                                                \
                .h      = ART_SIZE,                                                                \
                .stride = ART_SIZE * 2,                                                            \
            },                                                                                     \
        .data_size = ART_SIZE * ART_SIZE * 2,                                                      \
    }

/**
 * Two descriptors, alternated per cover, so a new cover is always a new
 * image source and never served from a stale cache entry.
 */
static lv_image_dsc_t art_dsc[2] = { ART_DSC_INIT, ART_DSC_INIT };
static int            art_dsc_idx;

/* ========================================================================= */
/* Helpers */
/* ========================================================================= */

/**
 * @brief Scale each channel of a 0xRRGGBB colour.
 *
 * @param[in]   rgb         colour
 * @param[in]   num         scale numerator
 * @param[in]   den         scale denominator
 *
 * @return scaled colour, clamped
 */
static lv_color_t scale_color(uint32_t rgb, uint32_t num, uint32_t den)
{
    uint32_t r = MIN(((rgb >> 16) & 0xFF) * num / den, 255U);
    uint32_t g = MIN(((rgb >> 8) & 0xFF) * num / den, 255U);
    uint32_t b = MIN((rgb & 0xFF) * num / den, 255U);

    return lv_color_make(r, g, b);
}

/**
 * @brief Brighten a dark colour enough to read as an accent on black.
 *
 * @param[in]   rgb         average cover colour
 *
 * @return accent colour
 */
static lv_color_t accent_from(uint32_t rgb)
{
    uint32_t r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
    uint32_t peak = MAX(MAX(r, g), MAX(b, 1U));

    /* Push the brightest channel to ~230, keeping the hue */
    return scale_color(rgb, 230, peak);
}

/**
 * @brief Format milliseconds as m:ss.
 *
 * @param[out]  buf         destination
 * @param[in]   len         size of @p buf
 * @param[in]   ms          time in milliseconds
 */
static void fmt_time(char* buf, size_t len, uint32_t ms)
{
    uint32_t s = ms / 1000;

    snprintf(buf, len, "%u:%02u", s / 60, s % 60);
}

/**
 * @brief Current position, advanced locally since the last poll.
 *
 * @return position in milliseconds
 */
static uint32_t current_progress(void)
{
    uint32_t pos = np.progress_ms;

    if (np.is_playing) {
        pos += (uint32_t)(k_uptime_get() - np.stamp_ms);
    }
    return MIN(pos, np.duration_ms);
}

/* ========================================================================= */
/* Events */
/* ========================================================================= */

/**
 * @brief Cover or play button tapped: toggle playback.
 */
static void on_toggle(lv_event_t* e)
{
    ARG_UNUSED(e);
    spotify_send(SPOTIFY_CMD_TOGGLE);
    ui_update();
}

/**
 * @brief Next button tapped.
 */
static void on_next(lv_event_t* e)
{
    ARG_UNUSED(e);
    spotify_send(SPOTIFY_CMD_NEXT);
}

/**
 * @brief Previous button tapped.
 */
static void on_previous(lv_event_t* e)
{
    ARG_UNUSED(e);
    spotify_send(SPOTIFY_CMD_PREVIOUS);
}

/**
 * @brief Swipe anywhere: left for next, right for previous.
 */
static void on_gesture(lv_event_t* e)
{
    lv_dir_t dir = lv_indev_get_gesture_dir(lv_indev_active());

    ARG_UNUSED(e);

    if (np.status != SPOTIFY_PLAYING) {
        return;
    }
    if (dir == LV_DIR_LEFT) {
        spotify_send(SPOTIFY_CMD_NEXT);
    } else if (dir == LV_DIR_RIGHT) {
        spotify_send(SPOTIFY_CMD_PREVIOUS);
    }
}

/* ========================================================================= */
/* Construction */
/* ========================================================================= */

/**
 * @brief Create a centred, single-line label.
 *
 * @param[in]   y           top edge
 * @param[in]   font        font
 * @param[in]   color       text colour
 *
 * @return the label
 */
static lv_obj_t* make_label(int y, const lv_font_t* font, uint32_t color)
{
    lv_obj_t* l = lv_label_create(scr);

    lv_obj_set_width(l, TEXT_W);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_label_set_text(l, "");

    return l;
}

/**
 * @brief Create a transparent button showing a symbol.
 *
 * @param[in]   parent      container
 * @param[in]   symbol      LV_SYMBOL_* text
 * @param[in]   cb          click handler
 *
 * @return the button's label
 */
static lv_obj_t* make_button(lv_obj_t* parent, const char* symbol, lv_event_cb_t cb)
{
    lv_obj_t* btn = lv_button_create(parent);
    lv_obj_t* lbl = lv_label_create(btn);

    lv_obj_set_size(btn, PLAY_SIZE, PLAY_SIZE);
    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_text_color(btn, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_set_style_text_font(btn, &lv_font_montserrat_24, 0);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);
    lv_label_set_text(lbl, symbol);
    lv_obj_center(lbl);

    return lbl;
}

void ui_init(void)
{
    lv_obj_t* btn;

    scr = lv_screen_active();
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);
    lv_obj_add_event_cb(scr, on_gesture, LV_EVENT_GESTURE, NULL);

    /* Placeholder tile shown until a cover arrives */
    art_placeholder = lv_obj_create(scr);
    lv_obj_set_size(art_placeholder, ART_SIZE, ART_SIZE);
    lv_obj_align(art_placeholder, LV_ALIGN_TOP_MID, 0, ART_Y);
    lv_obj_set_style_radius(art_placeholder, ART_RADIUS, 0);
    lv_obj_set_style_border_width(art_placeholder, 0, 0);
    lv_obj_set_style_bg_color(art_placeholder, lv_color_hex(0x181818), 0);
    lv_obj_set_scrollable(art_placeholder, false);
    lv_obj_t* note = lv_label_create(art_placeholder);
    lv_obj_set_style_text_font(note, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(note, lv_color_hex(0x535353), 0);
    lv_label_set_text(note, LV_SYMBOL_AUDIO);
    lv_obj_center(note);

    /* Cover; tap to toggle playback */
    art_img = lv_image_create(scr);
    lv_obj_set_size(art_img, ART_SIZE, ART_SIZE);
    lv_obj_align(art_img, LV_ALIGN_TOP_MID, 0, ART_Y);
    lv_obj_set_style_radius(art_img, ART_RADIUS, 0);
    lv_obj_set_style_clip_corner(art_img, true, 0);
    lv_obj_set_clickable(art_img, true);
    lv_obj_set_hidden(art_img, true);
    lv_obj_add_event_cb(art_img, on_toggle, LV_EVENT_CLICKED, NULL);

    /* Dim the cover with a play symbol while paused */
    paused_overlay = lv_obj_create(scr);
    lv_obj_set_size(paused_overlay, ART_SIZE, ART_SIZE);
    lv_obj_align(paused_overlay, LV_ALIGN_TOP_MID, 0, ART_Y);
    lv_obj_set_style_radius(paused_overlay, ART_RADIUS, 0);
    lv_obj_set_style_border_width(paused_overlay, 0, 0);
    lv_obj_set_style_bg_color(paused_overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(paused_overlay, LV_OPA_40, 0);
    lv_obj_set_scrollable(paused_overlay, false);
    lv_obj_set_clickable(paused_overlay, true);
    lv_obj_set_hidden(paused_overlay, true);
    lv_obj_add_event_cb(paused_overlay, on_toggle, LV_EVENT_CLICKED, NULL);
    lv_obj_t* big_play = lv_label_create(paused_overlay);
    lv_obj_set_style_text_font(big_play, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(big_play, lv_color_hex(COLOR_TEXT), 0);
    lv_label_set_text(big_play, LV_SYMBOL_PLAY);
    lv_obj_center(big_play);

    title_lbl  = make_label(TITLE_Y, &lv_font_montserrat_20, COLOR_TEXT);
    artist_lbl = make_label(ARTIST_Y, &lv_font_montserrat_16, COLOR_SUBTLE);

    bar = lv_bar_create(scr);
    lv_obj_set_size(bar, ART_SIZE, 4);
    lv_obj_align(bar, LV_ALIGN_TOP_MID, 0, BAR_Y);
    lv_bar_set_range(bar, 0, 1000);
    lv_obj_set_style_bg_color(bar, lv_color_hex(COLOR_TRACK), LV_PART_MAIN);
    lv_obj_set_style_bg_color(bar, lv_color_hex(COLOR_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_anim_duration(bar, 200, 0);

    elapsed_lbl = lv_label_create(scr);
    lv_obj_set_style_text_font(elapsed_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(elapsed_lbl, lv_color_hex(COLOR_SUBTLE), 0);
    lv_obj_align_to(elapsed_lbl, bar, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 4);
    total_lbl = lv_label_create(scr);
    lv_obj_set_style_text_font(total_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(total_lbl, lv_color_hex(COLOR_SUBTLE), 0);
    lv_obj_align_to(total_lbl, bar, LV_ALIGN_OUT_BOTTOM_RIGHT, 0, 4);

    /* Previous, play/pause, next */
    controls = lv_obj_create(scr);
    lv_obj_set_size(controls, ART_SIZE, PLAY_SIZE);
    lv_obj_align(controls, LV_ALIGN_TOP_MID, 0, BUTTONS_Y);
    lv_obj_set_style_bg_opa(controls, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(controls, 0, 0);
    lv_obj_set_style_pad_all(controls, 0, 0);
    lv_obj_set_scrollable(controls, false);

    make_button(controls, LV_SYMBOL_PREV, on_previous);
    play_lbl = make_button(controls, LV_SYMBOL_PAUSE, on_toggle);
    make_button(controls, LV_SYMBOL_NEXT, on_next);

    /* Lay the three buttons out around the centre; the middle one is solid */
    for (int i = 0; i < 3; i++) {
        lv_obj_align(lv_obj_get_child(controls, i), LV_ALIGN_CENTER, (i - 1) * BUTTON_GAP, 0);
    }
    btn = lv_obj_get_parent(play_lbl);
    lv_obj_set_style_bg_color(btn, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(btn, lv_color_black(), 0);
    lv_obj_set_style_text_font(btn, &lv_font_montserrat_20, 0);

    lv_obj_set_hidden(controls, true);
    lv_obj_set_hidden(bar, true);

    ui_update();
}

/* ========================================================================= */
/* Refresh */
/* ========================================================================= */

/**
 * @brief Show a setup or status message in place of the track.
 */
static void show_status(void)
{
    static const char* const headings[] = {
        [SPOTIFY_NEED_WIFI]  = LV_SYMBOL_WIFI "  Set up Wi-Fi",
        [SPOTIFY_CONNECTING] = LV_SYMBOL_REFRESH "  Connecting",
        [SPOTIFY_NEED_LOGIN] = LV_SYMBOL_SETTINGS "  Log in on the shell",
        [SPOTIFY_IDLE]       = LV_SYMBOL_AUDIO "  Nothing playing",
        [SPOTIFY_ERROR]      = LV_SYMBOL_WARNING "  Problem",
    };

    lv_label_set_text(title_lbl, headings[np.status]);
    lv_label_set_text(artist_lbl, np.status_text);
    lv_obj_set_hidden(controls, true);
    lv_obj_set_hidden(bar, true);
    lv_obj_set_hidden(paused_overlay, true);
    lv_label_set_text(elapsed_lbl, "");
    lv_label_set_text(total_lbl, "");
}

/**
 * @brief Swap in a new cover and retint the screen from its colour.
 */
static void show_cover(void)
{
    shown_art_version = np.art_version;
    if (np.art == NULL) {
        return;
    }

    art_dsc_idx ^= 1;
    art_dsc[art_dsc_idx].data = (const uint8_t*)np.art->pixels;
    lv_image_set_src(art_img, &art_dsc[art_dsc_idx]);
    lv_obj_set_hidden(art_img, false);
    lv_obj_fade_in(art_img, 300, 0);

    lv_obj_set_style_bg_color(scr, scale_color(np.art->avg_rgb, 1, 2), 0);
    lv_obj_set_style_bg_color(bar, accent_from(np.art->avg_rgb), LV_PART_INDICATOR);
}

void ui_update(void)
{
    char     buf[16];
    uint32_t elapsed;

    if (spotify_get(&np, np.version)) {
        if (np.art_version != shown_art_version) {
            show_cover();
        }

        if (np.status == SPOTIFY_PLAYING || (np.status == SPOTIFY_ERROR && np.title[0])) {
            lv_label_set_text(title_lbl, np.title);
            lv_label_set_text(artist_lbl, np.status == SPOTIFY_ERROR ? np.status_text : np.artist);
            lv_label_set_text(play_lbl, np.is_playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
            fmt_time(buf, sizeof(buf), np.duration_ms);
            lv_label_set_text(total_lbl, buf);
            lv_obj_set_hidden(controls, false);
            lv_obj_set_hidden(bar, false);
            if (np.is_playing || np.art == NULL) {
                lv_obj_set_hidden(paused_overlay, true);
            } else {
                lv_obj_set_hidden(paused_overlay, false);
            }
            shown_elapsed_s = UINT32_MAX;
        } else {
            show_status();
        }
    }

    if (np.status != SPOTIFY_PLAYING || np.duration_ms == 0) {
        return;
    }

    /* Advance the bar locally between polls */
    elapsed = current_progress();
    lv_bar_set_value(bar, (int32_t)((uint64_t)elapsed * 1000 / np.duration_ms), LV_ANIM_ON);
    if (elapsed / 1000 != shown_elapsed_s) {
        shown_elapsed_s = elapsed / 1000;
        fmt_time(buf, sizeof(buf), elapsed);
        lv_label_set_text(elapsed_lbl, buf);
    }
}
