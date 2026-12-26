/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <stdio.h>

#include <zephyr/kernel.h>
#include <lvgl.h>

#include "art.h"
#include "buttons.h"
#include "invert.h"
#include "splash.h"
#include "spotify.h"
#include "ui.h"

/*
 * Gestures, anywhere on the screen:
 *
 *   tap          play / pause
 *   swipe left   next track
 *   swipe right  previous track
 *   swipe up     volume up
 *   swipe down   volume down
 *   hold right   scrub forward, seeking on release
 *   hold left    scrub back
 *
 * Keys: BOOT toggles shuffle, PWR steps through the repeat modes. With the
 * screen upside down they swap, so each place on the case keeps its job.
 */

/* ========================================================================= */
/* Layout */
/* ========================================================================= */

#define ART_Y      24
#define TITLE_Y    340
#define ARTIST_Y   368
#define BAR_Y      402
#define TEXT_W     320
#define ART_RADIUS 14

#define TOAST_MS  900 /* how long the volume/skip pill stays up */
#define BUTTON_MS 20  /* key sampling period */

#define HOLD_MS         500   /* press this long to start scrubbing */
#define HOLD_SLOP       30    /* pixels a held finger may drift */
#define SCRUB_STEP_MS   2000  /* per long press repeat, every 100 ms */
#define SCRUB_FAST_MS   5000  /* the same, once held for a while */
#define SCRUB_FAST_AT   20    /* repeats before speeding up */
#define SCRUB_END_GAP   2000  /* stop short of the end, which would skip */

#define COLOR_TEXT   0xFFFFFF
#define COLOR_SUBTLE 0xB3B3B3
#define COLOR_TRACK  0x404040
#define COLOR_ACCENT 0x1DB954 /* until a cover provides one */

/* ========================================================================= */
/* Private Data */
/* ========================================================================= */

static lv_obj_t*   scr;
static lv_obj_t*   art_img;
static lv_obj_t*   art_placeholder;
static lv_obj_t*   paused_overlay;
static lv_obj_t*   title_lbl;
static lv_obj_t*   artist_lbl;
static lv_obj_t*   bar;
static lv_obj_t*   elapsed_lbl;
static lv_obj_t*   total_lbl;
static lv_obj_t*   shuffle_lbl;
static lv_obj_t*   repeat_lbl;
static lv_obj_t*   toast;
static lv_obj_t*   toast_lbl;
static lv_timer_t* toast_timer;

/** Last state pulled from the client. */
static struct now_playing np;
static uint32_t           shown_art_version;
static uint32_t           shown_elapsed_s = UINT32_MAX;
static int                shown_volume    = -1;

/** A hold in progress. */
static lv_point_t press_point;
static bool       scrubbing;
static int        scrub_dir; /**< 1 forward, -1 back */
static int        scrub_steps;
static uint32_t   scrub_ms;
static char       scrub_title[sizeof(np.title)];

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
/* Toast */
/* ========================================================================= */

/**
 * @brief Toast timer expired: hide the pill.
 */
static void toast_expired(lv_timer_t* t)
{
    lv_timer_pause(t);
    lv_obj_fade_out(toast, 150, 0);
}

/**
 * @brief Briefly show a pill over the cover.
 *
 * @param[in]   text        what to show
 */
static void show_toast(const char* text)
{
    lv_label_set_text(toast_lbl, text);
    /* Cancel a fade-out still running from the previous toast */
    lv_anim_delete(toast, NULL);
    lv_obj_set_style_opa(toast, LV_OPA_COVER, 0);
    lv_obj_set_hidden(toast, false);
    lv_timer_reset(toast_timer);
    lv_timer_resume(toast_timer);
}

/**
 * @brief Show the volume level in the toast.
 *
 * @param[in]   volume      0-100
 */
static void show_volume(int volume)
{
    char        buf[24];
    const char* icon = (volume == 0)   ? LV_SYMBOL_MUTE
                       : (volume < 50) ? LV_SYMBOL_VOLUME_MID
                                       : LV_SYMBOL_VOLUME_MAX;

    snprintf(buf, sizeof(buf), "%s  %d%%", icon, volume);
    show_toast(buf);
}

/* ========================================================================= */
/* Gestures */
/* ========================================================================= */

/**
 * @brief Tap anywhere: toggle playback.
 *
 * LVGL still reports a click when a swipe is released, so a release that
 * produced a gesture is ignored here. Holds are not short clicks.
 */
static void on_click(lv_event_t* e)
{
    ARG_UNUSED(e);

    if (lv_indev_get_gesture_dir(lv_indev_active()) != LV_DIR_NONE ||
        np.status != SPOTIFY_PLAYING) {
        return;
    }

    spotify_send(SPOTIFY_CMD_TOGGLE);
    ui_update();
}

/**
 * @brief Swipe: left/right change track, up/down change volume.
 */
static void on_gesture(lv_event_t* e)
{
    ARG_UNUSED(e);

    if (np.status != SPOTIFY_PLAYING || scrubbing) {
        return;
    }

    switch (lv_indev_get_gesture_dir(lv_indev_active())) {
        case LV_DIR_LEFT:
            spotify_send(SPOTIFY_CMD_NEXT);
            show_toast("Next  " LV_SYMBOL_NEXT);
            ui_update();
            break;
        case LV_DIR_RIGHT:
            spotify_send(SPOTIFY_CMD_PREVIOUS);
            show_toast(LV_SYMBOL_PREV "  Previous");
            ui_update();
            break;
        case LV_DIR_TOP:
        case LV_DIR_BOTTOM:
            if (!np.supports_volume || np.volume < 0) {
                show_toast(LV_SYMBOL_MUTE "  No volume control");
                break;
            }
            spotify_send(lv_indev_get_gesture_dir(lv_indev_active()) == LV_DIR_TOP
                             ? SPOTIFY_CMD_VOL_UP
                             : SPOTIFY_CMD_VOL_DOWN);
            ui_update();
            break;
        default:
            break;
    }
}

/* ========================================================================= */
/* Scrubbing */
/* ========================================================================= */

/**
 * @brief Move the scrub position one step and show it.
 *
 * @param[in]   step_ms     distance to move
 */
static void scrub_by(uint32_t step_ms)
{
    uint32_t end = np.duration_ms - MIN(np.duration_ms, SCRUB_END_GAP);
    char     time[16];
    char     text[32];

    if (scrub_dir > 0) {
        scrub_ms = MAX(scrub_ms, MIN(scrub_ms + step_ms, end));
    } else {
        scrub_ms -= MIN(scrub_ms, step_ms);
    }

    fmt_time(time, sizeof(time), scrub_ms);
    snprintf(text, sizeof(text), "%s  %s", scrub_dir > 0 ? LV_SYMBOL_NEXT : LV_SYMBOL_PREV, time);
    show_toast(text);
    ui_update();
}

/**
 * @brief Note where a press started.
 */
static void on_press(lv_event_t* e)
{
    ARG_UNUSED(e);

    lv_indev_get_point(lv_indev_active(), &press_point);
}

/**
 * @brief A finger held still: start scrubbing, towards the side it is on.
 */
static void on_hold(lv_event_t* e)
{
    lv_point_t p;

    ARG_UNUSED(e);

    lv_indev_get_point(lv_indev_active(), &p);
    /* A slow swipe is not a hold */
    if (np.status != SPOTIFY_PLAYING || np.duration_ms == 0 ||
        lv_indev_get_gesture_dir(lv_indev_active()) != LV_DIR_NONE ||
        LV_ABS(p.x - press_point.x) > HOLD_SLOP || LV_ABS(p.y - press_point.y) > HOLD_SLOP) {
        return;
    }

    scrubbing   = true;
    scrub_dir   = (p.x >= lv_obj_get_width(scr) / 2) ? 1 : -1;
    scrub_steps = 0;
    scrub_ms    = current_progress();
    strcpy(scrub_title, np.title);
    scrub_by(SCRUB_STEP_MS);
}

/**
 * @brief Still held: keep scrubbing.
 */
static void on_hold_repeat(lv_event_t* e)
{
    ARG_UNUSED(e);

    /* Give up if the track changed under the finger */
    if (scrubbing && strcmp(scrub_title, np.title) != 0) {
        scrubbing = false;
    }
    if (scrubbing) {
        scrub_by(++scrub_steps < SCRUB_FAST_AT ? SCRUB_STEP_MS : SCRUB_FAST_MS);
    }
}

/**
 * @brief Finger lifted: seek to where the scrub got to.
 */
static void on_release(lv_event_t* e)
{
    ARG_UNUSED(e);

    if (scrubbing) {
        scrubbing = false;
        if (strcmp(scrub_title, np.title) == 0) {
            spotify_seek(scrub_ms);
            ui_update();
        }
    }
}

/* ========================================================================= */
/* Keys */
/* ========================================================================= */

/**
 * @brief Sample the keys and act on new presses.
 */
static void on_button_timer(lv_timer_t* t)
{
    static const char* const repeat_text[] = {
        [SPOTIFY_REPEAT_OFF] = LV_SYMBOL_LOOP "  Repeat off",
        [SPOTIFY_REPEAT_ALL] = LV_SYMBOL_LOOP "  Repeat all",
        [SPOTIFY_REPEAT_ONE] = LV_SYMBOL_LOOP "  Repeat one",
    };
    uint32_t pressed = buttons_poll();

    ARG_UNUSED(t);

    if (pressed != 0) {
        /* A key wakes the screen, as a touch does */
        lv_display_trigger_activity(NULL);
    }
    if (pressed == 0 || np.status != SPOTIFY_PLAYING) {
        return;
    }

    if (invert_active()) {
        pressed = ((pressed & BUTTON_SHUFFLE) != 0 ? BUTTON_REPEAT : 0) |
                  ((pressed & BUTTON_REPEAT) != 0 ? BUTTON_SHUFFLE : 0);
    }

    if ((pressed & BUTTON_SHUFFLE) != 0) {
        spotify_send(SPOTIFY_CMD_SHUFFLE);
        ui_update();
        show_toast(np.shuffle ? LV_SYMBOL_SHUFFLE "  Shuffle on"
                              : LV_SYMBOL_SHUFFLE "  Shuffle off");
    }
    if ((pressed & BUTTON_REPEAT) != 0) {
        spotify_send(SPOTIFY_CMD_REPEAT);
        ui_update();
        show_toast(repeat_text[np.repeat]);
    }
}

/**
 * @brief Colour the shuffle and repeat icons under the progress bar.
 */
static void show_modes(void)
{
    lv_obj_set_style_text_color(shuffle_lbl,
                                lv_color_hex(np.shuffle ? COLOR_ACCENT : COLOR_TRACK), 0);
    lv_obj_set_style_text_color(
        repeat_lbl, lv_color_hex(np.repeat != SPOTIFY_REPEAT_OFF ? COLOR_ACCENT : COLOR_TRACK), 0);
    lv_label_set_text(repeat_lbl,
                      np.repeat == SPOTIFY_REPEAT_ONE ? LV_SYMBOL_LOOP " 1" : LV_SYMBOL_LOOP);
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
 * @brief Create a non-interactive rounded tile the size of the cover.
 *
 * @param[in]   color       fill colour
 * @param[in]   opa         fill opacity
 *
 * @return the tile
 */
static lv_obj_t* make_tile(uint32_t color, lv_opa_t opa)
{
    lv_obj_t* o = lv_obj_create(scr);

    lv_obj_set_size(o, ART_SIZE, ART_SIZE);
    lv_obj_align(o, LV_ALIGN_TOP_MID, 0, ART_Y);
    lv_obj_set_style_radius(o, ART_RADIUS, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_bg_color(o, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(o, opa, 0);
    lv_obj_set_scrollable(o, false);
    /* Touches go to the screen, which handles all gestures */
    lv_obj_set_clickable(o, false);

    return o;
}

/**
 * @brief Create a big symbol centred in @p parent.
 */
static void make_symbol(lv_obj_t* parent, const char* symbol, uint32_t color)
{
    lv_obj_t* l = lv_label_create(parent);

    lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_label_set_text(l, symbol);
    lv_obj_center(l);
}

void ui_init(void)
{
    scr = lv_screen_active();
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);
    lv_obj_add_event_cb(scr, on_click, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(scr, on_press, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(scr, on_hold, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(scr, on_hold_repeat, LV_EVENT_LONG_PRESSED_REPEAT, NULL);
    lv_obj_add_event_cb(scr, on_release, LV_EVENT_RELEASED, NULL);
    lv_obj_add_event_cb(scr, on_release, LV_EVENT_PRESS_LOST, NULL);
    for (lv_indev_t* in = lv_indev_get_next(NULL); in != NULL; in = lv_indev_get_next(in)) {
        lv_indev_set_long_press_time(in, HOLD_MS);
    }
    lv_obj_add_event_cb(scr, on_gesture, LV_EVENT_GESTURE, NULL);

    /* Placeholder until a cover arrives */
    art_placeholder = make_tile(0x181818, LV_OPA_COVER);
    make_symbol(art_placeholder, LV_SYMBOL_AUDIO, 0x535353);

    art_img = lv_image_create(scr);
    lv_obj_set_size(art_img, ART_SIZE, ART_SIZE);
    lv_obj_align(art_img, LV_ALIGN_TOP_MID, 0, ART_Y);
    lv_obj_set_style_radius(art_img, ART_RADIUS, 0);
    lv_obj_set_style_clip_corner(art_img, true, 0);
    lv_obj_set_clickable(art_img, false);
    lv_obj_set_hidden(art_img, true);

    /* Dim the cover with a play symbol while paused */
    paused_overlay = make_tile(0x000000, LV_OPA_40);
    make_symbol(paused_overlay, LV_SYMBOL_PLAY, COLOR_TEXT);
    lv_obj_set_hidden(paused_overlay, true);

    title_lbl  = make_label(TITLE_Y, &lv_font_montserrat_20, COLOR_TEXT);
    artist_lbl = make_label(ARTIST_Y, &lv_font_montserrat_16, COLOR_SUBTLE);

    bar = lv_bar_create(scr);
    lv_obj_set_size(bar, ART_SIZE, 4);
    lv_obj_align(bar, LV_ALIGN_TOP_MID, 0, BAR_Y);
    lv_obj_set_clickable(bar, false);
    lv_bar_set_range(bar, 0, 1000);
    lv_obj_set_style_bg_color(bar, lv_color_hex(COLOR_TRACK), LV_PART_MAIN);
    lv_obj_set_style_bg_color(bar, lv_color_hex(COLOR_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_anim_duration(bar, 200, 0);
    lv_obj_set_hidden(bar, true);

    elapsed_lbl = lv_label_create(scr);
    lv_obj_set_style_text_font(elapsed_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(elapsed_lbl, lv_color_hex(COLOR_SUBTLE), 0);
    lv_obj_align_to(elapsed_lbl, bar, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 6);
    total_lbl = lv_label_create(scr);
    lv_obj_set_style_text_font(total_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(total_lbl, lv_color_hex(COLOR_SUBTLE), 0);
    lv_obj_align_to(total_lbl, bar, LV_ALIGN_OUT_BOTTOM_RIGHT, 0, 6);

    shuffle_lbl = lv_label_create(scr);
    lv_label_set_text(shuffle_lbl, LV_SYMBOL_SHUFFLE);
    lv_obj_align(shuffle_lbl, LV_ALIGN_TOP_MID, -24, BAR_Y + 10);
    repeat_lbl = lv_label_create(scr);
    lv_label_set_text(repeat_lbl, LV_SYMBOL_LOOP);
    lv_obj_align(repeat_lbl, LV_ALIGN_TOP_MID, 24, BAR_Y + 10);
    lv_obj_set_hidden(shuffle_lbl, true);
    lv_obj_set_hidden(repeat_lbl, true);

    buttons_init();
    lv_timer_create(on_button_timer, BUTTON_MS, NULL);

    /* Pill for volume and skip feedback, over the bottom of the cover */
    toast = lv_obj_create(scr);
    lv_obj_set_size(toast, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_align(toast, LV_ALIGN_TOP_MID, 0, ART_Y + ART_SIZE - 64);
    lv_obj_set_style_radius(toast, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(toast, 0, 0);
    lv_obj_set_style_bg_color(toast, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(toast, LV_OPA_70, 0);
    lv_obj_set_style_pad_hor(toast, 18, 0);
    lv_obj_set_style_pad_ver(toast, 8, 0);
    lv_obj_set_scrollable(toast, false);
    lv_obj_set_clickable(toast, false);
    toast_lbl = lv_label_create(toast);
    lv_obj_set_style_text_font(toast_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(toast_lbl, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_center(toast_lbl);
    lv_obj_set_hidden(toast, true);

    toast_timer = lv_timer_create(toast_expired, TOAST_MS, NULL);
    lv_timer_set_repeat_count(toast_timer, -1);
    lv_timer_pause(toast_timer);
    lv_timer_set_auto_delete(toast_timer, false);

    ui_update();
    splash_show();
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
    lv_obj_set_hidden(bar, true);
    lv_obj_set_hidden(paused_overlay, true);
    lv_label_set_text(elapsed_lbl, "");
    lv_label_set_text(total_lbl, "");
    lv_obj_set_hidden(shuffle_lbl, true);
    lv_obj_set_hidden(repeat_lbl, true);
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
            fmt_time(buf, sizeof(buf), np.duration_ms);
            lv_label_set_text(total_lbl, buf);
            lv_obj_set_hidden(bar, false);
            lv_obj_set_hidden(shuffle_lbl, false);
            lv_obj_set_hidden(repeat_lbl, false);
            show_modes();
            lv_obj_set_hidden(paused_overlay, np.is_playing || np.art == NULL);
            shown_elapsed_s = UINT32_MAX;

            /* Show volume changes, from a swipe here or another device */
            if (np.volume >= 0 && shown_volume >= 0 && np.volume != shown_volume) {
                show_volume(np.volume);
            }
            shown_volume = np.volume;
        } else {
            show_status();
        }
    }

    if (np.status != SPOTIFY_PLAYING || np.duration_ms == 0) {
        return;
    }

    /* Advance the bar locally between polls */
    elapsed = scrubbing ? scrub_ms : current_progress();
    lv_bar_set_value(bar, (int32_t)((uint64_t)elapsed * 1000 / np.duration_ms), LV_ANIM_ON);
    if (elapsed / 1000 != shown_elapsed_s) {
        shown_elapsed_s = elapsed / 1000;
        fmt_time(buf, sizeof(buf), elapsed);
        lv_label_set_text(elapsed_lbl, buf);
    }
}
