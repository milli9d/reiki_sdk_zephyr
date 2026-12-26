/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <lvgl.h>

#include "splash.h"

#define GREEN     0x1DB954
#define DISC_SIZE 170
#define DISC_Y    (-30) /* from the screen centre */

#define GROW_MS    350
#define SWEEP_MS   250
#define STAGGER_MS 130
#define HOLD_MS    1800 /* when the fade out starts */
#define FADE_MS    250

#define ARC_START 245 /* LVGL angles: clockwise from 3 o'clock */
#define ARC_END   300

/** The three strokes: circle radius, its centre below the disc's, line width. */
static const struct {
    int radius;
    int drop;
    int width;
} strokes[] = {
    { 112, 74, 17 },
    { 90,  83, 14 },
    { 68,  92, 12 },
};

static void set_size(void* obj, int32_t v)
{ lv_obj_set_size(obj, v, v); }

static void set_sweep(void* obj, int32_t end)
{
    /* Hidden until it has length: a zero-length arc still draws its round cap */
    lv_obj_set_hidden(obj, end == ARC_START);
    lv_arc_set_bg_angles(obj, ARC_START, end);
}

static void set_opa(void* obj, int32_t v)
{ lv_obj_set_style_opa(obj, (lv_opa_t)v, 0); }

/**
 * @brief Animate one value of @p obj from @p from to @p to.
 */
static void animate(lv_obj_t* obj, lv_anim_exec_xcb_t exec, int from, int to, int ms, int delay,
                    lv_anim_path_cb_t path)
{
    lv_anim_t a;

    lv_anim_init(&a);
    lv_anim_set_var(&a, obj);
    lv_anim_set_exec_cb(&a, exec);
    lv_anim_set_values(&a, from, to);
    lv_anim_set_duration(&a, ms);
    lv_anim_set_delay(&a, delay);
    lv_anim_set_path_cb(&a, path);
    lv_anim_start(&a);
}

void splash_show(void)
{
    lv_obj_t* root = lv_obj_create(lv_layer_top());
    lv_obj_t* disc;
    lv_obj_t* name;

    lv_obj_remove_style_all(root);
    lv_obj_set_size(root, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(root, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(root, false);
    lv_obj_set_clickable(root, false);

    disc = lv_obj_create(root);
    lv_obj_remove_style_all(disc);
    lv_obj_set_style_radius(disc, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(disc, lv_color_hex(GREEN), 0);
    lv_obj_set_style_bg_opa(disc, LV_OPA_COVER, 0);
    lv_obj_set_size(disc, 0, 0);
    lv_obj_align(disc, LV_ALIGN_CENTER, 0, DISC_Y);
    animate(disc, set_size, 0, DISC_SIZE, GROW_MS, 0, lv_anim_path_overshoot);

    for (int i = 0; i < ARRAY_SIZE(strokes); i++) {
        lv_obj_t* arc = lv_arc_create(root);

        lv_obj_remove_style_all(arc);
        lv_obj_set_size(arc, 2 * strokes[i].radius, 2 * strokes[i].radius);
        lv_obj_align(arc, LV_ALIGN_CENTER, 0, DISC_Y + strokes[i].drop);
        lv_obj_set_clickable(arc, false);
        lv_obj_set_style_arc_color(arc, lv_color_black(), LV_PART_MAIN);
        lv_obj_set_style_arc_width(arc, strokes[i].width, LV_PART_MAIN);
        lv_obj_set_style_arc_rounded(arc, true, LV_PART_MAIN);
        lv_obj_set_style_arc_opa(arc, LV_OPA_COVER, LV_PART_MAIN);
        lv_arc_set_bg_angles(arc, ARC_START, ARC_START);
        lv_obj_set_hidden(arc, true);
        animate(arc, set_sweep, ARC_START, ARC_END, SWEEP_MS, GROW_MS + i * STAGGER_MS,
                lv_anim_path_ease_out);
    }

    name = lv_label_create(root);
    lv_label_set_text(name, "Spotify");
    lv_obj_set_style_text_font(name, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(name, lv_color_white(), 0);
    lv_obj_align(name, LV_ALIGN_CENTER, 0, DISC_Y + DISC_SIZE / 2 + 45);
    lv_obj_set_style_opa(name, LV_OPA_TRANSP, 0);
    animate(name, set_opa, LV_OPA_TRANSP, LV_OPA_COVER, 300, GROW_MS + 300, lv_anim_path_linear);

    animate(root, set_opa, LV_OPA_COVER, LV_OPA_TRANSP, FADE_MS, HOLD_MS, lv_anim_path_linear);
    lv_obj_delete_delayed(root, HOLD_MS + FADE_MS);
}
