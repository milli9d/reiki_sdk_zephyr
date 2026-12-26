/*
 * Copyright (c) 2026 Milind Singh
 * SPDX-License-Identifier: MIT
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/settings/settings.h>
#include <lvgl.h>
#include <lvgl_display.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(invert, LOG_LEVEL_INF);

#include "invert.h"

#define SETTINGS_ROOT "disp"
#define APPLY_MS      100

/*
 * The accelerometer axis that points up the screen when it is the right way
 * up, and its sign. It has to read this much of gravity (about 30 degrees of
 * tilt) for a few samples in a row, so lying flat or a jolt changes nothing.
 */
#define UP_AXIS      0 /* X */
#define UP_SIGN      1
#define TILT_MM_S2   5000
#define TILT_SAMPLES 4

static const struct device* const imu = DEVICE_DT_GET_ONE(qst_qmi8658a);

/** Asked for by the shell or flash, applied on the LVGL thread. */
static atomic_t wanted;

/** Written on the LVGL thread, read by the shell. */
static atomic_t gravity[3];
static atomic_t gravity_valid;

/** What the accelerometer says; only touched on the LVGL thread. */
static bool held_upside_down;

/**
 * @brief Settings loader for the stored flag.
 */
static int invert_settings_set(const char* key, size_t len, settings_read_cb read_cb, void* cb_arg)
{
    uint8_t on;

    if (strcmp(key, "invert") != 0 || len != sizeof(on) ||
        read_cb(cb_arg, &on, sizeof(on)) != sizeof(on)) {
        return -ENOENT;
    }

    atomic_set(&wanted, on <= INVERT_AUTO ? on : INVERT_OFF);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(disp, SETTINGS_ROOT, NULL, invert_settings_set, NULL, NULL);

/**
 * @brief Flush callback: turn the area and its pixels, then send as usual.
 *
 * Rows have no padding (LV_DRAW_BUF_STRIDE_ALIGN is 1), so reversing the
 * whole buffer turns it upside down.
 */
static void on_flush(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map)
{
    lv_area_t panel = *area;

    if (lv_display_get_rotation(disp) == LV_DISPLAY_ROTATION_180) {
        uint16_t* head = (uint16_t*)px_map;
        uint16_t* tail = head + lv_area_get_size(area) - 1;

        while (head < tail) {
            uint16_t px = *head;

            *head++ = *tail;
            *tail-- = px;
        }
        lv_display_rotate_area(disp, &panel);
    }

    lvgl_flush_cb_16bit(disp, &panel, px_map);
}

/**
 * @brief Read the accelerometer and note which way up the board is held.
 */
static void sample(void)
{
    static int         count;
    struct sensor_value accel[3];
    int32_t             up;

    if (!device_is_ready(imu) || sensor_sample_fetch(imu) < 0 ||
        sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel) < 0) {
        return;
    }

    for (int i = 0; i < 3; i++) {
        atomic_set(&gravity[i], (atomic_val_t)sensor_value_to_milli(&accel[i]));
    }
    atomic_set(&gravity_valid, 1);

    up = UP_SIGN * (int32_t)atomic_get(&gravity[UP_AXIS]);
    if (held_upside_down ? (up > TILT_MM_S2) : (up < -TILT_MM_S2)) {
        if (++count >= TILT_SAMPLES) {
            held_upside_down = !held_upside_down;
            count            = 0;
        }
    } else {
        count = 0;
    }
}

/**
 * @brief Bring LVGL in line with the setting.
 */
static void apply(lv_timer_t* t)
{
    lv_display_t*         disp = lv_display_get_default();
    lv_display_rotation_t rot;

    ARG_UNUSED(t);

    sample();
    rot = invert_active() ? LV_DISPLAY_ROTATION_180 : LV_DISPLAY_ROTATION_0;

    if (lv_display_get_rotation(disp) != rot) {
        /* Redraws the whole screen */
        lv_display_set_rotation(disp, rot);
    }
}

BUILD_ASSERT(CONFIG_LV_DRAW_BUF_STRIDE_ALIGN == 1, "on_flush() assumes unpadded rows");

void invert_init(void)
{
    int ret = settings_load_subtree(SETTINGS_ROOT);

    if (ret < 0) {
        LOG_WRN("Stored screen setting unavailable (%d)", ret);
    }

    if (!device_is_ready(imu)) {
        LOG_WRN("Accelerometer not ready; auto invert will not work");
    }

    lv_display_set_flush_cb(lv_display_get_default(), on_flush);
    apply(NULL);
    lv_timer_create(apply, APPLY_MS, NULL);
}

enum invert_mode invert_get(void)
{ return (enum invert_mode)atomic_get(&wanted); }

bool invert_active(void)
{
    enum invert_mode mode = invert_get();

    return mode == INVERT_ON || (mode == INVERT_AUTO && held_upside_down);
}

bool invert_gravity(int32_t mm_s2[3])
{
    for (int i = 0; i < 3; i++) {
        mm_s2[i] = (int32_t)atomic_get(&gravity[i]);
    }

    return atomic_get(&gravity_valid) != 0;
}

int invert_set(enum invert_mode mode)
{
    uint8_t value = (uint8_t)mode;

    atomic_set(&wanted, mode);
    return settings_save_one(SETTINGS_ROOT "/invert", &value, sizeof(value));
}
