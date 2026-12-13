/*
 * Camera UI: touch input, actions and redraws of the overlay (see ui_draw.h for the drawing).
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

/* Starts the UI task (touch polling, overlay redraws). Call after the display is up. */
void ui_start(void);

/* A full-screen page (menu, presets, Wi-Fi, keyboard, PIN) covers the picture: the renderer can skip video frames */
bool ui_fullscreen(void);

/* The monitoring tools the Tab5 draws into the picture (bits UI_VT_* of ui_draw.h); read by the renderer for
   every frame */
uint8_t ui_video_tools(void);

/* HDMI picture present or gone, with a short description of the format (shown in the menu) */
void ui_set_video(bool on, const char *info);


/* 2x zoom (pinch): true while zoomed, with the view point (0..1280, 0..720 of the unzoomed picture)
 * to show in the middle. Called by the renderer every frame. */
bool ui_zoom(float *vx, float *vy);

/* Where the picture comes from (the live view setting) */
typedef enum {
    UI_VIEW_OFF,                /* nowhere: remote only */
    UI_VIEW_HDMI,               /* the HDMI capture adapter on USB-A */
    UI_VIEW_WIFI,               /* the camera's own live view over Wi-Fi */
} ui_view_t;

/* The live view setting. The handler (called from the UI task) applies a change. */
ui_view_t ui_live_view(void);
void ui_set_live_view_handler(void (*handler)(ui_view_t view));
