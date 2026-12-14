/*
 * Camera UI: touch input, actions and overlay redraws. See ui.h; drawing is in ui_draw.c.
 *
 * The UI task polls the touch controller, turns touches into taps, slider drags and held
 * steppers, sends camera commands (cam.h) and redraws the parts of the overlay that changed,
 * either because of a touch or because the camera reported something.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "esp_lcd_touch.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp/touch.h"
#include "overlay.h"
#include "gfx.h"
#include "fonts.h"
#include "ui.h"
#include "ui_draw.h"
#include "cam.h"
#include "cam_wifi.h"
#include "tab5_bat.h"
#include "sd_presets.h"
#include "esp_heap_caps.h"      /* the redraw benchmark (TRACE_REDRAW) */
#include "vtools.h"

static const char *TAG = "ui";

#define POLL_MS             10
#define TAP_SLOP            36          /* a touch that moves further is not a tap */
#define REPEAT_DELAY_US     450000
#define REPEAT_US           110000
#define TOAST_US            2500000
#define SAVE_DELAY_US       2000000
#define SETTINGS_VERSION    8           /* 4 added live_view, 5 simple_view, 6 wifi_view, 7 the Tab5's overlays,
                                           8 without focus assist (the on/off buttons renumbered) */
#define BATTERY_US          2000000     /* Tab5 battery read interval */
#define PRESETS_VERSION     4           /* 2 added the names, 3 codec and quality, 4 the resolution */
#define IRIS_REPORT_US      800000      /* how long a preset load waits for the camera to confirm an iris step */
#define IRIS_SETTLE_US      150000      /* and then for further reports while the lens settles */
#define IRIS_MAX_STEPS      30
#define IRIS_CLOSE_ENOUGH   100         /* fixed16 aperture value, about 1/20 stop */
#define FOCUS_REDRAW_US     33000       /* the focus slider follows a drag at most ~30 times a second */
#define LONG_PRESS_US       600000      /* holding GUIDE, GRID or SAFE AREA this long opens its settings (tools panel) */
#define DOWN_SHOW_US        120000      /* a button shows pressed at least this long, also for a quick tap */

/* Parts of the overlay to redraw */
#define D_ALL               (1u << 0)
#define D_TOP               (1u << 1)
#define D_BOTTOM            (1u << 3)
#define D_STATUS            (1u << 5)
#define D_POWER             (1u << 6)
#define D_RECORD            (1u << 7)
#define D_SLOTS             (1u << 8)
#define D_M5BAT             (1u << 9)
#define D_PRESET            (1u << 10)
#define D_FOCUS             (1u << 11)
#define D_REC_TIME          (1u << 12)
#define D_FORMAT            (1u << 14)
/* The keyboard page's parts that typing changes: its text field, the keys that follow SHIFT, the keys in
   s_kb_redraw */
#define D_KB_FIELD          (1u << 15)
#define D_KB_LETTERS        (1u << 16)
#define D_KB_KEY            (1u << 17)
#define D_KB                (D_KB_FIELD | D_KB_LETTERS | D_KB_KEY)
/* The main screen's guides changed (from s_guides_drawn): drawn again where they were and are */
#define D_GUIDES            (1u << 18)
/* The Wi-Fi or the clips page's list scrolled */
#define D_LIST              (1u << 19)
/* A main-screen button showed pressed or let go: the controls in s_down_redraw */
#define D_DOWN              (1u << 20)
/* Logs redraws that take TRACE_SLOW_US or more (and all on the keyboard page), and UI loops that start that late:
   to find why typing and the on/off buttons lag */
#define TRACE_REDRAW        0
#define TRACE_SLOW_US       15000

static ui_model_t s_m;                  /* owned by the UI task */
static TaskHandle_t s_task;
static esp_lcd_touch_handle_t s_tp;
static volatile bool s_fullscreen;
static uint32_t s_dirty = D_ALL;
static int64_t s_toast_until;
static int64_t s_save_at;               /* when to save the changed settings, 0 = nothing to save */
static char s_power_drawn[12];          /* power badge text on screen */
static char s_m5bat_drawn[12];          /* Tab5 battery text on screen */
static int64_t s_battery_at;            /* next Tab5 battery read */
static int64_t s_focus_drawn_at;
static int64_t s_status_off_at;         /* when to switch the camera's HDMI status text off, 0 = done */

/* 2x zoom, read by the renderer every frame */
static portMUX_TYPE s_zoom_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_zoom_on;
static float s_zoom_vx, s_zoom_vy;      /* view point in the middle of the zoomed picture */

/* Pinch tracking */
static bool s_pinch;                    /* two fingers came down: no taps or drags until all are up */
static bool s_pinch_done;               /* this pinch zoomed in or out already: one change per pinch */
static float s_pinch_d0;                /* finger distance as the pinch began */
static void (*s_live_view_handler)(ui_view_t view);
/* Quality last used in each codec and Blackmagic RAW mode: 3:1, Q0, HQ until the camera reports one */
static int8_t s_last_braw = 2, s_last_braw_bitrate = 2, s_last_braw_quality = 0, s_last_prores = 0;
static int s_battery_avg;               /* smoothed Tab5 battery voltage, mV */
static int s_power_votes;               /* readings in a row that disagree with m5_external */
static bool s_power_known;

/* Mailboxes filled by other tasks */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_video_info[40];
static bool s_video_new;
/* Live view as shown (s_m.live) follows the adapter: without a picture for VIDEO_GRACE_US the screen is as
   with live view off (a stream restart doesn't count), until a picture comes again. The adapter gets
   VIDEO_START_US after the start and after live view is switched on */
#define VIDEO_GRACE_US      3000000
#define VIDEO_START_US      10000000
static int64_t s_video_seen_at, s_video_wait_until;

/* Preset load: the values go out at once, then the iris is stepped to the saved aperture */
static struct {
    bool active;
    bool waiting;                       /* an iris step is out, waiting for the camera to report it */
    int slot;
    int16_t target, before;             /* aperture to reach, and the camera's before the step */
    int dir, steps;                     /* last step's direction (0 = none yet), steps sent */
    int64_t deadline;                   /* for the camera's report of the step */
    int64_t next_at;                    /* the next step */
    char note[16];                      /* what to set on the camera by hand: the preset's codec, or its ProRes
                                           resolution; "" = nothing */
} s_load;

/* Touch tracking */
static bool s_down;
static int s_x0, s_y0, s_x, s_y;        /* where the finger landed, and at the last poll */
static ui_hit_t s_press;
static bool s_moved;
static int64_t s_press_at;
static bool s_long_done;                /* the press was a long press: no tap on release */
static bool s_tapped;                   /* the press already acted as the finger landed */
static int64_t s_rec_since;             /* when the camera started recording, as the Tab5 learnt it */
static int64_t s_next_repeat;
static int s_tx[2], s_ty[2], s_tn;      /* the touches of the last poll */
static int s_kb_fx, s_kb_fy;            /* where the finger on the keyboard's pressed key (kb_down) is */
static int64_t s_down_at;               /* when the button shown pressed (s_m.down) was pressed */
static bool s_down_held;                /* ... and the finger is still on it */
static ui_hit_t s_due;                  /* BACK, LIVE or LIST tapped: it acts once it has shown pressed; HIT_NONE: none */
static struct {
    uint8_t kind;
    int16_t index;
} s_down_redraw[4];                     /* the main screen's buttons to draw again (D_DOWN): pressed, or let go */
static int s_down_redraw_n;
static uint32_t s_kb_redraw[4];         /* keyboard keys to draw again (D_KB_KEY), a bit per code 0..127 */
static ui_settings_t s_guides_drawn;    /* the settings at the last redraw: the guides on the screen (D_GUIDES) */

/* ---- Settings ---- */

/* Settings of a first start; settings_load() keeps them where NVS holds nothing usable */
static void settings_defaults(void)
{
    s_m.set = (ui_settings_t){
        .grid_style = 0,
        .guide_ratio = 0,
        .guide_opacity = 50,
        .safe_pct = 90,
        .brightness = CONFIG_HDMI_BACKLIGHT_PERCENT,
        .power_voltage = false,
        .m5bat_voltage = false,
        .live_view = true,
        .simple_view = false,
        .wifi_view = true,
    };
}

/* The settings from NVS: a version byte, then ui_settings_t; the defaults if there are none of a known version */
static void settings_load(void)
{
    settings_defaults();
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t blob[1 + sizeof(ui_settings_t)];
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, "set", blob, &len) == ESP_OK) {
        /* Older versions had the same fields, up to the first one they lacked */
        if ((len == sizeof(blob) && (blob[0] == SETTINGS_VERSION || blob[0] == 7)) ||
            (len == 1 + offsetof(ui_settings_t, live_view) && blob[0] == 3) ||
            (len == 1 + offsetof(ui_settings_t, simple_view) && blob[0] == 4) ||
            (len == 1 + offsetof(ui_settings_t, wifi_view) && blob[0] == 5) ||
            (len == 1 + offsetof(ui_settings_t, video_tools) && blob[0] == 6)) {
            memcpy(&s_m.set, blob + 1, len - 1);
        }
        if (blob[0] < 7) {
            /* Before 7 the camera drew the overlays: the Tab5's start off, with a visible guide mask */
            s_m.set.guides = s_m.set.grid = s_m.set.safe = false;
            s_m.set.guide_opacity = 50;
        }
        if (blob[0] < 8) {
            /* 7 had focus assist (peaking), off here, and other numbers for the overlays CLEAN FEED keeps */
            s_m.set.video_tools &= UI_VT_ZEBRA | UI_VT_FALSE_COLOR;
            s_m.set.clean_feed = false;
            s_m.set.clean_restore = 0;
        }
        s_m.set.video_tools &= UI_VT_FALSE_COLOR | UI_VT_PEAKING;     /* zebra has no button */
        if (s_m.set.guide_ratio >= UI_GUIDE_COUNT) {
            s_m.set.guide_ratio = 0;
        }
        if (s_m.set.grid_style > 2) {
            s_m.set.grid_style = 0;
        }
    }
    nvs_close(h);
}

/* Stores the settings in NVS at once; changes usually go through settings_changed() instead */
static void settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    uint8_t blob[1 + sizeof(ui_settings_t)];
    blob[0] = SETTINGS_VERSION;
    memcpy(blob + 1, &s_m.set, sizeof(ui_settings_t));
    nvs_set_blob(h, "set", blob, sizeof(blob));
    nvs_commit(h);
    nvs_close(h);
}

/* The settings go to NVS SAVE_DELAY_US after the last change (take_updates), so a drag writes them once */
static void settings_changed(void)
{
    s_save_at = esp_timer_get_time() + SAVE_DELAY_US;
}

/* ---- Camera presets, kept in NVS ---- */

/* A preset as version 2 stored it: without codec and quality; version 1 also without the name */
typedef struct {
    bool used;
    uint8_t fps_flags;
    int16_t fps, sensor_fps, wb_kelvin, wb_tint, iris_av;
    int32_t iso, shutter;
    char name[UI_PRESET_NAME_MAX + 1];
} preset_v2_t;

/* Version 3: without the resolution, which version 4 added at the end */
typedef struct {
    bool used;
    uint8_t fps_flags;
    int16_t fps, sensor_fps, wb_kelvin, wb_tint, iris_av;
    int32_t iso, shutter;
    char name[UI_PRESET_NAME_MAX + 1];
    int8_t codec, codec_variant;
} preset_v3_t;

static uint8_t s_blob[1 + sizeof(s_m.presets)];  /* the presets as in NVS: a version byte, then the array */

/* The presets from NVS, converted from versions 1 and 2; all empty if there are none of a known version */
static void presets_load(void)
{
    memset(s_m.presets, 0, sizeof(s_m.presets));
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = sizeof(s_blob);
    if (nvs_get_blob(h, "presets", s_blob, &len) == ESP_OK) {
        if (len == sizeof(s_blob) && s_blob[0] == PRESETS_VERSION) {
            memcpy(s_m.presets, s_blob + 1, sizeof(s_m.presets));
        } else if (s_blob[0] == 3 && len == 1 + UI_PRESET_COUNT * sizeof(preset_v3_t)) {
            /* A version 3 preset is the start of one of now, which ends with the resolution: not saved */
            for (int i = 0; i < UI_PRESET_COUNT; i++) {
                memcpy(&s_m.presets[i], s_blob + 1 + i * sizeof(preset_v3_t), offsetof(ui_preset_t, width));
                s_m.presets[i].width = s_m.presets[i].height = 0;
                s_m.presets[i].windowed = false;
            }
        } else if ((s_blob[0] == 2 && len == 1 + UI_PRESET_COUNT * sizeof(preset_v2_t)) ||
                   (s_blob[0] == 1 && len == 1 + UI_PRESET_COUNT * offsetof(preset_v2_t, name))) {
            /* Each as long as its version stored it: a version 1 preset ends before the name */
            const size_t size = (len - 1) / UI_PRESET_COUNT;
            for (int i = 0; i < UI_PRESET_COUNT; i++) {
                preset_v2_t o = {0};
                memcpy(&o, s_blob + 1 + i * size, size);
                s_m.presets[i] = (ui_preset_t){
                    .used = o.used, .fps_flags = o.fps_flags, .fps = o.fps, .sensor_fps = o.sensor_fps,
                    .wb_kelvin = o.wb_kelvin, .wb_tint = o.wb_tint, .iris_av = o.iris_av, .iso = o.iso,
                    .shutter = o.shutter, .codec = -1, .codec_variant = -1,
                };
                memcpy(s_m.presets[i].name, o.name, sizeof(o.name));
            }
        }
    }
    nvs_close(h);
    /* Each name ends within its array, whatever NVS held */
    int used = 0;
    for (int i = 0; i < UI_PRESET_COUNT; i++) {
        s_m.presets[i].name[UI_PRESET_NAME_MAX] = 0;
        used += s_m.presets[i].used;
    }
    ESP_LOGI(TAG, "%d presets, stored as version %d", used, len > 0 ? s_blob[0] : 0);
}

/* Stores all presets in NVS; false if that failed */
static bool presets_save(void)
{
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    s_blob[0] = PRESETS_VERSION;
    memcpy(s_blob + 1, s_m.presets, sizeof(s_m.presets));
    const bool ok = nvs_set_blob(h, "presets", s_blob, sizeof(s_blob)) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

/* ---- Mailboxes ---- */

bool ui_fullscreen(void)
{
    return s_fullscreen;
}

bool ui_zoom(float *vx, float *vy)
{
    taskENTER_CRITICAL(&s_zoom_mux);
    const bool on = s_zoom_on;
    *vx = s_zoom_vx;
    *vy = s_zoom_vy;
    taskEXIT_CRITICAL(&s_zoom_mux);
    return on;
}

/* Zoom in on the view point (vx, vy), or out; the middle of a 2x picture stays a quarter screen in */
static void zoom_set(bool on, float vx, float vy)
{
    vx = vx < OV_W / 4.0f ? OV_W / 4.0f : (vx > OV_W * 0.75f ? OV_W * 0.75f : vx);
    vy = vy < OV_H / 4.0f ? OV_H / 4.0f : (vy > OV_H * 0.75f ? OV_H * 0.75f : vy);
    taskENTER_CRITICAL(&s_zoom_mux);
    s_zoom_on = on;
    s_zoom_vx = vx;
    s_zoom_vy = vy;
    taskEXIT_CRITICAL(&s_zoom_mux);
    if (s_m.zoomed != on) {
        s_m.zoomed = on;
        s_dirty |= D_STATUS;
    }
}

ui_view_t ui_live_view(void)
{
    /* Also asked before ui_start(): the USB-A port is powered first thing */
    static bool loaded;
    if (!loaded) {
        settings_load();
        loaded = true;
    }
    return !s_m.set.live_view ? UI_VIEW_OFF : (s_m.set.wifi_view ? UI_VIEW_WIFI : UI_VIEW_HDMI);
}

void ui_set_live_view_handler(void (*handler)(ui_view_t view))
{
    s_live_view_handler = handler;
}

void ui_set_video(bool on, const char *info)
{
    taskENTER_CRITICAL(&s_mux);
    snprintf(s_video_info, sizeof(s_video_info), "%s", on && info ? info : "");
    s_video_new = true;
    taskEXIT_CRITICAL(&s_mux);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

/* cam.c's change callback, from any task: wakes the UI task to take the changes */
static void cam_changed(void)
{
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

/* ---- Helpers ---- */

/* What a message redraws: the pages with a status bar whole, otherwise the status band */
static uint32_t toast_dirty(void)
{
    return s_m.page == PAGE_PRESETS || s_m.page == PAGE_MENU || s_m.page == PAGE_CLIPS ? D_ALL : D_STATUS;
}

/* Shows a message (printf format) for TOAST_US, in place of any before it */
static void __attribute__((format(printf, 1, 2))) toast(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_m.toast, sizeof(s_m.toast), fmt, ap);
    va_end(ap);
    s_toast_until = esp_timer_get_time() + TOAST_US;
    s_dirty |= toast_dirty();
}

/* True if the camera is connected; otherwise says so in a message */
static bool need_camera(void)
{
    if (s_m.cam.link == CAM_LINK_CONNECTED) {
        return true;
    }
    toast("Camera not connected");
    return false;
}

/* ---- The Tab5's overlays: frame guide, grid, safe area, false colour, peaking ---- */

/* The overlay (UI_OV_*) of an on/off button; 0 for CLEAN FEED */
static uint8_t mon_bit(int i)
{
    switch (i) {
    case MON_GUIDE:       return UI_OV_GUIDE;
    case MON_GRID:        return UI_OV_GRID;
    case MON_SAFE_AREA:   return UI_OV_SAFE;
    case MON_FALSE_COLOR: return UI_OV_FALSE_COLOR;
    case MON_PEAKING:     return UI_OV_PEAKING;
    default:              return 0;
    }
}

/* The overlays switched on (UI_OV_*) */
static uint8_t overlays_on(void)
{
    uint8_t bits = 0;
    for (int i = 0; i < MON_COUNT; i++) {
        if (ui_mon_state(&s_m, i)) {
            bits |= mon_bit(i);
        }
    }
    return bits;
}

/* Switches the overlays in bits (UI_OV_*) on and the others off. Drawn again only where they change: the guides
   over the picture and the buttons that changed (D_GUIDES); false colour and peaking show in the next frame */
static void set_overlays(uint8_t bits)
{
    ui_settings_t *s = &s_m.set;
    s->guides = bits & UI_OV_GUIDE;
    s->grid = bits & UI_OV_GRID;
    s->safe = bits & UI_OV_SAFE;
    s->video_tools = (uint8_t)((bits & UI_OV_FALSE_COLOR ? UI_VT_FALSE_COLOR : 0) |
                               (bits & UI_OV_PEAKING ? UI_VT_PEAKING : 0));
    settings_changed();
    s_dirty |= D_GUIDES | (s_m.popup == POP_TOOLS ? D_BOTTOM : 0);
}

/* An overlay (MON_*) on or off; on, it ends clean feed */
static void set_overlay(int i, bool on)
{
    const uint8_t bit = mon_bit(i);
    set_overlays(on ? overlays_on() | bit : overlays_on() & ~bit);
    if (on) {
        s_m.set.clean_feed = false;
    }
}

/* An on/off button under the status bar. CLEAN FEED switches every overlay off, and a second tap the same ones
   back on */
static void mon_toggle(int i)
{
    ui_settings_t *s = &s_m.set;
    if (i != MON_CLEAN_FEED) {
        set_overlay(i, !ui_mon_state(&s_m, i));
    } else if (s->clean_feed) {
        s->clean_feed = false;
        set_overlays(s->clean_restore);
    } else {
        s->clean_restore = overlays_on();
        s->clean_feed = true;
        set_overlays(0);
    }
}

uint8_t ui_video_tools(void)
{
#if TRACE_REDRAW
    /* Temporary: the tools on their own for a while after the start, to measure them on the live view */
    const int64_t t = esp_timer_get_time() / 1000000;
    if (t >= 20 && t < 65) {
        return t < 35 ? UI_VT_FALSE_COLOR : t < 50 ? UI_VT_PEAKING : UI_VT_FALSE_COLOR | UI_VT_PEAKING;
    }
#endif
    return s_m.set.video_tools;
}

/* The tool of the tools panel that sets an on/off button's overlay (GUIDE, GRID, SAFE AREA); -1 for the others */
static int mon_tool(int i)
{
    return i == MON_GUIDE ? TOOL_GUIDES : i == MON_GRID ? TOOL_GRID : i == MON_SAFE_AREA ? TOOL_SAFE : -1;
}

/* Opens panel p, or closes it if it is open already (a second tap on its button); POP_NONE closes any */
static void open_popup(ui_popup_t p)
{
    s_m.popup = s_m.popup == p ? POP_NONE : p;
    /* While a clip is shown, its panel instead of none */
    if (s_m.popup == POP_NONE && s_m.clip_shown >= 0) {
        s_m.popup = POP_PLAYBACK;
    }
    /* Its off-speed rows as they are: they only slide when off-speed is switched */
    s_m.fps_rows = ui_off_speed(&s_m) ? 1.0f : 0.0f;
    s_dirty |= D_TOP | D_STATUS | D_BOTTOM;   /* the frame icon is in the status band */
}

/* Shows page p, or with PAGE_NONE the main screen, without a panel (but playback's while a clip is shown) */
static void open_page(ui_page_t p)
{
    s_m.page = p;
    s_m.popup = p == PAGE_NONE && s_m.clip_shown >= 0 ? POP_PLAYBACK : POP_NONE;
    s_fullscreen = p != PAGE_NONE;
    s_m.kb_down = 0;
    s_m.down = HIT_NONE;
    s_down_held = false;
    s_due.kind = HIT_NONE;
    s_dirty |= D_ALL;
}

/* ---- Playback ---- */

/* Shows clip i of the list in place of the live view (its thumbnail), with the playback panel; -1: the live view
   again */
static void show_clip(int i)
{
    s_m.clip_shown = (int8_t)(i >= 0 && i < s_m.clip_n ? i : -1);
    cam_wifi_show_clip(s_m.clip_shown);
    s_m.popup = s_m.clip_shown >= 0 ? POP_PLAYBACK : POP_NONE;
    s_dirty |= D_TOP | D_STATUS | D_BOTTOM;
}

/* The clips page, with a new listing of the cards */
static void open_clips(void)
{
    if (!need_camera()) {
        return;
    }
    s_m.clip_scroll = 0;
    open_page(PAGE_CLIPS);
    cam_wifi_list_clips();
}

/* The clip PB_PREV or PB_NEXT (a) goes to, in the order they were recorded; -1: none. The list is newest first:
   the clip recorded before is the next one in it */
static int pb_neighbour(int a)
{
    const int i = s_m.clip_shown + (a == PB_PREV ? 1 : -1);
    return (a == PB_PREV || a == PB_NEXT) && s_m.clip_shown >= 0 && i >= 0 && i < s_m.clip_n ? i : -1;
}

/* A control of the playback panel (ui_pb_t) */
static void playback_action(int a)
{
    switch (a) {
    case PB_PREV:
    case PB_NEXT:
        if (pb_neighbour(a) >= 0) {
            show_clip(pb_neighbour(a));
        }
        break;
    case PB_LIVE:
        show_clip(-1);
        break;
    case PB_LIST:
        open_clips();
        break;
    default:
        break;
    }
    s_dirty |= D_BOTTOM;
}

/* v limited to lo .. hi */
static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Sets the backlight to the brightness setting */
static void apply_brightness(void)
{
    bsp_display_brightness_set(s_m.set.brightness);
}

/* ---- Value changes ---- */

/* A rate of UI_PROJECT_FPS: 23.98, 29.97 and 59.94 go as 24, 30 and 60 with the M-rate flag */
static void set_project_fps(int16_t fps)
{
    const bool mrate = fps == 23 || fps == 29 || fps == 59;
    cam_set_project_fps(mrate ? fps + 1 : fps, mrate);
}

/* The project frame rate one step up (dir 1) or down (-1) in UI_PROJECT_FPS */
static void step_project_fps(int dir)
{
    /* Up to what the resolution allows */
    const int n = ui_project_fps_count(&s_m.cam), i = ui_project_fps_index(&s_m.cam);
    set_project_fps(UI_PROJECT_FPS[clampi(i + dir, 0, n - 1)]);
}

/* Off-speed recording at sensor rate fps, kept within UI_OFFSPEED_MIN .. what the resolution allows */
static void set_off_speed_fps(int fps)
{
    cam_set_off_speed(true, (int16_t)clampi(fps, UI_OFFSPEED_MIN, ui_max_fps(&s_m.cam)));
}

/* Off-speed off, or on: at the sensor rate if that is above the project rate, otherwise at twice it */
static void toggle_off_speed(void)
{
    if (ui_off_speed(&s_m)) {
        cam_set_off_speed(false, 0);
    } else {
        const int fps = s_m.cam.sensor_fps > s_m.cam.file_fps ? s_m.cam.sensor_fps : s_m.cam.file_fps * 2;
        set_off_speed_fps(fps);
    }
}

/* < (dir -1) or > (dir 1) on the open panel; index 0 the value, 2 the FPS panel's project rate or the white
   balance's shift blue/amber, 3 its shift magenta/green */
static void step_value(int index, int dir)
{
    const cam_state_t *c = &s_m.cam;
    if (s_m.popup == POP_TOOLS) {
        ui_settings_t *s = &s_m.set;
        /* A new ratio, grid or size switches that overlay on */
        switch (s_m.tool) {
        case TOOL_GUIDES:
            s->guide_ratio = (uint8_t)((s->guide_ratio + UI_GUIDE_COUNT + dir) % UI_GUIDE_COUNT);
            set_overlay(MON_GUIDE, true);
            break;
        case TOOL_GRID:
            s->grid_style = (uint8_t)((s->grid_style + 3 + dir) % 3);
            set_overlay(MON_GRID, true);
            break;
        case TOOL_SAFE:
            s->safe_pct = (uint8_t)clampi(s->safe_pct + dir * 5, 50, 100);
            set_overlay(MON_SAFE_AREA, true);
            break;
        case TOOL_BRIGHTNESS:
            s->brightness = (uint8_t)clampi(s->brightness + dir * 5, 10, 100);
            apply_brightness();
            break;
        default:
            break;
        }
        settings_changed();
        s_dirty |= D_BOTTOM;
        return;
    }
    if (!need_camera()) {
        return;
    }
    switch (s_m.popup) {
    case POP_ISO:
        /* Through the camera's own values: AUTO below 100 */
        cam_step_choice(CAM_SETTING_ISO, dir);
        break;
    case POP_EV:
        cam_step_exposure(dir);
        break;
    case POP_SHUTTER: {
        if (c->tv_str[0]) {
            /* Through the camera's own speeds, slower to faster */
            cam_step_choice(CAM_SETTING_TV, dir);
            break;
        }
        if (ui_shutter_auto(c->ae_mode)) {
            break;      /* auto exposure drives it */
        }
        if (c->shutter_speed_mode) {
            /* As the camera measures it: speeds, none slower than one frame */
            const int fps = ui_exposure_fps(c);
            int lo = 0;
            while (lo < UI_SHUTTER_SPEED_COUNT - 1 && UI_SHUTTER_SPEEDS[lo] < fps) {
                lo++;
            }
            const int i = ui_nearest_index(UI_SHUTTER_SPEEDS, UI_SHUTTER_SPEED_COUNT, c->shutter_speed);
            cam_set_shutter_speed(UI_SHUTTER_SPEEDS[clampi(i + dir, lo, UI_SHUTTER_SPEED_COUNT - 1)]);
            break;
        }
        const int i = ui_nearest_index(UI_SHUTTER_STEPS, UI_SHUTTER_STEP_COUNT, c->shutter_angle);
        cam_set_shutter_angle(UI_SHUTTER_STEPS[clampi(i + dir, 0, UI_SHUTTER_STEP_COUNT - 1)]);
        break;
    }
    case POP_IRIS:
        if (!ui_iris_auto(c->ae_mode)) {
            cam_iris_step(dir);     /* "<" opens up (lower f-number) */
        }
        break;
    case POP_FPS:
        /* Index 2: the project frame rate's own row while off-speed */
        if (ui_off_speed(&s_m) && index != 2) {
            set_off_speed_fps(c->sensor_fps + dir);
        } else {
            step_project_fps(dir);
        }
        break;
    case POP_WB:
        if (index >= 2) {
            /* The shift: towards amber or green with > */
            if (!c->have_wb_shift) {
                toast("No white balance shift from the camera");
            }
            cam_step_wb_shift(index - 2, dir);
        } else if (c->have_wb) {
            /* Move to the next multiple of the step, even from between steps */
            const int k = c->wb_kelvin;
            const int next = dir > 0 ? (k / UI_WB_STEP + 1) * UI_WB_STEP : ((k + UI_WB_STEP - 1) / UI_WB_STEP - 1) * UI_WB_STEP;
            cam_set_wb((int16_t)clampi(next, UI_WB_MIN, UI_WB_MAX), c->wb_tint);
        }
        break;
    default:
        break;
    }
}

/* index: which of a panel's sliders; 1 is the FPS panel's project frame rate row while off-speed */
static void slide(int index, float f)
{
    const cam_state_t *c = &s_m.cam;
    if (s_m.popup == POP_TOOLS) {
        if (s_m.tool == TOOL_GUIDES) {
            /* The frame guide's mask in quarters (see draw_guides), switched on to see it */
            const uint8_t v = (uint8_t)(lroundf(f * 4) * 25);
            if (v != s_m.set.guide_opacity || !s_m.set.guides) {
                s_m.set.guide_opacity = v;
                set_overlay(MON_GUIDE, true);
            }
        } else if (s_m.tool == TOOL_BRIGHTNESS) {
            const uint8_t v = (uint8_t)(10 + lroundf(f * 90));
            if (v != s_m.set.brightness) {
                s_m.set.brightness = v;
                apply_brightness();
                s_dirty |= D_BOTTOM;
                settings_changed();
            }
        }
        return;
    }
    if (c->link != CAM_LINK_CONNECTED) {
        return;
    }
    switch (s_m.popup) {
    case POP_ISO: {
        const int32_t iso = UI_ISO_STEPS[lroundf(f * (UI_ISO_STEP_COUNT - 1))];
        if (iso != c->iso) {
            cam_set_iso(iso);
        }
        break;
    }
    case POP_IRIS: {
        const int16_t norm = (int16_t)lroundf(f * 2048);
        if (!c->have_iris_norm || abs(norm - c->iris_norm) >= 16) {
            cam_set_iris_norm(norm);
        }
        break;
    }
    case POP_FPS:
        if (ui_off_speed(&s_m) && index != 1) {
            const int fps = UI_OFFSPEED_MIN + (int)lroundf(f * (ui_max_fps(c) - UI_OFFSPEED_MIN));
            if (fps != c->sensor_fps) {
                set_off_speed_fps(fps);
            }
        } else {
            const int16_t fps = UI_PROJECT_FPS[lroundf(f * (ui_project_fps_count(c) - 1))];
            if (fps != ui_project_fps(c)) {
                set_project_fps(fps);
            }
        }
        break;
    case POP_WB:
        if (c->have_wb) {
            const int k = UI_WB_MIN + (int)lroundf(f * (UI_WB_MAX - UI_WB_MIN) / UI_WB_STEP) * UI_WB_STEP;
            if (k != c->wb_kelvin || c->wb_label[0]) {
                cam_set_wb((int16_t)k, c->wb_tint);
            }
        }
        break;
    case POP_EV:
        if (c->ev_n >= 2) {
            const int i = (int)lroundf(f * (c->ev_n - 1));
            if (i != c->ev_i) {
                cam_set_exposure_index(i);
            }
        }
        break;
    default:
        break;
    }
}

/* The open panel's switch: off-speed, or the Tab5's guides, grid or safe area */
static void toggle(void)
{
    if (s_m.popup == POP_TOOLS) {
        static const int mon[TOOL_COUNT] = {[TOOL_GUIDES] = MON_GUIDE, [TOOL_GRID] = MON_GRID, [TOOL_SAFE] = MON_SAFE_AREA,
                                            [TOOL_BRIGHTNESS] = -1};
        const int i = mon[s_m.tool];
        if (i >= 0) {
            set_overlay(i, !ui_mon_state(&s_m, i));
            s_dirty |= D_BOTTOM;
        }
        return;
    }
    if (need_camera() && s_m.popup == POP_FPS) {
        toggle_off_speed();
    }
}

/* Preset button i of the open panel (no camera preset): a value or, under auto exposure, an exposure mode */
static void preset(int i)
{
    if (!need_camera()) {
        return;
    }
    const cam_state_t *c = &s_m.cam;
    switch (s_m.popup) {
    case POP_ISO:
        if (i < UI_ISO_PRESET_COUNT) {
            if (UI_ISO_PRESETS[i]) {
                cam_set_iso(UI_ISO_PRESETS[i]);
            } else if (!cam_set_choice(CAM_SETTING_ISO, "auto")) {
                toast("The camera takes no ISO AUTO now");
            }
        }
        break;
    case POP_WB:
        /* The camera's own white balance (K: its colour temperature) */
        if (i < UI_WB_PRESET_COUNT && !cam_set_choice(CAM_SETTING_WB, UI_WB_PRESETS[i].mode)) {
            toast("The camera takes no %s white balance now", UI_WB_PRESETS[i].label);
        }
        break;
    case POP_MODE:
        if (i < c->mode_n) {
            cam_set_mode(i);
        }
        break;
    case POP_FPS:
        if (i < ui_offspeed_preset_count(c)) {
            set_off_speed_fps(UI_OFFSPEED_PRESETS[i]);
        }
        break;
    case POP_IRIS:
        if (i < UI_AE_MODE_COUNT && ui_iris_auto(c->ae_mode)) {
            cam_set_ae_mode(UI_IRIS_AE_MODES[i]);
        }
        break;
    case POP_SHUTTER:
        if (i < UI_SHUTTER_PRESET_COUNT) {
            if (ui_shutter_auto(c->ae_mode)) {
                cam_set_ae_mode(UI_SHUTTER_AE_MODES[i]);
            } else if (c->tv_n > 0) {
                /* The camera's own speed the button shows */
                const int k = ui_shutter_preset(c, i);
                if (k >= 0 && !cam_set_choice(CAM_SETTING_TV, c->tvs[k])) {
                    toast("The camera takes no %s now", c->tvs[k]);
                }
            } else if (!c->shutter_speed_mode) {
                cam_set_shutter_angle(UI_SHUTTER_PRESETS[i]);
            } else if (ui_exposure_fps(c) > 0) {
                cam_set_shutter_speed(ui_speed_from_angle(UI_SHUTTER_PRESETS[i], ui_exposure_fps(c)));
            }
        }
        break;
    default:
        break;
    }
}

/* ---- Camera presets (as in MagicPilot_Remote) ---- */

/* A message about a preset; fmt has one %s for its name */
static void preset_status(const char *fmt, int slot)
{
    char name[UI_PRESET_NAME_MAX + 8];
    ui_preset_name(&s_m, slot, name, sizeof(name));
    toast(fmt, name);
}

/* Marks preset i (-1: none) as the last loaded or saved, whose name the main screen shows */
static void set_active_preset(int i)
{
    if (s_m.preset_active != i) {
        s_m.preset_active = (int8_t)i;
        s_dirty |= D_PRESET;
    }
}

/* All presets to or from the microSD card in the Tab5 */
static void presets_to_sd(void)
{
    switch (sd_presets_save(s_m.presets, UI_PRESET_COUNT)) {
    case SD_OK:       toast("Saved to SD card: " SD_PRESETS_FILE); break;
    case SD_NO_CARD:  toast("No SD card in the Tab5"); break;
    default:          toast("Could not write to the SD card"); break;
    }
}

/* On the second LOAD FROM SD tap: the presets read are stored in NVS too; the last loaded one is forgotten */
static void presets_from_sd(void)
{
    /* Replaces the presets only when the file has some; back to the old ones if they can't be stored */
    static ui_preset_t before[UI_PRESET_COUNT];
    memcpy(before, s_m.presets, sizeof(before));
    int n = 0;
    switch (sd_presets_load(s_m.presets, UI_PRESET_COUNT, &n)) {
    case SD_OK:
        if (!presets_save()) {
            memcpy(s_m.presets, before, sizeof(before));
            toast("Could not store the presets from SD");
            break;
        }
        set_active_preset(-1);
        toast("%d preset%s loaded from the SD card", n, n == 1 ? "" : "s");
        break;
    case SD_NO_CARD:  toast("No SD card in the Tab5"); break;
    case SD_NO_FILE:  toast("No " SD_PRESETS_FILE " on the SD card"); break;
    default:          toast(SD_PRESETS_FILE " can't be read"); break;
    }
}

/* Stores the camera's current values; the iris is optional because some lenses don't report it */
static void preset_save(int i)
{
    const cam_state_t *c = &s_m.cam;
    /* The shutter as the camera measures it: an angle, or a speed stored negative */
    const int32_t shutter = c->shutter_speed_mode ? -c->shutter_speed : c->shutter_angle;
    if (c->link != CAM_LINK_CONNECTED || c->iso <= 0 || shutter == 0 || !c->have_format || c->file_fps <= 0 ||
        !c->have_wb || c->wb_kelvin <= 0) {
        toast("Connect camera to save preset");
        return;
    }
    const ui_preset_t before = s_m.presets[i];
    s_m.presets[i] = (ui_preset_t){
        .used = true,
        .fps_flags = (uint8_t)(c->format_flags & CAM_FMT_RATE_FLAGS),
        .fps = c->file_fps,
        .sensor_fps = c->sensor_fps,
        .wb_kelvin = c->wb_kelvin,
        .wb_tint = c->wb_tint,
        .iris_av = c->have_iris ? c->iris_av : INT16_MIN,
        .iso = c->iso,
        .shutter = shutter,
        .codec = c->codec,
        .codec_variant = c->codec_variant,
        .width = c->width,
        .height = c->height,
        .windowed = c->format_flags & CAM_FMT_WINDOWED,
    };
    if (!presets_save()) {
        s_m.presets[i] = before;
        toast("Could not save the preset");
        return;
    }
    set_active_preset(i);
    const ui_preset_t *p = &s_m.presets[i];
    ESP_LOGI(TAG, "Preset %d saved: ISO %ld, shutter %ld, fps %d/%d flags %d, WB %d K tint %d, iris %d, codec %d/%d, "
             "%dx%d%s", i + 1, (long)p->iso, (long)p->shutter, p->fps, p->sensor_fps, p->fps_flags, p->wb_kelvin,
             p->wb_tint, p->iris_av, p->codec, p->codec_variant, p->width, p->height, p->windowed ? " windowed" : "");
    preset_status("%s saved", i);
}

/* Ends a preset load with a message; ok: the iris reached the saved aperture, or there was none to reach */
static void preset_load_done(bool ok)
{
    s_load.active = false;
    ESP_LOGI(TAG, "Preset %d %s (%d iris steps, aperture %d, target %d)", s_load.slot + 1, ok ? "loaded" : "load incomplete",
             s_load.steps, s_m.cam.iris_av, s_load.target);
    char name[UI_PRESET_NAME_MAX + 8];
    ui_preset_name(&s_m, s_load.slot, name, sizeof(name));
    if (s_load.note[0]) {
        /* The camera takes no switch between BRAW and ProRes, nor a ProRes resolution, over Bluetooth */
        toast("%s %s, set %s on camera", name, ok ? "loaded" : "incomplete", s_load.note);
    } else {
        toast(ok ? "%s loaded" : "%s load incomplete", name);
    }
}

/* Sends the preset's values; the iris follows step by step in preset_tick() */
static void preset_load(int i)
{
    if (s_m.cam.link != CAM_LINK_CONNECTED) {
        toast("Connect camera to load preset");
        return;
    }
    const ui_preset_t *p = &s_m.presets[i];
    if (!p->used) {
        preset_status("%s is empty", i);
        return;
    }
    if (s_load.active) {
        toast("Preset load in progress");
        return;
    }
    /* Only what differs: no needless writes, and the recording format only for a new frame rate */
    const cam_state_t *c = &s_m.cam;
    if (c->iso != p->iso) {
        cam_set_iso(p->iso);
    }
    /*
     * The resolution goes with the frame rates in one write, which the camera takes or refuses as a whole. Over
     * Bluetooth it takes no switch between BRAW and ProRes, nor a ProRes resolution: those go into a note.
     */
    s_load.note[0] = 0;
    const bool other_codec = p->codec >= 0 && c->codec >= 0 && p->codec != c->codec;
    const bool new_res = p->width > 0 && (p->width != c->width || p->height != c->height ||
                                          p->windowed != ((c->format_flags & CAM_FMT_WINDOWED) != 0));
    bool set_res = false;
    if (other_codec) {
        snprintf(s_load.note, sizeof(s_load.note), "%s", ui_codec_name(p->codec));
    } else if (new_res && c->codec == CAM_CODEC_PRORES) {
        ui_fmt_resolution(p->width, p->height, s_load.note, sizeof(s_load.note));
    } else {
        set_res = new_res;
    }
    /* Off speed no faster than the resolution allows, the preset's when it comes along */
    cam_state_t at = *c;
    if (set_res) {
        at.width = p->width;
        at.height = p->height;
        at.format_flags = (int16_t)(p->windowed ? at.format_flags | CAM_FMT_WINDOWED : at.format_flags & ~CAM_FMT_WINDOWED);
    }
    const int16_t sensor_fps = (int16_t)clampi(p->sensor_fps, 0, ui_max_fps(&at));
    /* The shutter as the camera measures it now, converted at the preset's frame rate if saved the other way */
    const int fps = (p->fps_flags & CAM_FMT_OFF_SPEED) ? sensor_fps : p->fps;
    if (c->shutter_speed_mode) {
        const int32_t speed = p->shutter < 0 ? -p->shutter : ui_speed_from_angle(p->shutter, fps);
        if (speed > 0 && c->shutter_speed != speed) {
            cam_set_shutter_speed(speed);
        }
    } else {
        const int32_t angle = p->shutter > 0 ? p->shutter : ui_angle_from_speed(-p->shutter, fps);
        if (angle > 0 && c->shutter_angle != angle) {
            cam_set_shutter_angle(angle);
        }
    }
    if (c->have_format && (set_res || c->file_fps != p->fps || (c->format_flags & CAM_FMT_RATE_FLAGS) != p->fps_flags ||
                           ((p->fps_flags & CAM_FMT_OFF_SPEED) && c->sensor_fps != sensor_fps))) {
        cam_set_format(p->fps, sensor_fps, p->fps_flags, set_res ? p->width : 0, p->height, p->windowed);
    }
    if (!c->have_wb || c->wb_kelvin != p->wb_kelvin || c->wb_tint != p->wb_tint) {
        cam_set_wb(p->wb_kelvin, p->wb_tint);
    }
    /* Codec and quality: the quality within the camera's codec (another codec is in the note) */
    if (!other_codec && p->codec >= 0 && c->codec >= 0 && p->codec_variant >= 0 && p->codec_variant != c->codec_variant) {
        cam_set_codec(p->codec, p->codec_variant);
    }
    set_active_preset(i);
    s_load.slot = i;
    s_load.steps = 0;
    s_load.target = p->iris_av;
    ESP_LOGI(TAG, "Loading preset %d", i + 1);
    if (p->iris_av == INT16_MIN || !s_m.cam.have_iris) {
        preset_load_done(true);
        return;
    }
    s_load.active = true;
    s_load.waiting = false;
    s_load.dir = 0;
    s_load.next_at = 0;
    preset_status("Loading %s…", i);
}

/*
 * Iris of a preset load: one step at a time, each confirmed by the camera's aperture report. A
 * reversal of direction means the saved stop was passed, so the lens is at the nearest stop.
 */
static void preset_tick(void)
{
    if (!s_load.active) {
        return;
    }
    const cam_state_t *c = &s_m.cam;
    if (c->link != CAM_LINK_CONNECTED || !c->have_iris) {
        s_load.active = false;
        return;
    }
    const int64_t now = esp_timer_get_time();
    s_toast_until = now + TOAST_US;     /* "Loading preset" stays up until the end */
    /* A step counts once the camera reports another aperture; without that by the deadline the load ends */
    if (s_load.waiting) {
        if (c->iris_av == s_load.before) {
            if (now >= s_load.deadline) {
                preset_load_done(false);
            }
            return;
        }
        s_load.waiting = false;
        s_load.next_at = now + IRIS_SETTLE_US;
    }
    if (now < s_load.next_at) {
        return;
    }
    const int16_t before = c->iris_av;
    const int dir = s_load.target > before ? 1 : -1;
    if (abs(before - s_load.target) < IRIS_CLOSE_ENOUGH || (s_load.dir != 0 && dir != s_load.dir)) {
        preset_load_done(true);
        return;
    }
    if (s_load.steps++ >= IRIS_MAX_STEPS) {
        preset_load_done(false);
        return;
    }
    cam_iris_step(dir);
    s_load.before = before;
    s_load.dir = dir;
    s_load.waiting = true;
    s_load.deadline = now + IRIS_REPORT_US;
}

/* Empties preset i (second CLEAR tap) and stores that; the preset stays as it was if NVS fails */
static void preset_clear(int i)
{
    if (!s_m.presets[i].used) {
        preset_status("%s is already empty", i);
        return;
    }
    char name[UI_PRESET_NAME_MAX + 8];
    ui_preset_name(&s_m, i, name, sizeof(name));
    /* The name goes too: an empty preset is "Preset <n>" again */
    const ui_preset_t before = s_m.presets[i];
    s_m.presets[i] = (ui_preset_t){0};
    if (!presets_save()) {
        s_m.presets[i] = before;
        toast("Could not clear the preset");
        return;
    }
    if (s_m.preset_active == i) {
        set_active_preset(-1);
    }
    ESP_LOGI(TAG, "Preset %d cleared", i + 1);
    toast("%s cleared", name);
}

/* Stores a new name; the default name ("Preset <n>") is stored as no name */
static void preset_rename(int i, const char *text)
{
    char name[UI_PRESET_NAME_MAX + 1], def[16];
    snprintf(name, sizeof(name), "%s", text);
    snprintf(def, sizeof(def), "Preset %d", i + 1);
    if (strcmp(name, def) == 0) {
        name[0] = 0;
    }
    if (strcmp(name, s_m.presets[i].name) == 0) {
        return;
    }
    char before[sizeof(name)];
    strcpy(before, s_m.presets[i].name);
    strcpy(s_m.presets[i].name, name);
    if (!presets_save()) {
        strcpy(s_m.presets[i].name, before);
        toast("Could not rename the preset");
        return;
    }
    ESP_LOGI(TAG, "Preset %d renamed to \"%s\"", i + 1, name);
    if (s_m.preset_active == i) {
        s_dirty |= D_PRESET;
    }
    preset_status("Renamed to %s", i);
}

/* ---- On-screen keyboard ---- */

/* The keyboard for a preset's name (slot), a Wi-Fi password (UI_KB_WIFI) or the camera API's login
   (UI_KB_API_USER, UI_KB_API_PASS): starting with its text, up to max characters (at most UI_KB_TEXT_MAX) */
static void open_keyboard(int slot, const char *text, int max)
{
    s_m.kb_slot = (int8_t)slot;
    s_m.kb_max = (uint8_t)clampi(max, 0, UI_KB_TEXT_MAX);
    snprintf(s_m.kb_text, (size_t)s_m.kb_max + 1, "%s", text);
    s_m.kb_len = (uint8_t)strlen(s_m.kb_text);
    s_m.kb_shift = s_m.kb_len == 0;         /* a new text starts with a capital */
    open_page(PAGE_KEYBOARD);
}

/* The menu's REMOTE tab, where the link's progress is */
static void open_remote_tab(void)
{
    s_m.menu_tab = 1;
    s_m.menu_page = 0;
    open_page(PAGE_MENU);
}

/* Joins a network (kept on the Tab5) and shows the REMOTE tab */
static void join_network(const char *ssid, const char *password)
{
    cam_wifi_set_network(ssid, password);
    toast("Joining %s", ssid);
    open_remote_tab();
}

/* Logs in to the camera's API with a new login (kept on the Tab5) and shows the REMOTE tab */
static void set_login(const char *user, const char *password)
{
    cam_wifi_set_login(user, password);
    if (user[0]) {
        toast("Logging in as %s", user);
    } else {
        toast("Camera login off");
    }
    open_remote_tab();
}

/* A network of the Wi-Fi page: the keyboard for its password, or joined at once if it asks none */
static void choose_network(int i)
{
    const cam_net_t *n = &s_m.nets[i];
    if (!n->secured) {
        join_network(n->ssid, "");
        return;
    }
    s_m.net_pick = (int8_t)i;
    open_keyboard(UI_KB_WIFI, "", UI_KB_TEXT_MAX);
    s_m.kb_shift = 0;       /* a password as typed, no capital first */
}

/* A key of the on-screen keyboard: a printable ASCII character, or UI_KB_* */
static void kb_key(int code)
{
    /* Only what the key changes is drawn again: the text field, and the letters when SHIFT changes. SAVE and
       CANCEL open another page, drawn whole */
    const uint8_t shift = s_m.kb_shift;
    switch (code) {
    case UI_KB_SHIFT:
        /* Off, next letter, caps lock */
        s_m.kb_shift = (uint8_t)((s_m.kb_shift + 1) % 3);
        s_dirty |= D_KB_LETTERS;
        return;
    case UI_KB_DEL:
        if (s_m.kb_len > 0) {
            s_m.kb_text[--s_m.kb_len] = 0;
        }
        if (s_m.kb_len == 0 && s_m.kb_shift == 0 && s_m.kb_slot >= 0) {
            s_m.kb_shift = 1;
        }
        s_dirty |= D_KB_FIELD | (s_m.kb_shift != shift ? D_KB_LETTERS : 0);
        return;
    case UI_KB_CANCEL:
        if (s_m.kb_slot == UI_KB_API_USER || s_m.kb_slot == UI_KB_API_PASS) {
            open_remote_tab();
        } else {
            open_page(s_m.kb_slot >= 0 ? PAGE_PRESETS : PAGE_WIFI);
        }
        return;
    case UI_KB_SAVE:
        if (s_m.kb_slot == UI_KB_WIFI) {
            join_network(s_m.nets[s_m.net_pick].ssid, s_m.kb_text);
            return;
        }
        if (s_m.kb_slot == UI_KB_API_USER) {
            /* A user name: then its password. None: no login */
            snprintf(s_m.kb_user, sizeof(s_m.kb_user), "%s", s_m.kb_text);
            if (!s_m.kb_user[0]) {
                set_login("", "");
                return;
            }
            open_keyboard(UI_KB_API_PASS, "", UI_KB_TEXT_MAX);
            s_m.kb_shift = 0;
            return;
        }
        if (s_m.kb_slot == UI_KB_API_PASS) {
            set_login(s_m.kb_user, s_m.kb_text);
            return;
        }
        /* Without trailing spaces */
        while (s_m.kb_len > 0 && s_m.kb_text[s_m.kb_len - 1] == ' ') {
            s_m.kb_text[--s_m.kb_len] = 0;
        }
        preset_rename(s_m.kb_slot, s_m.kb_text);
        open_page(PAGE_PRESETS);
        return;
    default:
        break;
    }
    if (code < ' ' || code > '~' || s_m.kb_len >= s_m.kb_max || (code == ' ' && s_m.kb_len == 0)) {
        return;
    }
    char c = (char)code;
    if (c >= 'a' && c <= 'z' && s_m.kb_shift) {
        c = (char)(c - 'a' + 'A');
        if (s_m.kb_shift == 1) {
            s_m.kb_shift = 0;
        }
    }
    s_m.kb_text[s_m.kb_len++] = c;
    s_m.kb_text[s_m.kb_len] = 0;
    s_dirty |= D_KB_FIELD | (s_m.kb_shift != shift ? D_KB_LETTERS : 0);
}

/* A keyboard key to draw again (its code; 0: none) */
static void kb_redraw_key(int code)
{
    if (code > 0 && code < 128) {
        s_kb_redraw[code >> 5] |= 1u << (code & 31);
        s_dirty |= D_KB_KEY;
    }
}

/* The key shown pressed (its code; 0: none) */
static void kb_set_down(int code)
{
    if (s_m.kb_down != code) {
        kb_redraw_key(s_m.kb_down);
        kb_redraw_key(code);
        s_m.kb_down = (int8_t)code;
    }
}

/* Settings the camera did not take: it shows its own again, say where to set them */
static void refused_tick(void)
{
    const uint8_t r = cam_check_refused();
    if (r & CAM_REFUSED_CODEC) {
        toast("BRAW/ProRes: switch it on the camera");
    } else if (r & CAM_REFUSED_RANGE) {
        toast("Set this dynamic range on the camera");
    } else if (r & CAM_REFUSED_FORMAT) {
        toast(s_m.cam.codec == CAM_CODEC_PRORES ? "ProRes resolutions: set them on the camera"
                                                : "The camera did not take this setting");
    }
}

/* ---- Focus ---- */

/* Focus from the slider position, 0 (near) .. 1 (far) */
static void focus_to(float f)
{
    if (s_m.cam.link != CAM_LINK_CONNECTED) {
        return;
    }
    const int16_t pos = (int16_t)lroundf(f * CAM_FOCUS_MAX);
    if (abs(pos - s_m.cam.focus) >= 4) {
        cam_set_focus(pos);
    }
}

/* A control of the settings menu (ui_menu_item_t); all but reconnect and live view need the camera */
static void menu_item(int item)
{
    if (item == MI_WIFI_CHOOSE) {
        /* The networks around, from a new search */
        s_m.net_scroll = 0;
        open_page(PAGE_WIFI);
        cam_wifi_scan();
        return;
    }
    if (item == MI_FORGET) {
        cam_wifi_reconnect();
        toast("Reconnecting to the camera");
        return;
    }
    if (item == MI_LOGIN) {
        /* The user name as in use, as typed, no capital first */
        open_keyboard(UI_KB_API_USER, s_m.api_user, UI_API_USER_MAX);
        s_m.kb_shift = 0;
        return;
    }
    if (item >= MI_LIVE_VIEW) {
        /* + 0 HDMI, + 1 off, + 2 Wi-Fi */
        const ui_view_t view = item == MI_LIVE_VIEW ? UI_VIEW_HDMI : (item == MI_LIVE_VIEW + 2 ? UI_VIEW_WIFI : UI_VIEW_OFF);
        if (view != ui_live_view()) {
            /* Saved at once: it decides whether the USB-A port is powered at the next start */
            s_m.set.live_view = view != UI_VIEW_OFF;
            s_m.set.wifi_view = view == UI_VIEW_WIFI;
            s_video_wait_until = esp_timer_get_time() + VIDEO_START_US;
            settings_save();
            if (s_live_view_handler) {
                s_live_view_handler(view);
            }
            s_dirty |= D_ALL;
        }
        return;
    }
    if (!need_camera()) {
        return;
    }
    const cam_rec_t *r = &s_m.cam.rec;
    if (item >= MI_FORMAT && item < MI_QUALITY) {
        cam_set_movie_format(item - MI_FORMAT);
    } else if (item >= MI_QUALITY && item < MI_STYLE) {
        /* A part of the movie quality: the camera's quality with it that keeps the most of the others */
        const ui_quality_part_t part = (ui_quality_part_t)((item - MI_QUALITY) / UI_QUALITY_VALUES_MAX);
        const int i = (item - MI_QUALITY) % UI_QUALITY_VALUES_MAX;
        int32_t values[UI_QUALITY_VALUES_MAX];
        if (i < ui_quality_values(r, part, values, UI_QUALITY_VALUES_MAX)) {
            const int q = ui_quality_pick(r, part, values[i]);
            if (q >= 0 && q != r->quality) {
                cam_set_movie_quality(q);
            }
        }
    } else if (item >= MI_STYLE && item < MI_SHARP_DEC) {
        cam_set_picture_style(item - MI_STYLE);
    } else if (item == MI_SHARP_DEC || item == MI_SHARP_INC) {
        cam_step_sharpness(item == MI_SHARP_INC ? 1 : -1);
    } else if (item >= MI_SWITCH && item < MI_SWITCH + CAM_SW_COUNT) {
        const cam_switch_t *s = &r->sw[item - MI_SWITCH];
        if (s->settable) {
            cam_set_switch((cam_switch_id_t)(item - MI_SWITCH), s->on != 1);
        } else {
            toast("The camera takes no change of this now");
        }
    }
}

/* ---- Touch ---- */

/* A control that shows pressed while the finger is on it: a page's (a row of a list only on a network or clip), or
   the playback panel's (previous and next only when there is a clip to go to) */
static bool shows_down(const ui_hit_t *h)
{
    switch (h->kind) {
    case HIT_PLAYBACK:
        return h->index == PB_LIVE || h->index == PB_LIST || pb_neighbour(h->index) >= 0;
    case HIT_MENU_TAB:
    case HIT_MENU_ITEM:
    case HIT_PAGE_BACK:
    case HIT_PAGE_PREV:
    case HIT_PAGE_NEXT:
    case HIT_PRESETS_SAVE:
    case HIT_PRESETS_LOAD:
    case HIT_PRESETS_CLEAR:
    case HIT_PRESETS_SD_SAVE:
    case HIT_PRESETS_SD_LOAD:
    case HIT_WIFI_SCAN:
    case HIT_CLIP_REFRESH:
    case HIT_PIN_KEY:
    case HIT_PIN_CANCEL:
        return true;
    case HIT_WIFI_LIST:
    case HIT_CLIP_LIST:
        return h->index >= 0;
    default:
        return false;
    }
}

/* The main screen's button of this kind and index to draw again (D_DOWN) */
static void down_redraw(ui_hit_kind_t kind, int index)
{
    if (kind != HIT_NONE && s_down_redraw_n < (int)(sizeof(s_down_redraw) / sizeof(s_down_redraw[0]))) {
        s_down_redraw[s_down_redraw_n].kind = (uint8_t)kind;
        s_down_redraw[s_down_redraw_n].index = (int16_t)index;
        s_down_redraw_n++;
        s_dirty |= D_DOWN;
    } else if (kind != HIT_NONE) {
        s_dirty |= D_ALL;
    }
}

/* Shows the control of this kind and index pressed; HIT_NONE: none. A page is drawn whole (where it changed), the
   main screen only where the button was and is */
static void set_down(ui_hit_kind_t kind, int index)
{
    if (s_m.down != kind || s_m.down_index != index) {
        if (s_m.page == PAGE_NONE) {
            down_redraw((ui_hit_kind_t)s_m.down, s_m.down_index);
            down_redraw(kind, index);
        } else {
            s_dirty |= D_ALL;
        }
        s_m.down = (uint8_t)kind;
        s_m.down_index = (int16_t)index;
    }
}

/* BACK: from the Wi-Fi page to the menu's REMOTE tab it was opened from, from the others to the main screen */
static void page_back(void)
{
    if (s_m.page == PAGE_WIFI) {
        s_m.menu_tab = 1;
        s_m.menu_page = 0;
    }
    open_page(s_m.page == PAGE_WIFI ? PAGE_MENU : PAGE_NONE);
}

/* The pressed button lets go once the finger is off it and it has shown pressed for DOWN_SHOW_US; then a tapped
   BACK closes the page, LIVE or LIST the playback panel */
static void down_tick(void)
{
    if (s_m.down != HIT_NONE && !s_down_held && esp_timer_get_time() - s_down_at >= DOWN_SHOW_US) {
        const ui_hit_t due = s_due;
        s_due.kind = HIT_NONE;
        set_down(HIT_NONE, 0);
        if (due.kind == HIT_PAGE_BACK) {
            page_back();
        } else if (due.kind == HIT_PLAYBACK) {
            playback_action(due.index);
        }
    }
}

/* The pressed control (s_press, of kind k) repeats while held: the steps up and down, and DEL */
static bool repeats(ui_hit_kind_t k)
{
    return k == HIT_DEC || k == HIT_INC || (k == HIT_KB_KEY && s_press.index == UI_KB_DEL) ||
           (k == HIT_MENU_ITEM && (s_press.index == MI_SHARP_DEC || s_press.index == MI_SHARP_INC));
}

/* Actions that happen as soon as the finger lands */
static void press(void)
{
    switch (s_press.kind) {
    case HIT_SLIDER:
        slide(s_press.index, s_press.frac);
        break;
    case HIT_DEC:
    case HIT_INC:
        step_value(s_press.index, s_press.kind == HIT_INC ? 1 : -1);
        break;
    case HIT_PIN_KEY:
        if (s_press.index <= 9 && s_m.pin_len < 6) {
            s_m.pin[s_m.pin_len++] = (char)('0' + s_press.index);
            s_m.pin[s_m.pin_len] = 0;
        } else if (s_press.index == 10 && s_m.pin_len > 0) {
            s_m.pin[--s_m.pin_len] = 0;
        } else if (s_press.index == 11 && s_m.pin_len == 6) {
            /* PIN keypad repurposed: Wi-Fi SSID/password must be entered via
             * Settings → REMOTE.  Close this page. */
            open_page(PAGE_NONE);
        }
        s_dirty |= D_ALL;
        break;
    case HIT_KB_KEY:
        kb_key(s_press.index);
        break;
    case HIT_MENU_ITEM:
        menu_item(s_press.index);
        break;
    case HIT_FOCUS:
        if (need_camera()) {
            if (s_m.cam.lv_zoom == 1) {
                /* Movie Servo AF holds the focus at 1x; the camera pauses it in the magnified view */
                toast("Switch to 6x to focus (or Movie Servo AF off)");
            }
            focus_to(s_press.frac);
        }
        break;
    default:
        break;
    }
}

/* Actions of a tap: buttons act as the finger lands, the picture as it lifts without having moved */
static void tap(void)
{
    const ui_hit_t h = s_press;
    if (s_m.page == PAGE_PRESETS && s_m.preset_armed >= 0 && h.kind != HIT_PRESETS_CLEAR &&
        !(h.kind == HIT_PRESETS_SD_LOAD && s_m.preset_armed == UI_PRESET_ARMED_SD)) {
        /* Any other tap takes back the first CLEAR or LOAD FROM SD tap */
        s_m.preset_armed = -1;
        s_dirty |= D_ALL;
    }
    switch (h.kind) {
    case HIT_VIDEO:
        if (s_m.popup != POP_NONE) {
            open_popup(POP_NONE);
        }
        break;
    case HIT_FRAME:
        open_popup(POP_TOOLS);
        break;
    case HIT_PLAY_CLIP:
        /* The clips on the camera's cards */
        open_clips();
        break;
    case HIT_PLAYBACK:
        if ((h.index == PB_LIVE || h.index == PB_LIST) && s_m.down == HIT_PLAYBACK && s_m.down_index == h.index) {
            /* As the finger lifts, once it has shown pressed (down_tick): both close the panel */
            s_due = h;
        } else {
            playback_action(h.index);
        }
        break;
    case HIT_SHUTTER:
    case HIT_IRIS:
    case HIT_MODE:
    case HIT_EV:
    case HIT_ISO:
    case HIT_WB: {
        static const ui_popup_t map[] = {
            [HIT_SHUTTER] = POP_SHUTTER, [HIT_IRIS] = POP_IRIS, [HIT_MODE] = POP_MODE, [HIT_EV] = POP_EV,
            [HIT_ISO] = POP_ISO, [HIT_WB] = POP_WB,
        };
        /* Its own panel closes without the camera too */
        if (s_m.popup == map[h.kind] || need_camera()) {
            open_popup(map[h.kind]);
        }
        break;
    }
    case HIT_LINK:
    case HIT_SETTINGS:
    case HIT_FORMAT:
    case HIT_FPS:
        /* The link opens the REMOTE tab; the format and the frame rate (part of the camera's movie quality)
           RECORD; settings RECORD with the camera, and before it is connected REMOTE, its network and login */
        s_m.menu_tab = h.kind == HIT_LINK || (h.kind == HIT_SETTINGS && s_m.cam.link != CAM_LINK_CONNECTED);
        s_m.menu_page = 0;
        open_page(PAGE_MENU);
        break;
    case HIT_LV_ZOOM:
        if (need_camera()) {
            if (s_m.cam.lv_zoom_n < 2) {
                toast("The camera takes no live view magnification now");
            }
            cam_step_lv_zoom();
        }
        break;
    case HIT_RECORD:
        if (need_camera()) {
            cam_record(s_m.cam.transport_mode != 2);
        }
        break;
    case HIT_POWER:
        /* AC (as on the camera) or the battery voltage */
        s_m.set.power_voltage = !s_m.set.power_voltage;
        settings_changed();
        s_dirty |= D_POWER;
        break;
    case HIT_MON_TOGGLE:
        /* The Tab5's own overlays: no camera needed */
        mon_toggle(h.index);
        break;
    case HIT_ZOOM_OUT:
        zoom_set(false, 0, 0);
        break;
    case HIT_VIEW:
        /* Simple view: no codec/quality and on/off buttons on the main screen */
        s_m.set.simple_view = !s_m.set.simple_view;
        settings_changed();
        s_dirty |= D_STATUS | D_BOTTOM;
        break;
    case HIT_M5BAT:
        /* Tab5 battery: percentage or voltage */
        s_m.set.m5bat_voltage = !s_m.set.m5bat_voltage;
        settings_changed();
        s_dirty |= D_M5BAT;
        break;
    case HIT_PRESETS_OPEN:
        /* On the page of the loaded preset */
        s_m.preset_armed = -1;
        s_m.preset_page = (uint8_t)(s_m.preset_active >= 0 ? s_m.preset_active / UI_PRESETS_PER_PAGE : 0);
        open_page(PAGE_PRESETS);
        break;
    case HIT_PRESETS_SAVE:
        preset_save(h.index);
        s_dirty |= D_ALL;
        break;
    case HIT_PRESETS_LOAD:
        preset_load(h.index);
        s_dirty |= D_ALL;
        break;
    case HIT_PRESETS_RENAME:
        open_keyboard(h.index, s_m.presets[h.index].name, UI_PRESET_NAME_MAX);
        break;
    case HIT_AF:
        if (need_camera()) {
            cam_autofocus();
            toast("Autofocus");
        }
        break;
    case HIT_PRESETS_SD_SAVE:
        presets_to_sd();
        break;
    case HIT_PRESETS_SD_LOAD:
        if (s_m.preset_armed == UI_PRESET_ARMED_SD) {
            s_m.preset_armed = -1;
            presets_from_sd();
        } else {
            s_m.preset_armed = UI_PRESET_ARMED_SD;
            toast("Tap again to replace all presets from SD");
        }
        s_dirty |= D_ALL;
        break;
    case HIT_PRESETS_CLEAR:
        if (s_m.preset_armed == h.index) {
            s_m.preset_armed = -1;
            preset_clear(h.index);
        } else {
            s_m.preset_armed = (int8_t)h.index;
            preset_status("Tap CLEAR again to erase %s", h.index);
        }
        s_dirty |= D_ALL;
        break;
    case HIT_TOGGLE:
        toggle();
        break;
    case HIT_PRESET:
        preset(h.index);
        break;
    case HIT_TOOL:
        if (h.index < TOOL_COUNT) {
            s_m.tool = (ui_tool_t)h.index;
            s_dirty |= D_BOTTOM;
        }
        break;
    case HIT_PIN_CANCEL:
        open_page(PAGE_NONE);
        break;
    case HIT_MENU_TAB:
        s_m.menu_tab = (uint8_t)h.index;
        s_m.menu_page = 0;
        s_dirty |= D_ALL;
        break;
    case HIT_PAGE_BACK:
        /* As the finger lifts: once BACK has shown pressed long enough (down_tick) */
        if (s_m.down == HIT_PAGE_BACK) {
            s_due = h;
        } else {
            page_back();
        }
        break;
    case HIT_WIFI_SCAN:
        if (!s_m.net_scanning) {
            cam_wifi_scan();
        }
        break;
    case HIT_WIFI_LIST:
        if (h.index >= 0 && h.index < s_m.net_n) {
            choose_network(h.index);
        }
        break;
    case HIT_CLIP_REFRESH:
        if (!s_m.clip_listing) {
            open_clips();
        }
        break;
    case HIT_CLIP_LIST:
        if (h.index >= 0 && h.index < s_m.clip_n) {
            open_page(PAGE_NONE);
            show_clip(h.index);
        }
        break;
    case HIT_PAGE_PREV:
    case HIT_PAGE_NEXT: {
        uint8_t *page = s_m.page == PAGE_PRESETS ? &s_m.preset_page : &s_m.menu_page;
        *page = (uint8_t)clampi(*page + (h.kind == HIT_PAGE_NEXT ? 1 : -1), 0, ui_page_count(&s_m) - 1);
        s_dirty |= D_ALL;
        break;
    }
    default:
        break;
    }
}

/* Up to two touches in panel coordinates (the landscape view, from the portrait touch panel) */
static int read_touch(int *xs, int *ys)
{
    if (!s_tp || esp_lcd_touch_read_data(s_tp) != ESP_OK) {
        return 0;
    }
    esp_lcd_touch_point_data_t pt[2];
    uint8_t n = 0;
    if (esp_lcd_touch_get_data(s_tp, pt, &n, 2) != ESP_OK) {
        return 0;
    }
    for (int i = 0; i < n && i < 2; i++) {
#if CONFIG_HDMI_ROTATION_270
        xs[i] = pt[i].y;
        ys[i] = BSP_LCD_H_RES - 1 - pt[i].x;
#else
        xs[i] = BSP_LCD_V_RES - 1 - pt[i].y;
        ys[i] = pt[i].x;
#endif
#if CONFIG_HDMI_TOUCH_FLIP
        xs[i] = OV_W - 1 - xs[i];
        ys[i] = OV_H - 1 - ys[i];
#endif
    }
    return n < 2 ? n : 2;
}

/* Two fingers: spreading them zooms in 2x on the point between them, pinching zooms out */
static void pinch(const int *xs, const int *ys)
{
    const float dx = (float)(xs[1] - xs[0]), dy = (float)(ys[1] - ys[0]), d = sqrtf(dx * dx + dy * dy);
    if (!s_pinch) {
        s_pinch = true;
        s_pinch_done = false;
        s_pinch_d0 = d;
        s_moved = true;                 /* the first finger's touch is no tap */
        return;
    }
    if (s_pinch_done || s_m.page != PAGE_NONE) {
        return;
    }
    /* Only the live picture zooms */
    if (!s_m.zoomed && s_m.live && d > s_pinch_d0 * 1.3f) {
        zoom_set(true, (xs[0] + xs[1]) / 2.0f, (ys[0] + ys[1]) / 2.0f);
        s_pinch_done = true;
    } else if (s_m.zoomed && d < s_pinch_d0 * 0.75f) {
        zoom_set(false, 0, 0);
        s_pinch_done = true;
    }
}

/* Fingers on the screen are further apart than this, and move less between two polls */
#define TOUCH_TRACK         60

/* A touch at x, y is a finger that was down at the last poll already */
static bool touch_known(int x, int y)
{
    for (int i = 0; i < s_tn; i++) {
        if (abs(x - s_tx[i]) <= TOUCH_TRACK && abs(y - s_ty[i]) <= TOUCH_TRACK) {
            return true;
        }
    }
    return false;
}

/*
 * The keyboard page: every finger that lands presses its key, also while the other is still down (typing with
 * two fingers, where the main screen would see a pinch). The key under the last finger shows pressed until that
 * finger lifts; DEL repeats while it is held.
 */
static void kb_touch(const int *xs, const int *ys, int n, int64_t now)
{
    /* Nothing left for touch_screen() to do (tap, repeat, drag) when SAVE or CANCEL opens a page under the finger */
    s_down = n > 0;
    s_moved = true;
    s_tapped = true;
    s_pinch = false;
    s_press.kind = HIT_NONE;
    if (s_m.kb_down) {
        int i = 0;
        while (i < n && (abs(xs[i] - s_kb_fx) > TOUCH_TRACK || abs(ys[i] - s_kb_fy) > TOUCH_TRACK)) {
            i++;
        }
        if (i == n) {
            kb_set_down(0);             /* lifted */
        } else {
            s_kb_fx = xs[i];
            s_kb_fy = ys[i];
            if (s_m.kb_down == UI_KB_DEL && now >= s_next_repeat) {
                s_next_repeat = now + REPEAT_US;
                kb_key(UI_KB_DEL);
            }
        }
    }
    for (int i = 0; i < n && s_m.page == PAGE_KEYBOARD; i++) {
        if (touch_known(xs[i], ys[i])) {
            continue;
        }
        const ui_hit_t h = ui_hit_test(&s_m, xs[i], ys[i]);
        if (h.kind != HIT_KB_KEY) {
            continue;
        }
        s_kb_fx = xs[i];
        s_kb_fy = ys[i];
        s_next_repeat = now + REPEAT_DELAY_US;
        kb_set_down(h.index);
        kb_key(h.index);
    }
}

/* Acts on the touches (n, at xs, ys) everywhere but the keyboard: press, tap, drag, long press, repeats of a held
   control, pinch */
static void touch_screen(const int *xs, const int *ys, int n, int64_t now)
{
    if (n != 1) {
        s_down_held = false;            /* lifted, or a second finger: the pressed button lets go (down_tick) */
    }
    if (n == 2) {
        pinch(xs, ys);
        s_down = true;
        return;
    }
    if (s_pinch) {
        /* After a pinch, nothing until every finger is up */
        if (n == 0) {
            s_pinch = false;
            s_down = false;
        }
        return;
    }
    const bool down = n == 1;
    const int x = xs[0], y = ys[0];
    if (down && !s_down) {
        s_x0 = s_x = x;
        s_y0 = s_y = y;
        s_moved = false;
        s_press = ui_hit_test(&s_m, x, y);
        ESP_LOGD(TAG, "touch %d,%d -> %d/%d", x, y, s_press.kind, s_press.index);
        s_next_repeat = now + REPEAT_DELAY_US;
        s_press_at = now;
        s_long_done = false;
        const ui_page_t page = s_m.page;
        /* Before it acts: previous or next stays pressed on the last clip it goes to */
        const bool shows = shows_down(&s_press);
        press();
        /* Buttons act as the finger lands. The picture (drag, pinch), the Wi-Fi list (tap or scroll), GUIDE, GRID
           and SAFE AREA (tap or hold), and BACK, LIVE and LIST (shown pressed first) wait for it to lift; sliders
           and focus follow the finger */
        const ui_hit_kind_t k = s_press.kind;
        s_tapped = k != HIT_VIDEO && k != HIT_SLIDER && k != HIT_FOCUS && k != HIT_WIFI_LIST && k != HIT_CLIP_LIST &&
                   k != HIT_PAGE_BACK && !(k == HIT_MON_TOGGLE && mon_tool(s_press.index) >= 0) &&
                   !(k == HIT_PLAYBACK && (s_press.index == PB_LIVE || s_press.index == PB_LIST));
        if (s_tapped) {
            tap();
        }
        /* A page's or the playback panel's button shows pressed while the finger is on it, unless it opened
           another page */
        if (shows && s_m.page == page && (page != PAGE_NONE || s_m.popup == POP_PLAYBACK)) {
            set_down(s_press.kind, s_press.index);
            s_down_at = now;
            s_down_held = true;
        }
    } else if (down) {
        if (abs(x - s_x0) > TAP_SLOP || abs(y - s_y0) > TAP_SLOP) {
            s_moved = true;
            if (s_press.kind == HIT_WIFI_LIST || s_press.kind == HIT_CLIP_LIST) {
                /* Scrolling, not choosing: the row lets go at once */
                s_down_held = false;
                set_down(HIT_NONE, 0);
            }
        }
        if (s_m.zoomed && s_press.kind == HIT_VIDEO && s_moved) {
            /* One finger moves the zoomed area: the picture follows the finger, at half its travel */
            float vx, vy;
            ui_zoom(&vx, &vy);
            zoom_set(true, vx - (x - s_x) / 2.0f, vy - (y - s_y) / 2.0f);
        }
        if (s_press.kind == HIT_WIFI_LIST && s_moved) {
            /* The list follows the finger */
            const int16_t to = (int16_t)clampi(s_m.net_scroll - (y - s_y), 0, ui_net_scroll_max(&s_m));
            if (to != s_m.net_scroll) {
                s_m.net_scroll = to;
                s_dirty |= D_LIST;
            }
        }
        if (s_press.kind == HIT_CLIP_LIST && s_moved) {
            const int16_t to = (int16_t)clampi(s_m.clip_scroll - (y - s_y), 0, ui_clip_scroll_max(&s_m));
            if (to != s_m.clip_scroll) {
                s_m.clip_scroll = to;
                s_dirty |= D_LIST;
            }
        }
        s_x = x;
        s_y = y;
        if (s_press.kind == HIT_SLIDER) {
            slide(s_press.index, ui_slider_frac_at(&s_m, x));
        } else if (s_press.kind == HIT_FOCUS) {
            focus_to(ui_focus_frac_at(&s_m, x));
        } else if (s_press.kind == HIT_MON_TOGGLE && mon_tool(s_press.index) >= 0 && !s_moved && !s_long_done &&
                   now - s_press_at >= LONG_PRESS_US) {
            /* Held: the tools panel with that overlay's settings (ratio, grid type, size) */
            s_long_done = true;
            s_m.tool = (ui_tool_t)mon_tool(s_press.index);
            if (s_m.popup != POP_TOOLS) {
                open_popup(POP_TOOLS);
            }
            s_dirty |= D_BOTTOM;
        } else if (repeats(s_press.kind) && !s_moved && now >= s_next_repeat) {
            s_next_repeat = now + REPEAT_US;
            press();
        }
    } else if (s_down) {
        /* Lifted: a tap on the picture, the Wi-Fi list, an overlay button, BACK, LIVE or LIST acts now, unless the
           finger moved or it was a long press */
        if (!s_tapped && !s_moved && !s_long_done && s_press.kind != HIT_SLIDER && s_press.kind != HIT_FOCUS) {
            tap();
        }
    }
    s_down = down;
}

/* Reads the touch panel and acts on it */
static void poll_touch(void)
{
    int xs[2] = {0, 0}, ys[2] = {0, 0};
    const int n = read_touch(xs, ys);
    const int64_t now = esp_timer_get_time();
    if (s_m.page == PAGE_KEYBOARD) {
        kb_touch(xs, ys, n, now);
    } else {
        touch_screen(xs, ys, n, now);
    }
    s_tn = n;
    memcpy(s_tx, xs, sizeof(s_tx));
    memcpy(s_ty, ys, sizeof(s_ty));
}

/* ---- Redraw ---- */

/*
 * Takes in what changed and sets the redraw flags: the camera's state, the HDMI picture, the Tab5 battery;
 * also does what is due (camera status text off, message timeout, settings save).
 */
static void take_updates(void)
{
    const uint32_t ch = cam_take_changes();
    const cam_link_t before = s_m.cam.link;
    if (ch) {
        cam_get(&s_m.cam);
    }
    if (ch & CAM_CH_LINK) {
        s_dirty |= D_TOP | D_STATUS | D_BOTTOM;
        if (s_m.cam.link == CAM_LINK_CONNECTED && before != CAM_LINK_CONNECTED) {
            /* Once the camera has sent its settings */
            s_status_off_at = esp_timer_get_time() + 2000000;
        }
        if (s_m.cam.link == CAM_LINK_PIN && before != CAM_LINK_PIN) {
            s_m.pin_len = 0;
            s_m.pin[0] = 0;
            open_page(PAGE_PIN);
        } else if (s_m.page == PAGE_PIN && s_m.cam.link != CAM_LINK_PIN) {
            open_page(PAGE_NONE);
        }
        /* Panels of camera values close with the link; the tools panel stays (it has the Tab5's brightness) */
        if (s_m.cam.link != CAM_LINK_CONNECTED && s_m.popup != POP_NONE && s_m.popup != POP_TOOLS) {
            s_m.popup = POP_NONE;
        }
        snprintf(s_m.cp_version, sizeof(s_m.cp_version), "%s", cam_wifi_cp_version());
    }
    if (ch & CAM_CH_VALUES) {
        /* With the live view magnification under the on/off buttons */
        s_dirty |= D_TOP | D_STATUS;
        if (s_m.popup != POP_NONE) {
            s_dirty |= D_BOTTOM;
        }
    }
    if (ch & CAM_CH_POWER) {
        /* Reported every second; the badge usually reads the same */
        char p[sizeof(s_power_drawn)];
        ui_power_text(&s_m, p, sizeof(p));
        if (strcmp(p, s_power_drawn) != 0) {
            s_dirty |= D_POWER;
        }
    }
    if (ch & CAM_CH_NOTICE) {
        toast("%s", s_m.cam.notice);
    }
    if (ch & (CAM_CH_CLIPS | CAM_CH_LINK)) {
        /* The clips on the cards; without the camera none, and the live view again */
        bool listing;
        s_m.clip_n = (uint8_t)cam_wifi_clips(s_m.clips, CAM_CLIPS_MAX, &listing);
        s_m.clip_listing = listing;
        s_m.clip_scroll = (int16_t)clampi(s_m.clip_scroll, 0, ui_clip_scroll_max(&s_m));
        if (s_m.clip_shown >= s_m.clip_n || (s_m.cam.link != CAM_LINK_CONNECTED && s_m.clip_shown >= 0)) {
            show_clip(-1);
        }
        if (s_m.page == PAGE_CLIPS) {
            s_dirty |= D_ALL;
        }
    }
    if (ch & (CAM_CH_NETWORKS | CAM_CH_LINK)) {
        /* The networks found and the one in use: the Wi-Fi page and the REMOTE tab show them */
        bool scanning;
        s_m.net_n = (uint8_t)cam_wifi_networks(s_m.nets, CAM_NETS_MAX, &scanning);
        s_m.net_scanning = scanning;
        cam_wifi_ssid(s_m.net_ssid, sizeof(s_m.net_ssid));
        if (ch & CAM_CH_NETWORKS) {
            cam_wifi_api_user(s_m.api_user, sizeof(s_m.api_user));
        }
        s_m.net_scroll = (int16_t)clampi(s_m.net_scroll, 0, ui_net_scroll_max(&s_m));
        if (s_m.page == PAGE_WIFI || s_m.page == PAGE_MENU) {
            s_dirty |= D_ALL;
        }
    }
    if (ch & CAM_CH_TRANSPORT) {
        s_dirty |= D_RECORD | D_SLOTS;
        /* The recording's running time counts from when the Tab5 learns of it */
        const bool rec = s_m.cam.link == CAM_LINK_CONNECTED && s_m.cam.transport_mode == 2;
        if (rec && s_m.rec_secs < 0) {
            s_rec_since = esp_timer_get_time();
            s_m.rec_secs = 0;
            s_dirty |= D_STATUS;
        } else if (!rec && s_m.rec_secs >= 0) {
            s_m.rec_secs = -1;
            s_dirty |= D_STATUS;
        }
    }
    if (ch & CAM_CH_MEDIA) {
        s_dirty |= D_SLOTS;
    }
    if (ch & CAM_CH_FORMAT) {
        s_dirty |= D_STATUS | D_FORMAT;
        if (s_m.popup == POP_TOOLS) {
            s_dirty |= D_BOTTOM;
        }
        const cam_state_t *c = &s_m.cam;
        if (c->codec == CAM_CODEC_PRORES && c->codec_variant >= 0) {
            s_last_prores = c->codec_variant;
        } else if (c->codec == CAM_CODEC_BRAW && c->codec_variant >= 0) {
            s_last_braw = c->codec_variant;
            if (ui_braw_quality(c->codec_variant)) {
                s_last_braw_quality = c->codec_variant;
            } else {
                s_last_braw_bitrate = c->codec_variant;
            }
        }
    }
    if (ch & CAM_CH_FOCUS) {
        s_dirty |= D_FOCUS;
    }
    /* Pages are redrawn whole, for what they show of the camera (the keyboard: nothing) */
    uint32_t page_ch = 0;
    switch (s_m.page) {
    case PAGE_NONE:
    case PAGE_KEYBOARD:
        break;
    case PAGE_PRESETS:
        page_ch = CAM_CH_LINK;
        break;
    default:
        page_ch = ~(CAM_CH_TIMECODE | CAM_CH_FOCUS);
        break;
    }
    if (ch & page_ch) {
        s_dirty |= D_ALL;
    }

    /* The HDMI format from ui_set_video(); the menu shows it */
    taskENTER_CRITICAL(&s_mux);
    const bool video = s_video_new;
    if (video) {
        memcpy(s_m.hdmi_info, s_video_info, sizeof(s_m.hdmi_info));
        s_video_new = false;
    }
    taskEXIT_CRITICAL(&s_mux);
    if (video && s_m.page == PAGE_MENU) {
        s_dirty |= D_ALL;
    }

    const int64_t now = esp_timer_get_time();
    /* The recording's running time, a second at a time; recording ends with the link too */
    if (s_m.rec_secs >= 0) {
        if (s_m.cam.link != CAM_LINK_CONNECTED) {
            s_m.rec_secs = -1;
            s_dirty |= D_STATUS;
        } else if ((now - s_rec_since) / 1000000 != s_m.rec_secs) {
            s_m.rec_secs = (int32_t)((now - s_rec_since) / 1000000);
            s_dirty |= D_REC_TIME;
        }
    }
    /* Live view as shown, see VIDEO_GRACE_US */
    if (s_m.hdmi_info[0]) {
        s_video_seen_at = now;
    }
    const bool live = s_m.set.live_view && (s_m.hdmi_info[0] || now < s_video_wait_until ||
                                            (s_video_seen_at && now - s_video_seen_at < VIDEO_GRACE_US));
    if (live != s_m.live) {
        s_m.live = live;
        s_dirty |= D_ALL;
        if (!live) {
            zoom_set(false, 0, 0);
        }
        ESP_LOGI(TAG, "%s", live ? "Picture: live view" : "No picture: shown as without live view");
    }
    if (now >= s_battery_at) {
        /* Smoothed, so the percentage does not flicker with the load */
        s_battery_at = now + BATTERY_US;
        const int mv = tab5_bat_mv();
        s_battery_avg = mv <= 0 ? 0 : (s_battery_avg <= 0 ? mv : (s_battery_avg * 3 + mv) / 4);
        s_m.m5_mv = (int16_t)s_battery_avg;
        s_m.m5_pct = (int8_t)tab5_bat_percent(s_battery_avg);
        /* Outside power (USB-C) unless current flows out of a pack; changed after two readings agree */
        const bool external = mv <= 0 || tab5_bat_discharge_ma() < 50;
        s_power_votes = external == s_m.m5_external ? 0 : s_power_votes + 1;
        if (s_power_votes >= 2 || s_m.m5_pct < 0 || !s_power_known) {
            s_m.m5_external = external;
            s_power_votes = 0;
            s_power_known = true;
        }
        char t[sizeof(s_m5bat_drawn)];
        ui_m5bat_text(&s_m, t, sizeof(t));
        if (strcmp(t, s_m5bat_drawn) != 0) {
            /* Pages show it in their title bar and are redrawn whole; the PIN page has none */
            s_dirty |= s_m.page != PAGE_NONE && s_m.page != PAGE_PIN ? D_ALL : D_M5BAT;
            ESP_LOGI(TAG, "Tab5 battery %d mV, %d %%, %s", s_m.m5_mv, s_m.m5_pct,
                     s_m.m5_external ? "on outside power" : "on battery");
        }
    }
    if (s_status_off_at && now >= s_status_off_at) {
        /* The camera's own status text stays off the HDMI picture, which the Tab5 shows with its own */
        s_status_off_at = 0;
        if (s_m.cam.link == CAM_LINK_CONNECTED) {
            cam_set_overlay_enables(s_m.cam.overlay_bits & ~CAM_OVL_STATUS, CAM_DISPLAY_HDMI);
            ESP_LOGI(TAG, "Camera status text off on HDMI");
        }
    }
    if (s_m.toast[0] && now > s_toast_until) {
        s_m.toast[0] = 0;
        s_dirty |= toast_dirty();
    }
    if (s_save_at && now > s_save_at) {
        s_save_at = 0;
        settings_save();
    }
}

/* Draws what s_dirty asks for and hands the overlay to the renderer */
static void redraw(void)
{
    const int64_t now = esp_timer_get_time();
    uint32_t d = s_dirty;
    s_dirty = 0;
    if (d & (D_ALL | D_BOTTOM)) {
        d &= ~D_FOCUS;                  /* drawn with the rest */
    } else if ((d & D_FOCUS) && now - s_focus_drawn_at < FOCUS_REDRAW_US) {
        /* Too soon after the last: left for a later loop */
        d &= ~D_FOCUS;
        s_dirty = D_FOCUS;
    }
    /* Pages cover the main screen's parts: they are only drawn whole, but for the keyboard's parts that typing
       changes */
    if (s_m.page != PAGE_NONE) {
        d &= D_ALL | (s_m.page == PAGE_KEYBOARD ? D_KB : 0) |
             (s_m.page == PAGE_WIFI || s_m.page == PAGE_CLIPS ? D_LIST : 0);
    }
    uint32_t keys[4];
    memcpy(keys, s_kb_redraw, sizeof(keys));
    memset(s_kb_redraw, 0, sizeof(s_kb_redraw));
    const int downs = s_down_redraw_n;
    s_down_redraw_n = 0;
    if (!d) {
        return;
    }
    if (d & D_FOCUS) {
        s_focus_drawn_at = now;
    }
    /* Only this task draws; overlay_commit() swaps the result in for the renderer */
    if (d & D_ALL) {
        ui_draw_changed(&s_m);
    } else if (s_m.page == PAGE_KEYBOARD) {
        if (d & D_KB_FIELD) {
            ui_draw_kb_field(&s_m);
        }
        if (d & D_KB_LETTERS) {
            ui_draw_kb_letters(&s_m);
        }
        for (int c = 1; c < 128 && (d & D_KB_KEY); c++) {
            if (keys[c >> 5] & (1u << (c & 31))) {
                ui_draw_kb_key(&s_m, c);
            }
        }
    } else if (s_m.page != PAGE_NONE) {
        if (d & D_LIST) {
            ui_draw_list(&s_m);
        }
    } else {
        if (d & D_GUIDES) {
            ui_draw_guides_changed(&s_m, &s_guides_drawn);
        }
        if (d & D_TOP) {
            ui_draw_top(&s_m);
        } else if (d & D_POWER) {
            ui_draw_power(&s_m);
        }
        if (d & D_STATUS) {
            ui_draw_status(&s_m);       /* with the Tab5 battery and the recording's running time */
        } else {
            if (d & D_M5BAT) {
                ui_draw_m5bat(&s_m);
            }
            if (d & D_REC_TIME) {
                ui_draw_rec_time(&s_m);
            }
        }
        if (d & D_BOTTOM) {
            ui_draw_bottom(&s_m);
        } else {
            for (int i = 0; i < downs && (d & D_DOWN); i++) {
                ui_draw_control(&s_m, s_down_redraw[i].kind, s_down_redraw[i].index);
            }
            if (d & D_RECORD) {
                ui_draw_record(&s_m);
            }
            if (d & D_SLOTS) {
                ui_draw_slots(&s_m);
            }
            if (d & D_PRESET) {
                ui_draw_preset_name(&s_m);
            }
            if (d & D_FOCUS) {
                ui_draw_focus(&s_m);
            }
            if (d & D_FORMAT) {
                ui_draw_format(&s_m);
            }
        }
    }
    /* What the badges show now, to tell whether a camera or battery report changes them */
    ui_power_text(&s_m, s_power_drawn, sizeof(s_power_drawn));
    ui_m5bat_text(&s_m, s_m5bat_drawn, sizeof(s_m5bat_drawn));
    s_guides_drawn = s_m.set;
    overlay_commit();
#if TRACE_REDRAW
    const int64_t took = esp_timer_get_time() - now;
    if (took >= TRACE_SLOW_US || s_m.page == PAGE_KEYBOARD) {
        ESP_LOGI(TAG, "Redraw 0x%05" PRIx32 " (page %d) in %d ms", d, (int)s_m.page, (int)(took / 1000));
    }
#endif
}





/* The FPS panel's off-speed rows slide up or down in FPS_ROWS_US after off-speed is switched */
#define FPS_ROWS_US         180000

/* Moves s_m.fps_rows a step towards where off-speed puts the rows; at once while the FPS panel is closed */
static void fps_rows_tick(void)
{
    static int64_t last;
    const float target = ui_off_speed(&s_m) ? 1.0f : 0.0f;
    if (s_m.popup != POP_FPS || s_m.fps_rows == target) {
        s_m.fps_rows = target;
        last = 0;
        return;
    }
    const int64_t now = esp_timer_get_time();
    const float step = (float)(last ? now - last : POLL_MS * 1000) / FPS_ROWS_US;
    last = now;
    s_m.fps_rows = target > s_m.fps_rows ? fminf(target, s_m.fps_rows + step) : fmaxf(target, s_m.fps_rows - step);
    s_dirty |= D_BOTTOM;
}

/* A low camera battery: its badge blinks, half a second red, half dark */
static void blink_tick(void)
{
    const bool off = ui_cam_battery_low(&s_m) && (esp_timer_get_time() / 500000) % 2;
    if (off != s_m.blink_off) {
        s_m.blink_off = off;
        s_dirty |= D_POWER;
    }
}

#if TRACE_REDRAW
/* Once at the start: how long the main screen's parts take to draw (temporary) */
static void bench_redraw(void)
{
    static ui_model_t m;
    m = s_m;
    m.page = PAGE_NONE;
    m.live = true;
    m.set.guides = m.set.grid = m.set.safe = true;
    for (int rep = 0; rep < 3; rep++) {
        int64_t t[8];
        t[0] = esp_timer_get_time();
        ui_draw_all(&m);
        t[1] = esp_timer_get_time();
        overlay_commit();
        t[2] = esp_timer_get_time();
        gfx_clear(0, 0, OV_W, OV_H);
        t[3] = esp_timer_get_time();
        ui_draw_top(&m);
        t[4] = esp_timer_get_time();
        ui_draw_status(&m);
        t[5] = esp_timer_get_time();
        ui_draw_bottom(&m);
        t[6] = esp_timer_get_time();
        overlay_commit();
        t[7] = esp_timer_get_time();
        ESP_LOGI(TAG, "Bench: whole %d + commit %d ms | clear with guides %d, top %d, status %d, bottom %d, "
                 "commit %d ms", (int)(t[1] - t[0]) / 1000, (int)(t[2] - t[1]) / 1000, (int)(t[3] - t[2]) / 1000,
                 (int)(t[4] - t[3]) / 1000, (int)(t[5] - t[4]) / 1000, (int)(t[6] - t[5]) / 1000,
                 (int)(t[7] - t[6]) / 1000);
    }
    int64_t t[6];
    t[0] = esp_timer_get_time();
    gfx_set(0, 0, OV_W, OV_H, 0, 255);
    t[1] = esp_timer_get_time();
    overlay_commit();
    t[2] = esp_timer_get_time();
    gfx_fill(0, 0, OV_W, OV_H, 0x808080, 128);
    t[3] = esp_timer_get_time();
    uint32_t sum = 0;
    for (int y = 0; y < OV_H; y++) {
        const ov_px_t *r = overlay_row(y);
        for (int x = 0; x < OV_W; x++) {
            sum += r[x];
        }
    }
    t[4] = esp_timer_get_time();
    gfx_clip_reset();
    m.set.guides = m.set.grid = m.set.safe = false;
    ui_draw_all(&m);
    t[5] = esp_timer_get_time();
    ESP_LOGI(TAG, "Bench: set %d, commit of uniform rows %d, blend %d, read %d ms (%"PRIu32"), whole without guides "
             "%d ms", (int)(t[1] - t[0]) / 1000, (int)(t[2] - t[1]) / 1000, (int)(t[3] - t[2]) / 1000,
             (int)(t[4] - t[3]) / 1000, sum & 1, (int)(t[5] - t[4]) / 1000);
    /* Toggles as the buttons do them: the guides where they change, the buttons' row, the commit */
    overlay_commit();
    static const struct { const char *name; uint8_t bits; } toggles[] = {
        {"grid on", 2}, {"safe area on", 6}, {"guide on", 7}, {"clean feed", 0}, {"all back", 7},
        {"false colour on", 15}, {"peaking on", 31}, {"both off", 7},
    };
    m.set.guide_ratio = 2;
    for (size_t i = 0; i < sizeof(toggles) / sizeof(toggles[0]); i++) {
        const ui_settings_t before = m.set;
        m.set.guides = toggles[i].bits & 1;
        m.set.grid = toggles[i].bits & 2;
        m.set.safe = toggles[i].bits & 4;
        m.set.clean_feed = toggles[i].bits == 0;
        m.set.video_tools = (uint8_t)((toggles[i].bits & 8 ? UI_VT_FALSE_COLOR : 0) |
                                      (toggles[i].bits & 16 ? UI_VT_PEAKING : 0));
        const int64_t a = esp_timer_get_time();
        ui_draw_guides_changed(&m, &before);
        const int64_t b = esp_timer_get_time();
        overlay_commit();
        ESP_LOGI(TAG, "Bench: %s: draw %d + commit %d ms", toggles[i].name, (int)(b - a) / 1000,
                 (int)(esp_timer_get_time() - b) / 1000);
    }
    /* Drawing primitives, 50 each, in ms for all 50 */
    {
        int64_t q[8];
        q[0] = esp_timer_get_time();
        for (int i = 0; i < 50; i++) gfx_text(&font_20s, 100, 330, "CLEAN FEED", 0xFFFFFF, 255);
        q[1] = esp_timer_get_time();
        for (int i = 0; i < 50; i++) gfx_text_plain(&font_20s, 100, 330, "CLEAN FEED", 0xFFFFFF, 255);
        q[2] = esp_timer_get_time();
        for (int i = 0; i < 50; i++) gfx_rrect_stroke(100, 300, 270, 48, 8, 2, 0x848484, 255);
        q[3] = esp_timer_get_time();
        for (int i = 0; i < 50; i++) gfx_rrect(100, 300, 270, 48, 8, 0x101010, 200);
        q[4] = esp_timer_get_time();
        volatile int w = 0;
        for (int i = 0; i < 50; i++) w += gfx_text_width(&font_20s, "CLEAN FEED");
        q[5] = esp_timer_get_time();
        for (int i = 0; i < 50; i++) gfx_fill(100, 300, 270, 48, 0x101010, 200);
        q[6] = esp_timer_get_time();
        m.page = PAGE_NONE;
        for (int i = 0; i < 50; i++) ui_draw_region(&m, 640, 400, 4, 4);
        q[7] = esp_timer_get_time();
        ESP_LOGI(TAG, "Bench x50: text %d, text plain %d, rrect outline %d, rrect %d, text width %d, fill %d, "
                 "4x4 region of the main screen %d ms", (int)(q[1] - q[0]) / 1000, (int)(q[2] - q[1]) / 1000,
                 (int)(q[3] - q[2]) / 1000, (int)(q[4] - q[3]) / 1000, (int)(q[5] - q[4]) / 1000,
                 (int)(q[6] - q[5]) / 1000, (int)(q[7] - q[6]) / 1000);
        overlay_commit();
    }
    /* The Wi-Fi list scrolled */
    m.page = PAGE_WIFI;
    m.net_n = 12;
    for (int i = 0; i < m.net_n; i++) {
        snprintf(m.nets[i].ssid, sizeof(m.nets[i].ssid), "Network %d", i);
        m.nets[i].rssi = -50;
    }
    m.net_scroll = 0;
    ui_draw_all(&m);
    overlay_commit();
    for (int i = 1; i <= 3; i++) {
        m.net_scroll = (int16_t)(i * 30);
        const int64_t a = esp_timer_get_time();
        ui_draw_list(&m);
        const int64_t b = esp_timer_get_time();
        overlay_commit();
        ESP_LOGI(TAG, "Bench: list scrolled: draw %d + commit %d ms", (int)(b - a) / 1000,
                 (int)(esp_timer_get_time() - b) / 1000);
    }
    /* Smart redraws: nothing changed (the fingerprints alone), then what a tap or a report changes on the pages */
    {
        static const struct { const char *name; int page, tab; } cases[] = {
            {"main screen", PAGE_NONE, 0}, {"menu RECORD", PAGE_MENU, 0}, {"menu REMOTE", PAGE_MENU, 1},
            {"presets", PAGE_PRESETS, 0},
        };
        for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
            m.page = (ui_page_t)cases[i].page;
            m.menu_tab = (uint8_t)cases[i].tab;
            m.menu_page = 0;
            ui_draw_all(&m);
            overlay_commit();
            int64_t q0 = esp_timer_get_time();
            ui_draw_changed(&m);
            int64_t q1 = esp_timer_get_time();
            /* A message in the status bar */
            snprintf(m.cam.status, sizeof(m.cam.status), "Bench message %d", (int)i);
            ui_draw_changed(&m);
            int64_t q2 = esp_timer_get_time();
            overlay_commit();
            int64_t q3 = esp_timer_get_time();
            /* A setting the page shows */
            m.set.live_view = !m.set.live_view;
            m.set.power_voltage = !m.set.power_voltage;
            ui_draw_changed(&m);
            int64_t q4 = esp_timer_get_time();
            overlay_commit();
            int64_t q5 = esp_timer_get_time();
            ESP_LOGI(TAG, "Bench smart, %s: unchanged %d ms | message %d + commit %d ms | setting %d + commit %d ms",
                     cases[i].name, (int)(q1 - q0) / 1000, (int)(q2 - q1) / 1000, (int)(q3 - q2) / 1000,
                     (int)(q4 - q3) / 1000, (int)(q5 - q4) / 1000);
        }
    }
    /* False colour and peaking on a live view picture (1088 x 576) in PSRAM, edges every 16 pixels */
    {
        const int w = 1088, h = 576;
        uint16_t *pic = heap_caps_malloc((size_t)w * h * 2, MALLOC_CAP_SPIRAM);
        static const uint8_t modes[3] = {UI_VT_FALSE_COLOR, UI_VT_PEAKING, UI_VT_FALSE_COLOR | UI_VT_PEAKING};
        int ms[3] = {0};
        for (int k = 0; pic && k < 3; k++) {
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    pic[y * w + x] = (uint16_t)((((x / 16 + y / 16) & 1) ? 0x8410 : 0x2104) + (x & 7));
                }
            }
            const int64_t a = esp_timer_get_time();
            vtools_apply(pic, w, h, w, modes[k]);
            ms[k] = (int)((esp_timer_get_time() - a) / 1000);
        }
        heap_caps_free(pic);
        ESP_LOGI(TAG, "Bench tools %dx%d: false colour %d, peaking %d, both %d ms", w, h, ms[0], ms[1], ms[2]);
        /* The same picture's rows through a band of 16 rows in internal RAM, as the band renderer has them */
        uint16_t *band = heap_caps_malloc((size_t)w * 16 * 2, MALLOC_CAP_INTERNAL);
        for (int k = 0; band && k < 3; k++) {
            for (int y = 0; y < 16; y++) {
                for (int x = 0; x < w; x++) {
                    band[y * w + x] = (uint16_t)((((x / 16 + y / 16) & 1) ? 0x8410 : 0x2104) + (x & 7));
                }
            }
            const int64_t a = esp_timer_get_time();
            vtools_begin(w - 12, modes[k]);
            for (int y = 0; y < h; y += 16) {
                vtools_rows(band + 6, 15, w, band + 6 + 15 * w);
                vtools_rows(band + 6 + 15 * w, 1, w, y + 16 < h ? band + 6 : NULL);
            }
            ms[k] = (int)((esp_timer_get_time() - a) / 1000);
        }
        heap_caps_free(band);
        ESP_LOGI(TAG, "Bench tools in internal RAM bands: false colour %d, peaking %d, both %d ms", ms[0], ms[1], ms[2]);
    }
    s_dirty = D_ALL;
}
#endif

/* The UI loop: every POLL_MS, or sooner when the camera or the HDMI input reports a change */
static void ui_task(void *arg)
{
#if TRACE_REDRAW
    bench_redraw();
#endif
#if TRACE_REDRAW
    int64_t ended = 0;
#endif
    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(POLL_MS));
#if TRACE_REDRAW
        /* A loop that starts late after the last one ended: other tasks held the core */
        const int64_t t = esp_timer_get_time();
        if (ended && t - ended > POLL_MS * 1000 + TRACE_SLOW_US) {
            ESP_LOGI(TAG, "UI loop late: %d ms after the last", (int)((t - ended) / 1000));
        }
#endif
        poll_touch();
        take_updates();
        cam_focus_flush();          /* the lens follows the whole drag, also when the queue was full */
        preset_tick();
        refused_tick();
        fps_rows_tick();
        blink_tick();
        down_tick();
        redraw();
#if TRACE_REDRAW
        ended = esp_timer_get_time();
#endif
    }
}

void ui_start(void)
{
    /* In the caller's task: the touch enable line is on the IO expander, whose BSP access is not thread-safe */
    if (bsp_touch_new(NULL, &s_tp) != ESP_OK) {
        ESP_LOGE(TAG, "Touch controller not found");
        s_tp = NULL;
    }
    settings_load();
    presets_load();
    s_m.preset_active = -1;
    s_m.preset_armed = -1;
    s_m.rec_secs = -1;
    s_m.clip_shown = -1;
    s_video_wait_until = esp_timer_get_time() + VIDEO_START_US;
    s_m.live = s_m.set.live_view;
    apply_brightness();
    tab5_bat_init();
    s_m.m5_pct = -1;
    cam_get(&s_m.cam);
    cam_set_change_callback(cam_changed);
    s_dirty = D_ALL;
    /* Core 1: the band renderer (blit task) composites on core 0 and must not wait for drawing. Above the renderer
       (5) and its helper (6) there: a touch and what it changes are drawn at once, not after the frames in flight */
    xTaskCreatePinnedToCore(ui_task, "ui", 6 * 1024, NULL, 7, &s_task, 1);
}
