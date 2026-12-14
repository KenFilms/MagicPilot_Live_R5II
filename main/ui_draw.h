/*
 * Camera UI drawing and layout, in the style of the BMPCC6K's own screen (status bar on top,
 * record button and card slots at the bottom, parameter panels that slide over the bottom bar).
 *
 * Everything here works from a ui_model_t snapshot only (no tasks, no hardware), so the same code
 * draws on the Tab5 and in the desktop preview (tools/preview). The layout constants are shared
 * by drawing and by hit testing so they cannot drift apart.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "cam.h"
#include "vtools.h"

typedef enum {
    POP_NONE,
    POP_FPS,
    POP_SHUTTER,
    POP_IRIS,
    POP_ISO,
    POP_WB,                     /* white balance, and its shift in a row above */
    POP_MODE,                   /* the camera's shooting mode */
    POP_EV,                     /* exposure compensation */
    POP_TOOLS,
    POP_PLAYBACK,               /* a clip of the camera's cards shown: the clip, previous and next, the list */
} ui_popup_t;

/* Controls of the playback panel (HIT_PLAYBACK index), and the transport icons */
typedef enum {
    PB_PREV,                    /* the clip recorded before */
    PB_REW,                     /* (icon only) */
    PB_PLAY,                    /* (icon only: the play button) */
    PB_FF,                      /* (icon only) */
    PB_NEXT,                    /* the clip recorded after */
    PB_LIVE,                    /* back to the live picture */
    PB_LIST,                    /* the clips page */
} ui_pb_t;

typedef enum {
    PAGE_NONE,
    PAGE_PIN,
    PAGE_MENU,
    PAGE_PRESETS,
    PAGE_KEYBOARD,              /* renames a preset, takes a Wi-Fi password or the camera API's login */
    PAGE_WIFI,                  /* the Wi-Fi networks found, to choose the camera's */
    PAGE_CLIPS,                 /* the clips on the camera's cards, to show one */
} ui_page_t;

/* Camera preset: the settings MagicPilot_Remote's presets hold, plus off-speed recording and a name */
#define UI_PRESET_COUNT     12
#define UI_PRESETS_PER_PAGE 6
#define UI_PRESET_NAME_MAX  16
#define UI_PRESET_ARMED_SD  UI_PRESET_COUNT
typedef struct {
    bool used;
    uint8_t fps_flags;          /* CAM_FMT_FILE_MRATE, CAM_FMT_SENSOR_MRATE and CAM_FMT_OFF_SPEED as saved */
    int16_t fps;                /* project frame rate */
    int16_t sensor_fps;         /* sensor frame rate (off-speed) */
    int16_t wb_kelvin, wb_tint;
    int16_t iris_av;            /* fixed16 aperture value, INT16_MIN if the lens did not report one */
    int32_t iso;
    int32_t shutter;            /* degrees x 100, or -x for a shutter speed of 1/x second */
    char name[UI_PRESET_NAME_MAX + 1];  /* "" = "Preset <n>" */
    int8_t codec, codec_variant;        /* CAM_CODEC_* and its quality (10.0), -1 = not saved */
    int16_t width, height;              /* resolution, 0 = not saved */
    bool windowed;                      /* the sensor windowed for it (CAM_FMT_WINDOWED) */
} ui_preset_t;

/* Keys of the on-screen keyboard (HIT_KB_KEY index) that are not characters */
#define UI_KB_SHIFT         1
#define UI_KB_DEL           8
#define UI_KB_SAVE          13
#define UI_KB_CANCEL        27
/* kb_slot while the keyboard takes a Wi-Fi password (for nets[net_pick]) */
#define UI_KB_WIFI          (-2)
/* kb_slot while the keyboard takes the camera API's user name, then its password (for kb_user) */
#define UI_KB_API_USER      (-3)
#define UI_KB_API_PASS      (-4)
/* Longest API user name */
#define UI_API_USER_MAX     32
/* Longest text the keyboard takes: a WPA2 password */
#define UI_KB_TEXT_MAX      63

typedef enum {
    TOOL_GUIDES,
    TOOL_GRID,
    TOOL_SAFE,
    TOOL_BRIGHTNESS,
    TOOL_COUNT,
} ui_tool_t;

/* Monitoring tools the Tab5 draws into the picture (ui_settings_t's video_tools); zebra has no button for now */
#define UI_VT_ZEBRA         (1u << 0)
#define UI_VT_FALSE_COLOR   (1u << 1)
#define UI_VT_PEAKING       (1u << 2)

/* The overlays as CLEAN FEED keeps them (ui_settings_t's clean_restore): the same bits whatever buttons the row
   has, as the buttons were numbered with settings version 8 */
#define UI_OV_ZEBRA         (1u << 1)
#define UI_OV_GUIDE         (1u << 2)
#define UI_OV_GRID          (1u << 3)
#define UI_OV_SAFE          (1u << 4)
#define UI_OV_FALSE_COLOR   (1u << 5)
#define UI_OV_PEAKING       (1u << 6)

/* Settings of the Tab5 itself, kept in NVS. The guides, grid, safe area and the video tools are the Tab5's own,
   drawn over the picture (HDMI or Wi-Fi) */
typedef struct {
    bool grid;
    uint8_t grid_style;         /* 0 thirds, 1 centre cross, 2 both */
    bool guides;                /* frame guide */
    uint8_t guide_ratio;        /* index into UI_GUIDE_RATIOS */
    uint8_t guide_opacity;      /* of the mask outside the frame guide, percent: 0, 25, 50, 75 or 100 */
    bool safe;
    uint8_t safe_pct;           /* safe area, percent of the picture */
    uint8_t brightness;         /* backlight, percent */
    bool power_voltage;         /* power badge shows the voltage even on external power (tap toggles) */
    bool m5bat_voltage;         /* Tab5 battery shows the voltage instead of the percentage (tap toggles) */
    bool live_view;             /* picture from the HDMI capture adapter on USB-A; off = remote only */
    bool simple_view;           /* main screen without codec/quality and the on/off buttons */
    bool wifi_view;             /* with live_view: the picture is the camera's live view over Wi-Fi, not HDMI */
    uint8_t video_tools;        /* UI_VT_* switched on */
    bool clean_feed;            /* every overlay switched off by CLEAN FEED ... */
    uint8_t clean_restore;      /* ... and those it switches back on (UI_OV_*) */
} ui_settings_t;

typedef struct {
    cam_state_t cam;
    ui_settings_t set;
    ui_popup_t popup;
    ui_tool_t tool;             /* tool shown in the tools panel */
    ui_page_t page;
    uint8_t menu_tab;           /* 0 record, 1 remote */
    uint8_t menu_page;
    char pin[7];
    uint8_t pin_len;
    char toast[48];             /* short message under the status bar, "" = none */
    int32_t rec_secs;           /* how long the camera has been recording, as the Tab5 counts it; -1 = not */
    char hdmi_info[40];         /* HDMI input format, "" = none */
    int16_t m5_mv;              /* Tab5 battery voltage, 0 = unknown */
    int8_t m5_pct;              /* Tab5 battery charge, -1 = unknown */
    bool m5_external;           /* the Tab5 runs on outside power (USB-C), not on its battery */
    ui_preset_t presets[UI_PRESET_COUNT];
    int8_t preset_active;       /* last loaded or saved preset, -1 = none */
    int8_t preset_armed;        /* preset waiting for the second CLEAR tap, UI_PRESET_ARMED_SD the second
                                   LOAD FROM SD tap, -1 = none */
    uint8_t preset_page;        /* page of the presets page (UI_PRESETS_PER_PAGE presets each) */
    int8_t kb_slot;             /* preset being renamed, or UI_KB_WIFI, UI_KB_API_USER, UI_KB_API_PASS */
    uint8_t kb_max;             /* longest text */
    char kb_text[UI_KB_TEXT_MAX + 1];
    uint8_t kb_len;
    uint8_t kb_shift;           /* 0 lower case, 1 next letter upper case, 2 caps lock */
    int8_t kb_down;             /* the key under the finger (its code, as kb_text takes it or UI_KB_*), 0: none */
    uint8_t down;               /* the button under the finger (a ui_hit_kind_t), drawn pressed: a page's, or the
                                   playback panel's; HIT_NONE: none */
    int16_t down_index;         /* ... and its index, as ui_hit_test gives it */
    bool zoomed;                /* the picture is zoomed in 2x (pinch) */
    bool blink_off;             /* a low camera battery's badge blinks: now in its off half */
    bool live;                  /* live view as shown: on in the settings and the HDMI adapter delivers a picture;
                                   without the adapter the screen is as with live view off */
    float fps_rows;             /* FPS panel: how far its off-speed rows (project frame rate, presets) are up,
                                   0 .. 1, animated when off-speed is switched */
    char cp_version[16];        /* ESP32-C6 firmware */
    cam_net_t nets[CAM_NETS_MAX];   /* Wi-Fi page: the networks found, cameras' first */
    uint8_t net_n;
    bool net_scanning;
    int16_t net_scroll;         /* how far the list is scrolled up, pixels */
    int8_t net_pick;            /* the network the password is typed for */
    char net_ssid[33];          /* the network the Tab5 joins, "" if none is chosen */
    char api_user[UI_API_USER_MAX + 1];     /* the camera API user the Tab5 logs in as, "" if none */
    char kb_user[UI_API_USER_MAX + 1];      /* the user name typed, while its password is typed */
    cam_clip_t clips[CAM_CLIPS_MAX];    /* clips page: the clips on the camera's cards, newest first */
    uint8_t clip_n;
    bool clip_listing;
    int16_t clip_scroll;        /* how far the list is scrolled up, pixels */
    int8_t clip_shown;          /* the clip shown in place of the live view, -1 = none */
} ui_model_t;

/* ---- Value lists shared by drawing and the controls ---- */
extern const int32_t UI_ISO_STEPS[];
extern const int UI_ISO_STEP_COUNT;
extern const int32_t UI_ISO_PRESETS[];
extern const int UI_ISO_PRESET_COUNT;
extern const int32_t UI_SHUTTER_STEPS[];
extern const int UI_SHUTTER_STEP_COUNT;
extern const int32_t UI_SHUTTER_SPEEDS[];   /* 1/x second, for a camera that measures the shutter as a speed */
extern const int UI_SHUTTER_SPEED_COUNT;
extern const int16_t UI_PROJECT_FPS[];   /* 23, 29 and 59 stand for 23.98, 29.97 and 59.94 */
extern const int UI_PROJECT_FPS_COUNT;
int16_t ui_project_fps(const cam_state_t *c);   /* the camera's project rate as in UI_PROJECT_FPS */
extern const int16_t UI_OFFSPEED_PRESETS[];
extern const int UI_OFFSPEED_PRESET_COUNT;
#define UI_OFFSPEED_MIN     5
/* What the camera's resolution allows: the highest sensor rate, the project rates and off-speed
   presets up to it (as many from the start of their lists) */
int ui_max_fps(const cam_state_t *c);
int ui_project_fps_count(const cam_state_t *c);
int ui_project_fps_index(const cam_state_t *c);    /* of those, the one nearest the camera's project rate */
int ui_offspeed_preset_count(const cam_state_t *c);
#define UI_WB_MIN           2500
#define UI_WB_MAX           10000
#define UI_WB_STEP          100         /* the camera's step */
/* The white balance presets: the camera's own white balances (mode, as the camera names it) */
typedef struct {
    const char *label;
    int16_t kelvin;             /* about this colour temperature; 0 = auto (AWB), -1 = a colour temperature (K) */
    int8_t tint;
    const char *mode;
} ui_wb_preset_t;
extern const ui_wb_preset_t UI_WB_PRESETS[];
extern const int UI_WB_PRESET_COUNT;
typedef struct {
    const char *label;
    int8_t style;               /* the camera's frame guide (3.3) */
} ui_guide_t;
extern const ui_guide_t UI_GUIDE_RATIOS[];
extern const int UI_GUIDE_COUNT;
int ui_guide_index(int8_t style);   /* index into UI_GUIDE_RATIOS, -1 = not there */
typedef struct {
    const char *label;
    const char *short_label;    /* for the format box on the main screen */
    int16_t w, h;
    bool windowed;
    uint8_t codecs;             /* codecs the camera records it in: bits 1 << CAM_CODEC_* */
    uint8_t max_fps;            /* highest sensor rate the camera allows there */
} ui_resolution_t;
extern const ui_resolution_t UI_RESOLUTIONS[];
extern const int UI_RESOLUTION_COUNT;
/* The menu's resolution of that size, windowed or not; NULL if the menu has none */
const ui_resolution_t *ui_resolution_find(int16_t w, int16_t h, bool windowed);
/* A resolution's short name as in the format box ("6K", "4K DCI"), else its size in pixels; "" for width 0 */
void ui_fmt_resolution(int16_t w, int16_t h, char *out, size_t size);
typedef struct {
    const char *label;
    int8_t codec, variant;
    bool quality;               /* Blackmagic RAW constant quality (Q0 … Q5), else constant bitrate */
} ui_codec_t;
extern const ui_codec_t UI_CODECS[];
extern const int UI_CODEC_COUNT;
/* Name of a codec (CAM_CODEC_*), e.g. "BRAW" or "ProRes"; NULL if there is none of that number */
const char *ui_codec_name(int codec);
/* Blackmagic RAW variant is one of constant quality */
bool ui_braw_quality(int8_t variant);
/* The camera records this resolution in this codec (any codec if it is unknown) */
bool ui_resolution_available(const ui_resolution_t *r, int8_t codec);
/* The resolution records at the camera's project frame rate */
bool ui_resolution_takes_fps(const ui_resolution_t *r, const cam_state_t *c);

/* Shutter angles on the shutter panel's preset row, in 1/100 degree; as speeds where the camera uses those */
#define UI_SHUTTER_PRESET_COUNT 3
extern const int32_t UI_SHUTTER_PRESETS[UI_SHUTTER_PRESET_COUNT];

/* Auto exposure modes (1.10) on the shutter panel while auto exposure drives the shutter: Shutter,
   Shutter + Iris, Iris + Shutter */
#define UI_AE_MODE_COUNT 3
extern const int8_t UI_SHUTTER_AE_MODES[UI_AE_MODE_COUNT];
extern const int8_t UI_IRIS_AE_MODES[UI_AE_MODE_COUNT];
/* The auto exposure mode (cam_state_t's ae_mode) drives the shutter, or the iris */
bool ui_shutter_auto(int8_t ae_mode);
bool ui_iris_auto(int8_t ae_mode);

/* Frame rate the shutter refers to (the sensor rate when off-speed), 0 if not reported */
int ui_exposure_fps(const cam_state_t *c);
/* Shutter angle x 100 and speed 1/x of the same exposure at a frame rate */
int32_t ui_speed_from_angle(int32_t angle100, int fps);
/* Shutter panel button i with the camera's speeds (tv_n > 0): the index into c->tvs of the camera's speed nearest to
   the button's angle at the frame rate; -1 if there is none, or an earlier button has the same speed */
int ui_shutter_preset(const cam_state_t *c, int i);
int32_t ui_angle_from_speed(int32_t speed, int fps);

/* ---- Drawing (caller holds the overlay lock and commits afterwards) ---- */
/* The whole screen: the page shown, or the main screen with the open panel */
void ui_draw_all(const ui_model_t *m);
/* The main screen's status bar along the top */
void ui_draw_top(const ui_model_t *m);
/* The bottom bar, or the open panel in its place; nothing while a page is shown */
void ui_draw_bottom(const ui_model_t *m);
void ui_draw_status(const ui_model_t *m);
/* Small parts that the camera updates often */
void ui_draw_power(const ui_model_t *m);
void ui_draw_record(const ui_model_t *m);
void ui_draw_slots(const ui_model_t *m);
void ui_draw_m5bat(const ui_model_t *m);
void ui_draw_preset_name(const ui_model_t *m);
void ui_draw_focus(const ui_model_t *m);
void ui_draw_format(const ui_model_t *m);
/* The recording's running time (REC 00:01:23) under the status bar, where messages go */
void ui_draw_rec_time(const ui_model_t *m);
/* The whole screen, but only where it changed since ui_draw_all() or ui_draw_changed() drew it (from the
   fingerprints of what is drawn in each tile); all of it after other parts were drawn on their own */
void ui_draw_changed(const ui_model_t *m);
/* The whole screen as ui_draw_all() draws it, but only within the rectangle x, y, w, h */
void ui_draw_region(const ui_model_t *m, int x, int y, int w, int h);
/* The main screen's control of this kind (ui_hit_kind_t) and index, drawn again where it is: as it shows pressed
   (ui_model_t down) or lets go. Only the playback panel's LIVE, previous, next and LIST so far; others: nothing */
void ui_draw_control(const ui_model_t *m, int kind, int index);
/* The main screen where its guides (frame guide, grid, safe area) changed from those of settings before to m's */
void ui_draw_guides_changed(const ui_model_t *m, const ui_settings_t *before);
/* The scrolled list of the Wi-Fi or the clips page, with its scroll bar */
void ui_draw_list(const ui_model_t *m);
/* Parts of the keyboard page, which typing changes: its text field, the keys whose labels follow SHIFT (the
   letters and SHIFT itself), one key (its code) */
void ui_draw_kb_field(const ui_model_t *m);
void ui_draw_kb_letters(const ui_model_t *m);
void ui_draw_kb_key(const ui_model_t *m, int code);

/* Name of a preset as shown: its own, or "Preset <n>" */
void ui_preset_name(const ui_model_t *m, int i, char *out, size_t size);

/* Text of the camera and the Tab5 battery badges */
void ui_power_text(const ui_model_t *m, char *out, size_t size);
/* The camera's battery is low (LOW, or under 15 %): its badge is red and blinks */
bool ui_cam_battery_low(const ui_model_t *m);
void ui_m5bat_text(const ui_model_t *m, char *out, size_t size);

/* ---- Hit testing ---- */
typedef enum {
    HIT_NONE,
    HIT_VIDEO,                  /* the picture area (closes panels) */
    HIT_FRAME,
    HIT_FPS,
    HIT_SHUTTER,
    HIT_IRIS,
    HIT_MODE,                   /* the shooting mode in the status bar */
    HIT_EV,                     /* exposure compensation */
    HIT_ISO,
    HIT_WB,                     /* white balance and its shift */
    HIT_LINK,
    HIT_POWER,
    HIT_SETTINGS,
    HIT_RECORD,
    HIT_M5BAT,
    HIT_VIEW,                   /* simple / advanced view badge */
    HIT_ZOOM_OUT,               /* the 2x badge while zoomed */
    HIT_LV_ZOOM,                /* the camera's live view magnification, under CLEAN FEED */
    HIT_MON_TOGGLE,             /* index, see ui_mon_toggle_t */
    HIT_PRESETS_OPEN,           /* preset button left of the record button */
    HIT_PRESETS_SAVE,           /* index = preset */
    HIT_PRESETS_LOAD,
    HIT_PRESETS_CLEAR,
    HIT_PRESETS_RENAME,
    HIT_PRESETS_SD_SAVE,        /* all presets to the microSD card */
    HIT_PRESETS_SD_LOAD,        /* all presets from it */
    HIT_KB_KEY,                 /* index = character, or UI_KB_* */
    HIT_FOCUS,                  /* focus slider, frac = 0 (near) .. 1 (far) */
    HIT_FORMAT,                 /* recording format: opens codec and resolution in the menu */
    HIT_AF,
    HIT_PANEL,                  /* inside a panel, but on no control */
    HIT_PLAY_CLIP,              /* the play button right of the record button */
    HIT_PLAYBACK,               /* index, see ui_pb_t */
    HIT_SLIDER,                 /* frac = 0..1 */
    HIT_DEC,                    /* index 0 = the value; 2 = the FPS panel's project rate, or the white balance's
                                   shift blue/amber; 3 = its shift magenta/green */
    HIT_INC,
    HIT_TOGGLE,
    HIT_PRESET,                 /* index */
    HIT_TOOL,                   /* index */
    HIT_PIN_KEY,                /* index 0..9 digits, 10 delete, 11 OK */
    HIT_PIN_CANCEL,
    HIT_MENU_TAB,               /* index */
    HIT_MENU_ITEM,              /* index, see ui_menu_item_t */
    HIT_PAGE_BACK,              /* the bar at the bottom of the menu, presets and Wi-Fi pages */
    HIT_PAGE_PREV,              /* the page's pages, see ui_page_count */
    HIT_PAGE_NEXT,
    HIT_WIFI_LIST,              /* the Wi-Fi page's list: index = network, -1 off the networks; drags scroll */
    HIT_WIFI_SCAN,              /* SEARCH AGAIN */
    HIT_CLIP_LIST,              /* the clips page's list: index = clip, -1 off the clips; drags scroll */
    HIT_CLIP_REFRESH,           /* READ AGAIN */
} ui_hit_kind_t;

/* Controls of the settings menu (HIT_MENU_ITEM index) */
/* The parts of a movie quality, which the RECORD menu sets one by one */
typedef enum {
    QP_SIZE,                    /* resolution */
    QP_RATE,                    /* frame rate */
    QP_COMP,                    /* compression: All-I, IPB, RAW */
    QP_VARIANT,                 /* standard, light, high, fine */
    QP_COUNT,
} ui_quality_part_t;
#define UI_QUALITY_VALUES_MAX   16

typedef enum {
    MI_FORMAT = 0,              /* + index into the camera's movie formats (cam_rec_t) */
    MI_QUALITY = 10,            /* + part x UI_QUALITY_VALUES_MAX + index into the part's ui_quality_values() */
    MI_STYLE = 80,              /* + index into the camera's picture styles (CAM_STYLES_MAX) */
    MI_SHARP_DEC = 92,          /* the picture style's sharpness */
    MI_SHARP_INC,
    MI_SWITCH,                  /* + cam_switch_id_t */
    MI_FORGET = 110,            /* reconnect */
    MI_WIFI_CHOOSE,             /* the Wi-Fi page, to choose the camera's network */
    MI_LOGIN,                   /* the keyboard for the camera API's user name, then its password */
    MI_LIVE_VIEW = 120,         /* + 0 HDMI capture on USB-A, + 1 off, + 2 Wi-Fi */
} ui_menu_item_t;

/* How far the Wi-Fi page's and the clips page's lists scroll at most, pixels */
int ui_net_scroll_max(const ui_model_t *m);
int ui_clip_scroll_max(const ui_model_t *m);

/* A part of a movie quality as a number: the size as w x 10000 + h, the rate x 100, compression, tier x 2 + fine */
int32_t ui_quality_value(const cam_quality_t *q, ui_quality_part_t part);
/* The values a part takes among the camera's movie qualities, in the order shown; their number */
int ui_quality_values(const cam_rec_t *r, ui_quality_part_t part, int32_t *values, int max);
/* The movie quality (its index) for a value of a part: one with it that keeps as much as possible of the
   camera's current quality (its size first, then its frame rate, ...); -1 if none */
int ui_quality_pick(const cam_rec_t *r, ui_quality_part_t part, int32_t value);

/* On/off buttons under the status bar (advanced view): clean feed, and the Tab5's overlays it switches off */
typedef enum {
    MON_CLEAN_FEED,
    MON_GUIDE,
    MON_GRID,
    MON_SAFE_AREA,
    MON_FALSE_COLOR,
    MON_PEAKING,
    MON_COUNT,
} ui_mon_toggle_t;

typedef struct {
    ui_hit_kind_t kind;
    int index;
    float frac;
} ui_hit_t;

/* What a touch at (x, y) is on, on the screen as drawn from m: the kind, and index or frac where it has them */
ui_hit_t ui_hit_test(const ui_model_t *m, int x, int y);

/* Position 0..1 on the open panel's slider for a touch at x (for drags) */
float ui_slider_frac_at(const ui_model_t *m, int x);

/* The on/off button i (MON_*) under the status bar is on */
bool ui_mon_state(const ui_model_t *m, int i);

/* Index of the value in list nearest to v */
int ui_nearest_index(const int32_t *list, int n, int32_t v);

/* Recording off-speed: the sensor at its own rate, not the project's */
bool ui_off_speed(const ui_model_t *m);

/* Position 0..1 on the focus slider for a touch at x */
float ui_focus_frac_at(const ui_model_t *m, int x);

/* Pages of the page shown: the settings menu tab's, or the presets'; 1 for the others */
int ui_page_count(const ui_model_t *m);
