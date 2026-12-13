/*
 * Canon R5 II camera state and control commands (CCAPI over Wi-Fi).
 *
 * cam_wifi.c feeds state updates into the cam_handle_* functions, which update
 * the state below.  The UI reads a copy with cam_get() and is told what changed
 * by cam_take_changes().  The cam_set_* commands send CCAPI requests (PUT/POST)
 * via cam_wifi.c and also update local state optimistically so the UI responds
 * immediately.
 *
 * All struct fields that ui_draw.c references are kept for compatibility.  Many
 * Blackmagic-specific fields are present but unused (always their zero/default
 * value) so ui_draw.c compiles without changes.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum {
    CAM_LINK_DOWN,          /* Wi-Fi not yet started */
    CAM_LINK_IDLE,          /* waiting before the next connect attempt */
    CAM_LINK_SCANNING,      /* connecting to Wi-Fi */
    CAM_LINK_CONNECTING,    /* Wi-Fi up, reaching CCAPI */
    CAM_LINK_PIN,           /* no credentials stored: prompt the user */
    CAM_LINK_CONNECTED,
} cam_link_t;

/* The setup step (REMOTE tab) a link problem points to */
typedef enum {
    CAM_STEP_NONE,
    CAM_STEP_CAMERA,        /* the camera: its API, its network waiting for the Tab5 */
    CAM_STEP_NETWORK,       /* the camera's network on the Tab5, with its password */
    CAM_STEP_LOGIN,         /* the camera API's login on the Tab5 */
} cam_step_t;

/* Change flags returned by cam_take_changes() */
#define CAM_CH_LINK         (1u << 0)
#define CAM_CH_VALUES       (1u << 1)       /* ISO, shutter, frame rate, white balance, iris */
#define CAM_CH_TIMECODE     (1u << 2)
#define CAM_CH_TRANSPORT    (1u << 3)       /* record state */
#define CAM_CH_MEDIA        (1u << 4)       /* remaining record time */
#define CAM_CH_POWER        (1u << 5)
#define CAM_CH_FORMAT       (1u << 6)       /* codec, resolution, dynamic range, sharpening */
#define CAM_CH_FOCUS        (1u << 7)
#define CAM_CH_NOTICE       (1u << 9)       /* a message for the user (notice) */
#define CAM_CH_NETWORKS     (1u << 10)      /* the Wi-Fi networks found (cam_wifi_networks), or the one in use */
#define CAM_CH_CLIPS        (1u << 11)      /* the clips on the cards (cam_wifi_clips) */

/* A clip on the camera's cards */
#define CAM_CLIPS_MAX       100
typedef struct {
    char name[12];                  /* "A004C026": camera, reel and clip, as Canon names them; else the file's name */
    char when[16];                  /* "25.11.26 18:13" from the file's name; "" if it has none */
    uint8_t card;                   /* 1 or 2 */
} cam_clip_t;

/* A Wi-Fi network found by a search */
#define CAM_NETS_MAX        24
typedef struct {
    char ssid[33];
    int8_t rssi;                    /* dBm */
    bool secured;                   /* asks for a password */
    bool camera;                    /* a camera's own network (EOS..., Canon...) */
} cam_net_t;

/* Always 0 for Canon (retained for UI compatibility) */
#define CAM_REFUSED_CODEC   (1u << 0)
#define CAM_REFUSED_FORMAT  (1u << 1)
#define CAM_REFUSED_RANGE   (1u << 2)

/* Recording format flags (retained for UI compat; only FILE_MRATE / SENSOR_MRATE used) */
#define CAM_FMT_FILE_MRATE      (1 << 0)
#define CAM_FMT_SENSOR_MRATE    (1 << 1)
#define CAM_FMT_OFF_SPEED       (1 << 2)
#define CAM_FMT_INTERLACED      (1 << 3)
#define CAM_FMT_WINDOWED        (1 << 4)
#define CAM_FMT_RATE_FLAGS      (CAM_FMT_FILE_MRATE | CAM_FMT_SENSOR_MRATE | CAM_FMT_OFF_SPEED)

#define CAM_FOCUS_MAX           2048

/* Canon recording settings (the RECORD menu), each among the values the camera offers now */
#define CAM_FORMATS_MAX         8
#define CAM_QUALITIES_MAX       40
#define CAM_STYLES_MAX          12
#define CAM_MODES_MAX           12      /* shooting modes */
#define CAM_TVS_MAX             64      /* shutter speeds (the R5 Mark II offers 31 for movies) */
#define CAM_CARDS               2       /* card 1 (CFexpress) and card 2 (SD) */

typedef struct {
    int16_t w, h;                   /* pixels */
    int16_t rate;                   /* frames per second x 100: 2400, 2997, ... */
    int8_t comp;                    /* compression: 0 All-I, 1 Long GOP (IPB), 2 RAW */
    int8_t tier;                    /* 0 standard, 1 light, 2 high */
    bool fine;                      /* "Fine": oversampled from the full sensor */
} cam_quality_t;

typedef struct {
    int8_t on;                      /* -1 not reported, 0 off, 1 on */
    bool settable;                  /* the camera takes a change now */
} cam_switch_t;

/* The switches of the RECORD menu */
typedef enum {
    CAM_SW_HDR,                     /* HDR PQ */
    CAM_SW_HFR,                     /* high frame rate */
    CAM_SW_CROP,                    /* movie cropping */
    CAM_SW_SOUND,                   /* sound recording */
    CAM_SW_COUNT,
} cam_switch_id_t;

typedef struct {
    int8_t format_n, format;                    /* movie formats offered; the camera's, -1 = none of them */
    char formats[CAM_FORMATS_MAX][24];          /* "raw", "xfhevcs-ycc422-10bit", ... */
    int8_t quality_n, quality;                  /* movie qualities (size, frame rate, compression) */
    cam_quality_t qualities[CAM_QUALITIES_MAX];
    int8_t style_n, style;                      /* picture styles */
    char styles[CAM_STYLES_MAX][12];            /* "standard", "neutral", ... */
    int8_t sharpness[CAM_STYLES_MAX];           /* of each style, -1 = not reported */
    int8_t sharpness_min, sharpness_max;
    cam_switch_t sw[CAM_SW_COUNT];
} cam_rec_t;

/* Retained for UI compat; not used by Canon */
#define CAM_OVL_STATUS          (1 << 0)
#define CAM_OVL_GUIDES          (1 << 1)
#define CAM_OVL_CLEAN_FEED      (1 << 2)
#define CAM_DISPLAY_LCD         (1 << 0)
#define CAM_DISPLAY_HDMI        (1 << 1)
#define CAM_TOOL_ZEBRA          (1 << 0)
#define CAM_TOOL_FOCUS_ASSIST   (1 << 1)
#define CAM_TOOL_FALSE_COLOR    (1 << 2)
#define CAM_CODEC_BRAW          3
#define CAM_CODEC_PRORES        2

typedef struct {
    cam_link_t link;
    char status[48];                /* link status for the user */
    uint8_t step;                   /* cam_step_t: where the link's problem is, CAM_STEP_NONE if it has none */
    char name[32];                  /* camera name */

    int32_t iso;                    /* 0 = not reported */
    int8_t iso_numbers;             /* the fixed ISO values the camera takes now; 0: AUTO only (its mode sets ISO),
                                       -1 = not reported */
    int32_t shutter_angle;          /* always 0 for Canon (angle not used) */
    int32_t shutter_speed;          /* 1/x second, 0 = not reported */
    bool shutter_speed_mode;        /* always true for Canon */
    bool have_format;
    int16_t file_fps, sensor_fps;   /* project frame rate */
    int16_t width, height;          /* 0 = not reported */
    int16_t format_flags;           /* CAM_FMT_* */
    bool have_wb;
    int16_t wb_kelvin, wb_tint;
    bool have_iris;
    int16_t iris_av;                /* aperture value, fixed16 */
    bool have_iris_norm;
    int16_t iris_norm;              /* 0 (wide open) .. 2048 (closed) */
    int16_t focus;                  /* 0 (near) .. 2048 (far); 1024 on connect */
    int8_t ae_mode;                 /* 0 manual, 2 shutter-priority; -1 = not reported */
    int8_t dynamic_range;           /* -1 = not reported */
    int8_t sharpening;              /* -1 = not reported */
    int8_t codec, codec_variant;    /* -1 = not reported */
    int8_t lut;                     /* always 0 for Canon */
    bool lut_enabled;               /* always false for Canon */
    uint8_t tools;                  /* always 0 for Canon */
    uint8_t overlay_bits;           /* retained; default CAM_OVL_STATUS */
    bool have_overlays;
    int8_t guide_style;
    int8_t guide_opacity;
    int8_t safe_area;
    int8_t grid;

    uint8_t transport_mode;         /* 0 idle/preview, 2 recording */
    int8_t transport_speed;
    uint8_t transport_flags;
    int8_t slot_medium[2];          /* always -1 for Canon */
    int32_t slot_remaining[3];      /* seconds of recording left on card 1 and 2 (the card movies go to); -1 = not known */
    int8_t card_movie;              /* the card movies go to: 0 card 1 (CFexpress), 1 card 2 (SD); -1 = not reported */
    int32_t recordable;             /* recording time left on that card, seconds (also while it is not reported); -1 */
    uint8_t cards;                  /* the cards the camera offers for movies: bit 0 card 1, bit 1 card 2 */

    bool have_tc;                   /* always false for Canon */
    uint8_t tc[4];
    uint8_t tc_source;

    /* Canon: values as the camera names them, shown as they are */
    char tv_str[12];                /* shutter, e.g. "1/50", or 0"5 for half a second; "" = not reported */
    /* The shutter speeds the camera takes now, as it names them, in its order (slower to faster) */
    int8_t tv_n;
    char tvs[CAM_TVS_MAX][8];
    char av_str[8];                 /* aperture, e.g. "f2.8" */
    char iso_str[8];                /* "800", or "auto" */
    char wb_label[8];               /* a white balance other than a colour temperature ("AWB", "DAY", ...);
                                       "" while it is a colour temperature (wb_kelvin) */
    char wb_mode[20];               /* the white balance as the camera names it: "auto", "daylight", "colortemp" ... */
    char battery[8];                /* "85%", or a level such as "HALF"; "" = not reported */
    char notice[48];                /* the last message for the user, e.g. a command the camera refused */
    /* Shooting mode as Canon writes it ("M", "Av", "Tv", "P", "Fv", "C1", "A+" ...; "" = not reported), and the
       modes the camera takes now, written the same way */
    char mode[6];
    int8_t mode_n;
    char modes[CAM_MODES_MAX][6];
    /* Exposure compensation as shown ("+1 1/3", "-2/3", "0"; "" = not reported), and of the values the camera
       takes now their number and the camera's own (-1 = none of them); ev_n < 2: it takes no change now */
    char ev[8];
    int8_t ev_n, ev_i;
    /* White balance shift: [0] blue (-) .. amber (+), [1] magenta (-) .. green (+), within the camera's range */
    bool have_wb_shift;
    int8_t wb_shift[2];
    int8_t wb_shift_min, wb_shift_max;
    /* Live view magnification (times: 1, 6, 15; 0 = not reported) and the ones the camera takes now */
    int8_t lv_zoom;
    int8_t lv_zoom_n;
    int8_t lv_zooms[4];
    cam_rec_t rec;                  /* the recording settings (RECORD menu) */
} cam_state_t;

/* Call before cam_wifi_start() */
void cam_init(void);

/* Copy of the current state */
void cam_get(cam_state_t *out);

/* Bits for everything that changed since the last call */
uint32_t cam_take_changes(void);

/* Called (from any task) whenever something changed */
void cam_set_change_callback(void (*cb)(void));

/* ---- Used by the Wi-Fi link ---- */
void cam_set_link(cam_link_t link, const char *status);
/* The link waits after a problem, at that setup step */
void cam_set_link_problem(cam_step_t step, const char *status);
void cam_set_name(const char *name);
/* Forgets all camera-reported values (call at connect and disconnect) */
void cam_reset_values(void);
/* Raises change flags (CAM_CH_*) for what the link keeps itself, and tells the UI */
void cam_raise(uint32_t bits);

/* Settings the camera reports as one of a list of values (CCAPI "value" and "ability") */
typedef enum {
    CAM_SETTING_TV,
    CAM_SETTING_AV,
    CAM_SETTING_ISO,
    CAM_SETTING_WB,
    CAM_SETTING_MODE,               /* "shootingmode" */
    CAM_SETTING_EXPOSURE,           /* "exposure": exposure compensation */
    CAM_SETTING_COUNT,
} cam_setting_t;
/* The camera's value of a setting and, when n >= 0, the n values it takes now (none: it can't be changed now) */
void cam_handle_setting(cam_setting_t setting, const char *value, const char *const *choices, int n);
/* The colour temperature setting in Kelvin; number: the camera writes it as a JSON number, not a string */
void cam_handle_kelvin(int kelvin, bool number);
/* A recording setting the camera reported, by its CCAPI name ("movieformat", "moviequality", "picturestyle",
   "hdr", "highframerate", "moviecropping", "soundrecording"), with n >= 0 the values it takes now; false if
   it is none of these */
bool cam_handle_rec(const char *name, const char *value, const char *const *choices, int n);
/* The sharpness of a picture style (from its settings, picturestyle_<style>) */
void cam_handle_sharpness(const char *style, int strength, int min, int max);
/* Battery level: a percentage ("85") or a name ("full", "half", ...) */
void cam_handle_battery(const char *level);
void cam_handle_recording(bool recording);
/* White balance shift (blue/amber, magenta/green) and, with max > min, the range the camera takes */
void cam_handle_wb_shift(int ba, int mg, int min, int max);
/* The card movies go to ("card1", "card2") and, with n >= 0, the cards the camera offers for them */
void cam_handle_card(const char *card, const char *const *choices, int n);
/* The cards in the camera ("card1", "card2"), all of them */
void cam_handle_cards(const char *const *names, int n);
/* Recording time left on the card movies go to, in seconds */
void cam_handle_recordable(int seconds);
/* Live view magnification ("1", "6", "15") and, with n >= 0, those the camera takes now */
void cam_handle_lv_zoom(const char *value, const char *const *choices, int n);

/* ---- Commands ---- */
/* The RECORD menu: a value by its index in cam_rec_t's lists, and the switches */
void cam_set_movie_format(int i);
void cam_set_movie_quality(int i);
void cam_set_picture_style(int i);
void cam_step_sharpness(int steps);         /* of the picture style in use */
void cam_set_switch(cam_switch_id_t sw, bool on);
void cam_set_iso(int32_t iso);
/* Steps through the values of a setting the camera takes now, in its order (shutter: slower to faster, ISO: AUTO,
   then up) */
void cam_step_choice(cam_setting_t s, int steps);
/* A value of a setting by the camera's name for it ("auto", "daylight", "colortemp" ...); false if the camera
   does not take it now */
bool cam_set_choice(cam_setting_t s, const char *name);
/* The next live view magnification the camera takes (after the largest, back to 1) */
void cam_step_lv_zoom(void);
/* The shooting mode by its index in cam_state_t's modes */
void cam_set_mode(int i);
/* Exposure compensation: steps through the values the camera takes, or one of them by its index (slider) */
void cam_step_exposure(int steps);
void cam_set_exposure_index(int i);
/* White balance shift: axis 0 blue/amber, 1 magenta/green, steps towards amber or green (+) */
void cam_step_wb_shift(int axis, int steps);
void cam_set_shutter_angle(int32_t angle100);  /* stub — Canon uses speed */
void cam_set_shutter_speed(int32_t speed);     /* 1/speed second */
void cam_set_project_fps(int16_t fps, bool mrate);
void cam_set_off_speed(bool on, int16_t sensor_fps);
void cam_set_frame_rates(int16_t project_fps, int16_t sensor_fps, int16_t rate_flags);
void cam_set_format(int16_t project_fps, int16_t sensor_fps, int16_t rate_flags,
                    int16_t width, int16_t height, bool windowed);
void cam_set_resolution(int16_t width, int16_t height, bool windowed);
void cam_set_wb(int16_t kelvin, int16_t tint);
void cam_auto_wb(void);
void cam_iris_step(int steps);
void cam_set_iris_norm(int16_t norm);
void cam_set_focus(int16_t focus);
/* Sends the focus travel that did not fit into the command queue yet (call often, from the UI task) */
void cam_focus_flush(void);
void cam_autofocus(void);
void cam_set_ae_mode(int8_t mode);
void cam_record(bool on);
void cam_play(int8_t speed);
void cam_play_loop(bool loop);
void cam_clip_step(bool next);
void cam_live(void);
void cam_set_tc_source(uint8_t source);
void cam_set_codec(int8_t codec, int8_t variant);
void cam_set_dynamic_range(int8_t mode);
uint8_t cam_check_refused(void);
void cam_set_sharpening(int8_t level);
void cam_set_tools(uint8_t tools, uint8_t displays);
void cam_set_overlays(int8_t guide_style, int8_t guide_opacity, int8_t safe_area, int8_t grid);
void cam_set_overlay_enables(uint8_t bits, uint8_t displays);

/* ---- Formatting helpers ---- */
float cam_iris_fnumber(int16_t av);
int16_t cam_iris_av(float fnumber);
void cam_fmt_fps(char *out, size_t size, int16_t fps, bool mrate);
void cam_fmt_shutter(char *out, size_t size, int32_t angle100);
void cam_fmt_shutter_speed(char *out, size_t size, int32_t speed);
/* Seconds of a shutter speed as Canon names it: "1/50", or 0"5 and 1" for half a second and a second; 0 for none
   ("bulb") */
float cam_tv_seconds(const char *v);
void cam_fmt_iris(char *out, size_t size, int16_t av);
void cam_fmt_timecode(char *out, size_t size, const uint8_t tc[4]);
