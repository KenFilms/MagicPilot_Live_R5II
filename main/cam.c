/*
 * Canon camera state and control commands. See cam.h.
 *
 * cam_wifi.c reads the camera's settings and changes and passes them to the cam_handle_* functions. The
 * cam_set_* commands pick the camera's own value nearest to what the UI asks for, from the values the
 * camera reported it takes now, queue the request and update the state at once, so that the UI reacts
 * before the camera confirms. Commands for what only the Blackmagic cameras have (codec, overlays,
 * playback, ...) do nothing.
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "cam.h"
#include "cam_wifi.h"

static const char *TAG = "cam";

#define CHOICES_MAX     64
#define CHOICE_LEN      12
#define FOCUS_STEP      24          /* focus slider travel (of CAM_FOCUS_MAX) per lens drive step: the whole
                                       slider is about 85 medium steps */
#define AF_HOLD_MS      1000        /* half-press held this long for autofocus */
#define FOCUS_QUEUED    2           /* drive steps waiting in the command queue at most: the rest of a drag
                                       follows as they go (cam_focus_flush), and the queue keeps room for the
                                       other commands, REC first */
#define FOCUS_ENDPOINT  "shooting/control/drivefocus"

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static cam_state_t s_st;
static uint32_t s_changes;
static void (*s_change_cb)(void);

/* The values a setting takes now, as the camera names them, and the number each stands for (0 = none) */
typedef struct {
    int n;
    float x[CHOICES_MAX];
    char v[CHOICES_MAX][CHOICE_LEN];
} choices_t;

/* Guarded by s_mux */
static choices_t s_choices[CAM_SETTING_COUNT];
static char s_wb_mode[CHOICE_LEN];          /* the camera's white balance, e.g. "auto" */
static bool s_kelvin_number;                /* the camera writes the colour temperature as a JSON number */
static int s_focus_rest;                    /* focus slider travel not sent as a drive step yet */
static int32_t s_recordable;                /* recording time left on the card movies go to, s; -1 = not reported */

static const char *const SETTING_ENDPOINT[CAM_SETTING_COUNT] = {
    "shooting/settings/tv", "shooting/settings/av", "shooting/settings/iso", "shooting/settings/wb",
    "shooting/settings/shootingmode", "shooting/settings/exposure",
};

/* Raises change flags for cam_take_changes() (call with s_mux held) */
static void changed(uint32_t bits)
{
    s_changes |= bits;
}

/* Tells the UI through the change callback (call without s_mux held) */
static void notify(void)
{
    if (s_change_cb) {
        s_change_cb();
    }
}

/* Raises change flags and tells the UI (call without s_mux held) */
static void update(uint32_t bits)
{
    taskENTER_CRITICAL(&s_mux);
    changed(bits);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_init(void)
{
    taskENTER_CRITICAL(&s_mux);
    memset(&s_st, 0, sizeof(s_st));
    s_st.link = CAM_LINK_DOWN;
    strlcpy(s_st.status, "Starting Wi-Fi", sizeof(s_st.status));
    taskEXIT_CRITICAL(&s_mux);
    cam_reset_values();
}

void cam_get(cam_state_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    *out = s_st;
    taskEXIT_CRITICAL(&s_mux);
}

uint32_t cam_take_changes(void)
{
    taskENTER_CRITICAL(&s_mux);
    const uint32_t c = s_changes;
    s_changes = 0;
    taskEXIT_CRITICAL(&s_mux);
    return c;
}

void cam_set_change_callback(void (*cb)(void))
{
    s_change_cb = cb;
}

void cam_raise(uint32_t bits)
{
    update(bits);
}

static void set_link(cam_link_t link, cam_step_t step, const char *status)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.link = link;
    s_st.step = (uint8_t)step;
    strlcpy(s_st.status, status ? status : "", sizeof(s_st.status));
    changed(CAM_CH_LINK);
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "Link: %s", status ? status : "");
    notify();
}

void cam_set_link(cam_link_t link, const char *status)
{
    set_link(link, CAM_STEP_NONE, status);
}

void cam_set_link_problem(cam_step_t step, const char *status)
{
    set_link(CAM_LINK_IDLE, step, status);
}

void cam_set_name(const char *name)
{
    taskENTER_CRITICAL(&s_mux);
    strlcpy(s_st.name, name ? name : "", sizeof(s_st.name));
    changed(CAM_CH_LINK);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_reset_values(void)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.iso = 0;
    s_st.iso_numbers = -1;
    s_st.shutter_angle = 0;
    s_st.shutter_speed = 0;
    s_st.shutter_speed_mode = true;     /* the Canon reports its shutter as a speed */
    s_st.have_format = false;
    s_st.have_wb = false;
    s_st.wb_kelvin = 0;
    s_st.wb_tint = 0;
    s_st.have_iris = false;
    s_st.have_iris_norm = false;
    s_st.focus = CAM_FOCUS_MAX / 2;
    s_st.ae_mode = -1;
    s_st.dynamic_range = -1;
    s_st.sharpening = -1;
    s_st.codec = s_st.codec_variant = -1;
    s_st.lut = 0;
    s_st.lut_enabled = false;
    s_st.tools = 0;
    s_st.overlay_bits = CAM_OVL_STATUS;
    s_st.have_overlays = false;
    s_st.transport_mode = 0;
    s_st.transport_speed = 0;
    s_st.transport_flags = 0;
    s_st.slot_medium[0] = s_st.slot_medium[1] = -1;
    s_st.slot_remaining[0] = s_st.slot_remaining[1] = s_st.slot_remaining[2] = -1;
    s_st.have_tc = false;
    s_st.tc_source = 0;
    s_st.tv_str[0] = s_st.av_str[0] = s_st.iso_str[0] = s_st.wb_label[0] = s_st.battery[0] = 0;
    s_st.card_movie = -1;
    s_st.cards = 0;
    s_recordable = s_st.recordable = -1;
    s_st.mode[0] = s_st.ev[0] = 0;
    s_st.mode_n = s_st.ev_n = s_st.tv_n = 0;
    s_st.ev_i = -1;
    s_st.have_wb_shift = false;
    s_st.wb_shift[0] = s_st.wb_shift[1] = 0;
    s_st.wb_shift_min = s_st.wb_shift_max = 0;
    s_st.wb_mode[0] = 0;
    s_st.lv_zoom = s_st.lv_zoom_n = 0;
    for (int i = 0; i < CAM_SETTING_COUNT; i++) {
        s_choices[i].n = 0;
    }
    s_wb_mode[0] = 0;
    s_kelvin_number = false;
    s_focus_rest = 0;
    cam_rec_t *r = &s_st.rec;
    memset(r, 0, sizeof(*r));
    r->format = r->quality = r->style = -1;
    memset(r->sharpness, -1, sizeof(r->sharpness));
    for (int i = 0; i < CAM_SW_COUNT; i++) {
        r->sw[i].on = -1;
    }
    changed(CAM_CH_VALUES | CAM_CH_TIMECODE | CAM_CH_TRANSPORT | CAM_CH_MEDIA | CAM_CH_POWER | CAM_CH_FORMAT |
            CAM_CH_FOCUS);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

/* ---- Canon values ---- */

/* The number a value of the setting stands for, to compare with what the UI asks for; 0 if none ("auto") */
static float choice_number(cam_setting_t s, const char *v)
{
    switch (s) {
    case CAM_SETTING_TV:
        return cam_tv_seconds(v);
    case CAM_SETTING_AV:
        return v[0] == 'f' ? strtof(v + 1, NULL) : 0;
    case CAM_SETTING_ISO:
        return strtof(v, NULL);
    default:
        return 0;
    }
}

/* Short name of a white balance for the status bar; "" for a colour temperature (shown in Kelvin) */
static void wb_label(const char *mode, char *out, size_t size)
{
    static const struct {
        const char *mode, *label;
    } names[] = {
        {"auto", "AWB"}, {"awbwhite", "AWB W"}, {"daylight", "DAY"}, {"shade", "SHADE"}, {"cloudy", "CLOUD"},
        {"tungsten", "TUNG"}, {"whitefluorescent", "FLUOR"}, {"flash", "FLASH"},
    };
    if (strstr(mode, "colortemp")) {
        out[0] = 0;
        return;
    }
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (strcmp(mode, names[i].mode) == 0) {
            strlcpy(out, names[i].label, size);
            return;
        }
    }
    size_t n = 0;
    for (; mode[n] && n + 1 < size; n++) {
        out[n] = (char)toupper((unsigned char)mode[n]);
    }
    out[n] = 0;
}

/* A shooting mode as Canon writes it on its screen: "av" as "Av", "c1" as "C1" */
static void mode_label(const char *v, char *out, size_t size)
{
    static const struct {
        const char *v, *label;
    } names[] = {
        {"p", "P"}, {"tv", "Tv"}, {"av", "Av"}, {"m", "M"}, {"fv", "Fv"}, {"bulb", "B"}, {"a+", "A+"},
    };
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (strcmp(v, names[i].v) == 0) {
            strlcpy(out, names[i].label, size);
            return;
        }
    }
    size_t n = 0;
    for (; v[n] && n + 1 < size; n++) {
        out[n] = (char)toupper((unsigned char)v[n]);
    }
    out[n] = 0;
}

/* Exposure compensation as shown: "+0_1/3" as "+1/3", "-1_2/3" as "-1 2/3", "+2.0" as "+2", "+0.0" as "0" */
static void ev_label(const char *v, char *out, size_t size)
{
    const char *frac = strchr(v, '_');
    const char sign = v[0] == '-' ? '-' : '+';
    if (frac) {
        const int whole = abs(atoi(v));
        if (whole == 0) {
            snprintf(out, size, "%c%s", sign, frac + 1);
        } else {
            snprintf(out, size, "%c%d %s", sign, whole, frac + 1);
        }
        return;
    }
    const float x = strtof(v, NULL);
    if (x == 0) {
        strlcpy(out, "0", size);
    } else if (x == (float)(int)x) {
        snprintf(out, size, "%+d", (int)x);
    } else {
        strlcpy(out, v, size);
    }
}

/* Index of the choice v of c, -1 if it is none of them */
static int choice_index(const choices_t *c, const char *v)
{
    for (int i = 0; i < c->n; i++) {
        if (strcmp(c->v[i], v) == 0) {
            return i;
        }
    }
    return -1;
}

/* The iris as a slider position: 0 at the widest aperture the lens takes, CAM_FOCUS_MAX at the narrowest */
static bool iris_norm(const choices_t *c, float f, int16_t *norm)
{
    float lo = INFINITY, hi = 0;
    for (int i = 0; i < c->n; i++) {
        if (c->x[i] > 0) {
            lo = fminf(lo, c->x[i]);
            hi = fmaxf(hi, c->x[i]);
        }
    }
    if (!(hi > lo) || f <= 0) {
        return false;
    }
    const float t = logf(f / lo) / logf(hi / lo);
    *norm = (int16_t)lroundf(fminf(fmaxf(t, 0), 1) * 2048);
    return true;
}

void cam_handle_setting(cam_setting_t s, const char *value, const char *const *choices, int n)
{
    if (s >= CAM_SETTING_COUNT || !value) {
        return;
    }
    /* The list is built here, outside the critical section, which only copies it */
    choices_t *c = n >= 0 ? malloc(sizeof(*c)) : NULL;
    if (c) {
        c->n = 0;
        for (int i = 0; i < n && c->n < CHOICES_MAX; i++) {
            if (strlen(choices[i]) < CHOICE_LEN) {
                strcpy(c->v[c->n], choices[i]);
                c->x[c->n] = choice_number(s, choices[i]);
                c->n++;
            }
        }
    }
    const float x = choice_number(s, value);
    const int16_t av = s == CAM_SETTING_AV && x > 0 ? cam_iris_av(x) : 0;
    /* ISO: how many of the values the camera takes are fixed ones (none: AUTO only, its mode sets ISO) */
    int iso_numbers = 0;
    for (int i = 0; s == CAM_SETTING_ISO && c && i < c->n; i++) {
        iso_numbers += c->x[i] > 0;
    }
    /* Names as shown: the white balance's, the mode's and the modes the camera takes, the exposure compensation */
    char label[8] = "";
    char modes[CAM_MODES_MAX][sizeof(s_st.modes[0])] = {{0}};
    int mode_n = 0;
    if (s == CAM_SETTING_WB) {
        wb_label(value, label, sizeof(s_st.wb_label));
    } else if (s == CAM_SETTING_MODE) {
        mode_label(value, label, sizeof(s_st.mode));
        for (; c && mode_n < c->n && mode_n < CAM_MODES_MAX; mode_n++) {
            mode_label(c->v[mode_n], modes[mode_n], sizeof(modes[0]));
        }
    } else if (s == CAM_SETTING_EXPOSURE) {
        ev_label(value, label, sizeof(s_st.ev));
    }

    taskENTER_CRITICAL(&s_mux);
    if (c) {
        s_choices[s] = *c;
    }
    switch (s) {
    case CAM_SETTING_MODE:
        strlcpy(s_st.mode, label, sizeof(s_st.mode));
        if (c) {
            /* Index for index the camera's values (s_choices), which cam_set_mode() sends */
            memcpy(s_st.modes, modes, sizeof(modes));
            s_st.mode_n = (int8_t)mode_n;
        }
        break;
    case CAM_SETTING_EXPOSURE:
        strlcpy(s_st.ev, label, sizeof(s_st.ev));
        s_st.ev_n = (int8_t)s_choices[s].n;
        s_st.ev_i = (int8_t)choice_index(&s_choices[s], value);
        break;
    case CAM_SETTING_TV:
        strlcpy(s_st.tv_str, value, sizeof(s_st.tv_str));
        s_st.shutter_speed = x > 0 ? (int32_t)lroundf(1.0f / x) : 0;
        s_st.shutter_speed_mode = true;
        if (c) {
            /* The speeds the camera takes now, for the shutter panel's buttons */
            int n = 0;
            for (int i = 0; i < c->n && n < CAM_TVS_MAX; i++) {
                if (strlen(c->v[i]) < sizeof(s_st.tvs[0])) {
                    strcpy(s_st.tvs[n++], c->v[i]);
                }
            }
            s_st.tv_n = (int8_t)n;
        }
        break;
    case CAM_SETTING_AV:
        strlcpy(s_st.av_str, x > 0 ? value : "", sizeof(s_st.av_str));     /* "f0.0": the lens reports none */
        s_st.have_iris = x > 0;
        s_st.iris_av = av;
        s_st.have_iris_norm = iris_norm(&s_choices[s], x, &s_st.iris_norm);
        break;
    case CAM_SETTING_ISO:
        strlcpy(s_st.iso_str, value, sizeof(s_st.iso_str));
        s_st.iso = (int32_t)x;
        if (c) {
            s_st.iso_numbers = (int8_t)iso_numbers;
        }
        break;
    case CAM_SETTING_WB:
        strlcpy(s_wb_mode, value, sizeof(s_wb_mode));
        strlcpy(s_st.wb_mode, value, sizeof(s_st.wb_mode));
        strlcpy(s_st.wb_label, label, sizeof(s_st.wb_label));
        s_st.have_wb = true;
        break;
    default:
        break;
    }
    changed(CAM_CH_VALUES);
    taskEXIT_CRITICAL(&s_mux);
    if (s == CAM_SETTING_ISO && c) {
        /* What the camera takes for ISO now, logged when it or the mode changes */
        static char last[CHOICE_LEN], last_mode[sizeof(s_st.mode)];
        static int last_n = -1;
        char mode[sizeof(s_st.mode)];
        taskENTER_CRITICAL(&s_mux);
        strlcpy(mode, s_st.mode, sizeof(mode));
        taskEXIT_CRITICAL(&s_mux);
        if (iso_numbers != last_n || strcmp(value, last) != 0 || strcmp(mode, last_mode) != 0) {
            ESP_LOGI(TAG, "ISO %s in mode %s: the camera takes %d fixed values%s", value, mode[0] ? mode : "?",
                     iso_numbers, iso_numbers ? "" : " (AUTO only)");
            strlcpy(last, value, sizeof(last));
            strlcpy(last_mode, mode, sizeof(last_mode));
            last_n = iso_numbers;
        }
    }
    free(c);
    notify();
}

void cam_handle_kelvin(int kelvin, bool number)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.wb_kelvin = (int16_t)kelvin;
    s_st.have_wb = true;
    s_kelvin_number = number;
    changed(CAM_CH_VALUES);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

/* ---- Recording settings (RECORD menu) ---- */

static const char *const QUALITY_COMPS[] = {"intra", "longgop", "raw"};
static const char *const QUALITY_TIERS[] = {"standard", "light", "high"};

/* The switches: their CCAPI name, and the values for on and off */
static const char *const SWITCHES[CAM_SW_COUNT][3] = {
    {"hdr", "pq", "off"},
    {"highframerate", "enable", "disable"},
    {"moviecropping", "enable", "disable"},
    {"soundrecording", "enable", "disable"},
};

/* A movie quality as the camera names it, e.g. 4096x2160_2400_longgop_standard_fine, 8192x4320_5000_raw_light */
static void quality_id(const cam_quality_t *q, char *out, size_t size)
{
    snprintf(out, size, "%dx%d_%d_%s_%s%s", q->w, q->h, q->rate, QUALITY_COMPS[q->comp], QUALITY_TIERS[q->tier],
             q->fine ? "_fine" : "");
}

/* Index of v in a list of n names, -1 if none */
static int word_index(const char *const *names, int n, const char *v)
{
    for (int i = 0; i < n; i++) {
        if (strcmp(names[i], v) == 0) {
            return i;
        }
    }
    return -1;
}

/* A movie quality value into q; false for one of another form (only those written back exactly are taken) */
static bool parse_quality(const char *v, cam_quality_t *q)
{
    int w, h, rate;
    char comp[12], tier[12], extra[8] = "";
    if (sscanf(v, "%dx%d_%d_%11[a-z]_%11[a-z]_%7[a-z]", &w, &h, &rate, comp, tier, extra) < 5) {
        return false;
    }
    const int c = word_index(QUALITY_COMPS, 3, comp), t = word_index(QUALITY_TIERS, 3, tier);
    if (c < 0 || t < 0) {
        return false;
    }
    *q = (cam_quality_t){.w = (int16_t)w, .h = (int16_t)h, .rate = (int16_t)rate, .comp = (int8_t)c, .tier = (int8_t)t,
                         .fine = strcmp(extra, "fine") == 0};
    char back[40];
    quality_id(q, back, sizeof(back));
    return strcmp(back, v) == 0;
}

static bool same_quality(const cam_quality_t *a, const cam_quality_t *b)
{
    return a->w == b->w && a->h == b->h && a->rate == b->rate && a->comp == b->comp && a->tier == b->tier &&
           a->fine == b->fine;
}

/* Index of v among n names of size len each, -1 if none */
static int name_index(const char *names, size_t len, int n, const char *v)
{
    for (int i = 0; i < n; i++) {
        if (strcmp(names + i * len, v) == 0) {
            return i;
        }
    }
    return -1;
}

bool cam_handle_rec(const char *name, const char *value, const char *const *choices, int n)
{
    cam_rec_t *r = &s_st.rec;
    for (int s = 0; s < CAM_SW_COUNT; s++) {
        if (strcmp(name, SWITCHES[s][0]) == 0) {
            taskENTER_CRITICAL(&s_mux);
            r->sw[s].on = strcmp(value, SWITCHES[s][1]) == 0 ? 1 : (strcmp(value, SWITCHES[s][2]) == 0 ? 0 : -1);
            if (n >= 0) {
                r->sw[s].settable = n >= 2;
            }
            changed(CAM_CH_FORMAT);
            taskEXIT_CRITICAL(&s_mux);
            notify();
            return true;
        }
    }
    if (strcmp(name, "movieformat") == 0) {
        char list[CAM_FORMATS_MAX][sizeof(r->formats[0])] = {{0}};
        int k = 0;
        for (int i = 0; i < n && k < CAM_FORMATS_MAX; i++) {
            if (strlen(choices[i]) < sizeof(list[0])) {
                strcpy(list[k++], choices[i]);
            }
        }
        taskENTER_CRITICAL(&s_mux);
        if (n >= 0) {
            memcpy(r->formats, list, sizeof(list));
            r->format_n = (int8_t)k;
        }
        r->format = (int8_t)name_index(r->formats[0], sizeof(r->formats[0]), r->format_n, value);
        changed(CAM_CH_FORMAT);
        taskEXIT_CRITICAL(&s_mux);
    } else if (strcmp(name, "moviequality") == 0) {
        cam_quality_t list[CAM_QUALITIES_MAX], now;
        int k = 0;
        for (int i = 0; i < n && k < CAM_QUALITIES_MAX; i++) {
            if (parse_quality(choices[i], &list[k])) {
                k++;
            } else {
                ESP_LOGW(TAG, "Movie quality of an unknown form: %s", choices[i]);
            }
        }
        const bool known = parse_quality(value, &now);
        taskENTER_CRITICAL(&s_mux);
        if (n >= 0) {
            memcpy(r->qualities, list, sizeof(list[0]) * k);
            r->quality_n = (int8_t)k;
        }
        r->quality = -1;
        for (int i = 0; known && i < r->quality_n; i++) {
            if (same_quality(&r->qualities[i], &now)) {
                r->quality = (int8_t)i;
            }
        }
        /* Its frame rate is the camera's: 2400 is 24 fps, 2398 23.98 (the M-rate of 24) */
        if (known) {
            s_st.file_fps = s_st.sensor_fps = (int16_t)((now.rate + 50) / 100);
            s_st.format_flags = now.rate % 100 ? CAM_FMT_FILE_MRATE | CAM_FMT_SENSOR_MRATE : 0;
            s_st.width = now.w;
            s_st.height = now.h;
            s_st.have_format = true;
        }
        changed(CAM_CH_VALUES | CAM_CH_FORMAT);
        taskEXIT_CRITICAL(&s_mux);
    } else if (strcmp(name, "picturestyle") == 0) {
        char list[CAM_STYLES_MAX][sizeof(r->styles[0])] = {{0}};
        int k = 0;
        for (int i = 0; i < n && k < CAM_STYLES_MAX; i++) {
            if (strlen(choices[i]) < sizeof(list[0])) {
                strcpy(list[k++], choices[i]);
            }
        }
        taskENTER_CRITICAL(&s_mux);
        if (n >= 0 && (k != r->style_n || memcmp(r->styles, list, sizeof(list[0]) * k) != 0)) {
            memcpy(r->styles, list, sizeof(list));
            r->style_n = (int8_t)k;
            memset(r->sharpness, -1, sizeof(r->sharpness));
        }
        r->style = (int8_t)name_index(r->styles[0], sizeof(r->styles[0]), r->style_n, value);
        changed(CAM_CH_FORMAT);
        taskEXIT_CRITICAL(&s_mux);
    } else {
        return false;
    }
    notify();
    return true;
}

void cam_handle_sharpness(const char *style, int strength, int min, int max)
{
    cam_rec_t *r = &s_st.rec;
    taskENTER_CRITICAL(&s_mux);
    const int i = name_index(r->styles[0], sizeof(r->styles[0]), r->style_n, style);
    if (i >= 0) {
        r->sharpness[i] = (int8_t)strength;
        if (max > min) {
            r->sharpness_min = (int8_t)min;
            r->sharpness_max = (int8_t)max;
        }
        changed(CAM_CH_FORMAT);
    }
    taskEXIT_CRITICAL(&s_mux);
    if (i >= 0) {
        notify();
    }
}

void cam_handle_battery(const char *level)
{
    static const struct {
        const char *level, *text;
    } names[] = {
        {"full", "FULL"}, {"high", "HIGH"}, {"half", "HALF"}, {"quarter", "1/4"}, {"low", "LOW"},
        {"charge", "CHG"}, {"chargestop", "CHG"}, {"chargecomp", "FULL"}, {"unknown", ""}, {"none", ""},
    };
    char text[sizeof(s_st.battery)] = "";
    if (isdigit((unsigned char)level[0])) {
        snprintf(text, sizeof(text), "%d%%", atoi(level));
    } else {
        for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
            if (strcmp(level, names[i].level) == 0) {
                strlcpy(text, names[i].text, sizeof(text));
            }
        }
    }
    taskENTER_CRITICAL(&s_mux);
    strlcpy(s_st.battery, text, sizeof(s_st.battery));
    changed(CAM_CH_POWER);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_handle_recording(bool recording)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.transport_mode = recording ? 2 : 0;
    changed(CAM_CH_TRANSPORT);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_handle_wb_shift(int ba, int mg, int min, int max)
{
    taskENTER_CRITICAL(&s_mux);
    s_st.wb_shift[0] = (int8_t)ba;
    s_st.wb_shift[1] = (int8_t)mg;
    if (max > min) {
        s_st.wb_shift_min = (int8_t)min;
        s_st.wb_shift_max = (int8_t)max;
    }
    s_st.have_wb_shift = true;
    changed(CAM_CH_VALUES);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

/* The card "card1" or "card2" names: 0 or 1; -1 for anything else */
static int card_index(const char *v)
{
    return strcmp(v, "card1") == 0 ? 0 : (strcmp(v, "card2") == 0 ? 1 : -1);
}

/* The recording time left belongs to the card movies go to; the other card's is not known (call with s_mux held) */
static void place_recordable(void)
{
    for (int i = 0; i < CAM_CARDS; i++) {
        s_st.slot_remaining[i] = i == s_st.card_movie ? s_recordable : -1;
    }
    s_st.recordable = s_recordable;
    changed(CAM_CH_MEDIA);
}

void cam_handle_card(const char *card, const char *const *choices, int n)
{
    uint8_t cards = 0;
    for (int i = 0; i < n; i++) {
        const int k = card_index(choices[i]);
        if (k >= 0) {
            cards |= (uint8_t)(1u << k);
        }
    }
    const int i = card_index(card);
    taskENTER_CRITICAL(&s_mux);
    s_st.card_movie = (int8_t)i;
    /* No values offered (while recording, say) leaves the cards as they were */
    if (n > 0) {
        s_st.cards = cards;
    }
    if (i >= 0) {
        s_st.cards |= (uint8_t)(1u << i);
    }
    place_recordable();
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_handle_cards(const char *const *names, int n)
{
    uint8_t cards = 0;
    for (int i = 0; i < n; i++) {
        const int k = card_index(names[i]);
        if (k >= 0) {
            cards |= (uint8_t)(1u << k);
        }
    }
    taskENTER_CRITICAL(&s_mux);
    s_st.cards = cards;
    place_recordable();
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

void cam_handle_recordable(int seconds)
{
    taskENTER_CRITICAL(&s_mux);
    s_recordable = seconds;
    place_recordable();
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

/* The magnifier steps to 6x at most: the camera's 15x is left out */
#define LV_ZOOM_MAX 6

void cam_handle_lv_zoom(const char *value, const char *const *choices, int n)
{
    int8_t list[sizeof(s_st.lv_zooms)] = {0};
    int k = 0;
    for (int i = 0; i < n && k < (int)sizeof(list); i++) {
        const int z = atoi(choices[i]);
        if (z > 0 && z <= LV_ZOOM_MAX) {
            list[k++] = (int8_t)z;
        }
    }
    const int z = atoi(value);
    taskENTER_CRITICAL(&s_mux);
    s_st.lv_zoom = (int8_t)(z > 0 && z < 100 ? z : 0);
    if (n >= 0) {
        memcpy(s_st.lv_zooms, list, sizeof(list));
        s_st.lv_zoom_n = (int8_t)k;
    }
    changed(CAM_CH_VALUES);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

/* ---- Commands ---- */

/* {"value":"<v>"}, with v's quotes escaped (Canon writes half a second as 0"5) */
static void value_body(char *out, size_t size, const char *v)
{
    size_t n = strlcpy(out, "{\"value\":\"", size);
    for (; *v && n + 4 < size; v++) {
        if (*v == '"' || *v == '\\') {
            out[n++] = '\\';
        }
        out[n++] = *v;
    }
    strlcpy(out + n, "\"}", size - n);
}

/* Sends the value v of a setting and takes it as the camera's until the camera reports otherwise */
static void send_choice(cam_setting_t s, const char *v)
{
    char body[48];
    value_body(body, sizeof(body), v);
    if (cam_wifi_put(SETTING_ENDPOINT[s], body)) {
        cam_handle_setting(s, v, NULL, -1);
    }
}

/* The value of a setting nearest to x (by ratio) into out; false if the camera reported none */
static bool nearest_choice(cam_setting_t s, float x, char out[CHOICE_LEN])
{
    int best = -1;
    float best_d = INFINITY;
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[s];
    for (int i = 0; i < c->n; i++) {
        if (c->x[i] > 0 && x > 0) {
            const float d = fabsf(logf(c->x[i] / x));
            if (d < best_d) {
                best_d = d;
                best = i;
            }
        }
    }
    if (best >= 0) {
        strlcpy(out, c->v[best], CHOICE_LEN);
    }
    taskEXIT_CRITICAL(&s_mux);
    return best >= 0;
}

/* The value of a setting with name in it (part of it, if part) into out; false if the camera reported none */
static bool find_choice(cam_setting_t s, const char *name, bool part, char out[CHOICE_LEN])
{
    bool found = false;
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[s];
    for (int i = 0; i < c->n && !found; i++) {
        if (part ? strstr(c->v[i], name) != NULL : strcmp(c->v[i], name) == 0) {
            strlcpy(out, c->v[i], CHOICE_LEN);
            found = true;
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    return found;
}

/* Sends value (a name the camera gave) for a recording setting; true if it was queued */
static bool send_rec(const char *setting, const char *value)
{
    char endpoint[48], body[48];
    snprintf(endpoint, sizeof(endpoint), "shooting/settings/%s", setting);
    value_body(body, sizeof(body), value);
    return cam_wifi_put(endpoint, body);
}

void cam_set_movie_format(int i)
{
    cam_rec_t *r = &s_st.rec;
    char v[sizeof(r->formats[0])] = "";
    taskENTER_CRITICAL(&s_mux);
    if (i >= 0 && i < r->format_n) {
        strlcpy(v, r->formats[i], sizeof(v));
    }
    taskEXIT_CRITICAL(&s_mux);
    if (v[0] && send_rec("movieformat", v)) {
        taskENTER_CRITICAL(&s_mux);
        r->format = (int8_t)i;
        taskEXIT_CRITICAL(&s_mux);
        update(CAM_CH_FORMAT);
    }
}

void cam_set_movie_quality(int i)
{
    cam_rec_t *r = &s_st.rec;
    char v[40] = "";
    taskENTER_CRITICAL(&s_mux);
    if (i >= 0 && i < r->quality_n) {
        quality_id(&r->qualities[i], v, sizeof(v));
    }
    taskEXIT_CRITICAL(&s_mux);
    if (v[0] && send_rec("moviequality", v)) {
        taskENTER_CRITICAL(&s_mux);
        r->quality = (int8_t)i;
        taskEXIT_CRITICAL(&s_mux);
        update(CAM_CH_FORMAT);
    }
}

void cam_set_picture_style(int i)
{
    cam_rec_t *r = &s_st.rec;
    char v[sizeof(r->styles[0])] = "";
    taskENTER_CRITICAL(&s_mux);
    if (i >= 0 && i < r->style_n) {
        strlcpy(v, r->styles[i], sizeof(v));
    }
    taskEXIT_CRITICAL(&s_mux);
    if (v[0] && send_rec("picturestyle", v)) {
        taskENTER_CRITICAL(&s_mux);
        r->style = (int8_t)i;
        taskEXIT_CRITICAL(&s_mux);
        update(CAM_CH_FORMAT);
    }
}

void cam_step_sharpness(int steps)
{
    cam_rec_t *r = &s_st.rec;
    char style[sizeof(r->styles[0])] = "";
    int to = -1;
    taskENTER_CRITICAL(&s_mux);
    if (r->style >= 0 && r->sharpness[r->style] >= 0) {
        strlcpy(style, r->styles[r->style], sizeof(style));
        to = r->sharpness[r->style] + steps;
        to = to < r->sharpness_min ? r->sharpness_min : (to > r->sharpness_max ? r->sharpness_max : to);
    }
    taskEXIT_CRITICAL(&s_mux);
    if (to >= 0 && cam_wifi_put_sharpness(style, to)) {
        cam_handle_sharpness(style, to, r->sharpness_min, r->sharpness_max);
    }
}

void cam_set_switch(cam_switch_id_t sw, bool on)
{
    if (sw >= CAM_SW_COUNT || !s_st.rec.sw[sw].settable) {
        return;
    }
    if (send_rec(SWITCHES[sw][0], SWITCHES[sw][on ? 1 : 2])) {
        taskENTER_CRITICAL(&s_mux);
        s_st.rec.sw[sw].on = on;
        taskEXIT_CRITICAL(&s_mux);
        update(CAM_CH_FORMAT);
    }
}

void cam_set_iso(int32_t iso)
{
    char v[CHOICE_LEN];
    if (iso > 0 && nearest_choice(CAM_SETTING_ISO, (float)iso, v)) {
        send_choice(CAM_SETTING_ISO, v);
    }
}

void cam_set_shutter_speed(int32_t speed)
{
    char v[CHOICE_LEN];
    if (speed > 0 && nearest_choice(CAM_SETTING_TV, 1.0f / speed, v)) {
        send_choice(CAM_SETTING_TV, v);
    }
}

bool cam_set_choice(cam_setting_t s, const char *name)
{
    char v[CHOICE_LEN];
    if (s >= CAM_SETTING_COUNT || !find_choice(s, name, false, v)) {
        return false;
    }
    send_choice(s, v);
    return true;
}

void cam_step_choice(cam_setting_t s, int steps)
{
    if (s >= CAM_SETTING_COUNT) {
        return;
    }
    char v[CHOICE_LEN] = "";
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[s];
    const char *now = s == CAM_SETTING_TV ? s_st.tv_str : (s == CAM_SETTING_ISO ? s_st.iso_str :
                      (s == CAM_SETTING_AV ? s_st.av_str : ""));
    int at = choice_index(c, now);
    if (at < 0) {
        /* A value the camera does not list (now): from the nearest one it does */
        const float x = choice_number(s, now);
        float best = INFINITY;
        for (int i = 0; i < c->n && x > 0; i++) {
            if (c->x[i] > 0 && fabsf(logf(c->x[i] / x)) < best) {
                best = fabsf(logf(c->x[i] / x));
                at = i;
            }
        }
    }
    if (at >= 0) {
        int to = at + steps;
        to = to < 0 ? 0 : (to >= c->n ? c->n - 1 : to);
        if (to != at || strcmp(c->v[to], now) != 0) {
            strlcpy(v, c->v[to], sizeof(v));
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    if (v[0]) {
        send_choice(s, v);
    }
}

void cam_step_lv_zoom(void)
{
    taskENTER_CRITICAL(&s_mux);
    const int n = s_st.lv_zoom_n;
    int to = n > 0 ? s_st.lv_zooms[0] : 0;
    for (int i = 0; i < n; i++) {
        if (s_st.lv_zooms[i] == s_st.lv_zoom) {
            to = s_st.lv_zooms[(i + 1) % n];
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    if (n < 2) {
        return;
    }
    char v[8];
    snprintf(v, sizeof(v), "%d", to);
    if (send_rec("lvzoom", v)) {
        taskENTER_CRITICAL(&s_mux);
        s_st.lv_zoom = (int8_t)to;
        taskEXIT_CRITICAL(&s_mux);
        update(CAM_CH_VALUES);
    }
}

/* Sends the camera's value i of a setting (its index among the values the camera takes now) */
static void send_index(cam_setting_t s, int i)
{
    char v[CHOICE_LEN] = "";
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[s];
    if (i >= 0 && i < c->n) {
        strlcpy(v, c->v[i], sizeof(v));
    }
    taskEXIT_CRITICAL(&s_mux);
    if (v[0]) {
        send_choice(s, v);
    }
}

void cam_set_mode(int i)
{
    send_index(CAM_SETTING_MODE, i);
}

void cam_set_exposure_index(int i)
{
    send_index(CAM_SETTING_EXPOSURE, i);
}

void cam_step_exposure(int steps)
{
    taskENTER_CRITICAL(&s_mux);
    const int n = s_choices[CAM_SETTING_EXPOSURE].n, at = s_st.ev_i;
    taskEXIT_CRITICAL(&s_mux);
    if (n < 2) {
        return;
    }
    /* From the camera's value, or from the middle (0) if it is none of those it takes */
    int to = (at >= 0 ? at : n / 2) + steps;
    to = to < 0 ? 0 : (to >= n ? n - 1 : to);
    if (to != at) {
        send_index(CAM_SETTING_EXPOSURE, to);
    }
}

void cam_step_wb_shift(int axis, int steps)
{
    if (axis < 0 || axis > 1) {
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    const bool have = s_st.have_wb_shift && s_st.wb_shift_max > s_st.wb_shift_min;
    int v[2] = {s_st.wb_shift[0], s_st.wb_shift[1]};
    const int lo = s_st.wb_shift_min, hi = s_st.wb_shift_max;
    taskEXIT_CRITICAL(&s_mux);
    if (!have) {
        return;
    }
    const int to = v[axis] + steps < lo ? lo : (v[axis] + steps > hi ? hi : v[axis] + steps);
    if (to == v[axis]) {
        return;
    }
    v[axis] = to;
    char body[48];
    snprintf(body, sizeof(body), "{\"value\":{\"ba\":%d,\"mg\":%d}}", v[0], v[1]);
    if (cam_wifi_put("shooting/settings/wbshift", body)) {
        cam_handle_wb_shift(v[0], v[1], 0, 0);
    }
}

void cam_set_shutter_angle(int32_t angle100)
{
    (void)angle100;     /* the Canon's shutter is a speed: the UI uses cam_set_shutter_speed */
}

void cam_iris_step(int steps)
{
    /* The next wider or narrower aperture the lens takes, steps times */
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[CAM_SETTING_AV];
    int at = choice_index(c, s_st.av_str);
    for (int k = 0; k < abs(steps) && at >= 0; k++) {
        int next = -1;
        for (int i = 0; i < c->n; i++) {
            const bool beyond = steps > 0 ? c->x[i] > c->x[at] : (c->x[i] > 0 && c->x[i] < c->x[at]);
            if (beyond && (next < 0 || fabsf(c->x[i] - c->x[at]) < fabsf(c->x[next] - c->x[at]))) {
                next = i;
            }
        }
        if (next < 0) {
            break;
        }
        at = next;
    }
    char v[CHOICE_LEN] = "";
    if (at >= 0) {
        strlcpy(v, c->v[at], sizeof(v));
    }
    const bool same = strcmp(v, s_st.av_str) == 0;
    taskEXIT_CRITICAL(&s_mux);
    if (v[0] && !same) {
        send_choice(CAM_SETTING_AV, v);
    }
}

void cam_set_iris_norm(int16_t norm)
{
    /* Between the widest and the narrowest aperture the lens takes, on a scale of stops */
    float lo = INFINITY, hi = 0;
    taskENTER_CRITICAL(&s_mux);
    const choices_t *c = &s_choices[CAM_SETTING_AV];
    for (int i = 0; i < c->n; i++) {
        if (c->x[i] > 0) {
            lo = fminf(lo, c->x[i]);
            hi = fmaxf(hi, c->x[i]);
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    char v[CHOICE_LEN];
    if (hi > 0 && nearest_choice(CAM_SETTING_AV, lo * powf(hi / lo, norm / 2048.0f), v)) {
        send_choice(CAM_SETTING_AV, v);
    }
}

void cam_set_wb(int16_t kelvin, int16_t tint)
{
    (void)tint;         /* the Canon has no tint, only a white balance shift */
    char mode[CHOICE_LEN];
    if (!find_choice(CAM_SETTING_WB, "colortemp", true, mode)) {
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    const bool switch_mode = strcmp(s_wb_mode, mode) != 0;
    const bool number = s_kelvin_number;
    taskEXIT_CRITICAL(&s_mux);
    if (switch_mode) {
        send_choice(CAM_SETTING_WB, mode);
    }
    /* The camera takes 2500 .. 10000 K in steps of 100 */
    const int k = ((kelvin < 2500 ? 2500 : (kelvin > 10000 ? 10000 : kelvin)) + 50) / 100 * 100;
    char body[32];
    snprintf(body, sizeof(body), number ? "{\"value\":%d}" : "{\"value\":\"%d\"}", k);
    if (cam_wifi_put("shooting/settings/colortemperature", body)) {
        cam_handle_kelvin(k, number);
    }
}

void cam_auto_wb(void)
{
    char mode[CHOICE_LEN];
    if (find_choice(CAM_SETTING_WB, "auto", false, mode)) {
        send_choice(CAM_SETTING_WB, mode);
    }
}

/* Sends the slider travel not sent yet as drive steps, up to FOCUS_QUEUED waiting at a time */
static void focus_send(void)
{
    taskENTER_CRITICAL(&s_mux);
    int rest = s_focus_rest;
    taskEXIT_CRITICAL(&s_mux);
    /* The camera reports no lens position: the lens moves by the slider's travel, in drive steps */
    while (abs(rest) >= FOCUS_STEP && cam_wifi_queued(FOCUS_ENDPOINT) < FOCUS_QUEUED) {
        const bool far = rest > 0;
        if (!cam_wifi_post(FOCUS_ENDPOINT, far ? "{\"value\":\"far2\"}" : "{\"value\":\"near2\"}", 0, NULL)) {
            break;
        }
        rest += far ? -FOCUS_STEP : FOCUS_STEP;
    }
    taskENTER_CRITICAL(&s_mux);
    s_focus_rest = rest;
    taskEXIT_CRITICAL(&s_mux);
}

void cam_set_focus(int16_t focus)
{
    focus = focus < 0 ? 0 : (focus > CAM_FOCUS_MAX ? CAM_FOCUS_MAX : focus);
    taskENTER_CRITICAL(&s_mux);
    s_focus_rest += focus - s_st.focus;
    s_st.focus = focus;
    taskEXIT_CRITICAL(&s_mux);
    focus_send();
    update(CAM_CH_FOCUS);
}

void cam_focus_flush(void)
{
    taskENTER_CRITICAL(&s_mux);
    const bool due = abs(s_focus_rest) >= FOCUS_STEP && s_st.link == CAM_LINK_CONNECTED;
    taskEXIT_CRITICAL(&s_mux);
    if (due) {
        focus_send();
    }
}

void cam_autofocus(void)
{
    /* A half-press of the shutter button runs the camera's autofocus */
    cam_wifi_post("shooting/control/shutterbutton/manual", "{\"action\":\"half_press\",\"af\":true}", 0, NULL);
    cam_wifi_post("shooting/control/shutterbutton/manual", "{\"action\":\"release\",\"af\":true}", AF_HOLD_MS, NULL);
    taskENTER_CRITICAL(&s_mux);
    s_st.focus = CAM_FOCUS_MAX / 2;
    s_focus_rest = 0;
    taskEXIT_CRITICAL(&s_mux);
    update(CAM_CH_FOCUS);
}

/* A message for the user, shown on the Tab5 (CAM_CH_NOTICE) */
static void notice(const char *what, const char *message)
{
    taskENTER_CRITICAL(&s_mux);
    snprintf(s_st.notice, sizeof(s_st.notice), "%s: %s", what, message);
    changed(CAM_CH_NOTICE);
    taskEXIT_CRITICAL(&s_mux);
    notify();
}

static void rec_started(bool ok, const char *message)
{
    if (ok) {
        cam_handle_recording(true);
    } else {
        notice("Recording not started", message);
    }
}

static void rec_stopped(bool ok, const char *message)
{
    if (ok) {
        cam_handle_recording(false);
    } else {
        notice("Recording not stopped", message);
    }
}

void cam_record(bool on)
{
    /* The state follows once the camera has taken it */
    cam_wifi_post("shooting/control/recbutton", on ? "{\"action\":\"start\"}" : "{\"action\":\"stop\"}", 0,
                  on ? rec_started : rec_stopped);
}

/* ---- Blackmagic only: nothing to do on the Canon ---- */

void cam_set_ae_mode(int8_t mode) { (void)mode; }
void cam_set_project_fps(int16_t fps, bool mrate) { (void)fps; (void)mrate; }
void cam_set_off_speed(bool on, int16_t sensor_fps) { (void)on; (void)sensor_fps; }
void cam_set_frame_rates(int16_t project_fps, int16_t sensor_fps, int16_t rate_flags)
{
    (void)project_fps; (void)sensor_fps; (void)rate_flags;
}
void cam_set_format(int16_t project_fps, int16_t sensor_fps, int16_t rate_flags, int16_t width, int16_t height,
                    bool windowed)
{
    (void)project_fps; (void)sensor_fps; (void)rate_flags; (void)width; (void)height; (void)windowed;
}
void cam_set_resolution(int16_t width, int16_t height, bool windowed) { (void)width; (void)height; (void)windowed; }
void cam_play(int8_t speed) { (void)speed; }
void cam_play_loop(bool loop) { (void)loop; }
void cam_clip_step(bool next) { (void)next; }
void cam_live(void) {}
void cam_set_tc_source(uint8_t source) { (void)source; }
void cam_set_codec(int8_t codec, int8_t variant) { (void)codec; (void)variant; }
void cam_set_dynamic_range(int8_t mode) { (void)mode; }
uint8_t cam_check_refused(void) { return 0; }
void cam_set_sharpening(int8_t level) { (void)level; }
void cam_set_tools(uint8_t tools, uint8_t displays) { (void)tools; (void)displays; }
void cam_set_overlays(int8_t guide_style, int8_t guide_opacity, int8_t safe_area, int8_t grid)
{
    (void)guide_style; (void)guide_opacity; (void)safe_area; (void)grid;
}
void cam_set_overlay_enables(uint8_t bits, uint8_t displays) { (void)bits; (void)displays; }
