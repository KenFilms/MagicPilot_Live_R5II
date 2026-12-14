/*
 * Camera UI drawing and layout. See ui_draw.h.
 *
 * View: 1280 x 720 landscape. The status bar (0..TOP_H) and the bottom bar (BOT_Y..720) sit right
 * on the picture, like on the camera's own screen; the status bar keeps no background even while a
 * parameter panel is open. A panel replaces the bottom bar: an optional row of quick values
 * (PRE_Y..ROW_Y) and the control row (ROW_Y..720) with slider, value stepper and toggle, on 25 % and
 * 50 % black. Full screen pages: PIN entry, the settings menu, the camera presets, the Wi-Fi networks and
 * the keyboard for preset names and Wi-Fi passwords. Under everything, over the picture: the Tab5's frame
 * guide, grid and safe area.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include "overlay.h"
#include "esp_log.h"
#include "gfx.h"
#include "fonts.h"
#include "ui_draw.h"

#define W               OV_W
#define H               OV_H
#define TOP_H           72
#define STATUS_Y        TOP_H
#define STATUS_H        64
/* The left column: the name in a box in the corner, then the live view magnification, the LUT badge and the
   digital zoom badge */
#define LUT_Y           (STATUS_Y + 42)             /* top of the LUT badge */
#define ZOOM_Y          (STATUS_Y + 66)             /* top of the digital zoom badge while zoomed */
#define ZOOM_W          96                          /* the digital zoom badge's size: it must end inside the */
#define ZOOM_H          68                          /* status band (live layouts: to STATUS_Y + STATUS_H + 72),
                                                       which ui_draw_status clears, or zooming out leaves it */

/*
 * Controls under the status bar: camera-like over the live picture, or bigger and easier to press
 * without it (remote only), with the focus slider on a row of its own. s scales the controls, and
 * their fonts go one size up; the live layout is s = 1.
 */
typedef struct {
    float s;
    const gfx_font_t *f13, *f15, *f20, *f26, *f32;  /* the live layout's fonts at this size */
    int mon_x, mon_x1, mon_y, mon_w, mon_h, mon_gap;    /* on/off buttons under the status bar: mon_w
                                                           wide, or (mon_w 0) fitted to their labels up to mon_x1 */
    int toast_y, status_h;                          /* message under those buttons; band with both and the
                                                       live view magnification under them */
    int clear_y;                                    /* top of everything at the bottom */
    int bot_y, label_y;                             /* bottom bar, baseline of the labels above it */
    int fmt_x, fmt_y, fmt_h, fmt_w;                 /* recording format: box, its fonts and baselines */
    const gfx_font_t *fmt_small, *fmt_big;
    int fmt_y1, fmt_y2, fmt_y3;
    int preset_x, preset_y, preset_w;
    int rec_cx, rec_cy, slot_x, slot_dy, slot_w;    /* card slots: a row each, slot_dy apart */
    int focus_x0, focus_x1, focus_y, focus_h, focus_label_y, focus_top, focus_bottom;
    int af_x, af_y, af_w, af_h;
    int play_x, play_y, play_w, play_h;             /* play clip, right of the record button */
    int pre_y, row_y, row_cy;                       /* panels: presets row, value row and its centre */
} layout_t;

/* Without the live picture the on/off buttons share the row's width equally: 22 .. 1258, 10 apart */
#define MON_W_REMOTE    ((1258 - 22 - (MON_COUNT - 1) * 10) / MON_COUNT)

static const layout_t LAYOUT_LIVE = {
    1.0f, &font_13b, &font_15b, &font_20s, &font_26s, &font_32s,
    100, 1084, STATUS_Y + 10, 0, 48, 6,
    STATUS_Y + STATUS_H + 6, STATUS_H + 72,
    580,
    612, 642,
    16, 650, 56, 234, &font_13b, &font_20s, 15, 34, 49,
    264, 650, 234,
    559, 667, 694, 28, 167,
    877, 1160, 652, 34, 642, 602, 720,
    1176, 634, 88, 66,
    614, 634, 66, 66,
    580, 644, 684,
};

static const layout_t LAYOUT_REMOTE = {
    1.3f, &font_15b, &font_20s, &font_26s, &font_32s, &font_46s,
    22, 0, 150, MON_W_REMOTE, 70, 10,
    232, 222,
    396,
    584, 600,
    16, 610, 88, 360, &font_20s, &font_32s, 24, 58, 80,
    400, 610, 360,
    835, 646, 1050, 36, 214,
    16, 1076, 432, 60, 420, 400, 540,
    1096, 410, 168, 112,
    907, 603, 86, 86,
    440, 560, 640,
};

/* The simple view over the picture: no recording format, the bottom bar as big as without the picture and
   spread over the whole width, the focus slider in it. Panels keep the live layout */
static const layout_t LAYOUT_LIVE_SIMPLE = {
    1.3f, &font_15b, &font_20s, &font_26s, &font_32s, &font_46s,
    100, 1084, STATUS_Y + 10, 0, 48, 6,
    STATUS_Y + STATUS_H + 6, STATUS_H + 72,
    580,
    584, 600,
    210, 650, 56, 120, &font_13b, &font_20s, 15, 34, 49,
    16, 610, 195,
    284, 646, 458, 36, 214,
    712, 1114, 620, 44, 600, 590, 720,
    1154, 610, 110, 86,
    356, 603, 86, 86,
    580, 644, 684,
};

/* The simple view without live view: no recording format, the record button in the middle */
static const layout_t LAYOUT_REMOTE_SIMPLE = {
    1.3f, &font_15b, &font_20s, &font_26s, &font_32s, &font_46s,
    22, 0, 150, MON_W_REMOTE, 70, 10,
    232, 222,
    396,
    584, 600,
    280, 610, 88, 160, &font_20s, &font_32s, 24, 58, 80,
    362, 610, 195,
    640, 646, 838, 36, 214,
    16, 1076, 432, 60, 420, 400, 540,
    1096, 410, 168, 112,
    712, 603, 86, 86,
    440, 560, 640,
};

static const layout_t *L = &LAYOUT_LIVE;

#define SHADE_A         128         /* 50 % black: the compositor's fast path */
#define PRESET_A        64          /* 25 % black: also a fast path */

#define C_WHITE         0xFFFFFF
#define C_LABEL         0xD3D7DC
#define C_DIM           0x8A8F96
#define C_BLUE          0x0A86DE
#define C_LINK_BLUE     0x2E9BFF    /* the link symbol while connected */
#define C_RED           0xEC3520
#define C_NAVY          0x152238
#define C_PAGE_BG       0x1C2942
#define C_CELL          0x33446A
#define C_CYAN          0x2AAEE6
/* Presets page, in MagicPilot_Remote's colours */
#define C_BAR           0x101010
#define C_GREY          0x848484
#define C_GREEN         0x00FC00
#define C_CONNECT       0x18518C
#define C_ORANGE        0xFFA600    /* MagicPilot_Remote's selected value cell: what is selected or on */
#define C_ORANGE_DIM    0xA87800    /* the focus slider up to its marker */
#define C_DARK_GREY     0x404040
#define C_VIOLET        0x8A2BE2    /* the view button in the advanced view */

/* The fingerprints of the screen as drawn (gfx_hash_start), valid while nothing but ui_draw_all() and
   ui_draw_changed() has drawn since */
static uint64_t s_tiles[GFX_TILES];
static bool s_tiles_valid;

/* The parts drawn on their own change the screen without new fingerprints */
static void tiles_stale(void)
{
    s_tiles_valid = false;
}

/* ---- The Tab5's frame guides, grid and safe area over the picture ---- */

static const ui_model_t *s_guides_model;    /* the model the guides are drawn for (use_layout) */

#define GUIDE_AREAS_MAX 16              /* rectangles of one set of guides: up to 4 + 6 + 4 */

/* A guide's rectangle as ui_draw_guides_changed() collects it: area and what is drawn there */
typedef struct {
    int x, y, w, h;
    uint32_t rgb;
    uint8_t a;
} guide_area_t;

static guide_area_t *s_areas;                /* collecting the guides' areas instead of drawing them, if not NULL */
static int s_area_n, s_area_max;

/* A rectangle of a guide: drawn, or collected */
static void guide_fill(int x, int y, int w, int h, uint32_t rgb, uint8_t a)
{
    if (!s_areas) {
        gfx_fill(x, y, w, h, rgb, a);
    } else if (s_area_n < s_area_max) {
        s_areas[s_area_n] = (guide_area_t){x, y, w, h, rgb, a};
    }
    if (s_areas) {
        s_area_n++;                         /* counts past s_area_max: too many to collect */
    }
}

/* The safe area's frame: drawn, or collected as the strips along its edges that the outline covers */
static void guide_frame(int x, int y, int w, int h)
{
    if (!s_areas) {
        gfx_rrect_stroke(x, y, w, h, 0, 2, C_WHITE, 170);
        return;
    }
    const int e = 4;                        /* the line (2) and its anti-aliasing */
    guide_fill(x, y, w, e, C_WHITE, 170);
    guide_fill(x, y + h - e, w, e, C_WHITE, 170);
    guide_fill(x, y + e, e, h - 2 * e, C_WHITE, 170);
    guide_fill(x + w - e, y + e, e, h - 2 * e, C_WHITE, 170);
}

/* The frame guide (its ratio's mask, opacity as set, and edge lines), grid and safe area of settings s, over the
   whole picture (it fills the view); only with a picture, on the main screen and not zoomed */
static void guides(const ui_model_t *m, const ui_settings_t *s)
{
    if (!m->live || m->page != PAGE_NONE || m->zoomed) {
        return;
    }
    float a, b;
    if (s->guides && sscanf(UI_GUIDE_RATIOS[s->guide_ratio].label, "%f:%f", &a, &b) == 2 && a > 0 && b > 0) {
        const float r = a / b, view = (float)W / H;
        /* In quarters: black leaving 3/4, 1/2 or 1/4 of the picture is the compositor's fast path (a mask between
           them is blended pixel by pixel, some 40 ms a frame over the bars) */
        const int quarters = (s->guide_opacity + 12) / 25;
        const uint8_t mask = quarters >= 4 ? 255 : (uint8_t)(quarters * 64);
        if (r > view + 0.01f) {
            const int bar = (H - (int)lroundf(W / r)) / 2;
            guide_fill(0, 0, W, bar, 0, mask);
            guide_fill(0, H - bar, W, bar, 0, mask);
            guide_fill(0, bar - 1, W, 2, C_WHITE, 170);
            guide_fill(0, H - bar - 1, W, 2, C_WHITE, 170);
        } else if (r < view - 0.01f) {
            const int bar = (W - (int)lroundf(H * r)) / 2;
            guide_fill(0, 0, bar, H, 0, mask);
            guide_fill(W - bar, 0, bar, H, 0, mask);
            guide_fill(bar - 1, 0, 2, H, C_WHITE, 170);
            guide_fill(W - bar - 1, 0, 2, H, C_WHITE, 170);
        }
    }
    if (s->grid) {
        /* grid_style 0 thirds, 1 centre cross, 2 both */
        if (s->grid_style != 1) {
            for (int i = 1; i <= 2; i++) {
                guide_fill(W * i / 3 - 1, 0, 2, H, C_WHITE, 140);
                guide_fill(0, H * i / 3 - 1, W, 2, C_WHITE, 140);
            }
        }
        if (s->grid_style != 0) {
            guide_fill(W / 2 - 30, H / 2 - 1, 60, 2, C_WHITE, 200);
            guide_fill(W / 2 - 1, H / 2 - 30, 2, 60, C_WHITE, 200);
        }
    }
    if (s->safe) {
        const int sw = W * s->safe_pct / 100, sh = H * s->safe_pct / 100;
        guide_frame((W - sw) / 2, (H - sh) / 2, sw, sh);
    }
}

/* The clear hook: the guides under whatever is cleared */
static void draw_guides(void)
{
    if (s_guides_model) {
        guides(s_guides_model, &s_guides_model->set);
    }
}

/* Every drawing and hit test entry picks the layout: bigger controls without the live picture */
static void use_layout(const ui_model_t *m)
{
    /* Whatever is cleared gets the guides under it back first */
    s_guides_model = m;
    gfx_set_clear_hook(draw_guides);
    if (m->live) {
        L = m->set.simple_view && m->popup == POP_NONE ? &LAYOUT_LIVE_SIMPLE : &LAYOUT_LIVE;
    } else {
        L = m->set.simple_view ? &LAYOUT_REMOTE_SIMPLE : &LAYOUT_REMOTE;
    }
}

#define S(v)            ((int)lroundf((v) * L->s))
#define BOT_Y           (L->bot_y)
#define PRE_Y           (L->pre_y)
#define ROW_Y           (L->row_y)
#define ROW_CY          (L->row_cy)


/* Status bar columns (left edge of label and value) */
#define X_FRAME_C       52
#define X_FPS           132
#define X_SHUT          270
#define X_IRIS          404
#define X_MODE          506         /* shooting mode */
#define X_EV            584         /* exposure compensation */
#define X_ISO           700
#define X_WB            802
#define X_SHIFT         922         /* white balance shift */
#define X_LINK          1076        /* the link symbol (Wi-Fi) */
#define X_PWR           1096
#define X_SET_C         1218
#define LABEL_BASE      26
#define VALUE_BASE      58

/* ---- Value lists ---- */

const int32_t UI_ISO_STEPS[] = {100, 125, 160, 200, 250, 320, 400, 500, 640, 800, 1000, 1250, 1600, 2000, 2500,
                                3200, 4000, 5000, 6400, 8000, 10000, 12800, 16000, 20000, 25600};
const int UI_ISO_STEP_COUNT = sizeof(UI_ISO_STEPS) / sizeof(UI_ISO_STEPS[0]);
const int32_t UI_ISO_PRESETS[] = {0, 200, 400, 1250, 3200, 8000};     /* 0: AUTO */
const int UI_ISO_PRESET_COUNT = sizeof(UI_ISO_PRESETS) / sizeof(UI_ISO_PRESETS[0]);
/* Degrees x 100 */
const int32_t UI_SHUTTER_STEPS[] = {1120, 1500, 2250, 3000, 3750, 4500, 6000, 7200, 7500, 9000, 10800, 12000, 14400,
                                    15000, 17280, 18000, 21600, 27000, 28800, 32400, 34560, 36000};
const int UI_SHUTTER_STEP_COUNT = sizeof(UI_SHUTTER_STEPS) / sizeof(UI_SHUTTER_STEPS[0]);
/* 23, 29, 59 are 23.98, 29.97, 59.94 on the camera */
const int16_t UI_PROJECT_FPS[] = {23, 24, 25, 29, 30, 50, 59, 60};
const int UI_PROJECT_FPS_COUNT = sizeof(UI_PROJECT_FPS) / sizeof(UI_PROJECT_FPS[0]);

int16_t ui_project_fps(const cam_state_t *c)
{
    const bool m = c->format_flags & CAM_FMT_FILE_MRATE;
    return m && (c->file_fps == 24 || c->file_fps == 30 || c->file_fps == 60) ? c->file_fps - 1 : c->file_fps;
}
const int16_t UI_OFFSPEED_PRESETS[] = {24, 25, 30, 33, 48, 50, 60, 100, 120};
const int UI_OFFSPEED_PRESET_COUNT = sizeof(UI_OFFSPEED_PRESETS) / sizeof(UI_OFFSPEED_PRESETS[0]);
/* As on the camera: its presets with their tints, then custom and auto white balance */
const ui_wb_preset_t UI_WB_PRESETS[] = {
    {"Daylight", 5200, 0, "daylight"}, {"Tungsten", 3200, 0, "tungsten"}, {"Fluorescent", 4000, 0, "whitefluorescent"},
    {"Shade", 7000, 0, "shade"}, {"Cloudy", 6000, 0, "cloudy"}, {"K", -1, 0, "colortemp"}, {"AWB", 0, 0, "auto"},
};
const int UI_WB_PRESET_COUNT = sizeof(UI_WB_PRESETS) / sizeof(UI_WB_PRESETS[0]);

const ui_guide_t UI_GUIDE_RATIOS[] = {
    {"2.40:1", 1}, {"2.39:1", 2}, {"2.35:1", 3}, {"2:1", 8}, {"1.85:1", 4},
    {"16:9", 5}, {"14:9", 6}, {"4:3", 7}, {"1:1", 10}, {"4:5", 9},
};
const int UI_GUIDE_COUNT = sizeof(UI_GUIDE_RATIOS) / sizeof(UI_GUIDE_RATIOS[0]);

int ui_guide_index(int8_t style)
{
    for (int i = 0; i < UI_GUIDE_COUNT; i++) {
        if (UI_GUIDE_RATIOS[i].style == style) {
            return i;
        }
    }
    return -1;
}
/* As on the camera's RECORD page: Blackmagic RAW without Ultra HD and HD, ProRes sensor windowed */
#define RES_BRAW        (1 << CAM_CODEC_BRAW)
#define RES_PRORES      (1 << CAM_CODEC_PRORES)
const ui_resolution_t UI_RESOLUTIONS[] = {
    {"6K", "6K", 6144, 3456, false, RES_BRAW, 50},
    {"6K 2.4:1", "6K 2.4:1", 6144, 2560, true, RES_BRAW, 60},
    {"5.7K 17:9", "5.7K 17:9", 5744, 3024, true, RES_BRAW, 60},
    {"4K DCI", "4K DCI", 4096, 2160, true, RES_BRAW | RES_PRORES, 60},
    {"3.7K Anamorphic", "3.7K Anam.", 3728, 3104, true, RES_BRAW, 60},
    {"2.8K 17:9", "2.8K 17:9", 2880, 1512, true, RES_BRAW, 120},
    /* Scaled from the whole sensor, which runs at most 50 fps (HD measured in HQ and Proxy: 50 taken, 60 not) */
    {"Ultra HD", "Ultra HD", 3840, 2160, false, RES_PRORES, 50},
    {"HD", "HD", 1920, 1080, false, RES_PRORES, 50},
};
const int UI_RESOLUTION_COUNT = sizeof(UI_RESOLUTIONS) / sizeof(UI_RESOLUTIONS[0]);

const ui_resolution_t *ui_resolution_find(int16_t w, int16_t h, bool windowed)
{
    for (int i = 0; i < UI_RESOLUTION_COUNT; i++) {
        if (UI_RESOLUTIONS[i].w == w && UI_RESOLUTIONS[i].h == h && UI_RESOLUTIONS[i].windowed == windowed) {
            return &UI_RESOLUTIONS[i];
        }
    }
    return NULL;
}

/* ---- Canon recording settings as shown ---- */

/* A movie format: "XF-HEVC S\n4:2:2 10-bit" for xfhevcs-ycc422-10bit (compact: "XF-HEVC S 422/10"), "RAW" for raw */
static void fmt_movie_format(const char *format, bool compact, char *out, size_t size)
{
    static const struct {
        const char *id, *name;
    } codecs[] = {
        {"raw", "RAW"}, {"xfhevcs", "XF-HEVC S"}, {"xfavcs", "XF-AVC S"}, {"xfhevc", "XF-HEVC"}, {"xfavc", "XF-AVC"},
    };
    const char *dash = strchr(format, '-');
    const size_t len = dash ? (size_t)(dash - format) : strlen(format);
    for (size_t i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
        if (strlen(codecs[i].id) == len && strncmp(format, codecs[i].id, len) == 0) {
            int a, b, c, bits;
            if (dash && sscanf(dash, "-ycc%1d%1d%1d-%dbit", &a, &b, &c, &bits) == 4) {
                snprintf(out, size, compact ? "%s %d%d%d/%d" : "%s\n%d:%d:%d %d-bit", codecs[i].name, a, b, c, bits);
            } else {
                snprintf(out, size, "%s", codecs[i].name);
            }
            return;
        }
    }
    snprintf(out, size, "%s", format);
}

/* The size of a movie quality: "4K DCI", "FHD", else "WxH" */
static void fmt_quality_size(const cam_quality_t *q, char *out, size_t size)
{
    static const struct {
        int16_t w, h;
        const char *name;
    } sizes[] = {
        {8192, 4320, "8K DCI"}, {7680, 4320, "8K UHD"}, {4096, 2160, "4K DCI"}, {3840, 2160, "4K UHD"},
        {2048, 1080, "2K DCI"}, {1920, 1080, "FHD"},
    };
    snprintf(out, size, "%dx%d", q->w, q->h);
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        if (sizes[i].w == q->w && sizes[i].h == q->h) {
            snprintf(out, size, "%s", sizes[i].name);
        }
    }
}

static const char *const QUALITY_COMP_NAMES[3] = {"ALL-I", "IPB", "RAW"};

/* A frame rate x 100: "24p", "23.98p" */
static void fmt_rate(int rate, char *out, size_t size)
{
    if (rate % 100) {
        snprintf(out, size, "%d.%02dp", rate / 100, rate % 100);
    } else {
        snprintf(out, size, "%dp", rate / 100);
    }
}

/* The variant of a compression: "Standard", "Light", "High", "Fine" (standard, fine), "Light Fine" */
static void fmt_variant(int tier, bool fine, char *out, size_t size)
{
    static const char *const tiers[3] = {"Standard", "Light", "High"};
    if (fine && tier) {
        snprintf(out, size, "%s Fine", tiers[tier]);
    } else {
        snprintf(out, size, "%s", fine ? "Fine" : tiers[tier]);
    }
}

/* Frame rate, then compression: "24p IPB Fine", "119.88p ALL-I Light", "50p RAW Light" */
static void fmt_quality_coding(const cam_quality_t *q, char *out, size_t size)
{
    char rate[12], variant[16] = "";
    fmt_rate(q->rate, rate, sizeof(rate));
    if (q->tier || q->fine) {
        variant[0] = ' ';
        fmt_variant(q->tier, q->fine, variant + 1, sizeof(variant) - 1);
    }
    snprintf(out, size, "%s %s%s", rate, QUALITY_COMP_NAMES[q->comp], variant);
}

int32_t ui_quality_value(const cam_quality_t *q, ui_quality_part_t part)
{
    switch (part) {
    case QP_SIZE:
        return (int32_t)q->w * 10000 + q->h;
    case QP_RATE:
        return q->rate;
    case QP_COMP:
        return q->comp;
    default:
        return q->tier * 2 + q->fine;
    }
}

int ui_quality_values(const cam_rec_t *r, ui_quality_part_t part, int32_t *values, int max)
{
    int n = 0;
    for (int i = 0; i < r->quality_n; i++) {
        const int32_t v = ui_quality_value(&r->qualities[i], part);
        int k = 0;
        while (k < n && values[k] != v) {
            k++;
        }
        if (k == n && n < max) {
            values[n++] = v;
        }
    }
    /* Sizes from the largest, the others from the lowest */
    for (int i = 1; i < n; i++) {
        for (int k = i; k > 0; k--) {
            const int32_t a = values[k - 1], b = values[k];
            const bool swap = part == QP_SIZE ? (int64_t)(a / 10000) * (a % 10000) < (int64_t)(b / 10000) * (b % 10000)
                                              : a > b;
            if (!swap) {
                break;
            }
            values[k - 1] = b;
            values[k] = a;
        }
    }
    return n;
}

int ui_quality_pick(const cam_rec_t *r, ui_quality_part_t part, int32_t value)
{
    static const int weight[QP_COUNT] = {8, 4, 2, 1};
    const cam_quality_t *now = r->quality >= 0 ? &r->qualities[r->quality] : NULL;
    int best = -1, best_score = -1;
    for (int i = 0; i < r->quality_n; i++) {
        const cam_quality_t *q = &r->qualities[i];
        if (ui_quality_value(q, part) != value) {
            continue;
        }
        int score = 0;
        for (int p = 0; p < QP_COUNT; p++) {
            if (p != (int)part && now && ui_quality_value(q, p) == ui_quality_value(now, p)) {
                score += weight[p];
            }
        }
        if (score > best_score) {
            best_score = score;
            best = i;
        }
    }
    return best;
}

/* A value of a part goes with the camera's current quality as it is: picking it changes no other part */
static bool quality_direct(const cam_rec_t *r, ui_quality_part_t part, int32_t value)
{
    const int i = ui_quality_pick(r, part, value);
    if (i < 0 || r->quality < 0) {
        return false;
    }
    for (int p = 0; p < QP_COUNT; p++) {
        if (p != (int)part && ui_quality_value(&r->qualities[i], p) != ui_quality_value(&r->qualities[r->quality], p)) {
            return false;
        }
    }
    return true;
}

/* A value of a part as the menu shows it: "4K DCI", "24p", "IPB", "Fine" */
static void fmt_quality_value(ui_quality_part_t part, int32_t v, char *out, size_t size)
{
    if (part == QP_SIZE) {
        const cam_quality_t q = {.w = (int16_t)(v / 10000), .h = (int16_t)(v % 10000)};
        fmt_quality_size(&q, out, size);
    } else if (part == QP_RATE) {
        fmt_rate((int)v, out, size);
    } else if (part == QP_COMP) {
        snprintf(out, size, "%s", v >= 0 && v < 3 ? QUALITY_COMP_NAMES[v] : "?");
    } else {
        fmt_variant((int)(v / 2), v % 2, out, size);
    }
}

/* A picture style: "Fine Detail" for finedetail, "User Def. 1" for userdef1 */
static void fmt_picture_style(const char *style, char *out, size_t size)
{
    if (strcmp(style, "finedetail") == 0) {
        snprintf(out, size, "Fine Detail");
    } else if (strncmp(style, "userdef", 7) == 0) {
        snprintf(out, size, "User Def. %s", style + 7);
    } else {
        snprintf(out, size, "%s", style);
        out[0] = (char)toupper((unsigned char)out[0]);
    }
}

void ui_fmt_resolution(int16_t w, int16_t h, char *out, size_t size)
{
    out[0] = 0;
    if (w <= 0) {
        return;
    }
    snprintf(out, size, "%dx%d", w, h);
    for (int i = 0; i < UI_RESOLUTION_COUNT; i++) {
        if (UI_RESOLUTIONS[i].w == w && UI_RESOLUTIONS[i].h == h) {
            snprintf(out, size, "%s", UI_RESOLUTIONS[i].short_label);
        }
    }
}

int ui_max_fps(const cam_state_t *c)
{
    /* HD from a window of the sensor instead goes up to 120 fps */
    if (c->width == 1920 && c->height == 1080 && (c->format_flags & CAM_FMT_WINDOWED)) {
        return 120;
    }
    for (int i = 0; i < UI_RESOLUTION_COUNT; i++) {
        if (UI_RESOLUTIONS[i].w == c->width && UI_RESOLUTIONS[i].h == c->height) {
            return UI_RESOLUTIONS[i].max_fps;
        }
    }
    return 60;
}

int ui_project_fps_count(const cam_state_t *c)
{
    int n = 0;
    while (n < UI_PROJECT_FPS_COUNT && UI_PROJECT_FPS[n] <= ui_max_fps(c)) {
        n++;
    }
    return n > 0 ? n : 1;
}

int ui_project_fps_index(const cam_state_t *c)
{
    const int fps = ui_project_fps(c), n = ui_project_fps_count(c);
    int best = 0;
    for (int i = 1; i < n; i++) {
        if (abs(UI_PROJECT_FPS[i] - fps) < abs(UI_PROJECT_FPS[best] - fps)) {
            best = i;
        }
    }
    return best;
}

int ui_offspeed_preset_count(const cam_state_t *c)
{
    int n = 0;
    while (n < UI_OFFSPEED_PRESET_COUNT && UI_OFFSPEED_PRESETS[n] <= ui_max_fps(c)) {
        n++;
    }
    return n;
}
const ui_codec_t UI_CODECS[] = {
    /* Blackmagic RAW: constant bitrate 3:1 … 12:1, constant quality Q0 … Q5 (protocol variants) */
    {"3:1", CAM_CODEC_BRAW, 2, false}, {"5:1", CAM_CODEC_BRAW, 3, false},
    {"8:1", CAM_CODEC_BRAW, 4, false}, {"12:1", CAM_CODEC_BRAW, 5, false},
    {"Q0", CAM_CODEC_BRAW, 0, true}, {"Q1", CAM_CODEC_BRAW, 7, true},
    {"Q3", CAM_CODEC_BRAW, 8, true}, {"Q5", CAM_CODEC_BRAW, 1, true},
    {"HQ", CAM_CODEC_PRORES, 0, false}, {"422", CAM_CODEC_PRORES, 1, false},
    {"LT", CAM_CODEC_PRORES, 2, false}, {"PXY", CAM_CODEC_PRORES, 3, false},
};
const int UI_CODEC_COUNT = sizeof(UI_CODECS) / sizeof(UI_CODECS[0]);

bool ui_braw_quality(int8_t variant)
{
    for (int i = 0; i < UI_CODEC_COUNT; i++) {
        if (UI_CODECS[i].codec == CAM_CODEC_BRAW && UI_CODECS[i].variant == variant) {
            return UI_CODECS[i].quality;
        }
    }
    return false;
}

/* The camera reports Film as Video (1) while its display LUT is on (seen on the BMPCC6K): then it can be either */
static bool range_unsure(const cam_state_t *c)
{
    return c->dynamic_range == 1 && c->lut_enabled && c->lut;
}

bool ui_resolution_available(const ui_resolution_t *r, int8_t codec)
{
    return codec < 0 || codec > 7 || (r->codecs & (1 << codec));
}

bool ui_resolution_takes_fps(const ui_resolution_t *r, const cam_state_t *c)
{
    return !c->have_format || ui_project_fps(c) <= r->max_fps;
}

/* 360, 180 and 90 degrees: slower to faster, as the camera lists its speeds and the > step goes */
const int32_t UI_SHUTTER_PRESETS[UI_SHUTTER_PRESET_COUNT] = {36000, 18000, 9000};
/* Auto exposure modes (1.10) a panel offers while auto exposure drives its value, as on the camera */
const int8_t UI_SHUTTER_AE_MODES[UI_AE_MODE_COUNT] = {2, 4, 3};
const int8_t UI_IRIS_AE_MODES[UI_AE_MODE_COUNT] = {1, 3, 4};
static const char *const AE_LABELS[5] = {"", "Iris", "Shutter", "Iris + Shutter", "Shutter + Iris"};
#define AE_X(i)         (200 + (i) * 340)    /* centres of the auto exposure modes */
#define SHUTTER_PRESET_X(i) (440 + (i) * 190)

bool ui_shutter_auto(int8_t ae_mode)
{
    return ae_mode == 2 || ae_mode == 3 || ae_mode == 4;
}

bool ui_iris_auto(int8_t ae_mode)
{
    return ae_mode == 1 || ae_mode == 3 || ae_mode == 4;
}

/* The open panel's auto exposure modes, shown instead of its value while auto exposure drives it */
static const int8_t *panel_ae_modes(const ui_model_t *m)
{
    if (m->popup == POP_SHUTTER && ui_shutter_auto(m->cam.ae_mode)) {
        return UI_SHUTTER_AE_MODES;
    }
    if (m->popup == POP_IRIS && ui_iris_auto(m->cam.ae_mode)) {
        return UI_IRIS_AE_MODES;
    }
    return NULL;
}
const int32_t UI_SHUTTER_SPEEDS[] = {24, 25, 30, 40, 48, 50, 60, 96, 100, 120, 125, 160, 200, 250, 320, 400, 500,
                                     640, 800, 1000, 1250, 1600, 2000};
const int UI_SHUTTER_SPEED_COUNT = sizeof(UI_SHUTTER_SPEEDS) / sizeof(UI_SHUTTER_SPEEDS[0]);

int ui_exposure_fps(const cam_state_t *c)
{
    if (!c->have_format) {
        return 0;
    }
    return (c->format_flags & CAM_FMT_OFF_SPEED) ? c->sensor_fps : c->file_fps;
}

int32_t ui_speed_from_angle(int32_t angle100, int fps)
{
    return angle100 > 0 ? (int32_t)lroundf(36000.0f * fps / angle100) : 0;
}

/* The camera's speed (index into c->tvs) nearest to shutter button i's angle at the frame rate; -1 if none */
static int shutter_preset_nearest(const cam_state_t *c, int i)
{
    const int32_t speed = ui_speed_from_angle(UI_SHUTTER_PRESETS[i], ui_exposure_fps(c));
    int best = -1;
    float best_d = INFINITY;
    for (int k = 0; k < c->tv_n && speed > 0; k++) {
        const float s = cam_tv_seconds(c->tvs[k]);
        const float d = s > 0 ? fabsf(logf(s * speed)) : INFINITY;
        if (d < best_d) {
            best_d = d;
            best = k;
        }
    }
    return best;
}

int ui_shutter_preset(const cam_state_t *c, int i)
{
    const int k = shutter_preset_nearest(c, i);
    for (int j = 0; j < i && k >= 0; j++) {
        if (shutter_preset_nearest(c, j) == k) {
            return -1;
        }
    }
    return k;
}

int32_t ui_angle_from_speed(int32_t speed, int fps)
{
    if (speed <= 0) {
        return 0;
    }
    const int32_t a = (int32_t)lroundf(36000.0f * fps / speed);
    return a < 100 ? 100 : (a > 36000 ? 36000 : a);
}

/* The camera's shutter as it measures it: "180°" or "1/50"; false if not reported */
static bool fmt_cam_shutter(const cam_state_t *c, char *out, size_t size)
{
    /* As the camera names it (0"5 for half a second) */
    if (c->tv_str[0]) {
        snprintf(out, size, "%s", c->tv_str);
        return true;
    }
    if (c->shutter_speed_mode ? c->shutter_speed <= 0 : c->shutter_angle <= 0) {
        return false;
    }
    if (c->shutter_speed_mode) {
        cam_fmt_shutter_speed(out, size, c->shutter_speed);
    } else {
        cam_fmt_shutter(out, size, c->shutter_angle);
    }
    return true;
}

/* ---- Small helpers ---- */

/* The link to the camera is up */
static bool connected(const ui_model_t *m)
{
    return m->cam.link == CAM_LINK_CONNECTED;
}

/* The camera is connected and recording */
static bool recording(const ui_model_t *m)
{
    return connected(m) && m->cam.transport_mode == 2;
}

bool ui_off_speed(const ui_model_t *m)
{
    return m->cam.have_format && (m->cam.format_flags & CAM_FMT_OFF_SPEED);
}

/* "<" or ">" of size k */
static void chevron_k(int cx, int cy, bool right, uint32_t col, float k)
{
    const float d = right ? k : -k;
    gfx_line(cx - 6 * d, cy - 13 * k, cx + 6 * d, cy, 3.2f * k, col, 255);
    gfx_line(cx + 6 * d, cy, cx - 6 * d, cy + 13 * k, 3.2f * k, col, 255);
}

/* "<" or ">" unscaled, for the full-screen pages */
static void chevron(int cx, int cy, bool right, uint32_t col)
{
    chevron_k(cx, cy, right, col, 1);
}

#define TOGGLE_W        S(100)
#define TOGGLE_H        S(34)

/* ON/OFF switch of a panel, at the layout's size: yellow when on, as the menus' selection */
static void toggle_pill(int x, int y, bool on)
{
    const int w = TOGGLE_W, h = TOGGLE_H;
    if (on) {
        gfx_rrect(x, y, w, h, h / 2, C_ORANGE, 255);
        gfx_circle(x + w - h / 2.0f, y + h / 2.0f, S(11), C_WHITE, 255);
        gfx_text_at(L->f20, x + S(36), y + S(25), GFX_CENTER, "ON", 0x000000, 255);
    } else {
        gfx_rrect(x, y, w, h, h / 2, C_BAR, 230);
        gfx_rrect_stroke(x, y, w, h, h / 2, 2, C_GREY, 255);
        gfx_circle(x + h / 2.0f, y + h / 2.0f, S(11), C_LABEL, 255);
        gfx_text_at(L->f20, x + S(64), y + S(25), GFX_CENTER, "OFF", C_WHITE, 255);
    }
}

/* A switch with its label (if any) just above its right end */
static void labelled_toggle(int x, int y, const char *label, bool on)
{
    if (label) {
        gfx_text_at(L->f13, x + TOGGLE_W, y - S(8), GFX_RIGHT, label, C_WHITE, 255);
    }
    toggle_pill(x, y, on);
}

/* f limited to 0..1 */
static float clamp01(float f)
{
    return f < 0 ? 0 : (f > 1 ? 1 : f);
}

/* Panel slider from x0 to x1 on the line cy: orange up to the white knob at frac (0..1), grey beyond */
static void slider(int x0, int x1, int cy, float frac)
{
    frac = clamp01(frac);
    const int kx = x0 + (int)lroundf(frac * (x1 - x0));
    gfx_rrect(x0, cy - S(4), x1 - x0, S(8), S(4), C_GREY, 255);
    gfx_rrect(x0, cy - S(4), kx - x0 + S(4), S(8), S(4), C_ORANGE, 255);
    gfx_circle(kx, cy, S(13), C_WHITE, 255);
}

/* "<  value  >" centred on cx */
static void stepper(int cx, int cy, const char *value)
{
    chevron_k(cx - S(105), cy, false, C_WHITE, L->s);
    gfx_text_at(L->f32, cx, cy + S(12), GFX_CENTER, value, C_WHITE, 255);
    chevron_k(cx + S(105), cy, true, C_WHITE, L->s);
}

/* ---- Status bar ---- */

/* "A" after a status bar label, as on the camera: auto exposure drives this value */
static void auto_badge(int x, const char *label, bool sel)
{
    const int bx = x + gfx_text_width(&font_15b, label) + 6;
    gfx_rrect(bx, LABEL_BASE - 12, 14, 14, 3, sel ? C_ORANGE : C_WHITE, 255);
    gfx_text_at(&font_13b, bx + 7, LABEL_BASE - 1, GFX_CENTER, "A", 0x000000, 255);
}

/* Label and value; yellow while its panel is open */
static void top_item(int x, const char *label, const char *value, bool sel)
{
    gfx_text(&font_15b, x, LABEL_BASE, label, sel ? C_ORANGE : C_LABEL, 255);
    gfx_text(&font_26s, x, VALUE_BASE, value, sel ? C_ORANGE : C_WHITE, 255);
}

/* Buttons show pressed while the finger is on them, as the keyboard's keys: filled grey, outlined
   white, with a white label */
#define C_DOWN          C_GREY
#define C_DOWN_LINE     C_WHITE

/* The control of kind k with this index is under the finger (ui_model_t down) */
static bool is_down(const ui_model_t *m, ui_hit_kind_t k, int index)
{
    return m->down == k && m->down_index == index;
}

/* A box over the picture: 50 % black, outlined */
static void shaded_box(int x, int y, int w, int h, int r, float t, uint32_t line)
{
    gfx_rrect(x, y, w, h, r, 0, SHADE_A);
    gfx_rrect_stroke(x, y, w, h, r, t, line, 255);
}

/* The name in the corner, in a box as the menu's cells: MagicPilot, and LIVE spread to its width below */
static void name_box(void)
{
    const char *name = "MagicPilot", *live = "LIVE";
    const int pad = 8, tw = gfx_text_width(&font_17b, name);
    const int x = 6, y = 6, w = tw + 2 * pad, h = TOP_H - 12;
    shaded_box(x, y, w, h, 6, 2, C_GREY);
    const int b1 = y + pad + font_17b.cap_h, b2 = y + h - pad;
    gfx_text(&font_17b, x + pad, b1, name, C_WHITE, 255);
    /* L I V E: the first letter at the left, the last at the right, the others evenly between */
    int lw[4], sum = 0;
    for (int i = 0; i < 4; i++) {
        const char c[2] = {live[i], 0};
        lw[i] = gfx_text_width(&font_23b, c);
        sum += lw[i];
    }
    const float gap = (float)(tw - sum) / 3;
    float lx = x + pad;
    for (int i = 0; i < 4; i++) {
        const char c[2] = {live[i], 0};
        gfx_text(&font_23b, (int)lroundf(lx), b2, c, C_WHITE, 255);
        lx += lw[i] + gap;
    }
}

/* Settings icon: three slider lines with their knobs, centred on (cx, cy) */
static void settings_icon(int cx, int cy)
{
    const int x0 = cx - 20, x1 = cx + 20;
    const int knob[3] = {cx + 10, cx - 10, cx + 6};
    for (int i = 0; i < 3; i++) {
        const int y = cy - 10 + i * 10;
        gfx_fill(x0, y - 1, knob[i] - 6 - x0, 2, C_WHITE, 255);
        gfx_fill(knob[i] + 6, y - 1, x1 - knob[i] - 6, 2, C_WHITE, 255);
        gfx_ring(knob[i], y, 4.5f, 2, C_WHITE, 255);
    }
}

/* Wi-Fi symbol, about 24 wide and 22 high, centred on (cx, cy): a dot under three arcs */
static void wifi_icon(int cx, int cy, uint32_t col)
{
    const float ox = cx, oy = cy + 9, t = 2.6f;
    for (int a = 1; a <= 3; a++) {
        /* An arc of 90 degrees round the dot, opening upwards, in short straight pieces */
        const float r = 6.0f * a;
        float px = ox + r * cosf(-2.356f), py = oy + r * sinf(-2.356f);
        for (int i = 1; i <= 8; i++) {
            const float ang = -2.356f + i * (1.571f / 8);
            const float x = ox + r * cosf(ang), y = oy + r * sinf(ang);
            gfx_line(px, py, x, y, t, col, 255);
            px = x;
            py = y;
        }
    }
    gfx_circle(ox, oy, 2.6f, col, 255);
}

void ui_power_text(const ui_model_t *m, char *out, size_t size)
{
    const cam_state_t *c = &m->cam;
    snprintf(out, size, "%s", connected(m) && c->battery[0] ? c->battery : "--");
}

/* Battery badge: a label over its value in a box (camera in the status bar, Tab5 right below it) */
/* Outlined like the menu's cells; col: white, or red for a low battery */
static void badge(int label_base, int y, const char *label, const char *value, uint32_t col)
{
    gfx_text_at(&font_15b, X_PWR + 30, label_base, GFX_CENTER, label, C_LABEL, 255);
    shaded_box(X_PWR, y, 60, 26, 5, 2, col == C_WHITE ? C_GREY : col);
    gfx_text_at(&font_15b, X_PWR + 30, y + 19, GFX_CENTER, value, col, 255);
}

bool ui_cam_battery_low(const ui_model_t *m)
{
    const char *b = m->cam.battery;
    /* LOW, or a percentage ("12%") under 15; not 1/4 */
    const size_t n = strlen(b);
    return connected(m) && (strcmp(b, "LOW") == 0 || (n > 1 && b[n - 1] == '%' && isdigit((unsigned char)b[0]) &&
                                                      atoi(b) < 15));
}

/* The camera's power badge (CAM) in the status bar: red and blinking when low */
static void power_badge(const ui_model_t *m)
{
    char v[12];
    ui_power_text(m, v, sizeof(v));
    badge(LABEL_BASE, 34, "CAM", v, !ui_cam_battery_low(m) ? C_WHITE : m->blink_off ? C_DARK_GREY : C_RED);
}

/* The Tab5's battery: red when low */
static uint32_t m5_colour(const ui_model_t *m)
{
    return m->m5_pct >= 0 && m->m5_pct < 15 ? C_RED : C_WHITE;
}

/* The Tab5's battery badge (M5 Tab), under the camera's */
static void m5_badge(const ui_model_t *m)
{
    char v[12];
    ui_m5bat_text(m, v, sizeof(v));
    badge(STATUS_Y + 22, STATUS_Y + 30, "M5 Tab", v, m5_colour(m));
}

/* Simple / advanced view, under the settings icon: LITE on green, PRO on violet */
#define X_VIEW          1172
#define VIEW_W          96
#define VIEW_H          34

static void view_badge(const ui_model_t *m)
{
    const bool simple = m->set.simple_view;
    const char *v = simple ? "LITE" : "PRO";
    gfx_text_at(&font_15b, X_VIEW + VIEW_W / 2, STATUS_Y + 22, GFX_CENTER, "VIEW", C_LABEL, 255);
    /* Edged with a thin black line, and a thin white one outside it */
    gfx_rrect(X_VIEW - 2, STATUS_Y + 28, VIEW_W + 4, VIEW_H + 4, 8, C_WHITE, 255);
    gfx_rrect(X_VIEW - 1, STATUS_Y + 29, VIEW_W + 2, VIEW_H + 2, 7, 0x000000, 255);
    gfx_rrect(X_VIEW, STATUS_Y + 30, VIEW_W, VIEW_H, 6, simple ? C_GREEN : C_VIOLET, 255);
    gfx_text_plain(&font_23b, X_VIEW + VIEW_W / 2 - gfx_text_width(&font_23b, v) / 2,
                   STATUS_Y + 30 + (VIEW_H + font_23b.cap_h) / 2, v, simple ? 0x000000 : C_WHITE, 255);
}

void ui_draw_power(const ui_model_t *m)
{
    tiles_stale();
    gfx_clear(X_PWR - 4, 0, 68, TOP_H);
    power_badge(m);
}

/* The value whose panel is open, outlined like a selected menu cell */
static void highlight_at(int x, int y, int w, int h)
{
    shaded_box(x, y, w, h, 6, 3, C_ORANGE);
}

/* The same round a value in the status bar, from x, w wide */
static void highlight(int x, int w)
{
    highlight_at(x, 5, w, TOP_H - 10);
}

static void value_text(const ui_model_t *m, ui_popup_t popup, int i, char *out, size_t size);

/* The status bar. The camera has no timecode over Wi-Fi: its place has the shooting mode and exposure
   compensation, and the white balance shift that of the BMPCC6K's tint */
void ui_draw_top(const ui_model_t *m)
{
    tiles_stale();
    gfx_clear(0, 0, W, TOP_H);
    const bool on = connected(m);
    const cam_state_t *c = &m->cam;
    char v[24];

    switch (m->popup) {
    case POP_FPS:     highlight(X_FPS - 14, 136); break;
    case POP_SHUTTER: highlight(X_SHUT - 14, 126); break;
    case POP_IRIS:    highlight(X_IRIS - 14, 100); break;
    case POP_MODE:    highlight(X_MODE - 14, X_EV - 10 - (X_MODE - 14)); break;
    case POP_EV:      highlight(X_EV - 14, X_ISO - 10 - (X_EV - 14)); break;
    case POP_ISO:     highlight(X_ISO - 14, X_WB - 10 - (X_ISO - 14)); break;
    case POP_WB:      highlight(X_WB - 14, X_LINK - 18 - (X_WB - 14)); break;
    default: break;
    }
    const ui_popup_t p = m->popup;
    name_box();

    /* Off-speed as sensor/project rate, e.g. 48/24 (the panel's value_text() has the sensor rate alone) */
    strcpy(v, "--");
    if (on && c->have_format) {
        char p[12];
        cam_fmt_fps(p, sizeof(p), c->file_fps, c->format_flags & CAM_FMT_FILE_MRATE);
        if (ui_off_speed(m)) {
            snprintf(v, sizeof(v), "%d/%s", c->sensor_fps, p);
        } else {
            snprintf(v, sizeof(v), "%s", p);
        }
    }
    top_item(X_FPS, "FPS", v, p == POP_FPS);

    value_text(m, POP_SHUTTER, 0, v, sizeof(v));
    top_item(X_SHUT, "SHUTTER", v, p == POP_SHUTTER);
    if (on && ui_shutter_auto(c->ae_mode)) {
        auto_badge(X_SHUT, "SHUTTER", p == POP_SHUTTER);
    }

    value_text(m, POP_IRIS, 0, v, sizeof(v));
    top_item(X_IRIS, "IRIS", v, p == POP_IRIS);
    if (on && ui_iris_auto(c->ae_mode)) {
        auto_badge(X_IRIS, "IRIS", p == POP_IRIS);
    }

    value_text(m, POP_MODE, 0, v, sizeof(v));
    top_item(X_MODE, "MODE", v, p == POP_MODE);

    value_text(m, POP_EV, 0, v, sizeof(v));
    top_item(X_EV, "EXP. COMP", v, p == POP_EV);

    value_text(m, POP_ISO, 0, v, sizeof(v));
    top_item(X_ISO, "ISO", v, p == POP_ISO);

    value_text(m, POP_WB, 0, v, sizeof(v));
    top_item(X_WB, "WB", v, p == POP_WB);
    value_text(m, POP_WB, 1, v, sizeof(v));
    top_item(X_SHIFT, "WB SHIFT", v, p == POP_WB);

    const uint32_t link = c->link == CAM_LINK_CONNECTED ? C_LINK_BLUE : (c->link == CAM_LINK_DOWN ? C_DIM : C_WHITE);
    wifi_icon(X_LINK, 36, link);
    power_badge(m);
    settings_icon(X_SET_C, 36);
}

/* On/off buttons under the status bar (advanced view): the camera's monitoring tools and its guides */
#define MON_X           (L->mon_x)
#define MON_Y           (L->mon_y)
#define MON_W           (L->mon_w)
#define MON_H           (L->mon_h)
#define MON_GAP         (L->mon_gap)
#define MON_FONT        (&font_20s)

static const char *const MON_LABELS[MON_COUNT] = {
    "CLEAN FEED", "GUIDE", "GRID", "SAFE AREA", "FALSE COLOR", "PEAKING",
};

/* Left edge and width of a button */
/* Equal widths, or each as wide as its label plus an equal share of the rest of the row */
static void mon_button_pos(int i, int *x, int *w)
{
    if (MON_W) {
        *x = MON_X + i * (MON_W + MON_GAP);
        *w = MON_W;
        return;
    }
    int text = 0;
    for (int k = 0; k < MON_COUNT; k++) {
        text += gfx_text_width(MON_FONT, MON_LABELS[k]);
    }
    const float pad = (float)(L->mon_x1 - MON_X - (MON_COUNT - 1) * MON_GAP - text) / MON_COUNT;
    float fx = MON_X;
    for (int k = 0; k < i; k++) {
        fx += gfx_text_width(MON_FONT, MON_LABELS[k]) + pad + MON_GAP;
    }
    *x = (int)lroundf(fx);
    *w = (int)lroundf(fx + gfx_text_width(MON_FONT, MON_LABELS[i]) + pad) - *x;
}

/* Button i is on with the settings s: clean feed (every overlay off), and the Tab5's own overlays, drawn over the
   picture or into it */
static bool mon_state(const ui_settings_t *s, int i)
{
    switch (i) {
    case MON_CLEAN_FEED:   return s->clean_feed;
    case MON_GUIDE:        return s->guides;
    case MON_GRID:         return s->grid;
    case MON_SAFE_AREA:    return s->safe;
    case MON_FALSE_COLOR:  return s->video_tools & UI_VT_FALSE_COLOR;
    case MON_PEAKING:      return s->video_tools & UI_VT_PEAKING;
    default:               return false;
    }
}

bool ui_mon_state(const ui_model_t *m, int i)
{
    return mon_state(&m->set, i);
}

/* The on/off buttons under the status bar */
static void draw_mon_buttons(const ui_model_t *m)
{
    for (int i = 0; i < MON_COUNT; i++) {
        int x, w;
        mon_button_pos(i, &x, &w);
        const bool lit = ui_mon_state(m, i);
        /* On: outlined in yellow, as a selected menu cell */
        shaded_box(x, MON_Y, w, MON_H, 6, lit ? 3 : 1, lit ? C_ORANGE : C_GREY);
        gfx_text_at(MON_FONT, x + w / 2, MON_Y + MON_H / 2 + MON_FONT->cap_h / 2, GFX_CENTER, MON_LABELS[i],
                    lit ? C_ORANGE : C_WHITE, 255);
    }
}

/* The camera's live view magnification: a magnifier and the factor, yellow while magnified. Under the name box:
   as wide as it in the simple view, else left of CLEAN FEED and level with it where the buttons leave room (over
   the picture); without that room under CLEAN FEED */
static void lvz_rect(const ui_model_t *m, int *x, int *y, int *w, int *h)
{
    if (m->set.simple_view || MON_X >= 90) {
        *x = 6;
        *y = MON_Y;
        *w = m->set.simple_view ? gfx_text_width(&font_17b, "MagicPilot") + 16 : MON_X - 12;
        *h = MON_H;
    } else {
        *x = MON_X;
        *y = MON_Y + MON_H + S(8);
        *w = S(92);
        *h = S(44);
    }
}

static void draw_lv_zoom(const ui_model_t *m)
{
    const int8_t z = connected(m) ? m->cam.lv_zoom : 0;
    const bool zoomed = z > 1;
    const uint32_t col = zoomed ? C_ORANGE : (z > 0 ? C_WHITE : C_DIM);
    int x, y, w, h;
    lvz_rect(m, &x, &y, &w, &h);
    shaded_box(x, y, w, h, 6, zoomed ? 3 : 1, zoomed ? C_ORANGE : C_GREY);
    const float r = 9 * L->s, cx = x + 22 * L->s, cy = y + h / 2.0f - 2 * L->s;
    gfx_ring(cx, cy, r, 2.5f * L->s, col, 255);
    gfx_line(cx + r * 0.75f, cy + r * 0.75f, cx + r * 1.55f, cy + r * 1.55f, 3.2f * L->s, col, 255);
    char t[8] = "--";
    if (z > 0) {
        snprintf(t, sizeof(t), "%dx", z);
    }
    gfx_text_at(L->f20, x + w - S(24), y + h / 2 + L->f20->cap_h / 2, GFX_CENTER, t, col, 255);
}

/* Where messages go: in the band under the status bar, or under it when the on/off buttons are there */
static int message_y(const ui_model_t *m)
{
    return m->set.simple_view ? STATUS_Y + 12 : L->toast_y;
}

/* The recording's running time: "REC 00:01:23" with a white dot on red, where messages go (a message hides it).
   Digits in cells of one width, so that the pill keeps its size as they tick */
#define REC_PILL_W      200
#define REC_PILL_H      36

static void draw_rec_time(const ui_model_t *m)
{
    if (m->rec_secs < 0 || m->toast[0]) {
        return;
    }
    const long s = m->rec_secs;
    char t[24];
    snprintf(t, sizeof(t), "REC %02ld:%02ld:%02ld", s / 3600 % 100, s / 60 % 60, s % 60);
    const int x = W / 2 - REC_PILL_W / 2, y = message_y(m);
    gfx_rrect(x, y, REC_PILL_W, REC_PILL_H, REC_PILL_H / 2, C_RED, 230);
    gfx_circle(x + 22, y + REC_PILL_H / 2.0f, 6, C_WHITE, 255);
    gfx_text_mono(&font_20s, x + 38, y + 25, t, C_WHITE, 255);
}

void ui_draw_rec_time(const ui_model_t *m)
{
    tiles_stale();
    if (m->page != PAGE_NONE || m->toast[0] || m->rec_secs < 0) {
        return;
    }
    use_layout(m);
    gfx_clear(W / 2 - REC_PILL_W / 2, message_y(m), REC_PILL_W, REC_PILL_H);
    draw_rec_time(m);
}

/* Messages (or the recording's running time), the LUT badge, the live view magnification and (advanced view) the
   on/off buttons in the band under the status bar */
void ui_draw_status(const ui_model_t *m)
{
    tiles_stale();
    /* With the strip under the band, where messages go in the advanced view */
    use_layout(m);
    gfx_clear(0, STATUS_Y, W, L->status_h);
    if (connected(m) && m->cam.lut_enabled && m->cam.lut) {
        gfx_rrect_stroke(X_FRAME_C - 17, LUT_Y, 34, 18, 3, 2, C_WHITE, 230);
        gfx_text_at(&font_13b, X_FRAME_C, LUT_Y + 14, GFX_CENTER, "LUT", C_WHITE, 255);
    }
    if (!m->set.simple_view) {
        draw_mon_buttons(m);
    }
    draw_lv_zoom(m);
    const char *msg = m->toast[0] ? m->toast : (connected(m) ? "" : m->cam.status);
    if (msg[0]) {
        const int y = message_y(m);
        const int tw = gfx_text_width(&font_20s, msg) + 40;
        gfx_rrect(W / 2 - tw / 2, y, tw, 36, 18, 0, 170);
        gfx_text_at(&font_20s, W / 2, y + 25, GFX_CENTER, msg, C_WHITE, 255);
    } else {
        draw_rec_time(m);
    }
    m5_badge(m);
    view_badge(m);
    /* The Tab5's own 2x (pinch), not the camera's: DIGITAL ZOOM over 2x, under the frame icon; tap to zoom out */
    if (m->zoomed) {
        shaded_box(X_FRAME_C - ZOOM_W / 2, ZOOM_Y, ZOOM_W, ZOOM_H, 12, 4, C_ORANGE);
        gfx_text_at(&font_13b, X_FRAME_C, ZOOM_Y + 19, GFX_CENTER, "DIGITAL", C_ORANGE, 255);
        gfx_text_at(&font_13b, X_FRAME_C, ZOOM_Y + 32, GFX_CENTER, "ZOOM", C_ORANGE, 255);
        gfx_text_at(&font_26s, X_FRAME_C, ZOOM_Y + ZOOM_H - 11, GFX_CENTER, "2x", C_ORANGE, 255);
    }
}

void ui_draw_m5bat(const ui_model_t *m)
{
    tiles_stale();
    if (m->page != PAGE_NONE) {
        return;
    }
    gfx_clear(X_PWR - 10, STATUS_Y, 80, STATUS_H);
    m5_badge(m);
}

/* ---- Bottom bar ---- */

#define REC_CX      (L->rec_cx)
#define REC_CY      (L->rec_cy)
#define RING_T      (3.5f * L->s)   /* the record button's white ring, also round the play button */
#define C_RING      0xD8D8D8
#define SLOT_X      (L->slot_x)
#define SLOT_DY     (L->slot_dy)
#define SLOT_W      (L->slot_w)
#define FMT_X       (L->fmt_x)      /* recording format from the left edge, then the preset button: both spread */
#define FMT_Y       (L->fmt_y)      /* under its title, level with the preset button */
#define FMT_W       (L->fmt_w)      /* over the room up to the record button */
#define FMT_TITLE   "CODEC/QUALITY"
#define FMT_H       (L->fmt_h)
#define PRESET_X    (L->preset_x)   /* preset label and button, left of the record button */
#define PRESET_Y    (L->preset_y)
#define PRESET_W    (L->preset_w)
#define PRESET_H    S(56)
#define FOCUS_X0    (L->focus_x0)   /* focus slider: right of the card slots, or its own row */
#define FOCUS_X1    (L->focus_x1)
#define FOCUS_Y     (L->focus_y)
#define FOCUS_H     (L->focus_h)
#define AF_X        (L->af_x)
#define AF_Y        (L->af_y)
#define AF_W        (L->af_w)
#define AF_H        (L->af_h)
#define PLAY_X      (L->play_x)
#define PLAY_Y      (L->play_y)
#define PLAY_W      (L->play_w)
#define PLAY_H      (L->play_h)

/* Filled triangle w wide and h high, centred on (cx, cy), its tip to one side */
enum { TIP_RIGHT, TIP_LEFT, TIP_UP, TIP_DOWN };
static void tri(float cx, float cy, float w, float h, int tip, uint32_t col)
{
    const float l = cx - w / 2, r = cx + w / 2, t = cy - h / 2, b = cy + h / 2;
    const float xs[4][3] = {{l, l, r}, {r, r, l}, {l, r, cx}, {l, r, cx}};
    const float ys[4][3] = {{t, b, cy}, {t, b, cy}, {b, b, t}, {t, t, b}};
    gfx_poly(xs[tip], ys[tip], 3, col, 255);
}

/* Transport icons, h high, centred on cx, cy */
static void pb_icon(int which, float cx, float cy, float h, bool playing, uint32_t col)
{
    switch (which) {
    case PB_PLAY:
        if (playing) {
            gfx_fill((int)(cx - h * 0.35f), (int)(cy - h / 2), (int)(h * 0.25f), (int)h, col, 255);
            gfx_fill((int)(cx + h * 0.1f), (int)(cy - h / 2), (int)(h * 0.25f), (int)h, col, 255);
        } else {
            tri(cx + h * 0.05f, cy, h * 0.85f, h, TIP_RIGHT, col);
        }
        break;
    case PB_FF:
    case PB_REW: {
        const int tip = which == PB_FF ? TIP_RIGHT : TIP_LEFT;
        tri(cx - h * 0.3f, cy, h * 0.6f, h * 0.8f, tip, col);
        tri(cx + h * 0.3f, cy, h * 0.6f, h * 0.8f, tip, col);
        break;
    }
    case PB_NEXT:
    case PB_PREV: {
        const bool right = which == PB_NEXT;
        tri(cx + (right ? -h * 0.12f : h * 0.12f), cy, h * 0.7f, h, right ? TIP_RIGHT : TIP_LEFT, col);
        gfx_fill((int)(right ? cx + h * 0.28f : cx - h * 0.43f), (int)(cy - h / 2), (int)(h * 0.15f), (int)h, col, 255);
        break;
    }
    default:
        break;
    }
}

/* Clip List, right of the record button: the clips on the camera's cards. Its two words one over the other */
static void draw_play_button(const ui_model_t *m)
{
    const uint32_t col = connected(m) ? C_WHITE : C_DIM;
    shaded_box(PLAY_X, PLAY_Y, PLAY_W, PLAY_H, S(8), RING_T, C_RING);
    const gfx_font_t *f = L->f20;
    const int cx = PLAY_X + PLAY_W / 2, gap = S(7);
    const int base = PLAY_Y + (PLAY_H - 2 * f->cap_h - gap) / 2 + f->cap_h;
    gfx_text_at(f, cx, base, GFX_CENTER, "Clip", col, 255);
    gfx_text_at(f, cx, base + gap + f->cap_h, GFX_CENTER, "List", col, 255);
}

/* Recording time left: mm:ss under an hour ("41:31"), else h:mm:ss */
static void fmt_remaining(char *out, size_t size, int32_t s)
{
    if (s >= 3600) {
        snprintf(out, size, "%ld:%02ld:%02ld", (long)(s / 3600), (long)(s / 60 % 60), (long)(s % 60));
    } else {
        snprintf(out, size, "%02ld:%02ld", (long)(s / 60), (long)(s % 60));
    }
}


/* Movies go to this card (cardselection_movie): 0 card 1, 1 card 2 */
static bool slot_active(const ui_model_t *m, int slot)
{
    return connected(m) && m->cam.card_movie == slot;
}

/* The card is in the camera: the camera offers it for movies */
static bool slot_present(const ui_model_t *m, int slot)
{
    return connected(m) && (m->cam.cards & (1u << slot));
}

/* The R5 Mark II's cards: card 1 CFexpress (type B), card 2 SD */
enum { MEDIUM_CFEXPRESS, MEDIUM_SD };
static const char *const MEDIUM_LABELS[CAM_CARDS] = {"CFxpress", "SD"};

/* Width of a card: its name plus room for the connector or the cut corner */
static int card_w(int kind)
{
    return gfx_text_width(L->f13, MEDIUM_LABELS[kind]) + (kind == MEDIUM_SD ? S(16) : S(18));
}

/* The card as a small card with its name: CFexpress with its connector along one edge, SD with its cut corner.
   fill under the outline line; ink for the name and details */
static void card_icon(int kind, int x, int cy, uint32_t fill, uint8_t fill_a, uint32_t line, uint32_t ink)
{
    const int h = S(24), y = cy - h / 2, w = card_w(kind);
    int tx = x + w / 2;
    if (kind == MEDIUM_SD) {
        const float c = S(7), x1 = x + w, y1 = y + h;
        const float xs[5] = {x, x1 - c, x1, x1, x};
        const float ys[5] = {y, y, y + c, y1, y1};
        gfx_poly(xs, ys, 5, fill, fill_a);
        for (int i = 0; i < 5; i++) {
            gfx_line(xs[i], ys[i], xs[(i + 1) % 5], ys[(i + 1) % 5], 2.0f, line, 255);
        }
    } else {
        gfx_rrect(x, y, w, h, S(3), fill, fill_a);
        gfx_rrect_stroke(x, y, w, h, S(3), 2, line, 255);
        gfx_rrect(x + S(4), y + S(5), S(4), h - S(10), S(1), ink, 255);
        tx = x + S(8) + (w - S(8)) / 2;
    }
    gfx_text_at(L->f13, tx, cy + L->f13->cap_h / 2, GFX_CENTER, MEDIUM_LABELS[kind], ink, 255);
}

/* A row per card, level with the record button: the card, then the recording time left on the card movies go
   to (the camera reports none for the other). That card is yellow with a green dot beside it, as on
   MagicPilot_Remote; both red while recording */
static void draw_slots(const ui_model_t *m)
{
    const int col = card_w(MEDIUM_CFEXPRESS);   /* the widest card; the SD card centred in its column */
    const int x0 = SLOT_X + S(14);              /* after the dot */
    for (int i = 0; i < CAM_CARDS; i++) {
        const int cy = REC_CY - SLOT_DY / 2 + i * SLOT_DY;
        const int x = x0 + (col - card_w(i)) / 2;
        /* Cards the camera did not report on are drawn as present */
        const bool present = slot_present(m, i) || (connected(m) && m->cam.card_movie < 0);
        if (slot_active(m, i)) {
            const uint32_t c = recording(m) ? C_RED : C_ORANGE;
            gfx_circle(x - S(8), cy, S(4), recording(m) ? C_RED : C_GREEN, 255);
            card_icon(i, x, cy, c, 255, c, recording(m) ? C_WHITE : 0x000000);
        } else {
            card_icon(i, x, cy, 0, SHADE_A, present ? C_WHITE : C_GREY, present ? C_WHITE : C_DIM);
        }
        char text[16] = "";
        uint32_t col_text = C_DIM;
        if (!connected(m)) {
            strcpy(text, "--");
        } else if (m->cam.card_movie < 0) {
            /* The camera did not say which card: the time left between the two (below) */
        } else if (!present) {
            strcpy(text, "No Card");
        } else if (m->cam.slot_remaining[i] >= 0) {
            fmt_remaining(text, sizeof(text), m->cam.slot_remaining[i]);
            col_text = C_WHITE;
        }
        gfx_text(L->f20, x0 + col + S(8), cy + L->f20->cap_h / 2, text, col_text, 255);
    }
    if (connected(m) && m->cam.card_movie < 0 && m->cam.recordable >= 0) {
        char text[16];
        fmt_remaining(text, sizeof(text), m->cam.recordable);
        gfx_text(L->f20, x0 + col + S(8), REC_CY + L->f20->cap_h / 2, text, C_WHITE, 255);
    }
}

/* Record button: a red dot in a ring, the ring red and the dot bigger while recording */
static void draw_record(const ui_model_t *m)
{
    const bool rec = recording(m);
    gfx_circle(REC_CX, REC_CY, S(32), C_NAVY, 235);
    gfx_ring(REC_CX, REC_CY, S(33), RING_T, rec ? C_RED : C_RING, 255);
    gfx_circle(REC_CX, REC_CY, rec ? S(17) : S(15), C_RED, 255);
}

void ui_m5bat_text(const ui_model_t *m, char *out, size_t size)
{
    if (m->m5_external) {
        snprintf(out, size, "USB-C");
    } else if (m->m5_mv <= 0) {
        snprintf(out, size, "--");
    } else if (m->set.m5bat_voltage) {
        snprintf(out, size, "%d.%02dV", m->m5_mv / 1000, (m->m5_mv % 1000) / 10);
    } else {
        snprintf(out, size, "%d%%", m->m5_pct);
    }
}

void ui_draw_record(const ui_model_t *m)
{
    tiles_stale();
    if (m->popup != POP_NONE || m->page != PAGE_NONE) {
        return;
    }
    use_layout(m);
    gfx_clear(REC_CX - S(40), BOT_Y, S(80), H - BOT_Y);
    draw_record(m);
}

void ui_draw_slots(const ui_model_t *m)
{
    tiles_stale();
    if (m->popup != POP_NONE || m->page != PAGE_NONE) {
        return;
    }
    use_layout(m);
    gfx_clear(SLOT_X - 8, BOT_Y, SLOT_W + 16, H - BOT_Y);
    draw_slots(m);
}

void ui_preset_name(const ui_model_t *m, int i, char *out, size_t size)
{
    if (m->presets[i].name[0]) {
        snprintf(out, size, "%s", m->presets[i].name);
    } else {
        snprintf(out, size, "Preset %d", i + 1);
    }
}

/* Shortens s (with room for 3 more bytes) with an ellipsis until it is at most max_w wide */
static void fit_text(const gfx_font_t *f, char *s, int max_w)
{
    size_t n = strlen(s);
    while (gfx_text_width(f, s) > max_w) {
        /* Drop the ellipsis and one more character (all bytes of it), then put the ellipsis back */
        if (n >= 3 && strcmp(s + n - 3, "…") == 0) {
            n -= 3;
        }
        if (n == 0) {
            break;
        }
        do {
            n--;
        } while (n > 0 && ((uint8_t)s[n] & 0xC0) == 0x80);
        strcpy(s + n, "…");
        n += 3;
    }
}

/* Preset button left of the record button: "Preset Menu", or the loaded preset's name */
static void draw_preset_button(const ui_model_t *m)
{
    gfx_text(L->f15, PRESET_X, L->label_y, "PRESET", C_WHITE, 255);
    gfx_rrect(PRESET_X, PRESET_Y, PRESET_W, PRESET_H, S(10), C_NAVY, 255);
    gfx_rrect_stroke(PRESET_X, PRESET_Y, PRESET_W, PRESET_H, S(10), 2, 0xD8D8D8, 255);
    const int cx = PRESET_X + PRESET_W / 2, cy = PRESET_Y + PRESET_H / 2;
    if (m->preset_active < 0) {
        gfx_text_at(L->f20, cx, cy + L->f20->cap_h / 2, GFX_CENTER, "Preset Menu", C_WHITE, 255);
        return;
    }
    char name[UI_PRESET_NAME_MAX + 8];
    ui_preset_name(m, m->preset_active, name, sizeof(name));
    const int max_w = PRESET_W - S(14);
    /* As large as it fits, smaller for longer names, shortened only beyond that */
    const gfx_font_t *f = gfx_text_width(L->f26, name) <= max_w   ? L->f26
                          : gfx_text_width(L->f20, name) <= max_w ? L->f20
                                                                   : L->f15;
    fit_text(f, name, max_w);
    gfx_text_at(f, cx, cy + f->cap_h / 2, GFX_CENTER, name, C_WHITE, 255);
}

void ui_draw_preset_name(const ui_model_t *m)
{
    tiles_stale();
    if (m->popup != POP_NONE || m->page != PAGE_NONE) {
        return;
    }
    use_layout(m);
    gfx_clear(PRESET_X - 8, BOT_Y, PRESET_W + 16, H - BOT_Y);
    draw_preset_button(m);
}

/* Focus percentage and slider: what changes while focusing */
static void draw_focus_value(const ui_model_t *m)
{
    const bool known = connected(m);
    char t[8] = "--";
    if (known) {
        snprintf(t, sizeof(t), "%d%%", (m->cam.focus * 100 + CAM_FOCUS_MAX / 2) / CAM_FOCUS_MAX);
    }
    gfx_text_at(L->f15, FOCUS_X1, L->focus_label_y, GFX_RIGHT, t, C_WHITE, 255);
    const int w = FOCUS_X1 - FOCUS_X0;
    gfx_set(FOCUS_X0, FOCUS_Y, w, FOCUS_H, 0, SHADE_A);
    gfx_rrect_stroke(FOCUS_X0, FOCUS_Y, w, FOCUS_H, 2, 2, C_GREY, 255);
    if (known) {
        /* The white marker over the grey frame */
        const int pos = m->cam.focus * (w - 4) / CAM_FOCUS_MAX;
        if (pos > 0) {
            gfx_fill(FOCUS_X0 + 2, FOCUS_Y + 2, pos, FOCUS_H - 4, C_ORANGE_DIM, 255);
        }
        gfx_fill(FOCUS_X0 + 2 + pos - S(3), FOCUS_Y - S(3), S(6), FOCUS_H + S(6), C_WHITE, 255);
    }
}

/* Focus slider and AF button right of the card slots, like MagicPilot_Remote's focus page */
static void draw_focus(const ui_model_t *m)
{
    gfx_text(L->f15, FOCUS_X0, L->focus_label_y, "FOCUS", C_WHITE, 255);
    draw_focus_value(m);
    gfx_text(L->f13, FOCUS_X0, FOCUS_Y + FOCUS_H + S(17), "NEAR", C_LABEL, 255);
    gfx_text_at(L->f13, FOCUS_X1, FOCUS_Y + FOCUS_H + S(17), GFX_RIGHT, "FAR", C_LABEL, 255);
    shaded_box(AF_X, AF_Y, AF_W, AF_H, S(8), 2, C_GREY);
    gfx_text_at(L->f26, AF_X + AF_W / 2, AF_Y + AF_H / 2 + L->f26->cap_h / 2, GFX_CENTER, "AF", C_WHITE, 255);
}

void ui_draw_focus(const ui_model_t *m)
{
    tiles_stale();
    if (m->popup != POP_NONE || m->page != PAGE_NONE) {
        return;
    }
    /* Just the percentage and the slider (with the knob's overhang): a drag redraws this often */
    use_layout(m);
    gfx_clear(FOCUS_X1 - S(70), L->focus_label_y - S(18), S(78), S(22));
    gfx_clear(FOCUS_X0 - 4, FOCUS_Y - S(4), FOCUS_X1 - FOCUS_X0 + 8, FOCUS_H + S(8));
    draw_focus_value(m);
}

float ui_focus_frac_at(const ui_model_t *m, int x)
{
    use_layout(m);
    return clamp01((float)(x - FOCUS_X0) / (FOCUS_X1 - FOCUS_X0));
}

const char *ui_codec_name(int codec)
{
    static const char *const names[4] = {"DNG", "DNxHD", "ProRes", "BRAW"};
    return codec >= 0 && codec < 4 ? names[codec] : NULL;
}

/* Codec and quality, e.g. "BRAW 3:1" or "ProRes HQ"; "" if unknown */
static void fmt_codec(int8_t codec, int8_t variant, char *out, size_t size)
{
    const char *name = ui_codec_name(codec);
    out[0] = 0;
    if (!name) {
        return;
    }
    const char *q = "";
    for (int i = 0; i < UI_CODEC_COUNT; i++) {
        if (UI_CODECS[i].codec == codec && UI_CODECS[i].variant == variant) {
            q = UI_CODECS[i].label;
        }
    }
    snprintf(out, size, "%s %s", name, q);
}

/* Resolution, e.g. "6K" or "4K DCI", else the size in pixels; "" if unknown */
static void format_resolution(const cam_state_t *c, char *out, size_t size)
{
    ui_fmt_resolution(c->have_format ? c->width : 0, c->height, out, size);
}

/*
 * Recording format: codec and quality, resolution, dynamic range, white on 50 % black. Opens the
 * menu where they are set.
 */
static void draw_format(const ui_model_t *m)
{
    gfx_text(L->f15, FMT_X, L->label_y, FMT_TITLE, C_WHITE, 255);
    gfx_rrect(FMT_X, FMT_Y, FMT_W, FMT_H, S(6), 0, SHADE_A);
    if (!m->live) {
        /* On the black screen without live view the box needs an edge to read as a button */
        gfx_rrect_stroke(FMT_X, FMT_Y, FMT_W, FMT_H, S(6), 2, C_GREY, 255);
    }
    /* The camera's movie format; its size; frame rate and compression, and HDR PQ when on */
    char codec[32] = "", res[24] = "", range[40] = "–";
    const cam_rec_t *r = &m->cam.rec;
    if (connected(m) && r->format >= 0) {
        fmt_movie_format(r->formats[r->format], true, codec, sizeof(codec));
    }
    if (connected(m) && r->quality >= 0) {
        fmt_quality_size(&r->qualities[r->quality], res, sizeof(res));
        fmt_quality_coding(&r->qualities[r->quality], range, sizeof(range));
        if (r->sw[CAM_SW_HDR].on == 1) {
            strlcat(range, " PQ", sizeof(range));
        }
    }
    const int cx = FMT_X + FMT_W / 2, max_w = FMT_W - S(12);
    if (!codec[0]) {
        strcpy(codec, "–");
    }
    if (!res[0]) {
        strcpy(res, "–");
    }
    fit_text(L->fmt_small, codec, max_w);
    gfx_text_at(L->fmt_small, cx, FMT_Y + L->fmt_y1, GFX_CENTER, codec, C_WHITE, 255);
    const gfx_font_t *f = gfx_text_width(L->fmt_big, res) <= max_w ? L->fmt_big : L->f15;
    fit_text(f, res, max_w);
    gfx_text_at(f, cx, FMT_Y + L->fmt_y2, GFX_CENTER, res, C_WHITE, 255);
    fit_text(L->fmt_small, range, max_w);
    gfx_text_at(L->fmt_small, cx, FMT_Y + L->fmt_y3, GFX_CENTER, range, C_WHITE, 255);
}

void ui_draw_format(const ui_model_t *m)
{
    tiles_stale();
    if (m->popup != POP_NONE || m->page != PAGE_NONE || m->set.simple_view) {
        return;
    }
    /* With the title above the box */
    use_layout(m);
    gfx_clear(FMT_X - 4, BOT_Y, PRESET_X - 8 - (FMT_X - 4), H - BOT_Y);
    draw_format(m);
}

/* The bottom bar without a panel: no background, like on the camera */
static void draw_bottom_bar(const ui_model_t *m)
{
    draw_preset_button(m);
    draw_record(m);
    draw_slots(m);
    draw_play_button(m);
    if (!m->set.simple_view) {
        draw_format(m);
    }
    draw_focus(m);
}

/* ---- Playback: the clip shown (its thumbnail in place of the live view) above LIVE, previous, next and LIST ---- */

#define PB_BTN_W        S(150)
#define PB_BTN_H        S(52)
#define PB_GAP          S(20)
#define PB_LIVE_X       S(16)
#define PB_SIDE_W       S(130)                      /* LIVE on the left, LIST on the right */
#define PB_LIST_X       (W - S(16) - PB_SIDE_W)

/* Left edge of PB_PREV or PB_NEXT, centred as a pair */
static int pb_x(int i)
{
    return W / 2 - PB_BTN_W - PB_GAP / 2 + (i == PB_NEXT ? PB_BTN_W + PB_GAP : 0);
}

/* The clip before or after the one shown, in the order they were recorded (the list is newest first); -1 if none */
static int pb_neighbour(const ui_model_t *m, int b)
{
    const int i = m->clip_shown + (b == PB_PREV ? 1 : -1);
    return m->clip_shown >= 0 && i >= 0 && i < m->clip_n ? i : -1;
}

/* Where playback button b is (ui_pb_t: LIVE, PREV, NEXT or LIST) */
static void pb_button_rect(int b, int *x, int *y, int *w, int *h)
{
    *x = b == PB_LIVE ? PB_LIVE_X : b == PB_LIST ? PB_LIST_X : pb_x(b);
    *w = b == PB_LIVE || b == PB_LIST ? PB_SIDE_W : PB_BTN_W;
    *y = ROW_CY - PB_BTN_H / 2;
    *h = PB_BTN_H;
}

/* A playback button's box: pressed (C_DOWN, outlined white), or shaded, outlined grey (dark grey: nothing to go to) */
static void pb_box(const ui_model_t *m, int b, bool enabled)
{
    int x, y, w, h;
    pb_button_rect(b, &x, &y, &w, &h);
    if (is_down(m, HIT_PLAYBACK, b)) {
        gfx_rrect(x, y, w, h, S(8), C_DOWN, 255);
        gfx_rrect_stroke(x, y, w, h, S(8), 2, C_DOWN_LINE, 255);
    } else {
        shaded_box(x, y, w, h, S(8), 2, enabled ? C_GREY : C_DARK_GREY);
    }
}

/* Playback panel in place of the bottom bar: the clip shown, then LIVE, previous, next and LIST */
static void draw_playback(const ui_model_t *m)
{
    /* Info row: the clip's name, when it was recorded, its card, and where it is in the list */
    gfx_set(0, PRE_Y, W, ROW_Y - PRE_Y, 0, PRESET_A);
    gfx_fill(0, ROW_Y - 1, W, 1, C_WHITE, 120);
    const int cy = (PRE_Y + ROW_Y) / 2, i = m->clip_shown;
    gfx_text(L->f13, S(16), cy - S(8), "CLIP ON THE CAMERA (ITS THUMBNAIL)", C_LABEL, 255);
    if (i >= 0 && i < m->clip_n) {
        const cam_clip_t *c = &m->clips[i];
        int x = S(16);
        x += gfx_text(L->f20, x, cy + S(16), c->name, C_WHITE, 255) + S(24);
        if (c->when[0]) {
            x += gfx_text(L->f20, x, cy + S(16), c->when, C_LABEL, 255) + S(24);
        }
        gfx_text(L->f20, x, cy + S(16), c->card == 1 ? "CFxpress" : "SD", C_LABEL, 255);
        char t[16];
        snprintf(t, sizeof(t), "%d / %d", i + 1, m->clip_n);
        gfx_text_at(L->f20, W - S(16), cy + S(16), GFX_RIGHT, t, C_WHITE, 255);
    }

    /* LIVE, the clip before and after, LIST */
    gfx_set(0, ROW_Y, W, H - ROW_Y, 0, SHADE_A);
    pb_box(m, PB_LIVE, true);
    gfx_text_at(L->f20, PB_LIVE_X + PB_SIDE_W / 2, ROW_CY + L->f20->cap_h / 2, GFX_CENTER, "LIVE", C_WHITE, 255);
    pb_box(m, PB_LIST, true);
    gfx_text_at(L->f20, PB_LIST_X + PB_SIDE_W / 2, ROW_CY + L->f20->cap_h / 2, GFX_CENTER, "LIST", C_WHITE, 255);
    for (int b = PB_PREV; b <= PB_NEXT; b += PB_NEXT - PB_PREV) {
        /* Pressed, it stays lit while it shows the last clip it went to */
        const bool lit = pb_neighbour(m, b) >= 0 || is_down(m, HIT_PLAYBACK, b);
        pb_box(m, b, lit);
        pb_icon(b, pb_x(b) + PB_BTN_W / 2.0f, ROW_CY, S(22), false, lit ? C_WHITE : C_DIM);
    }
}

/* ---- Parameter panels ---- */

typedef struct {
    int slider_x0, slider_x1;   /* slider_x1 = 0: no slider */
    int val_x[2];               /* centres of the value steppers, 0 = none */
    int toggle_x;               /* 0 = no toggle */
    const char *toggle_label;
    int presets;                /* number of cells in the presets row */
} row_layout_t;

/* Where the open panel's control row has its slider, steppers and switch, and how many presets go above it */
static row_layout_t row_layout(const ui_model_t *m)
{
    row_layout_t l = {0};
    switch (m->popup) {
    case POP_ISO:
        /* Not while the camera takes AUTO only (its shooting mode sets ISO): a note instead */
        if (!connected(m) || m->cam.iso_numbers != 0) {
            l = (row_layout_t){40, 930, {1105, 0}, 0, NULL, UI_ISO_PRESET_COUNT};
        }
        break;
    case POP_IRIS:
        /* The camera's shooting mode decides what runs automatically (MODE panel) */
        l = (row_layout_t){40, 640, {800, 0}, 0, NULL, 0};
        break;
    case POP_SHUTTER:
        l = (row_layout_t){0, 0, {170, 0}, 0, NULL, 0};
        break;
    case POP_FPS:
        l = (row_layout_t){40, 640, {820, 0}, 1130, "OFF SPEED",
                           ui_off_speed(m) ? ui_offspeed_preset_count(&m->cam) : 0};
        break;
    case POP_WB:
        /* The colour temperature; the shift has a row of its own above the presets */
        l = (row_layout_t){40, 930, {1105, 0}, 0, NULL, UI_WB_PRESET_COUNT};
        break;
    case POP_EV:
        /* Only where the camera takes a change (not in M with a fixed ISO) */
        if (connected(m) && m->cam.ev_n >= 2) {
            l = (row_layout_t){40, 930, {1105, 0}, 0, NULL, 0};
        }
        break;
    case POP_TOOLS:
        /* Guides: opacity, ratio and switch; brightness: no switch; grid and safe area: no slider */
        switch (m->tool) {
        case TOOL_GUIDES:     l = (row_layout_t){230, 900, {1105, 0}, 40, NULL, TOOL_COUNT}; break;
        case TOOL_BRIGHTNESS: l = (row_layout_t){230, 900, {1105, 0}, 0, NULL, TOOL_COUNT}; break;
        default:              l = (row_layout_t){0, 0, {1105, 0}, 40, NULL, TOOL_COUNT}; break;
        }
        break;
    default:
        break;
    }
    return l;
}

int ui_nearest_index(const int32_t *list, int n, int32_t v)
{
    int best = 0;
    int32_t dist = INT32_MAX;
    for (int i = 0; i < n; i++) {
        const int32_t d = list[i] > v ? list[i] - v : v - list[i];
        if (d < dist) {
            dist = d;
            best = i;
        }
    }
    return best;
}

/* Off-speed in the FPS panel: the project frame rate gets a row of its own above the presets, its
   slider and stepper where the off-speed ones are */
#define PROJ_H          S(76)
#define PROJ_Y          (PRE_Y - PROJ_H)
#define PROJ_CY         (PROJ_Y + PROJ_H / 2 + S(6))

/* The open panel has that row: the FPS panel while recording off-speed */
static bool proj_row(const ui_model_t *m)
{
    return m->popup == POP_FPS && ui_off_speed(m);
}

/* Slider position of the project frame rate among those the resolution allows, 0..1 */
static float project_frac(const cam_state_t *c)
{
    const int n = ui_project_fps_count(c);
    return n > 1 ? (float)ui_project_fps_index(c) / (n - 1) : 0;
}

/* Slider position of the current value, 0..1 */
static float slider_frac(const ui_model_t *m)
{
    const cam_state_t *c = &m->cam;
    switch (m->popup) {
    case POP_ISO:
        return c->iso > 0 ? (float)ui_nearest_index(UI_ISO_STEPS, UI_ISO_STEP_COUNT, c->iso) / (UI_ISO_STEP_COUNT - 1) : 0;
    case POP_IRIS:
        /* Open on the left, like the camera */
        if (c->have_iris_norm) {
            return c->iris_norm / 2048.0f;
        }
        if (c->have_iris) {
            /* f/1.4 .. f/22 */
            return (c->iris_av / 2048.0f - 0.97f) / (8.92f - 0.97f);
        }
        return 0;
    case POP_FPS:
        if (ui_off_speed(m)) {
            return (float)(c->sensor_fps - UI_OFFSPEED_MIN) / (ui_max_fps(c) - UI_OFFSPEED_MIN);
        }
        return project_frac(c);
    case POP_WB:
        return c->have_wb ? (float)(c->wb_kelvin - UI_WB_MIN) / (UI_WB_MAX - UI_WB_MIN) : 0;
    case POP_EV:
        return c->ev_n >= 2 && c->ev_i >= 0 ? (float)c->ev_i / (c->ev_n - 1) : 0.5f;
    case POP_TOOLS:
        return m->tool == TOOL_GUIDES ? m->set.guide_opacity / 100.0f : (m->set.brightness - 10) / 90.0f;
    default:
        return 0;
    }
}

/* One axis of the white balance shift as Canon writes it: B or A (axis 0), M or G (axis 1) and the amount; "0" */
static void fmt_shift_axis(int axis, int v, char *out, size_t size)
{
    static const char letters[2][2] = {{'B', 'A'}, {'M', 'G'}};
    if (v == 0) {
        snprintf(out, size, "0");
    } else {
        snprintf(out, size, "%c%d", letters[axis][v > 0], abs(v));
    }
}

/* Text of the value stepper i of a panel; also the status bar's values. White balance: 0 the colour temperature
   (or the camera's other white balance), 1 the shift ("A2,G1"), 2 and 3 its axes */
static void value_text(const ui_model_t *m, ui_popup_t popup, int i, char *out, size_t size)
{
    const cam_state_t *c = &m->cam;
    const bool on = connected(m);
    strcpy(out, "--");
    switch (popup) {
    case POP_ISO:
        if (on && c->iso > 0) {
            snprintf(out, size, "%ld", (long)c->iso);
        } else if (on && c->iso_str[0]) {
            snprintf(out, size, "AUTO");
        }
        break;
    case POP_MODE:
        if (on && c->mode[0]) {
            snprintf(out, size, "%s", c->mode);
        }
        break;
    case POP_EV:
        if (on && c->ev[0]) {
            snprintf(out, size, "%s", c->ev);
        }
        break;
    case POP_IRIS:
        if (on && c->av_str[0]) {
            snprintf(out, size, "%s", c->av_str);
        } else if (on && c->have_iris) {
            cam_fmt_iris(out, size, c->iris_av);
        }
        break;
    case POP_SHUTTER:
        if (on) {
            fmt_cam_shutter(c, out, size);
        }
        break;
    case POP_FPS:
        if (on && c->have_format) {
            if (ui_off_speed(m)) {
                snprintf(out, size, "%d", c->sensor_fps);
            } else {
                cam_fmt_fps(out, size, c->file_fps, c->format_flags & CAM_FMT_FILE_MRATE);
            }
        }
        break;
    case POP_WB:
        if (i == 0 && on && c->have_wb) {
            if (c->wb_label[0]) {
                snprintf(out, size, "%s", c->wb_label);
            } else {
                snprintf(out, size, "%dK", c->wb_kelvin);
            }
        } else if (i >= 1 && on && c->have_wb_shift) {
            char a[8], b[8];
            fmt_shift_axis(0, c->wb_shift[0], a, sizeof(a));
            fmt_shift_axis(1, c->wb_shift[1], b, sizeof(b));
            if (i == 1) {
                snprintf(out, size, "%s,%s", a, b);
            } else {
                snprintf(out, size, "%s", i == 2 ? a : b);
            }
        }
        break;
    case POP_TOOLS:
        switch (m->tool) {
        case TOOL_GUIDES:     snprintf(out, size, "%s", UI_GUIDE_RATIOS[m->set.guide_ratio].label); break;
        case TOOL_GRID:       snprintf(out, size, "%s", m->set.grid_style == 0 ? "Thirds" : m->set.grid_style == 1 ? "Cross" : "Both"); break;
        case TOOL_SAFE:       snprintf(out, size, "%d%%", m->set.safe_pct); break;
        case TOOL_BRIGHTNESS: snprintf(out, size, "%d%%", m->set.brightness); break;
        default: break;
        }
        break;
    default:
        break;
    }
}

/* The open panel's switch is on: off-speed, or the tool's overlay */
static bool toggle_state(const ui_model_t *m)
{
    switch (m->popup) {
    case POP_FPS:     return ui_off_speed(m);
    case POP_TOOLS:
        return ui_mon_state(m, m->tool == TOOL_GUIDES ? MON_GUIDE : m->tool == TOOL_GRID ? MON_GRID : MON_SAFE_AREA);
    default:          return false;
    }
}

/* Index of the highlighted preset, -1 = none */
static int preset_selected(const ui_model_t *m)
{
    const cam_state_t *c = &m->cam;
    if (!connected(m) && m->popup != POP_TOOLS) {
        return -1;
    }
    switch (m->popup) {
    case POP_ISO:
        for (int i = 0; i < UI_ISO_PRESET_COUNT; i++) {
            if (UI_ISO_PRESETS[i] ? UI_ISO_PRESETS[i] == c->iso : strcmp(c->iso_str, "auto") == 0) {
                return i;
            }
        }
        return -1;
    case POP_WB:
        /* The camera's white balance: K also for its other colour temperatures (colortemp2 ...) */
        if (!c->have_wb) {
            return -1;
        }
        for (int i = 0; i < UI_WB_PRESET_COUNT; i++) {
            const char *mode = UI_WB_PRESETS[i].mode;
            if (strcmp(c->wb_mode, mode) == 0 ||
                (UI_WB_PRESETS[i].kelvin < 0 && strncmp(c->wb_mode, mode, strlen(mode)) == 0)) {
                return i;
            }
        }
        return -1;
    case POP_FPS:
        for (int i = 0; i < ui_offspeed_preset_count(c); i++) {
            if (UI_OFFSPEED_PRESETS[i] == c->sensor_fps) {
                return i;
            }
        }
        return -1;
    case POP_TOOLS:
        return m->tool;
    default:
        return -1;
    }
}

/* Outline of overlapping circles {x, y, r} standing on a flat base: each circle's arc outside the others */
static void cloud_outline(const float (*c)[3], int n, float base, uint32_t col)
{
    for (int i = 0; i < n; i++) {
        float px = 0, py = 0;
        bool prev = false;
        for (int k = 0; k <= 48; k++) {
            const float a = k * 2 * 3.14159f / 48;
            const float x = c[i][0] + c[i][2] * cosf(a), y = c[i][1] + c[i][2] * sinf(a);
            bool out = y <= base + 0.5f;
            for (int j = 0; j < n && out; j++) {
                out = j == i || hypotf(x - c[j][0], y - c[j][1]) > c[j][2] - 0.3f;
            }
            if (out && prev) {
                gfx_line(px, py, x, y, 2, col, 255);
            }
            px = x;
            py = y;
            prev = out;
        }
    }
    gfx_line(c[0][0], base, c[n - 1][0], base, 2, col, 255);
}

/* White balance preset icons, after the camera's */
static void wb_icon(int i, int cx, int cy, uint32_t col)
{
    switch (i) {
    case 0:     /* sun */
        gfx_ring(cx, cy, 8, 2, col, 255);
        for (int k = 0; k < 8; k++) {
            const float a = k * 3.14159f / 4;
            gfx_line(cx + 12 * cosf(a), cy + 12 * sinf(a), cx + 16 * cosf(a), cy + 16 * sinf(a), 2, col, 255);
        }
        break;
    case 1:     /* bulb */
        gfx_ring(cx, cy - 3, 8, 2, col, 255);
        gfx_fill(cx - 4, cy + 7, 8, 2, col, 255);
        gfx_fill(cx - 3, cy + 11, 6, 2, col, 255);
        for (int k = 0; k < 5; k++) {
            const float a = 3.14159f + k * 3.14159f / 4;
            gfx_line(cx + 12 * cosf(a), cy - 3 + 12 * sinf(a), cx + 16 * cosf(a), cy - 3 + 16 * sinf(a), 2, col, 255);
        }
        break;
    case 2:     /* fluorescent tube */
        gfx_rrect_stroke(cx - 16, cy - 5, 32, 10, 5, 2, col, 255);
        for (int k = -1; k <= 1; k++) {
            gfx_line(cx + k * 9, cy - 9, cx + k * 11, cy - 14, 2, col, 255);
            gfx_line(cx + k * 9, cy + 9, cx + k * 11, cy + 14, 2, col, 255);
        }
        break;
    case 3: {   /* shade: a house with a long roof to the right, hatched beneath it */
        gfx_line(cx - 15, cy - 1, cx - 6, cy - 13, 2, col, 255);
        gfx_line(cx - 6, cy - 13, cx + 16, cy + 6, 2, col, 255);
        gfx_line(cx - 13, cy - 3, cx - 13, cy + 12, 2, col, 255);
        gfx_line(cx - 13, cy + 12, cx + 16, cy + 12, 2, col, 255);
        for (int k = 0; k < 4; k++) {
            gfx_line(cx - 2 + k * 5, cy + 11, cx + 3 + k * 5, cy + 3, 1.6f, col, 255);
        }
        break;
    }
    case 4: {   /* cloud */
        const float c[3][3] = {{cx - 9.0f, cy + 3.0f, 6}, {cx, cy - 2.0f, 9}, {cx + 9.0f, cy + 2.0f, 7}};
        cloud_outline(c, 3, cy + 9.0f, col);
        break;
    }
    default:    /* CWB and AWB, boxed as on the camera */
        gfx_rrect_stroke(cx - 22, cy - 12, 44, 24, 3, 2, col, 255);
        gfx_text_at(&font_13b, cx, cy + 5, GFX_CENTER, UI_WB_PRESETS[i].label, col, 255);
        break;
    }
}

/* Tool icons of the tools panel */
static void tool_icon(int i, int cx, int cy, uint32_t col)
{
    switch (i) {
    case TOOL_GUIDES:
        gfx_rrect_stroke(cx - 16, cy - 11, 32, 22, 3, 2, col, 255);
        gfx_fill(cx - 16, cy - 7, 32, 2, col, 255);
        gfx_fill(cx - 16, cy + 5, 32, 2, col, 255);
        break;
    case TOOL_GRID:
        gfx_rrect_stroke(cx - 16, cy - 11, 32, 22, 2, 2, col, 255);
        for (int k = 1; k <= 2; k++) {
            gfx_fill(cx - 16 + 32 * k / 3 - 1, cy - 11, 2, 22, col, 255);
            gfx_fill(cx - 16, cy - 11 + 22 * k / 3 - 1, 32, 2, col, 255);
        }
        break;
    case TOOL_SAFE:
        gfx_rrect_stroke(cx - 16, cy - 11, 32, 22, 3, 2, col, 255);
        gfx_rrect_stroke(cx - 9, cy - 5, 18, 10, 1, 2, col, 255);
        break;
    default:    /* brightness */
        gfx_circle(cx, cy, 6, col, 255);
        for (int k = 0; k < 8; k++) {
            const float a = k * 3.14159f / 4;
            gfx_line(cx + 10 * cosf(a), cy + 10 * sinf(a), cx + 14 * cosf(a), cy + 14 * sinf(a), 2.4f, col, 255);
        }
        break;
    }
}

/* A choice in a panel, centred on cx: orange and underlined while it is the current one, as the menus' selection */
static void choice_text(int cx, int base, int line_y, const char *t, bool current)
{
    gfx_text_at(L->f26, cx, base, GFX_CENTER, t, current ? C_ORANGE : C_WHITE, 255);
    if (current) {
        const int tw = gfx_text_width(L->f26, t);
        gfx_fill(cx - tw / 2, line_y, tw, S(3), C_ORANGE, 255);
    }
}

/* dy: moved down, while the FPS panel's rows slide */
static void draw_presets(const ui_model_t *m, int n, int dy)
{
    gfx_set(0, PRE_Y + dy, W, ROW_Y - PRE_Y, 0, PRESET_A);
    const int sel = preset_selected(m);
    const int cw = W / n;
    const int cy = (PRE_Y + ROW_Y) / 2 + dy;
    for (int i = 0; i < n; i++) {
        const int cx = i * cw + cw / 2;
        /* The current one in yellow and underlined, as the menus' selection */
        const uint32_t col = i == sel ? C_ORANGE : C_WHITE;
        if (m->popup == POP_WB || m->popup == POP_TOOLS) {
            if (m->popup == POP_WB) {
                wb_icon(i, cx, cy, col);
            } else {
                tool_icon(i, cx, cy, col);
            }
            if (i == sel) {
                gfx_fill(cx - S(20), cy + S(20), S(40), S(3), C_ORANGE, 255);
            }
            continue;
        }
        char t[12];
        const long v = m->popup == POP_ISO ? UI_ISO_PRESETS[i] : UI_OFFSPEED_PRESETS[i];
        if (v) {
            snprintf(t, sizeof(t), "%ld", v);
        } else {
            strcpy(t, "AUTO");      /* ISO */
        }
        choice_text(cx, cy + S(10), cy + S(17), t, i == sel);
    }
    gfx_fill(0, ROW_Y - 1 + dy, W, 1, C_WHITE, 120);
}

/* The FPS panel's rows above its own: what the FPS panel cleared above the bottom bar, cleared once more
   after it closes */
static int s_proj_y0 = -1, s_proj_y1;

/* The FPS panel's off-speed rows: the project frame rate and the off-speed presets. They slide up from
   behind the panel's row as off-speed goes on, and back down as it goes off */
static void draw_fps_rows(const ui_model_t *m, const row_layout_t *l)
{
    const cam_state_t *c = &m->cam;
    /* fps_rows moves at an even pace; eased, the rows slow down as they reach the top and leave it slowly */
    const float e = 1.0f - (1.0f - m->fps_rows) * (1.0f - m->fps_rows);
    const int dy = (int)lroundf((1.0f - e) * (ROW_Y - PROJ_Y));
    gfx_clip(0, 0, W, ROW_Y);
    gfx_set(0, PROJ_Y + dy, W, PROJ_H, 0, SHADE_A);
    gfx_fill(0, PRE_Y - 1 + dy, W, 1, C_WHITE, 120);
    gfx_text(L->f13, l->slider_x0, PROJ_CY - S(22) + dy, "PROJECT FRAME RATE", C_WHITE, 255);
    slider(l->slider_x0, l->slider_x1, PROJ_CY + dy, project_frac(c));
    char t[16] = "--";
    if (connected(m) && c->have_format) {
        cam_fmt_fps(t, sizeof(t), c->file_fps, c->format_flags & CAM_FMT_FILE_MRATE);
    }
    stepper(l->val_x[0], PROJ_CY + dy, t);
    const int n = ui_offspeed_preset_count(c);
    if (n > 0) {
        draw_presets(m, n, dy);
    }
    gfx_clip_reset();
}

/* The white balance panel's shift row, above its presets: blue/amber and magenta/green, each with a stepper */
#define SHIFT_CX(i)     ((i) == 0 ? W / 4 : W * 3 / 4)

static void draw_shift_row(const ui_model_t *m)
{
    static const char *const labels[2] = {"WB SHIFT  BLUE / AMBER", "WB SHIFT  MAGENTA / GREEN"};
    gfx_set(0, PROJ_Y, W, PROJ_H, 0, SHADE_A);
    gfx_fill(0, PRE_Y - 1, W, 1, C_WHITE, 120);
    for (int i = 0; i < 2; i++) {
        char t[8];
        value_text(m, POP_WB, 2 + i, t, sizeof(t));
        gfx_text_at(L->f13, SHIFT_CX(i), PROJ_CY - S(22), GFX_CENTER, labels[i], C_WHITE, 255);
        stepper(SHIFT_CX(i), PROJ_CY, t);
    }
}

/* The camera's shooting modes in the control row, its own in yellow; a hint where it offers none */
static void draw_modes(const ui_model_t *m)
{
    const cam_state_t *c = &m->cam;
    const int n = connected(m) ? c->mode_n : 0;
    if (n == 0) {
        gfx_text_at(L->f20, W / 2, ROW_CY + S(7), GFX_CENTER,
                    c->mode[0] ? "The camera takes no other shooting mode now" : "No shooting mode from the camera",
                    C_LABEL, 255);
        return;
    }
    for (int i = 0; i < n; i++) {
        choice_text(W * (2 * i + 1) / (2 * n), ROW_CY + S(10), ROW_CY + S(17), c->modes[i],
                    strcmp(c->modes[i], c->mode) == 0);
    }
}

/* Open panel in place of the bottom bar: the presets row (or the FPS panel's off-speed rows, or the white
   balance's shift row and presets), the control row */
static void draw_panel(const ui_model_t *m)
{
    if (m->popup == POP_PLAYBACK) {
        draw_playback(m);
        return;
    }
    const row_layout_t l = row_layout(m);
    if (m->popup == POP_FPS) {
        if (m->fps_rows > 0) {
            draw_fps_rows(m, &l);
        }
    } else if (l.presets) {
        if (m->popup == POP_WB) {
            draw_shift_row(m);
        }
        draw_presets(m, l.presets, 0);
    }
    gfx_set(0, ROW_Y, W, H - ROW_Y, 0, SHADE_A);
    if (m->popup == POP_MODE) {
        draw_modes(m);
    } else if (m->popup == POP_EV && !l.val_x[0]) {
        gfx_text_at(L->f20, W / 2, ROW_CY + S(7), GFX_CENTER,
                    connected(m) && m->cam.ev[0] ? "The camera takes no exposure compensation now: in M, set ISO to AUTO"
                                                 : "No exposure compensation from the camera", C_LABEL, 255);
    } else if (m->popup == POP_ISO && !l.val_x[0]) {
        /* The camera takes AUTO only: its shooting mode sets ISO (M takes fixed values) */
        char t[80];
        const char *mode = m->cam.mode;
        if (mode[0] && strcmp(mode, "M") != 0) {
            snprintf(t, sizeof(t), "In %s the camera sets ISO itself: switch to M for a fixed ISO", mode);
        } else {
            snprintf(t, sizeof(t), "The camera sets ISO itself now and takes no fixed value");
        }
        gfx_text_at(L->f20, W / 2, ROW_CY + S(7), GFX_CENTER, t, C_LABEL, 255);
    }
    if (l.slider_x1) {
        if (m->popup == POP_FPS) {
            gfx_text(L->f13, l.slider_x0, ROW_CY - S(22), ui_off_speed(m) ? "OFF SPEED FRAME RATE" : "PROJECT FRAME RATE",
                     C_WHITE, 255);
        }
        slider(l.slider_x0, l.slider_x1, ROW_CY, slider_frac(m));
    }
    for (int i = 0; i < 2; i++) {
        if (l.val_x[i]) {
            char t[24];
            value_text(m, m->popup, i, t, sizeof(t));
            stepper(l.val_x[i], ROW_CY, t);
        }
    }
    if (l.toggle_x) {
        /* Level with the row's values, its label just above */
        labelled_toggle(l.toggle_x, ROW_CY - S(17), l.toggle_label, toggle_state(m));
    }
    const int8_t *ae = panel_ae_modes(m);
    if (ae) {
        /* As on the camera: the auto exposure modes instead of the value */
        for (int i = 0; i < UI_AE_MODE_COUNT; i++) {
            choice_text(AE_X(i), ROW_CY + S(4), ROW_CY + S(10), AE_LABELS[ae[i]], m->cam.ae_mode == ae[i]);
        }
    } else if (m->popup == POP_SHUTTER && m->cam.tv_n > 0) {
        /* The camera's own speeds nearest 360, 180 and 90 degrees at the frame rate, as it names them */
        const cam_state_t *c = &m->cam;
        for (int i = 0; i < UI_SHUTTER_PRESET_COUNT; i++) {
            const int k = ui_shutter_preset(c, i);
            if (k >= 0) {
                choice_text(SHUTTER_PRESET_X(i), ROW_CY + S(4), ROW_CY + S(10), c->tvs[k],
                            strcmp(c->tvs[k], c->tv_str) == 0);
            }
        }
    } else if (m->popup == POP_SHUTTER) {
        /* 360, 180 and 90 degrees, as speeds at the frame rate where the camera measures those */
        const cam_state_t *c = &m->cam;
        const int fps = ui_exposure_fps(c);
        for (int i = 0; i < UI_SHUTTER_PRESET_COUNT; i++) {
            char t[16];
            bool current;
            if (c->shutter_speed_mode) {
                const int32_t speed = ui_speed_from_angle(UI_SHUTTER_PRESETS[i], fps);
                if (!speed) {
                    continue;
                }
                cam_fmt_shutter_speed(t, sizeof(t), speed);
                current = c->shutter_speed == speed;
            } else {
                cam_fmt_shutter(t, sizeof(t), UI_SHUTTER_PRESETS[i]);
                current = c->shutter_angle == UI_SHUTTER_PRESETS[i];
            }
            choice_text(SHUTTER_PRESET_X(i), ROW_CY + S(4), ROW_CY + S(10), t, current);
        }
    }
}

void ui_draw_bottom(const ui_model_t *m)
{
    tiles_stale();
    if (m->page != PAGE_NONE) {
        return;
    }
    use_layout(m);
    if (m->popup == POP_FPS || m->popup == POP_WB) {
        s_proj_y0 = PROJ_Y;
        s_proj_y1 = L->clear_y;
    }
    if (s_proj_y0 >= 0) {
        gfx_clear(0, s_proj_y0, W, s_proj_y1 - s_proj_y0);
        if (m->popup != POP_FPS && m->popup != POP_WB) {
            s_proj_y0 = -1;
        }
    }
    gfx_clear(0, L->clear_y, W, H - L->clear_y);
    if (m->popup == POP_NONE) {
        draw_bottom_bar(m);
    } else {
        draw_panel(m);
    }
}

/* ---- Full screen pages ---- */

#define PIN_BOX_X       390
#define PIN_BOX_Y       160
#define PIN_KEY_X       401
#define PIN_KEY_Y       282
#define PIN_KEY_W       150
#define PIN_KEY_H       76
#define PIN_GAP         14
#define PIN_CANCEL_X    40          /* Cancel, bottom left */
#define PIN_CANCEL_Y    640
#define PIN_CANCEL_W    180
#define PIN_CANCEL_H    56

/* Top left corner of key k: 1 to 9, then DEL, 0 and OK */
static void pin_key_pos(int k, int *x, int *y)
{
    *x = PIN_KEY_X + (k % 3) * (PIN_KEY_W + PIN_GAP);
    *y = PIN_KEY_Y + (k / 3) * (PIN_KEY_H + PIN_GAP);
}

/* The HIT_PIN_KEY index of key k: the digits 1..9, 10 (DEL), 0 and 11 (OK) */
static int pin_key_index(int k)
{
    return k == 9 ? 10 : k == 10 ? 0 : k == 11 ? 11 : k + 1;
}

/* PIN entry for pairing: six digit boxes (the next one outlined), the keypad with OK once all six are in, Cancel */
static void draw_pin_page(const ui_model_t *m)
{
    gfx_text_at(&font_32s, W / 2, 86, GFX_CENTER, "Pair with your camera", C_WHITE, 255);
    gfx_text_at(&font_20s, W / 2, 126, GFX_CENTER, "Enter the 6-digit PIN shown on the camera's screen", C_LABEL, 255);
    for (int i = 0; i < 6; i++) {
        const int x = PIN_BOX_X + i * 86;
        gfx_rrect(x, PIN_BOX_Y, 70, 84, 8, C_CELL, 255);
        if (i == m->pin_len) {
            gfx_rrect_stroke(x, PIN_BOX_Y, 70, 84, 8, 2, C_CYAN, 255);
        }
        if (i < m->pin_len) {
            const char d[2] = {m->pin[i], 0};
            gfx_text_at(&font_46s, x + 35, PIN_BOX_Y + 60, GFX_CENTER, d, C_WHITE, 255);
        }
    }
    static const char *keys[12] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "DEL", "0", "OK"};
    for (int k = 0; k < 12; k++) {
        int x, y;
        pin_key_pos(k, &x, &y);
        const bool ok = k == 11;
        const bool enabled = !ok || m->pin_len == 6;
        const bool down = is_down(m, HIT_PIN_KEY, pin_key_index(k));
        gfx_rrect(x, y, PIN_KEY_W, PIN_KEY_H, 10, down ? C_DOWN : ok && enabled ? C_BLUE : C_CELL, 255);
        if (down) {
            gfx_rrect_stroke(x, y, PIN_KEY_W, PIN_KEY_H, 10, 2, C_DOWN_LINE, 255);
        }
        gfx_text_at(k == 9 || ok ? &font_26s : &font_32s, x + PIN_KEY_W / 2, y + PIN_KEY_H / 2 + 11, GFX_CENTER,
                    keys[k], enabled || down ? C_WHITE : C_DIM, 255);
    }
    if (is_down(m, HIT_PIN_CANCEL, 0)) {
        gfx_rrect(PIN_CANCEL_X, PIN_CANCEL_Y, PIN_CANCEL_W, PIN_CANCEL_H, 8, C_DOWN, 255);
    }
    gfx_rrect_stroke(PIN_CANCEL_X, PIN_CANCEL_Y, PIN_CANCEL_W, PIN_CANCEL_H, 8, 2,
                     is_down(m, HIT_PIN_CANCEL, 0) ? C_DOWN_LINE : C_LABEL, 255);
    gfx_text_at(&font_20s, PIN_CANCEL_X + PIN_CANCEL_W / 2, PIN_CANCEL_Y + PIN_CANCEL_H / 2 + 8, GFX_CENTER, "Cancel",
                C_WHITE, 255);
}

/* Geometry of the menu controls, shared with the hit test */
#define MENU_X0         40
#define MENU_X1         1240
#define MENU_TABS       2
#define MENU_CELLS_MAX  48

/* The rows of the movie quality's parts: resolution, frame rate, then compression and its variant side by side */
#define QUALITY_W       150
static const int QUALITY_PART_X[QP_COUNT] = {MENU_X0, MENU_X0, MENU_X0, MENU_X0 + 3 * QUALITY_W + 50};
static const int QUALITY_PART_Y[QP_COUNT] = {226, 322, 418, 418};
static const int QUALITY_PART_MAX[QP_COUNT] = {8, 8, 3, 4};

typedef struct {
    int x, y, w, h;
    int item;
} menu_cell_t;

/* REMOTE tab: the connection in the top half, as numbered steps with their buttons on the right; the live view
   in the bottom half */
#define RT_BTN_W        220             /* Choose network, Camera login */
#define RT_BTN2_W       170             /* Reconnect, beside Choose network */
#define RT_BTN_X        (MENU_X1 - RT_BTN2_W - 6 - RT_BTN_W)
#define RT_BTN_H        56
#define RT_STATUS_Y     92              /* the link's state */
#define RT_STEP_Y       164             /* the steps, one under the other */
#define RT_STEP_DY      64
#define RT_SPLIT_Y      362             /* between the halves */
#define RT_LV_Y         404             /* the live view's buttons */
#define RT_LV_W         196

/* Fills the cells of the current menu page; returns their number */
static int menu_cells(const ui_model_t *m, menu_cell_t *out)
{
    int n = 0;
    const cam_state_t *c = &m->cam;
    const cam_rec_t *r = &c->rec;
    if (m->menu_tab == 0 && m->menu_page == 0) {
        /* The camera's movie formats in a row; then a row for each part of the movie quality */
        const int fw = (MENU_X1 - MENU_X0) / (r->format_n > 0 ? r->format_n : 1);
        for (int i = 0; i < r->format_n; i++) {
            out[n++] = (menu_cell_t){MENU_X0 + i * fw, 114, fw - 4, 80, MI_FORMAT + i};
        }
        for (int p = 0; p < QP_COUNT; p++) {
            int32_t values[UI_QUALITY_VALUES_MAX];
            const int k = ui_quality_values(r, p, values, UI_QUALITY_VALUES_MAX);
            for (int i = 0; i < k && i < QUALITY_PART_MAX[p]; i++) {
                out[n++] = (menu_cell_t){QUALITY_PART_X[p] + i * QUALITY_W, QUALITY_PART_Y[p], QUALITY_W - 4, 64,
                                         MI_QUALITY + p * UI_QUALITY_VALUES_MAX + i};
            }
        }
    } else if (m->menu_tab == 0 && m->menu_page == 1) {
        /* Picture styles, two rows; the style's sharpness; the switches */
        const int sw = (MENU_X1 - MENU_X0) / 6;
        for (int i = 0; i < r->style_n; i++) {
            out[n++] = (menu_cell_t){MENU_X0 + (i % 6) * sw, 114 + (i / 6) * 76, sw - 4, 70, MI_STYLE + i};
        }
        out[n++] = (menu_cell_t){MENU_X0, 300, 80, 80, MI_SHARP_DEC};
        out[n++] = (menu_cell_t){MENU_X0 + 342, 300, 80, 80, MI_SHARP_INC};
        const int tw = (MENU_X1 - MENU_X0) / CAM_SW_COUNT;
        for (int i = 0; i < CAM_SW_COUNT; i++) {
            out[n++] = (menu_cell_t){MENU_X0 + i * tw, 450, tw - 4, 80, MI_SWITCH + i};
        }
    } else if (m->menu_tab == 1) {
        /* In the rows of their steps: the network (2) with Reconnect beside it, the login (3) */
        out[n++] = (menu_cell_t){RT_BTN_X, RT_STEP_Y + RT_STEP_DY, RT_BTN_W, RT_BTN_H, MI_WIFI_CHOOSE};
        out[n++] = (menu_cell_t){RT_BTN_X + RT_BTN_W + 6, RT_STEP_Y + RT_STEP_DY, RT_BTN2_W, RT_BTN_H, MI_FORGET};
        out[n++] = (menu_cell_t){RT_BTN_X, RT_STEP_Y + 2 * RT_STEP_DY, RT_BTN_W, RT_BTN_H, MI_LOGIN};
        /* Wi-Fi (recommended), HDMI, Off */
        for (int i = 0; i < 3; i++) {
            static const int items[3] = {MI_LIVE_VIEW + 2, MI_LIVE_VIEW, MI_LIVE_VIEW + 1};
            out[n++] = (menu_cell_t){MENU_X0 + i * (RT_LV_W + 6), RT_LV_Y, RT_LV_W, 72, items[i]};
        }
    }
    return n;
}

int ui_page_count(const ui_model_t *m)
{
    if (m->page == PAGE_PRESETS) {
        return (UI_PRESET_COUNT + UI_PRESETS_PER_PAGE - 1) / UI_PRESETS_PER_PAGE;
    }
    return m->page == PAGE_MENU && m->menu_tab == 0 ? 2 : 1;
}

/* Full-screen pages: the title bar; at the bottom a bar with BACK, and < > with more than one page; under
   it the status bar */
#define TITLE_H         56
#define BAR_Y           590
#define BAR_H           58
#define BAR_BACK_W      300
#define BAR_ARROW_W     120         /* < and > */
#define BAR_PREV_X      (W - 16 - 2 * BAR_ARROW_W - 12)
#define BAR_NEXT_X      (W - 16 - BAR_ARROW_W)
#define STATUS_BAR_Y    662

/* ---- Presets page: MagicPilot_Remote's preset page, six presets per page in two columns ---- */

#define PS_ROWS         3           /* cards per column */
#define PS_COL_X        16
#define PS_COL_DX       632
#define PS_CARD_W       616
#define PS_CARD_H       162
#define PS_ROW_Y        68
#define PS_ROW_DY       172
#define PS_BTN_X        20          /* SAVE, from the card's left edge; LOAD and CLEAR follow */
#define PS_BTN_Y        100         /* from the card's top */
#define PS_BTN_DX       196
#define PS_BTN_W        184
#define PS_BTN_H        48
#define PS_RENAME_H     96          /* name and values above the buttons: tap to rename */
#define PS_SD_W         250         /* SAVE TO SD and LOAD FROM SD, right of BACK */
#define PS_SD_SAVE_X    (PS_COL_X + BAR_BACK_W + 16)
#define PS_SD_LOAD_X    (PS_SD_SAVE_X + PS_SD_W + 16)

/* Top left corner of the r-th card on the page: presets 1-3 of the page on the left, 4-6 on the right */
static void preset_card_pos(int r, int *x, int *y)
{
    *x = PS_COL_X + (r / PS_ROWS) * PS_COL_DX;
    *y = PS_ROW_Y + (r % PS_ROWS) * PS_ROW_DY;
}

/* SAVE, LOAD or CLEAR, down while pressed; the outline is only drawn where it differs from the fill */
static void action_button(int x, int y, uint32_t fill, uint32_t outline, uint32_t text_col, const char *label,
                          bool down)
{
    if (down) {
        fill = C_DOWN;
        outline = C_DOWN_LINE;
        text_col = C_WHITE;
    }
    gfx_rrect(x, y, PS_BTN_W, PS_BTN_H, 8, fill, 255);
    if (outline != fill) {
        gfx_rrect_stroke(x, y, PS_BTN_W, PS_BTN_H, 8, 2, outline, 255);
    }
    gfx_text_at(&font_20s, x + PS_BTN_W / 2, y + PS_BTN_H / 2 + 7, GFX_CENTER, label, text_col, 255);
}

/* Pencil after a preset's name: tap the name to rename the preset */
static void pencil_icon(int x, int y, uint32_t col)
{
    gfx_line(x + 5, y + 10, x + 13, y + 2, 3.5f, col, 255);
    gfx_line(x + 1, y + 14, x + 4, y + 11, 1.5f, col, 255);
}

/* One preset on the r-th card of the page: its name and saved values, SAVE, LOAD and CLEAR below */
static void draw_preset_card(const ui_model_t *m, int i, int r)
{
    int x, y;
    preset_card_pos(r, &x, &y);
    const ui_preset_t *p = &m->presets[i];
    gfx_rrect_stroke(x, y, PS_CARD_W, PS_CARD_H, 8, 2, C_GREY, 255);
    char t[96];
    ui_preset_name(m, i, t, sizeof(t));
    fit_text(&font_26s, t, PS_CARD_W - 40 - 44);
    const int tw = gfx_text(&font_26s, x + 20, y + 40, t, C_WHITE, 255);
    pencil_icon(x + 20 + tw + 12, y + 22, C_GREY);
    if (p->used) {
        char fps[16], rate[12], shutter[12], iris[12] = "";
        cam_fmt_fps(rate, sizeof(rate), p->fps, p->fps_flags & CAM_FMT_FILE_MRATE);
        if (p->fps_flags & CAM_FMT_OFF_SPEED) {
            snprintf(fps, sizeof(fps), "%d/%s", p->sensor_fps, rate);
        } else {
            snprintf(fps, sizeof(fps), "%s", rate);
        }
        if (p->shutter < 0) {
            cam_fmt_shutter_speed(shutter, sizeof(shutter), -p->shutter);
        } else {
            cam_fmt_shutter(shutter, sizeof(shutter), p->shutter);
        }
        if (p->iris_av != INT16_MIN) {
            cam_fmt_iris(iris, sizeof(iris), p->iris_av);
        }
        snprintf(t, sizeof(t), "ISO %ld   FPS %s   SHUT %s", (long)p->iso, fps, shutter);
        gfx_text(&font_15b, x + 20, y + 66, t, C_WHITE, 255);
        char codec[24];
        fmt_codec(p->codec, p->codec_variant, codec, sizeof(codec));
        char res[16];
        ui_fmt_resolution(p->width, p->height, res, sizeof(res));
        snprintf(t, sizeof(t), "WB %dK   TINT %+d   %s%s%s%s%s", p->wb_kelvin, p->wb_tint, iris,
                 iris[0] && codec[0] ? "   " : "", codec, (iris[0] || codec[0]) && res[0] ? "   " : "", res);
        gfx_text(&font_15b, x + 20, y + 88, t, C_WHITE, 255);
    } else {
        gfx_text(&font_15b, x + 20, y + 66, "EMPTY", C_GREY, 255);
    }
    const int bx = x + PS_BTN_X, by = y + PS_BTN_Y;
    const bool armed = m->preset_armed == i;
    action_button(bx, by, C_CONNECT, C_CONNECT, C_WHITE, "SAVE", is_down(m, HIT_PRESETS_SAVE, i));
    action_button(bx + PS_BTN_DX, by, 0, p->used ? C_GREEN : C_GREY, p->used ? C_WHITE : C_GREY, "LOAD",
                  is_down(m, HIT_PRESETS_LOAD, i));
    action_button(bx + 2 * PS_BTN_DX, by, armed ? C_RED : 0, armed || p->used ? C_RED : C_GREY,
                  armed || p->used ? C_WHITE : C_GREY, armed ? "SURE?" : "CLEAR", is_down(m, HIT_PRESETS_CLEAR, i));
}

/* Title bar of the presets and keyboard pages: name and Tab5 battery on the left, title in the middle */
static void title_bar(const ui_model_t *m, const char *title)
{
    gfx_fill(0, 0, W, TITLE_H, C_BAR, 255);
    gfx_fill(0, TITLE_H - 2, W, 2, C_GREY, 255);
    const int nw = gfx_text(&font_26s, 24, 38, "MagicPilot LIVE", C_WHITE, 255);
    if (m->m5_mv > 0) {
        char v[12];
        ui_m5bat_text(m, v, sizeof(v));
        const uint32_t col = m5_colour(m);
        const int bx = 24 + nw + 14, bw = gfx_text_width(&font_15b, v) + 20;
        gfx_rrect_stroke(bx, 15, bw, 26, 6, 2, col, 255);
        gfx_text_at(&font_15b, bx + bw / 2, 33, GFX_CENTER, v, col, 255);
    }
    if (title) {
        gfx_text_at(&font_20s, W / 2, 36, GFX_CENTER, title, C_WHITE, 255);
    }
}

/* Tabs in the title bar: n of width w in the middle; the selected one orange, underlined but for inset at
   either end */
static int tab_x(int n, int w, int i)
{
    return W / 2 - n * w / 2 + i * w;
}

/* Draws the tabs with these labels, sel the selected one, down the one pressed (-1: none) */
static void draw_tabs(const char *const tabs[], int n, int w, int inset, int sel, int down)
{
    for (int i = 0; i < n; i++) {
        const int x = tab_x(n, w, i);
        if (i == down) {
            gfx_rrect(x + inset / 2, 6, w - inset, TITLE_H - 14, 8, C_DOWN, 255);
        }
        gfx_text_at(&font_23s, x + w / 2, 36, GFX_CENTER, tabs[i], i == sel && i != down ? C_ORANGE : C_WHITE, 255);
        if (i == sel) {
            gfx_fill(x + inset, TITLE_H - 6, w - 2 * inset, 4, C_ORANGE, 255);
        }
    }
}

/* The tab at x, or -1 */
static int tab_at(int n, int w, int x)
{
    for (int i = 0; i < n; i++) {
        if (x >= tab_x(n, w, i) && x < tab_x(n, w, i) + w) {
            return i;
        }
    }
    return -1;
}

/* A button in the bar at the bottom, down while pressed; red while it waits for a second tap, as CLEAR */
static void bar_button(int x, int w, const char *label, bool armed, bool down)
{
    if (down) {
        gfx_rrect(x, BAR_Y, w, BAR_H, 8, C_DOWN, 255);
        gfx_rrect_stroke(x, BAR_Y, w, BAR_H, 8, 2, C_DOWN_LINE, 255);
    } else if (armed) {
        gfx_rrect(x, BAR_Y, w, BAR_H, 8, C_RED, 255);
    } else {
        gfx_rrect_stroke(x, BAR_Y, w, BAR_H, 8, 2, C_GREY, 255);
    }
    gfx_text_at(&font_20s, x + w / 2, BAR_Y + BAR_H / 2 + 7, GFX_CENTER, label, C_WHITE, 255);
}

/* BACK's left edge, in line with the buttons above it: the presets' cards, or the menu's */
static int back_x(const ui_model_t *m)
{
    return m->page == PAGE_PRESETS ? PS_COL_X : MENU_X0;
}

/* BACK in the bar at the bottom of the page */
static void back_button(const ui_model_t *m)
{
    bar_button(back_x(m), BAR_BACK_W, "BACK", false, is_down(m, HIT_PAGE_BACK, 0));
}

/* < or >, grey on the first or last page, down while pressed */
static void page_button(int x, bool next, bool enabled, bool down)
{
    if (down) {
        gfx_rrect(x, BAR_Y, BAR_ARROW_W, BAR_H, 8, C_DOWN, 255);
    }
    gfx_rrect_stroke(x, BAR_Y, BAR_ARROW_W, BAR_H, 8, 2, down ? C_DOWN_LINE : C_GREY, 255);
    chevron(x + BAR_ARROW_W / 2, BAR_Y + BAR_H / 2, next, enabled || down ? C_WHITE : C_GREY);
}

/* "PAGE n / m" of m's page centred on cx, < and > on the right */
static void pager(const ui_model_t *m, int cx, int page, int pages)
{
    char pg[24];
    snprintf(pg, sizeof(pg), "PAGE %d / %d", page + 1, pages);
    gfx_text_at(&font_20s, cx, BAR_Y + BAR_H / 2 + 7, GFX_CENTER, pg, C_WHITE, 255);
    page_button(BAR_PREV_X, false, page > 0, is_down(m, HIT_PAGE_PREV, 0));
    page_button(BAR_NEXT_X, true, page + 1 < pages, is_down(m, HIT_PAGE_NEXT, 0));
}

/* The link: "Connected to" the camera, or what is going on */
static void link_text(const ui_model_t *m, char *out, size_t size)
{
    if (connected(m)) {
        snprintf(out, size, "Connected to %s", m->cam.name[0] ? m->cam.name : "camera");
    } else {
        snprintf(out, size, "%s", m->cam.status);
    }
}

/* Status bar: the last message, otherwise the link */
static void status_bar(const ui_model_t *m)
{
    gfx_fill(0, STATUS_BAR_Y, W, H - STATUS_BAR_Y, C_BAR, 255);
    gfx_fill(0, STATUS_BAR_Y, W, 2, C_GREY, 255);
    char t[64];
    if (m->toast[0]) {
        snprintf(t, sizeof(t), "%s", m->toast);
    } else {
        link_text(m, t, sizeof(t));
    }
    gfx_text_at(&font_20s, W / 2, STATUS_BAR_Y + 37, GFX_CENTER, t, C_WHITE, 255);
}

/* Presets page: the page's six cards, then BACK, SAVE TO SD, LOAD FROM SD and the pager in the bar below */
static void draw_presets_page(const ui_model_t *m)
{
    title_bar(m, "PRESETS");

    for (int r = 0; r < UI_PRESETS_PER_PAGE; r++) {
        const int i = m->preset_page * UI_PRESETS_PER_PAGE + r;
        if (i < UI_PRESET_COUNT) {
            draw_preset_card(m, i, r);
        }
    }
    back_button(m);
    const bool armed = m->preset_armed == UI_PRESET_ARMED_SD;
    bar_button(PS_SD_SAVE_X, PS_SD_W, "SAVE TO SD", false, is_down(m, HIT_PRESETS_SD_SAVE, 0));
    bar_button(PS_SD_LOAD_X, PS_SD_W, armed ? "REPLACE ALL?" : "LOAD FROM SD", armed,
               is_down(m, HIT_PRESETS_SD_LOAD, 0));
    pager(m, (PS_SD_LOAD_X + PS_SD_W + BAR_PREV_X) / 2, m->preset_page, ui_page_count(m));
    status_bar(m);
}

/* ---- Menu: RECORD and REMOTE, in MagicPilot_Remote's look like the presets page ---- */

#define MENU_TAB_W      200

/* Option: MagicPilot_Remote's value cell, a grey outline, orange when selected; down while pressed */
static void menu_cell(int x, int y, int w, int h, const char *text, const char *sub, bool sel, bool enabled,
                      bool down)
{
    if (down) {
        gfx_rrect(x, y, w, h, 6, C_DOWN, 255);
        gfx_rrect_stroke(x, y, w, h, 6, 2, C_DOWN_LINE, 255);
    } else {
        gfx_rrect_stroke(x, y, w, h, 6, sel ? 3 : 2, sel ? C_ORANGE : enabled ? C_GREY : C_DARK_GREY, 255);
    }
    const uint32_t col = down ? C_WHITE : !enabled ? C_GREY : sel ? C_ORANGE : C_WHITE;
    const char *nl = strchr(text, '\n');
    if (sub) {
        /* Resolutions: the name, the size in pixels under it; after a line break a smaller grey line */
        const char *nl2 = strchr(sub, '\n');
        char size[32];
        snprintf(size, sizeof(size), "%.*s", nl2 ? (int)(nl2 - sub) : (int)strlen(sub), sub);
        const int total = font_29s.cap_h + 11 + font_17b.cap_h + (nl2 ? 9 + font_15b.cap_h : 0);
        const int base = y + (h - total) / 2 + font_29s.cap_h, base2 = base + 11 + font_17b.cap_h;
        gfx_text_at(&font_29s, x + w / 2, base, GFX_CENTER, text, col, 255);
        gfx_text_at(&font_17b, x + w / 2, base2, GFX_CENTER, size, down ? C_WHITE : enabled ? C_LABEL : C_GREY, 255);
        if (nl2) {
            gfx_text_at(&font_15b, x + w / 2, base2 + 9 + font_15b.cap_h, GFX_CENTER, nl2 + 1, down ? C_WHITE : C_GREY,
                        255);
        }
    } else if (nl) {
        /* Two lines at the line break */
        char first[32];
        snprintf(first, sizeof(first), "%.*s", (int)(nl - text), text);
        gfx_text_at(&font_23s, x + w / 2, y + h / 2 - 4, GFX_CENTER, first, col, 255);
        gfx_text_at(&font_23s, x + w / 2, y + h / 2 + 4 + font_23s.cap_h, GFX_CENTER, nl + 1, col, 255);
    } else {
        gfx_text_at(&font_23s, x + w / 2, y + h / 2 + font_23s.cap_h / 2, GFX_CENTER, text, col, 255);
    }
}

/* Grey label above a group, as MagicPilot_Remote's cell labels */
static void menu_section(int x, int y, const char *title)
{
    gfx_text(&font_17b, x, y, title, C_GREY, 255);
}

/* < or > beside a value, as MagicPilot_Remote's - and + buttons; down while pressed */
static void menu_step(const menu_cell_t *e, bool next, bool enabled, bool down)
{
    if (down) {
        gfx_rrect(e->x, e->y, e->w, e->h, 8, C_DOWN, 255);
    }
    gfx_rrect_stroke(e->x, e->y, e->w, e->h, 8, 2, down ? C_DOWN_LINE : enabled ? C_WHITE : C_DARK_GREY, 255);
    chevron(e->x + e->w / 2, e->y + e->h / 2, next, enabled || down ? C_WHITE : C_GREY);
}

/* REMOTE tab: the number of a setup step in a disc, a tick once it is done, orange where the link's problem is */
static void step_badge(int cx, int cy, int step, bool done, bool problem)
{
    if (done) {
        gfx_circle(cx, cy, 20, C_GREEN, 255);
        gfx_line(cx - 9, cy + 1, cx - 3, cy + 8, 4, 0, 255);
        gfx_line(cx - 3, cy + 8, cx + 10, cy - 7, 4, 0, 255);
        return;
    }
    char t[4];
    snprintf(t, sizeof(t), "%d", step);
    if (problem) {
        gfx_circle(cx, cy, 20, C_ORANGE, 255);
    } else {
        gfx_ring(cx, cy, 19, 2, C_GREY, 255);
    }
    gfx_text_at(&font_23b, cx, cy + font_23b.cap_h / 2, GFX_CENTER, t, problem ? 0 : C_WHITE, 255);
}

/*
 * REMOTE tab, its texts (menu_cells has its buttons). Top half: the link's state, what the camera needs first, and
 * the two steps on the Tab5, each ticked once done and the one with the link's problem in orange. Bottom half: the
 * live view.
 */
static void draw_remote_tab(const ui_model_t *m)
{
    char t[64];
    menu_section(MENU_X0, RT_STATUS_Y - 12, "CONNECTION");
    const bool on = connected(m);
    const bool problem = m->cam.link == CAM_LINK_IDLE && m->cam.step != CAM_STEP_NONE;
    link_text(m, t, sizeof(t));
    gfx_text(&font_29s, MENU_X0, RT_STATUS_Y + RT_BTN_H / 2 + font_29s.cap_h / 2, t,
             on ? C_GREEN : problem ? C_ORANGE : C_WHITE, 255);

    /* The prerequisite, set on the camera: no number and no tick, orange when the camera's API is not found */
    const bool camera = problem && m->cam.step == CAM_STEP_CAMERA;
    const int tw = gfx_text(&font_23s, MENU_X0, RT_STEP_Y + 24, "Prerequisite", camera ? C_ORANGE : C_WHITE, 255);
    gfx_text(&font_20s, MENU_X0 + tw + 14, RT_STEP_Y + 24, "Camera Control API on the camera", C_LABEL, 255);
    gfx_text(&font_17b, MENU_X0, RT_STEP_Y + 50,
             "Camera Control API > Connect > Add with wizard: access point mode, Easy connection", C_GREY, 255);

    /* Then the steps on the Tab5, a row each under it. Done: the network once the Tab5 is on it, both with the
       camera */
    const int done = on ? 2 : m->cam.link == CAM_LINK_CONNECTING || (problem && m->cam.step == CAM_STEP_LOGIN) ? 1 : 0;
    /* Each step: its title with what is set beside it, under them what to do */
    static const char *const titles[2] = {"Wi-Fi network", "API login"};
    static const char *const todo[2] = {
        "Choose the camera's network, type its password",
        "The user name and password of the camera's Edit account",
    };
    const char *const values[2] = {
        m->net_ssid[0] ? m->net_ssid : "not chosen yet",
        m->api_user[0] ? m->api_user : "none (user authentication off)",
    };
    for (int i = 0; i < 2; i++) {
        const int y = RT_STEP_Y + (i + 1) * RT_STEP_DY, x = MENU_X0 + 60;
        const bool here = problem && m->cam.step == CAM_STEP_NETWORK + i;
        step_badge(MENU_X0 + 20, y + RT_BTN_H / 2, i + 1, i < done, here);
        const int w = gfx_text(&font_23s, x, y + 24, titles[i], here ? C_ORANGE : C_WHITE, 255);
        const bool unset = (i == 0 && !m->net_ssid[0]) || (i == 1 && !m->api_user[0]);
        gfx_text(&font_20s, x + w + 14, y + 24, values[i], unset ? C_GREY : C_LABEL, 255);
        gfx_text(&font_17b, x, y + 50, todo[i], C_GREY, 255);
    }

    gfx_fill(MENU_X0, RT_SPLIT_Y, MENU_X1 - MENU_X0, 2, C_DARK_GREY, 255);
    menu_section(MENU_X0, RT_LV_Y - 14, "LIVE VIEW");
    /* How the picture gets to the Tab5, right of its buttons */
    static const char *const how[] = {
        "Wi-Fi (recommended): the camera's own",
        "live view, with no extra hardware.",
        "HDMI: the camera's HDMI into an HDMI to",
        "USB adapter in the Tab5's USB-A port,",
        "by cable or a wireless HDMI link.",
    };
    const int hx = MENU_X0 + 3 * (RT_LV_W + 6) + 40;
    for (int i = 0; i < 5; i++) {
        gfx_text(&font_20s, hx, RT_LV_Y + 16 + i * 30, how[i], C_LABEL, 255);
    }
    snprintf(t, sizeof(t), "Picture: %s",
             !m->set.live_view ? "off (remote only)" : m->hdmi_info[0] ? m->hdmi_info : "none");
    gfx_text(&font_17b, MENU_X0, RT_LV_Y + 110, t, C_GREY, 255);
    snprintf(t, sizeof(t), "ESP32-C6 firmware: %s", m->cp_version[0] ? m->cp_version : "--");
    gfx_text(&font_17b, MENU_X0, RT_LV_Y + 140, t, C_GREY, 255);
}

/* Settings menu: the cells of the tab's current page with their section labels, BACK and the pager */
static void draw_menu_page(const ui_model_t *m)
{
    static const char *tabs[MENU_TABS] = {"RECORD", "REMOTE"};
    title_bar(m, NULL);
    draw_tabs(tabs, MENU_TABS, MENU_TAB_W, 30, m->menu_tab, m->down == HIT_MENU_TAB ? m->down_index : -1);

    const cam_state_t *c = &m->cam;
    const cam_rec_t *r = &c->rec;
    const bool on = connected(m);
    const int sharpness = r->style >= 0 ? r->sharpness[r->style] : -1;
    menu_cell_t cells[MENU_CELLS_MAX];
    const int n = menu_cells(m, cells);
    for (int i = 0; i < n; i++) {
        const menu_cell_t *e = &cells[i];
        const bool down = is_down(m, HIT_MENU_ITEM, e->item);
        bool sel = false;
        char text[32] = "";
        const char *sub = NULL;
        /* Without the camera only what is the Tab5's own works: its network and login, reconnecting, live view */
        bool enabled = on || e->item == MI_FORGET || e->item == MI_WIFI_CHOOSE || e->item == MI_LOGIN ||
                       e->item >= MI_LIVE_VIEW;
        if (e->item >= MI_FORMAT && e->item < MI_QUALITY) {
            sel = on && r->format == e->item - MI_FORMAT;
            fmt_movie_format(r->formats[e->item - MI_FORMAT], false, text, sizeof(text));
        } else if (e->item >= MI_QUALITY && e->item < MI_STYLE) {
            /* The camera's value orange; one that changes another part too grey (it still takes a tap) */
            const ui_quality_part_t part = (ui_quality_part_t)((e->item - MI_QUALITY) / UI_QUALITY_VALUES_MAX);
            int32_t values[UI_QUALITY_VALUES_MAX];
            ui_quality_values(r, part, values, UI_QUALITY_VALUES_MAX);
            const int32_t v = values[(e->item - MI_QUALITY) % UI_QUALITY_VALUES_MAX];
            sel = on && r->quality >= 0 && ui_quality_value(&r->qualities[r->quality], part) == v;
            enabled = enabled && (sel || quality_direct(r, part, v));
            fmt_quality_value(part, v, text, sizeof(text));
        } else if (e->item >= MI_STYLE && e->item < MI_SHARP_DEC) {
            sel = on && r->style == e->item - MI_STYLE;
            fmt_picture_style(r->styles[e->item - MI_STYLE], text, sizeof(text));
        } else if (e->item == MI_SHARP_DEC || e->item == MI_SHARP_INC) {
            menu_step(e, e->item == MI_SHARP_INC, on && sharpness >= 0, down);
            continue;
        } else if (e->item >= MI_SWITCH && e->item < MI_SWITCH + CAM_SW_COUNT) {
            static const char *const names[CAM_SW_COUNT] = {"HDR PQ", "High Frame Rate", "Movie Crop", "Sound Recording"};
            const cam_switch_t *s = &r->sw[e->item - MI_SWITCH];
            sel = on && s->on == 1;
            enabled = enabled && s->settable;
            snprintf(text, sizeof(text), "%s\n%s", names[e->item - MI_SWITCH], s->on < 0 ? "--" : s->on ? "On" : "Off");
        } else if (e->item == MI_WIFI_CHOOSE) {
            strcpy(text, "Choose network");
        } else if (e->item == MI_LOGIN) {
            strcpy(text, "Camera login");
        } else if (e->item == MI_FORGET) {
            /* Red as the presets' CLEAR */
            if (down) {
                gfx_rrect(e->x, e->y, e->w, e->h, 8, C_DOWN, 255);
            }
            gfx_rrect_stroke(e->x, e->y, e->w, e->h, 8, 2, down ? C_DOWN_LINE : C_RED, 255);
            gfx_text_at(&font_23s, e->x + e->w / 2, e->y + e->h / 2 + font_23s.cap_h / 2, GFX_CENTER, "Reconnect",
                        C_WHITE, 255);
            continue;
        } else if (e->item >= MI_LIVE_VIEW) {
            /* + 0 HDMI, + 1 off, + 2 Wi-Fi */
            const int k = e->item - MI_LIVE_VIEW;
            sel = k == (!m->set.live_view ? 1 : (m->set.wifi_view ? 2 : 0));
            strcpy(text, k == 0 ? "HDMI (USB)" : (k == 2 ? "Wi-Fi" : "Off"));
            sub = k == 2 ? "Recommended" : NULL;
        }
        menu_cell(e->x, e->y, e->w, e->h, text, sub, sel, enabled, down);
    }

    char t[48];
    if (m->menu_tab == 0 && m->menu_page == 0) {
        menu_section(MENU_X0, 104, "MOVIE FORMAT");
        menu_section(QUALITY_PART_X[QP_SIZE], QUALITY_PART_Y[QP_SIZE] - 10, "RESOLUTION");
        menu_section(QUALITY_PART_X[QP_RATE], QUALITY_PART_Y[QP_RATE] - 10, "FRAME RATE");
        menu_section(QUALITY_PART_X[QP_COMP], QUALITY_PART_Y[QP_COMP] - 10, "COMPRESSION");
        menu_section(QUALITY_PART_X[QP_VARIANT], QUALITY_PART_Y[QP_VARIANT] - 10, "QUALITY");
        if (on && r->quality_n) {
            gfx_text(&font_17b, MENU_X0, 520, "Grey: the camera takes it with another resolution, frame rate or compression",
                     C_GREY, 255);
        }
    } else if (m->menu_tab == 0 && m->menu_page == 1) {
        menu_section(MENU_X0, 104, "PICTURE STYLE");
        menu_section(MENU_X0, 290, "SHARPNESS");
        snprintf(t, sizeof(t), "--");
        if (on && sharpness >= 0) {
            snprintf(t, sizeof(t), "%d", sharpness);
        }
        menu_cell(MENU_X0 + 86, 300, 250, 80, t, NULL, false, on && sharpness >= 0, false);
        if (on && sharpness >= 0) {
            gfx_text(&font_17b, MENU_X0 + 440, 346, "of the picture style in use", C_GREY, 255);
        }
        menu_section(MENU_X0, 440, "MOVIE");
    } else {
        draw_remote_tab(m);
    }
    if (!on && m->menu_tab == 0) {
        gfx_text_at(&font_20s, W / 2, 556, GFX_CENTER, "Connect the camera to change these settings", C_GREY, 255);
    }

    back_button(m);
    if (ui_page_count(m) > 1) {
        pager(m, W / 2, m->menu_page, ui_page_count(m));
    }
    status_bar(m);
}

/* ---- On-screen keyboard: renames a preset, takes a Wi-Fi password or the camera API's login ---- */

#define KB_X            66
#define KB_W            1148
#define KB_U            104         /* key width; wider keys span several units */
#define KB_GAP          12
#define KB_Y            172
#define KB_ROW_DY       108
#define KB_KEY_H        96
#define KB_FIELD_Y      70
#define KB_FIELD_H      80

typedef struct {
    int x, y, w, h;
    int code;                   /* character, or UI_KB_* */
} kb_key_t;

/* Fills the keys of the keyboard (44); returns their number */
static int kb_keys(kb_key_t *out)
{
    static const char *rows[3] = {"1234567890", "qwertyuiop", "asdfghjkl-"};
    int n = 0;
    for (int r = 0; r < 3; r++) {
        for (int i = 0; i < 10; i++) {
            out[n++] = (kb_key_t){KB_X + i * (KB_U + KB_GAP), KB_Y + r * KB_ROW_DY, KB_U, KB_KEY_H, rows[r][i]};
        }
    }
    /* Shift, z..m, delete (1.5 + 7 + 1.5 units), then cancel, ".", space, "/", save (2 + 1 + 4 + 1 + 2) */
    const int y3 = KB_Y + 3 * KB_ROW_DY, y4 = KB_Y + 4 * KB_ROW_DY, wide = KB_U + (KB_U + KB_GAP) / 2;
    int x = KB_X;
    out[n++] = (kb_key_t){x, y3, wide, KB_KEY_H, UI_KB_SHIFT};
    x += wide + KB_GAP;
    for (const char *c = "zxcvbnm"; *c; c++) {
        out[n++] = (kb_key_t){x, y3, KB_U, KB_KEY_H, *c};
        x += KB_U + KB_GAP;
    }
    out[n++] = (kb_key_t){x, y3, wide, KB_KEY_H, UI_KB_DEL};
    static const struct { int units, code; } last[5] = {
        {2, UI_KB_CANCEL}, {1, '.'}, {4, ' '}, {1, '/'}, {2, UI_KB_SAVE},
    };
    x = KB_X;
    for (int i = 0; i < 5; i++) {
        const int w = last[i].units * (KB_U + KB_GAP) - KB_GAP;
        out[n++] = (kb_key_t){x, y4, w, KB_KEY_H, last[i].code};
        x += w + KB_GAP;
    }
    return n;
}

/* ---- Wi-Fi page: the networks found, to choose the camera's ---- */

#define NET_SCAN_W      260             /* SEARCH AGAIN, top right */
#define NET_SCAN_X      (MENU_X1 - NET_SCAN_W)
#define NET_SCAN_Y      78
#define NET_SCAN_H      52
#define NET_LIST_Y      146             /* the list, scrolled within */
#define NET_LIST_H      (BAR_Y - 10 - NET_LIST_Y)
#define NET_ROW_H       72
#define NET_ROW_W       (MENU_X1 - MENU_X0 - 24)    /* room for the scroll bar on the right */

int ui_net_scroll_max(const ui_model_t *m)
{
    const int over = m->net_n * NET_ROW_H - NET_LIST_H;
    return over > 0 ? over : 0;
}

/* Signal strength as four bars from x, standing on y */
static void signal_bars(int x, int y, int rssi)
{
    const int level = rssi >= -55 ? 4 : rssi >= -65 ? 3 : rssi >= -75 ? 2 : 1;
    for (int i = 0; i < 4; i++) {
        const int h = 8 + i * 6;
        gfx_fill(x + i * 10, y - h, 7, h, i < level ? C_WHITE : C_DARK_GREY, 255);
    }
}

/* A padlock 18 wide from x, standing on y */
static void lock_icon(int x, int y, uint32_t col)
{
    gfx_ring(x + 9, y - 14, 6, 2.5f, col, 255);
    gfx_rrect(x, y - 14, 18, 14, 3, col, 255);
}

/* SEARCH AGAIN or READ AGAIN, top right: grey while it can't be used, down while pressed */
static void scan_button(const char *label, bool idle, bool down)
{
    if (down) {
        gfx_rrect(NET_SCAN_X, NET_SCAN_Y, NET_SCAN_W, NET_SCAN_H, 8, C_DOWN, 255);
    }
    gfx_rrect_stroke(NET_SCAN_X, NET_SCAN_Y, NET_SCAN_W, NET_SCAN_H, 8, 2,
                     down ? C_DOWN_LINE : idle ? C_GREY : C_DARK_GREY, 255);
    gfx_text_at(&font_20s, NET_SCAN_X + NET_SCAN_W / 2, NET_SCAN_Y + NET_SCAN_H / 2 + 7, GFX_CENTER, label,
                idle || down ? C_WHITE : C_GREY, 255);
}

/* A row of the Wi-Fi or clips list from y, h high: orange when it is the one in use, down while pressed */
static void list_row(int y, int h, bool used, bool down)
{
    if (down) {
        gfx_rrect(MENU_X0, y, NET_ROW_W, h, 8, C_DOWN, 255);
    }
    gfx_rrect_stroke(MENU_X0, y, NET_ROW_W, h, 8, used && !down ? 3 : 2,
                     down ? C_DOWN_LINE : used ? C_ORANGE : C_GREY, 255);
}

static void draw_wifi_page(const ui_model_t *m)
{
    title_bar(m, "CAMERA WI-FI");
    const char *line = m->net_scanning ? "Searching for networks..."
                       : m->net_n ? "Tap the camera's network to join it"
                       : "No networks found: is the camera's Wi-Fi on?";
    gfx_text(&font_23s, MENU_X0, NET_SCAN_Y + NET_SCAN_H / 2 + 8, line, C_LABEL, 255);
    scan_button("SEARCH AGAIN", !m->net_scanning, is_down(m, HIT_WIFI_SCAN, 0));

    /* The networks, the one in use orange: name, CAMERA for a camera's, a lock if it asks a password, signal */
    gfx_clip(0, NET_LIST_Y, W, NET_LIST_H);
    for (int i = 0; i < m->net_n; i++) {
        const int y = NET_LIST_Y + i * NET_ROW_H - m->net_scroll, h = NET_ROW_H - 8;
        if (y + h <= NET_LIST_Y || y >= NET_LIST_Y + NET_LIST_H) {
            continue;
        }
        const cam_net_t *n = &m->nets[i];
        const bool used = strcmp(n->ssid, m->net_ssid) == 0, down = is_down(m, HIT_WIFI_LIST, i);
        list_row(y, h, used, down);
        const int base = y + h / 2 + font_26s.cap_h / 2;
        const int x = MENU_X0 + 24 + gfx_text(&font_26s, MENU_X0 + 24, base, n->ssid,
                                               used && !down ? C_ORANGE : C_WHITE, 255);
        if (n->camera) {
            gfx_text(&font_15b, x + 18, base, "CAMERA", down ? C_WHITE : C_CYAN, 255);
        }
        if (used) {
            gfx_text_at(&font_15b, MENU_X0 + NET_ROW_W - 120, base, GFX_RIGHT, "IN USE", down ? C_WHITE : C_ORANGE, 255);
        }
        if (n->secured) {
            lock_icon(MENU_X0 + NET_ROW_W - 100, base, down ? C_WHITE : C_LABEL);
        }
        signal_bars(MENU_X0 + NET_ROW_W - 62, base, n->rssi);
    }
    gfx_clip_reset();
    /* Scroll bar: where the part shown is in the whole list */
    const int max = ui_net_scroll_max(m);
    if (max > 0) {
        const int bh = NET_LIST_H * NET_LIST_H / (m->net_n * NET_ROW_H);
        gfx_rrect(MENU_X1 - 8, NET_LIST_Y + (NET_LIST_H - bh) * m->net_scroll / max, 8, bh, 4, C_GREY, 255);
    }
    back_button(m);
    status_bar(m);
}

/* ---- Clips page: the movies on the camera's cards, newest first; a tap shows one ---- */

int ui_clip_scroll_max(const ui_model_t *m)
{
    const int over = m->clip_n * NET_ROW_H - NET_LIST_H;
    return over > 0 ? over : 0;
}

static void draw_clips_page(const ui_model_t *m)
{
    title_bar(m, "CLIPS ON THE CAMERA");
    const char *line = !connected(m) ? "Connect the camera to see its clips"
                       : m->clip_listing ? "Reading the camera's cards..."
                       : m->clip_n ? "Tap a clip to see its thumbnail"
                       : "No clips on the camera's cards";
    gfx_text(&font_23s, MENU_X0, NET_SCAN_Y + NET_SCAN_H / 2 + 8, line, C_LABEL, 255);
    scan_button("READ AGAIN", connected(m) && !m->clip_listing, is_down(m, HIT_CLIP_REFRESH, 0));

    /* The clips, the one shown orange: name, when it was recorded, the card */
    gfx_clip(0, NET_LIST_Y, W, NET_LIST_H);
    for (int i = 0; i < m->clip_n; i++) {
        const int y = NET_LIST_Y + i * NET_ROW_H - m->clip_scroll, h = NET_ROW_H - 8;
        if (y + h <= NET_LIST_Y || y >= NET_LIST_Y + NET_LIST_H) {
            continue;
        }
        const cam_clip_t *c = &m->clips[i];
        const bool shown = i == m->clip_shown, down = is_down(m, HIT_CLIP_LIST, i);
        list_row(y, h, shown, down);
        const int base = y + h / 2 + font_26s.cap_h / 2;
        const uint32_t label = down ? C_WHITE : C_LABEL;
        gfx_text(&font_26s, MENU_X0 + 24, base, c->name, shown && !down ? C_ORANGE : C_WHITE, 255);
        gfx_text(&font_23s, MENU_X0 + 260, base, c->when, label, 255);
        gfx_text_at(&font_15b, MENU_X0 + NET_ROW_W - 24, base, GFX_RIGHT, c->card == 1 ? "CFxpress" : "SD", label, 255);
    }
    gfx_clip_reset();
    const int max = ui_clip_scroll_max(m);
    if (max > 0) {
        const int bh = NET_LIST_H * NET_LIST_H / (m->clip_n * NET_ROW_H);
        gfx_rrect(MENU_X1 - 8, NET_LIST_Y + (NET_LIST_H - bh) * m->clip_scroll / max, 8, bh, 4, C_GREY, 255);
    }
    back_button(m);
    status_bar(m);
}

/* Keyboard page: what is being typed in the title, the text field with cursor and length, the keys */
/* The text field, cursor at the end; while a preset name is empty the default name shows in grey */
static void draw_kb_field(const ui_model_t *m)
{
    char t[64];
    gfx_rrect_stroke(KB_X, KB_FIELD_Y, KB_W, KB_FIELD_H, 8, 2, C_GREY, 255);
    const int base = KB_FIELD_Y + KB_FIELD_H / 2 + font_32s.cap_h / 2, tx = KB_X + 24;
    const gfx_font_t *f = gfx_text_width(&font_32s, m->kb_text) <= KB_W - 150 ? &font_32s : &font_20s;
    const int tw = gfx_text(f, tx, base, m->kb_text, C_WHITE, 255);
    if (m->kb_len == 0 && m->kb_slot >= 0) {
        snprintf(t, sizeof(t), "Preset %d", m->kb_slot + 1);
        gfx_text(&font_32s, tx + 8, base, t, C_GREY, 255);
    } else if (m->kb_len == 0 && m->kb_slot == UI_KB_API_USER) {
        gfx_text(&font_32s, tx + 8, base, "None: user authentication off", C_GREY, 255);
    }
    gfx_fill(tx + tw + 2, base - font_32s.cap_h - 6, 3, font_32s.cap_h + 14, C_WHITE, 255);
    snprintf(t, sizeof(t), "%d/%d", m->kb_len, m->kb_max);
    gfx_text_at(&font_15b, KB_X + KB_W - 20, base - 4, GFX_RIGHT, t, C_GREY, 255);
}

/* The keys whose labels follow SHIFT: the letters, and SHIFT itself */
static bool kb_shifted(int code)
{
    return (code >= 'a' && code <= 'z') || code == UI_KB_SHIFT;
}

/* One key; the one under the finger in grey */
static void draw_kb_key(const ui_model_t *m, const kb_key_t *k)
{
    uint32_t fill = 0, outline = C_GREY;
    const gfx_font_t *f = &font_20s;
    char label[8];
    switch (k->code) {
    case UI_KB_SHIFT:
        strcpy(label, m->kb_shift == 2 ? "CAPS" : "SHIFT");
        if (m->kb_shift) {
            fill = outline = C_CONNECT;
        }
        break;
    case UI_KB_DEL:    strcpy(label, "DEL"); break;
    case UI_KB_CANCEL: strcpy(label, "CANCEL"); break;
    case UI_KB_SAVE:   strcpy(label, "SAVE"); fill = outline = C_CONNECT; break;
    case ' ':          strcpy(label, "SPACE"); break;
    default:
        f = &font_32s;
        label[0] = (char)(m->kb_shift && k->code >= 'a' && k->code <= 'z' ? k->code - 'a' + 'A' : k->code);
        label[1] = 0;
        break;
    }
    if (m->kb_down == k->code) {
        fill = C_GREY;
        outline = C_WHITE;
    }
    gfx_rrect(k->x, k->y, k->w, k->h, 8, fill, 255);
    if (outline != fill) {
        gfx_rrect_stroke(k->x, k->y, k->w, k->h, 8, 2, outline, 255);
    }
    gfx_text_at(f, k->x + k->w / 2, k->y + k->h / 2 + f->cap_h / 2, GFX_CENTER, label, C_WHITE, 255);
}

/* Keys again over what they showed (the page's black), all (code 0), those that follow SHIFT (-1) or one */
static void redraw_kb_keys(const ui_model_t *m, int code)
{
    tiles_stale();
    if (m->page != PAGE_KEYBOARD) {
        return;
    }
    gfx_clip_reset();
    kb_key_t keys[48];
    const int n = kb_keys(keys);
    for (int i = 0; i < n; i++) {
        const kb_key_t *k = &keys[i];
        if (code == 0 || k->code == code || (code == -1 && kb_shifted(k->code))) {
            /* The keys are KB_GAP apart: the margin for the outline's anti-aliasing stays off the neighbours */
            gfx_set(k->x - 2, k->y - 2, k->w + 4, k->h + 4, 0, 255);
            draw_kb_key(m, k);
        }
    }
}

void ui_draw_kb_field(const ui_model_t *m)
{
    tiles_stale();
    if (m->page != PAGE_KEYBOARD) {
        return;
    }
    gfx_clip_reset();
    gfx_set(KB_X - 4, KB_FIELD_Y - 4, KB_W + 8, KB_FIELD_H + 8, 0, 255);
    draw_kb_field(m);
}

void ui_draw_kb_letters(const ui_model_t *m)
{
    redraw_kb_keys(m, -1);
}

void ui_draw_kb_key(const ui_model_t *m, int code)
{
    if (code > 0) {
        redraw_kb_keys(m, code);
    }
}

static void draw_keyboard_page(const ui_model_t *m)
{
    char t[64];
    if (m->kb_slot >= 0) {
        snprintf(t, sizeof(t), "RENAME PRESET %d", m->kb_slot + 1);
    } else if (m->kb_slot == UI_KB_API_USER) {
        snprintf(t, sizeof(t), "CAMERA LOGIN: USER NAME");
    } else if (m->kb_slot == UI_KB_API_PASS) {
        snprintf(t, sizeof(t), "PASSWORD FOR %s", m->kb_user);
    } else {
        snprintf(t, sizeof(t), "PASSWORD FOR %s", m->nets[m->net_pick].ssid);
    }
    title_bar(m, t);
    draw_kb_field(m);
    kb_key_t keys[48];
    const int n = kb_keys(keys);
    for (int i = 0; i < n; i++) {
        draw_kb_key(m, &keys[i]);
    }
}

/* The whole screen for m, within the region */
static void draw_screen(const ui_model_t *m)
{
    gfx_clip_reset();
    /* The pages do not scale: their switches (toggle_pill) at the live layout's size */
    L = &LAYOUT_LIVE;
    if (m->page != PAGE_NONE) {
        gfx_set(0, 0, W, H, m->page == PAGE_PIN ? C_PAGE_BG : 0, 255);
        switch (m->page) {
        case PAGE_PIN:      draw_pin_page(m); break;
        case PAGE_MENU:     draw_menu_page(m); break;
        case PAGE_PRESETS:  draw_presets_page(m); break;
        case PAGE_KEYBOARD: draw_keyboard_page(m); break;
        case PAGE_WIFI:     draw_wifi_page(m); break;
        case PAGE_CLIPS:    draw_clips_page(m); break;
        default: break;
        }
        return;
    }
    use_layout(m);
    gfx_clear(0, 0, W, H);
    ui_draw_top(m);
    ui_draw_status(m);
    ui_draw_bottom(m);
}

void ui_draw_all(const ui_model_t *m)
{
    gfx_hash_start(true);
    draw_screen(m);
    gfx_hash_stop(s_tiles);
    s_tiles_valid = true;
}

void ui_draw_region(const ui_model_t *m, int x, int y, int w, int h)
{
    tiles_stale();
    gfx_region(x, y, w, h);
    draw_screen(m);
    gfx_region_reset();
}

#define CHANGED_RECTS   48
#define TRACE_CHANGED   1               /* logs what ui_draw_changed() finds (temporary) */

void ui_draw_changed(const ui_model_t *m)
{
    if (!s_tiles_valid) {
        ui_draw_all(m);
        return;
    }
    /* What the screen would be, as fingerprints only: the tiles that differ are drawn again. Static: only the UI
       task draws, and its stack has no room for them */
    static uint64_t now[GFX_TILES];
    gfx_hash_start(false);
    draw_screen(m);
    gfx_hash_stop(now);
    s_tiles_valid = true;               /* the main screen's parts mark them stale, but nothing was drawn */
    int changed = 0;
    for (int i = 0; i < GFX_TILES; i++) {
        changed += now[i] != s_tiles[i];
    }
    if (changed == 0) {
        return;
    }
    if (changed > GFX_TILES * 2 / 3) {
#if TRACE_CHANGED
        ESP_LOGI("ui_draw", "Changed: %d tiles, drawn whole", changed);
#endif
        ui_draw_all(m);
        return;
    }
    /* Rectangles: each row's runs of changed tiles, a run carried down while the next row has the same */
    struct { int c0, c1, r0, r1; } rects[CHANGED_RECTS];
    int n = 0;
    for (int r = 0; r < GFX_TILE_ROWS; r++) {
        for (int c = 0; c < GFX_TILE_COLS;) {
            if (now[r * GFX_TILE_COLS + c] == s_tiles[r * GFX_TILE_COLS + c]) {
                c++;
                continue;
            }
            const int c0 = c;
            while (c < GFX_TILE_COLS && now[r * GFX_TILE_COLS + c] != s_tiles[r * GFX_TILE_COLS + c]) {
                c++;
            }
            int i = 0;
            while (i < n && !(rects[i].r1 == r && rects[i].c0 == c0 && rects[i].c1 == c)) {
                i++;
            }
            if (i < n) {
                rects[i].r1 = r + 1;
            } else if (n < CHANGED_RECTS) {
                rects[n++] = (typeof(rects[0])){c0, c, r, r + 1};
            } else {
#if TRACE_CHANGED
                ESP_LOGI("ui_draw", "Changed: %d tiles, too many pieces: drawn whole", changed);
#endif
                ui_draw_all(m);
                return;
            }
        }
    }
#if TRACE_CHANGED
    ESP_LOGI("ui_draw", "Changed: %d tiles in %d rectangles", changed, n);
#endif
    for (int i = 0; i < n; i++) {
        gfx_region(rects[i].c0 * GFX_TILE_W, rects[i].r0 * GFX_TILE_H, (rects[i].c1 - rects[i].c0) * GFX_TILE_W,
                   (rects[i].r1 - rects[i].r0) * GFX_TILE_H);
        draw_screen(m);
    }
    gfx_region_reset();
    memcpy(s_tiles, now, sizeof(s_tiles));
    s_tiles_valid = true;
}

void ui_draw_control(const ui_model_t *m, int kind, int index)
{
    use_layout(m);
    if (kind == HIT_PLAYBACK && m->popup == POP_PLAYBACK && m->page == PAGE_NONE &&
        (index == PB_LIVE || index == PB_PREV || index == PB_NEXT || index == PB_LIST)) {
        int x, y, w, h;
        pb_button_rect(index, &x, &y, &w, &h);
        ui_draw_region(m, x - 3, y - 3, w + 6, h + 6);
    }
}

void ui_draw_guides_changed(const ui_model_t *m, const ui_settings_t *before)
{
    tiles_stale();
    /* The areas of the guides before and now; one in both, drawn the same, is left as it is */
    guide_area_t was[GUIDE_AREAS_MAX], now[GUIDE_AREAS_MAX];
    s_area_max = GUIDE_AREAS_MAX;
    s_areas = was;
    s_area_n = 0;
    guides(m, before);
    const int n_was = s_area_n;
    s_areas = now;
    s_area_n = 0;
    guides(m, &m->set);
    const int n_now = s_area_n;
    s_areas = NULL;
    if (n_was > GUIDE_AREAS_MAX || n_now > GUIDE_AREAS_MAX) {
        ui_draw_all(m);
        return;
    }
    bool same_was[GUIDE_AREAS_MAX] = {false}, same_now[GUIDE_AREAS_MAX] = {false};
    for (int i = 0; i < n_was; i++) {
        for (int j = 0; j < n_now; j++) {
            const guide_area_t *p = &was[i], *q = &now[j];
            if (!same_now[j] && p->x == q->x && p->y == q->y && p->w == q->w && p->h == q->h && p->rgb == q->rgb &&
                p->a == q->a) {
                same_was[i] = same_now[j] = true;
                break;
            }
        }
    }
    /* With a pixel around each, for the edges' anti-aliasing */
    for (int i = 0; i < n_was; i++) {
        if (!same_was[i]) {
            ui_draw_region(m, was[i].x - 1, was[i].y - 1, was[i].w + 2, was[i].h + 2);
        }
    }
    for (int i = 0; i < n_now; i++) {
        if (!same_now[i]) {
            ui_draw_region(m, now[i].x - 1, now[i].y - 1, now[i].w + 2, now[i].h + 2);
        }
    }
    /* The on/off buttons that changed, with a little around each for the outline's anti-aliasing */
    use_layout(m);
    if (m->page == PAGE_NONE && !m->set.simple_view) {
        for (int i = 0; i < MON_COUNT; i++) {
            if (mon_state(before, i) != mon_state(&m->set, i)) {
                int x, w;
                mon_button_pos(i, &x, &w);
                ui_draw_region(m, x - 2, MON_Y - 2, w + 4, MON_H + 4);
            }
        }
    }
}

void ui_draw_list(const ui_model_t *m)
{
    if (m->page == PAGE_WIFI || m->page == PAGE_CLIPS) {
        ui_draw_region(m, 0, NET_LIST_Y, W, NET_LIST_H);
    }
}

/* ---- Hit testing ---- */

float ui_slider_frac_at(const ui_model_t *m, int x)
{
    const row_layout_t l = row_layout(m);
    if (!l.slider_x1) {
        return 0;
    }
    return clamp01((float)(x - l.slider_x0) / (l.slider_x1 - l.slider_x0));
}

/* -1 on the < of the value stepper centred on cx, 1 on its >, otherwise 0 */
static int stepper_side(int x, int cx)
{
    if (x >= cx - S(150) && x < cx - S(150) + S(95)) {
        return -1;
    }
    return x >= cx + S(55) && x < cx + S(55) + S(95) ? 1 : 0;
}

/* (x, y) lies in the rectangle rx, ry, rw, rh */
static bool in(int x, int y, int rx, int ry, int rw, int rh)
{
    return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

/* The item of the cell at (x, y), or -1 */
static int cell_at(const menu_cell_t *cells, int n, int x, int y)
{
    for (int i = 0; i < n; i++) {
        if (in(x, y, cells[i].x, cells[i].y, cells[i].w, cells[i].h)) {
            return cells[i].item;
        }
    }
    return -1;
}

/* A button in the bar at the bottom of a page, with some room for fingers */
static bool in_bar(int x, int y, int bx, int bw)
{
    return in(x, y, bx - 6, BAR_Y - 10, bw + 12, BAR_H + 16);
}

ui_hit_t ui_hit_test(const ui_model_t *m, int x, int y)
{
    ui_hit_t h = {HIT_NONE, 0, 0};
    use_layout(m);
    if (m->page == PAGE_PIN) {
        for (int k = 0; k < 12; k++) {
            int kx, ky;
            pin_key_pos(k, &kx, &ky);
            if (in(x, y, kx - 6, ky - 6, PIN_KEY_W + 12, PIN_KEY_H + 12)) {
                h.kind = HIT_PIN_KEY;
                h.index = pin_key_index(k);
                return h;
            }
        }
        if (in(x, y, PIN_CANCEL_X - 20, PIN_CANCEL_Y - 20, PIN_CANCEL_W + 40, H - (PIN_CANCEL_Y - 20))) {
            h.kind = HIT_PIN_CANCEL;
        }
        return h;
    }
    /* The bar at the bottom of the menu, presets, Wi-Fi and clips pages: BACK, and < > with more than one page */
    if (m->page == PAGE_MENU || m->page == PAGE_PRESETS || m->page == PAGE_WIFI || m->page == PAGE_CLIPS) {
        const bool pages = ui_page_count(m) > 1;
        if (in_bar(x, y, back_x(m), BAR_BACK_W)) {
            h.kind = HIT_PAGE_BACK;
        } else if (pages && in_bar(x, y, BAR_PREV_X, BAR_ARROW_W)) {
            h.kind = HIT_PAGE_PREV;
        } else if (pages && in_bar(x, y, BAR_NEXT_X, BAR_ARROW_W)) {
            h.kind = HIT_PAGE_NEXT;
        }
        if (h.kind != HIT_NONE) {
            return h;
        }
    }
    if (m->page == PAGE_MENU) {
        if (y < TITLE_H + 10) {
            h.index = tab_at(MENU_TABS, MENU_TAB_W, x);
            h.kind = h.index >= 0 ? HIT_MENU_TAB : HIT_NONE;
            return h;
        }
        menu_cell_t cells[MENU_CELLS_MAX];
        h.index = cell_at(cells, menu_cells(m, cells), x, y);
        h.kind = h.index >= 0 ? HIT_MENU_ITEM : HIT_NONE;
        return h;
    }
    if (m->page == PAGE_PRESETS) {
        if (in_bar(x, y, PS_SD_SAVE_X, PS_SD_W)) {
            h.kind = HIT_PRESETS_SD_SAVE;
            return h;
        }
        if (in_bar(x, y, PS_SD_LOAD_X, PS_SD_W)) {
            h.kind = HIT_PRESETS_SD_LOAD;
            return h;
        }
        static const ui_hit_kind_t actions[3] = {HIT_PRESETS_SAVE, HIT_PRESETS_LOAD, HIT_PRESETS_CLEAR};
        for (int r = 0; r < UI_PRESETS_PER_PAGE; r++) {
            const int i = m->preset_page * UI_PRESETS_PER_PAGE + r;
            if (i >= UI_PRESET_COUNT) {
                break;
            }
            int cx, cy;
            preset_card_pos(r, &cx, &cy);
            for (int b = 0; b < 3; b++) {
                if (in(x, y, cx + PS_BTN_X + b * PS_BTN_DX - 6, cy + PS_BTN_Y - 6, PS_BTN_W + 12, PS_BTN_H + 12)) {
                    h.kind = actions[b];
                    h.index = i;
                    return h;
                }
            }
            /* The name and values: rename */
            if (in(x, y, cx, cy, PS_CARD_W, PS_RENAME_H)) {
                h.kind = HIT_PRESETS_RENAME;
                h.index = i;
                return h;
            }
        }
        return h;
    }
    if (m->page == PAGE_KEYBOARD) {
        kb_key_t keys[48];
        const int n = kb_keys(keys);
        for (int i = 0; i < n; i++) {
            const kb_key_t *k = &keys[i];
            if (in(x, y, k->x - KB_GAP / 2, k->y - KB_GAP / 2, k->w + KB_GAP, k->h + KB_GAP)) {
                h.kind = HIT_KB_KEY;
                h.index = k->code;
                return h;
            }
        }
        return h;
    }
    if (m->page == PAGE_WIFI) {
        if (in(x, y, NET_SCAN_X, NET_SCAN_Y, NET_SCAN_W, NET_SCAN_H)) {
            h.kind = HIT_WIFI_SCAN;
        } else if (y >= NET_LIST_Y && y < NET_LIST_Y + NET_LIST_H) {
            /* The whole list area drags; a network is chosen by a tap on its row */
            const int i = (y - NET_LIST_Y + m->net_scroll) / NET_ROW_H;
            h.kind = HIT_WIFI_LIST;
            h.index = i < m->net_n && x >= MENU_X0 && x < MENU_X0 + NET_ROW_W ? i : -1;
        }
        return h;
    }
    if (m->page == PAGE_CLIPS) {
        if (in(x, y, NET_SCAN_X, NET_SCAN_Y, NET_SCAN_W, NET_SCAN_H)) {
            h.kind = HIT_CLIP_REFRESH;
        } else if (y >= NET_LIST_Y && y < NET_LIST_Y + NET_LIST_H) {
            /* As the Wi-Fi page's list: drags scroll, a tap on a row shows its clip */
            const int i = (y - NET_LIST_Y + m->clip_scroll) / NET_ROW_H;
            h.kind = HIT_CLIP_LIST;
            h.index = i < m->clip_n && x >= MENU_X0 && x < MENU_X0 + NET_ROW_W ? i : -1;
        }
        return h;
    }

    /* Status bar (a little taller than drawn, for fingers) */
    if (y < TOP_H + 16) {
        static const struct { int x0, x1; ui_hit_kind_t k; } cols[] = {
            {0, 118, HIT_FRAME}, {118, 262, HIT_FPS}, {262, 394, HIT_SHUTTER}, {394, X_MODE - 12, HIT_IRIS},
            {X_MODE - 12, X_EV - 12, HIT_MODE}, {X_EV - 12, X_ISO - 12, HIT_EV}, {X_ISO - 12, X_WB - 12, HIT_ISO},
            {X_WB - 12, 1058, HIT_WB}, {1058, 1094, HIT_LINK}, {1094, 1170, HIT_POWER}, {1170, W, HIT_SETTINGS},
        };
        for (size_t i = 0; i < sizeof(cols) / sizeof(cols[0]); i++) {
            if (x >= cols[i].x0 && x < cols[i].x1) {
                h.kind = cols[i].k;
                return h;
            }
        }
        return h;
    }
    /* Tab5 battery badge, under the camera's; the view badge right of it */
    if (y < STATUS_Y + STATUS_H + 4 && x >= X_PWR - 12 && x < X_PWR + 74) {
        h.kind = HIT_M5BAT;
        return h;
    }
    if (y < STATUS_Y + STATUS_H + 4 && x >= X_VIEW - 4) {
        h.kind = HIT_VIEW;
        return h;
    }
    /* The live view magnification beside or under CLEAN FEED (before the 2x badge under it) */
    int zx, zy, zw, zh;
    lvz_rect(m, &zx, &zy, &zw, &zh);
    if (in(x, y, zx - 4, zy - 4, zw + 8, zh + 8)) {
        h.kind = HIT_LV_ZOOM;
        return h;
    }
    if (!m->set.simple_view && y >= MON_Y - 8 && y < MON_Y + MON_H + 4) {
        for (int i = 0; i < MON_COUNT; i++) {
            int bx, bw;
            mon_button_pos(i, &bx, &bw);
            if (x >= bx - MON_GAP / 2 && x < bx + bw + MON_GAP / 2) {
                h.kind = HIT_MON_TOGGLE;
                h.index = i;
                return h;
            }
        }
    }
    /* The digital zoom badge while zoomed, under the frame icon's area; after the on/off buttons, whose margin
       reaches its corner */
    if (m->zoomed && in(x, y, X_FRAME_C - ZOOM_W / 2 - 10, ZOOM_Y - 6, ZOOM_W + 20, ZOOM_H + 16)) {
        h.kind = HIT_ZOOM_OUT;
        return h;
    }

    /* Playback panel: the picture above it, its info row, then LIVE, previous, next and LIST */
    if (m->popup == POP_PLAYBACK) {
        if (y < PRE_Y) {
            h.kind = HIT_VIDEO;
        } else if (y < ROW_Y) {
            h.kind = HIT_PANEL;
        } else {
            h.kind = HIT_PANEL;
            if (in(x, y, PB_LIVE_X - 10, ROW_Y, PB_SIDE_W + 20, H - ROW_Y)) {
                h.kind = HIT_PLAYBACK;
                h.index = PB_LIVE;
            } else if (in(x, y, PB_LIST_X - 10, ROW_Y, PB_SIDE_W + 20, H - ROW_Y)) {
                h.kind = HIT_PLAYBACK;
                h.index = PB_LIST;
            }
            for (int b = PB_PREV; b <= PB_NEXT; b += PB_NEXT - PB_PREV) {
                if (in(x, y, pb_x(b) - PB_GAP / 2, ROW_Y, PB_BTN_W + PB_GAP, H - ROW_Y)) {
                    h.kind = HIT_PLAYBACK;
                    h.index = b;
                }
            }
        }
        return h;
    }
    if (m->popup != POP_NONE) {
        const row_layout_t l = row_layout(m);
        /* The project frame rate row (off-speed): its stepper as value 2, its slider as slider 1 */
        if (proj_row(m) && y >= PROJ_Y && y < PRE_Y) {
            const int side = stepper_side(x, l.val_x[0]);
            h.kind = side < 0 ? HIT_DEC : side > 0 ? HIT_INC : HIT_PANEL;
            h.index = 2;
            if (!side && x >= l.slider_x0 - 30 && x < l.slider_x1 + 30) {
                h.kind = HIT_SLIDER;
                h.index = 1;
                h.frac = ui_slider_frac_at(m, x);
            }
            return h;
        }
        /* The white balance's shift row: its steppers as values 2 (blue/amber) and 3 (magenta/green) */
        if (m->popup == POP_WB && y >= PROJ_Y && y < PRE_Y) {
            h.kind = HIT_PANEL;
            for (int i = 0; i < 2; i++) {
                const int side = stepper_side(x, SHIFT_CX(i));
                if (side) {
                    h.kind = side < 0 ? HIT_DEC : HIT_INC;
                    h.index = 2 + i;
                }
            }
            return h;
        }
        const int top = l.presets ? PRE_Y : ROW_Y;
        if (y < top) {
            h.kind = HIT_VIDEO;
            return h;
        }
        if (y < ROW_Y) {
            h.kind = HIT_PANEL;
            if (l.presets) {
                h.kind = m->popup == POP_TOOLS ? HIT_TOOL : HIT_PRESET;
                h.index = x * l.presets / W;
            }
            return h;
        }
        h.kind = HIT_PANEL;
        /* The shooting modes, spread over the control row: HIT_PRESET with their index */
        if (m->popup == POP_MODE) {
            if (connected(m) && m->cam.mode_n > 0) {
                h.kind = HIT_PRESET;
                h.index = x * m->cam.mode_n / W;
            }
            return h;
        }
        if (l.toggle_x && in(x, y, l.toggle_x - 20, ROW_Y, TOGGLE_W + 40, H - ROW_Y)) {
            h.kind = HIT_TOGGLE;
            return h;
        }
        for (int i = 0; i < 2; i++) {
            const int side = l.val_x[i] ? stepper_side(x, l.val_x[i]) : 0;
            if (side) {
                h.kind = side < 0 ? HIT_DEC : HIT_INC;
                h.index = i;
                return h;
            }
        }
        if (l.slider_x1 && x >= l.slider_x0 - 30 && x < l.slider_x1 + 30) {
            h.kind = HIT_SLIDER;
            h.frac = ui_slider_frac_at(m, x);
            return h;
        }
        /* The auto exposure modes, or the shutter's presets, in the control row: HIT_PRESET with their index */
        const int8_t *ae = panel_ae_modes(m);
        if (ae || m->popup == POP_SHUTTER) {
            for (int i = 0; i < UI_SHUTTER_PRESET_COUNT; i++) {
                const int cx = ae ? AE_X(i) : SHUTTER_PRESET_X(i), hw = ae ? 160 : 80;
                if (x >= cx - hw && x < cx + hw) {
                    h.kind = HIT_PRESET;
                    h.index = i;
                    return h;
                }
            }
        }
        return h;
    }

    if (in(x, y, PLAY_X - 8, PLAY_Y - 8, PLAY_W + 16, PLAY_H + 16)) {
        h.kind = HIT_PLAY_CLIP;
        return h;
    }
    /* Focus slider and AF button: in the bottom bar, or on their own row */
    if (y >= L->focus_top && y < L->focus_bottom) {
        if (x >= AF_X - 8) {
            h.kind = HIT_AF;
            return h;
        }
        if (x >= FOCUS_X0 - 16) {
            h.kind = HIT_FOCUS;
            h.frac = ui_focus_frac_at(m, x);
            return h;
        }
    }
    /* Bottom bar: the record button, and left of it the recording format and the preset button; the picture
       left of those */
    if (y >= BOT_Y - 10) {
        if ((x - REC_CX) * (x - REC_CX) + (y - REC_CY) * (y - REC_CY) < S(50) * S(50)) {
            h.kind = HIT_RECORD;
        } else if (x < PRESET_X - 6) {
            h.kind = !m->set.simple_view && x >= FMT_X - 6 ? HIT_FORMAT : HIT_VIDEO;
        } else if (x < REC_CX - S(50)) {
            h.kind = HIT_PRESETS_OPEN;
        }
        return h;
    }
    h.kind = HIT_VIDEO;
    return h;
}
