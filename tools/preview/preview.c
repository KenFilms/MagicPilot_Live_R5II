/*
 * Desktop preview of the overlay UI. Draws a set of UI states with the firmware's own drawing and
 * compositing code over a background picture and writes each as raw RGB (see render.py). The video tools
 * (zebra, false colour, peaking) are drawn into the background as the firmware draws them into the picture.
 * With --touch it prints instead what ui_hit_test finds in each of them (see tools/check).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "overlay.h"
#include "gfx.h"
#include "ui_draw.h"
#include "vtools.h"

static uint16_t bg[OV_W * OV_H];
static bool s_touch;                /* --touch: the touch map of every scene instead of its picture */
static uint8_t s_tools;             /* the video tools of the scene drawn last */

/* The recording settings an R5 Mark II (firmware 1.3.2) reported: XF-HEVC S 4:2:2 10-bit, 4K DCI 24p IPB */
static void canon_rec(cam_rec_t *r)
{
    static const char *const formats[] = {
        "raw", "xfhevcs-ycc422-10bit", "xfhevcs-ycc420-10bit", "xfavcs-ycc422-10bit", "xfavcs-ycc420-8bit",
    };
    static const cam_quality_t qualities[] = {
        {8192, 4320, 2500, 0, 0, false}, {8192, 4320, 2500, 0, 1, false}, {8192, 4320, 2500, 1, 0, false},
        {8192, 4320, 2400, 0, 2, false}, {8192, 4320, 2400, 0, 0, false}, {8192, 4320, 2400, 0, 1, false},
        {8192, 4320, 2400, 1, 0, false}, {7680, 4320, 2500, 0, 0, false}, {7680, 4320, 2500, 0, 1, false},
        {7680, 4320, 2500, 1, 0, false}, {4096, 2160, 10000, 1, 0, false}, {4096, 2160, 5000, 1, 0, false},
        {4096, 2160, 2500, 1, 0, false}, {4096, 2160, 2500, 1, 0, true}, {4096, 2160, 2400, 1, 0, false},
        {4096, 2160, 2400, 1, 0, true}, {3840, 2160, 10000, 1, 0, false}, {3840, 2160, 5000, 1, 0, false},
        {3840, 2160, 2500, 1, 0, false}, {3840, 2160, 2500, 1, 0, true}, {2048, 1080, 20000, 1, 0, false},
        {2048, 1080, 10000, 1, 0, false}, {2048, 1080, 5000, 1, 0, false}, {2048, 1080, 5000, 1, 0, true},
        {2048, 1080, 2500, 1, 0, false}, {2048, 1080, 2500, 1, 0, true}, {2048, 1080, 2400, 1, 0, false},
        {2048, 1080, 2400, 1, 0, true}, {1920, 1080, 20000, 1, 0, false}, {1920, 1080, 10000, 1, 0, false},
        {1920, 1080, 5000, 1, 0, false}, {1920, 1080, 5000, 1, 0, true}, {1920, 1080, 2500, 1, 0, false},
        {1920, 1080, 2500, 1, 0, true},
    };
    static const char *const styles[] = {
        "standard", "portrait", "landscape", "neutral", "faithful", "monochrome", "auto", "finedetail", "userdef1",
        "userdef2", "userdef3",
    };
    memset(r, 0, sizeof(*r));
    r->format_n = sizeof(formats) / sizeof(formats[0]);
    for (int i = 0; i < r->format_n; i++) {
        strcpy(r->formats[i], formats[i]);
    }
    r->format = 1;
    r->quality_n = sizeof(qualities) / sizeof(qualities[0]);
    memcpy(r->qualities, qualities, sizeof(qualities));
    r->quality = 14;
    r->style_n = sizeof(styles) / sizeof(styles[0]);
    for (int i = 0; i < r->style_n; i++) {
        strcpy(r->styles[i], styles[i]);
        r->sharpness[i] = 4;
    }
    r->style = 3;
    r->sharpness[3] = 0;
    r->sharpness_max = 7;
    for (int i = 0; i < CAM_SW_COUNT; i++) {
        r->sw[i] = (cam_switch_t){i == CAM_SW_SOUND, true};
    }
}

/* The model every scene starts from: connected to an R5 Mark II in M (fixed ISO), as it reported its values */
static void connected_state(ui_model_t *m)
{
    memset(m, 0, sizeof(*m));
    cam_state_t *c = &m->cam;
    c->link = CAM_LINK_CONNECTED;
    strcpy(c->status, "Connected");
    strcpy(c->name, "Canon EOS R5m2");
    c->iso = 400;
    strcpy(c->iso_str, "400");
    c->iso_numbers = 25;            /* 100 to 25600 in third stops, besides AUTO */
    c->shutter_speed_mode = true;
    c->shutter_speed = 50;
    strcpy(c->tv_str, "1/50");
    /* The R5 Mark II's speeds for movies at 24 and 25 fps */
    static const char *const tvs[] = {
        "1/8", "1/10", "1/13", "1/15", "1/20", "1/25", "1/30", "1/40", "1/50", "1/60", "1/80", "1/100", "1/125",
        "1/160", "1/200", "1/250", "1/320", "1/400", "1/500", "1/640", "1/800", "1/1000", "1/1250", "1/1600",
        "1/2000", "1/2500", "1/3200", "1/4000", "1/5000", "1/6400", "1/8000",
    };
    for (size_t i = 0; i < sizeof(tvs) / sizeof(tvs[0]); i++) {
        strcpy(c->tvs[c->tv_n++], tvs[i]);
    }
    c->have_iris = true;
    c->iris_av = cam_iris_av(2.8f);
    strcpy(c->av_str, "f2.8");
    c->have_format = true;
    c->file_fps = c->sensor_fps = 24;
    c->width = 4096;
    c->height = 2160;
    c->have_wb = true;
    c->wb_kelvin = 5600;
    strcpy(c->wb_mode, "colortemp");
    c->have_wb_shift = true;
    c->wb_shift[0] = 2;
    c->wb_shift[1] = -1;
    c->wb_shift_min = -9;
    c->wb_shift_max = 9;
    static const char *const modes[] = {"P", "Tv", "Av", "M", "C1", "C2", "C3", "A+"};
    c->mode_n = sizeof(modes) / sizeof(modes[0]);
    for (int i = 0; i < c->mode_n; i++) {
        strcpy(c->modes[i], modes[i]);
    }
    strcpy(c->mode, "M");
    strcpy(c->ev, "0");
    c->ev_n = 1;
    c->ev_i = 0;
    c->lv_zoom = 1;
    c->lv_zoom_n = 3;
    c->lv_zooms[0] = 1;
    c->lv_zooms[1] = 6;
    c->lv_zooms[2] = 15;
    c->ae_mode = -1;
    c->dynamic_range = c->sharpening = c->codec = c->codec_variant = -1;
    c->slot_medium[0] = c->slot_medium[1] = -1;
    c->card_movie = 1;
    c->cards = 3;
    c->slot_remaining[0] = -1;
    c->slot_remaining[1] = 2491;
    c->slot_remaining[2] = -1;
    c->recordable = 2491;
    strcpy(c->battery, "1/4");
    c->focus = 1024;
    canon_rec(&c->rec);
    m->set = (ui_settings_t){.grid_style = 0, .guide_ratio = 1, .guide_opacity = 60, .safe_pct = 90, .brightness = 95,
                             .live_view = true, .wifi_view = true};
    strcpy(m->hdmi_info, "Wi-Fi from the camera");
    m->m5_mv = 7836;
    m->m5_pct = 78;
    m->preset_active = -1;
    m->preset_armed = -1;
    m->rec_secs = -1;
    m->clip_shown = -1;
    strcpy(m->cp_version, "1.4.1");
}

/* The clips an R5 Mark II listed on its SD card: reel 4, clips 6 to 26, newest first */
static void some_clips(ui_model_t *m)
{
    static const int clips[] = {26, 25, 24, 23, 22, 21, 20, 19, 18, 17, 16, 15, 14, 8, 7, 6};
    m->clip_n = sizeof(clips) / sizeof(clips[0]);
    for (int i = 0; i < m->clip_n; i++) {
        snprintf(m->clips[i].name, sizeof(m->clips[i].name), "A004C%03d", clips[i]);
        snprintf(m->clips[i].when, sizeof(m->clips[i].when), "%s %02d:%02d", clips[i] >= 14 ? "25.11.26" : "24.11.26",
                 18 - i / 4, (clips[i] * 7) % 60);
        m->clips[i].card = 2;
    }
}

/* Presets for the preset scenes: full ones, one without name, iris or codec, a named unused slot, the longest */
static void some_presets(ui_model_t *m)
{
    m->presets[0] = (ui_preset_t){true, 0, 24, 24, 5600, 0, cam_iris_av(2.8f), 800, 18000, "Day exterior", CAM_CODEC_BRAW, 4,
                                  6144, 3456, false};
    m->presets[1] = (ui_preset_t){true, CAM_FMT_OFF_SPEED, 24, 60, 3200, 10, cam_iris_av(4.0f), 1250, 17280, "Interview A-Cam", CAM_CODEC_PRORES, 0,
                                  4096, 2160, true};
    m->presets[2] = (ui_preset_t){true, CAM_FMT_FILE_MRATE | CAM_FMT_SENSOR_MRATE, 24, 24, 4300, -6, INT16_MIN, 25600, 34560, "", -1, -1};
    m->presets[4].name[0] = 0;
    strcpy(m->presets[5].name, "Night");
    /* The longest summary and name */
    m->presets[6] = (ui_preset_t){true, CAM_FMT_OFF_SPEED | CAM_FMT_FILE_MRATE, 24, 120, 10000, -50, cam_iris_av(16.0f), 25600, 17280,
                                  "WWWWWWWWWWWWWWWW", CAM_CODEC_PRORES, 3, 3728, 3104, true};
}

static void write_frame(const char *dir, const char *name);

/* What a touch finds every 3 px: a line where it changes along a row (the index only counts with a kind) */
static void touch_map(const ui_model_t *m, const char *name)
{
    for (int y = 0; y < OV_H; y += 3) {
        int last_k = -1, last_i = 0, last_f = 0;
        for (int x = 0; x < OV_W; x += 3) {
            const ui_hit_t h = ui_hit_test(m, x, y);
            const int i = h.kind == HIT_NONE ? 0 : h.index, f = (int)lroundf(h.frac * 10000);
            if (h.kind != last_k || i != last_i || f != last_f) {
                printf("%s %d %d: %d %d %d\n", name, y, x, h.kind, i, f);
                last_k = h.kind;
                last_i = i;
                last_f = f;
            }
        }
    }
}

/* Draws a scene whole and writes it to dir/name.rgb, or with --touch prints its touch map instead */
static void render(const ui_model_t *m, const char *dir, const char *name)
{
    /* The FPS panel's off-speed rows as the firmware has them when they don't slide, unless a scene sets them */
    static ui_model_t c;
    c = *m;
    c.live = c.set.live_view;       /* with the camera's picture */
    if (c.popup == POP_FPS && c.fps_rows == 0) {
        c.fps_rows = (c.cam.format_flags & CAM_FMT_OFF_SPEED) ? 1.0f : 0.0f;
    }
    s_tools = c.live && c.page == PAGE_NONE ? c.set.video_tools : 0;
    ui_draw_all(&c);
    overlay_commit();
    if (s_touch) {
        touch_map(&c, name);
        return;
    }
    write_frame(dir, name);
}

/* The overlay as drawn so far over the background (with the scene's video tools), as 8-bit RGB in dir/name.rgb
   (nothing with --touch) */
static void write_frame(const char *dir, const char *name)
{
    if (s_touch) {
        return;
    }
    static uint16_t pic[OV_W * OV_H];
    memcpy(pic, bg, sizeof(pic));
    vtools_apply(pic, OV_W, OV_H, OV_W, s_tools);
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.rgb", dir, name);
    FILE *f = fopen(path, "wb");
    for (int y = 0; y < OV_H; y++) {
        uint16_t *row = pic + y * OV_W;
        overlay_composite_row(row, y);
        uint8_t out[OV_W * 3];
        for (int x = 0; x < OV_W; x++) {
            const uint16_t p = row[x];
            out[x * 3 + 0] = (uint8_t)(((p >> 11) & 31) * 255 / 31);
            out[x * 3 + 1] = (uint8_t)(((p >> 5) & 63) * 255 / 63);
            out[x * 3 + 2] = (uint8_t)((p & 31) * 255 / 31);
        }
        fwrite(out, 1, sizeof(out), f);
    }
    fclose(f);
    printf("%s\n", path);
}

/* Every scene in turn, each from connected_state() or the scene before; the drag ones redraw a part only */
int main(int argc, char **argv)
{
    s_touch = argc == 2 && strcmp(argv[1], "--touch") == 0;
    if (argc != 3 && !s_touch) {
        fprintf(stderr, "usage: preview <background.rgb565> <out_dir>\n       preview --touch\n");
        return 1;
    }
    if (!s_touch) {
        FILE *f = fopen(argv[1], "rb");
        if (!f || fread(bg, 2, OV_W * OV_H, f) != OV_W * OV_H) {
            fprintf(stderr, "cannot read background\n");
            return 1;
        }
        fclose(f);
    }
    overlay_init();
    const char *dir = s_touch ? "" : argv[2];
    ui_model_t m;

    connected_state(&m);
    render(&m, dir, "main");
    m.zoomed = true;
    render(&m, dir, "main_zoomed");
    m.set.simple_view = true;
    render(&m, dir, "main_zoomed_simple");
    /* Zooming out redraws only the status band: the badge must be gone */
    m.zoomed = false;
    ui_draw_status(&m);
    overlay_commit();
    write_frame(dir, "main_unzoomed_status");

    connected_state(&m);
    m.cam.link = CAM_LINK_SCANNING;
    strcpy(m.cam.status, "Searching for camera");
    render(&m, dir, "disconnected");

    /* Recording for 1:23 */
    connected_state(&m);
    m.cam.transport_mode = 2;
    m.rec_secs = 83;
    render(&m, dir, "recording");
    m.set.simple_view = true;
    render(&m, dir, "recording_simple");

    /* The Tab5's overlays: frame guide 2.39:1, grid (both), safe area; then clean feed, which switches them off */
    connected_state(&m);
    m.set.guides = m.set.grid = m.set.safe = true;
    m.set.grid_style = 2;
    render(&m, dir, "main_guides");
    m.set.guide_ratio = 7;      /* 4:3: pillarboxed */
    m.set.grid = false;
    render(&m, dir, "main_guides_43");
    connected_state(&m);
    m.set.clean_feed = true;
    m.set.clean_restore = UI_OV_GUIDE | UI_OV_GRID;
    render(&m, dir, "main_clean_feed");

#if VTOOLS_ENABLED
    /* The video tools on the test picture */
    connected_state(&m);
    m.set.video_tools = UI_VT_ZEBRA;
    render(&m, dir, "main_zebra");
    m.set.video_tools = UI_VT_FALSE_COLOR;
    render(&m, dir, "main_false_color");
    m.set.video_tools = UI_VT_FALSE_COLOR | UI_VT_ZEBRA;
    m.set.guides = true;
    render(&m, dir, "main_all_tools");
#endif

    /* Live view magnified 6x; movies to the CFexpress card with more than an hour left; an SD card only */
    connected_state(&m);
    m.cam.lv_zoom = 6;
    m.cam.card_movie = 0;
    m.cam.slot_remaining[0] = 5423;
    m.cam.slot_remaining[1] = -1;
    render(&m, dir, "main_lvzoom_cfexpress");
    connected_state(&m);
    m.cam.cards = 2;
    m.cam.lv_zoom = 15;
    render(&m, dir, "main_sd_only");

    static const ui_popup_t pops[] = {POP_ISO, POP_WB, POP_MODE, POP_EV, POP_SHUTTER, POP_IRIS, POP_TOOLS};
    static const char *pop_names[] = {"pop_iso", "pop_wb", "pop_mode", "pop_ev", "pop_shutter", "pop_iris", "pop_tools"};
    for (size_t i = 0; i < sizeof(pops) / sizeof(pops[0]); i++) {
        connected_state(&m);
        m.popup = pops[i];
        if (pops[i] == POP_TOOLS) {
            m.set.guides = true;
            m.tool = TOOL_GUIDES;
        }
        render(&m, dir, pop_names[i]);
    }
    /* Av: exposure compensation adjustable, +1 1/3 of -3 .. +3 in thirds */
    connected_state(&m);
    strcpy(m.cam.mode, "Av");
    strcpy(m.cam.ev, "+1 1/3");
    m.cam.ev_n = 19;
    m.cam.ev_i = 13;
    m.popup = POP_EV;
    render(&m, dir, "pop_ev_av");
    m.popup = POP_MODE;
    render(&m, dir, "pop_mode_av");
    /* ISO AUTO; the camera's daylight white balance */
    connected_state(&m);
    m.cam.iso = 0;
    strcpy(m.cam.iso_str, "auto");
    m.popup = POP_ISO;
    render(&m, dir, "pop_iso_auto");
    /* A mode in which the camera sets ISO itself: it takes AUTO only */
    strcpy(m.cam.mode, "Av");
    m.cam.iso_numbers = 0;
    render(&m, dir, "pop_iso_auto_only");
    connected_state(&m);
    strcpy(m.cam.wb_mode, "daylight");
    strcpy(m.cam.wb_label, "DAY");
    m.cam.wb_shift[0] = 0;
    m.cam.wb_shift[1] = 0;
    m.popup = POP_WB;
    render(&m, dir, "pop_wb_daylight");

    /* The clips page, and a clip shown with the playback panel */
    connected_state(&m);
    some_clips(&m);
    m.page = PAGE_CLIPS;
    render(&m, dir, "page_clips");
    m.clip_n = 0;
    m.clip_listing = true;
    render(&m, dir, "page_clips_reading");
    connected_state(&m);
    some_clips(&m);
    m.clip_shown = 2;
    m.popup = POP_PLAYBACK;
    render(&m, dir, "pop_playback");
    m.clip_shown = 0;
    render(&m, dir, "pop_playback_newest");
    m.set.live_view = false;
    render(&m, dir, "remote_playback");

    /* The simple view: the magnifier as wide as the name box */
    connected_state(&m);
    m.set.simple_view = true;
    m.cam.lv_zoom = 6;
    render(&m, dir, "main_simple_lvzoom");

    connected_state(&m);
    m.page = PAGE_PIN;
    strcpy(m.pin, "482");
    m.pin_len = 3;
    render(&m, dir, "page_pin");

    connected_state(&m);
    m.page = PAGE_MENU;
    render(&m, dir, "page_menu_record1");
    m.menu_page = 1;
    render(&m, dir, "page_menu_record2");
    m.menu_tab = 1;
    m.menu_page = 0;
    strcpy(m.net_ssid, "EOSR5m2-012345_Canon0A");
    strcpy(m.api_user, "camuser");
    render(&m, dir, "page_menu_remote");
    /* The camera refused the login: step 3 in orange, the camera and its network done */
    m.cam.link = CAM_LINK_IDLE;
    m.cam.step = CAM_STEP_LOGIN;
    strcpy(m.cam.status, "Camera API login refused");
    render(&m, dir, "page_menu_remote_login");
    /* On the camera's network, looking for its API */
    m.cam.link = CAM_LINK_CONNECTING;
    m.cam.step = CAM_STEP_NONE;
    strcpy(m.cam.status, "Looking for the camera");
    render(&m, dir, "page_menu_remote_looking");
    m.cam.link = CAM_LINK_CONNECTED;
    strcpy(m.cam.status, "Connected");

    /* The Wi-Fi page: the camera's network first, more networks than fit (scrolled a little) */
    static const cam_net_t nets[] = {
        {"EOSR5m2-012345_Canon0A", -48, true, true}, {"FRITZ!Box 7590 XY", -52, true, false},
        {"FRITZ!Box Gastzugang", -55, true, false}, {"Vodafone-4C2D", -67, true, false},
        {"Telekom_FON", -71, false, false}, {"DIRECT-xx-HP OfficeJet", -74, true, false},
        {"Pixel_7731", -80, true, false}, {"o2-WLAN42", -86, true, false},
    };
    memcpy(m.nets, nets, sizeof(nets));
    m.net_n = sizeof(nets) / sizeof(nets[0]);
    m.page = PAGE_WIFI;
    render(&m, dir, "page_wifi");
    m.net_scroll = 120;
    render(&m, dir, "page_wifi_scrolled");
    m.net_n = 0;
    m.net_scanning = true;
    m.net_scroll = 0;
    render(&m, dir, "page_wifi_searching");
    m.page = PAGE_KEYBOARD;
    m.kb_slot = UI_KB_WIFI;
    m.net_pick = 0;
    m.net_n = 1;
    strcpy(m.kb_text, "abcd1234");
    m.kb_len = (uint8_t)strlen(m.kb_text);
    m.kb_max = UI_KB_TEXT_MAX;
    render(&m, dir, "page_wifi_password");

    /* First-time setup, as the step-by-step guide shows it: no network chosen yet, so no camera */
    connected_state(&m);
    m.cam.link = CAM_LINK_IDLE;
    m.cam.step = CAM_STEP_NETWORK;
    strcpy(m.cam.status, "Choose the camera Wi-Fi: Settings, REMOTE");
    render(&m, dir, "setup_main");
    m.page = PAGE_MENU;
    m.menu_tab = 1;
    m.menu_page = 0;
    render(&m, dir, "setup_menu_remote");
    memcpy(m.nets, nets, sizeof(nets));
    m.net_n = sizeof(nets) / sizeof(nets[0]);
    m.page = PAGE_WIFI;
    render(&m, dir, "setup_wifi");
    m.page = PAGE_KEYBOARD;
    m.kb_slot = UI_KB_WIFI;
    m.net_pick = 0;
    strcpy(m.kb_text, "abcd1234");
    m.kb_len = (uint8_t)strlen(m.kb_text);
    m.kb_max = UI_KB_TEXT_MAX;
    render(&m, dir, "setup_wifi_password");

    /* On the camera's network, the camera asks for its API's login, typed on the Tab5 (an example user) */
    strcpy(m.net_ssid, nets[0].ssid);
    m.cam.step = CAM_STEP_LOGIN;
    strcpy(m.cam.status, "Camera API needs a login: Settings, REMOTE");
    m.page = PAGE_MENU;
    m.menu_tab = 1;
    m.menu_page = 0;
    render(&m, dir, "setup_menu_login");
    strcpy(m.api_user, "camuser");
    m.page = PAGE_KEYBOARD;
    m.kb_slot = UI_KB_API_USER;
    strcpy(m.kb_text, m.api_user);
    m.kb_len = (uint8_t)strlen(m.kb_text);
    m.kb_max = UI_API_USER_MAX;
    m.kb_shift = 0;
    render(&m, dir, "setup_login_user");
    m.kb_text[0] = 0;
    m.kb_len = 0;
    render(&m, dir, "setup_login_none");
    m.kb_slot = UI_KB_API_PASS;
    strcpy(m.kb_user, m.api_user);
    strcpy(m.kb_text, "abcdefgh");
    m.kb_len = (uint8_t)strlen(m.kb_text);
    m.kb_max = UI_KB_TEXT_MAX;
    render(&m, dir, "setup_login_password");

    connected_state(&m);
    strcpy(m.cam.battery, "FULL");
    render(&m, dir, "power_level");
    /* A low camera battery: red, and dark in its blink's off half */
    strcpy(m.cam.battery, "LOW");
    render(&m, dir, "power_low");
    m.blink_off = true;
    render(&m, dir, "power_low_off");
    m.blink_off = false;
    strcpy(m.cam.battery, "FULL");
    m.set.m5bat_voltage = true;
    m.m5_pct = 12;
    render(&m, dir, "m5bat_voltage_low");

    connected_state(&m);
    some_presets(&m);
    m.preset_active = 1;
    m.cam.focus = 860;
    render(&m, dir, "main_preset");
    m.set.simple_view = true;
    render(&m, dir, "main_simple");
    m.set.simple_view = false;
#if VTOOLS_ENABLED
    m.set.video_tools = UI_VT_ZEBRA | UI_VT_FALSE_COLOR;
#endif
    m.set.safe = true;
    m.set.grid = true;
    strcpy(m.toast, "Tap CLEAR again to erase Interview A-Cam");
    render(&m, dir, "main_mon_toggles");
    m.set.video_tools = 0;
    m.set.safe = m.set.grid = false;
    m.toast[0] = 0;
    /* Focus drag: only the slider and the percentage are redrawn */
    m.cam.focus = 1700;
    ui_draw_focus(&m);
    overlay_commit();
    write_frame(dir, "focus_after_drag");
    render(&m, dir, "focus_full_redraw");
    m.preset_active = 6;
    m.cam.focus = 2048;
    render(&m, dir, "main_preset_long");
    m.preset_active = 2;
    m.cam.focus = 0;
    render(&m, dir, "main_preset_default");
    m.page = PAGE_PRESETS;
    render(&m, dir, "page_presets");
    m.preset_page = 1;
    m.preset_armed = 6;
    strcpy(m.toast, "Tap CLEAR again to erase WWWWWWWWWWWWWWWW");
    render(&m, dir, "page_presets_armed");
    m.preset_page = 0;
    m.preset_armed = UI_PRESET_ARMED_SD;
    strcpy(m.toast, "Tap again to replace all presets from SD");
    render(&m, dir, "page_presets_sd_armed");
    m.preset_armed = -1;

    m.page = PAGE_KEYBOARD;
    m.kb_slot = 1;
    strcpy(m.kb_text, "Interview A-Cam");
    m.kb_len = (uint8_t)strlen(m.kb_text);
    m.kb_max = UI_PRESET_NAME_MAX;
    m.kb_shift = 0;
    render(&m, dir, "page_keyboard");
    m.kb_slot = 3;
    m.kb_text[0] = 0;
    m.kb_len = 0;
    m.kb_shift = 1;
    render(&m, dir, "page_keyboard_empty");

    connected_state(&m);
    m.page = PAGE_PRESETS;
    m.cam.link = CAM_LINK_SCANNING;
    strcpy(m.cam.status, "Searching for camera");
    m.m5_mv = 0;
    render(&m, dir, "page_presets_empty");

    /* Without live view: bigger controls, the focus slider on its own row */
    connected_state(&m);
    m.set.live_view = false;
    m.cam.focus = 1300;
    m.set.grid = true;
#if VTOOLS_ENABLED
    m.set.video_tools = UI_VT_ZEBRA;
#endif
    m.preset_active = 1;
    some_presets(&m);
    render(&m, dir, "remote_main");
    m.set.simple_view = true;
    render(&m, dir, "remote_simple");
    m.set.simple_view = false;
    m.popup = POP_WB;
    render(&m, dir, "remote_wb");
    m.popup = POP_SHUTTER;
    render(&m, dir, "remote_shutter");
    m.popup = POP_MODE;
    render(&m, dir, "remote_mode");
    m.popup = POP_EV;
    render(&m, dir, "remote_ev");
    return 0;
}
