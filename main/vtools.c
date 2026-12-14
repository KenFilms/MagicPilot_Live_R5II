/*
 * False colour, peaking and zebra on the decoded picture. See vtools.h.
 *
 * One pass over the picture, a row at a time, each pixel judged by its luma (BT.601, full range as JPEG decodes
 * it). False colour replaces every pixel. Peaking marks a pixel where the luma of its neighbours left and right,
 * or above and below, differs a lot: the sharp edges, which are in focus. The luma of three rows is kept, as the
 * row above is already written when the one under it is judged. Zebra marks stripes over the highlights.
 */

#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "vtools.h"
#include "ui_draw.h"

#define ZEBRA_Y         242         /* 95 %: zebra stripes over everything this bright or brighter */
#define ZEBRA_PERIOD    8           /* diagonal stripes, this many pixels apart, ... */
#define ZEBRA_STRIPE    3           /* ... this many wide */
#define C_ZEBRA         0x0000      /* black */
#define PEAK_EDGE       56          /* peaking: the luma differences across a pixel (left to right plus top to
                                       bottom, 0..510) from which it is an edge in focus */
#define C_PEAK          0xF800      /* red ... */
#define C_PEAK_FC       0x07FF      /* ... or cyan over false colour, which has red for clipping */
#define VT_W_MAX        1920        /* the widest picture: wider ones are done up to this width */

static uint16_t s_false[256];       /* false colour of each luma */
static bool s_false_ready;

static uint16_t rgb565(int r, int g, int b)
{
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

/* Luma 0..255 of an RGB565 pixel */
static inline uint8_t luma(uint16_t p)
{
    const uint32_t r = p >> 11, g = (p >> 5) & 63, b = p & 31;
    return (uint8_t)((r * 630 + g * 608 + b * 240 + 128) >> 8);
}

/*
 * False colour as on cinema monitors: the picture in grey, with the levels that matter for exposure in colour.
 * Purple: black clipping (< 2.5 %); blue: deep shadows (< 10 %); green: middle grey (38 .. 42 %); pink: skin one
 * stop over middle grey (52 .. 56 %); yellow: close to clipping (93 .. 98 %); red: clipping (98 % and over)
 */
static void false_colour_init(void)
{
    for (int y = 0; y < 256; y++) {
        uint16_t c = rgb565(y, y, y);
        if (y < 7) {
            c = rgb565(150, 40, 220);
        } else if (y < 26) {
            c = rgb565(30, 90, 255);
        } else if (y >= 97 && y <= 107) {
            c = rgb565(40, 200, 60);
        } else if (y >= 133 && y <= 143) {
            c = rgb565(255, 120, 190);
        } else if (y >= 237 && y < 250) {
            c = rgb565(255, 230, 0);
        } else if (y >= 250) {
            c = rgb565(255, 20, 20);
        }
        s_false[y] = c;
    }
    s_false_ready = true;
}

/* The picture being worked on, a run of rows at a time (vtools_rows) */
static struct {
    uint8_t tools;
    int w;                          /* pixels per row done */
    int y;                          /* the next row's number, for zebra's stripes */
    bool fast;                      /* peaking in pairs of pixels (word rows), decided at the top row */
    uint32_t peak_col;
    uint8_t *above, *here, *below;  /* the luma of three rows, a byte a pixel ... */
    uint32_t *wa, *wh, *wb;         /* ... or in pairs (fast): a 16-bit lane a pixel, the first in the low one */
} s_vt;

/* The luma of three rows (above, this, below), with a pixel (or a pair) more at either end, as the edge pixel's */
static union {
    uint8_t bytes[3][VT_W_MAX + 2];
    uint32_t pairs[3][VT_W_MAX / 2 + 2];
} s_luma;

/* |a - b|: without a branch (max(d, -d) on the ESP32-P4) */
static inline uint32_t absd(int a, int b)
{
    const int d = a - b;
    return (uint32_t)(d < 0 ? -d : d);
}

/* The luma of the w pixels of row into out[0 .. w - 1], and out[-1], out[w] as the edge pixels' */
static void luma_row(const uint16_t *row, uint8_t *out, int w)
{
    for (int x = 0; x < w; x++) {
        out[x] = luma(row[x]);
    }
    out[-1] = out[0];
    out[w] = out[w - 1];
}

/* The luma of a pair of pixels (a 32-bit word, the first in the low half) at once: the first's in bits 8..15,
   the second's in bits 24..31. Each half's sum stays under 65536, so the halves don't run into each other */
static inline uint32_t luma2(uint32_t q)
{
    const uint32_t r = (q >> 11) & 0x001F001Fu, g = (q >> 5) & 0x003F003Fu, b = q & 0x001F001Fu;
    return r * 630 + g * 608 + b * 240 + 0x00800080u;
}

/* False colour alone, in pairs of pixels: no neighbours needed */
static void fc_row(uint32_t *row, int pairs, const uint16_t *restrict lut)
{
    for (int i = 0; i < pairs; i++) {
        const uint32_t l = luma2(row[i]);
        row[i] = lut[(l >> 8) & 0xFF] | (uint32_t)lut[l >> 24] << 16;
    }
}

/* Both pixels' lanes set to v */
#define LANES(v)        ((uint32_t)(v) * 0x00010001u)

/* The luma of a row's pairs into out[0 .. pairs - 1] as lanes, and the pads: out[-1]'s high lane and
   out[pairs]'s low lane as the edge pixels' */
static void luma_pairs(const uint32_t *row, uint32_t *out, int pairs)
{
    for (int i = 0; i < pairs; i++) {
        out[i] = (luma2(row[i]) >> 8) & 0x00FF00FFu;
    }
    out[-1] = out[0] << 16;
    out[pairs] = out[pairs - 1] >> 16;
}

/*
 * Peaking, with or without false colour, in pairs of pixels: reads the row under it (next) into below's lanes,
 * and judges both pixels of a pair at once from the lanes of the three rows. A pixel is an edge where
 * |dx| + |dy| >= PEAK_EDGE, which is max(|dx + dy|, |dx - dy|) >= PEAK_EDGE: both sums, offset by 512 to stay
 * positive (2 .. 1022), are compared in their lanes, the result in each lane's top bit. Each pixel is read once,
 * as the row under the one before; fc is a constant in each copy the compiler makes of it. next may be out itself
 * (the picture's last row): each word is read before it is written.
 */
static inline __attribute__((always_inline)) void peak_row(uint32_t *out, const uint32_t *next, int pairs,
                                                           const uint32_t *restrict above,
                                                           const uint32_t *restrict here, uint32_t *restrict below,
                                                           const uint16_t *restrict lut, const bool fc,
                                                           const uint32_t peak_col)
{
    uint32_t hl = here[-1], hc = here[0];
    for (int i = 0; i < pairs; i++) {
        const uint32_t hr = here[i + 1];
        const uint32_t b = (luma2(next[i]) >> 8) & 0x00FF00FFu, a = above[i];
        below[i] = b;
        /* The neighbours left and right of both pixels */
        const uint32_t r = (hc >> 16) | (hr << 16), l = (hc << 16) | (hl >> 16);
        const uint32_t s1 = r + b + LANES(512) - (l + a), s2 = r + a + LANES(512) - (l + b);
        const uint32_t e = ((s1 + LANES(0x8000 - 512 - PEAK_EDGE)) | (LANES(0x8000 + 512 - PEAK_EDGE) - s1) |
                            (s2 + LANES(0x8000 - 512 - PEAK_EDGE)) | (LANES(0x8000 + 512 - PEAK_EDGE) - s2)) &
                           0x80008000u;
        if (fc) {
            out[i] = (e & 0x8000u ? peak_col : lut[hc & 0xFF]) | (e >> 31 ? peak_col : lut[hc >> 16]) << 16;
        } else if (e) {
            /* Only the edges are written: the rest of the picture stays */
            const uint32_t o = out[i];
            out[i] = (e & 0x8000u ? peak_col : (o & 0xFFFF)) | (e >> 31 ? peak_col << 16 : (o & 0xFFFF0000));
        }
        hl = hc;
        hc = hr;
    }
    below[-1] = below[0] << 16;
    below[pairs] = below[pairs - 1] >> 16;
}

/* One row a pixel at a time, for any width and alignment, and for zebra */
static void slow_row(uint16_t *row, const uint16_t *next, int w, int y)
{
    const bool zebra = s_vt.tools & UI_VT_ZEBRA, fc = s_vt.tools & UI_VT_FALSE_COLOR;
    const bool peak = s_vt.tools & UI_VT_PEAKING;
    const uint8_t *above = s_vt.above, *here = s_vt.here;
    luma_row(next, s_vt.below, w);
    const uint8_t *below = s_vt.below;
    for (int x = 0; x < w; x++) {
        const uint8_t l = here[x];
        if (peak && absd(here[x + 1], here[x - 1]) + absd(below[x], above[x]) >= PEAK_EDGE) {
            row[x] = (uint16_t)s_vt.peak_col;
        } else if (zebra && l >= ZEBRA_Y && ((x + y) % ZEBRA_PERIOD) < ZEBRA_STRIPE) {
            row[x] = C_ZEBRA;
        } else if (fc) {
            row[x] = s_false[l];
        }
    }
}

void vtools_begin(int w, uint8_t tools)
{
    s_vt.tools = tools & (UI_VT_ZEBRA | UI_VT_FALSE_COLOR | UI_VT_PEAKING);
    s_vt.w = w < VT_W_MAX ? w : VT_W_MAX;
    s_vt.y = 0;
    s_vt.peak_col = tools & UI_VT_FALSE_COLOR ? C_PEAK_FC : C_PEAK;
    if (s_vt.tools && !s_false_ready) {
        false_colour_init();
    }
}

void vtools_rows(uint16_t *rows, int h, int stride, const uint16_t *after)
{
    const int w = s_vt.w;
    if (!s_vt.tools || w <= 0 || h <= 0) {
        return;
    }
    const bool fc = s_vt.tools & UI_VT_FALSE_COLOR, peak = s_vt.tools & UI_VT_PEAKING;
    if (s_vt.tools == UI_VT_FALSE_COLOR) {
        /* False colour alone: each pixel on its own, in pairs where the rows allow */
        const bool pairs = w % 2 == 0 && stride % 2 == 0 && ((uintptr_t)rows & 3) == 0;
        for (int r = 0; r < h; r++) {
            uint16_t *row = rows + (size_t)r * stride;
            if (pairs) {
                fc_row((uint32_t *)row, w / 2, s_false);
            } else {
                for (int x = 0; x < w; x++) {
                    row[x] = s_false[luma(row[x])];
                }
            }
        }
        s_vt.y += h;
        return;
    }
    /* Peaking (or zebra): the luma of three rows, kept from one run to the next. In pairs of pixels where the
       rows allow, decided at the top row: the runs of a picture keep its alignment (the band renderer's do) */
    if (s_vt.y == 0) {
        s_vt.fast = peak && !(s_vt.tools & UI_VT_ZEBRA) && w % 2 == 0 && stride % 2 == 0 &&
                    (((uintptr_t)rows | (uintptr_t)after) & 3) == 0;
        /* The top row as its own row above */
        if (s_vt.fast) {
            s_vt.wa = s_luma.pairs[0] + 1;
            s_vt.wh = s_luma.pairs[1] + 1;
            s_vt.wb = s_luma.pairs[2] + 1;
            luma_pairs((const uint32_t *)rows, s_vt.wh, w / 2);
            memcpy(s_vt.wa - 1, s_vt.wh - 1, (size_t)(w / 2 + 2) * 4);
        } else {
            s_vt.above = s_luma.bytes[0] + 1;
            s_vt.here = s_luma.bytes[1] + 1;
            s_vt.below = s_luma.bytes[2] + 1;
            luma_row(rows, s_vt.here, w);
            memcpy(s_vt.above - 1, s_vt.here - 1, (size_t)w + 2);
        }
    }
    for (int r = 0; r < h; r++) {
        uint16_t *row = rows + (size_t)r * stride;
        /* The row under it: the next of these, then the one after them, the row itself at the picture's foot */
        const uint16_t *next = r + 1 < h ? row + stride : after ? after : row;
        if (!s_vt.fast) {
            slow_row(row, next, w, s_vt.y);
            uint8_t *const t = s_vt.above;
            s_vt.above = s_vt.here;
            s_vt.here = s_vt.below;
            s_vt.below = t;
        } else {
            if (fc) {
                peak_row((uint32_t *)row, (const uint32_t *)next, w / 2, s_vt.wa, s_vt.wh, s_vt.wb, s_false, true,
                         s_vt.peak_col);
            } else {
                peak_row((uint32_t *)row, (const uint32_t *)next, w / 2, s_vt.wa, s_vt.wh, s_vt.wb, s_false, false,
                         s_vt.peak_col);
            }
            uint32_t *const t = s_vt.wa;
            s_vt.wa = s_vt.wh;
            s_vt.wh = s_vt.wb;
            s_vt.wb = t;
        }
        s_vt.y++;
    }
}

void vtools_apply(uint16_t *pix, int w, int h, int stride, uint8_t tools)
{
    vtools_begin(w, tools);
    vtools_rows(pix, h, stride, NULL);
}
