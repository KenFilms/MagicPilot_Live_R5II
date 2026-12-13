/*
 * Zebra and false colour on the decoded picture. See vtools.h.
 *
 * One pass over the picture's pixels, each judged by its own luma (BT.601, full range as JPEG decodes it).
 * False colour replaces every pixel, zebra only those of its stripes.
 */

#include <stdbool.h>
#include "vtools.h"
#include "ui_draw.h"

#define ZEBRA_Y         242         /* 95 %: zebra stripes over everything this bright or brighter */
#define ZEBRA_PERIOD    8           /* diagonal stripes, this many pixels apart, ... */
#define ZEBRA_STRIPE    3           /* ... this many wide */
#define C_ZEBRA         0x0000      /* black */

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

void vtools_apply(uint16_t *pix, int w, int h, int stride, uint8_t tools)
{
    const bool zebra = tools & UI_VT_ZEBRA, fc = tools & UI_VT_FALSE_COLOR;
    if (!(zebra || fc) || w <= 0 || h <= 0) {
        return;
    }
    if (!s_false_ready) {
        false_colour_init();
    }
    for (int y = 0; y < h; y++) {
        uint16_t *row = pix + (size_t)y * stride;
        for (int x = 0; x < w; x++) {
            const uint8_t l = luma(row[x]);
            if (zebra && l >= ZEBRA_Y && ((x + y) % ZEBRA_PERIOD) < ZEBRA_STRIPE) {
                row[x] = C_ZEBRA;
            } else if (fc) {
                row[x] = s_false[l];
            }
        }
    }
}
