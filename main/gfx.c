/*
 * Drawing primitives for the overlay canvas. See gfx.h.
 *
 * Shapes are drawn from signed distance functions: each pixel's coverage is 0.5 - distance to the
 * outline, clamped to 0..1, which gives one pixel of anti-aliasing at every edge.
 */

#include <math.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "gfx.h"
#include "overlay.h"

static int s_cx0 = 0, s_cy0 = 0, s_cx1 = OV_W, s_cy1 = OV_H;   /* clip rectangle, x1 and y1 exclusive */
static void (*s_clear_hook)(void);

void gfx_set_clear_hook(void (*hook)(void))
{
    s_clear_hook = hook;
}

/* The region drawing is limited to (gfx_region), within which gfx_clip() clips */
static int s_rx0, s_ry0, s_rx1 = OV_W, s_ry1 = OV_H;

void gfx_clip(int x, int y, int w, int h)
{
    s_cx0 = x < s_rx0 ? s_rx0 : x;
    s_cy0 = y < s_ry0 ? s_ry0 : y;
    s_cx1 = x + w > s_rx1 ? s_rx1 : x + w;
    s_cy1 = y + h > s_ry1 ? s_ry1 : y + h;
}

void gfx_clip_reset(void)
{
    gfx_clip(s_rx0, s_ry0, s_rx1 - s_rx0, s_ry1 - s_ry0);
}

void gfx_region(int x, int y, int w, int h)
{
    s_rx0 = x < 0 ? 0 : x;
    s_ry0 = y < 0 ? 0 : y;
    s_rx1 = x + w > OV_W ? OV_W : x + w;
    s_ry1 = y + h > OV_H ? OV_H : y + h;
    gfx_clip_reset();
}

void gfx_region_reset(void)
{
    gfx_region(0, 0, OV_W, OV_H);
}

/* Clips a rectangle to the clip area; false if nothing is left */
static bool clip_rect(int *x, int *y, int *w, int *h)
{
    int x0 = *x < s_cx0 ? s_cx0 : *x;
    int y0 = *y < s_cy0 ? s_cy0 : *y;
    int x1 = *x + *w > s_cx1 ? s_cx1 : *x + *w;
    int y1 = *y + *h > s_cy1 ? s_cy1 : *y + *h;
    if (x1 <= x0 || y1 <= y0) {
        return false;
    }
    *x = x0;
    *y = y0;
    *w = x1 - x0;
    *h = y1 - y0;
    return true;
}

/* ---- Fingerprints of what is drawn, per tile (gfx_hash_start) ---- */

_Static_assert(GFX_TILE_COLS * GFX_TILE_W == OV_W && GFX_TILE_ROWS * GFX_TILE_H == OV_H, "tiles cover the canvas");

static bool s_draw = true;              /* pixels are drawn; false: only fingerprints taken */
static bool s_hash;                     /* fingerprints are taken */
static uint64_t s_cmd;                  /* the primitive being drawn: its kind and parameters */
static uint64_t s_tiles[GFX_TILES];

static inline uint64_t mix64(uint64_t h, uint64_t v)
{
    uint64_t z = h ^ v;
    z += 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

/* The primitive about to be drawn, as n words: its kind first, then every parameter that changes its pixels */
static void cmd(const uint32_t *w, int n)
{
    if (s_hash) {
        uint64_t h = 0;
        for (int i = 0; i < n; i++) {
            h = mix64(h, w[i]);
        }
        s_cmd = h;
    }
}

static inline uint32_t fbits(float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof(u));
    return u;
}

/* Clips the box of the primitive being drawn and adds the primitive to the fingerprints of the tiles it reaches;
   false if it is clipped away. Pixels are only drawn if s_draw too */
static bool begin(int *x, int *y, int *w, int *h)
{
    if (!clip_rect(x, y, w, h)) {
        return false;
    }
    if (s_hash) {
        const uint64_t c = mix64(mix64(s_cmd, ((uint64_t)(uint32_t)*x << 32) | (uint32_t)*y),
                                 ((uint64_t)(uint32_t)*w << 32) | (uint32_t)*h);
        for (int ty = *y / GFX_TILE_H; ty <= (*y + *h - 1) / GFX_TILE_H; ty++) {
            for (int tx = *x / GFX_TILE_W; tx <= (*x + *w - 1) / GFX_TILE_W; tx++) {
                uint64_t *t = &s_tiles[ty * GFX_TILE_COLS + tx];
                *t = mix64(*t, c);
            }
        }
    }
    return true;
}

void gfx_hash_start(bool draw)
{
    memset(s_tiles, 0, sizeof(s_tiles));
    s_hash = true;
    s_draw = draw;
}

void gfx_hash_stop(uint64_t *tiles)
{
    memcpy(tiles, s_tiles, sizeof(s_tiles));
    s_hash = false;
    s_draw = true;
}

/* Colour premultiplied by a weight 0..32, as RGB565 */
static inline uint32_t premul(uint32_t rgb, uint32_t wa)
{
    const uint32_t r = (((rgb >> 19) & 31) * wa) >> 5;
    const uint32_t g = (((rgb >> 10) & 63) * wa) >> 5;
    const uint32_t b = (((rgb >> 3) & 31) * wa) >> 5;
    return (r << 11) | (g << 5) | b;
}

/* Paints rgb with opacity a8 (0..255) over a canvas pixel */
static inline void blend(ov_px_t *p, uint32_t rgb, uint32_t a8)
{
    const uint32_t wa = (a8 * 32 + 127) / 255;
    if (!wa) {
        return;
    }
    const uint32_t inv = 32 - wa;
    const ov_px_t px = *p;
    /* Over: the weight left for the picture and the colour so far both keep inv / 32 */
    *p = ((((px >> 16) * inv) >> 5) << 16) | (uint16_t)(premul(rgb, wa) + ov_scale565((uint16_t)px, inv));
}

void gfx_clear(int x, int y, int w, int h)
{
    cmd((const uint32_t[]){1}, 1);
    if (!begin(&x, &y, &w, &h)) {
        return;
    }
    if (s_draw) {
        for (int r = y; r < y + h; r++) {
            ov_px_t *p = overlay_row(r) + x;
            for (int i = 0; i < w; i++) {
                p[i] = OV_CLEAR;
            }
        }
        overlay_mark_dirty(x, y, w, h);
    }
    if (s_clear_hook) {
        /* Clipped to the area cleared, then the clip as it was */
        void (*hook)(void) = s_clear_hook;
        const int cx0 = s_cx0, cy0 = s_cy0, cx1 = s_cx1, cy1 = s_cy1;
        s_clear_hook = NULL;
        gfx_clip(x, y, w, h);
        hook();
        s_cx0 = cx0;
        s_cy0 = cy0;
        s_cx1 = cx1;
        s_cy1 = cy1;
        s_clear_hook = hook;
    }
}

void gfx_set(int x, int y, int w, int h, uint32_t rgb, uint8_t a)
{
    cmd((const uint32_t[]){2, rgb, a}, 3);
    if (!begin(&x, &y, &w, &h) || !s_draw) {
        return;
    }
    const uint32_t wa = (a * 32u + 127) / 255;
    const ov_px_t v = ((32 - wa) << 16) | premul(rgb, wa);
    for (int r = y; r < y + h; r++) {
        ov_px_t *p = overlay_row(r) + x;
        for (int i = 0; i < w; i++) {
            p[i] = v;
        }
    }
    overlay_mark_dirty(x, y, w, h);
}

void gfx_fill(int x, int y, int w, int h, uint32_t rgb, uint8_t a)
{
    if (a == 255) {
        gfx_set(x, y, w, h, rgb, a);
        return;
    }
    cmd((const uint32_t[]){3, rgb, a}, 3);
    if (!begin(&x, &y, &w, &h) || !s_draw) {
        return;
    }
    for (int r = y; r < y + h; r++) {
        ov_px_t *p = overlay_row(r) + x;
        for (int i = 0; i < w; i++) {
            blend(&p[i], rgb, a);
        }
    }
    overlay_mark_dirty(x, y, w, h);
}

/* v limited to 0..1 */
static inline float clamp01(float v)
{
    return v < 0 ? 0 : (v > 1 ? 1 : v);
}

/* Signed distance from a pixel centre to a rounded box (negative inside) */
static inline float rbox_sdf(float px, float py, float cx, float cy, float hw, float hh, float r)
{
    const float qx = fabsf(px - cx) - (hw - r);
    const float qy = fabsf(py - cy) - (hh - r);
    const float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
    const float in = qx > qy ? qx : qy;
    return sqrtf(ox * ox + oy * oy) + (in < 0 ? in : 0) - r;
}

/* Paints the pixels of a bounding box with the coverage computed by cov(px, py) */
#define SHAPE_LOOP(bx, by, bw, bh, COV)                                         \
    do {                                                                        \
        int x_ = (bx), y_ = (by), w_ = (bw), h_ = (bh);                         \
        if (!begin(&x_, &y_, &w_, &h_) || !s_draw) {                            \
            return;                                                             \
        }                                                                       \
        for (int yy = y_; yy < y_ + h_; yy++) {                                 \
            ov_px_t *row_ = overlay_row(yy);                                    \
            const float py = yy + 0.5f;                                         \
            for (int xx = x_; xx < x_ + w_; xx++) {                             \
                const float px = xx + 0.5f;                                     \
                const float c_ = (COV);                                         \
                if (c_ > 0.004f) {                                              \
                    blend(&row_[xx], rgb, (uint32_t)(a * c_ + 0.5f));           \
                }                                                               \
            }                                                                   \
        }                                                                       \
        overlay_mark_dirty(x_, y_, w_, h_);                                     \
    } while (0)

/* Corner radius for a w x h box: at most half its shorter side */
static float rrect_radius(int r, float hw, float hh)
{
    const float m = hw < hh ? hw : hh;
    return r < m ? r : m;
}

/*
 * A rounded rectangle, filled or its outline (the filled one less the inner box hwi, hhi, ri), drawn faster than
 * pixel by pixel with the same result. Its coverage from rbox_sdf(): with qx = |px - cx| - (hw - r), where
 * qx <= min(0, r - 0.5) the coverage no longer depends on px, only on py (if qy >= 0 the distance is qy - r; if
 * qy < 0 it is max(qx, qy) - r, and wherever qx wins that is <= -0.5, coverage 1, as qy's then is too). Such
 * columns (the edges straight up and down there) get one coverage per row. Likewise rows with qy <= min(0, r - 0.5)
 * get one coverage per column.
 */
typedef struct {
    float cx, cy, hw, hh, rr;
    bool stroke;
    float hwi, hhi, ri;
} rshape_t;

static inline float rshape_cov(const rshape_t *s, float px, float py)
{
    const float c = clamp01(0.5f - rbox_sdf(px, py, s->cx, s->cy, s->hw, s->hh, s->rr));
    return s->stroke ? c - clamp01(0.5f - rbox_sdf(px, py, s->cx, s->cy, s->hwi, s->hhi, s->ri)) : c;
}

/* At px the coverage depends on the row only (with rbox_sdf's own arithmetic for qx) */
static inline bool rshape_flat_x(const rshape_t *s, float px)
{
    return fabsf(px - s->cx) - (s->hw - s->rr) <= fminf(0.0f, s->rr - 0.5f) &&
           (!s->stroke || fabsf(px - s->cx) - (s->hwi - s->ri) <= fminf(0.0f, s->ri - 0.5f));
}

/* At py the coverage depends on the column only */
static inline bool rshape_flat_y(const rshape_t *s, float py)
{
    return fabsf(py - s->cy) - (s->hh - s->rr) <= fminf(0.0f, s->rr - 0.5f) &&
           (!s->stroke || fabsf(py - s->cy) - (s->hhi - s->ri) <= fminf(0.0f, s->ri - 0.5f));
}

#define RSHAPE_PX(row, xx, py)                                                  \
    do {                                                                        \
        const float c_ = rshape_cov(s, (xx) + 0.5f, (py));                      \
        if (c_ > 0.004f) {                                                      \
            blend(&(row)[xx], rgb, (uint32_t)(a * c_ + 0.5f));                  \
        }                                                                       \
    } while (0)

/* The shape within the box bx, by, bw, bh, row by row: the columns where it depends on the row only at once */
static void rshape_rows(const rshape_t *s, int bx, int by, int bw, int bh, uint32_t rgb, uint8_t a)
{
    if (!begin(&bx, &by, &bw, &bh) || !s_draw) {
        return;
    }
    /* Those columns are one stretch around cx */
    int s0 = bx, s1 = bx + bw;
    while (s0 < s1 && !rshape_flat_x(s, s0 + 0.5f)) {
        s0++;
    }
    while (s1 > s0 && !rshape_flat_x(s, s1 - 0.5f)) {
        s1--;
    }
    for (int yy = by; yy < by + bh; yy++) {
        ov_px_t *row = overlay_row(yy);
        const float py = yy + 0.5f;
        for (int xx = bx; xx < s0; xx++) {
            RSHAPE_PX(row, xx, py);
        }
        if (s0 < s1) {
            const float c = rshape_cov(s, s0 + 0.5f, py);
            if (c > 0.004f) {
                const uint32_t a8 = (uint32_t)(a * c + 0.5f);
                for (int xx = s0; xx < s1; xx++) {
                    blend(&row[xx], rgb, a8);
                }
            }
        }
        for (int xx = s1; xx < bx + bw; xx++) {
            RSHAPE_PX(row, xx, py);
        }
    }
    overlay_mark_dirty(bx, by, bw, bh);
}

/* The shape within a narrow box (up to 32 columns), column by column where it depends on the column only */
static void rshape_cols(const rshape_t *s, int bx, int by, int bw, int bh, uint32_t rgb, uint8_t a)
{
    if (!begin(&bx, &by, &bw, &bh) || !s_draw) {
        return;
    }
    uint8_t a8[32];
    bool known = false;
    for (int yy = by; yy < by + bh; yy++) {
        ov_px_t *row = overlay_row(yy);
        const float py = yy + 0.5f;
        if (bw > 32 || !rshape_flat_y(s, py)) {
            for (int xx = bx; xx < bx + bw; xx++) {
                RSHAPE_PX(row, xx, py);
            }
            continue;
        }
        if (!known) {
            for (int i = 0; i < bw; i++) {
                const float c = rshape_cov(s, bx + i + 0.5f, py);
                a8[i] = c > 0.004f ? (uint8_t)(uint32_t)(a * c + 0.5f) : 0;
            }
            known = true;
        }
        for (int i = 0; i < bw; i++) {
            if (a8[i]) {
                blend(&row[bx + i], rgb, a8[i]);
            }
        }
    }
    overlay_mark_dirty(bx, by, bw, bh);
}

void gfx_rrect(int x, int y, int w, int h, int r, uint32_t rgb, uint8_t a)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    if (r <= 0) {
        gfx_fill(x, y, w, h, rgb, a);
        return;
    }
    cmd((const uint32_t[]){4, (uint32_t)x, (uint32_t)y, (uint32_t)w, (uint32_t)h, (uint32_t)r, rgb, a}, 8);
    const float hw = w / 2.0f, hh = h / 2.0f;
    const rshape_t sh = {x + hw, y + hh, hw, hh, rrect_radius(r, hw, hh), false, 0, 0, 0};
    rshape_rows(&sh, x, y, w, h, rgb, a);
}

void gfx_rrect_stroke(int x, int y, int w, int h, int r, float t, uint32_t rgb, uint8_t a)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    cmd((const uint32_t[]){5, (uint32_t)x, (uint32_t)y, (uint32_t)w, (uint32_t)h, (uint32_t)r, fbits(t), rgb, a}, 9);
    const float hw = w / 2.0f, hh = h / 2.0f, rr = rrect_radius(r, hw, hh);
    const rshape_t sh = {x + hw, y + hh, hw, hh, rr, true, hw - t, hh - t, rr - t > 0 ? rr - t : 0};
    /* Only the strips along the edges: inside them the outline covers nothing (a big frame such as the safe area
       is otherwise a distance computed for every pixel of the screen). e: past the corners' curve and the line */
    const int e = (int)ceilf(rr > t + 0.5f ? rr : t + 0.5f) + 1;
    if (2 * e >= w || 2 * e >= h) {
        rshape_rows(&sh, x, y, w, h, rgb, a);
        return;
    }
    rshape_rows(&sh, x, y, w, e, rgb, a);
    rshape_rows(&sh, x, y + h - e, w, e, rgb, a);
    rshape_cols(&sh, x, y + e, e, h - 2 * e, rgb, a);
    rshape_cols(&sh, x + w - e, y + e, e, h - 2 * e, rgb, a);
}

void gfx_circle(float cx, float cy, float r, uint32_t rgb, uint8_t a)
{
    cmd((const uint32_t[]){6, fbits(cx), fbits(cy), fbits(r), rgb, a}, 6);
    const int x0 = (int)floorf(cx - r - 1), y0 = (int)floorf(cy - r - 1);
    const int n = (int)ceilf(2 * r + 2);
    SHAPE_LOOP(x0, y0, n, n, clamp01(0.5f - (sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy)) - r)));
}

void gfx_ring(float cx, float cy, float r, float t, uint32_t rgb, uint8_t a)
{
    cmd((const uint32_t[]){7, fbits(cx), fbits(cy), fbits(r), fbits(t), rgb, a}, 7);
    const int x0 = (int)floorf(cx - r - 1), y0 = (int)floorf(cy - r - 1);
    const int n = (int)ceilf(2 * r + 2);
    const float mid = r - t / 2;
    SHAPE_LOOP(x0, y0, n, n, clamp01(0.5f - (fabsf(sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy)) - mid) - t / 2)));
}

/* Distance from a point to the segment a-b */
static inline float seg_dist(float px, float py, float ax, float ay, float bx, float by)
{
    const float vx = bx - ax, vy = by - ay;
    const float len2 = vx * vx + vy * vy;
    float k = len2 > 0 ? ((px - ax) * vx + (py - ay) * vy) / len2 : 0;
    k = k < 0 ? 0 : (k > 1 ? 1 : k);
    const float dx = px - (ax + k * vx), dy = py - (ay + k * vy);
    return sqrtf(dx * dx + dy * dy);
}

void gfx_line(float x0, float y0, float x1, float y1, float t, uint32_t rgb, uint8_t a)
{
    cmd((const uint32_t[]){8, fbits(x0), fbits(y0), fbits(x1), fbits(y1), fbits(t), rgb, a}, 8);
    const float m = t / 2 + 1;
    const int bx = (int)floorf(fminf(x0, x1) - m), by = (int)floorf(fminf(y0, y1) - m);
    const int bw = (int)ceilf(fabsf(x1 - x0) + 2 * m) + 1, bh = (int)ceilf(fabsf(y1 - y0) + 2 * m) + 1;
    SHAPE_LOOP(bx, by, bw, bh, clamp01(0.5f - (seg_dist(px, py, x0, y0, x1, y1) - t / 2)));
}

/* Distance of a point outside a convex polygon given by its edge lines (negative inside) */
static inline float poly_dist(float px, float py, const float *ea, const float *eb, const float *ec, int n)
{
    float d = ea[0] * px + eb[0] * py + ec[0];
    for (int i = 1; i < n; i++) {
        const float di = ea[i] * px + eb[i] * py + ec[i];
        d = di > d ? di : d;
    }
    return d;
}

void gfx_poly(const float *xs, const float *ys, int n, uint32_t rgb, uint8_t a)
{
    if (n < 3 || n > GFX_POLY_MAX) {
        return;
    }
    /* Outward unit normal of every edge, whichever way round the corners go */
    float area = 0;
    for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        area += xs[i] * ys[j] - xs[j] * ys[i];
    }
    const float sgn = area > 0 ? 1.0f : -1.0f;
    float ea[GFX_POLY_MAX], eb[GFX_POLY_MAX], ec[GFX_POLY_MAX];
    float x0 = xs[0], x1 = xs[0], y0 = ys[0], y1 = ys[0];
    int m = 0;
    for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        const float dx = xs[j] - xs[i], dy = ys[j] - ys[i], len = sqrtf(dx * dx + dy * dy);
        x0 = fminf(x0, xs[i]);
        x1 = fmaxf(x1, xs[i]);
        y0 = fminf(y0, ys[i]);
        y1 = fmaxf(y1, ys[i]);
        if (len < 1e-4f) {
            continue;
        }
        ea[m] = sgn * dy / len;
        eb[m] = -sgn * dx / len;
        ec[m] = -(ea[m] * xs[i] + eb[m] * ys[i]);
        m++;
    }
    if (m < 3) {
        return;
    }
    if (s_hash) {
        uint32_t w[3 + 2 * GFX_POLY_MAX] = {9, rgb, a};
        for (int i = 0; i < n; i++) {
            w[3 + 2 * i] = fbits(xs[i]);
            w[4 + 2 * i] = fbits(ys[i]);
        }
        cmd(w, 3 + 2 * n);
    }
    const int bx = (int)floorf(x0) - 1, by = (int)floorf(y0) - 1;
    const int bw = (int)ceilf(x1) - bx + 2, bh = (int)ceilf(y1) - by + 2;
    SHAPE_LOOP(bx, by, bw, bh, clamp01(0.5f - poly_dist(px, py, ea, eb, ec, m)));
}

/* ---- Text ---- */

/* Next code point of a UTF-8 string, advancing *s; sequences of up to 3 bytes, other bytes as they are */
static uint32_t utf8_next(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;
    uint32_t c = *p++;
    if (c >= 0xE0 && p[0] && p[1]) {
        c = ((c & 0x0F) << 12) | ((p[0] & 0x3F) << 6) | (p[1] & 0x3F);
        p += 2;
    } else if (c >= 0xC0 && p[0]) {
        c = ((c & 0x1F) << 6) | (p[0] & 0x3F);
        p += 1;
    }
    *s = (const char *)p;
    return c;
}

/* Glyph of a code point (binary search), NULL if the font does not have it */
static const gfx_glyph_t *find_glyph(const gfx_font_t *f, uint32_t cp)
{
    int lo = 0, hi = f->count - 1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        if (f->glyphs[mid].cp == cp) {
            return &f->glyphs[mid];
        }
        if (f->glyphs[mid].cp < cp) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return NULL;
}

/* Paints a glyph with its bitmap's top left at (x, y); alpha maps the 4-bit coverage to opacity */
/* A text primitive's words: kind, font, glyph, position and the opacity per coverage level */
static void cmd_glyph(uint32_t kind, const gfx_font_t *f, const gfx_glyph_t *g, int x, int y, uint32_t rgb,
                      const uint8_t *alpha)
{
    if (s_hash) {
        uint32_t w[11] = {kind, (uint32_t)(uintptr_t)f, (uint32_t)((uint64_t)(uintptr_t)f >> 32),
                          (uint32_t)(g - f->glyphs), (uint32_t)x, (uint32_t)y, rgb};
        memcpy(&w[7], alpha, 16);
        cmd(w, 11);
    }
}

static void draw_glyph(const gfx_font_t *f, const gfx_glyph_t *g, int x, int y, uint32_t rgb, const uint8_t *alpha)
{
    cmd_glyph(10, f, g, x, y, rgb, alpha);
    int cx = x, cy = y, cw = g->w, ch = g->h;
    if (!begin(&cx, &cy, &cw, &ch) || !s_draw) {
        return;
    }
    const int pitch = (g->w + 1) / 2;
    const uint8_t *bits = f->bits + g->off;
    for (int r = cy - y; r < cy - y + ch; r++) {
        ov_px_t *row = overlay_row(y + r);
        const uint8_t *src = bits + r * pitch;
        for (int c = cx - x; c < cx - x + cw; c++) {
            const uint32_t v = (src[c >> 1] >> ((c & 1) * 4)) & 15;
            if (v) {
                blend(&row[x + c], rgb, alpha[v]);
            }
        }
    }
    overlay_mark_dirty(cx, cy, cw, ch);
}

/* Coverage 0..15 of a glyph pixel, 0 outside the glyph */
static inline uint32_t glyph_cov(const uint8_t *bits, int pitch, int w, int h, int r, int c)
{
    if ((unsigned)r >= (unsigned)h || (unsigned)c >= (unsigned)w) {
        return 0;
    }
    return (bits[r * pitch + (c >> 1)] >> ((c & 1) * 4)) & 15;
}

/* A glyph's outline coverage at r, c (glyph pixels, -1 .. h and -1 .. w): its coverage spread to the neighbours,
   diagonals at 2/3 */
static uint32_t outline_cov(const uint8_t *bits, int pitch, int w, int h, int r, int c)
{
    uint32_t m = 0;
    for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
            uint32_t v = glyph_cov(bits, pitch, w, h, r + dr, c + dc);
            if (dr && dc) {
                v = v * 2 / 3;
            }
            m = v > m ? v : m;
        }
    }
    return m;
}

/* The outlines worked out so far, a byte per pixel ((w + 2) x (h + 2)), per font: the text of the main screen is
   mostly outlined, and working each out again took ten times as long as drawing the text */
#define OUTLINE_FONTS   24
static struct {
    const gfx_font_t *font;
    uint8_t **masks;                /* per glyph (index in the font), NULL until used */
} s_outlines[OUTLINE_FONTS];

/* Glyph g's outline coverage, NULL without memory for it */
static const uint8_t *outline_mask(const gfx_font_t *f, const gfx_glyph_t *g)
{
    int i = 0;
    while (i < OUTLINE_FONTS && s_outlines[i].font && s_outlines[i].font != f) {
        i++;
    }
    if (i == OUTLINE_FONTS) {
        return NULL;
    }
    if (!s_outlines[i].font) {
        s_outlines[i].masks = heap_caps_calloc(f->count, sizeof(uint8_t *), MALLOC_CAP_SPIRAM);
        if (!s_outlines[i].masks) {
            return NULL;
        }
        s_outlines[i].font = f;
    }
    uint8_t **slot = &s_outlines[i].masks[g - f->glyphs];
    if (!*slot) {
        const int mw = g->w + 2, mh = g->h + 2, pitch = (g->w + 1) / 2;
        uint8_t *m = heap_caps_malloc((size_t)mw * mh, MALLOC_CAP_SPIRAM);
        if (!m) {
            return NULL;
        }
        const uint8_t *bits = f->bits + g->off;
        for (int r = -1; r <= g->h; r++) {
            for (int c = -1; c <= g->w; c++) {
                m[(r + 1) * mw + c + 1] = (uint8_t)outline_cov(bits, pitch, g->w, g->h, r, c);
            }
        }
        *slot = m;
    }
    return *slot;
}

/* One pixel of black around a glyph */
static void draw_outline(const gfx_font_t *f, const gfx_glyph_t *g, int x, int y, const uint8_t *alpha)
{
    cmd_glyph(11, f, g, x, y, 0, alpha);
    int cx = x - 1, cy = y - 1, cw = g->w + 2, ch = g->h + 2;
    if (!begin(&cx, &cy, &cw, &ch) || !s_draw) {
        return;
    }
    const uint8_t *mask = outline_mask(f, g);
    if (mask) {
        const int mw = g->w + 2;
        for (int r = cy - y; r < cy - y + ch; r++) {
            ov_px_t *row = overlay_row(y + r);
            const uint8_t *src = mask + (r + 1) * mw + 1;
            for (int c = cx - x; c < cx - x + cw; c++) {
                if (src[c]) {
                    blend(&row[x + c], 0, alpha[src[c]]);
                }
            }
        }
        overlay_mark_dirty(cx, cy, cw, ch);
        return;
    }
    const int pitch = (g->w + 1) / 2;
    const uint8_t *bits = f->bits + g->off;
    for (int r = cy - y; r < cy - y + ch; r++) {
        ov_px_t *row = overlay_row(y + r);
        for (int c = cx - x; c < cx - x + cw; c++) {
            const uint32_t m = outline_cov(bits, pitch, g->w, g->h, r, c);
            if (m) {
                blend(&row[x + c], 0, alpha[m]);
            }
        }
    }
    overlay_mark_dirty(cx, cy, cw, ch);
}

/*
 * Opacity per coverage level of the text and of its outline, which keeps light text readable on
 * light parts of the picture. Dark text gets none: it would only look bold. False without outline.
 */
#define OUTLINE_PCT     70

static bool text_alphas(uint32_t rgb, uint8_t a, uint8_t *alpha, uint8_t *outline)
{
    const uint32_t luma = (((rgb >> 16) & 255) * 77 + ((rgb >> 8) & 255) * 150 + (rgb & 255) * 29) >> 8;
    const uint32_t oa = luma >= 96 ? a * OUTLINE_PCT / 100 : 0;
    for (int v = 0; v < 16; v++) {
        alpha[v] = (uint8_t)((a * v + 7) / 15);
        outline[v] = (uint8_t)((oa * v + 7) / 15);
    }
    return oa > 0;
}

static int digit_cell16(const gfx_font_t *f);

/*
 * Glyphs of s from pen16 (1/16 px), or only their outlines; digits in cells of the widest digit if
 * mono. Returns the pen position after the text.
 */
static int text_run(const gfx_font_t *f, int pen16, int baseline, const char *s, bool mono, bool outline,
                    uint32_t rgb, const uint8_t *alpha)
{
    const int cell = mono ? digit_cell16(f) : 0;
    while (*s) {
        const uint32_t cp = utf8_next(&s);
        const gfx_glyph_t *g = find_glyph(f, cp);
        if (!g) {
            continue;
        }
        const bool digit = mono && cp >= '0' && cp <= '9';
        const int adv = digit ? cell : g->adv16;
        const int shift = digit ? (cell - g->adv16) / 2 : 0;
        if (g->w) {
            /* Bitmaps go on whole pixels: the pen is rounded */
            const int gx = (pen16 + shift + 8) / 16 + g->left, gy = baseline - g->top;
            if (outline) {
                draw_outline(f, g, gx, gy, alpha);
            } else {
                draw_glyph(f, g, gx, gy, rgb, alpha);
            }
        }
        pen16 += adv;
    }
    return pen16;
}

/* Text from pen16, with the outline unless plain; returns the pen after it */
static int text_draw(const gfx_font_t *f, int pen16, int baseline, const char *s, uint32_t rgb, uint8_t a, bool mono,
                     bool plain)
{
    uint8_t alpha[16], outline[16];
    if (text_alphas(rgb, a, alpha, outline) && !plain) {
        /* All outlines first, so that none darkens a neighbouring glyph */
        text_run(f, pen16, baseline, s, mono, true, 0, outline);
    }
    return text_run(f, pen16, baseline, s, mono, false, rgb, alpha);
}

int gfx_text(const gfx_font_t *f, int x, int baseline, const char *s, uint32_t rgb, uint8_t a)
{
    return (text_draw(f, x * 16, baseline, s, rgb, a, false, false) - x * 16 + 8) / 16;
}

int gfx_text_plain(const gfx_font_t *f, int x, int baseline, const char *s, uint32_t rgb, uint8_t a)
{
    return (text_draw(f, x * 16, baseline, s, rgb, a, false, true) - x * 16 + 8) / 16;
}

int gfx_text_width(const gfx_font_t *f, const char *s)
{
    int w16 = 0;
    while (*s) {
        const gfx_glyph_t *g = find_glyph(f, utf8_next(&s));
        if (g) {
            w16 += g->adv16;
        }
    }
    return (w16 + 8) / 16;
}

int gfx_text_at(const gfx_font_t *f, int x, int baseline, gfx_align_t align, const char *s, uint32_t rgb, uint8_t a)
{
    const int w = gfx_text_width(f, s);
    if (align == GFX_CENTER) {
        x -= w / 2;
    } else if (align == GFX_RIGHT) {
        x -= w;
    }
    return gfx_text(f, x, baseline, s, rgb, a);
}

/* Advance of the widest digit, the cell width of gfx_text_mono */
static int digit_cell16(const gfx_font_t *f)
{
    int cell = 0;
    for (char c = '0'; c <= '9'; c++) {
        const gfx_glyph_t *g = find_glyph(f, (uint32_t)c);
        if (g && g->adv16 > cell) {
            cell = g->adv16;
        }
    }
    return cell;
}

int gfx_mono_advance16(const gfx_font_t *f, uint32_t cp)
{
    if (cp >= '0' && cp <= '9') {
        return digit_cell16(f);
    }
    const gfx_glyph_t *g = find_glyph(f, cp);
    return g ? g->adv16 : 0;
}

int gfx_text_mono(const gfx_font_t *f, int x, int baseline, const char *s, uint32_t rgb, uint8_t a)
{
    return (gfx_text_mono16(f, x * 16, baseline, s, rgb, a) - x * 16 + 8) / 16;
}

int gfx_text_mono16(const gfx_font_t *f, int pen16, int baseline, const char *s, uint32_t rgb, uint8_t a)
{
    return text_draw(f, pen16, baseline, s, rgb, a, true, false);
}
