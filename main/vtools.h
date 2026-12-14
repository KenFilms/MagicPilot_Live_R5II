/*
 * The Tab5's own monitoring tools, drawn into the decoded picture (RGB565) before it is scaled to the screen,
 * for the HDMI picture and the camera's live view over Wi-Fi alike: false colour, peaking (the sharp edges of
 * what is in focus) and zebra stripes over the highlights (no button for now). No ESP-IDF dependencies: the
 * desktop preview runs them too.
 */

#pragma once

#include <stdint.h>

/* Draws the tools in bits (UI_VT_* of ui_draw.h) into a w x h RGB565 picture whose rows are stride pixels apart */
void vtools_apply(uint16_t *pix, int w, int h, int stride, uint8_t tools);

/*
 * The same a run of rows at a time, for a picture that is in fast memory a band at a time: vtools_begin for a
 * picture w pixels wide, then vtools_rows for its rows from the top, h at rows (stride pixels apart), after them
 * the row at after (NULL at the picture's foot). Peaking takes each row's neighbours above and below, so a run's
 * last row needs the row after it, which the next run then starts with.
 */
void vtools_begin(int w, uint8_t tools);
void vtools_rows(uint16_t *rows, int h, int stride, const uint16_t *after);
