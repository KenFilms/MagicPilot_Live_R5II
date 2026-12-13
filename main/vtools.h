/*
 * The Tab5's own monitoring tools, drawn into the decoded picture (RGB565) before it is scaled to the screen,
 * for the HDMI picture and the camera's live view over Wi-Fi alike: zebra stripes over the highlights and false
 * colour. No ESP-IDF dependencies: the desktop preview runs them too.
 */

#pragma once

#include <stdint.h>

/* Zebra and false colour switched off for now (commented out): no buttons, no pass over the picture. 1 brings both
   back */
#define VTOOLS_ENABLED      0

/* Draws the tools in bits (UI_VT_* of ui_draw.h) into a w x h RGB565 picture whose rows are stride pixels apart */
void vtools_apply(uint16_t *pix, int w, int h, int stride, uint8_t tools);
