#!/usr/bin/env python3
"""The README's picture of setup step 4 (images/guide/tab5-join.svg): six Tab5 screens from the preview's
setup_* scenes, each in a drawing of the Tab5, with what to tap marked and numbered.

    python3 tools/preview/guide.py

Builds the preview (build.sh) over a black background into a temporary folder; needs only a C compiler.
"""
import base64
import os
import shutil
import struct
import subprocess
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', '..', 'images', 'guide', 'tab5-join.svg')
W, H = 1280, 720

# Scene, the screen's rectangle to tap (x, y, w, h in screen pixels), the number's side of it
STEPS = [
    ('setup_main', (1180, 6, 80, 62), 'right'),            # the settings icon
    ('setup_menu_remote', (838, 222, 232, 68), 'left'),    # Choose network
    ('setup_wifi', (34, 140, 1188, 76), 'left'),           # the camera's network, marked CAMERA
    ('setup_wifi_password', (988, 598, 232, 108), 'right'),  # its password typed, SAVE
    ('setup_menu_login', (838, 286, 232, 68), 'left'),     # Camera login
    ('setup_login_user', (988, 598, 232, 108), 'right'),   # the user name typed, SAVE (then the password)
]

SCALE = 6.64                    # the Tab5's drawing: 128 x 80 units
COLS, GAP_X, PITCH_Y, MARGIN = 2, 889.92, 571.2, 30
PINK, FONT = '#ff3d9a', "-apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif"

# The Tab5: its screen centred in the body (8.55 units each side), the camera in the right-hand bezel
TAB5 = '''<g transform="translate({x} {y}) scale({s})">
  <rect x="1.2" y="2.4" width="128" height="80" rx="4" fill="rgba(16,20,28,.3)" filter="url(#drop)"/>
  <rect width="128" height="80" rx="4" fill="#f4f5f7" stroke="#c4c9cf" stroke-width=".4"/>
  <rect x="1" y="1" width="126" height="78" rx="3.4" fill="url(#body)"/>
  <circle cx="23.2" cy="4.4" r=".55" fill="#30343b"/><circle cx="57.2" cy="4.4" r=".55" fill="#30343b"/>
  <circle cx="123" cy="40" r="2.4" fill="#050507" stroke="#30343b" stroke-width=".45"/>
  <circle cx="123" cy="40" r="1.15" fill="#15203a"/>
  <rect x="8.55" y="8.7" width="110.9" height="62.56" fill="#000"/>
  <image x="8.75" y="8.9" width="110.5" height="62.16" preserveAspectRatio="none" href="data:image/png;base64,{png}"/>
  <rect x="8.75" y="8.9" width="110.5" height="62.16" fill="url(#glass)"/>
</g>
'''


def png64(rgb):
    rows = b''.join(b'\x00' + rgb[y * W * 3:(y + 1) * W * 3] for y in range(H))

    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)

    png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 2, 0, 0, 0)) +
           chunk(b'IDAT', zlib.compress(rows, 9)) + chunk(b'IEND', b''))
    return base64.b64encode(png).decode()


def render_scenes(tmp):
    bg = os.path.join(tmp, 'black.rgb565')
    with open(bg, 'wb') as f:
        f.write(bytes(W * H * 2))
    subprocess.run(['sh', os.path.join(HERE, 'build.sh'), bg, tmp], check=True, stdout=subprocess.DEVNULL)


def mark(n, gx, gy, rect, side):
    """The pink frame round what to tap and its number beside it"""
    k = 110.5 * SCALE / W
    ox, oy = gx + 8.75 * SCALE, gy + 8.9 * SCALE
    x, y, w, h = (ox + rect[0] * k, oy + rect[1] * k, rect[2] * k, rect[3] * k)
    out = (f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="10" fill="none" stroke="#000" '
           f'stroke-opacity=".5" stroke-width="11"/><rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" '
           f'rx="10" fill="none" stroke="{PINK}" stroke-width="5"/>\n')
    cx = x - 30 if side == 'left' else x + w + 30
    cy = y + h / 2
    out += (f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="28" fill="#000" fill-opacity=".4"/><circle cx="{cx:.1f}" '
            f'cy="{cy:.1f}" r="24" fill="{PINK}" stroke="#ffffff" stroke-width="3"/><text x="{cx:.1f}" '
            f'y="{cy + 9.6:.1f}" text-anchor="middle" font-size="28" font-weight="800" fill="#15181a" '
            f'font-family="{FONT}">{n}</text>\n')
    return out


def main():
    tmp = tempfile.mkdtemp()
    try:
        render_scenes(tmp)
        rows = (len(STEPS) + COLS - 1) // COLS
        width = 1800
        height = round(MARGIN + (rows - 1) * PITCH_Y + 80 * SCALE + MARGIN)
        svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
               f'viewBox="0 0 {width} {height}" role="img" aria-labelledby="t d">\n'
               '<title id="t">Step 4: join the camera\'s network on the Tab5</title>\n'
               '<desc id="d">Six Tab5 screens: the main screen\'s settings icon (1); the REMOTE tab\'s Choose '
               'network button (2); the list of networks, the camera\'s first and marked CAMERA (3); the keyboard '
               'with the network\'s password typed and the SAVE key (4); the REMOTE tab with the camera and its '
               'network ticked and the Camera login button (5); the keyboard with the camera\'s user name typed '
               'and the SAVE key, before its password (6).</desc>\n'
               '<defs>\n'
               ' <filter id="drop" x="-10%" y="-10%" width="120%" height="130%"><feGaussianBlur stdDeviation="2.4"/></filter>\n'
               ' <linearGradient id="body" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#1d2025"/>'
               '<stop offset="1" stop-color="#0d0e11"/></linearGradient>\n'
               ' <linearGradient id="glass" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#fff" stop-opacity=".09"/>\n'
               '  <stop offset=".36" stop-color="#fff" stop-opacity=".025"/><stop offset=".37" stop-color="#fff" '
               'stop-opacity="0"/><stop offset="1" stop-color="#fff" stop-opacity="0"/></linearGradient>\n'
               '</defs>\n'
               f'<rect x="0" y="0" width="{width}" height="{height}" fill="#eef0f2"/>\n']
        for i, (scene, rect, side) in enumerate(STEPS):
            gx = MARGIN + (i % COLS) * GAP_X
            gy = MARGIN + (i // COLS) * PITCH_Y
            with open(os.path.join(tmp, scene + '.rgb'), 'rb') as f:
                rgb = f.read()
            svg.append(TAB5.format(x=f'{gx:g}', y=f'{gy:g}', s=SCALE, png=png64(rgb)))
            svg.append(mark(i + 1, gx, gy, rect, side))
        svg.append('</svg>\n')
        with open(OUT, 'w') as f:
            f.write(''.join(svg))
        print(os.path.normpath(OUT))
    finally:
        shutil.rmtree(tmp)


if __name__ == '__main__':
    main()
