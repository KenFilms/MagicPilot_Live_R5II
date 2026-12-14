# ✨ MagicPilot LIVE R5 II: Wi-Fi Video Monitor & Remote for the Canon EOS R5 Mark II

### 🎬 A touchscreen monitor and remote for the Canon EOS R5 Mark II, over the camera's own Wi-Fi, with the settings hidden in its menus one tap away.

🌐 **Website:** [kenfilms.github.io/MagicPilot_Live_R5II](https://kenfilms.github.io/MagicPilot_Live_R5II/)

[![Install MagicPilot LIVE from your browser, in Chrome, Edge or Firefox, onto an M5Stack Tab5](images/install-button.svg)](https://kenfilms.github.io/MagicPilot_Live_R5II/#install)

⚡ **Easy install:** connect the Tab5's USB-C port to your computer and click **Install from your browser** in the
[web installer](https://kenfilms.github.io/MagicPilot_Live_R5II/#install), in desktop Chrome, Edge or Firefox. No
build tools needed. [More options](#2-flash-the-tab5)

![ESP-IDF](https://img.shields.io/badge/ESP--IDF-5.5.5-green)
![Platform](https://img.shields.io/badge/platform-M5Stack%20Tab5-blue)
![MCU](https://img.shields.io/badge/MCU-ESP32--P4-E7352C)
![Build](https://img.shields.io/badge/build-PlatformIO-00979D)
![Camera](https://img.shields.io/badge/camera-Canon%20EOS%20R5%20Mark%20II-black)
![Control](https://img.shields.io/badge/control-CCAPI%20over%20Wi--Fi-CC0000)
![Video](https://img.shields.io/badge/video-Wi--Fi%20live%20view%20%7C%20HDMI%20%E2%86%92%20USB%20UVC-8A2BE2)

![MagicPilot LIVE on the Tab5 in the PRO view, over the camera's live picture, with each part of the screen labelled](images/pro-view-hdmi.svg)

*PRO view over the camera's live picture, drawn by the firmware's own UI code.*

MagicPilot LIVE turns an **M5Stack Tab5** into a monitor and touch remote for the **Canon EOS R5 Mark II**. It joins
the camera's Wi-Fi and talks to it through Canon's **Camera Control API (CCAPI)**: you see the live view with the
camera's settings laid over it, and tap a setting to change it. No phone, no cables, no Canon app. A port of
[MagicPilot LIVE](https://github.com/KenFilms/MagicPilot_Live), made for Blackmagic Pocket cameras over Bluetooth.

Tested on an EOS R5 Mark II with firmware 1.3.2, November 2026.

## At a glance

| | Feature | What it does |
|---|---|---|
| 📺 | **Live picture** | The camera's live view over Wi-Fi (about 5–10 fps) or HDMI through a USB capture adapter (30 fps); or remote only. |
| 📊 | **Camera status** | Frame rate, shutter, aperture, mode, exposure compensation, ISO, white balance and its shift, battery, cards and time left. |
| 💾 | **Presets** | 12 named presets on the Tab5, and on a microSD card if you like. |
| 🎯 | **Focus** | NEAR → FAR slider, autofocus, the camera's 1x/6x magnification and the Tab5's 2x digital zoom. |
| 🎥 | **Record** | Start and stop, with a REC timer. |
| 🎞️ | **Clips** | The clips on the cards, newest first, with thumbnails. |
| ⚙️ | **Record settings** | Movie format, resolution, frame rate, quality, picture style, sharpness, HDR PQ, high frame rate, cropping, sound. |
| 📐 | **Display tools** | Frame guides, grid, safe area, clean feed, false colour, focus peaking, brightness. |

## Hardware

![An isometric drawing of the M5Stack Tab5 showing MagicPilot LIVE, with its NP-F550 battery in the slot on its back at the camera end; no cables or other hardware](images/rig-overview.svg)

- **M5Stack Tab5** (ESP32-P4) with an NP-F battery in the slot on its back, or on USB-C power. Tested: board
  version 3, with the factory firmware on its ESP32-C6 (the Wi-Fi radio).
- **Canon EOS R5 Mark II.**
- Optional: an **HDMI to USB capture adapter** (UVC, MJPEG, e.g. MS2109 or MS2130) in the Tab5's USB-A port, for a
  smoother picture: *Settings → REMOTE → Live view → HDMI (USB)*. Switch off the camera's HDMI info display in its
  menu. Not tried with the R5 Mark II yet.

### Camera compatibility

Canon offers the Camera Control API on many cameras, but only the EOS R5 Mark II is tested.

| Camera | Status |
|---|---|
| EOS R5 Mark II | 🟢 Tested (firmware 1.3.2) |
| EOS R6 Mark III, R6 Mark II, R6 V, R5, R6, R3, R7, R8, R8 Mark II, R10, R50, R50 V, R100, RP | 🟡 Not tested |
| EOS-1D X Mark III, 90D, 850D, 200D II, M200, M50 Mark II, M6 Mark II | 🟡 Not tested |
| PowerShot G5 X Mark II, G7 X Mark III, SX70 HS, V10 | 🟡 Not tested |

The untested models are the ones on [Canon's list of CCAPI cameras](https://asia.canon/en/campaign/developerresources/sdk)
(Camera Control API 1.4.0). The EOS RP and PowerShot SX70 HS need firmware 1.1.0 or later. Older models may need
CCAPI activated first; Canon's developer programme has the details.

On those cameras, the live view, status bar, exposure, white balance, focus and battery use basic requests and have
the best chance of working, while the RECORD menu, card icons, clip list and magnifier are written for the R5 Mark II.
Reports from other cameras are welcome.

## Setup

### 1. Camera: set up the Camera Control API

![On the camera: MENU, Communication functions, Camera Control API; set HTTPS, the port, and user authentication with a user name and password; write down HTTPS and the port for step 2, the user name and password for step 4](images/guide/camera-api.svg)

On a new camera, first set the date and time (the clip list shows them), format a card in the camera (without one,
the Tab5 says *Recording not started: Device busy*) and set the photo/movie switch to movie.

Then, in **MENU → Communication functions → Camera Control API** (the first time, it asks for a nickname: any will
do):

1. **HTTPS**: Enable or Disable, both work.
2. **Port no.**: keep the camera's (with HTTPS, usually 443).
3. **User authentic.**: Enable, then **Edit account**: choose a user name and a password.

Note all four: HTTPS and the port for step 2, the user name and password for step 4.

### 2. Flash the Tab5

![The Tab5 with a USB-C data cable in its USB-C port, running to the computer; the USB-A port above it stays free](images/guide/usb-c.svg)

**From your browser:** open the **[browser installer](https://kenfilms.github.io/MagicPilot_Live_R5II/#install)** in
desktop Chrome, Edge or Firefox (151 or later), connect the Tab5's **USB-C** port with a USB data cable and click the
button that matches the camera's HTTPS setting from step 1: **HTTPS, port 443** or **HTTP, port 8080**. It writes
v1.0.0. Installing clears the Tab5's settings, presets, network and login; presets saved with **SAVE TO SD** come back
with **LOAD FROM SD**. The same images are in [`docs/install/`](docs/install/), written at address `0x0`:
`esptool --chip esp32p4 write-flash 0x0 MagicPilot_LIVE_R5II-v1.0.0-https-443.bin`.

**From source** (any other port): install [PlatformIO](https://platformio.org/install) (the VS Code extension, or
`brew install platformio`), connect the Tab5 and run in the project folder:

```sh
pio run -t menuconfig   # MagicPilot LIVE → Canon camera (Camera Control API): HTTPS and the port from step 1
pio run -t upload
```

Leave the network, IP address and API login empty: they're set on the Tab5 (a login entered here ends up in
`sdkconfig.m5stack-tab5`: don't commit it). ESP-IDF ≥ 5.5.3 works too: `idf.py set-target esp32p4`, then
`idf.py menuconfig build flash`.

### 3. Camera: start its Wi-Fi

![On the camera, in Camera Control API: Connect, Add with wizard, then Camera access point mode and Easy connection; the camera shows its network's name and password and waits for the Tab5](images/guide/camera-network.svg)

In **MENU → Communication functions → Camera Control API**: **Connect** → **Add with wizard** → **Camera access
point mode** → **Easy connection**. The camera shows its network's name (SSID) and password and waits for the Tab5.
Not in *Network settings → Connection settings*: that wizard has no Camera Control API.

### 4. Tab5: join the camera's network

![Six Tab5 screens: the settings icon (1); on the REMOTE tab, Choose network (2); the camera's network, marked CAMERA (3); its password, then SAVE (4); back on the REMOTE tab, Camera login (5); the user name, then SAVE (6)](images/guide/tab5-join.svg)

Until the camera is connected, the settings icon (1) opens the REMOTE tab: under the prerequisite (the camera's
Camera Control API, set up in step 1) it lists the two steps on the Tab5, ticks the ones done and marks the next in
orange.

1. **Choose network** (2), then the camera's network, marked CAMERA (3).
2. Type the network's password from step 3, then SAVE (4).
3. **Camera login** (5): the user name from step 1, SAVE (6), then its password, SAVE. With user authentication off
   on the camera, leave the user name empty.

The Wi-Fi symbol turns blue and the live view starts. The Tab5 remembers the network and the login.

| Message | Check |
|---|---|
| Camera Wi-Fi not found | The camera waits on its connection screen (step 3), on 2.4 GHz: the Tab5 has no 5 GHz |
| Camera Wi-Fi: wrong password? | Pick the network again and retype its password |
| No camera API on port … | The install button (or HTTPS and the port in menuconfig) as set on the camera |
| Camera API needs a login: Settings, REMOTE | **Camera login** with the camera's user name and password |
| Camera API login refused | **Camera login**: as in the camera's **Edit account** |
| Camera refuses the Tab5 (403) | The camera blocks its API for about 100 s after login trouble, then the Tab5 tries again: check **Camera login** |
| Camera disconnected, then *No camera API on port …*, after it worked | The camera's API has stopped answering (open issue): on the camera, **Connect** again (step 3), or switch it off and on |
| *Python's lzma module is unavailable* (PlatformIO) | `brew install xz` |

## Using the remote

![LITE and PRO view over the live picture](images/views.svg)

| Tap | For |
|---|---|
| Name box | Display tools: guides, grid, brightness |
| FPS, CODEC/QUALITY, settings icon | RECORD menu (the icon: REMOTE until connected) |
| SHUTTER … WB SHIFT | Its panel |
| Wi-Fi symbol (blue: connected) | REMOTE menu |
| M5 Tab | Percent ↔ volts |
| Magnifier | The camera's 1x ↔ 6x |
| CLEAN FEED … PEAKING | Overlays and picture tools on / off; hold GUIDE, GRID or SAFE AREA for its settings |
| VIEW | LITE ↔ PRO |
| PRESET, Clip List, FOCUS | [Presets](#presets), [Clips](#clips), [Focus](#focus-and-zoom) |

CAM, the camera's battery, blinks red when low.

### Clips

**Clip List** shows the newest 100 clips; tap one for its thumbnail. Clips can't be played on the Tab5.

### Presets

12 named presets, also on a FAT32 microSD card (**SAVE TO SD**, **LOAD FROM SD**).

### Focus and zoom

The focus slider starts at 50 %, as the camera doesn't report the lens position; **AF** autofocuses. Spread two
fingers for the Tab5's 2x digital zoom, pinch to zoom out.

### Not available over Wi-Fi

Timecode, slate, Canon Log, zebra, audio levels and the histogram. The camera's own false colour and focus
peaking aren't sent either: the FALSE COLOR and PEAKING buttons are the Tab5's own, drawn over the picture.

## Configuration

`pio run -t menuconfig` / `idf.py menuconfig` → *MagicPilot LIVE*

| Option | Default | Meaning |
|---|---|---|
| Canon camera → Camera Control API port, HTTPS | 8080, off | As on the camera (HTTPS: usually 443); its certificate isn't checked |
| Canon camera → Wi-Fi network, camera IP, API login | empty | Defaults only: the network and login set on the Tab5 take their place; no IP: the gateway, then 192.168.1.2 |
| Preferred capture width/height/fps | 1280x720 @ 30 | HDMI: asked of the adapter (60 fps lowers lag) |
| Scaling mode | Fill | *Fit* letterboxes |
| Landscape orientation, turn touch by 180° | 90°, off | If the picture or the taps are upside down |
| Swap red/blue of MJPEG | off | If colours look wrong |

Also there: the backlight, frame pacing and banded rendering.

## Disclaimer

⚠️ Use at your own risk. MagicPilot LIVE is provided "as is" without warranty. The developer is
not responsible or liable for damage, malfunction, loss of footage, data loss, or any other loss or
damage to cameras, lenses, recording media, accessories, equipment, or property resulting from the
use of this software or firmware. Always verify settings, compatibility, and operation before using
it with valuable or professional equipment.

MagicPilot LIVE is an independent open-source project and is not affiliated with, endorsed by, or sponsored by
Canon Inc. Canon, EOS, PowerShot and related names and trademarks are the property of Canon Inc. Blackmagic Design
and Blackmagic Pocket Cinema Camera are trademarks of Blackmagic Design Pty. Ltd.
