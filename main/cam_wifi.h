/*
 * Wi-Fi link to the Canon camera's Camera Control API (CCAPI): HTTP requests with JSON bodies.
 *
 * The ESP32-P4 has no radio: Wi-Fi runs on the Tab5's ESP32-C6 (ESP-Hosted over SDIO), the P4 runs
 * lwIP and the HTTP client. The link joins the network set in menuconfig (Canon camera), finds the
 * camera's API, logs in and then asks the camera for its changes. Commands go through a queue that the
 * link sends between those requests, so the UI never waits for the network.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "cam.h"

/* Powers the ESP32-C6 and starts the link and command tasks. Call from the task that owns the BSP's IO
   expander (USB power is on the same expander) */
void cam_wifi_start(void);

/*
 * Queue a request to a CCAPI endpoint, e.g. "shooting/settings/iso" with {"value":"800"}. A PUT replaces
 * a queued PUT to the same endpoint, so a slider drag sends only its latest value. A POST waits delay_ms
 * before it is sent, and done (unless NULL) is told from the link task whether the camera took it, and
 * if not, the camera's message ("" if none). False if the camera is not connected or the queue is full.
 */
bool cam_wifi_put(const char *endpoint, const char *body);
/* Sets the sharpness of a picture style: its settings as the camera last reported them, with the sharpness changed */
bool cam_wifi_put_sharpness(const char *style, int strength);
bool cam_wifi_post(const char *endpoint, const char *body, int delay_ms, void (*done)(bool ok, const char *message));

/*
 * Live view over Wi-Fi. While on, the camera's live view frames (JPEG) are fetched between the other
 * requests and handed to the frame handler, from the link task; the handler gives each one back with
 * cam_wifi_frame_done() once it is decoded. Two frames can be out at a time.
 */
void cam_wifi_live_view(bool on);
void cam_wifi_set_frame_handler(void (*handler)(const uint8_t *jpeg, size_t len, int slot));
void cam_wifi_frame_done(int slot);

/* Leave the camera's network and join it again */
void cam_wifi_reconnect(void);

/* Logged in to the camera and its settings read: the link is up */
bool cam_wifi_online(void);

/* Commands to the endpoint waiting in the queue (not counting one being sent) */
int cam_wifi_queued(const char *endpoint);

/*
 * The camera's network. A search for networks runs in the link task (a few seconds; the live view pauses
 * meanwhile); CAM_CH_NETWORKS tells when it is done, and when the network in use changes. The network
 * set here is kept in NVS and joined from then on; menuconfig's is the default.
 */
void cam_wifi_scan(void);
/* The networks of the last search, cameras' first, then by signal; their number. scanning: a search runs */
int cam_wifi_networks(cam_net_t *out, int max, bool *scanning);
void cam_wifi_set_network(const char *ssid, const char *password);
/* The network the Tab5 joins into out, "" if none is set */
void cam_wifi_ssid(char *out, size_t size);

/*
 * The login to the camera's API (its user authentication). The login set here is kept in NVS and used
 * from then on, at once: the link logs in again with it. menuconfig's is the default. An empty user name:
 * no login, for a camera with user authentication off. CAM_CH_NETWORKS tells when it changes.
 */
void cam_wifi_set_login(const char *user, const char *password);
/* The user name the Tab5 logs in with into out, "" if none */
void cam_wifi_api_user(char *out, size_t size);

/* ESP-Hosted firmware version of the ESP32-C6, "" until known */
const char *cam_wifi_cp_version(void);

/*
 * The clips on the camera's cards (its contents, CCAPI version 140). A listing runs in the link task;
 * CAM_CH_CLIPS tells when it is done. A clip shown has its thumbnail (the camera gives no more of a movie)
 * handed to the frame handler again and again in place of the live view, until -1 brings the live view back.
 */
void cam_wifi_list_clips(void);
/* The clips of the last listing, newest first; their number. listing: a listing runs */
int cam_wifi_clips(cam_clip_t *out, int max, bool *listing);
void cam_wifi_show_clip(int i);
/* A clip is shown in place of the live view */
bool cam_wifi_previewing(void);
