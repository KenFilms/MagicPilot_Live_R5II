/*
 * Wi-Fi link to the Canon camera's Camera Control API. See cam_wifi.h.
 *
 * One task does it all: it starts ESP-Hosted and Wi-Fi, joins the camera's network, finds the API, logs
 * in, reads the settings and then, on one connection, sends the queued commands and asks the camera for
 * its changes in turn. One connection, one request at a time, because of the login: the camera numbers
 * the requests made with its Digest nonce, which it gives every connection and keeps across restarts of
 * the Tab5, and shuts out a client whose numbers do not go up (401, then 403 "Not access"). The count is
 * kept in NVS for that reason too.
 *
 * Canon's reference was not at hand: the formats here are the ones an R5 Mark II (firmware 1.3.2) was
 * seen to use, or the documented ver100 ones. The camera's answers are written to the log (each the
 * first time, and the first changes) to check them against a camera.
 */

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_rom_md5.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_client.h"
#include "esp_hosted.h"
#include "nvs.h"
#include "cJSON.h"
#include "bsp/esp-bsp.h"
#include "cam.h"
#include "cam_wifi.h"

static const char *TAG = "cam_wifi";

#define JOIN_TIMEOUT_MS     20000
#define RETRY_DELAY_MS      3000
#define REFUSED_RETRY_MS    30000       /* after a refused login or a 403: trying often keeps the Tab5 shut out */
#define HTTP_TIMEOUT_MS     5000
#define CHECK_TIMEOUT_MS    3000
#define POLL_MS             500         /* the camera is asked for its changes this often */
#define POLL_LOG_MAX        20          /* changes written to the log */
#define POLL_ERRORS_MAX     5           /* HTTP errors in a row after which polling is given up */
#define REFRESH_MS          10000       /* the settings are read again this often */
#define REFRESH_NO_POLL_MS  2000        /* ... or this often if the camera has no event polling */
#define REFRESH_QUIET_MS    2000        /* but not this soon after a command (a slider would jump back) */
#define CMD_BURST_MS        250         /* commands in a row at most this long while a live view frame is due */
#define PROBE_SERVO_AF      1           /* asks the camera once for Movie Servo AF (temporary) */
#define TRACE_REQUESTS      1           /* every request to the log: method, path, status, time (to find what the
                                           camera's API was asked last when it stops answering) */
#define BUF_SIZE            (96 * 1024) /* an answer: the first poll reports every setting */
#define CHOICES_MAX         64
#define RETRY_FAST_MS       1000        /* a reused connection that fails sooner was closed by the camera */
#define NC_SAVE_EVERY       256         /* the login's request count is saved this often */
#define NC_MARGIN           512         /* and after a restart taken up by this much: more than it ran on */
#define NC_JUMP             0x100000    /* a count the camera refused: beyond anything counted before */
#define LOGIN_ANSWERS       2           /* challenges answered per request (a new nonce, then a count jump) */
#define NVS_NAMESPACE       "cam_wifi"
#define LV_SLOTS            2           /* live view frames out at a time: one decoded while the next comes */
#define LV_FRAME_MAX        (1536 * 1024) /* a live view frame: magnified (6x, 15x) the R5 Mark II's are over 512 KB */
#define LV_RETRY_MS         3000        /* a live view the camera did not start or stopped is asked again then */
#define LV_BUSY_MS          300         /* a frame the camera is busy for (just after starting) is asked again then */
#define LV_START            "{\"liveviewsize\":\"medium\",\"cameradisplay\":\"on\"}"
#define LV_STOP             "{\"liveviewsize\":\"off\",\"cameradisplay\":\"on\"}"

#if CONFIG_CAM_CCAPI_HTTPS
#define SCHEME              "https"
#else
#define SCHEME              "http"
#endif

/* Wi-Fi events */
#define EV_STARTED          BIT0
#define EV_UP               BIT1        /* joined the network, with an address */
#define EV_DOWN             BIT2        /* left it, or could not join */

/* Endpoints used other than the settings, with the version each is used in */
typedef enum {
    EP_POLL,
    EP_DEVICE,
    EP_BATTERY,
    EP_BATTERY_LIST,
    EP_REC,
    EP_RECORDABLE,
    EP_STORAGE,
    EP_CURRENT_STORAGE,
    EP_SHUTTER,
    EP_DRIVE_FOCUS,
    EP_COUNT,
} ep_id_t;

typedef struct {
    const char *name;
    uint16_t ver;           /* the lowest version the camera lists it in, which the bodies here are written for;
                               0 = the camera does not have it */
    bool get;               /* it answers GET */
    uint16_t unlisted_ver;  /* the version to ask in when the camera lists no endpoints; 0: 100 */
} ep_t;

static ep_t s_ep[EP_COUNT] = {
    [EP_POLL] = {"event/polling"},
    [EP_DEVICE] = {"deviceinformation"},
    [EP_BATTERY] = {"devicestatus/battery"},
    [EP_BATTERY_LIST] = {"devicestatus/batterylist"},
    [EP_REC] = {"shooting/control/recbutton"},
    [EP_RECORDABLE] = {"shooting/information/recordable"},
    /* The cards in the camera, and the one it records to (the R5 Mark II has these in version 110 only) */
    [EP_STORAGE] = {"devicestatus/storage", .unlisted_ver = 110},
    [EP_CURRENT_STORAGE] = {"devicestatus/currentstorage", .unlisted_ver = 110},
    [EP_SHUTTER] = {"shooting/control/shutterbutton/manual"},
    [EP_DRIVE_FOCUS] = {"shooting/control/drivefocus"},
};

/* Read at connect and again now and then, beside the settings (SETTINGS_VERSIONS) */
static const ep_id_t READ[] = {EP_BATTERY, EP_BATTERY_LIST, EP_RECORDABLE, EP_STORAGE, EP_CURRENT_STORAGE};
#define READ_COUNT (sizeof(READ) / sizeof(READ[0]))

/*
 * The settings (shooting/settings) are read all at once, in each API version that has them; a setting is
 * set in the lowest version it is in. The R5 Mark II has most in 100, the newer ones (movie format, HDR
 * PQ, ...) only in 110.
 */
static const uint16_t SETTINGS_VERSIONS[] = {100, 110};
#define NEWER_MAX           32
static char s_newer[NEWER_MAX][24];         /* settings only in a version above 100, with it */
static uint16_t s_newer_ver[NEWER_MAX];
static int s_newer_n;

/* The settings of each picture style as last reported (without its unset values), to set its sharpness */
static struct {
    char style[12];
    char value[160];
} s_styles[CAM_STYLES_MAX];
static int s_styles_n;

/* Command queue */
typedef struct {
    bool put;
    uint16_t delay_ms;
    char endpoint[48];
    char body[192];                         /* a picture style's settings take ~150 */
    void (*done)(bool ok, const char *message);
} cmd_t;

#define QUEUE_LEN 16
static cmd_t s_queue[QUEUE_LEN];
static int s_q_head, s_q_count;
static SemaphoreHandle_t s_q_lock;

static TaskHandle_t s_task;
static EventGroupHandle_t s_ev;
static volatile bool s_online;              /* logged in and read: commands may be queued */
static char s_host[40];                     /* the camera's address */
static char s_gateway[16];                  /* the network's gateway, "" until joined */
static volatile uint8_t s_disconnect_reason;
static int64_t s_last_cmd_us;
static char s_cp_version[16];
static char *s_buf;                         /* BUF_SIZE: the last answer */

/* Live view over Wi-Fi */
static volatile bool s_lv_on;               /* asked for */
static bool s_lv_started;                   /* the camera's live view runs for the Tab5 */
static int64_t s_lv_retry_at;
static uint8_t *s_lv_buf[LV_SLOTS];         /* LV_FRAME_MAX each */
static volatile bool s_lv_busy[LV_SLOTS];   /* with the frame handler */
static void (*s_frame_handler)(const uint8_t *jpeg, size_t len, int slot);
static uint32_t s_lv_frames;
/* Live view download statistics, logged every 5 s: where a frame's time goes (the camera's answer, or the bytes) */
static int64_t s_t_header;                  /* when the current answer's first header came, 0 = not yet */
static int64_t s_lvs_t0, s_lvs_req_us, s_lvs_hdr_us;
static uint32_t s_lvs_n;
static uint64_t s_lvs_bytes;

/* ---- HTTP and the login ---- */

/* The connection, kept open between requests (an HTTPS handshake takes long) */
static esp_http_client_handle_t s_client;
static char *s_dst;                         /* where the answer goes: s_buf, or a live view frame */
static size_t s_dst_size, s_len;
static char s_challenge[320];               /* the answer's WWW-Authenticate, "" if it had none */

/* The API login (the link task's), and whether one was set on the Tab5 since it was loaded */
#define NVS_KEY_API_USER    "api_user"
#define NVS_KEY_API_PASS    "api_pass"
static char s_user[33], s_upass[65];
static volatile bool s_login_changed;

/* The camera's Digest challenge, which answers every request until the camera asks again */
static struct {
    char realm[48], nonce[96], opaque[96];
    bool qop;                               /* the challenge offers qop=auth */
    uint32_t nc;                            /* requests made with this nonce */
    uint32_t saved_nc;                      /* the count last saved in NVS */
} s_login;

/* Collects the answer's body, cut to fit, and its Digest challenge */
static esp_err_t on_http_event(esp_http_client_event_t *e)
{
    if (e->event_id == HTTP_EVENT_ON_HEADER && !s_t_header) {
        s_t_header = esp_timer_get_time();
    }
    if (e->event_id == HTTP_EVENT_ON_HEADER && strcasecmp(e->header_key, "WWW-Authenticate") == 0) {
        strlcpy(s_challenge, e->header_value, sizeof(s_challenge));
    } else if (e->event_id == HTTP_EVENT_ON_DATA && e->data_len > 0) {
        const size_t room = s_dst_size - 1 - s_len;
        const size_t n = (size_t)e->data_len < room ? (size_t)e->data_len : room;
        memcpy(s_dst + s_len, e->data, n);
        s_len += n;
        s_dst[s_len] = 0;
    }
    return ESP_OK;
}

/* A parameter of a Digest challenge (name="value" or name=value) into out; false if it has none */
static bool challenge_param(const char *ch, const char *name, char *out, size_t size)
{
    const size_t n = strlen(name);
    for (const char *p = ch; (p = strstr(p, name)) != NULL; p += n) {
        if ((p == ch || p[-1] == ' ' || p[-1] == ',') && p[n] == '=') {
            const char *v = p + n + 1;
            const bool quoted = *v == '"';
            v += quoted;
            const size_t len = quoted ? strcspn(v, "\"") : strcspn(v, ", ");
            if (len >= size) {
                return false;
            }
            memcpy(out, v, len);
            out[len] = 0;
            return true;
        }
    }
    return false;
}

/* Keeps the nonce and its request count in NVS */
static void save_nc(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "nonce", s_login.nonce);
        nvs_set_u32(h, "nc", s_login.nc);
        nvs_commit(h);
        nvs_close(h);
    }
    s_login.saved_nc = s_login.nc;
}

/* The login set on the Tab5 (NVS), user and password (either may be NULL); false if none was set there */
static bool stored_login(char *user, size_t user_size, char *pass, size_t pass_size)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    char u[sizeof(s_user)];
    size_t n = sizeof(u);
    const bool set = nvs_get_str(h, NVS_KEY_API_USER, u, &n) == ESP_OK;
    if (set && user) {
        strlcpy(user, u, user_size);
    }
    if (set && pass) {
        n = pass_size;
        if (nvs_get_str(h, NVS_KEY_API_PASS, pass, &n) != ESP_OK) {
            pass[0] = 0;
        }
    }
    nvs_close(h);
    return set;
}

/* The login set on the Tab5, else menuconfig's, for the next login */
static void load_login(void)
{
    s_login_changed = false;
    if (!stored_login(s_user, sizeof(s_user), s_upass, sizeof(s_upass))) {
        strlcpy(s_user, CONFIG_CAM_CCAPI_USER, sizeof(s_user));
        strlcpy(s_upass, CONFIG_CAM_CCAPI_PASSWORD, sizeof(s_upass));
    }
    if (s_user[0]) {
        ESP_LOGI(TAG, "API login: user \"%s\"", s_user);
    } else {
        ESP_LOGI(TAG, "API login: none");
    }
}

/* The request count saved for this nonce, 0 if another nonce is saved */
static uint32_t saved_nc(const char *nonce)
{
    nvs_handle_t h;
    char saved[sizeof(s_login.nonce)] = "";
    size_t len = sizeof(saved);
    uint32_t nc = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_str(h, "nonce", saved, &len) == ESP_OK && strcmp(saved, nonce) == 0) {
            nvs_get_u32(h, "nc", &nc);
        }
        nvs_close(h);
    }
    return nc;
}

/* Takes the camera's Digest challenge (s_challenge) for the next requests; false if it is not one to answer */
static bool take_challenge(void)
{
    char algorithm[16] = "MD5", qop[32] = "", nonce[sizeof(s_login.nonce)];
    s_login.opaque[0] = 0;
    challenge_param(s_challenge, "opaque", s_login.opaque, sizeof(s_login.opaque));
    challenge_param(s_challenge, "algorithm", algorithm, sizeof(algorithm));
    challenge_param(s_challenge, "qop", qop, sizeof(qop));
    s_login.qop = strstr(qop, "auth") != NULL;
    if (strncasecmp(s_challenge, "Digest", 6) != 0 || strcasecmp(algorithm, "MD5") != 0 ||
            !challenge_param(s_challenge, "realm", s_login.realm, sizeof(s_login.realm)) ||
            !challenge_param(s_challenge, "nonce", nonce, sizeof(nonce))) {
        ESP_LOGW(TAG, "A login the Tab5 cannot answer: %s", s_challenge);
        s_login.nonce[0] = 0;
        return false;
    }
    /* The same nonce again: the count was one the camera has seen. A new one: on from where a restart left it */
    if (strcmp(nonce, s_login.nonce) == 0) {
        s_login.nc += NC_JUMP;
    } else {
        const uint32_t saved = saved_nc(nonce);
        strlcpy(s_login.nonce, nonce, sizeof(s_login.nonce));
        s_login.nc = saved ? saved + NC_MARGIN : 0;
    }
    save_nc();
    ESP_LOGI(TAG, "Login: nonce %.8s..., requests counted on from %" PRIu32, s_login.nonce, s_login.nc);
    return true;
}

/* MD5 of text, as 32 hex digits */
static void md5_hex(const char *text, char out[33])
{
    md5_context_t ctx;
    uint8_t d[ESP_ROM_MD5_DIGEST_LEN];
    esp_rom_md5_init(&ctx);
    esp_rom_md5_update(&ctx, text, strlen(text));
    esp_rom_md5_final(d, &ctx);
    for (int i = 0; i < ESP_ROM_MD5_DIGEST_LEN; i++) {
        snprintf(out + 2 * i, 3, "%02x", d[i]);
    }
}

/* The Digest answer (RFC 2617, written as most CCAPI clients write it) for a request to uri */
static void set_login(const char *method, const char *uri)
{
    char ha1[33], ha2[33], response[33], cnonce[17], text[288], header[640];
    snprintf(text, sizeof(text), "%s:%s:%s", s_user, s_login.realm, s_upass);
    md5_hex(text, ha1);
    snprintf(text, sizeof(text), "%s:%s", method, uri);
    md5_hex(text, ha2);
    snprintf(cnonce, sizeof(cnonce), "%08" PRIx32 "%08" PRIx32, esp_random(), esp_random());
    s_login.nc++;
    if (s_login.nc - s_login.saved_nc >= NC_SAVE_EVERY) {
        save_nc();
    }
    if (s_login.qop) {
        snprintf(text, sizeof(text), "%s:%s:%08" PRIx32 ":%s:auth:%s", ha1, s_login.nonce, s_login.nc, cnonce, ha2);
    } else {
        snprintf(text, sizeof(text), "%s:%s:%s", ha1, s_login.nonce, ha2);
    }
    md5_hex(text, response);
    int n = snprintf(header, sizeof(header),
                     "Digest username=\"%s\", realm=\"%s\", nonce=\"%s\", uri=\"%s\", response=\"%s\"",
                     s_user, s_login.realm, s_login.nonce, uri, response);
    if (s_login.opaque[0]) {
        n += snprintf(header + n, sizeof(header) - n, ", opaque=\"%s\"", s_login.opaque);
    }
    n += snprintf(header + n, sizeof(header) - n, ", algorithm=\"MD5\"");
    if (s_login.qop) {
        snprintf(header + n, sizeof(header) - n, ", qop=\"auth\", nc=%08" PRIx32 ", cnonce=\"%s\"", s_login.nc,
                 cnonce);
    }
    esp_http_client_set_header(s_client, "Authorization", header);
}

/* Closes the connection; the next request opens a new one */
static void conn_close(void)
{
    if (s_client) {
        esp_http_client_cleanup(s_client);
        s_client = NULL;
    }
}

/*
 * One request to the camera, its answer into dst (cut at size - 1, NUL-terminated; its length in s_len).
 * The HTTP status; -1 without an answer. With login, a request the camera asks the login for is sent
 * again with it, at most LOGIN_ANSWERS times: a wrong login tried over and over gets the Tab5 shut out.
 * A failed connection is closed; one the camera closed while it was idle is opened again for the request.
 */
static int http_into(char *dst, size_t size, esp_http_client_method_t method, const char *path, const char *body,
                     int timeout_ms, bool login)
{
    const char *name = method == HTTP_METHOD_PUT ? "PUT" : (method == HTTP_METHOD_POST ? "POST" : "GET");
    char url[224];          /* a clip's thumbnail: its path on the card is long */
    snprintf(url, sizeof(url), SCHEME "://%s:%d%s", s_host, CONFIG_CAM_CCAPI_PORT, path);
    s_dst = dst;
    s_dst_size = size;
    int answered = 0;
    for (int attempt = 0; attempt < LOGIN_ANSWERS + 2; attempt++) {
        s_len = 0;
        dst[0] = 0;
        s_challenge[0] = 0;
        const bool reused = s_client != NULL;
        if (!reused) {
            /* The client's own Digest answer is off: the login is answered here (set_login) */
            const esp_http_client_config_t cfg = {
                .url = url,
                .event_handler = on_http_event,
                .max_authorization_retries = -1,
                .buffer_size = 2048,    /* the headers of a file's answer (a clip's thumbnail) are over the 512 default */
            };
            s_client = esp_http_client_init(&cfg);
            if (!s_client) {
                return -1;
            }
        } else {
            esp_http_client_set_url(s_client, url);
        }
        esp_http_client_set_method(s_client, method);
        esp_http_client_set_timeout_ms(s_client, timeout_ms);
        if (body) {
            esp_http_client_set_header(s_client, "Content-Type", "application/json");
            esp_http_client_set_post_field(s_client, body, (int)strlen(body));
        } else {
            esp_http_client_delete_header(s_client, "Content-Type");
            esp_http_client_set_post_field(s_client, NULL, 0);
        }
        if (login && s_user[0] && s_login.nonce[0]) {
            set_login(name, path);
        } else {
            esp_http_client_delete_header(s_client, "Authorization");
        }
        const int64_t t0 = esp_timer_get_time();
        s_t_header = 0;
        const esp_err_t err = esp_http_client_perform(s_client);
        const int status = esp_http_client_get_status_code(s_client);
#if TRACE_REQUESTS
        ESP_LOGI(TAG, "> %s %s%s: %d %s, %u B, %lld ms", name, path, reused ? "" : " (new connection)", status,
                 err == ESP_OK ? "ok" : esp_err_to_name(err), (unsigned)s_len, (esp_timer_get_time() - t0) / 1000);
#endif
        if (status == 401 && s_challenge[0]) {
            if (err != ESP_OK) {
                esp_http_client_close(s_client);        /* the client stopped at the challenge */
            }
            if (!login || !s_user[0] || answered == LOGIN_ANSWERS || !take_challenge()) {
                if (answered) {
                    ESP_LOGW(TAG, "Login refused for user \"%s\": %s", s_user, s_challenge);
                }
                return 401;
            }
            answered++;
            continue;
        }
        if (err == ESP_OK) {
            return status;
        }
        conn_close();
        if (!reused || esp_timer_get_time() - t0 > RETRY_FAST_MS * 1000LL) {
            ESP_LOGD(TAG, "%s: %s", url, esp_err_to_name(err));
            break;
        }
    }
    return -1;
}

/* A request with its answer into s_buf; see http_into() */
static int http(esp_http_client_method_t method, const char *path, const char *body, int timeout_ms, bool login)
{
    return http_into(s_buf, BUF_SIZE, method, path, body, timeout_ms, login);
}

/* The endpoint used under that name, -1 if none */
static int ep_find(const char *name)
{
    for (int i = 0; i < EP_COUNT; i++) {
        if (strcmp(s_ep[i].name, name) == 0) {
            return i;
        }
    }
    return -1;
}

/* Path of an endpoint in its version, with query (or NULL) appended; false if the camera does not have it */
static bool ep_path(int ep, const char *query, char *out, size_t size)
{
    if (!s_ep[ep].ver) {
        return false;
    }
    snprintf(out, size, "/ccapi/ver%u/%s%s", s_ep[ep].ver, s_ep[ep].name, query ? query : "");
    return true;
}

/* The version the camera has event polling in, found by asking (the R5 Mark II has none in version 100) */
static void find_polling(void)
{
    static const uint16_t VERSIONS[] = {100, 110, 120, 130, 140, 150};
    s_ep[EP_POLL].ver = 0;
    for (size_t i = 0; i < sizeof(VERSIONS) / sizeof(VERSIONS[0]); i++) {
        char path[64];
        snprintf(path, sizeof(path), "/ccapi/ver%u/event/polling?timeout=immediately", VERSIONS[i]);
        const int status = http(HTTP_METHOD_GET, path, NULL, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "GET %s: %d %.300s", path, status, s_buf);
        if (status > 0 && status != 404) {
            s_ep[EP_POLL].ver = VERSIONS[i];
            return;
        }
    }
}

/*
 * Takes the version of each endpoint used from the camera's list (its answer to GET /ccapi), e.g.
 * {"ver100": [{"path": "http://.../ccapi/ver100/shooting/settings/tv", "get": true, ...}, ...], ...}.
 * Without a usable list (the R5 Mark II answers "No list of APIs"), every endpoint is tried in version
 * 100, and event polling where the camera has it.
 */
static void read_endpoint_list(const char *list)
{
    int found = 0;
    for (int i = 0; i < EP_COUNT; i++) {
        s_ep[i].ver = 0;
        s_ep[i].get = false;
    }
    cJSON *root = cJSON_Parse(list);
    const cJSON *version;
    cJSON_ArrayForEach(version, root) {
        if (!version->string || strncmp(version->string, "ver", 3) != 0 || !cJSON_IsArray(version)) {
            continue;
        }
        const unsigned ver = (unsigned)atoi(version->string + 3);
        const cJSON *e;
        cJSON_ArrayForEach(e, version) {
            const cJSON *path = cJSON_GetObjectItemCaseSensitive(e, "path");
            if (!cJSON_IsString(path)) {
                path = cJSON_GetObjectItemCaseSensitive(e, "url");
            }
            const char *p = cJSON_IsString(path) ? strstr(path->valuestring, "/ccapi/ver") : NULL;
            const char *name = p ? strchr(p + 10, '/') : NULL;
            const int i = name ? ep_find(name + 1) : -1;
            if (i >= 0 && (!s_ep[i].ver || ver < s_ep[i].ver)) {
                const cJSON *get = cJSON_GetObjectItemCaseSensitive(e, "get");
                s_ep[i].ver = (uint16_t)ver;
                s_ep[i].get = get ? cJSON_IsTrue(get) : true;
                found++;
            }
        }
    }
    cJSON_Delete(root);
    if (!found) {
        ESP_LOGW(TAG, "No known endpoint in the camera's list, trying version 100. The list: %.400s", list);
        for (int i = 0; i < EP_COUNT; i++) {
            s_ep[i].ver = s_ep[i].unlisted_ver ? s_ep[i].unlisted_ver : 100;
            s_ep[i].get = true;
        }
        find_polling();
    }
    for (int i = 0; i < EP_COUNT; i++) {
        if (s_ep[i].ver) {
            ESP_LOGI(TAG, "  ver%u/%s%s", s_ep[i].ver, s_ep[i].name, s_ep[i].get ? "" : " (no GET)");
        } else {
            ESP_LOGW(TAG, "  %s: not on this camera", s_ep[i].name);
        }
    }
}

/* ---- What the camera reports ---- */

/* The camera's AF settings, written to the log when they change: the focus slider drives the lens through the
   camera, which can ignore it, e.g. with the lens on MF or with Movie Servo AF holding the focus */
static void log_af(const char *name, const cJSON *j)
{
    static const char *const keys[] = {"afoperation", "movieservoaf", "afmethod"};
    static char last[3][24];
    for (int i = 0; i < 3; i++) {
        if (strcmp(name, keys[i]) == 0) {
            const cJSON *v = cJSON_GetObjectItemCaseSensitive(j, "value");
            const char *s = cJSON_IsString(v) ? v->valuestring : "?";
            if (strcmp(last[i], s) != 0) {
                strlcpy(last[i], s, sizeof(last[i]));
                ESP_LOGI(TAG, "AF: %s %s", name, s);
            }
        }
    }
}

/* A report the Tab5 does not use, written to the log the first time (by name) */
static void note_unused(const char *name, const cJSON *j)
{
    static uint32_t seen[96];
    static int n;
    uint32_t h = 2166136261u;
    for (const char *p = name; *p; p++) {
        h = (h ^ (uint8_t)*p) * 16777619u;
    }
    for (int i = 0; i < n; i++) {
        if (seen[i] == h) {
            return;
        }
    }
    if (n < (int)(sizeof(seen) / sizeof(seen[0]))) {
        seen[n++] = h;
    }
    char *text = cJSON_PrintUnformatted(j);
    ESP_LOGI(TAG, "Not used: %s = %.200s", name, text ? text : "?");
    cJSON_free(text);
}

/* The settings of a picture style (picturestyle_<style>): its sharpness, and the whole to set it with */
static void take_style(const char *style, const cJSON *j)
{
    const cJSON *value = cJSON_GetObjectItemCaseSensitive(j, "value");
    const cJSON *strength = cJSON_GetObjectItemCaseSensitive(value, "sharpness_strength");
    const cJSON *range = cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(j, "ability"),
                                                          "sharpness_strength");
    const cJSON *min = cJSON_GetObjectItemCaseSensitive(range, "min"), *max = cJSON_GetObjectItemCaseSensitive(range, "max");
    if (!cJSON_IsNumber(strength)) {
        return;
    }
    cam_handle_sharpness(style, strength->valueint, cJSON_IsNumber(min) ? min->valueint : -1,
                         cJSON_IsNumber(max) ? max->valueint : -1);
    /* Kept without the values that are not set (null), which the camera may not take back */
    cJSON *copy = cJSON_Duplicate(value, true), *item = copy ? copy->child : NULL;
    while (item) {
        cJSON *next = item->next;
        if (cJSON_IsNull(item)) {
            cJSON_DeleteItemFromObjectCaseSensitive(copy, item->string);
        }
        item = next;
    }
    char *text = copy ? cJSON_PrintUnformatted(copy) : NULL;
    cJSON_Delete(copy);
    if (!text) {
        return;
    }
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    int i = 0;
    while (i < s_styles_n && strcmp(s_styles[i].style, style) != 0) {
        i++;
    }
    if (i < CAM_STYLES_MAX && strlen(style) < sizeof(s_styles[0].style) && strlen(text) < sizeof(s_styles[0].value)) {
        strlcpy(s_styles[i].style, style, sizeof(s_styles[0].style));
        strlcpy(s_styles[i].value, text, sizeof(s_styles[0].value));
        s_styles_n = i < s_styles_n ? s_styles_n : i + 1;
    }
    xSemaphoreGive(s_q_lock);
    cJSON_free(text);
}

/* The values a setting takes now ("ability") into choices; their number, -1 if the report has none */
static int choices_of(const cJSON *j, const char *choices[CHOICES_MAX])
{
    const cJSON *ability = cJSON_GetObjectItemCaseSensitive(j, "ability"), *a;
    if (!cJSON_IsArray(ability)) {
        return -1;
    }
    int n = 0;
    cJSON_ArrayForEach(a, ability) {
        if (cJSON_IsString(a) && n < CHOICES_MAX) {
            choices[n++] = a->valuestring;
        }
    }
    return n;
}

/* Passes on what the camera reports about an endpoint, named by its last path part (as polls name it); false
   if the Tab5 does not use it */
static bool dispatch(const char *name, const cJSON *j)
{
    static const char *const SETTINGS[CAM_SETTING_COUNT] = {"tv", "av", "iso", "wb", "shootingmode", "exposure"};
    const cJSON *value = cJSON_IsObject(j) ? cJSON_GetObjectItemCaseSensitive(j, "value") : j;
    const char *choices[CHOICES_MAX];
    for (int s = 0; s < CAM_SETTING_COUNT; s++) {
        if (strcmp(name, SETTINGS[s]) == 0) {
            if (cJSON_IsString(value)) {
                const int n = choices_of(j, choices);
                cam_handle_setting((cam_setting_t)s, value->valuestring, choices, n);
            }
            return true;
        }
    }
    if (strncmp(name, "picturestyle_", 13) == 0) {
        take_style(name + 13, j);
        return true;
    }
    if (cJSON_IsString(value)) {
        const int n = choices_of(j, choices);
        if (cam_handle_rec(name, value->valuestring, choices, n)) {
            return true;
        }
    }
    if (strcmp(name, "colortemperature") == 0) {
        if (cJSON_IsNumber(value)) {
            cam_handle_kelvin(value->valueint, true);
        } else if (cJSON_IsString(value)) {
            cam_handle_kelvin(atoi(value->valuestring), false);
        }
    } else if (strcmp(name, "liveview") == 0) {
        /* The live view the Tab5 asks for itself */
    } else if (strcmp(name, "recordable") == 0) {
        /* {"recordableshots": null, "remainingtime": 2491}: seconds left on the card movies go to */
        const cJSON *t = cJSON_GetObjectItemCaseSensitive(j, "remainingtime");
        if (cJSON_IsNumber(t)) {
            cam_handle_recordable(t->valueint);
        }
    } else if (strcmp(name, "wbshift") == 0) {
        /* {"value": {"ba": 0, "mg": 0}, "ability": {"ba": {"min": -9, "max": 9, "step": 1}, "mg": {...}}} */
        const cJSON *ba = cJSON_GetObjectItemCaseSensitive(value, "ba"), *mg = cJSON_GetObjectItemCaseSensitive(value, "mg");
        const cJSON *range = cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(j, "ability"), "ba");
        const cJSON *lo = cJSON_GetObjectItemCaseSensitive(range, "min"), *hi = cJSON_GetObjectItemCaseSensitive(range, "max");
        if (cJSON_IsNumber(ba) && cJSON_IsNumber(mg)) {
            cam_handle_wb_shift(ba->valueint, mg->valueint, cJSON_IsNumber(lo) ? lo->valueint : 0,
                                cJSON_IsNumber(hi) ? hi->valueint : 0);
        }
    } else if (strcmp(name, "cardselection_movie") == 0) {
        if (cJSON_IsString(value)) {
            const int n = choices_of(j, choices);
            cam_handle_card(value->valuestring, choices, n);
        }
    } else if (strcmp(name, "currentstorage") == 0) {
        /* {"name": "card2", "path": ...}: the card the camera records to */
        const cJSON *card = cJSON_GetObjectItemCaseSensitive(j, "name");
        if (cJSON_IsString(card)) {
            cam_handle_card(card->valuestring, NULL, -1);
        }
    } else if (strcmp(name, "storage") == 0) {
        /* {"storagelist": [{"name": "card2", "maxsize": ..., "spacesize": ...}, ...]}: the cards in the camera */
        const cJSON *list = cJSON_GetObjectItemCaseSensitive(j, "storagelist"), *item;
        int n = 0;
        cJSON_ArrayForEach(item, list) {
            const cJSON *card = cJSON_GetObjectItemCaseSensitive(item, "name");
            if (cJSON_IsString(card) && n < CHOICES_MAX) {
                choices[n++] = card->valuestring;
            }
        }
        cam_handle_cards(choices, n);
    } else if (strcmp(name, "lvzoom") == 0) {
        if (cJSON_IsString(value)) {
            const int n = choices_of(j, choices);
            cam_handle_lv_zoom(value->valuestring, choices, n);
        }
    } else if (strcmp(name, "battery") == 0 || strcmp(name, "batterylist") == 0) {
        /* {"level": ...}, or a list with the camera's own battery first */
        const cJSON *b = cJSON_IsArray(j) ? cJSON_GetArrayItem(j, 0) : j, *child;
        if (cJSON_IsObject(b) && !cJSON_GetObjectItemCaseSensitive(b, "level")) {
            cJSON_ArrayForEach(child, b) {
                if (cJSON_IsArray(child)) {
                    b = cJSON_GetArrayItem(child, 0);
                    break;
                }
            }
        }
        const cJSON *level = cJSON_GetObjectItemCaseSensitive(b, "level");
        if (cJSON_IsString(level)) {
            cam_handle_battery(level->valuestring);
        } else if (cJSON_IsNumber(level)) {
            char text[12];
            snprintf(text, sizeof(text), "%d", level->valueint);
            cam_handle_battery(text);
        }
    } else if (strcmp(name, "recbutton") == 0) {
        const cJSON *s = cJSON_IsString(value) ? value : cJSON_GetObjectItemCaseSensitive(j, "status");
        if (!cJSON_IsString(s)) {
            s = cJSON_GetObjectItemCaseSensitive(j, "action");
        }
        if (cJSON_IsString(s)) {
            const char *v = s->valuestring;
            if (strcmp(v, "start") == 0 || strcmp(v, "recording") == 0 || strcmp(v, "on") == 0) {
                cam_handle_recording(true);
            } else if (strcmp(v, "stop") == 0 || strcmp(v, "standby") == 0 || strcmp(v, "off") == 0) {
                cam_handle_recording(false);
            }
        }
    } else if (strcmp(name, "deviceinformation") == 0) {
        const cJSON *product = cJSON_GetObjectItemCaseSensitive(j, "productname");
        cam_set_name(cJSON_IsString(product) ? product->valuestring : "Canon camera");
    } else {
        return false;
    }
    return true;
}

/* Path of an endpoint: in its version from the table, a setting in the version it is in; false if the camera
   does not have it */
static bool path_for(const char *endpoint, char *out, size_t size)
{
    const int ep = ep_find(endpoint);
    if (ep >= 0) {
        return ep_path(ep, NULL, out, size);
    }
    unsigned ver = 100;
    if (strncmp(endpoint, "shooting/settings/", 18) == 0) {
        for (int i = 0; i < s_newer_n; i++) {
            if (strcmp(s_newer[i], endpoint + 18) == 0) {
                ver = s_newer_ver[i];
            }
        }
    }
    snprintf(out, size, "/ccapi/ver%u/%s", ver, endpoint);
    return true;
}

/* Reads a path and passes the answer on under name; the HTTP status */
static int read_path(const char *path, const char *name, bool log)
{
    const int status = http(HTTP_METHOD_GET, path, NULL, HTTP_TIMEOUT_MS, true);
    if (log || status != 200) {
        ESP_LOGI(TAG, "GET %s: %d %.400s", path, status, s_buf);
    }
    if (status == 200) {
        cJSON *j = cJSON_Parse(s_buf);
        if (j && !dispatch(name, j)) {
            note_unused(name, j);
        }
        cJSON_Delete(j);
    }
    return status;
}

/* ---- Clips on the cards (contents) ---- */

/*
 * The R5 Mark II lists its files in CCAPI version 140 (none before it): /contents names the cards
 * ("card2"), a card its folders (DCIM/100EOSR5 for stills, XFVC/REEL_0004 for XF-HEVC S and XF-AVC S
 * movies), a folder its files in pages of up to 100. A movie gives a thumbnail (?kind=thumbnail, about
 * 24 KB) but no display image.
 */
#define CLIP_PATH_MAX       104
#define CLIP_COLLECT_MAX    400         /* files collected in the camera's order, the newest CAM_CLIPS_MAX kept */
#define CLIP_JPEG_MAX       (96 * 1024)
#define CLIP_FRAME_MS       250         /* the thumbnail goes to the frame handler again this often */
#define CLIP_LIST_MAX       16          /* cards, folders of a card */

static char (*s_clip_paths)[CLIP_PATH_MAX]; /* CAM_CLIPS_MAX paths, newest first (s_q_lock) */
static cam_clip_t *s_clips;                 /* and their names */
static int s_clip_n;
static volatile bool s_clips_wanted, s_clips_listing;
static volatile int s_clip_want = -1;       /* the clip to show, -1: the live view */
static int s_clip_shown = -1;               /* the clip whose thumbnail s_clip_jpeg holds */
static uint8_t *s_clip_jpeg;
static size_t s_clip_len;
static int64_t s_clip_next_us;

static bool fatal(int status);
static int lv_free_slot(void);

/* A movie file: MP4, MOV, CRM (RAW) or MXF */
static bool is_movie(const char *path)
{
    const char *dot = strrchr(path, '.');
    static const char *const EXT[] = {".MP4", ".MOV", ".CRM", ".MXF"};
    for (size_t i = 0; dot && i < sizeof(EXT) / sizeof(EXT[0]); i++) {
        if (strcasecmp(dot, EXT[i]) == 0) {
            return true;
        }
    }
    return false;
}

/* A clip's name and time from its file's name: Canon's A_0004C026H261125_181339E8_CANON.MP4 is camera A,
   reel 4, clip 26, recorded 25.11.26 at 18:13:39 */
static void clip_names(const char *path, cam_clip_t *c)
{
    const char *f = strrchr(path, '/');
    f = f ? f + 1 : path;
    char cam, sep1, sep2;
    int reel, clip, date, time;
    memset(c, 0, sizeof(*c));
    c->card = strstr(path, "/card1/") ? 1 : 2;
    if (sscanf(f, "%c_%4d%c%3d%c%6d_%6d", &cam, &reel, &sep1, &clip, &sep2, &date, &time) == 7 && sep1 == 'C') {
        snprintf(c->name, sizeof(c->name), "%c%03dC%03d", cam, reel % 1000, clip % 1000);
        snprintf(c->when, sizeof(c->when), "%02d.%02d.%02d %02d:%02d", date % 100, date / 100 % 100, date / 10000,
                 time / 10000, time / 100 % 100);
        return;
    }
    snprintf(c->name, sizeof(c->name), "%.*s", (int)strcspn(f, "."), f);
}

/* The paths of an answer {"path": [...]} into out (from /ccapi on), up to max; their number */
static int answer_paths(char (*out)[CLIP_PATH_MAX], int max)
{
    cJSON *j = cJSON_Parse(s_buf);
    const cJSON *list = cJSON_GetObjectItemCaseSensitive(j, "path"), *item;
    int n = 0;
    cJSON_ArrayForEach(item, list) {
        if (cJSON_IsString(item) && n < max) {
            const char *p = strstr(item->valuestring, "/ccapi/");
            if (p && strlen(p) < CLIP_PATH_MAX) {
                strcpy(out[n++], p);
            }
        }
    }
    cJSON_Delete(j);
    return n;
}

/* Lists the movies of every card and folder: the newest CAM_CLIPS_MAX, newest first. The HTTP status that
   ended it, 200 if done */
static int list_clips(void)
{
    s_clips_wanted = false;
    s_clips_listing = true;
    cam_raise(CAM_CH_CLIPS);
    /* The files found; the cards, a card's folders and a page of a folder's files */
    char (*found)[CLIP_PATH_MAX] = heap_caps_malloc(CLIP_COLLECT_MAX * CLIP_PATH_MAX, MALLOC_CAP_SPIRAM);
    char (*cards)[CLIP_PATH_MAX] = heap_caps_malloc((2 * CLIP_LIST_MAX + 100) * CLIP_PATH_MAX, MALLOC_CAP_SPIRAM);
    int n = 0, status = found && cards ? 200 : -1;
    if (status == 200) {
        status = http(HTTP_METHOD_GET, "/ccapi/ver140/contents", NULL, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "GET /ccapi/ver140/contents: %d %.200s", status, s_buf);
    }
    const int card_n = status == 200 ? answer_paths(cards, CLIP_LIST_MAX) : 0;
    char (*folders)[CLIP_PATH_MAX] = cards ? cards + CLIP_LIST_MAX : NULL;
    char (*page_paths)[CLIP_PATH_MAX] = cards ? cards + 2 * CLIP_LIST_MAX : NULL;
    for (int c = 0; c < card_n && !fatal(status); c++) {
        status = http(HTTP_METHOD_GET, cards[c], NULL, HTTP_TIMEOUT_MS, true);
        const int folder_n = status == 200 ? answer_paths(folders, CLIP_LIST_MAX) : 0;
        for (int f = 0; f < folder_n && !fatal(status); f++) {
            char q[CLIP_PATH_MAX + 40];
            snprintf(q, sizeof(q), "%s?type=all&kind=number", folders[f]);
            status = http(HTTP_METHOD_GET, q, NULL, HTTP_TIMEOUT_MS, true);
            cJSON *j = status == 200 ? cJSON_Parse(s_buf) : NULL;
            const cJSON *pages = cJSON_GetObjectItemCaseSensitive(j, "pagenumber");
            const int page_n = cJSON_IsNumber(pages) ? pages->valueint : 0;
            cJSON_Delete(j);
            for (int page = 1; page <= page_n && !fatal(status); page++) {
                snprintf(q, sizeof(q), "%s?type=all&kind=list&page=%d", folders[f], page);
                status = http(HTTP_METHOD_GET, q, NULL, HTTP_TIMEOUT_MS, true);
                if (status != 200) {
                    break;
                }
                /* The folder's files in the camera's order (oldest first); the oldest go once the list is full */
                const int k = answer_paths(page_paths, 100);
                for (int i = 0; i < k; i++) {
                    if (!is_movie(page_paths[i])) {
                        continue;
                    }
                    if (n == CLIP_COLLECT_MAX) {
                        memmove(found[0], found[1], (CLIP_COLLECT_MAX - 1) * CLIP_PATH_MAX);
                        n--;
                    }
                    strcpy(found[n++], page_paths[i]);
                }
            }
        }
    }
    /* The newest first */
    const int keep = n < CAM_CLIPS_MAX ? n : CAM_CLIPS_MAX;
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    for (int i = 0; i < keep; i++) {
        strcpy(s_clip_paths[i], found[n - 1 - i]);
        clip_names(s_clip_paths[i], &s_clips[i]);
    }
    s_clip_n = keep;
    s_clips_listing = false;
    xSemaphoreGive(s_q_lock);
    ESP_LOGI(TAG, "Clips: %d movies on the cards (%d kept), %d", n, keep, status);
    free(found);
    free(cards);
    cam_raise(CAM_CH_CLIPS);
    return status;
}

/* The clip asked for: its thumbnail fetched, then handed to the frame handler every CLIP_FRAME_MS in place of the
   live view. The HTTP status of a fetch, else 0 */
static int clip_step(void)
{
    int status = 0;
    const int want = s_clip_want;
    if (want != s_clip_shown) {
        char q[CLIP_PATH_MAX + 20] = "";
        xSemaphoreTake(s_q_lock, portMAX_DELAY);
        if (want >= 0 && want < s_clip_n) {
            snprintf(q, sizeof(q), "%s?kind=thumbnail", s_clip_paths[want]);
        }
        xSemaphoreGive(s_q_lock);
        s_clip_len = 0;
        s_clip_shown = want;
        if (q[0]) {
            status = http_into((char *)s_clip_jpeg, CLIP_JPEG_MAX, HTTP_METHOD_GET, q, NULL, HTTP_TIMEOUT_MS, true);
            if (status == 200 && s_len > 2 && s_clip_jpeg[0] == 0xFF && s_clip_jpeg[1] == 0xD8) {
                s_clip_len = s_len;
            } else {
                ESP_LOGW(TAG, "GET %s: %d", q, status);
            }
            s_clip_next_us = 0;
        }
    }
    const int slot = lv_free_slot();
    if (s_clip_shown >= 0 && s_clip_len && slot >= 0 && esp_timer_get_time() >= s_clip_next_us) {
        memcpy(s_lv_buf[slot], s_clip_jpeg, s_clip_len);
        s_clip_next_us = esp_timer_get_time() + CLIP_FRAME_MS * 1000LL;
        s_lv_busy[slot] = true;
        if (s_frame_handler) {
            s_frame_handler(s_lv_buf[slot], s_clip_len, slot);
        } else {
            s_lv_busy[slot] = false;
        }
    }
    return status;
}

/* Reads an endpoint of the table and passes its answer on; log: also into the log. The HTTP status, 0 if not read */
static int read_ep(int ep, bool log)
{
    char path[80];
    if (!s_ep[ep].get || !ep_path(ep, NULL, path, sizeof(path))) {
        return 0;
    }
    const char *last = strrchr(s_ep[ep].name, '/');
    const int status = read_path(path, last ? last + 1 : s_ep[ep].name, log);
    if (status == 404) {
        s_ep[ep].ver = 0;           /* not on this camera: not asked again */
    } else if (status == 405) {
        s_ep[ep].get = false;       /* it only takes commands */
    }
    return status;
}

/*
 * Reads all the settings, in each version, and passes them on; notes the settings only in a newer version.
 * The HTTP status of a failed read, else 200.
 */
static int read_settings(bool log)
{
    for (size_t v = 0; v < sizeof(SETTINGS_VERSIONS) / sizeof(SETTINGS_VERSIONS[0]); v++) {
        const unsigned ver = SETTINGS_VERSIONS[v];
        char path[48];
        snprintf(path, sizeof(path), "/ccapi/ver%u/shooting/settings", ver);
        const int status = http(HTTP_METHOD_GET, path, NULL, HTTP_TIMEOUT_MS, true);
        if (log || status != 200) {
            ESP_LOGI(TAG, "GET %s: %d, %u bytes", path, status, (unsigned)s_len);
        }
        if (status != 200) {
            if (status == 404) {
                continue;
            }
            return status;
        }
        cJSON *j = cJSON_Parse(s_buf);
        const cJSON *item;
        cJSON_ArrayForEach(item, j) {
            if (!item->string) {
                continue;
            }
            if (ver > 100) {
                int i = 0;
                while (i < s_newer_n && strcmp(s_newer[i], item->string) != 0) {
                    i++;
                }
                if (i == s_newer_n && i < NEWER_MAX && strlen(item->string) < sizeof(s_newer[0])) {
                    strlcpy(s_newer[i], item->string, sizeof(s_newer[0]));
                    s_newer_ver[i] = (uint16_t)ver;
                    s_newer_n++;
                }
            }
            log_af(item->string, item);
            if (!dispatch(item->string, item)) {
                note_unused(item->string, item);
            }
        }
        cJSON_Delete(j);
    }
    return 200;
}

bool cam_wifi_put_sharpness(const char *style, int strength)
{
    /* The style's settings as reported, with the sharpness changed: {"value":{"sharpness_strength":5,...}} */
    char endpoint[48], body[sizeof(s_queue[0].body)] = "";
    snprintf(endpoint, sizeof(endpoint), "shooting/settings/picturestyle_%s", style);
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    cJSON *value = NULL;
    for (int i = 0; i < s_styles_n; i++) {
        if (strcmp(s_styles[i].style, style) == 0) {
            value = cJSON_Parse(s_styles[i].value);
        }
    }
    xSemaphoreGive(s_q_lock);
    if (!value) {
        value = cJSON_CreateObject();
    }
    cJSON_DeleteItemFromObjectCaseSensitive(value, "sharpness_strength");
    cJSON_AddNumberToObject(value, "sharpness_strength", strength);
    char *text = cJSON_PrintUnformatted(value);
    cJSON_Delete(value);
    if (text) {
        snprintf(body, sizeof(body), "{\"value\":%s}", text);
        cJSON_free(text);
    }
    return body[0] && cam_wifi_put(endpoint, body);
}

/* ---- Command queue ---- */

static bool enqueue(bool put, const char *endpoint, const char *body, int delay_ms,
                    void (*done)(bool ok, const char *message))
{
    if (!s_online || strlen(endpoint) >= sizeof(s_queue[0].endpoint) || strlen(body) >= sizeof(s_queue[0].body)) {
        return false;
    }
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    cmd_t *c = NULL;
    /* A PUT replaces a queued one to the same endpoint, which keeps its place */
    for (int i = 0; put && i < s_q_count && !c; i++) {
        cmd_t *q = &s_queue[(s_q_head + i) % QUEUE_LEN];
        if (q->put && strcmp(q->endpoint, endpoint) == 0) {
            c = q;
        }
    }
    if (!c && s_q_count < QUEUE_LEN) {
        c = &s_queue[(s_q_head + s_q_count++) % QUEUE_LEN];
        c->put = put;
        strlcpy(c->endpoint, endpoint, sizeof(c->endpoint));
    }
    if (c) {
        strlcpy(c->body, body, sizeof(c->body));
        c->delay_ms = (uint16_t)delay_ms;
        c->done = done;
    }
    xSemaphoreGive(s_q_lock);
    if (!c) {
        ESP_LOGW(TAG, "Command queue full, %s dropped", endpoint);
        return false;
    }
    xTaskNotifyGive(s_task);
    return true;
}

bool cam_wifi_put(const char *endpoint, const char *body)
{
    return enqueue(true, endpoint, body, 0, NULL);
}

bool cam_wifi_post(const char *endpoint, const char *body, int delay_ms, void (*done)(bool ok, const char *message))
{
    return enqueue(false, endpoint, body, delay_ms, done);
}

/* The next queued command into out; false if there is none */
static bool take(cmd_t *out)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    const bool any = s_q_count > 0;
    if (any) {
        *out = s_queue[s_q_head];
        s_q_head = (s_q_head + 1) % QUEUE_LEN;
        s_q_count--;
    }
    xSemaphoreGive(s_q_lock);
    return any;
}

static void clear_queue(void)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    s_q_count = 0;
    xSemaphoreGive(s_q_lock);
}

static bool fatal(int status);

/*
 * Investigation: a recording start the camera refused as busy. Tried again without the Tab5's live view
 * (in case it blocks recording), then after switching the API's movie mode on. The last HTTP status.
 */
static int retry_record(const char *path, const char *body)
{
    int status = 503;
    if (s_lv_started) {
        const int st = http(HTTP_METHOD_POST, "/ccapi/ver100/shooting/liveview", LV_STOP, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "Record test: live view stopped: %d %.100s", st, s_buf);
        s_lv_started = false;
        s_lv_retry_at = esp_timer_get_time() + 10 * 1000000LL;
        vTaskDelay(pdMS_TO_TICKS(500));
        status = http(HTTP_METHOD_POST, path, body, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "Record test: without live view: %d %.100s", status, s_buf);
        if (status == 200 || fatal(status)) {
            return status;
        }
    }
    const int mm = http(HTTP_METHOD_POST, "/ccapi/ver100/shooting/control/moviemode", "{\"action\":\"on\"}",
                        HTTP_TIMEOUT_MS, true);
    ESP_LOGI(TAG, "Record test: movie mode on: %d %.100s", mm, s_buf);
    if (mm == 200) {
        vTaskDelay(pdMS_TO_TICKS(500));
        status = http(HTTP_METHOD_POST, path, body, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "Record test: in movie mode: %d %.100s", status, s_buf);
    }
    return status;
}

/* Sends a command; the HTTP status */
static int send_cmd(const cmd_t *c)
{
    if (c->delay_ms) {
        vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
    }
    const char *method = c->put ? "PUT" : "POST";
    char path[80];
    int status = 0;
    if (!path_for(c->endpoint, path, sizeof(path))) {
        ESP_LOGW(TAG, "%s %s: not on this camera", method, c->endpoint);
    } else {
        status = http(c->put ? HTTP_METHOD_PUT : HTTP_METHOD_POST, path, c->body, HTTP_TIMEOUT_MS, true);
        if (status == 200) {
            ESP_LOGI(TAG, "%s %s %s", method, path, c->body);
        } else {
            ESP_LOGW(TAG, "%s %s %s: %d %.300s", method, path, c->body, status, s_buf);
        }
        if (status == 503 && strcmp(c->endpoint, "shooting/control/recbutton") == 0 && strstr(c->body, "start")) {
            status = retry_record(path, c->body);
        }
    }
    s_last_cmd_us = esp_timer_get_time();
    if (c->done) {
        /* The camera's reason, e.g. {"message":"Device busy"} */
        char message[48] = "";
        cJSON *j = status == 200 ? NULL : cJSON_Parse(s_buf);
        const cJSON *m = cJSON_GetObjectItemCaseSensitive(j, "message");
        if (cJSON_IsString(m)) {
            strlcpy(message, m->valuestring, sizeof(message));
        } else if (status > 0 && status != 200) {
            snprintf(message, sizeof(message), "error %d", status);
        } else if (status <= 0) {
            strlcpy(message, status < 0 ? "no answer" : "not on this camera", sizeof(message));
        }
        cJSON_Delete(j);
        c->done(status == 200, message);
    }
    /* A setting the camera did not take goes back to the camera's value */
    if (c->put && status > 0 && status != 200 && status != 401 && status != 403) {
        const char *last = strrchr(c->endpoint, '/');
        read_path(path, last ? last + 1 : c->endpoint, false);
    }
    return status;
}

/* ---- Link ---- */

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        xEventGroupSetBits(s_ev, EV_STARTED);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_disconnect_reason = ((const wifi_event_sta_disconnected_t *)data)->reason;
        xEventGroupClearBits(s_ev, EV_UP);
        xEventGroupSetBits(s_ev, EV_DOWN);
        /* Shown at once: the link task may be waiting for an answer */
        if (s_online) {
            s_online = false;
            cam_set_link(CAM_LINK_IDLE, "Camera Wi-Fi lost");
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ip = data;
        snprintf(s_gateway, sizeof(s_gateway), IPSTR, IP2STR(&ip->ip_info.gw));
        ESP_LOGI(TAG, "Joined, address " IPSTR ", gateway %s", IP2STR(&ip->ip_info.ip), s_gateway);
        xEventGroupSetBits(s_ev, EV_UP);
    }
}

/* Starts ESP-Hosted, the link to the ESP32-C6, and Wi-Fi on it; false (link down) on failure */
static bool radio_init(void)
{
    /* Normally run by a constructor, which the PlatformIO link drops */
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_hosted_init());
    esp_hosted_coprocessor_fwver_t ver = {0};
    for (int attempt = 1;; attempt++) {
        esp_hosted_connect_to_slave();
        if (esp_hosted_get_coprocessor_fwversion(&ver) == ESP_OK) {
            break;
        }
        if (attempt == 3) {
            ESP_LOGE(TAG, "No link to the ESP32-C6 co-processor");
            cam_set_link(CAM_LINK_DOWN, "Wi-Fi unavailable (no ESP32-C6)");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    snprintf(s_cp_version, sizeof(s_cp_version), "%" PRIu32 ".%" PRIu32 ".%" PRIu32, ver.major1, ver.minor1,
             ver.patch1);
    ESP_LOGI(TAG, "ESP32-C6 runs ESP-Hosted %s", s_cp_version);

    esp_err_t err = esp_netif_init();
    if (err == ESP_OK) {
        err = esp_event_loop_create_default();
        err = err == ESP_ERR_INVALID_STATE ? ESP_OK : err;      /* already there */
    }
    if (err == ESP_OK && !esp_netif_create_default_wifi_sta()) {
        err = ESP_FAIL;
    }
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (err == ESP_OK) {
        err = esp_wifi_init(&init);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL);
    }
    if (err == ESP_OK) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi start failed: %s", esp_err_to_name(err));
        cam_set_link(CAM_LINK_DOWN, "Wi-Fi start failed");
        return false;
    }
    xEventGroupWaitBits(s_ev, EV_STARTED, pdFALSE, pdFALSE, pdMS_TO_TICKS(5000));
    /* No power saving: it delays every request by up to a beacon interval */
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE));
    return true;
}

/* ---- The camera's network ---- */

#define NVS_KEY_SSID        "ssid"
#define NVS_KEY_PASS        "pass"

/* Guarded by s_q_lock */
static char s_ssid[33], s_pass[65];         /* the network joined */
static cam_net_t s_nets[CAM_NETS_MAX];      /* the last search */
static int s_nets_n;
static volatile bool s_scan_wanted, s_scanning;
static volatile bool s_network_changed;     /* a network was chosen on the Tab5 and is not joined yet */

/* The network chosen on the Tab5 (NVS), else menuconfig's */
static void load_network(void)
{
    char ssid[sizeof(s_ssid)] = "", pass[sizeof(s_pass)] = "";
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t n = sizeof(ssid);
        if (nvs_get_str(h, NVS_KEY_SSID, ssid, &n) != ESP_OK) {
            ssid[0] = 0;
        }
        n = sizeof(pass);
        if (nvs_get_str(h, NVS_KEY_PASS, pass, &n) != ESP_OK) {
            pass[0] = 0;
        }
        nvs_close(h);
    }
    if (!ssid[0]) {
        strlcpy(ssid, CONFIG_CAM_WIFI_SSID, sizeof(ssid));
        strlcpy(pass, CONFIG_CAM_WIFI_PASSWORD, sizeof(pass));
    }
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    strlcpy(s_pass, pass, sizeof(s_pass));
    xSemaphoreGive(s_q_lock);
}

/* A camera's own network: Canon names them EOS... */
static bool camera_network(const char *ssid)
{
    return strncmp(ssid, "EOS", 3) == 0 || strstr(ssid, "Canon") != NULL;
}

/* One network before another in the list: cameras first, then the stronger */
static bool net_before(const cam_net_t *a, const cam_net_t *b)
{
    return a->camera != b->camera ? a->camera : a->rssi > b->rssi;
}

/* Searches for networks (a few seconds) and keeps those with a name, once each */
static void scan_networks(void)
{
    s_scan_wanted = false;
    const wifi_scan_config_t cfg = {0};
    uint16_t n = 32;
    wifi_ap_record_t *recs = heap_caps_malloc(sizeof(*recs) * n, MALLOC_CAP_SPIRAM);
    esp_err_t err = recs ? esp_wifi_scan_start(&cfg, true) : ESP_ERR_NO_MEM;
    if (err == ESP_OK) {
        err = esp_wifi_scan_get_ap_records(&n, recs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Wi-Fi search failed: %s", esp_err_to_name(err));
        n = 0;
    }
    cam_net_t nets[CAM_NETS_MAX];
    int k = 0;
    for (int i = 0; i < n; i++) {
        const char *ssid = (const char *)recs[i].ssid;
        int j = 0;
        while (j < k && strcmp(nets[j].ssid, ssid) != 0) {
            j++;
        }
        if (!ssid[0] || j == CAM_NETS_MAX) {
            continue;
        }
        if (j == k) {
            strlcpy(nets[k].ssid, ssid, sizeof(nets[k].ssid));
            nets[k].rssi = recs[i].rssi;
            nets[k].secured = recs[i].authmode != WIFI_AUTH_OPEN;
            nets[k].camera = camera_network(ssid);
            k++;
        } else if (recs[i].rssi > nets[j].rssi) {
            nets[j].rssi = recs[i].rssi;
        }
    }
    free(recs);
    for (int i = 1; i < k; i++) {
        for (int j = i; j > 0 && net_before(&nets[j], &nets[j - 1]); j--) {
            const cam_net_t t = nets[j];
            nets[j] = nets[j - 1];
            nets[j - 1] = t;
        }
    }
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    memcpy(s_nets, nets, sizeof(nets[0]) * k);
    s_nets_n = k;
    s_scanning = false;
    xSemaphoreGive(s_q_lock);
    ESP_LOGI(TAG, "Wi-Fi search: %d networks", k);
    cam_raise(CAM_CH_NETWORKS);
}

/* Status for the user, with the setup step it points to, then a pause of ms before the next attempt: cut short
   by a network or a login set on the Tab5, with searches for networks meanwhile */
static void retry_later(cam_step_t step, const char *status, int ms)
{
    cam_set_link_problem(step, status);
    const int64_t until = esp_timer_get_time() + ms * 1000LL;
    for (int64_t now = esp_timer_get_time(); now < until && !s_network_changed && !s_login_changed;
         now = esp_timer_get_time()) {
        if (s_scan_wanted) {
            scan_networks();
            continue;
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((until - now) / 1000 + 1));
    }
}

/* After the camera refused the Tab5 (401, 403) or was lost: tells the user and waits before trying again */
static void end_link(int status)
{
    if (status == 401) {
        retry_later(CAM_STEP_LOGIN,
                    s_user[0] ? "Camera API login refused" : "Camera API needs a login: Settings, REMOTE",
                    REFUSED_RETRY_MS);
    } else if (status == 403) {
        retry_later(CAM_STEP_LOGIN, "Camera refuses the Tab5 (403)", REFUSED_RETRY_MS);
    } else {
        retry_later(CAM_STEP_CAMERA, "Camera disconnected", RETRY_DELAY_MS);
    }
}

/* Joins the camera's network; false (after a pause) if that failed */
static bool join(void)
{
    wifi_config_t wc = {0};
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    strlcpy((char *)wc.sta.ssid, s_ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, s_pass, sizeof(wc.sta.password));
    xSemaphoreGive(s_q_lock);
    s_network_changed = false;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &wc));
    char status[48];
    snprintf(status, sizeof(status), "Joining %s", (const char *)wc.sta.ssid);
    cam_set_link(CAM_LINK_SCANNING, status);
    xEventGroupClearBits(s_ev, EV_UP | EV_DOWN);
    const esp_err_t err = esp_wifi_connect();
    const EventBits_t bits = err != ESP_OK ? 0 :
                             xEventGroupWaitBits(s_ev, EV_UP | EV_DOWN, pdFALSE, pdFALSE, pdMS_TO_TICKS(JOIN_TIMEOUT_MS));
    if (bits & EV_UP) {
        return true;
    }
    const uint8_t reason = s_disconnect_reason;
    ESP_LOGW(TAG, "Could not join %s: %s, reason %u", (const char *)wc.sta.ssid, esp_err_to_name(err), reason);
    esp_wifi_disconnect();
    if (reason == WIFI_REASON_NO_AP_FOUND) {
        retry_later(CAM_STEP_CAMERA, "Camera Wi-Fi not found", RETRY_DELAY_MS);
    } else if (reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT || reason == WIFI_REASON_HANDSHAKE_TIMEOUT ||
               reason == WIFI_REASON_AUTH_FAIL) {
        retry_later(CAM_STEP_NETWORK, "Camera Wi-Fi: wrong password?", RETRY_DELAY_MS);
    } else {
        retry_later(CAM_STEP_NETWORK, "Could not join the camera's Wi-Fi", RETRY_DELAY_MS);
    }
    return false;
}

/*
 * Finds the camera's API at the configured address, else at the gateway or at 192.168.1.2, the camera's
 * address on its own network. Asked without the login: a camera that holds a connection of the Tab5's
 * from before its restart asks for it even here, and answering then only counts as a failed login.
 * False (after a pause) if none answers.
 */
static bool find_camera(void)
{
    cam_set_link(CAM_LINK_CONNECTING, "Looking for the camera");
    const char *hosts[] = {CONFIG_CAM_CCAPI_HOST, s_gateway, "192.168.1.2"};
    int status = -1;
    for (size_t i = 0; i < sizeof(hosts) / sizeof(hosts[0]); i++) {
        bool tried = !hosts[i][0] || strcmp(hosts[i], "0.0.0.0") == 0;
        for (size_t k = 0; k < i; k++) {
            tried |= strcmp(hosts[i], hosts[k]) == 0;
        }
        if (tried) {
            continue;
        }
        strlcpy(s_host, hosts[i], sizeof(s_host));
        status = http(HTTP_METHOD_GET, "/ccapi", NULL, HTTP_TIMEOUT_MS, false);
        ESP_LOGI(TAG, SCHEME "://%s:%d/ccapi: %d %.200s", s_host, CONFIG_CAM_CCAPI_PORT, status, s_buf);
        if (status == 200 || status == 401) {
            return true;
        }
        if (status == 403) {
            end_link(status);
            return false;
        }
    }
    char text[48];
    if (status > 0) {
        snprintf(text, sizeof(text), "Camera API answered %d", status);
    } else {
        snprintf(text, sizeof(text), "No camera API on port %d", CONFIG_CAM_CCAPI_PORT);
    }
    retry_later(CAM_STEP_CAMERA, text, RETRY_DELAY_MS);
    return false;
}

/* The camera's API still answers */
static bool reachable(void)
{
    char path[80];
    if (!ep_path(EP_DEVICE, NULL, path, sizeof(path))) {
        strlcpy(path, "/ccapi", sizeof(path));
    }
    return http(HTTP_METHOD_GET, path, NULL, CHECK_TIMEOUT_MS, true) > 0;
}

/* The link must end on this answer: the camera refuses the Tab5, or is gone */
static bool fatal(int status)
{
    return status == 401 || status == 403 || (status < 0 && !reachable());
}

/* A live view frame slot that is not with the frame handler, -1 if none */
static int lv_free_slot(void)
{
    for (int i = 0; i < LV_SLOTS; i++) {
        if (!s_lv_busy[i]) {
            return i;
        }
    }
    return -1;
}

/* Live view over Wi-Fi has a request to make now: start or stop the camera's, or fetch a frame */
static bool lv_due(void)
{
    if (esp_timer_get_time() < s_lv_retry_at || s_clip_want >= 0) {
        return false;
    }
    return s_lv_on != s_lv_started || (s_lv_started && lv_free_slot() >= 0);
}

/* Starts or stops the camera's live view as asked, or fetches a frame and hands it on. The HTTP status */
static int lv_step(void)
{
    if (s_lv_on != s_lv_started) {
        const bool on = s_lv_on;
        const int status = http(HTTP_METHOD_POST, "/ccapi/ver100/shooting/liveview", on ? LV_START : LV_STOP,
                                HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "POST shooting/liveview %s: %d %.200s", on ? LV_START : LV_STOP, status, s_buf);
        if (status == 200 || !on) {
            s_lv_started = on;
        }
        /* The camera's first frames come a moment after it starts */
        s_lv_retry_at = esp_timer_get_time() + (status == 200 ? LV_BUSY_MS : LV_RETRY_MS) * 1000LL;
        return status;
    }
    const int slot = lv_free_slot();
    char *frame = (char *)s_lv_buf[slot];
    const int64_t t0 = esp_timer_get_time();
    const int status = http_into(frame, LV_FRAME_MAX, HTTP_METHOD_GET, "/ccapi/ver100/shooting/liveview/flip", NULL,
                                 HTTP_TIMEOUT_MS, true);
    const int64_t t1 = esp_timer_get_time();
    if (status == 200) {
        s_lvs_n++;
        s_lvs_bytes += s_len;
        s_lvs_req_us += t1 - t0;
        s_lvs_hdr_us += s_t_header ? s_t_header - t0 : 0;
    }
    if (t1 - s_lvs_t0 >= 5000000) {
        if (s_lvs_n && s_lvs_t0) {
            const double secs = (t1 - s_lvs_t0) / 1e6;
            ESP_LOGI(TAG, "Live view: %.1f fps fetched, %u KB each, request %.1f ms (to the answer %.1f ms), "
                     "%.0f %% of the time in frames, %.2f MB/s", s_lvs_n / secs, (unsigned)(s_lvs_bytes / s_lvs_n / 1024),
                     s_lvs_req_us / 1000.0 / s_lvs_n, s_lvs_hdr_us / 1000.0 / s_lvs_n,
                     s_lvs_req_us / 1e4 / secs, s_lvs_bytes / 1e6 / secs);
        }
        s_lvs_t0 = t1;
        s_lvs_n = 0;
        s_lvs_bytes = 0;
        s_lvs_req_us = s_lvs_hdr_us = 0;
    }
    if (status == 200 && s_len >= LV_FRAME_MAX - 1) {
        /* Cut off at the buffer's end: the JPEG would not decode */
        ESP_LOGW(TAG, "Live view frame over %u KB: dropped", (unsigned)(LV_FRAME_MAX / 1024));
        return status;
    }
    if (status == 200 && s_len > 2 && s_lv_buf[slot][0] == 0xFF && s_lv_buf[slot][1] == 0xD8) {
        if (s_lv_frames++ == 0) {
            ESP_LOGI(TAG, "First live view frame: %u bytes", (unsigned)s_len);
        }
        s_lv_busy[slot] = true;
        if (s_frame_handler) {
            s_frame_handler(s_lv_buf[slot], s_len, slot);
        } else {
            s_lv_busy[slot] = false;
        }
        return status;
    }
    /* Busy (just started, or recording): the next frame a little later. Else the live view stopped: start it again */
    const bool busy = status == 503;
    ESP_LOGW(TAG, "Live view frame: %d %.200s", status, status == 200 ? "(no JPEG)" : frame);
    if (!busy) {
        s_lv_started = false;
    }
    s_lv_retry_at = esp_timer_get_time() + (busy ? LV_BUSY_MS : LV_RETRY_MS) * 1000LL;
    return status;
}

/*
 * Sends the queued commands and asks the camera for its changes in turn, until the network or the camera
 * is gone, the camera refuses the Tab5 or a login is set on the Tab5. The HTTP status that ended it (401,
 * 403), else -1.
 */
static int stay_connected(void)
{
    int64_t next_poll = 0, next_read = esp_timer_get_time() + REFRESH_MS * 1000LL;
    int logged = 0, errors = 0;
    while (!(xEventGroupGetBits(s_ev) & EV_DOWN) && !s_login_changed) {
        if (s_scan_wanted) {
            scan_networks();
        }
        if (s_clips_wanted) {
            const int status = list_clips();
            if (fatal(status)) {
                return status;
            }
        }
        if (s_clip_want >= 0 || s_clip_shown >= 0) {
            const int status = clip_step();
            if (fatal(status)) {
                return status;
            }
        }
        /* The live view gets its turn between commands: a long drag of the focus slider queues a drive step
           after the other, which would hold back its frames for seconds */
        const int64_t burst_end = esp_timer_get_time() + CMD_BURST_MS * 1000LL;
        cmd_t c;
        while (take(&c)) {
            const int status = send_cmd(&c);
            if (fatal(status)) {
                return status;
            }
            if (esp_timer_get_time() >= burst_end && lv_due()) {
                break;
            }
        }
        int64_t now = esp_timer_get_time();
        char path[80];
        if (now >= next_poll && ep_path(EP_POLL, "?timeout=immediately", path, sizeof(path))) {
            next_poll = now + POLL_MS * 1000LL;
            const int status = http(HTTP_METHOD_GET, path, NULL, HTTP_TIMEOUT_MS, true);
            if (status == 200) {
                errors = 0;
                if (strcmp(s_buf, "{}") != 0 && logged < POLL_LOG_MAX) {
                    ESP_LOGI(TAG, "Changes: %.400s", s_buf);
                    logged++;
                }
                cJSON *j = cJSON_Parse(s_buf);
                const cJSON *item;
                cJSON_ArrayForEach(item, j) {
                    if (!item->string) {
                        continue;
                    }
                    log_af(item->string, item);
                    if (!dispatch(item->string, item)) {
                        note_unused(item->string, item);
                    }
                }
                cJSON_Delete(j);
            } else if (fatal(status)) {
                return status;
            } else if (++errors >= POLL_ERRORS_MAX) {
                ESP_LOGW(TAG, "Polling gives %d (%.200s): reading the settings every %d ms instead", status, s_buf,
                         REFRESH_NO_POLL_MS);
                s_ep[EP_POLL].ver = 0;
            }
        }
        now = esp_timer_get_time();
        if (now >= next_read && now - s_last_cmd_us >= REFRESH_QUIET_MS * 1000LL) {
            int status = read_settings(false);
            for (size_t i = 0; i < READ_COUNT && !fatal(status); i++) {
                status = read_ep(READ[i], false);
            }
            if (fatal(status)) {
                return status;
            }
            next_read = esp_timer_get_time() + (s_ep[EP_POLL].ver ? REFRESH_MS : REFRESH_NO_POLL_MS) * 1000LL;
        }
        if (lv_due()) {
            const int status = lv_step();
            if (fatal(status)) {
                return status;
            }
            continue;       /* the next frame as soon as a slot is free */
        }
        /* Until the next poll, a command, or a live view frame slot given back */
        const int64_t wait_ms = s_ep[EP_POLL].ver ? (next_poll - esp_timer_get_time()) / 1000 : 200;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms > 10 ? wait_ms : 10));
    }
    return -1;
}

static void link_task(void *arg)
{
    if (!radio_init()) {
        vTaskDelete(NULL);
    }
    load_network();
    load_login();
    cam_raise(CAM_CH_NETWORKS);
    while (true) {
        if (s_login_changed) {
            load_login();
        }
        /* No network yet: until one is chosen on the Tab5 */
        if (!s_ssid[0]) {
            cam_set_link_problem(CAM_STEP_NETWORK, "Choose the camera Wi-Fi: Settings, REMOTE");
            while (!s_ssid[0]) {
                if (s_scan_wanted) {
                    scan_networks();
                }
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            }
        }
        if (!(xEventGroupGetBits(s_ev) & EV_UP) && !join()) {
            continue;
        }
        if (!find_camera()) {
            continue;
        }
        /* The login, if the camera has user authentication on; only then does it list its endpoints */
        const int login = http(HTTP_METHOD_GET, "/ccapi/ver100/deviceinformation", NULL, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "Login check: %d %.200s", login, s_buf);
        if (login == 401 || login == 403) {
            conn_close();
            end_link(login);
            continue;
        }
        http(HTTP_METHOD_GET, "/ccapi", NULL, HTTP_TIMEOUT_MS, true);
        ESP_LOGI(TAG, "Camera API at " SCHEME "://%s:%d/ccapi", s_host, CONFIG_CAM_CCAPI_PORT);
#if PROBE_SERVO_AF
        /* Endpoints about servo AF in the camera's list (temporary: can the Tab5 switch Movie Servo AF?) */
        for (const char *p = strstr(s_buf, "servo"); p; p = strstr(p + 1, "servo")) {
            const char *b = p, *e = p;
            while (b > s_buf && b[-1] != '"') {
                b--;
            }
            while (*e && *e != '"') {
                e++;
            }
            ESP_LOGI(TAG, "Probe: endpoint %.*s", (int)(e - b), b);
        }
#endif
        read_endpoint_list(s_buf);
        cam_set_link(CAM_LINK_CONNECTING, "Reading the camera");
        read_ep(EP_DEVICE, true);
        read_path("/ccapi/ver100/shooting/control/moviemode", "moviemode", true);
#if PROBE_SERVO_AF
        read_path("/ccapi/ver100/shooting/settings/movieservoaf", "movieservoaf", true);
#endif
        read_settings(true);
        for (size_t i = 0; i < READ_COUNT; i++) {
            read_ep(READ[i], true);
        }
        s_online = true;
        cam_set_link(CAM_LINK_CONNECTED, "Connected");

        const int status = stay_connected();

        s_online = false;
        s_lv_started = false;
        /* The clips are the camera's: gone with it, the live view back */
        s_clip_want = s_clip_shown = -1;
        xSemaphoreTake(s_q_lock, portMAX_DELAY);
        s_clip_n = 0;
        s_clips_wanted = s_clips_listing = false;
        xSemaphoreGive(s_q_lock);
        cam_raise(CAM_CH_CLIPS);
        conn_close();
        clear_queue();
        cam_reset_values();
        if (!s_login_changed) {
            end_link(status);
        }
    }
}

/* ---- Start ---- */

/* The camera's answers parse into thousands of small cJSON nodes, which would otherwise go to internal RAM */
static void *psram_malloc(size_t size)
{
    return heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void cam_wifi_start(void)
{
    /*
     * The C6 is powered through IO expander 1 (ESP-Hosted then resets it through GPIO 15). Done here, in the
     * caller's task: the BSP's expander access is not thread-safe and USB power is on the same expander.
     */
    ESP_ERROR_CHECK_WITHOUT_ABORT(bsp_feature_enable(BSP_FEATURE_WIFI, true));
    cJSON_Hooks hooks = {.malloc_fn = psram_malloc, .free_fn = free};
    cJSON_InitHooks(&hooks);
    s_buf = heap_caps_malloc(BUF_SIZE, MALLOC_CAP_SPIRAM);
    for (int i = 0; i < LV_SLOTS; i++) {
        s_lv_buf[i] = heap_caps_malloc(LV_FRAME_MAX, MALLOC_CAP_SPIRAM);
        assert(s_lv_buf[i]);
    }
    s_clip_paths = heap_caps_malloc(CAM_CLIPS_MAX * CLIP_PATH_MAX, MALLOC_CAP_SPIRAM);
    s_clips = heap_caps_calloc(CAM_CLIPS_MAX, sizeof(cam_clip_t), MALLOC_CAP_SPIRAM);
    s_clip_jpeg = heap_caps_malloc(CLIP_JPEG_MAX, MALLOC_CAP_SPIRAM);
    s_q_lock = xSemaphoreCreateMutex();
    s_ev = xEventGroupCreate();
    assert(s_buf && s_q_lock && s_ev && s_clip_paths && s_clips && s_clip_jpeg);
    xTaskCreatePinnedToCore(link_task, "cam_link", 8 * 1024, NULL, 3, &s_task, 0);
}

void cam_wifi_list_clips(void)
{
    s_clips_wanted = s_clips_listing = true;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    cam_raise(CAM_CH_CLIPS);
}

int cam_wifi_clips(cam_clip_t *out, int max, bool *listing)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    const int n = s_clip_n < max ? s_clip_n : max;
    memcpy(out, s_clips, sizeof(cam_clip_t) * n);
    *listing = s_clips_listing;
    xSemaphoreGive(s_q_lock);
    return n;
}

void cam_wifi_show_clip(int i)
{
    s_clip_want = i;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool cam_wifi_previewing(void)
{
    return s_clip_want >= 0;
}

void cam_wifi_live_view(bool on)
{
    s_lv_on = on;
    s_lv_retry_at = 0;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void cam_wifi_set_frame_handler(void (*handler)(const uint8_t *jpeg, size_t len, int slot))
{
    s_frame_handler = handler;
}

void cam_wifi_frame_done(int slot)
{
    s_lv_busy[slot] = false;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void cam_wifi_reconnect(void)
{
    esp_wifi_disconnect();
}

bool cam_wifi_online(void)
{
    return s_online;
}

int cam_wifi_queued(const char *endpoint)
{
    int n = 0;
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    for (int i = 0; i < s_q_count; i++) {
        n += strcmp(s_queue[(s_q_head + i) % QUEUE_LEN].endpoint, endpoint) == 0;
    }
    xSemaphoreGive(s_q_lock);
    return n;
}

void cam_wifi_scan(void)
{
    s_scanning = s_scan_wanted = true;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    cam_raise(CAM_CH_NETWORKS);
}

int cam_wifi_networks(cam_net_t *out, int max, bool *scanning)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    const int n = s_nets_n < max ? s_nets_n : max;
    memcpy(out, s_nets, sizeof(s_nets[0]) * n);
    *scanning = s_scanning;
    xSemaphoreGive(s_q_lock);
    return n;
}

void cam_wifi_set_network(const char *ssid, const char *password)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    strlcpy(s_pass, password ? password : "", sizeof(s_pass));
    xSemaphoreGive(s_q_lock);
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, NVS_KEY_SSID, ssid);
        nvs_set_str(h, NVS_KEY_PASS, password ? password : "");
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Network chosen: %s", ssid);
    /* Leaves the network in use; the link task joins the new one */
    s_network_changed = true;
    esp_wifi_disconnect();
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    cam_raise(CAM_CH_NETWORKS);
}

void cam_wifi_ssid(char *out, size_t size)
{
    xSemaphoreTake(s_q_lock, portMAX_DELAY);
    strlcpy(out, s_ssid, size);
    xSemaphoreGive(s_q_lock);
}

void cam_wifi_set_login(const char *user, const char *password)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, NVS_KEY_API_USER, user ? user : "");
        nvs_set_str(h, NVS_KEY_API_PASS, password ? password : "");
        nvs_commit(h);
        nvs_close(h);
    }
    /* The link task takes it from NVS and logs in again */
    s_login_changed = true;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    cam_raise(CAM_CH_NETWORKS);
}

void cam_wifi_api_user(char *out, size_t size)
{
    if (!stored_login(out, size, NULL, 0)) {
        strlcpy(out, CONFIG_CAM_CCAPI_USER, size);
    }
}

const char *cam_wifi_cp_version(void)
{
    return s_cp_version;
}
