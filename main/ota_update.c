#include "ota_update.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_http_server.h"
#include "can_rx.h"
#include "espnow_link.h"
#include "link_pair.h"
#include "ota_source.h"

static const char *TAG = "OTA";

/* ---- why this shape -----------------------------------------------------
 *
 * The dash has no internet in the car and no customer will set up an APN, so
 * the update path is the dash's OWN access point: join "freestar-dash" and
 * open http://192.168.4.1/ . No cloud, no GitHub, no certificates, no WiFi
 * credentials to provision, and it works in a driveway with no signal.
 *
 * The reference implementation under ota_work/ pulled a manifest + asset from
 * raw.githubusercontent.com with skip_cert_common_name_check = true and a
 * CRC32 as the only integrity check. That is both unreachable in the field
 * and weaker than what the bootloader already does for free, so none of it is
 * reused here.
 *
 * Integrity: esp_ota_end() runs the same image validation the bootloader
 * does (magic, chip id, checksum) before a single byte is installed, and
 * CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE means a build that dies before main.c
 * calls esp_ota_mark_app_valid_cancel_rollback() is reverted automatically.
 *
 * Safety: the whole page refuses to write while the engine turns or the car
 * moves, and the gate is re-checked on every chunk - a pull that starts
 * mid-upload aborts the transfer instead of stalling the car's dashboard
 * while it erases flash.
 *
 * Authenticity is NOT provided. Someone who joins the AP can upload their own
 * firmware. That is what secure boot + signed images are for and neither is
 * enabled on this board; the AP password and the parked gate are the boundary
 * and the README says so.
 */

#define OTA_CHUNK        4096
#define OTA_MIN_IMAGE    (64 * 1024)
#define OTA_TIMEOUT_RETRY 20

/* MUST live in internal RAM. esp_ota_write() is called with the flash cache
 * disabled, so a source buffer in PSRAM cannot be read while it runs. */
static uint8_t s_buf[OTA_CHUNK];
static volatile bool s_busy = false;

/* Embedded by EMBED_FILES in main/CMakeLists.txt. */
extern const uint8_t ota_page_html_start[] asm("_binary_ota_page_html_start");
extern const uint8_t ota_page_html_end[]   asm("_binary_ota_page_html_end");

static const char *running_slot(void)
{
    const esp_partition_t *p = esp_ota_get_running_partition();
    return p ? p->label : "?";
}

/* Engine running or wheels turning -> no flash writes. rpm >= 100 is above
 * cranking speed only when the engine is actually running; a key-on, engine-
 * off car reads 0 and stays updateable. */
static bool vehicle_busy(uint16_t *rpm_out, int32_t *mph_out)
{
    const dash_data_t *d = can_rx_get_data();
    uint16_t rpm = 0;
    int32_t mph = 0;
    if (d) {
        rpm = d->rpm;
        /* 255 = the box has never reported a speed sample; treat as unknown,
         * not as 255 mph. */
        if (d->speedMph != 255) mph = d->speedMph;
        if (d->mph10 > mph * 10) mph = d->mph10 / 10;
    }
    if (rpm_out) *rpm_out = rpm;
    if (mph_out) *mph_out = mph;
    return (rpm >= 100) || (mph > 0);
}

static void send_text(httpd_req_t *req, const char *status, const char *body)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, body);
}

static esp_err_t h_page(httpd_req_t *req)
{
    size_t len = (size_t)(ota_page_html_end - ota_page_html_start);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)ota_page_html_start, len);
}

static esp_err_t h_status(httpd_req_t *req)
{
    uint16_t rpm = 0;
    int32_t mph = 0;
    bool busy = vehicle_busy(&rpm, &mph);
    char json[224];
    snprintf(json, sizeof(json),
             "{\"fw\":\"%s\",\"slot\":\"%s\",\"rpm\":%u,\"mph\":%ld,"
             "\"ready\":%s,\"busy\":%s}",
             esp_app_get_description()->version, running_slot(),
             (unsigned)rpm, (long)mph,
             busy ? "false" : "true", s_busy ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

/* Column-0 handler: streams the raw image body straight into the idle slot. */
static esp_err_t h_upload(httpd_req_t *req)
{
    if (s_busy) {
        send_text(req, "409 Conflict", "another upload is in progress");
        return ESP_OK;
    }

    uint16_t rpm = 0;
    int32_t mph = 0;
    if (vehicle_busy(&rpm, &mph)) {
        ESP_LOGW(TAG, "refused: rpm=%u mph=%ld", (unsigned)rpm, (long)mph);
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        send_text(req, "500 Internal Server Error", "no idle OTA slot in this build");
        return ESP_OK;
    }

    size_t total = req->content_len;
    if (total != 0 && (total < OTA_MIN_IMAGE || total > part->size)) {
        ESP_LOGW(TAG, "bad size %u (slot %u)", (unsigned)total, (unsigned)part->size);
        send_text(req, "400 Bad Request", "image size out of range for the OTA slot");
        return ESP_OK;
    }

    s_busy = true;
    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(part, OTA_SIZE_UNKNOWN, &handle);
    if (err != ESP_OK) {
        s_busy = false;
        ESP_LOGE(TAG, "esp_ota_begin rc=%d", err);
        send_text(req, "500 Internal Server Error", "cannot erase the idle slot");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "upload -> %s (%u bytes declared)", part->label, (unsigned)total);

    size_t written = 0;
    int timeouts = 0;
    const char *fail = NULL;
    for (;;) {
        int r = httpd_req_recv(req, (char *)s_buf, sizeof(s_buf));
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            if (++timeouts > OTA_TIMEOUT_RETRY) { fail = "receive timeout"; break; }
            continue;
        }
        if (r < 0) { fail = "receive error"; break; }
        if (r == 0) break;   /* end of body */
        timeouts = 0;

        /* Re-checked every chunk: a customer who starts the engine (or drives
         * off) during an upload gets the update aborted, not a stalled
         * dashboard and a half-written slot. */
        if (vehicle_busy(&rpm, &mph)) {
            ESP_LOGW(TAG, "abort at %u B: rpm=%u mph=%ld",
                     (unsigned)written, (unsigned)rpm, (long)mph);
            fail = "aborted: engine running or car moving";
            break;
        }
        if (total != 0 && written + (size_t)r > total) { fail = "body longer than declared"; break; }

        err = esp_ota_write(handle, s_buf, (size_t)r);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write rc=%d at %u", err, (unsigned)written);
            fail = "flash write failed";
            break;
        }
        written += (size_t)r;
        if ((written % (256 * 1024)) < OTA_CHUNK) {
            ESP_LOGI(TAG, "%u KB written", (unsigned)(written / 1024));
        }
    }

    if (!fail && written < OTA_MIN_IMAGE) fail = "image too small";
    if (!fail && total != 0 && written != total) fail = "short body";

    if (fail) {
        esp_ota_abort(handle);
        s_busy = false;
        ESP_LOGE(TAG, "upload failed: %s", fail);
        send_text(req, "400 Bad Request", fail);
        return ESP_OK;
    }

    /* The only integrity check that matters: same validation the bootloader
     * applies (magic, chip id, checksum, app descriptor). */
    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        s_busy = false;
        ESP_LOGE(TAG, "esp_ota_end rc=%d - image rejected", err);
        send_text(req, "400 Bad Request", "image rejected (not a valid app for this chip)");
        return ESP_OK;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        s_busy = false;
        ESP_LOGE(TAG, "set_boot_partition rc=%d", err);
        send_text(req, "500 Internal Server Error", "cannot select the new slot");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "OK: %u bytes into %s - rebooting", (unsigned)written, part->label);
    send_text(req, "200 OK", "ok: image installed, dash rebooting");
    xTaskCreate(restart_task, "ota_restart", 2048, NULL, 3, NULL);
    return ESP_OK;
}

/* ---- /config: AP password change ---------------------------------------
 * Deliberately the only settable thing on this page. Everything else lives in
 * NVS written by the UI; adding a general key/value endpoint here would
 * hand anyone on the AP the ability to rewrite the dash's config. */

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(char *s)
{
    char *o = s;
    for (char *i = s; *i; i++) {
        if (*i == '%' && hexval(i[1]) >= 0 && hexval(i[2]) >= 0) {
            *o++ = (char)((hexval(i[1]) << 4) | hexval(i[2]));
            i += 2;
        } else if (*i == '+') {
            *o++ = ' ';
        } else {
            *o++ = *i;
        }
    }
    *o = '\0';
}

static esp_err_t h_config(httpd_req_t *req)
{
    char body[128];
    int n = httpd_req_recv(req, body, sizeof(body) - 1);
    if (n <= 0) {
        send_text(req, "400 Bad Request", "empty request");
        return ESP_OK;
    }
    body[n] = '\0';

    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }

    if (strncmp(body, "pass=", 5) != 0) {
        send_text(req, "400 Bad Request", "expected pass=<value>");
        return ESP_OK;
    }
    url_decode(body + 5);
    if (espnow_link_set_ap_pass(body + 5) != ESP_OK) {
        send_text(req, "400 Bad Request", "password must be 8-63 characters");
        return ESP_OK;
    }
    send_text(req, "200 OK", "password changed - reconnect with the new one");
    return ESP_OK;
}

/* ---- /pair*: ESP-NOW pairing -------------------------------------------
 *
 * Wire protocol and the exact weakness of the key handover:
 * how_to_md_files/espnow_pairing_protocol.md
 *
 * The page is the whole point: a customer opens a 120 s window, the boxes that
 * answer are listed with their MACs, and one tap adopts the one they want. No
 * typing, nothing to read off a serial console. A box is NEVER adopted without
 * that tap, which is what stops a stranger's box pairing itself.
 *
 * Gated on the same parked condition as the updater: pairing rewrites the
 * control link, and doing that mid-drive would drop the iobox (fan, IAC, gas).
 */

static bool body_read(httpd_req_t *req, char *buf, size_t cap)
{
    int n = httpd_req_recv(req, buf, cap - 1);
    if (n <= 0) { buf[0] = '\0'; return false; }
    buf[n] = '\0';
    return true;
}

static bool kv_get(const char *body, const char *key, char *out, size_t cap)
{
    size_t kl = strlen(key);
    const char *p = body;
    while (p && *p) {
        if (strncmp(p, key, kl) == 0 && p[kl] == '=') {
            const char *v = p + kl + 1;
            const char *e = strchr(v, '&');
            size_t n = e ? (size_t)(e - v) : strlen(v);
            if (n >= cap) n = cap - 1;
            memcpy(out, v, n);
            out[n] = '\0';
            url_decode(out);
            return true;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
    return false;
}

static bool mac_parse(const char *s, uint8_t mac[6])
{
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x",
               &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
    for (int i = 0; i < 6; i++) {
        if (v[i] > 0xFF) return false;
        mac[i] = (uint8_t)v[i];
    }
    return true;
}

static esp_err_t h_pair(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, link_pair_json());
}

static esp_err_t h_pair_start(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }
    char body[64];
    char v[16];
    uint32_t mask = LINK_ROLE_MASK_IOBOX | LINK_ROLE_MASK_PDB | LINK_ROLE_MASK_BRIDGE;
    if (body_read(req, body, sizeof(body)) && kv_get(body, "roles", v, sizeof(v))) {
        unsigned m = 0;
        if (sscanf(v, "%x", &m) == 1) mask = m & 0x07u;
    }
    if (link_pair_start(mask) != ESP_OK) {
        send_text(req, "400 Bad Request", "no role selected");
        return ESP_OK;
    }
    send_text(req, "200 OK", "window open for 120 s");
    return ESP_OK;
}

static esp_err_t h_pair_accept(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }
    char body[64];
    char v[24];
    if (!body_read(req, body, sizeof(body)) ||
        !kv_get(body, "role", v, sizeof(v)) || !kv_get(body, "mac", v, sizeof(v))) {
        send_text(req, "400 Bad Request", "expected role=<n>&mac=<aa:bb:..>");
        return ESP_OK;
    }

    /* role and mac arrive in one query string; re-read the role because v now
     * holds the MAC. */
    int role = -1;
    {
        char r[8];
        if (kv_get(body, "role", r, sizeof(r))) role = atoi(r);
    }
    uint8_t mac[6];
    if (role < 0 || role >= LINK_ROLE_COUNT || !mac_parse(v, mac)) {
        send_text(req, "400 Bad Request", "bad role or MAC");
        return ESP_OK;
    }

    esp_err_t err = link_pair_accept((link_role_t)role, mac);
    if (err == ESP_ERR_NOT_FOUND) {
        send_text(req, "404 Not Found", "that device did not answer in this window");
        return ESP_OK;
    }
    if (err == ESP_ERR_INVALID_STATE) {
        send_text(req, "409 Conflict", "no pairing window is open");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        send_text(req, "500 Internal Server Error", "key send failed");
        return ESP_OK;
    }
    send_text(req, "200 OK", "key sent - waiting for the box to confirm");
    return ESP_OK;
}

static esp_err_t h_pair_forget(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }
    char body[32];
    char v[8];
    if (!body_read(req, body, sizeof(body)) || !kv_get(body, "role", v, sizeof(v))) {
        send_text(req, "400 Bad Request", "expected role=<n>");
        return ESP_OK;
    }
    int role = atoi(v);
    if (role < 0 || role >= LINK_ROLE_COUNT) {
        send_text(req, "400 Bad Request", "bad role");
        return ESP_OK;
    }
    link_pair_forget((link_role_t)role);
    send_text(req, "200 OK", "forgotten");
    return ESP_OK;
}

/* ---- /net + /git: updates from GitHub Releases -------------------------
 *
 * The local upload above stays first-class: it is the only path that works in
 * a car with no signal. What follows is the distribution channel - a customer
 * does not have to be handed a .bin file.
 *
 * Both entry points are gated on the same parked condition as the upload. The
 * WiFi credentials are two named keys, not a generic key/value store, for the
 * same reason /config only accepts the AP password.
 */

static void json_escape(char *dst, size_t cap, const char *src)
{
    size_t o = 0;
    for (size_t i = 0; src && src[i]; i++) {
        unsigned char c = (unsigned char)src[i];
        if (c == '"' || c == '\\') {
            if (o + 2 >= cap) break;
            dst[o++] = '\\';
            dst[o++] = (char)c;
        } else if (c >= 0x20) {
            if (o + 1 >= cap) break;
            dst[o++] = (char)c;
        }
    }
    dst[o] = '\0';
}

static int japp(char *buf, size_t cap, int n, const char *fmt, ...)
{
    if (n < 0 || (size_t)n + 1 >= cap) return (int)cap - 1;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + n, cap - (size_t)n, fmt, ap);
    va_end(ap);
    if (w < 0) return n;
    if ((size_t)n + (size_t)w >= cap) return (int)cap - 1;
    return n + w;
}

static const char *stage_name(ota_stage_t s)
{
    switch (s) {
    case OTA_ST_IDLE:     return "idle";
    case OTA_ST_JOIN:     return "join";
    case OTA_ST_MANIFEST: return "manifest";
    case OTA_ST_DOWNLOAD: return "download";
    case OTA_ST_VERIFY:   return "verify";
    case OTA_ST_FLASH:    return "flash";
    case OTA_ST_OK:       return "ok";
    case OTA_ST_FAIL:     return "fail";
    default:              return "?";
    }
}

static esp_err_t h_net(httpd_req_t *req)
{
    char ssid[40], safe[80], json[160];
    ota_net_ssid(ssid, sizeof(ssid));
    json_escape(safe, sizeof(safe), ssid);
    snprintf(json, sizeof(json), "{\"configured\":%s,\"ssid\":\"%s\"}",
             ota_net_configured() ? "true" : "false", safe);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t h_net_set(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }

    char body[192], ssid[40], pass[80], v[8];
    if (!body_read(req, body, sizeof(body))) {
        send_text(req, "400 Bad Request", "empty request");
        return ESP_OK;
    }

    if (kv_get(body, "clear", v, sizeof(v)) && v[0] == '1') {
        if (ota_net_clear() != ESP_OK) {
            send_text(req, "500 Internal Server Error", "cannot erase the credentials");
            return ESP_OK;
        }
        send_text(req, "200 OK", "network cleared - updates by air are unavailable");
        return ESP_OK;
    }

    if (!kv_get(body, "ssid", ssid, sizeof(ssid)) || ssid[0] == '\0') {
        send_text(req, "400 Bad Request", "expected ssid=<name>&pass=<password>");
        return ESP_OK;
    }
    if (!kv_get(body, "pass", pass, sizeof(pass))) pass[0] = '\0';

    esp_err_t err = ota_net_set(ssid, pass);
    if (err == ESP_ERR_INVALID_ARG) {
        send_text(req, "400 Bad Request", "SSID 1-32 chars, password up to 64");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        send_text(req, "500 Internal Server Error", "cannot save the network");
        return ESP_OK;
    }
    send_text(req, "200 OK", "network saved");
    return ESP_OK;
}

static esp_err_t h_git(httpd_req_t *req)
{
    ota_status_t st;
    ota_git_status(&st);
    const ota_manifest_t *m = ota_git_manifest();

    char ssid[40], safeSsid[80];
    ota_net_ssid(ssid, sizeof(ssid));
    json_escape(safeSsid, sizeof(safeSsid), ssid);
    /* Both of these come from outside this file (a fetched manifest tag and a
     * status message built from it). Escape before they go into JSON: an
     * unescaped quote would make the whole document unparseable and the page
     * would report the dash as offline. */
    char safeTag[80], safeMsg[100];
    json_escape(safeTag, sizeof(safeTag), m ? m->tag : "");
    json_escape(safeMsg, sizeof(safeMsg), st.msg);

    /* httpd is a single task, so a static buffer is safe here and keeps 1.6 KB
     * off a 6 KB stack. */
    static char json[1600];
    int n = japp(json, sizeof(json), 0,
                 "{\"configured\":%s,\"ssid\":\"%s\",\"busy\":%s,"
                 "\"stage\":\"%s\",\"msg\":\"%s\",\"done\":%u,\"total\":%u,"
                 "\"img\":\"%s\",\"update\":%s,\"newver\":\"%s\","
                 "\"running\":\"%s\",\"tag\":\"%s\",\"images\":[",
                 ota_net_configured() ? "true" : "false", safeSsid,
                 st.busy ? "true" : "false", stage_name(st.stage), safeMsg,
                 (unsigned)st.done, (unsigned)st.total, ota_img_name(st.img),
                 st.update_available ? "true" : "false", st.newver,
                 ota_running_version(OTA_IMG_DASH), safeTag);

    for (int i = 0; i < OTA_IMG_COUNT; i++) {
        const ota_asset_t *a = m ? &m->img[i] : NULL;
        n = japp(json, sizeof(json), n,
                 "%s{\"name\":\"%s\",\"ver\":\"%s\",\"size\":%u,\"present\":%s}",
                 i ? "," : "", ota_img_name(i),
                 (a && a->present) ? a->version : "",
                 a ? (unsigned)a->size : 0u,
                 (a && a->present) ? "true" : "false");
    }
    japp(json, sizeof(json), n, "]}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t h_git_check(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }
    esp_err_t err = ota_git_check();
    if (err == ESP_ERR_INVALID_STATE) {
        send_text(req, "409 Conflict", "busy, or no WiFi network configured");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        send_text(req, "500 Internal Server Error", "cannot start the check");
        return ESP_OK;
    }
    send_text(req, "200 OK", "checking - this page drops out for a few seconds");
    return ESP_OK;
}

static esp_err_t h_git_install(httpd_req_t *req)
{
    if (vehicle_busy(NULL, NULL)) {
        send_text(req, "409 Conflict", "refused: engine running or car moving");
        return ESP_OK;
    }

    char body[96], v[64];
    uint32_t mask = 0;
    if (body_read(req, body, sizeof(body)) && kv_get(body, "images", v, sizeof(v))) {
        char *save = NULL;
        for (char *t = strtok_r(v, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
            if (strcmp(t, "all") == 0) { mask = (1u << OTA_IMG_COUNT) - 1u; break; }
            for (int i = 0; i < OTA_IMG_COUNT; i++) {
                if (strcmp(t, ota_img_name(i)) == 0) mask |= OTA_IMG_MASK(i);
            }
        }
    }
    if (mask == 0) mask = OTA_IMG_MASK(OTA_IMG_DASH);

    esp_err_t err = ota_git_install(mask);
    if (err == ESP_ERR_INVALID_STATE) {
        send_text(req, "409 Conflict", "busy, or no WiFi network configured");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        send_text(req, "500 Internal Server Error", "cannot start the update");
        return ESP_OK;
    }
    send_text(req, "200 OK", "update started - the AP drops while it downloads");
    return ESP_OK;
}

esp_err_t ota_update_init(void)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        ESP_LOGW(TAG, "no idle OTA slot (old partition table) - update page disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (ota_git_init() != ESP_OK) {
        ESP_LOGW(TAG, "OTA source init failed - GitHub path unavailable");
    }

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.lru_purge_enable = true;
    /* Default is 8; we register 13 (page, status, update, config, 5 pair,
     * 2 net, 3 git). */
    cfg.max_uri_handlers = 16;
    /* Default priority/stack (internal RAM) is REQUIRED: esp_ota_write() runs
     * with the flash cache off and asserts if the calling task's stack is in
     * PSRAM. */
    cfg.stack_size = 6144;

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start rc=%d", err);
        return err;
    }

    httpd_uri_t page   = { .uri = "/",       .method = HTTP_GET,  .handler = h_page };
    httpd_uri_t status = { .uri = "/status", .method = HTTP_GET,  .handler = h_status };
    httpd_uri_t upload = { .uri = "/update", .method = HTTP_POST, .handler = h_upload };
    httpd_uri_t config = { .uri = "/config", .method = HTTP_POST, .handler = h_config };
    httpd_uri_t plist  = { .uri = "/pair",         .method = HTTP_GET,  .handler = h_pair };
    httpd_uri_t pstart = { .uri = "/pair/start",   .method = HTTP_POST, .handler = h_pair_start };
    httpd_uri_t paccept= { .uri = "/pair/accept",  .method = HTTP_POST, .handler = h_pair_accept };
    httpd_uri_t pforget= { .uri = "/pair/forget",  .method = HTTP_POST, .handler = h_pair_forget };
    httpd_uri_t netget = { .uri = "/net",         .method = HTTP_GET,  .handler = h_net };
    httpd_uri_t netset = { .uri = "/net",         .method = HTTP_POST, .handler = h_net_set };
    httpd_uri_t git    = { .uri = "/git",         .method = HTTP_GET,  .handler = h_git };
    httpd_uri_t gitck  = { .uri = "/git/check",   .method = HTTP_POST, .handler = h_git_check };
    httpd_uri_t gitin  = { .uri = "/git/install", .method = HTTP_POST, .handler = h_git_install };
    httpd_register_uri_handler(server, &page);
    httpd_register_uri_handler(server, &status);
    httpd_register_uri_handler(server, &upload);
    httpd_register_uri_handler(server, &config);
    httpd_register_uri_handler(server, &plist);
    httpd_register_uri_handler(server, &pstart);
    httpd_register_uri_handler(server, &paccept);
    httpd_register_uri_handler(server, &pforget);
    httpd_register_uri_handler(server, &netget);
    httpd_register_uri_handler(server, &netset);
    httpd_register_uri_handler(server, &git);
    httpd_register_uri_handler(server, &gitck);
    httpd_register_uri_handler(server, &gitin);

    ESP_LOGI(TAG, "update page on http://192.168.4.1/  (AP \"%s\", idle slot %s)",
             espnow_link_ap_ssid(), part->label);
    return ESP_OK;
}
