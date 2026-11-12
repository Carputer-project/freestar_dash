#include "ota_source.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "nvs.h"

#include "mbedtls/sha256.h"
#include "cJSON.h"

#include "can_rx.h"
#include "espnow_link.h"
#include "link_pair.h"
#include "ota_relay.h"

static const char *TAG = "OTA-GIT";

/* ---- why this file exists ------------------------------------------------
 *
 * Updates are distributed from GitHub Releases, not from a file the customer
 * happens to have. The dash fetches a small manifest over TLS, compares the
 * version it is running, downloads the assets it names, verifies size + SHA-256
 * and only then writes flash.
 *
 * NOTHING about a particular network is compiled in. This firmware is sold to
 * other people's cars; a baked SSID or password is wrong for every buyer but
 * one, and "join my home WiFi" is not a product. The credentials live in NVS
 * namespace "net" and are provisioned once per unit from the page.
 *
 * The self-hosted AP page (ota_update.c) stays as the fallback for a car with
 * no internet at all - same image, same bootloader validation.
 *
 * Deliberately NOT carried over from ota_work/:
 *   - baked "Frezzlink" / password
 *   - skip_cert_common_name_check = true
 *   - CRC32 as the only integrity check (a CRC cannot tell a truncated file
 *     from a tampered one; SHA-256 from the manifest, plus the bootloader's
 *     own image validation, is the real gate)
 */

#define NET_NS              "net"
#define NET_K_SSID          "ssid"
#define NET_K_PASS          "pass"
#define NET_K_URL           "url"

/* Read path for the release manifest. This is the PRODUCT's release channel,
 * not a personal network: raw.githubusercontent.com is in the certificate
 * bundle, so the chain is validated properly. */
#define MANIFEST_URL_DEF \
    "https://raw.githubusercontent.com/Carputer-project/freestar_dash/main/ota/manifest.json"

#define JOIN_TIMEOUT_MS     20000
#define HTTP_TIMEOUT_MS     20000
#define OTA_TASK_STACK      10240
#define OTA_TASK_PRIO       5
#define OTA_CHUNK           4096
#define OTA_MIN_IMAGE       (64 * 1024)
#define MAN_BUF_SZ          4096
#define RESTART_DELAY_MS    1500
#define HTTP_REPLY_DELAY_MS 1200   /* let the /git POST response reach the phone
                                    * before the AP goes down under it */

/* ---- state -------------------------------------------------------------- */

static SemaphoreHandle_t s_mtx;
static ota_status_t      s_st;
static volatile bool     s_busy;

static ota_manifest_t s_man;
static bool           s_manValid;

static uint8_t *s_img[OTA_IMG_COUNT];
static size_t   s_imgLen[OTA_IMG_COUNT];

static EventGroupHandle_t s_ev;
#define EV_IP    BIT0
#define EV_FAIL  BIT1

/* Internal RAM on purpose: esp_ota_write() runs with the flash cache off and
 * must never read a PSRAM source. The copy below happens with the cache on, so
 * the PSRAM image itself is safe. */
static uint8_t s_ioBuf[OTA_CHUNK];
static char    s_manBuf[MAN_BUF_SZ];

/* ---- names / versions --------------------------------------------------- */

const char *ota_img_name(int idx)
{
    switch (idx) {
    case OTA_IMG_DASH:   return "dash";
    case OTA_IMG_IOBOX:  return "iobox";
    case OTA_IMG_PDB:    return "pdb";
    case OTA_IMG_BRIDGE: return "bridge";
    default:             return "?";
    }
}

const char *ota_running_version(int idx)
{
    /* Only the dash knows its own version. A box's version is not carried on
     * the link (the 0xB0 status frame has no field for it), so a box update is
     * gated by the operator pressing install, not by a comparison here. */
    if (idx != OTA_IMG_DASH) return "";
    return esp_app_get_description()->version;
}

/* ---- network provisioning ----------------------------------------------- */

esp_err_t ota_net_clear(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NET_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    nvs_erase_key(h, NET_K_SSID);
    nvs_erase_key(h, NET_K_PASS);
    nvs_erase_key(h, NET_K_URL);
    err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) ESP_LOGI(TAG, "network credentials erased");
    return err;
}

esp_err_t ota_net_set(const char *ssid, const char *pass)
{
    if (!ssid || !pass) return ESP_ERR_INVALID_ARG;
    size_t sl = strlen(ssid), pl = strlen(pass);
    if (sl == 0 || sl > 32) return ESP_ERR_INVALID_ARG;
    if (pl > 64) return ESP_ERR_INVALID_ARG;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NET_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, NET_K_SSID, ssid);
    if (err == ESP_OK) err = nvs_set_str(h, NET_K_PASS, pass);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) ESP_LOGI(TAG, "network provisioned: \"%s\"", ssid);
    return err;
}

static esp_err_t net_load(char *ssid, size_t scap, char *pass, size_t pcap)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NET_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;

    size_t len = scap;
    err = nvs_get_str(h, NET_K_SSID, ssid, &len);
    if (err == ESP_OK) {
        len = pcap;
        err = nvs_get_str(h, NET_K_PASS, pass, &len);
    }
    nvs_close(h);
    if (err != ESP_OK) return err;
    if (ssid[0] == '\0') return ESP_ERR_NOT_FOUND;
    return ESP_OK;
}

bool ota_net_configured(void)
{
    char ssid[33], pass[65];
    return net_load(ssid, sizeof(ssid), pass, sizeof(pass)) == ESP_OK;
}

esp_err_t ota_net_ssid(char *out, size_t cap)
{
    char ssid[33], pass[65];
    if (!out || cap == 0) return ESP_ERR_INVALID_ARG;
    if (net_load(ssid, sizeof(ssid), pass, sizeof(pass)) != ESP_OK) {
        out[0] = '\0';
        return ESP_ERR_NOT_FOUND;
    }
    snprintf(out, cap, "%s", ssid);
    return ESP_OK;
}

/* Optional dev override: point the updater at a local manifest without
 * reflashing. Absent in every shipped unit. */
static esp_err_t net_manifest_url(char *out, size_t cap)
{
    nvs_handle_t h;
    if (nvs_open(NET_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = cap;
        esp_err_t err = nvs_get_str(h, NET_K_URL, out, &len);
        nvs_close(h);
        if (err == ESP_OK && out[0] != '\0') return ESP_OK;
    }
    snprintf(out, cap, "%s", MANIFEST_URL_DEF);
    return ESP_OK;
}

/* ---- status plumbing ---------------------------------------------------- */

static void st_set(ota_stage_t st, const char *msg)
{
    if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_st.stage = st;
    if (msg) snprintf(s_st.msg, sizeof(s_st.msg), "%s", msg);
    if (s_mtx) xSemaphoreGive(s_mtx);
}

static void st_progress(int img, size_t done, size_t total)
{
    if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_st.img   = img;
    s_st.done  = done;
    s_st.total = total;
    if (s_mtx) xSemaphoreGive(s_mtx);
}

void ota_git_status(ota_status_t *out)
{
    if (!out) return;
    if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        *out = s_st;
        xSemaphoreGive(s_mtx);
    } else {
        *out = s_st;   /* best effort; fields are words or fixed strings */
    }
}

const ota_manifest_t *ota_git_manifest(void)
{
    return s_manValid ? &s_man : NULL;
}

const uint8_t *ota_git_image(int idx, size_t *len)
{
    if (idx < 0 || idx >= OTA_IMG_COUNT) return NULL;
    if (len) *len = s_imgLen[idx];
    return s_img[idx];
}

void ota_git_free_images(void)
{
    for (int i = 0; i < OTA_IMG_COUNT; i++) {
        if (s_img[i]) { heap_caps_free(s_img[i]); s_img[i] = NULL; }
        s_imgLen[i] = 0;
    }
}

void ota_git_free_image(int idx)
{
    if (idx < 0 || idx >= OTA_IMG_COUNT) return;
    if (s_img[idx]) { heap_caps_free(s_img[idx]); s_img[idx] = NULL; }
    s_imgLen[idx] = 0;
}

esp_err_t ota_git_init(void)
{
    if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
    if (!s_mtx) return ESP_ERR_NO_MEM;
    if (!s_ev)  s_ev  = xEventGroupCreate();
    if (!s_ev)  return ESP_ERR_NO_MEM;

    memset(&s_st, 0, sizeof(s_st));
    s_st.stage = OTA_ST_IDLE;
    snprintf(s_st.msg, sizeof(s_st.msg), "idle");

    /* Queue for the relay's ack frames. Created here, at boot, so the WiFi
     * receive callback never allocates. */
    ota_relay_init();
    return ESP_OK;
}

/* ---- vehicle gate -------------------------------------------------------
 *
 * Same rule as the local upload page: no flash write while the engine turns or
 * the wheels move. Kept local to this file so the GitHub path cannot drift
 * from the AP path if one of them is edited. */

static bool vehicle_busy(uint16_t *rpm_out, int32_t *mph_out)
{
    const dash_data_t *d = can_rx_get_data();
    uint16_t rpm = 0;
    int32_t mph = 0;
    if (d) {
        rpm = d->rpm;
        /* 255 = the box has never reported a speed sample. */
        if (d->speedMph != 255) mph = d->speedMph;
        if (d->mph10 > mph * 10) mph = d->mph10 / 10;
    }
    if (rpm_out) *rpm_out = rpm;
    if (mph_out) *mph_out = mph;
    return (rpm >= 100) || (mph > 0);
}

/* ---- STA join / AP handover --------------------------------------------- */

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)data;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* Only fatal before the first IP: a mid-download disconnect is caught
         * by the read loop timing out instead. */
        if (!(xEventGroupGetBits(s_ev) & EV_IP)) xEventGroupSetBits(s_ev, EV_FAIL);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_ev, EV_IP);
    }
}

static bool s_handlersOn;

static esp_err_t sta_join(void)
{
    char ssid[33], pass[65];
    esp_err_t err = net_load(ssid, sizeof(ssid), pass, sizeof(pass));
    if (err != ESP_OK) return err;

    if (!s_handlersOn) {
        /* Registered once, lazily: these run on the default event task. */
        esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL, NULL);
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL, NULL);
        s_handlersOn = true;
    }

    wifi_config_t sta = {0};
    /* Bounded copies, not snprintf: -Wformat-truncation is right that a 32-char
     * SSID would lose its terminator. */
    size_t sl = strlen(ssid);
    if (sl > sizeof(sta.sta.ssid) - 1) sl = sizeof(sta.sta.ssid) - 1;
    memcpy(sta.sta.ssid, ssid, sl);
    size_t pl = strlen(pass);
    if (pl > sizeof(sta.sta.password) - 1) pl = sizeof(sta.sta.password) - 1;
    memcpy(sta.sta.password, pass, pl);

    /* Universal, not tuned to one router: accept open networks, WPA2 and WPA3,
     * and do not require PMF (many 2.4 GHz APs do not offer it). */
    sta.sta.threshold.authmode = WIFI_AUTH_OPEN;
    sta.sta.sae_pwe_h2e       = WPA3_SAE_PWE_BOTH;
    sta.sta.pmf_cfg.capable   = true;
    sta.sta.pmf_cfg.required  = false;

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_STA, &sta);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "STA start rc=%d", err);
        return err;
    }

    /* WIFI_EVENT_STA_START already calls connect(); this is the retry path for
     * a wrong password or a router that drops the first association. */
    for (int attempt = 0; attempt < 2; attempt++) {
        /* Clear per attempt, not once before the loop: a stale EV_FAIL from
         * attempt 1 makes xEventGroupWaitBits return instantly on attempt 2 and
         * the retry never actually waits for a result. */
        xEventGroupClearBits(s_ev, EV_IP | EV_FAIL);
        esp_wifi_connect();          /* ESP_ERR_WIFI_CONN here is harmless */
        EventBits_t bits = xEventGroupWaitBits(s_ev, EV_IP | EV_FAIL, pdFALSE, pdFALSE,
                                               pdMS_TO_TICKS(JOIN_TIMEOUT_MS / 2));
        if (bits & EV_IP) {
            ESP_LOGI(TAG, "joined \"%s\"", ssid);
            return ESP_OK;
        }
        ESP_LOGW(TAG, "join attempt %d failed", attempt + 1);
    }
    return ESP_FAIL;
}

/* Hands the radio to STA. Every caller must pair this with net_close(), which
 * restores the AP and the ESP-NOW peers. */
static esp_err_t net_open(void)
{
    if (!ota_net_configured()) {
        st_set(OTA_ST_FAIL, "no WiFi configured - set a network first");
        return ESP_ERR_INVALID_STATE;
    }
    st_set(OTA_ST_JOIN, "joining WiFi");
    esp_err_t err = espnow_link_pause_ap();
    if (err != ESP_OK) {
        st_set(OTA_ST_FAIL, "cannot release the AP");
        return err;
    }
    err = sta_join();
    if (err != ESP_OK) {
        st_set(OTA_ST_FAIL, "WiFi join failed - check SSID/password");
        espnow_link_resume_ap();
        return err;
    }
    return ESP_OK;
}

static void net_close(void)
{
    esp_wifi_disconnect();
    espnow_link_resume_ap();
}

/* ---- HTTP --------------------------------------------------------------- */

static esp_http_client_handle_t http_open(const char *url)
{
    esp_http_client_config_t cfg = {
        .url               = url,
        /* The certificate bundle is compiled in and the chain IS validated
         * against it. ota_work/ disabled common-name checking; not here. */
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms        = HTTP_TIMEOUT_MS,
        .buffer_size       = 2048,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return NULL;

    if (esp_http_client_open(c, 0) != ESP_OK) {
        esp_http_client_cleanup(c);
        return NULL;
    }
    esp_http_client_fetch_headers(c);
    int status = esp_http_client_get_status_code(c);
    if (status != 200) {
        ESP_LOGW(TAG, "HTTP %d for %s", status, url);
        esp_http_client_close(c);
        esp_http_client_cleanup(c);
        return NULL;
    }
    return c;
}

static void http_close(esp_http_client_handle_t c)
{
    if (!c) return;
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
}

static void hex32(const uint8_t *d, char *out)
{
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < 32; i++) {
        out[i * 2]     = hx[d[i] >> 4];
        out[i * 2 + 1] = hx[d[i] & 0x0F];
    }
    out[64] = '\0';
}

/* ---- manifest ----------------------------------------------------------- */

static void copy_str(char *dst, size_t cap, cJSON *obj, const char *key)
{
    cJSON *v = cJSON_GetObjectItemCaseSensitive(obj, key);
    dst[0] = '\0';
    if (cJSON_IsString(v) && v->valuestring) {
        snprintf(dst, cap, "%s", v->valuestring);
    }
}

static void parse_asset(cJSON *imgs, int idx)
{
    ota_asset_t *a = &s_man.img[idx];
    memset(a, 0, sizeof(*a));

    cJSON *n = cJSON_GetObjectItemCaseSensitive(imgs, ota_img_name(idx));
    if (!cJSON_IsObject(n)) return;

    copy_str(a->version, sizeof(a->version), n, "version");
    copy_str(a->sha256,  sizeof(a->sha256),  n, "sha256");
    copy_str(a->url,     sizeof(a->url),     n, "url");

    cJSON *sz = cJSON_GetObjectItemCaseSensitive(n, "size");
    if (cJSON_IsNumber(sz) && sz->valuedouble > 0) a->size = (uint32_t)sz->valuedouble;

    a->present = (a->url[0] != '\0' && a->size >= OTA_MIN_IMAGE);
}

static bool parse_manifest(const char *json)
{
    cJSON *root = cJSON_Parse(json);
    if (!root) return false;

    cJSON *imgs = cJSON_GetObjectItemCaseSensitive(root, "images");
    if (!cJSON_IsObject(imgs)) {
        cJSON_Delete(root);
        return false;
    }

    memset(&s_man, 0, sizeof(s_man));
    copy_str(s_man.tag, sizeof(s_man.tag), root, "tag");
    for (int i = 0; i < OTA_IMG_COUNT; i++) parse_asset(imgs, i);

    cJSON_Delete(root);
    return true;
}

static esp_err_t fetch_manifest(void)
{
    char url[OTA_URL_MAX];
    net_manifest_url(url, sizeof(url));

    st_set(OTA_ST_MANIFEST, "fetching manifest");
    esp_http_client_handle_t c = http_open(url);
    if (!c) {
        st_set(OTA_ST_FAIL, "manifest unreachable");
        return ESP_FAIL;
    }

    int total = 0;
    while (total < (int)sizeof(s_manBuf) - 1) {
        int r = esp_http_client_read(c, s_manBuf + total, (int)sizeof(s_manBuf) - 1 - total);
        if (r < 0) break;
        if (r == 0) break;
        total += r;
    }
    http_close(c);

    if (total <= 0) {
        st_set(OTA_ST_FAIL, "empty manifest");
        return ESP_FAIL;
    }
    s_manBuf[total] = '\0';

    if (!parse_manifest(s_manBuf)) {
        st_set(OTA_ST_FAIL, "manifest is not valid JSON");
        return ESP_FAIL;
    }
    s_manValid = true;
    ESP_LOGI(TAG, "manifest %s: dash=%s iobox=%s pdb=%s bridge=%s",
             s_man.tag,
             s_man.img[OTA_IMG_DASH].present   ? s_man.img[OTA_IMG_DASH].version   : "-",
             s_man.img[OTA_IMG_IOBOX].present  ? s_man.img[OTA_IMG_IOBOX].version  : "-",
             s_man.img[OTA_IMG_PDB].present    ? s_man.img[OTA_IMG_PDB].version    : "-",
             s_man.img[OTA_IMG_BRIDGE].present ? s_man.img[OTA_IMG_BRIDGE].version : "-");
    return ESP_OK;
}

/* ---- download + verify -------------------------------------------------- */

static esp_err_t fetch_image(int idx)
{
    const ota_asset_t *a = &s_man.img[idx];
    if (!a->present) return ESP_ERR_NOT_FOUND;

    char msg[96];
    snprintf(msg, sizeof(msg), "downloading %s %s", ota_img_name(idx), a->version);
    st_set(OTA_ST_DOWNLOAD, msg);
    st_progress(idx, 0, a->size);

    /* The image lands in PSRAM: 6 MB of internal RAM does not exist, and the
     * write path copies through s_ioBuf anyway. */
    uint8_t *buf = heap_caps_malloc(a->size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        st_set(OTA_ST_FAIL, "not enough PSRAM for the image");
        return ESP_ERR_NO_MEM;
    }

    esp_http_client_handle_t c = http_open(a->url);
    if (!c) {
        heap_caps_free(buf);
        st_set(OTA_ST_FAIL, "download failed to open");
        return ESP_FAIL;
    }

    size_t got = 0;
    size_t lastLog = 0;
    while (got < a->size) {
        int r = esp_http_client_read(c, (char *)buf + got, (int)(a->size - got));
        if (r < 0) break;
        if (r == 0) break;
        got += (size_t)r;
        st_progress(idx, got, a->size);
        if (got - lastLog >= (256 * 1024) || got == a->size) {
            lastLog = got;
            ESP_LOGI(TAG, "%s: %u/%u KB", ota_img_name(idx),
                     (unsigned)(got / 1024), (unsigned)(a->size / 1024));
        }
    }
    http_close(c);

    if (got != a->size) {
        heap_caps_free(buf);
        snprintf(msg, sizeof(msg), "short download (%u of %u bytes)",
                 (unsigned)got, (unsigned)a->size);
        st_set(OTA_ST_FAIL, msg);
        return ESP_FAIL;
    }

    st_set(OTA_ST_VERIFY, "verifying SHA-256");
    if (a->sha256[0]) {
        uint8_t digest[32];
        char hex[65];
        if (mbedtls_sha256(buf, a->size, digest, 0) != 0) {
            heap_caps_free(buf);
            st_set(OTA_ST_FAIL, "SHA-256 unavailable");
            return ESP_FAIL;
        }
        hex32(digest, hex);
        if (strcasecmp(hex, a->sha256) != 0) {
            heap_caps_free(buf);
            /* The most important line in this file: a size match is not an
             * identity match. Refuse to install and say so plainly. */
            ESP_LOGE(TAG, "%s: SHA-256 mismatch\n  got  %s\n  want %s",
                     ota_img_name(idx), hex, a->sha256);
            st_set(OTA_ST_FAIL, "SHA-256 mismatch - image rejected");
            return ESP_FAIL;
        }
    } else {
        ESP_LOGW(TAG, "%s: manifest carries no sha256 - size check only",
                 ota_img_name(idx));
    }

    if (s_img[idx]) heap_caps_free(s_img[idx]);
    s_img[idx]    = buf;
    s_imgLen[idx] = got;
    ESP_LOGI(TAG, "%s verified (%u bytes)", ota_img_name(idx), (unsigned)got);
    return ESP_OK;
}

/* ---- install ------------------------------------------------------------ */

static void restart_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(RESTART_DELAY_MS));
    esp_restart();
}

static esp_err_t install_dash(const char **reason)
{
    const uint8_t *img = s_img[OTA_IMG_DASH];
    size_t len = s_imgLen[OTA_IMG_DASH];
    if (!img || len < OTA_MIN_IMAGE) {
        if (reason) *reason = "no verified image";
        return ESP_ERR_INVALID_STATE;
    }
    if (vehicle_busy(NULL, NULL)) {
        if (reason) *reason = "refused: engine running or car moving";
        return ESP_ERR_INVALID_STATE;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        if (reason) *reason = "no idle OTA slot in this build";
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (len > part->size) {
        if (reason) *reason = "image larger than the OTA slot";
        return ESP_ERR_INVALID_SIZE;
    }

    st_set(OTA_ST_FLASH, "writing the idle slot");
    esp_ota_handle_t h = 0;
    esp_err_t err = esp_ota_begin(part, len, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin rc=%d", err);
        if (reason) *reason = "cannot erase the idle slot";
        return err;
    }

    for (size_t off = 0; off < len; off += OTA_CHUNK) {
        size_t n = len - off;
        if (n > OTA_CHUNK) n = OTA_CHUNK;
        memcpy(s_ioBuf, img + off, n);       /* cache ON */
        err = esp_ota_write(h, s_ioBuf, n);  /* cache OFF - internal buffer */
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write rc=%d at %u", err, (unsigned)off);
            esp_ota_abort(h);
            if (reason) *reason = "flash write failed";
            return err;
        }
        st_progress(OTA_IMG_DASH, off + n, len);
    }

    /* Same validation the bootloader applies: magic, chip id, checksum, app
     * descriptor. A truncated or foreign image is refused here, not booted. */
    err = esp_ota_end(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end rc=%d - image rejected", err);
        if (reason) *reason = "image rejected (not a valid app for this chip)";
        return err;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_boot_partition rc=%d", err);
        if (reason) *reason = "cannot select the new slot";
        return err;
    }

    ESP_LOGI(TAG, "installed %u bytes into %s", (unsigned)len, part->label);
    return ESP_OK;
}

/* ---- workers ------------------------------------------------------------ */

static void finish(void)
{
    s_busy = false;
}

static void check_task(void *arg)
{
    (void)arg;
    /* Let the POST response leave before the AP disappears. */
    vTaskDelay(pdMS_TO_TICKS(HTTP_REPLY_DELAY_MS));

    if (net_open() == ESP_OK) {
        if (fetch_manifest() == ESP_OK) {
            const ota_asset_t *d = &s_man.img[OTA_IMG_DASH];
            bool newer = d->present && (strcmp(d->version, ota_running_version(OTA_IMG_DASH)) != 0);
            char msg[96];
            if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_st.update_available = newer;
            snprintf(s_st.newver, sizeof(s_st.newver), "%s", d->present ? d->version : "");
            if (s_mtx) xSemaphoreGive(s_mtx);

            if (newer) snprintf(msg, sizeof(msg), "%s available (running %s)",
                                d->version, ota_running_version(OTA_IMG_DASH));
            else       snprintf(msg, sizeof(msg), "up to date (%s)",
                                ota_running_version(OTA_IMG_DASH));
            st_set(OTA_ST_OK, msg);
        }
        net_close();
    }
    finish();
    vTaskDelete(NULL);
}

/* ---- relay glue ---------------------------------------------------------
 *
 * The sender lives in ota_relay.c and knows nothing about images or the status
 * struct, so these three small shims are all that couples it to the worker. */

static link_role_t relay_role_of(int idx)
{
    switch (idx) {
    case OTA_IMG_IOBOX:  return LINK_ROLE_IOBOX;
    case OTA_IMG_PDB:    return LINK_ROLE_PDB;
    case OTA_IMG_BRIDGE: return LINK_ROLE_BRIDGE;
    default:             return LINK_ROLE_COUNT;   /* the dash: never relayed */
    }
}

static void relay_progress(size_t done, size_t total)
{
    if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_st.done  = done;
    s_st.total = total;
    if (s_mtx) xSemaphoreGive(s_mtx);
}

/* Checked between chunks: a relay must not keep writing flash if the car has
 * been started under it. Same gate as the download, re-evaluated. */
static bool relay_keepalive(void)
{
    return !vehicle_busy(NULL, NULL);
}

static void install_task(void *arg)
{
    uint32_t mask = (uint32_t)(uintptr_t)arg;
    const char *reason = NULL;
    char msg[128];

    vTaskDelay(pdMS_TO_TICKS(HTTP_REPLY_DELAY_MS));

    if (vehicle_busy(NULL, NULL)) {
        st_set(OTA_ST_FAIL, "refused: engine running or car moving");
        finish();
        vTaskDelete(NULL);
        return;
    }

    if (net_open() != ESP_OK) {
        finish();
        vTaskDelete(NULL);
        return;
    }

    /* Always refresh: an install after a check must not run on a stale manifest
     * (a re-tagged release, or a check that happened an hour ago). */
    if (fetch_manifest() != ESP_OK) {
        net_close();
        finish();
        vTaskDelete(NULL);
        return;
    }

    uint32_t todo = mask & (OTA_IMG_MASK(OTA_IMG_COUNT) - 1);
    if (todo == 0) todo = OTA_IMG_MASK(OTA_IMG_DASH);

    for (int i = 0; i < OTA_IMG_COUNT; i++) {
        if (!(todo & OTA_IMG_MASK(i))) continue;
        if (!s_man.img[i].present) {
            snprintf(msg, sizeof(msg), "%s is not in this release", ota_img_name(i));
            st_set(OTA_ST_FAIL, msg);
            net_close();
            finish();
            vTaskDelete(NULL);
            return;
        }
        if (fetch_image(i) != ESP_OK) {
            net_close();
            finish();
            vTaskDelete(NULL);
            return;
        }
    }

    /* The link and the AP come back BEFORE the flash write: the boxes keep
     * running, and the page is reachable again if the dash does not return. */
    net_close();

    /* ---- boxes first, dash last -----------------------------------------
     *
     * A dash that reboots onto a new version while its box still runs the old
     * one is a dash that may no longer understand its own box. The other order
     * costs nothing: a box that restarts just re-links to a dash that has not
     * moved yet. */
    for (int i = 0; i < OTA_IMG_COUNT; i++) {
        if (i == OTA_IMG_DASH) continue;
        if (!(todo & OTA_IMG_MASK(i))) continue;

        const link_role_t role = relay_role_of(i);
        if (!link_pair_paired(role)) {
            snprintf(msg, sizeof(msg), "%s is not paired - pair it from the page first",
                     ota_img_name(i));
            st_set(OTA_ST_FAIL, msg);
            finish();
            vTaskDelete(NULL);
            return;
        }

        size_t ilen = 0;
        const uint8_t *img = ota_git_image(i, &ilen);
        if (!img || ilen == 0) {
            snprintf(msg, sizeof(msg), "%s image is not held any more", ota_img_name(i));
            st_set(OTA_ST_FAIL, msg);
            finish();
            vTaskDelete(NULL);
            return;
        }

        st_progress(i, 0, ilen);
        snprintf(msg, sizeof(msg), "sending %s to the box (%u KB)",
                 ota_img_name(i), (unsigned)(ilen / 1024));
        st_set(OTA_ST_FLASH, msg);

        const esp_err_t r = ota_relay_send(role, img, ilen, relay_progress, relay_keepalive);
        /* PSRAM is shared with the display. Once an image is on the box it is
         * dead weight here, and three of them are what would push a release
         * past what the dash can hold. */
        ota_git_free_image(i);

        if (r != ESP_OK) {
            if (r == ESP_ERR_TIMEOUT) {
                snprintf(msg, sizeof(msg), "%s stopped answering mid-update", ota_img_name(i));
            } else if (r == ESP_ERR_INVALID_STATE) {
                snprintf(msg, sizeof(msg), "%s was refused (engine started or not paired)",
                         ota_img_name(i));
            } else {
                snprintf(msg, sizeof(msg), "%s failed (%s)", ota_img_name(i),
                         ota_relay_status_text((uint8_t)r));
            }
            st_set(OTA_ST_FAIL, msg);
            finish();
            vTaskDelete(NULL);
            return;
        }

        snprintf(msg, sizeof(msg), "%s updated and back on the air", ota_img_name(i));
        st_set(OTA_ST_FLASH, msg);
    }

    if (!(todo & OTA_IMG_MASK(OTA_IMG_DASH))) {
        /* Names come from the request, not from ota_img_name(0): the dash was
         * not part of it and saying so would be a claim about a write that
         * never happened. */
        char names[64] = "";
        for (int i = 0; i < OTA_IMG_COUNT; i++) {
            if (!(todo & OTA_IMG_MASK(i))) continue;
            if (names[0]) strncat(names, "+", sizeof(names) - strlen(names) - 1);
            strncat(names, ota_img_name(i), sizeof(names) - strlen(names) - 1);
        }
        snprintf(msg, sizeof(msg), "installed %s", names);
        st_set(OTA_ST_OK, msg);
        finish();
        vTaskDelete(NULL);
        return;
    }

    const ota_asset_t *d = &s_man.img[OTA_IMG_DASH];
    if (strcmp(d->version, ota_running_version(OTA_IMG_DASH)) == 0) {
        snprintf(msg, sizeof(msg), "already on %s", d->version);
        st_set(OTA_ST_OK, msg);
        finish();
        vTaskDelete(NULL);
        return;
    }

    if (install_dash(&reason) != ESP_OK) {
        snprintf(msg, sizeof(msg), "%s", reason ? reason : "install failed");
        st_set(OTA_ST_FAIL, msg);
        finish();
        vTaskDelete(NULL);
        return;
    }

    snprintf(msg, sizeof(msg), "installed %s - rebooting", d->version);
    st_set(OTA_ST_OK, msg);
    s_busy = true;   /* keep it set: the restart is imminent */
    xTaskCreate(restart_task, "ota_restart", 2048, NULL, 3, NULL);
    vTaskDelete(NULL);
}

/* ---- public entry points ------------------------------------------------ */

static esp_err_t start_worker(TaskFunction_t fn, uint32_t arg, const char *name,
                              const char *busy_msg)
{
    if (s_busy) return ESP_ERR_INVALID_STATE;
    if (ota_git_init() != ESP_OK) return ESP_ERR_NO_MEM;

    if (!ota_net_configured()) {
        st_set(OTA_ST_FAIL, "no WiFi configured - set a network first");
        return ESP_ERR_INVALID_STATE;
    }

    s_busy = true;
    memset(&s_st, 0, sizeof(s_st));
    s_st.stage = OTA_ST_IDLE;
    snprintf(s_st.msg, sizeof(s_st.msg), "%s", busy_msg);

    /* xTaskCreate, NOT xTaskCreateWithCaps: esp_ota_write() runs with the flash
     * cache off and asserts if the calling task's stack is in PSRAM. */
    if (xTaskCreate(fn, name, OTA_TASK_STACK, (void *)(uintptr_t)arg,
                    OTA_TASK_PRIO, NULL) != pdPASS) {
        s_busy = false;
        st_set(OTA_ST_FAIL, "cannot start the update task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t ota_git_check(void)
{
    return start_worker(check_task, 0, "ota_check", "starting");
}

esp_err_t ota_git_install(uint32_t mask)
{
    return start_worker(install_task, mask, "ota_install", "starting");
}
