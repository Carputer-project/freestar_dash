#include "espnow_link.h"

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "can_rx.h"
#include "link_pair.h"
#include "ota_relay.h"

static const char *TAG = "ESPNOW";

#define LINK_CHANNEL       1
#define LINK_AP_SSID       "freestar-dash"
/* Default WPA2 password for the provision/update AP.
 *
 * This AP does NOT carry the control link - the link is ESP-NOW, which is a
 * separate MAC-layer protocol and is unaffected by AP auth. The AP exists so
 * a phone or laptop can reach the update/provision page at
 * http://192.168.4.1/ . It is set on first boot and can be changed from that
 * page, so a customer is not stuck with the factory value.
 *
 * A per-unit random password was rejected: it is readable only on a serial
 * console, which turns a lost phone bookmark into a dealer visit. The real
 * protection on that page is the parked/engine-off gate plus the fact that
 * anyone within WiFi range who wanted in could equally unplug the dash and
 * reflash it over USB.
 */
#define LINK_AP_PASS_DEF   "freestar1234"
#define LINK_NVS_NS        "link"
#define LINK_NVS_SSID      "apsid"
#define LINK_NVS_PASS      "appass"

static char s_apSsid[33] = LINK_AP_SSID;
static char s_apPass[65] = LINK_AP_PASS_DEF;

static void link_load_ap_creds(void)
{
    nvs_handle_t h;
    if (nvs_open(LINK_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;

    size_t len = sizeof(s_apSsid);
    if (nvs_get_str(h, LINK_NVS_SSID, s_apSsid, &len) != ESP_OK ||
        s_apSsid[0] == '\0' || strlen(s_apSsid) > 31) {
        snprintf(s_apSsid, sizeof(s_apSsid), "%s", LINK_AP_SSID);
    }
    len = sizeof(s_apPass);
    if (nvs_get_str(h, LINK_NVS_PASS, s_apPass, &len) != ESP_OK ||
        strlen(s_apPass) < 8 || strlen(s_apPass) > 63) {
        snprintf(s_apPass, sizeof(s_apPass), "%s", LINK_AP_PASS_DEF);
    }
    nvs_close(h);
}

const char *espnow_link_ap_ssid(void) { return s_apSsid; }
const char *espnow_link_ap_pass(void) { return s_apPass; }

esp_err_t espnow_link_set_ap_pass(const char *pass)
{
    if (!pass) return ESP_ERR_INVALID_ARG;
    size_t n = strlen(pass);
    if (n < 8 || n > 63) return ESP_ERR_INVALID_ARG;

    nvs_handle_t h;
    esp_err_t err = nvs_open(LINK_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, LINK_NVS_PASS, pass);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;

    snprintf(s_apPass, sizeof(s_apPass), "%s", pass);
    wifi_config_t ap = {0};
    if (esp_wifi_get_config(WIFI_IF_AP, &ap) == ESP_OK) {
        snprintf((char *)ap.ap.password, sizeof(ap.ap.password), "%s", pass);
        ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
        esp_wifi_set_config(WIFI_IF_AP, &ap);
    }
    ESP_LOGI(TAG, "AP password changed (%u chars)", (unsigned)n);
    return ESP_OK;
}
#define LINK_TX_MS         100   /* 10Hz outpc broadcast */
#define LINK_TX_STACK      4096
#define LINK_TX_PRIO       6
#define LINK_TX_CORE       0

#define FRAME_ECU          0xA0   /* dash -> iobox3: [A0][maskLo][maskHi][72B outpc] */
#define FRAME_STATUS       0xB0   /* iobox3 -> dash: [B0][anLatch][spd][seq][warn][gas%][a1..a4 mV][iac%][fanMode][iacMode][buzzerOn][bootTest] */
#define FRAME_CMD          0xC0   /* dash -> iobox3: [C0][len][cmd...] */
#define FRAME_BRIDGE       0xC1   /* ecu_bridge -> dash: [C1][seq][profile][flags][engine fields...] 32 or 40 B */
#define FRAME_PDB          0xE0   /* pdb -> dash: [E0][seq][relayMask][optoMask]...   (no decoder yet) */
#define FRAME_RELAY_ACK    0xD3   /* any box -> dash: [D3][seq u16][status]  OTA relay ack */

static const uint8_t s_broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* Set while the radio is out of AP mode for an OTA download window. The TX
 * task idles and send_cmd() refuses rather than emitting a frame per 100 ms
 * into a down interface. See espnow_link_pause_ap(). */
static volatile bool s_linkPaused = false;

bool espnow_link_paused(void) { return s_linkPaused; }

static uint32_t s_rxB0Count = 0;
static uint32_t s_rxC1Count = 0;

/* Last time any frame arrived from each role. Separate from the iobox link's
 * freshness stamp: this answers "is that board still on the air?" for the OTA
 * relay, which needs to know a box came back from its own restart. A PDB has no
 * decoder on the dash yet, so 0xE0 only stamps this. */
static volatile uint32_t s_roleLastMs[LINK_ROLE_COUNT];

uint32_t espnow_link_role_last_ms(link_role_t role)
{
    if ((int)role >= LINK_ROLE_COUNT) return 0;
    return s_roleLastMs[role];
}

static void role_stamp(link_role_t role)
{
    if ((int)role >= LINK_ROLE_COUNT) return;
    s_roleLastMs[role] = (uint32_t)(esp_timer_get_time() / 1000);
}

/* Which paired role owns `src`, or -1. Used to attribute frames that carry no
 * role byte of their own (the relay ack). */
static int role_of_src(const uint8_t *src)
{
    if (!src) return -1;
    for (int i = 0; i < LINK_ROLE_COUNT; i++) {
        const uint8_t *m = link_pair_mac((link_role_t)i);
        if (m && memcmp(m, src, 6) == 0) return i;
    }
    return -1;
}

static void link_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (!data || len < 1) return;
    const uint8_t *src = info ? info->src_addr : NULL;

    /* Pairing frames are handled (and swallowed) here. They have their own
     * token so a stale window cannot be replayed into a new one. */
    if (link_pair_frame(src, data, len)) return;

    /* OTA relay ack. Accepted from any paired role; while a role is unpaired
     * the link is broadcast and anyone could answer, which is the same
     * exposure the rest of the unpaired path already has. A forged ack can at
     * worst abort our own transfer - it cannot make the box write anything. */
    if (data[0] == FRAME_RELAY_ACK && len >= 4) {
        const int r = role_of_src(src);
        if (r >= 0 && !link_pair_src_ok((link_role_t)r, src)) return;
        if (r >= 0) role_stamp((link_role_t)r);
        ota_relay_ack((uint16_t)(data[1] | (data[2] << 8)), data[3]);
        return;
    }

    /* PDB status frame: no decoder on the dash yet (the dash does not speak
     * 0xD0/0xE0), but its arrival is the only proof the PDB survived a relayed
     * update, so it is stamped. */
    if (data[0] == FRAME_PDB && len >= 2) {
        if (!link_pair_src_ok(LINK_ROLE_PDB, src)) return;
        role_stamp(LINK_ROLE_PDB);
        return;
    }

    if (data[0] == FRAME_STATUS && len >= 8) {
        /* A paired iobox is the only board allowed to speak for the iobox role.
         * Unpaired still accepts any sender, so this cannot brick a box that
         * has not been through the pairing page. */
        if (!link_pair_src_ok(LINK_ROLE_IOBOX, src)) return;
        role_stamp(LINK_ROLE_IOBOX);
        s_rxB0Count++;
        /* Per-field length guards below are correct as far as they go - each
         * field is only consumed when the frame is long enough to carry it. The
         * defect was the LINK FRESHNESS stamp, not the field reads.
         *
         * can_rx_set_dash_status() unconditionally sets s_lastDashMs, so ANY
         * frame of 8..13 bytes declared the link alive and left
         * s_data.ioboxOk / dashFresh reading true - while gas %, A4 mV, IAC
         * duty and all three mode echoes stayed frozen at their last values,
         * because those setters are behind len>=14/15/19. The dash would show a
         * healthy link, live indicator and warning state taken from the
         * attacker's bytes, and a fuel gauge frozen mid-value.
         *
         * iobox3 always sends 19 bytes, so our own firmware cannot produce a
         * short frame. Anything shorter is either a future protocol revision or
         * a third party on an UNAUTHENTICATED link - and this callback accepts
         * any sender's MAC, so a 8-byte frame is trivially forgeable.
         *
         * Freshness is therefore gated on a frame that actually carries the full
         * current field set. Short frames still update the fields they DO carry
         * (that is the point of the per-field versioning), they just do not
         * count as proof that the link is healthy. */
        const bool full = (len >= 19);
        if (len >= 3) {
            can_rx_set_speed(data[2]);                          /* v5: speed mph */
        }
        if (len >= 14) {
            can_rx_set_gas(data[5]);                              /* v3: gas% */
            can_rx_set_a4mv(data[12] | (data[13] << 8));          /* v2: A4 source-mV */
        }
        if (len >= 15) {                                          /* v6: IAC duty */
            can_rx_set_iac_duty(data[14]);
        }
        if (full) {                                               /* v4: mode state */
            can_rx_set_fan_mode(data[15]);
            can_rx_set_iac_mode(data[16]);
            can_rx_set_buzzer_on(data[17]);
            /* 0xB0 f[18] (warn high) is not consumed */
        }
        if (len >= 20) {                                             /* v8: reset reason */
            can_rx_set_reset_reason(data[19]);
        }
        /* LAST, and only for a full frame: this is the call that stamps
         * s_lastDashMs, which is what makes dashFresh / ioboxOk true. */
        if (full) can_rx_set_dash_status(data[1], data[4]);
    }

    /* Engine frame from freestar_ecu_bridge. It is NOT a freshness signal for
     * the iobox link and it deliberately does not touch s_lastDashMs — the two
     * boards are separate, so a bridge present with no box (a customer car with
     * no iobox) must not make the box look alive, and vice versa.
     *
     * Versioning is by length, same rule as 0xB0: a 32-byte frame is the v0.1.0
     * layout and its four appended fields read as 0, which is also what the
     * serial profiles send because neither has speed/trims/O2 in 0xC1. */
    if (data[0] == FRAME_BRIDGE && len >= 32) {
        if (!link_pair_src_ok(LINK_ROLE_BRIDGE, src)) return;
        role_stamp(LINK_ROLE_BRIDGE);
        s_rxC1Count++;
        can_rx_set_bridge_frame(data, len);
        return;
    }
}

static void link_tx_task(void *arg)
{
    uint8_t frame[3 + 72];
    uint32_t last_report = 0;
    for (;;) {
        if (s_linkPaused) {
            /* Keep ticking the pairing window's expiry, but send nothing. */
            link_pair_tick();
            vTaskDelay(pdMS_TO_TICKS(LINK_TX_MS));
            continue;
        }
        frame[0] = FRAME_ECU;
        uint16_t mask = 0;
        if (can_rx_get_link_payload(&frame[3], &mask) == ESP_OK) {
            frame[1] = (uint8_t)(mask & 0xFF);
            frame[2] = (uint8_t)(mask >> 8);
            /* Unicast + encrypted once the iobox is paired, broadcast before
             * that. Same frame, same cadence. */
            link_pair_send(LINK_ROLE_IOBOX, frame, sizeof(frame));
        }
        link_pair_tick();
        vTaskDelay(pdMS_TO_TICKS(LINK_TX_MS));
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        if (now - last_report >= 5000) {
            last_report = now;
            ESP_LOGI(TAG, "link: tx_0xA0 @10Hz, rx_0xB0=%lu rx_0xC1=%lu",
                     (unsigned long)s_rxB0Count, (unsigned long)s_rxC1Count);
        }
    }
}

/* ---- command counter ---------------------------------------------------
 *
 * 0xC0 is the only frame that OPERATES something, so it carries a replay
 * counter: 4 LE bytes appended after the command text. Uniform 0xC0 is
 * encrypted once paired, but a captured ciphertext could still be replayed
 * verbatim to switch the fan off, so the iobox requires a strictly increasing
 * value.
 *
 * The value is reserved in NVS in blocks of CMD_CTR_BLOCK, so a power cut
 * resumes above whatever the box has already seen without writing flash on
 * every button press. */
#define CMD_CTR_BLOCK 32u
#define CMD_CTR_NVS   "ctr"

static uint32_t s_cmdCtr = 1;
static uint32_t s_cmdCtrLimit = 1;

static void ctr_load(void)
{
    nvs_handle_t h;
    if (nvs_open(LINK_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint32_t v = 0;
    if (nvs_get_u32(h, CMD_CTR_NVS, &v) == ESP_OK && v) {
        s_cmdCtr = v;
        s_cmdCtrLimit = v;
    }
    nvs_close(h);
}

static void ctr_reserve(void)
{
    if (s_cmdCtr + 1 < s_cmdCtrLimit) return;
    uint32_t next = s_cmdCtr + CMD_CTR_BLOCK;
    nvs_handle_t h;
    if (nvs_open(LINK_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u32(h, CMD_CTR_NVS, next) == ESP_OK) nvs_commit(h);
    nvs_close(h);
    s_cmdCtrLimit = next;
}

esp_err_t espnow_link_send_cmd(char key, const char *val)
{
    if (s_linkPaused) return ESP_ERR_INVALID_STATE;
    char payload[64];
    int n = snprintf(payload, sizeof(payload), "%c%s", key, val ? val : "");
    if (n < 1 || n > 58) return ESP_ERR_INVALID_ARG;

    uint8_t frame[64];
    frame[0] = FRAME_CMD;
    frame[1] = (uint8_t)n;
    memcpy(&frame[2], payload, n);

    ctr_reserve();
    uint32_t c = ++s_cmdCtr;
    frame[2 + n + 0] = (uint8_t)(c & 0xFF);
    frame[2 + n + 1] = (uint8_t)((c >> 8) & 0xFF);
    frame[2 + n + 2] = (uint8_t)((c >> 16) & 0xFF);
    frame[2 + n + 3] = (uint8_t)((c >> 24) & 0xFF);

    return link_pair_send(LINK_ROLE_IOBOX, frame, (size_t)(2 + n + 4));
}

uint32_t espnow_link_rx_status_count(void)
{
    return s_rxB0Count;
}

/* ---- OTA window: hand the radio over, then take it back ----------------- */

esp_err_t espnow_link_pause_ap(void)
{
    if (s_linkPaused) return ESP_OK;

    /* Set the flag BEFORE stopping WiFi: the TX task is on another core and
     * would otherwise get one more frame into a down interface. */
    s_linkPaused = true;

    esp_err_t err = esp_wifi_stop();
    if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_STARTED) {
        ESP_LOGW(TAG, "wifi stop rc=%d", err);
        s_linkPaused = false;
        return err;
    }
    ESP_LOGI(TAG, "AP down (OTA window), link paused");
    return ESP_OK;
}

esp_err_t espnow_link_resume_ap(void)
{
    if (!s_linkPaused) return ESP_OK;

    wifi_config_t ap = {0};
    ap.ap.channel        = LINK_CHANNEL;
    ap.ap.max_connection = 4;
    ap.ap.authmode       = WIFI_AUTH_WPA2_PSK;
    /* Bounded copies, same reason as init: a 32-char SSID would lose its
     * terminator under snprintf and -Wformat-truncation is right about it. */
    size_t slen = strlen(s_apSsid);
    if (slen > sizeof(ap.ap.ssid) - 1) slen = sizeof(ap.ap.ssid) - 1;
    memcpy(ap.ap.ssid, s_apSsid, slen);
    ap.ap.ssid_len = (uint8_t)slen;
    size_t plen = strlen(s_apPass);
    if (plen > sizeof(ap.ap.password) - 1) plen = sizeof(ap.ap.password) - 1;
    memcpy(ap.ap.password, s_apPass, plen);

    esp_err_t err = esp_wifi_stop();
    if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_STARTED) {
        ESP_LOGW(TAG, "wifi stop rc=%d", err);
    }

    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AP resume failed rc=%d - link stays paused", err);
        return err;
    }

    /* The mode change tore the AP interface down, and every ESP-NOW peer added
     * on it went with it. Rebuild the peer table before unpausing, or a paired
     * box silently regresses to the broadcast fallback. */
    esp_now_del_peer(s_broadcast);   /* no-op if it somehow survived */
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_broadcast, 6);
    peer.channel = LINK_CHANNEL;
    peer.ifidx   = WIFI_IF_AP;
    peer.encrypt = false;
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) ESP_LOGW(TAG, "broadcast peer re-add rc=%d", err);

    link_pair_reassert();

    s_linkPaused = false;
    ESP_LOGI(TAG, "AP back up (%s ch%d), link resumed", s_apSsid, LINK_CHANNEL);
    return ESP_OK;
}

esp_err_t espnow_link_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* lwIP + the default AP netif are created so the AP actually hands out a
     * DHCP lease. Without a netif the AP is an 802.11 association with no IP
     * stack: ESP-NOW still works (it is not IP), but nothing can load the
     * update/provision page. */
    esp_err_t nerr = esp_netif_init();
    if (nerr != ESP_OK && nerr != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init rc=%d", nerr);
        return nerr;
    }
    esp_err_t eerr = esp_event_loop_create_default();
    if (eerr != ESP_OK && eerr != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default rc=%d", eerr);
        return eerr;
    }
    if (esp_netif_create_default_wifi_ap() == NULL) {
        ESP_LOGE(TAG, "default AP netif creation failed");
        return ESP_FAIL;
    }
    /* The STA netif exists ONLY so the OTA window can join a router. It is
     * created here, before esp_wifi_init(), because creating a default netif
     * after the driver is initialised is the wrong order. Unused in AP mode;
     * failure is not fatal, it just disables the GitHub update path. */
    if (esp_netif_create_default_wifi_sta() == NULL) {
        ESP_LOGW(TAG, "no default STA netif - GitHub OTA unavailable");
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    link_load_ap_creds();

    wifi_config_t ap = {
        .ap = {
            .channel   = LINK_CHANNEL,
            .max_connection = 4,
            .authmode  = WIFI_AUTH_WPA2_PSK,
        },
    };
    /* Bounded copies, not snprintf: -Werror=format-truncation is right that a
     * 32-char SSID or 64-char password would lose its terminator. */
    size_t slen = strlen(s_apSsid);
    if (slen > sizeof(ap.ap.ssid) - 1) slen = sizeof(ap.ap.ssid) - 1;
    memcpy(ap.ap.ssid, s_apSsid, slen);
    ap.ap.ssid_len = (uint8_t)slen;
    size_t plen = strlen(s_apPass);
    if (plen > sizeof(ap.ap.password) - 1) plen = sizeof(ap.ap.password) - 1;
    memcpy(ap.ap.password, s_apPass, plen);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(link_recv_cb));

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_broadcast, 6);
    peer.channel = LINK_CHANNEL;
    peer.ifidx = WIFI_IF_AP;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    /* Paired roles get an encrypted unicast peer entry here; unpaired roles keep
     * using the broadcast entry above, so a box that has never been through the
     * pairing page works exactly as it did before. */
    ctr_load();
    link_pair_init();

    BaseType_t xret = xTaskCreatePinnedToCoreWithCaps(
        link_tx_task, "espnow_tx", LINK_TX_STACK, NULL,
        LINK_TX_PRIO, NULL, LINK_TX_CORE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (xret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create link TX task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "ESP-NOW link up (AP %s ch%d, 0xA0 @10Hz)", s_apSsid, LINK_CHANNEL);
    return ESP_OK;
}