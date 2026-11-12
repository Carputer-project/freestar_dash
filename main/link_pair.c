#include "link_pair.h"

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs.h"

static const char *TAG = "PAIR";

#define LINK_CHANNEL     1
#define PAIR_OPEN_MS     200      /* 0xE1 cadence while the window is open */
#define PAIR_ACK_WAIT_MS 3000     /* a box has 3 s to prove it holds the key */
#define PAIR_ENC_MS      250      /* plaintext 0xE3 -> encrypted re-send */
#define PAIR_CANDS       4

#define F_PAIR_OPEN   0xE1
#define F_PAIR_REQ    0xE2
#define F_PAIR_KEY    0xE3
#define F_PAIR_ACK    0xE4
#define F_PAIR_FORGET 0xE5
#define PAIR_VER      1

#define NVS_NS        "pair"

static const uint8_t s_bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const char *const s_roleName[LINK_ROLE_COUNT] = {"iobox", "pdb", "bridge"};

typedef struct {
    bool     paired;
    uint8_t  mac[6];
    uint8_t  lmk[16];
} role_t;

typedef struct {
    uint8_t  role;
    uint8_t  mac[6];
    uint32_t ms;
} cand_t;

/* One writer at a time is enough: candidates are refreshed from the WiFi task,
 * read from the HTTP task, and the window is started/stopped from HTTP. */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static role_t   s_role[LINK_ROLE_COUNT];
static cand_t   s_cand[PAIR_CANDS];
static uint32_t s_winUntilMs = 0;
static uint32_t s_winRoleMask = 0;
static uint8_t  s_token[16];
static uint32_t s_lastOpenMs = 0;

/* An accepted candidate that has not answered 0xE4 yet.
 *
 * The key handover has a timing hazard: the 0xE3 frame must reach a VIRGIN box
 * as PLAINTEXT, but the dash must be holding the NEW key before it can decrypt
 * the encrypted 0xE4 that comes back. Switching the peer entry immediately
 * after the send risks deleting the peer while the plaintext frame is still
 * queued in the WiFi driver, which drops the key and makes the whole exchange
 * fail intermittently.
 *
 * So: send plaintext, keep the plaintext peer, and 250 ms later (from tick,
 * long after the queue has drained) switch to the new key and send 0xE3 again
 * - now encrypted, which the box can already read because it stored the key
 * from the first copy. The box repeats its 0xE4 three times for the same
 * reason. If no ack lands the old peer config is put back. */
static struct {
    bool     active;
    uint8_t  role;
    uint8_t  mac[6];
    uint8_t  newKey[16];
    uint8_t  oldKey[16];
    bool     hadOld;
    bool     encDone;
    uint32_t encAtMs;
    uint32_t untilMs;
    uint8_t  frame[3 + 6 + 16 + 16];
} s_pending;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ---- peer table --------------------------------------------------------- */

static esp_err_t peer_add_enc(const uint8_t *mac, const uint8_t *lmk)
{
    esp_now_del_peer(mac);                    /* no-op if absent */
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, 6);
    memcpy(p.lmk, lmk, 16);
    p.channel = LINK_CHANNEL;
    p.ifidx   = WIFI_IF_AP;
    p.encrypt = true;
    esp_err_t err = esp_now_add_peer(&p);
    if (err != ESP_OK) ESP_LOGE(TAG, "add encrypted peer %02X:%02X failed rc=%d",
                                mac[0], mac[1], err);
    return err;
}

static esp_err_t peer_add_plain(const uint8_t *mac)
{
    esp_now_del_peer(mac);
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, 6);
    p.channel = LINK_CHANNEL;
    p.ifidx   = WIFI_IF_AP;
    p.encrypt = false;
    return esp_now_add_peer(&p);
}

/* ---- NVS --------------------------------------------------------------- */

static void nvs_key(char *buf, size_t n, int idx, const char *suffix)
{
    snprintf(buf, n, "r%d_%s", idx, suffix);
}

static esp_err_t role_save(int idx)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    char k[24];
    if (s_role[idx].paired) {
        nvs_key(k, sizeof(k), idx, "mac");
        err = nvs_set_blob(h, k, s_role[idx].mac, sizeof(s_role[idx].mac));
        if (err == ESP_OK) {
            nvs_key(k, sizeof(k), idx, "key");
            err = nvs_set_blob(h, k, s_role[idx].lmk, sizeof(s_role[idx].lmk));
        }
    } else {
        nvs_key(k, sizeof(k), idx, "mac");
        nvs_erase_key(h, k);
        nvs_key(k, sizeof(k), idx, "key");
        nvs_erase_key(h, k);
        err = ESP_OK;
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void roles_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    char k[24];
    for (int i = 0; i < LINK_ROLE_COUNT; i++) {
        size_t len = sizeof(s_role[i].mac);
        nvs_key(k, sizeof(k), i, "mac");
        if (nvs_get_blob(h, k, s_role[i].mac, &len) != ESP_OK || len != sizeof(s_role[i].mac)) continue;
        len = sizeof(s_role[i].lmk);
        nvs_key(k, sizeof(k), i, "key");
        if (nvs_get_blob(h, k, s_role[i].lmk, &len) != ESP_OK || len != sizeof(s_role[i].lmk)) continue;
        s_role[i].paired = true;
    }
    nvs_close(h);
}

/* ---- init -------------------------------------------------------------- */

esp_err_t link_pair_init(void)
{
    memset(s_role, 0, sizeof(s_role));
    memset(s_cand, 0, sizeof(s_cand));
    memset(&s_pending, 0, sizeof(s_pending));

    /* The broadcast peer is added by espnow_link_init(), before this runs -
     * an unpaired role still needs it. Adding it again here would only log a
     * "already exists" warning. */

    roles_load();
    for (int i = 0; i < LINK_ROLE_COUNT; i++) {
        if (!s_role[i].paired) continue;
        if (peer_add_enc(s_role[i].mac, s_role[i].lmk) == ESP_OK) {
            ESP_LOGI(TAG, "%s paired %02X:%02X:%02X:%02X:%02X:%02X (encrypted)",
                     s_roleName[i], s_role[i].mac[0], s_role[i].mac[1], s_role[i].mac[2],
                     s_role[i].mac[3], s_role[i].mac[4], s_role[i].mac[5]);
        }
    }
    return ESP_OK;
}

/* Re-add the paired peers after the radio has been out of AP mode. A mode
 * change removes the AP interface, and every peer entry added on it goes with
 * it - a paired box would then silently drop back to broadcast, which is the
 * behaviour pairing exists to remove. Idempotent: peer_add_enc() deletes first.
 */
void link_pair_reassert(void)
{
    for (int i = 0; i < LINK_ROLE_COUNT; i++) {
        if (!s_role[i].paired) continue;
        peer_add_enc(s_role[i].mac, s_role[i].lmk);
    }
}

bool link_pair_paired(link_role_t role)
{
    if ((int)role >= LINK_ROLE_COUNT) return false;
    return s_role[role].paired;
}

const uint8_t *link_pair_mac(link_role_t role)
{
    if ((int)role >= LINK_ROLE_COUNT || !s_role[role].paired) return NULL;
    return s_role[role].mac;
}

bool link_pair_src_ok(link_role_t role, const uint8_t *mac)
{
    if ((int)role >= LINK_ROLE_COUNT) return false;
    if (!s_role[role].paired) return true;     /* un-provisioned: as before */
    return mac && memcmp(mac, s_role[role].mac, 6) == 0;
}

esp_err_t link_pair_send(link_role_t role, const void *data, size_t len)
{
    if ((int)role < LINK_ROLE_COUNT && s_role[role].paired) {
        return esp_now_send(s_role[role].mac, (const uint8_t *)data, len);
    }
    return esp_now_send(s_bcast, (const uint8_t *)data, len);
}

/* ---- window ------------------------------------------------------------ */

esp_err_t link_pair_start(uint32_t role_mask)
{
    if (!role_mask) return ESP_ERR_INVALID_ARG;
    uint8_t token[16];
    esp_fill_random(token, sizeof(token));   /* outside the spinlock */

    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < PAIR_CANDS; i++) {
        s_cand[i].role = 0xFF;
        memset(s_cand[i].mac, 0, 6);
    }
    s_winRoleMask = role_mask;
    s_winUntilMs = now_ms() + LINK_PAIR_WINDOW_MS;
    s_lastOpenMs = 0;
    memcpy(s_token, token, sizeof(token));
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "pairing window open for %u s (mask 0x%02X)",
             (unsigned)(LINK_PAIR_WINDOW_MS / 1000), (unsigned)role_mask);
    return ESP_OK;
}

void link_pair_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    s_winUntilMs = 0;
    s_winRoleMask = 0;
    portEXIT_CRITICAL(&s_mux);
}

bool link_pair_open(void)
{
    return (int32_t)(s_winUntilMs - now_ms()) > 0;
}

uint32_t link_pair_seconds_left(void)
{
    int32_t left = (int32_t)(s_winUntilMs - now_ms());
    return left > 0 ? (uint32_t)(left / 1000) : 0;
}

void link_pair_tick(void)
{
    uint32_t now = now_ms();

    if (s_pending.active) {
        /* 250 ms after the plaintext key went out, arm the new key and repeat
         * 0xE3 encrypted. The box already has the key from the first copy. */
        if (!s_pending.encDone && (int32_t)(now - s_pending.encAtMs) >= 0) {
            s_pending.encDone = true;
            peer_add_enc(s_pending.mac, s_pending.newKey);
            esp_now_send(s_pending.mac, s_pending.frame, sizeof(s_pending.frame));
        }
        if ((int32_t)(now - s_pending.untilMs) >= 0) {
            /* No ack: put the peer back so a failed attempt does not silently
             * kill a link that was working before the user pressed ACCEPT. */
            if (s_pending.hadOld) peer_add_enc(s_pending.mac, s_pending.oldKey);
            else esp_now_del_peer(s_pending.mac);
            ESP_LOGW(TAG, "no PAIR_ACK from %02X:%02X - reverted",
                     s_pending.mac[0], s_pending.mac[1]);
            s_pending.active = false;
        }
    }

    if (!link_pair_open()) {
        if (s_winRoleMask) {
            s_winRoleMask = 0;
            ESP_LOGI(TAG, "pairing window closed");
        }
        return;
    }
    if (s_lastOpenMs && (uint32_t)(now - s_lastOpenMs) < PAIR_OPEN_MS) return;
    s_lastOpenMs = now;

    uint8_t f[3 + 16];
    f[0] = F_PAIR_OPEN;
    f[1] = PAIR_VER;
    f[2] = (uint8_t)s_winRoleMask;
    memcpy(&f[3], s_token, 16);
    esp_now_send(s_bcast, f, sizeof(f));
}

/* ---- accept / forget --------------------------------------------------- */

esp_err_t link_pair_accept(link_role_t role, const uint8_t mac[6])
{
    if ((int)role >= LINK_ROLE_COUNT || !mac) return ESP_ERR_INVALID_ARG;
    if (!link_pair_open()) return ESP_ERR_INVALID_STATE;

    /* Only a device that actually answered in this window can be accepted:
     * otherwise anyone could name any MAC through the page. */
    bool seen = false;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < PAIR_CANDS; i++) {
        if (s_cand[i].role == (uint8_t)role && memcmp(s_cand[i].mac, mac, 6) == 0) { seen = true; break; }
    }
    portEXIT_CRITICAL(&s_mux);
    if (!seen) return ESP_ERR_NOT_FOUND;

    uint8_t newKey[16];
    esp_fill_random(newKey, sizeof(newKey));

    /* Everything that can block (WiFi API, RNG) happens BEFORE the critical
     * section: portENTER_CRITICAL is a spinlock with interrupts off, and both
     * of those take a mutex internally. */
    uint8_t frame[3 + 6 + 16 + 16];
    frame[0] = F_PAIR_KEY;
    frame[1] = PAIR_VER;
    frame[2] = (uint8_t)role;
    esp_wifi_get_mac(WIFI_IF_AP, &frame[3]);
    memcpy(&frame[9], s_token, 16);
    memcpy(&frame[25], newKey, 16);

    portENTER_CRITICAL(&s_mux);
    s_pending.active = true;
    s_pending.role = (uint8_t)role;
    memcpy(s_pending.mac, mac, 6);
    memcpy(s_pending.newKey, newKey, 16);
    s_pending.hadOld = s_role[role].paired;
    if (s_pending.hadOld) memcpy(s_pending.oldKey, s_role[role].lmk, 16);
    s_pending.encDone = false;
    s_pending.encAtMs = now_ms() + PAIR_ENC_MS;
    s_pending.untilMs = now_ms() + PAIR_ACK_WAIT_MS;
    memcpy(s_pending.frame, frame, sizeof(frame));
    bool hadOld = s_pending.hadOld;
    portEXIT_CRITICAL(&s_mux);

    /* A box that already holds a key has an encrypted peer entry, so this first
     * copy goes out encrypted with the OLD key and it decrypts it normally. A
     * virgin box needs a plaintext entry for the first copy. */
    if (!hadOld) peer_add_plain(mac);
    esp_err_t err = esp_now_send(mac, frame, sizeof(frame));
    if (err != ESP_OK) ESP_LOGE(TAG, "PAIR_KEY send rc=%d", err);

    ESP_LOGI(TAG, "PAIR_KEY -> %s %02X:%02X:%02X:%02X:%02X:%02X, waiting for ack",
             s_roleName[role], mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return ESP_OK;
}

esp_err_t link_pair_forget(link_role_t role)
{
    if ((int)role >= LINK_ROLE_COUNT) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    bool was = s_role[role].paired;
    uint8_t mac[6];
    memcpy(mac, s_role[role].mac, 6);
    memset(&s_role[role], 0, sizeof(s_role[role]));
    portEXIT_CRITICAL(&s_mux);

    if (was) {
        /* Tell the box, encrypted with the key it still holds; if it does not
         * arrive the box simply stops being heard, which is also fine. */
        uint8_t f[3 + 6];
        f[0] = F_PAIR_FORGET;
        f[1] = PAIR_VER;
        f[2] = (uint8_t)role;
        esp_wifi_get_mac(WIFI_IF_AP, &f[3]);
        esp_now_send(mac, f, sizeof(f));
        esp_now_del_peer(mac);
    }
    role_save((int)role);
    ESP_LOGI(TAG, "%s forgotten", s_roleName[role]);
    return ESP_OK;
}

/* ---- receive ----------------------------------------------------------- */

static void cand_add(uint8_t role, const uint8_t *mac)
{
    portENTER_CRITICAL(&s_mux);
    int free_slot = -1;
    for (int i = 0; i < PAIR_CANDS; i++) {
        if (s_cand[i].role == role && memcmp(s_cand[i].mac, mac, 6) == 0) {
            s_cand[i].ms = now_ms();
            portEXIT_CRITICAL(&s_mux);
            return;
        }
        if (free_slot < 0 && s_cand[i].role == 0xFF) free_slot = i;
    }
    if (free_slot >= 0) {
        s_cand[free_slot].role = role;
        memcpy(s_cand[free_slot].mac, mac, 6);
        s_cand[free_slot].ms = now_ms();
    }
    portEXIT_CRITICAL(&s_mux);
}

static void on_ack(uint8_t role, const uint8_t *mac)
{
    if (role >= LINK_ROLE_COUNT) {
        ESP_LOGW(TAG, "PAIR_ACK with role %u - ignored", role);
        return;
    }

    bool ok = false;
    bool dup = false;
    uint8_t key[16];
    portENTER_CRITICAL(&s_mux);
    if (s_pending.active && s_pending.role == role && memcmp(s_pending.mac, mac, 6) == 0) {
        s_pending.active = false;
        ok = true;
        memcpy(key, s_pending.newKey, 16);
        s_role[role].paired = true;
        memcpy(s_role[role].mac, mac, 6);
        memcpy(s_role[role].lmk, key, 16);
    } else if (s_role[role].paired && memcmp(s_role[role].mac, mac, 6) == 0) {
        /* The box repeats its ack 3x and the dash acts on the first one, so the
         * 2nd and 3rd are expected - not worth a warning. */
        dup = true;
    }
    portEXIT_CRITICAL(&s_mux);

    if (dup) return;
    if (!ok) {
        ESP_LOGW(TAG, "PAIR_ACK from an unexpected sender/role - ignored");
        return;
    }
    role_save((int)role);
    ESP_LOGI(TAG, "%s paired and verified", s_roleName[role]);

    /* One admin action done - close the window rather than leave it inviting. */
    link_pair_stop();
}

bool link_pair_frame(const uint8_t *src, const uint8_t *data, int len)
{
    if (!src || !data || len < 3) return false;

    switch (data[0]) {
    case F_PAIR_OPEN:
        return true;                       /* we are the only sender; ignore */

    case F_PAIR_REQ:
        if (len < 25 || data[1] != PAIR_VER) return true;
        if (!link_pair_open()) return true;
        if (memcmp(&data[9], s_token, 16) != 0) return true;   /* stale window */
        if (!(s_winRoleMask & data[2])) return true;           /* role not offered */
        cand_add(data[2], src);
        return true;

    case F_PAIR_ACK:
        if (len < 9 || data[1] != PAIR_VER) return true;
        on_ack(data[2], src);
        return true;

    case F_PAIR_KEY:      /* box -> dash only, never ours to act on */
    case F_PAIR_FORGET:
        return true;

    default:
        return false;
    }
}

/* ---- JSON for the page ------------------------------------------------- */

static const char *role_json(link_role_t r)
{
    static char buf[LINK_ROLE_COUNT][112];
    char *b = buf[r];
    if (s_role[r].paired) {
        snprintf(b, 112, "{\"id\":%d,\"name\":\"%s\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\"}",
                 (int)r, s_roleName[r], s_role[r].mac[0], s_role[r].mac[1], s_role[r].mac[2],
                 s_role[r].mac[3], s_role[r].mac[4], s_role[r].mac[5]);
    } else {
        snprintf(b, 112, "{\"id\":%d,\"name\":\"%s\",\"mac\":null}", (int)r, s_roleName[r]);
    }
    return b;
}

/* Append and clamp.
 *
 * snprintf() returns the length it WOULD have written, so an unchecked
 * `n += snprintf(out + n, sizeof(out) - n, ...)` underflows the size as soon as
 * the buffer fills and hands snprintf a huge bound - an out-of-bounds write. Not
 * reachable with three roles and four candidates today, but the page reads this
 * on every poll and a fourth role would not fail loudly, it would corrupt. */
static int jl_put(char *out, size_t cap, int n, const char *fmt, ...)
{
    if (n < 0) n = 0;
    if ((size_t)n >= cap) return (int)cap - 1;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(out + n, cap - (size_t)n, fmt, ap);
    va_end(ap);
    if (w < 0) return n;
    n += w;
    return (size_t)n >= cap ? (int)cap - 1 : n;
}

const char *link_pair_json(void)
{
    static char out[768];
    int n = jl_put(out, sizeof(out), 0, "{\"open\":%s,\"left\":%u,\"roles\":[",
                   link_pair_open() ? "true" : "false",
                   (unsigned)link_pair_seconds_left());
    for (int i = 0; i < LINK_ROLE_COUNT; i++)
        n = jl_put(out, sizeof(out), n, "%s%s", i ? "," : "", role_json((link_role_t)i));
    n = jl_put(out, sizeof(out), n, "],\"cands\":[");
    bool first = true;
    /* Snapshot under the lock, format outside: snprintf() is not a critical
     * section candidate. */
    cand_t c[PAIR_CANDS];
    portENTER_CRITICAL(&s_mux);
    memcpy(c, s_cand, sizeof(c));
    portEXIT_CRITICAL(&s_mux);
    for (int i = 0; i < PAIR_CANDS; i++) {
        if (c[i].role == 0xFF) continue;
        n = jl_put(out, sizeof(out), n,
                   "%s{\"role\":%u,\"name\":\"%s\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\"}",
                   first ? "" : ",", c[i].role,
                   c[i].role < LINK_ROLE_COUNT ? s_roleName[c[i].role] : "?",
                   c[i].mac[0], c[i].mac[1], c[i].mac[2],
                   c[i].mac[3], c[i].mac[4], c[i].mac[5]);
        first = false;
    }
    jl_put(out, sizeof(out), n, "]}");
    return out;
}
