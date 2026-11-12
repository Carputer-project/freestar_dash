#include "ota_relay.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "espnow_link.h"

static const char *TAG = "OTA-RELAY";

#define F_BEGIN  0xD1
#define F_DATA   0xD2
#define F_ACK    0xD3
#define F_END    0xD4

#define BEGIN_TRIES        7
#define BEGIN_WAIT_MS      3000    /* 7 x 3 s = 21 s: covers a 1-2 s erase plus
                                    * one lost frame, and gives up long enough
                                    * after that the box is plainly not answering */
#define CHUNK_TRIES        5
#define CHUNK_WAIT_MS      200
#define END_TRIES          3
#define END_WAIT_MS        1500
#define BOX_BACK_MS        30000   /* a box that restarts speaks within ~2 s;
                                    * 30 s is long enough to distinguish "slow
                                    * boot" from "bricked", and short enough
                                    * that a dead box does not hold the page */

typedef struct {
    uint16_t seq;
    uint8_t  status;
} relay_ack_t;

static QueueHandle_t s_ackQ;

/* ---- crc ---------------------------------------------------------------- */

static uint32_t crc32_of(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
    }
    return c ^ 0xFFFFFFFFu;
}

static uint16_t crc16_of(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
        }
    }
    return c;
}

static void wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static const char *role_name(link_role_t role)
{
    switch (role) {
    case LINK_ROLE_IOBOX:  return "iobox";
    case LINK_ROLE_PDB:    return "pdb";
    case LINK_ROLE_BRIDGE: return "bridge";
    default:               return "?";
    }
}

/* The role byte on the wire uses the box-side mask, not the dash's index, so
 * the constant in every box's ota_relay.cpp is the same number it already
 * passes to linkSecBegin(). */
static uint8_t role_mask(link_role_t role)
{
    switch (role) {
    case LINK_ROLE_IOBOX:  return 0x01;
    case LINK_ROLE_PDB:    return 0x02;
    case LINK_ROLE_BRIDGE: return 0x04;
    default:               return 0x00;
    }
}

/* ---- ack plumbing ------------------------------------------------------- */

void ota_relay_ack(uint16_t seq, uint8_t status)
{
    if (!s_ackQ) return;
    relay_ack_t a = { .seq = seq, .status = status };
    /* Never block the WiFi receive path for a status byte. */
    xQueueSend(s_ackQ, &a, 0);
}

static void flush_acks(void)
{
    if (!s_ackQ) return;
    relay_ack_t a;
    while (xQueueReceive(s_ackQ, &a, 0) == pdTRUE) { }
}

/* Returns the box's status, or -1 when nothing matching arrived in time. Acks
 * for other sequence numbers are discarded: stop-and-wait means only the chunk
 * in flight can be answered, so anything else is a late duplicate. */
static int wait_ack(uint16_t seq, uint32_t timeout_ms)
{
    if (!s_ackQ) return -1;
    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        relay_ack_t a;
        if (xQueueReceive(s_ackQ, &a, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (a.seq == seq) return a.status;
        }
    }
    return -1;
}

void ota_relay_init(void)
{
    if (!s_ackQ) s_ackQ = xQueueCreate(8, sizeof(relay_ack_t));
}

const char *ota_relay_status_text(uint8_t st)
{
    switch (st) {
    case OTA_RELAY_OK:          return "ok";
    case OTA_RELAY_BUSY:        return "box busy";
    case OTA_RELAY_WRITE_FAIL:  return "box flash write failed";
    case OTA_RELAY_BAD_DATA:    return "box rejected a chunk";
    case OTA_RELAY_VERIFY_FAIL: return "image check failed on the box";
    case OTA_RELAY_WRONG_ROLE:  return "image addressed to another board";
    default:                    return "unknown";
    }
}

/* ---- liveness ----------------------------------------------------------- */

uint32_t ota_relay_role_last_ms(link_role_t role)
{
    return espnow_link_role_last_ms(role);
}

bool ota_relay_alive_since(link_role_t role, uint32_t stamp, uint32_t timeout_ms)
{
    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        if ((uint32_t)(espnow_link_role_last_ms(role) - stamp) != 0) return true;
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    return false;
}

/* ---- sender ------------------------------------------------------------- */

esp_err_t ota_relay_send(link_role_t role, const uint8_t *img, size_t len,
                         ota_relay_progress_fn progress,
                         ota_relay_keepalive_fn keepalive)
{
    if (!img || len == 0) return ESP_ERR_INVALID_ARG;
    if ((int)role >= LINK_ROLE_COUNT) return ESP_ERR_INVALID_ARG;

    ota_relay_init();
    if (!s_ackQ) return ESP_ERR_NO_MEM;

    if (!link_pair_paired(role)) {
        ESP_LOGE(TAG, "%s: not paired - pair it from the page first", role_name(role));
        return ESP_ERR_INVALID_STATE;
    }

    const uint32_t nchunks = (uint32_t)((len + OTA_RELAY_CHUNK - 1) / OTA_RELAY_CHUNK);
    if (nchunks >= OTA_RELAY_SEQ_BEGIN) {
        ESP_LOGE(TAG, "%s: image too large for the chunk index", role_name(role));
        return ESP_ERR_INVALID_SIZE;
    }
    const uint32_t crc = crc32_of(img, len);

    ESP_LOGI(TAG, "%s: sending %u bytes in %u chunks (crc %08lx)",
             role_name(role), (unsigned)len, (unsigned)nchunks, (unsigned long)crc);

    /* ---- BEGIN ---- */
    uint8_t b[12];
    b[0] = F_BEGIN;
    b[1] = role_mask(role);
    wr16(b + 2, (uint16_t)nchunks);
    wr32(b + 4, (uint32_t)len);
    wr32(b + 8, crc);

    int st = -1;
    for (int i = 0; i < BEGIN_TRIES; i++) {
        if (keepalive && !keepalive()) return ESP_ERR_INVALID_STATE;
        flush_acks();
        link_pair_send(role, b, sizeof(b));
        st = wait_ack(OTA_RELAY_SEQ_BEGIN, BEGIN_WAIT_MS);
        if (st >= 0) break;
        ESP_LOGW(TAG, "%s: no BEGIN ack (%d/%d)", role_name(role), i + 1, BEGIN_TRIES);
    }
    if (st < 0) {
        ESP_LOGE(TAG, "%s: stopped answering before the transfer started", role_name(role));
        return ESP_ERR_TIMEOUT;
    }
    if (st != OTA_RELAY_OK) {
        ESP_LOGE(TAG, "%s: refused the image (%s)", role_name(role),
                 ota_relay_status_text((uint8_t)st));
        return ESP_ERR_INVALID_STATE;
    }

    /* ---- DATA ---- */
    uint32_t lastReport = 0;
    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    for (uint32_t i = 0; i < nchunks; i++) {
        const size_t off = (size_t)i * OTA_RELAY_CHUNK;
        size_t n = len - off;
        if (n > OTA_RELAY_CHUNK) n = OTA_RELAY_CHUNK;

        uint8_t f[5 + OTA_RELAY_CHUNK];
        f[0] = F_DATA;
        wr16(f + 1, (uint16_t)i);
        wr16(f + 3, crc16_of(img + off, n));
        memcpy(f + 5, img + off, n);

        bool done = false;
        int last = -1;
        for (int t = 0; t < CHUNK_TRIES; t++) {
            if (keepalive && !keepalive()) return ESP_ERR_INVALID_STATE;
            if (link_pair_send(role, f, 5 + n) != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            last = wait_ack((uint16_t)i, CHUNK_WAIT_MS);
            if (last == OTA_RELAY_OK) { done = true; break; }
        }
        if (!done) {
            ESP_LOGE(TAG, "%s: chunk %u failed (%s)", role_name(role), (unsigned)i,
                     last < 0 ? "no ack" : ota_relay_status_text((uint8_t)last));
            return ESP_ERR_INVALID_RESPONSE;
        }

        const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        if (now - lastReport >= 1000 || i + 1 == nchunks) {
            lastReport = now;
            const uint32_t secs = (now - t0) / 1000;
            ESP_LOGI(TAG, "%s: %u/%u chunks, %u s elapsed", role_name(role),
                     (unsigned)(i + 1), (unsigned)nchunks, (unsigned)secs);
        }
        if (progress) progress(off + n, len);
    }

    /* ---- END ---- */
    uint8_t e[9];
    e[0] = F_END;
    wr32(e + 1, (uint32_t)len);
    wr32(e + 5, crc);

    /* Everything after this point is the box shutting down, so the liveness
     * clock starts here: only a frame timestamped later than this proves the
     * new image actually booted. */
    const uint32_t endStamp = espnow_link_role_last_ms(role);

    st = -1;
    for (int i = 0; i < END_TRIES; i++) {
        flush_acks();
        link_pair_send(role, e, sizeof(e));
        st = wait_ack(OTA_RELAY_SEQ_END, END_WAIT_MS);
        if (st >= 0) break;
    }
    if (st < 0) {
        /* The box may have committed and restarted before its ack got out, so
         * this is not proof of failure - the liveness wait below decides. */
        ESP_LOGW(TAG, "%s: no END ack - checking whether it comes back", role_name(role));
    } else if (st != OTA_RELAY_OK) {
        ESP_LOGE(TAG, "%s: commit failed (%s)", role_name(role),
                 ota_relay_status_text((uint8_t)st));
        return ESP_ERR_INVALID_RESPONSE;
    } else {
        ESP_LOGI(TAG, "%s: image accepted, box restarting", role_name(role));
    }

    if (!ota_relay_alive_since(role, endStamp, BOX_BACK_MS)) {
        ESP_LOGE(TAG, "%s: silent after the update - it did not come back",
                 role_name(role));
        return ESP_ERR_TIMEOUT;
    }
    ESP_LOGI(TAG, "%s: back on the air", role_name(role));
    return ESP_OK;
}
