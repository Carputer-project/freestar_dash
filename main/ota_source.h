#ifndef OTA_SOURCE_H
#define OTA_SOURCE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

/* Update source: GitHub Releases.
 *
 * The dash joins a WiFi network the OWNER provisioned into NVS, fetches a
 * small manifest over TLS, and downloads the release assets named by it.
 * Nothing about a particular network is compiled in - this firmware ships to
 * other people's cars, so an SSID or password in the binary would be wrong for
 * every buyer but one.
 *
 * The self-hosted AP page (ota_update.c) stays as the fallback for a car with
 * no internet: same image, same verification, delivered from a phone instead.
 */

#define OTA_URL_MAX     256
#define OTA_VER_MAX     24
#define OTA_SHA_HEX     65      /* 64 hex chars + NUL */

/* One firmware image described by the manifest. */
typedef struct {
    char     version[OTA_VER_MAX];
    uint32_t size;
    char     sha256[OTA_SHA_HEX];   /* empty = size check only */
    char     url[OTA_URL_MAX];
    bool     present;
} ota_asset_t;

enum {
    OTA_IMG_DASH = 0,
    OTA_IMG_IOBOX,
    OTA_IMG_PDB,
    OTA_IMG_BRIDGE,
    OTA_IMG_COUNT
};

#define OTA_IMG_MASK(i)  (1u << (i))

typedef struct {
    char        tag[OTA_VER_MAX];         /* release tag, e.g. "v1.5.0" */
    ota_asset_t img[OTA_IMG_COUNT];
} ota_manifest_t;

typedef enum {
    OTA_ST_IDLE = 0,
    OTA_ST_JOIN,
    OTA_ST_MANIFEST,
    OTA_ST_DOWNLOAD,
    OTA_ST_VERIFY,
    OTA_ST_FLASH,
    OTA_ST_OK,
    OTA_ST_FAIL
} ota_stage_t;

/* One-shot status, polled by the HTTP handler. Single writer (the OTA task),
 * many readers, no tearing that matters: every field is a word or a string
 * that is only replaced at a stage boundary. */
typedef struct {
    ota_stage_t stage;
    int         img;          /* OTA_IMG_* currently being fetched */
    size_t      done;
    size_t      total;
    char        msg[96];
    char        newver[OTA_VER_MAX];
    bool        update_available;
    bool        busy;
} ota_status_t;

const char *ota_img_name(int idx);

/* Version the running firmware reports. Empty when the build carries no
 * version, which is treated as "always different". */
const char *ota_running_version(int idx);

/* ---- network provisioning (NVS namespace "net") ------------------------ */
esp_err_t ota_net_set(const char *ssid, const char *pass);
esp_err_t ota_net_clear(void);
bool      ota_net_configured(void);
esp_err_t ota_net_ssid(char *out, size_t cap);

/* ---- operations -------------------------------------------------------- */

/* One-time: status mutex + event group. Idempotent. Called from
 * ota_update_init() so no handler ever runs before it. */
esp_err_t ota_git_init(void);

/* Both are ASYNC: a TLS handshake plus a download does not fit in the httpd
 * task's stack or its time budget, so each spawns a worker and returns at once.
 * Poll ota_git_status() for progress. /git on the page does exactly that. */

/* Join, fetch + parse the manifest, compare versions, restore AP. */
esp_err_t ota_git_check(void);

/* Join -> manifest -> download + verify -> restore AP -> install.
 * `mask` selects which images to fetch (OTA_IMG_MASK(n)). Only the dash can
 * install itself here; a box image is downloaded and verified so the relay can
 * consume it, which is a separate stage. */
esp_err_t ota_git_install(uint32_t mask);

void ota_git_status(ota_status_t *out);

/* Last successfully parsed manifest (NULL before the first check). */
const ota_manifest_t *ota_git_manifest(void);

/* Verified image held in PSRAM after a successful download. NULL if absent. */
const uint8_t *ota_git_image(int idx, size_t *len);
void           ota_git_free_images(void);

/* Free one held image. The install path relays a box image and then drops it:
 * PSRAM is shared with the display, so a release that carries all four images
 * must not keep the finished ones resident. */
void           ota_git_free_image(int idx);

#endif
