#ifndef LINK_PAIR_H
#define LINK_PAIR_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/* ESP-NOW pairing + link security.  Protocol: how_to_md_files/espnow_pairing_protocol.md
 *
 * The link used to be broadcast, unencrypted, with no sender filter, so any
 * ESP32 in range could send the iobox `F 0` / `I 0` / `B 0` / `Q W 90`. This
 * module makes every dash -> box frame unicast and AES-encrypted with a
 * per-box key, and only accepts a role's frames from that role's paired MAC.
 *
 * The key is handed over once, in the clear, inside a window the user opens
 * from the pairing page. That is WPS by design - see the protocol doc for the
 * exact limitation before claiming this is secure. */

typedef enum {
    LINK_ROLE_IOBOX = 0,
    LINK_ROLE_PDB   = 1,
    LINK_ROLE_BRIDGE= 2,
    LINK_ROLE_COUNT = 3
} link_role_t;

#define LINK_ROLE_MASK_IOBOX  0x01u
#define LINK_ROLE_MASK_PDB    0x02u
#define LINK_ROLE_MASK_BRIDGE 0x04u

#define LINK_PAIR_WINDOW_MS   120000u

esp_err_t link_pair_init(void);

bool link_pair_paired(link_role_t role);
const uint8_t *link_pair_mac(link_role_t role);       /* NULL when not paired */

/* Sender check: true when the frame may be attributed to `role`. A role that
 * is not paired accepts any sender, which is what keeps an un-provisioned
 * stack working exactly as it does today. */
bool link_pair_src_ok(link_role_t role, const uint8_t *mac);

/* Send to a role: unicast + encrypted when paired, broadcast when not. */
esp_err_t link_pair_send(link_role_t role, const void *data, size_t len);

/* Handle the pairing frame set (0xE1..0xE5). Returns true when the frame was
 * consumed and must not be passed to the normal frame decoders. */
bool link_pair_frame(const uint8_t *src, const uint8_t *data, int len);

/* Called from the link TX task: re-broadcasts 0xE1 while a window is open and
 * expires a pending accept. */
void link_pair_tick(void);

/* Re-add every paired peer to ESP-NOW. Needed after the radio leaves AP mode
 * for an OTA window: the AP interface is torn down and its peer entries go
 * with it, so a paired box would otherwise silently fall back to broadcast. */
void link_pair_reassert(void);

/* Window + page API. */
esp_err_t link_pair_start(uint32_t role_mask);
void      link_pair_stop(void);
bool      link_pair_open(void);
uint32_t  link_pair_seconds_left(void);
esp_err_t link_pair_accept(link_role_t role, const uint8_t mac[6]);
esp_err_t link_pair_forget(link_role_t role);

/* JSON for GET /pair - includes roles, window and discovered candidates. */
const char *link_pair_json(void);

#endif
