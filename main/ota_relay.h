#ifndef OTA_RELAY_H
#define OTA_RELAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "link_pair.h"

/* ESP-NOW OTA relay - DASH SIDE (sender).
 *
 * The dash is the only board with an internet path, so it holds the verified
 * image. The boxes have no reason to reach the network themselves: they sit in
 * the engine bay with no credentials and no display. This module pushes the
 * image the dash already downloaded and SHA-256-checked to one box over the
 * existing encrypted ESP-NOW link.
 *
 * ORDER MATTERS: the boxes are updated FIRST, the dash LAST. A dash that
 * reboots onto a new version while the box still runs the old one is a dash
 * that may not understand its own box. A box that reboots and comes back to a
 * dash that is about to reboot is harmless - it just re-links.
 *
 * ---- wire format (identical constants in every box's src/ota_relay.cpp) ----
 *
 *   0xD1 BEGIN  dash->box  [D1][role u8][nchunks u16 LE][size u32][crc32 u32]
 *   0xD2 DATA   dash->box  [D2][seq u16 LE][crc16 u16][payload 1..200]
 *   0xD3 ACK    box->dash  [D3][seq u16 LE][status u8]
 *   0xD4 END    dash->box  [D4][size u32][crc32 u32]
 *
 * The role byte is what makes this safe on an unpaired (broadcast) link: a
 * PDB image addressed to role 2 is dropped by the iobox, so a mis-selected
 * image cannot be written into the wrong board's flash.
 *
 * ACK sequence numbers 0xFFFE / 0xFFFF mean "the BEGIN was accepted" and "the
 * image was committed". BEGIN needs an ack of its own because Update.begin()
 * erases the idle slot on the box, which takes 1-2 s and cannot run inside the
 * ESP-NOW receive callback.
 *
 * Stop-and-wait: one chunk in flight, ack or retransmit. 200 B per frame with a
 * 5-byte header stays under the 250 B ESP-NOW payload limit even with the
 * per-peer LMK encryption applied. At ~10 ms per chunk an 800 KB box image
 * takes a bit under a minute.
 */

#define OTA_RELAY_CHUNK      200
#define OTA_RELAY_SEQ_BEGIN  0xFFFEu
#define OTA_RELAY_SEQ_END    0xFFFFu

/* ACK status byte. */
enum {
    OTA_RELAY_OK          = 0,
    OTA_RELAY_BUSY        = 1,   /* box already relaying / committed recently */
    OTA_RELAY_WRITE_FAIL  = 2,   /* Update.write() or begin() failed */
    OTA_RELAY_BAD_DATA    = 3,   /* wrong sequence or chunk CRC mismatch */
    OTA_RELAY_VERIFY_FAIL = 4,   /* whole-image CRC mismatch or end() failed */
    OTA_RELAY_WRONG_ROLE  = 5,   /* image not addressed to this board */
};

typedef void (*ota_relay_progress_fn)(size_t done, size_t total);

/* Called between chunks. Return false to abort (engine started, page closed).
 * Checked often enough that a relay cannot run away if the car is driven. */
typedef bool (*ota_relay_keepalive_fn)(void);

/* Creates the ack queue. Idempotent; called from ota_git_init(). */
void ota_relay_init(void);

/* Feed every 0xD3 frame here from the link receive callback. Only acks from a
 * role's paired MAC reach this - the check lives in espnow_link.c. */
void ota_relay_ack(uint16_t seq, uint8_t status);

/* Send one verified image to one paired box and wait for it to restart.
 *
 * Blocks for as long as the transfer takes (tens of seconds). Requires the
 * role to be paired: a broadcast writes 800 KB into whatever is listening,
 * and an unacknowledged transfer cannot be retried, so it is refused. */
esp_err_t ota_relay_send(link_role_t role, const uint8_t *img, size_t len,
                         ota_relay_progress_fn progress,
                         ota_relay_keepalive_fn keepalive);

/* "Did the box come back?" - the last time any frame arrived from that role,
 * and a wait for a frame newer than a stamp taken before the restart. */
uint32_t ota_relay_role_last_ms(link_role_t role);
bool     ota_relay_alive_since(link_role_t role, uint32_t stamp, uint32_t timeout_ms);

const char *ota_relay_status_text(uint8_t st);

#endif
