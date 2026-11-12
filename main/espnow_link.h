#ifndef ESPNOW_LINK_H
#define ESPNOW_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "link_pair.h"

esp_err_t espnow_link_init(void);

/* The dash's provisioning/update AP (self-hosted, no internet needed). */
const char *espnow_link_ap_ssid(void);
const char *espnow_link_ap_pass(void);
esp_err_t espnow_link_set_ap_pass(const char *pass);

/* ---- OTA network window ------------------------------------------------
 *
 * The radio is single-mode: joining a router means leaving the AP, and an
 * ESP-NOW peer added on WIFI_IF_AP cannot transmit while that interface is
 * down. Rather than let every frame fail while the updater runs, the link is
 * explicitly paused: the TX task idles and send_cmd() returns INVALID_STATE.
 *
 * The boxes treat a silent link as stale and hold their last state, so this
 * must only ever be entered while the car is parked (the updater gates it).
 * resume_ap() re-adds the broadcast peer and every paired unicast peer,
 * because mode changes tear the peer table down with the interface. */
esp_err_t espnow_link_pause_ap(void);
esp_err_t espnow_link_resume_ap(void);
bool      espnow_link_paused(void);

/* Send a command string to the iobox3 via ESP-NOW 0xC0 frame. */
esp_err_t espnow_link_send_cmd(char key, const char *val);

/* Number of 0xB0 status frames received from the iobox3. */
uint32_t espnow_link_rx_status_count(void);

/* Last time ANY frame arrived from `role` (0xB0 / 0xE0 / 0xC1 / relay ack).
 * The OTA relay uses it to tell "the box came back from its own restart" from
 * "the box is still down". 0 when nothing has ever been heard. */
uint32_t espnow_link_role_last_ms(link_role_t role);

#endif