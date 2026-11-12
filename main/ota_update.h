#ifndef OTA_UPDATE_H
#define OTA_UPDATE_H

#include "esp_err.h"

/* Self-hosted firmware update + provisioning page.
 *
 * Runs an HTTP server on the dash's own AP (http://192.168.4.1/) after
 * espnow_link_init() has brought the interface up. Call it after
 * espnow_link_init() and after can_rx_init() (the engine-off gate reads CAN).
 *
 * Returns ESP_ERR_NOT_SUPPORTED when the running partition table has no idle
 * OTA slot - that is exactly what a build made against the old
 * partitions_singleapp_large.csv looks like, and it must not advertise an
 * update page it cannot honour. */
esp_err_t ota_update_init(void);

#endif
