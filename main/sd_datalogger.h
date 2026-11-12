#ifndef SD_DATALOGGER_H
#define SD_DATALOGGER_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SD_MOUNT_POINT "/sdcard"
#define SD_LOG_DIR SD_MOUNT_POINT "/dash"

void sd_datalogger_early_init(void);
esp_err_t sd_datalogger_init(void);
esp_err_t sd_datalogger_start(void);
void sd_datalogger_stop(void);
bool sd_datalogger_mounted(void);

#ifdef __cplusplus
}
#endif

#endif
