#include "sd_datalogger.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <sys/unistd.h>
#include <time.h>
#include <inttypes.h>
#include <dirent.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "esp_rom_sys.h"

#include "can_rx.h"
#include "espnow_link.h"
#include "waveshare_rgb_lcd_port.h"

static const char *TAG = "sdlog";

#define SD_PIN_MOSI 11
#define SD_PIN_MISO 13
#define SD_PIN_CLK 12

static sdmmc_card_t *s_card = NULL;
static bool s_mounted = false;
static TaskHandle_t s_log_task = NULL;
static TaskHandle_t s_bootlog_task = NULL;
static bool s_logging = false;
static char s_open_run_name[64] = "";
static char s_open_boot_name[64] = "";

// Boot log capture
static vprintf_like_t s_orig_vprintf = NULL;
static char s_bootlog_ring[16384];
static volatile uint32_t s_ring_head = 0;
static volatile uint32_t s_ring_tail = 0;
static volatile uint32_t s_ring_dropped = 0;
static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_hook_installed = false;

static int sdlog_vprintf(const char *fmt, va_list args)
{
    int ret = 0;
    if (s_orig_vprintf) {
        va_list args_copy;
        va_copy(args_copy, args);
        ret = s_orig_vprintf(fmt, args_copy);
        va_end(args_copy);
    }
    
    // Copy to ring buffer (non-blocking)
    char buf[256];
    va_list args_copy2;
    va_copy(args_copy2, args);
    int len = vsnprintf(buf, sizeof(buf), fmt, args_copy2);
    va_end(args_copy2);
    if (len <= 0) return ret;
    if (len >= (int)sizeof(buf)) len = sizeof(buf) - 1;
    
    portENTER_CRITICAL(&s_ring_mux);
    uint32_t head = s_ring_head;
    uint32_t tail = s_ring_tail;
    uint32_t free = (tail + sizeof(s_bootlog_ring) - head - 1) % sizeof(s_bootlog_ring);
    if ((uint32_t)len < free) {
        for (int i = 0; i < len; i++) {
            s_bootlog_ring[head] = buf[i];
            head = (head + 1) % sizeof(s_bootlog_ring);
        }
        s_ring_head = head;
    } else {
        s_ring_dropped++;
    }
    portEXIT_CRITICAL(&s_ring_mux);
    
    return ret;
}

static int get_next_run_num(void)
{
    DIR *dir = opendir(SD_LOG_DIR);
    if (!dir) return 1;
    int max_num = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (strncasecmp(ent->d_name, "run_", 4) == 0 && strlen(ent->d_name) >= 12) {
            int num = atoi(ent->d_name + 4);
            if (num > max_num) max_num = num;
        }
    }
    closedir(dir);
    return max_num + 1;
}

static void cleanup_old_logs(void)
{
    DIR *dir = opendir(SD_LOG_DIR);
    if (!dir) return;

    typedef struct { char name[64]; int num; } logentry_t;
    logentry_t *runs = calloc(100, sizeof(logentry_t));
    logentry_t *boots = calloc(100, sizeof(logentry_t));
    int nrun = 0, nboot = 0;

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (!(strcasestr(ent->d_name, ".csv") || strcasestr(ent->d_name, ".log"))) continue;

        if (strncasecmp(ent->d_name, "run_", 4) == 0 && strlen(ent->d_name) >= 8) {
            if (nrun < 100) {
                strncpy(runs[nrun].name, ent->d_name, 63);
                runs[nrun].name[63] = '\0';
                runs[nrun].num = atoi(ent->d_name + 4);
                nrun++;
            }
        } else if (strncasecmp(ent->d_name, "boot", 4) == 0 && strlen(ent->d_name) >= 8) {
            if (nboot < 100) {
                strncpy(boots[nboot].name, ent->d_name, 63);
                boots[nboot].name[63] = '\0';
                boots[nboot].num = atoi(ent->d_name + 4);
                nboot++;
            }
        }
    }
    closedir(dir);

    if (nrun > 30) {
        for (int i = 0; i < nrun - 1; i++)
            for (int j = i + 1; j < nrun; j++)
                if (runs[i].num > runs[j].num) { logentry_t t = runs[i]; runs[i] = runs[j]; runs[j] = t; }
        for (int i = 0; i < nrun - 30; i++) {
            if (s_open_run_name[0] && strcasecmp(runs[i].name, s_open_run_name) == 0) continue;
            char path[160];
            snprintf(path, sizeof(path), "%s/%.63s", SD_LOG_DIR, runs[i].name);
            unlink(path);
        }
    }
    if (nboot > 30) {
        for (int i = 0; i < nboot - 1; i++)
            for (int j = i + 1; j < nboot; j++)
                if (boots[i].num > boots[j].num) { logentry_t t = boots[i]; boots[i] = boots[j]; boots[j] = t; }
        for (int i = 0; i < nboot - 30; i++) {
            if (s_open_boot_name[0] && strcasecmp(boots[i].name, s_open_boot_name) == 0) continue;
            char path[160];
            snprintf(path, sizeof(path), "%s/%.63s", SD_LOG_DIR, boots[i].name);
            unlink(path);
        }
    }

    free(runs);
    free(boots);
}

static void bootlog_task(void *arg)
{
    (void)arg;
    // Wait for card mount
    int tries = 0;
    while (!s_mounted && tries < 100) {
        vTaskDelay(pdMS_TO_TICKS(100));
        tries++;
    }
    if (!s_mounted) {
        vTaskDelete(NULL);
        return;
    }
    
    struct stat st = {0};
    if (stat(SD_LOG_DIR, &st) == -1) {
        mkdir(SD_LOG_DIR, 0755);
    }
    
    int boot_num = 1;
    DIR *dir = opendir(SD_LOG_DIR);
    if (dir) {
        int max_num = 0;
        struct dirent *ent;
        while ((ent = readdir(dir)) != NULL) {
            if (strncasecmp(ent->d_name, "boot", 4) == 0 && strlen(ent->d_name) >= 12) {
                int num = atoi(ent->d_name + 4);
                if (num > max_num) max_num = num;
            }
        }
        closedir(dir);
        boot_num = max_num + 1;
    }
    
    char path[128];
    snprintf(path, sizeof(path), "%s/boot%04d.log", SD_LOG_DIR, boot_num);
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        vTaskDelete(NULL);
        return;
    }
    snprintf(s_open_boot_name, sizeof(s_open_boot_name), "boot%04d.log", boot_num);
    
    uint32_t last_sync = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    while (1) {
        char local[256];
        bool wrote = false;
        // Drain the ring in chunks of at most 256 bytes under the lock,
        // then fwrite outside the lock. Never call stdio under the lock.
        for (;;) {
            size_t n = 0;
            portENTER_CRITICAL(&s_ring_mux);
            uint32_t tail = s_ring_tail;
            uint32_t head = s_ring_head;
            if (tail != head) {
                uint32_t cap = (uint32_t)sizeof(local);
                // compute contiguous bytes available from tail to head (or wrap)
                uint32_t avail;
                if (head > tail) avail = head - tail;
                else avail = (uint32_t)sizeof(s_bootlog_ring) - tail;
                if (avail > cap) avail = cap;
                // also clamp to ring size
                for (uint32_t i = 0; i < avail; i++) {
                    local[i] = s_bootlog_ring[(tail + i) % sizeof(s_bootlog_ring)];
                }
                n = avail;
                s_ring_tail = (tail + avail) % sizeof(s_bootlog_ring);
            }
            portEXIT_CRITICAL(&s_ring_mux);
            if (n == 0) break;
            fwrite(local, 1, n, f);
            wrote = true;
        }
        if (wrote) fflush(f);
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        if (now - last_sync >= 1) {
            fsync(fileno(f));
            last_sync = now;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void sd_log_task(void *arg)
{
    (void)arg;
    struct stat st = {0};
    if (stat(SD_LOG_DIR, &st) == -1) {
        mkdir(SD_LOG_DIR, 0755);
    }
    
    int run_num = get_next_run_num();
    char path[128];
    snprintf(path, sizeof(path), "%s/run_%04d.csv", SD_LOG_DIR, run_num);
    
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open log file");
        s_logging = false;
        vTaskDelete(NULL);
        return;
    }
    snprintf(s_open_run_name, sizeof(s_open_run_name), "run_%04d.csv", run_num);
    
    fprintf(f, "time_ms,rpm,map,clt,mat,tps,batt,afr,baro,ignAdv10,fuelTbl,launchArmed,launchActive,speedMph,fanMode,iacMode,buzzerOn,gas,highBeam,indL,indR,canOk,sdbOk,ioboxOk,bstTargKpa,revLimOn,syncLossReason,iacstep,iacDuty,resetReason\n");
    fflush(f);
    
    uint32_t start_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    uint32_t last_sync = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    while (s_logging && s_mounted) {
        dash_data_t d = {0};
        can_rx_get_data_copy(&d);
        uint32_t t = (uint32_t)(esp_timer_get_time() / 1000ULL) - start_ms;
        fprintf(f, "%lu,%u,%d,%d,%d,%d,%d,%d,%d,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%u,%d,%u,%u\n",
                (unsigned long)t, d.rpm, d.map, d.clt, d.mat, d.tps, d.batt, d.afr, d.baro, (long)d.sparkAdv10,
                (unsigned)d.fuelTable, d.launchArmed ? 1u : 0u, d.launchActive ? 1u : 0u,
                (unsigned)d.speedMph, (unsigned)d.fanMode, (unsigned)d.iacMode,
                d.buzzerOn ? 1u : 0u, (unsigned)can_rx_get_gas(),
                d.highBeam ? 1u : 0u, d.indL ? 1u : 0u, d.indR ? 1u : 0u,
                d.canOk ? 1u : 0u, d.sdbOk ? 1u : 0u, d.ioboxOk ? 1u : 0u,
                (int)d.bstTargKpa, d.revLimOn ? 1u : 0u, (unsigned)d.syncLossReason,
                (int)d.iacstep, (unsigned)can_rx_get_iac_duty(), (unsigned)d.resetReason);
        fflush(f);
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        if (now - last_sync >= 1) {
            fsync(fileno(f));
            last_sync = now;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    fclose(f);
    s_open_run_name[0] = '\0';
    cleanup_old_logs();
    s_logging = false;
    vTaskDelete(NULL);
}

void sd_datalogger_early_init(void)
{
    if (s_hook_installed) {
        return;
    }
    s_orig_vprintf = esp_log_set_vprintf(sdlog_vprintf);
    s_hook_installed = true;
}

esp_err_t sd_datalogger_init(void)
{
    if (s_mounted) {
        return ESP_OK;
    }
    
    if (!s_hook_installed) {
        s_orig_vprintf = esp_log_set_vprintf(sdlog_vprintf);
        s_hook_installed = true;
    }
    if (s_bootlog_task == NULL) {
        xTaskCreatePinnedToCore(bootlog_task, "bootlog", 6144, NULL, 2, &s_bootlog_task, tskNO_AFFINITY);
    }
    
    esp_err_t ret = waveshare_sd_cs_enable();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SD CS enable failed");
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = 10000;
    
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SD_PIN_MOSI,
        .miso_io_num = SD_PIN_MISO,
        .sclk_io_num = SD_PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };
    ret = spi_bus_initialize(host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SPI bus init failed");
        return ret;
    }
    
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = host.slot;
    slot_config.gpio_cs = GPIO_NUM_NC;
    
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };
    
    ret = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, &mount_config, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    s_mounted = true;
    ESP_LOGI(TAG, "SD card mounted at %s", SD_MOUNT_POINT);
    sdmmc_card_print_info(stdout, s_card);
    return ESP_OK;
}

esp_err_t sd_datalogger_start(void)
{
    if (!s_mounted) {
        esp_err_t ret = sd_datalogger_init();
        if (ret != ESP_OK) {
            return ret;
        }
    }
    if (s_logging) {
        return ESP_OK;
    }
    s_logging = true;
    xTaskCreatePinnedToCore(sd_log_task, "sdlog", 6144, NULL, 2, &s_log_task, tskNO_AFFINITY);
    cleanup_old_logs();
    return ESP_OK;
}

void sd_datalogger_stop(void)
{
    s_logging = false;
    if (s_log_task) {
        vTaskDelay(pdMS_TO_TICKS(200));
        s_log_task = NULL;
    }
}

bool sd_datalogger_mounted(void)
{
    return s_mounted;
}
