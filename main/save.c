#include "global.h"

static const char *TAG_SD  = "SD";
static const char *TAG_LFS = "LittleFS";
static const char *TAG_NVS = "NVS";

/* SD & LITTLEFS CONFIG */
#define SD_MAX_FILES    5
#define SD_BUFFER_SIZE  4096
#define SD_UNIT_SIZE    32 * 1024
#define LFS_BUFFER_SIZE 512
#define LFS_MAX_FLASH   0.9 // Maximum percentage of flash to be used by littlefs
#define FILENAME_LENGTH 32

#define QUEUE_STOP_THRESHOLD_MS 100

/* ========================================================================== */
/*                              STORAGE HELPERS                               */
/* ========================================================================== */

esp_err_t storage_sd_mount(sdmmc_card_t **card, int max_files) {
    /* SPI host driver (max frequency set to 20MHz) */
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();

    /* SD SPI device config */
    sdspi_device_config_t sd_cfg = {
        .host_id          = SPI2_HOST,
        .gpio_cs          = SD_CS,
        .gpio_cd          = SDSPI_SLOT_NO_CD,
        .gpio_wp          = SDSPI_SLOT_NO_WP,
        .gpio_int         = GPIO_NUM_NC,
        .gpio_wp_polarity = SDSPI_IO_ACTIVE_LOW,
        .duty_cycle_pos   = 0,
        .wait_for_miso    = 0,
    };

    /* Options for mounting file system */
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files              = max_files,
        .allocation_unit_size   = SD_UNIT_SIZE,
    };

    return esp_vfs_fat_sdspi_mount(SD_MOUNT, &host, &sd_cfg, &mount_cfg, card);
}

esp_err_t storage_lfs_mount(void) {
    esp_vfs_littlefs_conf_t littlefs_cfg = {
        .base_path              = LFS_MOUNT,
        .partition_label        = LFS_LABEL,
        .format_if_mount_failed = true,
        .dont_mount             = false,
    };

    return esp_vfs_littlefs_register(&littlefs_cfg);
}

/* Write a placeholder header; it is rewritten with the final counters by log_header_finalize() */
static bool log_header_begin(FILE *f, file_header_t *hdr, uint32_t magic) {
    *hdr = (file_header_t){
        .magic        = magic,
        .version      = FILE_VERSION,
        .header_size  = sizeof(file_header_t),
        .sample_size  = sizeof(save_t),
        .flags        = 0,
        .timestamp    = (uint32_t)(esp_timer_get_time() / 1000),
        .sample_count = 0,
        .b4_index     = FILE_B4_NONE,
        .b4_count     = 0,
    };
    return fwrite(hdr, 1, sizeof(file_header_t), f) == sizeof(file_header_t);
}

static bool log_header_finalize(FILE *f, file_header_t *hdr) {
    hdr->flags |= FILE_FLAG_FINALIZED;
    if (fflush(f) != 0 || fseek(f, 0, SEEK_SET) != 0)
        return false;
    bool ok = fwrite(hdr, 1, sizeof(file_header_t), f) == sizeof(file_header_t);
    fflush(f);
    return ok;
}

/* Build "<base>/<prefix><N>.bin" with the first N >= *counter that does not exist yet */
static void log_next_free_name(char *out, const char *base, const char *prefix, uint32_t *counter) {
    struct stat st;
    for (uint32_t tries = 0; tries < 1000; ++tries) {
        snprintf(out, FILENAME_LENGTH, "%s/%s%lu.bin", base, prefix, *counter);
        if (stat(out, &st) != 0)
            return;
        ESP_LOGW("Save", "%s already exists, skipping", out);
        (*counter)++;
    }
}

/* Write buffer to file, returning the number of complete samples written */
static uint32_t log_write(FILE *f, const uint8_t *buf, size_t len) {
    size_t w = fwrite(buf, 1, len, f);
    return (uint32_t)(w / sizeof(save_t));
}

/* Buffered log writer shared by the SD and LittleFS tasks */
typedef struct {
    FILE        *f;
    uint8_t     *buf;
    size_t       cap;       // Buffer size
    size_t       off;       // Bytes in buffer
    uint32_t     samples;   // Samples written to file
    size_t       used;      // Bytes used on the filesystem (only with limit)
    size_t       limit;     // Max bytes on the filesystem (0 = no limit)
    bool         full;      // Limit reached: further samples are dropped
    atomic_bool *full_flag; // Optional global flag set when full
    const char  *tag;
} log_writer_t;

static void lw_flush(log_writer_t *w) {
    if (w->off == 0)
        return;
    if (w->limit && w->used + w->off > w->limit) {
        ESP_LOGW(w->tag, "Storage almost full, dropping data");
        w->full = true;
        if (w->full_flag)
            atomic_store_explicit(w->full_flag, true, memory_order_relaxed);
        w->off = 0;
        return;
    }
    uint32_t n = log_write(w->f, w->buf, w->off);
    if (n * sizeof(save_t) != w->off)
        ESP_LOGE(w->tag, "Failed to write data to file");
    w->samples += n;
    w->used += w->off;
    w->off = 0;
}

static void lw_add(log_writer_t *w, const save_t *s) {
    if (w->full)
        return;
    if (w->off + sizeof(save_t) > w->cap) {
        lw_flush(w);
        taskYIELD(); // Yield to allow other tasks to run
        if (w->full)
            return;
    }
    memcpy(w->buf + w->off, s, sizeof(save_t));
    w->off += sizeof(save_t);
}

/*
 * Record one flight into an open log file (same sequence for SD and LittleFS):
 *   1. flight samples from the queue until stop_state is reached;
 *   2. samples still in the queue at that moment;
 *   3. pre-launch samples (b4 ring buffer) appended at the end (see file_header_t).
 * Fills the header counters; the caller finalizes and closes the file.
 * The SD card uses stop_state = STATE_LANDING so the file is closed before the landing impact
 * (a shock during a write could corrupt the card); the internal flash records until STATE_LANDED.
 */
static void log_record_flight(log_writer_t *w, QueueHandle_t queue, file_header_t *hdr, flight_state_t stop_state,
                              uint32_t sync_ms) {
    save_t     s;
    TickType_t last_sync = xTaskGetTickCount();

    while (atomic_load(&data_g.flight_state) < stop_state) {
        if (xQueueReceive(queue, &s, pdMS_TO_TICKS(QUEUE_STOP_THRESHOLD_MS)) == pdTRUE)
            lw_add(w, &s);

        if (sync_ms && xTaskGetTickCount() - last_sync >= pdMS_TO_TICKS(sync_ms)) {
            fflush(w->f);
            fsync(fileno(w->f));
            last_sync = xTaskGetTickCount();
        }
    }

    /* Samples queued right before stop_state */
    vTaskDelay(pdMS_TO_TICKS(20));
    while (xQueueReceive(queue, &s, 0) == pdTRUE)
        lw_add(w, &s);
    lw_flush(w);

    /* Pre-launch samples */
    uint32_t b4_index = w->samples;
    uint32_t b4_total = b4_count();
    for (uint32_t i = 0; i < b4_total; ++i)
        if (b4_get(i, &s))
            lw_add(w, &s);
    lw_flush(w);
    uint32_t b4_written = w->samples - b4_index;

    ESP_LOGI(w->tag, "Flight samples: %lu, pre-launch samples: %lu", b4_index, b4_written);

    hdr->sample_count = w->samples;
    hdr->b4_index     = b4_written > 0 ? b4_index : FILE_B4_NONE;
    hdr->b4_count     = b4_written;
}

/* ========================================================================== */
/*                                  SD TASK                                   */
/* ========================================================================== */

void task_sd(void *pvParameters) {
    esp_err_t     err;
    sdmmc_card_t *card;

    ESP_LOGI(TAG_SD, "Initializing SD card");

    /* Mount filesystem */
    ESP_LOGI(TAG_SD, "Mounting filesystem");
    err = storage_sd_mount(&card, SD_MAX_FILES);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_SD, "Failed to mount SD card: %s.", esp_err_to_name(err));
        goto setup_error;
    }

    ESP_LOGI(TAG_SD, "Filesystem mounted");
    sdmmc_card_print_info(stdout, card);

    /* Create log file (never overwrite an existing log, e.g. after an NVS reset) */
    char log_name[FILENAME_LENGTH];
    uint32_t file_num = file_counter_g.sd_files; // file_counter_t is packed: no direct pointers to members
    log_next_free_name(log_name, SD_MOUNT, "flight", &file_num);
    file_counter_g.sd_files = file_num;
    ESP_LOGI(TAG_SD, "Creating file %s", log_name);

    FILE *f = fopen(log_name, "wb");
    if (!f) {
        ESP_LOGE(TAG_SD, "Failed to open file for writing");
        goto cleanup;
    }

    /* Write header */
    file_header_t sd_header;
    if (!log_header_begin(f, &sd_header, FILE_MAGIC_SD))
        ESP_LOGE(TAG_SD, "Failed to write file header");

    static uint8_t write_buffer[SD_BUFFER_SIZE];
    log_writer_t   sd_writer = {.f = f, .buf = write_buffer, .cap = SD_BUFFER_SIZE, .tag = TAG_SD};

    log_record_flight(&sd_writer, xSDQueue, &sd_header, STATE_LANDING, 5000); // Close before impact, fsync every 5 s
    uint32_t samples = sd_writer.samples;

    /* Finalize header */
    if (!log_header_finalize(f, &sd_header))
        ESP_LOGE(TAG_SD, "Failed to finalize file header");

    ESP_LOGW(TAG_SD, "Preparing for landing, closing file and unmounting SD card (%lu samples)", samples);

    fflush(f);
    fsync(fileno(f));
    fclose(f);
    taskYIELD(); // Yield to allow other tasks to runs
    vTaskDelay(pdMS_TO_TICKS(20));

    ESP_LOGI(TAG_SD, "File closed");

cleanup:
    esp_vfs_fat_sdcard_unmount(SD_MOUNT, card);
    ESP_LOGI(TAG_SD, "Card unmounted");

    xEventGroupSetBits(xNVSCounterEventGroup, EVT_SD_DONE); // Signal that SD task is done
    vTaskDelete(NULL);

setup_error:
    ESP_LOGE(TAG_SD, "SD init failed: %s", esp_err_to_name(err));

    status_event_t evt = EVT_SETUP_FAILED;
    xQueueSend(xEventQueue, &evt, portMAX_DELAY);
    vTaskDelete(NULL);
}

/* ========================================================================== */
/*                                LITTLEFS TASK                               */
/* ========================================================================== */

void task_lfs(void *pvParameters) {
    esp_err_t err;

    bool lfs_mounted = false;

    /* LittleFS initialization */
    ESP_LOGI(TAG_LFS, "Initializing LittleFS");
    err = storage_lfs_mount();
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LFS, "Failed to mount LittleFS: %s", esp_err_to_name(err));
        goto setup_error;
    }
    lfs_mounted = true;

    size_t lfs_size = 0;
    size_t lfs_used = 0;
    ESP_LOGI(TAG_LFS, "Filesystem mounted");
    err = esp_littlefs_info(LFS_LABEL, &lfs_size, &lfs_used);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LFS, "Failed to get LittleFS partition information");
        goto setup_error;
    }

    ESP_LOGI(TAG_LFS, "Partition size: %d/%d (%.2f%%)", lfs_used, lfs_size, (float)lfs_used / (float)lfs_size * 100.0f);

    /* Create log file (never overwrite an existing log, e.g. after an NVS reset) */
    char log_name[FILENAME_LENGTH];
    uint32_t file_num = file_counter_g.lfs_files; // file_counter_t is packed: no direct pointers to members
    log_next_free_name(log_name, LFS_MOUNT, "flight", &file_num);
    file_counter_g.lfs_files = file_num;
    ESP_LOGI(TAG_LFS, "Created file %s", log_name);

    FILE *f = fopen(log_name, "wb");
    if (!f) {
        ESP_LOGE(TAG_LFS, "Failed to open file for writing");
        goto cleanup;
    }

    /* Write header */
    file_header_t lfs_header;
    if (!log_header_begin(f, &lfs_header, FILE_MAGIC_LFS))
        ESP_LOGE(TAG_LFS, "Failed to write file header");
    lfs_used += sizeof(file_header_t);

    static uint8_t buffer[LFS_BUFFER_SIZE];
    log_writer_t   lfs_writer = {
          .f         = f,
          .buf       = buffer,
          .cap       = LFS_BUFFER_SIZE,
          .used      = lfs_used,
          .limit     = (size_t)(LFS_MAX_FLASH * lfs_size),
          .full_flag = &lfs_full,
          .tag       = TAG_LFS,
    };

    log_record_flight(&lfs_writer, xLittleFSQueue, &lfs_header, STATE_LANDED, 0);
    uint32_t samples = lfs_writer.samples;

    /* Finalize header */
    if (!log_header_finalize(f, &lfs_header))
        ESP_LOGE(TAG_LFS, "Failed to finalize file header");

    ESP_LOGW(TAG_LFS, "Landed, closing file and unmounting LittleFS (%lu samples)", samples);

    fclose(f);
    vTaskDelay(pdMS_TO_TICKS(20));

    ESP_LOGI(TAG_LFS, "File closed");

cleanup:
    esp_vfs_littlefs_unregister(LFS_LABEL);
    ESP_LOGI(TAG_LFS, "LittleFS unmounted");

    xEventGroupSetBits(xNVSCounterEventGroup, EVT_LFS_DONE); // Signal that LFS task is done
    vTaskDelete(NULL);

setup_error:
    ESP_LOGE(TAG_LFS, "LFS init failed: %s", esp_err_to_name(err));

    if (lfs_mounted) {
        esp_vfs_littlefs_unregister(LFS_LABEL);
        ESP_LOGI(TAG_LFS, "LittleFS unmounted");
    }

    status_event_t evt = EVT_SETUP_FAILED;
    xQueueSend(xEventQueue, &evt, portMAX_DELAY);
    vTaskDelete(NULL);
}

/* ========================================================================== */
/*                                  NVS TASK                                  */
/* ========================================================================== */

void task_nvs(void *pvParameters) {
    nvs_handle_t nvs_handle;

    /* Wait for SD and LFS to finish */
    const EventBits_t save_bits = EVT_SD_DONE | EVT_LFS_DONE;
    xEventGroupWaitBits(xNVSCounterEventGroup, save_bits, pdTRUE, pdTRUE, portMAX_DELAY);

    ESP_LOGI(TAG_NVS, "Starting NVS file counter update");
    nvs_open("storage", NVS_READWRITE, &nvs_handle);

    /* Increment file counter */
    file_counter_g.sd_files += 1;
    file_counter_g.lfs_files += 1;

    /* Update NVS */
    nvs_set_u32(nvs_handle, "sd_counter", file_counter_g.sd_files);
    nvs_set_u32(nvs_handle, "lfs_counter", file_counter_g.lfs_files);
    nvs_commit(nvs_handle);

    nvs_close(nvs_handle);

    ESP_LOGI(TAG_NVS, "NVS file counter updated");

    xEventGroupSetBits(xNVSCounterEventGroup, EVT_NVS_DONE);
    vTaskDelete(NULL);
}
