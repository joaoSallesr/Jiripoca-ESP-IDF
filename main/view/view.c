/*
 * VIEW MODE
 *
 * Alternative operation mode used on the ground to inspect the log files stored on the SD card and
 * on the internal flash (LittleFS). The ESP creates a Wi-Fi access point and serves a web page
 * (http://192.168.4.1) where files can be listed, plotted, browsed as a table and downloaded as
 * converted CSV or raw .bin.
 *
 * Entering view mode requires BOTH:
 *   1. VIEW_MODE_ALLOWED == 1 (header.h), compile-time safety lock;
 *   2. BOOT button held during the boot window (LED blinking fast right after reset).
 *      Do NOT hold BOOT while pressing reset: GPIO0 low at reset enters the ROM download mode.
 *
 * In view mode no sensor, LoRa or flight control task is created, and the pyro outputs are held LOW.
 *
 * HTTP API (all file endpoints take ?fs=sd|lfs&f=<name>):
 *   GET  /                 Web interface (index.html)
 *   GET  /api/status       Device / storage status
 *   GET  /api/files        File list for SD and LittleFS
 *   GET  /api/data         Converted samples as JSON (&start=&count=&step= or &points=)
 *   GET  /api/csv          CSV download (&raw=1 for raw sensor units)
 *   GET  /api/bin          Raw file download
 *   POST /api/delete       Delete file
 *   POST /api/format       Format storage (?fs=sd|lfs&confirm=FORMATAR), resets its file counter
 *   POST /api/remount      Retry SD card mount (card inserted after boot)
 *   POST /api/reboot       Restart (flight mode unless BOOT is held again)
 */

#include "global.h"

#include <dirent.h>
#include <esp_app_desc.h>
#include <esp_event.h>
#include <esp_http_server.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_sleep.h>
#include <esp_wifi.h>

static const char *TAG_VIEW = "View";

/* VIEW MODE CONFIG */
#define VIEW_BOOT_WINDOW_MS   3000  // Time after boot during which BOOT is checked
#define VIEW_BOOT_HOLD_MS     300   // BOOT must be held this long (debounce)
#define VIEW_WIFI_SSID_PREFIX "JIRIPOCA" // SSID = prefix + "-" + last 2 MAC bytes
#define VIEW_WIFI_PASS        "supernova" // >= 8 chars (WPA2), "" for an open network
#define VIEW_WIFI_CHANNEL     6
#define VIEW_WIFI_MAX_CONN    4
#define VIEW_IDLE_TIMEOUT_MIN 20 // Deep sleep after N min without clients/requests (0 = never)
#define VIEW_SD_MAX_FILES     4
#define VIEW_CHUNK_SIZE       4096 // HTTP chunk buffer
#define VIEW_MAX_ROWS         5000 // Max rows per /api/data request
#define VIEW_FORMAT_CONFIRM   "FORMATAR"
#define VIEW_NAME_MAX         64

/* Embedded web page (CMakeLists.txt: EMBED_TXTFILES) */
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

/* State */
static sdmmc_card_t   *s_card       = NULL;
static bool            s_sd_ok      = false;
static bool            s_lfs_ok     = false;
static bool            s_spi_ok     = false;
static httpd_handle_t  s_server     = NULL;
static char            s_ssid[33]   = {0};
static volatile int    s_stations   = 0;
static volatile int64_t s_last_activity_us = 0;

/* ========================================================================== */
/*                              BOOT MODE SELECTION                           */
/* ========================================================================== */

static void beep(int times, int on_ms, int off_ms) {
    for (int i = 0; i < times; ++i) {
        gpio_set_level(LED_GPIO, HIGH);
        gpio_set_level(BUZZER_GPIO, HIGH);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        gpio_set_level(LED_GPIO, LOW);
        gpio_set_level(BUZZER_GPIO, LOW);
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

bool view_mode_requested(void) {
    /* Hold pyro outputs LOW as early as possible, in both modes */
    gpio_reset_pin(DROGUE_GPIO);
    gpio_set_direction(DROGUE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(DROGUE_GPIO, LOW);
    gpio_reset_pin(MAIN_GPIO);
    gpio_set_direction(MAIN_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(MAIN_GPIO, LOW);

    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_reset_pin(BUZZER_GPIO);
    gpio_set_direction(BUZZER_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(BUZZER_GPIO, LOW);
    gpio_set_direction(BOOT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BOOT_GPIO, GPIO_PULLUP_ONLY);

    ESP_LOGW(TAG_VIEW, "Hold BOOT now to enter VIEW MODE (%d ms window)", VIEW_BOOT_WINDOW_MS);

    const int64_t start      = esp_timer_get_time();
    int64_t       held_since = -1;
    bool          led        = false;
    int64_t       last_led   = 0;
    bool          requested  = false;

    while (esp_timer_get_time() - start < VIEW_BOOT_WINDOW_MS * 1000LL) {
        int64_t now = esp_timer_get_time();

        /* Fast blink signals the window */
        if (now - last_led >= 60000) {
            led = !led;
            gpio_set_level(LED_GPIO, led);
            last_led = now;
        }

        if (gpio_get_level(BOOT_GPIO) == LOW) {
            if (held_since < 0)
                held_since = now;
            else if (now - held_since >= VIEW_BOOT_HOLD_MS * 1000LL) {
                requested = true;
                break;
            }
        } else {
            held_since = -1;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    gpio_set_level(LED_GPIO, LOW);

    if (requested)
        ESP_LOGW(TAG_VIEW, "BOOT held: entering VIEW MODE");
    else
        ESP_LOGI(TAG_VIEW, "BOOT not held: entering FLIGHT MODE");

    return requested;
}

/* ========================================================================== */
/*                                 LOG FILES                                  */
/* ========================================================================== */

typedef struct {
    FILE         *f;
    long          size;
    uint32_t      data_off;   // Offset of first sample
    uint32_t      n;          // Number of samples
    uint32_t      b4_index;   // Physical index of first pre-launch sample
    uint32_t      b4_count;   // Number of pre-launch samples
    int           version;    // 1 = legacy (no header), 2+ = header
    bool          finalized;  // Header has final counters
    bool          compatible; // Sample size matches this firmware's save_t
    uint32_t      timestamp;  // Header timestamp (ms since boot)
    uint32_t      pos;        // Physical index of next sample to be read
} log_file_t;

static void log_close(log_file_t *lf) {
    if (lf->f)
        fclose(lf->f);
    lf->f = NULL;
}

static esp_err_t log_open(const char *path, log_file_t *lf) {
    memset(lf, 0, sizeof(*lf));

    struct stat st;
    if (stat(path, &st) != 0)
        return ESP_ERR_NOT_FOUND;

    lf->f = fopen(path, "rb");
    if (!lf->f)
        return ESP_FAIL;

    lf->size     = st.st_size;
    lf->pos      = UINT32_MAX;
    lf->b4_index = FILE_B4_NONE;

    file_header_t h;
    bool has_header = lf->size >= (long)sizeof(h) && fread(&h, sizeof(h), 1, lf->f) == 1 &&
                      (h.magic == FILE_MAGIC_SD || h.magic == FILE_MAGIC_LFS) && h.header_size >= 8 && h.sample_size > 0;

    if (has_header) {
        lf->version    = h.version;
        lf->data_off   = h.header_size;
        lf->finalized  = (h.flags & FILE_FLAG_FINALIZED) != 0;
        lf->compatible = h.sample_size == sizeof(save_t);
        lf->timestamp  = h.timestamp;

        uint32_t by_size = lf->size > (long)lf->data_off ? (uint32_t)((lf->size - lf->data_off) / h.sample_size) : 0;
        lf->n            = (lf->finalized && h.sample_count <= by_size) ? h.sample_count : by_size;

        if (lf->finalized && h.b4_index != FILE_B4_NONE && h.b4_count > 0 && (uint64_t)h.b4_index + h.b4_count <= lf->n) {
            lf->b4_index = h.b4_index;
            lf->b4_count = h.b4_count;
        }
    } else {
        /* Legacy file: raw save_t array, assumed to match the current save_t layout */
        lf->version    = 1;
        lf->data_off   = 0;
        lf->finalized  = false;
        lf->compatible = true;
        lf->n          = (uint32_t)(lf->size / sizeof(save_t));
    }

    return ESP_OK;
}

/* Chronological index -> physical index (pre-launch samples are stored at the end) */
static uint32_t log_phys(const log_file_t *lf, uint32_t i) {
    if (lf->b4_count == 0)
        return i;
    if (i < lf->b4_count)
        return lf->b4_index + i;
    uint32_t j = i - lf->b4_count;
    return j < lf->b4_index ? j : j + lf->b4_count;
}

static bool log_read(log_file_t *lf, uint32_t i, save_t *out) {
    if (i >= lf->n)
        return false;
    uint32_t phys = log_phys(lf, i);
    if (phys != lf->pos) {
        if (fseek(lf->f, (long)lf->data_off + (long)phys * (long)sizeof(save_t), SEEK_SET) != 0)
            return false;
    }
    if (fread(out, sizeof(save_t), 1, lf->f) != 1) {
        lf->pos = UINT32_MAX;
        return false;
    }
    lf->pos = phys + 1;
    return true;
}

/* ========================================================================== */
/*                               ROW FORMATTING                               */
/* ========================================================================== */

typedef enum {
    ROW_JSON,    // Converted units, JSON array, state as number
    ROW_CSV,     // Converted units, CSV, state as text
    ROW_CSV_RAW, // Raw sensor units (LSB, scaled integers), CSV
} row_fmt_t;

static const char *CSV_HEADER =
    "time_ms,state,pressure_pa,latitude_deg,longitude_deg,gps_altitude_m,gps_vel_vertical_ms,"
    "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,mag_x_uT,mag_y_uT,mag_z_uT,"
    "voltage_v,gps_sacc_ms,gps_fix\r\n";

static const char *CSV_RAW_HEADER =
    "time_ms,state,pressure_pa,latitude_1e7,longitude_1e7,gps_altitude_m,gps_vel_vertical_ms,"
    "accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,mag_x,mag_y,mag_z,voltage_x10,gps_sacc_x10,gps_fix\r\n";

static int fmt_row(char *dst, size_t cap, const save_t *s, row_fmt_t fmt) {
    flight_state_t state = s->flight_state;

    if (fmt == ROW_CSV_RAW) {
        return snprintf(dst, cap, "%lu,%u,%.2f,%ld,%ld,%.2f,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u\r\n",
                        (unsigned long)s->time, (unsigned)state, s->pressure, (long)s->latitude, (long)s->longitude,
                        s->gps_altitude, s->gps_vel_vertical, s->accel_x, s->accel_y, s->accel_z, s->gyro_x, s->gyro_y,
                        s->gyro_z, s->mag_x, s->mag_y, s->mag_z, s->voltage, s->sAcc, s->fix);
    }

    const char *open  = fmt == ROW_JSON ? "[" : "";
    const char *close = fmt == ROW_JSON ? "]" : "\r\n";
    char        state_buf[12];
    if (fmt == ROW_JSON)
        snprintf(state_buf, sizeof(state_buf), "%u", (unsigned)state);
    else
        snprintf(state_buf, sizeof(state_buf), "%s", flight_state_to_string(state));

    return snprintf(dst, cap,
                    "%s%lu,%s,%.2f,%.7f,%.7f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%u%s", open,
                    (unsigned long)s->time, state_buf, s->pressure, s->latitude / 1e7, s->longitude / 1e7, s->gps_altitude,
                    s->gps_vel_vertical, s->accel_x * ACC_SCALE, s->accel_y * ACC_SCALE, s->accel_z * ACC_SCALE,
                    s->gyro_x * GYRO_SCALE, s->gyro_y * GYRO_SCALE, s->gyro_z * GYRO_SCALE, s->mag_x * MAG_SCALE,
                    s->mag_y * MAG_SCALE, s->mag_z * MAG_SCALE, s->voltage * 0.1f, s->sAcc * 0.1f, s->fix, close);
}

/* ========================================================================== */
/*                               HTTP HELPERS                                 */
/* ========================================================================== */

/* Buffered chunked response */
typedef struct {
    httpd_req_t *req;
    char        *buf;
    size_t       len;
    esp_err_t    err;
} chunk_t;

static esp_err_t ck_begin(chunk_t *ck, httpd_req_t *req) {
    ck->req = req;
    ck->len = 0;
    ck->err = ESP_OK;
    ck->buf = malloc(VIEW_CHUNK_SIZE);
    return ck->buf ? ESP_OK : ESP_ERR_NO_MEM;
}

static void ck_flush(chunk_t *ck) {
    if (ck->err == ESP_OK && ck->len > 0)
        ck->err = httpd_resp_send_chunk(ck->req, ck->buf, ck->len);
    ck->len = 0;
}

static void ck_write(chunk_t *ck, const char *data, size_t len) {
    while (len > 0 && ck->err == ESP_OK) {
        size_t n = VIEW_CHUNK_SIZE - ck->len;
        if (n > len)
            n = len;
        memcpy(ck->buf + ck->len, data, n);
        ck->len += n;
        data += n;
        len -= n;
        if (ck->len == VIEW_CHUNK_SIZE)
            ck_flush(ck);
    }
}

static void ck_printf(chunk_t *ck, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void ck_printf(chunk_t *ck, const char *fmt, ...) {
    char    tmp[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n > 0)
        ck_write(ck, tmp, (size_t)n < sizeof(tmp) ? (size_t)n : sizeof(tmp) - 1);
}

static esp_err_t ck_end(chunk_t *ck) {
    ck_flush(ck);
    if (ck->err == ESP_OK)
        ck->err = httpd_resp_send_chunk(ck->req, NULL, 0);
    free(ck->buf);
    ck->buf = NULL;
    return ck->err;
}

static esp_err_t send_json_error(httpd_req_t *req, const char *status, const char *msg) {
    char body[160];
    snprintf(body, sizeof(body), "{\"ok\":false,\"error\":\"%s\"}", msg);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t send_json_ok(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static void touch_activity(void) {
    s_last_activity_us = esp_timer_get_time();
}

static bool valid_name(const char *name) {
    size_t len = strlen(name);
    if (len == 0 || len >= VIEW_NAME_MAX || name[0] == '.')
        return false;
    for (size_t i = 0; i < len; ++i) {
        char c = name[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                  c == '-';
        if (!ok)
            return false;
    }
    return true;
}

static bool has_bin_ext(const char *name) {
    size_t len = strlen(name);
    return len > 4 && strcasecmp(name + len - 4, ".bin") == 0;
}

/* Query parameter helpers */
static bool query_str(httpd_req_t *req, const char *key, char *out, size_t cap) {
    char query[256];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
        return false;
    return httpd_query_key_value(query, key, out, cap) == ESP_OK;
}

static uint32_t query_u32(httpd_req_t *req, const char *key, uint32_t def) {
    char v[16];
    if (!query_str(req, key, v, sizeof(v)))
        return def;
    return (uint32_t)strtoul(v, NULL, 10);
}

/* Resolve ?fs=&f= into a path. Sends the error response itself and returns false on failure. */
static bool resolve_file(httpd_req_t *req, char *path, size_t cap, char *name, char *fs) {
    if (!query_str(req, "fs", fs, 8) || !query_str(req, "f", name, VIEW_NAME_MAX)) {
        send_json_error(req, "400 Bad Request", "parametros fs e f obrigatorios");
        return false;
    }
    if (!valid_name(name)) {
        send_json_error(req, "400 Bad Request", "nome de arquivo invalido");
        return false;
    }
    if (strcmp(fs, "sd") == 0) {
        if (!s_sd_ok) {
            send_json_error(req, "409 Conflict", "cartao SD nao montado");
            return false;
        }
        snprintf(path, cap, "%s/%s", SD_MOUNT, name);
    } else if (strcmp(fs, "lfs") == 0) {
        if (!s_lfs_ok) {
            send_json_error(req, "409 Conflict", "LittleFS nao montado");
            return false;
        }
        snprintf(path, cap, "%s/%s", LFS_MOUNT, name);
    } else {
        send_json_error(req, "400 Bad Request", "fs deve ser sd ou lfs");
        return false;
    }
    return true;
}

/* Open a log for data endpoints. Sends error response on failure. */
static bool open_log_for_data(httpd_req_t *req, log_file_t *lf, char *name, char *fs) {
    char path[VIEW_NAME_MAX + 16];
    if (!resolve_file(req, path, sizeof(path), name, fs))
        return false;
    if (!has_bin_ext(name)) {
        send_json_error(req, "400 Bad Request", "nao e um arquivo de log .bin");
        return false;
    }
    esp_err_t err = log_open(path, lf);
    if (err == ESP_ERR_NOT_FOUND) {
        send_json_error(req, "404 Not Found", "arquivo nao encontrado");
        return false;
    }
    if (err != ESP_OK) {
        send_json_error(req, "500 Internal Server Error", "falha ao abrir arquivo");
        return false;
    }
    if (!lf->compatible) {
        log_close(lf);
        send_json_error(req, "409 Conflict", "formato de amostra incompativel com este firmware (baixe o .bin)");
        return false;
    }
    return true;
}

/* ========================================================================== */
/*                                  STORAGE                                   */
/* ========================================================================== */

static void storage_mount_all(void) {
    if (!s_spi_ok) {
        esp_err_t err = system_spi_bus_init();
        s_spi_ok      = (err == ESP_OK || err == ESP_ERR_INVALID_STATE);
        if (!s_spi_ok)
            ESP_LOGE(TAG_VIEW, "SPI init failed: %s", esp_err_to_name(err));
    }

    if (!s_sd_ok && s_spi_ok) {
        esp_err_t err = storage_sd_mount(&s_card, VIEW_SD_MAX_FILES);
        s_sd_ok       = err == ESP_OK;
        if (!s_sd_ok)
            ESP_LOGE(TAG_VIEW, "SD mount failed: %s", esp_err_to_name(err));
    }

    if (!s_lfs_ok) {
        esp_err_t err = storage_lfs_mount();
        s_lfs_ok      = err == ESP_OK;
        if (!s_lfs_ok)
            ESP_LOGE(TAG_VIEW, "LittleFS mount failed: %s", esp_err_to_name(err));
    }
}

static void storage_unmount_all(void) {
    if (s_sd_ok)
        esp_vfs_fat_sdcard_unmount(SD_MOUNT, s_card);
    if (s_lfs_ok)
        esp_vfs_littlefs_unregister(LFS_LABEL);
    s_sd_ok  = false;
    s_lfs_ok = false;
}

static void nvs_counters_load(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGE(TAG_VIEW, "%s, erasing NVS partition...", esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_VIEW, "NVS init failed: %s", esp_err_to_name(err));
        return;
    }

    nvs_handle_t h;
    if (nvs_open("storage", NVS_READONLY, &h) == ESP_OK) {
        uint32_t sd = 0, lfs = 0; // file_counter_t is packed: no direct pointers to members
        nvs_get_u32(h, "sd_counter", &sd);
        nvs_get_u32(h, "lfs_counter", &lfs);
        file_counter_g.sd_files  = sd;
        file_counter_g.lfs_files = lfs;
        nvs_close(h);
    }
}

static void nvs_counter_reset(const char *key) {
    nvs_handle_t h;
    if (nvs_open("storage", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, key, 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ========================================================================== */
/*                                 HANDLERS                                   */
/* ========================================================================== */

static esp_err_t h_index(httpd_req_t *req) {
    touch_activity();
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1); // -1: EMBED_TXTFILES adds '\0'
}

static esp_err_t h_status(httpd_req_t *req) {
    touch_activity();
    const esp_app_desc_t *app = esp_app_get_description();

    uint64_t sd_total = 0, sd_free = 0;
    size_t   lfs_total = 0, lfs_used = 0;
    if (s_sd_ok)
        esp_vfs_fat_info(SD_MOUNT, &sd_total, &sd_free);
    if (s_lfs_ok)
        esp_littlefs_info(LFS_LABEL, &lfs_total, &lfs_used);

    char body[768];
    snprintf(body, sizeof(body),
             "{\"project\":\"%s\",\"version\":\"%s\",\"idf\":\"%s\",\"build\":\"%s %s\",\"uptime_s\":%llu,"
             "\"heap_free\":%lu,\"heap_min\":%lu,\"ssid\":\"%s\",\"stations\":%d,\"sample_size\":%u,"
             "\"header_size\":%u,\"file_version\":%d,\"counters\":{\"sd\":%lu,\"lfs\":%lu},"
             "\"sd\":{\"mounted\":%s,\"total\":%llu,\"free\":%llu},"
             "\"lfs\":{\"mounted\":%s,\"total\":%u,\"used\":%u},\"idle_timeout_min\":%d}",
             app->project_name, app->version, app->idf_ver, app->date, app->time,
             (unsigned long long)(esp_timer_get_time() / 1000000), (unsigned long)esp_get_free_heap_size(),
             (unsigned long)esp_get_minimum_free_heap_size(), s_ssid, s_stations, (unsigned)sizeof(save_t),
             (unsigned)sizeof(file_header_t), FILE_VERSION, (unsigned long)file_counter_g.sd_files,
             (unsigned long)file_counter_g.lfs_files, s_sd_ok ? "true" : "false", (unsigned long long)sd_total,
             (unsigned long long)sd_free, s_lfs_ok ? "true" : "false", (unsigned)lfs_total, (unsigned)lfs_used,
             VIEW_IDLE_TIMEOUT_MIN);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static void list_dir_json(chunk_t *ck, const char *base) {
    DIR *dir = opendir(base);
    if (!dir)
        return;

    bool           first = true;
    struct dirent *de;
    char           path[sizeof(de->d_name) + 16];

    while ((de = readdir(dir)) != NULL) {
        if (de->d_type == DT_DIR || !valid_name(de->d_name))
            continue;

        snprintf(path, sizeof(path), "%s/%s", base, de->d_name);
        struct stat st;
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode))
            continue;

        ck_printf(ck, "%s{\"name\":\"%s\",\"size\":%ld", first ? "" : ",", de->d_name, (long)st.st_size);
        first = false;

        if (has_bin_ext(de->d_name)) {
            log_file_t lf;
            if (log_open(path, &lf) == ESP_OK) {
                ck_printf(ck, ",\"log\":true,\"version\":%d,\"finalized\":%s,\"compatible\":%s,\"samples\":%lu,\"b4\":%lu",
                          lf.version, lf.finalized ? "true" : "false", lf.compatible ? "true" : "false",
                          (unsigned long)lf.n, (unsigned long)lf.b4_count);
                save_t a, b;
                if (lf.compatible && lf.n > 0 && log_read(&lf, 0, &a) && log_read(&lf, lf.n - 1, &b))
                    ck_printf(ck, ",\"t0\":%lu,\"t1\":%lu", (unsigned long)a.time, (unsigned long)b.time);
                log_close(&lf);
            }
        } else {
            ck_printf(ck, ",\"log\":false");
        }
        ck_write(ck, "}", 1);
        vTaskDelay(1); // Keep the watchdog happy on long listings
    }
    closedir(dir);
}

static esp_err_t h_files(httpd_req_t *req) {
    touch_activity();
    chunk_t ck;
    if (ck_begin(&ck, req) != ESP_OK)
        return send_json_error(req, "500 Internal Server Error", "sem memoria");

    httpd_resp_set_type(req, "application/json");

    ck_printf(&ck, "{\"sd\":{\"mounted\":%s,\"files\":[", s_sd_ok ? "true" : "false");
    if (s_sd_ok)
        list_dir_json(&ck, SD_MOUNT);
    ck_printf(&ck, "]},\"lfs\":{\"mounted\":%s,\"files\":[", s_lfs_ok ? "true" : "false");
    if (s_lfs_ok)
        list_dir_json(&ck, LFS_MOUNT);
    ck_printf(&ck, "]}}");

    return ck_end(&ck);
}

static esp_err_t h_data(httpd_req_t *req) {
    touch_activity();
    char       name[VIEW_NAME_MAX], fs[8];
    log_file_t lf;
    if (!open_log_for_data(req, &lf, name, fs))
        return ESP_OK;

    uint32_t start, count, step;
    uint32_t points = query_u32(req, "points", 0);
    if (points > 0) {
        /* Decimated full-file view for charts */
        if (points > VIEW_MAX_ROWS)
            points = VIEW_MAX_ROWS;
        start = 0;
        step  = lf.n > points ? (lf.n + points - 1) / points : 1;
        count = lf.n;
    } else {
        start = query_u32(req, "start", 0);
        count = query_u32(req, "count", 100);
        step  = query_u32(req, "step", 1);
        if (step == 0)
            step = 1;
    }
    if (start > lf.n)
        start = lf.n;
    if (count > lf.n - start)
        count = lf.n - start;
    if (count / step > VIEW_MAX_ROWS)
        count = VIEW_MAX_ROWS * step;

    chunk_t ck;
    if (ck_begin(&ck, req) != ESP_OK) {
        log_close(&lf);
        return send_json_error(req, "500 Internal Server Error", "sem memoria");
    }

    httpd_resp_set_type(req, "application/json");
    ck_printf(&ck, "{\"total\":%lu,\"start\":%lu,\"step\":%lu,\"b4\":%lu,\"rows\":[", (unsigned long)lf.n,
              (unsigned long)start, (unsigned long)step, (unsigned long)lf.b4_count);

    char   row[320];
    save_t s;
    bool   first = true;
    for (uint32_t i = start; i < start + count && ck.err == ESP_OK; i += step) {
        if (!log_read(&lf, i, &s))
            break;
        int n = fmt_row(row, sizeof(row), &s, ROW_JSON);
        if (!first)
            ck_write(&ck, ",", 1);
        ck_write(&ck, row, n);
        first = false;
        if (((i - start) / step) % 256 == 255)
            vTaskDelay(1);
    }
    ck_printf(&ck, "]}");

    log_close(&lf);
    return ck_end(&ck);
}

static esp_err_t h_csv(httpd_req_t *req) {
    touch_activity();
    char       name[VIEW_NAME_MAX], fs[8];
    log_file_t lf;
    if (!open_log_for_data(req, &lf, name, fs))
        return ESP_OK;

    bool raw = query_u32(req, "raw", 0) != 0;

    /* Download name: <name>_<fs>[_raw].csv */
    char   disp[VIEW_NAME_MAX + 64];
    char   base[VIEW_NAME_MAX];
    size_t blen = strlen(name) - 4; // Strip .bin
    memcpy(base, name, blen);
    base[blen] = '\0';
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s_%s%s.csv\"", base, fs, raw ? "_raw" : "");

    chunk_t ck;
    if (ck_begin(&ck, req) != ESP_OK) {
        log_close(&lf);
        return send_json_error(req, "500 Internal Server Error", "sem memoria");
    }

    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    const char *hdr = raw ? CSV_RAW_HEADER : CSV_HEADER;
    ck_write(&ck, hdr, strlen(hdr));

    char   row[320];
    save_t s;
    for (uint32_t i = 0; i < lf.n && ck.err == ESP_OK; ++i) {
        if (!log_read(&lf, i, &s))
            break;
        int n = fmt_row(row, sizeof(row), &s, raw ? ROW_CSV_RAW : ROW_CSV);
        ck_write(&ck, row, n);
        if ((i & 0xFF) == 0xFF) {
            touch_activity();
            vTaskDelay(1);
        }
    }

    log_close(&lf);
    esp_err_t err = ck_end(&ck);
    ESP_LOGI(TAG_VIEW, "CSV %s/%s sent (%lu samples): %s", fs, name, (unsigned long)lf.n, esp_err_to_name(err));
    return err;
}

static esp_err_t h_bin(httpd_req_t *req) {
    touch_activity();
    char path[VIEW_NAME_MAX + 16], name[VIEW_NAME_MAX], fs[8];
    if (!resolve_file(req, path, sizeof(path), name, fs))
        return ESP_OK;

    FILE *f = fopen(path, "rb");
    if (!f)
        return send_json_error(req, "404 Not Found", "arquivo nao encontrado");

    char *buf = malloc(VIEW_CHUNK_SIZE);
    if (!buf) {
        fclose(f);
        return send_json_error(req, "500 Internal Server Error", "sem memoria");
    }

    char disp[VIEW_NAME_MAX + 48];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s_%s\"", fs, name);
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    esp_err_t err = ESP_OK;
    size_t    n;
    while (err == ESP_OK && (n = fread(buf, 1, VIEW_CHUNK_SIZE, f)) > 0) {
        err = httpd_resp_send_chunk(req, buf, n);
        touch_activity();
    }
    if (err == ESP_OK)
        err = httpd_resp_send_chunk(req, NULL, 0);

    free(buf);
    fclose(f);
    return err;
}

static esp_err_t h_delete(httpd_req_t *req) {
    touch_activity();
    char path[VIEW_NAME_MAX + 16], name[VIEW_NAME_MAX], fs[8];
    if (!resolve_file(req, path, sizeof(path), name, fs))
        return ESP_OK;

    if (unlink(path) != 0)
        return send_json_error(req, "500 Internal Server Error", "falha ao apagar arquivo");

    ESP_LOGW(TAG_VIEW, "Deleted %s", path);
    return send_json_ok(req);
}

static esp_err_t h_format(httpd_req_t *req) {
    touch_activity();
    char fs[8], confirm[16];
    if (!query_str(req, "fs", fs, sizeof(fs)) || !query_str(req, "confirm", confirm, sizeof(confirm)) ||
        strcmp(confirm, VIEW_FORMAT_CONFIRM) != 0)
        return send_json_error(req, "400 Bad Request", "confirmacao invalida");

    esp_err_t err;
    if (strcmp(fs, "sd") == 0) {
        if (!s_sd_ok)
            return send_json_error(req, "409 Conflict", "cartao SD nao montado");
        ESP_LOGW(TAG_VIEW, "Formatting SD card...");
        err = esp_vfs_fat_sdcard_format(SD_MOUNT, s_card);
        if (err == ESP_OK) {
            nvs_counter_reset("sd_counter");
            file_counter_g.sd_files = 0;
        }
    } else if (strcmp(fs, "lfs") == 0) {
        ESP_LOGW(TAG_VIEW, "Formatting LittleFS...");
        err = esp_littlefs_format(LFS_LABEL);
        if (err == ESP_OK) {
            nvs_counter_reset("lfs_counter");
            file_counter_g.lfs_files = 0;
            if (!s_lfs_ok)
                s_lfs_ok = storage_lfs_mount() == ESP_OK;
        }
    } else {
        return send_json_error(req, "400 Bad Request", "fs deve ser sd ou lfs");
    }

    touch_activity();
    if (err != ESP_OK) {
        ESP_LOGE(TAG_VIEW, "Format failed: %s", esp_err_to_name(err));
        return send_json_error(req, "500 Internal Server Error", esp_err_to_name(err));
    }
    ESP_LOGW(TAG_VIEW, "Format done");
    return send_json_ok(req);
}

static esp_err_t h_remount(httpd_req_t *req) {
    touch_activity();
    if (s_sd_ok) {
        esp_vfs_fat_sdcard_unmount(SD_MOUNT, s_card);
        s_sd_ok = false;
    }
    storage_mount_all();
    return send_json_ok(req);
}

static void restart_cb(void *arg) {
    storage_unmount_all();
    esp_restart();
}

static esp_err_t h_reboot(httpd_req_t *req) {
    send_json_ok(req);
    /* Restart from a timer so the response can be delivered */
    static esp_timer_handle_t t = NULL;
    if (!t) {
        esp_timer_create_args_t args = {.callback = restart_cb, .name = "view_restart"};
        esp_timer_create(&args, &t);
    }
    esp_timer_start_once(t, 500 * 1000);
    return ESP_OK;
}

/* ========================================================================== */
/*                               WI-FI & SERVER                               */
/* ========================================================================== */

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        s_stations++;
        touch_activity();
        ESP_LOGI(TAG_VIEW, "Client connected (%d)", s_stations);
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        if (s_stations > 0)
            s_stations--;
        touch_activity();
        ESP_LOGI(TAG_VIEW, "Client disconnected (%d)", s_stations);
    }
}

static esp_err_t wifi_ap_start(void) {
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG_VIEW, "netif init");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG_VIEW, "event loop");
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG_VIEW, "wifi init");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG_VIEW, "wifi storage");
    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL),
                        TAG_VIEW, "wifi events");

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ssid, sizeof(s_ssid), "%s-%02X%02X", VIEW_WIFI_SSID_PREFIX, mac[4], mac[5]);

    wifi_config_t wc = {
        .ap = {
            .channel        = VIEW_WIFI_CHANNEL,
            .max_connection = VIEW_WIFI_MAX_CONN,
            .authmode       = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg        = {.required = false},
        },
    };
    strlcpy((char *)wc.ap.ssid, s_ssid, sizeof(wc.ap.ssid));
    wc.ap.ssid_len = strlen(s_ssid);
    strlcpy((char *)wc.ap.password, VIEW_WIFI_PASS, sizeof(wc.ap.password));
    if (strlen(VIEW_WIFI_PASS) == 0)
        wc.ap.authmode = WIFI_AUTH_OPEN;

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG_VIEW, "wifi mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &wc), TAG_VIEW, "wifi config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG_VIEW, "wifi start");

    ESP_LOGW(TAG_VIEW, "Wi-Fi AP \"%s\" (senha: \"%s\") -> http://192.168.4.1", s_ssid, VIEW_WIFI_PASS);
    return ESP_OK;
}

static esp_err_t http_start(void) {
    httpd_config_t cfg   = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size       = 8192;
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;
    cfg.send_wait_timeout = 15;

    ESP_RETURN_ON_ERROR(httpd_start(&s_server, &cfg), TAG_VIEW, "httpd start");

    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/files", .method = HTTP_GET, .handler = h_files},
        {.uri = "/api/data", .method = HTTP_GET, .handler = h_data},
        {.uri = "/api/csv", .method = HTTP_GET, .handler = h_csv},
        {.uri = "/api/bin", .method = HTTP_GET, .handler = h_bin},
        {.uri = "/api/delete", .method = HTTP_POST, .handler = h_delete},
        {.uri = "/api/format", .method = HTTP_POST, .handler = h_format},
        {.uri = "/api/remount", .method = HTTP_POST, .handler = h_remount},
        {.uri = "/api/reboot", .method = HTTP_POST, .handler = h_reboot},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); ++i)
        httpd_register_uri_handler(s_server, &uris[i]);

    return ESP_OK;
}

static void view_shutdown_and_sleep(void) {
    ESP_LOGW(TAG_VIEW, "No activity for %d min: shutting down (press reset to wake)", VIEW_IDLE_TIMEOUT_MIN);
    if (s_server)
        httpd_stop(s_server);
    esp_wifi_stop();
    storage_unmount_all();
    gpio_set_level(LED_GPIO, LOW);
    gpio_set_level(BUZZER_GPIO, LOW);
    esp_deep_sleep_start(); // No wake-up source: only reset wakes the board
}

/* ========================================================================== */
/*                                 ENTRY POINT                                */
/* ========================================================================== */

void view_mode_run(void) {
    ESP_LOGW(TAG_VIEW, "==================== VIEW MODE ====================");
    beep(3, 80, 80);

    /* The project runs with DEBUG logs for flight; in view mode they flood the console
       (vfs_calls/httpd log every select loop) and slow down transfers. */
    esp_log_level_set("*", ESP_LOG_INFO);

    nvs_counters_load();
    storage_mount_all();
    ESP_LOGI(TAG_VIEW, "SD: %s | LittleFS: %s", s_sd_ok ? "OK" : "FAIL", s_lfs_ok ? "OK" : "FAIL");

    esp_err_t err = wifi_ap_start();
    if (err == ESP_OK)
        err = http_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG_VIEW, "View mode failed to start: %s", esp_err_to_name(err));
        /* Long beeps forever: never fall back to flight mode silently */
        while (true)
            beep(1, 1000, 1000);
    }

    touch_activity();

    /* Status LED: short blink every second without clients, double blink with clients */
    while (true) {
        if (s_stations > 0) {
            gpio_set_level(LED_GPIO, HIGH);
            vTaskDelay(pdMS_TO_TICKS(80));
            gpio_set_level(LED_GPIO, LOW);
            vTaskDelay(pdMS_TO_TICKS(120));
            gpio_set_level(LED_GPIO, HIGH);
            vTaskDelay(pdMS_TO_TICKS(80));
            gpio_set_level(LED_GPIO, LOW);
            vTaskDelay(pdMS_TO_TICKS(720));
        } else {
            gpio_set_level(LED_GPIO, HIGH);
            vTaskDelay(pdMS_TO_TICKS(80));
            gpio_set_level(LED_GPIO, LOW);
            vTaskDelay(pdMS_TO_TICKS(920));
        }

#if VIEW_IDLE_TIMEOUT_MIN > 0
        if (s_stations == 0 && esp_timer_get_time() - s_last_activity_us > VIEW_IDLE_TIMEOUT_MIN * 60LL * 1000000LL)
            view_shutdown_and_sleep();
#endif
    }
}
