#pragma once

#include "header.h"

/* DATA MANAGEMENT*/
extern data_t            data_g;
extern icm20948_sample_t icm_sample_g;
extern gps_sample_t      gps_sample_g;
extern bmp390_sample_t   bmp_sample_g;
extern uint8_t           battery_voltage_g;
extern file_counter_t    file_counter_g;
extern _Atomic uint8_t   sys_flags_g;
extern atomic_bool       lfs_full; // Flag to indicate if LittleFS is full

extern pyro_channel_t pyro_drogue;
extern pyro_channel_t pyro_main;

/* QUEUE HANDLE*/
extern QueueHandle_t xEventQueue;
extern QueueHandle_t xSDQueue;
extern QueueHandle_t xLittleFSQueue;
extern QueueHandle_t xLoraQueue;

/* SEMAPHORE */
extern SemaphoreHandle_t xI2CSem;

/* MUTEX */
extern portMUX_TYPE xDATALock;
extern portMUX_TYPE xBMPMutex;
extern portMUX_TYPE xGPSMutex;
extern portMUX_TYPE xICMMutex;
extern portMUX_TYPE xADCMutex;

/* TASK HANDLE */
extern TaskHandle_t xTaskLora;
extern TaskHandle_t xTaskAcquire;
extern TaskHandle_t xTaskFlightControl;

/* EVENT HANDLE */
extern EventGroupHandle_t xInitEventGroup;
extern EventGroupHandle_t xNVSCounterEventGroup; // NVS counter synchronization

/* BUS HANDLE*/
extern i2c_master_bus_handle_t bus_handle;

/* SYSTEM / STORAGE */
esp_err_t   system_spi_bus_init(void);
const char *flight_state_to_string(flight_state_t state);
esp_err_t storage_sd_mount(sdmmc_card_t **card, int max_files);
esp_err_t storage_lfs_mount(void);

/* PRE-LAUNCH BUFFER (acquire.c) */
uint32_t b4_count(void);
bool     b4_get(uint32_t i, save_t *out); // i = 0 is the oldest sample

/* VIEW MODE (view/view.c) */
bool view_mode_requested(void);
void view_mode_run(void); // Never returns

/* TASKS */
void task_setup(void *pvParameters);
void task_fusion(void *pvParameters);
void task_bmp(void *pvParameters);
void task_gps(void *pvParameters);
void task_acquire(void *pvParameters);
void task_flight_control(void *pvParameters);
void task_adc(void *pvParameters);
void task_log(void *pvParameters);
void task_sd(void *pvParameters);
void task_lfs(void *pvParameters);
void task_nvs(void *pvParameters);
void task_lora(void *pvParameters);
void task_buzzer_led(void *pvParameters);
