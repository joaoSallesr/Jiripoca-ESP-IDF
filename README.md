# _Jiripoca ESP-IDF_

This is firmware for Supernova's flight computers based on ESP-IDF. The goal of this project is to create a universal flight computer firmware that can be used in different rocketry projects.

Supported flight computer models: 

- Jiripoca V4.1 (ESP32-S3)

Used peripherals:

 - Barometer (BMP390)
 - IMU (ICM20948)
 - GPS (GY-NEO6MV2)
 - LoRa (E220-900T22D)
 - SD Card (SPI)
 - LED (GPIO)
 - Buzzer (GPIO)
 - Remove before flight switch (GPIO)

## Build and flash

Requires ESP-IDF 6.0.2. All libraries are in `components/`, and `sdkconfig` already sets the ESP32-S3 target and the project options.

From an ESP-IDF terminal:

```
git clone https://github.com/joaoSallesr/Jiripoca-ESP-IDF.git
cd Jiripoca-ESP-IDF
idf.py build
idf.py -p PORT flash monitor
```

`PORT` is the board's serial port (e.g. `COM3`). The same steps are available as buttons in the ESP-IDF extension for VS Code. If flashing does not start, power the board with **BOOT** held to enter download mode.

Before a flight, restore the flight thresholds in [main/flight_control.c](main/flight_control.c) (the `Benchmark` values are for bench tests) and check `KNOWN_ALTITUDE` and `KNOWN_TEMPERATURE` in [main/header.h](main/header.h).

## Operation modes

The firmware has two operation modes, selected at boot:

| Mode | When | What runs |
|---|---|---|
| **Flight** (default) | Normal boot | Sensors, flight control, pyro, LoRa, logging to SD + flash |
| **View** | `VIEW_MODE_ALLOWED 1` **and** BOOT held during the boot window | Wi-Fi access point + web server to browse/download logs. No sensor, flight or pyro task is created; pyro outputs are held LOW |

### Entering view mode

1. `VIEW_MODE_ALLOWED` must be `1` in [main/header.h](main/header.h) (compile-time safety lock; set it to `0` for flight builds if you want the mode completely disabled).
2. Power up / press reset and **release it**. The LED blinks fast for 3 s: this is the boot window.
3. Hold **BOOT** during the window (≥ 0.3 s). Three beeps confirm view mode.

> Do not hold BOOT *while* pressing reset: GPIO0 low at reset enters the ESP32 ROM download mode instead.

4. Connect to the Wi-Fi network **`JIRIPOCA-XXXX`** (password `supernova`) and open **http://192.168.4.1**.

LED in view mode: one short blink per second = waiting for clients; double blink = client connected.
After 20 min without clients/requests the board goes to deep sleep (press reset to wake). Settings (SSID, password, timeouts) are at the top of [main/view/view.c](main/view/view.c).

### Web interface

- Storage status (SD and internal flash usage, next file names).
- List of all files on SD (`/sdcard`) and flash (`/littlefs`) with size, samples, duration and format.
- Viewer: flight summary (duration, rate, barometric apogee, max GPS altitude/velocity, max acceleration, battery), state transitions, last valid GPS position (copy / open in Maps), synchronized charts (altitude, vertical velocity, accel, gyro, mag, pressure, battery, GPS fix) with flight state shown as background, drag-to-zoom (zoomed range is re-fetched at full resolution) and a paginated sample table.
- Downloads: converted **CSV**, raw-units CSV, or the original **.bin**.
- Maintenance: delete files, remount SD, format SD / flash (type `FORMATAR` to confirm; also resets the file counter), restart into flight mode.

The CSV is generated on the fly by the ESP from the `.bin` file (nothing extra is stored). Columns (converted): `time_ms, state, pressure_pa, latitude_deg, longitude_deg, gps_altitude_m, gps_vel_vertical_ms, accel_[xyz]_g, gyro_[xyz]_dps, mag_[xyz]_uT, voltage_v, gps_sacc_ms, gps_fix`.

### Offline conversion

If the SD card is read directly on a PC:

```
python tools/bin2csv.py flight3.bin [--raw] [-o output_dir]
```

## Log file format

Files: `/sdcard/flightN.bin` and `/littlefs/flightN.bin` (N from the NVS counters; an existing file is never overwritten). Long file names are enabled on the SD card FAT (`CONFIG_FATFS_LFN_HEAP`); files written by older firmware appear as `TESTN.BIN`.

Each file is a `file_header_t` (28 bytes, see [main/header.h](main/header.h)) followed by packed `save_t` samples (46 bytes):

| Field | Type | Description |
|---|---|---|
| magic | u32 | `0xABCD1234` (SD) / `0xABCD5678` (flash) |
| version | u16 | `2` |
| header_size | u16 | `28` |
| sample_size | u16 | `sizeof(save_t)` |
| flags | u16 | bit0 = finalized (header rewritten on close) |
| timestamp | u32 | ms since boot at file creation |
| sample_count | u32 | samples in file |
| b4_index | u32 | physical index of the first pre-launch sample (`0xFFFFFFFF` = none) |
| b4_count | u32 | number of pre-launch samples |

Both files contain the same pre-launch buffer (last ~5 s of IDLE) and flight samples from BOOST onward. The SD file is closed when LANDING (prepare for landing) is detected, so the landing impact cannot corrupt the card; the internal flash keeps recording until LANDED. The pre-launch samples are stored **after** the flight samples; readers (web viewer, CSV, `bin2csv.py`) reorder them chronologically. If the file was not closed (power loss), `flags` has no finalized bit and the sample count is derived from the file size. Files from older firmware (no header) are read as raw `save_t` arrays.
