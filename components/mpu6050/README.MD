# `mpu6050` — ESP-IDF I2C IMU Driver & Zero-Offset Calibration Component

A deterministic, low-overhead ESP-IDF component for interfacing with the **InvenSense MPU-6050** 6-axis Inertial Measurement Unit (3-axis accelerometer + 3-axis gyroscope) over I2C. Designed for real-time FreeRTOS acquisition pipelines requiring calibrated raw integer telemetry (`int16_t`) as well as scaled floating-point physical units (`g` and `°/s`).

---

## Sensor Configuration & Physical Scaling

- Direct register-level configuration without third-party sensor libraries.
- Automatic chip verification via the `WHO_AM_I` (`0x75`) register, supporting both:
  - `0x68` (MPU-6050)
  - `0x70` (MPU-6500, commonly mounted on GY-521 boards)
- Single-transaction **14-byte I2C burst read** starting at `ACCEL_XOUT_H` (`0x3B`) to minimize I2C overhead and maintain sample coherency across all 6 axes.
- Big-Endian to signed 16-bit (`int16_t`) bitwise reconstruction.

---

## Default Hardware & Sensor Configuration

| Parameter | Setting | Register |
| :--- | :--- | :--- |
| I2C Address | `0x68` | - |
| I2C Clock Speed | `400 kHz` (Fast Mode) | - |
| Power Mode | Active (Sleep disabled) | `PWR_MGMT_1` (`0x6B`) |
| Accelerometer Range | $\pm 2g$ (`16384 LSB/g`) | `ACCEL_CONFIG` (`0x1C`) |
| Gyroscope Range | $\pm 250\text{ deg/s}$ (`131 LSB/(deg/s)`) | `GYRO_CONFIG` (`0x1B`) |
| Sample Rate | `200 Hz` | `SMPLRT_DIV` (`0x19`) |

---

## Burst-Read Memory Layout

`mpu6050_read_raw()` performs one continuous 14-byte read (`0x3B` to `0x48`):

| Buffer Index | Register Address | Content |
| :--- | :--- | :--- |
| `raw[0..1]` | `0x3B..0x3C` | `accel_x` (High, Low) |
| `raw[2..3]` | `0x3D..0x3E` | `accel_y` (High, Low) |
| `raw[4..5]` | `0x3F..0x40` | `accel_z` (High, Low) |
| `raw[6..7]` | `0x41..0x42` | Internal temperature (skipped during parsing) |
| `raw[8..9]` | `0x43..0x44` | `gyro_x` (High, Low) |
| `raw[10..11]` | `0x45..0x46` | `gyro_y` (High, Low) |
| `raw[12..13]` | `0x47..0x48` | `gyro_z` (High, Low) |

---

## API Reference

### Data Types

```c
typedef struct {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
} mpu6050_handle_t;

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_data_t;
```

### Functions

- **`esp_err_t mpu6050_init(mpu6050_handle_t *sensor, int sda_gpio, int scl_gpio)`**
  Initializes the I2C master bus, registers the sensor device at `0x68`, verifies `WHO_AM_I` (`0x68` or `0x70`), wakes the chip from sleep mode, and writes the sampling and sensitivity configuration registers. Returns `ESP_OK` on success or an `esp_err_t` error code.

- **`esp_err_t mpu6050_read_raw(mpu6050_handle_t *sensor, mpu6050_raw_data_t *data)`**
  Reads 14 consecutive bytes starting from `0x3B` and populates `data` with signed 16-bit accelerometer and gyroscope measurements.

---

## CMake Integration

Add `mpu6050` to the `REQUIRES` list in your component's `CMakeLists.txt` (for example, `main/CMakeLists.txt`):

```cmake
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES protocol ring_buffer mpu6050)
```

---

## Quick Usage Example

```c
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050.h"

void app_main(void) {
    mpu6050_handle_t imu = {0};
    if (mpu6050_init(&imu, 8, 9) != ESP_OK) {
        return;
    }

    mpu6050_raw_data_t data = {0};
    while (1) {
        if (mpu6050_read_raw(&imu, &data) == ESP_OK) {
            printf("ACC: %6d %6d %6d | GYRO: %6d %6d %6d\n",
                   data.accel_x, data.accel_y, data.accel_z,
                   data.gyro_x, data.gyro_y, data.gyro_z);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
```