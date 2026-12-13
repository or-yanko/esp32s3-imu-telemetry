# `mpu6050` — ESP-IDF I2C IMU Driver & Zero-Offset Calibration Component

A deterministic, low-overhead ESP-IDF component for interfacing with the **InvenSense MPU-6050** 6-axis Inertial Measurement Unit (3-axis accelerometer + 3-axis gyroscope) over I2C. Designed for real-time FreeRTOS acquisition pipelines requiring calibrated raw integer telemetry (`int16_t`) as well as scaled floating-point physical units (`g` and `°/s`).

---

## Sensor Configuration & Physical Scaling

| Parameter | Accelerometer | Gyroscope |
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
/* Calibrated physical measurements in g and deg/s */
typedef struct {
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
} mpu6050_data_t;
```

---

## API Reference

| Function | Signature | Description |
| :--- | :--- | :--- |
| **`mpu6050_init`** | `esp_err_t mpu6050_init(mpu6050_handle_t *imu, int sda_gpio, int scl_gpio)` | Initializes the I2C master bus, verifies sensor presence (`WHO_AM_I`), wakes the device from sleep mode, and configures $\pm 2\,g$ / $\pm 250\,^\circ/\text{s}$ ranges. |
| **`mpu6050_calibrate`** | `esp_err_t mpu6050_calibrate(mpu6050_handle_t *imu, uint16_t samples)` | Collects `samples` consecutive readings (e.g., `200`) to compute and store stationary zero-offset biases inside `imu`. |
| **`mpu6050_read_raw`** | `esp_err_t mpu6050_read_raw(mpu6050_handle_t *imu, mpu6050_raw_data_t *data)` | Performs a single 14-byte burst read across accelerometer, temperature, and gyroscope registers, returning uncalibrated `int16_t` counts. |
| **`mpu6050_read_calibrated`** | `esp_err_t mpu6050_read_calibrated(mpu6050_handle_t *imu, mpu6050_raw_data_t *data)` | Reads raw registers and subtracts stored calibration offsets in integer arithmetic. |
| **`mpu6050_read`** | `esp_err_t mpu6050_read(mpu6050_handle_t *imu, mpu6050_data_t *data)` | Reads calibrated values and scales them by $1/16384$ ($g$) and $1/131$ ($\text{dps}$). |
| **`mpu6050_deinit`** | `esp_err_t mpu6050_deinit(mpu6050_handle_t *imu)` | Releases I2C driver resources associated with the handle. |

---

## Usage Example

```c
#include "mpu6050.h"

void sensor_example(void)
{
    mpu6050_handle_t imu = {0};
    mpu6050_raw_data_t cal_counts = {0};

    if (mpu6050_init(&imu, 8, 9) != ESP_OK) {
        return;
    }

    /* Sensor must remain flat and stationary during baseline sampling */
    if (mpu6050_calibrate(&imu, 200) != ESP_OK) {
        mpu6050_deinit(&imu);
        return;
    }

    /* Fast integer acquisition path for binary telemetry */
    if (mpu6050_read_calibrated(&imu, &cal_counts) == ESP_OK) {
        /* Pack cal_counts.accel_x..gyro_z into TelemetryPacket */
    }
}
```