# `mpu6050` — ESP-IDF I2C IMU Driver & Zero-Offset Calibration Component

A deterministic, low-overhead ESP-IDF component for interfacing with the **InvenSense MPU-6050** 6-axis Inertial Measurement Unit (3-axis accelerometer + 3-axis gyroscope) over I2C. Designed for real-time FreeRTOS acquisition pipelines requiring calibrated raw integer telemetry (`int16_t`) as well as scaled floating-point physical units (`g` and `°/s`).

---

## Sensor Configuration & Physical Scaling

| Parameter | Accelerometer | Gyroscope |
| :--- | :--- | :--- |
| **Full-Scale Range (FSR)** | $\pm 2\,g$ | $\pm 250\,^\circ/\text{s}$ |
| **ADC Resolution** | 16-bit signed (`int16_t`) | 16-bit signed (`int16_t`) |
| **Sensitivity Scale Factor** | $16,384\;\text{LSB}/g$ | $131.0\;\text{LSB}/(^\circ/\text{s})$ |
| **Output Units (Scaled API)** | $g$ ($1\,g \approx 9.80665\;\text{m/s}^2$) | Degrees per second ($\text{dps}$) |
| **I2C Bus Interface** | 7-bit address `0x68` (`AD0 = GND`), Fast-Mode up to $400\;\text{kHz}$ |

---

## Stationary Zero-Offset Calibration Model

MEMS inertial sensors exhibit static manufacturing bias (zero-rate offset on gyroscopes and zero-$g$ offset on accelerometers). Calling `mpu6050_calibrate()` executes a blocking $N$-sample statistical baseline estimator while the sensor rests flat and stationary:

$$\mathbf{b}_{\text{gyro}} = \frac{1}{N}\sum_{k=1}^{N} \mathbf{g}_{\text{raw}}[k], \qquad b_{\text{accel},\{x,y\}} = \frac{1}{N}\sum_{k=1}^{N} a_{\text{raw},\{x,y\}}[k]$$

- **Gravity Vector Preservation:** The Z-axis accelerometer bias is computed relative to the expected $\pm 1\,g$ ($\pm 16,384\;\text{LSB}$) gravitational reference rather than zero, preserving true gravitational acceleration magnitude regardless of whether the board is mounted upright ($+1.00\,g$) or inverted ($-1.00\,g$).
- **Integer-Domain Subtraction:** `mpu6050_read_calibrated()` applies bias removal directly in `int16_t` arithmetic, avoiding floating-point conversion overhead prior to binary packet serialization.

---

## Data Structures

```c
/* Opaque driver handle holding I2C bus/device state and calibration offsets */
typedef struct {
    /* Internal I2C master handles and int16_t bias offsets */
} mpu6050_handle_t;

/* Signed 16-bit ADC counts (used for compact 20-byte binary telemetry) */
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_data_t;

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