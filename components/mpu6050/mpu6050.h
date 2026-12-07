/**
 * @file mpu6050.h
 * @brief ESP-IDF I2C driver and stationary calibration interface for the MPU-6050 IMU.
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#define MPU6050_I2C_ADDR 0x68     /* Default 7-bit I2C address (AD0 tied to GND) */
#define MPU6050_WHO_AM_I_VAL 0x68 /* Expected WHO_AM_I register value for MPU-6050 */
#define MPU6500_WHO_AM_I_VAL 0x70 /* Compatible WHO_AM_I value on MPU-6500/9250 clones */

/**
 * @brief Signed 16-bit ADC counts for accelerometer and gyroscope axes.
 */
typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_data_t;

/**
 * @brief Scaled physical IMU measurements.
 */
typedef struct
{
    float accel_x; /* Acceleration along X-axis [g] */
    float accel_y; /* Acceleration along Y-axis [g] */
    float accel_z; /* Acceleration along Z-axis [g] */
    float gyro_x;  /* Angular velocity around X-axis [deg/s] */
    float gyro_y;  /* Angular velocity around Y-axis [deg/s] */
    float gyro_z;  /* Angular velocity around Z-axis [deg/s] */
} mpu6050_data_t;

/**
 * @brief Driver instance state, I2C handles, and stored zero-offset biases.
 */
typedef struct
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    int16_t accel_offset_x;
    int16_t accel_offset_y;
    int16_t accel_offset_z;
    int16_t gyro_offset_x;
    int16_t gyro_offset_y;
    int16_t gyro_offset_z;
} mpu6050_handle_t;

/**
 * @brief Initialize the I2C master bus, verify device ID, and wake the sensor.
 *
 * Configures full-scale ranges to +-2g (accelerometer) and +-250 deg/s (gyroscope).
 *
 * @param[out] sensor   Pointer to an uninitialized driver handle.
 * @param[in]  sda_gpio GPIO number for I2C SDA.
 * @param[in]  scl_gpio GPIO number for I2C SCL.
 * @return ESP_OK on success, or an ESP-IDF error code if bus setup or WHO_AM_I check fails.
 */
esp_err_t mpu6050_init(mpu6050_handle_t *sensor, int sda_gpio, int scl_gpio);

/**
 * @brief Release I2C device and bus resources associated with the sensor handle.
 *
 * @param[in,out] sensor Pointer to an initialized driver handle.
 * @return ESP_OK on success, or an ESP-IDF error code on teardown failure.
 */
esp_err_t mpu6050_deinit(mpu6050_handle_t *sensor);

/**
 * @brief Estimate stationary zero-offset biases by averaging consecutive samples.
 *
 * @note Keep the sensor flat and motionless for the duration of the calibration.
 *
 * @param[in,out] sensor      Pointer to an initialized driver handle.
 * @param[in]     num_samples Number of samples to average.
 * @return ESP_OK on success, or an ESP-IDF error code if I2C reads fail.
 */
esp_err_t mpu6050_calibrate(mpu6050_handle_t *sensor, uint16_t num_samples);

/**
 * @brief Read uncalibrated 16-bit ADC counts directly from sensor registers.
 *
 * @param[in]  sensor Pointer to an initialized driver handle.
 * @param[out] data   Destination struct for raw accelerometer and gyroscope counts.
 * @return ESP_OK on success, or an ESP-IDF error code on I2C transfer failure.
 */
esp_err_t mpu6050_read_raw(mpu6050_handle_t *sensor, mpu6050_raw_data_t *data);

/**
 * @brief Read 16-bit ADC counts with stored calibration offsets subtracted.
 *
 * @param[in]  sensor Pointer to an initialized driver handle.
 * @param[out] data   Destination struct for bias-compensated counts.
 * @return ESP_OK on success, or an ESP-IDF error code on I2C transfer failure.
 */
esp_err_t mpu6050_read_calibrated(mpu6050_handle_t *sensor, mpu6050_raw_data_t *data);

/**
 * @brief Read calibrated measurements scaled to physical units (g and deg/s).
 *
 * @param[in]  sensor Pointer to an initialized driver handle.
 * @param[out] data   Destination struct for scaled floating-point values.
 * @return ESP_OK on success, or an ESP-IDF error code on I2C transfer failure.
 */
esp_err_t mpu6050_read(mpu6050_handle_t *sensor, mpu6050_data_t *data);

#endif /* MPU6050_H */