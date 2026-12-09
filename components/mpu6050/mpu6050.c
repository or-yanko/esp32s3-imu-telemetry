/**
 * @file mpu6050.c
 * @brief I2C driver implementation and stationary calibration routines for the MPU-6050.
 */

#include "mpu6050.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* MPU-6050 register map */
#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I 0x75

#define I2C_BUS_FREQ_HZ 400000
#define I2C_TIMEOUT_MS 100

#define ACCEL_1G_RAW_COUNTS 16384
#define ACCEL_SENSITIVITY_2G 16384.0f
#define GYRO_SENSITIVITY_250DPS 131.0f

/**
 * @brief Write a single byte to an MPU-6050 configuration register.
 */
static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t mpu6050_init(mpu6050_handle_t *sensor, int sda_gpio, int scl_gpio)
{
    if (sensor == NULL)
        return ESP_ERR_INVALID_ARG;

    sensor->bus_handle = NULL;
    sensor->dev_handle = NULL;

    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = scl_gpio,
        .sda_io_num = sda_gpio,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &sensor->bus_handle);
    if (ret != ESP_OK)
        return ret;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = I2C_BUS_FREQ_HZ,
    };

    ret = i2c_master_bus_add_device(sensor->bus_handle, &dev_cfg, &sensor->dev_handle);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    /* Verify device identity before modifying configuration registers */
    uint8_t who_reg = REG_WHO_AM_I;
    uint8_t who_val = 0;
    ret = i2c_master_transmit_receive(sensor->dev_handle, &who_reg, 1, &who_val, 1, I2C_TIMEOUT_MS);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }
    if (who_val != MPU6050_WHO_AM_I_VAL && who_val != MPU6500_WHO_AM_I_VAL)
    {
        mpu6050_deinit(sensor);
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* Clear sleep bit (device powers up in sleep mode) */
    ret = write_reg(sensor->dev_handle, REG_PWR_MGMT_1, 0x00);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    /* DLPF = 2: 94 Hz accelerometer / 98 Hz gyro bandwidth, 1 kHz iREG_ACCEL_XOUT_Hnternal sample base */
    ret = write_reg(sensor->dev_handle, REG_CONFIG, 0x02);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    /* Internal output rate = 1 kHz / (1 + 4) = 200 Hz */
    ret = write_reg(sensor->dev_handle, REG_SMPLRT_DIV, 0x04);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    /* Full-scale ranges: gyro +-250 deg/s, accel +-2g */
    ret = write_reg(sensor->dev_handle, REG_GYRO_CONFIG, 0x00);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    ret = write_reg(sensor->dev_handle, REG_ACCEL_CONFIG, 0x00);
    if (ret != ESP_OK)
    {
        mpu6050_deinit(sensor);
        return ret;
    }

    return ESP_OK;
}

esp_err_t mpu6050_deinit(mpu6050_handle_t *sensor)
{
    if (sensor == NULL)
        return ESP_ERR_INVALID_ARG;

    if (sensor->dev_handle != NULL)
    {
        esp_err_t ret = i2c_master_bus_rm_device(sensor->dev_handle);
        if (ret != ESP_OK)
            return ret;
        sensor->dev_handle = NULL;
    }

    if (sensor->bus_handle != NULL)
    {
        esp_err_t ret = i2c_del_master_bus(sensor->bus_handle);
        if (ret != ESP_OK)
            return ret;
        sensor->bus_handle = NULL;
    }

    return ESP_OK;
}

esp_err_t mpu6050_calibrate(mpu6050_handle_t *sensor, uint16_t num_samples) //=========הלוח חייב להיות שטוח יש להוסיף תיקון =========
{
    if (sensor == NULL || num_samples == 0)
        return ESP_ERR_INVALID_ARG;

    int32_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    mpu6050_raw_data_t raw = {0};

    for (uint16_t i = 0; i < num_samples; i++)
    {
        esp_err_t ret = mpu6050_read_raw(sensor, &raw);
        if (ret != ESP_OK)
            return ret;

        sum_ax += raw.accel_x;
        sum_ay += raw.accel_y;
        sum_az += raw.accel_z;
        sum_gx += raw.gyro_x;
        sum_gy += raw.gyro_y;
        sum_gz += raw.gyro_z;

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    sensor->accel_offset_x = (int16_t)(sum_ax / num_samples);
    sensor->accel_offset_y = (int16_t)(sum_ay / num_samples);

    /* Preserve +-1g gravity vector along Z depending on board orientation */
    int32_t avg_az = sum_az / num_samples;
    if (avg_az > 0)
        sensor->accel_offset_z = (int16_t)(avg_az - ACCEL_1G_RAW_COUNTS);
    else
        sensor->accel_offset_z = (int16_t)(avg_az + ACCEL_1G_RAW_COUNTS);

    sensor->gyro_offset_x = (int16_t)(sum_gx / num_samples);
    sensor->gyro_offset_y = (int16_t)(sum_gy / num_samples);
    sensor->gyro_offset_z = (int16_t)(sum_gz / num_samples);

    return ESP_OK;
}

esp_err_t mpu6050_read_raw(mpu6050_handle_t *sensor, mpu6050_raw_data_t *data)
{
    if (sensor == NULL || data == NULL)
        return ESP_ERR_INVALID_ARG;

    /* Burst-read 14 bytes starting at ACCEL_XOUT_H (0x3B) */
    uint8_t start_reg = REG_ACCEL_XOUT_H;
    uint8_t raw[14] = {0};

    esp_err_t ret = i2c_master_transmit_receive(
        sensor->dev_handle, &start_reg, 1, raw, sizeof(raw), I2C_TIMEOUT_MS);
    if (ret != ESP_OK)
        return ret;

    /* Sensor registers are big-endian */
    data->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    data->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    data->accel_z = (int16_t)((raw[4] << 8) | raw[5]);
    /* Bytes [6..7] contain internal die temperature (unused) */
    data->gyro_x = (int16_t)((raw[8] << 8) | raw[9]);
    data->gyro_y = (int16_t)((raw[10] << 8) | raw[11]);
    data->gyro_z = (int16_t)((raw[12] << 8) | raw[13]);

    return ESP_OK;
}

esp_err_t mpu6050_read_calibrated(mpu6050_handle_t *sensor, mpu6050_raw_data_t *data)
{
    if (sensor == NULL || data == NULL)
        return ESP_ERR_INVALID_ARG;

    mpu6050_raw_data_t raw = {0};
    esp_err_t ret = mpu6050_read_raw(sensor, &raw);
    if (ret != ESP_OK)
        return ret;

    data->accel_x = (int16_t)(raw.accel_x - sensor->accel_offset_x);
    data->accel_y = (int16_t)(raw.accel_y - sensor->accel_offset_y);
    data->accel_z = (int16_t)(raw.accel_z - sensor->accel_offset_z);
    data->gyro_x = (int16_t)(raw.gyro_x - sensor->gyro_offset_x);
    data->gyro_y = (int16_t)(raw.gyro_y - sensor->gyro_offset_y);
    data->gyro_z = (int16_t)(raw.gyro_z - sensor->gyro_offset_z);

    return ESP_OK;
}

esp_err_t mpu6050_read(mpu6050_handle_t *sensor, mpu6050_data_t *data)
{
    if (sensor == NULL || data == NULL)
        return ESP_ERR_INVALID_ARG;

    mpu6050_raw_data_t cal = {0};
    esp_err_t ret = mpu6050_read_calibrated(sensor, &cal);
    if (ret != ESP_OK)
        return ret;

    data->accel_x = (float)cal.accel_x / ACCEL_SENSITIVITY_2G;
    data->accel_y = (float)cal.accel_y / ACCEL_SENSITIVITY_2G;
    data->accel_z = (float)cal.accel_z / ACCEL_SENSITIVITY_2G;
    data->gyro_x = (float)cal.gyro_x / GYRO_SENSITIVITY_250DPS;
    data->gyro_y = (float)cal.gyro_y / GYRO_SENSITIVITY_250DPS;
    data->gyro_z = (float)cal.gyro_z / GYRO_SENSITIVITY_250DPS;

    return ESP_OK;
}