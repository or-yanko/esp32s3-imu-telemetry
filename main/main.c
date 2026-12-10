/**
 * @file main.c
 * @brief FreeRTOS producer-consumer pipeline for 200 Hz binary IMU telemetry over UART.
 */

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "mpu6050.h"
#include "protocol.h"
#include "ring_buffer.h"

#define SDA_GPIO 8
#define SCL_GPIO 9
#define SAMPLE_PERIOD_MS 5
#define CALIBRATION_SAMPLES 200

static const char *TAG = "MAIN";

static mpu6050_handle_t imu = {0};
static RingBuffer rb;
static SemaphoreHandle_t rb_mutex = NULL;
static volatile uint32_t dropped_packets = 0;

/**
 * @brief Sample the IMU at 200 Hz and enqueue packed frames into the ring buffer.
 *
 * Uses vTaskDelayUntil() for deterministic cadence (requires configTICK_RATE_HZ >= 1000).
 *
 * @param[in] arg Unused task parameter.
 */
static void sensor_producer_task(void *arg)
{
    (void)arg;
    mpu6050_raw_data_t cal = {0};
    TelemetryPacket pkt;

    TickType_t period_ticks = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);
    if (period_ticks == 0)
        period_ticks = 1;

    TickType_t last_wake_time = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last_wake_time, period_ticks);

        if (mpu6050_read_calibrated(&imu, &cal) != ESP_OK)
            continue;

        uint32_t ts_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        build_packet(&pkt, ts_ms,
                     cal.accel_x, cal.accel_y, cal.accel_z,
                     cal.gyro_x, cal.gyro_y, cal.gyro_z);

        if (xSemaphoreTake(rb_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
            if (!rb_push(&rb, &pkt))
                dropped_packets++;
            xSemaphoreGive(rb_mutex);
        }
    }
}

/**
 * @brief Drain queued telemetry packets and write raw binary frames to stdout.
 *
 * @param[in] arg Unused task parameter.
 */
static void uart_consumer_task(void *arg)
{
    (void)arg;
    TelemetryPacket pkt;

    while (1)
    {
        bool has_packet = false;

        if (xSemaphoreTake(rb_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            has_packet = rb_pop(&rb, &pkt);
            xSemaphoreGive(rb_mutex);
        }

        if (has_packet)
        {
            fwrite(&pkt, 1, sizeof(TelemetryPacket), stdout);
            fflush(stdout);
        }
        else
            vTaskDelay(1);
    }
}

/**
 * @brief Initialize hardware and synchronization primitives, calibrate IMU, and spawn tasks.
 */
void app_main(void)
{
    esp_err_t ret = mpu6050_init(&imu, SDA_GPIO, SCL_GPIO);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "MPU-6050 init failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "Calibrating... keep sensor flat and still");
    ret = mpu6050_calibrate(&imu, CALIBRATION_SAMPLES);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Calibration failed: %s", esp_err_to_name(ret));
        mpu6050_deinit(&imu);
        return;
    }

    rb_init(&rb);
    rb_mutex = xSemaphoreCreateMutex();
    if (rb_mutex == NULL)
    {
        ret = mpu6050_read(&imu, &data);
        if (ret == ESP_OK)
        {
            printf("ACC [g]: %6.2f %6.2f %6.2f | GYRO [dps]: %7.2f %7.2f %7.2f\n",
                   data.accel_x, data.accel_y, data.accel_z,
                   data.gyro_x, data.gyro_y, data.gyro_z);
        }
        else
            ESP_LOGW(TAG, "read failed: %s", esp_err_to_name(ret));

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}