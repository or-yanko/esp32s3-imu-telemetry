/**
 * @file protocol.h
 * @brief Packed binary telemetry frame layout and CRC-16-CCITT interface.
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PACKET_HEADER 0xAA55U /* Start-of-frame marker (0x55 0xAA in little-endian) */
#define PACKET_SIZE 20U       /* Fixed wire frame size in bytes */

/**
 * @brief Packed 20-byte binary telemetry frame transmitted over UART.
 */
typedef struct __attribute__((packed))
{
    uint16_t header;       /* Fixed PACKET_HEADER synchronization word */
    uint32_t timestamp_ms; /* Monotonic boot timestamp [ms] */
    int16_t accel_x;       /* Calibrated X-axis acceleration [LSB] */
    int16_t accel_y;       /* Calibrated Y-axis acceleration [LSB] */
    int16_t accel_z;       /* Calibrated Z-axis acceleration [LSB] */
    int16_t gyro_x;        /* Calibrated X-axis angular velocity [LSB] */
    int16_t gyro_y;        /* Calibrated Y-axis angular velocity [LSB] */
    int16_t gyro_z;        /* Calibrated Z-axis angular velocity [LSB] */
    uint16_t crc;          /* CRC-16-CCITT checksum over bytes 0..17 */
} TelemetryPacket;

/**
 * @brief Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF) over a byte buffer.
 *
 * @param[in] data   Pointer to input bytes.
 * @param[in] length Number of bytes to process.
 * @return 16-bit CRC value, or 0 if data is NULL.
 */
uint16_t calc_crc16(const uint8_t data[], size_t length);

/**
 * @brief Populate a telemetry frame and compute its trailing CRC-16 checksum.
 *
 * @param[out] pkt Destination packet struct (no-op if NULL).
 * @param[in]  ts  Timestamp in milliseconds.
 * @param[in]  ax  Calibrated accelerometer X counts.
 * @param[in]  ay  Calibrated accelerometer Y counts.
 * @param[in]  az  Calibrated accelerometer Z counts.
 * @param[in]  gx  Calibrated gyroscope X counts.
 * @param[in]  gy  Calibrated gyroscope Y counts.
 * @param[in]  gz  Calibrated gyroscope Z counts.
 */
void build_packet(TelemetryPacket *pkt, uint32_t ts,
                  int16_t ax, int16_t ay, int16_t az,
                  int16_t gx, int16_t gy, int16_t gz);

/**
 * @brief Validate packet header magic and CRC-16-CCITT checksum.
 *
 * @param[in] pkt Packet to verify.
 * @return true if non-NULL, header matches PACKET_HEADER, and CRC is valid.
 */
bool verify_packet(const TelemetryPacket *pkt);

#endif /* PROTOCOL_H */