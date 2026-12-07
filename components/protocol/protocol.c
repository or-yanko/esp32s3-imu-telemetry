/**
 * @file protocol.c
 * @brief Binary telemetry framing and CRC-16-CCITT implementation.
 */

#include "protocol.h"

#define CRC16_POLY 0x1021U
#define CRC16_INIT 0xFFFFU

uint16_t calc_crc16(const uint8_t data[], size_t length)
{
    if (data == NULL)
        return 0;

    uint16_t crc = CRC16_INIT;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x8000U)
                crc = (uint16_t)((crc << 1) ^ CRC16_POLY);
            else
                crc = (uint16_t)(crc << 1);
        }
    }

    return crc;
}

void build_packet(TelemetryPacket *pkt, uint32_t ts,
                  int16_t ax, int16_t ay, int16_t az,
                  int16_t gx, int16_t gy, int16_t gz)
{
    if (pkt == NULL)
        return;

    pkt->header = PACKET_HEADER;
    pkt->timestamp_ms = ts;
    pkt->accel_x = ax;
    pkt->accel_y = ay;
    pkt->accel_z = az;
    pkt->gyro_x = gx;
    pkt->gyro_y = gy;
    pkt->gyro_z = gz;
    pkt->crc = calc_crc16((const uint8_t *)pkt, sizeof(TelemetryPacket) - sizeof(pkt->crc));
}

bool verify_packet(const TelemetryPacket *pkt)
{
    if (pkt == NULL)
        return false;

    if (pkt->header != PACKET_HEADER)
        return false;

    uint16_t expected_crc = calc_crc16((const uint8_t *)pkt, sizeof(TelemetryPacket) - sizeof(pkt->crc));
    return (pkt->crc == expected_crc);
}