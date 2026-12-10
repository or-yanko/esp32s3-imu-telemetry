#!/usr/bin/env python3
"""Host-side binary telemetry receiver and stream diagnostics for the ESP32 IMU."""

import argparse
import struct
import sys
import time

import serial
import serial.tools.list_ports

PACKET_HEADER = 0xAA55
HEADER_BYTES = struct.pack("<H", PACKET_HEADER)  # 0x55 0xAA in little-endian
PACKET_FORMAT = "<HI6hH"  # header(2), ts_ms(4), 6*int16(12), crc(2) = 20 bytes
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

DEFAULT_BAUD_RATE = 115200
SAMPLE_PERIOD_MS = 5.0
ACCEL_SENSITIVITY = 16384.0  # LSB/g for +-2g
GYRO_SENSITIVITY = 131.0     # LSB/(deg/s) for +-250 dps


def calc_crc16(data: bytes) -> int:
    """Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF) matching protocol.c."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
