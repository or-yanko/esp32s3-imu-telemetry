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
    return crc


def find_esp32_port() -> str:
    """Auto-detect an attached ESP32 USB-UART bridge port."""
    port_tokens = ("usbmodem", "usbserial", "SLAB", "ttyUSB", "ttyACM")
    for port in serial.tools.list_ports.comports():
        if any(token in port.device for token in port_tokens):
            return port.device
    raise RuntimeError("No ESP32 serial port found. Specify the port explicitly.")


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments for serial port and baud rate."""
    parser = argparse.ArgumentParser(
        description="Receive and validate 200 Hz binary IMU telemetry from ESP32."
    )
    parser.add_argument(
        "port",
        nargs="?",
        help="Serial port path (e.g. /dev/cu.usbmodem1101). Auto-detected if omitted.",
    )
    parser.add_argument(
        "-b",
        "--baud",
        type=int,
        default=DEFAULT_BAUD_RATE,
        help=f"UART baud rate (default: {DEFAULT_BAUD_RATE})",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    try:
        port_name = args.port or find_esp32_port()
        ser = serial.Serial(port_name, args.baud, timeout=0.1)
    except (RuntimeError, serial.SerialException) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)

    print(f"Connected to {port_name} at {args.baud} baud...")
    ser.reset_input_buffer()

    rx_buf = bytearray()
    valid_packets = 0
    crc_errors = 0
    missed_samples = 0
    last_ts: int | None = None

    window_start = time.monotonic()
    window_packets = 0
    measured_hz = 0.0

    try:
        while True:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                rx_buf.extend(chunk)

            while len(rx_buf) >= PACKET_SIZE:
                hdr_idx = rx_buf.find(HEADER_BYTES)

                if hdr_idx == -1:
                    # Retain trailing byte in case 0x55 arrived at chunk boundary
                    del rx_buf[:-1]
                    break

                if hdr_idx > 0:
                    del rx_buf[:hdr_idx]

                if len(rx_buf) < PACKET_SIZE:
                    break

                frame = bytes(rx_buf[:PACKET_SIZE])
                _header, ts_ms, ax, ay, az, gx, gy, gz, rx_crc = struct.unpack(
                    PACKET_FORMAT, frame
                )

                if calc_crc16(frame[:-2]) == rx_crc:
                    del rx_buf[:PACKET_SIZE]
                    valid_packets += 1
                    window_packets += 1

                    # Detect gaps exceeding 1.5x the nominal 5 ms sampling period
                    if last_ts is not None:
                        dt = ts_ms - last_ts
                        if dt > 8:
                            missed_samples += max(1, round(dt / SAMPLE_PERIOD_MS) - 1)
                    last_ts = ts_ms

                    now = time.monotonic()
                    elapsed = now - window_start
                    if elapsed >= 0.5:
                        measured_hz = window_packets / elapsed
                        window_packets = 0
                        window_start = now

                    # Throttle stdout updates to ~20 Hz to avoid terminal I/O backpressure
                    if valid_packets % 10 == 0:
                        print(
                            f"\rRate: {measured_hz:5.1f} Hz | "
                            f"Pkts: {valid_packets:6d} | CRC Err: {crc_errors} | Missed: {missed_samples} | "
                            f"ACC[g]: {ax / ACCEL_SENSITIVITY:+5.2f} {ay / ACCEL_SENSITIVITY:+5.2f} {az / ACCEL_SENSITIVITY:+5.2f} | "
                            f"GYRO[dps]: {gx / GYRO_SENSITIVITY:+6.1f} {gy / GYRO_SENSITIVITY:+6.1f} {gz / GYRO_SENSITIVITY:+6.1f}",
                            end="",
                            flush=True,
                        )
                else:
                    # False header match in payload; advance 1 byte to resynchronize
                    crc_errors += 1
                    del rx_buf[:1]

    except KeyboardInterrupt:
        print(
            f"\nStopped. Total valid packets: {valid_packets}, "
            f"CRC errors: {crc_errors}, Missed: {missed_samples}"
        )
    finally:
        ser.close()


if __name__ == "__main__":
    main()