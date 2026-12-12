# `protocol` — Packed Binary Framing & CRC-16-CCITT Serialization Component

A platform-independent C serialization and integrity-verification component defining the wire protocol for 6-axis IMU telemetry. Encapsulates fixed-width memory layout (`__attribute__((packed))`), start-of-frame synchronization (`0xAA55`), and bitwise **CRC-16-CCITT** error detection.

---

## Wire-Level Frame Layout (`20 Bytes`, Little-Endian)

Without compiler packing, an ARM/Xtensa toolchain inserts 2 bytes of alignment padding between the 2-byte `header` and the 4-byte `timestamp_ms`, inflating the struct to 22 bytes and introducing uninitialized stack bytes into the CRC calculation. `TelemetryPacket` enforces strict contiguous byte packing:

```text
Byte Offset:  0   1   2   3   4   5   6   7   8   9  10  11  12  13  14  15  16  17  18  19
            +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
Field:      |0x55|0xAA|  timestamp_ms | accel_x| accel_y| accel_z| gyro_x | gyro_y | gyro_z |  crc  |
            +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
            |<------- Header + Timestamp + 6-Axis Payload (18 Bytes Covered by CRC) ------->|<-CRC->|
```

| Offset | Size | C Type | Field | Endianness / Encoding |
| :--- | :--- | :--- | :--- | :--- |
| `0..1` | 2 B | `uint16_t` | `header` | Fixed magic word `0xAA55` (`0x55`, `0xAA` on wire) |
| `2..5` | 4 B | `uint32_t` | `timestamp_ms` | Monotonic boot timestamp in milliseconds |
| `6..7` | 2 B | `int16_t` | `accel_x` | Signed two's complement accelerometer X |
| `8..9` | 2 B | `int16_t` | `accel_y` | Signed two's complement accelerometer Y |
| `10..11` | 2 B | `int16_t` | `accel_z` | Signed two's complement accelerometer Z |
| `12..13` | 2 B | `int16_t` | `gyro_x` | Signed two's complement gyroscope X |
| `14..15` | 2 B | `int16_t` | `gyro_y` | Signed two's complement gyroscope Y |
| `16..17` | 2 B | `int16_t` | `gyro_z` | Signed two's complement gyroscope Z |
| `18..19` | 2 B | `uint16_t` | `crc` | CRC-16-CCITT over bytes `0..17` |

---

## CRC-16-CCITT Specification

`calc_crc16()` implements standard **CRC-16/CCITT-FALSE** over the first `sizeof(TelemetryPacket) - sizeof(uint16_t)` (`18`) bytes:

- **Generator Polynomial:** $G(x) = x^{16} + x^{12} + x^5 + 1$ (`0x1021`)
- **Initial Seed:** `0xFFFF`
- **Bit Ordering:** MSB-first (`0x8000` mask), no input reflection, no output reflection, `0x0000` final XOR
- **Error Detection Guarantees:** Detects 100% of single-bit errors, double-bit errors, any odd number of bit errors, and all burst errors up to 16 bits in length.

---

## API Reference

| Function | Signature | Description |
| :--- | :--- | :--- |
| **`calc_crc16`** | `uint16_t calc_crc16(const uint8_t data[], size_t length)` | Computes the 16-bit CCITT checksum over an arbitrary byte buffer. Returns `0` if `data == NULL`. |
| **`build_packet`** | `void build_packet(TelemetryPacket *pkt, uint32_t ts, int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)` | Populates `header = 0xAA55`, writes timestamp and all 6 sensor axes, and appends the computed CRC over bytes `0..17`. |
| **`verify_packet`** | `bool verify_packet(const TelemetryPacket *pkt)` | Validates `pkt != NULL`, checks `pkt->header == PACKET_HEADER`, and verifies `calc_crc16(pkt, 18) == pkt->crc`. |

---

## Bandwidth & Throughput Budget

At the target IMU sampling rate of $f_s = 200\text{ Hz}$:

$$\text{Payload Data Rate} = 20\text{ bytes/frame} \times 200\text{ frames/s} = 4,000\text{ bytes/s} = 32,000\text{ bps}$$

Over a standard **115,200 bps** UART link (8N1 framing, 10 bits per byte):

$$\text{Effective UART Bandwidth} = \frac{115,200}{10} = 11,520\text{ bytes/s}$$

$$\text{Link Utilization} = \frac{4,000}{11,520} \approx 34.7\%$$

This leaves over **65%** link headroom for bidirectional CLI commands, diagnostic logs, and burst transfers without saturating the serial bus.

---

## Host-Side Unit Testing

The protocol implementation is verified natively on macOS/Linux using `clang` via `test_protocol.c`:

```bash
clang -Wall -Wextra protocol.c test_protocol.c -o protocol_test && ./protocol_test
```

**Verified Test Cases:**
* Standard CRC-16-CCITT vector validation (`"123456789"` $\rightarrow$ `0x29B1`).
* Exact binary structure size verification (`sizeof(TelemetryPacket) == 20`).
* Round-trip packet serialization (`build_packet`) and validation (`verify_packet`).
* Single-bit fault injection (`pkt.accel_x ^= 0x0001`) confirming corrupted frames are rejected.