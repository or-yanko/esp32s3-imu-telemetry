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

## C API Reference (`protocol.h`)

### `TelemetryPacket`
Packed structure representing a single 20-byte telemetry frame.

```c
typedef struct __attribute__((packed)) {
    uint16_t header;
    uint32_t timestamp_ms;
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    uint16_t crc;
} TelemetryPacket;
```

### `calc_crc16`
```c
uint16_t calc_crc16(const uint8_t data[], size_t length);
```
Computes a 16-bit CRC-16-CCITT checksum over an arbitrary byte buffer.
* **Parameters:** `data` — pointer to input byte array; `length` — number of bytes to process.
* **Safety:** Returns `0` immediately if `data == NULL`.

### `build_packet`
```c
void build_packet(TelemetryPacket *pkt, uint32_t ts,
                  int16_t ax, int16_t ay, int16_t az,
                  int16_t gx, int16_t gy, int16_t gz);
```
Populates all payload fields of `pkt`, sets `pkt->header = 0xAA55`, computes the CRC-16 checksum over the first 18 bytes (`sizeof(TelemetryPacket) - sizeof(uint16_t)`), and writes the result into `pkt->crc`.
* **Safety:** Performs a null-pointer guard (`if (pkt == NULL) return;`).

### `verify_packet`
```c
bool verify_packet(const TelemetryPacket *pkt);
```
Validates an incoming or stored telemetry packet on the receiver side.
* **Checks performed:**
  1. Verifies `pkt != NULL`.
  2. Verifies `pkt->header == 0xAA55`.
  3. Recomputes CRC-16 over bytes `0..17` and verifies exact equality with `pkt->crc`.
* **Returns:** `true` if the frame is synchronized and intact; `false` if corrupted or misaligned.

---

## Error Detection: CRC-16-CCITT

Electrical noise on UART lines or flash write errors can flip individual bits inside a frame. The protocol uses bitwise polynomial division modulo 2 (**CRC-16-CCITT False**) to detect single-bit, double-bit, and burst errors.

* **Generator Polynomial:** $G(x) = x^{16} + x^{12} + x^5 + 1$ (`0x1021`)
* **Initial Seed:** `0xFFFF` (ensures leading `0x00` bytes affect the remainder)
* **Bit Processing Order:** MSB-first (`0x8000` mask test followed by left-shift and conditional XOR)
* **Final XOR Value:** `0x0000`
* **Protected Byte Range:** Bytes `0` through `17` (`18` bytes total)
* **Standard Compliance Vector:** ASCII `"123456789"` evaluates to **`0x29B1`**

---

## Receiver Synchronization Logic

When the host connects mid-stream or encounters a dropped byte over UART, it uses a deterministic framing sequence to recover synchronization:

1. **Header Scan:** Read incoming bytes until the 2-byte sequence `0x55`, `0xAA` (`0xAA55` in Little-Endian) is detected.
2. **Frame Accumulation:** Read the remaining `18` bytes into a 20-byte buffer.
3. **Integrity Validation:** Cast the buffer to `const TelemetryPacket *` and call `verify_packet()`.
4. **Commit or Discard:**
   * If `verify_packet()` returns `true`, extract the sensor values and advance by 20 bytes.
   * If `verify_packet()` returns `false` (indicating either bit corruption or a false-positive `0xAA55` occurrence inside sensor payload bytes), discard the frame and resume scanning from the next byte offset.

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