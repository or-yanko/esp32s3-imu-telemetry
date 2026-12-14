<div align="center">

# ⚡ ESP32 Real-Time IMU Binary Telemetry Engine
### Deterministic 200Hz 6-Axis Data Acquisition & Zero-Allocation UART Streaming Pipeline

[![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.x-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/)
[![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20(1000Hz)-00979D?style=for-the-badge&logo=freertos&logoColor=white)](https://www.freertos.org/)
[![C11](https://img.shields.io/badge/Firmware-C11%20Embedded-00599C?style=for-the-badge&logo=c&logoColor=white)](https://en.wikipedia.org/wiki/C11_(C_standard_revision))
[![Python](https://img.shields.io/badge/Host%20Parser-Python%203.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg?style=for-the-badge)](https://opensource.org/licenses/MIT)

*A high-reliability, low-latency embedded telemetry system engineered with strict real-time scheduling, static memory allocation, mutex-synchronized lock-free-style ring buffering, and hardware-agnostic binary framing.*

</div>

---

## 📋 Table of Contents
- [🎯 Engineering Overview](#-engineering-overview)
- [🏗️ System Architecture & RTOS Design](#-system-architecture--rtos-design)
- [📊 Bandwidth & Timing Budget Analysis](#-bandwidth--timing-budget-analysis)
- [📦 Binary Protocol Specification (20-Byte Frame)](#-binary-protocol-specification-20-byte-frame)
- [🧮 Sensor Physics & Calibration Math](#-sensor-physics--calibration-math)
- [🛡️ Edge-Case Handling & Fault Tolerance](#-edge-case-handling--fault-tolerance)
- [🔌 Hardware Wiring & Pinout](#-hardware-wiring--pinout)
- [📂 Repository Structure](#-repository-structure)
- [🚀 Build, Flash & Execution Guide](#-build-flash--execution-guide)
- [🔮 Future Roadmap](#-future-roadmap)

---

## 🎯 Engineering Overview

In high-frequency robotics, flight controllers, and vibration analysis systems, standard text-based telemetry (`printf` / JSON / CSV) introduces severe bottlenecks: high CPU overhead for string formatting, bloated payload sizes, and non-deterministic UART transmission delays.

This project solves these challenges by implementing an end-to-end **binary telemetry pipeline** on the **ESP32** interfacing with an **MPU-6050** 6-axis Inertial Measurement Unit (IMU). By decoupling sensor acquisition from serial transmission via a statically allocated **FreeRTOS Producer-Consumer** architecture, the system guarantees jitter-free **200 Hz** sampling with **0% packet loss** and hardware-grade **CRC-16-CCITT** data integrity verification.

---

## 🏗️ System Architecture & RTOS Design

The firmware is built around a strict **Producer-Consumer concurrency model** running on FreeRTOS configured with a **1000 Hz tick rate** ($1\text{ ms}$ kernel resolution).

```text
┌───────────────────┐     I2C Bus (400 kHz)     ┌────────────────────────────────────────────────────────┐
│   MPU-6050 IMU    │ ────────────────────────► │                 ESP32 Microcontroller                  │
│ (Accel + Gyro)    │   14-Byte Burst Read      │                                                        │
└───────────────────┘                           │  ┌──────────────────────────────────────────────────┐  │
                                                │  │  PRODUCER TASK: sensor_producer_task             │  │
                                                │  │  • Priority: 5 (High) | Cadence: 200 Hz (5 ms)   │  │
                                                │  │  • Timing: vTaskDelayUntil() (Zero-Drift)        │  │
                                                │  │  • Action: Read -> Bias Sub -> Pack -> CRC-16    │  │
                                                │  └────────────────────────┬─────────────────────────┘  │
                                                │                           │ xSemaphoreTake(2ms)        │
                                                │                           ▼                            │
                                                │  ┌──────────────────────────────────────────────────┐  │
                                                │  │  SHARED MEMORY: Static RingBuffer                │  │
                                                │  │  • Capacity: 64 Frames (1,280 Bytes Static RAM)  │  │
                                                │  │  • Zero malloc/free (Heap Fragmentation-Free)    │  │
                                                │  └────────────────────────┬─────────────────────────┘  │
                                                │                           │ xSemaphoreTake(5ms)        │
                                                │                           ▼                            │
                                                │  ┌──────────────────────────────────────────────────┐  │
                                                │  │  CONSUMER TASK: uart_consumer_task               │  │
                                                │  │  • Priority: 4 (Normal) | Event-Driven Drain     │  │
                                                │  │  • Action: Pop Frame -> Raw stdout fwrite()      │  │
                                                │  └────────────────────────┬─────────────────────────┘  │
                                                └───────────────────────────┼────────────────────────────┘
                                                                            │
                                                                 UART / USB-CDC (Raw Binary)
                                                                 115,200 Baud | 8N1 | LF Mode
                                                                            │
                                                                            ▼
                                                ┌────────────────────────────────────────────────────────┐
                                                │           HOST RECEIVER (telemetry_reader.py)          │
                                                │  • Sliding-Window Byte Synchronizer (0xAA55)           │
                                                │  • Real-Time CRC-16-CCITT Integrity Engine             │
                                                │  • Timestamp Delta & Jitter Watchdog                   │
                                                │  • Physical Unit Conversion & Live CLI Telemetry       │
                                                └────────────────────────────────────────────────────────┘
```

### Key Architectural Decisions
1. **Priority Inversion Prevention:** The `sensor_producer_task` executes at **Priority 5**, preempting the `uart_consumer_task` (**Priority 4**). This ensures that blocking I/O on the UART peripheral never delays the exact $5\text{ ms}$ I2C sampling window.
2. **Deterministic Scheduling (`vTaskDelayUntil`):** Unlike relative delays (`vTaskDelay`), `vTaskDelayUntil` tracks the exact wake-up tick count, compensating for I2C read execution time and preventing cumulative clock drift.
3. **Zero Dynamic Memory Allocation:** The `RingBuffer` is statically allocated (`64 * 20 = 1,280 bytes`) in `.bss` memory. No `malloc()` or `free()` calls occur during runtime, completely eliminating heap fragmentation and non-deterministic allocation latency.
4. **Silent Runtime Logs (`ESP_LOG_NONE`):** Immediately prior to spawning the streaming tasks, the ESP-IDF runtime logging subsystem is silenced (`esp_log_level_set("*", ESP_LOG_NONE)`), ensuring asynchronous system warnings never inject ASCII characters into the binary stream.

---

## 📊 Bandwidth & Timing Budget Analysis

A critical requirement of real-time telemetry is proving mathematically that the transport layer can sustain the generation rate without buffer overflow:

* **Frame Size:** $20\text{ bytes} = 160\text{ bits}$
* **UART Framing Overhead (8N1):** $1\text{ start bit} + 8\text{ data bits} + 1\text{ stop bit} = 10\text{ bits per byte}$
* **Total Wire Bits per Packet:** $20\text{ bytes} \times 10\text{ bits/byte} = 200\text{ bits/packet}$
* **Target Sampling Rate:** $200\text{ Hz}$ ($200\text{ packets/sec}$)
* **Required Bitrate:**
  $$\text{Bitrate}_{\text{req}} = 200\text{ packets/s} \times 200\text{ bits/packet} = 40,000\text{ bps} \text{ (40 kbps)}$$
* **Channel Utilization at 115,200 Baud:**
  $$\text{Utilization} = \frac{40,000}{115,200} \approx 34.72\%$$

With **~65.3% headroom** remaining on the serial bus and a **64-packet ring buffer** capable of absorbing up to **$320\text{ ms}$** of host OS USB-polling stalls, the pipeline operates well within safe real-time margins.

---

## 📦 Binary Protocol Specification (20-Byte Frame)

Each telemetry frame is packed using `__attribute__((packed))` to prevent compiler structure padding, ensuring an identical memory layout across the Xtensa/RISC-V ESP32 architecture and x86_64/ARM64 host machines (`<HI6hH` in Python `struct` notation).

| Byte Offset | Size | C Data Type | Python Format | Field Name | Description & Encoding |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0x00` | `2 B` | `uint16_t` | `H` | `header` | Fixed Start-of-Frame (SOF) sync word: `0xAA55` (`0x55 0xAA` Little-Endian) |
| `0x02` | `4 B` | `uint32_t` | `I` | `timestamp_ms` | Monotonic uptime in milliseconds (`esp_timer_get_time() / 1000`) |
| `0x06` | `2 B` | `int16_t` | `h` | `accel_x` | Bias-calibrated X-axis linear acceleration |
| `0x08` | `2 B` | `int16_t` | `h` | `accel_y` | Bias-calibrated Y-axis linear acceleration |
| `0x0A` | `2 B` | `int16_t` | `h` | `accel_z` | Bias-calibrated Z-axis linear acceleration |
| `0x0C` | `2 B` | `int16_t` | `h` | `gyro_x` | Bias-calibrated X-axis angular velocity (Roll rate) |
| `0x0E` | `2 B` | `int16_t` | `h` | `gyro_y` | Bias-calibrated Y-axis angular velocity (Pitch rate) |
| `0x10` | `2 B` | `int16_t` | `h` | `gyro_z` | Bias-calibrated Z-axis angular velocity (Yaw rate) |
| `0x12` | `2 B` | `uint16_t` | `H` | `crc` | **CRC-16-CCITT** checksum computed over bytes `0x00` through `0x11` |

### Checksum Algorithm Parameters
* **Standard:** CRC-16-CCITT (False)
* **Polynomial:** $0x1021$ ($x^{16} + x^{12} + x^5 + 1$)
* **Initial Value:** $0xFFFF$
* **Input/Output Reflection:** None (`RefIn = False`, `RefOut = False`)

---

## 🧮 Sensor Physics & Calibration Math

### 1. Stationary Zero-Offset Calibration
Upon boot, `mpu6050_calibrate()` samples the stationary sensor $N = 200$ times to compute the static DC bias vector $\mathbf{b} = [b_{ax}, b_{ay}, b_{az}, b_{gx}, b_{gy}, b_{gz}]^T$. Assuming the sensor rests flat on the $XY$-plane, gravity ($+1g \approx 16384\text{ LSB}$) is preserved along the $Z$-axis while orthogonal offsets are nulled:

$$b_{a,\{x,y\}} = \frac{1}{N}\sum_{k=1}^{N} a_{\{x,y\}}[k], \quad b_{az} = \left(\frac{1}{N}\sum_{k=1}^{N} a_z[k]\right) - 16384$$

$$b_{g,\{x,y,z\}} = \frac{1}{N}\sum_{k=1}^{N} g_{\{x,y,z\}}[k]$$

### 2. Physical Unit Conversion (Host Side)
Raw 16-bit signed integers are transmitted over the wire to save bandwidth and CPU cycles on the MCU, and converted to SI/engineering units on the host:

$$\mathbf{a}_{\text{g}} = \frac{\mathbf{a}_{\text{raw}}}{16384.0}\text{ [g]} \quad (\pm 2g \text{ Full-Scale Range})$$

$$\boldsymbol{\omega}_{\text{dps}} = \frac{\boldsymbol{\omega}_{\text{raw}}}{131.0}\text{ [}^\circ\text{/s]} \quad (\pm 250^\circ\text{/s Full-Scale Range})$$

---

## 🛡️ Edge-Case Handling & Fault Tolerance

* **UART `0x0A` Byte Corruption Prevention:** By default, ESP-IDF's VFS console driver translates every newline byte (`0x0A`) into CRLF (`0x0D 0x0A`), which corrupts binary frames whenever a sensor reading or CRC contains the byte `0x0A`. This project explicitly configures `CONFIG_LIBC_STDOUT_LINE_ENDING_LF=y` to guarantee bit-transparent binary transmission.
* **False-Header Resynchronization:** If the host receiver connects mid-stream or encounters a payload sequence matching `0x55 0xAA`, the sliding-window parser validates the trailing CRC-16. Upon CRC mismatch, it discards only **1 byte** (`del rx_buf[:1]`) rather than flushing the entire buffer, achieving sub-millisecond stream lock without losing subsequent valid frames.
* **Timestamp Continuity Watchdog:** The Python parser inspects `timestamp_ms` deltas between consecutive valid frames ($\Delta t = t_n - t_{n-1}$). Any gap exceeding $8\text{ ms}$ is flagged and accumulated in the `Missed` counter, providing immediate visibility into USB/UART scheduling drops.

---

## 🔌 Hardware Wiring & Pinout

| MPU-6050 Module Pin | ESP32 GPIO Pin | Electrical / Protocol Role |
| :--- | :--- | :--- |
| **VCC** | `3.3V` | Regulated 3.3V Logic Supply |
| **GND** | `GND` | Common Ground Reference |
| **SDA** | `GPIO 8` | I2C Bidirectional Serial Data (Internal/External Pull-up) |
| **SCL** | `GPIO 9` | I2C Serial Clock (`400 kHz` Fast Mode) |
| **AD0** | `GND` (Floating/Low) | Sets I2C Slave Address to `0x68` |

---

## 📂 Repository Structure

```text
esp32-mpu6050-telemetry/
├── components/
│   ├── mpu6050/                  # Modular I2C IMU Driver Component
│   │   ├── include/mpu6050.h     # Public API, register map & sensitivity constants
│   │   ├── mpu6050.c             # Burst read, calibration & scale conversion logic
│   │   └── CMakeLists.txt
│   ├── protocol/                 # Binary Framing & Integrity Component
│   │   ├── include/protocol.h    # Packed 20-byte TelemetryPacket struct definition
│   │   ├── protocol.c            # Bitwise CRC-16-CCITT & packet serialization
│   │   └── CMakeLists.txt
│   └── ring_buffer/              # Thread-Safe Static Circular Buffer Component
│       ├── include/ring_buffer.h # 64-slot ring buffer interface
│       ├── ring_buffer.c         # O(1) push/pop operations with overflow protection
│       └── CMakeLists.txt
├── main/
│   ├── main.c                    # FreeRTOS Producer-Consumer tasks & system init
│   └── CMakeLists.txt            # Component dependency registration
├── telemetry_reader.py           # Cross-platform Python serial parser & live monitor
├── requirements.txt              # Host Python dependencies (pyserial)
├── sdkconfig                     # Pre-configured 1000Hz RTOS tick & LF UART settings
└── README.md                     # Technical documentation
```

---

## Hardware Setup & Wiring

Connect the MPU-6050 (GY-521 breakout board) to the ESP32-S3 over I2C:

| ESP32-S3 Pin | MPU-6050 Pin | Function | Notes |
| :--- | :--- | :--- | :--- |
| **3V3** | **VCC** | Power Supply | 3.3V logic level (do not connect to 5V) |
| **GND** | **GND** | Common Ground | Shared ground reference |
| **GPIO 8** | **SDA** | I2C Data | Defined by `SDA_GPIO` in `main.c` |
| **GPIO 9** | **SCL** | I2C Clock | Defined by `SCL_GPIO` in `main.c` |
| **GND** *(optional)* | **AD0** | I2C Address Select | Low = `0x68` (default on GY-521 via pull-down) |

```text
  ESP32-S3                 MPU-6050 (GY-521)
 +---------+              +-----------------+
 |     3V3 |------------->| VCC             |
 |     GND |------------->| GND             |
 |  GPIO 8 |<------------>| SDA             |
 |  GPIO 9 |------------->| SCL             |
 |         |     GND ---->| AD0 (Addr 0x68) |
 +---------+              +-----------------+
```

---

## 🚀 Build, Flash & Execution Guide

### Prerequisites
* **ESP-IDF v5.0+** installed and exported in your terminal environment.
* **Python 3.10+** on the host machine.

### 1. Build & Flash Firmware
Ensure the IMU sensor is resting **flat and stationary** prior to powering on or flashing, as the 200-sample calibration routine executes immediately on boot:

```bash
# Load ESP-IDF environment (macOS/Linux example)
source ~/esp/esp-idf/export.sh

# Compile and flash firmware to ESP32
idf.py build flash
```

*(Note: Do not use `idf.py monitor` during normal operation, as it attempts to decode raw binary `0xAA55` packets as UTF-8 text).*

### 2. Launch Host Telemetry Receiver
Install the required serial library and execute the Python parser:

```bash
pip install -r requirements.txt
python3 telemetry_reader.py
```

To specify a serial port explicitly:
```bash
python3 telemetry_reader.py /dev/cu.usbmodem1101   # macOS
python3 telemetry_reader.py /dev/ttyUSB0          # Linux
python3 telemetry_reader.py COM3                  # Windows
```

### Expected Live Output
```text
Connecting to /dev/cu.usbmodem1101 at 115200 baud...
Rate: 200.0 Hz | Pkts:  14200 | CRC Err: 0 | Missed: 0 | ACC[g]: +0.00 -0.00 -1.00 | GYRO[dps]:   +0.0 -0.1 +0.0
```

---

## 🔮 Future Roadmap

- [ ] **On-Chip Sensor Fusion:** Implement a Madgwick or Complementary Filter on the ESP32 to compute real-time Roll, Pitch, and Yaw quaternions/Euler angles.
- [ ] **Binary Data Logger & Real-Time Plotter:** Extend `telemetry_reader.py` with asynchronous CSV/Parquet disk logging and live `pyqtgraph` 6-axis waveform visualization.
- [ ] **Bidirectional Command Protocol:** Implement a host-to-device binary command frame (`0x55AA`) to trigger on-demand recalibration or dynamically adjust sampling rates (`100 Hz` – `1000 Hz`) without resetting the MCU.
- [ ] **DMA-Driven UART Transfers:** Migrate `stdout` writes to `uart_write_bytes()` backed by hardware DMA ring buffers to reduce CPU utilization even further.