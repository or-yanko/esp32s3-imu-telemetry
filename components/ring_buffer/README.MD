# `ring_buffer` — Fixed-Capacity Zero-Allocation FIFO Telemetry Queue

A deterministic circular FIFO buffer tailored for real-time producer-consumer pipelines on embedded microcontrollers. Eliminates dynamic heap allocation (`malloc`/`free`) at runtime and decouples high-priority periodic IMU sampling from variable-latency UART/USB transmission.

---

## Memory Footprint & Algorithmic Complexity

| Metric | Value | Notes |
| :--- | :--- | :--- |
| **Capacity (`RING_BUFFER_CAPACITY`)** | `64` packets | Compile-time constant in `ring_buffer.h` |
| **Element Size (`TelemetryPacket`)** | `20` bytes | Packed binary telemetry frame |
| **Total Static RAM Footprint** | `1,280` bytes | Allocated in `.bss` / static memory (`64 × 20 B` + 3 `size_t` indices) |
| **Push / Pop Time Complexity** | $\mathcal{O}(1)$ | Constant-time struct copy and modulo-64 index wrap |
| **Buffering Window @ 200 Hz** | `320 ms` | Absorbs up to $64 \times 5\;\text{ms}$ of downstream UART/OS jitter before packet drop |

---

## Buffer Topology & Overflow Policy

```text
         tail (Consumer Read)                     head (Producer Write)
                 |                                        |
                 v                                        v
   +----+----+-------+-------+-------+-------+-------+----+----+----+
   |    |    | Pkt 0 | Pkt 1 | Pkt 2 |  ...  | Pkt N |    |    |    |   [Capacity: 64]
   +----+----+-------+-------+-------+-------+-------+----+----+----+
              |<-------------- count packets ------------>|
```

- **Non-Overwriting Backpressure Policy:** When `count == RING_BUFFER_CAPACITY`, `rb_push()` preserves existing queued telemetry and immediately returns `false` without mutating `head` or `count`. The caller can track dropped frames deterministically via a counter.
- **Explicit Empty-State Disambiguation:** Maintaining an explicit `count` field alongside `head` and `tail` allows full utilization of all 64 slots without sacrificing a sentinel slot to distinguish empty (`count == 0`) from full (`count == 64`).

---

## Concurrency & Thread-Safety Contract

`RingBuffer` performs plain memory reads and writes without internal locking primitives so it remains portable across bare-metal ISRs and RTOS environments:

- **Single-Task / ISR Context:** Safe to use directly when accessed exclusively from one execution context.
- **Multi-Task FreeRTOS Context (Producer + Consumer):** Because `rb_push()` and `rb_pop()` both read and mutate `rb->count`, concurrent access from tasks at different priorities **must** be serialized using an external FreeRTOS mutex (`xSemaphoreCreateMutex()`):

```c
typedef struct {
    uint8_t *buffer;   // Pointer to backing storage array
    size_t capacity;   // Maximum number of elements
    size_t head;       // Write index
    size_t tail;       // Read index
    size_t count;      // Current number of stored elements
} ring_buffer_t;
```

### Functions

- **`void ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity)`**
  Initializes the ring buffer structure with the provided backing array and resets `head`, `tail`, and `count` to `0`.

- **`bool ring_buffer_push(ring_buffer_t *rb, uint8_t item)`**
  Writes a single element at `head` and advances the index. Returns `true` on success, or `false` if the buffer is full.

- **`bool ring_buffer_pop(ring_buffer_t *rb, uint8_t *out_item)`**
  Reads the oldest element from `tail` into `out_item` and advances the index. Returns `true` on success, or `false` if the buffer is empty.

- **`bool ring_buffer_is_empty(const ring_buffer_t *rb)`**
  Returns `true` if no unread elements are currently stored.

- **`bool ring_buffer_is_full(const ring_buffer_t *rb)`**
  Returns `true` if the buffer has reached its maximum capacity.

- **`void ring_buffer_reset(ring_buffer_t *rb)`**
  Clears the buffer by resetting `head`, `tail`, and `count` without zeroing the underlying memory.

---

## CMake Integration

Add `ring_buffer` to the `REQUIRES` list in your component's `CMakeLists.txt` (for example, `main/CMakeLists.txt`):

```cmake
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES protocol ring_buffer mpu6050)
```

---

## Quick Usage Example

```c
#include <stdio.h>
#include <stdint.h>
#include "ring_buffer.h"

#define RB_CAPACITY 64

void example_usage(void) {
    uint8_t storage[RB_CAPACITY];
    ring_buffer_t rb;

    ring_buffer_init(&rb, storage, RB_CAPACITY);

    // Producer: push bytes into the buffer
    ring_buffer_push(&rb, 0xAA);
    ring_buffer_push(&rb, 0x55);

    // Consumer: pop bytes in FIFO order
    uint8_t byte = 0;
    while (ring_buffer_pop(&rb, &byte)) {
        printf("Read: 0x%02X\n", byte);
    }
}
```