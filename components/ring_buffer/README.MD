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
if (xSemaphoreTake(rb_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
    if (!rb_push(&rb, &pkt)) {
        dropped_packets++;
    }
    xSemaphoreGive(rb_mutex);
}
```

---

## API Reference

| Function | Signature | Complexity | Description |
| :--- | :--- | :--- | :--- |
| **`rb_init`** | `void rb_init(RingBuffer *rb)` | $\mathcal{O}(N)$ | Zeroes the backing array and resets `head`, `tail`, and `count` to `0`. |
| **`rb_push`** | `bool rb_push(RingBuffer *rb, const TelemetryPacket *pkt)` | $\mathcal{O}(1)$ | Copies `*pkt` into `buffer[head]`, advances `head`, and increments `count`. Returns `false` if full or `NULL`. |
| **`rb_pop`** | `bool rb_pop(RingBuffer *rb, TelemetryPacket *out_pkt)` | $\mathcal{O}(1)$ | Copies oldest frame from `buffer[tail]` into `*out_pkt`, advances `tail`, and decrements `count`. Returns `false` if empty or `NULL`. |
| **`rb_is_empty`** | `bool rb_is_empty(const RingBuffer *rb)` | $\mathcal{O}(1)$ | Returns `true` if `rb == NULL` or `rb->count == 0`. |
| **`rb_is_full`** | `bool rb_is_full(const RingBuffer *rb)` | $\mathcal{O}(1)$ | Returns `true` if `rb != NULL` and `rb->count >= RING_BUFFER_CAPACITY`. |