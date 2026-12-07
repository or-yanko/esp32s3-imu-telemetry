/**
 * @file ring_buffer.h
 * @brief Fixed-capacity FIFO circular buffer for TelemetryPacket frames.
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

/* Static capacity: 64 packets * 20 bytes = 1,280 bytes in RAM (~320 ms at 200 Hz) */
#define RING_BUFFER_CAPACITY 64

/**
 * @brief Static FIFO ring buffer instance.
 *
 * @note Not internally thread-safe. Serialize concurrent access across
 *       FreeRTOS tasks using an external mutex.
 */
typedef struct
{
    TelemetryPacket buffer[RING_BUFFER_CAPACITY];
    size_t head;  /* Next write index */
    size_t tail;  /* Next read index */
    size_t count; /* Current number of stored packets */
} RingBuffer;

/**
 * @brief Zero buffer storage and reset read/write indices and packet count.
 *
 * @param[out] rb Pointer to the ring buffer instance (no-op if NULL).
 */
void rb_init(RingBuffer *rb);

bool rb_push(RingBuffer *rb, const TelemetryPacket *pkt);

/* Copy the oldest packet from tail into out_pkt; returns false if empty or NULL */
bool rb_pop(RingBuffer *rb, TelemetryPacket *out_pkt);

/* Return true if count == 0 */
bool rb_is_empty(const RingBuffer *rb);

/* Return true if count == RING_BUFFER_CAPACITY */
bool rb_is_full(const RingBuffer *rb);

#endif