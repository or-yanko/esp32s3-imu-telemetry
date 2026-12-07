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

/**
 * @brief Copy a telemetry packet into the buffer at head.
 *
 * Drops the incoming packet without overwriting existing data if full.
 *
 * @param[in,out] rb  Pointer to an initialized ring buffer.
 * @param[in]     pkt Packet to enqueue.
 * @return true on success, false if full or if an argument is NULL.
 */
bool rb_push(RingBuffer *rb, const TelemetryPacket *pkt);

/**
 * @brief Copy the oldest packet from tail into out_pkt and advance tail.
 *
 * @param[in,out] rb      Pointer to an initialized ring buffer.
 * @param[out]    out_pkt Destination buffer for the dequeued packet.
 * @return true on success, false if empty or if an argument is NULL.
 */
bool rb_pop(RingBuffer *rb, TelemetryPacket *out_pkt);

/**
 * @brief Check whether the buffer contains no packets.
 *
 * @param[in] rb Pointer to the ring buffer instance.
 * @return true if empty or NULL, false otherwise.
 */
bool rb_is_empty(const RingBuffer *rb);

/**
 * @brief Check whether the buffer has reached RING_BUFFER_CAPACITY.
 *
 * @param[in] rb Pointer to the ring buffer instance.
 * @return true if full, false otherwise.
 */
bool rb_is_full(const RingBuffer *rb);

#endif /* RING_BUFFER_H */