/**
 * @file ring_buffer.c
 * @brief Fixed-capacity FIFO circular buffer implementation.
 */

#include "ring_buffer.h"
#include <string.h>

void rb_init(RingBuffer *rb)
{
    if (rb == NULL)
        return;

    memset(rb->buffer, 0, sizeof(rb->buffer));
    rb->head = 0;
    rb->tail = 0;
    rb->count = 0;
}

bool rb_push(RingBuffer *rb, const TelemetryPacket *pkt)
{
    if (rb == NULL || pkt == NULL)
        return false;

    if (rb_is_full(rb))
        return false;

    rb->buffer[rb->head] = *pkt;
    rb->head = (rb->head + 1) % RING_BUFFER_CAPACITY;
    rb->count++;

    return true;
}

bool rb_pop(RingBuffer *rb, TelemetryPacket *out_pkt)
{
    if (rb == NULL || out_pkt == NULL)
        return false;

    if (rb_is_empty(rb))
        return false;

    *out_pkt = rb->buffer[rb->tail];
    rb->tail = (rb->tail + 1) % RING_BUFFER_CAPACITY;
    rb->count--;

    return true;
}

bool rb_is_empty(const RingBuffer *rb)
{
    if (rb == NULL)
        return true;

    return (rb->count == 0);
}

bool rb_is_full(const RingBuffer *rb)
{
    if (rb == NULL)
        return false;

    return (rb->count >= RING_BUFFER_CAPACITY);
}