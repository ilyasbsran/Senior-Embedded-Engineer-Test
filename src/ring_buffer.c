#include "ring_buffer.h"

void rb_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity) {
    if (rb == NULL) {
        return;
    }

    rb->buf = storage;
    rb->capacity = capacity;
    rb->head = 0;
    rb->tail = 0;
}

bool rb_push(ring_buffer_t *rb, uint8_t byte) {
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return false;
    }

    size_t next = (rb->head + 1U) % rb->capacity;
    if (next == rb->tail) {
        return false;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

bool rb_pop(ring_buffer_t *rb, uint8_t *out_byte) {
    if (rb == NULL || rb->buf == NULL || out_byte == NULL || rb->capacity < 2U) {
        return false;
    }

    if (rb->head == rb->tail) {
        return false;
    }
    *out_byte = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1U) % rb->capacity;
    return true;
}

bool rb_is_empty(const ring_buffer_t *rb) {
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return true;
    }

    return rb->head == rb->tail;
}

size_t rb_count(const ring_buffer_t *rb) {
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return 0U;
    }
    
    size_t h = rb->head;
    size_t t = rb->tail;
    if (h >= t) {
        return h - t;
    }
    return rb->capacity - t + h;
}
