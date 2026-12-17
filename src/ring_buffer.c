#include "ring_buffer.h"

/**
 * @brief Initializes a ring buffer instance with caller-owned storage.
 *
 * @param rb       Pointer to the ring buffer control structure to initialize.
 * @param storage  Pointer to the backing byte array provided by the caller.
 * @param capacity Total number of bytes allocated in @p storage (usable capacity is capacity - 1).
 */
void rb_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity) {
    /* Guard against a null ring buffer pointer */
    if (rb == NULL) {
        return;
    }

    /* Bind external storage and reset read/write indices */
    rb->buf = storage;
    rb->capacity = (storage != NULL) ? capacity : 0U;
    rb->head = 0U;
    rb->tail = 0U;
}

/**
 * @brief Pushes a single byte into the ring buffer if space is available.
 *
 * @param rb   Pointer to the initialized ring buffer structure.
 * @param byte Byte value to enqueue.
 *
 * @return true if the byte was written, false if the buffer is full or invalid.
 */
bool rb_push(ring_buffer_t *rb, uint8_t byte) {
    /* Reject null pointers, uninitialized storage, or capacities too small to hold data */
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return false;
    }

    /* Advance write index modulo capacity; full condition occurs when next equals tail */
    size_t next = (rb->head + 1U) % rb->capacity;
    if (next == rb->tail) {
        return false;
    }

    /* Write payload byte before publishing the updated head index (SPSC ordering) */
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

/**
 * @brief Pops a single byte from the ring buffer if data is available.
 *
 * @param rb       Pointer to the initialized ring buffer structure.
 * @param out_byte Pointer to destination variable receiving the popped byte.
 *
 * @return true if a byte was read, false if the buffer is empty or invalid.
 */
bool rb_pop(ring_buffer_t *rb, uint8_t *out_byte) {
    /* Reject null pointers or uninitialized storage */
    if (rb == NULL || rb->buf == NULL || out_byte == NULL || rb->capacity < 2U) {
        return false;
    }

    /* Buffer is empty when head and tail indices match */
    if (rb->head == rb->tail) {
        return false;
    }

    /* Read byte before advancing tail index */
    *out_byte = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1U) % rb->capacity;
    return true;
}

/**
 * @brief Checks whether the ring buffer currently contains no unread bytes.
 *
 * @param rb Pointer to the ring buffer structure to inspect.
 *
 * @return true if empty or if @p rb is NULL, false otherwise.
 */
bool rb_is_empty(const ring_buffer_t *rb) {
    /* Treat null or uninitialized buffer as empty */
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return true;
    }

    /* Snapshot volatile indices for a consistent comparison */
    size_t h = rb->head;
    size_t t = rb->tail;
    return h == t;
}

/**
 * @brief Returns the number of unread bytes currently stored in the ring buffer.
 *
 * @param rb Pointer to the ring buffer structure to inspect.
 *
 * @return Number of available bytes in the buffer, or 0 if invalid/empty.
 */
size_t rb_count(const ring_buffer_t *rb) {
    /* Return 0 safely for null or invalid buffer configurations */
    if (rb == NULL || rb->buf == NULL || rb->capacity < 2U) {
        return 0U;
    }

    /* Snapshot volatile head and tail once to avoid mid-calculation tearing */
    size_t h = rb->head;
    size_t t = rb->tail;
    if (h >= t) {
        return h - t;
    }
    return rb->capacity - t + h;
}