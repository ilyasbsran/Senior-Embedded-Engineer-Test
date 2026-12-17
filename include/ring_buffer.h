#ifndef TEKNOTEL_RING_BUFFER_H
#define TEKNOTEL_RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Fixed-size byte ring buffer using caller-owned storage.
 *
 * Usable capacity is (capacity - 1) bytes so full and empty states can be
 * distinguished without a shared element count (SPSC ISR-friendly layout).
 */
typedef struct {
    /** @brief Pointer to caller-provided byte storage buffer. */
    uint8_t *buf;

    /** @brief Total allocated size of @c buf in bytes. */
    size_t capacity;

    /** @brief Next write index updated by the producer. */
    volatile size_t head;

    /** @brief Next read index updated by the consumer. */
    volatile size_t tail;
} ring_buffer_t;

/**
 * @brief Initializes a ring buffer instance with caller-owned storage.
 *
 * @param rb       Pointer to the ring buffer control structure to initialize.
 * @param storage  Pointer to the backing byte array provided by the caller.
 * @param capacity Total number of bytes allocated in @p storage (usable capacity is capacity - 1).
 */
void rb_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity);

/**
 * @brief Pushes a single byte into the ring buffer if space is available.
 *
 * @param rb   Pointer to the initialized ring buffer structure.
 * @param byte Byte value to enqueue.
 *
 * @return true if the byte was written, false if the buffer is full or invalid.
 */
bool rb_push(ring_buffer_t *rb, uint8_t byte);

/**
 * @brief Pops a single byte from the ring buffer if data is available.
 *
 * @param rb       Pointer to the initialized ring buffer structure.
 * @param out_byte Pointer to destination variable receiving the popped byte.
 *
 * @return true if a byte was read, false if the buffer is empty or invalid.
 */
bool rb_pop(ring_buffer_t *rb, uint8_t *out_byte);

/**
 * @brief Checks whether the ring buffer currently contains no unread bytes.
 *
 * @param rb Pointer to the ring buffer structure to inspect.
 *
 * @return true if empty or if @p rb is NULL, false otherwise.
 */
bool rb_is_empty(const ring_buffer_t *rb);

/**
 * @brief Returns the number of unread bytes currently stored in the ring buffer.
 *
 * @param rb Pointer to the ring buffer structure to inspect.
 *
 * @return Number of available bytes in the buffer, or 0 if invalid/empty.
 */
size_t rb_count(const ring_buffer_t *rb);

#endif /* TEKNOTEL_RING_BUFFER_H */
