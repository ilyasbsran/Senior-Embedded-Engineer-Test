#ifndef TEKNOTEL_HAL_COMM_H
#define TEKNOTEL_HAL_COMM_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Hardware abstraction port interface for non-blocking byte stream communication.
 */
typedef struct {
    /** @brief Opaque caller-owned context pointer passed to port callbacks. */
    void *ctx;

    /**
     * @brief Performs a non-blocking read of up to @p max_len bytes.
     *
     * @param ctx     Opaque context pointer bound to this port instance.
     * @param buf     Pointer to destination buffer for received bytes.
     * @param max_len Maximum number of bytes to read into @p buf.
     *
     * @return Number of bytes actually read (0 if none available or on error).
     */
    size_t (*read)(void *ctx, uint8_t *buf, size_t max_len);

    /**
     * @brief Performs a non-blocking write of up to @p len bytes.
     *
     * @param ctx Opaque context pointer bound to this port instance.
     * @param buf Pointer to source byte buffer to transmit.
     * @param len Number of bytes requested to write.
     *
     * @return Number of bytes actually accepted for transmission.
     */
    size_t (*write)(void *ctx, const uint8_t *buf, size_t len);
} hal_comm_port_t;

#endif /* TEKNOTEL_HAL_COMM_H */
