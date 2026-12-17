#ifndef TEKNOTEL_HAL_CLOCK_H
#define TEKNOTEL_HAL_CLOCK_H

#include <stdint.h>

/**
 * @brief Hardware abstraction port interface for monotonic millisecond timekeeping.
 */
typedef struct {
    /** @brief Opaque caller-owned context pointer passed to port callbacks. */
    void *ctx;

    /**
     * @brief Returns the current monotonic time in milliseconds.
     *
     * @param ctx Opaque context pointer bound to this port instance.
     *
     * @return Current tick counter in milliseconds (wraps around at @c UINT32_MAX).
     */
    uint32_t (*now_ms)(void *ctx);
} hal_clock_port_t;

#endif /* TEKNOTEL_HAL_CLOCK_H */
