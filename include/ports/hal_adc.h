#ifndef TEKNOTEL_HAL_ADC_H
#define TEKNOTEL_HAL_ADC_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Hardware abstraction port interface for reading raw ADC samples.
 */
typedef struct {
    /** @brief Opaque caller-owned context pointer passed to port callbacks. */
    void *ctx;

    /**
     * @brief Reads a 12-bit raw ADC sample (0..4095).
     *
     * @param ctx      Opaque context pointer bound to this port instance.
     * @param out_raw  Pointer to destination variable storing the raw ADC sample.
     *
     * @return @c true on success, or @c false on a hardware or bus error.
     */
    bool (*read_raw)(void *ctx, uint16_t *out_raw);
} hal_adc_port_t;

#endif /* TEKNOTEL_HAL_ADC_H */
