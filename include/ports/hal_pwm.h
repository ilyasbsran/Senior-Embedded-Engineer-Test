#ifndef TEKNOTEL_HAL_PWM_H
#define TEKNOTEL_HAL_PWM_H

#include <stdint.h>

/**
 * @brief Hardware abstraction port interface for PWM duty cycle output control.
 */
typedef struct {
    /** @brief Opaque caller-owned context pointer passed to port callbacks. */
    void *ctx;

    /**
     * @brief Sets the PWM duty cycle percentage.
     *
     * @param ctx      Opaque context pointer bound to this port instance.
     * @param duty_pct Target duty cycle percentage (0..100%).
     */
    void (*set_duty_pct)(void *ctx, uint8_t duty_pct);
} hal_pwm_port_t;

#endif /* TEKNOTEL_HAL_PWM_H */
