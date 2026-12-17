#include "thermal_controller.h"

#include <string.h>

/**
 * @brief Computes elapsed time in milliseconds between two @c uint32_t timestamps,
 *        safely handling counter wrap-around across @c UINT32_MAX.
 *
 * @param now_ms  Current timestamp in milliseconds.
 * @param last_ms Previous reference timestamp in milliseconds.
 *
 * @return Elapsed milliseconds since @p last_ms (valid for deltas up to half of @c UINT32_MAX).
 */
static uint32_t elapsed_ms_wrap_safe(uint32_t now_ms, uint32_t last_ms) {
    /* Normal non-wrapped case: current tick is at or after last tick */
    if (now_ms >= last_ms) {
        /* Direct unsigned difference gives exact elapsed milliseconds */
        return now_ms - last_ms;
    }

    /* Wrap-around case: count ticks from last_ms to UINT32_MAX, plus ticks from 0 to now_ms, plus 1 for the 0-tick boundary */
    return (UINT32_MAX - last_ms) + now_ms + 1U;
}

/**
 * @brief Drains available bytes from the comm port and dispatches complete frames.
 *
 * @param ctrl Pointer to thermal controller instance.
 */
static void poll_comm(thermal_controller_t *ctrl) {
    
}

/**
 * @brief Executes one periodic ADC sample, fault check, and hysteresis update.
 *
 * @param ctrl Pointer to thermal controller instance.
 */
static void sample_and_control(thermal_controller_t *ctrl) {

}

/**
 * @brief Initializes the thermal controller instance and binds HAL port interfaces.
 *
 * @param ctrl  Pointer to the thermal controller state structure to initialize.
 * @param ports Pointer to caller-provided HAL port callbacks (may be @c NULL).
 */
void thermal_controller_init(thermal_controller_t *ctrl, const thermal_ports_t *ports) {
    /* Guard against a NULL controller pointer before accessing fields */
    if (ctrl == NULL) {
        /* Nothing to initialize; return safely */
        return;
    }

    /* Zero out the entire controller state structure to a clean baseline */
    memset(ctrl, 0, sizeof(*ctrl));

    /* Copy hardware port callbacks if a non-NULL ports struct was provided */
    if (ports != NULL) {
        /* Bind clock, ADC, PWM, and comm port interfaces */
        ctrl->ports = *ports;
    }

    /* Set initial target temperature setpoint to default (40.0 C) */
    ctrl->setpoint_deci_c = THERMAL_DEFAULT_SETPOINT_DECI_C;

    /* Initialize fan PWM duty cycle to off (0%) */
    ctrl->fan_duty_pct = THERMAL_FAN_DUTY_OFF;

    /* Mark fan state as inactive initially */
    ctrl->fan_active = false;

    /* Start in healthy nominal controller state */
    ctrl->state = THERMAL_STATE_OK;

    /* Clear all active fault flags */
    ctrl->fault_flags = THERMAL_FAULT_NONE;

    /* Indicate that no ADC sample has been taken yet */
    ctrl->has_sampled = false;

    /* Reset the incoming protocol frame parser state machine */
    proto_parser_init(&ctrl->parser);
}

/**
 * @brief Advances the thermal controller by one execution step.
 *
 * Samples the ADC periodically (every @c THERMAL_SAMPLE_PERIOD_MS), updates
 * sensor fault and fan hysteresis state, and processes incoming protocol bytes.
 *
 * @param ctrl Pointer to an initialized thermal controller instance.
 */
void thermal_controller_step(thermal_controller_t *ctrl) {
    /* Guard against a NULL controller pointer */
    if (ctrl == NULL) {
        /* Nothing to step; return safely */
        return;
    }

    /* Run periodic ADC sampling and control logic if a clock callback is available */
    if (ctrl->ports.clock.now_ms != NULL) {
        /* Read current monotonic timestamp in milliseconds */
        uint32_t now_ms = ctrl->ports.clock.now_ms(ctrl->ports.clock.ctx);

        /* Compute elapsed milliseconds safely across uint32_t wrap-around */
        uint32_t elapsed = elapsed_ms_wrap_safe(now_ms, ctrl->last_sample_ms);

        /* Trigger on first sample or once the sampling period has elapsed */
        if (!ctrl->has_sampled || elapsed >= THERMAL_SAMPLE_PERIOD_MS) {
            /* Record timestamp of this sampling tick */
            ctrl->last_sample_ms = now_ms;

            /* Mark that at least one sample cycle has occurred */
            ctrl->has_sampled = true;

            /* Read ADC, evaluate faults, and update fan PWM and state */
            sample_and_control(ctrl);
        }
    }

    /* Drain incoming communication bytes and handle any complete protocol commands */
    poll_comm(ctrl);
}
