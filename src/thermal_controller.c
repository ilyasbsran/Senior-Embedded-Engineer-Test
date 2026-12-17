#include "thermal_controller.h"

#include <string.h>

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

void thermal_controller_step(thermal_controller_t *ctrl) {
    /* TODO (Task 1): Implement periodic ADC sampling, fault handling,
     * hysteresis control, and binary protocol command processing. */
    (void)ctrl;
}
