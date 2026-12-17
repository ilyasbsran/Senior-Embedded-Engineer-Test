/**
 * @file thermal_controller.h
 * @brief Industrial thermal control node interface, thresholds, and state types.
 */

#ifndef TEKNOTEL_THERMAL_CONTROLLER_H
#define TEKNOTEL_THERMAL_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "ports/hal_adc.h"
#include "ports/hal_clock.h"
#include "ports/hal_comm.h"
#include "ports/hal_pwm.h"
#include "protocol.h"

/** @brief Default target setpoint temperature in deci-degrees Celsius (40.0 C). */
#define THERMAL_DEFAULT_SETPOINT_DECI_C 400   /* 40.0 C */

/** @brief Minimum allowed setpoint temperature in deci-degrees Celsius (10.0 C). */
#define THERMAL_MIN_SETPOINT_DECI_C     100   /* 10.0 C */

/** @brief Maximum allowed setpoint temperature in deci-degrees Celsius (80.0 C). */
#define THERMAL_MAX_SETPOINT_DECI_C     800   /* 80.0 C */

/** @brief Temperature hysteresis band in deci-degrees Celsius (2.0 C). */
#define THERMAL_HYSTERESIS_DECI_C       20    /*  2.0 C */

/** @brief Temperature offset above setpoint that triggers a warning in deci-degrees Celsius (10.0 C). */
#define THERMAL_WARNING_OFFSET_DECI_C   100   /* 10.0 C above setpoint */

/** @brief Periodic sampling interval in milliseconds. */
#define THERMAL_SAMPLE_PERIOD_MS        100U

/** @brief Raw ADC count threshold below which an open/short-low sensor rail fault is flagged. */
#define THERMAL_ADC_FAULT_LOW           10U

/** @brief Raw ADC count threshold above which a high sensor rail fault is flagged. */
#define THERMAL_ADC_FAULT_HIGH          4085U

/** @brief PWM fan duty cycle when fan is off (0%). */
#define THERMAL_FAN_DUTY_OFF            0U

/** @brief PWM fan duty cycle during normal/active cooling (75%). */
#define THERMAL_FAN_DUTY_NORMAL         75U

/** @brief PWM fan duty cycle at full speed (100%). */
#define THERMAL_FAN_DUTY_MAX            100U

/** @brief Bitmask indicating no active thermal faults. */
#define THERMAL_FAULT_NONE              0x0000U

/** @brief Bitmask flag indicating an ADC read failure. */
#define THERMAL_FAULT_ADC_READ          0x0001U

/** @brief Bitmask flag indicating a raw ADC reading outside valid rail bounds. */
#define THERMAL_FAULT_SENSOR_RAIL       0x0002U

/**
 * @brief High-level operating states of the thermal controller.
 */
typedef enum {
    /** @brief Temperature and hardware within normal limits. */
    THERMAL_STATE_OK = 0,

    /** @brief Temperature exceeded warning threshold. */
    THERMAL_STATE_WARNING = 1,

    /** @brief Sensor or hardware fault active. */
    THERMAL_STATE_FAULT = 2
} thermal_state_t;

/**
 * @brief Result status codes for outgoing protocol frame transmission.
 */
typedef enum {
    /** Frame encoded and written completely. */
    THERMAL_SEND_OK = 0,

    /** Invalid controller pointer or missing write callback. */
    THERMAL_SEND_ERR_ARG,

    /** Requested payload length exceeds PROTO_MAX_PAYLOAD. */
    THERMAL_SEND_ERR_PAYLOAD_LEN,

    /** Protocol frame encoding failed. */
    THERMAL_SEND_ERR_ENCODE,

    /** Comm port write failed or wrote fewer bytes than expected. */
    THERMAL_SEND_ERR_IO
} thermal_send_status_t;

/**
 * @brief Hardware abstraction port bindings required by the thermal controller.
 */
typedef struct {
    /** @brief Monotonic clock interface for timing and sampling. */
    hal_clock_port_t clock;

    /** @brief ADC interface for reading temperature sensor counts. */
    hal_adc_port_t   adc;

    /** @brief PWM interface for controlling cooling fan duty cycle. */
    hal_pwm_port_t   pwm;

    /** @brief Communication interface for protocol byte I/O. */
    hal_comm_port_t  comm;
} thermal_ports_t;

/**
 * @brief Runtime state and configuration context for a thermal controller instance.
 */
typedef struct {
    /** @brief Bound HAL port interfaces. */
    thermal_ports_t ports;

    /** @brief Incoming wire protocol frame parser state. */
    proto_parser_t  parser;

    /** @brief Active target setpoint in deci-degrees Celsius. */
    int16_t         setpoint_deci_c;

    /** @brief Most recently measured temperature in deci-degrees Celsius. */
    int16_t         last_temp_deci_c;

    /** @brief Configured fan duty cycle percentage (0-100). */
    uint8_t         fan_duty_pct;

    /** @brief Indicates whether the cooling fan is enabled. */
    bool            fan_active;

    /** @brief Current controller state machine state. */
    thermal_state_t state;

    /** @brief Active fault bitmask (@c THERMAL_FAULT_*). */
    uint16_t        fault_flags;

    /** @brief Timestamp of the last temperature sample in milliseconds. */
    uint32_t        last_sample_ms;

    /** @brief True once at least one valid sample has been taken. */
    bool            has_sampled;
} thermal_controller_t;

/**
 * @brief Initializes the thermal controller instance and binds HAL port interfaces.
 *
 * @param ctrl  Pointer to the thermal controller state structure to initialize.
 * @param ports Pointer to caller-provided HAL port callbacks (may be @c NULL).
 */
void thermal_controller_init(thermal_controller_t *ctrl, const thermal_ports_t *ports);

/**
 * @brief Advances the thermal controller state machine by one step.
 *
 * @param ctrl Pointer to the thermal controller state structure.
 */
void thermal_controller_step(thermal_controller_t *ctrl);

#endif /* TEKNOTEL_THERMAL_CONTROLLER_H */
