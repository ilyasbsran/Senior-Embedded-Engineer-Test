#include "thermal_controller.h"

#include <string.h>

/** @brief Maximum bytes drained from the communication port per step. */
#define THERMAL_COMM_RX_BUF_SIZE        64U

/** @brief Fixed payload byte length for @c CMD_STATUS_RESP frames. */
#define STATUS_RESP_PAYLOAD_LEN         6U

/** @brief Fixed payload byte length for @c CMD_SET_SETPOINT frames. */
#define SETPOINT_CMD_PAYLOAD_LEN        2U

/** @brief Fixed payload byte length for @c CMD_ACK frames. */
#define ACK_CMD_PAYLOAD_LEN             1U

/** @brief Maximum number of transmission attempts on transient I/O failure. */
#define THERMAL_SEND_MAX_RETRIES        3U

/** @brief Minimum temperature of the linear sensor range in deci-degrees Celsius (-20.0 C). */
#define THERMAL_TEMP_MIN_DECI_C         (-200)

/** @brief Span of the linear sensor temperature range in deci-degrees Celsius (120.0 C). */
#define THERMAL_TEMP_SPAN_DECI_C        1200

/** @brief Full-scale raw count for a 12-bit ADC (2^12 - 1). */
#define THERMAL_ADC_MAX_RAW             4095

/**
 * @brief Converts a 12-bit raw ADC sample to tenths of a degree Celsius.
 *
 * @param raw Raw 12-bit ADC value (0..4095).
 *
 * @return Temperature in deci-degrees Celsius (`0.1 C` units).
 */
static int16_t adc_raw_to_deci_c(uint16_t raw) {
    /* Scale raw ADC reading linearly across [-20.0 C, +100.0 C] in deci-degrees Celsius */
    return (int16_t)(THERMAL_TEMP_MIN_DECI_C +
                     (((int32_t)raw * THERMAL_TEMP_SPAN_DECI_C) / THERMAL_ADC_MAX_RAW));
}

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
 * @brief Applies PWM duty cycle output if a PWM port callback is registered.
 *
 * @param ctrl     Pointer to thermal controller instance.
 * @param duty_pct Duty cycle percentage (0..100).
 */
static void apply_pwm_duty(thermal_controller_t *ctrl, uint8_t duty_pct) {
    /* Record the requested fan PWM duty cycle in the controller state */
    ctrl->fan_duty_pct = duty_pct;
    /* Forward the duty cycle to hardware only if a PWM setter callback exists */
    if (ctrl->ports.pwm.set_duty_pct != NULL) {
        /* Invoke the registered PWM callback with its context and duty value */
        ctrl->ports.pwm.set_duty_pct(ctrl->ports.pwm.ctx, duty_pct);
    }
}

/**
 * @brief Encodes and transmits a protocol frame over the communication port.
 *
 * @param ctrl    Pointer to thermal controller instance.
 * @param cmd     Protocol command identifier byte.
 * @param payload Optional pointer to payload bytes to include in the frame.
 * @param len     Payload length in bytes.
 *
 * @return @c thermal_send_status_t indicating transmission outcome.
 */
static thermal_send_status_t send_frame(thermal_controller_t *ctrl,
                                        uint8_t cmd,
                                        const uint8_t *payload,
                                        uint8_t len) {
    /* Guard against a NULL controller or missing comm write callback */
    if (ctrl == NULL || ctrl->ports.comm.write == NULL) {
        /* Report missing instance or HAL write interface */
        return THERMAL_SEND_ERR_ARG;
    }

    /* Reject payloads that exceed the maximum allowed frame payload size */
    if (len > PROTO_MAX_PAYLOAD) {
        /* Avoid silent truncation of oversized payload data */
        return THERMAL_SEND_ERR_PAYLOAD_LEN;
    }

    /* Reject non-zero payload length when source buffer pointer is NULL */
    if (len > 0U && payload == NULL) {
        /* Report invalid payload pointer */
        return THERMAL_SEND_ERR_ARG;
    }

    /* Frame structure assembled before wire serialization */
    proto_frame_t tx_frame;
    /* Clear frame fields and payload buffer to avoid stale/uninitialized bytes */
    memset(&tx_frame, 0, sizeof(tx_frame));
    /* Set protocol command identifier */
    tx_frame.cmd = cmd;
    /* Record validated payload byte count */
    tx_frame.len = len;

    /* Copy caller payload safely when present */
    if (len > 0U) {
        /* Copy exact validated payload bytes into the outgoing frame */
        memcpy(tx_frame.payload, payload, len);
    }

    /* Stack buffer sized for the maximum encoded wire frame */
    uint8_t wire_buf[PROTO_MAX_FRAME_SIZE];
    /* Serialize tx_frame into wire format */
    size_t wire_len = proto_encode(&tx_frame, wire_buf, sizeof(wire_buf));

    /* Verify that protocol encoding produced a non-empty frame */
    if (wire_len == 0U) {
        /* Report encoding failure */
        return THERMAL_SEND_ERR_ENCODE;
    }

    /* Transmit encoded bytes via HAL comm port and capture written count */
    size_t written = ctrl->ports.comm.write(ctrl->ports.comm.ctx, wire_buf, wire_len);

    /* Ensure all encoded frame bytes were accepted by the comm port */
    if (written != wire_len) {
        /* Report partial or failed hardware/TX buffer write */
        return THERMAL_SEND_ERR_IO;
    }

    /* Frame was encoded and sent in full */
    return THERMAL_SEND_OK;
}

/**
 * @brief Handles a single decoded incoming protocol frame.
 *
 * @param ctrl  Pointer to thermal controller instance.
 * @param frame Pointer to validated incoming frame.
 */
static void handle_command(thermal_controller_t *ctrl, const proto_frame_t *frame) {
    /* Reject null controller or frame pointers before dereferencing */
    if (ctrl == NULL || frame == NULL) {
        /* Nothing to process; return safely */
        return;
    }

    /* Dispatch command handler based on incoming command identifier */
    switch (frame->cmd) {
        case CMD_GET_STATUS: {
            /* Allocate stack buffer for 6-byte status response payload */
            uint8_t resp_payload[STATUS_RESP_PAYLOAD_LEN];

            /* Serialize latest measured temperature (int16 big-endian) into bytes 0..1 */
            proto_encode_i16_be(ctrl->last_temp_deci_c, &resp_payload[0]);

            /* Store current fan PWM duty cycle percentage into byte 2 */
            resp_payload[2] = ctrl->fan_duty_pct;

            /* Store current thermal state enum value into byte 3 */
            resp_payload[3] = (uint8_t)ctrl->state;

            /* Serialize active fault bitmask (uint16 big-endian) into bytes 4..5 */
            proto_encode_u16_be(ctrl->fault_flags, &resp_payload[4]);

            /* Retry transmission only when comm write reports a transient I/O error */
            for (uint8_t attempt = 0U; attempt < THERMAL_SEND_MAX_RETRIES; attempt++) {
                /* Encode and transmit CMD_STATUS_RESP frame over comm port */
                thermal_send_status_t status = send_frame(ctrl,
                                                          CMD_STATUS_RESP,
                                                          resp_payload,
                                                          STATUS_RESP_PAYLOAD_LEN);
                /* Stop retrying on success or non-I/O errors */
                if (status != THERMAL_SEND_ERR_IO) {
                    /* Exit retry loop immediately */
                    break;
                }
            }
            break;
        }

        case CMD_SET_SETPOINT: {
            /* Default to invalid setpoint ACK until payload passes validation */
            uint8_t ack_code = ACK_ERR_INVALID;

            /* Ensure payload length matches a 2-byte big-endian int16 setpoint */
            if (frame->len == SETPOINT_CMD_PAYLOAD_LEN) {
                /* Decode candidate setpoint in tenths of a degree Celsius */
                int16_t candidate = proto_decode_i16_be(frame->payload);

                /* Validate candidate against allowed setpoint bounds [10.0 C .. 80.0 C] */
                if (candidate >= THERMAL_MIN_SETPOINT_DECI_C &&
                    candidate <= THERMAL_MAX_SETPOINT_DECI_C) {
                    /* Commit validated setpoint and mark ACK as successful */
                    ctrl->setpoint_deci_c = candidate;
                    ack_code = ACK_OK;
                }
            }

            /* Retry ACK transmission only when comm write reports a transient I/O error */
            for (uint8_t attempt = 0U; attempt < THERMAL_SEND_MAX_RETRIES; attempt++) {
                /* Transmit CMD_ACK response with resulting status code */
                thermal_send_status_t status = send_frame(ctrl,
                                                          CMD_ACK,
                                                          &ack_code,
                                                          ACK_CMD_PAYLOAD_LEN);
                /* Stop retrying on success or non-I/O errors */
                if (status != THERMAL_SEND_ERR_IO) {
                    /* Exit retry loop immediately */
                    break;
                }
            }
            break;
        }

        default:
            /* Ignore unrecognized command IDs */
            break;
    }
}

/**
 * @brief Drains available bytes from the comm port and dispatches complete frames.
 *
 * @param ctrl Pointer to thermal controller instance.
 */
static void poll_comm(thermal_controller_t *ctrl) {
    /* Guard against a NULL controller or missing comm read callback */
    if (ctrl == NULL || ctrl->ports.comm.read == NULL) {
        /* Nothing to poll; return safely */
        return;
    }

    /* Stack-allocated staging buffer sized to the configured per-step read limit */
    uint8_t rx_buf[THERMAL_COMM_RX_BUF_SIZE];
    /* Read up to THERMAL_COMM_RX_BUF_SIZE bytes from the communication HAL port */
    size_t n_read = ctrl->ports.comm.read(ctrl->ports.comm.ctx, rx_buf, sizeof(rx_buf));

    /* Feed each received byte into the protocol state machine */
    for (size_t i = 0U; i < n_read; i++) {
        /* Frame output structure populated when a full packet is assembled */
        proto_frame_t rx_frame;
        /* Dispatch the completed frame as soon as the parser reports a match */
        if (proto_parser_feed(&ctrl->parser, rx_buf[i], &rx_frame)) {
            /* Handle the parsed protocol command */
            handle_command(ctrl, &rx_frame);
        }
    }
}

/**
 * @brief Executes one periodic ADC sample, fault check, and hysteresis update.
 *
 * @param ctrl Pointer to thermal controller instance.
 */
static void sample_and_control(thermal_controller_t *ctrl) {
    if (ctrl == NULL) {
        return;
    }

    /* Hold the raw ADC count read from the temperature sensor channel */
    uint16_t raw = 0U;
    /* Attempt a raw ADC read only if the ADC HAL callback is registered */
    bool adc_ok = (ctrl->ports.adc.read_raw != NULL) &&
                  /* Invoke the HAL read callback passing sensor context and output buffer */
                  ctrl->ports.adc.read_raw(ctrl->ports.adc.ctx, &raw);

    /* Handle failed or unavailable ADC reads as a fault condition */
    if (!adc_ok) {
        /* Clear any stale sensor rail fault bit before setting ADC read fault */
        ctrl->fault_flags &= (uint16_t)(~THERMAL_FAULT_SENSOR_RAIL);
        /* Raise the ADC read failure flag in the controller fault mask */
        ctrl->fault_flags |= THERMAL_FAULT_ADC_READ;
        /* Transition controller state machine to FAULT */
        ctrl->state = THERMAL_STATE_FAULT;
        /* Force fan active to maximize cooling under fault */
        ctrl->fan_active = true;
        /* Drive fan PWM to 100% duty cycle for safety */
        apply_pwm_duty(ctrl, THERMAL_FAN_DUTY_MAX);
        /* Abort normal temperature and hysteresis evaluation for this tick */
        return;
    }

    /* Clear the ADC read fault flag since the read succeeded */
    ctrl->fault_flags &= (uint16_t)(~THERMAL_FAULT_ADC_READ);

    /* Detect open/short-low or saturated high ADC counts outside valid rail bounds */
    if (raw <= THERMAL_ADC_FAULT_LOW || raw >= THERMAL_ADC_FAULT_HIGH) {
        /* Flag a sensor rail out-of-range fault */
        ctrl->fault_flags |= THERMAL_FAULT_SENSOR_RAIL;
        /* Transition controller state machine to FAULT */
        ctrl->state = THERMAL_STATE_FAULT;
        /* Force fan active to maximize cooling during sensor rail fault */
        ctrl->fan_active = true;
        /* Drive fan PWM to 100% duty cycle for safety */
        apply_pwm_duty(ctrl, THERMAL_FAN_DUTY_MAX);
        /* Skip temperature conversion and control update on invalid rail reading */
        return;
    }

    /* Clear any previously active sensor rail fault flag */
    ctrl->fault_flags &= (uint16_t)(~THERMAL_FAULT_SENSOR_RAIL);

    /* Convert valid raw ADC counts into temperature in deci-degrees Celsius */
    int16_t temp_deci_c = adc_raw_to_deci_c(raw);
    /* Cache the latest valid temperature reading in the controller context */
    ctrl->last_temp_deci_c = temp_deci_c;

    /* Turn fan ON once temperature reaches or exceeds the setpoint while inactive */
    if (!ctrl->fan_active && temp_deci_c >= ctrl->setpoint_deci_c) {
        /* Enable active fan cooling */
        ctrl->fan_active = true;
    /* Turn fan OFF once temperature drops below (setpoint - hysteresis) while active */
    } else if (ctrl->fan_active &&
               /* Evaluate lower hysteresis threshold to prevent rapid chattering */
               temp_deci_c <= (int32_t)(ctrl->setpoint_deci_c - THERMAL_HYSTERESIS_DECI_C)) {
        /* Disable active fan cooling */
        ctrl->fan_active = false;
    }

    /* Check if temperature has reached the warning threshold above setpoint */
    if (temp_deci_c >= (int32_t)(ctrl->setpoint_deci_c + THERMAL_WARNING_OFFSET_DECI_C)) {
        /* Enter WARNING state when over warning offset */
        ctrl->state = THERMAL_STATE_WARNING;
        /* Run fan at maximum duty cycle during warning condition */
        apply_pwm_duty(ctrl, THERMAL_FAN_DUTY_MAX);
    /* Otherwise operate in nominal OK state */
    } else {
        /* Set controller state to OK */
        ctrl->state = THERMAL_STATE_OK;
        /* Apply normal fan duty if active, or 0% duty if off */
        apply_pwm_duty(ctrl, ctrl->fan_active ? THERMAL_FAN_DUTY_NORMAL : THERMAL_FAN_DUTY_OFF);
    }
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
