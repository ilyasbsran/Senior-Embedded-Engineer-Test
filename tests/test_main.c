#include "mocks/mock_hal.h"
#include "protocol.h"
#include "ring_buffer.h"
#include "test_framework.h"
#include "thermal_controller.h"

/* --- Ring Buffer Tests (Passing Baseline) --- */

static void test_ring_buffer_basic(void) {
    uint8_t storage[4];
    ring_buffer_t rb;
    rb_init(&rb, storage, sizeof(storage));

    ASSERT_TRUE(rb_is_empty(&rb));
    ASSERT_TRUE(rb_push(&rb, 0x11));
    ASSERT_TRUE(rb_push(&rb, 0x22));
    ASSERT_TRUE(rb_push(&rb, 0x33));
    ASSERT_TRUE(!rb_push(&rb, 0x44)); /* Usable capacity is 3 */
    ASSERT_EQ(3, rb_count(&rb));

    uint8_t val = 0;
    ASSERT_TRUE(rb_pop(&rb, &val));
    ASSERT_EQ(0x11, val);
    ASSERT_TRUE(rb_push(&rb, 0x44)); /* Wrap around */
    ASSERT_TRUE(rb_pop(&rb, &val));
    ASSERT_EQ(0x22, val);
}

/* --- Protocol Tests (Task 2: Diagnose & Fix Bugs) --- */

static void test_protocol_crc8_vectors(void) {
    const uint8_t get_status_body[] = { 0x01, 0x00 };
    ASSERT_EQ(0x15, proto_crc8(get_status_body, sizeof(get_status_body)));

    const uint8_t set_sp_body[] = { 0x02, 0x02, 0x01, 0x90 };
    ASSERT_EQ(0x16, proto_crc8(set_sp_body, sizeof(set_sp_body)));
}

static void test_protocol_resync_double_sof(void) {
    /* Field capture: stray 0xAA noise byte immediately preceding valid SOF (0xAA 0x55) */
    const uint8_t stream[] = { 0xAA, 0xAA, 0x55, 0x01, 0x00, 0x15 };
    proto_parser_t parser;
    proto_frame_t frame;
    proto_parser_init(&parser);

    bool got_frame = false;
    for (size_t i = 0; i < sizeof(stream); i++) {
        if (proto_parser_feed(&parser, stream[i], &frame)) {
            got_frame = true;
        }
    }

    ASSERT_TRUE(got_frame);
    ASSERT_EQ(CMD_GET_STATUS, frame.cmd);
    ASSERT_EQ(0, frame.len);
}

static void test_protocol_oversized_length_recovery(void) {
    /* Corrupted header claims LEN=0x20 (> PROTO_MAX_PAYLOAD), followed immediately
     * by a valid CMD_GET_STATUS frame. Parser must reject the bad LEN immediately
     * and synchronize onto the subsequent valid frame. */
    const uint8_t stream[] = {
        0xAA, 0x55, 0x02, 0x20,
        0xAA, 0x55, 0x01, 0x00, 0x15
    };
    proto_parser_t parser;
    proto_frame_t frame;
    proto_parser_init(&parser);

    bool got_frame = false;
    for (size_t i = 0; i < sizeof(stream); i++) {
        if (proto_parser_feed(&parser, stream[i], &frame)) {
            got_frame = true;
        }
    }

    ASSERT_TRUE(got_frame);
    ASSERT_EQ(CMD_GET_STATUS, frame.cmd);
}

static void test_protocol_i16_big_endian(void) {
    const uint8_t pos_400[2] = { 0x01, 0x90 }; /* +40.0 C */
    const uint8_t neg_100[2] = { 0xFF, 0x9C }; /* -10.0 C */

    ASSERT_EQ(400, proto_decode_i16_be(pos_400));
    ASSERT_EQ(-100, proto_decode_i16_be(neg_100));
}

/* --- Thermal Controller Tests (Task 1 & Task 3) --- */

static void test_controller_turns_fan_on_at_setpoint(void) {
    mock_hal_t hal;
    thermal_ports_t ports;
    mock_hal_init(&hal, &ports);

    thermal_controller_t ctrl;
    thermal_controller_init(&ctrl, &ports);

    /* Sample at t=0 with raw=2048 (~40.0 C, equal to default setpoint 40.0 C) */
    hal.now_ms = 0U;
    hal.adc_raw = 2048U;
    thermal_controller_step(&ctrl);

    ASSERT_EQ(THERMAL_STATE_OK, ctrl.state);
    ASSERT_EQ(THERMAL_FAN_DUTY_NORMAL, hal.last_pwm_duty);
}

static void test_controller_hysteresis_and_warning_boost(void) {
    mock_hal_t hal;
    thermal_ports_t ports;
    mock_hal_init(&hal, &ports);

    thermal_controller_t ctrl;
    thermal_controller_init(&ctrl, &ports);

    /* 1. Turn fan ON at setpoint (40.0 C -> raw 2048) */
    hal.now_ms = 0U;
    hal.adc_raw = 2048U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_OK, ctrl.state);
    ASSERT_TRUE(ctrl.fan_active);
    ASSERT_EQ(THERMAL_FAN_DUTY_NORMAL, hal.last_pwm_duty);

    /* 2. Drop to ~38.6 C (raw 2000): inside hysteresis band (38.0..40.0 C), fan stays ON */
    hal.now_ms = 100U;
    hal.adc_raw = 2000U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_OK, ctrl.state);
    ASSERT_TRUE(ctrl.fan_active);
    ASSERT_EQ(THERMAL_FAN_DUTY_NORMAL, hal.last_pwm_duty);

    /* 3. Drop to <= 38.0 C (raw 1980 -> 38.0 C): fan turns OFF */
    hal.now_ms = 200U;
    hal.adc_raw = 1980U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_OK, ctrl.state);
    ASSERT_TRUE(!ctrl.fan_active);
    ASSERT_EQ(THERMAL_FAN_DUTY_OFF, hal.last_pwm_duty);

    /* 4. Rise to >= setpoint + 10.0 C (50.0 C -> raw 2389): WARNING state & 100% fan */
    hal.now_ms = 300U;
    hal.adc_raw = 2389U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_WARNING, ctrl.state);
    ASSERT_EQ(THERMAL_FAN_DUTY_MAX, hal.last_pwm_duty);
}

static void test_controller_sensor_rail_fault_and_recovery(void) {
    mock_hal_t hal;
    thermal_ports_t ports;
    mock_hal_init(&hal, &ports);

    thermal_controller_t ctrl;
    thermal_controller_init(&ctrl, &ports);

    /* Low rail fault (<= 10) */
    hal.now_ms = 0U;
    hal.adc_raw = 5U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_FAULT, ctrl.state);
    ASSERT_EQ(THERMAL_FAN_DUTY_MAX, hal.last_pwm_duty);
    ASSERT_TRUE((ctrl.fault_flags & THERMAL_FAULT_SENSOR_RAIL) != 0U);

    /* High rail fault (>= 4085) */
    hal.now_ms = 100U;
    hal.adc_raw = 4090U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_FAULT, ctrl.state);
    ASSERT_EQ(THERMAL_FAN_DUTY_MAX, hal.last_pwm_duty);
    ASSERT_TRUE((ctrl.fault_flags & THERMAL_FAULT_SENSOR_RAIL) != 0U);

    /* Recover to valid mid-range reading (~24.2 C, raw 1500) */
    hal.now_ms = 200U;
    hal.adc_raw = 1500U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(THERMAL_STATE_OK, ctrl.state);
    ASSERT_EQ(THERMAL_FAULT_NONE, ctrl.fault_flags);
    ASSERT_EQ(THERMAL_FAN_DUTY_OFF, hal.last_pwm_duty);
}

static void test_controller_tick_wrap_around(void) {
    mock_hal_t hal;
    thermal_ports_t ports;
    mock_hal_init(&hal, &ports);

    thermal_controller_t ctrl;
    thermal_controller_init(&ctrl, &ports);

    /* Initial sample near UINT32_MAX */
    hal.now_ms = UINT32_MAX - 40U;
    hal.adc_raw = 1900U;
    thermal_controller_step(&ctrl);
    int calls_after_first = hal.adc_read_calls;

    /* 50 ms elapsed across wrap-around (< 100 ms period): should not sample yet */
    hal.now_ms = 9U;
    hal.adc_raw = 2048U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(calls_after_first, hal.adc_read_calls);

    /* 110 ms elapsed across wrap-around (>= 100 ms period): should sample now */
    hal.now_ms = 69U;
    hal.adc_raw = 2048U;
    thermal_controller_step(&ctrl);
    ASSERT_EQ(calls_after_first + 1, hal.adc_read_calls);
    ASSERT_EQ(THERMAL_FAN_DUTY_NORMAL, hal.last_pwm_duty);
}

static void test_controller_commands_setpoint_and_status(void) {
    mock_hal_t hal;
    thermal_ports_t ports;
    mock_hal_init(&hal, &ports);

    thermal_controller_t ctrl;
    thermal_controller_init(&ctrl, &ports);

    uint8_t wire[PROTO_MAX_FRAME_SIZE];
    proto_frame_t tx_cmd;
    proto_parser_t resp_parser;
    proto_frame_t rx_resp;

    /* 1. Valid CMD_SET_SETPOINT: 50.0 C (500 deci-C = 0x01F4) */
    memset(&tx_cmd, 0, sizeof(tx_cmd));
    tx_cmd.cmd = CMD_SET_SETPOINT;
    tx_cmd.len = 2U;
    proto_encode_i16_be(500, tx_cmd.payload);
    size_t wire_len = proto_encode(&tx_cmd, wire, sizeof(wire));
    ASSERT_TRUE(wire_len > 0U);

    hal.tx_len = 0U;
    mock_hal_feed_rx(&hal, wire, wire_len);
    thermal_controller_step(&ctrl);
    ASSERT_EQ(500, ctrl.setpoint_deci_c);

    proto_parser_init(&resp_parser);
    bool got_ack = false;
    for (size_t i = 0U; i < hal.tx_len; i++) {
        if (proto_parser_feed(&resp_parser, hal.tx_buf[i], &rx_resp)) {
            got_ack = true;
        }
    }
    ASSERT_TRUE(got_ack);
    ASSERT_EQ(CMD_ACK, rx_resp.cmd);
    ASSERT_EQ(1U, rx_resp.len);
    ASSERT_EQ(ACK_OK, rx_resp.payload[0]);

    /* 2. Out-of-range CMD_SET_SETPOINT: 95.0 C (950 deci-C > max 800) */
    memset(&tx_cmd, 0, sizeof(tx_cmd));
    tx_cmd.cmd = CMD_SET_SETPOINT;
    tx_cmd.len = 2U;
    proto_encode_i16_be(950, tx_cmd.payload);
    wire_len = proto_encode(&tx_cmd, wire, sizeof(wire));
    ASSERT_TRUE(wire_len > 0U);

    hal.tx_len = 0U;
    mock_hal_feed_rx(&hal, wire, wire_len);
    thermal_controller_step(&ctrl);
    ASSERT_EQ(500, ctrl.setpoint_deci_c); /* Remains unchanged */

    proto_parser_init(&resp_parser);
    got_ack = false;
    for (size_t i = 0U; i < hal.tx_len; i++) {
        if (proto_parser_feed(&resp_parser, hal.tx_buf[i], &rx_resp)) {
            got_ack = true;
        }
    }
    ASSERT_TRUE(got_ack);
    ASSERT_EQ(CMD_ACK, rx_resp.cmd);
    ASSERT_EQ(ACK_ERR_INVALID, rx_resp.payload[0]);

    /* 3. CMD_GET_STATUS: verify 6-byte status response payload */
    memset(&tx_cmd, 0, sizeof(tx_cmd));
    tx_cmd.cmd = CMD_GET_STATUS;
    tx_cmd.len = 0U;
    wire_len = proto_encode(&tx_cmd, wire, sizeof(wire));
    ASSERT_TRUE(wire_len > 0U);

    hal.tx_len = 0U;
    mock_hal_feed_rx(&hal, wire, wire_len);
    thermal_controller_step(&ctrl);

    proto_parser_init(&resp_parser);
    bool got_status = false;
    for (size_t i = 0U; i < hal.tx_len; i++) {
        if (proto_parser_feed(&resp_parser, hal.tx_buf[i], &rx_resp)) {
            got_status = true;
        }
    }
    ASSERT_TRUE(got_status);
    ASSERT_EQ(CMD_STATUS_RESP, rx_resp.cmd);
    ASSERT_EQ(6U, rx_resp.len);
    ASSERT_EQ(ctrl.last_temp_deci_c, proto_decode_i16_be(&rx_resp.payload[0]));
    ASSERT_EQ(ctrl.fan_duty_pct, rx_resp.payload[2]);
    ASSERT_EQ((uint8_t)ctrl.state, rx_resp.payload[3]);
    ASSERT_EQ(ctrl.fault_flags,
              (uint16_t)(((uint16_t)rx_resp.payload[4] << 8U) | (uint16_t)rx_resp.payload[5]));
}

int main(void) {
    RUN_TEST(test_ring_buffer_basic);
    RUN_TEST(test_protocol_crc8_vectors);
    RUN_TEST(test_protocol_resync_double_sof);
    RUN_TEST(test_protocol_oversized_length_recovery);
    RUN_TEST(test_protocol_i16_big_endian);
    RUN_TEST(test_controller_turns_fan_on_at_setpoint);

    RUN_TEST(test_controller_hysteresis_and_warning_boost);
    RUN_TEST(test_controller_sensor_rail_fault_and_recovery);
    RUN_TEST(test_controller_tick_wrap_around);
    RUN_TEST(test_controller_commands_setpoint_and_status);

    printf("\nSummary: %d/%d tests passed.\n", g_tests_run - g_tests_failed, g_tests_run);
    return (g_tests_failed == 0) ? 0 : 1;
}
