#include "protocol.h"

#include <string.h>

uint8_t proto_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00U;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

void proto_parser_init(proto_parser_t *parser) {
    if (parser == NULL) {
        return;
    }

    memset(parser, 0, sizeof(*parser));
    parser->state = PARSE_SOF1;
}

bool proto_parser_feed(proto_parser_t *parser, uint8_t byte, proto_frame_t *out_frame) {
    if (parser == NULL || out_frame == NULL) {
        return false;
    }

    switch (parser->state) {
        case PARSE_SOF1:
            if (byte == PROTO_SOF1) {
                parser->state = PARSE_SOF2;
            }
            break;

        case PARSE_SOF2:
            if (byte == PROTO_SOF2) {
                parser->frame.cmd = 0U;
                parser->frame.len = 0U;
                parser->payload_idx = 0U;
                parser->state = PARSE_CMD;
            } else if (byte == PROTO_SOF1) {
                parser->state = PARSE_SOF2;
            } else {
                parser->state = PARSE_SOF1;
            }
            break;

        case PARSE_CMD:
            parser->frame.cmd = byte;
            parser->state = PARSE_LEN;
            break;

        case PARSE_LEN:
            if (byte > PROTO_MAX_PAYLOAD) {
                parser->frame.len = 0U;
                parser->payload_idx = 0U;
                parser->state = (byte == PROTO_SOF1) ? PARSE_SOF2 : PARSE_SOF1;
            } else {
                parser->frame.len = byte;
                parser->payload_idx = 0U;
                parser->state = (byte == 0U) ? PARSE_CRC : PARSE_PAYLOAD;
            }
            break;

        case PARSE_PAYLOAD:
            if (parser->payload_idx < parser->frame.len) {
                parser->frame.payload[parser->payload_idx] = byte;
            }
            parser->payload_idx++;
            if (parser->payload_idx >= parser->frame.len) {
                parser->state = PARSE_CRC;
            }
            break;

        case PARSE_CRC: {
            uint8_t crc_buf[2U + PROTO_MAX_PAYLOAD];
            uint8_t safe_len = (parser->frame.len <= PROTO_MAX_PAYLOAD)
                                   ? parser->frame.len
                                   : PROTO_MAX_PAYLOAD;
            crc_buf[0] = parser->frame.cmd;
            crc_buf[1] = parser->frame.len;
            if (safe_len > 0U) {
                memcpy(&crc_buf[2], parser->frame.payload, safe_len);
            }
            uint8_t expected = proto_crc8(crc_buf, 2U + safe_len);
            parser->state = (byte == PROTO_SOF1) ? PARSE_SOF2 : PARSE_SOF1;

            if (byte == expected) {
                *out_frame = parser->frame;
                return true;
            }
            break;
        }
    }
    return false;
}

size_t proto_encode(const proto_frame_t *frame, uint8_t *out_buf, size_t out_cap) {
    if (frame == NULL || out_buf == NULL) {
        return 0U;
    }

    if (frame->len > PROTO_MAX_PAYLOAD) {
        return 0U;
    }

    size_t total = PROTO_HEADER_SIZE + frame->len + PROTO_CRC_SIZE;
    if (out_cap < total) {
        return 0U;
    }

    out_buf[0] = PROTO_SOF1;
    out_buf[1] = PROTO_SOF2;
    out_buf[2] = frame->cmd;
    out_buf[3] = frame->len;
    if (frame->len > 0U) {
        memcpy(&out_buf[4], frame->payload, frame->len);
    }
    out_buf[4U + frame->len] = proto_crc8(&out_buf[2], 2U + frame->len);
    return total;
}

int16_t proto_decode_i16_be(const uint8_t *buf) {
    if (buf == NULL) {
        return 0;
    }

    return (int16_t)(((uint16_t)buf[0] << 8U) | (uint16_t)buf[1]);
}

void proto_encode_i16_be(int16_t val, uint8_t *buf) {
    if (buf == NULL) {
        return;
    }

    uint16_t u = (uint16_t)val;
    buf[0] = (uint8_t)((u >> 8U) & 0xFFU);
    buf[1] = (uint8_t)(u & 0xFFU);
}

void proto_encode_u16_be(uint16_t val, uint8_t *buf) {
    if (buf == NULL) {
        return;
    }

    buf[0] = (uint8_t)((val >> 8U) & 0xFFU);
    buf[1] = (uint8_t)(val & 0xFFU);
}
