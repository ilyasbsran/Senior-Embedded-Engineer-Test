#include "protocol.h"

#include <string.h>

/**
 * @brief Computes an 8-bit CRC (CRC-8) over a byte buffer using polynomial 0x07
 *        (x^8 + x^2 + x + 1) and an initial remainder of 0x00.
 *
 * @param data Pointer to the input byte array over which CRC-8 is calculated.
 * @param len  Number of bytes in @p data to process.
 *
 * @return Computed 8-bit CRC value.
 */
uint8_t proto_crc8(const uint8_t *data, size_t len) {
    /* Initialize CRC register to 0x00 */
    uint8_t crc = 0x00U;

    /* Iterate over each input byte in the buffer */
    for (size_t i = 0; i < len; i++) {
        /* Fold the next data byte into the current CRC value via XOR */
        crc ^= data[i];

        /* Process all 8 bits of the current byte, MSB first */
        for (int bit = 0; bit < 8; bit++) {
            /* Check if the most significant bit (bit 7) is set */
            if ((crc & 0x80U) != 0U) {
                /* Shift left by 1 and XOR with CRC-8 polynomial 0x07 */
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            } else {
                /* Shift left by 1 without applying the polynomial */
                crc = (uint8_t)(crc << 1U);
            }
        }
    }

    /* Return the final computed CRC-8 checksum */
    return crc;
}

/**
 * @brief Resets and initializes a protocol parser instance to its default
 *        starting state waiting for the first start-of-frame byte.
 *
 * @param parser Pointer to the protocol parser state structure to initialize.
 */
void proto_parser_init(proto_parser_t *parser) {
    /* Guard against a null parser pointer */
    if (parser == NULL) {
        return;
    }

    /* Zero out all parser fields, frame buffer, and index counters */
    memset(parser, 0, sizeof(*parser));

    /* Set initial state to wait for SOF1 */
    parser->state = PARSE_SOF1;
}

/**
 * @brief Feeds a single incoming byte into the protocol state machine and
 *        extracts a validated frame when a complete packet with valid CRC arrives.
 *
 * @param parser    Pointer to the protocol parser state structure.
 * @param byte      Incoming wire byte to process.
 * @param out_frame Pointer to destination frame structure populated on success.
 *
 * @return true if a complete frame with a matching CRC-8 was parsed, false otherwise.
 */
bool proto_parser_feed(proto_parser_t *parser, uint8_t byte, proto_frame_t *out_frame) {
    /* Reject null parser or output frame pointers */
    if (parser == NULL || out_frame == NULL) {
        return false;
    }

    /* Advance parser state machine based on current state and incoming byte */
    switch (parser->state) {
        case PARSE_SOF1:
            /* Wait for first start-of-frame byte (0xAA) */
            if (byte == PROTO_SOF1) {
                parser->state = PARSE_SOF2;
            }
            break;

        case PARSE_SOF2:
            if (byte == PROTO_SOF2) {
                /* Valid SOF sequence detected; clear frame metadata and read CMD */
                parser->frame.cmd = 0U;
                parser->frame.len = 0U;
                parser->payload_idx = 0U;
                parser->state = PARSE_CMD;
            } else if (byte == PROTO_SOF1) {
                /* Keep state in PARSE_SOF2 if another SOF1 arrives */
                parser->state = PARSE_SOF2;
            } else {
                /* Noise or non-SOF byte; return to initial sync state */
                parser->state = PARSE_SOF1;
            }
            break;

        case PARSE_CMD:
            /* Store command byte and proceed to payload length */
            parser->frame.cmd = byte;
            parser->state = PARSE_LEN;
            break;

        case PARSE_LEN:
            if (byte > PROTO_MAX_PAYLOAD) {
                /* Reject oversized length; if this byte is SOF1, treat it as start of next frame */
                parser->frame.len = 0U;
                parser->payload_idx = 0U;
                parser->state = (byte == PROTO_SOF1) ? PARSE_SOF2 : PARSE_SOF1;
            } else {
                /* Record valid payload length; skip payload state if length is 0 */
                parser->frame.len = byte;
                parser->payload_idx = 0U;
                parser->state = (byte == 0U) ? PARSE_CRC : PARSE_PAYLOAD;
            }
            break;

        case PARSE_PAYLOAD:
            /* Store payload byte within frame bounds and advance index */
            if (parser->payload_idx < parser->frame.len) {
                parser->frame.payload[parser->payload_idx] = byte;
            }
            parser->payload_idx++;

            /* Transition to CRC check once all payload bytes are collected */
            if (parser->payload_idx >= parser->frame.len) {
                parser->state = PARSE_CRC;
            }
            break;

        case PARSE_CRC: {
            /* Assemble CMD, LEN, and PAYLOAD to compute expected CRC-8 */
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

            /* If the CRC byte itself is SOF1, advance directly to PARSE_SOF2 */
            parser->state = (byte == PROTO_SOF1) ? PARSE_SOF2 : PARSE_SOF1;

            /* Emit frame only when received CRC matches computed CRC */
            if (byte == expected) {
                *out_frame = parser->frame;
                return true;
            }
            break;
        }
    }
    return false;
}

/**
 * @brief Serializes a protocol frame into a wire-format byte buffer with
 *        start-of-frame markers, header fields, payload bytes, and CRC-8.
 *
 * @param frame   Pointer to the source protocol frame structure to encode.
 * @param out_buf Pointer to the destination byte buffer for the encoded frame.
 * @param out_cap Total byte capacity available in @p out_buf.
 *
 * @return Total number of bytes written to @p out_buf, or 0 on invalid input
 *         or insufficient buffer capacity.
 */
size_t proto_encode(const proto_frame_t *frame, uint8_t *out_buf, size_t out_cap) {
    /* Reject null frame or output buffer pointers */
    if (frame == NULL || out_buf == NULL) {
        return 0U;
    }

    /* Reject frames whose payload length exceeds the maximum allowed size */
    if (frame->len > PROTO_MAX_PAYLOAD) {
        return 0U;
    }

    /* Compute total wire frame size: header + payload + CRC-8 */
    size_t total = PROTO_HEADER_SIZE + frame->len + PROTO_CRC_SIZE;

    /* Ensure the output buffer has enough space for the entire frame */
    if (out_cap < total) {
        return 0U;
    }

    /* Write start-of-frame synchronization bytes */
    out_buf[0] = PROTO_SOF1;
    out_buf[1] = PROTO_SOF2;

    /* Write command and payload length fields */
    out_buf[2] = frame->cmd;
    out_buf[3] = frame->len;

    /* Copy payload bytes if any are present */
    if (frame->len > 0U) {
        memcpy(&out_buf[4], frame->payload, frame->len);
    }

    /* Calculate CRC-8 over CMD, LEN, and PAYLOAD, then append it at the end */
    out_buf[4U + frame->len] = proto_crc8(&out_buf[2], 2U + frame->len);

    /* Return the total encoded frame byte count */
    return total;
}

/**
 * @brief Decodes a signed 16-bit integer from a 2-byte big-endian buffer.
 *
 * @param buf Pointer to the 2-byte big-endian input buffer.
 *
 * @return Decoded signed 16-bit integer, or 0 if @p buf is NULL.
 */
int16_t proto_decode_i16_be(const uint8_t *buf) {
    /* Return 0 safely if the input buffer pointer is null */
    if (buf == NULL) {
        return 0;
    }

    /* Combine most-significant byte (buf[0]) and least-significant byte (buf[1]) */
    return (int16_t)(((uint16_t)buf[0] << 8U) | (uint16_t)buf[1]);
}

/**
 * @brief Encodes a signed 16-bit integer into a 2-byte big-endian buffer.
 *
 * @param val Signed 16-bit integer value to encode.
 * @param buf Pointer to the 2-byte big-endian destination buffer.
 */
void proto_encode_i16_be(int16_t val, uint8_t *buf) {
    /* Guard against a null destination buffer pointer */
    if (buf == NULL) {
        return;
    }

    /* Reinterpret signed value bit pattern as unsigned 16-bit for clean bit shifts */
    uint16_t u = (uint16_t)val;

    /* Store most-significant byte first (big-endian) */
    buf[0] = (uint8_t)((u >> 8U) & 0xFFU);

    /* Store least-significant byte second */
    buf[1] = (uint8_t)(u & 0xFFU);
}

/**
 * @brief Encodes an unsigned 16-bit integer into a 2-byte big-endian buffer.
 *
 * @param val Unsigned 16-bit integer value to encode.
 * @param buf Pointer to the 2-byte big-endian destination buffer.
 */
void proto_encode_u16_be(uint16_t val, uint8_t *buf) {
    /* Guard against a null destination buffer pointer */
    if (buf == NULL) {
        return;
    }

    /* Store most-significant byte first (big-endian) */
    buf[0] = (uint8_t)((val >> 8U) & 0xFFU);

    /* Store least-significant byte second */
    buf[1] = (uint8_t)(val & 0xFFU);
}