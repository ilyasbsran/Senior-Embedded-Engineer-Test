#ifndef TEKNOTEL_PROTOCOL_H
#define TEKNOTEL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Wire Format:
 * - [SOF1=0xAA][SOF2=0x55][CMD:1][LEN:1][PAYLOAD:LEN][CRC8:1]
 * - CRC-8 (poly 0x07, init 0x00) covers CMD, LEN, and PAYLOAD.
 * - All multi-byte integers in PAYLOAD are Big-Endian (network byte order). */

/* --- Protocol Framing Constants --- */

/** @brief First start-of-frame synchronization byte. */
#define PROTO_SOF1           0xAAU

/** @brief Second start-of-frame synchronization byte. */
#define PROTO_SOF2           0x55U

/** @brief Maximum allowed payload length in bytes. */
#define PROTO_MAX_PAYLOAD    16U

/** @brief Frame header size in bytes (SOF1, SOF2, CMD, LEN). */
#define PROTO_HEADER_SIZE    4U

/** @brief Trailing CRC-8 checksum size in bytes. */
#define PROTO_CRC_SIZE       1U

/** @brief Maximum total size of a complete wire frame in bytes. */
#define PROTO_MAX_FRAME_SIZE (PROTO_HEADER_SIZE + PROTO_MAX_PAYLOAD + PROTO_CRC_SIZE)

/* --- Commands --- */

/** @brief Command ID requesting current controller status. */
#define CMD_GET_STATUS       0x01U

/** @brief Command ID setting a new target setpoint. */
#define CMD_SET_SETPOINT     0x02U

/** @brief Response ID carrying controller status payload. */
#define CMD_STATUS_RESP      0x81U

/** @brief Response ID acknowledging a command. */
#define CMD_ACK              0x82U

/* --- ACK Codes --- */

/** @brief Acknowledgment code for valid command execution. */
#define ACK_OK               0x00U

/** @brief Acknowledgment code for invalid command or payload. */
#define ACK_ERR_INVALID      0x01U

/**
 * @brief Decoded or to-be-encoded protocol frame representation.
 */
typedef struct {
    /** @brief Command identifier byte. */
    uint8_t cmd;

    /** @brief Number of valid bytes stored in @c payload (0 to @c PROTO_MAX_PAYLOAD). */
    uint8_t len;

    /** @brief Frame payload data buffer. */
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

/**
 * @brief Byte-stream state machine states for parsing incoming protocol frames.
 */
typedef enum {
    /** @brief Waiting for the first start-of-frame byte (@c PROTO_SOF1). */
    PARSE_SOF1 = 0,

    /** @brief Waiting for the second start-of-frame byte (@c PROTO_SOF2). */
    PARSE_SOF2,

    /** @brief Reading the command byte. */
    PARSE_CMD,

    /** @brief Reading the payload length byte. */
    PARSE_LEN,

    /** @brief Reading payload bytes up to @c frame.len. */
    PARSE_PAYLOAD,

    /** @brief Reading and validating the trailing CRC-8 byte. */
    PARSE_CRC
} proto_parse_state_t;

/**
 * @brief Stateful byte-by-byte protocol parser context.
 */
typedef struct {
    /** @brief Current state of the frame parser state machine. */
    proto_parse_state_t state;

    /** @brief Frame buffer being assembled from incoming bytes. */
    proto_frame_t frame;

    /** @brief Number of payload bytes received so far for the active frame. */
    uint8_t payload_idx;
} proto_parser_t;

/**
 * @brief Computes an 8-bit CRC (CRC-8) over a byte buffer using polynomial 0x07
 *        (x^8 + x^2 + x + 1) and an initial remainder of 0x00.
 *
 * @param data Pointer to the input byte array over which CRC-8 is calculated.
 * @param len  Number of bytes in @p data to process.
 *
 * @return Computed 8-bit CRC value.
 */
uint8_t proto_crc8(const uint8_t *data, size_t len);

/**
 * @brief Resets and initializes a protocol parser instance to its default
 *        starting state waiting for the first start-of-frame byte.
 *
 * @param parser Pointer to the protocol parser state structure to initialize.
 */
void proto_parser_init(proto_parser_t *parser);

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
bool proto_parser_feed(proto_parser_t *parser, uint8_t byte, proto_frame_t *out_frame);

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
size_t proto_encode(const proto_frame_t *frame, uint8_t *out_buf, size_t out_cap);

/**
 * @brief Decodes a signed 16-bit integer from a 2-byte big-endian buffer.
 *
 * @param buf Pointer to the 2-byte big-endian input buffer.
 *
 * @return Decoded signed 16-bit integer, or 0 if @p buf is NULL.
 */
int16_t proto_decode_i16_be(const uint8_t *buf);

/**
 * @brief Encodes a signed 16-bit integer into a 2-byte big-endian buffer.
 *
 * @param val Signed 16-bit integer value to encode.
 * @param buf Pointer to the 2-byte big-endian destination buffer.
 */
void proto_encode_i16_be(int16_t val, uint8_t *buf);

/**
 * @brief Encodes an unsigned 16-bit integer into a 2-byte big-endian buffer.
 *
 * @param val Unsigned 16-bit integer value to encode.
 * @param buf Pointer to the 2-byte big-endian destination buffer.
 */
void proto_encode_u16_be(uint16_t val, uint8_t *buf);

#endif /* TEKNOTEL_PROTOCOL_H */
