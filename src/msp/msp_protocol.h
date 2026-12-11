#ifndef MSP_PROTOCOL_H
#define MSP_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MSP_MAX_PAYLOAD 192u
#define MSP_V1_HEADER_SIZE 6u
#define MSP_V2_HEADER_SIZE 9u

typedef enum {
    MSP_PROTOCOL_V1 = 1,
    MSP_PROTOCOL_V2 = 2
} msp_protocol_version_t;

typedef struct {
    uint8_t frame[MSP_V2_HEADER_SIZE + MSP_MAX_PAYLOAD + 1u];
    uint16_t used;
    uint16_t expected;
    uint32_t frames_ok;
    uint32_t frames_bad;
    uint32_t frames_oversize;
} msp_parser_t;

/* Invoked synchronously for a complete, checksum-valid request.
 * payload points into parser-owned storage and is valid only during callback.
 */
typedef void (*msp_request_fn)(void *context,
                               msp_protocol_version_t version,
                               uint16_t command,
                               const uint8_t *payload,
                               uint16_t payload_len);

void msp_parser_init(msp_parser_t *parser);
void msp_parser_feed(msp_parser_t *parser,
                     const uint8_t *data,
                     size_t length,
                     msp_request_fn on_request,
                     void *context);

/* MSP v2 uses CRC-8/DVB-S2: polynomial 0xD5, init 0, no reflection/xorout. */
uint8_t msp_crc8_dvb_s2(const uint8_t *data, size_t length);

#endif
