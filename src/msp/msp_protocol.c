#include "msp/msp_protocol.h"

#include <string.h>

#define MSP_START '$'
#define MSP_V1_MARKER 'M'
#define MSP_V2_MARKER 'X'
#define MSP_REQUEST_DIRECTION '<'

uint8_t msp_crc8_dvb_s2(const uint8_t *data, size_t length)
{
    uint8_t crc = 0u;

    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0xD5u)
                               : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void msp_parser_init(msp_parser_t *parser)
{
    if (parser != NULL) {
        memset(parser, 0, sizeof(*parser));
    }
}

static void parser_reset(msp_parser_t *parser)
{
    parser->used = 0u;
    parser->expected = 0u;
}

static void parser_consume_byte(msp_parser_t *parser,
                                uint8_t byte,
                                msp_request_fn on_request,
                                void *context)
{
    if (parser->used == 0u) {
        if (byte == MSP_START) {
            parser->frame[parser->used++] = byte;
        }
        return;
    }

    if (parser->used >= sizeof(parser->frame)) {
        ++parser->frames_oversize;
        parser_reset(parser);
        return;
    }

    parser->frame[parser->used++] = byte;

    if (parser->used == 2u &&
        parser->frame[1] != MSP_V1_MARKER &&
        parser->frame[1] != MSP_V2_MARKER) {
        ++parser->frames_bad;
        parser_reset(parser);
        if (byte == MSP_START) {
            parser->frame[parser->used++] = byte;
        }
        return;
    }

    if (parser->used == 3u && parser->frame[2] != MSP_REQUEST_DIRECTION) {
        ++parser->frames_bad;
        parser_reset(parser);
        /* Igual que con el marcador: si este byte inicia una trama nueva
         * ("$M$M<...") no hay que perderla. */
        if (byte == MSP_START) {
            parser->frame[parser->used++] = byte;
        }
        return;
    }

    if (parser->frame[1] == MSP_V1_MARKER && parser->used == 4u) {
        const uint16_t payload_len = parser->frame[3];
        if (payload_len > MSP_MAX_PAYLOAD) {
            ++parser->frames_oversize;
            parser_reset(parser);
            return;
        }
        parser->expected = (uint16_t)(MSP_V1_HEADER_SIZE + payload_len);
    } else if (parser->frame[1] == MSP_V2_MARKER && parser->used == 8u) {
        const uint16_t payload_len = (uint16_t)parser->frame[6] |
                                     ((uint16_t)parser->frame[7] << 8);
        if (payload_len > MSP_MAX_PAYLOAD) {
            ++parser->frames_oversize;
            parser_reset(parser);
            return;
        }
        parser->expected = (uint16_t)(MSP_V2_HEADER_SIZE + payload_len);
    }

    if (parser->expected == 0u || parser->used < parser->expected) {
        return;
    }

    const uint8_t *frame = parser->frame;
    const uint16_t payload_len = frame[1] == MSP_V1_MARKER
        ? frame[3]
        : (uint16_t)frame[6] | ((uint16_t)frame[7] << 8);

    bool valid = false;
    uint16_t command = 0u;
    const uint8_t *payload = NULL;

    if (frame[1] == MSP_V1_MARKER) {
        uint8_t checksum = 0u;
        for (uint16_t i = 3u; i < (uint16_t)(5u + payload_len); ++i) {
            checksum ^= frame[i];
        }
        valid = checksum == frame[5u + payload_len];
        command = frame[4];
        payload = &frame[5];
    } else {
        valid = msp_crc8_dvb_s2(&frame[3], (size_t)(5u + payload_len)) ==
                frame[8u + payload_len];
        command = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);
        payload = &frame[8];
    }

    if (valid) {
        ++parser->frames_ok;
        if (on_request != NULL) {
            on_request(context,
                       frame[1] == MSP_V1_MARKER ? MSP_PROTOCOL_V1 : MSP_PROTOCOL_V2,
                       command, payload, payload_len);
        }
    } else {
        ++parser->frames_bad;
    }

    parser_reset(parser);
}

void msp_parser_feed(msp_parser_t *parser,
                     const uint8_t *data,
                     size_t length,
                     msp_request_fn on_request,
                     void *context)
{
    if (parser == NULL || (data == NULL && length != 0u)) {
        return;
    }

    for (size_t i = 0; i < length; ++i) {
        parser_consume_byte(parser, data[i], on_request, context);
    }
}
