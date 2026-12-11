#include "msp/msp_usb.h"

#include <string.h>
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "tusb.h"
#include "msp/msp_protocol.h"

#define MSP_CMD_API_VERSION  1u
#define MSP_CMD_FC_VARIANT   2u
#define MSP_CMD_FC_VERSION   3u
#define MSP_CMD_BOARD_INFO   4u
#define MSP_CMD_NAME        10u

static msp_parser_t parser;
static volatile bool usb_ready;

static uint8_t tx_frame[MSP_V2_HEADER_SIZE + MSP_MAX_PAYLOAD + 1u];

static void send_response(msp_protocol_version_t version,
                          uint16_t command,
                          const uint8_t *payload,
                          uint16_t payload_len,
                          bool error)
{
    uint16_t frame_len;

    if (!tud_cdc_connected() || payload_len > MSP_MAX_PAYLOAD) return;

    if (version == MSP_PROTOCOL_V1) {
        tx_frame[0] = '$';
        tx_frame[1] = 'M';
        tx_frame[2] = error ? '!' : '>';
        tx_frame[3] = (uint8_t)payload_len;
        tx_frame[4] = (uint8_t)command;
        uint8_t checksum = (uint8_t)(tx_frame[3] ^ tx_frame[4]);
        if (payload_len != 0u && payload != NULL) {
            memcpy(&tx_frame[5], payload, payload_len);
            for (uint16_t i = 0; i < payload_len; ++i) checksum ^= payload[i];
        }
        tx_frame[5u + payload_len] = checksum;
        frame_len = (uint16_t)(6u + payload_len);
    } else {
        tx_frame[0] = '$';
        tx_frame[1] = 'X';
        tx_frame[2] = error ? '!' : '>';
        tx_frame[3] = 0u;
        tx_frame[4] = (uint8_t)command;
        tx_frame[5] = (uint8_t)(command >> 8);
        tx_frame[6] = (uint8_t)payload_len;
        tx_frame[7] = (uint8_t)(payload_len >> 8);
        if (payload_len != 0u && payload != NULL) {
            memcpy(&tx_frame[8], payload, payload_len);
        }
        tx_frame[8u + payload_len] = msp_crc8_dvb_s2(&tx_frame[3], 5u + payload_len);
        frame_len = (uint16_t)(9u + payload_len);
    }

    if (tud_cdc_write_available() >= frame_len) {
        tud_cdc_write(tx_frame, frame_len);
        tud_cdc_write_flush();
    }
}

static void on_msp_request(void *context,
                           msp_protocol_version_t version,
                           uint16_t command,
                           const uint8_t *payload,
                           uint16_t payload_len)
{
    (void)context;
    (void)payload;
    (void)payload_len;

    static const uint8_t api_version[3] = { 0u, 1u, 46u };
    static const uint8_t fc_variant[4] = { 'R', '2', 'F', 'C' };
    static const uint8_t fc_version[3] = { 0u, 1u, 0u };
    static const uint8_t board_info[6] = { 'R', 'P', '2', '0', 0u, 0u };
    static const uint8_t name[] = "RP2040-FC";

    switch (command) {
        case MSP_CMD_API_VERSION:
            send_response(version, command, api_version, sizeof(api_version), false);
            break;
        case MSP_CMD_FC_VARIANT:
            send_response(version, command, fc_variant, sizeof(fc_variant), false);
            break;
        case MSP_CMD_FC_VERSION:
            send_response(version, command, fc_version, sizeof(fc_version), false);
            break;
        case MSP_CMD_BOARD_INFO:
            send_response(version, command, board_info, sizeof(board_info), false);
            break;
        case MSP_CMD_NAME:
            send_response(version, command, name, sizeof(name) - 1u, false);
            break;
        default:
            send_response(version, command, NULL, 0u, true);
            break;
    }
}

static void msp_usb_core1(void)
{
    msp_parser_init(&parser);

    if (!tusb_init()) {
        usb_ready = false;
        for (;;) tight_loop_contents();
    }

    usb_ready = true;
    for (;;) {
        tud_task();

        if (tud_cdc_available() != 0u) {
            uint8_t rx[64];
            const uint32_t count = tud_cdc_read(rx, sizeof(rx));
            if (count != 0u) {
                msp_parser_feed(&parser, rx, count, on_msp_request, NULL);
            }
        }
        tight_loop_contents();
    }
}

void msp_usb_start_core1(void)
{
    usb_ready = false;
    multicore_launch_core1(msp_usb_core1);
}

bool msp_usb_is_ready(void)
{
    return usb_ready;
}
