/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
#include <string.h>

#include "blheli_boot.h"
#include "esc_bus.h"
#include "four_way.h"
#include "hal.h"
#include "pins_check.h"

#define ESC_LOCAL 0x2F  /* '/' inicio de trama del PC */
#define ESC_REMOTE 0x2E /* '.' inicio de trama de respuesta */

enum {
    CMD_TEST_ALIVE = 0x30,
    CMD_PROTOCOL_VERSION = 0x31,
    CMD_INTERFACE_NAME = 0x32,
    CMD_INTERFACE_VERSION = 0x33,
    CMD_INTERFACE_EXIT = 0x34,
    CMD_DEVICE_RESET = 0x35,
    CMD_DEVICE_INIT_FLASH = 0x37,
    CMD_DEVICE_PAGE_ERASE = 0x39,
    CMD_DEVICE_READ = 0x3A,
    CMD_DEVICE_WRITE = 0x3B,
    CMD_SET_MODE = 0x3F,
};

enum {
    ACK_OK = 0x00,
    ACK_INVALID_CMD = 0x02,
    ACK_INVALID_CRC = 0x03,
    ACK_INVALID_CHANNEL = 0x08,
    ACK_INVALID_PARAM = 0x09,
    ACK_GENERAL_ERROR = 0x0F,
};

#define MODE_SILABS 1

static uint16_t crc_xmodem(uint16_t crc, uint8_t b)
{
    crc ^= (uint16_t)(b << 8);
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static bool read_byte(uint8_t *out, uint32_t timeout_us, uint16_t *crc)
{
    int c = hal_usb_read(timeout_us);
    if (c < 0) {
        return false;
    }
    *out = (uint8_t)c;
    if (crc) {
        *crc = crc_xmodem(*crc, *out);
    }
    return true;
}

static void reply(uint8_t cmd, uint16_t address, const uint8_t *data, uint16_t len, uint8_t ack)
{
    static uint8_t frame[256 + 8];
    int n = 0;
    frame[n++] = ESC_REMOTE;
    frame[n++] = cmd;
    frame[n++] = address >> 8;
    frame[n++] = address & 0xFF;
    frame[n++] = len & 0xFF; /* 256 se codifica como 0 */
    memcpy(&frame[n], data, len);
    n += len;
    frame[n++] = ack;
    uint16_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc = crc_xmodem(crc, frame[i]);
    }
    frame[n++] = crc >> 8;
    frame[n++] = crc & 0xFF;
    hal_usb_write(frame, n);
}

static bool connect_silabs(uint8_t info[4])
{
    for (int attempt = 0; attempt < 3; attempt++) {
        if (bl_connect(info)) {
            uint16_t signature = (uint16_t)(info[0] | (info[1] << 8));
            if (signature > 0xE800 && signature < 0xF900) {
                info[3] = MODE_SILABS;
                return true;
            }
            bl_disconnect(); /* no es un EFM8: no se admite */
        }
    }
    return false;
}

void four_way_run(void)
{
    static uint8_t param[256];

    esc_bus_init();
    bl_disconnect();

    for (;;) {
        uint16_t crc = 0;
        uint8_t b, cmd = 0, addr_h = 0, addr_l = 0, len_byte = 0, crc_h = 0, crc_l = 0;

        if (!read_byte(&b, 10000, NULL)) {
            if (!hal_usb_connected()) {
                break;
            }
            continue;
        }
        if (b != ESC_LOCAL) {
            continue;
        }
        crc = crc_xmodem(0, b);
        hal_led(true);

        bool ok = read_byte(&cmd, 50000, &crc) && read_byte(&addr_h, 25000, &crc) &&
                  read_byte(&addr_l, 25000, &crc) && read_byte(&len_byte, 25000, &crc);
        uint16_t in_len = len_byte ? len_byte : 256;
        for (uint16_t i = 0; ok && i < in_len; i++) {
            ok = read_byte(&param[i], 10000, &crc);
        }
        ok = ok && read_byte(&crc_h, 10000, NULL) && read_byte(&crc_l, 10000, NULL) &&
             crc == (uint16_t)((crc_h << 8) | crc_l);

        uint16_t address = (uint16_t)((addr_h << 8) | addr_l);
        uint8_t small[4] = {0};
        const uint8_t *out = small;
        uint16_t out_len = 1;
        uint8_t ack = ok ? ACK_OK : ACK_INVALID_CRC;
        bool leave = false;

        if (ok) {
            switch (cmd) {
            case CMD_TEST_ALIVE:
                if (bl_is_connected() && !bl_keep_alive()) {
                    ack = ACK_GENERAL_ERROR;
                    bl_disconnect();
                }
                break;
            case CMD_PROTOCOL_VERSION:
                small[0] = 108;
                break;
            case CMD_INTERFACE_NAME:
                out = (const uint8_t *)"m4wFCIntf";
                out_len = 9;
                break;
            case CMD_INTERFACE_VERSION:
                small[0] = 200;
                small[1] = 6;
                out_len = 2;
                break;
            case CMD_INTERFACE_EXIT:
                leave = true;
                break;
            case CMD_SET_MODE:
                if (param[0] != MODE_SILABS) {
                    ack = ACK_INVALID_PARAM;
                }
                break;
            case CMD_DEVICE_RESET:
                if (param[0] >= MOTOR_COUNT) {
                    ack = ACK_INVALID_CHANNEL;
                    break;
                }
                esc_bus_select(param[0]);
                bl_restart();
                if (addr_l == 1) {
                    esc_bus_pulse_low(300);
                }
                break;
            case CMD_DEVICE_INIT_FLASH:
                bl_disconnect();
                if (param[0] >= MOTOR_COUNT) {
                    ack = ACK_INVALID_CHANNEL;
                    break;
                }
                esc_bus_select(param[0]);
                out_len = 4;
                if (!connect_silabs(small)) {
                    memset(small, 0, sizeof(small));
                    ack = ACK_GENERAL_ERROR;
                }
                break;
            case CMD_DEVICE_PAGE_ERASE:
                small[0] = param[0];
                /* paginas de 512 bytes */
                if (!bl_page_erase((uint16_t)(((param[0] << 1) & 0xFF) << 8))) {
                    ack = ACK_GENERAL_ERROR;
                }
                break;
            case CMD_DEVICE_READ: {
                uint16_t count = param[0] ? param[0] : 256;
                if (bl_read_flash(address, param, count)) {
                    out = param;
                    out_len = count;
                } else {
                    ack = ACK_GENERAL_ERROR;
                }
                break;
            }
            case CMD_DEVICE_WRITE:
                if (!bl_write_flash(address, param, in_len)) {
                    ack = ACK_GENERAL_ERROR;
                }
                break;
            default:
                ack = ACK_INVALID_CMD;
                break;
            }
        }

        hal_led(false);
        reply(cmd, address, out, out_len, ack);
        if (leave) {
            break;
        }
    }

    bl_disconnect();
    esc_bus_release();
}
