/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
#include "blheli_boot.h"
#include "esc_bus.h"

#define CMD_RUN 0x00
#define CMD_PROG_FLASH 0x01
#define CMD_ERASE_FLASH 0x02
#define CMD_READ_FLASH_SIL 0x03
#define CMD_KEEP_ALIVE 0xFD
#define CMD_SET_BUFFER 0xFE
#define CMD_SET_ADDRESS 0xFF

#define BR_SUCCESS 0x30
#define BR_ERRORCOMMAND 0xC1
#define BR_NONE 0xFF

/* Una vez conectado, cada trama lleva CRC16 */
static bool connected;

static uint16_t crc_update(uint16_t crc, uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        bool mix = (b ^ crc) & 1;
        crc >>= 1;
        if (mix) {
            crc ^= 0xA001;
        }
        b >>= 1;
    }
    return crc;
}

static void send(const uint8_t *data, uint16_t len)
{
    uint8_t frame[258];
    uint16_t crc = 0;
    for (uint16_t i = 0; i < len; i++) {
        frame[i] = data[i];
        crc = crc_update(crc, data[i]);
    }
    if (connected) {
        frame[len++] = crc & 0xFF;
        frame[len++] = crc >> 8;
    }
    esc_bus_send(frame, len);
}

static bool receive(uint8_t *data, uint16_t len)
{
    uint16_t crc = 0;
    for (uint16_t i = 0; i < len; i++) {
        if (!esc_bus_getc(&data[i])) {
            return false;
        }
        crc = crc_update(crc, data[i]);
    }
    if (connected) {
        uint8_t lo, hi;
        if (!esc_bus_getc(&lo) || !esc_bus_getc(&hi)) {
            return false;
        }
        if (crc != (uint16_t)(lo | (hi << 8))) {
            return false;
        }
    }
    uint8_t ack;
    return esc_bus_getc(&ack) && ack == BR_SUCCESS;
}

/* Cada intento dura como maximo 2 ms */
static uint8_t get_ack(uint32_t retries)
{
    uint8_t ack = BR_NONE;
    while (!esc_bus_getc(&ack) && retries) {
        retries--;
    }
    return ack;
}

bool bl_connect(uint8_t info[3])
{
    static const uint8_t init[] = {0, 0, 0, 0, 0, 0, 0, 0, 0x0D,
                                   'B', 'L', 'H', 'e', 'l', 'i', 0xF4, 0x7D};
    uint8_t boot[8]; /* "471" letra, firma alta, firma baja, version, paginas */
    connected = false;
    send(init, sizeof(init));
    if (!receive(boot, sizeof(boot))) {
        return false;
    }
    if (boot[0] != '4' || boot[1] != '7' || boot[2] != '1') {
        return false;
    }
    info[2] = boot[3];
    info[1] = boot[4];
    info[0] = boot[5];
    connected = true;
    return true;
}

void bl_disconnect(void) { connected = false; }
bool bl_is_connected(void) { return connected; }

bool bl_keep_alive(void)
{
    const uint8_t cmd[] = {CMD_KEEP_ALIVE, 0};
    send(cmd, sizeof(cmd));
    /* El bootloader responde "comando desconocido": esta vivo */
    return get_ack(1) == BR_ERRORCOMMAND;
}

void bl_restart(void)
{
    const uint8_t cmd[] = {CMD_RUN, 0};
    connected = true; /* se envia siempre con CRC (4 bytes en cero) */
    send(cmd, sizeof(cmd));
    connected = false;
}

static bool set_address(uint16_t address)
{
    if (address == 0xFFFF) {
        return true;
    }
    const uint8_t cmd[] = {CMD_SET_ADDRESS, 0, address >> 8, address & 0xFF};
    send(cmd, sizeof(cmd));
    return get_ack(2) == BR_SUCCESS;
}

bool bl_page_erase(uint16_t address)
{
    if (!set_address(address)) {
        return false;
    }
    const uint8_t cmd[] = {CMD_ERASE_FLASH, 0x01};
    send(cmd, sizeof(cmd));
    return get_ack(1500) == BR_SUCCESS;
}

bool bl_read_flash(uint16_t address, uint8_t *data, uint16_t len)
{
    if (!set_address(address)) {
        return false;
    }
    const uint8_t cmd[] = {CMD_READ_FLASH_SIL, len & 0xFF};
    send(cmd, sizeof(cmd));
    return receive(data, len);
}

bool bl_write_flash(uint16_t address, const uint8_t *data, uint16_t len)
{
    if (!set_address(address)) {
        return false;
    }
    const uint8_t set_buffer[] = {CMD_SET_BUFFER, 0, len >> 8, len & 0xFF};
    send(set_buffer, sizeof(set_buffer));
    if (get_ack(2) != BR_NONE) { /* este comando no lleva respuesta */
        return false;
    }
    send(data, len);
    if (get_ack(40) != BR_SUCCESS) {
        return false;
    }
    const uint8_t prog[] = {CMD_PROG_FLASH, 0x01};
    send(prog, sizeof(prog));
    return get_ack(250) == BR_SUCCESS;
}
