/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
/* Cliente del bootloader BLHeli (SiLabs EFM8) */
#ifndef BLHELI_BOOT_H
#define BLHELI_BOOT_H
#include <stdbool.h>
#include <stdint.h>

/* info[0]=firma baja, info[1]=firma alta, info[2]=letra del bootloader */
bool bl_connect(uint8_t info[3]);
void bl_disconnect(void);
bool bl_is_connected(void);

bool bl_keep_alive(void);
void bl_restart(void);
bool bl_page_erase(uint16_t address);
/* len: 1..256 */
bool bl_read_flash(uint16_t address, uint8_t *data, uint16_t len);
bool bl_write_flash(uint16_t address, const uint8_t *data, uint16_t len);
#endif
