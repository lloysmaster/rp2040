/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
#ifndef ESC_BUS_H
#define ESC_BUS_H
#include <stdint.h>

/* Pasa todas las lineas a entrada con pull-up (los ESC entran al bootloader) */
void esc_bus_init(void);
/* Deja todas las lineas en bajo (estado de reposo, sin senal de motor) */
void esc_bus_release(void);
void esc_bus_select(uint8_t index);
/* Mantiene en bajo la linea seleccionada durante ms (reinicio del ESC) */
void esc_bus_pulse_low(uint32_t ms);

/* UART semiduplex de 1 hilo, 19200 8N1, sobre la linea seleccionada */
void esc_bus_send(const uint8_t *data, uint16_t len);
int esc_bus_getc(uint8_t *out); /* 1 = byte valido, 0 = timeout o error */
#endif
