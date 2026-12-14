/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
/* Interfaz "4way" que usan esc-configurator y BLHeliSuite */
#ifndef FOUR_WAY_H
#define FOUR_WAY_H

/* Toma el USB hasta que el PC envie "salir" o se cierre el puerto */
void four_way_run(void);
#endif
