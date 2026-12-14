/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef FOUR_WAY_HAL_H
#define FOUR_WAY_HAL_H
#include <stdbool.h>
#include <stdint.h>
uint32_t hal_micros(void);
void hal_delay_ms(uint32_t ms);
void hal_pin_input_pullup(unsigned pin);
void hal_pin_output(unsigned pin, bool level);
void hal_pin_write(unsigned pin, bool level);
bool hal_pin_read(unsigned pin);
int hal_usb_read(uint32_t timeout_us);
void hal_usb_write(const uint8_t *data, int len);
bool hal_usb_connected(void);
void hal_led(bool on);
#endif
