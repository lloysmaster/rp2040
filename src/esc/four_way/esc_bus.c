/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Protocolo basado en Betaflight (serial_4way*.c, autor original: 4712).
 */
#include "esc_bus.h"
#include "hal.h"
#include "pins_check.h"

#define BIT_TIME_US 52          /* 19200 baudios */
#define START_SAMPLE_US 39      /* 3/4 de bit tras el flanco de inicio */
#define START_TIMEOUT_US 2000

static const uint8_t motor_pins[4] = {MOTOR1_PIN, MOTOR2_PIN, MOTOR3_PIN, MOTOR4_PIN};
static unsigned pin = MOTOR1_PIN;

static void wait_until(uint32_t t)
{
    while ((int32_t)(hal_micros() - t) < 0) {
    }
}

void esc_bus_init(void)
{
    pin = motor_pins[0];
    for (int i = 0; i < MOTOR_COUNT; i++) {
        hal_pin_input_pullup(motor_pins[i]);
    }
}

void esc_bus_release(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        hal_pin_output(motor_pins[i], false);
    }
}

void esc_bus_select(uint8_t index)
{
    if (index < MOTOR_COUNT) {
        pin = motor_pins[index];
    }
}

void esc_bus_pulse_low(uint32_t ms)
{
    hal_pin_output(pin, false);
    hal_delay_ms(ms);
    hal_pin_write(pin, true);
    hal_pin_input_pullup(pin);
}

static void put_byte(uint8_t b)
{
    /* un bit de reposo, inicio (0), 8 datos LSB primero, parada (1) */
    uint16_t bits = (uint16_t)((b << 2) | 1 | (1 << 10));
    uint32_t t = hal_micros();
    for (;;) {
        hal_pin_write(pin, bits & 1);
        t += BIT_TIME_US;
        bits >>= 1;
        if (bits == 0) {
            break; /* el bit de parada ya esta en la linea */
        }
        wait_until(t);
    }
}

void esc_bus_send(const uint8_t *data, uint16_t len)
{
    hal_pin_output(pin, true);
    for (uint16_t i = 0; i < len; i++) {
        put_byte(data[i]);
    }
    hal_pin_input_pullup(pin);
}

int esc_bus_getc(uint8_t *out)
{
    uint32_t begin = hal_micros();
    while (hal_pin_read(pin)) {
        if (hal_micros() - begin >= START_TIMEOUT_US) {
            return 0;
        }
    }
    uint32_t t = hal_micros() + START_SAMPLE_US;
    uint16_t bits = 0;
    for (int i = 0; i < 10; i++) {
        wait_until(t);
        if (hal_pin_read(pin)) {
            bits |= (uint16_t)(1 << i);
        }
        t += BIT_TIME_US;
    }
    if ((bits & 1) || !(bits & (1 << 9))) {
        return 0;
    }
    *out = (uint8_t)(bits >> 1);
    return 1;
}
