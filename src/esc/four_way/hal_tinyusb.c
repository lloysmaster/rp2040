/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "hal.h"
#include <stddef.h>
#include "pins_check.h"

#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "tusb.h"

uint32_t hal_micros(void)
{
    return time_us_32();
}

void hal_delay_ms(uint32_t ms)
{
    sleep_ms(ms);
}

void hal_pin_input_pullup(unsigned pin)
{
    gpio_set_function(pin, GPIO_FUNC_SIO);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

void hal_pin_output(unsigned pin, bool level)
{
    gpio_set_function(pin, GPIO_FUNC_SIO);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}

void hal_pin_write(unsigned pin, bool level)
{
    gpio_put(pin, level);
}

bool hal_pin_read(unsigned pin)
{
    return gpio_get(pin);
}

int hal_usb_read(uint32_t timeout_us)
{
    const uint32_t start = time_us_32();
    do {
        tud_task();
        if (!tud_cdc_n_connected(0u)) {
            return -1;
        }
        if (tud_cdc_n_available(0u) != 0u) {
            uint8_t byte = 0u;
            if (tud_cdc_n_read(0u, &byte, 1u) == 1u) {
                return (int)byte;
            }
        }
        tight_loop_contents();
    } while ((uint32_t)(time_us_32() - start) < timeout_us);
    return -1;
}

void hal_usb_write(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) {
        return;
    }

    int sent = 0;
    const uint32_t start = time_us_32();
    while (sent < len && tud_cdc_n_connected(0u) &&
           (uint32_t)(time_us_32() - start) < 500000u) {
        tud_task();
        uint32_t available = tud_cdc_n_write_available(0u);
        if (available == 0u) {
            tight_loop_contents();
            continue;
        }
        uint32_t count = (uint32_t)(len - sent);
        if (count > available) {
            count = available;
        }
        const uint32_t written =
            tud_cdc_n_write(0u, data + sent, count);
        sent += (int)written;
        if (written != 0u) {
            tud_cdc_n_write_flush(0u);
        }
    }
}

bool hal_usb_connected(void)
{
    return tud_cdc_n_connected(0u);
}

void hal_led(bool on)
{
    (void)on;
}
