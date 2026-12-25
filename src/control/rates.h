#ifndef CONTROL_RATES_H
#define CONTROL_RATES_H

#include <stdbool.h>
#include <stdint.h>

/* Runtime Betaflight-style rate configuration. Units: degrees/second. */
typedef struct {
    float base_rate_dps;
    float rc_rate;
    float expo;
    float super_rate[3];
} rates_config_t;

void rates_init(float base_rate_dps, float rc_rate, float expo, float super_rate);
bool rates_config_is_valid(const rates_config_t *config);
bool rates_set_config(const rates_config_t *config);
void rates_get_config(rates_config_t *config);
float rates_get_axis(uint8_t axis, uint16_t channel);

#endif
