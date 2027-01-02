#ifndef FC_CONFIG_H
#define FC_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "core/attitude.h"
#include "control/rates.h"

/*
 * Versioned logical flight configuration.
 *
 * This is deliberately a RAM/API representation, not the on-flash wire
 * format. Persistent serialization must encode each field explicitly.
 */
#define FC_CONFIG_SCHEMA_VERSION 1u

typedef struct {
    float kp;
    float ki;
    float kd;
    float kff;
} fc_config_pid_axis_t;

typedef struct {
    uint16_t ff_gain_milli[3];
    uint16_t ff_limit[3];
    uint8_t iterm_relax_mask;
    uint16_t iterm_relax_rate_dhz;
    bool anti_gravity_enabled;
    uint16_t anti_gravity_throttle_delta;
    uint16_t anti_gravity_boost_milli;
    uint16_t anti_gravity_decay_ms;
} fc_config_advanced_t;

typedef struct {
    uint16_t gyro_lpf1_hz;
    uint16_t gyro_lpf2_hz;
    uint16_t dterm_lpf_hz;
    uint16_t dynamic_notch_q_x100;
    uint16_t dynamic_notch_min_hz;
    uint16_t dynamic_notch_max_hz;
} fc_config_filters_t;

typedef struct {
    uint16_t schema_version;
    fc_config_pid_axis_t pid[3];
    fc_config_advanced_t advanced;
    fc_config_filters_t filters;
    rates_config_t rates;
} fc_config_t;

/* Capture and apply are called by Core 0 only, while disarmed. */
bool fc_config_capture(fc_config_t *config);
bool fc_config_validate(const fc_config_t *config);
bool fc_config_apply(const fc_config_t *config);

#endif
