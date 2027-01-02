#ifndef FC_CONFIG_H
#define FC_CONFIG_H
#include <stdbool.h>
#include <stdint.h>
#define FC_CONFIG_SCHEMA_VERSION 1u
typedef struct { float kp,ki,kd,kff; } fc_config_pid_axis_t;
typedef struct {
 uint16_t ff_gain_milli[3], ff_limit[3];
 uint8_t iterm_relax_mask;
 uint16_t iterm_relax_rate_dhz;
 bool anti_gravity_enabled;
 uint16_t anti_gravity_throttle_delta, anti_gravity_boost_milli, anti_gravity_decay_ms;
} fc_config_advanced_t;
typedef struct {
 uint16_t gyro_lpf1_hz, gyro_lpf2_hz, dterm_lpf_hz;
 uint16_t dynamic_notch_q_x100, dynamic_notch_min_hz, dynamic_notch_max_hz;
} fc_config_filters_t;
typedef struct { float base_rate_dps, rc_rate, expo, super_rate[3]; } rates_config_t;
typedef struct {
 uint16_t schema_version;
 fc_config_pid_axis_t pid[3];
 fc_config_advanced_t advanced;
 fc_config_filters_t filters;
 rates_config_t rates;
} fc_config_t;
bool fc_config_capture(fc_config_t *config);
bool fc_config_validate(const fc_config_t *config);
#endif
