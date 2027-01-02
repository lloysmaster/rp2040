#include "config/fc_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "config/config.h"
#include "config/parameter_limits.h"

static void advanced_from_runtime(fc_config_advanced_t *dst,
                                  const attitude_msp_tuning_config_t *src)
{
    memcpy(dst->ff_gain_milli, src->ff_gain_milli, sizeof(dst->ff_gain_milli));
    memcpy(dst->ff_limit, src->ff_limit, sizeof(dst->ff_limit));
    dst->iterm_relax_mask = src->iterm_relax_mask;
    dst->iterm_relax_rate_dhz = src->iterm_relax_rate_dhz;
    dst->anti_gravity_enabled = src->anti_gravity_enabled;
    dst->anti_gravity_throttle_delta = src->anti_gravity_throttle_delta;
    dst->anti_gravity_boost_milli = src->anti_gravity_boost_milli;
    dst->anti_gravity_decay_ms = src->anti_gravity_decay_ms;
}

static void advanced_to_runtime(attitude_msp_tuning_config_t *dst,
                                const fc_config_advanced_t *src)
{
    memcpy(dst->ff_gain_milli, src->ff_gain_milli, sizeof(dst->ff_gain_milli));
    memcpy(dst->ff_limit, src->ff_limit, sizeof(dst->ff_limit));
    dst->iterm_relax_mask = src->iterm_relax_mask;
    dst->iterm_relax_rate_dhz = src->iterm_relax_rate_dhz;
    dst->anti_gravity_enabled = src->anti_gravity_enabled;
    dst->anti_gravity_throttle_delta = src->anti_gravity_throttle_delta;
    dst->anti_gravity_boost_milli = src->anti_gravity_boost_milli;
    dst->anti_gravity_decay_ms = src->anti_gravity_decay_ms;
}

bool fc_config_capture(fc_config_t *config)
{
    if (config == NULL) return false;

    fc_config_t candidate = {0};
    candidate.schema_version = FC_CONFIG_SCHEMA_VERSION;

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        if (!attitude_get_pid(axis, &candidate.pid[axis].kp,
                              &candidate.pid[axis].ki,
                              &candidate.pid[axis].kd,
                              &candidate.pid[axis].kff)) {
            return false;
        }
    }

    attitude_msp_tuning_config_t advanced;
    attitude_filter_config_t filters;
    if (!attitude_get_msp_tuning_config(&advanced) ||
        !attitude_get_filter_config(&filters)) {
        return false;
    }
    advanced_from_runtime(&candidate.advanced, &advanced);

    candidate.filters.gyro_lpf1_hz = filters.gyro_lpf1_hz;
    candidate.filters.gyro_lpf2_hz = filters.gyro_lpf2_hz;
    candidate.filters.dterm_lpf_hz = filters.dterm_lpf_hz;
    candidate.filters.dynamic_notch_q_x100 = filters.dynamic_notch_q_x100;
    candidate.filters.dynamic_notch_min_hz = filters.dynamic_notch_min_hz;
    candidate.filters.dynamic_notch_max_hz = filters.dynamic_notch_max_hz;

    attitude_get_rate_config(&candidate.rates);
    if (!fc_config_validate(&candidate)) return false;
    *config = candidate;
    return true;
}

bool fc_config_validate(const fc_config_t *config)
{
    if (config == NULL || config->schema_version != FC_CONFIG_SCHEMA_VERSION)
        return false;

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        const fc_config_pid_axis_t *pid = &config->pid[axis];
        if (!isfinite(pid->kp) || !isfinite(pid->ki) ||
            !isfinite(pid->kd) || !isfinite(pid->kff) ||
            pid->kp < 0.0f || pid->ki < 0.0f || pid->kd < 0.0f ||
            pid->kff < 0.0f || pid->kff > FC_PID_KFF_MAX) {
            return false;
        }
    }

    const fc_config_advanced_t *a = &config->advanced;
    const uint16_t ff_limit_max[3] = {
        (uint16_t)FC_ROLL_MAX_FF,
        (uint16_t)FC_PITCH_MAX_FF,
        (uint16_t)FC_YAW_MAX_FF
    };
    if ((a->iterm_relax_mask & 0xF8u) != 0u ||
        a->iterm_relax_rate_dhz < FC_PID_ITERM_RELAX_RATE_MIN_DHZ ||
        a->iterm_relax_rate_dhz > FC_PID_ITERM_RELAX_RATE_MAX_DHZ ||
        !fc_anti_gravity_config_valid(a->anti_gravity_throttle_delta,
                                      a->anti_gravity_boost_milli,
                                      a->anti_gravity_decay_ms)) {
        return false;
    }
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        if (a->ff_gain_milli[axis] > FC_PID_FF_GAIN_MAX_MILLI ||
            a->ff_limit[axis] == 0u ||
            a->ff_limit[axis] > ff_limit_max[axis]) {
            return false;
        }
    }

    const fc_config_filters_t *f = &config->filters;
    if (!fc_filter_config_valid(f->gyro_lpf1_hz, f->gyro_lpf2_hz,
                                f->dterm_lpf_hz, f->dynamic_notch_q_x100,
                                f->dynamic_notch_min_hz, f->dynamic_notch_max_hz)) {
        return false;
    }

    return fc_rate_config_values_valid(config->rates.base_rate_dps,
                                       config->rates.rc_rate,
                                       config->rates.expo,
                                       config->rates.super_rate,
                                       GYRO_FULL_SCALE_DPS);
}

bool fc_config_apply(const fc_config_t *config)
{
    if (!fc_config_validate(config)) return false;

    /*
     * All candidates are validated before the first mutation. Roll back from
     * a coherent pre-apply snapshot if a subsystem unexpectedly rejects an
     * already-validated candidate.
     */
    fc_config_t previous;
    if (!fc_config_capture(&previous)) return false;

    attitude_msp_tuning_config_t advanced;
    advanced_to_runtime(&advanced, &config->advanced);

    const attitude_filter_config_t filters = {
        .gyro_lpf1_hz = config->filters.gyro_lpf1_hz,
        .gyro_lpf2_hz = config->filters.gyro_lpf2_hz,
        .dterm_lpf_hz = config->filters.dterm_lpf_hz,
        .dynamic_notch_q_x100 = config->filters.dynamic_notch_q_x100,
        .dynamic_notch_min_hz = config->filters.dynamic_notch_min_hz,
        .dynamic_notch_max_hz = config->filters.dynamic_notch_max_hz
    };

    bool ok = true;
    for (uint8_t axis = 0u; axis < 3u && ok; ++axis) {
        const fc_config_pid_axis_t *p = &config->pid[axis];
        ok = attitude_set_pid(axis, p->kp, p->ki, p->kd, p->kff) == PID_STATUS_OK;
    }
    if (ok) ok = attitude_set_msp_tuning_config(&advanced);
    if (ok) ok = attitude_set_filter_config(&filters);
    if (ok) ok = attitude_set_rate_config(&config->rates);

    if (ok) return true;

    /* Defensive rollback; validated runtime setters should not fail here. */
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        const fc_config_pid_axis_t *p = &previous.pid[axis];
        (void)attitude_set_pid(axis, p->kp, p->ki, p->kd, p->kff);
    }
    advanced_to_runtime(&advanced, &previous.advanced);
    (void)attitude_set_msp_tuning_config(&advanced);
    const attitude_filter_config_t old_filters = {
        .gyro_lpf1_hz = previous.filters.gyro_lpf1_hz,
        .gyro_lpf2_hz = previous.filters.gyro_lpf2_hz,
        .dterm_lpf_hz = previous.filters.dterm_lpf_hz,
        .dynamic_notch_q_x100 = previous.filters.dynamic_notch_q_x100,
        .dynamic_notch_min_hz = previous.filters.dynamic_notch_min_hz,
        .dynamic_notch_max_hz = previous.filters.dynamic_notch_max_hz
    };
    (void)attitude_set_filter_config(&old_filters);
    (void)attitude_set_rate_config(&previous.rates);
    return false;
}
