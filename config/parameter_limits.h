#ifndef CONFIG_PARAMETER_LIMITS_H
#define CONFIG_PARAMETER_LIMITS_H

#include <math.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * Canonical logical limits for runtime-configurable flight parameters.
 *
 * Keep protocol encoding limits (MSP bytes/fields) separate from physical
 * controller limits. Change these definitions once; protocol handlers and
 * runtime setters must both use the same validation contract.
 *
 * These are engineering limits for this firmware, not claims that every
 * value is safe for every airframe. Flight testing remains necessary.
 */

/* Rates: logical units are degrees/second and normalized 0..1 fractions. */
#define FC_RATE_BASE_DPS_MIN                 1.0f
#define FC_RATE_BASE_DPS_MAX              2000.0f
#define FC_RATE_RC_MULTIPLIER_MIN             0.01f
#define FC_RATE_RC_MULTIPLIER_MAX             2.0f
#define FC_RATE_EXPO_MIN                      0.0f
#define FC_RATE_EXPO_MAX                      1.0f
#define FC_RATE_SUPER_MIN                     0.0f
#define FC_RATE_SUPER_MAX                     0.95f
#define FC_RATE_GYRO_HEADROOM_FRACTION        0.85f

/* Shared physical validator. Kept inline so the MSP host harness can compile
 * msp_usb.c without linking the flight-control rates implementation. */
static inline bool fc_rate_config_values_valid(float base_rate_dps,
                                                float rc_rate,
                                                float expo,
                                                const float super_rate[3],
                                                float gyro_full_scale_dps)
{
    if (super_rate == NULL ||
        !isfinite(base_rate_dps) || !isfinite(rc_rate) ||
        !isfinite(expo) || !isfinite(super_rate[0]) ||
        !isfinite(super_rate[1]) || !isfinite(super_rate[2]) ||
        !isfinite(gyro_full_scale_dps) || gyro_full_scale_dps <= 0.0f) {
        return false;
    }

    if (base_rate_dps < FC_RATE_BASE_DPS_MIN ||
        base_rate_dps > FC_RATE_BASE_DPS_MAX ||
        rc_rate < FC_RATE_RC_MULTIPLIER_MIN ||
        rc_rate > FC_RATE_RC_MULTIPLIER_MAX ||
        expo < FC_RATE_EXPO_MIN || expo > FC_RATE_EXPO_MAX) {
        return false;
    }

    for (unsigned axis = 0u; axis < 3u; ++axis) {
        if (super_rate[axis] < FC_RATE_SUPER_MIN ||
            super_rate[axis] > FC_RATE_SUPER_MAX) {
            return false;
        }
        const float max_dps = base_rate_dps * rc_rate /
                              (1.0f - super_rate[axis]);
        if (!isfinite(max_dps) ||
            max_dps >= FC_RATE_GYRO_HEADROOM_FRACTION * gyro_full_scale_dps) {
            return false;
        }
    }
    return true;
}

/* Betaflight MSPv1 RC_TUNING wire representation: percentages in U8. */
#define FC_MSP_RC_RATE_MIN                    1u
#define FC_MSP_RC_RATE_MAX                  200u
#define FC_MSP_RC_EXPO_MIN                    0u
#define FC_MSP_RC_EXPO_MAX                  100u
#define FC_MSP_RC_SUPER_MAX                  95u

/* RP2040 private MSPv2 PID tuning extension (schema v1). */
#define FC_PID_FF_GAIN_MAX_MILLI            5000u
#define FC_PID_ITERM_RELAX_RATE_MIN_DHZ        1u
#define FC_PID_ITERM_RELAX_RATE_MAX_DHZ     1000u

/* Runtime Anti-Gravity bounds; threshold is CRSF PWM delta, boost is milli. */
#define FC_ANTI_GRAVITY_ENABLED_DEFAULT       1u
#define FC_ANTI_GRAVITY_THROTTLE_DELTA_MIN    1u
#define FC_ANTI_GRAVITY_THROTTLE_DELTA_MAX  500u
#define FC_ANTI_GRAVITY_BOOST_MIN_MILLI    1000u
#define FC_ANTI_GRAVITY_BOOST_MAX_MILLI    5000u
#define FC_ANTI_GRAVITY_DECAY_MIN_MS         10u
#define FC_ANTI_GRAVITY_DECAY_MAX_MS       1000u

static inline bool fc_anti_gravity_config_valid(uint16_t throttle_delta,
                                                 uint16_t boost_milli,
                                                 uint16_t decay_ms)
{
    return throttle_delta >= FC_ANTI_GRAVITY_THROTTLE_DELTA_MIN &&
           throttle_delta <= FC_ANTI_GRAVITY_THROTTLE_DELTA_MAX &&
           boost_milli >= FC_ANTI_GRAVITY_BOOST_MIN_MILLI &&
           boost_milli <= FC_ANTI_GRAVITY_BOOST_MAX_MILLI &&
           decay_ms >= FC_ANTI_GRAVITY_DECAY_MIN_MS &&
           decay_ms <= FC_ANTI_GRAVITY_DECAY_MAX_MS;
}

/* Engineering PID limits shared by the CRSF setter and controller. */
#define FC_PID_KP_MAX                       250.0f
#define FC_PID_KI_MAX                       150.0f
#define FC_PID_KD_MAX                        90.0f
#define FC_PID_KFF_MAX                        5.0f

/* FF output caps are controller/axis-specific, not protocol maxima. */
#define FC_ROLL_MAX_FF                      200.0f
#define FC_PITCH_MAX_FF                     200.0f
#define FC_YAW_MAX_FF                       120.0f

/* Betaflight MSPv1 SET_PID mapping currently used by Core 0. This is
 * intentionally distinct from the CRSF engineering range for D. */
#define FC_MSP_PID_P_MAX                    FC_PID_KP_MAX
#define FC_MSP_PID_I_MAX                    FC_PID_KI_MAX
#define FC_MSP_PID_D_MAX                      1.0f

/* Legacy MSP_SET_PID coefficients are unsigned bytes by protocol definition. */
#define FC_MSP_PID_COEFFICIENT_MIN             0u
#define FC_MSP_PID_COEFFICIENT_MAX           255u

#endif
