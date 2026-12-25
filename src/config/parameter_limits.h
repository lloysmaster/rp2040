#ifndef CONFIG_PARAMETER_LIMITS_H
#define CONFIG_PARAMETER_LIMITS_H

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

/* Legacy MSP_SET_PID coefficients are unsigned bytes by protocol definition. */
#define FC_MSP_PID_COEFFICIENT_MIN             0u
#define FC_MSP_PID_COEFFICIENT_MAX           255u

#endif
