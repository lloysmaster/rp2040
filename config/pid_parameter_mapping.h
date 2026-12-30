#ifndef CONFIG_PID_MAPPING_H
#define CONFIG_PID_MAPPING_H

#include <math.h>
#include <stdint.h>
#include "parameter_limits.h"

/*
 * MSPv1 has integer U8 fields. P/I are transmitted in direct logical units;
 * D is transmitted in thousandths (0.001 -> 1).
 *
 * Internal P/I retain quarter-step precision and D retains 0.001 precision.
 * MSP readback rounds to the nearest wire integer; values outside the U8
 * representable range saturate for display without modifying the PID value.
 */
static inline float fc_msp_pid_decode_pi_u8(uint8_t encoded)
{
    return (float)encoded;
}

static inline float fc_msp_pid_decode_d_u8(uint8_t encoded)
{
    return (float)encoded / FC_MSP_PID_D_SCALE;
}

static inline uint8_t fc_msp_pid_encode_pi_u8(float logical_value)
{
    if (!isfinite(logical_value) || logical_value <= 0.0f) return 0u;
    if (logical_value >= 255.0f) return 255u;
    return (uint8_t)(logical_value + 0.5f);
}

static inline uint8_t fc_msp_pid_encode_d_u8(float logical_value)
{
    if (!isfinite(logical_value) || logical_value <= 0.0f) return 0u;
    const float scaled = logical_value * FC_MSP_PID_D_SCALE;
    if (scaled >= 255.0f) return 255u;
    return (uint8_t)(scaled + 0.5f);
}

#endif
