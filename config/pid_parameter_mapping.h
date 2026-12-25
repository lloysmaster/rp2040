#ifndef CONFIG_PID_MAPPING_H
#define CONFIG_PID_MAPPING_H

#include <stdbool.h>
#include <math.h>
#include <stdint.h>

/*
 * Betaflight MSPv1 SET_PID / PID coefficients are U8 values.
 * These helpers isolate protocol quantization from controller storage.
 * The caller supplies the protocol-specific logical maximum (P, I or D).
 */
static inline float fc_msp_pid_decode_u8(uint8_t encoded, float logical_max)
{
    return ((float)encoded / 255.0f) * logical_max;
}

/* Round to nearest integer (half up); reject rather than silently clamp. */
static inline bool fc_msp_pid_encode_u8(float logical_value,
                                        float logical_max,
                                        uint8_t *encoded)
{
    if (encoded == NULL || !isfinite(logical_value) ||
        !isfinite(logical_max) || logical_max <= 0.0f ||
        logical_value < 0.0f || logical_value > logical_max) {
        return false;
    }

    const float scaled = (logical_value / logical_max) * 255.0f;
    const float rounded = floorf(scaled + 0.5f);
    if (!isfinite(rounded) || rounded < 0.0f || rounded > 255.0f) {
        return false;
    }
    *encoded = (uint8_t)rounded;
    return true;
}

#endif
