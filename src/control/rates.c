#include "rates.h"

#include <math.h>
#include <stddef.h>
#include "pico.h"
#include "config/config.h"
#include "config/parameter_limits.h"

/*
 * The curve is evaluated only when configuration changes. At runtime each
 * incoming RC channel is normalized with integer arithmetic and interpolated
 * in this shared table. Each axis has 129 points (0..1, step 1/128), using 1548 bytes of SRAM.
 */
#define RATE_TABLE_BITS 7u
#define RATE_TABLE_SIZE (1u << RATE_TABLE_BITS)
#define RATE_TABLE_SCALE (RATE_TABLE_SIZE * 65536u)

static rates_config_t active_config;
static int32_t rate_table[3][RATE_TABLE_SIZE + 1u];
static uint16_t cached_channel[3] = { UINT16_MAX, UINT16_MAX, UINT16_MAX };
static float cached_rate[3];

bool rates_config_is_valid(const rates_config_t *c)
{
    if (c == NULL ||
        !isfinite(c->base_rate_dps) ||
        !isfinite(c->rc_rate) ||
        !isfinite(c->expo) ||
        !isfinite(c->super_rate[0]) ||
        !isfinite(c->super_rate[1]) ||
        !isfinite(c->super_rate[2])) return false;

    if (c->base_rate_dps < FC_RATE_BASE_DPS_MIN ||
        c->base_rate_dps > FC_RATE_BASE_DPS_MAX ||
        c->rc_rate < FC_RATE_RC_MULTIPLIER_MIN ||
        c->rc_rate > FC_RATE_RC_MULTIPLIER_MAX ||
        c->expo < FC_RATE_EXPO_MIN || c->expo > FC_RATE_EXPO_MAX) return false;

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        if (c->super_rate[axis] < FC_RATE_SUPER_MIN ||
            c->super_rate[axis] > FC_RATE_SUPER_MAX)
            return false;
        const float max_dps = c->base_rate_dps * c->rc_rate /
                              (1.0f - c->super_rate[axis]);
        if (max_dps >= (FC_RATE_GYRO_HEADROOM_FRACTION * GYRO_FULL_SCALE_DPS)) return false;
    }
    return true;

}

static void rebuild_table(void)
{
    const float base_rad_s = active_config.base_rate_dps * 0.017453292519943295f;

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        for (uint32_t i = 0u; i <= RATE_TABLE_SIZE; ++i) {
            const float x = (float)i / (float)RATE_TABLE_SIZE;
            const float expo = x * (1.0f - active_config.expo +
                                    active_config.expo * x * x);
            const float denominator = 1.0f - x * active_config.super_rate[axis];
            const float rate = active_config.rc_rate * expo / denominator *
                               base_rad_s;
            rate_table[axis][i] = (int32_t)lrintf(rate * 65536.0f);
        }
    }

    for (uint8_t axis = 0u; axis < 3u; ++axis)
        cached_channel[axis] = UINT16_MAX;
}

void rates_init(float base_rate_dps, float rc_rate, float expo, float super_rate)
{
    const rates_config_t defaults = {
        .base_rate_dps = base_rate_dps,
        .rc_rate = rc_rate,
        .expo = expo,
        .super_rate = { super_rate, super_rate, super_rate }
    };

    /* Compile-time defaults are validated too; safe fallback is linear. */
    if (rates_config_is_valid(&defaults)) {
        active_config = defaults;
    } else {
        active_config = (rates_config_t){
            .base_rate_dps = 200.0f, .rc_rate = 1.0f, .expo = 0.0f,
            .super_rate = {0.0f, 0.0f, 0.0f}
        };
    }
    rebuild_table();
}

bool rates_set_config(const rates_config_t *config)
{
    if (!rates_config_is_valid(config)) return false;
    active_config = *config;
    rebuild_table();
    return true;
}

void rates_get_config(rates_config_t *config)
{
    if (config != NULL) *config = active_config;
}

float __not_in_flash_func(rates_get_axis)(uint8_t axis, uint16_t channel)
{
    if (axis >= 3u) return 0.0f;
    if (channel == cached_channel[axis]) return cached_rate[axis];

    if (channel < CRSF_CHANNEL_MIN) channel = CRSF_CHANNEL_MIN;
    if (channel > CRSF_CHANNEL_MAX) channel = CRSF_CHANNEL_MAX;

    const bool negative = channel < CRSF_CHANNEL_MID;
    const uint32_t offset = negative
        ? (uint32_t)(CRSF_CHANNEL_MID - channel)
        : (uint32_t)(channel - CRSF_CHANNEL_MID);
    const uint32_t span = negative
        ? (uint32_t)(CRSF_CHANNEL_MID - CRSF_CHANNEL_MIN)
        : (uint32_t)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MID);

    /* Position in the table, Q16.16; division happens only on RC updates. */
    const uint32_t position = (uint32_t)(((uint64_t)offset * RATE_TABLE_SCALE) / span);
    int32_t value;
    if (position >= RATE_TABLE_SCALE) {
        value = rate_table[axis][RATE_TABLE_SIZE];
    } else {
        const uint32_t index = position >> 16;
        const uint32_t fraction = position & 0xFFFFu;
        const int64_t difference = (int64_t)rate_table[axis][index + 1u] -
                                   (int64_t)rate_table[axis][index];
        value = rate_table[axis][index] +
                (int32_t)((difference * fraction) >> 16);
    }
    if (negative) value = -value;

    cached_channel[axis] = channel;
    cached_rate[axis] = (float)value * (1.0f / 65536.0f);
    return cached_rate[axis];
}
