#ifndef MIXER_H
#define MIXER_H

#include <stdint.h>
#include "core/attitude.h"
#include "config/config.h"

enum {
    MIXER_SAT_ROLL_POS  = 1u << 0,
    MIXER_SAT_ROLL_NEG  = 1u << 1,
    MIXER_SAT_PITCH_POS = 1u << 2,
    MIXER_SAT_PITCH_NEG = 1u << 3,
    MIXER_SAT_YAW_POS   = 1u << 4,
    MIXER_SAT_YAW_NEG   = 1u << 5
};

typedef struct {
    int32_t motor[4];
    uint8_t saturation_mask;
} mixer_output_t;

void mixer_init(void);
void mixer_mix(const attitude_cmd_t *attitude, mixer_output_t *output);

#endif
