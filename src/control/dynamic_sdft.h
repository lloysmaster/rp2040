#ifndef DYNAMIC_SDFT_H
#define DYNAMIC_SDFT_H

#include <stdbool.h>
#include <stdint.h>
#include "math/fixed_point.h"

/*
 * Sliding DFT fixed-point module.
 *
 * Input: gyro samples in Q16.16, one sample per control-loop iteration.
 * Internal complex bins: Q16.16; rotators: Q2.30.
 *
 * The flight integration is guarded by DYNAMIC_NOTCH_ENABLED (configurable in config.h).
 * The caller owns one instance per gyro axis and supplies one sample per
 * control-loop iteration at the configured sample rate.
 */

#define DYN_SDFT_WINDOW       72u
#define DYN_SDFT_MIN_BIN       4u
#define DYN_SDFT_MAX_BIN      16u
#define DYN_SDFT_BIN_COUNT \
    (DYN_SDFT_MAX_BIN - DYN_SDFT_MIN_BIN + 1u)
#define DYN_SDFT_AXIS_COUNT   3u

typedef struct {
    int32_t real;
    int32_t imag;
} dyn_sdft_complex_t;

typedef struct {
    int32_t samples[DYN_SDFT_WINDOW];
    dyn_sdft_complex_t bins[DYN_SDFT_BIN_COUNT];
    uint32_t sample_rate_hz;
    uint16_t write_index;
    uint16_t samples_seen;
} dyn_sdft_axis_t;

typedef struct {
    uint8_t bin;
    int32_t fractional_bin_q16;
    uint32_t frequency_q16;
    uint64_t magnitude_squared;
} dyn_sdft_peak_t;

void dyn_sdft_init(dyn_sdft_axis_t *sdft, uint32_t sample_rate_hz);
void dyn_sdft_push(dyn_sdft_axis_t *sdft, q16_16 sample);
bool dyn_sdft_get_peak(const dyn_sdft_axis_t *sdft, dyn_sdft_peak_t *peak,
                       uint32_t *bin_scan_us, uint32_t *interpolation_us);

#endif
