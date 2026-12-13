#include "control/dynamic_sdft.h"

#include <stddef.h>
#include <string.h>
#include "pico/platform.h"

/* exp(-j * 2*pi*k/N), Q2.30, for N=72 and bins 4..16.
 * Constants are generated offline; no trigonometry is used at runtime.
 */
typedef struct {
    int32_t cos_q30;
    int32_t sin_q30;
} dyn_sdft_rotator_t;

/* Writable .data placement keeps the small coefficient table in SRAM too. */
static dyn_sdft_rotator_t rotator[DYN_SDFT_BIN_COUNT] = {
    { 1008987269,  367241333 }, /* bin 4  */
    {  973140576,  453782903 }, /* bin 5  */
    {  929887697,  536870912 }, /* bin 6  */
    {  879557810,  615873009 }, /* bin 7  */
    {  822533958,  690187940 }, /* bin 8  */
    {  759250125,  759250125 }, /* bin 9  */
    {  690187940,  822533958 }, /* bin 10 */
    {  615873009,  879557810 }, /* bin 11 */
    {  536870912,  929887697 }, /* bin 12 */
    {  453782903,  973140576 }, /* bin 13 */
    {  367241333, 1008987269 }, /* bin 14 */
    {  277904834, 1037154959 }, /* bin 15 */
    {  186453311, 1057429273 }  /* bin 16 */
};

static int32_t __not_in_flash_func(clamp_i64_to_i32)(int64_t value) {
    if (value > INT32_MAX) return INT32_MAX;
    if (value < INT32_MIN) return INT32_MIN;
    return (int32_t)value;
}

static uint64_t __not_in_flash_func(magnitude_squared)(const dyn_sdft_complex_t *value) {
    const int64_t real = value->real;
    const int64_t imag = value->imag;
    return (uint64_t)(real * real) + (uint64_t)(imag * imag);
}

void dyn_sdft_init(dyn_sdft_axis_t *sdft, uint32_t sample_rate_hz) {
    if (sdft == NULL) return;
    memset(sdft, 0, sizeof(*sdft));
    sdft->sample_rate_hz = sample_rate_hz;
}

void __not_in_flash_func(dyn_sdft_push)(dyn_sdft_axis_t *sdft, q16_16 sample) {
    if (sdft == NULL || sdft->sample_rate_hz == 0u) return;

    const uint16_t index = sdft->write_index;
    const int32_t outgoing = sdft->samples[index];
    const int64_t delta = (int64_t)sample - outgoing;
    sdft->samples[index] = sample;

    for (uint8_t i = 0; i < DYN_SDFT_BIN_COUNT; ++i) {
        dyn_sdft_complex_t *bin = &sdft->bins[i];
        const dyn_sdft_rotator_t *w = &rotator[i];

        /* Add the entering/leaving sample pair before complex rotation. */
        const int32_t real_in = clamp_i64_to_i32((int64_t)bin->real + delta);

        /* Split products before summing to keep intermediate values in range. */
        const int64_t real_part =
            (((int64_t)real_in * w->cos_q30) >> 30) +
            (((int64_t)bin->imag * w->sin_q30) >> 30);
        const int64_t imag_part =
            (((int64_t)bin->imag * w->cos_q30) >> 30) -
            (((int64_t)real_in * w->sin_q30) >> 30);

        bin->real = clamp_i64_to_i32(real_part);
        bin->imag = clamp_i64_to_i32(imag_part);
    }

    if (++sdft->write_index >= DYN_SDFT_WINDOW) {
        sdft->write_index = 0u;
    }
    if (sdft->samples_seen < DYN_SDFT_WINDOW) {
        ++sdft->samples_seen;
    }
}

bool __not_in_flash_func(dyn_sdft_get_peak)(const dyn_sdft_axis_t *sdft, dyn_sdft_peak_t *peak) {
    if (sdft == NULL || peak == NULL ||
        sdft->samples_seen < DYN_SDFT_WINDOW ||
        sdft->sample_rate_hz == 0u) {
        return false;
    }

    uint8_t best = 0u;
    uint64_t best_mag = 0u;
    uint64_t mags[DYN_SDFT_BIN_COUNT];

    for (uint8_t i = 0; i < DYN_SDFT_BIN_COUNT; ++i) {
        mags[i] = magnitude_squared(&sdft->bins[i]);
        if (mags[i] > best_mag) {
            best_mag = mags[i];
            best = i;
        }
    }

    if (best_mag == 0u) return false;

    /* Scale magnitudes before the parabolic division to bound its numerator. */
    int32_t fraction_q16 = 0;
    if (best > 0u && best + 1u < DYN_SDFT_BIN_COUNT) {
        uint64_t m0 = mags[best - 1u];
        uint64_t m1 = mags[best];
        uint64_t m2 = mags[best + 1u];
        while (m0 > 0x3FFFFFFFu || m1 > 0x3FFFFFFFu || m2 > 0x3FFFFFFFu) {
            m0 >>= 1;
            m1 >>= 1;
            m2 >>= 1;
        }

        const int64_t denominator = (int64_t)m0 - (int64_t)(2u * m1) + (int64_t)m2;
        if (denominator < 0) {
            const int64_t numerator = ((int64_t)m0 - (int64_t)m2) * 32768;
            int64_t fraction_q15 = numerator / denominator;
            if (fraction_q15 > 16384) fraction_q15 = 16384;
            if (fraction_q15 < -16384) fraction_q15 = -16384;
            fraction_q16 = (int32_t)(fraction_q15 * 2);
        }
    }

    const uint32_t bin_q16 =
        ((uint32_t)(DYN_SDFT_MIN_BIN + best) << 16) + (uint32_t)fraction_q16;
    peak->bin = (uint8_t)(DYN_SDFT_MIN_BIN + best);
    peak->fractional_bin_q16 = fraction_q16;
    peak->frequency_q16 =
        (uint32_t)(((uint64_t)bin_q16 * sdft->sample_rate_hz) /
                   (DYN_SDFT_WINDOW));
    peak->magnitude_squared = best_mag;
    return true;
}
