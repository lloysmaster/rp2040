#include "control/dynamic_sdft.h"

#include <stddef.h>
#include <string.h>
#include <math.h>
#include "pico.h"
#include "pico/time.h"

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

/*
 * Fast Q2.30 multiply for the SDFT rotators. All table coefficients are
 * non-negative and below 1.0. Split both operands at bit 15 so the hot path
 * uses 32-bit multiplies instead of Cortex-M0+ software 64-bit multiplies.
 * The omitted low*low term is < 1 output LSB; the two independently
 * truncated cross terms add at most 2 LSB of error in Q16.16 state.
 */
static inline __attribute__((always_inline)) int32_t mul_q30_fast(
    int32_t value, int32_t coefficient)
{
    const int32_t value_hi = value >> 15;
    const int32_t value_lo = value & 0x7FFF;
    const int32_t coefficient_hi = coefficient >> 15;
    const int32_t coefficient_lo = coefficient & 0x7FFF;

    return value_hi * coefficient_hi +
           ((value_hi * coefficient_lo) >> 15) +
           ((value_lo * coefficient_hi) >> 15);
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
        const int32_t real_cos = mul_q30_fast(real_in, w->cos_q30);
        const int32_t imag_sin = mul_q30_fast(bin->imag, w->sin_q30);
        const int32_t imag_cos = mul_q30_fast(bin->imag, w->cos_q30);
        const int32_t real_sin = mul_q30_fast(real_in, w->sin_q30);

        bin->real = clamp_i64_to_i32((int64_t)real_cos + imag_sin);
        bin->imag = clamp_i64_to_i32((int64_t)imag_cos - real_sin);
    }

    if (++sdft->write_index >= DYN_SDFT_WINDOW) {
        sdft->write_index = 0u;
    }
    if (sdft->samples_seen < DYN_SDFT_WINDOW) {
        ++sdft->samples_seen;
    }
}

bool __not_in_flash_func(dyn_sdft_get_peak)(const dyn_sdft_axis_t *sdft, dyn_sdft_peak_t *peak,
                                             uint32_t *bin_scan_us,
                                             uint32_t *interpolation_us) {
    if (bin_scan_us != NULL) *bin_scan_us = 0u;
    if (interpolation_us != NULL) *interpolation_us = 0u;
    if (sdft == NULL || peak == NULL ||
        sdft->samples_seen < DYN_SDFT_WINDOW ||
        sdft->sample_rate_hz == 0u) {
        return false;
    }

    uint8_t best = 0u;
    uint64_t best_mag = 0u;
    uint64_t mags[DYN_SDFT_BIN_COUNT];
    uint32_t stage_start_us = (bin_scan_us != NULL) ? time_us_32() : 0u;

    for (uint8_t i = 0; i < DYN_SDFT_BIN_COUNT; ++i) {
        mags[i] = magnitude_squared(&sdft->bins[i]);
        if (mags[i] > best_mag) {
            best_mag = mags[i];
            best = i;
        }
    }
    if (bin_scan_us != NULL) *bin_scan_us = time_us_32() - stage_start_us;
    if (best_mag == 0u) return false;

    stage_start_us = (interpolation_us != NULL) ? time_us_32() : 0u;

    /*
     * Estimate the fractional-bin offset from the ratio of the adjacent
     * magnitudes. For a rectangular-window DFT, the SDFT peak follows a
     * Dirichlet lobe. The ratio of its two adjacent samples gives:
     *
     *   r = A(left) / A(right)
     *   tan(pi * fraction / N) = tan(pi / N) * (1-r) / (1+r)
     *
     * Since |pi*fraction/N| <= pi/(2N), atan(x) ~= x with negligible
     * error here (< 0.00008 bin at |fraction|=0.5 for N=72). This avoids
     * three logf calls and the bias of a parabola fitted to raw power.
     * Clamp the result to the nearest-bin interval.
     */
    int32_t fraction_q16 = 0;
    if (best > 0u && best + 1u < DYN_SDFT_BIN_COUNT &&
        mags[best - 1u] != 0u && mags[best + 1u] != 0u) {
        const float left_right_ratio =
            sqrtf((float)mags[best - 1u] / (float)mags[best + 1u]);
        const float fraction =
            1.0006351f * (1.0f - left_right_ratio) /
            (1.0f + left_right_ratio);
        float bounded_fraction = fraction;
        if (bounded_fraction > 0.5f) bounded_fraction = 0.5f;
        if (bounded_fraction < -0.5f) bounded_fraction = -0.5f;
        fraction_q16 = (int32_t)(bounded_fraction * 65536.0f +
                                 (bounded_fraction >= 0.0f ? 0.5f : -0.5f));
    }
    if (interpolation_us != NULL)
        *interpolation_us = time_us_32() - stage_start_us;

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
