#include "diag/filter_diagnostic.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "config/config.h"

#if FILTER_DIAGNOSTIC_MODE
#include "control/dynamic_sdft.h"
#include "control/gyro_filter.h"
#include "control/rpm_filter.h"
#include "msp/msp_usb.h"
#include "hal/mpu/mpu.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"

#define DIAG_PI_F 3.14159265358979323846f
#define DIAG_TEST_SAMPLES 72u
#define DIAG_BENCH_ITERATIONS 4096u
#define DIAG_BENCH_PEAK_ITERATIONS 1024u
#define DIAG_SIGNAL_AMPLITUDE 5.0f

/* Keep the larger benchmark workspaces out of the small Core 0 stack. */
static dyn_sdft_axis_t diag_sdft_bench_axes[DYN_SDFT_AXIS_COUNT];
static q16_16 diag_sdft_bench_samples[DIAG_TEST_SAMPLES];
static dyn_sdft_axis_t diag_combined_sdft[3];
static pt1_t diag_combined_pt1[3];
static biquad_t diag_combined_static_notch[3];
static biquad_t diag_combined_lowpass[3];
static rpm_filter_t diag_combined_rpm;
static q16_16 diag_combined_samples[DIAG_TEST_SAMPLES];

static void diag_printf(const char *format, ...)
{
    char line[192];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (length > 0) {
        line[sizeof(line) - 1u] = '\0';
        (void)msp_usb_diag_write(line);
    }
}

static q16_16 diag_sine_q16(float frequency_hz, uint32_t sample)
{
    const float phase = (2.0f * DIAG_PI_F * frequency_hz *
                         (float)sample) / (float)LOOP_FREQ_HZ;
    return (q16_16)lrintf(sinf(phase) * DIAG_SIGNAL_AMPLITUDE * 65536.0f);
}

/* Diagnostic-only peak estimator variants. The first reproduces the current
 * linear-magnitude-squared parabola; the second fits log(magnitude squared).
 * Neither changes the flight-control SDFT API or its runtime cost.
 */
static bool diag_sdft_estimate(const dyn_sdft_axis_t *sdft,
                               bool logarithmic,
                               float *frequency_hz)
{
    if (sdft == NULL || frequency_hz == NULL ||
        sdft->samples_seen < DYN_SDFT_WINDOW ||
        sdft->sample_rate_hz == 0u) {
        return false;
    }

    /* Use the production API verbatim for the baseline measurement. */
    if (!logarithmic) {
        dyn_sdft_peak_t peak;
        if (!dyn_sdft_get_peak(sdft, &peak)) return false;
        *frequency_hz = (float)peak.frequency_q16 / 65536.0f;
        return true;
    }

    uint8_t best = 0u;
    uint64_t best_mag = 0u;
    uint64_t mags[DYN_SDFT_BIN_COUNT];
    for (uint8_t i = 0; i < DYN_SDFT_BIN_COUNT; ++i) {
        const int64_t real = sdft->bins[i].real;
        const int64_t imag = sdft->bins[i].imag;
        mags[i] = (uint64_t)(real * real) + (uint64_t)(imag * imag);
        if (mags[i] > best_mag) {
            best_mag = mags[i];
            best = i;
        }
    }
    if (best_mag == 0u) return false;

    float offset = 0.0f;
    if (best > 0u && best + 1u < DYN_SDFT_BIN_COUNT) {
        float y0 = (float)mags[best - 1u];
        float y1 = (float)mags[best];
        float y2 = (float)mags[best + 1u];
        if (logarithmic) {
            /* A unit floor prevents logf(0); common scaling cancels out. */
            y0 = logf(y0 > 0.0f ? y0 : 1.0f);
            y1 = logf(y1 > 0.0f ? y1 : 1.0f);
            y2 = logf(y2 > 0.0f ? y2 : 1.0f);
        }
        const float denominator = y0 - 2.0f * y1 + y2;
        if (denominator < -1.0e-12f) {
            offset = 0.5f * (y0 - y2) / denominator;
            if (offset > 0.5f) offset = 0.5f;
            if (offset < -0.5f) offset = -0.5f;
        }
    }

    const float bin = (float)(DYN_SDFT_MIN_BIN + best) + offset;
    *frequency_hz = bin * (float)sdft->sample_rate_hz /
                    (float)DYN_SDFT_WINDOW;
    return true;
}

typedef struct {
    double sum_abs;
    double sum_sq;
    float max_abs;
    float worst_target;
    float worst_estimate;
    uint32_t count;
} diag_error_stats_t;

static void diag_error_add(diag_error_stats_t *stats,
                           float target_hz, float estimate_hz)
{
    const float error = fabsf(estimate_hz - target_hz);
    stats->sum_abs += error;
    stats->sum_sq += (double)error * (double)error;
    if (error > stats->max_abs) {
        stats->max_abs = error;
        stats->worst_target = target_hz;
        stats->worst_estimate = estimate_hz;
    }
    ++stats->count;
}

static void diag_test_dense_sweep(void)
{
    diag_error_stats_t linear = {0};
    diag_error_stats_t logarithmic = {0};

    for (uint32_t target_x10 = 1100u; target_x10 <= 4500u; target_x10 += 50u) {
        const float target_hz = (float)target_x10 / 10.0f;
        dyn_sdft_axis_t sdft;
        dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
        for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 4u; ++n) {
            dyn_sdft_push(&sdft, diag_sine_q16(target_hz, n));
        }

        float estimate = 0.0f;
        if (diag_sdft_estimate(&sdft, false, &estimate))
            diag_error_add(&linear, target_hz, estimate);
        if (diag_sdft_estimate(&sdft, true, &estimate))
            diag_error_add(&logarithmic, target_hz, estimate);
    }

    const double linear_rms = linear.count
        ? sqrt(linear.sum_sq / (double)linear.count) : 0.0;
    const double log_rms = logarithmic.count
        ? sqrt(logarithmic.sum_sq / (double)logarithmic.count) : 0.0;

    diag_printf("Dense sweep 110..450 Hz / 5 Hz (%lu tones):\r\n",
                (unsigned long)linear.count);
    diag_printf("  Linear mag^2: MAE=%.3f Hz RMS=%.3f Hz max=%.3f Hz at %.1f -> %.2f Hz\r\n",
                linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
                (float)linear_rms, linear.max_abs,
                linear.worst_target, linear.worst_estimate);
    diag_printf("  Log mag^2:    MAE=%.3f Hz RMS=%.3f Hz max=%.3f Hz at %.1f -> %.2f Hz\r\n",
                logarithmic.count ? (float)(logarithmic.sum_abs / logarithmic.count) : 0.0f,
                (float)log_rms, logarithmic.max_abs,
                logarithmic.worst_target, logarithmic.worst_estimate);
}

static uint32_t diag_noise_state = 0x6D2B79F5u;

static float diag_noise_uniform(void)
{
    diag_noise_state ^= diag_noise_state << 13;
    diag_noise_state ^= diag_noise_state >> 17;
    diag_noise_state ^= diag_noise_state << 5;
    return ((float)(diag_noise_state & 0x00FFFFFFu) / 8388607.5f) - 1.0f;
}

static void diag_test_noise(float snr_db)
{
    const float signal_rms = DIAG_SIGNAL_AMPLITUDE * 0.70710678f;
    const float noise_peak = signal_rms /
        powf(10.0f, snr_db / 20.0f) * 1.7320508f;
    dyn_sdft_axis_t sdft;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);

    for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 8u; ++n) {
        const float signal = sinf((2.0f * DIAG_PI_F * 250.0f *
                                   (float)n) / (float)LOOP_FREQ_HZ) *
                             DIAG_SIGNAL_AMPLITUDE;
        const float noisy = signal + diag_noise_uniform() * noise_peak;
        const q16_16 sample = (q16_16)lrintf(noisy * 65536.0f);
        dyn_sdft_push(&sdft, sample);
    }

    float linear_hz = 0.0f;
    float log_hz = 0.0f;
    const bool have_linear = diag_sdft_estimate(&sdft, false, &linear_hz);
    const bool have_log = diag_sdft_estimate(&sdft, true, &log_hz);
    diag_printf("Noise test 250 Hz, SNR=%2.0f dB: linear=%7.2f Hz (%+.2f), log=%7.2f Hz (%+.2f)\r\n",
                snr_db,
                have_linear ? linear_hz : 0.0f,
                have_linear ? linear_hz - 250.0f : 0.0f,
                have_log ? log_hz : 0.0f,
                have_log ? log_hz - 250.0f : 0.0f);
}

static void diag_test_chirp(void)
{
    const uint32_t total_samples = 4096u;
    const float start_hz = 170.0f;
    const float end_hz = 360.0f;
    const float duration_s = (float)total_samples / (float)LOOP_FREQ_HZ;
    const float slope_hz_s = (end_hz - start_hz) / duration_s;
    const float window_center_s =
        ((float)DYN_SDFT_WINDOW - 1.0f) * 0.5f / (float)LOOP_FREQ_HZ;
    dyn_sdft_axis_t sdft;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);

    float phase = 0.0f;
    diag_error_stats_t linear = {0};
    diag_error_stats_t logarithmic = {0};

    for (uint32_t n = 0; n < total_samples; ++n) {
        const float instantaneous_hz = start_hz +
            slope_hz_s * (float)n / (float)LOOP_FREQ_HZ;
        const q16_16 sample = (q16_16)lrintf(
            sinf(phase) * DIAG_SIGNAL_AMPLITUDE * 65536.0f);
        phase += 2.0f * DIAG_PI_F * instantaneous_hz /
                 (float)LOOP_FREQ_HZ;
        if (phase >= 2.0f * DIAG_PI_F) phase -= 2.0f * DIAG_PI_F;
        dyn_sdft_push(&sdft, sample);

        if (n >= DYN_SDFT_WINDOW - 1u && (n & 3u) == 0u) {
            /* Compare against the chirp frequency at the center of the
             * current 72-sample window, not its newest sample. */
            const float target_hz = instantaneous_hz -
                                    slope_hz_s * window_center_s;
            float estimate = 0.0f;
            if (diag_sdft_estimate(&sdft, false, &estimate))
                diag_error_add(&linear, target_hz, estimate);
            if (diag_sdft_estimate(&sdft, true, &estimate))
                diag_error_add(&logarithmic, target_hz, estimate);
        }
    }

    diag_printf("Chirp 170->360 Hz: linear MAE=%.2f max=%.2f Hz; log MAE=%.2f max=%.2f Hz (%lu scans)\r\n",
                linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
                linear.max_abs,
                logarithmic.count ? (float)(logarithmic.sum_abs / logarithmic.count) : 0.0f,
                logarithmic.max_abs,
                (unsigned long)linear.count);
}


/* Ideal rectangular-window DFT response for a pure sinusoid. This is a
 * diagnostic-only three-bin model fit; it does not alter production code. */
static float diag_dirichlet_magnitude(float offset_bins)
{
    const float x = offset_bins;
    if (fabsf(x) < 1.0e-6f) return (float)DYN_SDFT_WINDOW;
    const float numerator = sinf(DIAG_PI_F * x);
    const float denominator = sinf(DIAG_PI_F * x / (float)DYN_SDFT_WINDOW);
    if (fabsf(denominator) < 1.0e-7f) return (float)DYN_SDFT_WINDOW;
    return fabsf(numerator / denominator);
}

static bool diag_sdft_estimate_model(const dyn_sdft_axis_t *sdft,
                                     float *frequency_hz)
{
    if (sdft == NULL || frequency_hz == NULL ||
        sdft->samples_seen < DYN_SDFT_WINDOW ||
        sdft->sample_rate_hz == 0u) return false;

    uint8_t best = 0u;
    uint64_t best_mag = 0u;
    float amplitudes[DYN_SDFT_BIN_COUNT];
    for (uint8_t i = 0; i < DYN_SDFT_BIN_COUNT; ++i) {
        const int64_t re = sdft->bins[i].real;
        const int64_t im = sdft->bins[i].imag;
        const uint64_t mag = (uint64_t)(re * re) + (uint64_t)(im * im);
        amplitudes[i] = sqrtf((float)mag);
        if (mag > best_mag) { best_mag = mag; best = i; }
    }
    if (best_mag == 0u) return false;

    float offset = 0.0f;
    if (best > 0u && best + 1u < DYN_SDFT_BIN_COUNT) {
        const float observed[3] = {
            amplitudes[best - 1u] / amplitudes[best],
            1.0f,
            amplitudes[best + 1u] / amplitudes[best]
        };
        float best_error = 1.0e30f;
        /* Fine deterministic search over the physically valid half-bin. */
        for (int step = -100; step <= 100; ++step) {
            const float candidate = (float)step * 0.005f;
            const float center = diag_dirichlet_magnitude(candidate);
            const float predicted[3] = {
                diag_dirichlet_magnitude(candidate + 1.0f) / center,
                1.0f,
                diag_dirichlet_magnitude(candidate - 1.0f) / center
            };
            float error = 0.0f;
            for (uint8_t j = 0; j < 3u; ++j) {
                const float delta = observed[j] - predicted[j];
                error += delta * delta;
            }
            if (error < best_error) {
                best_error = error;
                offset = candidate;
            }
        }
    }
    const float bin = (float)(DYN_SDFT_MIN_BIN + best) + offset;
    *frequency_hz = bin * (float)sdft->sample_rate_hz /
                    (float)DYN_SDFT_WINDOW;
    return true;
}

static void diag_test_edge_sweep(void)
{
    diag_error_stats_t lower = {0};
    diag_error_stats_t upper = {0};
    for (uint32_t hz_x10 = 950u; hz_x10 <= 1600u; hz_x10 += 25u) {
        const float target = (float)hz_x10 / 10.0f;
        dyn_sdft_axis_t sdft;
        dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
        for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 4u; ++n)
            dyn_sdft_push(&sdft, diag_sine_q16(target, n));
        float estimate = 0.0f;
        if (diag_sdft_estimate(&sdft, false, &estimate))
            diag_error_add(&lower, target, estimate);
    }
    for (uint32_t hz_x10 = 3900u; hz_x10 <= 4750u; hz_x10 += 25u) {
        const float target = (float)hz_x10 / 10.0f;
        dyn_sdft_axis_t sdft;
        dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
        for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 4u; ++n)
            dyn_sdft_push(&sdft, diag_sine_q16(target, n));
        float estimate = 0.0f;
        if (diag_sdft_estimate(&sdft, false, &estimate))
            diag_error_add(&upper, target, estimate);
    }
    diag_printf("Edge sweep 95..160 Hz: MAE=%.2f max=%.2f Hz (%lu tones); 390..475 Hz: MAE=%.2f max=%.2f Hz (%lu tones)\r\n",
        lower.count ? (float)(lower.sum_abs / lower.count) : 0.0f,
        lower.max_abs, (unsigned long)lower.count,
        upper.count ? (float)(upper.sum_abs / upper.count) : 0.0f,
        upper.max_abs, (unsigned long)upper.count);
}

static void diag_test_two_tones(float f1, float a1, float f2, float a2)
{
    dyn_sdft_axis_t sdft;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
    for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 8u; ++n) {
        const float phase1 = 2.0f * DIAG_PI_F * f1 * (float)n / (float)LOOP_FREQ_HZ;
        const float phase2 = 2.0f * DIAG_PI_F * f2 * (float)n / (float)LOOP_FREQ_HZ;
        const float value = a1 * sinf(phase1) + a2 * sinf(phase2);
        dyn_sdft_push(&sdft, (q16_16)lrintf(value * 65536.0f));
    }
    float linear = 0.0f, logarithmic = 0.0f, model = 0.0f;
    const bool ok_l = diag_sdft_estimate(&sdft, false, &linear);
    const bool ok_g = diag_sdft_estimate(&sdft, true, &logarithmic);
    const bool ok_m = diag_sdft_estimate_model(&sdft, &model);
    diag_printf("Two tones %.1f Hz x %.1f + %.1f Hz x %.1f (dominant %.1f): linear %.2f, log %.2f, model %.2f Hz\r\n",
        f1, a1, f2, a2, (a1 >= a2) ? f1 : f2,
        ok_l ? linear : 0.0f, ok_g ? logarithmic : 0.0f,
        ok_m ? model : 0.0f);
}

static void diag_test_noise_sweep(void)
{
    const float target = 263.7f;
    const float snr_values[] = {20.0f, 10.0f, 0.0f};
    for (uint8_t s = 0; s < 3u; ++s) {
        diag_error_stats_t linear = {0}, logarithmic = {0}, model = {0};
        const float noise_peak = (DIAG_SIGNAL_AMPLITUDE * 0.70710678f) /
            powf(10.0f, snr_values[s] / 20.0f) * 1.7320508f;
        for (uint32_t trial = 0; trial < 8u; ++trial) {
            dyn_sdft_axis_t sdft;
            dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
            diag_noise_state = 0x6D2B79F5u ^ (0x9E3779B9u * (trial + 1u));
            for (uint32_t n = 0; n < DYN_SDFT_WINDOW * 8u; ++n) {
                const float phase = 2.0f * DIAG_PI_F * target *
                                    (float)n / (float)LOOP_FREQ_HZ;
                const float value = DIAG_SIGNAL_AMPLITUDE * sinf(phase) +
                                    diag_noise_uniform() * noise_peak;
                dyn_sdft_push(&sdft, (q16_16)lrintf(value * 65536.0f));
            }
            float estimate = 0.0f;
            if (diag_sdft_estimate(&sdft, false, &estimate))
                diag_error_add(&linear, target, estimate);
            if (diag_sdft_estimate(&sdft, true, &estimate))
                diag_error_add(&logarithmic, target, estimate);
            if (diag_sdft_estimate_model(&sdft, &estimate))
                diag_error_add(&model, target, estimate);
        }
        diag_printf("Noise sweep %.0f dB, 8 trials @ %.1f Hz: MAE linear %.2f, log %.2f, model %.2f Hz\r\n",
            snr_values[s], target,
            linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
            logarithmic.count ? (float)(logarithmic.sum_abs / logarithmic.count) : 0.0f,
            model.count ? (float)(model.sum_abs / model.count) : 0.0f);
    }
}

static void diag_test_accelerating_chirp(void)
{
    const uint32_t total = 4096u;
    const float start_hz = 150.0f;
    const float end_hz = 390.0f;
    const float duration = (float)total / (float)LOOP_FREQ_HZ;
    const float slope = (end_hz - start_hz) / duration;
    const float center_s = ((float)DYN_SDFT_WINDOW - 1.0f) * 0.5f /
                           (float)LOOP_FREQ_HZ;
    dyn_sdft_axis_t sdft;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
    float phase = 0.0f;
    diag_error_stats_t linear = {0}, logarithmic = {0}, model = {0};
    for (uint32_t n = 0; n < total; ++n) {
        const float t = (float)n / (float)LOOP_FREQ_HZ;
        const float frequency = start_hz + slope * t +
                                12.0f * t * t;
        const q16_16 sample = (q16_16)lrintf(
            DIAG_SIGNAL_AMPLITUDE * sinf(phase) * 65536.0f);
        phase += 2.0f * DIAG_PI_F * frequency / (float)LOOP_FREQ_HZ;
        if (phase >= 2.0f * DIAG_PI_F) phase -= 2.0f * DIAG_PI_F;
        dyn_sdft_push(&sdft, sample);
        if (n >= DYN_SDFT_WINDOW - 1u && (n & 3u) == 0u) {
            const float tc = t - center_s;
            const float target = start_hz + slope * tc + 12.0f * tc * tc;
            float estimate = 0.0f;
            if (diag_sdft_estimate(&sdft, false, &estimate))
                diag_error_add(&linear, target, estimate);
            if (diag_sdft_estimate(&sdft, true, &estimate))
                diag_error_add(&logarithmic, target, estimate);
            if (diag_sdft_estimate_model(&sdft, &estimate))
                diag_error_add(&model, target, estimate);
        }
    }
    diag_printf("Accelerating chirp 150->~%.0f Hz: MAE linear %.2f, log %.2f, model %.2f Hz\r\n",
        end_hz + 12.0f * duration * duration,
        linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
        logarithmic.count ? (float)(logarithmic.sum_abs / logarithmic.count) : 0.0f,
        model.count ? (float)(model.sum_abs / model.count) : 0.0f);
}

static void diag_test_step_latency(void)
{
    const uint32_t step_sample = 1024u;
    const float before_hz = 200.0f, after_hz = 320.0f;
    dyn_sdft_axis_t sdft;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);
    float phase = 0.0f;
    uint32_t first_stable = 0u;
    bool reached_stable = false;
    uint8_t stable_scans = 0u;
    float last_estimate = 0.0f;
    for (uint32_t n = 0; n < step_sample + 512u; ++n) {
        const float frequency = (n < step_sample) ? before_hz : after_hz;
        dyn_sdft_push(&sdft, (q16_16)lrintf(
            DIAG_SIGNAL_AMPLITUDE * sinf(phase) * 65536.0f));
        phase += 2.0f * DIAG_PI_F * frequency / (float)LOOP_FREQ_HZ;
        if (phase >= 2.0f * DIAG_PI_F) phase -= 2.0f * DIAG_PI_F;
        if (n >= step_sample && (n & 3u) == 0u) {
            dyn_sdft_peak_t peak;
            if (dyn_sdft_get_peak(&sdft, &peak)) {
                last_estimate = (float)peak.frequency_q16 / 65536.0f;
                if (fabsf(last_estimate - after_hz) <= 5.0f) {
                    if (++stable_scans >= 5u) {
                        first_stable = n - step_sample;
                        reached_stable = true;
                        break;
                    }
                } else {
                    stable_scans = 0u;
                }
            }
        }
    }
    diag_printf("Step response 200->320 Hz: %s, delay %lu samples (%.2f ms), last %.2f Hz\r\n",
        reached_stable ? "settled (5 scans within +/-5 Hz)" : "NOT settled",
        (unsigned long)first_stable,
        (float)first_stable * 1000.0f / (float)LOOP_FREQ_HZ,
        last_estimate);
}

static void diag_benchmark_sdft(void)
{
    for (uint8_t axis = 0; axis < DYN_SDFT_AXIS_COUNT; ++axis) {
        dyn_sdft_init(&diag_sdft_bench_axes[axis], LOOP_FREQ_HZ);
    }
    for (uint32_t n = 0; n < DIAG_TEST_SAMPLES; ++n) {
        diag_sdft_bench_samples[n] = diag_sine_q16(250.0f, n);
    }

    uint32_t start = time_us_32();
    for (uint32_t n = 0; n < DIAG_BENCH_ITERATIONS; ++n) {
        dyn_sdft_push(&diag_sdft_bench_axes[0], diag_sdft_bench_samples[n % DIAG_TEST_SAMPLES]);
    }
    uint32_t elapsed = time_us_32() - start;
    diag_printf("SDFT push 1 axis: %lu us total, %.3f us/sample\r\n",
                (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_ITERATIONS);

    start = time_us_32();
    for (uint32_t n = 0; n < DIAG_BENCH_ITERATIONS; ++n) {
        const q16_16 sample = diag_sdft_bench_samples[n % DIAG_TEST_SAMPLES];
        dyn_sdft_push(&diag_sdft_bench_axes[0], sample);
        dyn_sdft_push(&diag_sdft_bench_axes[1], sample);
        dyn_sdft_push(&diag_sdft_bench_axes[2], sample);
    }
    elapsed = time_us_32() - start;
    diag_printf("SDFT push 3 axes: %lu us total, %.3f us/control-sample (3 axes)\r\n",
                (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_ITERATIONS);

    start = time_us_32();
    volatile uint32_t peak_sink = 0u;
    for (uint32_t n = 0; n < DIAG_BENCH_PEAK_ITERATIONS; ++n) {
        dyn_sdft_peak_t peak;
        if (dyn_sdft_get_peak(&diag_sdft_bench_axes[0], &peak)) {
            peak_sink ^= peak.frequency_q16;
        }
    }
    elapsed = time_us_32() - start;
    diag_printf("SDFT peak scan: %lu us total, %.3f us/call (sink=%lu)\r\n",
                (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_PEAK_ITERATIONS,
                (unsigned long)peak_sink);
}

static void diag_measure_notch_attenuation(void)
{
    biquad_t notch;
    biquad_reset(&notch);
    biquad_set_notch(&notch, 250.0f, 5.0f, (float)LOOP_FREQ_HZ);

    double input_sq = 0.0;
    double output_sq = 0.0;
    const uint32_t total = 2048u;
    for (uint32_t n = 0; n < total; ++n) {
        const q16_16 input = diag_sine_q16(250.0f, n);
        const q16_16 output = biquad_apply(&notch, input);
        if (n >= 512u) {
            const double in_f = (double)input / 65536.0;
            const double out_f = (double)output / 65536.0;
            input_sq += in_f * in_f;
            output_sq += out_f * out_f;
        }
    }

    const double ratio = (input_sq > 0.0)
        ? sqrt(output_sq / input_sq) : 0.0;
    diag_printf("Biquad notch 250 Hz Q=5: residual %.4f (%.1f dB)\r\n",
                ratio, (ratio > 0.0) ? 20.0 * log10(ratio) : -120.0);
}

static void diag_benchmark_gyro_filters(void)
{
    pt1_t pt1[3];
    biquad_t static_notch[3];
    biquad_t lowpass[3];
    for (uint8_t axis = 0; axis < 3u; ++axis) {
        pt1_init(&pt1[axis], GYRO_PT1_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
        biquad_reset(&static_notch[axis]);
        biquad_set_notch(&static_notch[axis], 250.0f, 5.0f,
                         (float)LOOP_FREQ_HZ);
        biquad_reset(&lowpass[axis]);
        biquad_set_lowpass(&lowpass[axis], GYRO_LPF2_CUTOFF_HZ,
                           (float)LOOP_FREQ_HZ);
    }

    const q16_16 input = (q16_16)(2.0f * 65536.0f);
    uint32_t start = time_us_32();
    volatile q16_16 sink = 0;
    for (uint32_t n = 0; n < DIAG_BENCH_ITERATIONS; ++n) {
        for (uint8_t axis = 0; axis < 3u; ++axis) {
            q16_16 value = biquad_apply(&static_notch[axis], input);
            value = pt1_apply(&pt1[axis], value);
            value = biquad_apply(&lowpass[axis], value);
            sink ^= value;
        }
    }
    const uint32_t elapsed = time_us_32() - start;
    diag_printf("Static notch + PT1 + biquad LPF (3 axes): %lu us, %.3f us/control-sample (sink=%ld)\r\n",
                (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_ITERATIONS,
                (long)sink);
}

static void diag_benchmark_notch_retune(void)
{
    biquad_t notch;
    biquad_reset(&notch);
    uint32_t start = time_us_32();
    for (uint32_t n = 0; n < DIAG_BENCH_PEAK_ITERATIONS; ++n) {
        const float center_hz = 180.0f + (float)(n % 500u) * 0.25f;
        biquad_set_notch(&notch, center_hz, 5.0f, (float)LOOP_FREQ_HZ);
    }
    const uint32_t elapsed = time_us_32() - start;
    diag_printf("Biquad notch coefficient retune: %lu us total, %.3f us/update\r\n",
                (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_PEAK_ITERATIONS);
}

static void diag_benchmark_combined_filter_path(void)
{
#if DSHOT_BIDIRECTIONAL
    for (uint8_t axis = 0; axis < 3u; ++axis) {
        dyn_sdft_init(&diag_combined_sdft[axis], LOOP_FREQ_HZ);
        pt1_init(&diag_combined_pt1[axis], GYRO_PT1_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
        biquad_reset(&diag_combined_static_notch[axis]);
        biquad_set_notch(&diag_combined_static_notch[axis], 250.0f, 5.0f, (float)LOOP_FREQ_HZ);
        biquad_reset(&diag_combined_lowpass[axis]);
        biquad_set_lowpass(&diag_combined_lowpass[axis], GYRO_LPF2_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
    }

    rpm_filter_init(&diag_combined_rpm, (float)LOOP_FREQ_HZ, RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&diag_combined_rpm, 0u, RPM_FILTER_Q_H1);
    rpm_filter_set_harmonic_q(&diag_combined_rpm, 1u, RPM_FILTER_Q_H2);
    rpm_filter_set_harmonic_q(&diag_combined_rpm, 2u, RPM_FILTER_Q_H3);
    for (uint8_t motor = 0; motor < RPM_FILTER_MOTORS; ++motor) {
        rpm_filter_set_motor_hz(&diag_combined_rpm, motor, 105.0f + 7.0f * motor);
    }
    for (uint8_t i = 0; i < RPM_FILTER_MOTORS * RPM_FILTER_HARMONICS; ++i) {
        rpm_filter_update(&diag_combined_rpm);
    }

    for (uint32_t n = 0; n < DIAG_TEST_SAMPLES; ++n) {
        diag_combined_samples[n] = diag_sine_q16(250.0f, n);
    }

    volatile q16_16 sink = 0;
    uint32_t total_us = 0u;
    uint32_t max_block_us = 0u;
    const uint32_t block_size = 64u;
    for (uint32_t block = 0; block < DIAG_BENCH_ITERATIONS / block_size; ++block) {
        const uint32_t start = time_us_32();
        for (uint32_t i = 0; i < block_size; ++i) {
            const uint32_t n = block * block_size + i;
            const q16_16 sample = diag_combined_samples[n % DIAG_TEST_SAMPLES];
            for (uint8_t axis = 0; axis < 3u; ++axis) {
                dyn_sdft_push(&diag_combined_sdft[axis], sample);
                if ((n & 3u) == 0u) {
                    dyn_sdft_peak_t peak;
                    if (dyn_sdft_get_peak(&diag_combined_sdft[axis], &peak)) {
                        sink ^= (q16_16)peak.frequency_q16;
                    }
                }
            }
            rpm_filter_update(&diag_combined_rpm);
            for (uint8_t axis = 0; axis < 3u; ++axis) {
                q16_16 value = rpm_filter_apply(&diag_combined_rpm, axis, sample);
                value = biquad_apply(&diag_combined_static_notch[axis], value);
                value = pt1_apply(&diag_combined_pt1[axis], value);
                value = biquad_apply(&diag_combined_lowpass[axis], value);
                sink ^= value;
            }
        }
        const uint32_t block_us = time_us_32() - start;
        total_us += block_us;
        if (block_us > max_block_us) max_block_us = block_us;
    }

    const float average_us = (float)total_us / (float)DIAG_BENCH_ITERATIONS;
    const float budget_pct = average_us * 100.0f / (float)TARGET_LOOP_US;
    const float max_block_average_us = (float)max_block_us / (float)block_size;
    diag_printf("Combined SDFT(3 axes) + RPM + one extra notch + PT1 + LPF: %.3f us/sample avg, %.3f us/sample worst 64-sample block\r\n",
                average_us, max_block_average_us);
    diag_printf("Estimated filter-only budget: %.2f%% of %u us (sink=%ld)\r\n",
                budget_pct, (unsigned)TARGET_LOOP_US, (long)sink);
#else
    diag_printf("Combined path: skipped (requires bidirectional DShot/RPM filter)\r\n");
#endif
}

static void diag_benchmark_rpm_filter(void)
{
#if DSHOT_BIDIRECTIONAL
    rpm_filter_t filter;
    rpm_filter_init(&filter, (float)LOOP_FREQ_HZ,
                    RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&filter, 0u, RPM_FILTER_Q_H1);
    rpm_filter_set_harmonic_q(&filter, 1u, RPM_FILTER_Q_H2);
    rpm_filter_set_harmonic_q(&filter, 2u, RPM_FILTER_Q_H3);
    for (uint8_t motor = 0; motor < RPM_FILTER_MOTORS; ++motor) {
        rpm_filter_set_motor_hz(&filter, motor, 105.0f + 7.0f * motor);
    }

    /* Prime every motor/harmonic coefficient before timing steady-state work. */
    for (uint8_t i = 0; i < RPM_FILTER_MOTORS * RPM_FILTER_HARMONICS; ++i) {
        rpm_filter_update(&filter);
    }

    const q16_16 input = (q16_16)(3.0f * 65536.0f);
    volatile q16_16 sink = 0;
    const uint32_t start = time_us_32();
    for (uint32_t n = 0; n < DIAG_BENCH_ITERATIONS; ++n) {
        rpm_filter_update(&filter);
        for (uint8_t axis = 0; axis < RPM_FILTER_AXES; ++axis) {
            sink ^= rpm_filter_apply(&filter, axis, input);
        }
    }
    const uint32_t elapsed = time_us_32() - start;
    diag_printf("RPM update + apply (4 motors, %d harmonics, 3 axes): %lu us, %.3f us/control-sample (sink=%ld)\r\n",
                RPM_FILTER_HARMONICS, (unsigned long)elapsed,
                (float)elapsed * 1000.0f / (float)DIAG_BENCH_ITERATIONS,
                (long)sink);
#else
    diag_printf("RPM filter: skipped (DSHOT_BIDIRECTIONAL=0)\r\n");
#endif
}


/* Real-sensor bench: only the MPU is initialized. No RX, DShot, mixer or
 * flight-control loop is started. RPM values are synthetic and injected
 * directly into the existing RPM filter API.
 */
static volatile uint32_t diag_live_drdy_count;
static dyn_sdft_axis_t diag_live_sdft[3];
static rpm_filter_t diag_live_rpm;
static pt1_t diag_live_pt1[3];
static biquad_t diag_live_static_notch[3];
static biquad_t diag_live_lpf[3];

static void diag_live_gpio_callback(uint gpio, uint32_t events)
{
    if (gpio == MPU_PIN_DRDY && (events & GPIO_IRQ_EDGE_RISE)) {
        ++diag_live_drdy_count;
    }
}

static void diag_test_live_gyro_path(void)
{
    mpu_config_t cfg = {
        .spi = MPU_SPI_INST,
        .pin_cs = MPU_PIN_CS,
        .pin_sck = MPU_PIN_SCK,
        .pin_mosi = MPU_PIN_MOSI,
        .pin_miso = MPU_PIN_MISO,
        .pin_drdy = MPU_PIN_DRDY,
        .gyro_full_scale_dps = GYRO_FULL_SCALE_DPS,
        .gyro_sensitivity_lsb_per_dps = GYRO_SENSITIVITY_LSB_PER_DPS
    };

    diag_printf("\r\n[6] Semi-real benchmark: MPU gyro + synthetic RPM\r\n");
    diag_printf("Initializing MPU only; RX, DShot, mixer and flight loop stay disabled.\r\n");
    if (!mpu_init(&cfg)) {
        diag_printf("ERROR: MPU not detected/configuration failed (WHO_AM_I=0x%02X).\r\n",
                    mpu_get_who_am_i());
        return;
    }

    diag_live_drdy_count = 0u;
    mpu_enable_drdy();
    gpio_set_irq_enabled_with_callback(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE,
                                       true, &diag_live_gpio_callback);

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        dyn_sdft_init(&diag_live_sdft[axis], LOOP_FREQ_HZ);
        pt1_init(&diag_live_pt1[axis], GYRO_PT1_CUTOFF_HZ, LOOP_FREQ_HZ);
        biquad_set_lowpass(&diag_live_lpf[axis], GYRO_LPF2_CUTOFF_HZ,
                           LOOP_FREQ_HZ);
#if GYRO_STATIC_NOTCH_HZ > 0
        biquad_set_notch(&diag_live_static_notch[axis],
                         (float)GYRO_STATIC_NOTCH_HZ,
                         GYRO_STATIC_NOTCH_Q, LOOP_FREQ_HZ);
#endif
    }

    rpm_filter_init(&diag_live_rpm, (float)LOOP_FREQ_HZ,
                    RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&diag_live_rpm, 0u, RPM_FILTER_Q_H1);
    rpm_filter_set_harmonic_q(&diag_live_rpm, 1u, RPM_FILTER_Q_H2);
    rpm_filter_set_harmonic_q(&diag_live_rpm, 2u, RPM_FILTER_Q_H3);

    const uint32_t test_samples = 2048u;
    uint32_t drdy_seen = diag_live_drdy_count;
    uint32_t last_drdy_us = time_us_32();
    bool drdy_timeout = false;
    uint8_t group = 0u;
    uint32_t acquisition_sum_us = 0u;
    uint32_t filter_sum_us = 0u;
    uint32_t total_sum_us = 0u;
    uint32_t max_total_us = 0u;
    uint32_t block_sum_us = 0u;
    uint32_t max_block_sum_us = 0u;
    uint32_t max_block_count = 0u;
    uint32_t max_drdy_backlog = 0u;
    uint32_t samples = 0u;
    uint32_t block_samples = 0u;
    uint32_t missed_events = 0u;
    volatile q16_16 sink = 0;
    uint32_t sample_acquisition_us = 0u;

    for (uint8_t motor = 0u; motor < RPM_FILTER_MOTORS; ++motor) {
        rpm_filter_set_motor_hz(&diag_live_rpm, motor, 100.0f + 5.0f * motor);
    }
    for (uint8_t i = 0u; i < RPM_FILTER_MOTORS * RPM_FILTER_HARMONICS; ++i) {
        rpm_filter_update(&diag_live_rpm);
    }

    diag_printf("Collecting %lu real gyro control samples at %u Hz...\r\n",
                (unsigned long)test_samples, (unsigned)LOOP_FREQ_HZ);

    while (samples < test_samples) {
        uint32_t current = diag_live_drdy_count;
        if (current == drdy_seen) {
            if ((uint32_t)(time_us_32() - last_drdy_us) > 100000u) {
                drdy_timeout = true;
                break;
            }
            tight_loop_contents();
            continue;
        }
        last_drdy_us = time_us_32();

        const uint32_t pending = current - drdy_seen;
        if (pending > max_drdy_backlog) max_drdy_backlog = pending;
        if (pending > 1u) missed_events += pending - 1u;

        while (drdy_seen != current) {
            ++drdy_seen;
            const uint32_t read_start = time_us_32();
            if (++group < LOOP_DECIMATION) {
                mpu_accumulate_gyro();
            } else {
                mpu_accumulate_imu();
                group = 0u;
            }
            sample_acquisition_us += time_us_32() - read_start;

            if (group != 0u) continue;

            q16_16 accel[3];
            q16_16 gyro[3];
            const uint32_t conversion_start = time_us_32();
            mpu_take_averaged_imu_fixed(accel, gyro);
            sample_acquisition_us += time_us_32() - conversion_start;
            const uint32_t acquisition_us = sample_acquisition_us;
            acquisition_sum_us += acquisition_us;
            sample_acquisition_us = 0u;

            const uint32_t sample_index = samples;
            const uint32_t rpm_phase = sample_index % 2000u;
            const float ramp = (float)(rpm_phase <= 1000u ? rpm_phase : 2000u - rpm_phase) / 1000.0f;
            const float motor_base_hz = 100.0f + 25.0f * ramp;
            for (uint8_t motor = 0u; motor < RPM_FILTER_MOTORS; ++motor) {
                rpm_filter_set_motor_hz(&diag_live_rpm, motor,
                                        motor_base_hz + 5.0f * motor);
            }

            const uint32_t filter_start = time_us_32();
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                dyn_sdft_push(&diag_live_sdft[axis], gyro[axis]);
                if ((sample_index & 3u) == 0u) {
                    dyn_sdft_peak_t peak;
                    if (dyn_sdft_get_peak(&diag_live_sdft[axis], &peak)) {
                        sink ^= (q16_16)peak.frequency_q16;
                    }
                }
            }

            rpm_filter_update(&diag_live_rpm);
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                q16_16 value = rpm_filter_apply(&diag_live_rpm, axis, gyro[axis]);
#if GYRO_STATIC_NOTCH_HZ > 0
                value = biquad_apply(&diag_live_static_notch[axis], value);
#endif
                value = pt1_apply(&diag_live_pt1[axis], value);
                value = biquad_apply(&diag_live_lpf[axis], value);
                sink ^= value;
            }
            const uint32_t filter_us = time_us_32() - filter_start;
            filter_sum_us += filter_us;

            const uint32_t total_us = acquisition_us + filter_us;
            total_sum_us += total_us;
            block_sum_us += total_us;
            if (total_us > max_total_us) max_total_us = total_us;
            ++block_samples;
            ++samples;

            if (block_samples >= 64u) {
                if (block_sum_us > max_block_sum_us) {
                    max_block_sum_us = block_sum_us;
                    max_block_count = block_samples;
                }
                block_sum_us = 0u;
                block_samples = 0u;
            }
            if (samples >= test_samples) break;
        }
    }

    if (block_samples != 0u && block_sum_us > max_block_sum_us) {
        max_block_sum_us = block_sum_us;
        max_block_count = block_samples;
    }
    if (drdy_timeout) {
        diag_printf("ERROR: MPU DRDY stopped for 100 ms; test aborted safely after %lu samples.\r\n",
                    (unsigned long)samples);
    }
    if (samples == 0u) {
        gpio_set_irq_enabled(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE, false);
        diag_printf("No gyro samples collected; live benchmark skipped.\r\n");
        return;
    }

    const float acquisition_avg = (float)acquisition_sum_us / (float)samples;
    const float filter_avg = (float)filter_sum_us / (float)samples;
    const float total_avg = (float)total_sum_us / (float)samples;
    const float block_avg = (float)max_block_sum_us /
                            (float)(max_block_count ? max_block_count : 1u);
    diag_printf("Real MPU acquisition + conversion: %.2f us/control sample avg\r\n",
                acquisition_avg);
    diag_printf("SDFT + RPM(fake) + gyro filters: %.2f us/control sample avg\r\n",
                filter_avg);
    diag_printf("Measured combined work: %.2f us/sample avg, %lu us max observed sample\r\n",
                total_avg, (unsigned long)max_total_us);
    diag_printf("Worst block average: %.2f us/sample; %.1f%% of %u us budget\r\n",
                block_avg, total_avg * 100.0f / (float)TARGET_LOOP_US,
                (unsigned)TARGET_LOOP_US);
    diag_printf("DRDY backlog max=%lu, queued DRDY events=%lu, sink=%ld\r\n",
                (unsigned long)max_drdy_backlog,
                (unsigned long)missed_events, (long)sink);
    gpio_set_irq_enabled(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE, false);
    diag_printf("Live gyro test complete. No motor output was initialized.\r\n");
}


void filter_diagnostic_run(void)
{
    /* Let Core 1 finish USB enumeration before queuing the report. */
    const uint32_t connect_deadline = time_us_32() + 15000000u;
    while (!msp_usb_is_connected() &&
           (int32_t)(time_us_32() - connect_deadline) < 0) {
        tight_loop_contents();
    }

    diag_printf("\r\n=== RP2040 FILTER / SDFT BENCHMARK ===\r\n");
    diag_printf("Core 0, %lu MHz, sample rate %u Hz, control budget %u us\r\n",
                (unsigned long)(SYS_CLOCK_KHZ / 1000u),
                (unsigned)LOOP_FREQ_HZ, (unsigned)TARGET_LOOP_US);
    diag_printf("Synthetic input only. Motors, IMU, RX and flight loop are NOT started.\r\n");
    diag_printf("Timing uses time_us_32() over batches; values are averages, not WCET.\r\n\r\n");

    diag_printf("[1] SDFT interpolation accuracy (window 72, bins %u..%u)\r\n",
                DYN_SDFT_MIN_BIN, DYN_SDFT_MAX_BIN);
    diag_printf("Comparing current linear magnitude-squared parabola vs log-magnitude-squared parabola.\r\n");
    diag_test_dense_sweep();
    diag_printf("\r\n[1b] SDFT noise robustness\r\n");
    diag_noise_state = 0x6D2B79F5u;
    diag_test_noise(20.0f);
    diag_noise_state = 0x6D2B79F5u;
    diag_test_noise(10.0f);
    diag_printf("\r\n[1d] Fine sweep around SDFT band edges\r\n");
    diag_test_edge_sweep();
    diag_printf("\r\n[1e] Simultaneous tone interference\r\n");
    diag_test_two_tones(220.0f, 5.0f, 330.0f, 2.0f);
    diag_test_two_tones(250.0f, 5.0f, 280.0f, 2.0f);
    diag_printf("\r\n[1f] Multi-trial noise sweep and theoretical response fit\r\n");
    diag_test_noise_sweep();
    diag_printf("\r\n[1g] SDFT frequency tracking (linear and accelerating chirps)\r\n");
    diag_test_chirp();
    diag_test_accelerating_chirp();
    diag_test_step_latency();

    diag_printf("\r\n[2] SDFT execution cost\r\n");
    diag_benchmark_sdft();

    diag_printf("\r\n[3] Gyro-filter stages (includes one example notch)\r\n");
    diag_benchmark_gyro_filters();
    diag_measure_notch_attenuation();
    diag_benchmark_notch_retune();

    diag_printf("\r\n[4] RPM-filter execution cost\r\n");
    diag_benchmark_rpm_filter();

    diag_printf("[5] Combined candidate filter path (SDFT + RPM + gyro filters)\r\n");
    diag_printf("Peak scan cadence: every 4 samples (500 Hz); simulated RPM: 4 motors x 3 harmonics.\r\n");
    diag_benchmark_combined_filter_path();
    diag_test_live_gyro_path();

    diag_printf("=== END: diagnostic mode remains idle; no motor output ===\r\n");
    /* Keep Core 0 alive; Core 1 drains the USB text queue when the terminal opens. */
    for (;;) {
        tight_loop_contents();
    }
}

#endif /* FILTER_DIAGNOSTIC_MODE */
