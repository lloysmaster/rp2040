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

static void diag_test_sdft_tone(float frequency_hz)
{
    dyn_sdft_axis_t sdft;
    dyn_sdft_peak_t peak;
    dyn_sdft_init(&sdft, LOOP_FREQ_HZ);

    const uint32_t count = DYN_SDFT_WINDOW * 4u;
    for (uint32_t n = 0; n < count; ++n) {
        dyn_sdft_push(&sdft, diag_sine_q16(frequency_hz, n));
    }

    if (dyn_sdft_get_peak(&sdft, &peak)) {
        const float detected_hz = (float)peak.frequency_q16 / 65536.0f;
        const float error_hz = detected_hz - frequency_hz;
        const float error_pct = (error_hz / frequency_hz) * 100.0f;
        diag_printf("SDFT tone target=%7.2f Hz detected=%7.2f Hz error=%+7.2f Hz (%+6.2f%%) bin=%u\r\n",
                    frequency_hz, detected_hz, error_hz, error_pct, peak.bin);
    } else {
        diag_printf("SDFT tone target=%7.2f Hz: NO PEAK\r\n", frequency_hz);
    }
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

    diag_printf("Dense sweep 110..450 Hz / 5 Hz (%lu tones):\\r\\n",
                (unsigned long)linear.count);
    diag_printf("  Linear mag^2: MAE=%.3f Hz RMS=%.3f Hz max=%.3f Hz at %.1f -> %.2f Hz\\r\\n",
                linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
                (float)linear_rms, linear.max_abs,
                linear.worst_target, linear.worst_estimate);
    diag_printf("  Log mag^2:    MAE=%.3f Hz RMS=%.3f Hz max=%.3f Hz at %.1f -> %.2f Hz\\r\\n",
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
    diag_printf("Noise test 250 Hz, SNR=%2.0f dB: linear=%7.2f Hz (%+.2f), log=%7.2f Hz (%+.2f)\\r\\n",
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

    diag_printf("Chirp 170->360 Hz: linear MAE=%.2f max=%.2f Hz; log MAE=%.2f max=%.2f Hz (%lu scans)\\r\\n",
                linear.count ? (float)(linear.sum_abs / linear.count) : 0.0f,
                linear.max_abs,
                logarithmic.count ? (float)(logarithmic.sum_abs / logarithmic.count) : 0.0f,
                logarithmic.max_abs,
                (unsigned long)linear.count);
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
    diag_printf("\r\n[1c] SDFT frequency tracking (linear chirp)\r\n");
    diag_test_chirp();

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

    diag_printf("=== END: diagnostic mode remains idle; no motor output ===\r\n");
    /* Keep Core 0 alive; Core 1 drains the USB text queue when the terminal opens. */
    for (;;) {
        tight_loop_contents();
    }
}

#endif /* FILTER_DIAGNOSTIC_MODE */
