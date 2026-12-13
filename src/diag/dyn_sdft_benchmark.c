/*
 * Standalone RP2040 benchmark for the fixed-point SDFT and gyro filters.
 *
 * Build with -DBUILD_DYN_SDFT_DIAGNOSTIC=ON and flash dyn_sdft_diag.uf2.
 * This is a separate executable: it does not initialize the IMU, receiver,
 * DShot, flight controller, or the normal flight-loop main().
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "config/config.h"
#include "control/dynamic_sdft.h"
#include "control/gyro_filter.h"
#include "control/rpm_filter.h"

#define BENCH_SAMPLE_US       (1000000u / LOOP_FREQ_HZ)
#define BENCH_SAMPLES         (LOOP_FREQ_HZ * 3u)
#define BENCH_PEAK_DIV        8u
#define BENCH_NOTCH_DIV       16u
#define BENCH_SIGNAL_AMPL_Q16 (16384)

static const int16_t sine_q15[64] = {
    0,3212,6393,9512,12539,15446,18204,20787,
    23170,25330,27245,28898,30273,31356,32137,32609,
    32767,32609,32137,31356,30273,28898,27245,25330,
    23170,20787,18204,15446,12539,9512,6393,3212,
    0,-3212,-6393,-9512,-12539,-15446,-18204,-20787,
    -23170,-25330,-27245,-28898,-30273,-31356,-32137,-32609,
    -32767,-32609,-32137,-31356,-30273,-28898,-27245,-25330,
    -23170,-20787,-18204,-15446,-12539,-9512,-6393,-3212
};

typedef struct {
    uint32_t phase;
    uint32_t increment;
} signal_osc_t;

static signal_osc_t osc[DYN_SDFT_AXIS_COUNT] = {
    {0u, (uint32_t)(((uint64_t)150u << 32) / LOOP_FREQ_HZ)},
    {0u, (uint32_t)(((uint64_t)250u << 32) / LOOP_FREQ_HZ)},
    {0u, (uint32_t)(((uint64_t)350u << 32) / LOOP_FREQ_HZ)}
};

static q16_16 signal_next(uint8_t axis)
{
    osc[axis].phase += osc[axis].increment;
    const uint8_t index = (uint8_t)(osc[axis].phase >> 26);
    return (q16_16)(((int32_t)sine_q15[index] * BENCH_SIGNAL_AMPL_Q16) / 32767);
}

static void clock_setup(void)
{
#if SYS_CLOCK_KHZ != 125000
    vreg_set_voltage(SYS_VREG_VOLTAGE);
    sleep_ms(2);
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);
#endif
}

int main(void)
{
    clock_setup();
    stdio_init_all();
    absolute_time_t usb_wait_deadline = make_timeout_time_ms(10000u);
    while (!stdio_usb_connected() &&
           absolute_time_diff_us(get_absolute_time(), usb_wait_deadline) > 0) {
        tight_loop_contents();
    }
    sleep_ms(100);

    printf("\r\n=== RP2040 SDFT / GYRO FILTER BENCHMARK ===\r\n");
    printf("CPU=%lu kHz loop=%u Hz period=%u us samples=%u\r\n",
           (unsigned long)clock_get_hz(clk_sys) / 1000u,
           (unsigned)LOOP_FREQ_HZ, (unsigned)BENCH_SAMPLE_US,
           (unsigned)BENCH_SAMPLES);
    printf("SDFT window=%u bins=%u..%u axes=%u; input amplitude=0.25 Q16.16\r\n",
           (unsigned)DYN_SDFT_WINDOW, (unsigned)DYN_SDFT_MIN_BIN,
           (unsigned)DYN_SDFT_MAX_BIN, (unsigned)DYN_SDFT_AXIS_COUNT);
    printf("Synthetic tones: X=150 Hz, Y=250 Hz, Z=350 Hz. No motors/IMU/arming.\r\n");

    dyn_sdft_axis_t sdft[DYN_SDFT_AXIS_COUNT];
    pt1_t pt1[DYN_SDFT_AXIS_COUNT];
    biquad_t lpf[DYN_SDFT_AXIS_COUNT];
    biquad_t dyn_notch[DYN_SDFT_AXIS_COUNT];
#if GYRO_STATIC_NOTCH_HZ > 0
    biquad_t static_notch[DYN_SDFT_AXIS_COUNT];
#endif
#if DSHOT_BIDIRECTIONAL
    rpm_filter_t rpm;
#endif

    for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
        dyn_sdft_init(&sdft[a], LOOP_FREQ_HZ);
        pt1_init(&pt1[a], GYRO_PT1_CUTOFF_HZ, LOOP_FREQ_HZ);
        biquad_reset(&lpf[a]);
        biquad_set_lowpass(&lpf[a], GYRO_LPF2_CUTOFF_HZ, LOOP_FREQ_HZ);
        biquad_reset(&dyn_notch[a]);
        biquad_set_notch(&dyn_notch[a], 200.0f, 4.0f, LOOP_FREQ_HZ);
#if GYRO_STATIC_NOTCH_HZ > 0
        biquad_reset(&static_notch[a]);
        biquad_set_notch(&static_notch[a], GYRO_STATIC_NOTCH_HZ,
                         GYRO_STATIC_NOTCH_Q, LOOP_FREQ_HZ);
#endif
    }

#if DSHOT_BIDIRECTIONAL
    rpm_filter_init(&rpm, LOOP_FREQ_HZ, RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&rpm, 0u, RPM_FILTER_Q_H1);
    rpm_filter_set_harmonic_q(&rpm, 1u, RPM_FILTER_Q_H2);
    rpm_filter_set_harmonic_q(&rpm, 2u, RPM_FILTER_Q_H3);
    /* Deliberately activate the maximum 4 motors x configured harmonics. */
    rpm_filter_set_motor_hz(&rpm, 0u, 100.0f);
    rpm_filter_set_motor_hz(&rpm, 1u, 110.0f);
    rpm_filter_set_motor_hz(&rpm, 2u, 120.0f);
    rpm_filter_set_motor_hz(&rpm, 3u, 130.0f);
#endif

    uint32_t max_loop_us = 0u;
    uint32_t late_loops = 0u;
    uint64_t loop_total_us = 0u;
    uint64_t sdft_push_total_us = 0u;
    uint64_t filter_total_us = 0u;
    uint64_t peak_total_us = 0u;
    uint64_t notch_update_total_us = 0u;
    uint32_t sdft_push_max_us = 0u;
    uint32_t filter_max_us = 0u;
    uint32_t peak_max_us = 0u;
    uint32_t notch_update_max_us = 0u;
    uint32_t peak_valid[DYN_SDFT_AXIS_COUNT] = {0u};
    dyn_sdft_peak_t peak[DYN_SDFT_AXIS_COUNT] = {{0}};
    uint32_t last_peak_hz[DYN_SDFT_AXIS_COUNT] = {0u};
    absolute_time_t deadline = get_absolute_time();

    for (uint32_t n = 0; n < BENCH_SAMPLES; ++n) {
        deadline = delayed_by_us(deadline, BENCH_SAMPLE_US);
        const uint32_t t0 = time_us_32();
        q16_16 input[DYN_SDFT_AXIS_COUNT];
        q16_16 pre_dynamic[DYN_SDFT_AXIS_COUNT];

        /* Front half of the real gyro chain: RPM notches, then static notch. */
        uint32_t stage_t0 = time_us_32();
        for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
            input[a] = signal_next(a);
        }
#if DSHOT_BIDIRECTIONAL
        rpm_filter_update(&rpm);
#endif
        for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
            q16_16 v = input[a];
#if DSHOT_BIDIRECTIONAL
            v = rpm_filter_apply(&rpm, a, v);
#endif
#if GYRO_STATIC_NOTCH_HZ > 0
            v = biquad_apply(&static_notch[a], v);
#endif
            pre_dynamic[a] = v;
        }
        uint32_t filter_pre_us = time_us_32() - stage_t0;

        /* Keep SDFT input clean so RPM notch attenuation cannot hide estimator error. */
        stage_t0 = time_us_32();
        for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
            dyn_sdft_push(&sdft[a], input[a]);
        }
        uint32_t stage_us = time_us_32() - stage_t0;
        sdft_push_total_us += stage_us;
        if (stage_us > sdft_push_max_us) sdft_push_max_us = stage_us;

        if ((n % BENCH_PEAK_DIV) == 0u) {
            stage_t0 = time_us_32();
            for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
                if (dyn_sdft_get_peak(&sdft[a], &peak[a])) {
                    ++peak_valid[a];
                    last_peak_hz[a] = peak[a].frequency_q16 >> 16;
                }
            }
            stage_us = time_us_32() - stage_t0;
            peak_total_us += stage_us;
            if (stage_us > peak_max_us) peak_max_us = stage_us;
        }

        if ((n % BENCH_NOTCH_DIV) == 0u) {
            stage_t0 = time_us_32();
            for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
                if (last_peak_hz[a] >= DYN_SDFT_MIN_BIN * LOOP_FREQ_HZ / DYN_SDFT_WINDOW &&
                    last_peak_hz[a] <= DYN_SDFT_MAX_BIN * LOOP_FREQ_HZ / DYN_SDFT_WINDOW) {
                    biquad_set_notch(&dyn_notch[a], (float)last_peak_hz[a],
                                     4.0f, (float)LOOP_FREQ_HZ);
                }
            }
            stage_us = time_us_32() - stage_t0;
            notch_update_total_us += stage_us;
            if (stage_us > notch_update_max_us) notch_update_max_us = stage_us;
        }

        /* Dynamic notch, PT1 and biquad LPF, matching attitude.c order. */
        stage_t0 = time_us_32();
        for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
            q16_16 v = biquad_apply(&dyn_notch[a], pre_dynamic[a]);
            v = biquad_apply(&lpf[a], pt1_apply(&pt1[a], v));
            (void)v;
        }
        const uint32_t filter_post_us = time_us_32() - stage_t0;
        const uint32_t filter_us = filter_pre_us + filter_post_us;
        filter_total_us += filter_us;
        if (filter_us > filter_max_us) filter_max_us = filter_us;

        const uint32_t elapsed = time_us_32() - t0;
        loop_total_us += elapsed;
        if (elapsed > max_loop_us) max_loop_us = elapsed;

        /* Positive means the scheduled deadline has already passed. */
        if (absolute_time_diff_us(deadline, get_absolute_time()) > 0) {
            ++late_loops;
        }
        busy_wait_until(deadline);
    }

    printf("\r\n--- RESULTS ---\r\n");
    printf("loop avg=%lu us max=%lu us budget=%u us late=%lu/%u (%.2f%%)\r\n",
           (unsigned long)(loop_total_us / BENCH_SAMPLES),
           (unsigned long)max_loop_us, (unsigned)BENCH_SAMPLE_US,
           (unsigned long)late_loops, (unsigned)BENCH_SAMPLES,
           100.0f * (float)late_loops / (float)BENCH_SAMPLES);
    printf("SDFT push 3 axes avg=%lu us max=%lu us; filter chain avg=%lu us max=%lu us\r\n",
           (unsigned long)(sdft_push_total_us / BENCH_SAMPLES),
           (unsigned long)sdft_push_max_us,
           (unsigned long)(filter_total_us / BENCH_SAMPLES),
           (unsigned long)filter_max_us);
    printf("peak scan avg/loop=%lu us max=%lu us (every %u loops); notch coeff avg/loop=%lu us max=%lu us (every %u loops)\r\n",
           (unsigned long)(peak_total_us / BENCH_SAMPLES),
           (unsigned long)peak_max_us, (unsigned)BENCH_PEAK_DIV,
           (unsigned long)(notch_update_total_us / BENCH_SAMPLES),
           (unsigned long)notch_update_max_us, (unsigned)BENCH_NOTCH_DIV);

    static const uint16_t expected_hz[3] = {150u, 250u, 350u};
    for (uint8_t a = 0; a < DYN_SDFT_AXIS_COUNT; ++a) {
        const uint32_t detected_centi_hz =
            (uint32_t)(((uint64_t)peak[a].frequency_q16 * 100u) / 65536u);
        const int32_t error_centi_hz =
            (int32_t)detected_centi_hz - (int32_t)expected_hz[a] * 100;
        printf("axis %u expected=%u Hz detected=%lu.%02lu Hz error=%ld cHz valid=%lu magnitude2=%llu\r\n",
               (unsigned)a, (unsigned)expected_hz[a],
               (unsigned long)(detected_centi_hz / 100u),
               (unsigned long)(detected_centi_hz % 100u),
               (long)error_centi_hz, (unsigned long)peak_valid[a],
               (unsigned long long)peak[a].magnitude_squared);
    }
    printf("NOTE: time_us_32() has 1 us resolution; loop max/avg are coarse.\r\n");
    printf("Benchmark finished. Reset to run again.\r\n");
    while (true) tight_loop_contents();
}
