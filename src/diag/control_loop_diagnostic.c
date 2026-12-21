#include "diag/control_loop_diagnostic.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "config/config.h"
#include "core/attitude.h"
#include "control/mixer.h"
#include "control/dynamic_sdft.h"
#include "hal/mpu/mpu.h"
#include "hal/rx/crossfire.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "msp/msp_usb.h"
#include "pico/stdlib.h"

#if CONTROL_LOOP_DIAGNOSTIC_MODE

#if !DYNAMIC_NOTCH_ENABLED
#error "CONTROL_LOOP_DIAGNOSTIC_MODE requiere DYNAMIC_NOTCH_ENABLED=1"
#endif

#define LOOP_DIAG_PI_F          3.14159265358979323846f
#define LOOP_DIAG_STAGE_SAMPLES 3000u
#define LOOP_DIAG_SETTLE_SAMPLES 600u
#define LOOP_DIAG_DRDY_TIMEOUT_US 100000u
#define LOOP_DIAG_TONE_AMPLITUDE_RAD_S 0.50f
#define LOOP_DIAG_DRDY_PERIOD_US       125u
#define LOOP_DIAG_HIST_BINS             1025u

static volatile uint32_t loop_diag_drdy_count;
static volatile uint32_t loop_diag_drdy_pending;
static volatile uint32_t loop_diag_first_pending_edge_us;

typedef struct {
    uint32_t total_count;
    uint32_t pending_count;
    uint32_t first_pending_edge_us;
} loop_diag_drdy_snapshot_t;

static loop_diag_drdy_snapshot_t loop_diag_take_drdy_snapshot(void)
{
    loop_diag_drdy_snapshot_t snapshot;
    const uint32_t irq_state = save_and_disable_interrupts();
    snapshot.total_count = loop_diag_drdy_count;
    snapshot.pending_count = loop_diag_drdy_pending;
    snapshot.first_pending_edge_us = loop_diag_first_pending_edge_us;
    loop_diag_drdy_pending = 0u;
    restore_interrupts(irq_state);
    return snapshot;
}

static void __not_in_flash_func(loop_diag_gpio_callback)(uint gpio, uint32_t events)
{
    if (gpio == MPU_PIN_DRDY && (events & GPIO_IRQ_EDGE_RISE)) {
        const uint32_t edge_us = time_us_32();
        if (loop_diag_drdy_pending == 0u)
            loop_diag_first_pending_edge_us = edge_us;
        ++loop_diag_drdy_pending;
        ++loop_diag_drdy_count;
    }
}

static void loop_diag_printf(const char *format, ...)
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

typedef struct {
    uint32_t samples;
    uint32_t max_acquisition_us;
    uint32_t max_control_us;
    uint32_t max_total_us;
    uint32_t total_acquisition_us;
    uint32_t total_control_us;
    uint32_t total_work_us;
    uint32_t block_work_us;
    uint32_t max_block_work_us;
    uint32_t max_block_samples;
    uint32_t max_drdy_pending;
    uint32_t skipped_callback_events;
    uint32_t multi_event_batches;
    uint32_t missed_control_ticks;
    uint32_t total_service_gap_us, max_service_gap_us;
    uint32_t total_drdy_latency_us, max_drdy_latency_us;
    uint32_t drdy_reads_performed;
    uint32_t fifo_packets_read, fifo_service_calls, fifo_overflow_events;
    uint32_t max_fifo_backlog, fifo_backlog_events;
    uint32_t stage_elapsed_us;
    uint32_t callback_count;
    uint32_t idle_wait_total_us, idle_wait_calls, idle_wait_max_us;
    uint32_t fifo_zero_packet_calls;
    uint32_t control_period_total_us, control_period_max_us;
    uint32_t total_diag_us;
    uint32_t max_diag_us;
    uint32_t total_estimator_us, max_estimator_us;
    uint32_t total_attitude_us, max_attitude_us;
    uint32_t total_mixer_us, max_mixer_us;
    uint32_t total_rpm_update_us, max_rpm_update_us;
    uint32_t total_rpm_apply_us, max_rpm_apply_us;
    uint32_t total_sdft_push_us, max_sdft_push_us;
    uint32_t total_sdft_scan_us, max_sdft_scan_us;
    uint32_t total_gyro_filter_us, max_gyro_filter_us;
    uint32_t total_pid_us, max_pid_us;
    uint32_t total_rates_us, max_rates_us;
    uint32_t total_crsf_us, max_crsf_us, max_crsf_call_us;
    uint32_t crsf_update_calls, crsf_valid_frames;
    uint32_t active_samples[3];
    uint64_t input_sq_q8[3];
    uint64_t output_sq_q8[3];
    int64_t tone_input_sin_q23[3];
    int64_t tone_input_cos_q23[3];
    int64_t tone_output_sin_q23[3];
    int64_t tone_output_cos_q23[3];
    float candidate_hz[3];
    float center_hz[3];
    bool active[3];
} loop_diag_stats_t;

/* Histograms live in static SRAM, not on the small Core 0 stack. */
static uint16_t loop_diag_control_hist[LOOP_DIAG_HIST_BINS];
static uint16_t loop_diag_total_hist[LOOP_DIAG_HIST_BINS];

static uint32_t loop_diag_percentile_us(const uint16_t *hist,
                                               uint32_t samples,
                                               uint16_t permille)
{
    if (hist == NULL || samples == 0u) return 0u;
    uint32_t target = (samples * (uint32_t)permille + 999u) / 1000u;
    if (target == 0u) target = 1u;
    uint32_t cumulative = 0u;
    for (uint32_t us = 0u; us < LOOP_DIAG_HIST_BINS; ++us) {
        cumulative += hist[us];
        if (cumulative >= target) return us;
    }
    return LOOP_DIAG_HIST_BINS - 1u;
}

static void loop_diag_run_stage(float injected_hz,
                                uint32_t stage_samples,
                                uint32_t drdy_timeout_us,
                                uint32_t *drdy_seen,
                                uint8_t *decimation_group,
                                uint32_t *last_sample_us,
                                int64_t estimate_accel_sum[3],
                                int64_t estimate_gyro_sum[3],
                                float *estimate_dt_sum,
                                uint8_t *estimate_count,
                                loop_diag_stats_t *stats)
{
    crsf_data_t synthetic_rc;
    memset(&synthetic_rc, 0, sizeof(synthetic_rc));
    for (uint8_t ch = 0u; ch < CRSF_MAX_CHANNELS; ++ch) {
        synthetic_rc.channels[ch] = CRSF_CHANNEL_MID;
    }
    synthetic_rc.channels[RC_CHANNEL_THROTTLE] = CRSF_CHANNEL_MIN;
    synthetic_rc.channels[RC_CHANNEL_ARM] = CRSF_CHANNEL_MIN;
    synthetic_rc.is_connected = true;

    attitude_cmd_t attitude_cmd = {0};
    mixer_output_t mixer_output = {0};
    float tone_sin = 0.0f;
    float tone_cos = 1.0f;
    const float phase_step = 2.0f * LOOP_DIAG_PI_F * injected_hz /
                             (float)LOOP_FREQ_HZ;
    const float step_sin = injected_hz > 0.0f ? sinf(phase_step) : 0.0f;
    const float step_cos = injected_hz > 0.0f ? cosf(phase_step) : 1.0f;
    const float axis_phase[3] = {0.0f, 0.73f, 1.46f};
    float axis_sin[3] = {0.0f, 0.0f, 0.0f};
    float axis_cos[3] = {1.0f, 1.0f, 1.0f};
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        axis_sin[axis] = sinf(axis_phase[axis]);
        axis_cos[axis] = cosf(axis_phase[axis]);
    }
    const uint32_t drdy_start_count = loop_diag_take_drdy_snapshot().total_count;
    *drdy_seen = drdy_start_count;
    const uint32_t stage_start_us = time_us_32();
    uint32_t sample_acquisition_us = 0u;
    uint32_t last_drdy_us = time_us_32();
    uint32_t block_samples = 0u;
    uint32_t samples = 0u;
    bool timeout = false;
    bool fifo_overflow_detected = false;
    bool fifo_more_samples = false;
    uint32_t crsf_interval_us = 0u;
    uint32_t crsf_interval_calls = 0u;
    uint32_t crsf_interval_frames = 0u;
    uint32_t previous_control_sample_us = 0u;
    uint32_t pending_drdy_events = 0u;
    uint32_t first_pending_edge_us = 0u;
    bool fifo_waiting_for_new_drdy = false;
    uint32_t pending_at_empty_fifo = 0u;

    while (samples < stage_samples) {
        /* Poll the CRSF DMA parser at the same outer-loop cadence as flight. */
        const uint32_t crsf_start_us = time_us_32();
        const bool crsf_frame_ready = crsf_update();
        const uint32_t crsf_call_us = time_us_32() - crsf_start_us;
        crsf_interval_us += crsf_call_us;
        if (crsf_call_us > stats->max_crsf_call_us)
            stats->max_crsf_call_us = crsf_call_us;
        ++crsf_interval_calls;
        if (crsf_frame_ready) ++crsf_interval_frames;

        const loop_diag_drdy_snapshot_t drdy = loop_diag_take_drdy_snapshot();
        if (drdy.pending_count != 0u) {
            if (pending_drdy_events == 0u)
                first_pending_edge_us = drdy.first_pending_edge_us;
            pending_drdy_events += drdy.pending_count;
            *drdy_seen += drdy.pending_count;
        }

        const uint8_t needed = (uint8_t)(LOOP_DECIMATION - *decimation_group);
        if (fifo_waiting_for_new_drdy &&
            pending_drdy_events > pending_at_empty_fifo) {
            fifo_waiting_for_new_drdy = false;
        }
        if ((pending_drdy_events < needed || fifo_waiting_for_new_drdy) &&
            !fifo_more_samples) {
            if ((uint32_t)(time_us_32() - last_drdy_us) > drdy_timeout_us) {
                timeout = true;
                break;
            }
            const uint32_t wait_start_us = time_us_32();
            (void)best_effort_wfe_or_timeout(
                make_timeout_time_us(LOOP_DIAG_DRDY_PERIOD_US));
            const uint32_t wait_us = time_us_32() - wait_start_us;
            stats->idle_wait_total_us += wait_us;
            ++stats->idle_wait_calls;
            if (wait_us > stats->idle_wait_max_us)
                stats->idle_wait_max_us = wait_us;
            continue;
        }

        const uint32_t service_us = time_us_32();
        if (pending_drdy_events != 0u) {
            const uint32_t drdy_latency_us = service_us - first_pending_edge_us;
            stats->total_drdy_latency_us += drdy_latency_us;
            if (drdy_latency_us > stats->max_drdy_latency_us)
                stats->max_drdy_latency_us = drdy_latency_us;
            const uint32_t service_gap_us = service_us - last_drdy_us;
            last_drdy_us = service_us;
            stats->total_service_gap_us += service_gap_us;
            if (service_gap_us > stats->max_service_gap_us)
                stats->max_service_gap_us = service_gap_us;

            ++stats->drdy_reads_performed;
            if (pending_drdy_events > stats->max_drdy_pending)
                stats->max_drdy_pending = pending_drdy_events;
            if (pending_drdy_events > 1u)
                ++stats->multi_event_batches;
        }

        /* DRDY only wakes the task; wait for a full decimation group before
         * paying the SPI status/count transaction. Drain existing backlog
         * immediately, without waiting for another edge. */
        const uint32_t read_start = time_us_32();
        bool more_samples = false;
        bool fifo_overflow = false;
        uint8_t fifo_available = 0u;
        const uint8_t samples_read = mpu_fifo_accumulate_samples(
            needed, &more_samples, &fifo_overflow, &fifo_available);
        sample_acquisition_us += time_us_32() - read_start;
        ++stats->fifo_service_calls;
        if (samples_read == 0u) ++stats->fifo_zero_packet_calls;
        stats->fifo_packets_read += samples_read;
        if (fifo_available > stats->max_fifo_backlog)
            stats->max_fifo_backlog = fifo_available;
        if (more_samples) ++stats->fifo_backlog_events;
        fifo_more_samples = more_samples;

        if (fifo_overflow) {
            ++stats->fifo_overflow_events;
            pending_drdy_events = 0u;
            fifo_waiting_for_new_drdy = false;
            *decimation_group = 0u;
            fifo_overflow_detected = true;
            break;
        }
        if (samples_read == 0u) {
            /*
             * No complete FIFO packet was visible for the pending DRDY batch.
             * Those notifications must not be carried forward as if they
             * represented unread FIFO packets: doing so creates phantom
             * backlog, repeated empty SPI transactions and an ever-growing
             * "edge-to-service" age. Wait for a fresh DRDY batch instead.
             * FIFO_COUNT remains authoritative; any delayed packet will be
             * consumed when the next complete batch is serviced.
             */
            pending_drdy_events = 0u;
            first_pending_edge_us = 0u;
            fifo_waiting_for_new_drdy = true;
            pending_at_empty_fifo = 0u;
        } else {
            fifo_waiting_for_new_drdy = false;
            pending_drdy_events = (samples_read >= pending_drdy_events)
                ? 0u : pending_drdy_events - samples_read;
        }
        *decimation_group = (uint8_t)(*decimation_group + samples_read);
        if (*decimation_group < LOOP_DECIMATION) continue;
        *decimation_group = (uint8_t)(*decimation_group - LOOP_DECIMATION);

        q16_16 accel[3];
        q16_16 gyro[3];
        const uint32_t conversion_start = time_us_32();
        mpu_take_averaged_imu_fixed(accel, gyro);
        sample_acquisition_us += time_us_32() - conversion_start;
        const uint32_t acquisition_us = sample_acquisition_us;
        sample_acquisition_us = 0u;

        const uint32_t sample_us = time_us_32();
        if (previous_control_sample_us != 0u) {
            const uint32_t period_us = sample_us - previous_control_sample_us;
            stats->control_period_total_us += period_us;
            if (period_us > stats->control_period_max_us)
                stats->control_period_max_us = period_us;
        }
        previous_control_sample_us = sample_us;
        *last_sample_us = sample_us;
        /* Four FIFO packets represent one fixed 2 kHz control interval. */
        const float dt_s = NOMINAL_LOOP_DT_S;

        q16_16 gyro_test[3];
        float tone_sample_sin[3] = {0.0f, 0.0f, 0.0f};
        float tone_sample_cos[3] = {0.0f, 0.0f, 0.0f};
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            int64_t value = gyro[axis];
            if (injected_hz > 0.0f) {
                tone_sample_sin[axis] = tone_sin * axis_cos[axis] +
                                        tone_cos * axis_sin[axis];
                tone_sample_cos[axis] = tone_cos * axis_cos[axis] -
                                        tone_sin * axis_sin[axis];
                value += (int64_t)(tone_sample_sin[axis] *
                                   LOOP_DIAG_TONE_AMPLITUDE_RAD_S * 65536.0f);
            }
            if (value > INT32_MAX) value = INT32_MAX;
            if (value < INT32_MIN) value = INT32_MIN;
            gyro_test[axis] = (q16_16)value;
        }
        if (injected_hz > 0.0f) {
            const float next_sin = tone_sin * step_cos + tone_cos * step_sin;
            const float next_cos = tone_cos * step_cos - tone_sin * step_sin;
            tone_sin = next_sin;
            tone_cos = next_cos;
        }

        const uint32_t crsf_period_us = crsf_interval_us;
        stats->total_crsf_us += crsf_period_us;
        if (crsf_period_us > stats->max_crsf_us)
            stats->max_crsf_us = crsf_period_us;
        stats->crsf_update_calls += crsf_interval_calls;
        stats->crsf_valid_frames += crsf_interval_frames;
        crsf_interval_us = 0u;
        crsf_interval_calls = 0u;
        crsf_interval_frames = 0u;

        const uint32_t control_start = time_us_32();
        uint32_t stage_start = control_start;

        // Reproduce the flight estimator cadence: one update per four PID cycles.
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            estimate_accel_sum[axis] += accel[axis];
            estimate_gyro_sum[axis] += gyro[axis];
        }
        *estimate_dt_sum += dt_s;
        if (++(*estimate_count) >= 4u) {
            q16_16 accel_avg[3];
            q16_16 gyro_avg[3];
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                accel_avg[axis] = (q16_16)(estimate_accel_sum[axis] / 4);
                gyro_avg[axis] = (q16_16)(estimate_gyro_sum[axis] / 4);
                estimate_accel_sum[axis] = 0;
                estimate_gyro_sum[axis] = 0;
            }
            attitude_estimate(accel_avg, gyro_avg, *estimate_dt_sum);
            *estimate_dt_sum = 0.0f;
            *estimate_count = 0u;
        }
        const uint32_t estimator_us = time_us_32() - stage_start;

        stage_start = time_us_32();
        /*
         * Sweep all three synthetic stick channels so rates_get_axis() misses
         * its per-channel cache on each PID sample. CRSF parsing is measured
         * independently above using the live DMA receive ring.
         */
        const uint16_t rc_span =
            (uint16_t)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN + 1u);
        synthetic_rc.channels[RC_CHANNEL_ROLL] =
            (uint16_t)(CRSF_CHANNEL_MIN + ((samples * 37u + 101u) % rc_span));
        synthetic_rc.channels[RC_CHANNEL_PITCH] =
            (uint16_t)(CRSF_CHANNEL_MIN + ((samples * 53u + 503u) % rc_span));
        synthetic_rc.channels[RC_CHANNEL_YAW] =
            (uint16_t)(CRSF_CHANNEL_MIN + ((samples * 71u + 907u) % rc_span));
        attitude_update(&synthetic_rc, gyro_test, &attitude_cmd, dt_s);
        const uint32_t attitude_us = time_us_32() - stage_start;

        stage_start = time_us_32();
        mixer_mix(&attitude_cmd, &mixer_output);
        const uint32_t mixer_us = time_us_32() - stage_start;

        const uint32_t control_us = time_us_32() - control_start;
        const uint32_t total_us = acquisition_us + control_us + crsf_period_us;
        const uint32_t control_bin = control_us < LOOP_DIAG_HIST_BINS
            ? control_us : LOOP_DIAG_HIST_BINS - 1u;
        const uint32_t total_bin = total_us < LOOP_DIAG_HIST_BINS
            ? total_us : LOOP_DIAG_HIST_BINS - 1u;
        if (loop_diag_control_hist[control_bin] < UINT16_MAX)
            ++loop_diag_control_hist[control_bin];
        if (loop_diag_total_hist[total_bin] < UINT16_MAX)
            ++loop_diag_total_hist[total_bin];
        attitude_loop_timing_t timing;
        attitude_get_loop_timing(&timing);

        stats->total_estimator_us += estimator_us;
        if (estimator_us > stats->max_estimator_us) stats->max_estimator_us = estimator_us;
        stats->total_attitude_us += attitude_us;
        if (attitude_us > stats->max_attitude_us) stats->max_attitude_us = attitude_us;
        stats->total_mixer_us += mixer_us;
        if (mixer_us > stats->max_mixer_us) stats->max_mixer_us = mixer_us;

        stats->total_rpm_update_us += timing.rpm_update_us;
        if (timing.rpm_update_us > stats->max_rpm_update_us) stats->max_rpm_update_us = timing.rpm_update_us;
        stats->total_rpm_apply_us += timing.rpm_apply_us;
        if (timing.rpm_apply_us > stats->max_rpm_apply_us) stats->max_rpm_apply_us = timing.rpm_apply_us;
        stats->total_sdft_push_us += timing.sdft_push_us;
        if (timing.sdft_push_us > stats->max_sdft_push_us) stats->max_sdft_push_us = timing.sdft_push_us;
        stats->total_sdft_scan_us += timing.sdft_scan_us;
        if (timing.sdft_scan_us > stats->max_sdft_scan_us) stats->max_sdft_scan_us = timing.sdft_scan_us;
        stats->total_gyro_filter_us += timing.gyro_filter_us;
        if (timing.gyro_filter_us > stats->max_gyro_filter_us) stats->max_gyro_filter_us = timing.gyro_filter_us;
        stats->total_pid_us += timing.pid_us;
        if (timing.pid_us > stats->max_pid_us) stats->max_pid_us = timing.pid_us;
        stats->total_rates_us += timing.rates_us;
        if (timing.rates_us > stats->max_rates_us) stats->max_rates_us = timing.rates_us;

        stats->total_acquisition_us += acquisition_us;
        stats->total_control_us += control_us;
        stats->total_work_us += total_us;
        if (acquisition_us > stats->max_acquisition_us)
            stats->max_acquisition_us = acquisition_us;
        if (control_us > stats->max_control_us)
            stats->max_control_us = control_us;
        if (total_us > stats->max_total_us)
            stats->max_total_us = total_us;

        stats->block_work_us += total_us;
        if (++block_samples >= 64u) {
            if (stats->block_work_us > stats->max_block_work_us) {
                stats->max_block_work_us = stats->block_work_us;
                stats->max_block_samples = block_samples;
            }
            stats->block_work_us = 0u;
            block_samples = 0u;
        }

        const uint32_t diag_start = time_us_32();
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            q16_16 notch_input = 0;
            q16_16 notch_output = 0;
            bool active = false;
            (void)attitude_get_dynamic_notch_diagnostic(
                axis, &stats->candidate_hz[axis], &stats->center_hz[axis],
                &active, &notch_input, &notch_output);
            stats->active[axis] = active;
            if (samples >= LOOP_DIAG_SETTLE_SAMPLES && active) {
                const int32_t in_q8 = notch_input / 256;
                const int32_t out_q8 = notch_output / 256;
                const uint32_t in_abs = (uint32_t)(in_q8 < 0 ? -in_q8 : in_q8);
                const uint32_t out_abs = (uint32_t)(out_q8 < 0 ? -out_q8 : out_q8);
                stats->input_sq_q8[axis] += (uint64_t)in_abs * in_abs;
                stats->output_sq_q8[axis] += (uint64_t)out_abs * out_abs;
                if (injected_hz > 0.0f) {
                    const int32_t ref_sin_q15 = (int32_t)lrintf(tone_sample_sin[axis] * 32767.0f);
                    const int32_t ref_cos_q15 = (int32_t)lrintf(tone_sample_cos[axis] * 32767.0f);
                    stats->tone_input_sin_q23[axis] += (int64_t)in_q8 * ref_sin_q15;
                    stats->tone_input_cos_q23[axis] += (int64_t)in_q8 * ref_cos_q15;
                    stats->tone_output_sin_q23[axis] += (int64_t)out_q8 * ref_sin_q15;
                    stats->tone_output_cos_q23[axis] += (int64_t)out_q8 * ref_cos_q15;
                }
                ++stats->active_samples[axis];
            }
        }

        const uint32_t diag_us = time_us_32() - diag_start;
        stats->total_diag_us += diag_us;
        if (diag_us > stats->max_diag_us) stats->max_diag_us = diag_us;

        ++samples;
        ++stats->samples;
    }

    if (block_samples != 0u && stats->block_work_us > stats->max_block_work_us) {
        stats->max_block_work_us = stats->block_work_us;
        stats->max_block_samples = block_samples;
    }

    /* Collect callbacks that arrived after the final acquired sample. */
    const loop_diag_drdy_snapshot_t final_drdy = loop_diag_take_drdy_snapshot();
    const uint32_t final_pending = pending_drdy_events + final_drdy.pending_count;
    if (final_pending > stats->max_drdy_pending)
        stats->max_drdy_pending = final_pending;
    *drdy_seen += final_drdy.pending_count;

    stats->stage_elapsed_us = time_us_32() - stage_start_us;
    stats->callback_count = final_drdy.total_count - drdy_start_count;
    if (timeout) {
        loop_diag_printf("ERROR: DRDY timeout; stage aborted after %lu/%lu samples.\r\n",
                         (unsigned long)samples, (unsigned long)stage_samples);
    }
}

static void loop_diag_report_stage(const char *name,
                                   float injected_hz,
                                   const loop_diag_stats_t *stats)
{
    const float count = (float)(stats->samples ? stats->samples : 1u);
    const float acquisition_avg = (float)stats->total_acquisition_us / count;
    const float control_avg = (float)stats->total_control_us / count;
    const float total_avg = (float)stats->total_work_us / count;
    const float block_avg = (float)stats->max_block_work_us /
                                (float)(stats->max_block_samples ? stats->max_block_samples : 1u);
    const float diag_avg = (float)stats->total_diag_us / count;
    const float callback_rate = stats->stage_elapsed_us != 0u
        ? (float)stats->callback_count * 1000000.0f / (float)stats->stage_elapsed_us : 0.0f;
    const float control_rate = stats->stage_elapsed_us != 0u
        ? (float)stats->samples * 1000000.0f / (float)stats->stage_elapsed_us : 0.0f;
    const float skipped_percent = stats->callback_count != 0u
        ? (float)stats->skipped_callback_events * 100.0f / (float)stats->callback_count : 0.0f;

    loop_diag_printf("\r\n[%s] Injected tone: %.1f Hz, amplitude %.2f rad/s\r\n",
                     name, injected_hz, injected_hz > 0.0f
                         ? LOOP_DIAG_TONE_AMPLITUDE_RAD_S : 0.0f);
    loop_diag_printf("Samples=%lu; acquisition %.2f us avg (max %lu); control+estimator+PID+dynamic-notch+mixer %.2f us avg (max %lu)\r\n",
                     (unsigned long)stats->samples, acquisition_avg,
                     (unsigned long)stats->max_acquisition_us, control_avg,
                     (unsigned long)stats->max_control_us);
    loop_diag_printf("Combined acquisition + CRSF + control work %.2f us avg, %lu us max; 64-sample block avg %.2f us (%.1f%% of %u us)\r\n",
                     total_avg, (unsigned long)stats->max_total_us, block_avg,
                     block_avg * 100.0f / (float)TARGET_LOOP_US,
                     (unsigned)TARGET_LOOP_US);
    loop_diag_printf("Control p99/p99.9=%lu/%lu us; combined p99/p99.9=%lu/%lu us (1 us bins; 1024 means >=1024 us)\r\n",
                     (unsigned long)loop_diag_percentile_us(loop_diag_control_hist, stats->samples, 990u),
                     (unsigned long)loop_diag_percentile_us(loop_diag_control_hist, stats->samples, 999u),
                     (unsigned long)loop_diag_percentile_us(loop_diag_total_hist, stats->samples, 990u),
                     (unsigned long)loop_diag_percentile_us(loop_diag_total_hist, stats->samples, 999u));
    loop_diag_printf("Stage wall time=%lu us; DRDY callbacks=%lu (%.1f Hz); control samples=%lu (%.1f Hz)\r\n",
                     (unsigned long)stats->stage_elapsed_us,
                     (unsigned long)stats->callback_count, callback_rate,
                     (unsigned long)stats->samples, control_rate);
    loop_diag_printf("FIFO service calls=%lu; packets consumed=%lu; zero-packet calls=%lu; max backlog snapshot=%lu packets; backlog remained after service=%lu times; overflow=%lu\\r\\n",
                     (unsigned long)stats->fifo_service_calls,
                     (unsigned long)stats->fifo_packets_read,
                     (unsigned long)stats->fifo_zero_packet_calls,
                     (unsigned long)stats->max_fifo_backlog,
                     (unsigned long)stats->fifo_backlog_events,
                     (unsigned long)stats->fifo_overflow_events);
    loop_diag_printf("Control sample period avg/max=%lu/%lu us; WFE idle wait total=%lu us (%lu calls, max %lu us)\\r\\n",
                     (unsigned long)(stats->samples > 1u ? stats->control_period_total_us / (stats->samples - 1u) : 0u),
                     (unsigned long)stats->control_period_max_us,
                     (unsigned long)stats->idle_wait_total_us,
                     (unsigned long)stats->idle_wait_calls,
                     (unsigned long)stats->idle_wait_max_us);
    loop_diag_printf("DRDY notifications=%lu; coalesced IRQ callbacks=%lu (%.2f%%); notifications are not skipped FIFO samples\\r\\n",
                     (unsigned long)stats->callback_count,
                     (unsigned long)stats->skipped_callback_events, skipped_percent);
    loop_diag_printf("Post-control diagnostic overhead %.2f us avg (max %lu us)\r\n",
                     diag_avg, (unsigned long)stats->max_diag_us);
    loop_diag_printf("Stages avg/max us: estimator %.2f/%lu, attitude %.2f/%lu, mixer %.2f/%lu\r\n",
                     (double)stats->total_estimator_us / count, (unsigned long)stats->max_estimator_us,
                     (double)stats->total_attitude_us / count, (unsigned long)stats->max_attitude_us,
                     (double)stats->total_mixer_us / count, (unsigned long)stats->max_mixer_us);
    loop_diag_printf("Sub-stages avg/max us: RPM update %.2f/%lu, RPM apply %.2f/%lu, SDFT push %.2f/%lu, SDFT scan %.2f/%lu\r\n",
                     (double)stats->total_rpm_update_us / count, (unsigned long)stats->max_rpm_update_us,
                     (double)stats->total_rpm_apply_us / count, (unsigned long)stats->max_rpm_apply_us,
                     (double)stats->total_sdft_push_us / count, (unsigned long)stats->max_sdft_push_us,
                     (double)stats->total_sdft_scan_us / count, (unsigned long)stats->max_sdft_scan_us);
    loop_diag_printf("Sub-stages avg/max us: gyro filters %.2f/%lu, PID %.2f/%lu, rates %.2f/%lu\r\n",
                     (double)stats->total_gyro_filter_us / count, (unsigned long)stats->max_gyro_filter_us,
                     (double)stats->total_pid_us / count, (unsigned long)stats->max_pid_us,
                     (double)stats->total_rates_us / count, (unsigned long)stats->max_rates_us);
    loop_diag_printf("CRSF parser: %.3f us/call avg, %lu us max/call; %.2f us/control interval avg (%lu max), calls=%lu, valid RC frames=%lu\r\n",
                     stats->crsf_update_calls != 0u
                         ? (double)stats->total_crsf_us / (double)stats->crsf_update_calls : 0.0,
                     (unsigned long)stats->max_crsf_call_us,
                     (double)stats->total_crsf_us / count, (unsigned long)stats->max_crsf_us,
                     (unsigned long)stats->crsf_update_calls,
                     (unsigned long)stats->crsf_valid_frames);
    loop_diag_printf("DRDY service batches=%lu; multi-event batches=%lu; coalesced notifications=%lu (%.2f%%); missed control ticks=%lu; max pending=%lu; service gap avg/max=%lu/%lu us\r\n",
                     (unsigned long)stats->drdy_reads_performed,
                     (unsigned long)stats->multi_event_batches,
                     (unsigned long)stats->skipped_callback_events,
                     skipped_percent,
                     (unsigned long)stats->missed_control_ticks,
                     (unsigned long)stats->max_drdy_pending,
                     (unsigned long)(stats->drdy_reads_performed != 0u
                         ? stats->total_service_gap_us / stats->drdy_reads_performed : 0u),
                     (unsigned long)stats->max_service_gap_us);
    loop_diag_printf("DRDY edge-to-FIFO-service latency avg/max=%lu/%lu us\r\n",
                     (unsigned long)(stats->drdy_reads_performed != 0u ? stats->total_drdy_latency_us / stats->drdy_reads_performed : 0u),
                     (unsigned long)stats->max_drdy_latency_us);
    mpu_acquisition_diag_t acquisition_diag;
    mpu_acquisition_diag_get(&acquisition_diag);
    loop_diag_printf("MPU SPI/DMA reads=%lu total/max=%lu/%lu us; gyro accumulate (SPI included)=%lu calls total/max=%lu/%lu us\r\n",
                     (unsigned long)acquisition_diag.spi_read_calls,
                     (unsigned long)acquisition_diag.spi_read_total_us,
                     (unsigned long)acquisition_diag.spi_read_max_us,
                     (unsigned long)acquisition_diag.gyro_accumulate_calls,
                     (unsigned long)acquisition_diag.gyro_accumulate_total_us,
                     (unsigned long)acquisition_diag.gyro_accumulate_max_us);
    loop_diag_printf("MPU IMU accumulate (SPI included)=%lu calls total/max=%lu/%lu us; conversion=%lu calls total/max=%lu/%lu us\r\n",
                     (unsigned long)acquisition_diag.imu_accumulate_calls,
                     (unsigned long)acquisition_diag.imu_accumulate_total_us,
                     (unsigned long)acquisition_diag.imu_accumulate_max_us,
                     (unsigned long)acquisition_diag.convert_calls,
                     (unsigned long)acquisition_diag.convert_total_us,
                     (unsigned long)acquisition_diag.convert_max_us);
    loop_diag_printf("FIFO stages us: status=%lu (%lu calls), count=%lu (%lu calls), data=%lu (%lu bursts), decode=%lu; packets=%lu\r\n",
                     (unsigned long)acquisition_diag.fifo_status_total_us,
                     (unsigned long)acquisition_diag.fifo_status_calls,
                     (unsigned long)acquisition_diag.fifo_count_total_us,
                     (unsigned long)acquisition_diag.fifo_count_calls,
                     (unsigned long)acquisition_diag.fifo_data_total_us,
                     (unsigned long)acquisition_diag.fifo_data_calls,
                     (unsigned long)acquisition_diag.fifo_decode_total_us,
                     (unsigned long)acquisition_diag.fifo_packets);
    loop_diag_printf("FIFO empty-count reads=%lu; INT_STATUS data-ready on empty=%lu; max residual bytes=%lu\\r\\n",
                     (unsigned long)acquisition_diag.fifo_empty_calls,
                     (unsigned long)acquisition_diag.fifo_empty_data_ready_calls,
                     (unsigned long)acquisition_diag.fifo_empty_max_bytes);

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        if (stats->active_samples[axis] != 0u && stats->input_sq_q8[axis] != 0u) {
            const float ratio = sqrtf((float)stats->output_sq_q8[axis] /
                                      (float)stats->input_sq_q8[axis]);
            const float db = ratio > 0.0f ? 20.0f * log10f(ratio) : -120.0f;
            const double in_sin = (double)stats->tone_input_sin_q23[axis];
            const double in_cos = (double)stats->tone_input_cos_q23[axis];
            const double out_sin = (double)stats->tone_output_sin_q23[axis];
            const double out_cos = (double)stats->tone_output_cos_q23[axis];
            const double tone_in = in_sin * in_sin + in_cos * in_cos;
            const double tone_out = out_sin * out_sin + out_cos * out_cos;
            const float tone_ratio = tone_in > 0.0 ? (float)sqrt(tone_out / tone_in) : 0.0f;
            const float tone_db = tone_ratio > 0.0f ? 20.0f * log10f(tone_ratio) : -120.0f;
            loop_diag_printf("Axis %u: active=%u, SDFT candidate=%.1f Hz, notch center=%.1f Hz, total RMS ratio=%.4f (%+.1f dB), injected-tone ratio=%.4f (%+.1f dB)\r\n",
                             (unsigned)(axis + 1u), stats->active[axis] ? 1u : 0u,
                             stats->candidate_hz[axis], stats->center_hz[axis],
                             (double)ratio, (double)db, (double)tone_ratio, (double)tone_db);
        } else {
            loop_diag_printf("Axis %u: active=%u, SDFT candidate=%.1f Hz, notch center=%.1f Hz, attenuation N/A (no active samples)\r\n",
                             (unsigned)(axis + 1u), stats->active[axis] ? 1u : 0u,
                             stats->candidate_hz[axis], stats->center_hz[axis]);
        }
    }
}

void control_loop_diagnostic_run(void)
{
    const uint32_t connect_deadline = time_us_32() + 15000000u;
    while (!msp_usb_is_connected() &&
           (int32_t)(time_us_32() - connect_deadline) < 0) {
        tight_loop_contents();
    }

    loop_diag_printf("\r\n=== CONTROL LOOP + DYNAMIC NOTCH DIAGNOSTIC ===\r\n");
    loop_diag_printf("Core 0: %lu MHz; control rate %u Hz; budget %u us; SDFT window %u samples.\r\n",
                     (unsigned long)(SYS_CLOCK_KHZ / 1000u),
                     (unsigned)LOOP_FREQ_HZ, (unsigned)TARGET_LOOP_US,
                     (unsigned)DYN_SDFT_WINDOW);
    loop_diag_printf("Real MPU FIFO + live CRSF DMA parser (synthetic full-range RC sweep to force rate-table cache misses) + injected gyro tones. DShot is NOT initialized.\r\n");
    loop_diag_printf("RPM_MAX_LOAD synthesizes four motor speeds to activate all 12 RPM notches; no ESC is driven.\r\n");
    loop_diag_printf("Tone sweep includes 300/325/375/400/420 Hz and 425 Hz (above configured max) to characterize SDFT bias and range rejection.\r\n");
    loop_diag_printf("Dynamic Notch: %u..%u Hz, Q=%.2f, update every %u samples, threshold %.3f rad/s.\r\n",
                     (unsigned)DYNAMIC_NOTCH_MIN_HZ,
                     (unsigned)DYNAMIC_NOTCH_MAX_HZ,
                     (double)DYNAMIC_NOTCH_Q,
                     (unsigned)DYNAMIC_NOTCH_UPDATE_DIV,
                     (double)DYNAMIC_NOTCH_MIN_AMPLITUDE_Q16 / 65536.0);
    loop_diag_printf("Keep the frame still and REMOVE ALL PROPELLERS. No motor output code is initialized.\r\n");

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
    if (!mpu_init(&cfg)) {
        loop_diag_printf("ERROR: MPU init failed (WHO_AM_I=0x%02X). Diagnostic stopped.\r\n",
                         mpu_get_who_am_i());
        return;
    }

    const uint32_t irq_state = save_and_disable_interrupts();
    loop_diag_drdy_count = 0u;
    loop_diag_drdy_pending = 0u;
    loop_diag_first_pending_edge_us = 0u;
    restore_interrupts(irq_state);
    mpu_enable_drdy();
    mpu_enable_fifo();
    gpio_set_irq_enabled_with_callback(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE,
                                       true, &loop_diag_gpio_callback);

    crsf_init();
    attitude_init();
    attitude_set_mode(FLIGHT_MODE_ACRO);
    mixer_init();

    uint32_t drdy_seen = loop_diag_take_drdy_snapshot().total_count;
    uint8_t decimation_group = 0u;
    uint32_t last_sample_us = time_us_32();
    int64_t estimate_accel_sum[3] = {0};
    int64_t estimate_gyro_sum[3] = {0};
    float estimate_dt_sum = 0.0f;
    uint8_t estimate_count = 0u;

    static const struct {
        const char *name;
        float frequency_hz;
        bool rpm_max_load;
        bool dynamic_notch_enabled;
    } stages[] = {
        {"BASELINE", 0.0f, false, true},
        {"BASELINE_NO_DYNAMIC_NOTCH", 0.0f, false, false},
        {"RPM_MAX_LOAD", 0.0f, true, true},
        {"TONE_180", 180.0f, false, true},
        {"TONE_250", 250.0f, false, true},
        {"TONE_300", 300.0f, false, true},
        {"TONE_325", 325.0f, false, true},
        {"TONE_350", 350.0f, false, true},
        {"TONE_375", 375.0f, false, true},
        {"TONE_400", 400.0f, false, true},
        {"TONE_420", 420.0f, false, true},
        {"TONE_425_OUT_OF_RANGE", 425.0f, false, true}
    };
    static const float synthetic_motor_hz[4] = {87.0f, 93.0f, 101.0f, 109.0f};

    for (uint8_t stage = 0u;
         stage < (uint8_t)(sizeof(stages) / sizeof(stages[0]));
         ++stage) {
        mpu_enable_fifo();
        const loop_diag_drdy_snapshot_t stage_irq = loop_diag_take_drdy_snapshot();
        drdy_seen = stage_irq.total_count;
        decimation_group = 0u;
        estimate_count = 0u;
        estimate_dt_sum = 0.0f;
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            estimate_accel_sum[axis] = 0;
            estimate_gyro_sum[axis] = 0;
        }
        last_sample_us = time_us_32();
        attitude_set_diagnostic_dynamic_notch_enabled(
            stages[stage].dynamic_notch_enabled);
        for (uint8_t motor = 0u; motor < 4u; ++motor) {
            const float mech_hz = stages[stage].rpm_max_load
                ? synthetic_motor_hz[motor] : 0.0f;
            /* Synthetic eRPM activates all 12 RPM notches; no ESC is driven. */
            attitude_set_motor_hz(motor, true, mech_hz);
        }
        loop_diag_stats_t stats;
        memset(&stats, 0, sizeof(stats));
        mpu_acquisition_diag_reset();
        memset(loop_diag_control_hist, 0, sizeof(loop_diag_control_hist));
        memset(loop_diag_total_hist, 0, sizeof(loop_diag_total_hist));
        loop_diag_printf("\r\nCollecting stage %s (%lu control samples)...\r\n",
                         stages[stage].name,
                         (unsigned long)LOOP_DIAG_STAGE_SAMPLES);
        loop_diag_run_stage(stages[stage].frequency_hz,
                            LOOP_DIAG_STAGE_SAMPLES,
                            LOOP_DIAG_DRDY_TIMEOUT_US,
                            &drdy_seen, &decimation_group, &last_sample_us,
                            estimate_accel_sum, estimate_gyro_sum,
                            &estimate_dt_sum, &estimate_count, &stats);
        loop_diag_report_stage(stages[stage].name,
                               stages[stage].frequency_hz, &stats);
    }

    gpio_set_irq_enabled(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE, false);
    loop_diag_printf("\r\n=== END: diagnostic idle; CRSF parser was active; no motor output was started ===\r\n");
    for (;;) tight_loop_contents();
}

#else

void control_loop_diagnostic_run(void)
{
}

#endif
