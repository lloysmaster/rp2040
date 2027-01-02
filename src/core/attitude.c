#include <stddef.h>
#include <math.h>
#include "pico.h"
#include "pico/time.h"
#include "attitude.h"
#include "control/pid.h"
#include "control/pid_saturation.h"
#include "control/iterm_throttle.h"
#include "control/rates.h"
#include "control/mixer.h"
#include "control/gyro_filter.h"
#include "control/dynamic_sdft.h"
#include "hal/esc/dshot.h"
#include "config/config.h"
#include "config/parameter_limits.h"

// El filtro RPM necesita la telemetría eRPM: solo existe con DShot bidireccional.
#if DSHOT_BIDIRECTIONAL
#include "control/rpm_filter.h"
#endif

_Static_assert(RC_BASE_RATE_DPS * RC_RATE / (1.0f - RC_SUPER_RATE) < 0.85f * GYRO_FULL_SCALE_DPS,
               "Rate maximo demasiado cerca del fondo de escala del giro");

static pid_t roll_pid;
static pid_t pitch_pid;
static pid_t yaw_pid;
static bool attitude_ready = false;
static bool runtime_armed = false;
static iterm_throttle_state_t iterm_throttle_state = { false };
#if CONTROL_LOOP_DIAGNOSTIC_MODE
static bool diagnostic_dynamic_notch_enabled = true;
#endif
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
static attitude_loop_timing_t attitude_loop_timing;
static attitude_estimator_timing_t attitude_estimator_timing;
#endif

void attitude_get_estimator_timing(attitude_estimator_timing_t *timing) {
    if (timing == NULL) return;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    *timing = attitude_estimator_timing;
#else
    *timing = (attitude_estimator_timing_t){0};
#endif
}

void attitude_get_loop_timing(attitude_loop_timing_t *timing) {
    if (timing == NULL) return;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    *timing = attitude_loop_timing;
#else
    *timing = (attitude_loop_timing_t){0};
#endif
}
static flight_mode_t current_mode = FLIGHT_MODE_STABILIZED;
static pt1_t gyro_pt1[3];
static biquad_t gyro_lpf2[3];
static uint16_t runtime_gyro_lpf1_hz = GYRO_PT1_CUTOFF_HZ;
static uint16_t runtime_gyro_lpf2_hz = GYRO_LPF2_CUTOFF_HZ;
static uint16_t runtime_dterm_lpf_hz = PID_D_FILTER_CUTOFF_HZ;
static uint16_t runtime_dynamic_notch_q_x100 = (uint16_t)(DYNAMIC_NOTCH_Q * 100.0f + 0.5f);
static float runtime_dynamic_notch_q = DYNAMIC_NOTCH_Q;
static uint16_t runtime_dynamic_notch_min_hz = DYNAMIC_NOTCH_MIN_HZ;
static uint16_t runtime_dynamic_notch_max_hz = DYNAMIC_NOTCH_MAX_HZ;
#if DYNAMIC_NOTCH_ENABLED
typedef struct {
    uint32_t candidate_hz_q16;
    float center_hz;
    uint8_t stable_scans;
    uint8_t missed_scans;
    uint8_t active;
} dynamic_notch_axis_state_t;

static dyn_sdft_axis_t dynamic_sdft[DYN_SDFT_AXIS_COUNT];
static biquad_t dynamic_notch[DYN_SDFT_AXIS_COUNT];
static dynamic_notch_axis_state_t dynamic_notch_state[DYN_SDFT_AXIS_COUNT];
static uint32_t dynamic_notch_update_accumulator;
static uint8_t dynamic_notch_next_axis;
#define DYNAMIC_NOTCH_RELEASE_SCANS 8u
#if CONTROL_LOOP_DIAGNOSTIC_MODE
static q16_16 dynamic_notch_diag_input[DYN_SDFT_AXIS_COUNT];
static q16_16 dynamic_notch_diag_output[DYN_SDFT_AXIS_COUNT];
#endif
#endif

// Estado de Anti-Gravity. El throttle CRSF cambia a la cadencia del receptor,
// no a la frecuencia del bucle PID.
static uint16_t anti_gravity_last_throttle = 0xFFFFu;
static float anti_gravity_remaining_s = 0.0f;
static bool runtime_anti_gravity_enabled = (ANTI_GRAVITY_ENABLED != 0);
static uint16_t runtime_anti_gravity_throttle_delta = ANTI_GRAVITY_THROTTLE_DELTA;
static uint16_t runtime_anti_gravity_boost_milli =
    (uint16_t)(ANTI_GRAVITY_I_BOOST * 1000.0f + 0.5f);
static uint16_t runtime_anti_gravity_decay_ms =
    (uint16_t)(ANTI_GRAVITY_DECAY_S * 1000.0f);
/* Precomputed on configuration changes: no runtime float division in PID loop. */
static float runtime_anti_gravity_decay_s = ANTI_GRAVITY_DECAY_S;
static float runtime_anti_gravity_inv_decay_s = 1.0f / ANTI_GRAVITY_DECAY_S;
static float runtime_anti_gravity_boost_delta = ANTI_GRAVITY_I_BOOST - 1.0f;

#if DSHOT_BIDIRECTIONAL
static rpm_filter_t rpm_filter;
static float motor_hz_last[RPM_FILTER_MOTORS];
static uint16_t motor_hz_age[RPM_FILTER_MOTORS];
#endif

static pid_t * const axis_pid[3] = { &roll_pid, &pitch_pid, &yaw_pid };
static float ff_gain[3] = { ATT_FF_ROLL, ATT_FF_PITCH, ATT_FF_YAW };
// Tope de la contribución FF de cada eje
static float ff_max[3]  = { FC_ROLL_MAX_FF, FC_PITCH_MAX_FF, FC_YAW_MAX_FF };
static uint8_t runtime_iterm_relax_mask = (ITERM_RELAX_MODE == 1 ? 0x03u : (ITERM_RELAX_MODE == 2 ? 0x07u : 0u));
static float runtime_iterm_relax_rate = ITERM_RELAX_SETPOINT_RATE_RAD_S;

// Ángulos estimados en radianes (referencia para la telemetría)
static float angle_roll = 0.0f;
static float angle_pitch = 0.0f;
static float angle_yaw = 0.0f;
/* Euler angles are telemetry outputs, not control-loop feedback. */
static uint8_t attitude_euler_update_divider = 0u;

/* Cuaternión mundo->cuerpo: w, x, y, z. */
static float attitude_q[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
/* Q16.16 body-axis rotation matrix, prepared outside the 2 kHz control path. */
static int32_t board_alignment_matrix_q16[3][3] = {
    { 65536, 0, 0 }, { 0, 65536, 0 }, { 0, 0, 65536 }
};
static int16_t board_alignment_degrees[3] = { 0, 0, 0 };

static void __not_in_flash_func(board_alignment_rotate)(const q16_16 input[3], q16_16 output[3])
{
    for (uint8_t row = 0u; row < 3u; ++row) {
        int64_t sum = 0;
        for (uint8_t col = 0u; col < 3u; ++col)
            sum += (int64_t)board_alignment_matrix_q16[row][col] * input[col];
        output[row] = (q16_16)(sum >> 16);
    }
}


#define PI_F 3.14159265359f

#if GYRO_STATIC_NOTCH_HZ > 0
static biquad_t gyro_notch[3];
#endif

static float __not_in_flash_func(q16_to_float)(q16_16 value) {
    return (float)value / 65536.0f;
}

void attitude_set_mixer_saturation(uint8_t saturation_mask) {
    const int8_t roll_dir = pid_saturation_direction(
        saturation_mask, MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG);
    const int8_t pitch_dir = pid_saturation_direction(
        saturation_mask, MIXER_SAT_PITCH_POS, MIXER_SAT_PITCH_NEG);
    const int8_t yaw_dir = pid_saturation_direction(
        saturation_mask, MIXER_SAT_YAW_POS, MIXER_SAT_YAW_NEG);
    pid_set_mixer_saturation(&roll_pid, roll_dir);
    pid_set_mixer_saturation(&pitch_pid, pitch_dir);
    pid_set_mixer_saturation(&yaw_pid, yaw_dir);
}

void attitude_reset_derivative_state(void) {
    pid_reset_derivative_state(&roll_pid);
    pid_reset_derivative_state(&pitch_pid);
    pid_reset_derivative_state(&yaw_pid);
}

void attitude_reset_pids(void) {
    pid_reset(&roll_pid);
    pid_reset(&pitch_pid);
    pid_reset(&yaw_pid);
    iterm_throttle_state.throttle_raised = false;
    // El filtro del giro no se resetea acá: sigue corriendo estando desarmado.
}

void attitude_set_armed(bool armed) {
    runtime_armed = armed;
    if (!armed) {
        iterm_throttle_state.throttle_raised = false;
    }
}
bool attitude_get_filter_config(attitude_filter_config_t *config)
{
    if (config == NULL) return false;
    config->gyro_lpf1_hz = runtime_gyro_lpf1_hz;
    config->gyro_lpf2_hz = runtime_gyro_lpf2_hz;
    config->dterm_lpf_hz = runtime_dterm_lpf_hz;
    config->dynamic_notch_q_x100 = runtime_dynamic_notch_q_x100;
    config->dynamic_notch_min_hz = runtime_dynamic_notch_min_hz;
    config->dynamic_notch_max_hz = runtime_dynamic_notch_max_hz;
    return true;
}

bool attitude_set_filter_config(const attitude_filter_config_t *config)
{
    if (config == NULL ||
        !fc_filter_config_valid(config->gyro_lpf1_hz, config->gyro_lpf2_hz,
            config->dterm_lpf_hz, config->dynamic_notch_q_x100,
            config->dynamic_notch_min_hz, config->dynamic_notch_max_hz)) {
        return false;
    }

    /* Coefficients are recalculated only on this disarmed configuration path.
     * The 2 kHz hot path keeps exactly the same number of filter operations. */
    runtime_gyro_lpf1_hz = config->gyro_lpf1_hz;
    runtime_gyro_lpf2_hz = config->gyro_lpf2_hz;
    runtime_dterm_lpf_hz = config->dterm_lpf_hz;
    runtime_dynamic_notch_q_x100 = config->dynamic_notch_q_x100;
    runtime_dynamic_notch_q = (float)config->dynamic_notch_q_x100 * 0.01f;
    runtime_dynamic_notch_min_hz = config->dynamic_notch_min_hz;
    runtime_dynamic_notch_max_hz = config->dynamic_notch_max_hz;

    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        pt1_init(&gyro_pt1[axis], (float)runtime_gyro_lpf1_hz, (float)LOOP_FREQ_HZ);
        biquad_reset(&gyro_lpf2[axis]);
        biquad_set_lowpass(&gyro_lpf2[axis], (float)runtime_gyro_lpf2_hz,
                           (float)LOOP_FREQ_HZ);
        pid_set_d_filter(axis_pid[axis], (float)runtime_dterm_lpf_hz,
                         (float)LOOP_FREQ_HZ);
#if DYNAMIC_NOTCH_ENABLED
        dynamic_notch_state[axis].stable_scans = 0u;
        dynamic_notch_state[axis].missed_scans = 0u;
        dynamic_notch_state[axis].active = 0u;
        dynamic_notch_state[axis].candidate_hz_q16 = 0u;
        dynamic_notch_state[axis].center_hz = 0.0f;
        biquad_reset(&dynamic_notch[axis]);
#endif
    }
    return true;
}

bool attitude_set_rate_config(const rates_config_t *config) {
    return rates_set_config(config);
}

void attitude_get_rate_config(rates_config_t *config) {
    rates_get_config(config);
}

bool attitude_set_anti_gravity_config(bool enabled, uint16_t throttle_delta,
                                      uint16_t boost_milli, uint16_t decay_ms) {
    attitude_msp_tuning_config_t config;
    if (!attitude_get_msp_tuning_config(&config)) return false;
    config.anti_gravity_enabled = enabled;
    config.anti_gravity_throttle_delta = throttle_delta;
    config.anti_gravity_boost_milli = boost_milli;
    config.anti_gravity_decay_ms = decay_ms;
    return attitude_set_msp_tuning_config(&config);
}

void attitude_get_anti_gravity_config(bool *enabled, uint16_t *throttle_delta,
                                      uint16_t *boost_milli, uint16_t *decay_ms) {
    if (enabled != NULL) *enabled = runtime_anti_gravity_enabled;
    if (throttle_delta != NULL) *throttle_delta = runtime_anti_gravity_throttle_delta;
    if (boost_milli != NULL) *boost_milli = runtime_anti_gravity_boost_milli;
    if (decay_ms != NULL) *decay_ms = runtime_anti_gravity_decay_ms;
}

uint8_t attitude_set_pid(uint8_t axis, float kp, float ki, float kd, float kff) {
    if (axis > 2) return PID_STATUS_BAD_AXIS;
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || !isfinite(kff) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f ||
        kff < 0.0f || kff > FC_PID_KFF_MAX) {
        return PID_STATUS_BAD_RANGE;
    }

    /* Quantize once at configuration time, never in the 2 kHz PID path. */
    kp = floorf(kp / FC_PID_PI_STEP + 0.5f) * FC_PID_PI_STEP;
    ki = floorf(ki / FC_PID_PI_STEP + 0.5f) * FC_PID_PI_STEP;
    kd = floorf(kd / FC_PID_D_STEP + 0.5f) * FC_PID_D_STEP;
    ff_gain[axis] = kff;
    // Mismos límites que en attitude_init(); pid_init además resetea el integrador
    switch (axis) {
        case 0: pid_init(&roll_pid,  kp, ki, kd, ROLL_MAX_OUTPUT, ROLL_MAX_I); break;
        case 1: pid_init(&pitch_pid, kp, ki, kd, PITCH_MAX_OUTPUT, PITCH_MAX_I); break;
        case 2: pid_init(&yaw_pid,   kp, ki, kd, YAW_MAX_OUTPUT, YAW_MAX_I); break;
    }
        // pid_init puso kff en 0: se vuelve a aplicar el feedforward de ese eje
    pid_set_d_filter(axis_pid[axis], (float)runtime_dterm_lpf_hz,
                     (float)LOOP_FREQ_HZ);
    pid_set_ff(axis_pid[axis], ff_gain[axis], ff_max[axis]);
pid_set_iterm_relax(axis_pid[axis],
        (runtime_iterm_relax_mask & (uint8_t)(1u << axis)) != 0u,
        runtime_iterm_relax_rate);
    return PID_STATUS_OK;
}
bool attitude_get_pid(uint8_t axis, float *kp, float *ki, float *kd, float *kff) {
    if (axis > 2u) return false;
    const pid_t *pid = axis_pid[axis];
    if (kp != NULL) *kp = pid->kp;
    if (ki != NULL) *ki = pid->ki;
    if (kd != NULL) *kd = pid->kd;
    if (kff != NULL) *kff = pid->kff;
    return true;
}

bool attitude_set_msp_pid_tuning(const uint16_t ff_gain_milli[3],
                                 const uint16_t ff_limit[3],
                                 uint8_t iterm_relax_mask,
                                 uint16_t iterm_relax_rate_dhz) {
    if (ff_gain_milli == NULL || ff_limit == NULL) return false;
    attitude_msp_tuning_config_t config;
    if (!attitude_get_msp_tuning_config(&config)) return false;
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        config.ff_gain_milli[axis] = ff_gain_milli[axis];
        config.ff_limit[axis] = ff_limit[axis];
    }
    config.iterm_relax_mask = iterm_relax_mask;
    config.iterm_relax_rate_dhz = iterm_relax_rate_dhz;
    return attitude_set_msp_tuning_config(&config);
}

bool attitude_get_pid_msp_state(uint8_t axis, uint16_t *ff_gain_milli,
                                uint16_t *ff_limit, bool *iterm_relax_enabled,
                                uint16_t *iterm_relax_rate_dhz,
                                uint16_t *i_gain_boost_milli) {
    if (axis > 2u) return false;
    const pid_t *pid = axis_pid[axis];
    if (ff_gain_milli != NULL) {
        const float value = ff_gain[axis] * 1000.0f + 0.5f;
        *ff_gain_milli = (value > 65535.0f) ? UINT16_MAX :
                         (value > 0.0f ? (uint16_t)value : 0u);
    }
    if (ff_limit != NULL) {
        const float value = ff_max[axis] + 0.5f;
        *ff_limit = (value > 65535.0f) ? UINT16_MAX :
                    (value > 0.0f ? (uint16_t)value : 0u);
    }
    if (iterm_relax_enabled != NULL) *iterm_relax_enabled = pid->iterm_relax_enabled;
    if (iterm_relax_rate_dhz != NULL) {
        const float value = pid->iterm_relax_rate * 10.0f + 0.5f;
        *iterm_relax_rate_dhz = (value > 65535.0f) ? UINT16_MAX :
                                (value > 0.0f ? (uint16_t)value : 0u);
    }
    if (i_gain_boost_milli != NULL) {
        const float value = pid->i_gain_boost * 1000.0f + 0.5f;
        *i_gain_boost_milli = (value > 65535.0f) ? UINT16_MAX :
                              (value > 0.0f ? (uint16_t)value : 0u);
    }
    return true;
}

bool attitude_get_msp_tuning_config(attitude_msp_tuning_config_t *config) {
    if (config == NULL) return false;

    config->iterm_relax_mask = 0u;
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        bool relax_enabled = false;
        if (!attitude_get_pid_msp_state(axis, &config->ff_gain_milli[axis],
                                        &config->ff_limit[axis],
                                        &relax_enabled,
                                        axis == 0u ? &config->iterm_relax_rate_dhz : NULL,
                                        NULL)) {
            return false;
        }
        if (relax_enabled) {
            config->iterm_relax_mask |= (uint8_t)(1u << axis);
        }
    }

    attitude_get_anti_gravity_config(&config->anti_gravity_enabled,
        &config->anti_gravity_throttle_delta,
        &config->anti_gravity_boost_milli,
        &config->anti_gravity_decay_ms);
    return true;
}

bool attitude_set_msp_tuning_config(const attitude_msp_tuning_config_t *config) {
    if (config == NULL ||
        (config->iterm_relax_mask & 0xF8u) != 0u ||
        config->iterm_relax_rate_dhz < FC_PID_ITERM_RELAX_RATE_MIN_DHZ ||
        config->iterm_relax_rate_dhz > FC_PID_ITERM_RELAX_RATE_MAX_DHZ ||
        !fc_anti_gravity_config_valid(config->anti_gravity_throttle_delta,
                                      config->anti_gravity_boost_milli,
                                      config->anti_gravity_decay_ms)) {
        return false;
    }

    const uint16_t axis_limit[3] = {
        (uint16_t)FC_ROLL_MAX_FF,
        (uint16_t)FC_PITCH_MAX_FF,
        (uint16_t)FC_YAW_MAX_FF
    };
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        if (config->ff_gain_milli[axis] > (uint16_t)FC_PID_FF_GAIN_MAX_MILLI ||
            config->ff_limit[axis] == 0u ||
            config->ff_limit[axis] > axis_limit[axis]) {
            return false;
        }
    }

    /* Validate the complete block before mutating any active runtime field. */
    runtime_iterm_relax_mask = config->iterm_relax_mask;
    runtime_iterm_relax_rate = (float)config->iterm_relax_rate_dhz / 10.0f;
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        ff_gain[axis] = (float)config->ff_gain_milli[axis] / 1000.0f;
        ff_max[axis] = (float)config->ff_limit[axis];
        pid_set_ff(axis_pid[axis], ff_gain[axis], ff_max[axis]);
        pid_set_iterm_relax(axis_pid[axis],
            (runtime_iterm_relax_mask & (uint8_t)(1u << axis)) != 0u,
            runtime_iterm_relax_rate);
    }

    runtime_anti_gravity_enabled = config->anti_gravity_enabled;
    runtime_anti_gravity_throttle_delta = config->anti_gravity_throttle_delta;
    runtime_anti_gravity_boost_milli = config->anti_gravity_boost_milli;
    runtime_anti_gravity_decay_ms = config->anti_gravity_decay_ms;
    runtime_anti_gravity_decay_s =
        (float)config->anti_gravity_decay_ms * 0.001f;
    runtime_anti_gravity_inv_decay_s = 1.0f / runtime_anti_gravity_decay_s;
    runtime_anti_gravity_boost_delta =
        (float)config->anti_gravity_boost_milli * 0.001f - 1.0f;
    anti_gravity_remaining_s = 0.0f;
    anti_gravity_last_throttle = 0xFFFFu;
    return true;
}

// Cadena (todas las etapas se alimentan en todos los modos para que el estado
// esté al día):
//   DShot bidireccional: filtro RPM -> [notch estático] -> PT1 -> biquad pasa-bajos
//   DShot normal:                      [notch estático] -> PT1 -> biquad pasa-bajos
// Los coeficientes se calculan una vez para LOOP_FREQ_HZ (el bucle está
// sincronizado con el sensor).
#if DYNAMIC_NOTCH_ENABLED
static void __not_in_flash_func(dynamic_notch_update_axis)(uint8_t axis) {
    dyn_sdft_peak_t peak;
    dynamic_notch_axis_state_t *state = &dynamic_notch_state[axis];
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    uint32_t bins_us = 0u;
    uint32_t interpolation_us = 0u;
    const bool peak_valid = dyn_sdft_get_peak(&dynamic_sdft[axis], &peak,
                                               &bins_us, &interpolation_us);
    attitude_loop_timing.sdft_bins_us += bins_us;
    attitude_loop_timing.sdft_interp_us += interpolation_us;
#else
    const bool peak_valid = dyn_sdft_get_peak(&dynamic_sdft[axis], &peak, NULL, NULL);
#endif

    if (!peak_valid) {
        if (state->missed_scans < DYNAMIC_NOTCH_RELEASE_SCANS)
            ++state->missed_scans;
        if (state->missed_scans >= DYNAMIC_NOTCH_RELEASE_SCANS)
            state->active = 0u;
        return;
    }

    const uint32_t min_hz_q16 = (uint32_t)runtime_dynamic_notch_min_hz << 16;
    const uint32_t max_hz_q16 = (uint32_t)runtime_dynamic_notch_max_hz << 16;
    const uint64_t min_bin_magnitude =
        ((uint64_t)DYNAMIC_NOTCH_MIN_AMPLITUDE_Q16 * DYN_SDFT_WINDOW) / 2u;

    // Rechazar ruido débil y picos fuera de la banda útil del primer prototipo.
    if (peak.frequency_q16 < min_hz_q16 ||
        peak.frequency_q16 > max_hz_q16 ||
        peak.magnitude_squared < min_bin_magnitude * min_bin_magnitude) {
        state->stable_scans = 0u;
        if (state->missed_scans < DYNAMIC_NOTCH_RELEASE_SCANS)
            ++state->missed_scans;
        if (state->missed_scans >= DYNAMIC_NOTCH_RELEASE_SCANS)
            state->active = 0u;
        return;
    }

    state->missed_scans = 0u;
    const uint32_t stability_band_q16 =
        (uint32_t)DYNAMIC_NOTCH_STABILITY_BAND_HZ << 16;
    const int64_t difference =
        (int64_t)peak.frequency_q16 - state->candidate_hz_q16;

    if (state->stable_scans == 0u ||
        difference > (int64_t)stability_band_q16 ||
        difference < -(int64_t)stability_band_q16) {
        state->candidate_hz_q16 = peak.frequency_q16;
        state->stable_scans = 1u;
        return;
    }

    // Suavizado entero del candidato para reducir jitter entre scans.
    state->candidate_hz_q16 = (uint32_t)(
        (int64_t)state->candidate_hz_q16 + difference / 4);
    if (state->stable_scans < DYNAMIC_NOTCH_STABILITY_SCANS) {
        ++state->stable_scans;
    }
    if (state->stable_scans < DYNAMIC_NOTCH_STABILITY_SCANS) {
        return;
    }

    const float target_hz = (float)state->candidate_hz_q16 / 65536.0f;
    if (!state->active) {
        state->center_hz = target_hz;
        biquad_set_notch(&dynamic_notch[axis], state->center_hz,
                         runtime_dynamic_notch_q, (float)LOOP_FREQ_HZ);
        state->active = 1u;
        return;
    }

    float delta_hz = target_hz - state->center_hz;
    if (delta_hz > DYNAMIC_NOTCH_MAX_SLEW_HZ) {
        delta_hz = DYNAMIC_NOTCH_MAX_SLEW_HZ;
    } else if (delta_hz < -DYNAMIC_NOTCH_MAX_SLEW_HZ) {
        delta_hz = -DYNAMIC_NOTCH_MAX_SLEW_HZ;
    }

    // Evita recalcular sin/cos si el centro apenas cambió.
    if (delta_hz >= 1.0f || delta_hz <= -1.0f) {
        state->center_hz += delta_hz;
        biquad_set_notch(&dynamic_notch[axis], state->center_hz,
                         DYNAMIC_NOTCH_Q, (float)LOOP_FREQ_HZ);
    }
}

static void __not_in_flash_func(dynamic_notch_update)(void) {
    /*
     * Preserve the original average scan rate (3 axes / UPDATE_DIV loops),
     * but never scan all axes in the same control iteration. With the
     * default divisor of 4, one axis is scanned on 3 of every 4 loops.
     */
    dynamic_notch_update_accumulator += DYN_SDFT_AXIS_COUNT;
    while (dynamic_notch_update_accumulator >= DYNAMIC_NOTCH_UPDATE_DIV) {
        dynamic_notch_update_accumulator -= DYNAMIC_NOTCH_UPDATE_DIV;
        dynamic_notch_update_axis(dynamic_notch_next_axis);
        if (++dynamic_notch_next_axis >= DYN_SDFT_AXIS_COUNT) {
            dynamic_notch_next_axis = 0u;
        }
    }
}
#endif

bool attitude_get_dynamic_notch_state(uint8_t axis, uint16_t *candidate_dhz,
                                       uint16_t *center_dhz, bool *active)
{
#if DYNAMIC_NOTCH_ENABLED
    if (axis >= DYN_SDFT_AXIS_COUNT) return false;
    const dynamic_notch_axis_state_t *state = &dynamic_notch_state[axis];
    if (candidate_dhz != NULL) {
        const uint32_t value = (state->candidate_hz_q16 * 10u + 32768u) >> 16;
        *candidate_dhz = value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
    }
    if (center_dhz != NULL) {
        const float scaled = state->center_hz * 10.0f + 0.5f;
        *center_dhz = (scaled > 0.0f && scaled < 65536.0f) ? (uint16_t)scaled : 0u;
    }
    if (active != NULL) *active = state->active != 0u;
    return true;
#else
    (void)axis; (void)candidate_dhz; (void)center_dhz; (void)active;
    return false;
#endif
}

static void __not_in_flash_func(apply_sensor_filter)(const q16_16 gyro[3], q16_16 filtered_q[3]) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing = (attitude_loop_timing_t){0};
    uint32_t stage_start_us;
#endif
#if DSHOT_BIDIRECTIONAL
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    stage_start_us = time_us_32();
#endif
    rpm_filter_update(&rpm_filter);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing.rpm_update_us = time_us_32() - stage_start_us;
#endif
#endif
    q16_16 filter_input[3];

    // El detector observa la señal después del RPM Filter y antes de los notches.
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        q16_16 v = gyro[axis];
#if DSHOT_BIDIRECTIONAL
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        stage_start_us = time_us_32();
#endif
        v = rpm_filter_apply(&rpm_filter, axis, v);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        attitude_loop_timing.rpm_apply_us += time_us_32() - stage_start_us;
#endif
#endif
        filter_input[axis] = v;
#if DYNAMIC_NOTCH_ENABLED
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        if (diagnostic_dynamic_notch_enabled) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
            stage_start_us = time_us_32();
#endif
            dyn_sdft_push(&dynamic_sdft[axis], v);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
            attitude_loop_timing.sdft_push_us += time_us_32() - stage_start_us;
#endif
        }
#else
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        stage_start_us = time_us_32();
#endif
        dyn_sdft_push(&dynamic_sdft[axis], v);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        attitude_loop_timing.sdft_push_us += time_us_32() - stage_start_us;
#endif
#endif
#endif
    }

#if DYNAMIC_NOTCH_ENABLED
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    if (diagnostic_dynamic_notch_enabled) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        stage_start_us = time_us_32();
#endif
        dynamic_notch_update();
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        attitude_loop_timing.sdft_scan_us = time_us_32() - stage_start_us;
        const uint32_t measured_parts = attitude_loop_timing.sdft_bins_us +
                                        attitude_loop_timing.sdft_interp_us;
        attitude_loop_timing.sdft_other_us =
            attitude_loop_timing.sdft_scan_us > measured_parts
                ? attitude_loop_timing.sdft_scan_us - measured_parts : 0u;
#endif
    }
#else
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    stage_start_us = time_us_32();
#endif
    dynamic_notch_update();
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing.sdft_scan_us = time_us_32() - stage_start_us;
    const uint32_t measured_parts = attitude_loop_timing.sdft_bins_us +
                                    attitude_loop_timing.sdft_interp_us;
    attitude_loop_timing.sdft_other_us =
        attitude_loop_timing.sdft_scan_us > measured_parts
            ? attitude_loop_timing.sdft_scan_us - measured_parts : 0u;
#endif
#endif
#endif

#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    stage_start_us = time_us_32();
#endif
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        q16_16 v = filter_input[axis];
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        dynamic_notch_diag_input[axis] = v;
#endif
#if DYNAMIC_NOTCH_ENABLED
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        if (diagnostic_dynamic_notch_enabled && dynamic_notch_state[axis].active) {
            v = biquad_apply(&dynamic_notch[axis], v);
        }
#else
        if (dynamic_notch_state[axis].active) {
            v = biquad_apply(&dynamic_notch[axis], v);
        }
#endif
#endif
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        dynamic_notch_diag_output[axis] = v;
#endif
#if GYRO_STATIC_NOTCH_HZ > 0
        v = biquad_apply(&gyro_notch[axis], v);
#endif
        const q16_16 lp = biquad_apply(
            &gyro_lpf2[axis], pt1_apply(&gyro_pt1[axis], v));
        filtered_q[axis] = (current_mode == FLIGHT_MODE_KALMAN) ? gyro[axis] : lp;
    }
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing.gyro_filter_us = time_us_32() - stage_start_us;
#endif
}

#if CONTROL_LOOP_DIAGNOSTIC_MODE
void attitude_set_diagnostic_dynamic_notch_enabled(bool enabled) {
#if DYNAMIC_NOTCH_ENABLED
    if (diagnostic_dynamic_notch_enabled == enabled) return;
    diagnostic_dynamic_notch_enabled = enabled;
    dynamic_notch_update_accumulator = 0u;
    dynamic_notch_next_axis = 0u;
    for (uint8_t axis = 0u; axis < DYN_SDFT_AXIS_COUNT; ++axis) {
        dyn_sdft_init(&dynamic_sdft[axis], LOOP_FREQ_HZ);
        biquad_reset(&dynamic_notch[axis]);
        dynamic_notch_state[axis] = (dynamic_notch_axis_state_t){0};
        dynamic_notch_diag_input[axis] = 0;
        dynamic_notch_diag_output[axis] = 0;
    }
#else
    (void)enabled;
#endif
}

bool attitude_get_dynamic_notch_diagnostic(uint8_t axis,
                                           float *candidate_hz,
                                           float *center_hz,
                                           bool *active,
                                           q16_16 *notch_input,
                                           q16_16 *notch_output)
{
#if DYNAMIC_NOTCH_ENABLED
    if (axis >= DYN_SDFT_AXIS_COUNT) return false;
    const dynamic_notch_axis_state_t *state = &dynamic_notch_state[axis];
    if (candidate_hz != NULL) {
        *candidate_hz = (float)state->candidate_hz_q16 / 65536.0f;
    }
    if (center_hz != NULL) *center_hz = state->center_hz;
    if (active != NULL) *active = state->active != 0u;
    if (notch_input != NULL) *notch_input = dynamic_notch_diag_input[axis];
    if (notch_output != NULL) *notch_output = dynamic_notch_diag_output[axis];
    return true;
#else
    (void)axis; (void)candidate_hz; (void)center_hz; (void)active;
    (void)notch_input; (void)notch_output;
    return false;
#endif
}
#endif

// Con DShot normal no hay RPM: la función existe para no cambiar la API, pero
// no hace nada.
void attitude_set_motor_hz(uint8_t motor, bool valid, float mech_hz) {
#if DSHOT_BIDIRECTIONAL
    if (motor >= RPM_FILTER_MOTORS) return;
    if (valid && isfinite(mech_hz)) {
        motor_hz_last[motor] = mech_hz;
        motor_hz_age[motor] = 0;
    } else if (motor_hz_age[motor] < RPM_HOLD_SAMPLES) {
        ++motor_hz_age[motor];
    } else {
        motor_hz_last[motor] = 0.0f;   // sin telemetría: deja de filtrarse
    }
    rpm_filter_set_motor_hz(&rpm_filter, motor, motor_hz_last[motor]);
#else
    (void)motor;
    (void)valid;
    (void)mech_hz;
#endif
}

void attitude_init(void) {
    runtime_armed = false;
    iterm_throttle_state.throttle_raised = false;
    rates_init(RC_BASE_RATE_DPS, RC_RATE, RC_EXPO, RC_SUPER_RATE);
    pid_init(&roll_pid, ROLL_KP, ROLL_KI, ROLL_KD, ROLL_MAX_OUTPUT, ROLL_MAX_I);
    pid_init(&pitch_pid, PITCH_KP, PITCH_KI, PITCH_KD, PITCH_MAX_OUTPUT, PITCH_MAX_I);
    pid_init(&yaw_pid, YAW_KP, YAW_KI, YAW_KD, YAW_MAX_OUTPUT, YAW_MAX_I);
    anti_gravity_last_throttle = 0xFFFFu;
    anti_gravity_remaining_s = 0.0f;
    for (int i = 0; i < 3; ++i) {
        pid_set_ff(axis_pid[i], ff_gain[i], ff_max[i]);
pid_set_iterm_relax(axis_pid[i],
            (runtime_iterm_relax_mask & (uint8_t)(1u << i)) != 0u,
            runtime_iterm_relax_rate);
    }
#if DYNAMIC_NOTCH_ENABLED
    dynamic_notch_update_accumulator = 0u;
    dynamic_notch_next_axis = 0u;
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    diagnostic_dynamic_notch_enabled = true;
#endif
    for (uint8_t axis = 0u; axis < DYN_SDFT_AXIS_COUNT; ++axis) {
        dyn_sdft_init(&dynamic_sdft[axis], LOOP_FREQ_HZ);
        biquad_reset(&dynamic_notch[axis]);
        dynamic_notch_state[axis] = (dynamic_notch_axis_state_t){0};
    }
#endif
    for (int i = 0; i < 3; ++i) {
        pt1_init(&gyro_pt1[i], (float)runtime_gyro_lpf1_hz, (float)LOOP_FREQ_HZ);
        biquad_reset(&gyro_lpf2[i]);
        biquad_set_lowpass(&gyro_lpf2[i], (float)runtime_gyro_lpf2_hz, (float)LOOP_FREQ_HZ);
#if GYRO_STATIC_NOTCH_HZ > 0
        biquad_reset(&gyro_notch[i]);
        biquad_set_notch(&gyro_notch[i], (float)GYRO_STATIC_NOTCH_HZ,
                         GYRO_STATIC_NOTCH_Q, (float)LOOP_FREQ_HZ);
#endif
    }
#if DSHOT_BIDIRECTIONAL
    rpm_filter_init(&rpm_filter, (float)LOOP_FREQ_HZ, RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&rpm_filter, 0, RPM_FILTER_Q_H1);  // rotación / desbalance
    rpm_filter_set_harmonic_q(&rpm_filter, 1, RPM_FILTER_Q_H2);  // paso de pala
    rpm_filter_set_harmonic_q(&rpm_filter, 2, RPM_FILTER_Q_H3);
    for (int m = 0; m < RPM_FILTER_MOTORS; ++m) {
        motor_hz_last[m] = 0.0f;
        motor_hz_age[m] = RPM_HOLD_SAMPLES;
    }
#endif
    angle_roll = 0.0f;
    angle_pitch = 0.0f;
    angle_yaw = 0.0f;
    attitude_euler_update_divider = 0u;
    attitude_q[0] = 1.0f;
    attitude_q[1] = 0.0f;
    attitude_q[2] = 0.0f;
    attitude_q[3] = 0.0f;
    attitude_ready = true;
}

void attitude_set_mode(flight_mode_t mode) {
    current_mode = mode;
}

flight_mode_t attitude_get_mode(void) {
    return current_mode;
}

void attitude_estimate(const q16_16 accel[3], const q16_16 gyro[3], float dt_s) {
    if (accel == NULL || gyro == NULL || !isfinite(dt_s) ||
        dt_s <= 0.0f || dt_s > 0.05f) {
        return;
    }

    /*
     * q representa la rotación mundo->cuerpo. El MPU entrega el vector de
     * fuerza específica apuntando hacia arriba: en reposo es (0, 0, -1) g.
     * Por eso el vector de referencia usado aquí es el "up" del mundo.
     *
     * El cuaternión se integra con -omega (rotación inversa) porque representa
     * mundo->cuerpo. Las velocidades del MPU ya están expresadas en los ejes
     * del cuerpo y en rad/s.
     */
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_estimator_timing = (attitude_estimator_timing_t){0};
    uint32_t estimate_stage_start_us = time_us_32();
#endif
    q16_16 aligned_accel[3];
    q16_16 aligned_gyro[3];
    board_alignment_rotate(accel, aligned_accel);
    board_alignment_rotate(gyro, aligned_gyro);
    const float ax = q16_to_float(aligned_accel[0]);
    const float ay = q16_to_float(aligned_accel[1]);
    const float az = q16_to_float(aligned_accel[2]);
    float gx = q16_to_float(aligned_gyro[0]);
    float gy = q16_to_float(aligned_gyro[1]);
    float gz = q16_to_float(aligned_gyro[2]);

    const float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_estimator_timing.accel_input_us = time_us_32() - estimate_stage_start_us;
    estimate_stage_start_us = time_us_32();
#endif
    if (isfinite(accel_magnitude) &&
        accel_magnitude > 0.7f && accel_magnitude < 1.3f) {
        const float inv_accel = 1.0f / accel_magnitude;
        const float mx = ax * inv_accel;
        const float my = ay * inv_accel;
        const float mz = az * inv_accel;

        /* Up del mundo expresado en el cuerpo según la actitud estimada. */
        const float qw = attitude_q[0];
        const float qx = attitude_q[1];
        const float qy = attitude_q[2];
        const float qz = attitude_q[3];
        const float ux = -2.0f * (qx * qz + qw * qy);
        const float uy = -2.0f * (qy * qz - qw * qx);
        const float uz = -1.0f + 2.0f * (qx * qx + qy * qy);

        /* Error vectorial: acelerómetro medido x up estimado. */
        const float ex = my * uz - mz * uy;
        const float ey = mz * ux - mx * uz;
        const float ez = mx * uy - my * ux;

        /*
         * Ganancia proporcional equivalente a la constante de tiempo del
         * filtro complementario anterior. No se integra el error: sin una
         * referencia absoluta no se debe corregir el yaw con acelerómetro.
         */
        const float kp = 1.0f / ATTITUDE_COMPLEMENTARY_TAU_S;
        gx += kp * ex;
        gy += kp * ey;
        gz += kp * ez;
    }
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_estimator_timing.accel_correction_us = time_us_32() - estimate_stage_start_us;
    estimate_stage_start_us = time_us_32();
#endif

    /* q_dot = -0.5 * [0, omega] * q (q es mundo->cuerpo). */
    const float qw = attitude_q[0];
    const float qx = attitude_q[1];
    const float qy = attitude_q[2];
    const float qz = attitude_q[3];
    const float half_dt = 0.5f * dt_s;

    attitude_q[0] += half_dt * (gx * qx + gy * qy + gz * qz);
    attitude_q[1] -= half_dt * (gx * qw + gy * qz - gz * qy);
    attitude_q[2] -= half_dt * (-gx * qz + gy * qw + gz * qx);
    attitude_q[3] -= half_dt * (gx * qy - gy * qx + gz * qw);

    /* Normalizar evita que el error numérico cambie la norma del cuaternión. */
    const float q_norm = sqrtf(attitude_q[0] * attitude_q[0] +
                               attitude_q[1] * attitude_q[1] +
                               attitude_q[2] * attitude_q[2] +
                               attitude_q[3] * attitude_q[3]);
    if (!isfinite(q_norm) || q_norm < 1.0e-6f) {
        attitude_q[0] = 1.0f;
        attitude_q[1] = 0.0f;
        attitude_q[2] = 0.0f;
        attitude_q[3] = 0.0f;
        angle_roll = 0.0f;
        angle_pitch = 0.0f;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        attitude_estimator_timing.quaternion_us = time_us_32() - estimate_stage_start_us;
#endif
        return;
    }
    const float inv_q_norm = 1.0f / q_norm;
    attitude_q[0] *= inv_q_norm;
    attitude_q[1] *= inv_q_norm;
    attitude_q[2] *= inv_q_norm;
    attitude_q[3] *= inv_q_norm;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_estimator_timing.quaternion_us = time_us_32() - estimate_stage_start_us;
    estimate_stage_start_us = time_us_32();
#endif

    const float qw_n = attitude_q[0];
    const float qx_n = attitude_q[1];
    const float qy_n = attitude_q[2];
    const float qz_n = attitude_q[3];

    /* q es mundo->cuerpo; se invierte yaw para conservar el signo previo. */
    /* Quaternion integration stays at 500 Hz; Euler conversion is only
     * consumed by CRSF/MSP telemetry, so refresh it at 125 Hz. */
    if (++attitude_euler_update_divider < 4u) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
        attitude_estimator_timing.euler_us = 0u;
#endif
        return;
    }
    attitude_euler_update_divider = 0u;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    estimate_stage_start_us = time_us_32();
#endif

    angle_roll = atan2f(2.0f * (qw_n * qx_n + qy_n * qz_n),
                        1.0f - 2.0f * (qx_n * qx_n + qy_n * qy_n));
    float sin_pitch = 2.0f * (qw_n * qy_n - qz_n * qx_n);
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    angle_pitch = -asinf(sin_pitch);
    angle_yaw = -atan2f(2.0f * (qw_n * qz_n + qx_n * qy_n),
                        1.0f - 2.0f * (qy_n * qy_n + qz_n * qz_n));
    while (angle_yaw > PI_F) angle_yaw -= 2.0f * PI_F;
    while (angle_yaw < -PI_F) angle_yaw += 2.0f * PI_F;
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_estimator_timing.euler_us = time_us_32() - estimate_stage_start_us;
#endif
}

bool attitude_set_board_alignment(int16_t roll_deg, int16_t pitch_deg, int16_t yaw_deg)
{
    if (runtime_armed || roll_deg < -180 || roll_deg > 360 ||
        pitch_deg < -180 || pitch_deg > 360 || yaw_deg < -180 || yaw_deg > 360)
        return false;
    const float r = (float)roll_deg * DEG_TO_RAD_F;
    const float p = (float)pitch_deg * DEG_TO_RAD_F;
    const float y = (float)yaw_deg * DEG_TO_RAD_F;
    const float cr = cosf(r), sr = sinf(r);
    const float cp = cosf(p), sp = sinf(p);
    const float cy = cosf(y), sy = sinf(y);
    const float matrix[3][3] = {
        { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr },
        { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr },
        { -sp, cp * sr, cp * cr }
    };
    for (uint8_t row = 0u; row < 3u; ++row)
        for (uint8_t col = 0u; col < 3u; ++col)
            board_alignment_matrix_q16[row][col] = (int32_t)(matrix[row][col] * 65536.0f +
                (matrix[row][col] >= 0.0f ? 0.5f : -0.5f));
    board_alignment_degrees[0] = roll_deg;
    board_alignment_degrees[1] = pitch_deg;
    board_alignment_degrees[2] = yaw_deg;
    return true;
}

void attitude_get_board_alignment(int16_t *roll_deg, int16_t *pitch_deg, int16_t *yaw_deg)
{
    if (roll_deg != NULL) *roll_deg = board_alignment_degrees[0];
    if (pitch_deg != NULL) *pitch_deg = board_alignment_degrees[1];
    if (yaw_deg != NULL) *yaw_deg = board_alignment_degrees[2];
}

void attitude_get_angles(float *roll_rad, float *pitch_rad, float *yaw_rad) {
    if (roll_rad != NULL) *roll_rad = angle_roll;
    if (pitch_rad != NULL) *pitch_rad = angle_pitch;
    if (yaw_rad != NULL) *yaw_rad = angle_yaw;
}

void attitude_get_quaternion(float quaternion[4]) {
    if (quaternion == NULL) return;
    quaternion[0] = attitude_q[0];
    quaternion[1] = attitude_q[1];
    quaternion[2] = attitude_q[2];
    quaternion[3] = attitude_q[3];
}

void __not_in_flash_func(attitude_update)(const crsf_data_t *rc_data, const q16_16 gyro[3],
                    attitude_cmd_t *output, float dt_s) {
    if (!attitude_ready || rc_data == NULL || gyro == NULL || output == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return;
    }

    // Board alignment is a precomputed Q16 matrix; no trigonometry in the loop.
    q16_16 aligned_gyro[3];
    board_alignment_rotate(gyro, aligned_gyro);
    // Antes del chequeo de conexión: el filtro no se queda con datos viejos
    q16_16 filtered_q[3];
    apply_sensor_filter(aligned_gyro, filtered_q);

    if (!rc_data->is_connected) {
        output->roll_output = 0;
        output->pitch_output = 0;
        output->yaw_output = 0;
        output->throttle = 0;
        output->enabled = false;
        anti_gravity_last_throttle = 0xFFFFu;
        anti_gravity_remaining_s = 0.0f;
        pid_set_i_gain_boost(&roll_pid, 1.0f);
        pid_set_i_gain_boost(&pitch_pid, 1.0f);
        return;
    }

    const float roll_rate = q16_to_float(filtered_q[0]);
    const float pitch_rate = q16_to_float(filtered_q[1]);
    const float yaw_rate = q16_to_float(filtered_q[2]);

#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    const uint32_t rates_start_us = time_us_32();
#endif
    const float desired_roll  = RC_SIGN_ROLL  * rates_get_axis(0u, rc_data->channels[RC_CHANNEL_ROLL]);
    const float desired_pitch = RC_SIGN_PITCH * rates_get_axis(1u, rc_data->channels[RC_CHANNEL_PITCH]);
    const float desired_yaw   = RC_SIGN_YAW   * rates_get_axis(2u, rc_data->channels[RC_CHANNEL_YAW]);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing.rates_us = time_us_32() - rates_start_us;
#endif

    const uint16_t rc_throttle = rc_data->channels[RC_CHANNEL_THROTTLE];

if (runtime_anti_gravity_enabled) {
        if (anti_gravity_last_throttle == 0xFFFFu) {
            anti_gravity_last_throttle = rc_throttle;
        } else if (rc_throttle != anti_gravity_last_throttle) {
            const uint16_t delta = (rc_throttle > anti_gravity_last_throttle)
                ? (uint16_t)(rc_throttle - anti_gravity_last_throttle)
                : (uint16_t)(anti_gravity_last_throttle - rc_throttle);
            if (delta >= runtime_anti_gravity_throttle_delta) {
                anti_gravity_remaining_s = runtime_anti_gravity_decay_s;
                anti_gravity_last_throttle = rc_throttle;
            }
        }

        if (rc_throttle < THROTTLE_I_RESET) {
            anti_gravity_remaining_s = 0.0f;
        } else if (anti_gravity_remaining_s > 0.0f) {
            anti_gravity_remaining_s -= dt_s;
            if (anti_gravity_remaining_s < 0.0f) anti_gravity_remaining_s = 0.0f;
        }

        float i_boost = 1.0f;
        if (anti_gravity_remaining_s > 0.0f) {
            const float envelope = anti_gravity_remaining_s * runtime_anti_gravity_inv_decay_s;
            i_boost += runtime_anti_gravity_boost_delta * envelope;
        }
        pid_set_i_gain_boost(&roll_pid, i_boost);
        pid_set_i_gain_boost(&pitch_pid, i_boost);
    } else {
        anti_gravity_remaining_s = 0.0f;
        pid_set_i_gain_boost(&roll_pid, 1.0f);
        pid_set_i_gain_boost(&pitch_pid, 1.0f);
    }

    /*
     * Betaflight-style zero-throttle I-term handling:
     * - disarmed: always reset;
     * - Airmode: latch once throttle crosses the configured activation point;
     * - after activation, low throttle alone does not erase I;
     * - low throttle + centered roll/pitch sticks is treated as ground idle.
     */
    const uint16_t airmode_activation_threshold = (uint16_t)(
        CRSF_CHANNEL_MIN +
        (((uint32_t)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) *
          AIRMODE_ACTIVATION_THROTTLE_PERCENT) / 100u));
    const bool reset_iterm = iterm_throttle_reset_required(
        &iterm_throttle_state, runtime_armed, AIRMODE_ENABLED != 0,
        rc_throttle, airmode_activation_threshold, THROTTLE_I_RESET,
        rc_data->channels[RC_CHANNEL_ROLL],
        rc_data->channels[RC_CHANNEL_PITCH],
        CRSF_CHANNEL_MID, ITERM_GROUND_STICK_DEADBAND);

    if (reset_iterm) {
        roll_pid.integral = 0.0f;
        pitch_pid.integral = 0.0f;
        yaw_pid.integral = 0.0f;
    }

    /* One reciprocal per control sample, shared by all three D terms. */
    const float d_scale_hz = pid_limit_d_scale_hz(dt_s);
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    const uint32_t pid_start_us = time_us_32();
#endif
    output->roll_output = (int32_t)pid_update_fixed(
        &roll_pid, desired_roll, roll_rate, filtered_q[0], dt_s, d_scale_hz);
    output->pitch_output = (int32_t)pid_update_fixed(
        &pitch_pid, desired_pitch, pitch_rate, filtered_q[1], dt_s, d_scale_hz);
    output->yaw_output = (int32_t)pid_update_fixed(
        &yaw_pid, desired_yaw, yaw_rate, filtered_q[2], dt_s, d_scale_hz);
    /* pid_update_fixed integrates its current sample; keep stored I exactly
     * zero while the disarmed/ground-idle reset policy is active. */
    if (reset_iterm) {
        roll_pid.integral = 0.0f;
        pitch_pid.integral = 0.0f;
        yaw_pid.integral = 0.0f;
    }
#if CONTROL_LOOP_DIAGNOSTIC_MODE || IMU_DIAG_ATTITUDE_ENABLED
    attitude_loop_timing.pid_us = time_us_32() - pid_start_us;
#endif

    const uint16_t throttle_min = CRSF_CHANNEL_MIN;
    const uint16_t throttle_max = CRSF_CHANNEL_MAX;
    if (rc_throttle <= throttle_min) {
    output->throttle = (int32_t)DSHOT_MIN_THROTTLE;
} else {
    // Mapeo directo al rango DShot (DSHOT_MIN_THROTTLE a DSHOT_MAX_THROTTLE)
    output->throttle = (int32_t)(DSHOT_MIN_THROTTLE + 
        ((uint32_t)(rc_throttle - throttle_min) * (DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE)) / 
        (throttle_max - throttle_min));
}
    output->enabled = rc_data->is_connected;
}