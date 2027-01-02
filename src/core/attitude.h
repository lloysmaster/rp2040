#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>
#include "math/fixed_point.h"
#include "hal/rx/crossfire.h"
#include "core/flighMode.h"
#include "config/config.h"
#include "control/rates.h"


#define DEG_TO_RAD_F        0.01745329252f
#define RC_BASE_RATE_RAD_S  (RC_BASE_RATE_DPS * DEG_TO_RAD_F)   // ~3.49 rad/s

typedef struct {
    int32_t roll_output;
    int32_t pitch_output;
    int32_t yaw_output;
    int32_t throttle;
    bool enabled;
} attitude_cmd_t;

#define PID_STATUS_OK         0
#define PID_STATUS_ARMED      1
#define PID_STATUS_BAD_RANGE  2
#define PID_STATUS_BAD_AXIS   3
bool attitude_set_rate_config(const rates_config_t *config);
void attitude_get_rate_config(rates_config_t *config);
bool attitude_set_anti_gravity_config(bool enabled, uint16_t throttle_delta,
                                      uint16_t boost_milli, uint16_t decay_ms);
void attitude_get_anti_gravity_config(bool *enabled, uint16_t *throttle_delta,
                                      uint16_t *boost_milli, uint16_t *decay_ms);
uint8_t attitude_set_pid(uint8_t axis, float kp, float ki, float kd, float kff);
bool attitude_get_pid(uint8_t axis, float *kp, float *ki, float *kd, float *kff);
bool attitude_get_pid_msp_state(uint8_t axis, uint16_t *ff_gain_milli,
                                uint16_t *ff_limit, bool *iterm_relax_enabled,
                                uint16_t *iterm_relax_rate_dhz,
                                uint16_t *i_gain_boost_milli);
typedef struct {
    uint16_t ff_gain_milli[3];
    uint16_t ff_limit[3];
    uint8_t iterm_relax_mask;
    uint16_t iterm_relax_rate_dhz;
    bool anti_gravity_enabled;
    uint16_t anti_gravity_throttle_delta;
    uint16_t anti_gravity_boost_milli;
    uint16_t anti_gravity_decay_ms;
} attitude_msp_tuning_config_t;

/* Unified advanced tuning state; Core 0 validates and applies it as one update. */
bool attitude_get_msp_tuning_config(attitude_msp_tuning_config_t *config);
bool attitude_set_msp_tuning_config(const attitude_msp_tuning_config_t *config);

/* Runtime MSP tuning: per-axis FF gain/cap and I-term Relax mask/threshold. */
bool attitude_set_msp_pid_tuning(const uint16_t ff_gain_milli[3],
                                 const uint16_t ff_limit[3],
                                 uint8_t iterm_relax_mask,
                                 uint16_t iterm_relax_rate_dhz);

typedef struct {
    uint32_t accel_input_us, accel_correction_us;
    uint32_t quaternion_us, euler_us;
} attitude_estimator_timing_t;

void attitude_get_estimator_timing(attitude_estimator_timing_t *timing);

typedef struct {
    uint32_t rpm_update_us, rpm_apply_us;
    uint32_t sdft_push_us, sdft_scan_us;
    uint32_t sdft_bins_us, sdft_interp_us, sdft_other_us;
    uint32_t gyro_filter_us, pid_us, rates_us;
} attitude_loop_timing_t;

/* Populated only when CONTROL_LOOP_DIAGNOSTIC_MODE or IMU_FIFO_DIAGNOSTIC is enabled. */
void attitude_get_loop_timing(attitude_loop_timing_t *timing);
#if CONTROL_LOOP_DIAGNOSTIC_MODE
/* Diagnostic-only A/B switch; never present in flight builds. */
void attitude_set_diagnostic_dynamic_notch_enabled(bool enabled);
#endif

typedef struct {
    uint16_t gyro_lpf1_hz;
    uint16_t gyro_lpf2_hz;
    uint16_t dterm_lpf_hz;
    uint16_t dynamic_notch_q_x100;
    uint16_t dynamic_notch_min_hz;
    uint16_t dynamic_notch_max_hz;
} attitude_filter_config_t;

bool attitude_get_filter_config(attitude_filter_config_t *config);
bool attitude_set_filter_config(const attitude_filter_config_t *config);

void attitude_init(void);
void attitude_set_mode(flight_mode_t mode);
flight_mode_t attitude_get_mode(void);
void attitude_reset_pids(void);
/* Main loop supplies the completed ESC arming state for I-term policy. */
void attitude_set_armed(bool armed);
/* Feed the previous mixer cycle's directional saturation into the PID integrators. */
void attitude_set_mixer_saturation(uint8_t saturation_mask);
void attitude_reset_derivative_state(void);

// Telemetría de RPM de un motor para el filtro RPM. Se llama una vez por ciclo
// de control, antes de attitude_update. valid = false significa "no llegó
// respuesta nueva del ESC": se mantiene la última frecuencia unos 10 ms y
// después el motor deja de filtrarse. mech_hz = rpm mecánicas / 60.
void attitude_set_motor_hz(uint8_t motor, bool valid, float mech_hz);

// dt_s es el tiempo real transcurrido desde la muestra anterior: los PID y el
// filtro de velocidades lo necesitan para que sus ganancias y su frecuencia de
// corte no dependan de la cadencia del bucle.
void attitude_update(const crsf_data_t *rc_data, const q16_16 gyro[3],
                     attitude_cmd_t *output, float dt_s);

#if CONTROL_LOOP_DIAGNOSTIC_MODE
// Snapshot of the dynamic-notch path; available only in isolated diagnostic builds.
bool attitude_get_dynamic_notch_diagnostic(uint8_t axis,
                                           float *candidate_hz,
                                           float *center_hz,
                                           bool *active,
                                           q16_16 *notch_input,
                                           q16_16 *notch_output);
#endif

// Estimación de actitud mediante cuaternión y corrección proporcional del
// acelerómetro. Necesaria para la telemetría MSP/CRSF; dt_s debe ser el tiempo
// real acumulado desde la última llamada, independientemente de LOOP_FREQ_HZ.
void attitude_estimate(const q16_16 accel[3], const q16_16 gyro[3], float dt_s);
void attitude_get_angles(float *roll_rad, float *pitch_rad, float *yaw_rad);
/* Board alignment in degrees; setter is called by Core 0 while disarmed. */
bool attitude_set_board_alignment(int16_t roll_deg, int16_t pitch_deg, int16_t yaw_deg);
void attitude_get_board_alignment(int16_t *roll_deg, int16_t *pitch_deg, int16_t *yaw_deg);
/* Copy the normalized world-to-body quaternion in W, X, Y, Z order. */
void attitude_get_quaternion(float quaternion[4]);
/* Dynamic-notch telemetry: frequencies are returned in 0.1 Hz units. */
bool attitude_get_dynamic_notch_state(uint8_t axis, uint16_t *candidate_dhz,
                                       uint16_t *center_dhz, bool *active);

#endif