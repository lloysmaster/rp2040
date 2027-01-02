#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>
#include "math/fixed_point.h"
#include "control/gyro_filter.h"   // pt1_t

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float max_output;
    float max_integral;
    float max_i_term; // Limite directo sobre la contribución I
    // Término D: derivada por muestra en Q16.16 filtrada con dos PT1 (PT2)
    pt1_t  d_lpf[2];
    q16_16 d_prev;
    bool   d_primed;
    // Feedforward
    float kff;
    float max_ff_term;
    float prev_setpoint;
    float ff_filtered;
    bool  ff_primed;
    // I-term Relax: congela la integracion durante movimientos rapidos del setpoint.
    float iterm_prev_setpoint;
    float iterm_relax_rate;
    float iterm_relax_hold_s;
    bool  iterm_relax_enabled;
    bool  iterm_setpoint_primed;
    // Multiplicador temporal de la velocidad de acumulacion del integrador.
    float i_gain_boost;
    /* Previous mixer saturation direction: -1, 0, +1. */
    int8_t mixer_saturation_direction;
} pid_t;

// pid_init ya configura el filtro D con LOOP_FREQ_HZ (y resetea su estado).
void pid_init(pid_t *pid, float kp, float ki, float kd, float max_output, float max_integral);
void pid_set_d_filter(pid_t *pid, float cutoff_hz, float fs_hz);
void pid_set_ff(pid_t *pid, float kff, float max_ff_term);
void pid_set_iterm_relax(pid_t *pid, bool enabled, float setpoint_rate_rad_s);
void pid_set_i_gain_boost(pid_t *pid, float boost);
void pid_set_mixer_saturation(pid_t *pid, int8_t direction);
void pid_reset_derivative_state(pid_t *pid);
float pid_limit_d_scale_hz(float dt_s);
bool pid_is_dt_acceptable(float dt_s);
void pid_reset(pid_t *pid);

// measurement_q evita float -> fixed; d_scale_hz = 1/dt_s se comparte entre ejes.
float pid_update_fixed(pid_t *pid, float setpoint, float measurement,
                       q16_16 measurement_q, float dt_s, float d_scale_hz);
// Compatibilidad: convierte la medición y llama a pid_update_fixed.
float pid_update(pid_t *pid, float setpoint, float measurement, float dt_s);

#endif