#include "pid.h"
#include <stddef.h>
#include <math.h>
#include "pico.h"
#include "config/config.h"

// Corrección para que el corte del conjunto quede en el valor pedido:
// 1 / sqrt(sqrt(2) - 1)
#define PID_PT2_CORRECTION      1.553774f
#define PID_TWO_PI              6.28318530718f

static float pt1_alpha(float cutoff_hz, float dt_s) {
    const float rc = 1.0f / (PID_TWO_PI * cutoff_hz);
    return dt_s / (rc + dt_s);
}

void pid_set_d_filter(pid_t *pid, float cutoff_hz, float fs_hz) {
    if (pid == NULL) return;
    const float fc = cutoff_hz * PID_PT2_CORRECTION;
    pt1_init(&pid->d_lpf[0], fc, fs_hz);
    pt1_init(&pid->d_lpf[1], fc, fs_hz);
}

// No toca los coeficientes (kp, ki, kd, k de los PT1): solo el estado.
static void pid_clear_state(pid_t *pid) {
    pid->integral = 0.0f;
    pid->d_lpf[0].y = 0;
    pid->d_lpf[1].y = 0;
    pid->d_prev = 0;
    pid->d_primed = false;
    pid->prev_setpoint = 0.0f;
    pid->ff_filtered = 0.0f;
    pid->ff_primed = false;
    pid->iterm_prev_setpoint = 0.0f;
    pid->iterm_relax_hold_s = 0.0f;
    pid->iterm_setpoint_primed = false;
    pid->i_gain_boost = 1.0f;
    pid->mixer_saturation_direction = 0;
}

void pid_init(pid_t *pid, float kp, float ki, float kd, float max_output, float max_i_term) {
    if (pid == NULL) return;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_output = max_output;
    pid->max_i_term = max_i_term; // Limite directo sobre la contribución I
    pid->kff = 0.0f;
    pid->max_ff_term = 0.0f;
    // Sin esto k = 0 en los PT1 y el término D valdría 0 para siempre
    pid_set_d_filter(pid, PID_D_FILTER_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
    pid_clear_state(pid);
}

void pid_set_ff(pid_t *pid, float kff, float max_ff_term) {
    if (pid == NULL) return;
    pid->kff = kff;
    pid->max_ff_term = max_ff_term;
    pid->ff_filtered = 0.0f;
    pid->ff_primed = false;
}

void pid_set_iterm_relax(pid_t *pid, bool enabled, float setpoint_rate_rad_s) {
    if (pid == NULL) return;
    pid->iterm_relax_enabled = enabled && isfinite(setpoint_rate_rad_s) &&
                               setpoint_rate_rad_s > 0.0f;
    pid->iterm_relax_rate = setpoint_rate_rad_s;
    pid->iterm_prev_setpoint = 0.0f;
    pid->iterm_relax_hold_s = 0.0f;
    pid->iterm_setpoint_primed = false;
}

void pid_set_i_gain_boost(pid_t *pid, float boost) {
    if (pid == NULL) return;
    if (!isfinite(boost) || boost < 1.0f) boost = 1.0f;
    if (boost > 10.0f) boost = 10.0f;
    pid->i_gain_boost = boost;
}

void pid_set_mixer_saturation(pid_t *pid, int8_t direction) {
    if (pid == NULL) return;
    if (direction > 0) direction = 1;
    else if (direction < 0) direction = -1;
    pid->mixer_saturation_direction = direction;
}

bool pid_is_dt_acceptable(float dt_s) {
    return isfinite(dt_s) && dt_s > 0.0f && dt_s <= LOOP_MAX_DT_S;
}
float pid_limit_d_scale_hz(float dt_s) {
    if (!isfinite(dt_s) || dt_s <= 0.0f) return 0.0f;
    float scale_hz = 1.0f / dt_s;
    const float max_scale_hz = (float)LOOP_FREQ_HZ * 2.0f;
    if (scale_hz > max_scale_hz) scale_hz = max_scale_hz;
    return scale_hz;
}
void pid_reset_derivative_state(pid_t *pid) {
    if (pid == NULL) return;
    pid->d_lpf[0].y = 0;
    pid->d_lpf[1].y = 0;
    pid->d_prev = 0;
    pid->d_primed = false;
    pid->ff_filtered = 0.0f;
    pid->ff_primed = false;
}

void pid_reset(pid_t *pid) {
    if (pid == NULL) return;
    pid_clear_state(pid);
}

float pid_update(pid_t *pid, float setpoint, float measurement, float dt_s) {
    // Keep the compatibility path identical to the production D-term scaling.
    const float d_scale_hz = pid_limit_d_scale_hz(dt_s);
    return pid_update_fixed(pid, setpoint, measurement,
                            (q16_16)lrintf(measurement * 65536.0f),
                            dt_s, d_scale_hz);
}

float __not_in_flash_func(pid_update_fixed)(pid_t *pid, float setpoint, float measurement,
                       q16_16 measurement_q, float dt_s, float d_scale_hz) {
    if (pid == NULL || dt_s <= 0.0f || !isfinite(d_scale_hz) ||
        d_scale_hz <= 0.0f) return 0.0f;

    float error = setpoint - measurement;

    // 1. Término Proporcional
    float p_term = pid->kp * error;

    // 2. Término Integral. I-term Relax congela la acumulacion mientras el
    // setpoint se mueve rapidamente; no elimina la integral ya existente.
    bool integrate = true;
    if (pid->iterm_relax_enabled) {
        if (!pid->iterm_setpoint_primed) {
            pid->iterm_prev_setpoint = setpoint;
            pid->iterm_setpoint_primed = true;
        } else {
            const float setpoint_rate =
                fabsf(setpoint - pid->iterm_prev_setpoint) / dt_s;
            if (setpoint_rate > pid->iterm_relax_rate) {
                // Mantiene la relajacion entre paquetes RC; sin esta retencion
                // solo se perderia una muestra a 2 kHz por cada cambio del stick.
                pid->iterm_relax_hold_s = 0.05f;
            }
            pid->iterm_prev_setpoint = setpoint;
        }
        if (pid->iterm_relax_hold_s > 0.0f) {
            integrate = false;
            pid->iterm_relax_hold_s -= dt_s;
            if (pid->iterm_relax_hold_s < 0.0f) pid->iterm_relax_hold_s = 0.0f;
        }
    }
    /* Conditional integration: do not accumulate I in the direction that
     * would deepen the previous mixer saturation. Integration remains
     * enabled when the error drives the command back toward available range. */
    if ((pid->mixer_saturation_direction > 0 && error > 0.0f) ||
        (pid->mixer_saturation_direction < 0 && error < 0.0f)) {
        integrate = false;
    }
    if (integrate) pid->integral += error * dt_s * pid->i_gain_boost;
    float i_term = pid->ki * pid->integral;

    if (i_term > pid->max_i_term) {
        i_term = pid->max_i_term;
        pid->integral = i_term / pid->ki; // Clampea el acumulador interno
    } else if (i_term < -pid->max_i_term) {
        i_term = -pid->max_i_term;
        pid->integral = i_term / pid->ki;
    }

    // 3. Término Derivativo sobre la medición (previene Derivative Kick).
    // Se filtra la diferencia por muestra (chica, entra de sobra en Q16.16) y
    // recién al final se pasa a rad/s^2 multiplicando por fs.
    if (!pid->d_primed) {
        pid->d_prev = measurement_q;   // primera muestra tras reset: sin salto
        pid->d_primed = true;
    }
    const q16_16 delta = measurement_q - pid->d_prev;
    pid->d_prev = measurement_q;
    const q16_16 d_f = pt1_apply(&pid->d_lpf[1], pt1_apply(&pid->d_lpf[0], delta));
    const float d_term = -pid->kd * ((float)d_f * (1.0f / 65536.0f)) * d_scale_hz;

    // 4. Feedforward
    float ff_term = 0.0f;
    if (pid->kff > 0.0f) {
        if (!pid->ff_primed) {
            // Primera muestra tras reset: evita un pico en la derivada
            pid->prev_setpoint = setpoint;
            pid->ff_filtered = 0.0f;
            pid->ff_primed = true;
        }
        const float d_setpoint = (setpoint - pid->prev_setpoint) / dt_s;
        pid->prev_setpoint = setpoint;

        pid->ff_filtered += pt1_alpha(PID_FF_FILTER_CUTOFF_HZ, dt_s) *
                            (d_setpoint - pid->ff_filtered);

        ff_term = pid->kff * pid->ff_filtered;
        if (ff_term > pid->max_ff_term) ff_term = pid->max_ff_term;
        else if (ff_term < -pid->max_ff_term) ff_term = -pid->max_ff_term;
    }

    // 5. Suma y Clampeo de Salida Total
    float output = p_term + i_term + d_term + ff_term;

    if (output > pid->max_output) {
        output = pid->max_output;
    } else if (output < -pid->max_output) {
        output = -pid->max_output;
    }

    return output;
}
