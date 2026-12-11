#include <stddef.h>
#include <math.h>
#include "attitude.h"
#include "control/pid.h"
#include "control/mixer.h"
#include "control/gyro_filter.h"
#include "hal/esc/dshot.h"
#include "config/rcMap.h"
#include "config/gyro.h"
#include "config/loopConfig.h"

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
static flight_mode_t current_mode = FLIGHT_MODE_STABILIZED;
static pt1_t gyro_pt1[3];
static biquad_t gyro_lpf2[3];
static uint16_t rc_cache_ch[3] = { 0xFFFF, 0xFFFF, 0xFFFF };
static float rc_cache_rate[3];

#if DSHOT_BIDIRECTIONAL
static rpm_filter_t rpm_filter;
static float motor_hz_last[RPM_FILTER_MOTORS];
static uint16_t motor_hz_age[RPM_FILTER_MOTORS];
#endif

#define ATT_FF_ROLL   0.25f
#define ATT_FF_PITCH  0.25f
#define ATT_FF_YAW    0.25f

static pid_t * const axis_pid[3] = { &roll_pid, &pitch_pid, &yaw_pid };
static float ff_gain[3] = { ATT_FF_ROLL, ATT_FF_PITCH, ATT_FF_YAW };
// Tope de la contribución FF (~40 % del max_output de cada eje)
static const float ff_max[3]  = { 200.0f, 200.0f, 120.0f };

// Ángulos estimados en radianes (referencia para la telemetría)
static float angle_roll = 0.0f;
static float angle_pitch = 0.0f;
static float angle_yaw = 0.0f;


#define PID_KP_MAX 250.0f
#define PID_KI_MAX 150.0f
#define PID_KD_MAX 90.0f
#define PID_KFF_MAX 5.0f


// Constante de tiempo del filtro complementario. Equivale al alpha 0.98 que se
// usaba con el periodo fijo de 5 ms: tau = dt * alpha / (1 - alpha).
#define ATTITUDE_COMPLEMENTARY_TAU_S 0.245f
#define PI_F 3.14159265359f

// Valor CRSF de throttle bajo el cual no se acumula el término I
#define THROTTLE_I_RESET 250u

// ---------------------------------------------------------------------------
// Cadena de filtros del giro según el modo de DShot (se puede sobrescribir
// cualquiera de estos valores con -D al compilar).
//
// Con DShot bidireccional el filtro RPM elimina el ruido de los motores y los
// pasa-bajos pueden ir altos (poco retardo). Sin telemetría no hay filtro RPM:
// todo el ruido de los motores llega al D, así que los cortes bajan y se
// ofrece un notch estático opcional. Son valores de partida para probar.
// ---------------------------------------------------------------------------
#if DSHOT_BIDIRECTIONAL
    #ifndef GYRO_PT1_CUTOFF_HZ
    #define GYRO_PT1_CUTOFF_HZ 100.0f      // antes 120
    #endif
    #ifndef GYRO_LPF2_CUTOFF_HZ
    #define GYRO_LPF2_CUTOFF_HZ 220.0f     // antes 250
    #endif
    #define RPM_FILTER_Q 4.0f
    #define RPM_FILTER_MIN_HZ 80.0f        // antes 100 (ralentí ~50-100 Hz)
    #define RPM_HOLD_SAMPLES (LOOP_FREQ_HZ / 200)   // 5 ms; antes 10 ms
#else
    #ifndef GYRO_PT1_CUTOFF_HZ
    #define GYRO_PT1_CUTOFF_HZ 90.0f
    #endif
    #ifndef GYRO_LPF2_CUTOFF_HZ
    #define GYRO_LPF2_CUTOFF_HZ 180.0f
    #endif
#endif

// Notch estático opcional (en Hz enteros; 0 = desactivado). Útil sin telemetría
// para atacar un pico fijo (resonancia del frame, frecuencia de hélice a un
// régimen típico). Se mide con el debug del giroscopio.
#ifndef GYRO_STATIC_NOTCH_HZ
#define GYRO_STATIC_NOTCH_HZ 0
#endif
#ifndef GYRO_STATIC_NOTCH_Q
#define GYRO_STATIC_NOTCH_Q 4.0f
#endif

#if GYRO_STATIC_NOTCH_HZ > 0
static biquad_t gyro_notch[3];
#endif

static float q16_to_float(q16_16 value) {
    return (float)value / 65536.0f;
}

void attitude_reset_pids(void) {
    pid_reset(&roll_pid);
    pid_reset(&pitch_pid);
    pid_reset(&yaw_pid);
    // El filtro del giro no se resetea acá: sigue corriendo estando desarmado.
}
uint8_t attitude_set_pid(uint8_t axis, float kp, float ki, float kd, float kff) {
    if (axis > 2) return PID_STATUS_BAD_AXIS;
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || !isfinite(kff) ||
        kp < 0.0f || kp > PID_KP_MAX ||
        ki < 0.0f || ki > PID_KI_MAX ||
        kd < 0.0f || kd > PID_KD_MAX ||
        kff < 0.0f || kff > PID_KFF_MAX) {
        return PID_STATUS_BAD_RANGE;
    }
    ff_gain[axis] = kff;
    // Mismos límites que en attitude_init(); pid_init además resetea el integrador
    switch (axis) {
        case 0: pid_init(&roll_pid,  kp, ki, kd, 500.0f, 200.0f); break;
        case 1: pid_init(&pitch_pid, kp, ki, kd, 500.0f, 200.0f); break;
        case 2: pid_init(&yaw_pid,   kp, ki, kd, 300.0f, 100.0f); break;
    }
        // pid_init puso kff en 0: se vuelve a aplicar el feedforward de ese eje
    pid_set_ff(axis_pid[axis], ff_gain[axis], ff_max[axis]);
    return PID_STATUS_OK;
}
static float rc_to_rate(uint16_t channel) {
    // 1. Clampear a límites físicos del receptor
    if (channel < CRSF_CHANNEL_MIN) channel = CRSF_CHANNEL_MIN;
    if (channel > CRSF_CHANNEL_MAX) channel = CRSF_CHANNEL_MAX;

    // 2. Normalizar de -1.0f a +1.0f centrado en CRSF_CHANNEL_MID
    float rcCommand = 0.0f;
    if (channel >= CRSF_CHANNEL_MID) {
        rcCommand = (float)(channel - CRSF_CHANNEL_MID) / (float)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MID);
    } else {
        rcCommand = (float)(channel - CRSF_CHANNEL_MID) / (float)(CRSF_CHANNEL_MID - CRSF_CHANNEL_MIN);
    }

    // Guardrail por si hay jitter fuera de rango
    if (rcCommand > 1.0f) rcCommand = 1.0f;
    if (rcCommand < -1.0f) rcCommand = -1.0f;

    // Guardamos el signo para aplicarlo al final
    float sign = (rcCommand < 0.0f) ? -1.0f : 1.0f;
    float absRc = fabsf(rcCommand);

    // 3. Cálculo de Expo estilo Betaflight
    // Fórmula: rcCommand * (rcCommand^2 * expo + 1 - expo)
    float rcFactor = 1.0f - RC_EXPO + (RC_EXPO * absRc * absRc);
    float expoCommand = absRc * rcFactor;

    // 4. Cálculo de Super Rate (Agilidad extra en extremos)
    // Fórmula Betaflight rates: anglular_velocity = rcRate * expoCommand / (1 - (absRc * superRate))
    float superFactor = 1.0f - (absRc * RC_SUPER_RATE);
    if (superFactor < 0.01f) {
        superFactor = 0.01f; // Evitar división por cero
    }
    
    float finalRate = (RC_RATE * expoCommand) / superFactor;

    // 5. Mapeo final a rad/s usando tu MAX_RATE_RAD_S como referencia máxima
    return sign * finalRate * RC_BASE_RATE_RAD_S;
}

// Cadena (todas las etapas se alimentan en todos los modos para que el estado
// esté al día):
//   DShot bidireccional: filtro RPM -> [notch estático] -> PT1 -> biquad pasa-bajos
//   DShot normal:                      [notch estático] -> PT1 -> biquad pasa-bajos
// Los coeficientes se calculan una vez para LOOP_FREQ_HZ (el bucle está
// sincronizado con el sensor).
static void apply_sensor_filter(const q16_16 gyro[3], q16_16 filtered_q[3]) {
#if DSHOT_BIDIRECTIONAL
    rpm_filter_update(&rpm_filter);   // recalcula un notch por llamada
#endif
    for (int i = 0; i < 3; ++i) {
        q16_16 v = gyro[i];
#if DSHOT_BIDIRECTIONAL
        v = rpm_filter_apply(&rpm_filter, (uint8_t)i, v);
#endif
#if GYRO_STATIC_NOTCH_HZ > 0
        v = biquad_apply(&gyro_notch[i], v);
#endif
        /* aquí iría el notch dinámico */
        const q16_16 lp = biquad_apply(&gyro_lpf2[i], pt1_apply(&gyro_pt1[i], v));
        filtered_q[i] = (current_mode == FLIGHT_MODE_KALMAN) ? gyro[i] : lp;
    }
}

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

// rc_to_rate cuesta mucho en float por software y el canal cambia a la cadencia
// de CRSF, no a la del bucle: se recalcula solo si el valor cambió.
static float rc_rate_cached(uint8_t i, uint16_t channel) {
    if (channel != rc_cache_ch[i]) {
        rc_cache_ch[i] = channel;
        rc_cache_rate[i] = rc_to_rate(channel);
    }
    return rc_cache_rate[i];
}

void attitude_init(void) {
    pid_init(&roll_pid, 145.0f, 100.0f, 0.08f, 500.0f, 200.0f);
    pid_init(&pitch_pid, 145.0f, 100.0f, 0.08f, 500.0f, 200.0f);
    pid_init(&yaw_pid, 180.0f, 80.0f, 0.0f, 300.0f, 100.0f);
    for (int i = 0; i < 3; ++i) {
        pid_set_ff(axis_pid[i], ff_gain[i], ff_max[i]);
    }
    for (int i = 0; i < 3; ++i) {
        pt1_init(&gyro_pt1[i], GYRO_PT1_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
        biquad_reset(&gyro_lpf2[i]);
        biquad_set_lowpass(&gyro_lpf2[i], GYRO_LPF2_CUTOFF_HZ, (float)LOOP_FREQ_HZ);
#if GYRO_STATIC_NOTCH_HZ > 0
        biquad_reset(&gyro_notch[i]);
        biquad_set_notch(&gyro_notch[i], (float)GYRO_STATIC_NOTCH_HZ,
                         GYRO_STATIC_NOTCH_Q, (float)LOOP_FREQ_HZ);
#endif
    }
#if DSHOT_BIDIRECTIONAL
    rpm_filter_init(&rpm_filter, (float)LOOP_FREQ_HZ, RPM_FILTER_Q, RPM_FILTER_MIN_HZ);
    rpm_filter_set_harmonic_q(&rpm_filter, 0, 3.0f);  // rotación / desbalance
    rpm_filter_set_harmonic_q(&rpm_filter, 1, 4.0f);  // paso de pala
    rpm_filter_set_harmonic_q(&rpm_filter, 2, 5.0f);
    for (int m = 0; m < RPM_FILTER_MOTORS; ++m) {
        motor_hz_last[m] = 0.0f;
        motor_hz_age[m] = RPM_HOLD_SAMPLES;
    }
#endif
    angle_roll = 0.0f;
    angle_pitch = 0.0f;
    angle_yaw = 0.0f;
    attitude_ready = true;
}

void attitude_set_mode(flight_mode_t mode) {
    current_mode = mode;
}

flight_mode_t attitude_get_mode(void) {
    return current_mode;
}

void attitude_estimate(const q16_16 accel[3], const q16_16 gyro[3], float dt_s) {
    if (accel == NULL || gyro == NULL || dt_s <= 0.0f) {
        return;
    }

    const float ax = q16_to_float(accel[0]);
    const float ay = q16_to_float(accel[1]);
    const float az = q16_to_float(accel[2]);

    const float roll_rate  = q16_to_float(gyro[0]); // Ya está en rad/s
    const float pitch_rate = q16_to_float(gyro[1]); // Ya está en rad/s
    const float yaw_rate   = q16_to_float(gyro[2]); // Ya está en rad/s

    // Predicción por integración del giroscopio
    float roll = angle_roll + roll_rate * dt_s;
    float pitch = angle_pitch + pitch_rate * dt_s;
    angle_yaw += yaw_rate * dt_s;

    // Corrección con el acelerómetro solo si el módulo está cerca de 1 g
    const float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);
    if (accel_magnitude > 0.7f && accel_magnitude < 1.3f) {
        const float roll_acc = atan2f(ay, az);
        const float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az));
        const float alpha = ATTITUDE_COMPLEMENTARY_TAU_S /
                            (ATTITUDE_COMPLEMENTARY_TAU_S + dt_s);
        roll = alpha * roll + (1.0f - alpha) * roll_acc;
        pitch = alpha * pitch + (1.0f - alpha) * pitch_acc;
    }

    angle_roll = roll;
    angle_pitch = pitch;

    // El yaw se integra sin referencia absoluta: se normaliza a [-pi, pi]
    while (angle_yaw > PI_F) angle_yaw -= 2.0f * PI_F;
    while (angle_yaw < -PI_F) angle_yaw += 2.0f * PI_F;
}

void attitude_get_angles(float *roll_rad, float *pitch_rad, float *yaw_rad) {
    if (roll_rad != NULL) *roll_rad = angle_roll;
    if (pitch_rad != NULL) *pitch_rad = angle_pitch;
    if (yaw_rad != NULL) *yaw_rad = angle_yaw;
}

void attitude_update(const crsf_data_t *rc_data, const q16_16 gyro[3],
                    attitude_cmd_t *output, float dt_s) {
    if (!attitude_ready || rc_data == NULL || gyro == NULL || output == NULL ||
        dt_s <= 0.0f) {
        return;
    }

    // Antes del chequeo de conexión: el filtro no se queda con datos viejos
    q16_16 filtered_q[3];
    apply_sensor_filter(gyro, filtered_q);

    if (!rc_data->is_connected) {
        output->roll_output = 0;
        output->pitch_output = 0;
        output->yaw_output = 0;
        output->throttle = 0;
        output->enabled = false;
        return;
    }

    const float roll_rate = q16_to_float(filtered_q[0]);
    const float pitch_rate = q16_to_float(filtered_q[1]);
    const float yaw_rate = q16_to_float(filtered_q[2]);

    const float desired_roll  = RC_SIGN_ROLL  * rc_rate_cached(0, rc_data->channels[RC_CHANNEL_ROLL]);
    const float desired_pitch = RC_SIGN_PITCH * rc_rate_cached(1, rc_data->channels[RC_CHANNEL_PITCH]);
    const float desired_yaw   = RC_SIGN_YAW   * rc_rate_cached(2, rc_data->channels[RC_CHANNEL_YAW]);

    const uint16_t rc_throttle = rc_data->channels[RC_CHANNEL_THROTTLE];

    // Con el throttle abajo el dron está apoyado y no puede corregir: sin esto
    // el término I se acumula y sale de golpe al acelerar.
    if (rc_throttle < THROTTLE_I_RESET) {
        roll_pid.integral = 0.0f;
        pitch_pid.integral = 0.0f;
        yaw_pid.integral = 0.0f;
    }

    output->roll_output = (int32_t)pid_update_fixed(&roll_pid, desired_roll, roll_rate, filtered_q[0], dt_s);
    output->pitch_output = (int32_t)pid_update_fixed(&pitch_pid, desired_pitch, pitch_rate, filtered_q[1], dt_s);
    output->yaw_output = (int32_t)pid_update_fixed(&yaw_pid, desired_yaw, yaw_rate, filtered_q[2], dt_s);

    const uint16_t throttle_min = 172u;
    const uint16_t throttle_max = 1811u;
    if (rc_throttle <= throttle_min) {
    output->throttle = (int32_t)DSHOT_MIN_THROTTLE;
} else {
    // Mapeo directo al rango DShot (DSHOT_MIN_THROTTLE a 2047)
    output->throttle = (int32_t)(DSHOT_MIN_THROTTLE + 
        ((uint32_t)(rc_throttle - throttle_min) * (2047u - DSHOT_MIN_THROTTLE)) / 
        (throttle_max - throttle_min));
}
    output->enabled = rc_data->is_connected;
}