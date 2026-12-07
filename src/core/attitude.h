#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>
#include "math/fixed_point.h"
#include "hal/rx/crossfire.h"
#include "core/flighMode.h"


#define CRSF_CHANNEL_MIN 172
#define CRSF_CHANNEL_MID 992
#define CRSF_CHANNEL_MAX 1811

/// Tasa base (RC_RATE = 1.0). El máximo real es BASE / (1 - RC_SUPER_RATE).
// Con RC_SUPER_RATE 0.70 -> 200 / 0.3 ≈ 667 °/s.
#define RC_BASE_RATE_DPS    200.0f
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
uint8_t attitude_set_pid(uint8_t axis, float kp, float ki, float kd, float kff);

void attitude_init(void);
void attitude_set_mode(flight_mode_t mode);
flight_mode_t attitude_get_mode(void);
void attitude_reset_pids(void);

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

// Estimación de ángulos (filtro complementario giroscopio + acelerómetro).
// Necesaria para la telemetría CRSF de actitud. Es cara en float: a 4 kHz
// conviene llamarla solo cada 4-8 ciclos (con el dt acumulado).
void attitude_estimate(const q16_16 accel[3], const q16_16 gyro[3], float dt_s);
void attitude_get_angles(float *roll_rad, float *pitch_rad, float *yaw_rad);

#endif