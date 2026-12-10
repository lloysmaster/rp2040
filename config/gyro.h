#ifndef CONFIG_GYRO_H
#define CONFIG_GYRO_H

// --- REGISTROS MPU6500 ---
#define REG_GYRO_CONFIG  0x1B
#define REG_PWR_MGMT_1   0x6B
#define REG_GYRO_XOUT_H  0x43
#define READ_BIT         0x80

// Fondo de escala del giroscopio en °/s: 250, 500, 1000 o 2000. Define el
// registro GYRO_CONFIG y la sensibilidad nominal correspondiente.
#define GYRO_FULL_SCALE_DPS 2000

// Sensibilidad real del giroscopio en LSB/(°/s). Nominales del MPU6500:
//   +-250 °/s -> 131.0
//   +-500 °/s -> 65.5
//   +-1000 °/s -> 32.8
//   +-2000 °/s -> 16.4
// Cada sensor difiere algunos puntos porcentuales del nominal: medirlo con el
// debug de giro (tecla 'r') y copiar aquí el valor. Debe pertenecer al fondo de
// escala elegido arriba; si no, se ignora y se usa el nominal.
#define GYRO_SENSITIVITY_LSB_PER_DPS 16.4f

// Desvío máximo aceptado respecto de la sensibilidad nominal (fracción). Un
// error mayor no es de escala: es un giro mal hecho o el fondo de escala
// equivocado.
#define GYRO_SENSITIVITY_MAX_DEVIATION 0.25f

// Filtro digital interno (DLPF) del giroscopio:
//   7 = 3600 Hz de banda y salida a 8 kHz (casi puenteado): lo que se usa con
//       el filtrado en software (filtro RPM, lowpass) y bucle de 4 kHz.
//   1 = 184 Hz de banda y salida a 1 kHz (solo sirve para bucles de 1 kHz).
// El bucle promedia pares de muestras de 8 kHz (ver LOOP_DECIMATION).
#define MPU_DLPF_CFG 0x07

// Filtro digital interno del acelerómetro (ACCEL_CONFIG2): 1 = 218 Hz.
// El acelerómetro se actualiza a 1 kHz como máximo, aunque se lea a 8 kHz.
#define MPU_ACCEL_DLPF_CFG 0x01

// Divisor de la tasa de salida. NO tiene efecto con MPU_DLPF_CFG 7 (el sensor
// entrega 8 kHz fijos); solo actúa con DLPF entre 1 y 6.
#define MPU_SMPLRT_DIV 0x00

// Sensibilidad del acelerómetro en LSB/g (escala +-2 g del MPU6500).
#define ACCEL_SENSITIVITY_LSB_PER_G 16384.0f

// Calibración de sesgo: a 500 Hz de muestreo, 1000 muestras son ~2 s.
#define GYRO_CALIBRATION_SAMPLES 1000

// Intento de calibración dentro del bucle principal: 2 s de datos.
#define GYRO_CALIBRATION_LOOP_SAMPLES (LOOP_FREQ_HZ * 2)
// Espera tras entrar al bucle (que los motores terminen de pitar y vibrar).
#define GYRO_CALIBRATION_SETTLE_US 1500000u
// Criterios de rechazo. Son valores de partida: ajustarlos con las cifras que
// imprime cada intento por USB.
#define GYRO_CALIBRATION_MAX_STD_LSB   60.0f
#define GYRO_CALIBRATION_MAX_BIAS_DPS  10.0f  // más que esto es giro, no sesgo
#define GYRO_CALIBRATION_MAX_DRIFT_DPS 1.0f   // entre bloques de 0,2 s
#define ACCEL_CALIBRATION_MAX_DRIFT_G  0.03f

// Offsets del acelerómetro (LSB, ejes del sensor). Se miden UNA vez con el dron
// nivelado, usando la línea "[CAL] offsets accel" del arranque. No se recalculan
// en cada encendido: sobre un piso inclinado se perdería la referencia.
#define ACCEL_OFFSET_X_LSB 0.0f
#define ACCEL_OFFSET_Y_LSB 0.0f
#define ACCEL_OFFSET_Z_LSB 0.0f

// Movimiento máximo tolerado durante la calibración (pico a pico, en LSB).
// Con 3600 Hz de banda el ruido pico a pico ronda 100-160 LSB en reposo: si la
// calibración se rechaza sin que el dron se mueva, subir este valor a ~400.
#define GYRO_CALIBRATION_MAX_SPREAD_LSB 300

#endif // CONFIG_GYRO_H