#ifndef CONFIG_CONFIG_H
#define CONFIG_CONFIG_H

#include "parameter_limits.h"

// ===========================================================================
// CONFIGURACION UNICA DEL CONTROLADOR DE VUELO
//
// Los valores de vuelo estan aqui; los limites compartidos estan en
// parameter_limits.h. Registros y constantes de protocolo siguen en sus drivers.
//
//   1. Reloj y bucle de control      7. PID y feedforward
//   2. Pines y perifericos           8. Mixer
//   3. Motores y DShot               9. Bateria
//   4. Radio, armado y rates        10. Telemetria y GPS
//   5. IMU (MPU6500)                11. Depuracion y diagnostico
//   6. Filtros del giroscopio
//
// Los valores con #ifndef se pueden sobrescribir con -D al compilar.
// ===========================================================================


// ===========================================================================
// 1. RELOJ Y BUCLE DE CONTROL
// ===========================================================================
#define SYS_CLOCK_KHZ    200000
// Tension del nucleo que se aplica cuando SYS_CLOCK_KHZ no es 125000
#define SYS_VREG_VOLTAGE VREG_VOLTAGE_1_15

#define MPU_SAMPLE_HZ    8000   // salida del sensor (depende de MPU_DLPF_CFG, seccion 5)
#define LOOP_FREQ_HZ     2000   // ciclo de control: PID, filtros, mixer y DShot

// Derivados: no tocar
#define LOOP_DECIMATION   (MPU_SAMPLE_HZ / LOOP_FREQ_HZ)
#define TARGET_LOOP_US    (1000000 / LOOP_FREQ_HZ)
#define NOMINAL_LOOP_DT_S (1.0f / (float)LOOP_FREQ_HZ)
// Bateria, telemetria y debug se atienden a 1 kHz
#define HOUSEKEEPING_DIV  (LOOP_FREQ_HZ / 1000 > 0 ? LOOP_FREQ_HZ / 1000 : 1)

_Static_assert(MPU_SAMPLE_HZ % LOOP_FREQ_HZ == 0,
               "LOOP_FREQ_HZ debe dividir a MPU_SAMPLE_HZ");

#define LOOP_MAX_DT_S    0.002f   // >4 periodos nominales: omitir control y rearmar derivadas
#define DRDY_WAIT_US     2000     // espera maxima por muestra antes de dar otra vuelta
#define IMU_TIMEOUT_US   10000u   // sin datos del IMU durante este tiempo = failsafe


// ===========================================================================
// 2. PINES Y PERIFERICOS
// ===========================================================================
// IMU (SPI)
#define MPU_SPI_INST     spi1
#define MPU_PIN_SCK      10
#define MPU_PIN_MOSI     11
#define MPU_PIN_MISO     12
#define MPU_PIN_CS       13
#define MPU_PIN_DRDY     14
#define MPU_SPI_WRITE_HZ 1000000u  // el MPU6500 solo garantiza 1 MHz para escribir
#define MPU_SPI_READ_HZ  8000000u  // admite hasta 20 MHz para leer datos

// Receptor CRSF (UART)
#define CRSF_UART        uart0
#define CRSF_PORT_NAME   "UART0"  // Identificador Betaflight API 1.49 para el CLI/Ports
#define CRSF_BAUD        420000
#define CRSF_PIN_TX      0
#define CRSF_PIN_RX      1

// GPS (UART)
#define GPS_UART         uart1
#define GPS_BAUD         9600      // o 38400 / 115200 segun el modulo
#define GPS_PIN_TX       4
#define GPS_PIN_RX       5

// Motores: cuatro GPIO consecutivos a partir de este (GP18..GP21)
#define MOTOR_BASE_PIN   18

// Los pines de bateria estan en la seccion 9


// ===========================================================================
// 3. MOTORES Y DSHOT
// ===========================================================================
// 1 = bidireccional (telemetria eRPM y filtro RPM), 0 = unidireccional.
// AVISO: hoy el modo 0 no compila (faltan el programa PIO dshot_unidir y
// DSHOT_PIO_CLOCK_HZ).
#ifndef DSHOT_BIDIRECTIONAL
#define DSHOT_BIDIRECTIONAL 1
#endif

#if (DSHOT_BIDIRECTIONAL != 0) && (DSHOT_BIDIRECTIONAL != 1)
#error "DSHOT_BIDIRECTIONAL debe ser 0 o 1"
#endif

// Rango de gas que usan el mixer, el mapeo del stick y la salida a los ESC.
// DSHOT_MIN_THROTTLE es tambien el ralenti armado. 48 es throttle cero: 158 es
// ~5,5 %. Con menos, un motor puede no arrancar o frenarse en vuelo.
#define DSHOT_MIN_THROTTLE 158u
#define DSHOT_MAX_THROTTLE 2047u

// MT2204 = 12N14P -> 14 polos. Si esta mal, el filtro RPM cae en la frecuencia
// equivocada.
#ifndef DSHOT_MOTOR_POLE_COUNT
#define DSHOT_MOTOR_POLE_COUNT 14u
#endif

// Reloj del PIO en bidireccional. Los ciclos por bit estan en dshot.pio.
#define DSHOT_BIDIR_PIO_CLOCK_HZ 12000000u

// Aviso de calibracion lista: dos tonos (BEEP3 y BEEP5)
#define CAL_BEEP_FRAMES    10        // ciclos que se repite cada comando
#define CAL_BEEP_TONE_US   400000u   // duracion de cada tono

// Comprobacion de ESC y motores al armar (solo con DShot bidireccional)
#define MOTOR_CHECK_ALIVE_US     100000u   // sin respuesta en este tiempo = ESC caido
#define MOTOR_CHECK_SPIN_US      300000u   // girando sin cortes para dar por bueno
#define MOTOR_CHECK_TIMEOUT_US  1500000u   // si no arranca en este tiempo, desarma
#define MOTOR_CHECK_MIN_RPM         600u


// ===========================================================================
// 4. RADIO, ARMADO Y RATES
// ===========================================================================
// Mapeo de canales
#define RC_CHANNEL_ROLL     0
#define RC_CHANNEL_PITCH    1
#define RC_CHANNEL_THROTTLE 2
#define RC_CHANNEL_YAW      3
#define RC_CHANNEL_ARM      4

// Sentido de cada eje
#define RC_SIGN_ROLL  (-1)
#define RC_SIGN_PITCH (+1)
#define RC_SIGN_YAW   (+1)

// Rango de los canales CRSF (sticks y mapeo del gas)
#define CRSF_CHANNEL_MIN 172
#define CRSF_CHANNEL_MID 992
#define CRSF_CHANNEL_MAX 1811

// Sin paquetes durante este tiempo = enlace perdido
#define CRSF_FAILSAFE_TIMEOUT_US 200000u

// Armado: el switch cuenta como activado por encima de este valor CRSF
#ifndef PREARM_ARM_SWITCH_MIN
#define PREARM_ARM_SWITCH_MIN 1500
#endif
// Gas "abajo": por debajo de este valor. OJO: 988 us -> 172 pero 1000 us -> ~191.
// Si tu radio entrega 1000 us con el stick abajo, con 175 nunca arma.
#ifndef PREARM_THROTTLE_MAX
#define PREARM_THROTTLE_MAX 175
#endif
// 1 = no arma si se rechazo la calibracion del giro.
// AVISO: solo afecta al diagnostico 4. main.c exige siempre una calibracion valida.
#ifndef PREARM_REQUIRE_CAL
#define PREARM_REQUIRE_CAL 1
#endif

// Rates estilo Betaflight
#define RC_BASE_RATE_DPS 200.0f  // tasa base (RC_RATE = 1.0)
#define RC_RATE          1.00f   // multiplicador base
#define RC_EXPO          0.20f   // suavidad cerca del centro (0 = lineal)
#define RC_SUPER_RATE    0.70f   // agilidad en los extremos
// Maximo real = RC_BASE_RATE_DPS * RC_RATE / (1 - RC_SUPER_RATE) = ~667 deg/s


// ===========================================================================
// 5. IMU (MPU6500)
// ===========================================================================
// Fondo de escala del giroscopio en deg/s: 250, 500, 1000 o 2000
#define GYRO_FULL_SCALE_DPS 2000

// LSB/(deg/s). Nominales: 250->131.0, 500->65.5, 1000->32.8, 2000->16.4.
// Debe corresponder al fondo de escala; si no, se usa el nominal.
#define GYRO_SENSITIVITY_LSB_PER_DPS 16.4f
// Desvio maximo aceptado respecto del nominal (fraccion)
#define GYRO_SENSITIVITY_MAX_DEVIATION 0.25f

// Filtro interno del giro: 7 = 3600 Hz de banda y salida a 8 kHz;
// 1 = 184 Hz y salida a 1 kHz (solo para bucles de 1 kHz).
#define MPU_DLPF_CFG       0x07
#define MPU_ACCEL_DLPF_CFG 0x01   // 218 Hz
#define MPU_SMPLRT_DIV     0x00   // sin efecto con MPU_DLPF_CFG 0 o 7

_Static_assert((MPU_DLPF_CFG == 0 || MPU_DLPF_CFG == 7)
                   ? (MPU_SAMPLE_HZ == 8000)
                   : (MPU_SAMPLE_HZ == 1000 / (1 + MPU_SMPLRT_DIV)),
               "MPU_SAMPLE_HZ no coincide con MPU_DLPF_CFG / MPU_SMPLRT_DIV");

#define ACCEL_SENSITIVITY_LSB_PER_G 16384.0f  // escala +-2 g

// Calibracion bloqueante (menu de debug y diagnosticos): ~2 s
#define GYRO_CALIBRATION_SAMPLES        1000
#define GYRO_CALIBRATION_SAMPLE_MS      2
// Calibracion online: 10 bloques estables de 25 ms (250 ms a 2 kHz),
// seguidos por 2 s de muestras para estimar el bias.
#define GYRO_CALIBRATION_LOOP_SAMPLES (LOOP_FREQ_HZ * 2)
#define GYRO_CALIBRATION_SETTLE_BLOCK_SAMPLES 50u
#define GYRO_CALIBRATION_SETTLE_REQUIRED_BLOCKS 10u
// Criterios de rechazo: ajustarlos con las cifras que imprime cada intento
// Movimiento maximo (pico a pico, LSB). Si se rechaza estando quieto, subir a ~400.
#define GYRO_CALIBRATION_MAX_SPREAD_LSB 300
#define GYRO_CALIBRATION_MAX_STD_LSB    60.0f
#define GYRO_CALIBRATION_MAX_BIAS_DPS   10.0f   // mas que esto es giro, no sesgo
#define GYRO_CALIBRATION_MAX_DRIFT_DPS  1.0f    // entre bloques de 0,2 s
#define ACCEL_CALIBRATION_MAX_DRIFT_G   0.03f
#define ACCEL_CALIBRATION_MIN_G         0.85f   // modulo aceptado en reposo
#define ACCEL_CALIBRATION_MAX_G         1.15f

// Offsets del acelerometro (LSB, ejes del sensor). Se miden UNA vez con el dron
// nivelado, usando la linea "[CAL] offsets accel" del arranque.
#define ACCEL_OFFSET_X_LSB 0.0f
#define ACCEL_OFFSET_Y_LSB 0.0f
#define ACCEL_OFFSET_Z_LSB 0.0f

// Filtro complementario de angulos
#define ATTITUDE_COMPLEMENTARY_TAU_S 0.245f

// Estimador de actitud (cuaternion + correccion del acelerometro).
// 0 reproduce el comportamiento del firmware de vuelo del 7/12/2026:
// el control PID usa gyro directamente y la estimacion queda desactivada.
#ifndef ATTITUDE_ESTIMATION_ENABLED
#define ATTITUDE_ESTIMATION_ENABLED 1
#endif
#if (ATTITUDE_ESTIMATION_ENABLED != 0) && (ATTITUDE_ESTIMATION_ENABLED != 1)
#error "ATTITUDE_ESTIMATION_ENABLED debe ser 0 o 1"
#endif


// ===========================================================================
// 6. FILTROS DEL GIROSCOPIO
// Cadena: [filtro RPM] -> [notch estatico] -> PT1 -> biquad pasa-bajos
// ===========================================================================
// Con filtro RPM los pasa-bajos pueden ir mas altos (menos retardo)
#if DSHOT_BIDIRECTIONAL
    #ifndef GYRO_PT1_CUTOFF_HZ
    #define GYRO_PT1_CUTOFF_HZ  100.0f
    #endif
    #ifndef GYRO_LPF2_CUTOFF_HZ
    #define GYRO_LPF2_CUTOFF_HZ 220.0f
    #endif
#else
    #ifndef GYRO_PT1_CUTOFF_HZ
    #define GYRO_PT1_CUTOFF_HZ  90.0f
    #endif
    #ifndef GYRO_LPF2_CUTOFF_HZ
    #define GYRO_LPF2_CUTOFF_HZ 180.0f
    #endif
#endif

// Notch estatico opcional (Hz enteros; 0 = desactivado)
#ifndef GYRO_STATIC_NOTCH_HZ
#define GYRO_STATIC_NOTCH_HZ 0
#endif
#ifndef GYRO_STATIC_NOTCH_Q
#define GYRO_STATIC_NOTCH_Q 4.0f
#endif

// Diagnóstico de bucle completo: 1 = firmware de banco con Dynamic Notch;
// 0 = firmware normal de vuelo. No inicializa receptor ni DShot.
#ifndef CONTROL_LOOP_DIAGNOSTIC_MODE
#define CONTROL_LOOP_DIAGNOSTIC_MODE 0
#endif

// Dynamic Notch basado en SDFT. Se mantiene habilitado tanto en vuelo como
// en el firmware de diagnóstico; puede desactivarse con -DDYNAMIC_NOTCH_ENABLED=0.
#ifndef DYNAMIC_NOTCH_ENABLED
#if CONTROL_LOOP_DIAGNOSTIC_MODE
#define DYNAMIC_NOTCH_ENABLED 1
#else
#define DYNAMIC_NOTCH_ENABLED 1
#endif
#endif

#ifndef DYNAMIC_NOTCH_MIN_HZ
#define DYNAMIC_NOTCH_MIN_HZ 130u
#endif
#ifndef DYNAMIC_NOTCH_MAX_HZ
#define DYNAMIC_NOTCH_MAX_HZ 420u
#endif
#ifndef DYNAMIC_NOTCH_Q
#define DYNAMIC_NOTCH_Q 5.0f
#endif
// Magnitud mínima de la componente detectada, expresada en Q16.16 rad/s.
// 9830 ~= 0.15 rad/s; se compara en magnitud cuadrática sin sqrt().
#ifndef DYNAMIC_NOTCH_MIN_AMPLITUDE_Q16
#define DYNAMIC_NOTCH_MIN_AMPLITUDE_Q16 9830u
#endif
#ifndef DYNAMIC_NOTCH_UPDATE_DIV
#define DYNAMIC_NOTCH_UPDATE_DIV 4u
#endif
#ifndef DYNAMIC_NOTCH_STABILITY_SCANS
#define DYNAMIC_NOTCH_STABILITY_SCANS 3u
#endif
#ifndef DYNAMIC_NOTCH_STABILITY_BAND_HZ
#define DYNAMIC_NOTCH_STABILITY_BAND_HZ 25u
#endif
#ifndef DYNAMIC_NOTCH_MAX_SLEW_HZ
#define DYNAMIC_NOTCH_MAX_SLEW_HZ 5.0f
#endif

#if (DYNAMIC_NOTCH_ENABLED != 0) && (DYNAMIC_NOTCH_ENABLED != 1)
#error "DYNAMIC_NOTCH_ENABLED debe ser 0 o 1"
#endif
_Static_assert(DYNAMIC_NOTCH_MIN_HZ > 0u &&
               DYNAMIC_NOTCH_MIN_HZ < DYNAMIC_NOTCH_MAX_HZ &&
               DYNAMIC_NOTCH_MAX_HZ < LOOP_FREQ_HZ / 2u,
               "Rango de frecuencia Dynamic Notch invalido");
_Static_assert(DYNAMIC_NOTCH_UPDATE_DIV > 0u &&
               DYNAMIC_NOTCH_STABILITY_SCANS > 0u,
               "Divisores y estabilidad Dynamic Notch deben ser > 0");

// Filtro RPM (solo con DShot bidireccional)
#define RPM_FILTER_HARMONICS  3
#define RPM_FILTER_Q          4.0f    // Q inicial; luego se ajusta por armonico:
#define RPM_FILTER_Q_H1       3.0f    //   fundamental (desbalance)
#define RPM_FILTER_Q_H2       4.0f    //   2x (paso de pala)
#define RPM_FILTER_Q_H3       5.0f    //   3x
#define RPM_FILTER_MIN_HZ     80.0f
#define RPM_FILTER_MAX_FRAC   0.45f   // fraccion de LOOP_FREQ_HZ: por encima se apaga
#define RPM_FILTER_HYST_HZ    2.0f    // no recalcular si se movio menos
#ifndef RPM_FILTER_UPDATES_PER_CALL
#define RPM_FILTER_UPDATES_PER_CALL 2 // notches recalculados por ciclo
#endif
#define RPM_HOLD_SAMPLES (LOOP_FREQ_HZ / 200)  // 5 ms sin telemetria antes de soltar

_Static_assert(GYRO_PT1_CUTOFF_HZ < LOOP_FREQ_HZ / 2 &&
               GYRO_LPF2_CUTOFF_HZ < LOOP_FREQ_HZ / 2 &&
               GYRO_STATIC_NOTCH_HZ < LOOP_FREQ_HZ / 2,
               "Un filtro del giro supera Nyquist (LOOP_FREQ_HZ / 2)");


// ===========================================================================
// 7. PID Y FEEDFORWARD
// ===========================================================================
// Ganancias iniciales (los cambios por radio no se guardan al reiniciar)
#define ROLL_KP   162.0f
#define ROLL_KI   110.0f
#define ROLL_KD   0.006f

#define PITCH_KP  162.0f
#define PITCH_KI  110.0f
#define PITCH_KD  0.006f

#define YAW_KP    175.0f
#define YAW_KI    90.0f
#define YAW_KD    0.0f

// Feedforward inicial
#define ATT_FF_ROLL   0.25f
#define ATT_FF_PITCH  0.25f
#define ATT_FF_YAW    0.25f

// Limites por eje: salida total, termino I y termino FF
#define ROLL_MAX_OUTPUT   500.0f
#define ROLL_MAX_I        200.0f

#define PITCH_MAX_OUTPUT  500.0f
#define PITCH_MAX_I       200.0f

#define YAW_MAX_OUTPUT    300.0f
#define YAW_MAX_I         100.0f


// Umbral de throttle bajo para la proteccion I-term en tierra (CRSF).
// Con Airmode activo, el I-term se conserva despues de cruzar el umbral de
// activacion; a throttle bajo solo se reinicia con roll/pitch centrados.
#ifndef THROTTLE_I_RESET
#define THROTTLE_I_RESET 250u
#endif

// Politica I-term de Airmode: 1 = enclava la habilitacion de I al superar
// el umbral de throttle; 0 = resetea I cuando el throttle vuelve a minimo.
// Esto no implementa compensacion colectiva del mixer (motor-idle lift).
#ifndef AIRMODE_ENABLED
#define AIRMODE_ENABLED 1
#endif
// Airmode se considera activado tras superar este porcentaje del recorrido
// CRSF de throttle, y permanece enclavado hasta desarmar.
#ifndef AIRMODE_ACTIVATION_THROTTLE_PERCENT
#define AIRMODE_ACTIVATION_THROTTLE_PERCENT 25u
#endif
#ifndef ITERM_GROUND_STICK_DEADBAND
#define ITERM_GROUND_STICK_DEADBAND 25u
#endif
#if AIRMODE_ACTIVATION_THROTTLE_PERCENT > 100u
#error "AIRMODE_ACTIVATION_THROTTLE_PERCENT debe estar entre 0 y 100"
#endif

// I-term Relax basado en setpoint: 0 = OFF, 1 = Roll/Pitch, 2 = Roll/Pitch/Yaw.
// Se inhibe la acumulacion de I mientras el setpoint cambia mas rapido que el
// umbral indicado (rad/s). No borra el integrador ya acumulado.
#ifndef ITERM_RELAX_MODE
#define ITERM_RELAX_MODE 1
#endif
#ifndef ITERM_RELAX_SETPOINT_RATE_RAD_S
#define ITERM_RELAX_SETPOINT_RATE_RAD_S 5.0f
#endif

// Anti-Gravity: refuerza temporalmente la acumulacion de I ante cambios de gas.
// Se aplica solo a Roll/Pitch; el refuerzo vuelve gradualmente a 1.0.
#ifndef ANTI_GRAVITY_ENABLED
#define ANTI_GRAVITY_ENABLED 1
#endif
#ifndef ANTI_GRAVITY_THROTTLE_DELTA
#define ANTI_GRAVITY_THROTTLE_DELTA 30u
#endif
#ifndef ANTI_GRAVITY_I_BOOST
#define ANTI_GRAVITY_I_BOOST 2.0f
#endif
#ifndef ANTI_GRAVITY_DECAY_S
#define ANTI_GRAVITY_DECAY_S 0.10f
#endif

#if (ANTI_GRAVITY_ENABLED != 0) && (ANTI_GRAVITY_ENABLED != 1)
#error "ANTI_GRAVITY_ENABLED debe ser 0 o 1"
#endif
#if ANTI_GRAVITY_THROTTLE_DELTA < 1
#error "ANTI_GRAVITY_THROTTLE_DELTA debe ser mayor que cero"
#endif

_Static_assert(ANTI_GRAVITY_I_BOOST >= 1.0f,
               "ANTI_GRAVITY_I_BOOST debe ser >= 1.0");
_Static_assert(ANTI_GRAVITY_DECAY_S > 0.0f,
               "ANTI_GRAVITY_DECAY_S debe ser mayor que cero");

// Filtros internos del PID
#define PID_D_FILTER_CUTOFF_HZ  100.0f  // termino D (PT2)
#define PID_FF_FILTER_CUTOFF_HZ 40.0f   // derivada del setpoint


// ===========================================================================
// 8. MIXER
// ===========================================================================
// 1 si la diagonal M1 (atras-der) + M4 (adelante-izq) gira en horario vista
// desde arriba, 0 si la horaria es M2 + M3.
#define MIXER_YAW_CW_DIAGONAL_M1_M4 1


// ===========================================================================
// 9. BATERIA
// ===========================================================================
#define BATTERY_CELL_COUNT 3          // 3 -> 3S, 4 -> 4S
#define BATTERY_R1_OHMS    47000u     // entre V+ bateria y el pin ADC
#define BATTERY_R2_OHMS    10000u     // entre el pin ADC y GND

#define BATTERY_CELL_MIN_MV 3400u
#define BATTERY_CELL_MAX_MV 4200u

#define BATTERY_VOLTAGE_ADC_PIN        26
#define BATTERY_CURRENT_ADC_PIN        27
#define BATTERY_CURRENT_SENSOR_ENABLED 0
#define BATTERY_CURRENT_OFFSET_V       0.0f
#define BATTERY_CURRENT_SCALE_A_V      40.0f

#define BATTERY_SAMPLE_PERIOD_US 20000u  // 50 Hz
#define BATTERY_FILTER_ALPHA     0.1f

#define BATTERY_ADC_VREF_V 3.3f
#define BATTERY_ADC_MAX    4095.0f

// Derivados: no tocar (en el RP2040 la entrada ADC 0 es GPIO26)
#define BATTERY_VOLTAGE_ADC_INPUT (BATTERY_VOLTAGE_ADC_PIN - 26)
#define BATTERY_CURRENT_ADC_INPUT (BATTERY_CURRENT_ADC_PIN - 26)
#define BATTERY_CELL_MIN_V  ((float)BATTERY_CELL_MIN_MV / 1000.0f)
#define BATTERY_CELL_MAX_V  ((float)BATTERY_CELL_MAX_MV / 1000.0f)
#define BATTERY_PACK_MAX_V      ((float)BATTERY_CELL_COUNT * BATTERY_CELL_MAX_V)
#define BATTERY_VOLTAGE_DIVIDER ((float)(BATTERY_R1_OHMS + BATTERY_R2_OHMS) / (float)BATTERY_R2_OHMS)
// Vbat = raw * BATTERY_VOLTS_PER_COUNT
#define BATTERY_VOLTS_PER_COUNT \
    (BATTERY_ADC_VREF_V / BATTERY_ADC_MAX * BATTERY_VOLTAGE_DIVIDER)

_Static_assert(
    ((unsigned long long)BATTERY_CELL_COUNT * BATTERY_CELL_MAX_MV * BATTERY_R2_OHMS)
        / (BATTERY_R1_OHMS + BATTERY_R2_OHMS) <= 3300ull,
    "Divisor de bateria: el ADC superaria 3.3 V con la bateria llena");


// ===========================================================================
// 10. TELEMETRIA Y GPS
// ===========================================================================
// Periodos de envio por tipo de trama (microsegundos)
#define TELEMETRY_ATTITUDE_PERIOD_US    100000u   // 10 Hz
#define TELEMETRY_BATTERY_PERIOD_US     200000u   // 5 Hz
#define TELEMETRY_GPS_PERIOD_US         500000u   // 2 Hz
#define TELEMETRY_FLIGHT_MODE_PERIOD_US 1000000u  // 1 Hz

#define GPS_FIX_TIMEOUT_US 3000000u


// ===========================================================================
// 11. DEPURACION Y DIAGNOSTICO
// ===========================================================================
// Estadisticas del bucle por USB (solo se imprimen desarmado)
#define LOOP_STATS_ENABLED   0
#define LOOP_STATS_PERIOD_US 2000000u

// Menu del giroscopio: cuesta ~16 % del bucle y sus printf pueden bloquear el USB
#ifndef GYRO_DEBUG_ENABLED
#define GYRO_DEBUG_ENABLED 0
#endif
#define GYRO_DEBUG_PRINT_PERIOD_US  250000u
#define GYRO_DEBUG_SATURATION_LSB   32000
#define GYRO_DEBUG_SENSITIVITY_STEP 0.1f
#define GYRO_DEBUG_MOVEMENT_DPS     3.0f   // por encima se reinicia la medicion de deriva
#define GYRO_DEBUG_MAX_CROSS_AXIS   0.10f

// Contadores y capturas de la telemetria DShot (descomentar para activar)
// #define DSHOT_DEBUG

// Mains de diagnostico (src/diag/)
#ifndef FILTER_DIAGNOSTIC_MODE
#define FILTER_DIAGNOSTIC_MODE 0  // 1 = ejecuta benchmark aislado y bloquea el arranque de vuelo
#endif
#ifndef ARM_DSHOT_DIAGNOSTIC_MODE
#define ARM_DSHOT_DIAGNOSTIC_MODE 0 // 1 = RC sintetico + salidas simuladas + telemetria ESC individual
#endif
#ifndef ARMING_RUNTIME_DIAGNOSTIC
#define ARMING_RUNTIME_DIAGNOSTIC 0 // 1 = registra el armado REAL por USB CDC, sin alterar la logica de vuelo
#endif

// Instrumentacion IMU/control.
// La logica operativa de seguridad (overflow, timeout, continuidad y failsafe)
// permanece siempre activa; no necesita cronometraje adicional.
// LOOP mide FIFO, latencias del bucle, control de alto nivel y salidas.
// ATTITUDE mide subfases internas del estimador/filtros/PID.
// DSHOT mide las subfases internas de TX/RX del driver.
// ATTITUDE y DSHOT se publican mediante el informe LOOP, por lo que requieren
// IMU_DIAG_LOOP_DETAIL=1.
// IMU_FIFO_DIAGNOSTIC se conserva por compatibilidad: 1 activa los tres.
#define IMU_DIAG_LOAD_DETAIL       0
#define IMU_DIAG_AGE_DETAIL        0
#define IMU_DIAG_LOOP_DETAIL       0
#define IMU_DIAG_ATTITUDE_DETAIL   0
#define IMU_DIAG_DSHOT_DETAIL      0

#ifndef IMU_DIAGNOSTICS_ENABLED
#define IMU_DIAGNOSTICS_ENABLED 0
#endif
#ifndef IMU_FIFO_DIAGNOSTIC
#define IMU_FIFO_DIAGNOSTIC 0
#endif
#if (IMU_DIAGNOSTICS_ENABLED != 0) && (IMU_DIAGNOSTICS_ENABLED != 1)
#error "IMU_DIAGNOSTICS_ENABLED debe ser 0 o 1"
#endif
#if (IMU_FIFO_DIAGNOSTIC != 0) && (IMU_FIFO_DIAGNOSTIC != 1)
#error "IMU_FIFO_DIAGNOSTIC debe ser 0 o 1"
#endif

#ifndef IMU_DIAG_LOAD_DETAIL
#define IMU_DIAG_LOAD_DETAIL 0
#endif
#ifndef IMU_DIAG_AGE_DETAIL
#define IMU_DIAG_AGE_DETAIL 0
#endif
#ifndef IMU_DIAG_LOOP_DETAIL
#define IMU_DIAG_LOOP_DETAIL IMU_FIFO_DIAGNOSTIC
#endif
#ifndef IMU_DIAG_ATTITUDE_DETAIL
#define IMU_DIAG_ATTITUDE_DETAIL IMU_FIFO_DIAGNOSTIC
#endif
#ifndef IMU_DIAG_DSHOT_DETAIL
#define IMU_DIAG_DSHOT_DETAIL IMU_FIFO_DIAGNOSTIC
#endif

#if (IMU_DIAG_LOAD_DETAIL != 0) && (IMU_DIAG_LOAD_DETAIL != 1)
#error "IMU_DIAG_LOAD_DETAIL debe ser 0 o 1"
#endif
#if (IMU_DIAG_AGE_DETAIL != 0) && (IMU_DIAG_AGE_DETAIL != 1)
#error "IMU_DIAG_AGE_DETAIL debe ser 0 o 1"
#endif
#if (IMU_DIAG_LOOP_DETAIL != 0) && (IMU_DIAG_LOOP_DETAIL != 1)
#error "IMU_DIAG_LOOP_DETAIL debe ser 0 o 1"
#endif
#if (IMU_DIAG_ATTITUDE_DETAIL != 0) && (IMU_DIAG_ATTITUDE_DETAIL != 1)
#error "IMU_DIAG_ATTITUDE_DETAIL debe ser 0 o 1"
#endif
#if (IMU_DIAG_DSHOT_DETAIL != 0) && (IMU_DIAG_DSHOT_DETAIL != 1)
#error "IMU_DIAG_DSHOT_DETAIL debe ser 0 o 1"
#endif
#if IMU_DIAGNOSTICS_ENABLED && \
    (IMU_DIAG_ATTITUDE_DETAIL || IMU_DIAG_DSHOT_DETAIL) && \
    !IMU_DIAG_LOOP_DETAIL
#error "ATTITUDE_DETAIL y DSHOT_DETAIL requieren LOOP_DETAIL para publicar el informe"
#endif

#define IMU_DIAG_LOAD_ENABLED \
    (IMU_DIAGNOSTICS_ENABLED && IMU_DIAG_LOAD_DETAIL)
#define IMU_DIAG_AGE_ENABLED \
    (IMU_DIAGNOSTICS_ENABLED && IMU_DIAG_AGE_DETAIL)
#define IMU_DIAG_LOOP_ENABLED \
    (IMU_DIAGNOSTICS_ENABLED && IMU_DIAG_LOOP_DETAIL)
#define IMU_DIAG_ATTITUDE_ENABLED \
    (IMU_DIAGNOSTICS_ENABLED && IMU_DIAG_ATTITUDE_DETAIL)
#define IMU_DIAG_DSHOT_ENABLED \
    (IMU_DIAGNOSTICS_ENABLED && IMU_DIAG_DSHOT_DETAIL)
#if ARMING_RUNTIME_DIAGNOSTIC && DSHOT_BIDIRECTIONAL
#ifndef DSHOT_DEBUG
#define DSHOT_DEBUG
#endif
#endif // ARMING_RUNTIME_DIAGNOSTIC && DSHOT_BIDIRECTIONAL
#if ARMING_RUNTIME_DIAGNOSTIC && (CONTROL_LOOP_DIAGNOSTIC_MODE || FILTER_DIAGNOSTIC_MODE || ARM_DSHOT_DIAGNOSTIC_MODE)
#error "ARMING_RUNTIME_DIAGNOSTIC requiere el firmware de vuelo normal"
#endif
#if ARM_DSHOT_DIAGNOSTIC_MODE
#ifndef DSHOT_DEBUG
#define DSHOT_DEBUG
#endif
#endif
#if (CONTROL_LOOP_DIAGNOSTIC_MODE + FILTER_DIAGNOSTIC_MODE + ARM_DSHOT_DIAGNOSTIC_MODE) > 1
#error "Seleccione un solo modo de diagnostico por compilacion"
#endif
#ifndef DIAG_SIMULATE_BLOCKING
#define DIAG_SIMULATE_BLOCKING 0
#endif
#ifndef DIAG_DSHOT_SPIN_TEST
#define DIAG_DSHOT_SPIN_TEST 0       // 1 = gira motores: SIN HELICES
#endif
#ifndef DIAG_DSHOT_SPIN_THROTTLE
#define DIAG_DSHOT_SPIN_THROTTLE 150u
#endif

#endif // CONFIG_CONFIG_H
