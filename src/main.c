#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hal/mpu/mpu.h"
#include "hal/rx/crossfire.h"
#include "math/fixed_point.h"
#include "core/attitude.h"
#include "control/mixer.h"
#include "hal/esc/dshot.h"
#include "hal/gps/gps.h"
#include "hal/battery/battery.h"
#include "telemetry/telemetry.h"
#include "debug/gyro_debug.h"
#include "config/config.h"
#include "diag/prearm.h"
#include "control/motor_check.h"

#define SAFE_ARMED_IDLE_THROTTLE DSHOT_MIN_THROTTLE
#if DSHOT_BIDIRECTIONAL
#define RPM_TO_HZ (1.0f / 60.0f)
#endif

// Contador de flancos DRDY (8 kHz): un contador y no un flag, para poder
// detectar muestras perdidas si el bucle se atrasa.
volatile uint32_t drdy_count = 0;

//(MPU DRDY)
void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == MPU_PIN_DRDY) { // Pin DRDY
        drdy_count++;
    }
}

static void print_calibration_attempt(mpu_cal_status_t st) {
    static const char *const text[] = {
        "en curso", "OK", "RECHAZADA: movimiento o vibracion",
        "RECHAZADA: girando, o sesgo demasiado grande",
        "RECHAZADA: acelerometro inestable o distinto de 1 g"
    };
    const mpu_calibration_t *c = mpu_get_calibration();
    printf("[CAL] %s\n", text[st]);
    printf("[CAL] giro medio %+.1f %+.1f %+.1f | desvio %.1f %.1f %.1f | pico a pico %ld %ld %ld (LSB)\n",
           (double)c->gyro_mean_lsb[0], (double)c->gyro_mean_lsb[1], (double)c->gyro_mean_lsb[2],
           (double)c->gyro_std_lsb[0], (double)c->gyro_std_lsb[1], (double)c->gyro_std_lsb[2],
           (long)c->gyro_spread_lsb[0], (long)c->gyro_spread_lsb[1], (long)c->gyro_spread_lsb[2]);
    if (st == MPU_CAL_OK) {
        // Solo sirve si el dron está nivelado: copiar en config/config.h
        const float z = c->accel_mean_lsb[2];
        printf("[CAL] offsets accel (si esta nivelado): X=%.0f Y=%.0f Z=%.0f\n",
               (double)c->accel_mean_lsb[0], (double)c->accel_mean_lsb[1],
               (double)(z - (z < 0.0f ? -ACCEL_SENSITIVITY_LSB_PER_G : ACCEL_SENSITIVITY_LSB_PER_G)));
    }
}

int main() {
    // El reloj va primero: SPI, UART y PIO calculan sus divisores a partir de el
#if SYS_CLOCK_KHZ != 125000
    vreg_set_voltage(SYS_VREG_VOLTAGE);
    sleep_ms(2);
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);
#endif

    //debug serial
    stdio_init_all();
    sleep_ms(2000); // Pausa breve
    printf("[DEBUG] Sistema iniciando a %u MHz, bucle %u Hz, DShot %s\n",
           (unsigned)(clock_get_hz(clk_sys) / 1000000u), (unsigned)LOOP_FREQ_HZ,
           DSHOT_BIDIRECTIONAL ? "bidireccional (filtro RPM)" : "unidireccional (sin filtro RPM)");

    // --- Inicio del sensor MPU6500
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

    const bool imu_detected = mpu_init(&cfg);
    printf("[DEBUG] MPU6500 %s\n", imu_detected ? "inicializado" : "NO RESPONDE: no se podra armar");
    mpu_enable_drdy();

    // La calibración del giro se hace dentro del bucle principal, se reintenta
    // sola y sin ella no se puede armar.

    // Habilitar interrupción física en el flanco de subida del pin DRDY
    gpio_set_irq_enabled_with_callback(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE, true, &gpio_callback);

    // --- Inicialización de periféricos ---
    crsf_init();
    //gps_init();
    battery_init();
    telemetry_init();
    attitude_init();
    attitude_set_mode(FLIGHT_MODE_ACRO);
    mixer_init();
    #if GYRO_DEBUG_ENABLED
        gyro_debug_init();
    #endif
    const bool dshot_ok = dshot_init(MOTOR_BASE_PIN);
    for (int i = 0; i < 4; ++i) {
        dshot_set_throttle(i, 0);
    }
    printf("[DEBUG] Periféricos y motores inicializados\n");

    uint32_t last_sample_us = time_us_32();
    static bool esc_armed = false;
    static attitude_cmd_t last_attitude_cmd = {0};
    static mixer_output_t last_motor_cmd = {0};
    uint16_t esc_throttle[4] = {0, 0, 0, 0};

    bool imu_fault = false;

    bool cal_running = false;
    uint32_t cal_wait_t0 = time_us_32();
    bool switch_seen_low = false;
    prearm_reason_t prearm = PREARM_CAL;

    // Aviso de calibración lista: dos tonos distintos de BEEP1, sin dejar de
    // mandar señal a los ESC.
    uint8_t beep_step = 0;          // 0 = nada, 1 = primer tono, 2 = segundo
    uint32_t beep_t0 = 0;
    uint8_t beep_frames = 0;

#if DSHOT_BIDIRECTIONAL
    static motor_check_t mcheck;
    int esc_silent = 1;             // motor sin respuesta (0 = ninguno)
    int motor_failed = 0;           // motor que no arrancó en el último armado
#endif
    char status_text[16] = "NO CALIB";

    uint32_t drdy_seen = drdy_count;   // flancos ya atendidos
    uint8_t  group = 0;                // muestras de 8 kHz juntadas para el ciclo actual
    uint32_t housekeeping_count = 0;

    // Se pone en true cuando una llamada bloqueante (dshot_arm/dshot_disarm,
    // printf por USB) pudo haber frenado el bucle. Al final de la seccion de
    // motores se resincroniza el estado del IMU: sin esto, last_sample_us
    // queda viejo, imu_stale da verdadero y salta un failsafe falso que
    // desarma de inmediato.
    bool resync_imu = false;

#if LOOP_STATS_ENABLED
    uint32_t stat_busy_us = 0, stat_max_us = 0, stat_missed = 0;
    uint32_t stat_t0 = time_us_32();
#endif

    while (true) {
        // 1. Procesar datos del receptor Crossfire (No bloqueante)
        const crsf_data_t* rc_data = crsf_get_data();
        if (crsf_update()) {
            // CRSF entrega valores entre ~172 y ~1811 (centro en 992)
        }
        crsf_pid_cmd_t pid_cmd;
        if (crsf_get_pid_cmd(&pid_cmd)) {
            uint8_t status = esc_armed
                ? PID_STATUS_ARMED
                : attitude_set_pid(pid_cmd.axis, pid_cmd.kp, pid_cmd.ki,
                                   pid_cmd.kd, pid_cmd.kff);
            crsf_send_pid_ack(pid_cmd.seq, pid_cmd.axis, status);
        }

        // 2. Procesar datos del MPU (Acelerómetro y Giroscopio)
        bool control_ran = false;
        const uint32_t pending = drdy_count - drdy_seen;
        const uint32_t t_work0 = time_us_32();
        if (pending != 0) {
            drdy_seen += pending;
            #if LOOP_STATS_ENABLED
                if (pending > 1) stat_missed += pending - 1;
            #endif

            if (++group < LOOP_DECIMATION) {
                // Muestra intermedia: solo se lee y acumula el giroscopio
                mpu_accumulate_gyro();
            } else {
                // Ultima muestra del grupo: rafaga de 14 bytes (acelerometro + giro)
                mpu_accumulate_imu();
                group = 0;

                q16_16 accel_data[3];
                q16_16 gyro_data[3];
                mpu_take_averaged_imu_fixed(accel_data, gyro_data);

                // Paso de integracion real entre ciclos de control: dar por hecho el
                // nominal falsea la deriva, los angulos integrados y las ganancias I.
                const uint32_t sample_us = time_us_32();
                float dt_s = (float)(sample_us - last_sample_us) * 1e-6f;
                last_sample_us = sample_us;
                if (dt_s <= 0.0f || dt_s > LOOP_MAX_DT_S) {
                    dt_s = NOMINAL_LOOP_DT_S; // primera muestra o pausa anormal
                }

                #if GYRO_DEBUG_ENABLED
                    gyro_debug_feed(gyro_data, accel_data, dt_s);
                #endif

                // Telemetria de RPM de los ESC para el filtro RPM: solo existe
                // con DShot bidireccional.
                #if DSHOT_BIDIRECTIONAL
                for (int m = 0; m < 4; ++m) {
                    uint32_t rpm;
                    const bool ok = dshot_get_rpm((uint8_t)m, &rpm);
                    attitude_set_motor_hz((uint8_t)m, ok, ok ? (float)rpm * RPM_TO_HZ : 0.0f);
                    motor_check_reply(&mcheck, m, ok, ok ? rpm : 0, sample_us);
                }
                #endif
                //attitude_estimate(accel_data, gyro_data, dt_s);
                attitude_update(rc_data, gyro_data, &last_attitude_cmd, dt_s);
                mixer_mix(&last_attitude_cmd, &last_motor_cmd);
                control_ran = true;

                // Calibración del giro: solo desarmado y mientras no haya una válida
                if (!esc_armed && !mpu_get_calibration()->valid &&
                    time_us_32() - cal_wait_t0 >= GYRO_CALIBRATION_SETTLE_US) {
                    if (!cal_running) {
                        mpu_cal_start(GYRO_CALIBRATION_LOOP_SAMPLES, GYRO_CALIBRATION_MAX_SPREAD_LSB);
                        cal_running = true;
                    }
                    const mpu_cal_status_t st = mpu_cal_feed();
                    if (st != MPU_CAL_RUNNING) {
                        cal_running = false;
                        print_calibration_attempt(st);
                        if (st == MPU_CAL_OK) {
                            beep_step = 1;
                            beep_frames = 0;
                            beep_t0 = time_us_32();
                        }
                        resync_imu = true;   // el printf pudo frenar el bucle
                    }
                }
            }
        }

        const bool imu_stale = (time_us_32() - last_sample_us) > IMU_TIMEOUT_US;
        if (imu_stale) {
            imu_fault = true;
        } else if (rc_data->channels[RC_CHANNEL_ARM] <= PREARM_ARM_SWITCH_MIN) {
            imu_fault = false;   // solo se libera con el switch en desarmado
        }

        // Condiciones de armado (las mismas que usan los diagnósticos). Tras
        // arrancar o tras una falla hay que ver el switch abajo antes de armar.
        const prearm_in_t pin = {
            .rc_connected = rc_data->is_connected,
            .imu_ok = imu_detected && !imu_fault,
            .cal_ok = mpu_get_calibration()->valid,
            .dshot_ok = dshot_ok,
            .arm_switch = rc_data->channels[RC_CHANNEL_ARM] > PREARM_ARM_SWITCH_MIN,
            .throttle_low = rc_data->channels[RC_CHANNEL_THROTTLE] < PREARM_THROTTLE_MAX,
            .switch_seen_low = switch_seen_low
        };
        if (!pin.rc_connected || !pin.imu_ok || !pin.cal_ok) {
            switch_seen_low = false;
        } else if (!pin.arm_switch) {
            switch_seen_low = true;
        }
        prearm = prearm_check(&pin);
#if DSHOT_BIDIRECTIONAL
        esc_silent = motor_check_silent(&mcheck, time_us_32());
#endif

        // 3. Salida a los motores. DShot se envia UNA vez por ciclo de control:
        // el bucle despierta a 8 kHz y reenviar en cada despertar cortaria la
        // trama (y, en bidireccional, la respuesta del ESC). Con falla de IMU
        // no hay ciclos de control, asi que se sigue enviando en cada despertar.
        if (control_ran || imu_fault) {
            for (int i = 0; i < 4; ++i) {
                if (!esc_armed) {
                    esc_throttle[i] = 0;
                } else {
                    uint32_t val = (uint32_t)(last_motor_cmd.motor[i]);
                    if (val > DSHOT_MAX_THROTTLE) val = DSHOT_MAX_THROTTLE;
                    if (val < SAFE_ARMED_IDLE_THROTTLE) val = SAFE_ARMED_IDLE_THROTTLE;
                    esc_throttle[i] = (uint16_t)val;
                }
            }

            if (!rc_data->is_connected || imu_fault) {
                if (esc_armed) {
                    resync_imu = true;
                    if (dshot_disarm()) {
                        esc_armed = false;
                        printf("[DEBUG] Failsafe (%s): motores desarmados\n",
                               imu_fault ? "IMU sin datos" : "RC desconectado");
                    }
                }
                attitude_reset_pids();
                for (int i = 0; i < 4; ++i) {
                    dshot_set_throttle(i, 0);
                }
            } else {
                bool arm_switch = (rc_data->channels[RC_CHANNEL_ARM] > PREARM_ARM_SWITCH_MIN);
                bool throttle_low = (rc_data->channels[RC_CHANNEL_THROTTLE] < PREARM_THROTTLE_MAX);

                if (!esc_armed) {
                    attitude_reset_pids();
                    bool escs_ok = true;
#if DSHOT_BIDIRECTIONAL
                    escs_ok = esc_silent == 0;
#endif
                    if (arm_switch && prearm == PREARM_NONE && escs_ok) {
                        resync_imu = true;
                        if (dshot_arm()) {
                            esc_armed = true;
                            switch_seen_low = false;   // un armado por cada subida del switch
                            beep_step = 0;
#if DSHOT_BIDIRECTIONAL
                            motor_check_arm(&mcheck, time_us_32());
                            motor_failed = 0;
#endif
                            printf("[DEBUG] ¡Motores ARMADOS!\n");
                        }
                    }
                    // Pitido de calibración: el comando se repite 10 ciclos y
                    // después se sigue con throttle cero.
                    if (beep_step != 0 && !esc_armed) {
                        const uint32_t t = time_us_32() - beep_t0;
                        if (beep_frames < CAL_BEEP_FRAMES) {
                            ++beep_frames;
                            dshot_send_command(beep_step == 1 ? DSHOT_CMD_BEEP3 : DSHOT_CMD_BEEP5);
                        } else {
                            for (int i = 0; i < 4; ++i) dshot_set_throttle(i, 0);
                            if (t > CAL_BEEP_TONE_US) {
                                beep_step = beep_step == 1 ? 2 : 0;
                                beep_frames = 0;
                                beep_t0 = time_us_32();
                            }
                        }
                    } else {
                        for (int i = 0; i < 4; ++i) dshot_set_throttle(i, 0);
                    }
                } else {
                    if (!arm_switch) {
                        resync_imu = true;
                        if (dshot_disarm()) {
                            esc_armed = false;
                            printf("[DEBUG] Motores DESARMADOS por interruptor\n");
                        }
                        attitude_reset_pids();
                        for (int i = 0; i < 4; ++i) dshot_set_throttle(i, 0);
                    } else {
#if DSHOT_BIDIRECTIONAL
                        // Recién armado: ralentí hasta que los 4 motores giren
                        const int bad = motor_check_spin(&mcheck, throttle_low, time_us_32());
                        if (bad != 0) {
                            resync_imu = true;
                            if (dshot_disarm()) {
                                esc_armed = false;
                                motor_failed = bad;
                                printf("[DEBUG] Motor %d no arranco: desarmado\n", bad);
                            }
                        }
                        if (!mcheck.released) {
                            attitude_reset_pids();
                            for (int i = 0; i < 4; ++i) esc_throttle[i] = esc_armed ? SAFE_ARMED_IDLE_THROTTLE : 0;
                        }
#endif
                        for (int i = 0; i < 4; ++i) {
                            uint16_t motor_cmd = esc_throttle[i];
                            if (esc_armed && motor_cmd < SAFE_ARMED_IDLE_THROTTLE) {
                                motor_cmd = SAFE_ARMED_IDLE_THROTTLE;
                            }
                            dshot_set_throttle(i, motor_cmd);
                        }
                    }
                }
            }

            // Despues de una llamada bloqueante: descartar los DRDY acumulados
            // mientras el bucle estaba frenado y reiniciar el reloj del IMU,
            // para que no se interprete como falla del sensor ni como un dt
            // gigante. Si el sensor de verdad dejo de entregar datos, DRDY no
            // avanza y el timeout vuelve a dispararse pasados 10 ms.
            if (resync_imu) {
                resync_imu = false;
                drdy_seen = drdy_count;
                group = 0;
                last_sample_us = time_us_32();
                imu_fault = false;
            }
        }

        // 4. Tareas lentas (debug, bateria, telemetria): siguen a 1 kHz
        if (control_ran && ++housekeeping_count >= HOUSEKEEPING_DIV) {
            housekeeping_count = 0;

            // --- Debug de giroscopio y calibración (menú por puerto serie) ---
            #if GYRO_DEBUG_ENABLED
                gyro_debug_service(esc_armed);
            #endif

            //gps_update();
            battery_update();
            telemetry_set_armed(esc_armed);
            snprintf(status_text, sizeof(status_text), "%s", prearm_text(prearm, false));
#if DSHOT_BIDIRECTIONAL
            if (motor_failed != 0) {
                snprintf(status_text, sizeof(status_text), "M%d NO GIRO", motor_failed);
            } else if (esc_silent != 0 && prearm == PREARM_NONE) {
                snprintf(status_text, sizeof(status_text), "ESC M%d MUDO", esc_silent);
            }
#endif
            telemetry_set_status(status_text);
            telemetry_update();

            #if LOOP_STATS_ENABLED
                // Estando armado no se imprime: printf por USB bloquea el bucle
                const uint32_t now_us = time_us_32();
                if (now_us - stat_t0 >= LOOP_STATS_PERIOD_US) {
                    if (!esc_armed) {
                        printf("[LOOP] CPU %u %%, max %u us de %u, muestras perdidas %u\n",
                               (unsigned)((uint64_t)stat_busy_us * 100u / (now_us - stat_t0)),
                               (unsigned)stat_max_us, (unsigned)TARGET_LOOP_US,
                               (unsigned)stat_missed);
                    }
                    stat_busy_us = stat_max_us = stat_missed = 0;
                    stat_t0 = now_us;
                }
            #endif
        }

        #if LOOP_STATS_ENABLED
            if (pending != 0) {
                // Lectura SPI + filtros + PID + mixer + DShot de esta pasada
                const uint32_t work_us = time_us_32() - t_work0;
                stat_busy_us += work_us;
                if (work_us > stat_max_us) stat_max_us = work_us;
            }
        #endif

        // El ritmo lo marca el sensor: esperar el próximo DRDY, con timeout
        // para poder detectar una falla de la IMU.
        absolute_time_t limite = make_timeout_time_us(DRDY_WAIT_US);
        while (drdy_count == drdy_seen && !best_effort_wfe_or_timeout(limite)) { }
    }

    return 0;
}