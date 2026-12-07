// DIAG 4 - LOGICA DE ARMADO EN SECO (RC + IMU + prearm, SIN DShot)
// Es el main real sin motores: "arma" un flag y nada mas. Sirve para ver si la
// logica de armado/failsafe se comporta bien cuando RC e IMU funcionan por
// separado (diag 1 y 2 OK) pero juntos algo falla.
//
// Con DIAG_SIMULATE_BLOCKING=1 (por defecto) al armar/desarmar se bloquea
// 100 ms como lo hacen dshot_arm()/dshot_disarm(), para comprobar que la
// resincronizacion del IMU evita el failsafe falso. Si despues de armar el
// contador FS sube solo, esa es la causa.
//
// Telemetria (paginas rotando):
//   READY / NO RC / IMU FAULT / NO CALIB / ARM SW HIGH / THR NOT LOW / ARMED
//   RC1 IMU1 CAL1     -> 1 = bien
//   SW1 TL1 SEEN1     -> switch armado, throttle bajo, switch visto abajo
//   ARMS <n> FS <n>   -> armados logrados / desarmes por failsafe
//   A<raw> T<raw>     -> valores crudos de armado y throttle

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hal/mpu/mpu.h"
#include "hal/rx/crossfire.h"
#include "math/fixed_point.h"
#include "config/gyro.h"
#include "config/rcMap.h"
#include "config/loopConfig.h"
#include "prearm.h"
#include "diag_common.h"

#ifndef DIAG_SIMULATE_BLOCKING
#define DIAG_SIMULATE_BLOCKING 1
#endif

#define IMU_TIMEOUT_US 10000u

volatile uint32_t drdy_count = 0;

void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == 14) {
        drdy_count++;
    }
}

static inline void simulate_blocking_call(void) {
#if DIAG_SIMULATE_BLOCKING
    sleep_ms(100);
#endif
}

int main() {
    diag_clock_setup();
    stdio_init_all();
    sleep_ms(2000);
    printf("[DIAG4] Armado en seco (sin DShot)\n");

    crsf_init();

    mpu_config_t cfg = {
        .spi = spi1,
        .pin_cs = 13,
        .pin_sck = 10,
        .pin_mosi = 11,
        .pin_miso = 12,
        .pin_drdy = 14,
        .gyro_full_scale_dps = GYRO_FULL_SCALE_DPS,
        .gyro_sensitivity_lsb_per_dps = GYRO_SENSITIVITY_LSB_PER_DPS
    };
    mpu_init(&cfg);
    mpu_enable_drdy();

    printf("[DIAG4] Calibrando: no mover\n");
    const bool calibrated = mpu_calibrate(GYRO_CALIBRATION_SAMPLES, GYRO_CALIBRATION_MAX_SPREAD_LSB);
    const bool cal_ok = calibrated || !PREARM_REQUIRE_CAL;
    printf("[DIAG4] Calibracion: %s\n", calibrated ? "OK" : "RECHAZADA");

    gpio_set_irq_enabled_with_callback(14, GPIO_IRQ_EDGE_RISE, true, &gpio_callback);

    diag_pages_t d = {0};

    uint32_t drdy_seen = drdy_count;
    uint8_t group = 0;
    uint32_t last_sample_us = time_us_32();

    bool armed = false;
    bool imu_fault = false;
    bool switch_seen_low = false;
    bool resync = false;
    uint32_t arm_events = 0;
    uint32_t fs_events = 0;
    uint32_t ui_t0 = time_us_32();

    while (true) {
        const crsf_data_t *rc = crsf_get_data();
        crsf_update();

        bool control_ran = false;
        const uint32_t pending = drdy_count - drdy_seen;
        if (pending != 0) {
            drdy_seen += pending;
            if (++group < LOOP_DECIMATION) {
                mpu_accumulate_gyro();
            } else {
                mpu_accumulate_imu();
                group = 0;
                q16_16 accel_data[3];
                q16_16 gyro_data[3];
                mpu_take_averaged_imu_fixed(accel_data, gyro_data);
                last_sample_us = time_us_32();
                control_ran = true;
            }
        }

        // Misma logica que main.c
        const bool imu_stale = (time_us_32() - last_sample_us) > IMU_TIMEOUT_US;
        if (imu_stale) {
            imu_fault = true;
        } else if (rc->channels[RC_CHANNEL_ARM] <= PREARM_ARM_SWITCH_MIN) {
            imu_fault = false;
        }

        const bool rc_ok = rc->is_connected;
        const bool arm_switch = rc_ok && (rc->channels[RC_CHANNEL_ARM] > PREARM_ARM_SWITCH_MIN);
        const bool throttle_low = rc_ok && (rc->channels[RC_CHANNEL_THROTTLE] < PREARM_THROTTLE_MAX);
        if (rc_ok && !arm_switch) switch_seen_low = true;

        const prearm_in_t pin = {
            .rc_connected = rc_ok,
            .imu_ok = !imu_fault,
            .cal_ok = cal_ok,
            .dshot_ok = true,            // no hay DShot en este diag
            .arm_switch = arm_switch,
            .throttle_low = throttle_low,
            .switch_seen_low = switch_seen_low
        };
        const prearm_reason_t prearm = prearm_check(&pin);

        if (control_ran || imu_fault) {
            if (!rc_ok || imu_fault) {
                if (armed) {
                    resync = true;
                    simulate_blocking_call();
                    armed = false;
                    switch_seen_low = false;
                    ++fs_events;
                }
            } else if (!armed) {
                if (arm_switch && prearm == PREARM_NONE) {
                    resync = true;
                    simulate_blocking_call();
                    armed = true;
                    ++arm_events;
                }
            } else if (!arm_switch) {
                resync = true;
                simulate_blocking_call();
                armed = false;
            }

            if (resync) {
                resync = false;
                drdy_seen = drdy_count;
                group = 0;
                last_sample_us = time_us_32();
                imu_fault = false;
            }
        }

        const uint32_t now = time_us_32();
        if (now - ui_t0 >= 100000u) {
            ui_t0 = now;
            DIAG_SET(&d, 0, "%s", prearm_text(prearm, armed));
            DIAG_SET(&d, 1, "RC%d IMU%d CAL%d", rc_ok ? 1 : 0, imu_fault ? 0 : 1, cal_ok ? 1 : 0);
            DIAG_SET(&d, 2, "SW%d TL%d SEEN%d", arm_switch ? 1 : 0, throttle_low ? 1 : 0,
                     switch_seen_low ? 1 : 0);
            DIAG_SET(&d, 3, "ARMS %u FS %u", (unsigned)arm_events, (unsigned)fs_events);
            DIAG_SET(&d, 4, "A%u T%u", (unsigned)rc->channels[RC_CHANNEL_ARM],
                     (unsigned)rc->channels[RC_CHANNEL_THROTTLE]);
        }

        diag_service(&d);

        absolute_time_t limite = make_timeout_time_us(2000);
        while (drdy_count == drdy_seen && !best_effort_wfe_or_timeout(limite)) { }
    }
}
