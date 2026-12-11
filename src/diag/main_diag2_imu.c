// DIAG 2 - IMU / DRDY / CALIBRACION
// MPU + interrupcion DRDY + el mismo bucle de decimacion que main.c. Sin
// DShot, sin motores, sin PID. CRSF solo para poder mostrar resultados.
//
// Descarta: DRDY que no llega (IMU "stale" => failsafe permanente => nunca
// arma), calibracion rechazada, bucle mas lento de lo esperado.
//
// Telemetria (paginas rotando):
//   CAL OK / CAL FAIL
//   DRDY <Hz>      -> debe ser ~8000
//   CTRL <Hz>      -> debe ser LOOP_FREQ_HZ
//   STALE <n>      -> veces que el IMU paso de 10 ms sin datos (debe ser 0)
//   GAP <us>       -> peor hueco entre ciclos de control en el ultimo segundo
//   MISS <n>       -> muestras DRDY perdidas por atraso del bucle
//   G x y z        -> giro en deg/s (en reposo ~0)

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hal/mpu/mpu.h"
#include "hal/rx/crossfire.h"
#include "math/fixed_point.h"
#include "config/config.h"
#include "diag_common.h"

volatile uint32_t drdy_count = 0;

void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == MPU_PIN_DRDY) {
        drdy_count++;
    }
}

static int clip99(float v) {
    int i = (int)v;
    if (i > 99) i = 99;
    if (i < -99) i = -99;
    return i;
}

int main() {
    diag_clock_setup();
    stdio_init_all();
    sleep_ms(2000);
    printf("[DIAG2] IMU: DRDY esperado 8000 Hz, control %u Hz\n", (unsigned)LOOP_FREQ_HZ);

    crsf_init();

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
    mpu_init(&cfg);
    mpu_enable_drdy();

    printf("[DIAG2] Calibrando: no mover\n");
    const bool cal_ok = mpu_calibrate(GYRO_CALIBRATION_SAMPLES, GYRO_CALIBRATION_MAX_SPREAD_LSB);
    printf("[DIAG2] Calibracion: %s\n", cal_ok ? "OK" : "RECHAZADA");

    gpio_set_irq_enabled_with_callback(MPU_PIN_DRDY, GPIO_IRQ_EDGE_RISE, true, &gpio_callback);

    diag_pages_t d = {0};
    DIAG_SET(&d, 0, "CAL %s", cal_ok ? "OK" : "FAIL");
    DIAG_SET(&d, 1, "DRDY WAIT");

    uint32_t drdy_seen = drdy_count;
    uint8_t group = 0;
    uint32_t last_sample_us = time_us_32();

    uint32_t stat_t0 = time_us_32();
    uint32_t drdy_at_t0 = drdy_count;
    uint32_t ctrl_cycles = 0;
    uint32_t stale_events = 0;
    uint32_t missed = 0;
    uint32_t max_gap_us = 0;
    bool was_stale = false;
    int gyro_dps[3] = {0, 0, 0};

    while (true) {
        crsf_update();

        const uint32_t pending = drdy_count - drdy_seen;
        if (pending != 0) {
            drdy_seen += pending;
            if (pending > 1) missed += pending - 1;

            if (++group < LOOP_DECIMATION) {
                mpu_accumulate_gyro();
            } else {
                mpu_accumulate_imu();
                group = 0;

                q16_16 accel_data[3];
                q16_16 gyro_data[3];
                mpu_take_averaged_imu_fixed(accel_data, gyro_data);

                last_sample_us = time_us_32();
                ++ctrl_cycles;
                for (int i = 0; i < 3; ++i) {
                    gyro_dps[i] = clip99((float)gyro_data[i] * (57.29578f / 65536.0f));
                }
            }
        }

        const uint32_t now = time_us_32();
        const uint32_t since = now - last_sample_us;
        if (since > max_gap_us) max_gap_us = since;
        const bool stale = since > IMU_TIMEOUT_US;
        if (stale && !was_stale) ++stale_events;
        was_stale = stale;

        if (now - stat_t0 >= 1000000u) {
            const uint32_t dc = drdy_count;
            const uint32_t drdy_hz = dc - drdy_at_t0;
            DIAG_SET(&d, 1, "DRDY %uHz", (unsigned)drdy_hz);
            DIAG_SET(&d, 2, "CTRL %uHz", (unsigned)ctrl_cycles);
            DIAG_SET(&d, 3, "STALE %u", (unsigned)stale_events);
            DIAG_SET(&d, 4, "GAP %uus", (unsigned)max_gap_us);
            DIAG_SET(&d, 5, "MISS %u", (unsigned)missed);
            DIAG_SET(&d, 6, "G %d %d %d", gyro_dps[0], gyro_dps[1], gyro_dps[2]);
            printf("[DIAG2] drdy=%u Hz ctrl=%u Hz stale=%u gap=%u us miss=%u\n",
                   (unsigned)drdy_hz, (unsigned)ctrl_cycles, (unsigned)stale_events,
                   (unsigned)max_gap_us, (unsigned)missed);
            stat_t0 = now;
            drdy_at_t0 = dc;
            ctrl_cycles = 0;
            max_gap_us = 0;
        }

        diag_service(&d);

        // Igual que main.c: el ritmo lo marca el sensor, con timeout.
        absolute_time_t limite = make_timeout_time_us(2000);
        while (drdy_count == drdy_seen && !best_effort_wfe_or_timeout(limite)) { }
    }
}
