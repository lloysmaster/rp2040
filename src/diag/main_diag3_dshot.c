// DIAG 3 - ESC / DSHOT
// Solo DShot (+ CRSF para mostrar resultados). Sin IMU, sin radio de control,
// sin PID, sin mixer: aisla la senal hacia los ESC.
//
// Descarta: dshot_init() fallando, modo bidir/unidir distinto al del ESC,
// cableado/pines, ESC sin alimentacion, telemetria eRPM que no vuelve.
//
// Por defecto NO gira ningun motor (solo pitidos + tramas de MOTOR_STOP).
// Para probar giro, compilar con -DDIAG_DSHOT_SPIN_TEST=1 y SIN HELICES:
// tras 10 s gira cada motor por separado 2 s con DIAG_DSHOT_SPIN_THROTTLE.
//
// Telemetria (paginas rotando):
//   DS BI/UNI INIT OK/FAIL
//   [bidir] RX 1111  -> 1 si ese motor devolvio al menos una respuesta valida
//   [bidir] BAD <n>  -> respuestas con CRC/GCR invalido (muchas = problema de senal)
//   [bidir] M1..M4 <rpm>
//   SPIN ...         -> estado de la prueba de giro
//
// Lectura rapida:
//   - bidir y RX 0000: el ESC no responde (no hay senal, o el ESC NO esta en
//     modo bidireccional, o falta alimentacion).
//   - no hay pitidos al arrancar y RX 0000: lo mismo, revisar modo/cableado.
//   - RX 1111 pero no gira en la prueba: el problema esta en el armado/logica,
//     no en la senal.

#include <stdio.h>
#include "pico/stdlib.h"
#include "hal/esc/dshot.h"
#include "hal/rx/crossfire.h"
#include "config/config.h"
#include "diag_common.h"

#define SPIN_LEAD_MS   10000u   // espera antes de la prueba
#define SPIN_ON_MS     2000u    // cuanto gira cada motor
#define SPIN_PERIOD_MS 3500u    // inicio de un motor al siguiente

int main() {
    diag_clock_setup();
    stdio_init_all();
    sleep_ms(2000);
    printf("[DIAG3] DShot %s, prueba de giro %s\n",
           DSHOT_BIDIRECTIONAL ? "BIDIRECCIONAL" : "UNIDIRECCIONAL",
           DIAG_DSHOT_SPIN_TEST ? "ACTIVADA (SIN HELICES!)" : "desactivada");

    crsf_init();

    diag_pages_t d = {0};
    const bool ok = dshot_init(MOTOR_BASE_PIN);
    printf("[DIAG3] dshot_init: %s\n", ok ? "OK" : "FALLO");
    DIAG_SET(&d, 0, "DS %s %s", DSHOT_BIDIRECTIONAL ? "BI" : "UNI",
             ok ? "INIT OK" : "INIT FAIL");

    if (ok) {
        /* Esperar el burst inicial sin impedir que avance su estado. */
        while (dshot_sequence_busy()) {
            dshot_service();
            sleep_ms(1);
        }
        // Mismo pitido que main.c
        for (int k = 0; k < 3; ++k) {
            dshot_send_command(DSHOT_CMD_BEEP1);
            sleep_ms(500);
        }
        for (int m = 0; m < 4; ++m) dshot_set_throttle((uint8_t)m, 0);
    }

#if DSHOT_BIDIRECTIONAL
    const uint8_t spin_page = 7;
#else
    const uint8_t spin_page = 2;
    DIAG_SET(&d, 1, "NO TELEMETRY");
#endif

    uint32_t rpm_last[4] = {0, 0, 0, 0};
    bool spin_armed = false;
    const uint32_t t_start = to_ms_since_boot(get_absolute_time());
    uint32_t ui_t0 = t_start;
    absolute_time_t next = get_absolute_time();

    while (true) {
        dshot_service();
        crsf_update();

        const uint32_t t = to_ms_since_boot(get_absolute_time()) - t_start;
        int active = -1;
        const char *spin_state = "SPIN TEST OFF";
        char spin_buf[DIAG_TEXT_LEN];

#if DIAG_DSHOT_SPIN_TEST
        if (ok) {
            if (t < SPIN_LEAD_MS) {
                snprintf(spin_buf, sizeof(spin_buf), "SPIN IN %us",
                         (unsigned)((SPIN_LEAD_MS - t) / 1000u));
                spin_state = spin_buf;
            } else {
                if (!spin_armed) {
                    spin_armed = dshot_arm();
                }
                if (!dshot_is_armed()) {
                    spin_state = "ARMING";
                } else {
                    const uint32_t tt = t - SPIN_LEAD_MS;
                    const uint32_t slot = tt / SPIN_PERIOD_MS;
                    if (slot < 4u) {
                        if ((tt % SPIN_PERIOD_MS) < SPIN_ON_MS) {
                            active = (int)slot;
                            snprintf(spin_buf, sizeof(spin_buf), "SPIN M%d", (int)slot + 1);
                        } else {
                            snprintf(spin_buf, sizeof(spin_buf), "SPIN PAUSE");
                        }
                        spin_state = spin_buf;
                    } else {
                        spin_state = "SPIN DONE";
                    }
                }
            }
        }
#endif
        (void)spin_armed;

        // Una trama por motor cada 1 ms (stop salvo el motor de prueba).
        if (ok && !dshot_sequence_busy()) {
            for (int m = 0; m < 4; ++m) {
                dshot_set_throttle((uint8_t)m, (m == active) ? (uint16_t)DIAG_DSHOT_SPIN_THROTTLE : 0u);
            }
#if DSHOT_BIDIRECTIONAL
            for (int m = 0; m < 4; ++m) {
                uint32_t rpm;
                if (dshot_get_rpm((uint8_t)m, &rpm)) rpm_last[m] = rpm;
            }
#endif
        }

        const uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - ui_t0 >= 100u) {
            ui_t0 = now;
#if DSHOT_BIDIRECTIONAL
            char flags[5] = "0000";
            uint32_t bad = 0;
            for (int m = 0; m < 4; ++m) {
                if (dshot_get_valid_telemetry_count((uint8_t)m) > 0) flags[m] = '1';
                bad += dshot_get_invalid_telemetry_count((uint8_t)m);
                DIAG_SET(&d, 3 + m, "M%d %urpm", m + 1, (unsigned)rpm_last[m]);
            }
            DIAG_SET(&d, 1, "RX %s", flags);
            DIAG_SET(&d, 2, "BAD %u", (unsigned)bad);
#endif
            DIAG_SET(&d, spin_page, "%s", spin_state);
        }

        diag_service(&d);

        next = delayed_by_us(next, 1000);
        sleep_until(next);
    }
}
