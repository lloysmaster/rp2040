// DIAG 1 - RADIO / SWITCH DE ARMADO / THROTTLE
// Solo CRSF. Sin IMU, sin DShot, sin motores.
//
// Descarta: enlace con el receptor, canal de armado mal asignado, switch que
// no pasa de 1500, throttle que no baja del umbral de armado.
//
// Telemetria (paginas rotando, campo "modo de vuelo"):
//   RC LINK OK / NO LINK
//   ARM <valor crudo> ON/OFF      -> debe pasar de ~172 a ~1811 al mover el switch
//   THR <valor crudo> LOW/NOT LOW -> con el stick abajo debe decir LOW
//   ROLL / PITCH / YAW <valor>    -> sirven para comprobar el mapeo de canales

#include <stdio.h>
#include "pico/stdlib.h"
#include "hal/rx/crossfire.h"
#include "config/config.h"
#include "prearm.h"
#include "diag_common.h"

int main() {
    diag_clock_setup();
    stdio_init_all();
    sleep_ms(2000);
    printf("[DIAG1] RC: solo CRSF. Umbral throttle bajo < %u, switch > %u\n",
           (unsigned)PREARM_THROTTLE_MAX, (unsigned)PREARM_ARM_SWITCH_MIN);

    crsf_init();

    diag_pages_t d = {0};
    uint32_t print_t0 = to_ms_since_boot(get_absolute_time());

    while (true) {
        crsf_update();
        const crsf_data_t *rc = crsf_get_data();

        const uint16_t arm = rc->channels[RC_CHANNEL_ARM];
        const uint16_t thr = rc->channels[RC_CHANNEL_THROTTLE];

        DIAG_SET(&d, 0, "RC %s", rc->is_connected ? "LINK OK" : "NO LINK");
        DIAG_SET(&d, 1, "ARM %u %s", (unsigned)arm,
                 arm > PREARM_ARM_SWITCH_MIN ? "ON" : "OFF");
        DIAG_SET(&d, 2, "THR %u %s", (unsigned)thr,
                 thr < PREARM_THROTTLE_MAX ? "LOW" : "NOT LOW");
        DIAG_SET(&d, 3, "ROLL %u", (unsigned)rc->channels[RC_CHANNEL_ROLL]);
        DIAG_SET(&d, 4, "PITCH %u", (unsigned)rc->channels[RC_CHANNEL_PITCH]);
        DIAG_SET(&d, 5, "YAW %u", (unsigned)rc->channels[RC_CHANNEL_YAW]);

        diag_service(&d);

        const uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - print_t0 >= 500) {
            print_t0 = now;
            printf("[DIAG1] link=%d ch:", rc->is_connected ? 1 : 0);
            for (int i = 0; i < 8; ++i) printf(" %u", (unsigned)rc->channels[i]);
            printf("\n");
        }

        sleep_us(200);
    }
}
