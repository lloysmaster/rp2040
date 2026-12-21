#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>

#include "pico/stdlib.h"
#include "config/config.h"
#include "diag/prearm.h"
#include "hal/esc/dshot.h"
#include "msp/msp_usb.h"

#if ARM_DSHOT_DIAGNOSTIC_MODE

#if !DSHOT_BIDIRECTIONAL
#error "ARM_DSHOT_DIAGNOSTIC_MODE requiere DShot bidireccional"
#endif

#define DIAG_MOTOR_TEST_MS 3000u
#define DIAG_REPORT_MS     1000u

static void diag_log(const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(line, sizeof(line) - 2u, fmt, ap);
    va_end(ap);

    size_t length = strlen(line);
    line[length++] = '\r';
    line[length++] = '\n';
    line[length] = '\0';
    (void)msp_usb_diag_write(line);
}

static bool send_all_stop_with_one_telemetry_request(uint8_t selected)
{
    bool ok = true;
    for (uint8_t motor = 0; motor < 4u; ++motor) {
        if (!dshot_send_raw_packet(motor, DSHOT_CMD_MOTOR_STOP,
                                   motor == selected)) {
            ok = false;
        }
    }
    return ok;
}

void arm_dshot_diagnostic_run(void)
{
    diag_log("\r\n=== ARM + DSHOT DIAGNOSTIC (SAFE / NO SPIN) ===");

    const bool dshot_ok = dshot_init(MOTOR_BASE_PIN);
    diag_log("[DSHOT] init=%s bidirectional=%u", dshot_ok ? "PASS" : "FAIL",
             (unsigned)DSHOT_BIDIRECTIONAL);
    if (!dshot_ok) {
        diag_log("[RESULT] STOP: dshot_init failed");
        return;
    }

    /* Stage 1: synthetic RC inputs, evaluated by the exact production prearm_check(). */
    prearm_in_t rc = {
        .rc_connected = true,
        .imu_ok = true,
        .cal_ok = true,
        .dshot_ok = dshot_ok,
        .arm_switch = false,
        .throttle_low = true,
        .switch_seen_low = false
    };

    const bool low_ready = prearm_check(&rc) == PREARM_NONE;
    diag_log("[RC SIM] connected=1 throttle_low=1 arm=LOW -> %s",
             low_ready ? "PASS" : "FAIL");

    rc.switch_seen_low = true;
    rc.arm_switch = true;
    const bool high_ready = prearm_check(&rc) == PREARM_NONE;
    diag_log("[RC SIM] arm=HIGH after LOW -> %s",
             high_ready ? "PASS" : "FAIL");

    rc.throttle_low = false;
    const bool throttle_block = prearm_check(&rc) == PREARM_THROTTLE;
    diag_log("[RC SIM] throttle HIGH blocks arm -> %s",
             throttle_block ? "PASS" : "FAIL");
    rc.throttle_low = true;

    /* Stage 2: exercise only the software state/output model. Never call dshot_arm(). */
    bool simulated_armed = false;
    uint16_t motor_output[4] = {0u, 0u, 0u, 0u};
    if (low_ready && high_ready) simulated_armed = true;
    if (simulated_armed) {
        for (uint8_t m = 0; m < 4u; ++m) motor_output[m] = DSHOT_MIN_THROTTLE;
    }
    diag_log("[STATE SIM] armed=%u outputs=%u,%u,%u,%u (NOT SENT)",
             simulated_armed ? 1u : 0u,
             motor_output[0], motor_output[1], motor_output[2], motor_output[3]);
    simulated_armed = false;
    for (uint8_t m = 0; m < 4u; ++m) motor_output[m] = 0u;
    diag_log("[STATE SIM] disarm=%u outputs=STOP,STOP,STOP,STOP",
             simulated_armed ? 0u : 1u);

    /* Stage 3: physical DShot telemetry, motor by motor.
     * All four outputs continuously receive MOTOR_STOP. Only one ESC per
     * interval gets the telemetry-request bit. No throttle/arm command is sent.
     */
    for (uint8_t selected = 0; selected < 4u; ++selected) {
        uint32_t valid_reads = 0u;
        uint32_t no_fresh_sample = 0u;
        uint32_t last_rpm = 0u;
        const uint32_t valid_before = dshot_get_valid_telemetry_count(selected);
        const uint32_t invalid_before = dshot_get_invalid_telemetry_count(selected);
        const uint32_t start = to_ms_since_boot(get_absolute_time());
        uint32_t report_at = start + DIAG_REPORT_MS;
        diag_log("[M%u] telemetry request start; other motors STOP", selected + 1u);

        while ((uint32_t)(to_ms_since_boot(get_absolute_time()) - start) <
               DIAG_MOTOR_TEST_MS) {
            if (!send_all_stop_with_one_telemetry_request(selected)) {
                diag_log("[M%u] DShot transmit failure", selected + 1u);
                break;
            }

            uint32_t rpm = 0u;
            if (dshot_get_rpm(selected, &rpm)) {
                ++valid_reads;
                last_rpm = rpm;
            } else {
                ++no_fresh_sample;
            }

            const uint32_t now = to_ms_since_boot(get_absolute_time());
            if ((int32_t)(now - report_at) >= 0) {
                report_at += DIAG_REPORT_MS;
                diag_log("[M%u] valid_reads=%lu no_fresh=%lu last_rpm=%lu",
                         selected + 1u,
                         (unsigned long)valid_reads,
                         (unsigned long)no_fresh_sample,
                         (unsigned long)last_rpm);
            }
            sleep_ms(2u);
        }

        const uint32_t valid_after = dshot_get_valid_telemetry_count(selected);
        const uint32_t invalid_after = dshot_get_invalid_telemetry_count(selected);
        diag_log("[M%u] END valid_frames=%lu invalid_frames=%lu rpm_reads=%lu last_rpm=%lu",
                 selected + 1u,
                 (unsigned long)(valid_after - valid_before),
                 (unsigned long)(invalid_after - invalid_before),
                 (unsigned long)valid_reads,
                 (unsigned long)last_rpm);
    }

    for (uint8_t m = 0; m < 4u; ++m) {
        (void)dshot_send_raw_packet(m, DSHOT_CMD_MOTOR_STOP, false);
    }
    diag_log("=== DIAGNOSTIC COMPLETE: ALL OUTPUTS STOP ===");
}

#else
void arm_dshot_diagnostic_run(void) { }
#endif /* ARM_DSHOT_DIAGNOSTIC_MODE */
