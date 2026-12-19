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
#include "config/config.h"
#include "diag/prearm.h"
#include "control/motor_check.h"
#include "msp/msp_usb.h"
#include "diag/filter_diagnostic.h"
#include "diag/control_loop_diagnostic.h"

#if ARMING_RUNTIME_DIAGNOSTIC
#define ARM_DIAG_LOG(...) do { \
    char arm_diag_buffer[320]; \
    int arm_diag_len = snprintf(arm_diag_buffer, sizeof(arm_diag_buffer), __VA_ARGS__); \
    if (arm_diag_len > 0) (void)msp_usb_diag_write(arm_diag_buffer); \
} while (0)
#else
#define ARM_DIAG_LOG(...) ((void)0)
#endif

#if IMU_DIAG_LOOP_ENABLED
#define IMU_FIFO_DIAG_LOG(...) do { \
    char imu_fifo_diag_buffer[1024]; \
    int imu_fifo_diag_len = snprintf(imu_fifo_diag_buffer, sizeof(imu_fifo_diag_buffer), __VA_ARGS__); \
    if (imu_fifo_diag_len > 0) (void)msp_usb_diag_write(imu_fifo_diag_buffer); \
} while (0)
#else
#define IMU_FIFO_DIAG_LOG(...) ((void)0)
#endif

#if ARM_DSHOT_DIAGNOSTIC_MODE
void arm_dshot_diagnostic_run(void);
#endif

#if IMU_DIAG_LOOP_ENABLED
#define IMU_FIFO_LOOP_SAMPLE_COUNT 8u
typedef struct {
    uint32_t total_us, gap_us, fifo_us, protocol_us;
    uint32_t control_us, safety_us, housekeeping_us;
    uint32_t imu_safety_us, prearm_us, esc_management_us, motor_output_us;
    uint32_t rpm_update_us, rpm_apply_us, sdft_push_us, sdft_scan_us;
    uint32_t sdft_bins_us, sdft_interp_us, sdft_other_us;
    uint32_t gyro_filter_us, pid_us, rates_us;
    uint32_t estimate_input_us, estimate_correction_us;
    uint32_t estimate_quaternion_us, estimate_euler_us;
    uint32_t dshot_submit_us, motor_output_other_us, flags;
    uint32_t dshot_build_us, dshot_rx_drain_us, dshot_sm_setup_us;
    uint32_t dshot_tx_put_us, dshot_tx_fifo_level, dshot_rx_words;
    uint32_t rpm_rx_drain_us, rpm_rx_levels_us, rpm_rx_decode_us;
    uint32_t rpm_rx_words, rpm_rx_frames;
    uint32_t rpm_rx_motor0_us, rpm_rx_motor1_us;
    uint32_t rpm_rx_motor2_us, rpm_rx_motor3_us;
} imu_fifo_loop_sample_t;
#endif

#define SAFE_ARMED_IDLE_THROTTLE DSHOT_MIN_THROTTLE
#define MSP_CORE1_HEARTBEAT_TIMEOUT_US 100000u
#if DSHOT_BIDIRECTIONAL
#define RPM_TO_HZ (1.0f / 60.0f)
#endif

// Contador DRDY: solo diagnostico. La adquisicion se sincroniza con FIFO_COUNT
// y el servicio periodico; los flancos no determinan cuantas muestras leer.
volatile uint32_t drdy_count = 0;

//(MPU DRDY)
void __not_in_flash_func(gpio_callback)(uint gpio, uint32_t events) {
    if (gpio == MPU_PIN_DRDY) { // Pin DRDY
        drdy_count++;
    }
}

#if IMU_DIAG_LOOP_ENABLED
static uint32_t fifo_diag_dshot_submit_us;
static dshot_diag_timing_t loop_diag_dshot_timing;
#endif
static uint16_t msp_motor_output[4];
static uint32_t msp_motor_rpm[4];
static uint16_t msp_motor_rpm_age[4];

static void msp_dshot_set_throttle(uint8_t motor, uint16_t throttle)
{
    if (motor >= 4u) return;
#if IMU_DIAG_LOOP_ENABLED
    const uint32_t dshot_start_us = time_us_32();
#endif
    msp_motor_output[motor] = dshot_set_throttle(motor, throttle) ? throttle : 0u;
#if IMU_DIAG_LOOP_ENABLED
    fifo_diag_dshot_submit_us += time_us_32() - dshot_start_us;
#endif
#if IMU_DIAG_DSHOT_ENABLED
    dshot_diag_timing_t timing;
    dshot_diag_get_last_timing(&timing);
    loop_diag_dshot_timing.build_us += timing.build_us;
    loop_diag_dshot_timing.rx_drain_us += timing.rx_drain_us;
    loop_diag_dshot_timing.sm_setup_us += timing.sm_setup_us;
    loop_diag_dshot_timing.tx_put_us += timing.tx_put_us;
    if (timing.tx_fifo_level > loop_diag_dshot_timing.tx_fifo_level)
        loop_diag_dshot_timing.tx_fifo_level = timing.tx_fifo_level;
    loop_diag_dshot_timing.rx_words += timing.rx_words;
#endif
}

/* Match Betaflight's DShot external conversion:
 * 1000 = MOTOR_STOP; 1001..2000 maps to DSHOT_MIN..DSHOT_MAX.
 */
static uint16_t msp_motor_test_to_dshot(uint16_t external)
{
    if (external <= 1000u) return 0u;
    if (external > 2000u) external = 2000u;

    const uint32_t span = (uint32_t)(DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE);
    return (uint16_t)(DSHOT_MIN_THROTTLE +
        ((((uint32_t)(external - 1001u) * span) + 499u) / 999u));
}

static int16_t msp_clamp_i16(int64_t value)
{
    if (value > INT16_MAX) return INT16_MAX;
    if (value < INT16_MIN) return INT16_MIN;
    return (int16_t)value;
}

/* MSP_RAW_IMU legacy units: accelerometer 512 LSB/g, gyro degrees/s. */
static void msp_convert_raw_imu(const q16_16 accel[3],
                                const q16_16 gyro[3],
                                int16_t output[9])
{
    for (uint8_t axis = 0; axis < 3u; ++axis) {
        output[axis] = msp_clamp_i16((int64_t)accel[axis] / 128);
        output[axis + 3u] = msp_clamp_i16(
            ((int64_t)gyro[axis] * 572958ll) / 655360000ll);
        output[axis + 6u] = 0; /* No magnetometer fitted. */
    }
}

int main() {
#if ARMING_RUNTIME_DIAGNOSTIC
    ARM_DIAG_LOG("[BOOT] main entered; runtime arming diagnostics enabled\r\n");
#endif
    // El reloj va primero: SPI, UART y PIO calculan sus divisores a partir de el
#if SYS_CLOCK_KHZ != 125000
    vreg_set_voltage(SYS_VREG_VOLTAGE);
    sleep_ms(2);
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);
#endif

#if FILTER_DIAGNOSTIC_MODE
    // Modo de banco aislado: no inicializa IMU, receptor ni DShot; no puede armar.
    msp_usb_start_core1();
    filter_diagnostic_run();
    for (;;) tight_loop_contents(); // fail-safe: never fall through to flight initialization
#endif

#if CONTROL_LOOP_DIAGNOSTIC_MODE
    // Banco Dynamic Notch: MPU real + RC sintético; CRSF y DShot nunca se inicializan.
    msp_usb_start_core1();
    control_loop_diagnostic_run();
    for (;;) tight_loop_contents(); // fail-safe: never fall through to flight initialization
#endif

#if ARM_DSHOT_DIAGNOSTIC_MODE
    // Diagnostico aislado: no inicializa IMU ni CRSF, no arma y nunca aplica throttle.
    msp_usb_start_core1();
    arm_dshot_diagnostic_run();
    for (;;) tight_loop_contents(); // fail-safe: never fall through to flight initialization
#endif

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
    
    bool dshot_ok = dshot_init(MOTOR_BASE_PIN);
    for (int i = 0; i < 4; ++i) {
        msp_dshot_set_throttle((uint8_t)i, 0u);
    }


    // USB/MSP se inicializa y se atiende exclusivamente desde Core 1.
    msp_usb_start_core1();
#if ARMING_RUNTIME_DIAGNOSTIC
    ARM_DIAG_LOG("[ARM DIAG] flight initialization complete; entering main loop\r\n");
#endif

    uint32_t last_sample_us = time_us_32();
    static bool esc_armed = false;
    bool arm_sequence_pending = false;
    static attitude_cmd_t last_attitude_cmd = {0};
    static mixer_output_t last_motor_cmd = {0};
    uint16_t esc_throttle[4] = {0, 0, 0, 0};
    bool msp_motor_test_active = false;
    bool esc_passthrough_active = false;
    bool esc_passthrough_disarm_pending = false;
    uint16_t msp_motor_test_values[4] = {1000u, 1000u, 1000u, 1000u};

    bool imu_fault = false;
/* Retain the first cause of the current IMU fault for CRSF flight-mode telemetry. */
uint8_t imu_fault_reason = 0u; /* 0=NONE, 1=FIFO_OVERFLOW, 2=STALE */
#if ARMING_RUNTIME_DIAGNOSTIC
    static bool imu_fault_diag_prev = false;
#endif

    bool cal_running = false;
    mpu_cal_status_t cal_last_status = MPU_CAL_RUNNING;
    uint32_t cal_wait_t0 = time_us_32();
    bool switch_seen_low = false;
    uint8_t status_diag_slot = 0u;
    uint32_t status_diag_t0 = time_us_32();
    prearm_reason_t prearm = PREARM_CAL;
#if ARMING_RUNTIME_DIAGNOSTIC
    static bool arm_diag_state_valid = false;
    static bool arm_diag_prev_rc = false;
    static bool arm_diag_prev_arm = false;
    static bool arm_diag_prev_low = false;
    static bool arm_diag_prev_imu = false;
    static bool arm_diag_prev_cal = false;
    static bool arm_diag_prev_dshot = false;
    static bool arm_diag_prev_armed = false;
    static uint16_t arm_diag_prev_arm_ch = 0u;
    static uint16_t arm_diag_prev_thr_ch = 0u;
    static int arm_diag_prev_prearm = -1;
    static int arm_diag_prev_esc_silent = -2;
#endif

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

    /* Activar y vaciar FIFO después de la inicialización de periféricos,
     * justo antes del bucle: no acumular muestras sin atender durante el boot. */
    mpu_enable_fifo();
    /* DRDY is diagnostic only. FIFO_COUNT is the acquisition source of truth.
     * Poll at the control cadence; never gate sensor reads on IRQ edge counts. */
    uint32_t drdy_seen = drdy_count;
    uint32_t next_fifo_poll_us = time_us_32() + TARGET_LOOP_US;
#if IMU_DIAG_LOAD_ENABLED
    loop_load_window_start_us = next_fifo_poll_us - TARGET_LOOP_US;
    loop_load_period_start_us = loop_load_window_start_us;
#endif
    uint8_t group = 0;
    bool fifo_more_samples = false;
    /* FIFO-consumption sequence, not a hardware timestamp. */
    uint32_t group_first_sequence = 0u;
    uint32_t group_last_sequence = 0u;
    uint32_t group_first_sample_est_us = 0u;
    uint32_t group_last_sample_est_us = 0u;
    uint32_t housekeeping_count = 0;
    uint8_t msp_snapshot_divider = 0u; /* Publish MSP state at 100 Hz, not every housekeeping tick. */
    bool msp_snapshot_pending = false;
#if IMU_DIAG_LOOP_ENABLED
    /* FIFO service diagnostics: maxima are reported once per second. */
    uint32_t fifo_diag_window_us = time_us_32();
    uint32_t fifo_diag_last_service_us = 0u;
    uint32_t fifo_diag_max_service_gap_us = 0u;
    uint32_t fifo_diag_max_service_us = 0u;
    uint32_t fifo_diag_max_loop_gap_us = 0u;
    uint32_t fifo_diag_max_backlog_samples = 0u;
    uint32_t fifo_diag_max_read_samples = 0u;
    uint32_t fifo_diag_max_control_age_us = 0u;
    uint32_t fifo_diag_last_control_first_sequence = 0u;
    uint32_t fifo_diag_last_control_sequence = 0u;
    /* Previous-group state persists across one-second reporting windows. */
    uint32_t fifo_diag_prev_group_midpoint_us = 0u;
    uint32_t fifo_diag_prev_group_process_us = 0u;
    uint32_t fifo_diag_prev_group_last_sequence = 0u;
    uint32_t fifo_diag_last_group_interval_us = 0u;
    uint32_t fifo_diag_max_group_interval_us = 0u;
    uint32_t fifo_diag_last_process_interval_us = 0u;
    uint32_t fifo_diag_max_process_interval_us = 0u;
    uint32_t fifo_diag_last_sequence_gap = 0u;
    uint32_t fifo_diag_max_sequence_gap = 0u;
    uint32_t fifo_diag_max_protocol_us = 0u;
    uint32_t fifo_diag_max_control_us = 0u;
    uint32_t fifo_diag_max_safety_output_us = 0u;
    uint32_t fifo_diag_max_housekeeping_us = 0u;
    uint32_t fifo_diag_max_loop_work_us = 0u;
    uint32_t fifo_diag_max_rpm_us = 0u;
    uint32_t fifo_diag_max_estimator_us = 0u;
    uint32_t fifo_diag_max_attitude_us = 0u;
    uint32_t fifo_diag_max_mixer_us = 0u;
    uint32_t fifo_diag_max_calibration_us = 0u;
    uint32_t fifo_diag_max_control_residual_us = 0u;
    uint32_t fifo_diag_max_control_dispatch_us = 0u;
    uint32_t fifo_diag_max_fifo_poll_lateness_us = 0u;
    uint32_t fifo_diag_control_count = 0u;
    uint32_t fifo_diag_max_imu_safety_us = 0u;
    uint32_t fifo_diag_max_prearm_us = 0u;
    uint32_t fifo_diag_max_esc_management_us = 0u;
    uint32_t fifo_diag_max_motor_output_us = 0u;
    uint32_t fifo_diag_stage_start_us = 0u;
    uint32_t fifo_diag_protocol_start_us = 0u;
    uint32_t fifo_diag_control_start_us = 0u;
    uint32_t fifo_diag_safety_output_start_us = 0u;
    uint32_t fifo_diag_housekeeping_start_us = 0u;
    uint32_t fifo_diag_loop_start_us = 0u;
    bool fifo_diag_have_prev_group = false;
    uint32_t fifo_diag_overflows = 0u;
    uint32_t fifo_diag_service_count = 0u;
    /* Per-window accumulated execution time (not independent maxima). */
    uint32_t fifo_diag_total_service_us = 0u;
    uint32_t fifo_diag_total_protocol_us = 0u;
    uint32_t fifo_diag_total_control_us = 0u;
    uint32_t fifo_diag_total_safety_output_us = 0u;
    uint32_t fifo_diag_total_housekeeping_us = 0u;
    uint32_t fifo_diag_total_loop_work_us = 0u;
    uint32_t fifo_diag_total_motor_output_us = 0u;
    uint32_t fifo_diag_total_esc_management_us = 0u;
    uint32_t fifo_diag_loop_count = 0u;
    uint32_t fifo_diag_over_500_count = 0u;
    uint32_t fifo_diag_prev_loop_us = time_us_32();
    imu_fifo_loop_sample_t fifo_diag_loop_samples[IMU_FIFO_LOOP_SAMPLE_COUNT] = {0};
    uint8_t fifo_diag_loop_sample_count = 0u;
#endif
#if IMU_DIAG_AGE_ENABLED
    uint32_t fifo_age_window_us = time_us_32();
    uint32_t fifo_age_max_us = 0u;
    uint32_t fifo_age_group_count = 0u;
#endif
#if IMU_DIAG_LOAD_ENABLED
    /* Foreground execution accumulated between consecutive 2 kHz FIFO deadlines. */
    uint32_t loop_load_window_start_us = time_us_32();
    uint32_t loop_load_period_start_us = loop_load_window_start_us;
    uint32_t loop_load_period_busy_us = 0u;
    uint32_t loop_load_periods = 0u;
    uint32_t loop_load_total_busy_us = 0u;
    uint32_t loop_load_max_busy_us = 0u;
    uint32_t loop_load_min_spare_us = 0xFFFFFFFFu;
    uint32_t loop_load_max_period_elapsed_us = 0u;
    uint32_t loop_load_over_budget = 0u;
#endif
#if ATTITUDE_ESTIMATION_ENABLED
    uint8_t attitude_sample_count = 0u;
    int64_t attitude_estimate_accel_sum[3] = {0};
    int64_t attitude_estimate_gyro_sum[3] = {0};
    float attitude_estimate_dt_sum = 0.0f;
#endif
    int16_t msp_raw_imu[9] = {0};

    // Se pone en true cuando una operación bloqueante de motores pudo frenar el bucle. Al final de la seccion de
    // motores se resincroniza el estado del IMU: sin esto, last_sample_us
    // queda viejo, imu_stale da verdadero y salta un failsafe falso que
    // desarma de inmediato.
    bool resync_imu = false;


    while (true) {
#if IMU_DIAG_LOAD_ENABLED
        const uint32_t loop_load_iteration_start_us = time_us_32();
#endif
#if IMU_DIAG_LOOP_ENABLED
        fifo_diag_loop_start_us = time_us_32();
        const uint32_t loop_diag_now_us = fifo_diag_loop_start_us;
        const uint32_t loop_gap_us = loop_diag_now_us - fifo_diag_prev_loop_us;
        fifo_diag_prev_loop_us = loop_diag_now_us;
        if (loop_gap_us > fifo_diag_max_loop_gap_us)
            fifo_diag_max_loop_gap_us = loop_gap_us;
#endif
        bool control_ran = false;
#if IMU_DIAG_LOOP_ENABLED
        attitude_loop_timing_t loop_diag_attitude_timing = {0};
        attitude_estimator_timing_t loop_diag_estimator_timing = {0};
        uint32_t loop_diag_dshot_submit_us = 0u;
        uint32_t loop_diag_motor_output_other_us = 0u;
        dshot_rx_diag_timing_t loop_diag_rpm_rx_timing = {0};
        uint32_t loop_diag_rpm_rx_motor_us[4] = {0u, 0u, 0u, 0u};
        loop_diag_dshot_timing = (dshot_diag_timing_t){0};
#endif
        bool control_due = false;
        bool imu_control_pending = false;
        q16_16 accel_data[3] = {0};
        q16_16 gyro_data[3] = {0};
        uint32_t sample_us = 0u;
        float dt_s = NOMINAL_LOOP_DT_S;
#if IMU_DIAG_LOOP_ENABLED
        uint32_t control_subphase_total_us = 0u;
        uint32_t loop_diag_fifo_us = 0u, loop_diag_protocol_us = 0u;
        uint32_t loop_diag_control_us = 0u, loop_diag_safety_us = 0u;
        uint32_t loop_diag_housekeeping_us = 0u, loop_diag_flags = 0u;
        uint32_t loop_diag_imu_safety_us = 0u, loop_diag_prearm_us = 0u;
        uint32_t loop_diag_esc_management_us = 0u, loop_diag_motor_output_us = 0u;
#endif

        // 2. Procesar datos del MPU (Acelerómetro y Giroscopio)
        const uint32_t pending = drdy_count - drdy_seen;
        const uint8_t needed = (uint8_t)(LOOP_DECIMATION - group);
        const uint32_t poll_now_us = time_us_32();
        const bool fifo_poll_due = (int32_t)(poll_now_us - next_fifo_poll_us) >= 0;

        /*
         * El FIFO se consulta por tiempo, no por cantidad de IRQ DRDY.
         * Una interrupcion perdida/coalescida no debe impedir leer muestras
         * que ya estan disponibles en FIFO_COUNT. Si hay backlog, se drena
         * inmediatamente en iteraciones sucesivas.
         */
        if (fifo_poll_due || fifo_more_samples) {
            if (fifo_poll_due) {
#if IMU_DIAG_LOAD_ENABLED
            /* Close the previous fixed-budget period before charging this iteration. */
            const uint32_t load_period_elapsed_us =
                poll_now_us - loop_load_period_start_us;
            const uint32_t load_busy_us = loop_load_period_busy_us;
            const int32_t load_spare_us =
                (int32_t)TARGET_LOOP_US - (int32_t)load_busy_us;
            ++loop_load_periods;
            loop_load_total_busy_us += load_busy_us;
            if (load_busy_us > loop_load_max_busy_us)
                loop_load_max_busy_us = load_busy_us;
            if (load_spare_us < (int32_t)loop_load_min_spare_us)
                loop_load_min_spare_us = (uint32_t)load_spare_us;
            if (load_busy_us > TARGET_LOOP_US)
                ++loop_load_over_budget;
            if (load_period_elapsed_us > loop_load_max_period_elapsed_us)
                loop_load_max_period_elapsed_us = load_period_elapsed_us;
            loop_load_period_start_us = poll_now_us;
            loop_load_period_busy_us = 0u;
#endif
#if IMU_DIAG_LOOP_ENABLED
            const uint32_t poll_lateness_us = poll_now_us - next_fifo_poll_us;
            if (poll_lateness_us > fifo_diag_max_fifo_poll_lateness_us)
                fifo_diag_max_fifo_poll_lateness_us = poll_lateness_us;
#endif
            next_fifo_poll_us += TARGET_LOOP_US;
        }
            bool fifo_overflow = false;
            uint8_t fifo_available_samples = 0u;
            const uint32_t pending_at_read = pending;
#if IMU_DIAG_LOOP_ENABLED
            const uint32_t fifo_service_start_us = time_us_32();
            if (fifo_diag_last_service_us != 0u) {
                const uint32_t service_gap_us =
                    fifo_service_start_us - fifo_diag_last_service_us;
                if (service_gap_us > fifo_diag_max_service_gap_us)
                    fifo_diag_max_service_gap_us = service_gap_us;
            }
            fifo_diag_last_service_us = fifo_service_start_us;
#endif
            uint32_t fifo_first_sequence = 0u;
            uint32_t fifo_count_midpoint_us = 0u;
            const uint8_t samples_read = mpu_fifo_accumulate_samples(
                needed, &fifo_more_samples, &fifo_overflow,
                &fifo_available_samples, &fifo_first_sequence,
                &fifo_count_midpoint_us);
#if IMU_DIAG_LOOP_ENABLED
            const uint32_t fifo_service_us = time_us_32() - fifo_service_start_us;
            loop_diag_fifo_us = fifo_service_us;
            loop_diag_flags |= 1u;
            if (fifo_service_us > fifo_diag_max_service_us)
                fifo_diag_max_service_us = fifo_service_us;
            fifo_diag_total_service_us += fifo_service_us;
            if (fifo_available_samples > fifo_diag_max_backlog_samples)
                fifo_diag_max_backlog_samples = fifo_available_samples;
            if (samples_read > fifo_diag_max_read_samples)
                fifo_diag_max_read_samples = samples_read;
            ++fifo_diag_service_count;
            if (fifo_overflow) ++fifo_diag_overflows;
#endif
            /* Solo para diagnostico: DRDY ya no gobierna la adquisicion. */
            drdy_seen = drdy_count;

            if (fifo_overflow) {
                group = 0u;
                group_first_sequence = 0u;
                group_last_sequence = 0u;
                group_first_sample_est_us = 0u;
                group_last_sample_est_us = 0u;
#if ATTITUDE_ESTIMATION_ENABLED
                attitude_sample_count = 0u;
                attitude_estimate_dt_sum = 0.0f;
                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    attitude_estimate_accel_sum[axis] = 0;
                    attitude_estimate_gyro_sum[axis] = 0;
                }
#endif
#if ARMING_RUNTIME_DIAGNOSTIC
                ARM_DIAG_LOG("[IMU FAULT EVENT] reason=FIFO_OVERFLOW pending=%lu samples_read=%u group=%u drdy=%lu seen=%lu\r\n",
                    (unsigned long)pending_at_read, (unsigned)samples_read,
                    (unsigned)group, (unsigned long)drdy_count,
                    (unsigned long)drdy_seen);
#endif
                imu_fault_reason = 1u; /* FIFO_OVERFLOW */
                imu_fault = true; /* pérdida de muestras: fail-safe */
            } else {
                if (samples_read != 0u) {
                    const uint32_t sample_period_us = 1000000u / MPU_SAMPLE_HZ;
                    /* Anchor the FIFO sample-age estimate to the midpoint of
                     * the FIFO_COUNT SPI transaction, not to the later end of
                     * the FIFO data burst. The count read is bracketed in the
                     * MPU driver to minimize timestamp uncertainty. */
                    const uint32_t batch_first_sample_est_us =
                        fifo_count_midpoint_us -
                        ((uint32_t)(fifo_available_samples - 1u) * sample_period_us);
                    const uint32_t batch_last_sample_est_us = batch_first_sample_est_us +
                        ((uint32_t)(samples_read - 1u) * sample_period_us);
                    if (group == 0u) {
                        group_first_sequence = fifo_first_sequence;
                        group_first_sample_est_us = batch_first_sample_est_us;
                    }
                    group_last_sequence = fifo_first_sequence + samples_read - 1u;
                    group_last_sample_est_us = batch_last_sample_est_us;
                }
                group = (uint8_t)(group + samples_read);
                /* If no full packet was visible yet, retain the partial
                 * control group and retry at the next timed FIFO poll. */
                if (samples_read == 0u) {
                    fifo_more_samples = false;
                }
            }

            control_due = !fifo_overflow &&
                          group >= LOOP_DECIMATION;
            if (control_due) {
                group = (uint8_t)(group - LOOP_DECIMATION);
                mpu_take_averaged_imu_fixed(accel_data, gyro_data);
                msp_convert_raw_imu(accel_data, gyro_data, msp_raw_imu);

                // Paso de integracion real entre ciclos de control: dar por hecho el
                // nominal falsea la deriva, los angulos integrados y las ganancias I.
                sample_us = time_us_32();
                last_sample_us = sample_us;
                /* FIFO has no per-packet timestamp. Estimate the group's
                 * midpoint from FIFO_COUNT's bracketed read time and nominal
                 * sample cadence. Residual uncertainty remains about one
                 * MPU sample period (125 us at 8 kHz), plus sensor clock error. */
#if IMU_DIAG_LOOP_ENABLED
                const uint32_t group_midpoint_offset_us =
                    (group_last_sample_est_us - group_first_sample_est_us) / 2u;
                const uint32_t group_midpoint_est_us =
                    group_first_sample_est_us + group_midpoint_offset_us;
                const uint32_t control_data_age_est_us =
                    sample_us - group_midpoint_est_us;
                if (control_data_age_est_us > fifo_diag_max_control_age_us)
                    fifo_diag_max_control_age_us = control_data_age_est_us;
                fifo_diag_last_control_first_sequence = group_first_sequence;
                fifo_diag_last_control_sequence = group_last_sequence;

                if (fifo_diag_have_prev_group) {
                    fifo_diag_last_group_interval_us =
                        group_midpoint_est_us - fifo_diag_prev_group_midpoint_us;
                    if (fifo_diag_last_group_interval_us > fifo_diag_max_group_interval_us)
                        fifo_diag_max_group_interval_us = fifo_diag_last_group_interval_us;
                    fifo_diag_last_process_interval_us =
                        sample_us - fifo_diag_prev_group_process_us;
                    if (fifo_diag_last_process_interval_us > fifo_diag_max_process_interval_us)
                        fifo_diag_max_process_interval_us = fifo_diag_last_process_interval_us;
                    /* Zero means contiguous groups; nonzero counts missing FIFO packets. */
                    fifo_diag_last_sequence_gap =
                        group_first_sequence - (fifo_diag_prev_group_last_sequence + 1u);
                    if (fifo_diag_last_sequence_gap > fifo_diag_max_sequence_gap)
                        fifo_diag_max_sequence_gap = fifo_diag_last_sequence_gap;
                } else {
                    fifo_diag_last_group_interval_us = 0u;
                    fifo_diag_last_process_interval_us = 0u;
                    fifo_diag_last_sequence_gap = 0u;
                    fifo_diag_have_prev_group = true;
                }
                fifo_diag_prev_group_midpoint_us = group_midpoint_est_us;
                fifo_diag_prev_group_process_us = sample_us;
                fifo_diag_prev_group_last_sequence = group_last_sequence;
#endif
                /* The sequence range identifies the exact consumed FIFO
                 * packets; it is not a hardware timestamp or a loss counter. */
                (void)group_first_sequence;
                (void)group_last_sequence;
                (void)group_first_sample_est_us;
                (void)group_last_sample_est_us;
                /* Cada grupo FIFO representa exactamente LOOP_DECIMATION
                 * muestras del MPU: el dt del control es el periodo del
                 * sensor, no el tiempo de servicio (que puede ser menor al
                 * drenar una cola acumulada). */
                dt_s = NOMINAL_LOOP_DT_S;
                imu_control_pending = true;

                

            }

        }

        /* Avanza los bursts STOP de arranque/armado/desarmado sin bloquear
         * el drenaje del FIFO del MPU ni el bucle de control. */
#if IMU_DIAG_LOOP_ENABLED
        fifo_diag_protocol_start_us = time_us_32();
#endif
        dshot_service();

        // 0. Cambios PID recibidos por MSP: solo Core 0 toca los controladores.
        // La petición se consume incluso armado, pero se descarta por seguridad.
        uint8_t msp_pid_update[9];
        if (msp_usb_take_pid_update(msp_pid_update) && !esc_armed) {
            for (uint8_t axis = 0; axis < 3u; ++axis) {
                float kff = 0.0f;
                (void)attitude_get_pid(axis, NULL, NULL, NULL, &kff);
                const uint8_t p = msp_pid_update[axis * 3u];
                const uint8_t i = msp_pid_update[axis * 3u + 1u];
                const uint8_t d = msp_pid_update[axis * 3u + 2u];
                (void)attitude_set_pid(axis,
                    ((float)p / 255.0f) * PID_KP_MAX,
                    ((float)i / 255.0f) * PID_KI_MAX,
                    ((float)d / 255.0f) * 1.0f,
                    kff);
            }
        }

        // FF e I-term Relax llegan por mailbox desde Core 1. Core 0
        // aplica el bloque completo en la frontera del bucle y solo desarmado.
        uint8_t msp_pid_tuning[16];
        if (msp_usb_take_pid_tuning(msp_pid_tuning) && !esc_armed) {
            uint16_t ff_gain_milli[3], ff_limit[3];
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                const uint8_t offset = (uint8_t)(4u + axis * 4u);
                ff_gain_milli[axis] = (uint16_t)(msp_pid_tuning[offset] |
                    ((uint16_t)msp_pid_tuning[offset + 1u] << 8));
                ff_limit[axis] = (uint16_t)(msp_pid_tuning[offset + 2u] |
                    ((uint16_t)msp_pid_tuning[offset + 3u] << 8));
            }
            const uint16_t relax_rate = (uint16_t)(msp_pid_tuning[2] |
                ((uint16_t)msp_pid_tuning[3] << 8));
            (void)attitude_set_msp_pid_tuning(ff_gain_milli, ff_limit,
                                               msp_pid_tuning[1], relax_rate);
        }

        // Rates recibidos por MSP: aplicar en Core 0 y conservar el base rate
        // propio del controlador. La validación final se repite aquí.
        uint8_t msp_rate_update[5];
        if (msp_usb_take_rate_update(msp_rate_update) && !esc_armed) {
            rates_config_t rate_config;
            attitude_get_rate_config(&rate_config);
            rate_config.rc_rate = (float)msp_rate_update[0] / 100.0f;
            rate_config.expo = (float)msp_rate_update[1] / 100.0f;
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                rate_config.super_rate[axis] =
                    (float)msp_rate_update[2u + axis] / 100.0f;
            }
            (void)attitude_set_rate_config(&rate_config);
        }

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
#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_protocol_start_us;
            if (elapsed > fifo_diag_max_protocol_us)
                fifo_diag_max_protocol_us = elapsed;
            fifo_diag_total_protocol_us += elapsed;
            loop_diag_protocol_us = elapsed;
        }
#endif

        if (imu_control_pending) {
#if IMU_DIAG_LOOP_ENABLED
            fifo_diag_control_start_us = time_us_32();
            const uint32_t control_dispatch_us =
                fifo_diag_control_start_us - sample_us;
            if (control_dispatch_us > fifo_diag_max_control_dispatch_us)
                fifo_diag_max_control_dispatch_us = control_dispatch_us;
            ++fifo_diag_control_count;
#endif
            /* Control runs only after the FIFO has been serviced and the
             * non-blocking DShot service has advanced. */
                // Telemetria de RPM de los ESC para el filtro RPM: solo existe
                // con DShot bidireccional.
                #if IMU_DIAG_LOOP_ENABLED
                fifo_diag_stage_start_us = time_us_32();
#endif
#if DSHOT_BIDIRECTIONAL
                for (int m = 0; m < 4; ++m) {
                    uint32_t rpm;
                    const bool ok = dshot_get_rpm((uint8_t)m, &rpm);
#if IMU_DIAG_DSHOT_ENABLED
                    dshot_rx_diag_timing_t rx_timing;
                    dshot_diag_get_last_rx_timing(&rx_timing);
                    loop_diag_rpm_rx_timing.drain_us += rx_timing.drain_us;
                    loop_diag_rpm_rx_timing.levels_us += rx_timing.levels_us;
                    loop_diag_rpm_rx_timing.decode_us += rx_timing.decode_us;
                    loop_diag_rpm_rx_timing.words += rx_timing.words;
                    loop_diag_rpm_rx_timing.frames += rx_timing.frames;
                    loop_diag_rpm_rx_motor_us[m] =
                        rx_timing.drain_us + rx_timing.decode_us;
#endif
                    if (ok) {
                        msp_motor_rpm[m] = rpm;
                        msp_motor_rpm_age[m] = 0u;
                    } else if (msp_motor_rpm_age[m] < (MOTOR_CHECK_ALIVE_US / TARGET_LOOP_US)) {
                        ++msp_motor_rpm_age[m];
                    } else {
                        msp_motor_rpm[m] = 0u;
                    }
                    attitude_set_motor_hz((uint8_t)m, ok, ok ? (float)rpm * RPM_TO_HZ : 0.0f);
                    motor_check_reply(&mcheck, m, ok, ok ? rpm : 0, sample_us);
                }
                #endif
#if IMU_DIAG_LOOP_ENABLED
                {
                    const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
                    if (elapsed > fifo_diag_max_rpm_us) fifo_diag_max_rpm_us = elapsed;
                    control_subphase_total_us += elapsed;
                }
                fifo_diag_stage_start_us = time_us_32();
#endif
#if ATTITUDE_ESTIMATION_ENABLED
                // Estimador complementario a 500 Hz. Se promedian cuatro
                // ciclos de control para conservar una entrada representativa.
                for (uint8_t axis = 0; axis < 3u; ++axis) {
                    attitude_estimate_accel_sum[axis] += accel_data[axis];
                    attitude_estimate_gyro_sum[axis] += gyro_data[axis];
                }
                attitude_estimate_dt_sum += dt_s;
                if (++attitude_sample_count >= 4u) {
                    q16_16 accel_avg[3];
                    q16_16 gyro_avg[3];
                    for (uint8_t axis = 0; axis < 3u; ++axis) {
                        accel_avg[axis] = (q16_16)(attitude_estimate_accel_sum[axis] / 4);
                        gyro_avg[axis] = (q16_16)(attitude_estimate_gyro_sum[axis] / 4);
                        attitude_estimate_accel_sum[axis] = 0;
                        attitude_estimate_gyro_sum[axis] = 0;
                    }
                    attitude_estimate(accel_avg, gyro_avg, attitude_estimate_dt_sum);
#if IMU_DIAG_ATTITUDE_ENABLED
                    attitude_get_estimator_timing(&loop_diag_estimator_timing);
#endif
                    attitude_estimate_dt_sum = 0.0f;
                    attitude_sample_count = 0u;
                }
#endif
#if IMU_DIAG_LOOP_ENABLED
                {
                    const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
                    if (elapsed > fifo_diag_max_estimator_us) fifo_diag_max_estimator_us = elapsed;
                    control_subphase_total_us += elapsed;
                }
                fifo_diag_stage_start_us = time_us_32();
#endif
#if IMU_DIAG_AGE_ENABLED
                /* Measure the oldest sample contributing to this averaged
                 * control group at the point the attitude/PID path consumes it. */
                const uint32_t attitude_consume_us = time_us_32();
                const uint32_t oldest_sample_age_est_us =
                    attitude_consume_us - group_first_sample_est_us;
                if (oldest_sample_age_est_us > fifo_age_max_us)
                    fifo_age_max_us = oldest_sample_age_est_us;
                ++fifo_age_group_count;
#endif
                attitude_update(rc_data, gyro_data, &last_attitude_cmd, dt_s);
#if IMU_DIAG_ATTITUDE_ENABLED
                attitude_get_loop_timing(&loop_diag_attitude_timing);
#endif
#if IMU_DIAG_LOOP_ENABLED
                {
                    const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
                    if (elapsed > fifo_diag_max_attitude_us) fifo_diag_max_attitude_us = elapsed;
                    control_subphase_total_us += elapsed;
                }
                fifo_diag_stage_start_us = time_us_32();
#endif
                mixer_mix(&last_attitude_cmd, &last_motor_cmd);
#if IMU_DIAG_LOOP_ENABLED
                {
                    const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
                    if (elapsed > fifo_diag_max_mixer_us) fifo_diag_max_mixer_us = elapsed;
                    control_subphase_total_us += elapsed;
                }
                fifo_diag_stage_start_us = time_us_32();
#endif
                control_ran = true;

                // Calibración del giro: solo desarmado y mientras no haya una válida
                if (!esc_armed && !mpu_get_calibration()->valid &&
                    time_us_32() - cal_wait_t0 >= GYRO_CALIBRATION_SETTLE_US) {
                    if (!cal_running) {
                        mpu_cal_start(GYRO_CALIBRATION_LOOP_SAMPLES, GYRO_CALIBRATION_MAX_SPREAD_LSB);
                        cal_running = true;
                    }
                    const mpu_cal_status_t st = mpu_cal_feed();
                    cal_last_status = st;
                    if (st != MPU_CAL_RUNNING) {
                        cal_running = false;
                        if (st == MPU_CAL_OK) {
                            beep_step = 1;
                            beep_frames = 0;
                            beep_t0 = time_us_32();
                        }
                    }
                }
#if IMU_DIAG_LOOP_ENABLED
                {
                    const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
                    if (elapsed > fifo_diag_max_calibration_us) fifo_diag_max_calibration_us = elapsed;
                    control_subphase_total_us += elapsed;
                }
#endif
#if IMU_DIAG_LOOP_ENABLED
            {
                const uint32_t elapsed = time_us_32() - fifo_diag_control_start_us;
                if (elapsed > fifo_diag_max_control_us)
                    fifo_diag_max_control_us = elapsed;
                fifo_diag_total_control_us += elapsed;
                loop_diag_control_us = elapsed;
                loop_diag_flags |= 2u;
                const uint32_t residual_us =
                    elapsed > control_subphase_total_us
                        ? elapsed - control_subphase_total_us : 0u;
                if (residual_us > fifo_diag_max_control_residual_us)
                    fifo_diag_max_control_residual_us = residual_us;
            }
#endif
        }

#if IMU_DIAG_LOOP_ENABLED
        const uint32_t fifo_diag_now_us = time_us_32();
        if ((uint32_t)(fifo_diag_now_us - fifo_diag_window_us) >= 1000000u) {
            static uint32_t fifo_diag_values[389];
            fifo_diag_values[0] = fifo_diag_now_us - fifo_diag_window_us;
            fifo_diag_values[1] = fifo_diag_service_count;
            fifo_diag_values[2] = fifo_diag_max_backlog_samples;
            fifo_diag_values[3] = fifo_diag_max_read_samples;
            fifo_diag_values[4] = fifo_diag_max_control_age_us;
            fifo_diag_values[5] = fifo_diag_last_group_interval_us;
            fifo_diag_values[6] = fifo_diag_max_group_interval_us;
            fifo_diag_values[7] = fifo_diag_last_process_interval_us;
            fifo_diag_values[8] = fifo_diag_max_process_interval_us;
            fifo_diag_values[9] = fifo_diag_last_sequence_gap;
            fifo_diag_values[10] = fifo_diag_max_sequence_gap;
            fifo_diag_values[11] = fifo_diag_max_protocol_us;
            fifo_diag_values[12] = fifo_diag_max_control_us;
            fifo_diag_values[13] = fifo_diag_max_safety_output_us;
            fifo_diag_values[14] = fifo_diag_max_housekeeping_us;
            fifo_diag_values[15] = fifo_diag_max_loop_work_us;
            fifo_diag_values[16] = fifo_diag_max_rpm_us;
            fifo_diag_values[17] = fifo_diag_max_estimator_us;
            fifo_diag_values[18] = fifo_diag_max_attitude_us;
            fifo_diag_values[19] = fifo_diag_max_mixer_us;
            fifo_diag_values[20] = fifo_diag_max_calibration_us;
            fifo_diag_values[21] = fifo_diag_max_control_residual_us;
            fifo_diag_values[22] = fifo_diag_max_imu_safety_us;
            fifo_diag_values[23] = fifo_diag_max_prearm_us;
            fifo_diag_values[24] = fifo_diag_max_esc_management_us;
            fifo_diag_values[25] = fifo_diag_max_motor_output_us;
            fifo_diag_values[26] = fifo_diag_last_control_first_sequence;
            fifo_diag_values[27] = fifo_diag_last_control_sequence;
            fifo_diag_values[28] = fifo_diag_max_service_us;
            fifo_diag_values[29] = fifo_diag_max_service_gap_us;
            fifo_diag_values[30] = fifo_diag_max_loop_gap_us;
            fifo_diag_values[31] = fifo_diag_overflows;
            fifo_diag_values[32] = fifo_diag_max_control_dispatch_us;
            fifo_diag_values[33] = fifo_diag_max_fifo_poll_lateness_us;
            fifo_diag_values[34] = fifo_diag_control_count;
            fifo_diag_values[35] = fifo_diag_loop_count;
            fifo_diag_values[36] = fifo_diag_over_500_count;
            fifo_diag_values[37] = fifo_diag_total_service_us;
            fifo_diag_values[38] = fifo_diag_total_protocol_us;
            fifo_diag_values[39] = fifo_diag_total_control_us;
            fifo_diag_values[40] = fifo_diag_total_safety_output_us;
            fifo_diag_values[41] = fifo_diag_total_housekeeping_us;
            fifo_diag_values[42] = fifo_diag_total_loop_work_us;
            fifo_diag_values[43] = fifo_diag_total_motor_output_us;
            fifo_diag_values[44] = fifo_diag_total_esc_management_us;
            for (uint32_t sample = 0u; sample < IMU_FIFO_LOOP_SAMPLE_COUNT; ++sample) {
                const uint32_t base = 45u + sample * 43u;
                const imu_fifo_loop_sample_t *entry = &fifo_diag_loop_samples[sample];
                fifo_diag_values[base] = entry->total_us;
                fifo_diag_values[base + 1u] = entry->gap_us;
                fifo_diag_values[base + 2u] = entry->fifo_us;
                fifo_diag_values[base + 3u] = entry->protocol_us;
                fifo_diag_values[base + 4u] = entry->control_us;
                fifo_diag_values[base + 5u] = entry->safety_us;
                fifo_diag_values[base + 6u] = entry->housekeeping_us;
                fifo_diag_values[base + 7u] = entry->imu_safety_us;
                fifo_diag_values[base + 8u] = entry->prearm_us;
                fifo_diag_values[base + 9u] = entry->esc_management_us;
                fifo_diag_values[base + 10u] = entry->motor_output_us;
                fifo_diag_values[base + 11u] = entry->rpm_update_us;
                fifo_diag_values[base + 12u] = entry->rpm_apply_us;
                fifo_diag_values[base + 13u] = entry->sdft_push_us;
                fifo_diag_values[base + 14u] = entry->sdft_scan_us;
                fifo_diag_values[base + 15u] = entry->gyro_filter_us;
                fifo_diag_values[base + 16u] = entry->pid_us;
                fifo_diag_values[base + 17u] = entry->rates_us;
                fifo_diag_values[base + 18u] = entry->sdft_bins_us;
                fifo_diag_values[base + 19u] = entry->sdft_interp_us;
                fifo_diag_values[base + 20u] = entry->sdft_other_us;
                fifo_diag_values[base + 21u] = entry->estimate_input_us;
                fifo_diag_values[base + 22u] = entry->estimate_correction_us;
                fifo_diag_values[base + 23u] = entry->estimate_quaternion_us;
                fifo_diag_values[base + 24u] = entry->estimate_euler_us;
                fifo_diag_values[base + 25u] = entry->dshot_submit_us;
                fifo_diag_values[base + 26u] = entry->motor_output_other_us;
                fifo_diag_values[base + 27u] = entry->flags;
                fifo_diag_values[base + 28u] = entry->dshot_build_us;
                fifo_diag_values[base + 29u] = entry->dshot_rx_drain_us;
                fifo_diag_values[base + 30u] = entry->dshot_sm_setup_us;
                fifo_diag_values[base + 31u] = entry->dshot_tx_put_us;
                fifo_diag_values[base + 32u] = entry->dshot_tx_fifo_level;
                fifo_diag_values[base + 33u] = entry->dshot_rx_words;
                fifo_diag_values[base + 34u] = entry->rpm_rx_drain_us;
                fifo_diag_values[base + 35u] = entry->rpm_rx_levels_us;
                fifo_diag_values[base + 36u] = entry->rpm_rx_decode_us;
                fifo_diag_values[base + 37u] = entry->rpm_rx_words;
                fifo_diag_values[base + 38u] = entry->rpm_rx_frames;
                fifo_diag_values[base + 39u] = entry->rpm_rx_motor0_us;
                fifo_diag_values[base + 40u] = entry->rpm_rx_motor1_us;
                fifo_diag_values[base + 41u] = entry->rpm_rx_motor2_us;
                fifo_diag_values[base + 42u] = entry->rpm_rx_motor3_us;
            }
            (void)msp_usb_diag_publish_imu_fifo(fifo_diag_values);
            fifo_diag_window_us = fifo_diag_now_us;
            fifo_diag_max_service_gap_us = 0u;
            fifo_diag_max_service_us = 0u;
            fifo_diag_max_loop_gap_us = 0u;
            fifo_diag_max_backlog_samples = 0u;
            fifo_diag_max_read_samples = 0u;
            fifo_diag_max_control_age_us = 0u;
            fifo_diag_max_group_interval_us = 0u;
            fifo_diag_max_process_interval_us = 0u;
            fifo_diag_max_sequence_gap = 0u;
            fifo_diag_max_protocol_us = 0u;
            fifo_diag_max_control_us = 0u;
            fifo_diag_max_safety_output_us = 0u;
            fifo_diag_max_housekeeping_us = 0u;
            fifo_diag_max_loop_work_us = 0u;
            fifo_diag_max_rpm_us = 0u;
            fifo_diag_max_estimator_us = 0u;
            fifo_diag_max_attitude_us = 0u;
            fifo_diag_max_mixer_us = 0u;
            fifo_diag_max_calibration_us = 0u;
            fifo_diag_max_control_residual_us = 0u;
            fifo_diag_max_control_dispatch_us = 0u;
            fifo_diag_max_fifo_poll_lateness_us = 0u;
            fifo_diag_control_count = 0u;
            fifo_diag_loop_count = 0u;
            fifo_diag_over_500_count = 0u;
            fifo_diag_total_service_us = 0u;
            fifo_diag_total_protocol_us = 0u;
            fifo_diag_total_control_us = 0u;
            fifo_diag_total_safety_output_us = 0u;
            fifo_diag_total_housekeeping_us = 0u;
            fifo_diag_total_loop_work_us = 0u;
            fifo_diag_total_motor_output_us = 0u;
            fifo_diag_total_esc_management_us = 0u;
            fifo_diag_max_imu_safety_us = 0u;
            fifo_diag_max_prearm_us = 0u;
            fifo_diag_max_esc_management_us = 0u;
            fifo_diag_max_motor_output_us = 0u;
            fifo_diag_overflows = 0u;
            fifo_diag_service_count = 0u;
            fifo_diag_loop_sample_count = 0u;
            for (uint32_t sample = 0u; sample < IMU_FIFO_LOOP_SAMPLE_COUNT; ++sample)
                fifo_diag_loop_samples[sample] = (imu_fifo_loop_sample_t){0};
        }
        /* Start safety timing only after publishing the diagnostic mailbox.
         * The report copy/publication is diagnostic overhead, not safety work. */
        fifo_diag_stage_start_us = time_us_32();
        fifo_diag_safety_output_start_us = fifo_diag_stage_start_us;
#endif
#if IMU_DIAG_AGE_ENABLED
        {
            const uint32_t age_now_us = time_us_32();
            const uint32_t age_window_us = age_now_us - fifo_age_window_us;
            if (age_window_us >= 1000000u) {
                char age_report[128];
                const int age_report_len = snprintf(
                    age_report, sizeof(age_report),
                    "[IMU AGE] window_us=%lu groups=%lu max_oldest_age_est_us=%lu uncertainty_us=%lu\r\n",
                    (unsigned long)age_window_us,
                    (unsigned long)fifo_age_group_count,
                    (unsigned long)fifo_age_max_us,
                    (unsigned long)(1000000u / MPU_SAMPLE_HZ));
                if (age_report_len > 0 &&
                    (size_t)age_report_len < sizeof(age_report)) {
                    (void)msp_usb_diag_write(age_report);
                }
                fifo_age_window_us = age_now_us;
                fifo_age_max_us = 0u;
                fifo_age_group_count = 0u;
            }
        }
#endif
        const uint32_t imu_age_us = time_us_32() - last_sample_us;
        const bool imu_stale = imu_age_us > IMU_TIMEOUT_US;
        if (imu_stale) {
            if (!imu_fault) imu_fault_reason = 2u; /* STALE */
#if ARMING_RUNTIME_DIAGNOSTIC
            if (!imu_fault) {
                ARM_DIAG_LOG("[IMU FAULT EVENT] reason=STALE age_us=%lu limit_us=%u pending=%lu drdy=%lu seen=%lu fifo_more=%u group=%u\r\n",
                    (unsigned long)imu_age_us, (unsigned)IMU_TIMEOUT_US,
                    (unsigned long)(drdy_count - drdy_seen),
                    (unsigned long)drdy_count, (unsigned long)drdy_seen,
                    fifo_more_samples ? 1u : 0u, (unsigned)group);
            }
#endif
            imu_fault = true;
        } else if (rc_data->channels[RC_CHANNEL_ARM] <= PREARM_ARM_SWITCH_MIN) {
#if ARMING_RUNTIME_DIAGNOSTIC
            if (imu_fault) {
                ARM_DIAG_LOG("[IMU FAULT CLEAR] reason=ARM_SWITCH_LOW age_us=%lu\r\n",
                    (unsigned long)imu_age_us);
            }
#endif
            imu_fault = false;   // solo se libera con el switch en desarmado
        }
#if ARMING_RUNTIME_DIAGNOSTIC
        if (imu_fault != imu_fault_diag_prev) {
            ARM_DIAG_LOG("[IMU FAULT STATE] active=%u stale=%u age_us=%lu\r\n",
                imu_fault ? 1u : 0u, imu_stale ? 1u : 0u,
                (unsigned long)imu_age_us);
            imu_fault_diag_prev = imu_fault;
        }
#endif
#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
            if (elapsed > fifo_diag_max_imu_safety_us) fifo_diag_max_imu_safety_us = elapsed;
            loop_diag_imu_safety_us = elapsed;
        }
        fifo_diag_stage_start_us = time_us_32();
#endif

        // Condiciones de armado (las mismas que usan los diagnósticos). Tras
        // arrancar o tras una falla hay que ver el switch abajo antes de armar.
        prearm_in_t pin = {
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

#if ARMING_RUNTIME_DIAGNOSTIC
        const int arm_diag_esc_silent =
#if DSHOT_BIDIRECTIONAL
            esc_silent;
#else
            -1;
#endif
        if (!arm_diag_state_valid ||
            arm_diag_prev_rc != pin.rc_connected ||
            arm_diag_prev_arm != pin.arm_switch ||
            arm_diag_prev_low != switch_seen_low ||
            arm_diag_prev_imu != pin.imu_ok ||
            arm_diag_prev_cal != pin.cal_ok ||
            arm_diag_prev_dshot != pin.dshot_ok ||
            arm_diag_prev_armed != esc_armed ||
            arm_diag_prev_arm_ch != rc_data->channels[RC_CHANNEL_ARM] ||
            arm_diag_prev_thr_ch != rc_data->channels[RC_CHANNEL_THROTTLE] ||
            arm_diag_prev_prearm != (int)prearm ||
            arm_diag_prev_esc_silent != arm_diag_esc_silent) {
            ARM_DIAG_LOG("[ARM STATE] rc=%u arm=%u ch_arm=%u thr_low=%u ch_thr=%u low_seen=%u imu=%u imu_fault=%u cal=%u dshot=%u prearm=%d esc_silent=%d armed=%u\r\n",
                pin.rc_connected ? 1u : 0u, pin.arm_switch ? 1u : 0u,
                (unsigned)rc_data->channels[RC_CHANNEL_ARM],
                pin.throttle_low ? 1u : 0u,
                (unsigned)rc_data->channels[RC_CHANNEL_THROTTLE],
                switch_seen_low ? 1u : 0u, pin.imu_ok ? 1u : 0u,
                imu_fault ? 1u : 0u, pin.cal_ok ? 1u : 0u,
                pin.dshot_ok ? 1u : 0u, (int)prearm,
                arm_diag_esc_silent, esc_armed ? 1u : 0u);
            arm_diag_state_valid = true;
            arm_diag_prev_rc = pin.rc_connected;
            arm_diag_prev_arm = pin.arm_switch;
            arm_diag_prev_low = switch_seen_low;
            arm_diag_prev_imu = pin.imu_ok;
            arm_diag_prev_cal = pin.cal_ok;
            arm_diag_prev_dshot = pin.dshot_ok;
            arm_diag_prev_armed = esc_armed;
            arm_diag_prev_arm_ch = rc_data->channels[RC_CHANNEL_ARM];
            arm_diag_prev_thr_ch = rc_data->channels[RC_CHANNEL_THROTTLE];
            arm_diag_prev_prearm = (int)prearm;
            arm_diag_prev_esc_silent = arm_diag_esc_silent;
        }
#endif
#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
            if (elapsed > fifo_diag_max_prearm_us) fifo_diag_max_prearm_us = elapsed;
            loop_diag_prearm_us = elapsed;
        }
        fifo_diag_stage_start_us = time_us_32();
#endif

        // MSP motor test is only a disarmed output override. Core 1 never
        // touches DShot; Core 0 validates the live receiver/sensor state and
        // applies each accepted request on the normal control-cycle boundary.
        uint16_t motor_test_request[4];
        if (msp_usb_take_motor_test(motor_test_request)) {
            if (!esc_armed && pin.dshot_ok &&
                (!pin.rc_connected || (!pin.arm_switch && pin.throttle_low))) {
                bool all_motors_stopped = true;
                for (uint8_t motor = 0; motor < 4u; ++motor) {
                    msp_motor_test_values[motor] = motor_test_request[motor];
                    if (motor_test_request[motor] != 1000u) {
                        all_motors_stopped = false;
                    }
                }
                /* An all-minimum SET_MOTOR frame explicitly releases the
                 * bench-test override, allowing subsequent ESC maintenance. */
                msp_motor_test_active = !all_motors_stopped;
                beep_step = 0u;
            } else {
                msp_motor_test_active = false;
            }
        }

        /*
         * Motor direction setup is a blocking, disarmed-only ESC operation.
         * Core 1 only queues the request; Core 0 owns the PIO/DShot peripheral.
         * All outputs are explicitly stopped before sending direction/save
         * commands to the selected ESC.
         */
        uint8_t direction_motor = 0u;
        uint8_t direction_command = 0u;
        bool direction_save = false;
        if (msp_usb_take_motor_direction(&direction_motor,
                                         &direction_command,
                                         &direction_save)) {
            /* The Betaflight direction wizard may have been using MSP motor
             * test output. ESC programming takes ownership and first stops it. */
            msp_motor_test_active = false;
            const bool direction_safe =
                msp_usb_is_connected() && !esc_armed && !arm_sequence_pending &&
                !dshot_sequence_busy() && pin.dshot_ok &&
                (!pin.rc_connected || (!pin.arm_switch && pin.throttle_low));
            if (direction_safe) {
                for (uint8_t motor = 0u; motor < 4u; ++motor) {
                    msp_dshot_set_throttle(motor, 0u);
                }
                bool direction_programmed = false;
                /* 255 means all ESCs; the DShot layer broadcasts each
                 * repeated command while sending MOTOR_STOP to non-targets. */
                if (direction_command >= DSHOT_CMD_BEEP1 &&
                    direction_command <= DSHOT_CMD_BEEP5) {
                    direction_programmed =
                        dshot_send_program_beep(direction_motor, direction_command);
                } else {
                    direction_programmed =
                        dshot_set_motor_direction(direction_motor,
                                                  direction_command,
                                                  direction_save);
                }
                if (direction_programmed) {
                    resync_imu = true;
                    msp_usb_set_dshotprog_status(MSP_DSHOTPROG_COMPLETE);
                } else {
                    msp_usb_set_dshotprog_status(MSP_DSHOTPROG_FAILED);
                }
                /* Keep every ESC at MOTOR_STOP after the programming sequence. */
                for (uint8_t motor = 0u; motor < 4u; ++motor) {
                    msp_dshot_set_throttle(motor, 0u);
                }
            } else {
                msp_usb_set_dshotprog_status(MSP_DSHOTPROG_FAILED);
            }
        }

        /*
         * ESC 4-Way takes GP18..GP21 away from the DShot PIO driver.
         * Only Core 0 changes peripheral ownership; Core 1 never touches
         * PIO or motor GPIOs. Entry and exit are explicit atomic handshakes.
         */
        if (msp_usb_claim_passthrough_request()) {
            const bool passthrough_safe =
                !esc_armed && !arm_sequence_pending && dshot_ok &&
                !dshot_sequence_busy() &&
                (!pin.rc_connected || (!pin.arm_switch && pin.throttle_low));
            if (passthrough_safe) {
                msp_motor_test_active = false;
                beep_step = 0u;
                for (uint8_t motor = 0u; motor < 4u; ++motor) {
                    (void)dshot_set_throttle(motor, 0u);
                    msp_motor_output[motor] = 0u;
                }

                /* El burst de desarmado se completa asincronicamente antes
                 * de liberar el PIO para ESC 4-Way. */
                if (dshot_disarm()) {
                    esc_passthrough_disarm_pending = true;
                } else {
                    msp_usb_set_passthrough_state(MSP_USB_PASSTHROUGH_REJECTED);
                }
            } else {
                msp_usb_set_passthrough_state(MSP_USB_PASSTHROUGH_REJECTED);
            }
        }

        if (esc_passthrough_disarm_pending && !dshot_sequence_busy()) {
            dshot_deinit();
            dshot_ok = false;
            pin.dshot_ok = false;
            esc_passthrough_disarm_pending = false;
            esc_passthrough_active = true;
            prearm = prearm_check(&pin);
            msp_usb_set_passthrough_state(MSP_USB_PASSTHROUGH_ACTIVE);
        }

        if (msp_usb_claim_passthrough_exit()) {
            if (esc_passthrough_active) {
                /* dshot_init inicia el burst STOP de arranque sin bloquear.
                 * dshot_sequence_busy() mantiene inhibidas las salidas de vuelo. */
                dshot_ok = dshot_init(MOTOR_BASE_PIN);
                esc_passthrough_active = false;
                pin.dshot_ok = dshot_ok;
#if DSHOT_BIDIRECTIONAL
                mcheck = (motor_check_t){0};
                esc_silent = 1;
                motor_failed = 0;
#endif
                prearm = prearm_check(&pin);
                msp_usb_set_passthrough_state(
                    dshot_ok ? MSP_USB_PASSTHROUGH_RESTORED
                             : MSP_USB_PASSTHROUGH_RESTORE_FAILED);
            } else {
                msp_usb_set_passthrough_state(MSP_USB_PASSTHROUGH_RESTORE_FAILED);
            }
        }

        const uint32_t core1_heartbeat = msp_usb_get_heartbeat_us();
        if (msp_motor_test_active &&
            (!msp_usb_is_connected() || core1_heartbeat == 0u ||
             (uint32_t)(time_us_32() - core1_heartbeat) >
                 MSP_CORE1_HEARTBEAT_TIMEOUT_US ||
             esc_armed || !pin.dshot_ok ||
             (pin.rc_connected && (pin.arm_switch || !pin.throttle_low)))) {
            msp_motor_test_active = false;
        }

#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
            if (elapsed > fifo_diag_max_esc_management_us) fifo_diag_max_esc_management_us = elapsed;
            fifo_diag_total_esc_management_us += elapsed;
            loop_diag_esc_management_us = elapsed;
        }
        fifo_diag_stage_start_us = time_us_32();
        fifo_diag_dshot_submit_us = 0u;
#endif

        // 3. Salida a los motores. DShot se envia UNA vez por ciclo de control:
        // el bucle despierta a 8 kHz y reenviar en cada despertar cortaria la
        // trama (y, en bidireccional, la respuesta del ESC). Con falla de IMU
        // no hay ciclos de control, asi que se sigue enviando en cada despertar.
        if ((control_ran || imu_fault) && !esc_passthrough_active &&
            !esc_passthrough_disarm_pending && !dshot_sequence_busy()) {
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

            if ((!rc_data->is_connected || imu_fault) && !msp_motor_test_active) {
                if (esc_armed || arm_sequence_pending) {
                    const bool disarm_ok = dshot_disarm();
                    ARM_DIAG_LOG("[ARM DISARM] cause=%s rc=%u imu_fault=%u dshot_disarm=%u\r\n",
                        !rc_data->is_connected ? "RC_LOSS" : "IMU_FAULT",
                        rc_data->is_connected ? 1u : 0u, imu_fault ? 1u : 0u,
                        disarm_ok ? 1u : 0u);
                    esc_armed = false;
                    arm_sequence_pending = false;
                }
                attitude_reset_pids();
                for (int i = 0; i < 4; ++i) {
                    msp_dshot_set_throttle((uint8_t)i, 0u);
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
                    if (arm_sequence_pending) {
                        if (!arm_switch) {
                            const bool cancel_ok = dshot_disarm();
                            arm_sequence_pending = false;
                            ARM_DIAG_LOG("[ARM DSHOT] canceled switch_low disarm=%u\r\n",
                                cancel_ok ? 1u : 0u);
                        } else if (dshot_is_armed()) {
                            arm_sequence_pending = false;
                            esc_armed = true;
                            switch_seen_low = false;
                            beep_step = 0u;
#if DSHOT_BIDIRECTIONAL
                            motor_check_arm(&mcheck, time_us_32());
                            motor_failed = 0;
#endif
                            ARM_DIAG_LOG("[ARM DSHOT] completed\r\n");
                        }
                    }

                    if (!arm_sequence_pending &&
                        arm_switch && prearm == PREARM_NONE && escs_ok) {
#if ARMING_RUNTIME_DIAGNOSTIC
#if DSHOT_BIDIRECTIONAL
                        const uint32_t arm_now = time_us_32();
                        ARM_DIAG_LOG("[ARM ATTEMPT] esc_silent=%d M1(rep=%u rpm=%lu age_us=%lu) M2(rep=%u rpm=%lu age_us=%lu) M3(rep=%u rpm=%lu age_us=%lu) M4(rep=%u rpm=%lu age_us=%lu)\r\n",
                            esc_silent,
                            mcheck.replied[0] ? 1u : 0u, (unsigned long)mcheck.last_rpm[0],
                            mcheck.replied[0] ? (unsigned long)(arm_now - mcheck.last_reply_us[0]) : 0ul,
                            mcheck.replied[1] ? 1u : 0u, (unsigned long)mcheck.last_rpm[1],
                            mcheck.replied[1] ? (unsigned long)(arm_now - mcheck.last_reply_us[1]) : 0ul,
                            mcheck.replied[2] ? 1u : 0u, (unsigned long)mcheck.last_rpm[2],
                            mcheck.replied[2] ? (unsigned long)(arm_now - mcheck.last_reply_us[2]) : 0ul,
                            mcheck.replied[3] ? 1u : 0u, (unsigned long)mcheck.last_rpm[3],
                            mcheck.replied[3] ? (unsigned long)(arm_now - mcheck.last_reply_us[3]) : 0ul);
#else
                        ARM_DIAG_LOG("[ARM ATTEMPT] bidirectional=0\r\n");
#endif
#endif
                        const bool arm_ok = dshot_arm();
                        ARM_DIAG_LOG("[ARM DSHOT] started=%u\r\n", arm_ok ? 1u : 0u);
                        if (arm_ok) {
                            arm_sequence_pending = true;
                            beep_step = 0u;
                        } else {
                            ARM_DIAG_LOG("[ARM DSHOT] FAILED: could not start sequence\r\n");
                        }
                    }
                    if (arm_sequence_pending) {
                        /* dshot_service() ya mantiene los cuatro ESC en STOP. */
                        for (int i = 0; i < 4; ++i) msp_motor_output[i] = 0u;
                    } else if (msp_motor_test_active) {
                        for (uint8_t i = 0; i < 4u; ++i) {
                            msp_dshot_set_throttle(i,
                                msp_motor_test_to_dshot(msp_motor_test_values[i]));
                        }
                    // Pitido de calibración: el comando se repite 10 ciclos y
                    // después se sigue con throttle cero.
                    } else if (beep_step != 0 && !esc_armed) {
                        const uint32_t t = time_us_32() - beep_t0;
                        if (beep_frames < CAL_BEEP_FRAMES) {
                            ++beep_frames;
                            for (uint8_t i = 0; i < 4u; ++i) msp_motor_output[i] = 0u;
                            dshot_send_command(beep_step == 1 ? DSHOT_CMD_BEEP3 : DSHOT_CMD_BEEP5);
                        } else {
                            for (int i = 0; i < 4; ++i) msp_dshot_set_throttle((uint8_t)i, 0u);
                            if (t > CAL_BEEP_TONE_US) {
                                beep_step = beep_step == 1 ? 2 : 0;
                                beep_frames = 0;
                                beep_t0 = time_us_32();
                            }
                        }
                    } else {
                        for (int i = 0; i < 4; ++i) msp_dshot_set_throttle((uint8_t)i, 0u);
                    }
                } else {
                    if (!arm_switch) {
                        const bool disarm_ok = dshot_disarm();
                        ARM_DIAG_LOG("[ARM DISARM] cause=ARM_SWITCH_LOW dshot_disarm=%u\r\n",
                            disarm_ok ? 1u : 0u);
                        if (disarm_ok) {
                            esc_armed = false;
                        }
                        attitude_reset_pids();
                        for (int i = 0; i < 4; ++i) msp_dshot_set_throttle((uint8_t)i, 0u);
                    } else {
#if DSHOT_BIDIRECTIONAL
                        // Recién armado: ralentí hasta que los 4 motores giren
                        const int bad = motor_check_spin(&mcheck, throttle_low, time_us_32());
                        if (bad != 0) {
                            ARM_DIAG_LOG("[ARM DISARM] cause=MOTOR_SPIN_TIMEOUT motor=%d rpm=[%lu,%lu,%lu,%lu] replied=[%u,%u,%u,%u]\r\n",
                                bad, (unsigned long)mcheck.last_rpm[0],
                                (unsigned long)mcheck.last_rpm[1],
                                (unsigned long)mcheck.last_rpm[2],
                                (unsigned long)mcheck.last_rpm[3],
                                mcheck.replied[0] ? 1u : 0u,
                                mcheck.replied[1] ? 1u : 0u,
                                mcheck.replied[2] ? 1u : 0u,
                                mcheck.replied[3] ? 1u : 0u);
                            if (dshot_disarm()) {
                                esc_armed = false;
                                for (int i = 0; i < 4; ++i) esc_throttle[i] = 0u;
                                motor_failed = bad;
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
                            msp_dshot_set_throttle((uint8_t)i, motor_cmd);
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
                mpu_enable_fifo(); /* discard samples accumulated during blocking operation */
                fifo_more_samples = false;
                group = 0;
                last_sample_us = time_us_32();
                next_fifo_poll_us = last_sample_us + TARGET_LOOP_US;
                imu_fault = false;
            }
        }
#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_stage_start_us;
            if (elapsed > fifo_diag_max_motor_output_us) fifo_diag_max_motor_output_us = elapsed;
            fifo_diag_total_motor_output_us += elapsed;
            loop_diag_motor_output_us = elapsed;
            loop_diag_dshot_submit_us = fifo_diag_dshot_submit_us;
            loop_diag_motor_output_other_us =
                elapsed > fifo_diag_dshot_submit_us
                    ? elapsed - fifo_diag_dshot_submit_us : 0u;
        }
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_safety_output_start_us;
            if (elapsed > fifo_diag_max_safety_output_us)
                fifo_diag_max_safety_output_us = elapsed;
            fifo_diag_total_safety_output_us += elapsed;
            loop_diag_safety_us = elapsed;
        }
#endif

        // 4. Tareas lentas (debug, bateria, telemetria): siguen a 1 kHz
        if (control_ran && ++housekeeping_count >= HOUSEKEEPING_DIV) {
            housekeeping_count = 0;
#if IMU_DIAG_LOOP_ENABLED
            loop_diag_flags |= 4u;
            fifo_diag_housekeeping_start_us = time_us_32();
#endif

#if ARMING_RUNTIME_DIAGNOSTIC && DSHOT_BIDIRECTIONAL
            /*
             * Ventana de diagnostico DShot: contadores acumulados del driver,
             * publicados una vez por segundo. No consume FIFO ni altera la
             * ruta de telemetria usada por el control.
             */
            {
                static uint32_t diag_last_us;
                static uint32_t diag_prev_valid[4];
                static uint32_t diag_prev_invalid[4];
                static uint32_t diag_prev_short[4];
                static uint32_t diag_prev_frame_fail[4];
                const uint32_t diag_now = time_us_32();
                if (diag_last_us == 0u ||
                    (uint32_t)(diag_now - diag_last_us) >= 1000000u) {
                    const uint32_t diag_elapsed =
                        (diag_last_us == 0u) ? 0u : diag_now - diag_last_us;
                    char diag_line[320];
                    int diag_len = snprintf(diag_line, sizeof(diag_line),
                        "[DSHOT RX] dt=%lu "
                        "M1 ok=%lu bad=%lu short=%lu frame=%lu "
                        "M2 ok=%lu bad=%lu short=%lu frame=%lu "
                        "M3 ok=%lu bad=%lu short=%lu frame=%lu "
                        "M4 ok=%lu bad=%lu short=%lu frame=%lu "
                        "pol=%lu/%lu\r\n",
                        (unsigned long)diag_elapsed,
                        (unsigned long)(dshot_get_valid_telemetry_count(0u) - diag_prev_valid[0]),
                        (unsigned long)(dshot_get_invalid_telemetry_count(0u) - diag_prev_invalid[0]),
                        (unsigned long)(dshot_get_short_count(0u) - diag_prev_short[0]),
                        (unsigned long)(dshot_get_frame_fail_count(0u) - diag_prev_frame_fail[0]),
                        (unsigned long)(dshot_get_valid_telemetry_count(1u) - diag_prev_valid[1]),
                        (unsigned long)(dshot_get_invalid_telemetry_count(1u) - diag_prev_invalid[1]),
                        (unsigned long)(dshot_get_short_count(1u) - diag_prev_short[1]),
                        (unsigned long)(dshot_get_frame_fail_count(1u) - diag_prev_frame_fail[1]),
                        (unsigned long)(dshot_get_valid_telemetry_count(2u) - diag_prev_valid[2]),
                        (unsigned long)(dshot_get_invalid_telemetry_count(2u) - diag_prev_invalid[2]),
                        (unsigned long)(dshot_get_short_count(2u) - diag_prev_short[2]),
                        (unsigned long)(dshot_get_frame_fail_count(2u) - diag_prev_frame_fail[2]),
                        (unsigned long)(dshot_get_valid_telemetry_count(3u) - diag_prev_valid[3]),
                        (unsigned long)(dshot_get_invalid_telemetry_count(3u) - diag_prev_invalid[3]),
                        (unsigned long)(dshot_get_short_count(3u) - diag_prev_short[3]),
                        (unsigned long)(dshot_get_frame_fail_count(3u) - diag_prev_frame_fail[3]),
                        (unsigned long)dshot_get_pol_votes(1u),
                        (unsigned long)dshot_get_pol_votes(0u));
                    if (diag_len > 0) (void)msp_usb_diag_write(diag_line);
                    for (uint8_t motor = 0u; motor < 4u; ++motor) {
                        diag_prev_valid[motor] = dshot_get_valid_telemetry_count(motor);
                        diag_prev_invalid[motor] = dshot_get_invalid_telemetry_count(motor);
                        diag_prev_short[motor] = dshot_get_short_count(motor);
                        diag_prev_frame_fail[motor] = dshot_get_frame_fail_count(motor);
                    }
                    diag_last_us = diag_now;
                }
            }
#endif

            //gps_update();
            // La bateria mantiene su periodo interno de 50 Hz; el planificador
            // de telemetria se atiende a 1 kHz para no retrasar el TX CRSF.
            battery_update();
            if (++msp_snapshot_divider >= 10u) {
                msp_snapshot_divider = 0u;
                msp_snapshot_pending = true;
            }
            telemetry_set_armed(esc_armed);
            telemetry_update();
#if IMU_DIAG_LOOP_ENABLED
            {
                const uint32_t elapsed = time_us_32() - fifo_diag_housekeeping_start_us;
                if (elapsed > fifo_diag_max_housekeeping_us)
                    fifo_diag_max_housekeeping_us = elapsed;
                fifo_diag_total_housekeeping_us += elapsed;
                loop_diag_housekeeping_us = elapsed;
            }
#endif
                    }

        
        // Publicar MSP fuera de una iteracion que haya ejecutado el control.
        // Si coincide con control, queda pendiente hasta el siguiente hueco.
        if (msp_snapshot_pending && !control_ran) {
            msp_snapshot_pending = false;
        // Publicar una copia coherente y acotada para Core 1. El productor
        // nunca espera al USB y no expone punteros a estado interno.
        msp_snapshot_t msp_snapshot = {0};
        const battery_data_t *battery = battery_get_data();
        for (uint8_t ch = 0; ch < MSP_SNAPSHOT_CHANNELS; ++ch) {
            msp_snapshot.rc_channels[ch] = rc_data->channels[ch];
        }
        for (uint8_t motor = 0; motor < 4u; ++motor) {
            msp_snapshot.motor_output[motor] = msp_motor_output[motor];
            msp_snapshot.motor_rpm[motor] = msp_motor_rpm[motor];
        }
        if (battery != NULL) {
            msp_snapshot.voltage_dv = battery->voltage_dv;
            msp_snapshot.current_da = battery->current_da;
            msp_snapshot.capacity_mah = battery->capacity_mah;
            msp_snapshot.remaining_pct = battery->remaining_pct;
        }
        msp_snapshot.armed = esc_armed;
        msp_snapshot.imu_detected = imu_detected;
        msp_snapshot.imu_who_am_i = mpu_get_who_am_i();
        msp_snapshot.imu_healthy = imu_detected && !imu_fault;
        msp_snapshot.calibration_valid = mpu_get_calibration()->valid;
        msp_snapshot.rc_connected = rc_data->is_connected;
        msp_snapshot.rc_link_stats_valid = rc_data->link_stats_valid;
        msp_snapshot.rc_link_quality = rc_data->link_quality;
        msp_snapshot.dshot_ok = dshot_ok;
        // Motivos que impiden armar ahora (los mismos que usa el armado real).
        // Armado no hay nada que inhibir. Es solo lectura para MSP.
        uint32_t arming_block = esc_armed ? 0u : prearm_flags(&pin);
#if DSHOT_BIDIRECTIONAL
        if (!esc_armed && esc_silent != 0) arming_block |= PREARM_FLAG_ESC_SILENT;
#endif
        msp_snapshot.arming_block_flags = arming_block;
        float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
        attitude_get_angles(&roll_rad, &pitch_rad, &yaw_rad);
        msp_snapshot.attitude_roll_decideg = (int16_t)(roll_rad * 572.95779513f);
        msp_snapshot.attitude_pitch_decideg = (int16_t)(pitch_rad * 572.95779513f);
        int16_t yaw_deg = (int16_t)(yaw_rad * 57.295779513f);
        if (yaw_deg < 0) yaw_deg = (int16_t)(yaw_deg + 360);
        msp_snapshot.attitude_yaw_deg = yaw_deg;
        for (uint8_t i = 0; i < 9u; ++i) msp_snapshot.raw_imu[i] = msp_raw_imu[i];
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            bool active = false;
            (void)attitude_get_dynamic_notch_state(axis,
                &msp_snapshot.dynamic_notch_candidate_dhz[axis],
                &msp_snapshot.dynamic_notch_center_dhz[axis], &active);
            if (active) msp_snapshot.dynamic_notch_active_mask |= (uint8_t)(1u << axis);
        }
        rates_config_t active_rates;
        attitude_get_rate_config(&active_rates);
        msp_snapshot.rc_base_rate_dps =
            (uint16_t)(active_rates.base_rate_dps + 0.5f);
        msp_snapshot.rc_rate_percent =
            (uint8_t)(active_rates.rc_rate * 100.0f + 0.5f);
        msp_snapshot.rc_expo_percent =
            (uint8_t)(active_rates.expo * 100.0f + 0.5f);
        for (uint8_t axis = 0u; axis < 3u; ++axis) {
            msp_snapshot.rc_super_rate_percent[axis] =
                (uint8_t)(active_rates.super_rate[axis] * 100.0f + 0.5f);
        }
        msp_snapshot.anti_gravity_enabled = ANTI_GRAVITY_ENABLED != 0;
        msp_snapshot.anti_gravity_config_boost_milli =
            (uint16_t)(ANTI_GRAVITY_I_BOOST * 1000.0f + 0.5f);
        msp_snapshot.anti_gravity_decay_ms = (uint16_t)(ANTI_GRAVITY_DECAY_S * 1000.0f + 0.5f);
        for (uint8_t axis = 0; axis < 3u; ++axis) {
            bool relax_enabled = false;
            (void)attitude_get_pid_msp_state(axis,
                &msp_snapshot.pid_ff_gain_milli[axis],
                &msp_snapshot.pid_ff_limit[axis], &relax_enabled,
                &msp_snapshot.pid_iterm_relax_rate_dhz[axis],
                &msp_snapshot.pid_i_gain_boost_milli[axis]);
            if (relax_enabled) msp_snapshot.pid_iterm_relax_mask |= (uint8_t)(1u << axis);
        }
        for (uint8_t axis = 0; axis < 3u; ++axis) {
            float kp = 0.0f, ki = 0.0f, kd = 0.0f;
            (void)attitude_get_pid(axis, &kp, &ki, &kd, NULL);
            const float p_scaled = (kp / PID_KP_MAX) * 255.0f;
            const float i_scaled = (ki / PID_KI_MAX) * 255.0f;
            const float d_scaled = (kd / 1.0f) * 255.0f;
            msp_snapshot.pid_legacy[axis * 3u] =
                (uint8_t)(p_scaled < 0.0f ? 0.0f : (p_scaled > 255.0f ? 255.0f : p_scaled + 0.5f));
            msp_snapshot.pid_legacy[axis * 3u + 1u] =
                (uint8_t)(i_scaled < 0.0f ? 0.0f : (i_scaled > 255.0f ? 255.0f : i_scaled + 0.5f));
            msp_snapshot.pid_legacy[axis * 3u + 2u] =
                (uint8_t)(d_scaled < 0.0f ? 0.0f : (d_scaled > 255.0f ? 255.0f : d_scaled + 0.5f));
        }
        msp_usb_publish_snapshot(&msp_snapshot);

        if (!esc_armed) {
            const uint32_t status_now = time_us_32();
            if ((uint32_t)(status_now - status_diag_t0) >= 2000000u) {
                status_diag_t0 = status_now;
                status_diag_slot = (uint8_t)((status_diag_slot + 1u) % 6u);
            }
            switch (status_diag_slot) {
                case 0u:
                    snprintf(status_text, sizeof(status_text), "%s", prearm_text(prearm, false));
                    break;
                case 1u:
                    if (rc_data->is_connected) {
                        snprintf(status_text, sizeof(status_text), "CH5=%u",
                                 (unsigned)rc_data->channels[RC_CHANNEL_ARM]);
                    } else {
                        snprintf(status_text, sizeof(status_text), "CH5=NO RC");
                    }
                    break;
                case 2u:
                    snprintf(status_text, sizeof(status_text), "ARM=%s LOW=%u",
                             pin.arm_switch ? "HI" : "LO",
                             switch_seen_low ? 1u : 0u);
                    break;
                case 3u:
                    snprintf(status_text, sizeof(status_text), "R%u I%u C%u D%u",
                             pin.rc_connected ? 1u : 0u,
                             pin.imu_ok ? 1u : 0u,
                             pin.cal_ok ? 1u : 0u,
                             pin.dshot_ok ? 1u : 0u);
                    break;
                case 4u:
                    snprintf(status_text, sizeof(status_text), "THR=%u",
                             (unsigned)rc_data->channels[RC_CHANNEL_THROTTLE]);
                    break;
                default: {
                    const char *cal_text = "WAIT";
                    switch (cal_last_status) {
                        case MPU_CAL_OK:           cal_text = "OK"; break;
                        case MPU_CAL_FAIL_MOTION:  cal_text = "MOTION"; break;
                        case MPU_CAL_FAIL_ROTATION:cal_text = "ROTATE"; break;
                        case MPU_CAL_FAIL_ACCEL:   cal_text = "ACCEL"; break;
                        case MPU_CAL_RUNNING:      cal_text = pin.cal_ok ? "OK" : "WAIT"; break;
                        default:                   cal_text = "?"; break;
                    }
                    snprintf(status_text, sizeof(status_text), "CAL:%s", cal_text);
                    break;
                }
            }
#if DSHOT_BIDIRECTIONAL
            if (motor_failed != 0) {
                snprintf(status_text, sizeof(status_text), "M%d NO GIRO", motor_failed);
            } else if (esc_silent != 0 && prearm == PREARM_NONE) {
                snprintf(status_text, sizeof(status_text), "ESC M%d MUDO", esc_silent);
            }
#endif
            if (imu_fault_reason == 1u) {
                snprintf(status_text, sizeof(status_text), "IMUF:FIFO");
            } else if (imu_fault_reason == 2u) {
                snprintf(status_text, sizeof(status_text), "IMUF:STALE");
            }
        }
            telemetry_set_status(status_text);
        }

#if IMU_DIAG_LOAD_ENABLED
        {
            /* Wall time spent executing this outer-loop pass; deliberate WFE wait is below. */
            const uint32_t iteration_busy_us =
                time_us_32() - loop_load_iteration_start_us;
            loop_load_period_busy_us += iteration_busy_us;
        }
        {
            const uint32_t load_now_us = time_us_32();
            const uint32_t load_window_us =
                load_now_us - loop_load_window_start_us;
            if (load_window_us >= 1000000u && loop_load_periods != 0u) {
                const uint32_t busy_avg_us =
                    loop_load_total_busy_us / loop_load_periods;
                const int32_t spare_avg_us =
                    (int32_t)TARGET_LOOP_US - (int32_t)busy_avg_us;
                const int32_t spare_min_us =
                    loop_load_min_spare_us == 0xFFFFFFFFu
                        ? (int32_t)TARGET_LOOP_US
                        : (int32_t)loop_load_min_spare_us;
                const uint32_t load_avg_pct_x10 =
                    (uint32_t)(((uint64_t)loop_load_total_busy_us * 1000u) /
                               ((uint64_t)loop_load_periods * TARGET_LOOP_US));
                const uint32_t load_max_pct_x10 =
                    (uint32_t)(((uint64_t)loop_load_max_busy_us * 1000u) /
                               TARGET_LOOP_US);
                char load_report[256];
                const int load_report_len = snprintf(
                    load_report, sizeof(load_report),
                    "[LOOP LOAD] window_us=%lu periods=%lu busy_avg_us=%lu busy_max_us=%lu spare_avg_us=%ld spare_min_us=%ld load_avg_pct=%lu.%lu load_max_pct=%lu.%lu over_budget=%lu max_period_us=%lu\\r\\n",
                    (unsigned long)load_window_us,
                    (unsigned long)loop_load_periods,
                    (unsigned long)busy_avg_us,
                    (unsigned long)loop_load_max_busy_us,
                    (long)spare_avg_us, (long)spare_min_us,
                    (unsigned long)(load_avg_pct_x10 / 10u),
                    (unsigned long)(load_avg_pct_x10 % 10u),
                    (unsigned long)(load_max_pct_x10 / 10u),
                    (unsigned long)(load_max_pct_x10 % 10u),
                    (unsigned long)loop_load_over_budget,
                    (unsigned long)loop_load_max_period_elapsed_us);
                if (load_report_len > 0 &&
                    (size_t)load_report_len < sizeof(load_report) &&
                    msp_usb_is_connected()) {
                    (void)msp_usb_diag_write(load_report);
                }
                loop_load_window_start_us = load_now_us;
                loop_load_periods = 0u;
                loop_load_total_busy_us = 0u;
                loop_load_max_busy_us = 0u;
                loop_load_min_spare_us = 0xFFFFFFFFu;
                loop_load_max_period_elapsed_us = 0u;
                loop_load_over_budget = 0u;
            }
        }
#endif
#if IMU_DIAG_LOOP_ENABLED
        {
            const uint32_t elapsed = time_us_32() - fifo_diag_loop_start_us;
            if (elapsed > fifo_diag_max_loop_work_us)
                fifo_diag_max_loop_work_us = elapsed;
            fifo_diag_total_loop_work_us += elapsed;
            ++fifo_diag_loop_count;
            if (elapsed > TARGET_LOOP_US) ++fifo_diag_over_500_count;
            if (fifo_more_samples) loop_diag_flags |= 8u;
            imu_fifo_loop_sample_t sample = {
                elapsed, loop_gap_us, loop_diag_fifo_us, loop_diag_protocol_us,
                loop_diag_control_us, loop_diag_safety_us,
                loop_diag_housekeeping_us, loop_diag_imu_safety_us,
                loop_diag_prearm_us, loop_diag_esc_management_us,
                loop_diag_motor_output_us,
                loop_diag_attitude_timing.rpm_update_us,
                loop_diag_attitude_timing.rpm_apply_us,
                loop_diag_attitude_timing.sdft_push_us,
                loop_diag_attitude_timing.sdft_scan_us,
                loop_diag_attitude_timing.sdft_bins_us,
                loop_diag_attitude_timing.sdft_interp_us,
                loop_diag_attitude_timing.sdft_other_us,
                loop_diag_attitude_timing.gyro_filter_us,
                loop_diag_attitude_timing.pid_us,
                loop_diag_attitude_timing.rates_us,
                loop_diag_estimator_timing.accel_input_us,
                loop_diag_estimator_timing.accel_correction_us,
                loop_diag_estimator_timing.quaternion_us,
                loop_diag_estimator_timing.euler_us,
                loop_diag_dshot_submit_us,
                loop_diag_motor_output_other_us,
                loop_diag_flags,
                loop_diag_dshot_timing.build_us,
                loop_diag_dshot_timing.rx_drain_us,
                loop_diag_dshot_timing.sm_setup_us,
                loop_diag_dshot_timing.tx_put_us,
                loop_diag_dshot_timing.tx_fifo_level,
                loop_diag_dshot_timing.rx_words,
                loop_diag_rpm_rx_timing.drain_us,
                loop_diag_rpm_rx_timing.levels_us,
                loop_diag_rpm_rx_timing.decode_us,
                loop_diag_rpm_rx_timing.words,
                loop_diag_rpm_rx_timing.frames,
                loop_diag_rpm_rx_motor_us[0],
                loop_diag_rpm_rx_motor_us[1],
                loop_diag_rpm_rx_motor_us[2],
                loop_diag_rpm_rx_motor_us[3]
            };
            uint32_t insert = fifo_diag_loop_sample_count;
            if (insert < IMU_FIFO_LOOP_SAMPLE_COUNT) ++fifo_diag_loop_sample_count;
            else if (elapsed <= fifo_diag_loop_samples[IMU_FIFO_LOOP_SAMPLE_COUNT - 1u].total_us)
                insert = IMU_FIFO_LOOP_SAMPLE_COUNT;
            else insert = IMU_FIFO_LOOP_SAMPLE_COUNT - 1u;
            if (insert < IMU_FIFO_LOOP_SAMPLE_COUNT) {
                while (insert > 0u && fifo_diag_loop_samples[insert - 1u].total_us < elapsed) {
                    fifo_diag_loop_samples[insert] = fifo_diag_loop_samples[insert - 1u];
                    --insert;
                }
                fifo_diag_loop_samples[insert] = sample;
            }
        }
#endif

        /* Sleep until the next scheduled FIFO service. DRDY may wake us
         * earlier, but it never advances or blocks the acquisition schedule. */
        if (!fifo_more_samples) {
            /* DRDY can wake WFE at 8 kHz. Ignore those early wakeups here so
             * the rest of the main loop still runs at the scheduled cadence. */
            while (true) {
                const uint32_t wait_now_us = time_us_32();
                const int32_t wait_us = (int32_t)(next_fifo_poll_us - wait_now_us);
                if (wait_us <= 0) break;
                absolute_time_t limite = make_timeout_time_us((uint32_t)wait_us);
                if (best_effort_wfe_or_timeout(limite)) break;
            }
        }
    }

    return 0;
}