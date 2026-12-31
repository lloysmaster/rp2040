#include "msp/msp_usb.h"
#include "hal/esc/dshot.h"
#include "../esc/four_way/four_way.h"

#include <string.h>
#include <stdio.h>
#include "pico/multicore.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "tusb.h"
#include "msp/msp_protocol.h"
#include "config/config.h"
#include "config/parameter_limits.h"
#include "diag/prearm.h"

#define MSP_CMD_API_VERSION  1u
#define MSP_CMD_UID          160u
#define MSP_CMD_MODE_RANGES  34u
#define MSP_CMD_RX_CONFIG    44u
#define MSP_CMD_RSSI_CONFIG  50u
#define MSP_CMD_BATTERY_CONFIG 32u
#define MSP_CMD_CURRENT_METER_CONFIG 40u
#define MSP_CMD_FC_VARIANT   2u
#define MSP_CMD_FC_VERSION   3u
#define MSP_CMD_BOARD_INFO   4u
#define MSP_CMD_LOOP_TIME     73u
#define MSP_CMD_BLACKBOX_CONFIG 80u
#define MSP_CMD_FILTER_CONFIG 92u
#define MSP_CMD_SET_FILTER_CONFIG 93u
#define MSP_CMD_PID_ADVANCED  94u
#define MSP_CMD_SET_PID_ADVANCED 95u
#define MSP_CMD_ADVANCED_CONFIG 90u
#define MSP_CMD_MOTOR_CONFIG 131u
#define MSP_CMD_RAW_GPS 106u
#define MSP_CMD_PITOT 170u
#define MSP_CMD_SIMPLIFIED_TUNING 140u
#define MSP_CMD_RC_DEADBAND 125u
#define MSP_CMD_SENSOR_ALIGNMENT 126u
#define MSP_CMD_BOARD_ALIGNMENT_CONFIG 38u
#define MSP_CMD_SET_BOARD_ALIGNMENT_CONFIG 39u
#define MSP_CMD_MOTOR_TELEMETRY 139u
#define MSP_CMD_RX_MAP       64u
#define MSP_CMD_FEATURE_CONFIG 36u
#define MSP_CMD_SET_SENSOR_CONFIG 97u
#define MSP_CMD_SENSOR_CONFIG 96u
#define MSP_CMD_SET_ACC_TRIM 239u
#define MSP_CMD_ACC_TRIM 240u
#define MSP_CMD_SET_SENSOR_ALIGNMENT 220u
#define MSP_CMD_COMPASS_CONFIG 133u
#define MSP_CMD_SET_COMPASS_CONFIG 224u
#define MSP2_CMD_SENSOR_CONFIG_ACTIVE 0x300Au
#define MSP2_CMD_RP2040_FILTER_STATUS 0x300Bu
/* 0x300C/0x300D became standard MSP2_MCU_INFO/GYRO_SENSOR_ACTIVE in API 1.47.
 * RP2040-private commands use a separate vendor range to avoid collisions. */
#define MSP2_CMD_RP2040_PID_STATUS 0xF00Cu
#define MSP2_CMD_RP2040_PID_APPLY_DIAG 0x3015u
#define MSP2_CMD_RP2040_CONFIG_AUDIT 0xF00Eu
#define MSP2_CMD_RP2040_SET_MOTOR_DIRECTION 0xF00Du
#define MSP2_CMD_MCU_INFO 0x300Cu
#define MSP2_CMD_GYRO_SENSOR_ACTIVE 0x300Du
#define MSP2_CMD_RP2040_SET_PID_TUNING 0x3013u
#define MSP2_CMD_RP2040_SET_ANTI_GRAVITY 0x3014u
#define MSP2_CMD_RP2040_SET_FILTER_CONFIG 0x3016u
#define MSP2_CMD_CLI_COMMAND 0x3012u
#define MSP2_CMD_MOTOR_OUTPUT_REORDERING 0x3001u
#define MSP2_CMD_SEND_DSHOT_COMMAND 0x3003u
#define MSP2_CMD_GET_TEXT 0x3006u
#define MSP2_CMD_COMMON_SERIAL_CONFIG 0x1009u
#define MSP_SENSOR_NOT_AVAILABLE 0xFFu
#define MSP_CMD_BUILD_INFO   5u
#define MSP_CMD_NAME        10u
#define MSP_CMD_STATUS     101u
#define MSP_CMD_STATUS_EX  150u
#define MSP_CMD_BOXNAMES   116u
#define MSP_CMD_BOXIDS     119u
#define MSP_CMD_ATTITUDE   108u
#define MSP_CMD_ALTITUDE   109u
#define MSP_CMD_ATTITUDE_QUATERNION 167u
#define MSP_CMD_RAW_IMU    102u
#define MSP_CMD_RC         105u
#define MSP_CMD_ANALOG     110u
#define MSP_CMD_PID         112u
#define MSP_CMD_PIDNAMES    117u
#define MSP_CMD_RC_TUNING   111u
#define MSP_CMD_MIXER_CONFIG  42u
#define MSP_CMD_MOTOR        104u
#define MSP_CMD_VOLTAGE_METERS 128u
#define MSP_CMD_CURRENT_METERS 129u
#define MSP_CMD_SET_PID     202u
#define MSP_CMD_SET_RC_TUNING 204u
#define MSP_CMD_SET_MOTOR   214u
#define MSP_CMD_SET_PASSTHROUGH 245u
#define MSP_CMD_EEPROM_WRITE 250u
#define MSP_SNAPSHOT_QUEUE_SIZE 4u
/* MSP_STATUS sensor-mask bit positions used by Betaflight App. */
#define MSP_SENSOR_ACC   (1u << 0)
#define MSP_SENSOR_GYRO  (1u << 5)
#define MSP_FLAG_ARMED  0x00000001u
#define MSP_RATE_LIMIT_NONE 1998u /* CONTROL_RATE_CONFIG_RATE_LIMIT_MAX de Betaflight */

/* Betaflight API 1.47: ARMING_DISABLE_FLAGS_COUNT = LOG2(ARMING_DISABLED_ARM_SWITCH) + 1 */
#define MSP_ARMING_DISABLE_FLAGS_COUNT 30u
#define MSP_ARMING_DISABLED_NO_GYRO        (1u << 0)
#define MSP_ARMING_DISABLED_RX_FAILSAFE    (1u << 2)
#define MSP_ARMING_DISABLED_THROTTLE       (1u << 7)
#define MSP_ARMING_DISABLED_ACC_CALIBRATION (1u << 23)
#define MSP_ARMING_DISABLED_DSHOT_TELEM    (1u << 20)
#define MSP_ARMING_DISABLED_MOTOR_PROTOCOL (1u << 24)
#define MSP_ARMING_DISABLED_ARM_SWITCH     (1u << 29)

static msp_parser_t parser;
static volatile bool usb_ready;

static uint8_t tx_frame[MSP_V2_HEADER_SIZE + MSP_MAX_PAYLOAD + 1u];
static msp_snapshot_t snapshot_queue[MSP_SNAPSHOT_QUEUE_SIZE];
static volatile uint32_t snapshot_write_index;
static volatile uint32_t snapshot_read_index;
static msp_snapshot_t latest_snapshot;
static bool latest_snapshot_valid;
static uint8_t pid_update_mailbox[9];
/* MSP_SET_PID legacy LEVEL/MAG entries are not control axes, but Configurator
 * expects MSP_PID readback to preserve the last accepted values. Core 1 owns
 * this shadow state; it is intentionally separate from the Core 0 PID mailbox. */
static uint8_t pid_legacy_aux[6];
static volatile uint32_t pid_update_pending;
/* Last MSP_SET_PID request and Core 0 application result; queried on demand. */
static uint8_t pid_diag_request[9];
static volatile uint8_t pid_diag_stage;
static volatile uint8_t pid_diag_result[3];
static volatile uint8_t pid_diag_readback[9];
static uint8_t rate_update_mailbox[5]; /* rcRate, expo, roll/pitch/yaw superRate */
static volatile uint32_t rate_update_pending;
/* One complete FF/I-term Relax/Anti-Gravity candidate, applied atomically on Core 0. */
static uint8_t tuning_config_mailbox[MSP_TUNING_CONFIG_SIZE];
static volatile uint32_t tuning_config_pending;
static uint8_t filter_config_mailbox[MSP_FILTER_CONFIG_SIZE];
static volatile uint32_t filter_config_pending;
/* Board alignment is volatile until the configuration persistence layer is extended. */
static int16_t board_alignment_shadow[3];
static int16_t board_alignment_mailbox[3];
static volatile uint32_t board_alignment_pending;
static uint16_t motor_test_mailbox[4];
static volatile uint32_t motor_test_pending;
static uint8_t motor_direction_mailbox[3]; /* motor, DShot command 7/8, save */
static volatile uint32_t motor_direction_pending;
static volatile uint32_t dshotprog_status; /* enum msp_dshotprog_status_t */
/* Last Configurator MSP2_SEND_DSHOT_COMMAND payload, retained for CLI diagnosis. */
static uint8_t last_msp_dshot_payload[19];
static uint8_t last_msp_dshot_payload_len;
static volatile bool usb_connected;
static volatile uint32_t core1_heartbeat_us;
/* Minimal Betaflight Configurator CLI transport for the DShot direction wizard. */
static bool usb_cli_mode;
static bool usb_app_cli_mode;
static char usb_cli_line[96];
static uint8_t usb_cli_line_length;
static bool usb_cli_last_was_cr;
static volatile uint32_t passthrough_state;
/* Save state: 0 idle, 1 queued, 2 Core-0 executing, 3 success, 4 failure. */
static volatile uint32_t config_save_state;
static volatile bool core1_flash_safe_ready;
static msp_protocol_version_t passthrough_request_version = MSP_PROTOCOL_V1;

#if FILTER_DIAGNOSTIC_MODE || CONTROL_LOOP_DIAGNOSTIC_MODE || ARM_DSHOT_DIAGNOSTIC_MODE || ARMING_RUNTIME_DIAGNOSTIC || IMU_DIAG_LOOP_ENABLED || IMU_DIAG_AGE_ENABLED || IMU_DIAG_LOAD_ENABLED
#define DIAG_USB_QUEUE_SIZE 8192u
static uint8_t diag_usb_queue[DIAG_USB_QUEUE_SIZE];
static volatile uint32_t diag_usb_write_index;
static volatile uint32_t diag_usb_read_index;
static uint32_t imu_fifo_diag_mailbox[389];
static volatile uint32_t imu_fifo_diag_mailbox_state;

bool msp_usb_diag_publish_imu_fifo(const uint32_t values[389])
{
    if (values == NULL) return false;
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&imu_fifo_diag_mailbox_state, &expected, 2u,
                                     false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        return false;
    }
    memcpy(imu_fifo_diag_mailbox, values, sizeof(imu_fifo_diag_mailbox));
    __atomic_store_n(&imu_fifo_diag_mailbox_state, 1u, __ATOMIC_RELEASE);
    return true;
}

bool msp_usb_diag_write(const char *text)
{
    if (text == NULL) return false;
    const uint32_t length = (uint32_t)strlen(text);
    const uint32_t write_index = __atomic_load_n(&diag_usb_write_index, __ATOMIC_RELAXED);
    const uint32_t read_index = __atomic_load_n(&diag_usb_read_index, __ATOMIC_ACQUIRE);
    if (length > DIAG_USB_QUEUE_SIZE - (uint32_t)(write_index - read_index)) {
        return false;
    }
    for (uint32_t i = 0; i < length; ++i) {
        diag_usb_queue[(write_index + i) % DIAG_USB_QUEUE_SIZE] = (uint8_t)text[i];
    }
    __atomic_store_n(&diag_usb_write_index, write_index + length, __ATOMIC_RELEASE);
    return true;
}

static void consume_imu_fifo_diag_report(void)
{
    uint32_t expected = 1u;
    if (!__atomic_compare_exchange_n(&imu_fifo_diag_mailbox_state, &expected, 2u,
                                     false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        return;
    }

    /* Core 1 has a small dedicated stack; keep report buffers in static RAM. */
    static uint32_t values[389];
    memcpy(values, imu_fifo_diag_mailbox, sizeof(values));
    __atomic_store_n(&imu_fifo_diag_mailbox_state, 0u, __ATOMIC_RELEASE);

    static char report[1024];
    const int length = snprintf(report, sizeof(report),
        "[IMU FIFO DIAG] window_us=%lu calls=%lu max_backlog=%lu max_read=%lu max_age_us=%lu group_dt_us=%lu max_group_dt_us=%lu process_dt_us=%lu max_process_dt_us=%lu seq_gap=%lu max_seq_gap=%lu max_protocol_us=%lu max_control_us=%lu max_safety_output_us=%lu max_housekeeping_us=%lu max_loop_work_us=%lu max_rpm_us=%lu max_estimator_us=%lu max_attitude_us=%lu max_mixer_us=%lu max_cal_us=%lu max_control_residual_us=%lu max_imu_safety_us=%lu max_prearm_us=%lu max_esc_mgmt_us=%lu max_motor_output_us=%lu first_seq=%lu last_seq=%lu max_service_us=%lu max_service_gap_us=%lu max_loop_gap_us=%lu overflows=%lu max_control_dispatch_us=%lu max_fifo_poll_lateness_us=%lu control_count=%lu loop_count=%lu over_500_count=%lu total_service_us=%lu total_protocol_us=%lu total_control_us=%lu total_safety_output_us=%lu total_housekeeping_us=%lu total_loop_work_us=%lu total_motor_output_us=%lu total_esc_management_us=%lu\r\n",
        (unsigned long)values[0], (unsigned long)values[1],
        (unsigned long)values[2], (unsigned long)values[3],
        (unsigned long)values[4], (unsigned long)values[5],
        (unsigned long)values[6], (unsigned long)values[7],
        (unsigned long)values[8], (unsigned long)values[9],
        (unsigned long)values[10], (unsigned long)values[11],
        (unsigned long)values[12], (unsigned long)values[13],
        (unsigned long)values[14], (unsigned long)values[15],
        (unsigned long)values[16], (unsigned long)values[17],
        (unsigned long)values[18], (unsigned long)values[19],
        (unsigned long)values[20], (unsigned long)values[21],
        (unsigned long)values[22], (unsigned long)values[23],
        (unsigned long)values[24], (unsigned long)values[25],
        (unsigned long)values[26], (unsigned long)values[27],
        (unsigned long)values[28], (unsigned long)values[29],
        (unsigned long)values[30], (unsigned long)values[31],
        (unsigned long)values[32], (unsigned long)values[33],
        (unsigned long)values[34], (unsigned long)values[35],
        (unsigned long)values[36], (unsigned long)values[37],
        (unsigned long)values[38], (unsigned long)values[39],
        (unsigned long)values[40], (unsigned long)values[41],
        (unsigned long)values[42], (unsigned long)values[43],
        (unsigned long)values[44]);
    if (length > 0 && (size_t)length < sizeof(report)) {
        (void)msp_usb_diag_write(report);
    }

    /* Format the eight slowest iterations on Core 1, not the control core. */
    for (uint32_t sample = 0u; sample < 8u; ++sample) {
        const uint32_t base = 45u + sample * 43u;
        const uint32_t total_us = values[base];
        if (total_us == 0u) continue;
        static char sample_line[1536];
        const int sample_length = snprintf(sample_line, sizeof(sample_line),
            "[IMU LOOP] rank=%lu total_us=%lu gap_us=%lu fifo_us=%lu protocol_us=%lu control_us=%lu safety_us=%lu housekeeping_us=%lu imu_safety_us=%lu prearm_us=%lu esc_mgmt_us=%lu motor_output_us=%lu rpm_update_us=%lu rpm_apply_us=%lu sdft_push_us=%lu sdft_scan_us=%lu gyro_filter_us=%lu pid_us=%lu rates_us=%lu sdft_bins_us=%lu sdft_interp_us=%lu sdft_other_us=%lu est_input_us=%lu est_correction_us=%lu est_quaternion_us=%lu est_euler_us=%lu dshot_submit_us=%lu motor_output_other_us=%lu flags=0x%02lx dshot_build_us=%lu dshot_rx_drain_us=%lu dshot_sm_setup_us=%lu dshot_tx_put_us=%lu dshot_tx_fifo_level=%lu dshot_rx_words=%lu rpm_rx_drain_us=%lu rpm_rx_levels_us=%lu rpm_rx_decode_us=%lu rpm_rx_words=%lu rpm_rx_frames=%lu rpm_m0_us=%lu rpm_m1_us=%lu rpm_m2_us=%lu rpm_m3_us=%lu\r\n",
            (unsigned long)(sample + 1u), (unsigned long)total_us,
            (unsigned long)values[base + 1u], (unsigned long)values[base + 2u],
            (unsigned long)values[base + 3u], (unsigned long)values[base + 4u],
            (unsigned long)values[base + 5u], (unsigned long)values[base + 6u],
            (unsigned long)values[base + 7u], (unsigned long)values[base + 8u],
            (unsigned long)values[base + 9u], (unsigned long)values[base + 10u],
            (unsigned long)values[base + 11u], (unsigned long)values[base + 12u],
            (unsigned long)values[base + 13u], (unsigned long)values[base + 14u],
            (unsigned long)values[base + 15u], (unsigned long)values[base + 16u],
            (unsigned long)values[base + 17u], (unsigned long)values[base + 18u],
            (unsigned long)values[base + 19u], (unsigned long)values[base + 20u],
            (unsigned long)values[base + 21u], (unsigned long)values[base + 22u],
            (unsigned long)values[base + 23u], (unsigned long)values[base + 24u],
            (unsigned long)values[base + 25u], (unsigned long)values[base + 26u],
            (unsigned long)values[base + 27u],
            (unsigned long)values[base + 28u], (unsigned long)values[base + 29u],
            (unsigned long)values[base + 30u], (unsigned long)values[base + 31u],
            (unsigned long)values[base + 32u], (unsigned long)values[base + 33u],
            (unsigned long)values[base + 34u], (unsigned long)values[base + 35u],
            (unsigned long)values[base + 36u], (unsigned long)values[base + 37u],
            (unsigned long)values[base + 38u],
            (unsigned long)values[base + 39u], (unsigned long)values[base + 40u],
            (unsigned long)values[base + 41u], (unsigned long)values[base + 42u]);
        if (sample_length > 0 && (size_t)sample_length < sizeof(sample_line))
            (void)msp_usb_diag_write(sample_line);
    }
}

static void consume_diag_usb_text(void)
{
    if (!tud_cdc_n_connected(0u)) return;
    uint32_t available = tud_cdc_n_write_available(0u);
    if (available == 0u) return;

    const uint32_t read_index = __atomic_load_n(&diag_usb_read_index, __ATOMIC_RELAXED);
    const uint32_t write_index = __atomic_load_n(&diag_usb_write_index, __ATOMIC_ACQUIRE);
    uint32_t count = write_index - read_index;
    if (count > sizeof(tx_frame)) count = sizeof(tx_frame);
    if (count > available) count = available;
    if (count == 0u) return;

    for (uint32_t i = 0; i < count; ++i) {
        tx_frame[i] = diag_usb_queue[(read_index + i) % DIAG_USB_QUEUE_SIZE];
    }
    const uint32_t sent = tud_cdc_n_write(0u, tx_frame, count);
    if (sent != 0u) {
        __atomic_store_n(&diag_usb_read_index, read_index + sent, __ATOMIC_RELEASE);
        tud_cdc_n_write_flush(0u);
    }
}
#endif

static void send_response(msp_protocol_version_t version,
                          uint16_t command,
                          const uint8_t *payload,
                          uint16_t payload_len,
                          bool error)
{
    uint16_t frame_len;

    if (!tud_cdc_n_connected(0) || payload_len > MSP_MAX_PAYLOAD) return;

    if (version == MSP_PROTOCOL_V1) {
        tx_frame[0] = '$';
        tx_frame[1] = 'M';
        tx_frame[2] = error ? '!' : '>';
        tx_frame[3] = (uint8_t)payload_len;
        tx_frame[4] = (uint8_t)command;
        uint8_t checksum = (uint8_t)(tx_frame[3] ^ tx_frame[4]);
        if (payload_len != 0u && payload != NULL) {
            memcpy(&tx_frame[5], payload, payload_len);
            for (uint16_t i = 0; i < payload_len; ++i) checksum ^= payload[i];
        }
        tx_frame[5u + payload_len] = checksum;
        frame_len = (uint16_t)(6u + payload_len);
    } else {
        tx_frame[0] = '$';
        tx_frame[1] = 'X';
        tx_frame[2] = error ? '!' : '>';
        tx_frame[3] = 0u;
        tx_frame[4] = (uint8_t)command;
        tx_frame[5] = (uint8_t)(command >> 8);
        tx_frame[6] = (uint8_t)payload_len;
        tx_frame[7] = (uint8_t)(payload_len >> 8);
        if (payload_len != 0u && payload != NULL) {
            memcpy(&tx_frame[8], payload, payload_len);
        }
        tx_frame[8u + payload_len] = msp_crc8_dvb_s2(&tx_frame[3], 5u + payload_len);
        frame_len = (uint16_t)(9u + payload_len);
    }

    if (tud_cdc_n_write_available(0) >= frame_len) {
        tud_cdc_n_write(0, tx_frame, frame_len);
        tud_cdc_n_write_flush(0);
    }
}

void msp_usb_publish_snapshot(const msp_snapshot_t *snapshot)
{
    if (snapshot == NULL) return;
    const uint32_t write_index = __atomic_load_n(&snapshot_write_index, __ATOMIC_RELAXED);
    const uint32_t read_index = __atomic_load_n(&snapshot_read_index, __ATOMIC_ACQUIRE);
    if ((uint32_t)(write_index - read_index) >= MSP_SNAPSHOT_QUEUE_SIZE) return;

    snapshot_queue[write_index % MSP_SNAPSHOT_QUEUE_SIZE] = *snapshot;
    __atomic_store_n(&snapshot_write_index, write_index + 1u, __ATOMIC_RELEASE);
}

static bool tuning_config_matches_snapshot(const msp_snapshot_t *snapshot)
{
    if (snapshot == NULL || tuning_config_mailbox[0] != 1u) return false;
    const uint16_t relax_rate = (uint16_t)(tuning_config_mailbox[2] |
        ((uint16_t)tuning_config_mailbox[3] << 8));
    if (snapshot->pid_iterm_relax_mask != tuning_config_mailbox[1] ||
        snapshot->pid_iterm_relax_rate_dhz[0] != relax_rate ||
        snapshot->anti_gravity_enabled != (tuning_config_mailbox[16] != 0u) ||
        snapshot->anti_gravity_throttle_delta !=
            (uint16_t)(tuning_config_mailbox[17] |
            ((uint16_t)tuning_config_mailbox[18] << 8)) ||
        snapshot->anti_gravity_config_boost_milli !=
            (uint16_t)(tuning_config_mailbox[19] |
            ((uint16_t)tuning_config_mailbox[20] << 8)) ||
        snapshot->anti_gravity_decay_ms !=
            (uint16_t)(tuning_config_mailbox[21] |
            ((uint16_t)tuning_config_mailbox[22] << 8))) {
        return false;
    }
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        const uint8_t offset = (uint8_t)(4u + axis * 4u);
        const uint16_t gain = (uint16_t)(tuning_config_mailbox[offset] |
            ((uint16_t)tuning_config_mailbox[offset + 1u] << 8));
        const uint16_t cap = (uint16_t)(tuning_config_mailbox[offset + 2u] |
            ((uint16_t)tuning_config_mailbox[offset + 3u] << 8));
        if (snapshot->pid_ff_gain_milli[axis] != gain ||
            snapshot->pid_ff_limit[axis] != cap) return false;
    }
    return true;
}

static bool filter_config_matches_snapshot(const msp_snapshot_t *snapshot)
{
    if (snapshot == NULL || filter_config_mailbox[0] != 1u) return false;
    const uint16_t expected[6] = {
        (uint16_t)(filter_config_mailbox[1] | ((uint16_t)filter_config_mailbox[2] << 8)),
        (uint16_t)(filter_config_mailbox[3] | ((uint16_t)filter_config_mailbox[4] << 8)),
        (uint16_t)(filter_config_mailbox[5] | ((uint16_t)filter_config_mailbox[6] << 8)),
        (uint16_t)(filter_config_mailbox[7] | ((uint16_t)filter_config_mailbox[8] << 8)),
        (uint16_t)(filter_config_mailbox[9] | ((uint16_t)filter_config_mailbox[10] << 8)),
        (uint16_t)(filter_config_mailbox[11] | ((uint16_t)filter_config_mailbox[12] << 8))
    };
    return snapshot->gyro_lpf1_hz == expected[0] &&
           snapshot->gyro_lpf2_hz == expected[1] &&
           snapshot->dterm_lpf_hz == expected[2] &&
           snapshot->dynamic_notch_q_x100 == expected[3] &&
           snapshot->dynamic_notch_min_hz == expected[4] &&
           snapshot->dynamic_notch_max_hz == expected[5];
}

static void consume_snapshots(void)
{
    uint32_t read_index = __atomic_load_n(&snapshot_read_index, __ATOMIC_RELAXED);
    const uint32_t write_index = __atomic_load_n(&snapshot_write_index, __ATOMIC_ACQUIRE);
    while (read_index != write_index) {
        const msp_snapshot_t *source =
            &snapshot_queue[read_index % MSP_SNAPSHOT_QUEUE_SIZE];
        latest_snapshot = *source;
        latest_snapshot_valid = true;
        if (__atomic_load_n(&tuning_config_pending, __ATOMIC_ACQUIRE) == 4u &&
            tuning_config_matches_snapshot(&latest_snapshot)) {
            __atomic_store_n(&tuning_config_pending, 0u, __ATOMIC_RELEASE);
        }
        if (__atomic_load_n(&filter_config_pending, __ATOMIC_ACQUIRE) == 4u &&
            filter_config_matches_snapshot(&latest_snapshot)) {
            __atomic_store_n(&filter_config_pending, 0u, __ATOMIC_RELEASE);
        }
        ++read_index;
    }
    __atomic_store_n(&snapshot_read_index, read_index, __ATOMIC_RELEASE);
}

/* Traduce los motivos propios de prearm a los bits de Betaflight API 1.47.
 * Solo se informa lo que el firmware realmente evalua; el resto queda en cero. */
static uint32_t arming_disable_flags(const msp_snapshot_t *s)
{
    if (s == NULL || s->armed) return 0u;

    const uint32_t b = s->arming_block_flags;
    uint32_t flags = 0u;
    if ((b & PREARM_FLAG_IMU) != 0u)         flags |= MSP_ARMING_DISABLED_NO_GYRO;
    if ((b & PREARM_FLAG_NO_RC) != 0u)       flags |= MSP_ARMING_DISABLED_RX_FAILSAFE;
    if ((b & PREARM_FLAG_THROTTLE) != 0u)    flags |= MSP_ARMING_DISABLED_THROTTLE;
    if ((b & PREARM_FLAG_CAL) != 0u)         flags |= MSP_ARMING_DISABLED_ACC_CALIBRATION;
    if ((b & PREARM_FLAG_ESC_SILENT) != 0u)  flags |= MSP_ARMING_DISABLED_DSHOT_TELEM;
    if ((b & PREARM_FLAG_DSHOT) != 0u)       flags |= MSP_ARMING_DISABLED_MOTOR_PROTOCOL;
    if ((b & PREARM_FLAG_SWITCH_HIGH) != 0u) flags |= MSP_ARMING_DISABLED_ARM_SWITCH;
    return flags;
}

static uint16_t crsf_to_pwm(uint16_t value)
{
    if (value < 172u) value = 172u;
    if (value > 1811u) value = 1811u;
    return (uint16_t)(1000u + ((uint32_t)(value - 172u) * 1000u) / 1639u);
}

/* Parse the small, deliberately restricted subset of Betaflight's
 * MSP2_CLI_COMMAND used by the Motors tab direction wizard:
 *     dshotprog <motor-index> <1..5>   (diagnostic beeper)
 *     dshotprog <motor-index> <7|8> [12] (persistent direction)
 *     dshotprog <motor-index> <20|21>  (temporary Normal/Reversed)
 * This is not a general-purpose CLI implementation. */
static bool parse_dshotprog_direction(const uint8_t *payload, uint16_t payload_len,
                                      uint8_t *motor, uint8_t *direction, bool *save)
{
    char command[96];
    if (payload == NULL || payload_len == 0u || payload_len >= sizeof(command) ||
        motor == NULL || direction == NULL || save == NULL) return false;
    memcpy(command, payload, payload_len);
    command[payload_len] = '\0';

    char *p = command;
    while (*p == ' ' || *p == '\t') ++p;
    static const char prefix[] = "dshotprog";
    if (strncmp(p, prefix, sizeof(prefix) - 1u) != 0 ||
        (p[sizeof(prefix) - 1u] != ' ' && p[sizeof(prefix) - 1u] != '\t')) return false;
    p += sizeof(prefix) - 1u;

    unsigned long values[3] = {0u, 0u, 0u};
    unsigned count = 0u;
    while (*p != '\0') {
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\0') break;
        if (count >= 3u || *p < '0' || *p > '9') return false;
        unsigned long value = 0u;
        do {
            value = value * 10u + (unsigned long)(*p - '0');
            if (value > 255u) return false;
            ++p;
        } while (*p >= '0' && *p <= '9');
        if (*p != '\0' && *p != ' ' && *p != '\t') return false;
        values[count++] = value;
    }

    if ((count != 2u && count != 3u) ||
        !(values[0] < 4u || values[0] == 255u) ||
        !((values[1] >= 1u && values[1] <= 5u) ||
          values[1] == 7u || values[1] == 8u ||
          values[1] == 20u || values[1] == 21u) ||
        (count == 3u &&
         ((values[1] != 7u && values[1] != 8u) || values[2] != 12u))) return false;

    *motor = (uint8_t)values[0];
    *direction = (uint8_t)values[1];
    *save = (count == 3u);
    return true;
}

static bool queue_motor_direction(uint8_t motor, uint8_t direction, bool save);

static void usb_cli_write(const char *text)
{
    if (text == NULL || !tud_cdc_n_connected(0u)) return;
    const uint32_t length = (uint32_t)strlen(text);
    if (length == 0u || tud_cdc_n_write_available(0u) < length) return;
    tud_cdc_n_write(0u, text, length);
    tud_cdc_n_write_flush(0u);
}

static void usb_cli_prompt(void)
{
    usb_cli_write("# ");
}

/* Betaflight App CLI transport is a raw CDC envelope, not MSP2 command
 * 0x3012: STX, ASCII command + LF, ETX. Its reply is STX, text + LF, ETX. */
static void usb_app_cli_send_reply(const char *text)
{
    if (text == NULL || !tud_cdc_n_connected(0u)) return;
    const uint32_t length = (uint32_t)strlen(text);
    uint8_t frame[162];
    if (length > sizeof(frame) - 2u ||
        tud_cdc_n_write_available(0u) < length + 2u) return;
    frame[0] = 0x02u;
    memcpy(&frame[1], text, length);
    frame[length + 1u] = 0x03u;
    tud_cdc_n_write(0u, frame, length + 2u);
    tud_cdc_n_write_flush(0u);
}

static void usb_app_cli_execute_line(void)
{
    char output[160];
    usb_cli_line[usb_cli_line_length] = '\0';

    if (strcmp(usb_cli_line, "peripherals") == 0) {
        uint16_t used = (uint16_t)snprintf(output, sizeof(output),
            "serial VCP: msp_1*\r\n"
            "serial " CRSF_PORT_NAME ": rx*\r\n");
        if (latest_snapshot_valid && latest_snapshot.imu_detected &&
            used < sizeof(output)) {
            const char *imu_name = "MPU6500";
            if (latest_snapshot.imu_who_am_i == 0x71u ||
                latest_snapshot.imu_who_am_i == 0x73u) {
                imu_name = "MPU9250";
            }
            const int n = snprintf(&output[used], sizeof(output) - used,
                "gyro 0: %s* on SPI0\r\n"
                "acc: %s* on SPI0\r\n", imu_name, imu_name);
            if (n < 0 || (size_t)n >= sizeof(output) - used) {
                usb_app_cli_send_reply("###ERROR IN cli: peripheral inventory overflow###\r\n");
                return;
            }
            used = (uint16_t)(used + (uint16_t)n);
        }
        if (used < sizeof(output)) usb_app_cli_send_reply(output);
        else usb_app_cli_send_reply("###ERROR IN cli: peripheral inventory overflow###\r\n");
    } else if (strcmp(usb_cli_line, "get rx_uart") == 0) {
        snprintf(output, sizeof(output), "rx_uart = %s\r\n", CRSF_PORT_NAME);
        usb_app_cli_send_reply(output);
    } else if (strcmp(usb_cli_line, "set rx_uart = UART0") == 0) {
        /* The receiver is physically wired to UART0. Accept the idempotent
         * value so the App can save its current selection; never reroute it. */
        usb_app_cli_send_reply("rx_uart = UART0\\r\\n");
    } else if (strncmp(usb_cli_line, "set rx_uart =", 13u) == 0) {
        usb_app_cli_send_reply("###ERROR IN cli: rx_uart is fixed to UART0###\\r\\n");
    } else if (strcmp(usb_cli_line, "sensor_hardware") == 0) {
        usb_app_cli_send_reply(
            "gyro: MPU6500, MPU9250\r\n"
            "acc: MPU6500, MPU9250\r\n"
            "baro: NONE\r\nmag: NONE\r\n"
            "rangefinder: NONE\r\nopticalflow: NONE\r\npitot: NONE\r\n");
    } else {
        usb_app_cli_send_reply("###ERROR IN cli: UNKNOWN COMMAND###\r\n");
    }

    usb_cli_line_length = 0u;
}

static void usb_cli_execute_line(void)
{
    uint8_t motor = 0u, command = 0u;
    bool save = false;
    usb_cli_line[usb_cli_line_length] = '\0';

    if (usb_cli_line_length == 0u) {
        usb_cli_prompt();
        return;
    }
    if (strcmp(usb_cli_line, "exit") == 0) {
        usb_cli_mode = false;
        usb_cli_line_length = 0u;
        usb_cli_write("Leaving CLI\r\n");
        return;
    }
    if (strcmp(usb_cli_line, "sensor_hardware") == 0) {
        usb_cli_write("gyro: MPU6500, MPU9250\r\nacc: MPU6500, MPU9250\r\nbaro: NONE\r\nmag: NONE\r\nrangefinder: NONE\r\nopticalflow: NONE\r\npitot: NONE\r\n");
    } else if (strcmp(usb_cli_line, "help") == 0) {
        usb_cli_write("Supported commands: help, get rx_uart, sensor_hardware, dshotstatus, dshotprog <motor 0..3|255> <beep 1..5|stored direction 7|8 [12]|temporary direction 20|21>, exit\r\n");
    } else if (strcmp(usb_cli_line, "get rx_uart") == 0) {
        /* API 1.49 Ports overview reads feature-to-port assignments via CLI.
         * This firmware has a fixed CRSF input on UART0; do not synthesize a
         * legacy RX_SERIAL function mask in COMMON_SERIAL_CONFIG. */
        usb_cli_write("rx_uart = " CRSF_PORT_NAME "\r\n");
    } else if (strcmp(usb_cli_line, "dshotstatus") == 0) {
        char output[128];
        const uint32_t status = __atomic_load_n(&dshotprog_status, __ATOMIC_ACQUIRE);
        const char *name = "idle";
        switch (status) {
            case MSP_DSHOTPROG_QUEUED: name = "queued"; break;
            case MSP_DSHOTPROG_RUNNING: name = "running"; break;
            case MSP_DSHOTPROG_COMPLETE: name = "complete"; break;
            case MSP_DSHOTPROG_FAILED: name = "failed"; break;
            case MSP_DSHOTPROG_REJECTED: name = "rejected"; break;
            default: break;
        }
        snprintf(output, sizeof(output), "DShot programming status: %s (%lu)\r\n",
                 name, (unsigned long)status);
        usb_cli_write(output);
        if (last_msp_dshot_payload_len >= 3u) {
            char payload_line[128];
            uint8_t used = (uint8_t)snprintf(payload_line, sizeof(payload_line),
                "Last Configurator DShot MSP2: type=%u motor=%u count=%u commands=",
                last_msp_dshot_payload[0], last_msp_dshot_payload[1],
                last_msp_dshot_payload[2]);
            for (uint8_t i = 0u; i < last_msp_dshot_payload[2] &&
                                  i < (uint8_t)(last_msp_dshot_payload_len - 3u) &&
                                  used < sizeof(payload_line) - 6u; ++i) {
                used = (uint8_t)(used + (uint8_t)snprintf(&payload_line[used],
                    sizeof(payload_line) - used, "%s%u", i == 0u ? "" : ",",
                    last_msp_dshot_payload[3u + i]));
            }
            if (used < sizeof(payload_line) - 3u) {
                payload_line[used++] = '\r';
                payload_line[used++] = '\n';
                payload_line[used] = '\0';
                usb_cli_write(payload_line);
            }
        } else {
            usb_cli_write("No Configurator DShot MSP2 request captured.\r\n");
        }
    } else if (parse_dshotprog_direction((const uint8_t *)usb_cli_line,
                                         usb_cli_line_length,
                                         &motor, &command, &save)) {
        if (queue_motor_direction(motor, command, save)) {
            usb_cli_write("DShot command queued. Run dshotstatus to check execution.\r\n");
        } else {
            usb_cli_write("REFUSED: check disarmed state, DShot and pending requests; run dshotstatus\r\n");
        }
    } else {
        usb_cli_write("ERROR: unsupported command. Type 'help'.\r\n");
    }

    usb_cli_line_length = 0u;
    usb_cli_prompt();
}

static void usb_cli_feed_byte(uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (byte == '\n' && usb_cli_last_was_cr) {
            usb_cli_last_was_cr = false;
            return;
        }
        usb_cli_last_was_cr = (byte == '\r');
        usb_cli_execute_line();
        return;
    }
    usb_cli_last_was_cr = false;
    if (byte == 8u || byte == 127u) {
        if (usb_cli_line_length != 0u) --usb_cli_line_length;
        return;
    }
    if (byte < 0x20u || byte > 0x7Eu) return;
    if (usb_cli_line_length >= sizeof(usb_cli_line) - 1u) {
        usb_cli_line_length = 0u;
        usb_cli_write("\r\nERROR: command too long\r\n");
        usb_cli_prompt();
        return;
    }
    usb_cli_line[usb_cli_line_length++] = (char)byte;
}

static void send_cli_command_text(const char *output, uint8_t flags)
{
    const uint16_t length = (uint16_t)strlen(output);
    uint8_t response[3u + 160u];
    response[0] = (uint8_t)length;
    response[1] = (uint8_t)(length >> 8);
    response[2] = flags;
    if (length != 0u) memcpy(&response[3], output, length);
    send_response(MSP_PROTOCOL_V2, MSP2_CMD_CLI_COMMAND,
                  response, (uint16_t)(3u + length), false);
}

static bool queue_motor_direction(uint8_t motor, uint8_t direction, bool save)
{
    uint32_t expected = 0u;
    if (!latest_snapshot_valid || latest_snapshot.armed || !latest_snapshot.dshot_ok ||
        !((direction >= 1u && direction <= 5u) || direction == 7u || direction == 8u ||
          direction == 20u || direction == 21u) ||
        (save && direction != 7u && direction != 8u) ||
        (latest_snapshot.rc_connected &&
         (latest_snapshot.rc_channels[RC_CHANNEL_ARM] > PREARM_ARM_SWITCH_MIN ||
          latest_snapshot.rc_channels[RC_CHANNEL_THROTTLE] >= PREARM_THROTTLE_MAX)) ||
        !__atomic_compare_exchange_n(&motor_direction_pending, &expected, 2u, false,
                                     __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        __atomic_store_n(&dshotprog_status, MSP_DSHOTPROG_REJECTED, __ATOMIC_RELEASE);
        return false;
    }
    motor_direction_mailbox[0] = motor;
    motor_direction_mailbox[1] = direction;
    motor_direction_mailbox[2] = save ? 1u : 0u;
    __atomic_store_n(&dshotprog_status, MSP_DSHOTPROG_QUEUED, __ATOMIC_RELEASE);
    __atomic_store_n(&motor_direction_pending, 1u, __ATOMIC_RELEASE);
    return true;
}

static void on_msp_request(void *context,
                           msp_protocol_version_t version,
                           uint16_t command,
                           const uint8_t *payload,
                           uint16_t payload_len)
{
    (void)context;

    static const uint8_t api_version[3] = { 0u, 1u, 49u };
    /* La webapp oficial solo habilita la interfaz completa para el identificador BTFL.
     * Esto declara compatibilidad MSP/UI; no implica implementar todo Betaflight. */
    static const uint8_t fc_variant[4] = { 'B', 'T', 'F', 'L' };
    /* Betaflight App gates its MSP CLI transport at 4.5.4. This is the
     * minimum UI/CLI compatibility floor, not a claim of full BF feature parity. */
    static const uint8_t fc_version[3] = { 4u, 5u, 4u };
    static const uint8_t name[] = "RP2040-FC";

    switch (command) {
        case MSP_CMD_EEPROM_WRITE: {
            if (payload_len != 0u || !msp_usb_request_config_save()) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Core 1 waits for Core 0 to save and verify the Flash record. */
            const bool saved = msp_usb_wait_config_save();
            send_response(version, command, NULL, 0u, !saved);
            break;
        }
        case MSP_CMD_UID: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * MSP_UID is a 12-byte identifier (three little-endian U32 words).
             * RP2040 has no silicon UID; the Pico SDK exposes the 64-bit unique
             * ID of the boot flash. Preserve those 8 bytes and derive a stable
             * 32-bit extension so Configurator clients expecting all 12 bytes
             * receive a complete identifier.
             */
            pico_unique_board_id_t board_id;
            uint8_t uid[12];
            pico_get_unique_board_id(&board_id);
            memcpy(uid, board_id.id, PICO_UNIQUE_BOARD_ID_SIZE_BYTES);

            uint32_t hash = 2166136261u; /* FNV-1a over the 64-bit flash ID. */
            for (uint8_t i = 0u; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; ++i) {
                hash ^= board_id.id[i];
                hash *= 16777619u;
            }
            uid[8] = (uint8_t)hash;
            uid[9] = (uint8_t)(hash >> 8);
            uid[10] = (uint8_t)(hash >> 16);
            uid[11] = (uint8_t)(hash >> 24);
            send_response(version, command, uid, sizeof(uid), false);
            break;
        }
        case MSP_CMD_API_VERSION:
            send_response(version, command, api_version, sizeof(api_version), false);
            break;
        case MSP_CMD_FC_VARIANT:
            send_response(version, command, fc_variant, sizeof(fc_variant), false);
            break;
        case MSP_CMD_FC_VERSION:
            send_response(version, command, fc_version, sizeof(fc_version), false);
            break;
        case MSP_CMD_LOOP_TIME: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Exact nominal control-loop period, in microseconds. */
            const uint16_t loop_time_us = TARGET_LOOP_US;
            const uint8_t loop_time[2] = {
                (uint8_t)loop_time_us, (uint8_t)(loop_time_us >> 8)
            };
            send_response(version, command, loop_time, sizeof(loop_time), false);
            break;
        }
        case MSP_CMD_BLACKBOX_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* API 1.46 layout: unsupported, no device/rate/sample/field mask. */
            static const uint8_t blackbox_config[11] = {0};
            send_response(version, command, blackbox_config,
                          sizeof(blackbox_config), false);
            break;
        }
        case MSP_CMD_NAME:
            send_response(version, command, name, sizeof(name) - 1u, false);
            break;
        case MSP_CMD_BUILD_INFO: {
            uint8_t build_info[26];
            memcpy(&build_info[0], __DATE__, 11u);
            memcpy(&build_info[11], __TIME__, 8u);
            memcpy(&build_info[19], "local00", 7u);
            send_response(version, command, build_info, sizeof(build_info), false);
            break;
        }
        case MSP_CMD_BOARD_INFO: {
            /* Static board identity is available before the first Core 0 snapshot. */
            uint8_t info[80] = {0};
            uint16_t offset = 0u;
            /*
             * API 1.49 BOARD_INFO problem bits are configuration state:
             * bit 0 = accelerometer needs calibration; bit 1 = motor protocol
             * disabled. This MPU calibration record includes both gyro bias and accelerometer bias /
             * gravity reference. Report the actual validated calibration state;
             * DShot runtime health is not a BOARD_INFO configuration problem.
             */
            uint32_t problems = latest_snapshot_valid &&
                !latest_snapshot.calibration_valid ? 1u : 0u;

            memcpy(&info[offset], "RPFC", 4u);
            offset += 4u;
            info[offset++] = 0u; /* Hardware revision, U16. */
            info[offset++] = 0u;
            info[offset++] = 0u; /* Board type: FC. */
            info[offset++] = 1u; /* Target capability: USB VCP. */

            info[offset++] = 9u;
            memcpy(&info[offset], "RP2040-FC", 9u);
            offset += 9u;
            info[offset++] = 9u;
            memcpy(&info[offset], "RP2040 FC", 9u);
            offset += 9u;
            info[offset++] = 3u;
            memcpy(&info[offset], "DIY", 3u);
            offset += 3u;

            offset += 32u; /* No board signature provisioned. */
            info[offset++] = 254u; /* MCU type supplied by name. */
            info[offset++] = 0u;   /* Configuration state. */
            info[offset++] = (uint8_t)MPU_SAMPLE_HZ;
            info[offset++] = (uint8_t)(MPU_SAMPLE_HZ >> 8);

            info[offset++] = (uint8_t)problems;
            info[offset++] = (uint8_t)(problems >> 8);
            info[offset++] = (uint8_t)(problems >> 16);
            info[offset++] = (uint8_t)(problems >> 24);
            info[offset++] = latest_snapshot_valid && latest_snapshot.imu_detected ? 1u : 0u; /* SPI devices; unknown before first snapshot. */
            info[offset++] = 0u; /* I2C devices. */

            send_response(version, command, info, offset, false);
            break;
        }
        case MSP_CMD_BOXNAMES: {
            if (payload_len > 1u || (payload_len == 1u && payload[0] != 0u)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            static const uint8_t box_names[] = "ARM;";
            send_response(version, command, box_names, sizeof(box_names) - 1u, false);
            break;
        }
        case MSP_CMD_BOXIDS: {
            if (payload_len > 1u || (payload_len == 1u && payload[0] != 0u)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            static const uint8_t box_ids[] = { 0u }; /* Betaflight permanent ID: ARM */
            send_response(version, command, box_ids, sizeof(box_ids), false);
            break;
        }
        case MSP_CMD_MODE_RANGES: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* ARM is on AUX1 (RC channel 5). Betaflight steps are 25 us
             * from 900 us: [36,48] represents 1800..2100 us. */
            uint16_t arm_pwm = crsf_to_pwm(PREARM_ARM_SWITCH_MIN);
            uint16_t arm_step = arm_pwm > 900u ? (uint16_t)((arm_pwm - 900u) / 25u) : 0u;
            if (arm_step > 48u) arm_step = 48u;
            const uint8_t mode_ranges[4] = { 0u, 0u, (uint8_t)arm_step, 48u };
            send_response(version, command, mode_ranges, sizeof(mode_ranges), false);
            break;
        }
        case MSP_CMD_RX_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /*
             * Betaflight MSP API 1.47 RX_CONFIG (39 bytes).
             * Provider 9 = SERIALRX_CRSF. mincheck is derived from the real
             * PREARM_THROTTLE_MAX after CRSF-to-PWM conversion. The 1000..2000
             * input range matches crsf_to_pwm(); maxcheck is compatibility-only
             * because this firmware does not implement Betaflight stick gestures.
             * The receiver is fixed/read-only, with no SPI, RC smoothing or ELRS UID.
             */
            uint8_t rx_config[39] = {
                9u,                         /* serialrx_provider: CRSF */
                0x6Cu, 0x07u,               /* maxcheck: 1900 (compatibility only; no stick gestures) */
                0xDCu, 0x05u,               /* midrc: 1500 */
                0u, 0u,                     /* mincheck: derived below from PREARM_THROTTLE_MAX */
                0u,                         /* spektrum_sat_bind */
                0xE8u, 0x03u,               /* rx_min_usec: 1000 */
                0xD0u, 0x07u,               /* rx_max_usec: 2000 */
                0u, 0u,                     /* deprecated RC interpolation */
                0xE8u, 0x03u,               /* airmode threshold: 1000 */
                0u,                         /* rx_spi_protocol */
                0u, 0u, 0u, 0u,             /* rx_spi_id */
                0u,                         /* rx_spi_rf_channel_count */
                0u,                         /* fpvCamAngleDegrees */
                0u,                         /* deprecated rcSmoothingChannels */
                0u, 0u, 0u, 0u, 0u,         /* API 1.47 throttle smoothing fields and derivative type */
                0u,                         /* USB CDC HID type */
                0u,                         /* rc_smoothing_auto_factor_rpy */
                0u,                         /* rc_smoothing_mode */
                0u, 0u, 0u, 0u, 0u, 0u,    /* ExpressLRS UID absent */
                0u                          /* ExpressLRS model ID absent */
            };
            const uint16_t mincheck = crsf_to_pwm(PREARM_THROTTLE_MAX);
            rx_config[5] = (uint8_t)mincheck;
            rx_config[6] = (uint8_t)(mincheck >> 8);
            send_response(version, command, rx_config, sizeof(rx_config), false);
            break;
        }
        case MSP_CMD_RSSI_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* RSSI comes from CRSF LINK_STATISTICS, not from an AUX channel. */
            static const uint8_t rssi_config[1] = { 0u };
            send_response(version, command, rssi_config, sizeof(rssi_config), false);
            break;
        }
        case MSP_CMD_BATTERY_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /*
             * Betaflight 4.5.2 / MSP API 1.46 BATTERY_CONFIG (13 bytes).
             * Values are the actual config/config.h thresholds. Warning and
             * capacity are zero because this firmware has no warning threshold
             * or nominal-capacity setting. Voltage source 1 = ADC; current
             * source 0 = NONE (the current ADC is disabled).
             */
            static const uint8_t battery_config[13] = {
                (uint8_t)((BATTERY_CELL_MIN_MV + 50u) / 100u),
                (uint8_t)((BATTERY_CELL_MAX_MV + 50u) / 100u),
                0u,                         /* warning cell voltage: not configured */
                0u, 0u,                     /* nominal capacity: not configured */
                1u,                         /* voltage meter source: ADC */
                0u,                         /* current meter source: NONE */
                (uint8_t)BATTERY_CELL_MIN_MV,
                (uint8_t)(BATTERY_CELL_MIN_MV >> 8),
                (uint8_t)BATTERY_CELL_MAX_MV,
                (uint8_t)(BATTERY_CELL_MAX_MV >> 8),
                0u, 0u                     /* warning cell voltage U16: not configured */
            };
            send_response(version, command, battery_config,
                          sizeof(battery_config), false);
            break;
        }
        case MSP_CMD_CURRENT_METER_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* No current meter is configured: BATTERY_CURRENT_SENSOR_ENABLED=0. */
            static const uint8_t current_meter_config[1] = { 0u };
            send_response(version, command, current_meter_config,
                          sizeof(current_meter_config), false);
            break;
        }
        case MSP_CMD_RX_MAP: {
            static const uint8_t rx_map[8] = { 0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u };
            send_response(version, command, rx_map, sizeof(rx_map), false);
            break;
        }
        case MSP_CMD_PID_ADVANCED: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight 4.5.2 / API 1.46 PID_ADVANCED: 61 bytes.
             * Offsets verificados contra el orden de sbufWrite* de Betaflight:
             * anti_gravity_gain=21, iterm_relax=27, iterm_relax_type=28,
             * F roll/pitch/yaw=32/34/36, iterm_relax_cutoff=46.
             * FF se expresa en milésimas propias (0.25 -> 250), no equivale
             * al algoritmo Betaflight. Anti-Gravity expone el boost propio
             * como valor informativo; no implica equivalencia algorítmica.
             * El umbral I-term Relax propio está en rad/s, no Hz: cutoff=0.
             */
            uint8_t pid_advanced[61] = {0};
            if (latest_snapshot_valid) {
                if (latest_snapshot.anti_gravity_enabled) {
                    const uint16_t boost = latest_snapshot.anti_gravity_config_boost_milli;
                    pid_advanced[21] = (uint8_t)boost;
                    pid_advanced[22] = (uint8_t)(boost >> 8);
                }

                const uint8_t relax_mask = latest_snapshot.pid_iterm_relax_mask & 0x07u;
                if (relax_mask == 0x07u) {
                    pid_advanced[27] = 2u; /* ITERM_RELAX_RPY */
                } else if ((relax_mask & 0x03u) == 0x03u) {
                    pid_advanced[27] = 1u; /* ITERM_RELAX_RP */
                }
                if (pid_advanced[27] != 0u) {
                    pid_advanced[28] = 1u; /* ITERM_RELAX_SETPOINT */
                }

                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    const uint16_t ff = latest_snapshot.pid_ff_gain_milli[axis];
                    const uint8_t offset = (uint8_t)(32u + axis * 2u);
                    pid_advanced[offset] = (uint8_t)ff;
                    pid_advanced[offset + 1u] = (uint8_t)(ff >> 8);
                }
            }
            send_response(version, command, pid_advanced,
                          sizeof(pid_advanced), false);
            break;
        }
        case MSP_CMD_ADVANCED_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight 4.5.2 / API 1.46 ADVANCED_CONFIG: 20 bytes.
             * MPU sample 8 kHz / control loop 2 kHz => PID process denom 4.
             * PWM legacy rate is unused by DShot. Protocol 6 = DShot300.
             * digitalIdleOffsetValue is the 5.50% equivalent of DShot 158.
             * The MPU6500 uses its native 2000 dps range (gyro_high_fsr=0); calibration duration is reported in centiseconds.
             */
            const uint16_t idle_offset = (uint16_t)(
                (((DSHOT_MIN_THROTTLE - 48u) * 10000u) +
                 ((DSHOT_MAX_THROTTLE - 48u) / 2u)) /
                (DSHOT_MAX_THROTTLE - 48u));
            const uint16_t calibration_cs = (uint16_t)(
                (GYRO_CALIBRATION_LOOP_SAMPLES * 100u) / LOOP_FREQ_HZ);
            uint8_t advanced_config[20] = {
                1u, /* gyro_sync_denom: fixed to 1 in API 1.43+ */
                (uint8_t)(MPU_SAMPLE_HZ / LOOP_FREQ_HZ),
                0u, /* use_unsynced_pwm */
                6u, /* PWM_TYPE_DSHOT300 */
                0u, 0u, /* motor_pwm_rate: not used by DShot */
                (uint8_t)idle_offset, (uint8_t)(idle_offset >> 8),
                0u, /* deprecated gyro_use_32khz */
                0u, /* motor_pwm_inversion */
                0u, /* gyro_to_use: deprecated */
                0u, /* gyro_high_fsr: MPU6500 native 2000 dps */
                0u, /* no equivalent movement-calibration threshold */
                (uint8_t)calibration_cs, (uint8_t)(calibration_cs >> 8),
                0u, 0u, /* gyro_offset_yaw */
                0u, /* checkOverflow */
                0u, /* debug_mode */
                0u  /* debug count */
            };
            send_response(version, command, advanced_config,
                          sizeof(advanced_config), false);
            break;
        }
        case MSP_CMD_MOTOR_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight API 1.49 MOTOR_CONFIG: 12 bytes.
             * The first three values are the legacy PWM compatibility range;
             * the final U16 is motor KV (unknown on this generic RP2040 target).
             */
            const uint8_t motor_config[12] = {
                0u, 0u,       /* API 1.49: legacy minthrottle field is reserved/zero */
                0xD0u, 0x07u, /* maxthrottle 2000 */
                0xE8u, 0x03u, /* mincommand 1000 */
                4u,
                (uint8_t)DSHOT_MOTOR_POLE_COUNT,
                (uint8_t)(DSHOT_BIDIRECTIONAL ? 1u : 0u),
                0u, /* no ESC sensor */
                0u, 0u /* motor KV unavailable */
            };
            send_response(version, command, motor_config,
                          sizeof(motor_config), false);
            break;
        }
        case MSP_CMD_RAW_GPS: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* No GPS is fitted. API 1.49 extends the legacy reply to 23 bytes:
             * PDOP, HDOP, VDOP and satellites-in-view are all unavailable/zero. */
            const uint8_t raw_gps[23] = {0};
            send_response(version, command, raw_gps, sizeof(raw_gps), false);
            break;
        }
        case MSP_CMD_PITOT: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* API 1.49 MSP_PITOT: airspeed and differential pressure as U32. */
            const uint8_t pitot[8] = {0};
            send_response(version, command, pitot, sizeof(pitot), false);
            break;
        }
        case MSP_CMD_SIMPLIFIED_TUNING: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight 4.5.2 / API 1.46 SIMPLIFIED_TUNING: 53 bytes.
             * All slider modes are disabled; the multiplier fields are
             * neutral (100). Filter cutoffs mirror the fixed active chain.
             */
            uint8_t simplified_tuning[53] = {
                0u, 100u, 100u, 100u, 100u, 100u, 0u, 100u, 100u,
                0u, 0u, 0u, 0u, /* PID reserved U32 */
                0u, 0u, 0u, 0u, /* PID reserved U32 */
                0u, 100u, /* D-term slider disabled, multiplier neutral */
                (uint8_t)PID_D_FILTER_CUTOFF_HZ,
                (uint8_t)((uint16_t)PID_D_FILTER_CUTOFF_HZ >> 8),
                0u, 0u, /* D-term LPF2 */
                0u, 0u, 0u, 0u, /* D-term dynamic LPF */
                0u, 0u, 0u, 0u, /* D-term reserved U32 */
                0u, 0u, 0u, 0u, /* D-term reserved U32 */
                0u, 100u, /* Gyro slider disabled, multiplier neutral */
                (uint8_t)GYRO_PT1_CUTOFF_HZ,
                (uint8_t)((uint16_t)GYRO_PT1_CUTOFF_HZ >> 8),
                (uint8_t)GYRO_LPF2_CUTOFF_HZ,
                (uint8_t)((uint16_t)GYRO_LPF2_CUTOFF_HZ >> 8),
                0u, 0u, 0u, 0u, /* Gyro dynamic LPF */
                0u, 0u, 0u, 0u, /* Gyro reserved U32 */
                0u, 0u, 0u, 0u  /* Gyro reserved U32 */
            };
            send_response(version, command, simplified_tuning,
                          sizeof(simplified_tuning), false);
            break;
        }
        case MSP_CMD_FILTER_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight 4.5.2 / MSP API 1.46 FILTER_CONFIG (49 bytes).
             * Values mirror the implemented signal path:
             * RPM harmonics (when bidirectional DShot is enabled), SDFT dynamic
             * notch, optional static notch, gyro PT1 + biquad LPF, and D-term PT2.
             * The SDFT notch is not Betaflight's algorithm; these legacy fields
             * expose its configured band/Q/count only. Live per-axis frequency
             * and activation are provided by MSP2 0x300B.
             */
            uint8_t filter_config[49] = {0};
            if (latest_snapshot_valid) {
                filter_config[0] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                filter_config[1] = (uint8_t)latest_snapshot.dterm_lpf_hz;
                filter_config[2] = (uint8_t)(latest_snapshot.dterm_lpf_hz >> 8);
                filter_config[17] = 2u;
                filter_config[18] = 3u;
                filter_config[20] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                filter_config[21] = (uint8_t)(latest_snapshot.gyro_lpf1_hz >> 8);
                filter_config[22] = (uint8_t)latest_snapshot.gyro_lpf2_hz;
                filter_config[23] = (uint8_t)(latest_snapshot.gyro_lpf2_hz >> 8);
                filter_config[24] = 0u;
                filter_config[25] = 1u;
#if DYNAMIC_NOTCH_ENABLED
                filter_config[39] = (uint8_t)latest_snapshot.dynamic_notch_q_x100;
                filter_config[40] = (uint8_t)(latest_snapshot.dynamic_notch_q_x100 >> 8);
                filter_config[41] = (uint8_t)latest_snapshot.dynamic_notch_min_hz;
                filter_config[42] = (uint8_t)(latest_snapshot.dynamic_notch_min_hz >> 8);
                filter_config[45] = (uint8_t)latest_snapshot.dynamic_notch_max_hz;
                filter_config[46] = (uint8_t)(latest_snapshot.dynamic_notch_max_hz >> 8);
                filter_config[48] = 1u;
#endif
            }
#if DSHOT_BIDIRECTIONAL
            filter_config[43] = RPM_FILTER_HARMONICS;
            filter_config[44] = (uint8_t)RPM_FILTER_MIN_HZ;
#endif
            send_response(version, command, filter_config,
                          sizeof(filter_config), false);
            break;
        }
        case MSP_CMD_RC_DEADBAND: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* No stick/yaw deadband, 3D throttle deadband or position-hold deadband
             * is configured or applied by this firmware. API 1.46 payload is
             * deadband U8, yaw_deadband U8, poshold_deadband U8, 3D throttle U16.
             */
            static const uint8_t rc_deadband[5] = {0u, 0u, 0u, 0u, 0u};
            send_response(version, command, rc_deadband, sizeof(rc_deadband), false);
            break;
        }
        case MSP_CMD_SENSOR_ALIGNMENT: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * MPU transforms sensor axes as X'=-Y, Y'=-X, Z'=-Z.
             * This is exactly Betaflight CW270_DEG_FLIP (enum value 8).
             * Gyro and accelerometer share the transform; no magnetometer.
             * One gyro is present/enabled: gyro_enable_mask=1. API 1.47 adds
             * the mask and three signed magnetometer alignment offsets.
             */
            static const uint8_t sensor_alignment[11] = {
                8u, 8u, 0u, 1u, 1u, /* gyro enable mask: gyro 1 */
                0u, 0u, 0u, 0u, 0u, 0u /* no magnetometer alignment offsets */
            };
            send_response(version, command, sensor_alignment,
                          sizeof(sensor_alignment), false);
            break;
        }
        case MSP_CMD_ACC_TRIM: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* This firmware has no configurable accelerometer trim; neutral trim. */
            static const uint8_t acc_trim[4] = { 0u, 0u, 0u, 0u };
            send_response(version, command, acc_trim, sizeof(acc_trim), false);
            break;
        }
        case MSP_CMD_FEATURE_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight feature bits: AIRMODE=22, ANTI_GRAVITY=28.
             * Both are permanent build-time features in this firmware; they
             * are not AUX modes. Report the real compile-time state so the
             * Configuration tab does not hide them.
             */
            const uint32_t enabled_features =
                (AIRMODE_ENABLED ? (1u << 22) : 0u) |
                (ANTI_GRAVITY_ENABLED ? (1u << 28) : 0u);
            const uint8_t feature_config[4] = {
                (uint8_t)enabled_features,
                (uint8_t)(enabled_features >> 8),
                (uint8_t)(enabled_features >> 16),
                (uint8_t)(enabled_features >> 24)
            };
            send_response(version, command, feature_config, sizeof(feature_config), false);
            break;
        }
        case MSP_CMD_COMPASS_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * No magnetometer is fitted. Betaflight App requests this
             * configuration during Sensors-tab initialization for API >= 1.46,
             * even when no MAG sensor is active. Report neutral declination
             * so the tab can finish loading without advertising a magnetometer.
             */
            static const uint8_t compass_config[2] = { 0u, 0u };
            send_response(version, command, compass_config,
                          sizeof(compass_config), false);
            break;
        }
        case MSP_CMD_SET_COMPASS_CONFIG: {
            /*
             * There is no compass to configure. Accept only the unchanged
             * neutral declination returned above; reject unsupported values.
             */
            if (payload == NULL || payload_len != 2u ||
                payload[0] != 0u || payload[1] != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SENSOR_CONFIG: {
            /*
             * Betaflight API 1.49 order: ACC, BARO, MAG, RANGEFINDER,
             * OPTICALFLOW, PITOT. The configured ACC enum must match the
             * detected silicon, just like MSP2_SENSOR_CONFIG_ACTIVE.
             * ACC_NONE is 1, ACC_MPU6500 is 4 and ACC_MPU9250 is 5.
             */
            uint8_t sensor_config[6] = {
                1u, /* ACC_NONE until a supported IMU is detected */
                1u, /* BARO_NONE */
                1u, /* MAG_NONE */
                0u, /* RANGEFINDER_NONE */
                0u, /* OPTICALFLOW_NONE */
                1u  /* PITOT_NONE */
            };
            if (latest_snapshot_valid && latest_snapshot.imu_detected) {
                switch (latest_snapshot.imu_who_am_i) {
                    case 0x70u: sensor_config[0] = 4u; break; /* ACC_MPU6500 */
                    case 0x71u:
                    case 0x73u: sensor_config[0] = 5u; break; /* ACC_MPU9250 */
                    default: break; /* unknown silicon is not advertised as a supported ACC */
                }
            }
            send_response(version, command, sensor_config, sizeof(sensor_config), false);
            break;
        }
        case MSP_CMD_BOARD_ALIGNMENT_CONFIG: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t alignment[6];
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                const uint16_t value = (uint16_t)board_alignment_shadow[axis];
                alignment[axis * 2u] = (uint8_t)value;
                alignment[axis * 2u + 1u] = (uint8_t)(value >> 8);
            }
            send_response(version, command, alignment, sizeof(alignment), false);
            break;
        }
        case MSP_CMD_SET_BOARD_ALIGNMENT_CONFIG: {
            if (payload == NULL || payload_len != 6u || version != MSP_PROTOCOL_V1 ||
                !latest_snapshot_valid || latest_snapshot.armed ||
                __atomic_load_n(&board_alignment_pending, __ATOMIC_ACQUIRE) != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            int16_t candidate[3];
            bool valid = true;
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                const uint16_t raw = (uint16_t)(payload[axis * 2u] |
                    ((uint16_t)payload[axis * 2u + 1u] << 8));
                candidate[axis] = (int16_t)raw;
                if (candidate[axis] < -180 || candidate[axis] > 360) valid = false;
            }
            if (!valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            for (uint8_t axis = 0u; axis < 3u; ++axis)
                board_alignment_mailbox[axis] = candidate[axis];
            /* ACK means queued; readback changes only after Core 0 confirms apply. */
            __atomic_store_n(&board_alignment_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SET_SENSOR_CONFIG: {
            /*
             * The RP2040 target has fixed sensor hardware. Configurator sends
             * this group on every Sensors-tab save, so accept an unchanged
             * configuration but never ACK a hardware change we cannot apply.
             */
            uint8_t expected[6] = {
                1u, 1u, 1u, 0u, 0u, 1u
            };
            if (latest_snapshot_valid && latest_snapshot.imu_detected) {
                switch (latest_snapshot.imu_who_am_i) {
                    case 0x70u: expected[0] = 4u; break;
                    case 0x71u:
                    case 0x73u: expected[0] = 5u; break;
                    default: break;
                }
            }
            const bool unchanged = version == MSP_PROTOCOL_V1 &&
                payload != NULL && payload_len == sizeof(expected) &&
                latest_snapshot_valid && !latest_snapshot.armed &&
                memcmp(payload, expected, sizeof(expected)) == 0;
            send_response(version, command, NULL, 0u, !unchanged);
            break;
        }
        case MSP_CMD_SET_SENSOR_ALIGNMENT: {
            /*
             * The sensor-axis transform is fixed in the MPU driver. The
             * Configurator sends this group on every save; only the current
             * transform, one enabled gyro, and neutral MAG offsets are valid.
             * Payload: gyro, acc, mag, gyro mask, MAG roll/pitch/yaw (S16 x3).
             */
            static const uint8_t expected[10] = {
                8u, 8u, 0u, 1u, 0u, 0u, 0u, 0u, 0u, 0u
            };
            const bool unchanged = version == MSP_PROTOCOL_V1 &&
                payload != NULL && payload_len == sizeof(expected) &&
                latest_snapshot_valid && !latest_snapshot.armed &&
                memcmp(payload, expected, sizeof(expected)) == 0;
            send_response(version, command, NULL, 0u, !unchanged);
            break;
        }
        case MSP_CMD_SET_ACC_TRIM: {
            /*
             * No runtime accelerometer trim is implemented. Preserve the
             * neutral readback and ACK only the unchanged zero-trim payload.
             */
            const bool unchanged = version == MSP_PROTOCOL_V1 &&
                payload != NULL && payload_len == 4u &&
                latest_snapshot_valid && !latest_snapshot.armed &&
                payload[0] == 0u && payload[1] == 0u &&
                payload[2] == 0u && payload[3] == 0u;
            send_response(version, command, NULL, 0u, !unchanged);
            break;
        }
        case MSP2_CMD_MOTOR_OUTPUT_REORDERING: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* DShot output indices 0..3 map directly to GPIO MOTOR_BASE_PIN..+3. */
            static const uint8_t motor_order[5] = { 4u, 0u, 1u, 2u, 3u };
            send_response(version, command, motor_order, sizeof(motor_order), false);
            break;
        }
        case MSP2_CMD_GET_TEXT: {
            if (version != MSP_PROTOCOL_V2 || payload == NULL || payload_len != 1u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* Fixed identity/profile labels; no writable text storage is exposed. */
            static const uint8_t pilot_name[] = "";
            static const uint8_t craft_name[] = "RP2040-FC";
            static const uint8_t pid_profile_name[] = "Default";
            static const uint8_t rate_profile_name[] = "Default";
            const uint8_t *value = NULL;
            uint8_t value_len = 0u;
            switch (payload[0]) {
                case 1u: /* MSP2TEXT_PILOT_NAME */
                    value = pilot_name;
                    value_len = (uint8_t)(sizeof(pilot_name) - 1u);
                    break;
                case 2u: /* MSP2TEXT_CRAFT_NAME */
                    value = craft_name;
                    value_len = (uint8_t)(sizeof(craft_name) - 1u);
                    break;
                case 3u: /* MSP2TEXT_PID_PROFILE_NAME */
                    value = pid_profile_name;
                    value_len = (uint8_t)(sizeof(pid_profile_name) - 1u);
                    break;
                case 4u: /* MSP2TEXT_RATE_PROFILE_NAME */
                    value = rate_profile_name;
                    value_len = (uint8_t)(sizeof(rate_profile_name) - 1u);
                    break;
                default:
                    send_response(version, command, NULL, 0u, true);
                    break;
            }
            if (value != NULL) {
                uint8_t text_response[2u + 16u];
                text_response[0] = payload[0];
                text_response[1] = value_len;
                if (value_len != 0u) {
                    memcpy(&text_response[2], value, value_len);
                }
                send_response(version, command, text_response,
                              (uint16_t)(2u + value_len), false);
            }
            break;
        }
        case MSP2_CMD_COMMON_SERIAL_CONFIG: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Betaflight API 1.49 MSP2 common serial config:
             * count, then identifier, functionMask U32 LE and baud indexes.
             * API 1.49 moves feature-to-port assignments into per-feature
             * settings. This target has fixed USB MSP and CRSF wiring, not a
             * configurable serial-port assignment model, so all masks are zero.
             */
            static const uint8_t serial_config[] = {
                2u,
                /* USB VCP: identifier 20, zero function mask, four baud indexes. */
                20u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
                /* RP2040 hardware UART0: Betaflight MSP identifier 50. */
                50u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u
            };
            send_response(version, command, serial_config,
                          sizeof(serial_config), false);
            break;
        }
        case MSP2_CMD_RP2040_FILTER_STATUS: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Private RP2040 extension, schema v1: enabled mask, then three
             * axis records {active U8, candidate 0.1Hz U16 LE, center 0.1Hz U16 LE}.
             * All values come from the Core-0 snapshot; Core 1 never reads control state. */
            uint8_t status[17] = {1u, 0u};
            if (latest_snapshot_valid) {
                status[1] = latest_snapshot.dynamic_notch_active_mask;
                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    const uint8_t offset = (uint8_t)(2u + axis * 5u);
                    status[offset] = (uint8_t)((status[1] >> axis) & 1u);
                    const uint16_t candidate = latest_snapshot.dynamic_notch_candidate_dhz[axis];
                    const uint16_t center = latest_snapshot.dynamic_notch_center_dhz[axis];
                    status[offset + 1u] = (uint8_t)candidate;
                    status[offset + 2u] = (uint8_t)(candidate >> 8);
                    status[offset + 3u] = (uint8_t)center;
                    status[offset + 4u] = (uint8_t)(center >> 8);
                }
            }
            send_response(version, command, status, sizeof(status), false);
            break;
        }
        case MSP2_CMD_SEND_DSHOT_COMMAND: {
            last_msp_dshot_payload_len =
                (payload != NULL && payload_len <= sizeof(last_msp_dshot_payload))
                    ? (uint8_t)payload_len : 0u;
            if (last_msp_dshot_payload_len != 0u) {
                memcpy(last_msp_dshot_payload, payload, last_msp_dshot_payload_len);
            }
            /*
             * Betaflight Motors -> Motor direction sends the standard
             * MSP2_SEND_DSHOT_COMMAND payload:
             *   commandType, motorIndex, commandCount, command[commandCount]
             *
             * The Configurator's observed individual-direction requests are
             * blocking sequences [7, 12] (Normal) and [8, 12] (Reversed):
             * select a direction slot, then save ESC settings. The DShot
             * driver performs the complete sequence from one Core-0 mailbox
             * operation; command 12 must not be queued as a direction itself.
             *
             * Keep support for the firmware's existing single-command 20/21
             * temporary direction extension, but accept only the exact
             * sequence shapes understood here.
             */
            bool command_ok = version == MSP_PROTOCOL_V2 &&
                              payload != NULL &&
                              payload_len >= 4u &&
                              payload[0] == 1u &&
                              (payload[1] < 4u || payload[1] == 255u) &&
                              payload[2] > 0u &&
                              payload[2] <= 16u &&
                              payload_len == (uint16_t)(3u + payload[2]);

            uint8_t direction_command = 0u;
            bool save_direction = false;
            if (command_ok) {
                if (payload[2] == 1u &&
                    (payload[3] == DSHOT_CMD_SPIN_DIRECTION_NORMAL ||
                     payload[3] == DSHOT_CMD_SPIN_DIRECTION_REVERSED)) {
                    direction_command = payload[3];
                } else if (payload[2] == 2u &&
                           payload[3] == DSHOT_CMD_SPIN_DIRECTION_1 &&
                           payload[4] == DSHOT_CMD_SAVE_SETTINGS) {
                    direction_command = DSHOT_CMD_SPIN_DIRECTION_1;
                    save_direction = true;
                } else if (payload[2] == 2u &&
                           payload[3] == DSHOT_CMD_SPIN_DIRECTION_2 &&
                           payload[4] == DSHOT_CMD_SAVE_SETTINGS) {
                    direction_command = DSHOT_CMD_SPIN_DIRECTION_2;
                    save_direction = true;
                } else {
                    command_ok = false;
                }
            }

            if (command_ok) {
                command_ok = queue_motor_direction(payload[1], direction_command,
                                                   save_direction);
            }

            if (command_ok) {
                /* Blocking MSP request: acknowledge only after Core 0 has
                 * completed the whole temporary or persistent operation. */
                const uint32_t start_us = time_us_32();
                uint32_t status;
                do {
                    status = __atomic_load_n(&dshotprog_status, __ATOMIC_ACQUIRE);
                    if (status != MSP_DSHOTPROG_QUEUED &&
                        status != MSP_DSHOTPROG_RUNNING) {
                        break;
                    }
                    sleep_ms(1u);
                } while ((uint32_t)(time_us_32() - start_us) < 250000u);

                command_ok = (status == MSP_DSHOTPROG_COMPLETE);
            }

            send_response(version, command, NULL, 0u, !command_ok);
            break;
        }
        case MSP2_CMD_RP2040_SET_MOTOR_DIRECTION: {
            /* Legacy private extension retained for compatibility with the
             * earlier RP2040 bench utility. */
            if (version != MSP_PROTOCOL_V2 || payload == NULL ||
                payload_len != 3u || !(payload[0] < 4u || payload[0] == 255u) ||
                (payload[1] != 7u && payload[1] != 8u) || payload[2] > 1u ||
                !queue_motor_direction(payload[0], payload[1], payload[2] != 0u)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP2_CMD_CLI_COMMAND: {
            uint8_t motor = 0u, direction = 0u;
            bool save = false;
            if (version != MSP_PROTOCOL_V2 || payload == NULL || payload_len == 0u) {
                send_cli_command_text("ERROR: invalid CLI request\r\n", 0u);
                break;
            }
            char line[96];
            if (payload_len >= sizeof(line)) {
                send_cli_command_text("ERROR: command too long\r\n", 0u);
                break;
            }
            memcpy(line, payload, payload_len);
            line[payload_len] = '\0';
            if (strcmp(line, "get rx_uart") == 0) {
                /* Betaflight App 2026.12 Ports overview queries feature
                 * assignments through MSP2_CLI_COMMAND, not the legacy CDC
                 * interactive CLI. CRSF is physically fixed to UART0. */
                send_cli_command_text("rx_uart = " CRSF_PORT_NAME "\r\n", 0u);
                break;
            }
            if (strcmp(line, "peripherals") == 0) {
                /* API 1.49 Ports inventory. This is intentionally a truthful
                 * inventory of the implemented board: USB VCP carries MSP,
                 * hardware UART0 carries CRSF, and the IMU is on SPI0.
                 * The App parses one record per line; '*' marks the active
                 * claim / sensor. Keep the complete response below the MSP2
                 * CLI response buffer limit (160 bytes). */
                char inventory[160];
                uint16_t used = (uint16_t)snprintf(inventory, sizeof(inventory),
                    "serial VCP: msp_1*\r\n"
                    "serial " CRSF_PORT_NAME ": rx*\r\n");
                if (latest_snapshot_valid && latest_snapshot.imu_detected &&
                    used < sizeof(inventory)) {
                    const char *imu_name = "MPU6500";
                    if (latest_snapshot.imu_who_am_i == 0x71u ||
                        latest_snapshot.imu_who_am_i == 0x73u) {
                        imu_name = "MPU9250";
                    }
                    const int n = snprintf(&inventory[used], sizeof(inventory) - used,
                        "gyro 0: %s* on SPI0\r\n"
                        "acc: %s* on SPI0\r\n", imu_name, imu_name);
                    if (n > 0 && (size_t)n < sizeof(inventory) - used)
                        used = (uint16_t)(used + (uint16_t)n);
                }
                if (used < sizeof(inventory))
                    send_cli_command_text(inventory, 0u);
                else
                    send_cli_command_text("ERROR: peripheral inventory overflow\\r\\n", 0u);
                break;
            }
            if (strcmp(line, "sensor_hardware") == 0) {
                send_cli_command_text(
                    "gyro: MPU6500, MPU9250\r\n"
                    "acc: MPU6500, MPU9250\r\n"
                    "baro: NONE\r\n"
                    "mag: NONE\r\n"
                    "rangefinder: NONE\r\n"
                    "opticalflow: NONE\r\n"
                    "pitot: NONE\r\n", 0u);
                break;
            }
            if (strcmp(line, "dshotstatus") == 0) {
                char output[160];
                const uint32_t status = __atomic_load_n(&dshotprog_status, __ATOMIC_ACQUIRE);
                const char *name = "idle";
                switch (status) {
                    case MSP_DSHOTPROG_QUEUED: name = "queued"; break;
                    case MSP_DSHOTPROG_RUNNING: name = "running"; break;
                    case MSP_DSHOTPROG_COMPLETE: name = "complete"; break;
                    case MSP_DSHOTPROG_FAILED: name = "failed"; break;
                    case MSP_DSHOTPROG_REJECTED: name = "rejected"; break;
                    default: break;
                }
                snprintf(output, sizeof(output), "DShot programming status: %s (%lu)\r\n",
                         name, (unsigned long)status);
                send_cli_command_text(output, 0u);
                break;
            }
            if (!parse_dshotprog_direction((const uint8_t *)line, (uint16_t)strlen(line),
                                           &motor, &direction, &save)) {
                send_cli_command_text("ERROR: use dshotprog <motor> <1..5|7|8 [12]|20|21> or dshotstatus\r\n", 0u);
                break;
            }
            if (!queue_motor_direction(motor, direction, save)) {
                send_cli_command_text("REFUSED: check disarmed state, DShot and pending requests; run dshotstatus\r\n", 0u);
                break;
            }
            send_cli_command_text("DShot command queued. Run dshotstatus to check execution.\r\n", 0u);
            break;
        }
        case MSP2_CMD_RP2040_SET_PID_TUNING: {
            /* Private schema v1 (16 bytes): relax mask/threshold and per-axis FF gain/cap.
             * Expand it with the currently active Anti-Gravity fields into the
             * single 23-byte Core-0 tuning mailbox.
             */
            uint32_t expected = 0u;
            uint8_t candidate[MSP_TUNING_CONFIG_SIZE] = {0u};
            bool valid = version == MSP_PROTOCOL_V2 && payload != NULL &&
                         payload_len == 16u && payload[0] == 1u &&
                         (payload[1] & 0xF8u) == 0u &&
                         latest_snapshot_valid && !latest_snapshot.armed;
            const uint16_t threshold = valid
                ? (uint16_t)(payload[2] | ((uint16_t)payload[3] << 8)) : 0u;
            if (threshold < FC_PID_ITERM_RELAX_RATE_MIN_DHZ ||
                threshold > FC_PID_ITERM_RELAX_RATE_MAX_DHZ) valid = false;
            const uint16_t max_cap[3] = {
                (uint16_t)FC_ROLL_MAX_FF, (uint16_t)FC_PITCH_MAX_FF,
                (uint16_t)FC_YAW_MAX_FF
            };
            for (uint8_t axis = 0u; axis < 3u && valid; ++axis) {
                const uint8_t offset = (uint8_t)(4u + axis * 4u);
                const uint16_t gain = (uint16_t)(payload[offset] |
                    ((uint16_t)payload[offset + 1u] << 8));
                const uint16_t cap = (uint16_t)(payload[offset + 2u] |
                    ((uint16_t)payload[offset + 3u] << 8));
                if (gain > (uint16_t)FC_PID_FF_GAIN_MAX_MILLI ||
                    cap == 0u || cap > max_cap[axis]) valid = false;
            }
            if (valid) {
                valid = fc_anti_gravity_config_valid(
                    latest_snapshot.anti_gravity_throttle_delta,
                    latest_snapshot.anti_gravity_config_boost_milli,
                    latest_snapshot.anti_gravity_decay_ms);
            }
            if (!valid ||
                !__atomic_compare_exchange_n(&tuning_config_pending, &expected, 2u,
                                             false, __ATOMIC_ACQUIRE,
                                             __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            candidate[0] = 1u;
            memcpy(&candidate[1], &payload[1], 15u);
            candidate[16] = latest_snapshot.anti_gravity_enabled ? 1u : 0u;
            candidate[17] = (uint8_t)latest_snapshot.anti_gravity_throttle_delta;
            candidate[18] = (uint8_t)(latest_snapshot.anti_gravity_throttle_delta >> 8);
            candidate[19] = (uint8_t)latest_snapshot.anti_gravity_config_boost_milli;
            candidate[20] = (uint8_t)(latest_snapshot.anti_gravity_config_boost_milli >> 8);
            candidate[21] = (uint8_t)latest_snapshot.anti_gravity_decay_ms;
            candidate[22] = (uint8_t)(latest_snapshot.anti_gravity_decay_ms >> 8);
            memcpy(tuning_config_mailbox, candidate, sizeof(candidate));
            __atomic_store_n(&tuning_config_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP2_CMD_RP2040_SET_FILTER_CONFIG: {
            /* Private schema v1, 13 bytes:
             * schema, gyro LPF1/LPF2, D-term LPF, SDFT Q*100, min/max Hz.
             * Core 1 validates and queues; Core 0 rebuilds coefficients once. */
            uint32_t expected = 0u;
            const uint16_t gyro1 = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[1] | ((uint16_t)payload[2] << 8)) : 0u;
            const uint16_t gyro2 = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[3] | ((uint16_t)payload[4] << 8)) : 0u;
            const uint16_t dterm = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[5] | ((uint16_t)payload[6] << 8)) : 0u;
            const uint16_t q_x100 = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[7] | ((uint16_t)payload[8] << 8)) : 0u;
            const uint16_t min_hz = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[9] | ((uint16_t)payload[10] << 8)) : 0u;
            const uint16_t max_hz = (payload_len == MSP_FILTER_CONFIG_SIZE && payload != NULL)
                ? (uint16_t)(payload[11] | ((uint16_t)payload[12] << 8)) : 0u;
            const bool valid = version == MSP_PROTOCOL_V2 &&
                payload != NULL && payload_len == MSP_FILTER_CONFIG_SIZE &&
                payload[0] == 1u && latest_snapshot_valid && !latest_snapshot.armed &&
                fc_filter_config_valid(gyro1, gyro2, dterm, q_x100, min_hz, max_hz);
            if (!valid ||
                !__atomic_compare_exchange_n(&filter_config_pending, &expected, 2u,
                                             false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            memcpy(filter_config_mailbox, payload, MSP_FILTER_CONFIG_SIZE);
            __atomic_store_n(&filter_config_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP2_CMD_RP2040_SET_ANTI_GRAVITY: {
            /* Private schema v1 (8 bytes): replace Anti-Gravity fields in a
             * complete candidate, preserving active FF and I-term Relax.
             */
            uint32_t expected = 0u;
            uint8_t candidate[MSP_TUNING_CONFIG_SIZE] = {0u};
            const uint16_t delta = (payload_len == 8u && payload != NULL)
                ? (uint16_t)(payload[2] | ((uint16_t)payload[3] << 8)) : 0u;
            const uint16_t boost = (payload_len == 8u && payload != NULL)
                ? (uint16_t)(payload[4] | ((uint16_t)payload[5] << 8)) : 0u;
            const uint16_t decay = (payload_len == 8u && payload != NULL)
                ? (uint16_t)(payload[6] | ((uint16_t)payload[7] << 8)) : 0u;
            bool valid = version == MSP_PROTOCOL_V2 && payload != NULL &&
                payload_len == 8u && payload[0] == 1u && payload[1] <= 1u &&
                latest_snapshot_valid && !latest_snapshot.armed &&
                fc_anti_gravity_config_valid(delta, boost, decay) &&
                (latest_snapshot.pid_iterm_relax_mask & 0xF8u) == 0u &&
                latest_snapshot.pid_iterm_relax_rate_dhz[0] >= FC_PID_ITERM_RELAX_RATE_MIN_DHZ &&
                latest_snapshot.pid_iterm_relax_rate_dhz[0] <= FC_PID_ITERM_RELAX_RATE_MAX_DHZ;
            const uint16_t max_cap[3] = {
                (uint16_t)FC_ROLL_MAX_FF, (uint16_t)FC_PITCH_MAX_FF,
                (uint16_t)FC_YAW_MAX_FF
            };
            for (uint8_t axis = 0u; axis < 3u && valid; ++axis) {
                if (latest_snapshot.pid_ff_gain_milli[axis] > FC_PID_FF_GAIN_MAX_MILLI ||
                    latest_snapshot.pid_ff_limit[axis] == 0u ||
                    latest_snapshot.pid_ff_limit[axis] > max_cap[axis]) valid = false;
            }
            if (!valid ||
                !__atomic_compare_exchange_n(&tuning_config_pending, &expected, 2u,
                                             false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            candidate[0] = 1u;
            candidate[1] = latest_snapshot.pid_iterm_relax_mask;
            candidate[2] = (uint8_t)latest_snapshot.pid_iterm_relax_rate_dhz[0];
            candidate[3] = (uint8_t)(latest_snapshot.pid_iterm_relax_rate_dhz[0] >> 8);
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                const uint8_t offset = (uint8_t)(4u + axis * 4u);
                candidate[offset] = (uint8_t)latest_snapshot.pid_ff_gain_milli[axis];
                candidate[offset + 1u] = (uint8_t)(latest_snapshot.pid_ff_gain_milli[axis] >> 8);
                candidate[offset + 2u] = (uint8_t)latest_snapshot.pid_ff_limit[axis];
                candidate[offset + 3u] = (uint8_t)(latest_snapshot.pid_ff_limit[axis] >> 8);
            }
            candidate[16] = payload[1];
            candidate[17] = (uint8_t)delta;
            candidate[18] = (uint8_t)(delta >> 8);
            candidate[19] = (uint8_t)boost;
            candidate[20] = (uint8_t)(boost >> 8);
            candidate[21] = (uint8_t)decay;
            candidate[22] = (uint8_t)(decay >> 8);
            memcpy(tuning_config_mailbox, candidate, sizeof(candidate));
            __atomic_store_n(&tuning_config_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP2_CMD_RP2040_PID_APPLY_DIAG: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Schema 1: stage U8, request[9], setter_status[3], readback[9]. */
            uint8_t status[23] = {1u, 0u};
            status[1] = __atomic_load_n(&pid_diag_stage, __ATOMIC_ACQUIRE);
            if (status[1] >= 1u) memcpy(&status[2], pid_diag_request, 9u);
            if (status[1] >= 3u) {
                for (uint8_t axis = 0u; axis < 3u; ++axis)
                    status[11u + axis] = __atomic_load_n(&pid_diag_result[axis], __ATOMIC_RELAXED);
                for (uint8_t i = 0u; i < 9u; ++i)
                    status[14u + i] = __atomic_load_n(&pid_diag_readback[i], __ATOMIC_RELAXED);
            }
            send_response(version, command, status, sizeof(status), false);
            break;
        }
        case MSP2_CMD_RP2040_PID_STATUS: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Private RP2040 extension, schema v1. Global header: schema U8,
             * flags U8 (bit0 anti-gravity enabled), configured AG boost U16
             * milli, decay U16 ms. Three axis records: FF gain U16 milli,
             * FF cap U16, I-term-relax enabled U8, threshold U16 in 0.1 rad/s,
             * current I gain multiplier U16 milli. Bytes 35..43 append the
             * exact nine legacy MSP_PID P/I/D bytes from the published Core 0
             * snapshot, so Configurator readback can be diagnosed independently
             * of the floating-point PID values. */
            uint8_t status[44] = {1u, 0u};
            if (latest_snapshot_valid) {
                status[1] = latest_snapshot.anti_gravity_enabled ? 1u : 0u;
                status[2] = (uint8_t)latest_snapshot.anti_gravity_config_boost_milli;
                status[3] = (uint8_t)(latest_snapshot.anti_gravity_config_boost_milli >> 8);
                status[4] = (uint8_t)latest_snapshot.anti_gravity_decay_ms;
                status[5] = (uint8_t)(latest_snapshot.anti_gravity_decay_ms >> 8);
                /* Appended to schema v1 for backward-compatible AG threshold readback. */
                status[33] = (uint8_t)latest_snapshot.anti_gravity_throttle_delta;
                status[34] = (uint8_t)(latest_snapshot.anti_gravity_throttle_delta >> 8);
                /* The private status schema reserves nine bytes here for
                 * the three primary axes (roll, pitch, yaw), not all five
                 * MSP_PID entries in the 15-byte legacy array. */
                memcpy(&status[35], latest_snapshot.pid_legacy, 9u);
                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    const uint8_t offset = (uint8_t)(6u + axis * 9u);
                    const uint16_t values[4] = {
                        latest_snapshot.pid_ff_gain_milli[axis],
                        latest_snapshot.pid_ff_limit[axis],
                        latest_snapshot.pid_iterm_relax_rate_dhz[axis],
                        latest_snapshot.pid_i_gain_boost_milli[axis]
                    };
                    status[offset] = (uint8_t)values[0];
                    status[offset + 1u] = (uint8_t)(values[0] >> 8);
                    status[offset + 2u] = (uint8_t)values[1];
                    status[offset + 3u] = (uint8_t)(values[1] >> 8);
                    status[offset + 4u] = (uint8_t)((latest_snapshot.pid_iterm_relax_mask >> axis) & 1u);
                    status[offset + 5u] = (uint8_t)values[2];
                    status[offset + 6u] = (uint8_t)(values[2] >> 8);
                    status[offset + 7u] = (uint8_t)values[3];
                    status[offset + 8u] = (uint8_t)(values[3] >> 8);
                }
            }
            send_response(version, command, status, sizeof(status), false);
            break;
        }
        case MSP2_CMD_RP2040_CONFIG_AUDIT: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /*
             * Read-only runtime audit, schema 1, 110 bytes.
             * Every runtime field below comes from the latest Core-0 snapshot.
             * Filter bytes intentionally use the same Betaflight-compatible
             * representation as MSP_FILTER_CONFIG(92).
             *
             * Layout:
             *  0 schema, 1 flags (bit0 snapshot valid, bit1 armed)
             *  2..10 legacy PID P/I/D (roll/pitch/yaw; protocol quantization)
             * 11..16 FF gains, U16 milli, roll/pitch/yaw
             * 17..22 FF caps, U16
             * 23 I-term Relax enabled-axis mask
             * 24..29 I-term Relax threshold, U16 deci-rad/s per axis
             * 30 AG enabled, 31..32 AG boost U16 milli
             * 33..34 AG throttle delta U16, 35..36 AG decay U16 ms
             * 37..38 base rate U16 deg/s, 39 rcRate, 40 expo,
             * 41..43 superRate roll/pitch/yaw, all percentages
             * 44..92 FILTER_CONFIG(92), 49 bytes
             * 93..109 RP2040_FILTER_STATUS(0x300B), 17 bytes
             */
            uint8_t audit[110] = {1u, 0u};
            if (latest_snapshot_valid) {
                audit[1] = 0x01u | (latest_snapshot.armed ? 0x02u : 0u);
                memcpy(&audit[2], latest_snapshot.pid_legacy, 9u);
                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    const uint16_t gain = latest_snapshot.pid_ff_gain_milli[axis];
                    const uint16_t cap = latest_snapshot.pid_ff_limit[axis];
                    const uint16_t relax = latest_snapshot.pid_iterm_relax_rate_dhz[axis];
                    const uint8_t go = (uint8_t)(11u + axis * 2u);
                    const uint8_t co = (uint8_t)(17u + axis * 2u);
                    const uint8_t ro = (uint8_t)(24u + axis * 2u);
                    audit[go] = (uint8_t)gain;
                    audit[go + 1u] = (uint8_t)(gain >> 8);
                    audit[co] = (uint8_t)cap;
                    audit[co + 1u] = (uint8_t)(cap >> 8);
                    audit[ro] = (uint8_t)relax;
                    audit[ro + 1u] = (uint8_t)(relax >> 8);
                }
                audit[23] = latest_snapshot.pid_iterm_relax_mask;
                audit[30] = latest_snapshot.anti_gravity_enabled ? 1u : 0u;
                audit[31] = (uint8_t)latest_snapshot.anti_gravity_config_boost_milli;
                audit[32] = (uint8_t)(latest_snapshot.anti_gravity_config_boost_milli >> 8);
                audit[33] = (uint8_t)latest_snapshot.anti_gravity_throttle_delta;
                audit[34] = (uint8_t)(latest_snapshot.anti_gravity_throttle_delta >> 8);
                audit[35] = (uint8_t)latest_snapshot.anti_gravity_decay_ms;
                audit[36] = (uint8_t)(latest_snapshot.anti_gravity_decay_ms >> 8);
                audit[37] = (uint8_t)latest_snapshot.rc_base_rate_dps;
                audit[38] = (uint8_t)(latest_snapshot.rc_base_rate_dps >> 8);
                audit[39] = latest_snapshot.rc_rate_percent;
                audit[40] = latest_snapshot.rc_expo_percent;
                memcpy(&audit[41], latest_snapshot.rc_super_rate_percent, 3u);
            }

            uint8_t filter_config[49] = {0};
            if (latest_snapshot_valid) {
                filter_config[0] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                filter_config[1] = (uint8_t)latest_snapshot.dterm_lpf_hz;
                filter_config[2] = (uint8_t)(latest_snapshot.dterm_lpf_hz >> 8);
                filter_config[17] = 2u;
                filter_config[18] = 3u;
                filter_config[20] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                filter_config[21] = (uint8_t)(latest_snapshot.gyro_lpf1_hz >> 8);
                filter_config[22] = (uint8_t)latest_snapshot.gyro_lpf2_hz;
                filter_config[23] = (uint8_t)(latest_snapshot.gyro_lpf2_hz >> 8);
                filter_config[24] = 0u;
                filter_config[25] = 1u;
#if DYNAMIC_NOTCH_ENABLED
                filter_config[39] = (uint8_t)latest_snapshot.dynamic_notch_q_x100;
                filter_config[40] = (uint8_t)(latest_snapshot.dynamic_notch_q_x100 >> 8);
                filter_config[41] = (uint8_t)latest_snapshot.dynamic_notch_min_hz;
                filter_config[42] = (uint8_t)(latest_snapshot.dynamic_notch_min_hz >> 8);
                filter_config[45] = (uint8_t)latest_snapshot.dynamic_notch_max_hz;
                filter_config[46] = (uint8_t)(latest_snapshot.dynamic_notch_max_hz >> 8);
                filter_config[48] = 1u;
#endif
            }
#if DSHOT_BIDIRECTIONAL
            filter_config[43] = RPM_FILTER_HARMONICS;
            filter_config[44] = (uint8_t)RPM_FILTER_MIN_HZ;
#endif
            memcpy(&audit[44], filter_config, sizeof(filter_config));

            audit[93] = 1u;
            if (latest_snapshot_valid) {
                audit[94] = latest_snapshot.dynamic_notch_active_mask;
                for (uint8_t axis = 0u; axis < 3u; ++axis) {
                    const uint8_t offset = (uint8_t)(95u + axis * 5u);
                    const uint16_t candidate = latest_snapshot.dynamic_notch_candidate_dhz[axis];
                    const uint16_t center = latest_snapshot.dynamic_notch_center_dhz[axis];
                    audit[offset] = (uint8_t)((audit[94] >> axis) & 1u);
                    audit[offset + 1u] = (uint8_t)candidate;
                    audit[offset + 2u] = (uint8_t)(candidate >> 8);
                    audit[offset + 3u] = (uint8_t)center;
                    audit[offset + 4u] = (uint8_t)(center >> 8);
                }
            }
            send_response(version, command, audit, sizeof(audit), false);
            break;
        }
        case MSP2_CMD_MCU_INFO: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* The descriptive name is authoritative; no Betaflight MCU enum exists for RP2040. */
            static const uint8_t mcu_info[] = { 254u, 6u, 'R', 'P', '2', '0', '4', '0' };
            send_response(version, command, mcu_info, sizeof(mcu_info), false);
            break;
        }
        case MSP2_CMD_GYRO_SENSOR_ACTIVE: {
            if (version != MSP_PROTOCOL_V2 || payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t gyro_active[2] = { 0u, 0u };
            if (latest_snapshot_valid && latest_snapshot.imu_detected) {
                switch (latest_snapshot.imu_who_am_i) {
                    case 0x70u: gyro_active[0] = 1u; gyro_active[1] = 5u; break;
                    case 0x71u:
                    case 0x73u: gyro_active[0] = 1u; gyro_active[1] = 6u; break;
                    default: break;
                }
            }
            send_response(version, command, gyro_active, sizeof(gyro_active), false);
            break;
        }
        case MSP2_CMD_SENSOR_CONFIG_ACTIVE: {
            if (version != MSP_PROTOCOL_V2) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* Betaflight API 1.49 active-sensor IDs: gyro, accelerometer,
             * barometer, magnetometer, rangefinder, optical flow and pitot.
             */
            uint8_t active[7] = {
                MSP_SENSOR_NOT_AVAILABLE, MSP_SENSOR_NOT_AVAILABLE,
                MSP_SENSOR_NOT_AVAILABLE, MSP_SENSOR_NOT_AVAILABLE,
                MSP_SENSOR_NOT_AVAILABLE, MSP_SENSOR_NOT_AVAILABLE,
                MSP_SENSOR_NOT_AVAILABLE
            };
            if (latest_snapshot_valid && latest_snapshot.imu_detected) {
                switch (latest_snapshot.imu_who_am_i) {
                    case 0x70u: /* MPU6500 */
                        active[0] = 5u; /* GYRO_MPU6500 */
                        active[1] = 4u; /* ACC_MPU6500 */
                        break;
                    case 0x71u: /* MPU9250 */
                    case 0x73u: /* MPU9255, grouped as MPU9250 by Betaflight */
                        active[0] = 6u; /* GYRO_MPU9250 */
                        active[1] = 5u; /* ACC_MPU9250 */
                        break;
                    default:
                        break;
                }
            }
            send_response(version, command, active, sizeof(active), false);
            break;
        }
        case MSP_CMD_MIXER_CONFIG: {
            /* Betaflight mixerMode 3 = QUADX; yaw motor direction is not reversed. */
            static const uint8_t mixer_config[2] = { 3u, 0u };
            send_response(version, command, mixer_config, sizeof(mixer_config), false);
            break;
        }
        case MSP_CMD_MOTOR: {
            if (!latest_snapshot_valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t motors[16] = {0}; /* MSP_MOTOR is always eight little-endian U16 values. */
            for (uint8_t i = 0; i < 4u; ++i) {
                uint16_t dshot = latest_snapshot.motor_output[i];
                uint16_t external = 1000u; /* MOTOR_STOP is 1000 in Betaflight's external scale. */
                if (dshot >= DSHOT_MIN_THROTTLE) {
                    if (dshot > DSHOT_MAX_THROTTLE) dshot = DSHOT_MAX_THROTTLE;
                    const uint32_t span =
                        (uint32_t)(DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE);
                    external = (uint16_t)(1001u +
                        ((((uint32_t)(dshot - DSHOT_MIN_THROTTLE) * 999u) +
                          (span / 2u)) / span));
                }
                motors[2u * i] = (uint8_t)external;
                motors[2u * i + 1u] = (uint8_t)(external >> 8);
            }
            send_response(version, command, motors, sizeof(motors), false);
            break;
        }
        case MSP_CMD_MOTOR_TELEMETRY: {
            if (payload_len != 0u || !latest_snapshot_valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* API 1.46: motor count, then RPM U32, invalid telemetry U16,
             * temperature U8, voltage/current/consumption U16 per motor.
             * Only mechanical RPM is available from bidirectional DShot.
             * Telemetry validity statistics and extended ESC fields are not
             * implemented; 10000 matches Betaflight's DShot default when
             * telemetry statistics are unavailable.
             */
            uint8_t telemetry[1u + 4u * 13u] = {0};
            telemetry[0] = 4u;
            uint16_t offset = 1u;
            for (uint8_t motor = 0; motor < 4u; ++motor) {
                const uint32_t rpm = latest_snapshot.motor_rpm[motor];
                telemetry[offset++] = (uint8_t)rpm;
                telemetry[offset++] = (uint8_t)(rpm >> 8);
                telemetry[offset++] = (uint8_t)(rpm >> 16);
                telemetry[offset++] = (uint8_t)(rpm >> 24);
                telemetry[offset++] = 0x10u; /* invalid telemetry: 100.00% */
                telemetry[offset++] = 0x27u;
                telemetry[offset++] = 0u; /* ESC temperature unavailable */
                telemetry[offset++] = 0u; /* ESC voltage unavailable */
                telemetry[offset++] = 0u;
                telemetry[offset++] = 0u; /* ESC current unavailable */
                telemetry[offset++] = 0u;
                telemetry[offset++] = 0u; /* ESC consumption unavailable */
                telemetry[offset++] = 0u;
            }
            send_response(version, command, telemetry, sizeof(telemetry), false);
            break;
        }
        case MSP_CMD_STATUS:
        case MSP_CMD_STATUS_EX: {
            /* MSP_STATUS_EX API 1.49 includes rate and battery profile counts. */
            uint8_t status[27] = {0};
            const uint16_t cycle_time = TARGET_LOOP_US;
            /* MSP_STATUS reports registered sensors, not transient runtime health.
             * Betaflight's sensors() mask remains set while a detected sensor is
             * temporarily unhealthy; arming/fault state is reported separately. */
            const uint16_t sensors = latest_snapshot_valid && latest_snapshot.imu_detected
                ? (MSP_SENSOR_GYRO | MSP_SENSOR_ACC) : 0u;
            const uint32_t flags = latest_snapshot_valid && latest_snapshot.armed ? MSP_FLAG_ARMED : 0u;
            status[0] = (uint8_t)cycle_time;
            status[1] = (uint8_t)(cycle_time >> 8);
            status[4] = (uint8_t)sensors;
            status[5] = (uint8_t)(sensors >> 8);
            status[6] = (uint8_t)flags;
            status[7] = (uint8_t)(flags >> 8);
            status[8] = (uint8_t)(flags >> 16);
            status[9] = (uint8_t)(flags >> 24);
            status[10] = 0u;  /* PID profile index */
            status[11] = 0u;  /* average CPU load, unavailable */
            status[12] = 0u;
            if (command == MSP_CMD_STATUS_EX) {
                status[13] = 1u; /* one PID profile */
                status[14] = 0u; /* rate profile index */
            } else {
                status[13] = 0u; /* gyro cycle time, not separately measured */
                status[14] = 0u;
            }
            status[15] = 0u;  /* no additional mode-flag bytes */
            /* Arming-disable flags: cantidad de bits de BF 4.5.2 y mascara U32.
             * Sin snapshot todavia no se afirma ningun motivo. */
            const uint32_t disable_flags = latest_snapshot_valid
                ? arming_disable_flags(&latest_snapshot) : 0u;
            status[16] = (uint8_t)MSP_ARMING_DISABLE_FLAGS_COUNT;
            status[17] = (uint8_t)disable_flags;
            status[18] = (uint8_t)(disable_flags >> 8);
            status[19] = (uint8_t)(disable_flags >> 16);
            status[20] = (uint8_t)(disable_flags >> 24);
            status[21] = 0u;  /* reboot required */
            status[22] = 0u;  /* CPU temperature unavailable */
            status[23] = 0u;
            status[24] = 1u; /* CONTROL_RATE_PROFILE_COUNT (API 1.46+). */
            status[25] = 1u; /* BATTERY_PROFILE_COUNT (API 1.48+). */
            status[26] = 0u; /* Active battery profile index. */
            /* MSP_STATUS_EX's API 1.49 payload is 27 bytes. Keep the
             * extended fields available to legacy STATUS callers too. */
            send_response(version, command, status, sizeof(status), false);
            break;
        }
        case MSP_CMD_RC: {
            if (!latest_snapshot_valid) { send_response(version, command, NULL, 0u, true); break; }
            uint8_t channels[MSP_SNAPSHOT_CHANNELS * 2u];
            for (uint8_t i = 0; i < MSP_SNAPSHOT_CHANNELS; ++i) {
                const uint16_t pwm = crsf_to_pwm(latest_snapshot.rc_channels[i]);
                channels[2u * i] = (uint8_t)pwm;
                channels[2u * i + 1u] = (uint8_t)(pwm >> 8);
            }
            send_response(version, command, channels, sizeof(channels), false);
            break;
        }
        case MSP_CMD_RAW_IMU: {
            if (!latest_snapshot_valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t raw_imu[18];
            for (uint8_t i = 0; i < 9u; ++i) {
                const uint16_t value = (uint16_t)latest_snapshot.raw_imu[i];
                raw_imu[2u * i] = (uint8_t)value;
                raw_imu[2u * i + 1u] = (uint8_t)(value >> 8);
            }
            send_response(version, command, raw_imu, sizeof(raw_imu), false);
            break;
        }
        case MSP_CMD_ATTITUDE_QUATERNION: {
            if (!latest_snapshot_valid) { send_response(version, command, NULL, 0u, true); break; }
            uint8_t quaternion[8];
            for (uint8_t i = 0u; i < 4u; ++i) {
                const uint16_t value = (uint16_t)latest_snapshot.attitude_quaternion[i];
                quaternion[2u * i] = (uint8_t)value;
                quaternion[2u * i + 1u] = (uint8_t)(value >> 8);
            }
            send_response(version, command, quaternion, sizeof(quaternion), false);
            break;
        }
        case MSP_CMD_ATTITUDE: {
            if (!latest_snapshot_valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t attitude[6];
            const int16_t roll = latest_snapshot.attitude_roll_decideg;
            const int16_t pitch = latest_snapshot.attitude_pitch_decideg;
            const int16_t yaw = latest_snapshot.attitude_yaw_deg;
            attitude[0] = (uint8_t)roll;
            attitude[1] = (uint8_t)((uint16_t)roll >> 8);
            attitude[2] = (uint8_t)pitch;
            attitude[3] = (uint8_t)((uint16_t)pitch >> 8);
            attitude[4] = (uint8_t)yaw;
            attitude[5] = (uint8_t)((uint16_t)yaw >> 8);
            send_response(version, command, attitude, sizeof(attitude), false);
            break;
        }
        case MSP_CMD_ALTITUDE: {
            /*
             * This target has no barometer or GPS altitude source. SensorsTab
             * polls MSP_ALTITUDE while refreshing its attitude display, even
             * when no altitude sensor is detected. Return the standard
             * altitude U32 (cm) + vario U16 (cm/s) payload as zero rather than
             * leaving the request unanswered and accumulating MSP timeouts.
             */
            static const uint8_t altitude[6] = {0u, 0u, 0u, 0u, 0u, 0u};
            send_response(version, command, altitude, sizeof(altitude), false);
            break;
        }
        case MSP_CMD_PID: {
            if (!latest_snapshot_valid) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            uint8_t pid_values[15];
            memcpy(pid_values, latest_snapshot.pid_legacy, 9u);
            memcpy(&pid_values[9], pid_legacy_aux, sizeof(pid_legacy_aux));
            send_response(version, command, pid_values, sizeof(pid_values), false);
            break;
        }
        case MSP_CMD_PIDNAMES: {
            static const uint8_t pid_names[] = "ROLL;PITCH;YAW;LEVEL;MAG;";
            send_response(version, command, pid_names, sizeof(pid_names) - 1u, false);
            break;
        }
        case MSP_CMD_SET_MOTOR: {
            /*
             * Betaflight sends one external PWM value (1000..2000) per
             * active motor. Accept trailing slots like Betaflight does, but
             * consume only this target's four DShot outputs.
             * Recheck the live safety conditions in Core 0 before applying it.
             */
            uint32_t expected = 0u;
            if (payload == NULL || payload_len < 8u ||
                !latest_snapshot_valid || latest_snapshot.armed ||
                !latest_snapshot.dshot_ok ||
                (latest_snapshot.rc_connected &&
                 (latest_snapshot.rc_channels[RC_CHANNEL_ARM] > PREARM_ARM_SWITCH_MIN ||
                  latest_snapshot.rc_channels[RC_CHANNEL_THROTTLE] >= PREARM_THROTTLE_MAX)) ||
                !__atomic_compare_exchange_n(&motor_test_pending, &expected, 2u, false,
                                             __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            bool values_valid = true;
            for (uint8_t motor = 0; motor < 4u; ++motor) {
                const uint16_t value = (uint16_t)payload[2u * motor] |
                    ((uint16_t)payload[2u * motor + 1u] << 8);
                if (value < 1000u || value > 2000u) {
                    values_valid = false;
                    break;
                }
                motor_test_mailbox[motor] = value;
            }
            if (!values_valid) {
                __atomic_store_n(&motor_test_pending, 0u, __ATOMIC_RELEASE);
                send_response(version, command, NULL, 0u, true);
                break;
            }

            __atomic_store_n(&motor_test_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SET_PID_ADVANCED: {
            /*
             * Betaflight 4.5.2 / API 1.46 payload (61 bytes).
             * Build one complete advanced-tuning candidate from the active
             * snapshot, replacing only FF gains, I-term Relax mode and
             * Anti-Gravity enable/boost represented by this standard command.
             */
            uint32_t expected = 0u;
            uint8_t candidate[MSP_TUNING_CONFIG_SIZE] = {0u};
            bool valid = version == MSP_PROTOCOL_V1 && payload != NULL &&
                         payload_len == 61u && latest_snapshot_valid &&
                         !latest_snapshot.armed &&
                         payload[27] <= 2u &&
                         (payload[27] == 0u || payload[28] == 1u) &&
                         payload[46] == 0u;
            const uint16_t requested_ag_boost = valid
                ? (uint16_t)(payload[21] | ((uint16_t)payload[22] << 8)) : 0u;
            const uint16_t ag_boost = requested_ag_boost != 0u
                ? requested_ag_boost : latest_snapshot.anti_gravity_config_boost_milli;
            const uint16_t relax_rate = latest_snapshot.pid_iterm_relax_rate_dhz[0];
            candidate[0] = 1u;
            candidate[1] = valid && payload[27] == 1u ? 0x03u :
                           (valid && payload[27] == 2u ? 0x07u : 0u);
            candidate[2] = (uint8_t)relax_rate;
            candidate[3] = (uint8_t)(relax_rate >> 8);
            const uint16_t max_cap[3] = {
                (uint16_t)FC_ROLL_MAX_FF, (uint16_t)FC_PITCH_MAX_FF,
                (uint16_t)FC_YAW_MAX_FF
            };
            for (uint8_t axis = 0u; axis < 3u && valid; ++axis) {
                const uint8_t source = (uint8_t)(32u + axis * 2u);
                const uint8_t target = (uint8_t)(4u + axis * 4u);
                const uint16_t gain = (uint16_t)(payload[source] |
                    ((uint16_t)payload[source + 1u] << 8));
                const uint16_t cap = latest_snapshot.pid_ff_limit[axis];
                if (gain > (uint16_t)FC_PID_FF_GAIN_MAX_MILLI ||
                    cap == 0u || cap > max_cap[axis]) {
                    valid = false;
                    break;
                }
                candidate[target] = (uint8_t)gain;
                candidate[target + 1u] = (uint8_t)(gain >> 8);
                candidate[target + 2u] = (uint8_t)cap;
                candidate[target + 3u] = (uint8_t)(cap >> 8);
            }
            if (valid) {
                valid = relax_rate >= FC_PID_ITERM_RELAX_RATE_MIN_DHZ &&
                        relax_rate <= FC_PID_ITERM_RELAX_RATE_MAX_DHZ &&
                        fc_anti_gravity_config_valid(
                            latest_snapshot.anti_gravity_throttle_delta, ag_boost,
                            latest_snapshot.anti_gravity_decay_ms);
            }
            candidate[16] = requested_ag_boost != 0u ? 1u : 0u;
            candidate[17] = (uint8_t)latest_snapshot.anti_gravity_throttle_delta;
            candidate[18] = (uint8_t)(latest_snapshot.anti_gravity_throttle_delta >> 8);
            candidate[19] = (uint8_t)ag_boost;
            candidate[20] = (uint8_t)(ag_boost >> 8);
            candidate[21] = (uint8_t)latest_snapshot.anti_gravity_decay_ms;
            candidate[22] = (uint8_t)(latest_snapshot.anti_gravity_decay_ms >> 8);

            if (!valid ||
                !__atomic_compare_exchange_n(&tuning_config_pending, &expected, 2u,
                                             false, __ATOMIC_ACQUIRE,
                                             __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            memcpy(tuning_config_mailbox, candidate, sizeof(candidate));
            __atomic_store_n(&tuning_config_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SET_FILTER_CONFIG: {
            /* Betaflight MSP_SET_FILTER_CONFIG, API 1.46 layout (49 bytes).
             * Only the actual RP2040 signal path is writable here. Fields for
             * unsupported static notches, yaw/D-term second LPF and dynamic LPF
             * must retain their current readback values; no silent fake ACKs. */
            bool valid = version == MSP_PROTOCOL_V1 && payload != NULL &&
                         payload_len == 49u && latest_snapshot_valid &&
                         !latest_snapshot.armed;
            const uint16_t gyro1 = valid
                ? (uint16_t)(payload[20] | ((uint16_t)payload[21] << 8)) : 0u;
            const uint16_t gyro2 = valid
                ? (uint16_t)(payload[22] | ((uint16_t)payload[23] << 8)) : 0u;
            const uint16_t dterm = valid
                ? (uint16_t)(payload[1] | ((uint16_t)payload[2] << 8)) : 0u;
            const uint16_t q_x100 = valid
                ? (uint16_t)(payload[39] | ((uint16_t)payload[40] << 8)) : 0u;
            const uint16_t min_hz = valid
                ? (uint16_t)(payload[41] | ((uint16_t)payload[42] << 8)) : 0u;
            const uint16_t max_hz = valid
                ? (uint16_t)(payload[45] | ((uint16_t)payload[46] << 8)) : 0u;
            if (valid) {
                valid = fc_filter_config_valid(gyro1, gyro2, dterm,
                                                q_x100, min_hz, max_hz) &&
                        payload[0] == (uint8_t)gyro1;
            }
            /* Exact readback contract for fields this firmware does not apply. */
            if (valid) {
                uint8_t expected[49] = {0};
                expected[0] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                expected[17] = 2u;
                expected[18] = 3u;
                expected[20] = (uint8_t)latest_snapshot.gyro_lpf1_hz;
                expected[21] = (uint8_t)(latest_snapshot.gyro_lpf1_hz >> 8);
                expected[22] = (uint8_t)latest_snapshot.gyro_lpf2_hz;
                expected[23] = (uint8_t)(latest_snapshot.gyro_lpf2_hz >> 8);
                expected[24] = 0u;
                expected[25] = 1u;
#if DYNAMIC_NOTCH_ENABLED
                expected[39] = (uint8_t)latest_snapshot.dynamic_notch_q_x100;
                expected[40] = (uint8_t)(latest_snapshot.dynamic_notch_q_x100 >> 8);
                expected[41] = (uint8_t)latest_snapshot.dynamic_notch_min_hz;
                expected[42] = (uint8_t)(latest_snapshot.dynamic_notch_min_hz >> 8);
                expected[48] = 1u;
#endif
#if DSHOT_BIDIRECTIONAL
                expected[43] = RPM_FILTER_HARMONICS;
                expected[44] = (uint8_t)RPM_FILTER_MIN_HZ;
#endif
                expected[45] = (uint8_t)latest_snapshot.dynamic_notch_max_hz;
                expected[46] = (uint8_t)(latest_snapshot.dynamic_notch_max_hz >> 8);
                for (uint8_t i = 0u; i < 49u; ++i) {
                    const bool writable = i == 0u || (i >= 1u && i <= 2u) ||
                        (i >= 20u && i <= 23u) || (i >= 39u && i <= 42u) ||
                        (i >= 45u && i <= 46u);
                    if (!writable && payload[i] != expected[i]) {
                        valid = false;
                        break;
                    }
                }
            }
            uint32_t expected_pending = 0u;
            if (!valid ||
                !__atomic_compare_exchange_n(&filter_config_pending,
                    &expected_pending, 2u, false, __ATOMIC_ACQUIRE,
                    __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            filter_config_mailbox[0] = 1u;
            filter_config_mailbox[1] = (uint8_t)gyro1;
            filter_config_mailbox[2] = (uint8_t)(gyro1 >> 8);
            filter_config_mailbox[3] = (uint8_t)gyro2;
            filter_config_mailbox[4] = (uint8_t)(gyro2 >> 8);
            filter_config_mailbox[5] = (uint8_t)dterm;
            filter_config_mailbox[6] = (uint8_t)(dterm >> 8);
            filter_config_mailbox[7] = (uint8_t)q_x100;
            filter_config_mailbox[8] = (uint8_t)(q_x100 >> 8);
            filter_config_mailbox[9] = (uint8_t)min_hz;
            filter_config_mailbox[10] = (uint8_t)(min_hz >> 8);
            filter_config_mailbox[11] = (uint8_t)max_hz;
            filter_config_mailbox[12] = (uint8_t)(max_hz >> 8);
            __atomic_store_n(&filter_config_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SET_PID: {
            uint32_t expected = 0u;
            /* Betaflight legacy MSP_SET_PID has five P/I/D triplets (15 bytes).
             * The controller implements only Roll/Pitch/Yaw; retain LEVEL/MAG
             * as MSP shadow fields so MSP_PID readback remains coherent. A
             * compact 9-byte request remains supported for direct diagnostics. */
            const bool payload_valid = payload != NULL &&
                (payload_len == 9u || payload_len >= 15u);
            if (!payload_valid || !latest_snapshot_valid || latest_snapshot.armed ||
                (__atomic_load_n(&pid_diag_stage, __ATOMIC_ACQUIRE) < 3u &&
                 __atomic_load_n(&pid_diag_stage, __ATOMIC_RELAXED) != 0u) ||
                !__atomic_compare_exchange_n(&pid_update_pending, &expected, 2u, false,
                                             __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            memcpy(pid_update_mailbox, payload, sizeof(pid_update_mailbox));
            memcpy(pid_diag_request, payload, sizeof(pid_diag_request));
            if (payload_len >= 15u) {
                memcpy(pid_legacy_aux, &payload[9], sizeof(pid_legacy_aux));
            }
            __atomic_store_n(&pid_diag_stage, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&pid_update_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_SET_RC_TUNING: {
            /*
             * Betaflight 4.5.x legacy RC tuning payload (23 bytes).
             * This controller consumes the first five fields: RC rate, expo
             * and per-axis super rates. Throttle curve / TPA fields are not
             * part of its rate model and are deliberately ignored.
             * Apply on Core 0 at the main-loop boundary, never from USB/Core 1.
             */
            uint32_t expected = 0u;
            bool valid = version == MSP_PROTOCOL_V1 && payload != NULL &&
                         (payload_len == 23u || (payload_len == 24u && payload[23] == 0u)) && latest_snapshot_valid &&
                         !latest_snapshot.armed &&
                         payload[0] >= FC_MSP_RC_RATE_MIN &&
                         payload[0] <= FC_MSP_RC_RATE_MAX &&
                         payload[1] <= FC_MSP_RC_EXPO_MAX &&
                         payload[2] <= FC_MSP_RC_SUPER_MAX &&
                         payload[3] <= FC_MSP_RC_SUPER_MAX &&
                         payload[4] <= FC_MSP_RC_SUPER_MAX;
            if (valid) {
                /* One canonical physical validator is shared with rates_set_config().
                 * This prevents MSP and the runtime from accepting different ranges. */
                const float super_rate[3] = {
                    (float)payload[2] / 100.0f,
                    (float)payload[3] / 100.0f,
                    (float)payload[4] / 100.0f
                };
                valid = fc_rate_config_values_valid(
                    (float)latest_snapshot.rc_base_rate_dps,
                    (float)payload[0] / 100.0f,
                    (float)payload[1] / 100.0f,
                    super_rate, (float)GYRO_FULL_SCALE_DPS);
            }
            if (!valid ||
                !__atomic_compare_exchange_n(&rate_update_pending, &expected, 2u,
                                             false, __ATOMIC_ACQUIRE,
                                             __ATOMIC_RELAXED)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            memcpy(rate_update_mailbox, payload, sizeof(rate_update_mailbox));
            __atomic_store_n(&rate_update_pending, 1u, __ATOMIC_RELEASE);
            send_response(version, command, NULL, 0u, false);
            break;
        }
        case MSP_CMD_RC_TUNING: {
            /* Betaflight 4.5.x legacy profile; values reflect the active
             * runtime rate configuration, not only compile-time defaults. */
            uint8_t tuning[24] = {0};
            const uint8_t rc_rate = latest_snapshot_valid
                ? latest_snapshot.rc_rate_percent
                : (uint8_t)(RC_RATE * 100.0f + 0.5f);
            const uint8_t rc_expo = latest_snapshot_valid
                ? latest_snapshot.rc_expo_percent
                : (uint8_t)(RC_EXPO * 100.0f + 0.5f);
            const uint8_t super_rate[3] = {
                latest_snapshot_valid ? latest_snapshot.rc_super_rate_percent[0]
                                      : (uint8_t)(RC_SUPER_RATE * 100.0f + 0.5f),
                latest_snapshot_valid ? latest_snapshot.rc_super_rate_percent[1]
                                      : (uint8_t)(RC_SUPER_RATE * 100.0f + 0.5f),
                latest_snapshot_valid ? latest_snapshot.rc_super_rate_percent[2]
                                      : (uint8_t)(RC_SUPER_RATE * 100.0f + 0.5f)
            };
            tuning[0] = rc_rate;
            tuning[1] = rc_expo;
            tuning[2] = super_rate[0];
            tuning[3] = super_rate[1];
            tuning[4] = super_rate[2];
            /* El gas es lineal (sin curva): mid 50 / expo 0 es el neutro de
             * Betaflight. Con mid 0 el Configurator dibuja una curva falsa. */
            tuning[6] = 50u;
            tuning[7] = 0u;
            tuning[10] = rc_expo;
            tuning[11] = rc_rate;
            tuning[12] = rc_rate;
            tuning[13] = rc_expo;
            tuning[14] = 0u;
            tuning[15] = 100u;
            /* Sin limite de tasa: 1998 deg/s es el maximo (= "sin limite") de
             * Betaflight; 0 se leeria como un limite de 0 deg/s. */
            tuning[16] = (uint8_t)MSP_RATE_LIMIT_NONE;
            tuning[17] = (uint8_t)(MSP_RATE_LIMIT_NONE >> 8);
            tuning[18] = (uint8_t)MSP_RATE_LIMIT_NONE;
            tuning[19] = (uint8_t)(MSP_RATE_LIMIT_NONE >> 8);
            tuning[20] = (uint8_t)MSP_RATE_LIMIT_NONE;
            tuning[21] = (uint8_t)(MSP_RATE_LIMIT_NONE >> 8);
            tuning[22] = 0u;
            tuning[23] = 0u; /* API 1.47 throttle_HOVER: unsupported, neutral */
            send_response(version, command, tuning, sizeof(tuning), false);
            break;
        }
        case MSP_CMD_VOLTAGE_METERS: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* Betaflight meter ID 10 = battery voltage meter 1.
             * Snapshot voltage is already in 0.1 V units, matching this MSP reply.
             */
            uint8_t meter[2];
            const uint16_t voltage = latest_snapshot_valid
                ? latest_snapshot.voltage_dv : 0u;
            meter[0] = 10u;
            meter[1] = (uint8_t)(voltage > 255u ? 255u : voltage);
            send_response(version, command, meter, sizeof(meter), false);
            break;
        }
        case MSP_CMD_CURRENT_METERS: {
            if (payload_len != 0u) {
                send_response(version, command, NULL, 0u, true);
                break;
            }

            /* Betaflight meter ID 10 = battery current meter 1.
             * Current is exported in mA; the snapshot stores 0.1 A units.
             * The configured current sensor is disabled, so this correctly reads zero.
             */
            uint8_t meter[5];
            const uint32_t consumed = latest_snapshot_valid
                ? latest_snapshot.capacity_mah : 0u;
            const uint32_t current_ma = latest_snapshot_valid
                ? (uint32_t)latest_snapshot.current_da * 100u : 0u;
            const uint16_t consumed_u16 = (uint16_t)(consumed > 65535u ? 65535u : consumed);
            const uint16_t current_u16 = (uint16_t)(current_ma > 65535u ? 65535u : current_ma);
            meter[0] = 10u;
            meter[1] = (uint8_t)consumed_u16;
            meter[2] = (uint8_t)(consumed_u16 >> 8);
            meter[3] = (uint8_t)current_u16;
            meter[4] = (uint8_t)(current_u16 >> 8);
            send_response(version, command, meter, sizeof(meter), false);
            break;
        }
        case MSP_CMD_ANALOG: {
            if (!latest_snapshot_valid) { send_response(version, command, NULL, 0u, true); break; }
            uint8_t analog[9];
            const uint16_t consumed = latest_snapshot.capacity_mah > 65535u ? 65535u : (uint16_t)latest_snapshot.capacity_mah;
            const uint16_t current_ca = latest_snapshot.current_da > 3276u ? 32767u : (uint16_t)(latest_snapshot.current_da * 10u);
            const uint8_t voltage = latest_snapshot.voltage_dv > 255u ? 255u : (uint8_t)latest_snapshot.voltage_dv;
            analog[0] = voltage;
            analog[1] = (uint8_t)consumed;
            analog[2] = (uint8_t)(consumed >> 8);
            const uint16_t rssi = (latest_snapshot.rc_connected &&
                                   latest_snapshot.rc_link_stats_valid)
                ? (uint16_t)(((uint16_t)latest_snapshot.rc_link_quality * 1023u + 50u) / 100u)
                : 0u;
            analog[3] = (uint8_t)rssi;
            analog[4] = (uint8_t)(rssi >> 8);
            analog[5] = (uint8_t)current_ca;
            analog[6] = (uint8_t)(current_ca >> 8);
            const uint16_t voltage_cv = (uint16_t)(latest_snapshot.voltage_dv * 10u);
            analog[7] = (uint8_t)voltage_cv;
            analog[8] = (uint8_t)(voltage_cv >> 8);
            send_response(version, command, analog, sizeof(analog), false);
            break;
        }
        case MSP_CMD_SET_PASSTHROUGH: {
            /* Betaflight: payload vacío (formato legacy) o [0xFF, argumento]
             * para seleccionar ESC 4-Way. El argumento no se usa para 4 ESC. */
            const bool valid = payload_len == 0u ||
                (payload != NULL && payload_len == 2u && payload[0] == 0xFFu);
            uint32_t expected = MSP_USB_PASSTHROUGH_IDLE;
            passthrough_request_version = version;
            if (!valid || !tud_cdc_n_connected(0u) ||
                !__atomic_compare_exchange_n(&passthrough_state, &expected,
                    MSP_USB_PASSTHROUGH_REQUESTED, false,
                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                send_response(version, command, NULL, 0u, true);
                break;
            }
            /* Core 0 stops and releases DShot before Core 1 acknowledges. */
            __atomic_store_n(&motor_test_pending, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&motor_direction_pending, 0u, __ATOMIC_RELEASE);
            break;
        }

        default:
            send_response(version, command, NULL, 0u, true);
            break;
    }
}

static void service_passthrough(void)
{
    const uint32_t state =
        __atomic_load_n(&passthrough_state, __ATOMIC_ACQUIRE);

    if (state == MSP_USB_PASSTHROUGH_REQUESTED &&
        !tud_cdc_n_connected(0u)) {
        uint32_t expected = MSP_USB_PASSTHROUGH_REQUESTED;
        (void)__atomic_compare_exchange_n(&passthrough_state, &expected,
            MSP_USB_PASSTHROUGH_IDLE, false, __ATOMIC_ACQ_REL,
            __ATOMIC_ACQUIRE);
        return;
    }

    if (state == MSP_USB_PASSTHROUGH_ACTIVE) {
        if (tud_cdc_n_connected(0u)) {
            const uint8_t esc_count = 4u;
            send_response(passthrough_request_version,
                          MSP_CMD_SET_PASSTHROUGH, &esc_count, 1u, false);
            four_way_run();
        }
        __atomic_store_n(&passthrough_state,
            MSP_USB_PASSTHROUGH_EXIT_REQUESTED, __ATOMIC_RELEASE);
        return;
    }

    if (state == MSP_USB_PASSTHROUGH_REJECTED) {
        send_response(passthrough_request_version,
                      MSP_CMD_SET_PASSTHROUGH, NULL, 0u, true);
        __atomic_store_n(&passthrough_state,
            MSP_USB_PASSTHROUGH_IDLE, __ATOMIC_RELEASE);
        return;
    }

    if (state == MSP_USB_PASSTHROUGH_RESTORED ||
        state == MSP_USB_PASSTHROUGH_RESTORE_FAILED) {
        __atomic_store_n(&passthrough_state,
            MSP_USB_PASSTHROUGH_IDLE, __ATOMIC_RELEASE);
    }
}

void msp_usb_core1(void)
{
    msp_parser_init(&parser);
    __atomic_store_n(&core1_flash_safe_ready, flash_safe_execute_core_init(), __ATOMIC_RELEASE);

    if (!tusb_init()) {
        usb_ready = false;
        for (;;) tight_loop_contents();
    }

    usb_ready = true;
#if FILTER_DIAGNOSTIC_MODE || CONTROL_LOOP_DIAGNOSTIC_MODE || ARM_DSHOT_DIAGNOSTIC_MODE || ARMING_RUNTIME_DIAGNOSTIC
    /* Raw CDC text is enabled only in the isolated diagnostic firmware. */
    bool diag_usb_was_connected = false;
    for (;;) {
        tud_task();
        __atomic_store_n(&core1_heartbeat_us, time_us_32(), __ATOMIC_RELEASE);
        const bool connected = tud_cdc_n_connected(0u);
        __atomic_store_n(&usb_connected, connected, __ATOMIC_RELEASE);
#if ARMING_RUNTIME_DIAGNOSTIC
        if (connected && !diag_usb_was_connected) {
            (void)msp_usb_diag_write("[USB] CDC connected; diagnostic output active\\r\\n");
        }
#endif
        diag_usb_was_connected = connected;
        consume_imu_fifo_diag_report();
        consume_diag_usb_text();
        tight_loop_contents();
    }
#else
    for (;;) {
        tud_task();
        __atomic_store_n(&core1_heartbeat_us, time_us_32(), __ATOMIC_RELEASE);
        const bool connected = tud_cdc_n_connected(0);
        __atomic_store_n(&usb_connected, connected, __ATOMIC_RELEASE);
#if ARMING_RUNTIME_DIAGNOSTIC || IMU_DIAG_LOOP_ENABLED || IMU_DIAG_AGE_ENABLED || IMU_DIAG_LOAD_ENABLED
        consume_imu_fifo_diag_report();
        consume_diag_usb_text();
#endif
        if (!connected) {
            __atomic_store_n(&motor_test_pending, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&motor_direction_pending, 0u, __ATOMIC_RELEASE);
            usb_cli_mode = false;
            usb_app_cli_mode = false;
            usb_cli_line_length = 0u;
            usb_cli_last_was_cr = false;
        }
        consume_snapshots();
        msp_usb_service_board_alignment_result();

        /*
         * Once a passthrough request is accepted, stop parsing MSP until
         * Core 0 has restored DShot. Feed one byte at a time so a second MSP
         * frame in the same USB packet cannot slip through after command 245.
         */
        if (msp_usb_get_passthrough_state() == MSP_USB_PASSTHROUGH_IDLE &&
            tud_cdc_n_available(0) != 0u) {
            uint8_t rx[64];
            const uint32_t count = tud_cdc_n_read(0, rx, sizeof(rx));
            for (uint32_t i = 0u; i < count; ++i) {
                const uint8_t byte = rx[i];
                if (usb_app_cli_mode) {
                    if (byte == 0x03u) {
                        usb_app_cli_mode = false;
                        usb_app_cli_execute_line();
                    } else if (byte >= 0x20u && byte <= 0x7Eu) {
                        if (usb_cli_line_length < sizeof(usb_cli_line) - 1u)
                            usb_cli_line[usb_cli_line_length++] = (char)byte;
                        else {
                            usb_app_cli_mode = false;
                            usb_cli_line_length = 0u;
                            usb_app_cli_send_reply("###ERROR IN cli: command too long###\r\n");
                        }
                    }
                } else if (!usb_cli_mode && parser.used == 0u && byte == 0x02u) {
                    usb_app_cli_mode = true;
                    usb_cli_line_length = 0u;
                } else if (usb_cli_mode) {
                    usb_cli_feed_byte(byte);
                } else if (parser.used == 0u && byte == '#') {
                    usb_cli_mode = true;
                    usb_cli_line_length = 0u;
                    usb_cli_last_was_cr = false;
                    usb_cli_write("RP2040-FC limited CLI\r\n");
                    usb_cli_prompt();
                } else {
                    msp_parser_feed(&parser, &byte, 1u, on_msp_request, NULL);
                }
                if (msp_usb_get_passthrough_state() != MSP_USB_PASSTHROUGH_IDLE) {
                    break;
                }
            }
        }
        service_passthrough();
        tight_loop_contents();
    }
#endif
}
bool msp_usb_take_motor_test(uint16_t values[4])
{
    if (values == NULL ||
        __atomic_load_n(&motor_test_pending, __ATOMIC_ACQUIRE) != 1u) {
        return false;
    }
    memcpy(values, motor_test_mailbox, sizeof(motor_test_mailbox));
    __atomic_store_n(&motor_test_pending, 0u, __ATOMIC_RELEASE);
    return true;
}

bool msp_usb_take_motor_direction(uint8_t *motor,
                                   uint8_t *direction_command,
                                   bool *save)
{
    if (motor == NULL || direction_command == NULL || save == NULL ||
        __atomic_load_n(&motor_test_pending, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&motor_direction_pending, __ATOMIC_ACQUIRE) != 1u) {
        /* Let Core 0 consume a just-queued MOTOR_STOP frame first. */
        return false;
    }
    *motor = motor_direction_mailbox[0];
    *direction_command = motor_direction_mailbox[1];
    *save = motor_direction_mailbox[2] != 0u;
    __atomic_store_n(&motor_direction_pending, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&dshotprog_status, MSP_DSHOTPROG_RUNNING, __ATOMIC_RELEASE);
    return true;
}

void msp_usb_set_dshotprog_status(msp_dshotprog_status_t status)
{
    __atomic_store_n(&dshotprog_status, (uint32_t)status, __ATOMIC_RELEASE);
}

bool msp_usb_claim_passthrough_request(void)
{
    uint32_t expected = MSP_USB_PASSTHROUGH_REQUESTED;
    return __atomic_compare_exchange_n(&passthrough_state, &expected,
        MSP_USB_PASSTHROUGH_ENTERING, false, __ATOMIC_ACQ_REL,
        __ATOMIC_ACQUIRE);
}

bool msp_usb_claim_passthrough_exit(void)
{
    uint32_t expected = MSP_USB_PASSTHROUGH_EXIT_REQUESTED;
    return __atomic_compare_exchange_n(&passthrough_state, &expected,
        MSP_USB_PASSTHROUGH_EXITING, false, __ATOMIC_ACQ_REL,
        __ATOMIC_ACQUIRE);
}

uint32_t msp_usb_get_passthrough_state(void)
{
    return __atomic_load_n(&passthrough_state, __ATOMIC_ACQUIRE);
}

void msp_usb_set_passthrough_state(msp_usb_passthrough_state_t state)
{
    __atomic_store_n(&passthrough_state, (uint32_t)state, __ATOMIC_RELEASE);
}

bool msp_usb_is_connected(void)
{
    return __atomic_load_n(&usb_connected, __ATOMIC_ACQUIRE);
}

uint32_t msp_usb_get_heartbeat_us(void)
{
    return __atomic_load_n(&core1_heartbeat_us, __ATOMIC_ACQUIRE);
}

bool msp_usb_take_rate_update(uint8_t values[5])
{
    if (values == NULL ||
        __atomic_load_n(&rate_update_pending, __ATOMIC_ACQUIRE) != 1u) {
        return false;
    }
    memcpy(values, rate_update_mailbox, sizeof(rate_update_mailbox));
    __atomic_store_n(&rate_update_pending, 0u, __ATOMIC_RELEASE);
    return true;
}

bool msp_usb_take_tuning_config(uint8_t values[MSP_TUNING_CONFIG_SIZE])
{
    uint32_t expected = 1u;
    if (values == NULL ||
        !__atomic_compare_exchange_n(&tuning_config_pending, &expected, 3u,
                                     false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        return false;
    }
    memcpy(values, tuning_config_mailbox, sizeof(tuning_config_mailbox));
    return true;
}

void msp_usb_complete_tuning_config(bool applied)
{
    if (!applied) {
        __atomic_store_n(&tuning_config_pending, 0u, __ATOMIC_RELEASE);
        return;
    }
    /* Core 1 releases the slot only after a snapshot matches this full candidate. */
    __atomic_store_n(&tuning_config_pending, 4u, __ATOMIC_RELEASE);
}

bool msp_usb_take_filter_config(uint8_t values[MSP_FILTER_CONFIG_SIZE])
{
    uint32_t expected = 1u;
    if (values == NULL ||
        !__atomic_compare_exchange_n(&filter_config_pending, &expected, 3u,
                                     false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        return false;
    }
    memcpy(values, filter_config_mailbox, sizeof(filter_config_mailbox));
    return true;
}

void msp_usb_complete_filter_config(bool applied)
{
    __atomic_store_n(&filter_config_pending, applied ? 4u : 0u, __ATOMIC_RELEASE);
}

bool msp_usb_take_board_alignment(int16_t values[3])
{
    uint32_t expected = 1u;
    if (values == NULL ||
        !__atomic_compare_exchange_n(&board_alignment_pending, &expected, 2u,
                                     false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
        return false;
    }
    memcpy(values, board_alignment_mailbox, sizeof(board_alignment_mailbox));
    /* Keep the slot reserved until Core 0 reports the actual apply result. */
    return true;
}

void msp_usb_complete_board_alignment(bool applied)
{
    /* Core 0 publishes only a result; Core 1 owns the MSP readback shadow. */
    __atomic_store_n(&board_alignment_pending, applied ? 3u : 4u, __ATOMIC_RELEASE);
}

void msp_usb_service_board_alignment_result(void)
{
    const uint32_t state = __atomic_load_n(&board_alignment_pending, __ATOMIC_ACQUIRE);
    if (state == 3u) {
        for (uint8_t axis = 0u; axis < 3u; ++axis)
            board_alignment_shadow[axis] = board_alignment_mailbox[axis];
        __atomic_store_n(&board_alignment_pending, 0u, __ATOMIC_RELEASE);
    } else if (state == 4u) {
        __atomic_store_n(&board_alignment_pending, 0u, __ATOMIC_RELEASE);
    }
}

void msp_usb_mark_pid_diag_consumed(void)
{
    __atomic_store_n(&pid_diag_stage, 2u, __ATOMIC_RELEASE);
}

void msp_usb_publish_pid_diag(const uint8_t result[3], const uint8_t readback[9])
{
    if (result == NULL || readback == NULL) return;
    bool all_ok = true;
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        __atomic_store_n(&pid_diag_result[axis], result[axis], __ATOMIC_RELAXED);
        if (result[axis] != 0u) all_ok = false;
    }
    for (uint8_t i = 0u; i < 9u; ++i)
        __atomic_store_n(&pid_diag_readback[i], readback[i], __ATOMIC_RELAXED);
    /* 3 = all axes accepted; 4 = at least one setter rejected its values. */
    __atomic_store_n(&pid_diag_stage, all_ok ? 3u : 4u, __ATOMIC_RELEASE);
}

bool msp_usb_take_pid_update(uint8_t values[9])
{
    if (values == NULL ||
        __atomic_load_n(&pid_update_pending, __ATOMIC_ACQUIRE) != 1u) {
        return false;
    }
    memcpy(values, pid_update_mailbox, 9u);
    __atomic_store_n(&pid_update_pending, 0u, __ATOMIC_RELEASE);
    return true;
}
bool msp_usb_request_config_save(void)
{
    uint32_t expected = 0u;
    return __atomic_compare_exchange_n(&config_save_state, &expected, 1u,
                                       false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

bool msp_usb_take_config_save_request(void)
{
    uint32_t expected = 1u;
    return __atomic_compare_exchange_n(&config_save_state, &expected, 2u,
                                       false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

void msp_usb_complete_config_save(bool saved)
{
    __atomic_store_n(&config_save_state, saved ? 3u : 4u, __ATOMIC_RELEASE);
}

bool msp_usb_wait_config_save(void)
{
    for (;;) {
        const uint32_t state = __atomic_load_n(&config_save_state, __ATOMIC_ACQUIRE);
        if (state == 3u || state == 4u) {
            __atomic_store_n(&config_save_state, 0u, __ATOMIC_RELEASE);
            return state == 3u;
        }
        tight_loop_contents();
    }
}

bool msp_usb_is_flash_safe_ready(void)
{
    return __atomic_load_n(&core1_flash_safe_ready, __ATOMIC_ACQUIRE);
}

void msp_usb_start_core1(void)
{
    usb_ready = false;
    multicore_launch_core1(msp_usb_core1);
}

bool msp_usb_is_ready(void)
{
    return usb_ready;
}
