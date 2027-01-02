#ifndef MSP_USB_H
#define MSP_USB_H
#include <stdbool.h>
#include <stdint.h>
#define MSP_SNAPSHOT_CHANNELS 16u
#define MSP_TUNING_CONFIG_SIZE 23u
#define MSP_FILTER_CONFIG_SIZE 13u
typedef struct {
    uint16_t rc_channels[MSP_SNAPSHOT_CHANNELS];
    uint16_t motor_output[4]; /* Core 0 DShot values, copied into the MSP snapshot. */
    uint32_t motor_rpm[4]; /* Last valid mechanical RPM from bidirectional DShot. */
    uint16_t voltage_dv;
    uint16_t current_da;
    uint32_t capacity_mah;
    uint8_t remaining_pct;
    bool armed;
    bool imu_detected;
    uint8_t imu_who_am_i;
    bool imu_healthy;
    bool calibration_valid;
    bool rc_connected;
    bool rc_link_stats_valid;
    uint8_t rc_link_quality; /* CRSF uplink LQ, 0..100 */
    bool dshot_ok;
    uint32_t arming_block_flags; /* PREARM_FLAG_* (diag/prearm.h); 0 si esta armado */
    uint8_t pid_legacy[15];
    int16_t attitude_roll_decideg;
    int16_t attitude_pitch_decideg;
    int16_t attitude_yaw_deg;
    int16_t attitude_quaternion[4]; /* Q15 W,X,Y,Z in Betaflight's attitude convention. */
    int16_t raw_imu[9];
    uint16_t dynamic_notch_candidate_dhz[3];
    uint16_t dynamic_notch_center_dhz[3];
    uint8_t dynamic_notch_active_mask;
    uint16_t gyro_lpf1_hz, gyro_lpf2_hz, dterm_lpf_hz;
    uint16_t dynamic_notch_q_x100, dynamic_notch_min_hz, dynamic_notch_max_hz;
    uint16_t pid_ff_gain_milli[3];
    uint16_t pid_ff_limit[3];
    uint16_t pid_iterm_relax_rate_dhz[3];
    uint16_t pid_i_gain_boost_milli[3];
    uint8_t pid_iterm_relax_mask;
    uint16_t rc_base_rate_dps;
    uint8_t rc_rate_percent;
    uint8_t rc_expo_percent;
    uint8_t rc_super_rate_percent[3];
    uint16_t anti_gravity_config_boost_milli;
    uint16_t anti_gravity_throttle_delta;
    uint16_t anti_gravity_decay_ms;
    bool anti_gravity_enabled;
} msp_snapshot_t;
typedef enum {
    MSP_DSHOTPROG_IDLE = 0u,
    MSP_DSHOTPROG_QUEUED = 1u,
    MSP_DSHOTPROG_RUNNING = 2u,
    MSP_DSHOTPROG_COMPLETE = 3u,
    MSP_DSHOTPROG_FAILED = 4u,
    MSP_DSHOTPROG_REJECTED = 5u
} msp_dshotprog_status_t;

typedef enum {
    MSP_USB_PASSTHROUGH_IDLE = 0u,
    MSP_USB_PASSTHROUGH_REQUESTED = 1u,
    MSP_USB_PASSTHROUGH_ENTERING = 2u,
    MSP_USB_PASSTHROUGH_ACTIVE = 3u,
    MSP_USB_PASSTHROUGH_EXIT_REQUESTED = 4u,
    MSP_USB_PASSTHROUGH_EXITING = 5u,
    MSP_USB_PASSTHROUGH_RESTORED = 6u,
    MSP_USB_PASSTHROUGH_REJECTED = 7u,
    MSP_USB_PASSTHROUGH_RESTORE_FAILED = 8u
} msp_usb_passthrough_state_t;

/* Core 0 owns the DShot/PIO transition; Core 1 owns the USB 4-Way protocol. */
bool msp_usb_claim_passthrough_request(void);
bool msp_usb_claim_passthrough_exit(void);
uint32_t msp_usb_get_passthrough_state(void);
void msp_usb_set_passthrough_state(msp_usb_passthrough_state_t state);

/* Core 0 producer, Core 1 consumer. A full queue drops snapshots, never blocks Core 0. */
void msp_usb_publish_snapshot(const msp_snapshot_t *snapshot);
bool msp_usb_take_pid_update(uint8_t values[9]);
/* Core 0 publishes the result of the last consumed MSP_SET_PID request. */
void msp_usb_mark_pid_diag_consumed(void);
void msp_usb_publish_pid_diag(const uint8_t result[3], const uint8_t readback[9]);
/* MSP_SET_RC_TUNING mailbox: first five Betaflight rate fields, Core 1 -> Core 0. */
bool msp_usb_take_rate_update(uint8_t values[5]);
/* Unified advanced tuning mailbox: FF, I-term Relax and Anti-Gravity (23 bytes). */
bool msp_usb_take_tuning_config(uint8_t values[MSP_TUNING_CONFIG_SIZE]);
/* Report Core-0 apply result; Core 1 releases only after a matching runtime snapshot. */
void msp_usb_complete_tuning_config(bool applied);
bool msp_usb_take_filter_config(uint8_t values[MSP_FILTER_CONFIG_SIZE]);
/* Board-alignment update, consumed by Core 0; complete only after actual apply. */
bool msp_usb_take_board_alignment(int16_t values[3]);
void msp_usb_complete_board_alignment(bool applied);
void msp_usb_service_board_alignment_result(void);
void msp_usb_complete_filter_config(bool applied);
/* MSP_SET_MOTOR mailbox: external PWM values 1000..2000, Core 1 -> Core 0. */
bool msp_usb_take_motor_test(uint16_t values[4]);
/* ESC command mailbox: legacy private CLI bridge and standard MSP2_SEND_DSHOT_COMMAND; motor 0..3 or 255=all. */
bool msp_usb_take_motor_direction(uint8_t *motor, uint8_t *direction_command, bool *save);
void msp_usb_set_dshotprog_status(msp_dshotprog_status_t status);
bool msp_usb_is_connected(void);
/* Timestamp of the Core 1 service loop, used by Core 0 as a fail-stop watchdog. */
uint32_t msp_usb_get_heartbeat_us(void);
/* Core-1 MSP_EEPROM_WRITE request, completed by Core 0 after Flash verification. */
bool msp_usb_take_config_save_request(void);
void msp_usb_complete_config_save(bool saved);
bool msp_usb_request_config_save(void);
bool msp_usb_wait_config_save(void);
bool msp_usb_is_flash_safe_ready(void);
void msp_usb_start_core1(void);
bool msp_usb_is_ready(void);
/* Diagnostic-only text mailbox. Isolated diagnostic builds stream it as CDC text. */
bool msp_usb_diag_write(const char *text);
/* Core 0 publishes one compact IMU FIFO report; Core 1 formats and queues CDC text. */
bool msp_usb_diag_publish_imu_fifo(const uint32_t values[389]);
#endif
