#ifndef MSP_USB_H
#define MSP_USB_H
#include <stdbool.h>
#include <stdint.h>
#define MSP_SNAPSHOT_CHANNELS 16u
typedef struct {
    uint16_t rc_channels[MSP_SNAPSHOT_CHANNELS];
    uint16_t voltage_dv;
    uint16_t current_da;
    uint32_t capacity_mah;
    uint8_t remaining_pct;
    bool armed;
    bool imu_detected;
    bool calibration_valid;
    bool rc_connected;
} msp_snapshot_t;
/* Core 0 producer, Core 1 consumer. A full queue drops snapshots, never blocks Core 0. */
void msp_usb_publish_snapshot(const msp_snapshot_t *snapshot);
void msp_usb_start_core1(void);
bool msp_usb_is_ready(void);
#endif
