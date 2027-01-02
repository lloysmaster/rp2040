#ifndef ITERM_THROTTLE_H
#define ITERM_THROTTLE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool throttle_raised;
} iterm_throttle_state_t;

/*
 * Betaflight-style zero-throttle I-term policy.
 *
 * With Airmode enabled, throttle_raised latches after the activation threshold
 * is crossed while armed. It remains set until disarm. Before that point I is
 * reset; after it, low throttle alone does not erase I. At low throttle with
 * both roll and pitch sticks centered, the ground-protection reset still
 * applies.
 *
 * Without Airmode, low throttle always requests an I reset.
 */
static inline bool iterm_throttle_reset_required(
    iterm_throttle_state_t *state,
    bool armed,
    bool airmode_enabled,
    uint16_t throttle,
    uint16_t activation_threshold,
    uint16_t ground_throttle_threshold,
    uint16_t roll,
    uint16_t pitch,
    uint16_t channel_mid,
    uint16_t stick_deadband)
{
    if (state == 0) return true;

    if (!armed) {
        state->throttle_raised = false;
        return true;
    }

    if (!airmode_enabled) {
        state->throttle_raised = false;
        return throttle < ground_throttle_threshold;
    }

    if (throttle >= activation_threshold) {
        state->throttle_raised = true;
    }

    const uint16_t roll_delta = (roll > channel_mid)
        ? (uint16_t)(roll - channel_mid) : (uint16_t)(channel_mid - roll);
    const uint16_t pitch_delta = (pitch > channel_mid)
        ? (uint16_t)(pitch - channel_mid) : (uint16_t)(channel_mid - pitch);
    const bool sticks_centered =
        roll_delta <= stick_deadband && pitch_delta <= stick_deadband;
    const bool ground_idle =
        throttle < ground_throttle_threshold && sticks_centered;

    return !state->throttle_raised || ground_idle;
}

#endif
