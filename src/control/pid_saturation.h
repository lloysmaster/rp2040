#ifndef PID_SATURATION_H
#define PID_SATURATION_H

#include <stdint.h>

/*
 * Convert one axis' directional mixer flags into the PID anti-windup
 * direction. If contradictory flags are present, positive takes precedence;
 * normal mixer output should never set both directions for the same axis.
 */
static inline int8_t pid_saturation_direction(uint8_t mask,
                                               uint8_t positive_flag,
                                               uint8_t negative_flag)
{
    if ((mask & positive_flag) != 0u) return 1;
    if ((mask & negative_flag) != 0u) return -1;
    return 0;
}

#endif
