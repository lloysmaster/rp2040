#ifndef PREARM_H
#define PREARM_H

// Condiciones de armado en un solo lugar. Lo usan main.c y los mains de
// diagnostico, asi lo que se ve en la telemetria es exactamente lo que decide
// el armado real.

#include <stdbool.h>
#include <stdint.h>
#include "config/config.h"

typedef enum {
    PREARM_NONE = 0,      // nada bloquea el armado
    PREARM_NO_RC,         // sin enlace con el receptor
    PREARM_IMU,           // IMU sin datos (DRDY no llega)
    PREARM_CAL,           // calibracion del giro rechazada
    PREARM_DSHOT,         // dshot_init() fallo
    PREARM_SWITCH_HIGH,   // switch de armado alto: hay que verlo bajo primero
    PREARM_THROTTLE       // throttle no esta abajo
} prearm_reason_t;

typedef struct {
    bool rc_connected;
    bool imu_ok;
    bool cal_ok;
    bool dshot_ok;
    bool arm_switch;       // switch de armado activado
    bool throttle_low;
    bool switch_seen_low;  // se vio el switch abajo desde el arranque / ultima falla
} prearm_in_t;

static inline prearm_reason_t prearm_check(const prearm_in_t *in) {
    if (!in->rc_connected) return PREARM_NO_RC;
    if (!in->imu_ok)       return PREARM_IMU;
    if (!in->cal_ok)       return PREARM_CAL;
    if (!in->dshot_ok)     return PREARM_DSHOT;
    if (in->arm_switch) {
        if (!in->switch_seen_low) return PREARM_SWITCH_HIGH;
        if (!in->throttle_low)    return PREARM_THROTTLE;
    }
    return PREARM_NONE;
}

// Todos los motivos que bloquean el armado a la vez (prearm_check solo
// devuelve el primero). Es la fuente de los "arming disable flags" de MSP.
// Nulo si y solo si prearm_check() devuelve PREARM_NONE.
typedef enum {
    PREARM_FLAG_NO_RC       = 1u << 0,
    PREARM_FLAG_IMU         = 1u << 1,
    PREARM_FLAG_CAL         = 1u << 2,
    PREARM_FLAG_DSHOT       = 1u << 3,
    PREARM_FLAG_SWITCH_HIGH = 1u << 4,
    PREARM_FLAG_THROTTLE    = 1u << 5,
    // No sale de prearm_check: lo agrega main.c cuando un ESC no responde.
    PREARM_FLAG_ESC_SILENT  = 1u << 6
} prearm_flag_t;

static inline uint32_t prearm_flags(const prearm_in_t *in) {
    uint32_t flags = 0u;
    if (!in->rc_connected) flags |= PREARM_FLAG_NO_RC;
    if (!in->imu_ok)       flags |= PREARM_FLAG_IMU;
    if (!in->cal_ok)       flags |= PREARM_FLAG_CAL;
    if (!in->dshot_ok)     flags |= PREARM_FLAG_DSHOT;
    if (in->arm_switch) {
        if (!in->switch_seen_low) flags |= PREARM_FLAG_SWITCH_HIGH;
        if (!in->throttle_low)    flags |= PREARM_FLAG_THROTTLE;
    }
    return flags;
}

// Maximo 15 caracteres: es el limite del campo de modo de vuelo de CRSF.
static inline const char *prearm_text(prearm_reason_t r, bool armed) {
    if (armed) return "ARMED";
    switch (r) {
        case PREARM_NONE:        return "READY";
        case PREARM_NO_RC:       return "NO RC";
        case PREARM_IMU:         return "IMU FAULT";
        case PREARM_CAL:         return "NO CALIB";
        case PREARM_DSHOT:       return "DSHOT FAIL";
        case PREARM_SWITCH_HIGH: return "ARM SW HIGH";
        case PREARM_THROTTLE:    return "THR NOT LOW";
        default:                 return "?";
    }
}

#endif // PREARM_H
