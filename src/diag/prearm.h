#ifndef PREARM_H
#define PREARM_H

// Condiciones de armado en un solo lugar. Lo usan main.c y los mains de
// diagnostico, asi lo que se ve en la telemetria es exactamente lo que decide
// el armado real.

#include <stdbool.h>
#include <stdint.h>

// El switch de armado cuenta como "activado" por encima de este valor CRSF.
#ifndef PREARM_ARM_SWITCH_MIN
#define PREARM_ARM_SWITCH_MIN 1500
#endif

// Throttle "bajo": valor CRSF por debajo de este umbral. OJO: CRSF mapea
// 988 us -> 172 pero 1000 us -> ~191. Si tu radio entrega 1000 us con el stick
// abajo, el valor es ~191 y con 175 NUNCA arma. El diag 1 muestra el valor real.
#ifndef PREARM_THROTTLE_MAX
#define PREARM_THROTTLE_MAX 175
#endif

// 1 = no arma si la calibracion del giro del arranque fue rechazada.
#ifndef PREARM_REQUIRE_CAL
#define PREARM_REQUIRE_CAL 1
#endif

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
