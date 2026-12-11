#ifndef MOTOR_CHECK_H
#define MOTOR_CHECK_H

// Comprobación de ESC y motores con la telemetría de DShot bidireccional.
//  - Desarmado: los 4 ESC tienen que estar respondiendo para permitir armar.
//  - Recién armado: los motores quedan en ralentí hasta que los 4 informan que
//    giran. Si alguno no lo hace a tiempo, hay que desarmar.
// Solo actúa en el momento de armar: nunca corta motores ya liberados.

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_CHECK_ALIVE_US     100000u   // sin respuesta en este tiempo = ESC caído
#define MOTOR_CHECK_SPIN_US      300000u   // girando sin cortes para dar por bueno
#define MOTOR_CHECK_TIMEOUT_US  1500000u
#define MOTOR_CHECK_MIN_RPM         600u

typedef struct {
    uint32_t last_reply_us[4];
    uint32_t last_rpm[4];
    bool     replied[4];
    uint32_t armed_us;
    uint32_t spin_since_us;
    bool     spinning;
    bool     released;     // true = los 4 giran, se puede obedecer al mixer
} motor_check_t;

// Llamar en cada ciclo por motor; ok = llegó una respuesta válida del ESC.
static inline void motor_check_reply(motor_check_t *c, int m, bool ok, uint32_t rpm, uint32_t now) {
    if (!ok) return;
    c->replied[m] = true;
    c->last_reply_us[m] = now;
    c->last_rpm[m] = rpm;
}

// Primer motor (1..4) cuyo ESC no responde, o 0 si responden todos.
static inline int motor_check_silent(const motor_check_t *c, uint32_t now) {
    for (int m = 0; m < 4; ++m) {
        if (!c->replied[m] || now - c->last_reply_us[m] > MOTOR_CHECK_ALIVE_US) return m + 1;
    }
    return 0;
}

static inline void motor_check_arm(motor_check_t *c, uint32_t now) {
    c->armed_us = now;
    c->spinning = false;
    c->released = false;
    for (int m = 0; m < 4; ++m) c->last_rpm[m] = 0;   // descartar lecturas viejas
}

// Llamar mientras esté armado y no liberado. Devuelve 0 si todo va bien, o el
// motor (1..4) que no arrancó: en ese caso hay que desarmar.
static inline int motor_check_spin(motor_check_t *c, bool throttle_low, uint32_t now) {
    if (c->released) return 0;
    int bad = motor_check_silent(c, now);
    for (int m = 0; m < 4 && !bad; ++m) {
        if (c->last_rpm[m] < MOTOR_CHECK_MIN_RPM) bad = m + 1;
    }
    if (!bad) {
        if (!c->spinning) { c->spinning = true; c->spin_since_us = now; }
        // Con el throttle arriba no se libera: evitaría un salto de golpe
        if (now - c->spin_since_us >= MOTOR_CHECK_SPIN_US && throttle_low) c->released = true;
        return 0;
    }
    c->spinning = false;
    return (now - c->armed_us >= MOTOR_CHECK_TIMEOUT_US) ? bad : 0;
}

#endif
