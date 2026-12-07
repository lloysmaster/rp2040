#ifndef RPM_FILTER_H
#define RPM_FILTER_H

// Filtro RPM del giroscopio en punto fijo (señal Q16.16, coeficientes Q2.30).
// Un notch por motor y armónico, aplicado a cada eje. Los coeficientes dependen
// solo de (motor, armónico), así que se calculan una vez y se comparten entre
// los tres ejes. En cada llamada a rpm_filter_update() se recalculan hasta
// RPM_FILTER_UPDATES_PER_CALL notches (round-robin), así el costo de seno/coseno
// está acotado por iteración del bucle.
//
// Uso:
//   rpm_filter_init(&f, LOOP_FREQ_HZ, 5.0f, 100.0f);
//   rpm_filter_set_harmonic_q(&f, 0, 3.0f);   // opcional: Q distinto por armónico
//   cada iteración:  rpm_filter_set_motor_hz(&f, m, rpm_mecanico / 60.0f)  (o 0 si no hay dato)
//                    rpm_filter_update(&f);
//                    v = rpm_filter_apply(&f, eje, v);

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "control/gyro_filter.h"

#define RPM_FILTER_MOTORS     4
#define RPM_FILTER_HARMONICS  3
#define RPM_FILTER_AXES       3
#define RPM_FILTER_MAX_FRAC   0.45f   // fraccion de fs: por encima el notch se desactiva
#define RPM_FILTER_HYST_HZ    2.0f    // no se recalcula si la frecuencia se movio menos (sin/cos en float por software son caros)

// Notches recalculados por llamada. Con 12 notches y 1 por ciclo, cada notch se
// actualiza cada 12 ciclos (6 ms a 2 kHz): en un golpe de gas el motor se mueve
// mas rapido que eso y el notch queda desfasado del pico. Con 2 la latencia
// baja a 3 ms. La histeresis evita que esto cueste algo en crucero.
#ifndef RPM_FILTER_UPDATES_PER_CALL
#define RPM_FILTER_UPDATES_PER_CALL 2
#endif

// Notch con b2 = b0 y a1 = b1: solo 3 coeficientes distintos.
typedef struct {
    int32_t b0, b1, a2;
    float hz;      // frecuencia con la que se calcularon
    bool active;
} rpm_notch_coef_t;

typedef struct {
    q16_16 x1, x2, y1, y2;
    uint32_t err;
    bool primed;
} rpm_notch_state_t;

typedef struct {
    float fs_hz, min_hz;
    float q[RPM_FILTER_HARMONICS];       // Q de cada armonico
    float motor_hz[RPM_FILTER_MOTORS];   // frecuencia mecanica (rpm / 60); <= 0 = sin dato
    rpm_notch_coef_t coef[RPM_FILTER_MOTORS][RPM_FILTER_HARMONICS];
    rpm_notch_state_t st[RPM_FILTER_AXES][RPM_FILTER_MOTORS][RPM_FILTER_HARMONICS];
    uint8_t next;                        // proximo notch a recalcular
} rpm_filter_t;

static inline void rpm_filter_init(rpm_filter_t *f, float fs_hz, float q, float min_hz) {
    f->fs_hz = fs_hz;
    f->min_hz = min_hz;
    f->next = 0;
    for (int h = 0; h < RPM_FILTER_HARMONICS; ++h) {
        f->q[h] = q;
    }
    for (int m = 0; m < RPM_FILTER_MOTORS; ++m) {
        f->motor_hz[m] = 0.0f;
        for (int h = 0; h < RPM_FILTER_HARMONICS; ++h) {
            f->coef[m][h].b0 = f->coef[m][h].b1 = f->coef[m][h].a2 = 0;
            f->coef[m][h].hz = 0.0f;
            f->coef[m][h].active = false;
            for (int a = 0; a < RPM_FILTER_AXES; ++a) {
                f->st[a][m][h].primed = false;
            }
        }
    }
}

// harmonic: 0 = fundamental (giro del rotor, desbalance), 1 = 2x (paso de pala
// en una bipala), 2 = 3x.
static inline void rpm_filter_set_harmonic_q(rpm_filter_t *f, uint8_t harmonic, float q) {
    if (harmonic < RPM_FILTER_HARMONICS && q > 0.0f) {
        f->q[harmonic] = q;
    }
}

static inline void rpm_filter_set_motor_hz(rpm_filter_t *f, uint8_t motor, float mech_hz) {
    if (motor < RPM_FILTER_MOTORS) {
        f->motor_hz[motor] = (isfinite(mech_hz) && mech_hz > 0.0f) ? mech_hz : 0.0f;
    }
}

static inline void rpm_filter_deactivate(rpm_filter_t *f, int m, int h) {
    f->coef[m][h].active = false;
    f->coef[m][h].hz = 0.0f;
    for (int a = 0; a < RPM_FILTER_AXES; ++a) {
        f->st[a][m][h].primed = false;   // al reactivarse arranca sin transitorio
    }
}

static inline void rpm_filter_update_one(rpm_filter_t *f) {
    const int idx = f->next;
    f->next = (uint8_t)((idx + 1) % (RPM_FILTER_MOTORS * RPM_FILTER_HARMONICS));
    const int m = idx / RPM_FILTER_HARMONICS;
    const int h = idx % RPM_FILTER_HARMONICS;

    const float hz = f->motor_hz[m] * (float)(h + 1);
    if (hz < f->min_hz || hz > RPM_FILTER_MAX_FRAC * f->fs_hz) {
        if (f->coef[m][h].active) rpm_filter_deactivate(f, m, h);
        return;
    }
    rpm_notch_coef_t *c = &f->coef[m][h];
    if (c->active && fabsf(hz - c->hz) < RPM_FILTER_HYST_HZ) return;

    const float w = 2.0f * FILT_PI_F * hz / f->fs_hz;
    const float cw = cosf(w);
    const float alpha = sinf(w) / (2.0f * f->q[h]);
    const float a0 = 1.0f + alpha;
    c->b0 = filt_q30(1.0f / a0);
    c->b1 = filt_q30(-2.0f * cw / a0);   // |b1| < 2: entra en Q2.30
    c->a2 = filt_q30((1.0f - alpha) / a0);
    c->hz = hz;
    c->active = true;
}

static inline void rpm_filter_update(rpm_filter_t *f) {
    for (int i = 0; i < RPM_FILTER_UPDATES_PER_CALL; ++i) {
        rpm_filter_update_one(f);
    }
}

// y = b0*(x + x2) + b1*(x1 - y1) - a2*y2   (equivale al biquad notch completo)
static inline q16_16 rpm_notch_apply(const rpm_notch_coef_t *c, rpm_notch_state_t *s, q16_16 x) {
    if (!s->primed) {
        // Ganancia en DC = 1: arrancar con el estado estacionario de la entrada actual
        s->x1 = s->x2 = s->y1 = s->y2 = x;
        s->err = 0;
        s->primed = true;
    }
    int64_t acc = s->err;
    acc += (int64_t)c->b0 * (x + s->x2);
    acc += (int64_t)c->b1 * (s->x1 - s->y1);
    acc -= (int64_t)c->a2 * s->y2;

    const q16_16 y = (q16_16)(acc >> 30);
    s->err = (uint32_t)acc & (FILT_ONE_Q30 - 1);
    s->x2 = s->x1;
    s->x1 = x;
    s->y2 = s->y1;
    s->y1 = y;
    return y;
}

static inline q16_16 rpm_filter_apply(rpm_filter_t *f, uint8_t axis, q16_16 x) {
    if (axis >= RPM_FILTER_AXES) return x;
    for (int m = 0; m < RPM_FILTER_MOTORS; ++m) {
        for (int h = 0; h < RPM_FILTER_HARMONICS; ++h) {
            if (f->coef[m][h].active) {
                x = rpm_notch_apply(&f->coef[m][h], &f->st[axis][m][h], x);
            }
        }
    }
    return x;
}

#endif // RPM_FILTER_H