#ifndef GYRO_FILTER_H
#define GYRO_FILTER_H

// Filtros en punto fijo para el giroscopio: señal en Q16.16, coeficientes en Q2.30.
// El float se usa solo al calcular coeficientes (init o cambio de frecuencia).
// Requisitos: 0 < frecuencia < fs/2, q > 0, |señal| < 2^24 en Q16.16 (256 rad/s).

#include <math.h>
#include <stdint.h>
#include "math/fixed_point.h"

#define FILT_ONE_Q30 (1 << 30)
#define FILT_PI_F    3.14159265359f

static inline int32_t filt_q30(float v) {
    return (int32_t)lrintf(v * (float)FILT_ONE_Q30);
}

// ---------- PT1 (paso bajo de primer orden) ----------
typedef struct {
    int32_t k;
    q16_16 y;
} pt1_t;

static inline void pt1_init(pt1_t *f, float cutoff_hz, float fs_hz) {
    const float w = 2.0f * FILT_PI_F * cutoff_hz / fs_hz;
    f->k = filt_q30(w / (1.0f + w)); // mismo alpha que dt / (rc + dt)
    f->y = 0;
}

static inline q16_16 pt1_apply(pt1_t *f, q16_16 x) {
    const int64_t step = (int64_t)f->k * (x - f->y);
    f->y += (int32_t)((step + (1 << 29)) >> 30);
    return f->y;
}

// ---------- Biquad (forma directa I, con realimentación del error) ----------
typedef struct {
    int32_t b0, b1, b2, a1, a2;
    q16_16 x1, x2, y1, y2;
    uint32_t err; // fracción descartada en la muestra anterior
} biquad_t;

static inline void biquad_reset(biquad_t *f) {
    f->x1 = f->x2 = f->y1 = f->y2 = 0;
    f->err = 0;
}

// Cambian solo los coeficientes: se puede mover un notch sin borrar el estado.
static inline void biquad_set_lowpass(biquad_t *f, float cutoff_hz, float fs_hz) {
    const float w = 2.0f * FILT_PI_F * cutoff_hz / fs_hz;
    const float c = cosf(w);
    const float alpha = sinf(w) / (2.0f * 0.70710678f); // Butterworth
    const float a0 = 1.0f + alpha;
    f->b0 = filt_q30((1.0f - c) * 0.5f / a0);
    f->b1 = filt_q30((1.0f - c) / a0);
    f->b2 = f->b0;
    f->a1 = filt_q30(-2.0f * c / a0);
    f->a2 = filt_q30((1.0f - alpha) / a0);
}

static inline void biquad_set_notch(biquad_t *f, float center_hz, float q, float fs_hz) {
    const float w = 2.0f * FILT_PI_F * center_hz / fs_hz;
    const float c = cosf(w);
    const float alpha = sinf(w) / (2.0f * q);
    const float a0 = 1.0f + alpha;
    f->b0 = filt_q30(1.0f / a0);
    f->b1 = filt_q30(-2.0f * c / a0);
    f->b2 = f->b0;
    f->a1 = f->b1;
    f->a2 = filt_q30((1.0f - alpha) / a0);
}

static inline q16_16 biquad_apply(biquad_t *f, q16_16 x) {
    int64_t acc = f->err;
    acc += (int64_t)f->b0 * x;
    acc += (int64_t)f->b1 * f->x1;
    acc += (int64_t)f->b2 * f->x2;
    acc -= (int64_t)f->a1 * f->y1;
    acc -= (int64_t)f->a2 * f->y2;

    const q16_16 y = (q16_16)(acc >> 30);
    f->err = (uint32_t)acc & (FILT_ONE_Q30 - 1);

    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

#endif // GYRO_FILTER_H