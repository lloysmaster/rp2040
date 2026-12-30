#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif

#define pid_t fc_pid_t
#include "control/pid.h"
#include "control/pid_saturation.h"
#undef pid_t
#include "config/config.h"
#include "control/iterm_throttle.h"

/* Compile the production mixer with only its RP2040 DShot/platform header stubbed. */
#define ATTITUDE_H
typedef struct { int32_t roll_output, pitch_output, yaw_output, throttle; bool enabled; } attitude_cmd_t;
#include "control/mixer.h"
#define DSHOT_H
#include "../../src/control/mixer.c"

#define AXES 3u
#define ITERATIONS 250000u
#define BLOCK_SAMPLES 1000u
#define BLOCK_COUNT (ITERATIONS / BLOCK_SAMPLES)
#define NOMINAL_DT_S (1.0f / (float)LOOP_FREQ_HZ)

static float sample_dt_s(uint32_t n)
{
    /* Deterministic +/-5 us jitter around the firmware's nominal 500 us. */
    const int32_t dt_us = 500 + (int32_t)(n % 11u) - 5;
    return (float)dt_us * 1.0e-6f;
}

typedef struct {
    const char *name;
    float kp[AXES], ki[AXES], kd[AXES], kff[AXES];
    float max_output[AXES], max_i[AXES], max_ff[AXES];
    int relax;
    float relax_rate;
    float i_boost;
    unsigned pattern;
} scenario_t;

typedef struct {
    double elapsed_ms;
    double block_min_ms, block_max_ms, block_mean_ms, block_stddev_ms;
    double block_p95_ms, block_p99_ms;
    double output_sum;
    double output_sq_sum;
    double p_sq_sum, i_sq_sum, d_sq_sum, ff_sq_sum;
    double reconstruction_error_sq_sum;
    float reconstruction_error_abs_max;
    float p_abs_max, i_abs_max, d_abs_max, ff_abs_max;
    float output_min;
    float output_max;
    uint32_t output_clamps;
    uint32_t non_finite;
    uint32_t state_non_finite;
    uint32_t changed_outputs;
    float last_output[AXES];
} result_t;

static double now_ns(void)
{
#ifdef _WIN32
    LARGE_INTEGER counter, frequency;
    QueryPerformanceCounter(&counter);
    QueryPerformanceFrequency(&frequency);
    return (double)counter.QuadPart * 1.0e9 / (double)frequency.QuadPart;
#else
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return (double)ts.tv_sec * 1.0e9 + (double)ts.tv_nsec;
#endif
}

static uint32_t rng_state = 0x6D2B79F5u;

static uint32_t next_u32(void)
{
    /* Fixed-seed xorshift: same input sequence on every run/platform. */
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static int32_t host_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * Inputs are deliberately quantized to Q16.16 before entering the production
 * PID routine, matching the firmware's gyro measurement representation.
 */
static void make_inputs(unsigned pattern, uint32_t n, unsigned axis,
                        float *setpoint, float *measurement, q16_16 *measurement_q)
{
    int32_t m_q = 0;
    int32_t sp_milli = 0;
    const int32_t phase = (int32_t)((n + axis * 173u) % 2000u);

    switch (pattern) {
    case 0: /* quiet / zero error */
        m_q = (int32_t)(axis * 11u);
        sp_milli = 0;
        break;
    case 1: /* small quantized disturbances */
        m_q = (int32_t)(next_u32() % 1311u) - 655;
        sp_milli = (int32_t)(next_u32() % 21u) - 10;
        break;
    case 2: /* wide gyro and setpoint range */
        m_q = (int32_t)(next_u32() % 655361u) - 327680;
        sp_milli = (int32_t)(next_u32() % 12001u) - 6000;
        break;
    case 3: /* deterministic oscillation */
        m_q = ((phase < 1000) ? phase : (1999 - phase)) * 180 - 90000;
        sp_milli = ((phase < 1000) ? 1 : -1) * (int32_t)(axis + 1u) * 2500;
        break;
    case 4: /* abrupt RC setpoint steps to exercise FF and I-term relax */
        m_q = (int32_t)(next_u32() % 32769u) - 16384;
        sp_milli = ((n / 200u) & 1u) ? 1000 : -1000;
        break;
    case 5: /* sustained error to exercise I-term and output limiting */
        m_q = (int32_t)(axis + 1u) * 2500;
        sp_milli = (axis == 1u) ? -20000 : 20000;
        break;
    default:
        m_q = (int32_t)(next_u32() % 262145u) - 131072;
        sp_milli = (int32_t)(next_u32() % 16001u) - 8000;
        break;
    }

    m_q = host_clamp_i32(m_q, -1310720, 1310720); /* +/-20 rad/s */
    *measurement_q = (q16_16)m_q;
    *measurement = (float)m_q * (1.0f / 65536.0f);
    *setpoint = (float)sp_milli * 0.001f;
}

static void init_axis(fc_pid_t *pid, const scenario_t *s, unsigned axis)
{
    pid_init(pid, s->kp[axis], s->ki[axis], s->kd[axis],
             s->max_output[axis], s->max_i[axis]);
    pid_set_ff(pid, s->kff[axis], s->max_ff[axis]);
    pid_set_iterm_relax(pid, s->relax != 0, s->relax_rate);
    pid_set_i_gain_boost(pid, s->i_boost);
}

static void sort_doubles(double *values, unsigned count)
{
    for (unsigned i = 1; i < count; ++i) {
        const double value = values[i];
        unsigned j = i;
        while (j > 0u && values[j - 1u] > value) {
            values[j] = values[j - 1u];
            --j;
        }
        values[j] = value;
    }
}

static result_t run_scenario(const scenario_t *s)
{
    fc_pid_t pids[AXES];
    result_t r = {0};
    r.output_min = INFINITY;
    r.output_max = -INFINITY;
    for (unsigned a = 0; a < AXES; ++a) init_axis(&pids[a], s, a);

    /* Warm up math/runtime paths; do not include this in reported time. */
    for (uint32_t n = 0; n < 10000u; ++n) {
        const float dt_s = sample_dt_s(n);
        const float d_scale_hz = 1.0f / dt_s; /* shared by all three axes */
        for (unsigned a = 0; a < AXES; ++a) {
            float sp, measurement;
            q16_16 mq;
            make_inputs(s->pattern, n, a, &sp, &measurement, &mq);
            (void)pid_update_fixed(&pids[a], sp, measurement, mq, dt_s, d_scale_hz);
        }
    }
    for (unsigned a = 0; a < AXES; ++a) {
        pid_reset(&pids[a]);
        /* pid_reset clears the runtime I-gain multiplier; restore scenario config. */
        pid_set_i_gain_boost(&pids[a], s->i_boost);
    }

    double block_ms[BLOCK_COUNT];
    const double start = now_ns();
    for (uint32_t block = 0; block < BLOCK_COUNT; ++block) {
        const double block_start = now_ns();
        const uint32_t first_n = block * BLOCK_SAMPLES;
        for (uint32_t offset = 0; offset < BLOCK_SAMPLES; ++offset) {
            const uint32_t n = first_n + offset;
            const float dt_s = sample_dt_s(n);
            const float d_scale_hz = 1.0f / dt_s; /* one reciprocal per control sample */
            for (unsigned a = 0; a < AXES; ++a) {
                float sp, measurement;
                q16_16 mq;
                make_inputs(s->pattern, n, a, &sp, &measurement, &mq);
                const float out = pid_update_fixed(&pids[a], sp, measurement, mq,
                                                   dt_s, d_scale_hz);
                const float p_term = pids[a].kp * (sp - measurement);
                const float i_term = pids[a].ki * pids[a].integral;
                const float d_term = -pids[a].kd *
                    ((float)pids[a].d_lpf[1].y * (1.0f / 65536.0f)) * d_scale_hz;
                float ff_term = pids[a].kff * pids[a].ff_filtered;
                if (ff_term > pids[a].max_ff_term) ff_term = pids[a].max_ff_term;
                else if (ff_term < -pids[a].max_ff_term) ff_term = -pids[a].max_ff_term;
                r.p_sq_sum += (double)p_term * p_term;
                r.i_sq_sum += (double)i_term * i_term;
                r.d_sq_sum += (double)d_term * d_term;
                r.ff_sq_sum += (double)ff_term * ff_term;
                if (fabsf(p_term) > r.p_abs_max) r.p_abs_max = fabsf(p_term);
                if (fabsf(i_term) > r.i_abs_max) r.i_abs_max = fabsf(i_term);
                if (fabsf(d_term) > r.d_abs_max) r.d_abs_max = fabsf(d_term);
                if (fabsf(ff_term) > r.ff_abs_max) r.ff_abs_max = fabsf(ff_term);
                /* Rebuild the exact pre-output-clamp sum from production PID state. */
                const float reconstructed = p_term + i_term + d_term + ff_term;
                const float expected_out = reconstructed > pids[a].max_output ? pids[a].max_output :
                    (reconstructed < -pids[a].max_output ? -pids[a].max_output : reconstructed);
                const float reconstruction_error = fabsf(out - expected_out);
                r.reconstruction_error_sq_sum += (double)reconstruction_error * reconstruction_error;
                if (reconstruction_error > r.reconstruction_error_abs_max)
                    r.reconstruction_error_abs_max = reconstruction_error;
                if (reconstructed > pids[a].max_output || reconstructed < -pids[a].max_output)
                    ++r.output_clamps;
                if (!isfinite(out) || !isfinite(reconstructed)) ++r.non_finite;
                if (out != r.last_output[a]) ++r.changed_outputs;
                r.last_output[a] = out;
                if (out < r.output_min) r.output_min = out;
                if (out > r.output_max) r.output_max = out;
                r.output_sum += (double)out;
                r.output_sq_sum += (double)out * (double)out;
            }
        }
        const double block_end = now_ns();
        block_ms[block] = (block_end - block_start) * 1.0e-6;
    }
    const double end = now_ns();
    r.elapsed_ms = (end - start) * 1.0e-6;
    r.block_min_ms = r.block_max_ms = block_ms[0];
    double block_sum = 0.0, block_sq_sum = 0.0;
    for (unsigned i = 0; i < BLOCK_COUNT; ++i) {
        if (block_ms[i] < r.block_min_ms) r.block_min_ms = block_ms[i];
        if (block_ms[i] > r.block_max_ms) r.block_max_ms = block_ms[i];
        block_sum += block_ms[i];
        block_sq_sum += block_ms[i] * block_ms[i];
    }
    r.block_mean_ms = block_sum / (double)BLOCK_COUNT;
    r.block_stddev_ms = sqrt(block_sq_sum / (double)BLOCK_COUNT -
                             r.block_mean_ms * r.block_mean_ms);
    sort_doubles(block_ms, BLOCK_COUNT);
    r.block_p95_ms = block_ms[(BLOCK_COUNT * 95u) / 100u];
    r.block_p99_ms = block_ms[(BLOCK_COUNT * 99u) / 100u];

    for (unsigned a = 0; a < AXES; ++a) {
        if (!isfinite(pids[a].integral) ||
            !isfinite(pids[a].ff_filtered) ||
            !isfinite(pids[a].iterm_relax_hold_s))
            ++r.state_non_finite;
    }
    return r;
}

static unsigned safety_tests_passed = 0u;
static unsigned safety_tests_failed = 0u;

#define SAFETY_CHECK(condition, label) do { \
    if (condition) { printf("  PASS: %s\n", label); ++safety_tests_passed; } \
    else { printf("  FAIL: %s\n", label); ++safety_tests_failed; } \
} while (0)


/*
 * Independent mixer oracle: reconstruct delivered roll/pitch/yaw components
 * from final motor commands. A common throttle offset cancels in projections.
 */
static uint8_t mixer_expected_saturation(const attitude_cmd_t *command,
                                         const mixer_output_t *mixed)
{
    const int32_t rp = mixed->motor[0] + mixed->motor[1] -
                       mixed->motor[2] - mixed->motor[3];
    const int32_t pp = mixed->motor[0] - mixed->motor[1] +
                       mixed->motor[2] - mixed->motor[3];
    const int32_t yp_raw = mixed->motor[0] - mixed->motor[1] -
                           mixed->motor[2] + mixed->motor[3];
    const int32_t yp = MIXER_YAW_CW_DIAGONAL_M1_M4 ? yp_raw : -yp_raw;
    const int32_t rl = 4 * command->roll_output - rp;
    const int32_t pl = 4 * command->pitch_output - pp;
    const int32_t yl = 4 * command->yaw_output - yp;
    const int32_t db = 4;
    uint8_t expected = 0u;

    if (command->roll_output > 0 && rl > db) expected |= MIXER_SAT_ROLL_POS;
    else if (command->roll_output < 0 && rl < -db) expected |= MIXER_SAT_ROLL_NEG;
    if (command->pitch_output > 0 && pl > db) expected |= MIXER_SAT_PITCH_POS;
    else if (command->pitch_output < 0 && pl < -db) expected |= MIXER_SAT_PITCH_NEG;
    if (command->yaw_output > 0 && yl > db) expected |= MIXER_SAT_YAW_POS;
    else if (command->yaw_output < 0 && yl < -db) expected |= MIXER_SAT_YAW_NEG;
    return expected;
}

static void run_mixer_exhaustive_sweep(void)
{
    static const int32_t axes[] = {
        -4096, -3072, -2048, -1024, -256, -1, 0,
        1, 256, 1024, 2048, 3072, 4096
    };
    static const int32_t throttles[] = {
        (int32_t)DSHOT_MIN_THROTTLE,
        (int32_t)DSHOT_MIN_THROTTLE + 1,
        (int32_t)DSHOT_MIN_THROTTLE + 200,
        ((int32_t)DSHOT_MIN_THROTTLE + (int32_t)DSHOT_MAX_THROTTLE) / 2,
        (int32_t)DSHOT_MAX_THROTTLE - 200,
        (int32_t)DSHOT_MAX_THROTTLE - 1,
        (int32_t)DSHOT_MAX_THROTTLE,
        (int32_t)DSHOT_MAX_THROTTLE + 200
    };
    uint32_t cases = 0u, mismatches = 0u, expected_sat = 0u, actual_sat = 0u;
    uint32_t zero_demand_false_flags = 0u;

    for (unsigned ti = 0; ti < sizeof(throttles) / sizeof(throttles[0]); ++ti) {
        for (unsigned ri = 0; ri < sizeof(axes) / sizeof(axes[0]); ++ri) {
            for (unsigned pi = 0; pi < sizeof(axes) / sizeof(axes[0]); ++pi) {
                for (unsigned yi = 0; yi < sizeof(axes) / sizeof(axes[0]); ++yi) {
                    attitude_cmd_t cmd = { axes[ri], axes[pi], axes[yi], throttles[ti], true };
                    mixer_output_t out = {{0}, 0};
                    mixer_mix(&cmd, &out);
                    const uint8_t expected = mixer_expected_saturation(&cmd, &out);
                    ++cases;
                    if (expected) ++expected_sat;
                    if (out.saturation_mask) ++actual_sat;
                    if (out.saturation_mask != expected) ++mismatches;

                    if ((cmd.roll_output == 0 &&
                         (out.saturation_mask & (MIXER_SAT_ROLL_POS | MIXER_SAT_ROLL_NEG))) ||
                        (cmd.pitch_output == 0 &&
                         (out.saturation_mask & (MIXER_SAT_PITCH_POS | MIXER_SAT_PITCH_NEG))) ||
                        (cmd.yaw_output == 0 &&
                         (out.saturation_mask & (MIXER_SAT_YAW_POS | MIXER_SAT_YAW_NEG))))
                        ++zero_demand_false_flags;

                    for (unsigned m = 0; m < 4u; ++m)
                        if (out.motor[m] < (int32_t)DSHOT_MIN_THROTTLE ||
                            out.motor[m] > (int32_t)DSHOT_MAX_THROTTLE)
                            ++mismatches;
                }
            }
        }
    }

    printf("Mixer sweep: %u cases; expected saturated=%u; actual saturated=%u; ",
           cases, expected_sat, actual_sat);
    printf("zero-demand false flags=%u; mismatches=%u\\n",
           zero_demand_false_flags, mismatches);
    SAFETY_CHECK(cases == 17576u && mismatches == 0u,
                 "mixer mask matches independent delivered-axis oracle across deterministic sweep");
    SAFETY_CHECK(zero_demand_false_flags == 0u,
                 "zero-demand axes are never falsely marked saturated");
}


typedef struct {
    float integral_after_saturation;
    float integral_after_release;
    uint32_t saturated_samples;
    uint8_t final_saturation_mask;
} antiwindup_sim_result_t;

/*
 * Closed-loop wiring test: production PID -> production mixer -> directional
 * saturation feedback -> production PID. The gyro measurement is held at zero
 * and the setpoint is stepped from +20 to -20; this is deliberately a simple
 * deterministic stimulus, not a model of the airframe or motor dynamics.
 */
static antiwindup_sim_result_t run_antiwindup_mixer_simulation(bool enable_antiwindup)
{
    const float dt = 0.0005f;
    const float d_scale_hz = 2000.0f;
    const int32_t throttle = ((int32_t)DSHOT_MIN_THROTTLE +
                              (int32_t)DSHOT_MAX_THROTTLE) / 2;
    fc_pid_t pid;
    mixer_output_t mixed = {{0}, 0};
    antiwindup_sim_result_t result = {0};

    pid_init(&pid, 0.0f, 200.0f, 0.0f, 1800.0f, 1800.0f);

    for (unsigned phase = 0; phase < 2u; ++phase) {
        const float setpoint = phase == 0u ? 20.0f : -20.0f;
        const unsigned samples = phase == 0u ? 700u : 600u;

        for (unsigned n = 0; n < samples; ++n) {
            const int8_t direction = pid_saturation_direction(
                mixed.saturation_mask, MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG);
            pid_set_mixer_saturation(&pid, enable_antiwindup ? direction : 0);

            const float roll = pid_update_fixed(&pid, setpoint, 0.0f, 0,
                                                dt, d_scale_hz);
            attitude_cmd_t command = {
                (int32_t)lrintf(roll), 0, 0, throttle, true
            };
            mixer_mix(&command, &mixed);

            if (phase == 0u &&
                (mixed.saturation_mask & MIXER_SAT_ROLL_POS) != 0u) {
                ++result.saturated_samples;
            }
        }

        if (phase == 0u) {
            result.integral_after_saturation = pid.integral;
        }
    }

    result.integral_after_release = pid.integral;
    result.final_saturation_mask = mixed.saturation_mask;
    return result;
}

static void run_antiwindup_mixer_integration_test(void)
{
    const antiwindup_sim_result_t protected =
        run_antiwindup_mixer_simulation(true);
    const antiwindup_sim_result_t baseline =
        run_antiwindup_mixer_simulation(false);

    puts("Dynamic PID/mixer anti-windup integration:");
    printf("  protected: I after saturation=%.6f, I after release=%.6f, saturated samples=%u, final mask=0x%02X\n",
           protected.integral_after_saturation, protected.integral_after_release,
           protected.saturated_samples, protected.final_saturation_mask);
    printf("  baseline:  I after saturation=%.6f, I after release=%.6f, saturated samples=%u, final mask=0x%02X\n",
           baseline.integral_after_saturation, baseline.integral_after_release,
           baseline.saturated_samples, baseline.final_saturation_mask);

    SAFETY_CHECK(protected.saturated_samples > 0u &&
                 baseline.saturated_samples > 0u,
                 "real mixer produces positive roll saturation in both comparison runs");
    SAFETY_CHECK(protected.integral_after_saturation <
                 baseline.integral_after_saturation - 0.5f,
                 "mixer feedback prevents additional I accumulation during sustained saturation");
    SAFETY_CHECK(protected.integral_after_release <
                 protected.integral_after_saturation &&
                 protected.integral_after_release < 0.0f,
                 "opposing setpoint error unwinds the protected I-term after saturation");
    SAFETY_CHECK(protected.final_saturation_mask == 0u &&
                 baseline.final_saturation_mask == 0u,
                 "both mixer outputs return to the unsaturated region after release");
}


static void run_iterm_throttle_state_tests(void)
{
    iterm_throttle_state_t state = { false };
    const uint16_t activation = (uint16_t)(
        CRSF_CHANNEL_MIN +
        (((uint32_t)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) *
          AIRMODE_ACTIVATION_THROTTLE_PERCENT) / 100u));
    const uint16_t center = CRSF_CHANNEL_MID;
    const uint16_t deadband = ITERM_GROUND_STICK_DEADBAND;
    const uint16_t low = THROTTLE_I_RESET - 1u;
    const uint16_t raised = activation;

    puts("Throttle/Airmode I-term state checks:");
    SAFETY_CHECK(iterm_throttle_reset_required(&state, false, true, low,
                 activation, THROTTLE_I_RESET, center, center, center, deadband) &&
                 !state.throttle_raised,
                 "disarmed state resets I and clears the throttle-raised latch");
    SAFETY_CHECK(iterm_throttle_reset_required(&state, true, true, low,
                 activation, THROTTLE_I_RESET, center, center, center, deadband) &&
                 !state.throttle_raised,
                 "armed but not yet activated Airmode keeps I reset at low throttle");
    SAFETY_CHECK(!iterm_throttle_reset_required(&state, true, true, raised,
                 activation, THROTTLE_I_RESET, center, center, center, deadband) &&
                 state.throttle_raised,
                 "crossing activation threshold latches Airmode and permits I");
    SAFETY_CHECK(iterm_throttle_reset_required(&state, true, true, low,
                 activation, THROTTLE_I_RESET, center, center, center, deadband) &&
                 state.throttle_raised,
                 "low throttle with centered sticks invokes ground protection");
    SAFETY_CHECK(!iterm_throttle_reset_required(&state, true, true, low,
                 activation, THROTTLE_I_RESET, center + deadband + 1u,
                 center, center, deadband) && state.throttle_raised,
                 "after activation, low throttle with stick deflection preserves I");
    SAFETY_CHECK(iterm_throttle_reset_required(&state, false, true, low,
                 activation, THROTTLE_I_RESET, center + deadband + 1u,
                 center, center, deadband) && !state.throttle_raised,
                 "disarming clears the latch even when sticks are deflected");
    SAFETY_CHECK(iterm_throttle_reset_required(&state, true, false, low,
                 activation, THROTTLE_I_RESET, center + deadband + 1u,
                 center, center, deadband),
                 "without Airmode, low throttle resets I regardless of stick position");
    SAFETY_CHECK(!iterm_throttle_reset_required(&state, true, false, raised,
                 activation, THROTTLE_I_RESET, center, center, center, deadband),
                 "without Airmode, raised throttle permits normal I accumulation");
}

static void run_safety_unit_tests(void)
{
    fc_pid_t pid;
    const float dt = 0.0005f;
    puts("PID safety unit checks (production src/control/pid.c):");
    puts("Mixer unit checks (production src/control/mixer.c):");
    run_mixer_exhaustive_sweep();
    run_antiwindup_mixer_integration_test();
    run_iterm_throttle_state_tests();
    puts("Saturation mapping checks (shared production helper):");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG) == 1,
                 "positive roll mask maps to +1");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_ROLL_NEG, MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG) == -1,
                 "negative roll mask maps to -1");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_PITCH_POS, MIXER_SAT_PITCH_POS, MIXER_SAT_PITCH_NEG) == 1,
                 "positive pitch mask maps to +1");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_PITCH_NEG, MIXER_SAT_PITCH_POS, MIXER_SAT_PITCH_NEG) == -1,
                 "negative pitch mask maps to -1");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_YAW_POS, MIXER_SAT_YAW_POS, MIXER_SAT_YAW_NEG) == 1,
                 "positive yaw mask maps to +1");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_YAW_NEG, MIXER_SAT_YAW_POS, MIXER_SAT_YAW_NEG) == -1,
                 "negative yaw mask maps to -1");
    SAFETY_CHECK(pid_saturation_direction(0u, MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG) == 0,
                 "unsaturated axis maps to zero");
    SAFETY_CHECK(pid_saturation_direction(MIXER_SAT_ROLL_POS | MIXER_SAT_ROLL_NEG,
                 MIXER_SAT_ROLL_POS, MIXER_SAT_ROLL_NEG) == 1,
                 "contradictory flags resolve deterministically to positive");
    attitude_cmd_t command = { 2000, 0, 0, 1000, true };
    mixer_output_t mixed = {{0}, 0};
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_ROLL_POS) != 0u, "positive roll authority loss sets positive roll flag");
    SAFETY_CHECK(mixed.motor[0] >= (int32_t)DSHOT_MIN_THROTTLE && mixed.motor[0] <= (int32_t)DSHOT_MAX_THROTTLE && mixed.motor[1] >= (int32_t)DSHOT_MIN_THROTTLE && mixed.motor[1] <= (int32_t)DSHOT_MAX_THROTTLE, "mixer clamps motor outputs to DShot range");
    command.roll_output = -2000;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_ROLL_NEG) != 0u, "negative roll authority loss sets negative roll flag");
    command.roll_output = 0; command.pitch_output = 2000; command.yaw_output = 0;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_PITCH_POS) != 0u, "positive pitch authority loss sets positive pitch flag");
    command.pitch_output = -2000;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_PITCH_NEG) != 0u, "negative pitch authority loss sets negative pitch flag");
    command.pitch_output = 0; command.yaw_output = 2000;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_YAW_POS) != 0u, "positive yaw authority loss sets positive yaw flag");
    command.yaw_output = -2000;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & MIXER_SAT_YAW_NEG) != 0u, "negative yaw authority loss sets negative yaw flag");
    command.yaw_output = 0; command.roll_output = 2000; command.pitch_output = -2000;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK((mixed.saturation_mask & (MIXER_SAT_ROLL_POS | MIXER_SAT_PITCH_NEG)) ==
                 (MIXER_SAT_ROLL_POS | MIXER_SAT_PITCH_NEG) &&
                 (mixed.saturation_mask & (MIXER_SAT_ROLL_NEG | MIXER_SAT_PITCH_POS |
                                           MIXER_SAT_YAW_POS | MIXER_SAT_YAW_NEG)) == 0u,
                 "combined RP saturation reports only the actually lost axis directions");
    command.roll_output = 100; command.pitch_output = -100; command.throttle = DSHOT_MAX_THROTTLE;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK(mixed.saturation_mask == 0u,
                 "common throttle shift at maximum does not falsely report axis saturation");
    command.throttle = DSHOT_MIN_THROTTLE;
    command.roll_output = 100; command.pitch_output = 100; command.yaw_output = 100;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK(mixed.saturation_mask == 0u,
                 "common throttle offset at minimum preserves all axis authority");
    command.yaw_output = 0; command.roll_output = 100; command.pitch_output = -100;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK(mixed.saturation_mask == 0u, "unsaturated roll/pitch/yaw leaves saturation mask clear");
    command.enabled = false;
    mixer_mix(&command, &mixed);
    SAFETY_CHECK(mixed.saturation_mask == 0u && mixed.motor[0] == 0 && mixed.motor[1] == 0 && mixed.motor[2] == 0 && mixed.motor[3] == 0, "disabled mixer clears flags and motor outputs");

    pid_init(&pid, 0.0f, 10.0f, 0.0f, 500.0f, 200.0f);
    pid_set_mixer_saturation(&pid, 1);
    (void)pid_update_fixed(&pid, 1.0f, 0.0f, 0, dt, 2000.0f);
    SAFETY_CHECK(fabsf(pid.integral) < 1.0e-9f, "positive saturation blocks positive I");
    (void)pid_update_fixed(&pid, -1.0f, 0.0f, 0, dt, 2000.0f);
    SAFETY_CHECK(pid.integral < 0.0f, "opposing error unwinds positive saturation");
    pid_reset(&pid);
    pid_set_mixer_saturation(&pid, -1);
    (void)pid_update_fixed(&pid, -1.0f, 0.0f, 0, dt, 2000.0f);
    SAFETY_CHECK(fabsf(pid.integral) < 1.0e-9f, "negative saturation blocks negative I");
    (void)pid_update_fixed(&pid, 1.0f, 0.0f, 0, dt, 2000.0f);
    SAFETY_CHECK(pid.integral > 0.0f, "opposing error unwinds negative saturation");
    pid_reset(&pid);
    for (unsigned i = 0; i < 50000u; ++i) (void)pid_update_fixed(&pid, 1.0f, 0.0f, 0, dt, 2000.0f);
    SAFETY_CHECK(fabsf(pid.ki * pid.integral - 200.0f) < 0.01f, "I contribution respects configured +200 cap");
    pid.integral = 1.25f;
    pid.d_prev = 12345; pid.d_primed = true; pid.d_lpf[0].y = 111; pid.d_lpf[1].y = 222;
    pid.ff_filtered = 12.0f; pid.ff_primed = true;
    pid_reset_derivative_state(&pid);
    SAFETY_CHECK(!pid.d_primed && pid.d_prev == 0 && pid.d_lpf[0].y == 0 && pid.d_lpf[1].y == 0, "timing-gap reset clears D history");
    SAFETY_CHECK(!pid.ff_primed && fabsf(pid.ff_filtered) < 1.0e-9f, "timing-gap reset clears FF history");
    SAFETY_CHECK(fabsf(pid.integral - 1.25f) < 1.0e-9f, "timing-gap reset preserves I integral");
    SAFETY_CHECK(fabsf(pid_limit_d_scale_hz(0.0005f) - 2000.0f) < 0.1f, "500 us retains nominal 2 kHz D scale");
    SAFETY_CHECK(fabsf(pid_limit_d_scale_hz(0.00025f) - 4000.0f) < 0.1f, "250 us reaches 4 kHz D scale cap");
    SAFETY_CHECK(fabsf(pid_limit_d_scale_hz(0.0001f) - 4000.0f) < 0.1f, "short dt cannot amplify D beyond 4 kHz");
    SAFETY_CHECK(pid_limit_d_scale_hz(0.0f) == 0.0f && pid_limit_d_scale_hz(-dt) == 0.0f, "invalid dt yields zero D scale");
    SAFETY_CHECK(pid_is_dt_acceptable(0.0005f), "nominal 500 us control interval is accepted");
    SAFETY_CHECK(pid_is_dt_acceptable(0.002f), "maximum 2 ms control interval is accepted");
    SAFETY_CHECK(!pid_is_dt_acceptable(0.002001f), "interval above 2 ms is rejected");
    SAFETY_CHECK(!pid_is_dt_acceptable(0.0f) && !pid_is_dt_acceptable(-dt) && !pid_is_dt_acceptable(NAN), "zero, negative and non-finite dt are rejected");
    const float before = pid.integral;
    const float out = pid_update_fixed(&pid, 1.0f, 0.0f, 0, 0.0f, 2000.0f);
    SAFETY_CHECK(out == 0.0f && pid.integral == before, "PID rejects zero dt without changing I");
    printf("Safety checks: %u passed, %u failed\n\n", safety_tests_passed, safety_tests_failed);
}

static const scenario_t scenarios[] = {
    {
        "P only / quiet", {150,150,180}, {0,0,0}, {0,0,0}, {0,0,0},
        {500,500,300}, {200,200,100}, {200,200,120}, 0, 5, 1, 0
    },
    {
        "PID / quantized noise", {150,150,180}, {95,95,80}, {0.04f,0.04f,0},
        {0,0,0}, {500,500,300}, {200,200,100}, {200,200,120}, 0, 5, 1, 1
    },
    {
        "PID / wide range + D", {150,150,180}, {95,95,80}, {0.04f,0.04f,0},
        {0,0,0}, {500,500,300}, {200,200,100}, {200,200,120}, 0, 5, 1, 2
    },
    {
        "PID + FF / setpoint steps", {150,150,180}, {95,95,80}, {0.04f,0.04f,0},
        {0.25f,0.25f,0.25f}, {500,500,300}, {200,200,100}, {200,200,120}, 0, 5, 1, 4
    },
    {
        "PID + FF + I-term relax", {150,150,180}, {95,95,80}, {0.04f,0.04f,0},
        {0.25f,0.25f,0.25f}, {500,500,300}, {200,200,100}, {200,200,120}, 1,
        ITERM_RELAX_SETPOINT_RATE_RAD_S, 1, 4
    },
    {
        "PID + FF + relax + fixed I boost", {150,150,180}, {95,95,80},
        {0.04f,0.04f,0}, {0.25f,0.25f,0.25f}, {500,500,300},
        {200,200,100}, {200,200,120}, 1, ITERM_RELAX_SETPOINT_RATE_RAD_S,
        ANTI_GRAVITY_I_BOOST, 4
    },
    {
        "Saturation / sustained error", {150,150,180}, {95,95,80}, {0.04f,0.04f,0},
        {0.25f,0.25f,0.25f}, {500,500,300}, {200,200,100}, {200,200,120}, 1,
        ITERM_RELAX_SETPOINT_RATE_RAD_S, 1, 5
    }
};

int main(void)
{
    run_safety_unit_tests();
    if (safety_tests_failed != 0u) return 1;
    printf("RP2040 flight-controller PID host benchmark\n");
    printf("Production source: src/control/pid.c (compiled unchanged)\n");
    printf("Loop: %u Hz, nominal dt=%.9f s (+/-5 us synthetic jitter), axes=%u, samples/scenario=%u\n",
           (unsigned)LOOP_FREQ_HZ, (double)NOMINAL_DT_S, AXES, ITERATIONS);
    printf("IMPORTANT: host timing is NOT RP2040 timing; host uses its own float ABI/runtime.\n");
    printf("Inputs are deterministic and gyro measurements are quantized to Q16.16.\n\n");

    for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); ++i) {
        rng_state = 0x6D2B79F5u;
        const result_t r = run_scenario(&scenarios[i]);
        const double count = (double)(ITERATIONS * AXES);
        const double mean = r.output_sum / count;
        const double variance = (r.output_sq_sum / count) - mean * mean;
        const double rms = sqrt(r.output_sq_sum / count);
        printf("[%u] %s\n", i + 1u, scenarios[i].name);
        printf("  host elapsed: %.3f ms (%.1f ns / axis update; NOT target WCET)\n",
               r.elapsed_ms, r.elapsed_ms * 1.0e6 / count);
        printf("  block time (1000 samples): min=%.3f ms mean=%.3f sd=%.3f max=%.3f p95=%.3f p99=%.3f\n",
               r.block_min_ms, r.block_mean_ms, r.block_stddev_ms, r.block_max_ms,
               r.block_p95_ms, r.block_p99_ms);
        printf("  component RMS P/I/D/FF: %.6f / %.6f / %.6f / %.6f\n",
               sqrt(r.p_sq_sum / count), sqrt(r.i_sq_sum / count),
               sqrt(r.d_sq_sum / count), sqrt(r.ff_sq_sum / count));
        printf("  component abs max P/I/D/FF: %.6f / %.6f / %.6f / %.6f\n",
               r.p_abs_max, r.i_abs_max, r.d_abs_max, r.ff_abs_max);
        printf("  output min/max: %.6f / %.6f; mean=%.6f; RMS=%.6f; variance=%.9g\n",
               r.output_min, r.output_max, mean, rms, variance);
        printf("  reconstructed-sum error: RMS=%.9g max=%.9g (should be 0)\n",
               sqrt(r.reconstruction_error_sq_sum / count), r.reconstruction_error_abs_max);
        printf("  actual output clamp events=%u; changed outputs=%u; non-finite=%u; bad states=%u\n\n",
               r.output_clamps, r.changed_outputs, r.non_finite, r.state_non_finite);
    }

    puts("Benchmark complete. Compare numeric results across compiler/build variants;");
    puts("timing uses a high-resolution host counter; do not interpret it as RP2040 execution time.");
    return 0;
}
