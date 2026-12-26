#ifndef PID_HOST_BENCH_CONFIG_H
#define PID_HOST_BENCH_CONFIG_H

/* Values copied from config/config.h on feature/betaflight-msp-core1.
 * Keep these synchronized when changing the production PID configuration.
 */
#define LOOP_FREQ_HZ 2000
#define LOOP_MAX_DT_S 0.002f
#define PID_D_FILTER_CUTOFF_HZ 100.0f
#define PID_FF_FILTER_CUTOFF_HZ 40.0f
#define ITERM_RELAX_SETPOINT_RATE_RAD_S 5.0f
#define ANTI_GRAVITY_I_BOOST 2.0f
#define DSHOT_MIN_THROTTLE 158u
#define DSHOT_MAX_THROTTLE 2047u
#define AIRMODE_ENABLED 1
#define CRSF_CHANNEL_MIN 172u
#define CRSF_CHANNEL_MID 992u
#define CRSF_CHANNEL_MAX 1811u
#define THROTTLE_I_RESET 250u
#define AIRMODE_ACTIVATION_THROTTLE_PERCENT 25u
#define ITERM_GROUND_STICK_DEADBAND 25u
#define MIXER_YAW_CW_DIAGONAL_M1_M4 1

#endif
