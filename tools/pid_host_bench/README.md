# PID host benchmark

This target compiles the production `src/control/pid.c` and `src/control/mixer.c` unchanged and runs them with deterministic synthetic inputs. It does not initialize the MPU, CRSF, DShot peripherals, or flight hardware.

## Build on Windows with MSYS2 UCRT64

Open the **MSYS2 UCRT64** terminal and install the toolchain if needed:

```bash
pacman -S --needed mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-make
```

From the repository root (adjust the drive/path if necessary):

```bash
cd /d/rp2040-mainloop/rp2040
rm -rf build/pid_host_bench
cmake -S tools/pid_host_bench -B build/pid_host_bench -G "MinGW Makefiles"
cmake --build build/pid_host_bench --config Release
./build/pid_host_bench/pid_host_bench.exe
```

## What it tests

Before the benchmark scenarios, the executable runs deterministic PASS/FAIL unit checks against production `src/control/pid.c`, production `src/control/mixer.c`, the shared saturation-mapping helper, and the production throttle/Airmode state helper used by `attitude.c`. Checks cover all six directional mixer flags, all six axis/direction mappings, a deterministic 17,576-case mixer sweep checked against independently reconstructed delivered roll/pitch/yaw authority, DShot output bounds, zero-demand false-positive rejection, anti-windup block and unwind, dynamic production PID-to-mixer saturation feedback and I-term recovery against a no-feedback baseline, Airmode activation latch/disarm reset, low-throttle ground protection with centered sticks, and non-Airmode low-throttle reset, configured I-term cap, D/FF history reset with I preservation, nominal and capped D time scaling, and invalid-`dt` rejection. Any failed assertion makes the process exit with status 1.\n\nRun the source-wiring audit from the repository root to verify that `main.c` forwards the mixer mask, rejects invalid IMU intervals, and resets D/FF on a timing gap, that `attitude.c` maps all axes, applies the Airmode I-term policy, and that `main.c` forwards the completed ESC armed state:\n\n```bash\npython3 tools/pid_host_bench/check_integration.py\n```

- Dynamic anti-windup integration: production PID output is passed through the production mixer; the mixer saturation mask is fed back into the next PID iteration. A sustained positive roll demand is followed by an opposing setpoint to verify conditional integration and I-term unwind. An otherwise identical baseline with saturation feedback withheld is used for comparison. This is a deterministic software-integration stimulus, not an airframe or flight-dynamics simulation.
- P-only and complete PID paths.
- Quantized Q16.16 gyro measurements.
- Small disturbances, wide ranges, oscillations and abrupt setpoint steps.
- Feedforward, I-term relax and fixed I-gain boost.
- Sustained error and output saturation.
- Synthetic loop-period jitter of +/-5 us around 500 us, with one shared reciprocal per control sample (matching `attitude.c`).
- Host timing distribution over 250 blocks of 1,000 control samples: min, max, standard deviation, p95 and p99.
- Output mean, RMS, variance, clamp observations and finite-state checks.
- Separate RMS and absolute peak for P, I, D and FF terms.

The setpoint-step scenario uses +/-1 rad/s steps every 100 ms to avoid permanently saturating the output and to leave intervals in which I-term integration can resume. After the warm-up reset, the harness reapplies the scenario's I-gain boost because production `pid_reset()` intentionally clears that runtime multiplier.

- Throttle/I-term state tests exercise the pre-activation reset, activation threshold latch, low-throttle preservation after activation, centered-stick ground reset, disarm clearing, and non-Airmode behavior. They validate the policy state machine, not motor authority or physical takeoff detection.

The test sequence uses a fixed seed, so repeated runs use the same synthetic input stream.

## Important limitations

The host executable uses the host compiler's floating-point ABI and math runtime. Its high-resolution host timing (Windows QueryPerformanceCounter) is useful only for comparing runs on the same PC/build. The timed loop also performs diagnostic accounting for the P/I/D/FF terms, so these measurements are not an isolated PID WCET and are not RP2040 cycle counts.

The harness does not reproduce the RP2040 boot-ROM `pico_float` routines. The RP2040 `pico_float` implementation in Pico SDK 2.2.0 combines boot-ROM routines and SDK code; the ROM entry points are chip-specific and cannot be executed directly by a Windows process. A faithful target timing comparison requires running a suitable diagnostic on the RP2040 itself.

This host benchmark is intended to validate numerical behavior and exercise PID branches without connecting or powering the flight controller.
