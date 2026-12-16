# PID host benchmark

This target compiles the production `src/control/pid.c` unchanged and runs it with deterministic synthetic inputs. It does not initialize the MPU, CRSF, DShot, the mixer, or flight hardware.

## Build on Windows

Install CMake and a C compiler (Visual Studio Build Tools or MinGW-w64). From the repository root:

```powershell
cmake -S tools/pid_host_bench -B build/pid_host_bench
cmake --build build/pid_host_bench --config Release
.\build\pid_host_bench\Release\pid_host_bench.exe
```

With a single-configuration generator such as MinGW, the executable is usually at `build/pid_host_bench/pid_host_bench.exe`.

## What it tests

- P-only and complete PID paths.
- Quantized Q16.16 gyro measurements.
- Small disturbances, wide ranges, oscillations and abrupt setpoint steps.
- Feedforward, I-term relax and fixed I-gain boost.
- Sustained error and output saturation.
- Synthetic loop-period jitter of +/-5 us around 500 us, with one shared reciprocal per control sample (matching `attitude.c`).
- Host timing distribution over 250 blocks of 1,000 control samples: min, max, standard deviation, p95 and p99.
- Finite-state checks, output range, mean, RMS and output variance.

The test sequence uses a fixed seed, so repeated runs use the same synthetic input stream.

## Important limitations

The host executable uses the host compiler's floating-point ABI and math runtime. Its nanosecond figures are useful only for comparing scenarios on the same PC/build; they are not RP2040 cycle counts and do not reproduce the RP2040 boot-ROM `pico_float` routines.

The RP2040 `pico_float` implementation in Pico SDK 2.2.0 combines boot-ROM routines and SDK code. The ROM entry points are chip-specific and cannot be executed directly by a Windows process. A faithful timing comparison requires either running the benchmark on an RP2040, or a suitable RP2040/ROM emulator. This host benchmark is intended first to validate PID numerical behavior and exercise its branches without connecting or powering the flight controller.
