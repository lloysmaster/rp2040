# Runtime parameter limits and setter contract

This document describes the current configuration contract on
`feature/betaflight-msp-core1`.

## Source of truth

- `src/config/parameter_limits.h`: shared engineering and wire-format limits.
- `src/control/rates.c`: canonical physical validation through the shared inline
  `fc_rate_config_values_valid()` contract; `rates_set_config()` uses it too.
- `src/core/attitude.c`: validates PID and private PID-tuning values before
  changing runtime controller state.
- `src/msp/msp_usb.c`: validates the MSP frame and disarmed state before
  publishing a Core 0 mailbox.
- `src/main.c`: Core 0 consumes pending updates at the main-loop boundary.

## Current parameter ranges

| Parameter | Logical range | Wire representation / additional guard |
|---|---:|---|
| Base rate | 1..2000 deg/s | Internal parameter; not currently writable by MSP |
| RC rate multiplier | 0.01..2.00 | MSPv1 U8 percentage: 1..200 |
| RC expo | 0..1 | MSPv1 U8 percentage: 0..100 |
| Super rate, each axis | 0..0.95 | MSPv1 U8 percentage: 0..95 |
| Resulting maximum rate | strictly below 85% of gyro full scale | Derived from base rate, RC rate and super rate |
| Legacy PID P/I/D coefficients | U8 0..255 | Betaflight wire values; converted by Core 0 |
| FF gain, each axis | 0..5.000 | Private MSPv2 U16 in thousandths |
| FF cap, each axis | 1..axis-specific configured maximum | Private MSPv2 U16; R/P/Y limits come from ROLL/PITCH/YAW_MAX_FF |
| I-term Relax axis mask | bits 0..2 only | Private MSPv2 U8 |
| I-term Relax threshold | 0.1..100.0 rad/s | Private MSPv2 U16 in 0.1 rad/s |

The PID coefficient mapping is intentionally distinct from the engineering
limits used by the CRSF PID command. Do not reuse one protocol's encoded range
as another protocol's physical range.

## Setter transaction rules

1. Validate protocol version, exact payload length, field encodings and
   supported features.
2. Validate the complete candidate configuration. Reject the whole write if
   any field is invalid; never partially apply it.
3. Require disarmed state for configuration changes.
4. Publish the validated candidate to a mailbox. Core 1 must not mutate live
   control state.
5. Apply from Core 0 at a main-loop boundary and repeat runtime validation.
6. Readback must report the active runtime values, not merely compile-time
   defaults or the last received payload.

## Fixed-point migration contract

The limits above describe logical engineering units and protocol units, not
the current storage type. A future Q-format PID implementation must preserve
these external ranges and add explicit conversion/representability checks at
the boundary:

- validate the logical value first;
- convert to the selected Q format with defined rounding;
- reject values that cannot be represented without overflow;
- keep saturation limits and accumulator headroom separate from user-facing
  tuning limits;
- test conversion at minimum, maximum, zero, and one LSB around each boundary.

Changing Q format must not silently change Betaflight-visible limits.

## Not implemented by this layer

- Flash/EEPROM persistence and save acknowledgement.
- Full Betaflight profile management.
- Runtime writes for filter configuration or unsupported Betaflight fields.
- A promise that all Betaflight Configurator pages are writable.

Unsupported writes must continue to return MSP errors rather than success.
