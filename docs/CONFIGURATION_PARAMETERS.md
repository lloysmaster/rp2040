# Runtime parameter limits and setter contract

This document describes the current configuration contract on
`feature/betaflight-msp-core1`.

## Source of truth

- `config/parameter_limits.h`: shared engineering and wire-format limits.
- `config/pid_parameter_mapping.h`: MSPv1 U8 coefficient conversion, including bounded decode and rounded readback encode.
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
| MSP P coefficient | 0..250 | U8 0..255 maps linearly to `FC_PID_KP_MAX` (250) |
| MSP I coefficient | 0..150 | U8 0..255 maps linearly to `FC_PID_KI_MAX` (150) |
| MSP D coefficient | 0..1.0 | U8 0..255 maps linearly to 1.0; deliberately not the CRSF D limit |
| CRSF PID D coefficient | 0..90 | Engineering limit `FC_PID_KD_MAX`; separate from MSP wire mapping |
| FF gain, each axis | 0..5.000 | Private MSPv2 U16 in thousandths |
| FF cap, roll/pitch | 1..200 | Private MSPv2 U16; `FC_ROLL_MAX_FF` / `FC_PITCH_MAX_FF` |
| FF cap, yaw | 1..120 | Private MSPv2 U16; `FC_YAW_MAX_FF` |
| I-term Relax axis mask | bits 0..2 only | Private MSPv2 U8 |
| I-term Relax threshold | 0.1..100.0 rad/s | Private MSPv2 U16 in 0.1 rad/s |
| Anti-Gravity enabled | 0 or 1 | Private RP2040 MSPv2 setter |
| Anti-Gravity throttle delta | 1..500 CRSF PWM units | Private MSPv2 U16 |
| Anti-Gravity I boost | 1.000..5.000 | Private MSPv2 U16 in thousandths |
| Anti-Gravity decay | 10..1000 ms | Private MSPv2 U16 |

The MSPv1 conversion is centralized in `config/pid_parameter_mapping.h` and
used in both directions: `SET_PID` U8 to logical float, and `MSP_PID` logical
float back to U8 with round-to-nearest. The host harness checks all 256 encoded
values round-trip for P, I and D, plus invalid logical values and both endpoints.

The PID coefficient mapping is intentionally distinct from the engineering
limits used by the CRSF PID command. MSP D currently maps to 0..1.0, while the
CRSF setter permits 0..90. This difference is explicit and must not be
normalized accidentally during future fixed-point work. `config/config.h`
includes `config/parameter_limits.h`, so the controller and protocol share one
set of engineering limits.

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

## Anti-Gravity MSPv2 extension

`MSP2_CMD_RP2040_SET_ANTI_GRAVITY` (`0x3014`) is a private RP2040
MSPv2 command. Its exact 8-byte schema v1 payload is:

| Offset | Type | Meaning |
|---:|---|---|
| 0 | U8 | Schema, must be 1 |
| 1 | U8 | Enabled, 0 or 1 |
| 2..3 | U16 LE | Throttle delta in CRSF PWM units |
| 4..5 | U16 LE | I-term boost in thousandths |
| 6..7 | U16 LE | Decay duration in milliseconds |

The whole payload is validated before mailbox publication. Core 0 applies it
only while disarmed, resets the Anti-Gravity transient envelope, and owns all
runtime state. `MSP2_CMD_RP2040_PID_STATUS` retains its schema-v1 fields and
appends the active throttle delta as U16 LE at offsets 33..34. The setter does
not write Flash; the active values are lost on reset until persistence is
implemented.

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
- Runtime writes for gyro/PID filter configuration or unsupported Betaflight fields.
- A promise that all Betaflight Configurator pages are writable.

Unsupported writes must continue to return MSP errors rather than success.
