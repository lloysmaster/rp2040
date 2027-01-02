# Runtime flight-tuning configuration contract

This document describes the runtime setter/readback contract in
`feature/flash-config-persistence`. It covers PID, Rates, Feedforward,
I-term Relax, Anti-Gravity and the filter configuration interface. Flash
storage and save/restore behavior are documented separately in
[FLASH_CONFIG_PERSISTENCE.md](FLASH_CONFIG_PERSISTENCE.md).

## Runtime ownership and source of truth

- `src/core/attitude.c` owns the active PID, Feedforward, I-term Relax and
  Anti-Gravity state. Its unified `attitude_msp_tuning_config_t` setter
  validates the complete advanced-tuning block before changing any field.
- `src/control/rates.c` owns the active rate curve and validates the complete
  candidate through `fc_rate_config_values_valid()`.
- `config/parameter_limits.h` defines shared engineering and wire limits.
- `config/pid_parameter_mapping.h` converts the MSPv1 PID U8 fields.
- `src/msp/msp_usb.c` validates the protocol payload and disarmed state, then
  publishes Core-1-to-Core-0 mailboxes. Advanced FF/I-term Relax/Anti-Gravity
  commands share one complete 23-byte mailbox, preventing split updates.
- `src/main.c` consumes those mailboxes on Core 0 after control dispatch.
  Core 1 never mutates the live flight-control state.

## Supported setters

| Section | Command | Editable fields |
|---|---|---|
| PID | `MSP_SET_PID (202)` | Roll, Pitch and Yaw P/I/D. Accepts the standard five-triplet payload (15 bytes); LEVEL/MAG are retained as compatibility shadow values. A 9-byte three-axis diagnostic payload is also accepted. |
| Rates | `MSP_SET_RC_TUNING (204)` | RC rate, expo and independent Roll/Pitch/Yaw super rates. The remaining Betaflight throttle/TPA fields are not applied by this rate model. |
| Advanced PID | `MSP_SET_PID_ADVANCED (95)` | Per-axis FF gains, I-term Relax mode/type, and Anti-Gravity enable/boost. Unsupported fields are rejected when they request behavior this controller does not implement. |
| FF + I-term Relax | Private MSPv2 `0x3013` | Complete per-axis FF gain/cap set plus I-term Relax axis mask and threshold. |
| Anti-Gravity | Private MSPv2 `0x3014` | Enable, throttle-change threshold, I-term boost and decay duration. |

All setters require disarmed state. PID, Rates and advanced tuning are applied
on Core 0. `MSP_SET_PID_ADVANCED`, `0x3013` and `0x3014` each publish one complete
23-byte advanced-tuning candidate. The command-specific handler preserves
fields not represented by that command from the active snapshot. Core 0 takes
one mailbox and commits the complete block through one validated runtime
configuration update. The mailbox remains reserved until Core 1 receives a
snapshot matching every applied advanced field, so the next setter cannot
merge against stale values.

## Parameter ranges and units

| Parameter | Internal/logical representation | MSP representation |
|---|---|---|
| P and I, each axis | Non-negative float, quantized to 0.25 | Direct U8 integer, 0..255; readback rounds to nearest integer |
| D, each axis | Non-negative float, quantized to 0.001 | U8 thousandths: 1 = 0.001; representable range 0..0.255 |
| RC base rate | 200 deg/s compile-time default | Not writable through `MSP_SET_RC_TUNING` |
| RC rate multiplier | 0.01..2.00 | U8 percentage: 1..200 |
| RC expo | 0..1 | U8 percentage: 0..100 |
| Super rate, each axis | 0..0.95 | U8 percentage: 0..95 |
| Maximum requested rate | Below 85% of gyro full scale | Derived from base rate, RC rate and each super rate |
| FF gain, each axis | 0..5.000 | Private MSPv2 U16 thousandths; standard advanced MSP fields |
| FF output cap, Roll/Pitch | 1..200 | Private MSPv2 U16 |
| FF output cap, Yaw | 1..120 | Private MSPv2 U16 |
| I-term Relax axis mask | Bits 0..2 only | Private MSPv2 U8; standard mode maps RP or RPY |
| I-term Relax threshold | 0.1..100.0 rad/s | Private MSPv2 U16 in 0.1 rad/s |
| Anti-Gravity enabled | Boolean | Private MSPv2 U8; standard advanced MSP uses zero/nonzero boost |
| Anti-Gravity throttle delta | 1..500 CRSF PWM units | Private MSPv2 U16 |
| Anti-Gravity I boost | 1.000..5.000 | Private MSPv2 U16 thousandths |
| Anti-Gravity decay | 10..1000 ms | Private MSPv2 U16 |

P/I quarter-step precision is retained internally; Betaflight's legacy U8
interface cannot display the fractional part. D uses thousandths so the
minimum supported step (0.001) is visible as 1. Values outside the U8 wire
range cannot be represented faithfully by MSP readback: P/I display saturates
at 255, and D is limited to 0.255 through this legacy interface. This wire
limitation does not change the active internal value.

The PID setter intentionally has no upper engineering cap tied to the
reference flight tune. It rejects non-finite and negative values and applies
the configured quantization. Feedforward retains its separate 0..5.0 range.
The rate validator additionally checks the derived maximum angular rate
against gyro full-scale headroom.

## Advanced tuning payloads

### Private MSPv2 `0x3013` — schema v1, 16 bytes

| Offset | Type | Meaning |
|---:|---|---|
| 0 | U8 | Schema, must be 1 |
| 1 | U8 | I-term Relax axis mask (bits 0..2) |
| 2..3 | U16 LE | I-term Relax threshold in 0.1 rad/s |
| 4..15 | Three records | Per axis: FF gain U16 milli, FF output cap U16 |

### Private MSPv2 `0x3014` — schema v1, 8 bytes

| Offset | Type | Meaning |
|---:|---|---|
| 0 | U8 | Schema, must be 1 |
| 1 | U8 | Enabled, 0 or 1 |
| 2..3 | U16 LE | Throttle delta in CRSF PWM units |
| 4..5 | U16 LE | I-term boost in thousandths |
| 6..7 | U16 LE | Decay duration in milliseconds |

The whole payload is expanded to a complete 23-byte advanced-tuning candidate
and validated before mailbox publication. Core 0 revalidates the entire block
before applying it. The Anti-Gravity transient envelope is reset when the
configuration is committed.
`MSP2_CMD_RP2040_PID_STATUS (0xF00C)` reports the active values, including the
Anti-Gravity threshold. These setters do not write Flash; values are lost on
reset until persistence is implemented.

## Readback contract

- `MSP_PID (112)` reports the active P/I/D values through the MSP wire mapping.
- `MSP_RC_TUNING (111)` reports the active runtime Rates values.
- `MSP_PID_ADVANCED (94)` reports active FF, I-term Relax and Anti-Gravity
  fields supported by the firmware.
- Private `0xF00C` reports extended runtime tuning values and units.

Readback is sourced from the active Core-0 runtime state copied into the MSP
snapshot, not directly from the last request payload. A successful MSP setter
response means the request passed protocol validation and was queued; it is
not a Flash-save acknowledgement.

## Validation and persistence boundary

1. Validate protocol version, payload length, encodings and supported fields.
2. Validate the complete candidate before mutating runtime state.
3. Require disarmed state.
4. Publish through a mailbox; Core 1 must not modify control state.
5. Apply and revalidate on Core 0 at a main-loop boundary.
6. Read back the active state, not only the received payload.

Flash persistence is a separate transaction initiated by `MSP_EEPROM_WRITE` after runtime setters have been applied. A setter ACK/readback and a successful persistent save are distinct events. Profile management is not implemented as a Betaflight-style multi-profile system. Unsupported writes must return MSP errors rather than reporting success.
