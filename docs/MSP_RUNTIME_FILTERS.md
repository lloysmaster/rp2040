# Runtime filter configuration over MSP

The runtime filter setter is applied by Core 0 while disarmed. Core 1 only validates
and queues a complete candidate; the 2 kHz control path does not perform coefficient
design on every iteration.

## Supported signal path

| Parameter | Runtime implementation | Accepted range |
|---|---|---:|
| Gyro LPF1 | PT1 | 20–800 Hz |
| Gyro LPF2 | biquad low-pass | 20–800 Hz |
| D-term LPF | two cascaded PT1 stages (PT2 response) | 20–500 Hz |
| Dynamic Notch Q | SDFT-controlled biquad notch | 1.00–20.00 |
| Dynamic Notch minimum | SDFT peak acceptance band | 112–444 Hz |
| Dynamic Notch maximum | SDFT peak acceptance band | 112–444 Hz |

The SDFT uses a 72-sample window and bins 4..16 at the 2 kHz control rate.
Those bins span approximately 111.11..444.44 Hz. Runtime limits keep the
configured band inside that actual detector range and require min < max.

RPM filter configuration, static notches, yaw LPF, D-term second LPF and dynamic
LPF are not runtime configurable through this setter. The standard Betaflight
setter rejects changes to unsupported fields instead of acknowledging settings
that the firmware does not apply.

## MSP commands

### Standard Betaflight command

- `MSP_FILTER_CONFIG` (92) reports the active gyro LPF1/LPF2, D-term cutoff,
  and SDFT Q/min/max through the existing 49-byte Betaflight payload layout (the controller currently announces API 1.49).
- `MSP_SET_FILTER_CONFIG` (93) accepts that 49-byte layout. The firmware
  applies only the supported fields above and requires unsupported fields to
  remain identical to the current readback.
- Both commands reject writes while armed.

### Complete RP2040 extension

MSPv2 command `0x3016`, schema v1, 13-byte payload:

| Offset | Type | Meaning |
|---:|---|---|
| 0 | U8 | schema = 1 |
| 1 | U16 LE | gyro LPF1 cutoff (Hz) |
| 3 | U16 LE | gyro LPF2 cutoff (Hz) |
| 5 | U16 LE | D-term PT2 cutoff (Hz) |
| 7 | U16 LE | Dynamic Notch Q × 100 |
| 9 | U16 LE | Dynamic Notch minimum (Hz) |
| 11 | U16 LE | Dynamic Notch maximum (Hz) |

The extension is useful for tools that want to configure all six parameters
without constructing the full Betaflight payload. It uses the same validation
and Core-0 mailbox as command 93.

## Audit tool

The audit utility can send the extension and verify that the resulting values
match the next Core-0 runtime snapshot:

```sh
python tools/msp_config_audit.py --set-filter-config 120,250,100,500,130,420
```

Values are gyro LPF1, gyro LPF2, D-term, Q×100, minimum Hz and maximum Hz.
The utility reports the before/after configuration, checks the six requested
values against the active snapshot, and cross-checks `MSP_FILTER_CONFIG`
against `MSP2_RP2040_CONFIG_AUDIT`.

A successful MSP ACK means Core 1 accepted the candidate. The audit's readback
check is what confirms Core 0 applied it. The setter applies values to runtime state. In the persistence branch, supported filter fields are included in the serialized configuration and can be retained with `MSP_EEPROM_WRITE` while disarmed. Host persistence coverage does not yet establish physical Flash validation; see [FLASH_CONFIG_PERSISTENCE.md](FLASH_CONFIG_PERSISTENCE.md).
