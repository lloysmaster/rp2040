# Host Flash persistence tests

Run from the repository root:

```sh
sh tests/host_flash/run.sh
```

The executable prints a category for each group. These are **host-side unit/functional simulations** of the production `src/config/fc_config_flash.c`, compiled with C11, `-Wall -Wextra -Werror`, and mock Pico SDK/Flash functions.

## Test categories

| Output category | What it exercises | Where to investigate on failure |
|---|---|---|
| functional | Empty Flash, disarmed-write guard, A/B slot alternation, encode/decode round-trip and quantization | `fc_config_flash_save`, `encode_config`, `decode_config`, payload layout |
| recovery | Power loss at several byte offsets before the commit marker; older committed slot must remain loadable | erase/program ordering, commit marker, slot selection |
| execution failure | `flash_safe_execute` rejection must not damage the last committed record | safe-execute return handling and write wrapper |
| input validation | Negative, NaN, infinity and values outside the serialized integer range must be rejected without replacing the prior record | `put_scaled_u32`, field scales and save validation |
| integrity fallback | Corruption of magic, format, payload length, sequence/header, payload, CRC or commit marker must make the newest slot invalid and select the older slot | `read_slot`, CRC coverage, record offsets and commit validation |
| integrity | Loading must fail cleanly when both slots are invalid | `fc_config_flash_load` and invalid-slot handling |

## What PASS means

`HOST FLASH TESTS: PASS` means all listed assertions passed against the host simulation of the production persistence source.

It does **not** prove:
- compilation/linking against the actual Pico SDK and selected board target;
- correct physical Flash capacity/reserved offsets on the assembled board;
- multicore timing/locking behavior of the real `flash_safe_execute`;
- actual power-failure behavior of the RP2040 Flash chip/controller;
- MSP command integration, Core 0/Core 1 handoff, or boot-time application of the restored configuration.

Those require a target firmware build and hardware-in-the-loop tests. The host model simulates interrupted page programming, but does not model partial sector erase, electrical brownout behavior, or every possible Flash-controller failure mode.

## Failure triage

Use the first failing category rather than changing serialization and slot logic together:

1. **functional**: inspect payload field order, scale factors, rounding, and offsets.
2. **recovery**: inspect which slot is erased, sequence increment/selection, and whether commit is written last.
3. **execution failure**: inspect the return path from `flash_safe_execute`; verify no success is reported after rejection.
4. **input validation**: inspect numeric conversion limits and whether invalid values can reach erase/program.
5. **integrity fallback**: inspect header checks, CRC span, commit offset, and fallback selection.
6. **target build/hardware only**: inspect Pico SDK integration, Flash size/linker layout, multicore safety, and actual boot/MSP flow before changing the host-tested serializer.
