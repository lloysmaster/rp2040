# Host Flash persistence tests

Run from the repository root:

```sh
sh tests/host_flash/run.sh
```

The test compiles the production `src/config/fc_config.c` and
`src/config/fc_config_flash.c` with C11, `-Wall -Wextra -Werror`, and mock
Pico SDK / Flash functions. The attitude runtime API is represented by test doubles. Production capture,
validation and apply code are exercised; setter doubles mutate a complete runtime
snapshot and can inject one-shot failures to verify rollback. This does not
execute the real `attitude.c` implementation.

## Test categories

| Output category | What it exercises | Where to investigate on failure |
|---|---|---|
| functional | Empty Flash, disarmed-write guard, A/B slot alternation, round-trip and quantization | `fc_config_flash_save/load`, encoding and decoding |
| recovery: data page | Interrupted programming at multiple offsets in the data page | erase/program order, CRC and slot selection |
| recovery: commit page | Interrupted marker programming after data readback verification | commit page offset, marker validation and readback |
| recovery: erase | Simplified partial-sector erase model; the newest other slot must remain loadable | inactive-slot selection and erase ordering |
| execution failure | `flash_safe_execute` rejection before erase and specifically before commit preserves the last committed record | safe-execute return handling and transaction phase boundaries |
| readback failure | Injected data-page corruption is detected before the commit-page operation | pre-commit readback validation and commit sequencing |
| input validation | Invalid PID, FF, I-term, Anti-Gravity, filter and rate values are rejected before erase/program | `fc_config_validate` and serialization bounds |
| integrity fallback | Corrupt header, payload, CRC or commit marker selects the older valid slot | `read_slot_data`, CRC coverage and commit validation |
| semantic integrity | A payload with a recomputed valid CRC is still rejected when configuration semantics are invalid | `decode_config` and `fc_config_validate` |
| sequence | Sequence wraparound and subsequent save | `sequence_newer` and sequence increment |
| invalid storage | Both slots invalid; load fails without modifying the caller's output | `fc_config_flash_load` |
| apply integration | Production `fc_config_apply` updates PID, advanced tuning, filters and rates through runtime API doubles | `fc_config_apply` and runtime setters |
| apply rollback | One-shot failures at PID, tuning, filter and rate setter stages restore the complete prior runtime snapshot | rollback sequence in `fc_config_apply` |

## Storage transaction

Each 4 KiB slot uses two separate 256-byte program pages:

1. Erase the inactive 4 KiB sector.
2. Program the data page containing header, payload and CRC. The commit page
   remains erased.
3. Read back and validate header, CRC and configuration semantics.
4. Program the commit marker in the second page, in a separate
   `flash_safe_execute` operation.
5. Read the complete slot back and verify its sequence and validity.

A record without the exact commit marker is never selected by the loader.
The prior slot is not erased during this transaction.

## What PASS means

`HOST FLASH TESTS: PASS` means the assertions passed against the RAM-backed
host model of the production configuration and Flash source.

It does **not** prove:
- compilation/linking against the actual Pico SDK and selected board target;
- correct physical Flash capacity and linker reservation on the assembled board;
- multicore lockout timing, XIP behavior or real Flash-controller behavior;
- physical brownout/erase behavior (the partial erase model is deliberately
  simplified and is not a hardware failure model);
- MSP command integration and Core 0/Core 1 handoff;
- boot-time application through the real attitude subsystem;

No physical power-cut test is required for the next planned validation stage.

## Failure triage

1. **functional**: inspect serialization order, scale factors and quantization.
2. **data-page recovery**: inspect erase, first-page programming and pre-commit validation.
3. **commit-page recovery**: inspect the second-page offset and exact marker comparison.
4. **erase recovery**: inspect inactive-slot selection; remember the emulator's
   partial erase behavior is only a simplified software model.
5. **input validation**: inspect production validator limits and numeric conversions.
6. **integrity/semantic fallback**: inspect CRC span, payload offsets and semantic validation.
7. **apply/rollback**: inspect `fc_config_apply`, the failing setter stage and the rollback setter results.
8. **target integration**: inspect Pico SDK build, linker map, flash-safe multicore path and MSP/boot flow.
