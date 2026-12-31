# Flash configuration persistence

## Implementation status

The RP2040 firmware has a dual-slot configuration persistence implementation.
It uses two 4 KiB sectors reserved at the end of the selected board's Flash,
with the usable firmware region shortened by the linker configuration.

The logical runtime configuration is represented by `fc_config_t`. It is not
written as a C structure: the storage layer serializes fields explicitly in
little-endian form so compiler padding and ABI changes do not alter the format.

## Configuration covered

- P/I/D/FF gains for roll, pitch and yaw.
- Feedforward gains and limits.
- I-term Relax mask and rate.
- Anti-Gravity enable, throttle delta, boost and decay.
- Gyro LPF1/LPF2, D-term LPF, Dynamic Notch Q and frequency bounds.
- Base rate, RC rate, expo and per-axis super rate.

The production capture, validation and apply functions are compiled into the
host regression test. The attitude runtime API is mocked: setter doubles update
a complete runtime snapshot and inject one-shot failures to exercise rollback.
This verifies the orchestration in `fc_config_apply`, not the implementation of
the real `attitude.c` setters. Real attitude integration remains pending.

## On-Flash layout and transaction

Each slot occupies one 4 KiB erase sector and uses two 256-byte program pages:

- **Page 0:** 12-byte header, 106-byte serialized payload and CRC32.
- **Page 1:** commit marker at offset zero; remaining bytes stay erased.

The header contains magic, format version, payload length and sequence number.
The CRC covers the header and payload. PID and rate floating-point values are
quantized to explicit integer scales.

A save is serviced by Core 0 and refused unless the caller reports that the
flight controller is disarmed. The inactive slot is selected so the newest
valid slot is retained.

The transaction is deliberately split:

1. Erase the inactive sector and program only Page 0, through
   `flash_safe_execute`.
2. Read Page 0 back and verify header, CRC and semantic configuration validity.
3. Program the commit marker in Page 1 through a second
   `flash_safe_execute` operation.
4. Read the complete slot back and verify the committed record.

The loader accepts a slot only when the exact commit marker, structural checks,
CRC and semantic configuration validation all pass. A failed or incomplete
update therefore cannot supersede the other valid slot in the software model.

The Core-1 MSP handler queues `MSP_EEPROM_WRITE`; Core 0 services the request
outside the high-frequency control dispatch and only while disarmed. The save
path uses the RP2040 multicore flash-safe execution mechanism.

## Host regression tests

Run:

```sh
sh tests/host_flash/run.sh
```

The test compiles the production `fc_config.c` and `fc_config_flash.c` with
mock Pico SDK / Flash functions. Coverage includes round-trip and quantization,
A/B alternation, disarmed guard, data-page interruption, partial commit-page
programming, simplified partial erase, safe-execute rejection both before erase and between data verification and commit, injected data-page readback corruption, invalid numeric
inputs, structural and semantic corruption, sequence wraparound, invalid
storage handling, successful application of every config group, and rollback
after injected PID/tuning/filter/rate setter failures.

The emulator's partial erase model is simplified. It is not intended to model
the physical Flash controller's behavior during brownout. No physical power-cut
test is part of the planned validation.

## Validation still required

A passing host test is a software regression result, not hardware certification.
Before flight use, still perform:

- a real Pico SDK target build for the selected board;
- inspection of the linker map to confirm both reserved sectors are outside
  the firmware image;
- confirmation of the board's actual Flash capacity and sector/page geometry;
- a disarmed hardware test of save, USB/MSP acknowledgement, reboot and restore;
- verification that the real attitude subsystem applies the restored values;
- confirmation that Core 0 control timing remains unaffected during the save path.

No test result should be interpreted as proof of physical power-loss behavior,
multicore timing or real hardware Flash integrity.
