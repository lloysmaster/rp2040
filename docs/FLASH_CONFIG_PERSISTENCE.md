# Flash configuration persistence — implementation notes

## Current phase

The runtime configuration is now represented by `fc_config_t`, with a Core-0-only
capture, validation, and apply API in `src/config/fc_config.[ch]`.

This structure is a logical RAM representation only. It is **not** written
directly to flash and must not be persisted with `memcpy`: its floating-point
members, padding, and compiler ABI are not a stable storage format.

## Configuration covered

- P/I/D/FF gains for roll, pitch, and yaw.
- Feedforward caps and gains.
- I-term Relax mask and rate.
- Anti-Gravity enable, throttle delta, boost, and decay.
- Gyro LPF1/LPF2, D-term LPF, Dynamic Notch Q and frequency bounds.
- Base rate, RC rate, expo, and per-axis super rate.

The API reuses the existing subsystem getters/setters and parameter validators.
It validates the complete candidate before changing runtime state. If a
subsystem unexpectedly rejects an already validated value, it attempts to
restore the previous coherent runtime snapshot.

## Flash layer is intentionally not enabled yet

Before adding flash writes, the firmware must reserve two erase sectors in the
linker memory map. The current project targets the Pico board, but the actual
flash capacity must be treated as a board/build property rather than silently
assuming every RP2040 board has the same external flash size.

The storage implementation must then provide:
- explicit little-endian field serialization;
- format version, payload length, monotonic sequence, CRC32 and commit marker;
- two-slot A/B updates, writing the inactive slot and retaining the previous
  valid slot until verification succeeds;
- boot-time structural, CRC and semantic validation;
- flash-safe execution across both RP2040 cores;
- a disarmed-only save request, serviced outside the 2 kHz control dispatch;
- Betaflight `MSP_EEPROM_WRITE` acknowledgement only after read-back verifies.

No flash erase/program operation is called by this phase. This avoids changing
the linker layout or stalling the flight loop before the storage region and
multicore execution path have been verified.


## Flash implementation status

The current draft now includes the dual-sector storage path and MSP save handshake:

- The linker region is shortened by two 4 KiB sectors using the selected board's
  `PICO_FLASH_SIZE_BYTES` value. The firmware image therefore cannot occupy the
  reserved sectors.
- Each slot stores a fixed-format little-endian payload, format version,
  sequence number, CRC32 and commit marker. PID and rate floats are quantized to
  explicit integer scales; C struct layout is never written to Flash.
- A save erases/programs only the inactive slot, runs through
  `flash_safe_execute`, and reads the slot back before reporting success.
- The Core-1 MSP handler queues `MSP_EEPROM_WRITE`; Core 0 consumes it after
  configuration mailboxes, and only while disarmed. Core 1 is initialized as a
  Flash lockout victim before USB starts.
- Boot restores a record only if its header, format, CRC and semantic
  configuration validation all pass. Otherwise compiled defaults remain active.

The two-slot design preserves the previous valid slot if power is lost while
writing the new one. The payload format is versioned independently from the
runtime C structures. Hardware power-cut testing and a real Pico SDK build are
still required before this draft should be merged.


## PC host test (RAM-backed Flash emulator)

A host-side regression test compiles the **same** `src/config/fc_config_flash.c`
used by the RP2040 firmware, but substitutes the Pico SDK Flash functions with
a RAM-backed implementation. It does not require the Pico SDK, a cross compiler,
or a connected board.

Run from the repository root:

```sh
sh tests/host_flash/run.sh
```

The emulator models the relevant Flash constraints:
- erased bytes read as `0xFF`;
- sector erase alignment and page-program alignment;
- programming can only change bits from 1 to 0;
- the two reserved sectors are located at the end of the simulated 2 MiB Flash;
- a simulated power cut can interrupt a page program after half the page;
- the Flash-safe wrapper can reject an operation before it starts.

The test covers empty Flash, refusal to save while armed, first save and reload,
A/B slot alternation, interrupted update recovery, rejected Flash operation, and
CRC-corruption fallback to the older valid slot. The host build supplies small
stubs for `fc_config_capture()` and `fc_config_validate()`; therefore this
specifically exercises the production serialization, CRC, slot selection,
readback, and Flash transaction code, not the flight-control parameter setters.

This is a software regression test, not a substitute for a Pico SDK target build
or hardware power-cut testing. In particular, the host emulator cannot prove
multicore lockout timing, XIP behavior, linker reservation correctness, or the
physical Flash chip's electrical behavior.
