# Motor direction programming

The Betaflight Configurator Motors tab uses the standard MSPv2
`MSP2_SEND_DSHOT_COMMAND` request (`0x3003`) for its individual
Normal/Reversed direction buttons. The firmware handles this request directly;
it does not depend on the private CLI command channel.

The request payload is:

```text
commandType (U8), motorIndex (U8), commandCount (U8), command[commandCount]
```

For the individual direction wizard, the observed Configurator requests
use the blocking command type (`1`) and two-command sequences:

- `[7, 12]`: select direction slot 1 (Normal).
- `[8, 12]`: select direction slot 2 (Reversed).
- `[20]` / `[21]`: retained as the firmware's temporary Normal/Reversed
  extension; these are not the sequences observed from the current wizard.

The handler validates the exact payload length and accepts only these sequence
shapes. It maps `[7, 12]` or `[8, 12]` to one Core-0 operation with
`save=true`; command 12 is not sent as a separate direction operation. The
DShot layer sends the selected direction command ten times, then SAVE_SETTINGS
ten times, and waits 35 ms for the ESC's nonvolatile write. The motor index is
zero-based: 0..3 selects M1..M4; 255 selects all four ESCs. Core 1 waits for Core
0 to complete the whole blocking operation before sending the MSP response.

## Separate persistent programming path

The restricted RP2040 diagnostic CLI remains available for direct ESC
maintenance:

```text
dshotprog <index> <7|8> 12   # persistent direction slot + save
dshotprog <index> 20         # temporary Normal
dshotprog <index> 21         # temporary Reversed
```

- 7 selects DShot direction slot 1.
- 8 selects DShot direction slot 2.
- 12 saves the setting in the ESC's nonvolatile memory.
- 20 and 21 select temporary normal/reversed rotation; they do not save flash.

The private MSP2 CLI-command channel (`0x3012`) and legacy RP2040 private command
(`0xF00D`) remain for backwards compatibility and diagnostics. Neither is
used by the Configurator's individual direction buttons.

## Safety and execution

- Remove all propellers.
- Connect the flight controller by USB and power the ESCs from the flight battery.
- The request is accepted only while disarmed, with DShot initialized; if CRSF
  is connected, the arm switch and throttle must both be low.
- Core 1 validates and queues the request. Core 0 owns PIO/DShot and executes it.
- Any active MSP motor-test override is stopped before ESC programming.
- All four outputs are sent MOTOR_STOP before and after programming.
- The firmware sends MOTOR_STOP to all ESCs for 10 ms before the direction
  command. Each direction command is sent ten times at 1 ms intervals, with
  the telemetry bit set. Non-target ESCs receive MOTOR_STOP throughout.
- The Configurator's observed 7/8 + 12 direction sequences are persistent:
  they write the ESC setting to nonvolatile memory.
- The retained 20/21 extension is temporary and does not write ESC flash.
- Physical direction change from the Configurator still requires bench
  confirmation; an MSP success response only confirms local operation completion.

## Important distinction

This changes the physical rotation direction in the ESC. It does not change
the Quad X mixer, yaw signs, motor output ordering, or the Betaflight
"Motor direction is reversed" props-in/props-out convention.

Standard bidirectional DShot RPM telemetry does not report the configured
direction, so verify rotation visually with props removed after using the wizard.
