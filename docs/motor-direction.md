# Motor direction programming

The Betaflight Configurator Motors tab uses the standard MSPv2
`MSP2_SEND_DSHOT_COMMAND` request (`0x3003`) for its individual
Normal/Reversed direction buttons. The firmware handles this request directly;
it does not depend on the private CLI command channel.

The request payload is:

```text
commandType (U8), motorIndex (U8), commandCount (U8), command[commandCount]
```

For the direction wizard, only the blocking command type (`1`) and DShot
commands `20` (Normal) or `21` (Reversed) are accepted. `commandCount` is
validated against the actual payload length and each command is executed in
order. The motor index is zero-based: 0..3 selects M1..M4; 255 selects all four
ESCs. Core 1 waits for Core 0 to complete each blocking ESC operation before
sending the MSP response, matching Betaflight's blocking request semantics.
The DShot layer sends each selected command ten times at 1 ms intervals and
sends MOTOR_STOP to the non-selected ESCs.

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

The private MSP2 CLI-command channel (`0x3012`) and legacy RP2040 command
(`0x300D`) remain for backwards compatibility and diagnostics. Neither is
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
- Direction commands 20/21 are temporary and do not write ESC flash.
  Persistent 7/8 + 12 programming is a separate operation.

## Important distinction

This changes the physical rotation direction in the ESC. It does not change
the Quad X mixer, yaw signs, motor output ordering, or the Betaflight
"Motor direction is reversed" props-in/props-out convention.

Standard bidirectional DShot RPM telemetry does not report the configured
direction, so verify rotation visually with props removed after using the wizard.
