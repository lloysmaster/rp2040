# Motor direction programming

The firmware exposes ESC physical spin-direction programming through the standard
Betaflight MSP2 CLI-command channel used by the Betaflight App's Motor Direction
wizard. It accepts the restricted Betaflight command:

```text
dshotprog <index> <7|8> 12
```

- `index` is zero-based: 0..3 selects M1..M4; 255 selects all four ESCs.
- 7 selects DShot direction slot 1.
- 8 selects DShot direction slot 2.
- 12 saves the setting in the ESC's nonvolatile memory.

The MSP2 command ID is `0x3012` (`MSP2_CLI_COMMAND`). The implementation
intentionally supports only this safe direction-programming subset; it is not a
general Betaflight CLI implementation. The earlier private RP2040 command
`0x300D` remains accepted for backward compatibility.

## Safety and execution

- Remove all propellers.
- Connect the flight controller by USB and power the ESCs from the flight battery.
- Keep the craft disarmed. If CRSF is connected, the arm switch and throttle
  must both be low.
- The request is queued by Core 1 and executed by Core 0, which owns PIO/DShot.
- Any active MSP motor-test override is stopped before ESC programming.
- All four outputs are sent MOTOR_STOP before and after programming.
- The firmware first sends MOTOR_STOP to all ESCs for 10 ms. Each direction/save
  command is then sent ten times at 1 ms intervals, with MOTOR_STOP sent to every
  non-target ESC and the telemetry bit set. The ESC is allowed 35 ms after
  SAVE_SETTINGS to complete its nonvolatile write. For index 255, the command is
  broadcast to all four ESCs in each repetition.

## Important distinction

This changes the physical rotation direction stored in the ESC. It does not
change the Quad X mixer, yaw signs, motor output ordering, or the Betaflight
"Motor direction is reversed" props-in/props-out convention.

The ESC firmware defines the actual meaning of direction slots 1 and 2. Standard
bidirectional DShot RPM telemetry does not report the configured direction, so
verify rotation visually with props removed after using the wizard.
