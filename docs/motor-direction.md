# Motor direction programming

The RP2040 firmware can program the rotation-direction slot of one DShot ESC
without changing the Quad X mixer or the control-loop motor order.

## Safety and prerequisites

- Remove all propellers.
- Connect the flight controller and the ESC power battery. USB power alone
  does not power the ESCs.
- Keep the flight controller disarmed. If CRSF is connected, the arm switch
  must be low and throttle must be low.
- The operation is performed by Core 0. Core 1 only validates and queues the
  MSP request; it never accesses PIO/DShot.
- All four motors are sent MOTOR_STOP before and after programming.

## DShot commands

The firmware sends the selected command ten times to the selected ESC:
- 7: `DSHOT_CMD_SPIN_DIRECTION_1`
- 8: `DSHOT_CMD_SPIN_DIRECTION_2`

When the request's save flag is set, it then sends command 12
(`DSHOT_CMD_SAVE_SETTINGS`) ten times and waits 35 ms for the ESC's nonvolatile
write. These are ESC settings; they are not stored in RP2040 configuration.

The meaning of direction slot 1 versus slot 2 is defined by the ESC firmware.
The FC cannot read back the current direction through standard bidirectional
DShot telemetry, so verify the actual rotation visually after programming.

## MSP2 extension

This firmware-specific command is MSP2 ID `0x300D`:

Request payload (3 bytes):
1. motor index: 0..3 (M1..M4 in firmware output order)
2. DShot direction command: 7 or 8
3. save: 0 = do not persist, 1 = send SAVE_SETTINGS

Example payload for M1, direction slot 1, save:
`00 07 01`

The request is accepted only when a valid Core-0 snapshot reports the ESC
output initialized and the craft disarmed. Core 0 rechecks the live arming and
receiver conditions before executing it.

This is a private RP2040 MSP2 extension. The stock Betaflight Configurator
Motor Direction dialog does not know command `0x300D`; a Configurator build or
host-side MSP client that sends this request is required for a graphical
per-motor direction control. Standard MSP motor testing remains separate.


## Graphical tool

A standalone Web Serial interface is provided at
`tools/motor-direction/index.html`. It can test individual motors using the
existing MSP_SET_MOTOR command and program one ESC using the private MSP2
extension above.

Run it from the repository root (Chrome or Edge required):

```sh
python -m http.server 8000
```

Then open `http://localhost:8000/tools/motor-direction/`, connect to the
flight-controller USB serial port, and confirm that the props are removed.
The motor-test sliders are limited to a conservative range and each test
automatically sends MOTOR_STOP after a short interval. The red stop button
sends minimum output to all four motors. Before programming direction, stop
the motors and select the ESC direction slot; the tool requests a save by
default.

This page is a small service utility, not a modification to the stock
Betaflight Configurator. The stock Configurator does not expose the private
`0x300D` extension.

## Important distinction

- This operation changes the physical rotation direction stored in an ESC.
- Betaflight's "Motor direction is reversed" setting changes the mixer/yaw
  convention (props-in versus props-out). It does not reverse an ESC.
- Motor output reordering changes which physical motor is M1..M4.

Do not change mixer yaw signs or output ordering to compensate for a motor
that spins in the wrong physical direction.
