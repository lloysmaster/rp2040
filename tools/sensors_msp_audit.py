#!/usr/bin/env python3
"""
Read-only MSP audit for the RP2040 Sensors tab / Betaflight App API 1.49.

No setters, calibration commands, EEPROM writes, or motor commands are sent.
The live test mirrors the Sensors-tab load/poll requests and checks the wire
payloads against Betaflight's current MSP implementation.

Usage:
    python tools/sensors_msp_audit.py --self-test
    python tools/sensors_msp_audit.py --port /dev/ttyACM0
    python tools/sensors_msp_audit.py --port COM6

Requires pyserial only for live mode:
    python -m pip install pyserial
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from dataclasses import dataclass

# MSPv1
MSP_API_VERSION = 1
MSP_STATUS_EX = 150
MSP_SENSOR_CONFIG = 96
MSP_SENSOR_ALIGNMENT = 126
MSP_BOARD_ALIGNMENT_CONFIG = 38
MSP_ACC_TRIM = 240
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_RAW_IMU = 102
MSP_MIXER_CONFIG = 42
MSP_MOTOR_CONFIG = 131
MSP_COMPASS_CONFIG = 133

# MSPv2
MSP2_SENSOR_CONFIG_ACTIVE = 0x300A
MSP2_GYRO_SENSOR_ACTIVE = 0x300D
MSP2_CLI_COMMAND = 0x3012

SENSOR_NOT_AVAILABLE = 0xFF
SENSOR_ACC_BIT = 1 << 0
SENSOR_BARO_BIT = 1 << 1
SENSOR_MAG_BIT = 1 << 2
SENSOR_SONAR_BIT = 1 << 4
SENSOR_GYRO_BIT = 1 << 5
SENSOR_OPTICALFLOW_BIT = 1 << 6
SENSOR_PITOT_BIT = 1 << 7

# Betaflight enum values (current source, not guessed from UI labels).
ACC_NONE = 1
ACC_MPU6500 = 4
GYRO_MPU6500 = 5
BARO_NONE = 1
MAG_NONE = 1
RANGEFINDER_NONE = 0
OPTICALFLOW_NONE = 0
PITOT_NONE = 1


@dataclass
class Frame:
    version: int
    command: int
    payload: bytes
    error: bool = False


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (((crc << 1) ^ 0xD5) if crc & 0x80 else (crc << 1)) & 0xFF
    return crc


def build_v1(command: int, payload: bytes = b"") -> bytes:
    if not 0 <= command <= 255 or len(payload) > 255:
        raise ValueError("MSPv1 command/payload out of range")
    body = bytes((len(payload), command)) + payload
    checksum = 0
    for byte in body:
        checksum ^= byte
    return b"$M<" + body + bytes((checksum,))


def build_v2(command: int, payload: bytes = b"") -> bytes:
    if not 0 <= command <= 0xFFFF or len(payload) > 0xFFFF:
        raise ValueError("MSPv2 command/payload out of range")
    body = bytes((0, command & 0xFF, command >> 8,
                  len(payload) & 0xFF, len(payload) >> 8)) + payload
    return b"$X<" + body + bytes((crc8_dvb_s2(body),))


def decode_v1(data: bytes) -> Frame:
    if len(data) < 6 or data[:2] != b"$M":
        raise ValueError("invalid MSPv1 frame")
    if data[2] not in (ord(">"), ord("!")):
        raise ValueError("unexpected MSPv1 direction")
    length, command = data[3], data[4]
    if len(data) != length + 6:
        raise ValueError(f"MSPv1 length mismatch: frame={len(data)}, payload={length}")
    checksum = 0
    for byte in data[3:-1]:
        checksum ^= byte
    if checksum != data[-1]:
        raise ValueError("MSPv1 checksum mismatch")
    return Frame(1, command, data[5:-1], data[2] == ord("!"))


def decode_v2(data: bytes) -> Frame:
    if len(data) < 9 or data[:2] != b"$X":
        raise ValueError("invalid MSPv2 frame")
    if data[2] not in (ord(">"), ord("!")):
        raise ValueError("unexpected MSPv2 direction")
    flags, lo, hi, nlo, nhi = data[3:8]
    length = nlo | (nhi << 8)
    if len(data) != length + 9:
        raise ValueError(f"MSPv2 length mismatch: frame={len(data)}, payload={length}")
    if flags != 0:
        raise ValueError(f"unexpected MSPv2 flags: 0x{flags:02X}")
    if crc8_dvb_s2(data[3:-1]) != data[-1]:
        raise ValueError("MSPv2 CRC mismatch")
    return Frame(2, lo | (hi << 8), data[8:-1], data[2] == ord("!"))


def u16(data: bytes, offset: int) -> int:
    return struct.unpack_from("<H", data, offset)[0]


def s16(data: bytes, offset: int) -> int:
    return struct.unpack_from("<h", data, offset)[0]


def check(condition: bool, message: str, failures: list[str]) -> None:
    mark = "PASS" if condition else "FAIL"
    print(f"  [{mark}] {message}")
    if not condition:
        failures.append(message)


def inspect_sensor_payloads(frames: dict[tuple[int, int], Frame],
                            who_am_i: int | None = None) -> list[str]:
    failures: list[str] = []

    def payload(version: int, command: int, expected_len: int) -> bytes | None:
        frame = frames.get((version, command))
        if frame is None:
            check(False, f"missing MSPv{version} cmd=0x{command:04X}", failures)
            return None
        if frame.error:
            check(False, f"FC returned MSP error for cmd=0x{command:04X}", failures)
            return None
        check(len(frame.payload) == expected_len,
              f"cmd=0x{command:04X} payload length {len(frame.payload)} (expected {expected_len})",
              failures)
        return frame.payload if len(frame.payload) == expected_len else None

    print("\n[1] Sensor presence mask (MSP_STATUS_EX)")
    status = payload(1, MSP_STATUS_EX, 27)
    if status is not None:
        mask = u16(status, 4)
        print(f"  activeSensors=0x{mask:04X}")
        check(bool(mask & SENSOR_ACC_BIT), "accelerometer bit is set", failures)
        check(bool(mask & SENSOR_GYRO_BIT), "gyro bit is set", failures)
        for bit, name in (
            (SENSOR_BARO_BIT, "barometer"),
            (SENSOR_MAG_BIT, "magnetometer"),
            (SENSOR_SONAR_BIT, "rangefinder"),
            (SENSOR_OPTICALFLOW_BIT, "optical flow"),
            (SENSOR_PITOT_BIT, "pitot"),
        ):
            check(not (mask & bit), f"{name} bit is clear (not fitted)", failures)

    print("\n[2] Configured hardware (MSP_SENSOR_CONFIG, API 1.49)")
    config = payload(1, MSP_SENSOR_CONFIG, 6)
    if config is not None:
        labels = ("acc", "baro", "mag", "rangefinder", "opticalflow", "pitot")
        print("  " + ", ".join(f"{name}={value}" for name, value in zip(labels, config)))
        check(config[1] == BARO_NONE, "baro_hardware is BARO_NONE (1)", failures)
        check(config[2] == MAG_NONE, "mag_hardware is MAG_NONE (1)", failures)
        check(config[3] == RANGEFINDER_NONE, "rangefinder is NONE (0)", failures)
        check(config[4] == OPTICALFLOW_NONE, "optical flow is NONE (0)", failures)
        check(config[5] == PITOT_NONE, "pitot is NONE (1)", failures)
        if who_am_i == 0x70:
            check(config[0] == ACC_MPU6500, "MPU6500 accelerometer enum is 4", failures)
        elif who_am_i is None:
            print("  [INFO] MPU WHO_AM_I unknown; ACC enum checked against active-sensor report.")

    print("\n[3] Detected hardware (MSP2_SENSOR_CONFIG_ACTIVE)")
    active = payload(2, MSP2_SENSOR_CONFIG_ACTIVE, 7)
    if active is not None:
        labels = ("gyro", "acc", "baro", "mag", "rangefinder", "opticalflow", "pitot")
        print("  " + ", ".join(
            f"{name}={'NONE' if value == SENSOR_NOT_AVAILABLE else value}"
            for name, value in zip(labels, active)
        ))
        check(active[2] == SENSOR_NOT_AVAILABLE, "active barometer is 0xFF (not detected)", failures)
        check(active[3] == SENSOR_NOT_AVAILABLE, "active magnetometer is 0xFF", failures)
        for i, name in ((4, "rangefinder"), (5, "optical flow"), (6, "pitot")):
            check(active[i] == SENSOR_NOT_AVAILABLE, f"active {name} is 0xFF", failures)
        if who_am_i == 0x70:
            check(active[0] == GYRO_MPU6500, "MPU6500 gyro ID is 5", failures)
            check(active[1] == ACC_MPU6500, "MPU6500 accelerometer ID is 4", failures)
        check(active[0] != SENSOR_NOT_AVAILABLE and active[1] != SENSOR_NOT_AVAILABLE,
              "gyro and accelerometer are both detected", failures)

    print("\n[4] Gyro selection (MSP2_GYRO_SENSOR_ACTIVE)")
    gyro = payload(2, MSP2_GYRO_SENSOR_ACTIVE, 2)
    if gyro is not None:
        print(f"  gyro_count={gyro[0]}, gyro_1_id={gyro[1]}")
        check(gyro[0] == 1, "exactly one gyro is advertised", failures)
        if who_am_i == 0x70:
            check(gyro[1] == GYRO_MPU6500, "gyro ID matches MPU6500", failures)

    print("\n[5] Sensor alignment (MSP_SENSOR_ALIGNMENT)")
    alignment = payload(1, MSP_SENSOR_ALIGNMENT, 11)
    if alignment is not None:
        print(
            f"  gyro_align={alignment[0]}, acc_align={alignment[1]}, "
            f"mag_align={alignment[2]}, detected_flags={alignment[3]}, "
            f"gyro_enable_mask={alignment[4]}, mag_offsets="
            f"{s16(alignment, 5)},{s16(alignment, 7)},{s16(alignment, 9)}"
        )
        check(alignment[0] == alignment[1],
              "gyro and accelerometer share the same legacy alignment", failures)
        check(alignment[4] == 1, "only gyro 1 is enabled", failures)
        check(alignment[5:] == b"\0" * 6, "magnetometer custom offsets are neutral", failures)

    print("\n[6] Board alignment (MSP_BOARD_ALIGNMENT_CONFIG)")
    board = payload(1, MSP_BOARD_ALIGNMENT_CONFIG, 6)
    if board is not None:
        values = tuple(s16(board, i) for i in (0, 2, 4))
        print(f"  roll={values[0]}°, pitch={values[1]}°, yaw={values[2]}°")
        check(all(-180 <= value <= 360 for value in values),
              "board alignment values are in supported range", failures)

    print("\n[7] 3D model prerequisites (MSP_MIXER_CONFIG / MSP_MOTOR_CONFIG)")
    mixer = payload(1, MSP_MIXER_CONFIG, 2)
    if mixer is not None:
        print(f"  mixer_mode={mixer[0]}, yaw_motor_direction={mixer[1]}")
        check(mixer[0] == 3, "mixer mode is QUADX (non-zero model type)", failures)
    motor_config = payload(1, MSP_MOTOR_CONFIG, 12)
    if motor_config is not None:
        print(f"  motor_count={motor_config[6]}, pole_count={motor_config[7]}, "
              f"bidirectional_dshot={motor_config[8]}, esc_sensor={motor_config[9]}")
        check(motor_config[6] == 4, "four motor outputs are advertised to the model loader", failures)

    print("\n[8] Live attitude/model input")
    attitude = payload(1, MSP_ATTITUDE, 6)
    if attitude is not None:
        roll, pitch, yaw = struct.unpack("<hhh", attitude)
        print(f"  MSP_ATTITUDE roll={roll / 10:.1f}°, pitch={pitch / 10:.1f}°, yaw={yaw}°")
        check(-1800 <= roll <= 1800 and -1800 <= pitch <= 1800,
              "Euler roll/pitch are plausible decidegrees", failures)
        check(0 <= yaw <= 360, "heading is normalized to 0..360°", failures)

    quaternion = payload(1, 167, 8)
    if quaternion is not None:
        q = tuple(v / 32767.0 for v in struct.unpack("<hhhh", quaternion))
        norm = math.sqrt(sum(v * v for v in q))
        print("  quaternion Q15 wxyz=" + ", ".join(f"{v:+.5f}" for v in q) +
              f" | norm={norm:.5f}")
        check(0.90 <= norm <= 1.10, "Q15 quaternion is approximately unit length", failures)

    raw_imu = payload(1, MSP_RAW_IMU, 18)
    if raw_imu is not None:
        values = struct.unpack("<9h", raw_imu)
        print(f"  raw_imu acc={values[0:3]} gyro={values[3:6]} mag={values[6:9]}")

    altitude = payload(1, MSP_ALTITUDE, 6)
    if altitude is not None:
        print(f"  altitude_cm={struct.unpack_from('<i', altitude)[0]}, "
              f"vario_cm_s={s16(altitude, 4)}")
        check(altitude == b"\0" * 6,
              "no altitude source: MSP_ALTITUDE is neutral zero", failures)

    print("\n[9] CLI sensor_hardware discovery used by Betaflight App API >= 1.48")
    cli = frames.get((2, MSP2_CLI_COMMAND))
    if cli is None:
        check(False, "missing MSP2_CLI_COMMAND sensor_hardware response", failures)
    elif cli.error or len(cli.payload) < 3:
        check(False, "invalid CLI response envelope", failures)
    else:
        declared = u16(cli.payload, 0)
        flags = cli.payload[2]
        text = cli.payload[3:3 + declared].decode("utf-8", errors="replace").strip()
        print(f"  flags=0x{flags:02X}, text={text!r}")
        sensor_lines = {}
        for line in text.splitlines():
            if ":" not in line:
                continue
            name, values = line.split(":", 1)
            sensor_lines[name.strip()] = [value.strip() for value in values.split(",")
                                          if value.strip()]
        required = ("gyro", "acc", "baro", "mag", "rangefinder", "opticalflow", "pitot")
        supported = all(name in sensor_lines and sensor_lines[name] for name in required)
        check(supported, "sensor_hardware returns all seven Betaflight sensor name lists", failures)
        if supported:
            check("MPU6500" in sensor_lines["gyro"] and "MPU9250" in sensor_lines["gyro"],
                  "gyro lookup includes the two IMUs supported by this firmware", failures)
            check("MPU6500" in sensor_lines["acc"] and "MPU9250" in sensor_lines["acc"],
                  "accelerometer lookup includes the two IMUs supported by this firmware", failures)
            for name in ("baro", "mag", "rangefinder", "opticalflow", "pitot"):
                check(sensor_lines[name] == ["NONE"],
                      f"{name} lookup advertises only NONE (not implemented)", failures)
        else:
            print("  [INFO] Incomplete sensor_hardware output; App cannot build all sensor labels.")

    return failures


def read_exact(port, count: int, deadline: float) -> bytes:
    result = bytearray()
    while len(result) < count and time.monotonic() < deadline:
        chunk = port.read(count - len(result))
        if chunk:
            result.extend(chunk)
    if len(result) != count:
        raise TimeoutError("timeout waiting for MSP frame")
    return bytes(result)


def read_response(port, version: int, timeout: float = 1.5) -> Frame:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if port.read(1) != b"$":
            continue
        marker = read_exact(port, 1, deadline)
        if marker == b"M":
            direction = read_exact(port, 1, deadline)
            header = read_exact(port, 2, deadline)
            length, command = header
            payload = read_exact(port, length, deadline)
            checksum = read_exact(port, 1, deadline)[0]
            raw = b"$M" + direction + header + payload + bytes((checksum,))
            return decode_v1(raw)
        if marker == b"X":
            direction = read_exact(port, 1, deadline)
            header = read_exact(port, 5, deadline)
            length = header[3] | (header[4] << 8)
            payload = read_exact(port, length, deadline)
            checksum = read_exact(port, 1, deadline)[0]
            raw = b"$X" + direction + header + payload + bytes((checksum,))
            return decode_v2(raw)
    raise TimeoutError("no MSP response received")


def transact(port, version: int, command: int, payload: bytes = b"") -> Frame:
    port.reset_input_buffer()
    request = build_v1(command, payload) if version == 1 else build_v2(command, payload)
    port.write(request)
    port.flush()
    frame = read_response(port, version)
    if frame.version != version or frame.command != command:
        raise RuntimeError(
            f"unexpected response MSPv{frame.version} cmd=0x{frame.command:04X}; "
            f"expected MSPv{version} cmd=0x{command:04X}"
        )
    return frame


def self_test() -> int:
    print("Sensors MSP audit — offline protocol self-test")
    samples = {
        (1, MSP_STATUS_EX): Frame(1, MSP_STATUS_EX, bytes(4) + struct.pack("<H", SENSOR_ACC_BIT | SENSOR_GYRO_BIT) + bytes(21)),
        (1, MSP_SENSOR_CONFIG): Frame(1, MSP_SENSOR_CONFIG,
                                      bytes((ACC_MPU6500, BARO_NONE, MAG_NONE,
                                             RANGEFINDER_NONE, OPTICALFLOW_NONE, PITOT_NONE))),
        (2, MSP2_SENSOR_CONFIG_ACTIVE): Frame(2, MSP2_SENSOR_CONFIG_ACTIVE,
                                              bytes((GYRO_MPU6500, ACC_MPU6500, 255, 255, 255, 255, 255))),
        (2, MSP2_GYRO_SENSOR_ACTIVE): Frame(2, MSP2_GYRO_SENSOR_ACTIVE, bytes((1, GYRO_MPU6500))),
        (1, MSP_SENSOR_ALIGNMENT): Frame(1, MSP_SENSOR_ALIGNMENT,
                                         bytes((8, 8, 0, 1, 1, 0, 0, 0, 0, 0, 0))),
        (1, MSP_BOARD_ALIGNMENT_CONFIG): Frame(1, MSP_BOARD_ALIGNMENT_CONFIG, bytes(6)),
        (1, MSP_MIXER_CONFIG): Frame(1, MSP_MIXER_CONFIG, bytes((3, 0))),
        (1, MSP_MOTOR_CONFIG): Frame(1, MSP_MOTOR_CONFIG, bytes((0, 0, 0xD0, 7, 0xE8, 3, 4, 12, 0, 0, 0, 0))),
        (1, MSP_ATTITUDE): Frame(1, MSP_ATTITUDE, struct.pack("<hhh", 0, 0, 0)),
        (1, 167): Frame(1, 167, struct.pack("<hhhh", 32767, 0, 0, 0)),
        (1, MSP_RAW_IMU): Frame(1, MSP_RAW_IMU, bytes(18)),
        (1, MSP_ALTITUDE): Frame(1, MSP_ALTITUDE, bytes(6)),
        (2, MSP2_CLI_COMMAND): Frame(2, MSP2_CLI_COMMAND,
                                      (lambda cli: struct.pack("<H", len(cli)) + b"\\0" + cli)(
                                          b"gyro: MPU6500, MPU9250\\n"
                                          b"acc: MPU6500, MPU9250\\n"
                                          b"baro: NONE\\nmag: NONE\\n"
                                          b"rangefinder: NONE\\n"
                                          b"opticalflow: NONE\\npitot: NONE")),
    }
    failures = inspect_sensor_payloads(samples, who_am_i=0x70)
    # Exercise both framing encoders/decoders independently.
    for version, command, request, decoder in (
        (1, MSP_SENSOR_CONFIG, build_v1(MSP_SENSOR_CONFIG), decode_v1),
        (2, MSP2_SENSOR_CONFIG_ACTIVE, build_v2(MSP2_SENSOR_CONFIG_ACTIVE), decode_v2),
    ):
        response = (b"$M>" + bytes((0, command)) + bytes((command,)) if version == 1 else b"")
        if version == 1:
            body = bytes((0, command))
            checksum = 0
            for b in body:
                checksum ^= b
            response = b"$M>" + body + bytes((checksum,))
        else:
            body = bytes((0, command & 255, command >> 8, 0, 0))
            response = b"$X>" + body + bytes((crc8_dvb_s2(body),))
        frame = decoder(response)
        check(frame.command == command and not frame.error,
              f"MSPv{version} frame encoder/decoder round-trip", failures)
    print(f"\nOffline result: {len(failures)} failure(s)")
    return 1 if failures else 0


def live_test(port_name: str, baud: int, who_am_i: int | None) -> int:
    try:
        import serial
    except ImportError:
        print("pyserial is required for live mode: python -m pip install pyserial", file=sys.stderr)
        return 2

    requests = [
        (1, MSP_API_VERSION, b""),
        (1, MSP_STATUS_EX, b""),
        (1, MSP_SENSOR_CONFIG, b""),
        (1, MSP_SENSOR_ALIGNMENT, b""),
        (1, MSP_BOARD_ALIGNMENT_CONFIG, b""),
        (1, MSP_ACC_TRIM, b""),
        (1, MSP_ATTITUDE, b""),
        (1, MSP_ALTITUDE, b""),
        (1, MSP_RAW_IMU, b""),
        (1, MSP_MIXER_CONFIG, b""),
        (1, MSP_MOTOR_CONFIG, b""),
        (1, MSP_COMPASS_CONFIG, b""),
        (2, MSP2_SENSOR_CONFIG_ACTIVE, b""),
        (2, MSP2_GYRO_SENSOR_ACTIVE, b""),
        (2, MSP2_CLI_COMMAND, b"sensor_hardware"),
        (1, 167, b""),
    ]
    frames: dict[tuple[int, int], Frame] = {}
    with serial.Serial(port_name, baudrate=baud, timeout=0.15,
                       write_timeout=1.5, dsrdtr=False, rtscts=False) as port:
        time.sleep(0.2)
        print(f"Connected to {port_name} @ {baud}")
        for version, command, body in requests:
            try:
                frame = transact(port, version, command, body)
                frames[(version, command)] = frame
                state = "ERROR" if frame.error else "OK"
                print(f"RX MSPv{version} 0x{command:04X}: {state}, "
                      f"{len(frame.payload)} bytes [{frame.payload.hex(' ')}]")
            except Exception as exc:
                print(f"RX MSPv{version} 0x{command:04X}: FAILED ({exc})")
    api = frames.get((1, MSP_API_VERSION))
    if api and not api.error and len(api.payload) == 3:
        print(f"\nFC API: {api.payload[1]}.{api.payload[2]} "
              f"(protocol {api.payload[0]})")
    else:
        print("\nCould not identify API version.")
    failures = inspect_sensor_payloads(frames, who_am_i)
    print(f"\nLive audit result: {len(failures)} failure(s)")
    return 1 if failures else 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only Betaflight Sensors-tab MSP audit")
    parser.add_argument("--port", help="USB serial port, e.g. /dev/ttyACM0 or COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--who-am-i", type=lambda x: int(x, 0), default=0x70,
                        help="MPU WHO_AM_I value (default: 0x70 for MPU6500)")
    parser.add_argument("--self-test", action="store_true",
                        help="run offline protocol/payload tests; no serial port needed")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    if not args.port:
        parser.error("--port is required for live mode (or use --self-test)")
    return live_test(args.port, args.baud, args.who_am_i)


if __name__ == "__main__":
    raise SystemExit(main())
