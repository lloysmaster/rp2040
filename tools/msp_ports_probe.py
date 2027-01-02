#!/usr/bin/env python3
"""Probe the RP2040's real USB CDC MSP and Betaflight App CLI responses.

Install: python -m pip install pyserial
Run:     python tools/msp_ports_probe.py
         python tools/msp_ports_probe.py --port /dev/ttyACM0

This checks the wire protocol, not the host-side MSP parser. In particular,
Betaflight App CLI commands use STX/ETX raw CDC framing; they are NOT MSP2
0x3012 requests.
"""
from __future__ import annotations

import argparse
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("Falta pyserial. Instale con: python -m pip install pyserial", file=sys.stderr)
    raise SystemExit(2)


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_v1(command: int) -> bytes:
    body = bytes((0, command))
    checksum = body[0] ^ body[1]
    return b"$M<" + body + bytes((checksum,))


def read_exact(port: serial.Serial, count: int, deadline: float) -> bytes:
    data = bytearray()
    while len(data) < count and time.monotonic() < deadline:
        chunk = port.read(count - len(data))
        if chunk:
            data.extend(chunk)
    if len(data) != count:
        raise TimeoutError("timeout esperando respuesta MSP")
    return bytes(data)


def msp_v1(port: serial.Serial, command: int, timeout: float = 1.5) -> bytes:
    port.reset_input_buffer()
    port.write(build_v1(command))
    port.flush()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if port.read(1) != b"$":
            continue
        if port.read(1) != b"M":
            continue
        direction = read_exact(port, 1, deadline)
        if direction not in (b">", b"!"):
            continue
        size, code = read_exact(port, 2, deadline)
        payload = read_exact(port, size, deadline)
        checksum = read_exact(port, 1, deadline)[0]
        expected = size ^ code
        for byte in payload:
            expected ^= byte
        if checksum != expected:
            raise ValueError(f"MSPv1 checksum incorrecto para comando {command}")
        if code != command:
            continue
        if direction == b"!":
            raise RuntimeError(f"el FC rechazó MSPv1 comando {command}")
        return payload
    raise TimeoutError(f"sin respuesta a MSPv1 comando {command}")


def cli_command(port: serial.Serial, command: str, timeout: float = 2.5) -> str:
    encoded = command.encode("ascii")
    if not encoded or any(byte < 0x20 or byte > 0x7E for byte in encoded):
        raise ValueError("comando CLI inválido")
    port.reset_input_buffer()
    port.write(b"\x02" + encoded + b"\n\x03")
    port.flush()

    deadline = time.monotonic() + timeout
    started = False
    response = bytearray()
    while time.monotonic() < deadline:
        chunk = port.read(1)
        if not chunk:
            continue
        byte = chunk[0]
        if not started:
            if byte == 0x02:
                started = True
            continue
        if byte == 0x03:
            return response.decode("ascii", errors="replace").replace("\r", "").strip()
        response.append(byte)
    raise TimeoutError(f"sin respuesta CLI STX/ETX a {command!r}")


def decode_serial_config(payload: bytes) -> list[tuple[int, bytes]]:
    if not payload:
        raise ValueError("COMMON_SERIAL_CONFIG vacío")
    count = payload[0]
    if count == 0 or (len(payload) - 1) % count:
        raise ValueError(f"COMMON_SERIAL_CONFIG longitud inconsistente: {len(payload)} bytes, {count} puertos")
    record_size = (len(payload) - 1) // count
    if record_size < 9:
        raise ValueError(f"registro serial demasiado corto: {record_size} bytes")
    records = []
    offset = 1
    for _ in range(count):
        records.append((payload[offset], payload[offset + 1:offset + record_size]))
        offset += record_size
    return records


def identify(port: serial.Serial) -> bool:
    try:
        api = msp_v1(port, 1)
        variant = msp_v1(port, 2)
        version = msp_v1(port, 3)
        return len(api) == 3 and variant == b"BTFL" and len(version) == 3
    except Exception:
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnóstico real MSP/Ports del RP2040")
    parser.add_argument("--port", help="puerto USB CDC; por defecto autodetección")
    parser.add_argument("--baud", type=int, default=115200, help="baud nominal USB CDC (default: 115200)")
    args = parser.parse_args()

    candidates = [args.port] if args.port else [
        item.device for item in list_ports.comports()
        if (item.vid is not None and item.pid is not None)
        or item.device.lower().startswith(("/dev/ttyacm", "/dev/ttyusb"))
        or item.device.lower().startswith("com")
    ]
    if not candidates:
        print("No se encontraron puertos USB serie. Use --port para seleccionar uno.")
        return 2

    connected = None
    for device in candidates:
        try:
            candidate = serial.Serial(device, args.baud, timeout=0.1, write_timeout=1)
            time.sleep(0.15)
            if identify(candidate):
                connected = candidate
                print(f"FC detectado en {device}")
                break
            candidate.close()
        except Exception as exc:
            print(f"{device}: {exc}")

    if connected is None:
        print("No se encontró un dispositivo MSP BTFL compatible.")
        return 2

    try:
        api = msp_v1(connected, 1)
        variant = msp_v1(connected, 2)
        version = msp_v1(connected, 3)
        print(f"MSP API: {api[0]}.{api[1]}.{api[2]}")
        print(f"FC variant: {variant.decode('ascii', errors='replace')}")
        print(f"FC version: {version[0]}.{version[1]}.{version[2]}")
        if tuple(version) < (4, 5, 4):
            print("FAIL: FC_VERSION está por debajo del gate CLI 4.5.4 de Betaflight App.")
            return 1

        # MSP2_COMMON_SERIAL_CONFIG is MSPv2, built explicitly here.
        command = 0x1009
        body = bytes((0, command & 0xFF, command >> 8, 0, 0))
        connected.reset_input_buffer()
        connected.write(b"$X<" + body + bytes((crc8_dvb_s2(body),)))
        connected.flush()
        deadline = time.monotonic() + 1.5
        serial_payload = None
        while time.monotonic() < deadline:
            if connected.read(1) != b"$":
                continue
            if connected.read(1) != b"X":
                continue
            direction = read_exact(connected, 1, deadline)
            header = read_exact(connected, 5, deadline)
            flags = header[0]
            code = header[1] | (header[2] << 8)
            size = header[3] | (header[4] << 8)
            data = read_exact(connected, size, deadline)
            crc = read_exact(connected, 1, deadline)[0]
            if crc8_dvb_s2(header + data) != crc:
                raise ValueError("CRC MSPv2 incorrecto")
            if code == command and direction == b">" and flags == 0:
                serial_payload = data
                break
            if code == command and direction == b"!":
                raise RuntimeError("el FC rechazó COMMON_SERIAL_CONFIG")
        if serial_payload is None:
            raise TimeoutError("sin respuesta a MSP2_COMMON_SERIAL_CONFIG (0x1009)")
        ports = decode_serial_config(serial_payload)
        print(f"COMMON_SERIAL_CONFIG: {len(serial_payload)} bytes, {len(ports)} puertos")
        for identifier, fields in ports:
            mask = int.from_bytes(fields[:4], "little")
            print(f"  identifier={identifier}, function_mask={mask:#010x}")
            if mask != 0:
                print("FAIL: API 1.49 espera máscaras de función en cero.")
                return 1
        if {identifier for identifier, _ in ports} != {20, 50}:
            print("FAIL: se esperaban los identificadores VCP=20 y UART0=50.")
            return 1

        print("\nCLI peripherals:")
        peripherals = cli_command(connected, "peripherals")
        print(peripherals or "<respuesta vacía>")
        lines = [line.strip() for line in peripherals.splitlines() if line.strip()]
        required = any(line.startswith("serial VCP:") for line in lines)
        required &= any(line.startswith("serial UART0:") for line in lines)
        if not required:
            print("FAIL: faltan las líneas VCP/UART0 que consume Ports.")
            return 1
        if not any(line.startswith("gyro 0:") for line in lines):
            print("WARN: no se informó gyro 0; revisar detección/snapshot IMU.")
        print("\nCLI get rx_uart:")
        rx_uart = cli_command(connected, "get rx_uart")
        print(rx_uart or "<respuesta vacía>")
        if "rx_uart = UART0" not in rx_uart:
            print("FAIL: la asignación RX no coincide con UART0.")
            return 1
        print("\nCLI set rx_uart = UART0 (idempotente):")
        set_result = cli_command(connected, "set rx_uart = UART0")
        print(set_result or "<respuesta vacía>")
        if "###ERROR" in set_result:
            print("FAIL: el firmware rechazó conservar UART0.")
            return 1
        print("\nCLI set rx_uart = VCP (debe rechazarse):")
        rejected = cli_command(connected, "set rx_uart = VCP")
        print(rejected or "<respuesta vacía>")
        if "###ERROR" not in rejected:
            print("FAIL: el firmware no protegió la asignación física fija.")
            return 1
        print("\nPASS: MSP identity, serial inventory y CLI raw STX/ETX respondieron.")
        return 0
    finally:
        connected.close()


if __name__ == "__main__":
    raise SystemExit(main())
