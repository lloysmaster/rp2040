#!/usr/bin/env python3
"""
MSP runtime configuration audit for the RP2040 flight controller.

Install:
    python -m pip install pyserial

Examples:
    python tools/msp_config_audit.py                 # autodetect RP2040 MSP port
    python tools/msp_config_audit.py --list-ports     # list serial ports
    python tools/msp_config_audit.py --port COM6      # select manually if needed
    python tools/msp_config_audit.py --set-v1 202:HEX_PAYLOAD
    python tools/msp_config_audit.py --set-v2 0x3013:HEX_PAYLOAD
    python tools/msp_config_audit.py --set-filter-config 120,250,100,500,130,420

The setter payload is supplied as hexadecimal exactly as transmitted on MSP.
The filter convenience option sends the RP2040 MSPv2 0x3016 extension.
This tool does not guess Betaflight scales or silently rewrite payloads.
It captures runtime readback before/after and cross-checks the composite
RP2040 audit command against the standard/private readback commands.
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass

from serial.tools import list_ports

try:
    import serial
except ImportError:
    print("Falta pyserial. Instale con: python -m pip install pyserial", file=sys.stderr)
    raise SystemExit(2)


CMD_PID = 112
CMD_RC_TUNING = 111
CMD_FILTER_CONFIG = 92
CMD_AUDIT = 0xF00E
CMD_PID_STATUS = 0xF00C
CMD_FILTER_STATUS = 0x300B
CMD_SET_FILTER_CONFIG = 0x3016


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


@dataclass
class Frame:
    version: int
    command: int
    payload: bytes
    error: bool


def parse_hex(value: str) -> bytes:
    cleaned = value.replace(" ", "").replace(":", "").replace(",", "")
    if cleaned.startswith("0x"):
        cleaned = cleaned[2:]
    if len(cleaned) % 2:
        raise argparse.ArgumentTypeError("hexadecimal con cantidad impar de dígitos")
    try:
        return bytes.fromhex(cleaned)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def parse_filter_config(value: str) -> bytes:
    try:
        values = [int(part.strip(), 0) for part in value.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("use seis enteros: gyro_lpf1,gyro_lpf2,dterm,q_x100,min_hz,max_hz") from exc
    if len(values) != 6 or any(not 0 <= item <= 65535 for item in values):
        raise argparse.ArgumentTypeError("se requieren seis valores U16")
    gyro1, gyro2, dterm, q_x100, min_hz, max_hz = values
    if not (20 <= gyro1 <= 800 and 20 <= gyro2 <= 800 and
            20 <= dterm <= 500 and 100 <= q_x100 <= 2000 and
            112 <= min_hz < max_hz <= 444):
        raise argparse.ArgumentTypeError(
            "límites: gyro LPF1/2 20..800 Hz; D-term 20..500 Hz; "
            "SDFT Q 1.00..20.00; banda 112..444 Hz y min < max"
        )
    payload = bytearray((1,))
    for item in values:
        payload.extend((item & 0xFF, item >> 8))
    return bytes(payload)


def parse_command_payload(value: str) -> tuple[int, bytes]:
    try:
        command_text, payload_text = value.split(":", 1)
        command = int(command_text, 0)
        payload = parse_hex(payload_text)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        raise argparse.ArgumentTypeError(
            "formato esperado CMD:HEX, por ejemplo 202:960000..."
        ) from exc
    return command, payload


def build_v1(command: int, payload: bytes) -> bytes:
    if not 0 <= command <= 255 or len(payload) > 255:
        raise ValueError("MSPv1 requiere comando y payload de hasta 255")
    header = bytes((len(payload), command))
    checksum = 0
    for value in header + payload:
        checksum ^= value
    return b"$M<" + header + payload + bytes((checksum,))


def build_v2(command: int, payload: bytes) -> bytes:
    if not 0 <= command <= 0xFFFF or len(payload) > 0xFFFF:
        raise ValueError("comando/payload MSPv2 fuera de rango")
    body = bytes((0, command & 0xFF, command >> 8,
                  len(payload) & 0xFF, len(payload) >> 8)) + payload
    return b"$X<" + body + bytes((crc8_dvb_s2(body),))


def read_exact(port: serial.Serial, count: int, deadline: float) -> bytes:
    result = bytearray()
    while len(result) < count and time.monotonic() < deadline:
        chunk = port.read(count - len(result))
        if chunk:
            result.extend(chunk)
    if len(result) != count:
        raise TimeoutError("timeout esperando trama MSP")
    return bytes(result)


def read_frame(port: serial.Serial, timeout: float = 1.5) -> Frame:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        first = port.read(1)
        if first != b"$":
            continue
        proto = read_exact(port, 1, deadline)
        if proto == b"M":
            direction = read_exact(port, 1, deadline)
            if direction not in (b">", b"!"):
                continue
            header = read_exact(port, 2, deadline)
            length, command = header
            payload = read_exact(port, length, deadline)
            checksum = read_exact(port, 1, deadline)[0]
            check = length ^ command
            for value in payload:
                check ^= value
            if check != checksum:
                raise ValueError("checksum MSPv1 incorrecto")
            return Frame(1, command, payload, direction == b"!")
        if proto == b"X":
            direction = read_exact(port, 1, deadline)
            if direction not in (b">", b"!"):
                continue
            header = read_exact(port, 5, deadline)
            flags = header[0]
            command = header[1] | (header[2] << 8)
            length = header[3] | (header[4] << 8)
            payload = read_exact(port, length, deadline)
            checksum = read_exact(port, 1, deadline)[0]
            body = header + payload
            if crc8_dvb_s2(body) != checksum:
                raise ValueError("CRC MSPv2 incorrecto")
            if flags != 0:
                raise ValueError(f"flags MSPv2 inesperados: 0x{flags:02X}")
            return Frame(2, command, payload, direction == b"!")
    raise TimeoutError("no se recibió una trama MSP")


def transact(port: serial.Serial, version: int, command: int,
             payload: bytes = b"", timeout: float = 1.5) -> Frame:
    port.reset_input_buffer()
    port.write(build_v1(command, payload) if version == 1
               else build_v2(command, payload))
    port.flush()
    frame = read_frame(port, timeout)
    if frame.version != version or frame.command != command:
        raise RuntimeError(
            f"respuesta inesperada: MSPv{frame.version} cmd={frame.command:#x}, "
            f"esperaba MSPv{version} cmd={command:#x}"
        )
    if frame.error:
        raise RuntimeError(
            f"el FC rechazó MSPv{version} cmd={command:#x}; "
            "revisar armado, longitud, escala y límites"
        )
    return frame


def describe_ports() -> list:
    ports = sorted(list_ports.comports(), key=lambda item: item.device)
    if not ports:
        print("No se encontraron puertos serie.")
    else:
        print("Puertos serie detectados:")
        for item in ports:
            hwid = item.hwid or "sin identificadores USB"
            description = item.description or "sin descripción"
            print(f"  {item.device}: {description} [{hwid}]")
    return ports


def is_usb_serial_port(item) -> bool:
    """Ignore legacy UART nodes (ttyS*) and probe actual USB serial devices."""
    device = item.device.lower()
    return (item.vid is not None and item.pid is not None) or \
           device.startswith(("/dev/ttyacm", "/dev/ttyusb")) or \
           device.startswith("com")


def probe_msp_identity(port: serial.Serial, timeout: float) -> tuple[bytes, bytes]:
    """Identify an MSP flight controller using standard Betaflight MSPv1 queries."""
    api = transact(port, 1, 1, timeout=timeout).payload  # MSP_API_VERSION
    if len(api) != 3:
        raise ValueError(f"MSP_API_VERSION inesperado: {len(api)} bytes")
    variant = transact(port, 1, 2, timeout=timeout).payload  # MSP_FC_VARIANT
    if len(variant) != 4:
        raise ValueError(f"MSP_FC_VARIANT inesperado: {len(variant)} bytes")
    if variant != b"BTFL":
        raise ValueError(f"variante MSP no compatible: {variant!r}")
    return api, variant


def autodetect_port(baud: int, timeout: float) -> str:
    """Find the unique USB serial port that identifies itself as a BTFL MSP FC."""
    ports = describe_ports()
    candidates = [item for item in ports if is_usb_serial_port(item)]
    if not candidates:
        raise RuntimeError(
            "No hay puertos serie USB candidatos. Conecte el controlador "
            "y compruebe que el sistema lo enumere."
        )

    responsive = []
    busy = []
    probe_timeout = min(max(timeout, 0.35), 1.0)
    for item in candidates:
        try:
            with serial.Serial(item.device, baud, timeout=0.08,
                               write_timeout=probe_timeout,
                               dsrdtr=False, rtscts=False) as candidate:
                time.sleep(0.15)
                api, variant = probe_msp_identity(candidate, probe_timeout)
                responsive.append(item.device)
                print(
                    f"  {item.device}: MSP {variant.decode('ascii')} "
                    f"API {api[1]}.{api[2]} / protocolo {api[0]} (controlador identificado)"
                )
        except (OSError, serial.SerialException) as exc:
            message = str(exc).lower()
            if "busy" in message or "resource busy" in message or "access is denied" in message:
                busy.append(item.device)
                print(f"  {item.device}: ocupado por otro proceso")
            else:
                print(f"  {item.device}: no se pudo abrir ({exc})")
        except (TimeoutError, ValueError, RuntimeError) as exc:
            print(f"  {item.device}: no responde a la identificación MSP estándar ({exc})")

    if not responsive and busy:
        raise RuntimeError(
            "El puerto USB candidato está ocupado: " + ", ".join(busy) + ". "
            "Cierre Betaflight Configurator, monitores serie, terminales "
            "y cualquier otro programa que pueda tener abierto el puerto."
        )
    if not responsive:
        raise RuntimeError(
            "No se encontró ningún puerto USB que responda a MSP_API_VERSION "
            "(1) y MSP_FC_VARIANT (2) con variante BTFL. Verifique firmware "
            "y conexión."
        )
    if len(responsive) > 1:
        raise RuntimeError(
            "Más de un puerto respondió como controlador BTFL: "
            + ", ".join(responsive)
            + ". Seleccione uno con --port."
        )
    return responsive[0]


def u16(data: bytes, offset: int) -> int:
    return data[offset] | (data[offset + 1] << 8)


def decode_audit(data: bytes) -> dict:
    if len(data) != 110 or data[0] != 1:
        raise ValueError(f"CONFIG_AUDIT incompatible: len={len(data)}, schema={data[0] if data else 'vacío'}")
    filters = data[44:93]
    dyn = data[93:110]
    axes = ("roll", "pitch", "yaw")
    return {
        "valid": bool(data[1] & 1),
        "armed": bool(data[1] & 2),
        "pid_legacy": data[2:11],
        "ff_gain_milli": [u16(data, 11 + 2 * i) for i in range(3)],
        "ff_cap": [u16(data, 17 + 2 * i) for i in range(3)],
        "iterm_mask": data[23],
        "iterm_relax_drad_s": [u16(data, 24 + 2 * i) for i in range(3)],
        "anti_gravity": {
            "enabled": bool(data[30]),
            "boost_milli": u16(data, 31),
            "throttle_delta": u16(data, 33),
            "decay_ms": u16(data, 35),
        },
        "rates": {
            "base_rate_dps": u16(data, 37),
            "rc_rate_pct": data[39],
            "expo_pct": data[40],
            "super_rate_pct": list(data[41:44]),
        },
        "filters": {
            "gyro_lpf1_hz": filters[20] | (filters[21] << 8),
            "gyro_lpf2_hz": filters[22] | (filters[23] << 8),
            "gyro_lpf1_type": filters[24],
            "gyro_lpf2_type": filters[25],
            "dterm_lpf_hz": filters[1] | (filters[2] << 8),
            "dterm_stage_count": filters[17],
            "hardware_lpf_mode": filters[18],
            "dynamic_notch_q_x100": filters[39] | (filters[40] << 8),
            "dynamic_notch_min_hz": filters[41] | (filters[42] << 8),
            "rpm_harmonics": filters[43],
            "rpm_min_hz": filters[44],
            "dynamic_notch_max_hz": filters[45] | (filters[46] << 8),
            "dynamic_notch_notches_per_axis": filters[48],
            "raw_49_bytes": filters,
        },
        "dynamic_notch": {
            "active_mask": dyn[1],
            "axes": [
                {
                    "axis": axes[i],
                    "active": bool(dyn[2 + 5 * i]),
                    "candidate_hz": u16(dyn, 3 + 5 * i) / 10.0,
                    "center_hz": u16(dyn, 5 + 5 * i) / 10.0,
                } for i in range(3)
            ],
        },
    }


def print_audit(label: str, audit: dict) -> None:
    print(f"\n=== {label} ===")
    print(f"Snapshot Core 0 válido: {audit['valid']} | armado: {audit['armed']}")
    p = audit["pid_legacy"]
    print("PID legacy (P/I enteros; D en milésimas):")
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        print(f"  {axis:5s}: P={p[3*i]:3d} I={p[3*i+1]:3d} D={p[3*i+2]/1000:.3f}")
    print("Feedforward (ganancia en milésimas; cap en unidades):")
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        print(f"  {axis:5s}: gain={audit['ff_gain_milli'][i]/1000:.3f} "
              f"cap={audit['ff_cap'][i]}")
    print(f"I-term Relax: mask=0x{audit['iterm_mask']:02X}, "
          f"threshold={audit['iterm_relax_drad_s']} (0.1 rad/s)")
    print(f"Anti-Gravity: {audit['anti_gravity']}")
    print(f"Rates: {audit['rates']}")
    print("Filtros configurados:")
    for key, value in audit["filters"].items():
        if key != "raw_49_bytes":
            print(f"  {key}: {value}")
    print("Dynamic Notch runtime:")
    for axis in audit["dynamic_notch"]["axes"]:
        print(f"  {axis['axis']}: active={axis['active']} "
              f"candidate={axis['candidate_hz']:.1f}Hz "
              f"center={axis['center_hz']:.1f}Hz")


def main() -> int:
    parser = argparse.ArgumentParser(description="Auditor MSP de configuración runtime/RAM RP2040")
    parser.add_argument("--port", default="auto", help="Puerto serie; por defecto auto (detecta por respuesta MSP), o indique COM6 /dev/ttyACM0")
    parser.add_argument("--list-ports", action="store_true", help="Listar puertos serie y salir")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=1.5)
    parser.add_argument("--settle", type=float, default=0.35,
                        help="Espera después de los setters para permitir aplicación Core 0")
    parser.add_argument("--set-v1", action="append", type=parse_command_payload, default=[],
                        metavar="CMD:HEX", help="Enviar setter MSPv1; se puede repetir")
    parser.add_argument("--set-v2", action="append", type=parse_command_payload, default=[],
                        metavar="CMD:HEX", help="Enviar setter MSPv2; se puede repetir")
    parser.add_argument("--set-filter-config", type=parse_filter_config,
                        metavar="LPF1,LPF2,DTERM,QX100,MIN,MAX",
                        help="Configurar filtros runtime vía MSP2 0x3016; Q se expresa en centésimas")
    args = parser.parse_args()

    if args.list_ports:
        describe_ports()
        return 0

    selected_port = autodetect_port(args.baud, args.timeout) if args.port.lower() == "auto" else args.port

    with serial.Serial(selected_port, args.baud, timeout=0.1,
                       write_timeout=args.timeout) as port:
        time.sleep(0.15)
        print(f"Conectado a {selected_port} @ {args.baud}")

        before_frame = transact(port, 2, CMD_AUDIT, timeout=args.timeout)
        before = decode_audit(before_frame.payload)
        print_audit("ANTES", before)

        for command, payload in args.set_v1:
            print(f"\nTX MSPv1 SET cmd={command} payload[{len(payload)}]={payload.hex(' ')}")
            transact(port, 1, command, payload, args.timeout)
            print("ACK: aceptado por Core 1 (todavía no prueba aplicación en Core 0).")

        for command, payload in args.set_v2:
            print(f"\nTX MSPv2 SET cmd=0x{command:04X} payload[{len(payload)}]={payload.hex(' ')}")
            transact(port, 2, command, payload, args.timeout)
            print("ACK: aceptado por Core 1 (todavía no prueba aplicación en Core 0).")

        if args.set_filter_config is not None:
            print(f"\nTX MSPv2 SET_FILTER_CONFIG payload[{len(args.set_filter_config)}]={args.set_filter_config.hex(' ')}")
            transact(port, 2, CMD_SET_FILTER_CONFIG, args.set_filter_config, args.timeout)
            print("ACK: candidato aceptado por Core 1; verificando aplicación en Core 0.")

        if args.set_v1 or args.set_v2 or args.set_filter_config is not None:
            time.sleep(max(0.0, args.settle))

        after_frame = transact(port, 2, CMD_AUDIT, timeout=args.timeout)
        after = decode_audit(after_frame.payload)
        print_audit("DESPUÉS / RAM PUBLICADA POR CORE 0", after)
        if args.set_filter_config is not None:
            requested = [int.from_bytes(args.set_filter_config[i:i + 2], "little")
                         for i in range(1, 13, 2)]
            actual = [
                after["filters"]["gyro_lpf1_hz"],
                after["filters"]["gyro_lpf2_hz"],
                after["filters"]["dterm_lpf_hz"],
                after["filters"]["dynamic_notch_q_x100"],
                after["filters"]["dynamic_notch_min_hz"],
                after["filters"]["dynamic_notch_max_hz"],
            ]
            if actual != requested:
                raise RuntimeError(
                    f"Core 0 no confirmó la configuración de filtros: "
                    f"solicitado={requested}, aplicado={actual}"
                )
            print("OK: los seis parámetros solicitados coinciden con el snapshot de Core 0.")

        # Cross-check the unified command against independently exposed getters.
        pid = transact(port, 1, CMD_PID, timeout=args.timeout).payload
        rates = transact(port, 1, CMD_RC_TUNING, timeout=args.timeout).payload
        filters = transact(port, 1, CMD_FILTER_CONFIG, timeout=args.timeout).payload
        pid_status = transact(port, 2, CMD_PID_STATUS, timeout=args.timeout).payload
        dyn_status = transact(port, 2, CMD_FILTER_STATUS, timeout=args.timeout).payload

        checks = {
            "MSP_PID[roll/pitch/yaw] == audit PID": len(pid) >= 9 and pid[:9] == after["pid_legacy"],
            "MSP_RC_TUNING[0..4] == audit rates": len(rates) >= 5 and
                rates[:5] == bytes((after["rates"]["rc_rate_pct"],
                                    after["rates"]["expo_pct"],
                                    *after["rates"]["super_rate_pct"])),
            "MSP_FILTER_CONFIG == audit filter bytes": len(filters) == 49 and
                filters == after["filters"]["raw_49_bytes"],
            "MSP2 PID_STATUS[35..43] == audit PID": len(pid_status) == 44 and
                pid_status[35:44] == after["pid_legacy"],
            "MSP2 FILTER_STATUS == audit dynamic status": len(dyn_status) == 17 and
                dyn_status == after_frame.payload[93:110],
        }
        print("\n=== Verificación cruzada de readbacks ===")
        for description, ok in checks.items():
            print(f"  {'OK' if ok else 'ERROR'}  {description}")

        changed = before_frame.payload != after_frame.payload
        print(f"\nLa fotografía compuesta cambió: {changed}")
        print("Nota: un campo que no cambia puede ser correcto si el setter envió el mismo valor,")
        print("si el campo no tiene equivalencia en este firmware o si el firmware lo cuantiza.")
        print("Para PID legacy, P/I son enteros y D se expresa en pasos de 0.001.")
        print("FF se expresa en milésimas; rates en porcentajes; filtros en Hz/Q según el mapa.")
        return 0 if all(checks.values()) and after["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
