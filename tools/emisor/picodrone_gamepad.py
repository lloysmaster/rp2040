#!/usr/bin/env python3
"""
PicoDrone USB -> gamepad virtual.

Lee la trama serial del ESP32 y crea un control virtual. Al iniciar te pregunta el modo:

  1) vJoy  : joystick generico (DirectInput en Windows). Ejes X=Roll, Y=Pitch, Z=Throttle, Rx=Yaw.
             Ideal para simuladores (Liftoff, VelociDrone, Betaflight...). Los navegadores
             lo ven, pero sin mapeo "estandar".
  2) Xbox  : se presenta como un control Xbox 360. Chrome/Edge/Firefox y Steam lo
             detectan al instante con el mapeo estandar (stick izq = throttle/yaw,
             stick der = pitch/roll, boton A = armado).

Requisitos:
  Windows : pip install pyserial
            - modo vJoy: driver vJoy (dispositivo 1 con ejes X, Y, Z, Rx y al menos 1 boton)
            - modo Xbox: pip install vgamepad   (instala/pide el driver ViGEmBus)
  Linux   : pip install pyserial evdev   (acceso a /dev/uinput:
                                          sudo modprobe uinput ; sudo usermod -aG input $USER)

Uso:
  python picodrone_gamepad.py                 # pregunta el modo y autodetecta el puerto
  python picodrone_gamepad.py -m xbox         # salta la pregunta
  python picodrone_gamepad.py -m vjoy -p COM5 # modo y puerto manual
  python picodrone_gamepad.py --list          # lista puertos

Trama (11 bytes): 0xAA | roll i16 | pitch i16 | yaw i16 | throttle i16 | botones u8 | crc8
"""
import argparse
import struct
import sys
import time

import serial
import serial.tools.list_ports

BAUD = 921600
HEADER = 0xAA
FRAME_LEN = 11
_FRAME = struct.Struct("<B4hBB")  # header, 4 ejes, botones, crc


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class FrameParser:
    """Resincroniza solo ante basura o bytes perdidos; devuelve el ultimo frame valido."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        last = None
        while len(self.buf) >= FRAME_LEN:
            if self.buf[0] != HEADER:
                i = self.buf.find(HEADER)
                if i < 0:
                    self.buf.clear()
                    break
                del self.buf[:i]
                continue
            if len(self.buf) < FRAME_LEN:
                break
            frame = bytes(self.buf[:FRAME_LEN])
            if crc8(frame[1:10]) == frame[10]:
                _, roll, pitch, yaw, thr, btn, _ = _FRAME.unpack(frame)
                last = (roll, pitch, yaw, thr, btn)
                del self.buf[:FRAME_LEN]
            else:
                del self.buf[0]  # falso header: avanzar un byte
        if len(self.buf) > 256:  # proteccion
            del self.buf[:-FRAME_LEN]
        return last


def clamp16(v) -> int:
    return max(-32768, min(32767, int(v)))


# ---------------------------------------------------------------- vJoy (Windows, DirectInput)
VJOY_DEVICE_ID = 1
# Ejes en vJoy: X=Roll, Y=Pitch, Z=Throttle, Rx=Yaw. Boton 1 = armado.
HID_X, HID_Y, HID_Z, HID_RX = 0x30, 0x31, 0x32, 0x33


def make_vjoy(dev_id):
    import ctypes
    import os

    candidates = [
        r"C:\Program Files\vJoy\x64\vJoyInterface.dll",
        r"C:\Program Files (x86)\vJoy\x64\vJoyInterface.dll",
        r"C:\Program Files\vJoy\vJoyInterface.dll",
        "vJoyInterface.dll",
    ]
    dll = None
    for path in candidates:
        if path == "vJoyInterface.dll" or os.path.exists(path):
            try:
                dll = ctypes.WinDLL(path)
                break
            except OSError:
                continue
    if dll is None:
        sys.exit("No se encontro vJoyInterface.dll. Instala vJoy y usa Python de 64 bits.")

    dll.vJoyEnabled.restype = ctypes.c_bool
    dll.AcquireVJD.restype = ctypes.c_bool
    dll.AcquireVJD.argtypes = [ctypes.c_uint]
    dll.RelinquishVJD.argtypes = [ctypes.c_uint]
    dll.ResetVJD.argtypes = [ctypes.c_uint]
    dll.GetVJDStatus.argtypes = [ctypes.c_uint]
    dll.SetAxis.restype = ctypes.c_bool
    dll.SetAxis.argtypes = [ctypes.c_long, ctypes.c_uint, ctypes.c_uint]
    dll.SetBtn.restype = ctypes.c_bool
    dll.SetBtn.argtypes = [ctypes.c_bool, ctypes.c_uint, ctypes.c_ubyte]

    if not dll.vJoyEnabled():
        sys.exit("El driver vJoy no esta activo. Reinstalalo o reinicia la PC.")
    status = dll.GetVJDStatus(dev_id)  # 0=propio, 1=libre, 2=ocupado, 3=no existe
    if status == 3:
        sys.exit(f"El dispositivo vJoy {dev_id} no existe. Crealo en 'Configure vJoy'.")
    if status == 2 or not dll.AcquireVJD(dev_id):
        sys.exit(f"El dispositivo vJoy {dev_id} esta ocupado por otro programa.")
    dll.ResetVJD(dev_id)

    def conv(v):  # -32767..32767 -> 0..32768 (rango de vJoy)
        return (int(v) + 32767) * 32768 // 65534

    def update(roll, pitch, yaw, thr, btn):
        dll.SetAxis(conv(roll), dev_id, HID_X)
        dll.SetAxis(conv(pitch), dev_id, HID_Y)
        dll.SetAxis(conv(thr), dev_id, HID_Z)
        dll.SetAxis(conv(yaw), dev_id, HID_RX)
        dll.SetBtn(bool(btn & 1), dev_id, 1)

    def close():
        dll.RelinquishVJD(dev_id)

    return update, close


# ---------------------------------------------------------------- Xbox 360 virtual (Windows, ViGEm)
def make_xbox_windows():
    try:
        import vgamepad as vg
    except ImportError:
        sys.exit("Falta el modulo vgamepad. Instalalo con:  pip install vgamepad\n"
                 "(tambien instala el driver ViGEmBus; si pide reiniciar, reinicia).")
    try:
        pad = vg.VX360Gamepad()
    except Exception as ex:  # ViGEmBus ausente, etc.
        sys.exit(f"No se pudo crear el control Xbox virtual ({ex}).\n"
                 "Verifica que el driver ViGEmBus este instalado.")

    B = vg.XUSB_BUTTON
    buttons = (B.XUSB_GAMEPAD_A, B.XUSB_GAMEPAD_B, B.XUSB_GAMEPAD_X, B.XUSB_GAMEPAD_Y)
    held = [False] * len(buttons)

    def update(roll, pitch, yaw, thr, btn):
        # Stick izq: X=yaw, Y=throttle | Stick der: X=roll, Y=pitch (arriba = positivo en XInput)
        pad.left_joystick(x_value=clamp16(yaw), y_value=clamp16(thr))
        pad.right_joystick(x_value=clamp16(roll), y_value=clamp16(pitch))
        for i, b in enumerate(buttons):
            down = bool(btn & (1 << i))
            if down != held[i]:
                (pad.press_button if down else pad.release_button)(button=b)
                held[i] = down
        pad.update()

    def close():
        try:
            pad.reset()
            pad.update()
        except Exception:
            pass

    return update, close


# ---------------------------------------------------------------- Linux (uinput)
def make_generic_linux():
    """Joystick generico (comportamiento original)."""
    from evdev import AbsInfo, UInput, ecodes as e

    ai = AbsInfo(value=0, min=-32767, max=32767, fuzz=0, flat=0, resolution=0)
    caps = {
        e.EV_KEY: [e.BTN_SOUTH],
        e.EV_ABS: [(e.ABS_X, ai), (e.ABS_Y, ai), (e.ABS_RX, ai), (e.ABS_RY, ai)],
    }
    ui = UInput(caps, name="PicoDrone-Control", vendor=0x045E, product=0x028E, version=1)
    state = [None] * 5

    def update(roll, pitch, yaw, thr, btn):
        vals = (yaw, thr, roll, pitch, btn & 1)
        codes = (e.ABS_X, e.ABS_Y, e.ABS_RX, e.ABS_RY)
        changed = False
        for i, c in enumerate(codes):
            if state[i] != vals[i]:
                ui.write(e.EV_ABS, c, vals[i])
                changed = True
        if state[4] != vals[4]:
            ui.write(e.EV_KEY, e.BTN_SOUTH, vals[4])
            changed = True
        state[:] = vals
        if changed:
            ui.syn()

    return update, ui.close


def make_xbox_linux():
    """Control Xbox 360 completo: los navegadores lo reconocen con el mapeo estandar."""
    from evdev import AbsInfo, UInput, ecodes as e

    stick = AbsInfo(value=0, min=-32768, max=32767, fuzz=16, flat=128, resolution=0)
    trig = AbsInfo(value=0, min=0, max=255, fuzz=0, flat=0, resolution=0)
    hat = AbsInfo(value=0, min=-1, max=1, fuzz=0, flat=0, resolution=0)
    caps = {
        e.EV_KEY: [e.BTN_SOUTH, e.BTN_EAST, e.BTN_NORTH, e.BTN_WEST, e.BTN_TL, e.BTN_TR,
                   e.BTN_SELECT, e.BTN_START, e.BTN_MODE, e.BTN_THUMBL, e.BTN_THUMBR],
        e.EV_ABS: [(e.ABS_X, stick), (e.ABS_Y, stick), (e.ABS_RX, stick), (e.ABS_RY, stick),
                   (e.ABS_Z, trig), (e.ABS_RZ, trig), (e.ABS_HAT0X, hat), (e.ABS_HAT0Y, hat)],
    }
    ui = UInput(caps, name="Microsoft X-Box 360 pad", vendor=0x045E, product=0x028E, version=0x0110)
    btn_codes = (e.BTN_SOUTH, e.BTN_EAST, e.BTN_WEST, e.BTN_NORTH)  # A, B, X, Y
    state = {}

    def put(etype, code, val):
        if state.get((etype, code)) != val:
            ui.write(etype, code, val)
            state[(etype, code)] = val

    def update(roll, pitch, yaw, thr, btn):
        # En evdev "arriba" es negativo, por eso se invierten los ejes Y
        put(e.EV_ABS, e.ABS_X, clamp16(yaw))
        put(e.EV_ABS, e.ABS_Y, clamp16(-thr))
        put(e.EV_ABS, e.ABS_RX, clamp16(roll))
        put(e.EV_ABS, e.ABS_RY, clamp16(-pitch))
        for i, c in enumerate(btn_codes):
            put(e.EV_KEY, c, 1 if btn & (1 << i) else 0)
        ui.syn()

    return update, ui.close


# ---------------------------------------------------------------- seleccion de modo
MODES = {"vjoy": "vJoy / joystick generico", "xbox": "Control Xbox (los navegadores lo detectan al instante)"}


def ask_mode() -> str:
    print("\nQue modo de control queres usar?")
    print("  1) vJoy  - joystick generico (como estaba: Roll/Pitch/Throttle/Yaw en ejes X/Y/Z/Rx)")
    print("  2) Xbox  - control Xbox 360 (deteccion rapida y sencilla en navegadores y Steam)")
    while True:
        try:
            ans = input("Elegi 1 o 2 [2]: ").strip().lower()
        except EOFError:
            return "xbox"
        if ans in ("", "2", "xbox", "x"):
            return "xbox"
        if ans in ("1", "vjoy", "v"):
            return "vjoy"
        print("Opcion invalida.")


def make_gamepad(mode: str):
    """Devuelve (update(roll,pitch,yaw,thr,btn), close())."""
    if sys.platform.startswith("win"):
        return make_xbox_windows() if mode == "xbox" else make_vjoy(VJOY_DEVICE_ID)
    return make_xbox_linux() if mode == "xbox" else make_generic_linux()


# ---------------------------------------------------------------- deteccion de puerto
def probe(port: str, seconds: float = 0.6) -> bool:
    try:
        with serial.Serial(port, BAUD, timeout=0.1) as s:
            s.reset_input_buffer()
            p, end = FrameParser(), time.time() + seconds
            while time.time() < end:
                if p.feed(s.read(64)) is not None:
                    return True
    except (serial.SerialException, OSError):
        pass
    return False


def find_port():
    # Primero los puertos con pinta de ESP32 (CP210x, CH340, FTDI, Espressif), luego el resto
    ports = list(serial.tools.list_ports.comports())
    likely = ("CP210", "CH340", "CH910", "FTDI", "USB Serial", "USB-SERIAL", "Espressif", "UART")
    ports.sort(key=lambda p: not any(k.lower() in (p.description or "").lower() for k in likely))
    for p in ports:
        if probe(p.device):
            return p.device
    return None


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="PicoDrone USB -> gamepad virtual")
    ap.add_argument("-p", "--port", help="puerto serie (por defecto: autodetecta)")
    ap.add_argument("-m", "--mode", choices=sorted(MODES), help="modo de control (por defecto: pregunta)")
    ap.add_argument("--list", action="store_true", help="listar puertos y salir")
    args = ap.parse_args()

    if args.list:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device}\t{p.description}")
        return

    mode = args.mode or ask_mode()
    update, close = make_gamepad(mode)
    print(f"\nModo: {MODES[mode]}")
    if mode == "xbox":
        print("Control Xbox virtual creado. Probalo en https://hardwaretester.com/gamepad "
              "(presiona un stick si el navegador no lo muestra).")
    else:
        print("Gamepad virtual creado: 'PicoDrone-Control'.")
    print("Ctrl+C para salir.")

    try:
        while True:
            port = args.port or find_port()
            if not port:
                print("Buscando el control...", end="\r")
                time.sleep(1)
                continue
            print(f"\nConectado a {port}")
            try:
                with serial.Serial(port, BAUD, timeout=0.05) as s:
                    parser = FrameParser()
                    s.reset_input_buffer()
                    last_ok = time.time()
                    while True:
                        data = s.read(max(1, s.in_waiting))
                        frame = parser.feed(data) if data else None
                        if frame:
                            update(*frame)
                            last_ok = time.time()
                        elif time.time() - last_ok > 1.0:
                            raise serial.SerialException("sin datos")
            except (serial.SerialException, OSError) as ex:
                print(f"Conexion perdida ({ex}). Reintentando...")
                update(0, 0, 0, -32767, 0)  # estado seguro: throttle abajo, desarmado
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        close()


if __name__ == "__main__":
    main()