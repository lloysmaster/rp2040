#!/usr/bin/env python3
"""
PicoDrone VISOR - diagnostico visual de la trama serial del ESP32.

No crea ningun control virtual: solo lee la trama y grafica TODAS las posiciones
por las que pasan los sticks para detectar errores de escalado, offsets, saturacion,
poca resolucion, saltos, CRC malos, etc.

Requisitos:  pip install pyserial        (tkinter viene con Python; en Linux: sudo apt install python3-tk)

Uso:
  python picodrone_visor.py                # autodetecta el puerto
  python picodrone_visor.py -p COM5        # puerto manual
  python picodrone_visor.py --demo         # sin hardware (datos simulados)
  python picodrone_visor.py --list         # lista puertos

Trama (11 bytes): 0xAA | roll i16 | pitch i16 | yaw i16 | throttle i16 | botones u8 | crc8
Rango esperado de cada eje: -32767 .. +32767
"""
import argparse
import collections
import csv
import math
import queue
import random
import struct
import sys
import threading
import time

BAUD = 921600
HEADER = 0xAA
FRAME_LEN = 11
_FRAME = struct.Struct("<B4hBB")
FULL = 32767
AXES = ("Roll", "Pitch", "Yaw", "Throttle")  # orden dentro de la trama


# =====================================================================  LOGICA (sin GUI)
def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class FrameParser:
    """Como el original, pero devuelve TODOS los frames validos (no solo el ultimo)
    y cuenta errores para poder mostrarlos."""

    def __init__(self):
        self.buf = bytearray()
        self.ok = 0
        self.bad_crc = 0
        self.skipped = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while len(self.buf) >= FRAME_LEN:
            if self.buf[0] != HEADER:
                i = self.buf.find(HEADER)
                if i < 0:
                    self.skipped += len(self.buf)
                    self.buf.clear()
                    break
                self.skipped += i
                del self.buf[:i]
                continue
            frame = bytes(self.buf[:FRAME_LEN])
            if crc8(frame[1:10]) == frame[10]:
                _, roll, pitch, yaw, thr, btn, _ = _FRAME.unpack(frame)
                out.append((roll, pitch, yaw, thr, btn))
                self.ok += 1
                del self.buf[:FRAME_LEN]
            else:
                self.bad_crc += 1
                self.skipped += 1
                del self.buf[0]
        if len(self.buf) > 256:
            del self.buf[:-FRAME_LEN]
        return out


def build_frame(roll, pitch, yaw, thr, btn=0) -> bytes:
    body = struct.pack("<4hB", roll, pitch, yaw, thr, btn)
    return bytes([HEADER]) + body + bytes([crc8(body)])


class AxisStat:
    def __init__(self):
        self.reset()

    def reset(self):
        self.n = 0
        self.min = None
        self.max = None
        self.last = 0
        self.prev = None
        self.sum = 0
        self.hi = 0          # muestras en el tope (>= +32767)
        self.lo = 0          # muestras en el piso (<= -32767)
        self.neg_full = 0    # muestras == -32768
        self.jumps = 0       # saltos bruscos entre frames consecutivos
        self.uniq = set()

    def add(self, v):
        self.n += 1
        self.last = v
        self.sum += v
        if self.min is None or v < self.min:
            self.min = v
        if self.max is None or v > self.max:
            self.max = v
        if v >= FULL:
            self.hi += 1
        if v <= -FULL:
            self.lo += 1
        if v == -32768:
            self.neg_full += 1
        if self.prev is not None and abs(v - self.prev) > 20000:
            self.jumps += 1
        self.prev = v
        self.uniq.add(v)

    @property
    def span(self):
        return 0 if self.min is None else self.max - self.min

    @property
    def mid(self):
        return 0 if self.min is None else (self.max + self.min) / 2


def diagnose(stats, parser, fps, secs_since_frame):
    """Devuelve lista de (nivel, texto). nivel: ok / warn / bad / info"""
    msgs = []
    if secs_since_frame is None or secs_since_frame > 1.0:
        msgs.append(("bad", "Sin datos hace mas de 1 s."))
        return msgs
    msgs.append(("info", f"{fps:.0f} frames/s  |  validos {parser.ok}  |  CRC malos {parser.bad_crc}  |  bytes descartados {parser.skipped}"))
    if parser.bad_crc:
        msgs.append(("warn", f"{parser.bad_crc} frames con CRC invalido (ruido, baudrate o frame de largo incorrecto)."))

    moved = [s for s in stats if s.n >= 200 and s.span > 2000]
    if not moved:
        msgs.append(("info", "Movi los sticks hasta todos los extremos (y haz circulos) para evaluar el escalado."))
    for name, s in zip(AXES, stats):
        if s.n < 200 or s.span <= 2000:
            continue
        issues = []
        if s.max < 30000:
            issues.append(f"no llega al maximo: +{s.max} ({100*s.max/FULL:.0f}% de +{FULL})")
        if s.min > -30000:
            issues.append(f"no llega al minimo: {s.min} ({100*-s.min/FULL:.0f}% de -{FULL})")
        if s.min == -32768 or s.neg_full:
            issues.append("aparece -32768 (el rango deberia ser simetrico +-32767; abs() o conversion puede desbordar)")
        if abs(s.max + s.min) > 3000:
            issues.append(f"asimetria/offset: punto medio {s.mid:+.0f} (max {s.max}, min {s.min})")
        if s.n > 500 and (s.hi + s.lo) / s.n > 0.15:
            issues.append(f"satura el {100*(s.hi+s.lo)/s.n:.0f}% del tiempo (ganancia excesiva o zona muerta/recorte)")
        if len(s.uniq) < 300 and s.span > 20000:
            issues.append(f"solo {len(s.uniq)} niveles distintos en {s.span} de rango (resolucion baja: ADC/escala con saltos)")
        if s.jumps:
            issues.append(f"{s.jumps} saltos bruscos (>20000 entre frames): glitch, overflow o wrap-around")
        if issues:
            for t in issues:
                msgs.append(("bad" if "no llega" in t or "wrap" in t or "-32768" in t else "warn", f"{name}: {t}"))
        else:
            msgs.append(("ok", f"{name}: rango {s.min}..{s.max} correcto, {len(s.uniq)} niveles."))
    return msgs


# =====================================================================  FUENTES DE DATOS
class Reader(threading.Thread):
    """Lee el puerto serie (autodetecta si port es None) y reintenta si se cae."""

    def __init__(self, port, q):
        super().__init__(daemon=True)
        self.port, self.q = port, q
        self.stop_ev = threading.Event()
        self.parser = FrameParser()

    def status(self, t):
        self.q.put(("status", t))

    def find_port(self, serial):
        import serial.tools.list_ports as lp
        ports = list(lp.comports())
        likely = ("cp210", "ch340", "ch910", "ftdi", "usb serial", "usb-serial", "espressif", "uart")
        ports.sort(key=lambda p: not any(k in (p.description or "").lower() for k in likely))
        for p in ports:
            if self.stop_ev.is_set():
                return None
            try:
                with serial.Serial(p.device, BAUD, timeout=0.1) as s:
                    s.reset_input_buffer()
                    fp, end = FrameParser(), time.time() + 0.6
                    while time.time() < end:
                        if fp.feed(s.read(64)):
                            return p.device
            except Exception:
                pass
        return None

    def run(self):
        try:
            import serial
        except ImportError:
            self.status("Falta pyserial:  pip install pyserial")
            return
        while not self.stop_ev.is_set():
            port = self.port or self.find_port(serial)
            if not port:
                self.status("Buscando el control...")
                time.sleep(0.5)
                continue
            try:
                with serial.Serial(port, BAUD, timeout=0.05) as s:
                    self.status(f"Conectado a {port}")
                    s.reset_input_buffer()
                    while not self.stop_ev.is_set():
                        data = s.read(max(1, s.in_waiting))
                        if data:
                            frames = self.parser.feed(data)
                            if frames:
                                self.q.put(("b", time.time(), frames))
            except Exception as ex:
                self.status(f"Conexion perdida ({ex}). Reintentando...")
                time.sleep(1)


DEMO_MODES = {
    "Demo: correcto": "ok",
    "Demo: escala corta 75%": "short",
    "Demo: offset + asimetria": "offset",
    "Demo: resolucion 8 bits": "quant",
    "Demo: -32768 y saltos": "glitch",
}


class Demo(threading.Thread):
    """Genera barridos que cubren todo el cuadrado, con fallas opcionales para probar el visor."""

    def __init__(self, q, mode):
        super().__init__(daemon=True)
        self.q, self.mode = q, mode
        self.stop_ev = threading.Event()
        self.parser = FrameParser()

    def run(self):
        self.q.put(("status", "Modo demo (datos simulados)"))
        t0 = time.time()
        n = 0
        while not self.stop_ev.is_set():
            t = time.time() - t0
            batch = []
            for k in range(2):
                tt = t + k * 0.005
                amp = min(1.0, 1.25 * abs(((tt / 14) % 2) - 1))
                x1 = amp * math.sin(2 * math.pi * 0.37 * tt)
                y1 = amp * math.sin(2 * math.pi * 0.53 * tt + 1)
                x2 = amp * math.sin(2 * math.pi * 0.41 * tt + 2)
                y2 = amp * math.sin(2 * math.pi * 0.29 * tt)
                vals = [x2, y2, x1, y1]  # roll, pitch, yaw, thr
                vals = [max(-1.0, min(1.0, v * 1.3)) for v in vals]
                m = self.mode
                if m == "short":
                    vals = [v * 0.75 for v in vals]
                elif m == "offset":
                    vals = [v * 0.9 + (0.08 if i == 0 else 0) for i, v in enumerate(vals)]
                    vals = [v if v > 0 else v * 0.85 for v in vals]
                iv = [int(round(max(-1, min(1, v)) * FULL)) for v in vals]
                if m == "quant":
                    iv = [int(v / 256) * 256 for v in iv]
                if m == "glitch":
                    n += 1
                    if n % 700 == 0:
                        iv[3] = -iv[3]
                    if n % 450 == 0:
                        iv[1] = -32768
                batch.append((iv[0], iv[1], iv[2], iv[3], 0))
                self.parser.ok += 1
            self.q.put(("b", time.time(), batch))
            time.sleep(0.01)


# =====================================================================  GUI
def run_gui(port, demo):
    import tkinter as tk
    from tkinter import ttk, filedialog

    BG, PANEL, FG, MUTED = "#12151b", "#1a1f28", "#e6e9ef", "#8a93a3"
    GRID, EXPECT, OBS = "#2a313d", "#4cc38a", "#f0b429"
    HEAT = ["#2b4a6f", "#3a78b5", "#4fb0c6", "#8fe0a0", "#f2e46c"]
    AX_COL = {"Roll": "#4fb0c6", "Pitch": "#f2a65a", "Yaw": "#c792ea", "Throttle": "#8fe0a0"}
    LVL_COL = {"ok": "#4cc38a", "warn": "#f0b429", "bad": "#ff6b6b", "info": MUTED}

    GRIDN = 64          # celdas por lado en el mapa de calor
    CELL = 5            # pixeles por celda -> la imagen mide 320 px = rango completo
    SIZE, M = 400, 26
    LIM = 32768 * (SIZE - 2 * M) / (GRIDN * CELL)   # la imagen calza justo con -32768..32767
    CELL_COLORS = [BG] + HEAT

    class StickView(tk.Canvas):
        def __init__(self, master, title, xi, yi):
            super().__init__(master, width=SIZE, height=SIZE, bg=BG, highlightthickness=0)
            self.title, self.xi, self.yi = title, xi, yi
            # Mapa de calor = UNA imagen (en vez de miles de rectangulos)
            self.small = tk.PhotoImage(width=GRIDN, height=GRIDN)
            self.big = None
            self.img_item = self.create_image(round(self.px(-32768)), round(self.py(32768)), anchor="nw")
            self._static()
            self.trail = collections.deque(maxlen=30)
            self.trail_item = self.create_line(0, 0, 0, 0, fill="#ffffff", state="hidden")
            self.vl = self.create_line(0, 0, 0, 0, fill="#5b6678", state="hidden")
            self.hl = self.create_line(0, 0, 0, 0, fill="#5b6678", state="hidden")
            self.dot = self.create_oval(0, 0, 0, 0, fill="#ff6b6b", outline="white", state="hidden")
            self.obs = self.create_rectangle(0, 0, 0, 0, outline=OBS, dash=(5, 3), width=2, state="hidden")
            self.reset()

        def px(self, v):
            return M + (v + LIM) / (2 * LIM) * (SIZE - 2 * M)

        def py(self, v):
            return SIZE - M - (v + LIM) / (2 * LIM) * (SIZE - 2 * M)

        def _static(self):
            for v in (-FULL, -16384, 0, 16384, FULL):
                c = GRID if v else "#3a4352"
                self.create_line(self.px(v), M, self.px(v), SIZE - M, fill=c)
                self.create_line(M, self.py(v), SIZE - M, self.py(v), fill=c)
            r = (self.px(FULL) - self.px(0))
            self.create_oval(self.px(0) - r, self.py(0) - r, self.px(0) + r, self.py(0) + r,
                             outline=GRID, dash=(2, 4))
            self.create_rectangle(self.px(-FULL), self.py(FULL), self.px(FULL), self.py(-FULL),
                                  outline=EXPECT, width=2)
            self.create_text(M, 10, anchor="w", fill=FG, font=("Segoe UI", 10, "bold"), text=self.title)
            self.create_text(SIZE - M, 10, anchor="e", fill=EXPECT, font=("Segoe UI", 8),
                             text=f"borde verde = +-{FULL} esperado")
            for v, lab in ((-FULL, "-32767"), (0, "0"), (FULL, "+32767")):
                self.create_text(self.px(v), SIZE - 10, fill=MUTED, font=("Segoe UI", 7), text=lab)
                self.create_text(12, self.py(v), fill=MUTED, font=("Segoe UI", 7), text=lab, angle=90)

        def reset(self):
            self.counts = [0] * (GRIDN * GRIDN)
            self.lvl = bytearray(GRIDN * GRIDN)   # 0 = vacia, 1..5 = intensidad
            self.ncells = 0
            self.dirty = True
            self.trail.clear()
            self.corners = set()
            self.minx = self.miny = self.maxx = self.maxy = None
            self.cur = None
            self.shown = False
            for it in (self.trail_item, self.vl, self.hl, self.dot, self.obs):
                self.itemconfigure(it, state="hidden")
            self.refresh_heat()

        def add(self, x, y):
            """Solo estructuras de datos: nada de Tk aqui (se dibuja a 25 FPS en redraw)."""
            self.cur = (x, y)
            self.trail.append((x, y))
            if self.minx is None:
                self.minx = self.maxx = x
                self.miny = self.maxy = y
            else:
                if x < self.minx: self.minx = x
                elif x > self.maxx: self.maxx = x
                if y < self.miny: self.miny = y
                elif y > self.maxy: self.maxy = y
            idx = ((y + 32768) * GRIDN >> 16) * GRIDN + ((x + 32768) * GRIDN >> 16)
            if idx < 0 or idx >= GRIDN * GRIDN:
                return
            c = self.counts[idx] + 1
            self.counts[idx] = c
            if c == 1:
                self.ncells += 1
            lv = min(4, c.bit_length() // 2) + 1
            if self.lvl[idx] != lv:
                self.lvl[idx] = lv
                self.dirty = True
            if (x >= 31130 or x <= -31130) and (y >= 31130 or y <= -31130):
                self.corners.add((x > 0, y > 0))

        def refresh_heat(self):
            if not self.dirty:
                return
            self.dirty = False
            cc, lv = CELL_COLORS, self.lvl
            rows = []
            for cy in range(GRIDN - 1, -1, -1):          # fila superior = Y maximo
                base = cy * GRIDN
                rows.append("{" + " ".join([cc[lv[base + cx]] for cx in range(GRIDN)]) + "}")
            self.small.put(" ".join(rows), to=(0, 0))
            self.big = self.small.zoom(CELL)             # ampliacion nativa (rapida)
            self.itemconfigure(self.img_item, image=self.big)

        def redraw(self):
            if self.cur is None:
                return
            if not self.shown:
                self.shown = True
                for it in (self.trail_item, self.vl, self.hl, self.dot, self.obs):
                    self.itemconfigure(it, state="normal")
            px, py = self.px, self.py
            pts = []
            for x, y in self.trail:
                pts.append(px(x))
                pts.append(py(y))
            if len(pts) >= 4:
                self.coords(self.trail_item, *pts)
            x, y = self.cur
            X, Y = px(x), py(y)
            self.coords(self.vl, X, M, X, SIZE - M)
            self.coords(self.hl, M, Y, SIZE - M, Y)
            self.coords(self.dot, X - 5, Y - 5, X + 5, Y + 5)
            self.coords(self.obs, px(self.minx), py(self.maxy), px(self.maxx), py(self.miny))

        def summary(self):
            if self.cur is None:
                return "sin datos"
            return (f"actual ({self.cur[0]:+6d},{self.cur[1]:+6d})   observado X[{self.minx},{self.maxx}] "
                    f"Y[{self.miny},{self.maxy}]   celdas {self.ncells}/{GRIDN*GRIDN}   esquinas {len(self.corners)}/4")

    class App(tk.Tk):
        def __init__(self):
            super().__init__()
            self.title("PicoDrone Visor - diagnostico de trama")
            self.configure(bg=BG)
            self.q = queue.SimpleQueue()
            self.src = None
            self.paused = False
            self.stats = [AxisStat() for _ in AXES]
            self.hist = [collections.deque(maxlen=1200) for _ in AXES]
            self.log = collections.deque(maxlen=300000)
            self.btn = 0
            self.times = collections.deque(maxlen=2000)
            self.nframes_win = collections.deque(maxlen=2000)
            self.last_frame_t = None
            self.status = "Desconectado"
            self.tickn = 0

            st = ttk.Style(self)
            st.theme_use("clam")
            st.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=FG, rowheight=22, borderwidth=0)
            st.configure("Treeview.Heading", background="#232a36", foreground=FG, relief="flat")
            st.configure("TButton", padding=4)
            st.configure("TCombobox", fieldbackground=PANEL)

            bar = tk.Frame(self, bg=BG)
            bar.pack(fill="x", padx=10, pady=(10, 4))
            tk.Label(bar, text="Puerto", bg=BG, fg=MUTED).pack(side="left")
            self.port_var = tk.StringVar(value=port or "(auto)")
            self.cb = ttk.Combobox(bar, textvariable=self.port_var, width=14)
            self.cb.pack(side="left", padx=4)
            ttk.Button(bar, text="↻", width=3, command=self.refresh_ports).pack(side="left")
            self.btn_conn = ttk.Button(bar, text="Conectar", command=self.toggle_conn)
            self.btn_conn.pack(side="left", padx=6)
            self.demo_var = tk.StringVar(value=list(DEMO_MODES)[0])
            ttk.Combobox(bar, textvariable=self.demo_var, values=list(DEMO_MODES), width=24,
                         state="readonly").pack(side="left", padx=(14, 4))
            ttk.Button(bar, text="Iniciar demo", command=self.start_demo).pack(side="left")
            ttk.Button(bar, text="Resetear", command=self.reset).pack(side="right")
            self.btn_pause = ttk.Button(bar, text="Pausar", command=self.toggle_pause)
            self.btn_pause.pack(side="right", padx=6)
            ttk.Button(bar, text="Exportar CSV", command=self.export).pack(side="right")
            self.lbl_status = tk.Label(bar, text="", bg=BG, fg=MUTED)
            self.lbl_status.pack(side="right", padx=14)

            mid = tk.Frame(self, bg=BG)
            mid.pack(fill="both", expand=True, padx=10)
            left = tk.Frame(mid, bg=BG)
            left.pack(side="left")
            self.v_left = StickView(left, "Stick izquierdo:  X = Yaw   Y = Throttle", 2, 3)
            self.v_left.pack()
            self.lbl_l = tk.Label(left, bg=BG, fg=MUTED, font=("Consolas", 8))
            self.lbl_l.pack(anchor="w")
            right = tk.Frame(mid, bg=BG)
            right.pack(side="left", padx=8)
            self.v_right = StickView(right, "Stick derecho:  X = Roll   Y = Pitch", 0, 1)
            self.v_right.pack()
            self.lbl_r = tk.Label(right, bg=BG, fg=MUTED, font=("Consolas", 8))
            self.lbl_r.pack(anchor="w")

            side = tk.Frame(mid, bg=BG)
            side.pack(side="left", fill="both", expand=True)
            cols = ("eje", "act", "min", "max", "rango", "medio", "niv", "sat")
            heads = ("Eje", "Actual", "Min", "Max", "Rango", "Medio", "Niveles", "Sat%")
            self.tree = ttk.Treeview(side, columns=cols, show="headings", height=4)
            for c, h in zip(cols, heads):
                self.tree.heading(c, text=h)
                self.tree.column(c, width=58 if c != "eje" else 70, anchor="center")
            self.tree.pack(fill="x")
            for name in AXES:
                self.tree.insert("", "end", iid=name)
            self.lbl_btn = tk.Label(side, bg=BG, fg=MUTED, anchor="w", font=("Consolas", 9))
            self.lbl_btn.pack(fill="x", pady=(4, 2))
            tk.Label(side, text="Diagnostico", bg=BG, fg=FG, font=("Segoe UI", 10, "bold"), anchor="w").pack(fill="x", pady=(6, 2))
            self.txt = tk.Text(side, bg=PANEL, fg=FG, bd=0, wrap="word", height=14, width=48, font=("Segoe UI", 9))
            self.txt.pack(fill="both", expand=True)
            for k, c in LVL_COL.items():
                self.txt.tag_config(k, foreground=c)
            self.txt.config(state="disabled")

            self.strip = tk.Canvas(self, height=170, bg=BG, highlightthickness=0)
            self.strip.pack(fill="x", padx=10, pady=8)
            self.sitems = None
            self.strip.bind("<Configure>", self.build_strip)

            self.refresh_ports()
            self.protocol("WM_DELETE_WINDOW", self.on_close)
            if demo:
                self.start_demo()
            else:
                self.connect()
            self.after(33, self.tick)

        # ---- conexion
        def refresh_ports(self):
            vals = ["(auto)"]
            try:
                import serial.tools.list_ports as lp
                vals += [p.device for p in lp.comports()]
            except Exception:
                pass
            self.cb["values"] = vals

        def stop_src(self):
            if self.src:
                self.src.stop_ev.set()
                self.src = None

        def connect(self):
            self.stop_src()
            p = self.port_var.get().strip()
            self.src = Reader(None if p in ("", "(auto)") else p, self.q)
            self.src.start()
            self.btn_conn.config(text="Desconectar")

        def toggle_conn(self):
            if self.src and isinstance(self.src, Reader):
                self.stop_src()
                self.status = "Desconectado"
                self.btn_conn.config(text="Conectar")
            else:
                self.connect()

        def start_demo(self):
            self.stop_src()
            self.reset()
            self.src = Demo(self.q, DEMO_MODES[self.demo_var.get()])
            self.src.start()
            self.btn_conn.config(text="Conectar")

        def toggle_pause(self):
            self.paused = not self.paused
            self.btn_pause.config(text="Continuar" if self.paused else "Pausar")

        def reset(self):
            for s in self.stats:
                s.reset()
            for h in self.hist:
                h.clear()
            self.log.clear()
            self.v_left.reset()
            self.v_right.reset()
            self.times.clear()
            self.nframes_win.clear()
            if self.src:
                self.src.parser.ok = self.src.parser.bad_crc = self.src.parser.skipped = 0

        def export(self):
            path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")],
                                                initialfile="picodrone_log.csv")
            if not path:
                return
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "roll", "pitch", "yaw", "throttle", "buttons"])
                w.writerows(self.log)

        def on_close(self):
            self.stop_src()
            self.destroy()

        # ---- loop
        def drain(self):
            stats, hist, log = self.stats, self.hist, self.log
            vl_add, vr_add = self.v_left.add, self.v_right.add
            while True:
                try:
                    m = self.q.get_nowait()
                except queue.Empty:
                    break
                if m[0] == "status":
                    self.status = m[1]
                    continue
                if self.paused:
                    continue
                t, frames = m[1], m[2]
                for roll, pitch, yaw, thr, btn in frames:
                    stats[0].add(roll); stats[1].add(pitch); stats[2].add(yaw); stats[3].add(thr)
                    hist[0].append(roll); hist[1].append(pitch); hist[2].append(yaw); hist[3].append(thr)
                    vl_add(yaw, thr)
                    vr_add(roll, pitch)
                    log.append((t, roll, pitch, yaw, thr, btn))
                    self.btn = btn
                self.times.append(t)
                self.nframes_win.append((t, len(frames)))
                self.last_frame_t = t

        def tick(self):
            self.drain()
            self.tickn += 1
            n = self.tickn
            self.v_left.redraw()
            self.v_right.redraw()
            if n % 3 == 0:                      # ~8 Hz: lo pesado
                self.v_left.refresh_heat()
                self.v_right.refresh_heat()
                self.lbl_l.config(text=self.v_left.summary())
                self.lbl_r.config(text=self.v_right.summary())
                self.draw_strip()
            if n % 6 == 3:
                self.update_table()
            if n % 25 == 0:
                self.update_diag()
            if n % 10 == 0:
                self.lbl_status.config(text=self.status + ("   [PAUSA]" if self.paused else ""))
            self.after(40, self.tick)           # 25 FPS

        def update_table(self):
            for name, s in zip(AXES, self.stats):
                sat = 0 if s.n == 0 else 100 * (s.hi + s.lo) / s.n
                vals = (name, s.last, s.min if s.min is not None else "-", s.max if s.max is not None else "-",
                        s.span, f"{s.mid:+.0f}", len(s.uniq), f"{sat:.1f}")
                self.tree.item(name, values=vals)
            self.lbl_btn.config(text="Botones: " + " ".join(f"b{i}={(self.btn >> i) & 1}" for i in range(8)))

        def fps(self):
            if not self.nframes_win:
                return 0.0
            now = self.nframes_win[-1][0]
            return float(sum(n for t, n in self.nframes_win if now - t <= 1.0))

        def update_diag(self):
            parser = self.src.parser if self.src else FrameParser()
            since = None if self.last_frame_t is None else time.time() - self.last_frame_t
            msgs = diagnose(self.stats, parser, self.fps(), since)
            self.txt.config(state="normal")
            self.txt.delete("1.0", "end")
            for lvl, t in msgs:
                self.txt.insert("end", {"ok": "✔ ", "warn": "▲ ", "bad": "✖ ", "info": "• "}[lvl] + t + "\n", lvl)
            self.txt.config(state="disabled")

        def build_strip(self, _evt=None):
            c = self.strip
            c.delete("all")
            self.sW = max(c.winfo_width(), 600)
            H, W = 170, self.sW
            self.sH = H
            self.smid = H / 2
            self.ssc = (H / 2 - 10) / 32768
            for v in (-FULL, 0, FULL):
                y = self.smid - v * self.ssc
                c.create_line(0, y, W - 70, y, fill=GRID if v else "#3a4352", dash=(2, 3) if v else ())
            c.create_text(4, 4, anchor="nw", fill=MUTED, font=("Segoe UI", 8),
                          text="Historial de los 4 ejes (lineas punteadas = +-32767). Cortes planos arriba/abajo = saturacion.")
            self.sitems = []
            for name in AXES:
                ln = c.create_line(0, 0, 0, 0, fill=AX_COL[name], width=1)
                tx = c.create_text(W - 66, self.smid, anchor="w", fill=AX_COL[name], font=("Segoe UI", 8), text=name)
                self.sitems.append((ln, tx))

        def draw_strip(self):
            if self.sitems is None:
                self.build_strip()
            c, mid, sc = self.strip, self.smid, self.ssc
            STRIDE = 3                                  # 1200 muestras -> 400 puntos
            npts = 1200 // STRIDE
            dx = (self.sW - 70) / (npts - 1)
            for (ln, tx), h in zip(self.sitems, self.hist):
                if len(h) < 2:
                    continue
                vals = list(h)[::STRIDE]
                pts = [0] * (2 * len(vals))
                pts[0::2] = [i * dx for i in range(len(vals))]
                pts[1::2] = [mid - v * sc for v in vals]
                c.coords(ln, *pts)
                c.coords(tx, self.sW - 66, mid - vals[-1] * sc)

    App().mainloop()


# =====================================================================  main
def main():
    ap = argparse.ArgumentParser(description="PicoDrone Visor - diagnostico visual de la trama")
    ap.add_argument("-p", "--port", help="puerto serie (por defecto: autodetecta)")
    ap.add_argument("--demo", action="store_true", help="datos simulados, sin hardware")
    ap.add_argument("--list", action="store_true", help="listar puertos y salir")
    a = ap.parse_args()
    if a.list:
        import serial.tools.list_ports as lp
        for p in lp.comports():
            print(f"{p.device}\t{p.description}")
        return
    run_gui(a.port, a.demo)


if __name__ == "__main__":
    main()
