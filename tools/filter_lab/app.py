#!/usr/bin/env python3
"""Desktop signal laboratory for the RP2040 fixed-point filters."""
import ctypes as C
import os
import subprocess
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import numpy as np
from scipy import signal
from scipy.io import wavfile

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

ROOT = os.path.dirname(os.path.abspath(__file__))
FS = 2000
LIB = os.path.join(ROOT, "build", "libfilter_core.so")


def load_core():
    if not os.path.exists(LIB):
        os.makedirs(os.path.dirname(LIB), exist_ok=True)
        subprocess.run(["cmake", "-S", ROOT, "-B", os.path.join(ROOT, "build", "cmake")], check=True)
        subprocess.run(["cmake", "--build", os.path.join(ROOT, "build", "cmake"), "--config", "Release"], check=True)
    lib = C.CDLL(LIB)
    lib.filter_lab_create.argtypes = [C.c_int, C.c_float, C.c_float, C.c_float, C.c_float]
    lib.filter_lab_create.restype = C.c_void_p
    lib.filter_lab_destroy.argtypes = [C.c_void_p]
    lib.filter_lab_process.argtypes = [C.c_void_p, C.c_float]
    lib.filter_lab_process.restype = C.c_float
    lib.filter_lab_sdft_peak.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.POINTER(C.c_float)]
    lib.filter_lab_sdft_peak.restype = C.c_int
    return lib


class FilterLab:
    FILTERS = ["Bypass", "PT1 LPF", "Biquad LPF", "Biquad notch", "SDFT (detector)"]

    def __init__(self, root):
        self.root = root
        self.lib = load_core()
        self.samples = None
        self.source_name = "Señal sintética"
        self.x = self.y = None
        self.peak = None
        self.spec_colorbar = None
        self.mode = tk.StringVar(value="Synthetic")
        self.kind = tk.StringVar(value="SDFT (detector)")
        self.freq = tk.DoubleVar(value=250)
        self.noise = tk.DoubleVar(value=0.15)
        self.cutoff = tk.DoubleVar(value=100)
        self.q = tk.DoubleVar(value=5)
        self.duration = tk.DoubleVar(value=3)
        self.time_span = tk.StringVar(value="100 ms")
        self.freq_span = tk.StringVar(value="0–1000 Hz")
        self.spec_window = tk.StringVar(value="1024 (fina)")
        self.spec_range = tk.StringVar(value="0–500 Hz")
        self._ui()
        self.generate()

    def _ui(self):
        self.root.title("RP2040 Filter Lab — laboratorio DSP")
        # Use a generous default size and maximize when supported by the window manager.
        self.root.geometry("1600x1000")
        self.root.minsize(1200, 800)
        try:
            self.root.state("zoomed")
        except tk.TclError:
            pass

        outer = ttk.Frame(self.root, padding=10)
        outer.pack(fill="both", expand=True)

        source = ttk.LabelFrame(outer, text="Fuente de señal", padding=8)
        source.pack(fill="x", pady=(0, 7))
        ttk.Label(source, text="Modo").pack(side="left")
        ttk.Combobox(source, textvariable=self.mode, values=["Synthetic", "Recording", "Live"],
                     state="readonly", width=13).pack(side="left", padx=(5, 14))
        ttk.Label(source, text="Duración sintética / captura (s)").pack(side="left")
        ttk.Spinbox(source, from_=0.5, to=60, increment=0.5, textvariable=self.duration,
                    width=7).pack(side="left", padx=5)
        ttk.Button(source, text="Generar señal", command=self.generate).pack(side="left", padx=(12, 4))
        ttk.Button(source, text="Abrir WAV…", command=self.open_wav).pack(side="left", padx=4)
        ttk.Button(source, text="Capturar micrófono", command=self.capture).pack(side="left", padx=4)
        ttk.Button(source, text="Guardar señal…", command=self.save_wav).pack(side="left", padx=4)

        settings = ttk.LabelFrame(outer, text="Procesamiento", padding=8)
        settings.pack(fill="x", pady=(0, 7))
        ttk.Label(settings, text="Algoritmo").grid(row=0, column=0, sticky="w")
        ttk.Combobox(settings, textvariable=self.kind, values=self.FILTERS,
                     state="readonly", width=19).grid(row=0, column=1, padx=(5, 16), sticky="w")
        self._setting(settings, "Frecuencia de tono / notch (Hz)", self.freq, 2, 1, 1000, 1)
        self._setting(settings, "Corte LPF (Hz)", self.cutoff, 4, 1, 950, 1)
        self._setting(settings, "Q notch", self.q, 6, 0.1, 30, 0.1)
        self._setting(settings, "Ruido sintético", self.noise, 8, 0, 1, 0.01)
        ttk.Button(settings, text="Aplicar / reprocesar", command=self.generate).grid(
            row=0, column=10, padx=(18, 4), rowspan=2, sticky="ns")
        self.settings_hint = ttk.Label(settings, text="Cadena ejecutada a 2000 muestras/s")
        self.settings_hint.grid(row=1, column=0, columnspan=10, sticky="w", pady=(6, 0))

        views = ttk.Frame(outer)
        views.pack(fill="both", expand=True)
        self.notebook = ttk.Notebook(views)
        self.notebook.pack(fill="both", expand=True)

        self.wave_tab = ttk.Frame(self.notebook)
        self.fft_tab = ttk.Frame(self.notebook)
        self.spec_tab = ttk.Frame(self.notebook)
        self.notebook.add(self.wave_tab, text="  Señal temporal  ")
        self.notebook.add(self.fft_tab, text="  Espectro FFT  ")
        self.notebook.add(self.spec_tab, text="  Espectrograma  ")

        self.wave_fig = Figure(figsize=(14, 8), dpi=150, layout="constrained")
        self.wave_ax = self.wave_fig.add_subplot(111)
        self.wave_canvas = FigureCanvasTkAgg(self.wave_fig, master=self.wave_tab)
        self._canvas_with_toolbar(self.wave_canvas, self.wave_tab)

        wave_tools = ttk.Frame(self.wave_tab, padding=(8, 2))
        wave_tools.pack(fill="x", before=self.wave_canvas.get_tk_widget())
        ttk.Label(wave_tools, text="Ventana visible").pack(side="left")
        ttk.Combobox(wave_tools, textvariable=self.time_span,
                     values=["20 ms", "50 ms", "100 ms", "250 ms", "500 ms", "1 s", "2 s", "Completa"],
                     state="readonly", width=12).pack(side="left", padx=6)
        ttk.Button(wave_tools, text="Actualizar vista", command=self.draw_wave).pack(side="left")

        self.fft_fig = Figure(figsize=(12, 6), dpi=110, layout="constrained")
        self.fft_ax = self.fft_fig.add_subplot(111)
        self.fft_canvas = FigureCanvasTkAgg(self.fft_fig, master=self.fft_tab)
        self._canvas_with_toolbar(self.fft_canvas, self.fft_tab)
        fft_tools = ttk.Frame(self.fft_tab, padding=(8, 2))
        fft_tools.pack(fill="x", before=self.fft_canvas.get_tk_widget())
        ttk.Label(fft_tools, text="Rango").pack(side="left")
        ttk.Combobox(fft_tools, textvariable=self.freq_span,
                     values=["0–250 Hz", "0–500 Hz", "0–1000 Hz"], state="readonly",
                     width=13).pack(side="left", padx=6)
        ttk.Button(fft_tools, text="Actualizar vista", command=self.draw_fft).pack(side="left")

        spec_tools = ttk.Frame(self.spec_tab, padding=(8, 4))
        spec_tools.pack(fill="x")
        ttk.Label(spec_tools, text="Resolución temporal/frecuencial").pack(side="left")
        ttk.Combobox(spec_tools, textvariable=self.spec_window,
                     values=["256 (rápida)", "512 (equilibrada)", "1024 (fina)", "2048 (muy fina)"],
                     state="readonly", width=18).pack(side="left", padx=(6, 16))
        ttk.Label(spec_tools, text="Rango").pack(side="left")
        ttk.Combobox(spec_tools, textvariable=self.spec_range,
                     values=["0–250 Hz", "0–500 Hz", "0–1000 Hz"],
                     state="readonly", width=13).pack(side="left", padx=6)
        ttk.Button(spec_tools, text="Actualizar vista", command=self.draw_spectrogram).pack(side="left")
        self.spec_info = ttk.Label(spec_tools, text="")
        self.spec_info.pack(side="left", padx=12)

        self.spec_fig = Figure(figsize=(12, 8), dpi=110, layout="constrained")
        self.spec_axes = self.spec_fig.subplots(2, 1, sharex=True, sharey=True)
        self.spec_canvas = FigureCanvasTkAgg(self.spec_fig, master=self.spec_tab)
        self._canvas_with_toolbar(self.spec_canvas, self.spec_tab)

        footer = ttk.LabelFrame(outer, text="Mediciones de la señal", padding=8)
        footer.pack(fill="x", pady=(7, 0))
        self.metrics = {}
        for i, key in enumerate(["Fuente", "Muestras", "Resolución FFT", "RMS entrada",
                                 "RMS salida", "Pico SDFT"]):
            cell = ttk.Frame(footer)
            cell.grid(row=0, column=i, padx=12, sticky="w")
            ttk.Label(cell, text=key).pack(anchor="w")
            value = ttk.Label(cell, text="—", font=("TkDefaultFont", 10, "bold"))
            value.pack(anchor="w")
            self.metrics[key] = value
        self.status = ttk.Label(outer, text="Listo", anchor="w")
        self.status.pack(fill="x", pady=(5, 0))

    def _setting(self, parent, label, var, col, low, high, step):
        ttk.Label(parent, text=label).grid(row=0, column=col, sticky="w", padx=(8, 3))
        ttk.Spinbox(parent, from_=low, to=high, increment=step, textvariable=var,
                    width=8).grid(row=0, column=col + 1, sticky="w")

    @staticmethod
    def _canvas_with_toolbar(canvas, parent):
        canvas.get_tk_widget().pack(fill="both", expand=True)
        toolbar = NavigationToolbar2Tk(canvas, parent, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(side="bottom", fill="x")

    def _source(self):
        if self.mode.get() != "Synthetic" and self.samples is not None:
            return self.samples
        n = max(100, min(120000, int(FS * float(self.duration.get()))))
        t = np.arange(n, dtype=np.float64) / FS
        f = float(np.clip(self.freq.get(), 1, FS * 0.48))
        x = 0.55 * np.sin(2 * np.pi * f * t)
        x += 0.20 * np.sin(2 * np.pi * min(f * 1.43, FS * 0.48) * t)
        x += float(np.clip(self.noise.get(), 0, 1)) * np.random.default_rng(7).normal(size=n)
        return np.clip(x, -1, 1).astype(np.float32)

    def _run(self, x):
        kinds = {name: i for i, name in enumerate(self.FILTERS)}
        center = float(np.clip(self.freq.get(), 1, FS * 0.48))
        cutoff = float(np.clip(self.cutoff.get(), 1, FS * 0.48))
        quality = max(0.1, float(self.q.get()))
        handle = self.lib.filter_lab_create(kinds[self.kind.get()], FS, cutoff, center, quality)
        if not handle:
            raise RuntimeError("No se pudo inicializar el filtro nativo.")
        try:
            y = np.fromiter((self.lib.filter_lab_process(handle, float(v)) for v in x),
                            dtype=np.float32, count=len(x))
            peak = None
            if kinds[self.kind.get()] == 4:
                hz, mag = C.c_float(), C.c_float()
                if self.lib.filter_lab_sdft_peak(handle, C.byref(hz), C.byref(mag)):
                    peak = (hz.value, mag.value)
            return y, peak
        finally:
            self.lib.filter_lab_destroy(handle)

    def generate(self):
        try:
            x = self._source()
            y, peak = self._run(x)
            self.x, self.y, self.peak = x, y, peak
            self._draw_all()
        except Exception as exc:
            messagebox.showerror("Filter Lab", str(exc))

    def _draw_all(self):
        self.draw_wave()
        self.draw_fft()
        self.draw_spectrogram()
        x, y = self.x, self.y
        df = FS / len(x)
        rms_x = float(np.sqrt(np.mean(np.square(x, dtype=np.float64))))
        rms_y = float(np.sqrt(np.mean(np.square(y, dtype=np.float64))))
        self.metrics["Fuente"].config(text=self.source_name)
        self.metrics["Muestras"].config(text=f"{len(x):,} @ {FS} Hz")
        self.metrics["Resolución FFT"].config(text=f"{df:.3f} Hz/bin")
        self.metrics["RMS entrada"].config(text=f"{rms_x:.4f}")
        self.metrics["RMS salida"].config(text=f"{rms_y:.4f}")
        self.metrics["Pico SDFT"].config(text=(f"{self.peak[0]:.1f} Hz" if self.peak else "No aplica"))
        self.status.config(text=f"Procesado: {len(x)} muestras · fs={FS} Hz · Nyquist={FS/2:.0f} Hz")

    def draw_wave(self):
        if self.x is None:
            return
        t = np.arange(len(self.x)) / FS
        self.wave_ax.clear()
        self.wave_ax.plot(t, self.x, label="Entrada", linewidth=1.0)
        self.wave_ax.plot(t, self.y, label="Salida", linewidth=1.0, alpha=0.9)
        self.wave_ax.set(title="Comparación temporal", xlabel="Tiempo (s)", ylabel="Amplitud")
        self.wave_ax.grid(True, alpha=0.25)
        self.wave_ax.legend(loc="upper right")
        span = self.time_span.get()
        if span != "Completa":
            seconds = float(span.replace(" ms", "")) / 1000 if "ms" in span else float(span.replace(" s", ""))
            self.wave_ax.set_xlim(0, min(seconds, len(self.x) / FS))
        self.wave_canvas.draw_idle()

    def draw_fft(self):
        if self.x is None:
            return
        n = len(self.x)
        window = np.hanning(n) if n > 2 else np.ones(n)
        gain = max(float(np.sum(window)), 1e-12)
        def amplitude_db(data):
            spectrum = np.abs(np.fft.rfft(data * window)) / gain
            if len(spectrum) > 2:
                spectrum[1:-1] *= 2
            return 20 * np.log10(np.maximum(spectrum, 1e-8))
        f = np.fft.rfftfreq(n, 1 / FS)
        self.fft_ax.clear()
        self.fft_ax.plot(f, amplitude_db(self.x), label="Entrada", linewidth=1.1)
        self.fft_ax.plot(f, amplitude_db(self.y), label="Salida", linewidth=1.1)
        self.fft_ax.set(title=f"Espectro de amplitud · resolución {FS/n:.3f} Hz/bin",
                        xlabel="Frecuencia (Hz)", ylabel="Amplitud (dBFS)")
        limits = {"0–250 Hz": 250, "0–500 Hz": 500, "0–1000 Hz": 1000}
        self.fft_ax.set_xlim(0, limits[self.freq_span.get()])
        self.fft_ax.set_ylim(-110, 5)
        self.fft_ax.grid(True, alpha=0.25)
        self.fft_ax.legend(loc="upper right")
        self.fft_canvas.draw_idle()

    def draw_spectrogram(self):
        if self.x is None or self.y is None:
            return
        if self.spec_colorbar is not None:
            self.spec_colorbar.remove()
            self.spec_colorbar = None
        for ax in self.spec_axes:
            ax.clear()

        requested = int(self.spec_window.get().split()[0])
        nperseg = min(requested, len(self.x), len(self.y))
        if nperseg < 16:
            self.spec_info.config(text="Señal demasiado corta")
            return

        # Same STFT settings and color scale for input and filtered output.
        # This makes attenuation directly comparable instead of autoscaling
        # each panel independently.
        hop = max(1, int(round(nperseg * 0.016)))
        noverlap = nperseg - hop
        options = dict(fs=FS, window="hann", nperseg=nperseg,
                       noverlap=noverlap, boundary="zeros", padded=True)
        f, t, zx = signal.stft(self.x, **options)
        _, _, zy = signal.stft(self.y, **options)
        db_in = 20 * np.log10(np.maximum(np.abs(zx), 1e-7))
        db_out = 20 * np.log10(np.maximum(np.abs(zy), 1e-7))

        df = FS / nperseg
        half_hop = hop / (2 * FS)
        extent = [max(0.0, t[0] - half_hop),
                  min(len(self.x) / FS, t[-1] + half_hop),
                  max(0.0, f[0] - df / 2),
                  min(FS / 2, f[-1] + df / 2)]
        limits = {"0–250 Hz": 250, "0–500 Hz": 500, "0–1000 Hz": 1000}
        images = []
        for ax, db, label in zip(self.spec_axes, (db_in, db_out),
                                 ("ENTRADA · antes del filtro", "SALIDA · después del filtro")):
            im = ax.imshow(db, origin="lower", aspect="auto", extent=extent,
                           interpolation="bilinear", cmap="viridis",
                           vmin=-100, vmax=0)
            images.append(im)
            ax.set_ylabel("Frecuencia (Hz)")
            ax.set_ylim(0, limits[self.spec_range.get()])
            ax.set_xlim(0, len(self.x) / FS)
            ax.set_title(label, loc="left", fontsize=10, fontweight="bold")
            ax.grid(False)

        self.spec_axes[-1].set_xlabel("Tiempo (s)")
        self.spec_fig.suptitle(
            f"Comparación espectral · {nperseg} muestras · Δf={df:.2f} Hz")
        self.spec_colorbar = self.spec_fig.colorbar(
            images[-1], ax=list(self.spec_axes), label="Amplitud (dBFS)", pad=0.02)
        self.spec_info.config(
            text=f"Ventana {nperseg/FS*1000:.0f} ms · paso {hop/FS*1000:.1f} ms · "
                 f"Δf {df:.2f} Hz · escala común −100 a 0 dBFS")
        self.spec_canvas.draw_idle()

    def open_wav(self):
        path = filedialog.askopenfilename(filetypes=[("Audio WAV", "*.wav")])
        if not path:
            return
        try:
            rate, data = wavfile.read(path)
            if data.ndim > 1:
                data = data.astype(np.float64).mean(axis=1)
            if np.issubdtype(data.dtype, np.integer):
                info = np.iinfo(data.dtype)
                data = data.astype(np.float64) / max(abs(info.min), info.max)
            else:
                data = data.astype(np.float64)
            if rate != FS:
                g = np.gcd(int(rate), FS)
                data = signal.resample_poly(data, FS // g, int(rate) // g)
            self.samples = np.clip(data, -1, 1).astype(np.float32)
            if len(self.samples) < 16:
                raise ValueError("El WAV es demasiado corto.")
            self.mode.set("Recording")
            self.source_name = os.path.basename(path)
            self.generate()
        except Exception as exc:
            messagebox.showerror("No se pudo abrir el WAV", str(exc))

    def capture(self):
        try:
            import sounddevice as sd
            rate = 48000
            seconds = max(0.5, min(float(self.duration.get()), 60))
            self.status.config(text="Capturando micrófono…")
            self.root.update_idletasks()
            audio = sd.rec(int(rate * seconds), samplerate=rate, channels=1, dtype="float32")
            sd.wait()
            self.samples = signal.resample_poly(audio[:, 0], 1, rate // FS).astype(np.float32)
            self.mode.set("Live")
            self.source_name = "Micrófono"
            self.generate()
        except Exception as exc:
            messagebox.showerror("Micrófono", f"Falló la captura. Revisá dispositivo/permisos.\n{exc}")

    def save_wav(self):
        if self.x is None:
            messagebox.showinfo("Guardar WAV", "Primero generá, cargá o capturá una señal.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".wav",
                                            filetypes=[("WAV", "*.wav")])
        if path:
            wavfile.write(path, FS, self.x)


if __name__ == "__main__":
    root = tk.Tk()
    app = FilterLab(root)
    root.mainloop()
