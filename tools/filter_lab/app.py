#!/usr/bin/env python3
"""Desktop audio/signal laboratory for the RP2040 fixed-point filters."""
import ctypes as C, os, subprocess, tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
from scipy import signal
from scipy.io import wavfile
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
ROOT=os.path.dirname(os.path.abspath(__file__)); FS=2000
LIB=os.path.join(ROOT,"build","libfilter_core.so")
def load_core():
 if not os.path.exists(LIB):
  os.makedirs(os.path.dirname(LIB),exist_ok=True)
  subprocess.run(["cmake","-S",ROOT,"-B",os.path.join(ROOT,"build","cmake")],check=True)
  subprocess.run(["cmake","--build",os.path.join(ROOT,"build","cmake"),"--config","Release"],check=True)
 lib=C.CDLL(LIB);lib.filter_lab_create.argtypes=[C.c_int,C.c_float,C.c_float,C.c_float,C.c_float];lib.filter_lab_create.restype=C.c_void_p
 lib.filter_lab_destroy.argtypes=[C.c_void_p];lib.filter_lab_process.argtypes=[C.c_void_p,C.c_float];lib.filter_lab_process.restype=C.c_float
 lib.filter_lab_sdft_peak.argtypes=[C.c_void_p,C.POINTER(C.c_float),C.POINTER(C.c_float)];lib.filter_lab_sdft_peak.restype=C.c_int
 return lib
class FilterLab:
 def __init__(self,root):
  self.root=root;self.lib=load_core();self.samples=None
  self.mode=tk.StringVar(value="Synthetic");self.kind=tk.StringVar(value="SDFT (detector)")
  self.freq=tk.DoubleVar(value=250);self.noise=tk.DoubleVar(value=.15);self.cutoff=tk.DoubleVar(value=100);self.q=tk.DoubleVar(value=5);self.duration=tk.DoubleVar(value=3)
  self._ui();self.generate()
 def _ui(self):
  self.root.title("RP2040 Filter Lab");self.root.geometry("1180x820")
  bar=ttk.Frame(self.root,padding=8);bar.pack(fill="x")
  ttk.Label(bar,text="Modo").pack(side="left");ttk.Combobox(bar,textvariable=self.mode,values=["Synthetic","Recording","Live"],state="readonly",width=12).pack(side="left",padx=4)
  ttk.Label(bar,text="Algoritmo").pack(side="left",padx=(12,2));ttk.Combobox(bar,textvariable=self.kind,values=["Bypass","PT1 LPF","Biquad LPF","Biquad notch","SDFT (detector)"],state="readonly",width=18).pack(side="left")
  for label,var in [("Tono Hz",self.freq),("Ruido",self.noise),("Corte Hz",self.cutoff),("Q",self.q),("Duración s",self.duration)]:
   ttk.Label(bar,text=label).pack(side="left",padx=(8,2));ttk.Entry(bar,textvariable=var,width=6).pack(side="left")
  actions=ttk.Frame(self.root,padding=8);actions.pack(fill="x")
  ttk.Button(actions,text="Generar / ejecutar",command=self.generate).pack(side="left",padx=3)
  ttk.Button(actions,text="Abrir WAV",command=self.open_wav).pack(side="left",padx=3)
  ttk.Button(actions,text="Capturar micrófono",command=self.capture).pack(side="left",padx=3)
  ttk.Button(actions,text="Guardar WAV",command=self.save_wav).pack(side="left",padx=3)
  self.status=ttk.Label(actions,text="Procesamiento: 2000 Hz");self.status.pack(side="right")
  self.fig=Figure(figsize=(11,7),dpi=90);self.ax1=self.fig.add_subplot(311);self.ax2=self.fig.add_subplot(312);self.ax3=self.fig.add_subplot(313)
  self.canvas=FigureCanvasTkAgg(self.fig,master=self.root);self.canvas.get_tk_widget().pack(fill="both",expand=True)
 def _source(self):
  n=max(1,int(FS*self.duration.get()));t=np.arange(n)/FS;f=np.clip(self.freq.get(),1,FS*.48)
  x=.55*np.sin(2*np.pi*f*t)+.2*np.sin(2*np.pi*min(f*1.43,FS*.48)*t)
  x+=self.noise.get()*np.random.default_rng(7).normal(size=n)
  x=np.clip(x,-1.0,1.0)
  return self.samples if self.mode.get()!="Synthetic" and self.samples is not None else x.astype(np.float32)
 def _run(self,x):
  types={"Bypass":0,"PT1 LPF":1,"Biquad LPF":2,"Biquad notch":3,"SDFT (detector)":4}
  center=float(np.clip(self.freq.get(),1,FS*.48))
  cutoff=float(np.clip(self.cutoff.get(),1,FS*.48));quality=max(0.1,float(self.q.get()))
  h=self.lib.filter_lab_create(types[self.kind.get()],FS,cutoff,center,quality)
  try:
   y=np.fromiter((self.lib.filter_lab_process(h,float(v)) for v in x),dtype=np.float32,count=len(x));peak=None
   if types[self.kind.get()]==4:
    hz=C.c_float();mag=C.c_float()
    if self.lib.filter_lab_sdft_peak(h,C.byref(hz),C.byref(mag)):peak=(hz.value,mag.value)
   return y,peak
  finally:self.lib.filter_lab_destroy(h)
 def _display(self,x,y,peak):
  t=np.arange(len(x))/FS;self.ax1.clear();self.ax1.plot(t,x,lw=.7,label="Entrada");self.ax1.plot(t,y,lw=.8,label="Salida")
  self.ax1.set_title("Señal temporal");self.ax1.set_xlabel("Tiempo (s)");self.ax1.legend();self.ax1.grid(True,alpha=.25)
  f=np.fft.rfftfreq(len(x),1/FS);w=np.hanning(len(x))
  a=20*np.log10(np.maximum(abs(np.fft.rfft(x*w)),1e-9));b=20*np.log10(np.maximum(abs(np.fft.rfft(y*w)),1e-9))
  self.ax2.clear();self.ax2.plot(f,a,label="Entrada");self.ax2.plot(f,b,label="Salida");self.ax2.set_xlim(0,FS/2);self.ax2.set_ylabel("dB");self.ax2.set_title("FFT");self.ax2.legend();self.ax2.grid(True,alpha=.25)
  self.ax3.clear()
  if len(x)>8:
   nper=min(256,len(x));nover=min(192,nper-1);sf,st,z=signal.stft(x,FS,nperseg=nper,noverlap=nover)
   self.ax3.pcolormesh(st,sf,20*np.log10(np.maximum(abs(z),1e-8)),shading="auto")
  self.ax3.set_ylim(0,FS/2);self.ax3.set_xlabel("Tiempo (s)");self.ax3.set_ylabel("Hz");self.ax3.set_title("Espectrograma")
  self.status.config(text=(f"SDFT: {peak[0]:.2f} Hz" if peak else f"{len(x)} muestras | fs={FS} Hz"))
  self.fig.tight_layout(pad=2);self.canvas.draw_idle()
 def generate(self):
  try:x=self._source();y,p=self._run(x);self._display(x,y,p)
  except Exception as e:messagebox.showerror("Filter Lab",str(e))
 def open_wav(self):
  path=filedialog.askopenfilename(filetypes=[("Audio WAV","*.wav")])
  if not path:return
  rate,data=wavfile.read(path)
  if data.ndim>1:data=data.astype(np.float64).mean(axis=1)
  if np.issubdtype(data.dtype,np.integer):
   info=np.iinfo(data.dtype);data=data.astype(np.float64)/max(abs(info.min),info.max)
  else:data=data.astype(np.float64)
  if rate!=FS:
   g=np.gcd(int(rate),FS);data=signal.resample_poly(data,FS//g,int(rate)//g)
  self.samples=np.clip(data,-1,1).astype(np.float32);self.mode.set("Recording");self.generate()
 def capture(self):
  try:
   import sounddevice as sd
   rate=48000;seconds=max(.5,min(self.duration.get(),10));self.status.config(text="Capturando…");self.root.update_idletasks()
   audio=sd.rec(int(rate*seconds),samplerate=rate,channels=1,dtype="float32");sd.wait()
   self.samples=signal.resample_poly(audio[:,0],1,rate//FS).astype(np.float32);self.mode.set("Live");self.generate()
  except Exception as e:messagebox.showerror("Micrófono",f"Falló la captura. Revisá dispositivo/permisos.\n{e}")
 def save_wav(self):
  if self.samples is None:messagebox.showinfo("Guardar WAV","Primero cargá o capturá audio.");return
  path=filedialog.asksaveasfilename(defaultextension=".wav",filetypes=[("WAV","*.wav")])
  if path:wavfile.write(path,FS,self.samples)
if __name__=="__main__":
 root=tk.Tk();app=FilterLab(root);root.mainloop()
