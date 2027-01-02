# RP2040 Filter Lab

Laboratorio de escritorio para ensayar filtros del firmware con audio y señales sintéticas. No modifica ni enlaza el firmware de vuelo.

## Código reutilizado
- `src/control/gyro_filter.h`: PT1 y biquad reales, con aritmética Q16.16/Q2.30.
- `src/control/dynamic_sdft.c` y `.h`: SDFT real del firmware, sin reimplementar el detector.
- La capa host sustituye solamente la macro de ubicación SRAM y el contador de tiempo del SDK Pico. La medición de tiempo es diagnóstica; el cálculo espectral no cambia.

El audio normalizado se convierte a Q16.16 con escala fija 100. Evita saturación para audio [-1,1], pero la magnitud de entrada sí afecta la magnitud/umbrales del detector.

## Modos
- **Synthetic:** tono principal, componente secundaria y ruido blanco reproducible.
- **Recording:** abrir WAV mono/estéreo; mezcla a mono y remuestrea a 2 kHz mediante `scipy.signal.resample_poly` con filtro anti-alias.
- **Live:** captura una ventana del micrófono a 48 kHz y remuestrea a 2 kHz con filtro anti-alias. Captura por ventana, no streaming de baja latencia.

Todos los modos procesan a 2 kHz, una muestra por iteración, para coincidir con `LOOP_FREQ_HZ` actual. La interfaz separa señal temporal, FFT y espectrograma en pestañas; incluye zoom temporal, selección del rango de frecuencias, barra de navegación/zoom de Matplotlib y métricas RMS. La FFT usa ventana Hann y escala de amplitud dBFS; su resolución es `fs/N` (por ejemplo, 3 s a 2 kHz producen 0,333 Hz/bin). El espectrograma permite seleccionar ventanas STFT de 256, 512, 1024 o 2048 muestras (128 ms a 1,024 s a 2 kHz). El paso entre cuadros se mantiene en aproximadamente 16 ms (solapamiento alto, dependiente del tamaño de ventana) para reducir el bloqueo temporal. La resolución frecuencial es `fs/N` (7,81 / 3,91 / 1,95 / 0,98 Hz por bin, respectivamente), con un compromiso entre resolución frecuencial y temporal. El rango vertical se selecciona independientemente entre 0–250, 0–500 y 0–1000 Hz. El espectrograma presenta dos paneles: entrada antes del filtro y salida después del filtro, con idéntica escala dBFS para comparar la atenuación sin autoescalado engañoso. Se completa el borde temporal con padding de ceros para cubrir la captura entera y se aplica interpolación bilineal exclusivamente a la presentación; no agrega resolución espectral real ni modifica los datos STFT. SDFT informa el pico tras completar sus 72 muestras (36 ms).

## Arch Linux
```bash
sudo pacman -S --needed base-devel cmake python python-numpy python-scipy python-matplotlib tk portaudio
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
cd tools/filter_lab
python app.py
```

CMake compila automáticamente `build/libfilter_core.so` al iniciar. También puede compilarse manualmente desde esta carpeta con `cmake -S . -B build/cmake && cmake --build build/cmake`.

## Límites
- El micrófono no equivale a un MPU6500: respuesta en frecuencia, ruido propio, AGC/compresión y cancelación acústica pueden alterar la señal. Desactivá mejoras del sistema y evitá clipping.
- Permite validar respuesta de filtros, detección de tonos, ruido y estabilidad numérica; no valida vibración estructural, aliasing mecánico, ruido eléctrico ni telemetría eRPM.
- La escala de entrada es arbitraria. No compares magnitudes absolutas con el giroscopio sin calibración.
- El modo SDFT muestra el detector; no aplica notch dinámico. La gestión del notch pertenece a la integración de vuelo en `attitude.c`.
- Los filtros RPM requieren eRPM. El audio no reemplaza telemetría DShot.
- La herramienta no afirma que todos los filtros estén habilitados simultáneamente en la cadena de vuelo.

El laboratorio es independiente: no acciona motores, no abre puertos RP2040 y no escribe configuración MSP.
