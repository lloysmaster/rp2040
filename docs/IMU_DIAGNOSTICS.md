# Diagnóstico de IMU y control

## Arquitectura medida

La adquisición activa del MPU6500 **no utiliza su FIFO hardware**. El pin DRDY indica una muestra nueva a 8 kHz; la ISR llama a la rutina de adquisición SPI + DMA y acumula acelerómetro y giroscopio. El foreground consume el acumulador y ejecuta el control con decimación nominal 4:1 (8 kHz → 2 kHz).

No confundir:
- **FIFO del MPU6500:** no se utiliza en la ruta de vuelo actual.
- **FIFO PIO de DShot:** sí se utiliza en el subsistema de ESC para transmitir y capturar respuestas de telemetría bidireccional; no es una ruta FIFO de IMU.
- Los nombres históricos `IMU_FIFO_*` / `fifo_*` en instrumentación no cambian esta arquitectura.

## Protecciones operativas

La lógica de seguridad permanece activa aunque la instrumentación detallada esté deshabilitada:
- detección de pérdida/timeout de muestras IMU;
- continuidad y acumulación de eventos DRDY;
- validación de calibración y condiciones de prearm;
- failsafe de enlace CRSF;
- supervisión de respuesta de ESC y desarme por fallos de motor.

`IMU_DIAGNOSTICS_ENABLED=0` desactiva los cronómetros/informes opcionales, no estas protecciones.

## Sectores de instrumentación

| Define | Alcance |
|---|---|
| `IMU_DIAG_LOAD_DETAIL` | Carga/costos agregados de adquisición y procesamiento, cuando el informe correspondiente está habilitado. |
| `IMU_DIAG_AGE_DETAIL` | Edad/latencia de las muestras y servicio DRDY. |
| `IMU_DIAG_LOOP_DETAIL` | Informe principal: intervalo y tiempo total del loop, adquisición, protocolo, control de alto nivel, seguridad, salidas y housekeeping. |
| `IMU_DIAG_ATTITUDE_DETAIL` | Subfases internas de attitude: RPM, SDFT, filtros gyro, estimador, PID y rates. |
| `IMU_DIAG_DSHOT_DETAIL` | Subfases del driver DShot: preparación/envío TX y drenaje/decodificación RX de telemetría ESC. |

ATTITUDE y DSHOT requieren LOOP porque sus resultados se publican mediante el informe del loop. Los sectores desactivados no ejecutan sus cronómetros y sus campos pueden aparecer en cero; cero no significa que la operación real haya consumido cero tiempo.

## Cadencias nominales

| Subsistema | Cadencia configurada | Observación |
|---|---:|---|
| MPU6500 DRDY/adquisición | 8 kHz | Determinada por configuración del sensor. |
| Control, filtros, PID, mixer y actualización de DShot | 2 kHz | Periodo nominal de 500 µs; el periodo efectivo se mide a partir de las muestras y puede variar. |
| Estimador de actitud (integración del cuaternión) | 500 Hz | Se ejecuta una vez cada cuatro ciclos de control. |\n| Conversión a ángulos Euler (roll/pitch/yaw) | 125 Hz | Se actualizan cada cuatro iteraciones del estimador; son los ángulos consumidos por MSP/CRSF. |
| Housekeeping (batería/telemetría/debug) | 1 kHz | Divisor del loop (`HOUSEKEEPING_DIV`). |
| Medición de batería | 50 Hz | `BATTERY_SAMPLE_PERIOD_US=20000`; `battery_update()` se llama desde housekeeping y aplica su propio límite temporal. |\n| Snapshot Core 0 → Core 1 para MSP | 100 Hz nominales | Se marca uno cada 10 ciclos de housekeeping y se publica fuera de la rutina de control. Si el lazo se retrasa, la cadencia efectiva también baja. |
| Telemetría CRSF | Periodos configurados: attitude 10 Hz, batería 5 Hz, GPS 2 Hz y modo 1 Hz | `telemetry_update()` prioriza los tipos mediante una cadena `else if`; son periodos objetivo, no garantías independientes. GPS no se inicializa ni actualiza desde `main.c`, por lo que no hay telemetría GPS operativa en el firmware principal. |

La configuración GPS tiene periodos definidos, pero el procesamiento GPS no está integrado actualmente en el ciclo principal; no interpretar el valor de 2 Hz como GPS operativo.

## Ejemplos de compilación

Desde la raíz, con el toolchain/Pico SDK configurado:

```bash
cmake -S . -B build -DCMAKE_C_FLAGS="-DIMU_DIAGNOSTICS_ENABLED=1 -DIMU_DIAG_LOOP_DETAIL=1"
cmake --build build -j4
```

Instrumentación de attitude/SDFT/filtros:

```bash
cmake -S . -B build -DIMU_DIAGNOSTICS_ENABLED=1 \
  -DIMU_DIAG_LOOP_DETAIL=1 -DIMU_DIAG_ATTITUDE_DETAIL=1
cmake --build build -j4
```

Instrumentación DShot:

```bash
cmake -S . -B build -DIMU_DIAGNOSTICS_ENABLED=1 \
  -DIMU_DIAG_LOOP_DETAIL=1 -DIMU_DIAG_DSHOT_DETAIL=1
cmake --build build -j4
```

Compatibilidad: `IMU_FIFO_DIAGNOSTIC` se conserva como alias histórico para habilitar los sectores de detalle del loop/attitude/DShot. Para trabajo nuevo usar los defines por sector.

## Interpretación y límites

- El informe se formatea/transmite desde Core 1; el loop de vuelo no debe imprimir por USB.
- Activar cronometraje agrega trabajo en Core 0 y puede alterar las mediciones; comparar compilaciones con los mismos defines.
- Separar tiempo de servicio DRDY, intervalo entre muestras, intervalo entre iteraciones y duración de cada etapa: no son magnitudes intercambiables.
- La frecuencia 2 kHz es nominal, no una garantía de ejecución exacta bajo cualquier carga.
- La instrumentación de DShot describe el FIFO/PIO y la telemetría del ESC, no el FIFO interno del MPU6500.
