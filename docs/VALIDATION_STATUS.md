# Matriz de validación del firmware

Esta matriz separa cuatro tipos de evidencia que no deben confundirse:

- **Vuelo:** prueba integrada en el quad; demuestra comportamiento en las condiciones concretas ensayadas, no cobertura exhaustiva.
- **MSP/UI:** lectura, escritura o visualización comprobada desde App.Betaflight/web.
- **Host/PC:** pruebas deterministas, unitarias, de integración simulada o análisis estático ejecutados fuera del RP2040.
- **Build:** compilación/linkado; no demuestra por sí solo funcionamiento en hardware.

Estados: **Validado** = evidencia positiva indicada; **Parcial** = comprobación limitada o sin cobertura específica; **No probado** = no existe prueba reportada; **No aplica** = no corresponde al hardware/uso actual.

## Resumen por subsistema

| Subsistema | Estado | Evidencia y límites |
|---|---|---|
| Adquisición MPU6500 sin FIFO | Parcial/validado en vuelo | La ruta DRDY + SPI/DMA + acumulación y decimación se utilizó en vuelo. No se parametrizó un ensayo independiente de latencia, pérdida de muestras o margen de carga. La hipótesis operativa es que mantiene la adquisición suficientemente estable para volar y configurar. |
| Cadencia y latencia de control | Parcial | Se observó menor latencia y ausencia de errores aparentes en vuelo. No hay una caracterización exhaustiva bajo carga máxima. |
| Estimador de actitud | Validado funcionalmente | La calibración mejoró notablemente y redujo inconsistencias en vuelo. La visualización por MSP no muestra deriva aparente. No se realizó un test unitario de hardware aislado. |
| Calibración IMU | Validado en uso | Mejora observable frente a versiones anteriores; la calibración se usa como condición de armado. |
| Filtros gyro / D-term / RPM / SDFT | Parcial/validado en vuelo | Comprobación visual y pruebas de PC para algoritmos; comportamiento de vuelo correcto. No se ha probado de forma específica y sistemática la escritura runtime de todos los parámetros de filtros desde MSP. |
| PID, anti-windup, I-term y FF | Validado en vuelo + host | Respuesta de control correcta, throttle push, recuperación y menor calentamiento de motores en la configuración actual. El tuning todavía admite refinamiento, aunque el conjunto actual funciona correctamente en la mayoría de las condiciones ensayadas. Host bench cubre ramas numéricas y mixer; no es simulación aerodinámica. |
| Rates, expo y super-rate | Validado | Cambios observados y persistencia de configuración comprobada; comportamiento esperado, incluyendo menor autoridad de yaw. |
| Mixer Quad-X | Validado en vuelo + host | Salidas y autoridad observadas en vuelo; sweep host de 17.576 casos y verificaciones de saturación. La pregunta sobre combinaciones adicionales de flags no quedó confirmada como una prueba específica; no declarar todas las combinaciones físicas como validadas. |
| DShot bidireccional / eRPM | Validado en vuelo | Funcionamiento correcto observado; telemetría usada por filtro RPM y chequeo de motores. |
| Armado / desarmado | Validado en vuelo | Funcionamiento actual correcto. Se recuerda comportamiento anómalo en una versión anterior, no reproducido en la revisión actual. |
| CRSF / enlace RC | Validado en vuelo | Recepción, canales, telemetría y supervisión de enlace comprobados. |
| USB CDC / MSP / App.Betaflight | Validado funcionalmente | App.Betaflight web operativa para los apartados probados; API anunciada 1.49. No implica compatibilidad completa con Betaflight. |
| Vista de inventario/periféricos | Parcial | La vista existe, pero falta investigar si el comportamiento y la comparación con el hardware son correctos. |
| GPS | No probado | No se conectó un módulo GPS. No declarar recepción, parsing ni telemetría GPS como validados. |
| Tensión de batería | Parcial / medición incorrecta | Hay lectura y visualización, pero el valor no coincide con el hardware y no se verificó/calibró con una referencia. No usarla como medición fiable. |
| Corriente / consumo | No probado | Valores actuales no fiables; sensor de corriente sin validación física. |
| Telemetría CRSF | Parcial | Operativa en general; se observaron pequeños bugs en la sección de texto/string que todavía requieren corrección/verificación. |
| Persistencia Flash A/B | Host validado; hardware parcial | Pruebas host cubren serialización, CRC, slots, interrupciones simuladas, validación, apply y rollback con setters mock. Se comprobó persistencia en una prueba limitada, pero falta una validación física completa y repetible de escritura, reinicio y restauración en hardware. |
| Seguridad ante fallos inducidos | Parcial/no probado | No se hicieron pruebas unitarias físicas que requieran desconectar o desoldar el MPU. No inferir cobertura de failsafe IMU a partir de vuelos normales. |

## Evidencia host disponible

### Persistencia de configuración

Ejecutar:

```sh
sh tests/host_flash/run.sh
```

El test compila el código de producción `fc_config.c` y `fc_config_flash.c` con mocks del SDK/Flash. Incluye round-trip y cuantización, alternancia A/B, guardas de desarmado, interrupciones de programación y commit, errores de ejecución segura, corrupción de readback, CRC/estructura/semántica, wraparound de secuencia y rollback de aplicación.

**Límite:** los setters de attitude son dobles de prueba; no ejecuta la implementación real de `attitude.c` ni sustituye una prueba física de Flash.

### PID y mixer

Ejecutar:

```sh
cmake -S tools/pid_host_bench -B build/pid_host_bench
cmake --build build/pid_host_bench
./build/pid_host_bench/pid_host_bench
python3 tools/pid_host_bench/check_integration.py
```

El banco ejercita PID/mixer de producción con estímulos sintéticos, saturación, anti-windup, Airmode y validaciones de tiempo. El sweep de mixer incluye 17.576 casos. No es una simulación del comportamiento aerodinámico ni una medida WCET del RP2040.

## Pendientes prioritarios

1. Completar una validación física controlada de persistencia: guardar desarmado, reiniciar, leer configuración restaurada y comparar con la configuración solicitada.
2. Verificar tensión de batería con una fuente/medidor de referencia y corregir escala/divisor/calibración antes de confiar en la indicación.
3. Auditar los campos y la visualización de inventario/periféricos en App.Betaflight.
4. Probar setters de filtros por MSP con readback de Core 0 y, después, guardar/restaurar esos valores.
5. Integrar y probar GPS solo cuando haya módulo disponible.
6. Mantener failsafe IMU como no validado mediante desconexión física; priorizar pruebas simuladas/inyección en host o un mecanismo de test no invasivo.

No se exige desoldar el MPU ni provocar fallos físicos poco representativos para completar esta matriz. Una prueba que no se realizó debe permanecer explícitamente como no probada.
