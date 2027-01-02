# RP2040 Flight Controller

Firmware de controlador de vuelo para quadcopters, desarrollado en C sobre **Raspberry Pi Pico (RP2040)** y Pico SDK. Implementa un controlador propio en modo **Acro**, con MPU6500 adquirido por DRDY mediante SPI + DMA (sin usar el FIFO interno del sensor), control nominal a 2 kHz, cuatro salidas DShot bidireccionales y una interfaz MSP parcial para Betaflight Configurator.

No es un port de Betaflight: es un firmware independiente que incorpora una capa de compatibilidad parcial con su protocolo MSP para reutilizar herramientas del ecosistema.

> **Estado:** proyecto en desarrollo. Las funciones descritas son las que existen en esta rama; la compatibilidad MSP no implica que todas las funciones o páginas de Betaflight estén disponibles. No realizar pruebas con hélices instaladas.

## Características

- **Control de vuelo:** modo Acro basado en velocidad angular, con PID por eje (roll, pitch y yaw), feedforward y anti-windup.
- **Adquisición IMU sin FIFO:** el MPU6500 genera DRDY a 8 kHz; cada evento alimenta la adquisición SPI + DMA y el acumulador de muestras. El foreground consume el promedio de cuatro muestras para el control nominal a 2 kHz.
- **Arquitectura dual-core:** Core 0 mantiene el camino crítico de vuelo; Core 1 atiende USB, TinyUSB y MSP.
- **Receptor:** CRSF a 420 kbaud, con DMA, validación de tramas y supervisión del enlace.
- **Motores:** cuatro salidas DShot bidireccionales generadas por PIO, con telemetría eRPM.
- **Protecciones:** calibración de IMU, prearm, failsafe de enlace y comprobación de respuesta de ESC al armar.
- **Telemetría:** batería y estado de vuelo por CRSF; datos de sensores, RC, actitud y motores mediante MSP. El estimador integra a 500 Hz, refresca ángulos Euler a 125 Hz y publica snapshots MSP a 100 Hz nominales.
- **Configuración:** parámetros de hardware, control y filtros centralizados en `config/config.h`.

## Arquitectura actual de adquisición y control

La ruta activa **no utiliza el FIFO hardware del MPU6500**. El pin DRDY señala cada nueva muestra (8 kHz); la rutina de adquisición lee los registros de acelerómetro y giroscopio por SPI con DMA y acumula las muestras crudas. El bucle principal toma una instantánea coherente del contador DRDY y del acumulador bajo una sección crítica breve. Cuando hay al menos `LOOP_DECIMATION` muestras pendientes (4 con la configuración actual), consume el promedio y ejecuta una iteración de control. El acelerómetro se promedia junto con el gyro; el procesamiento posterior usa representación Q16.16.

El periodo efectivo del control se calcula con las marcas temporales de las muestras, no se fuerza a partir de un temporizador fijo. Si la atención del foreground se retrasa, el grupo puede contener más de cuatro muestras y el promedio se normaliza por la cantidad realmente acumulada; no se rellena el grupo reutilizando muestras antiguas. La frecuencia de 2 kHz es nominal, no una garantía de ejecución exacta bajo cualquier carga.

La instrumentación conserva algunos identificadores históricos `fifo_*` / `IMU_FIFO_*`, pero **no existe una ruta de adquisición FIFO del MPU6500**. Los informes miden servicio DRDY, acumulación/edad de muestras, intervalos entre controles y tiempos de las etapas. El FIFO usado internamente por el PIO/DShot para capturar telemetría de ESC es independiente del FIFO del sensor.

## Arquitectura de ejecución

- **Core 0:** adquisición IMU/DRDY, calibración, estimador de actitud, filtros, PID, mixer, CRSF, DShot, seguridad/failsafe y generación de snapshots.
- **Core 1:** propietario de TinyUSB y servicio USB CDC/MSP. Las peticiones de configuración cruzan hacia Core 0 mediante mailboxes; el núcleo de vuelo valida y aplica los cambios en sus propias estructuras.
- **Telemetría MSP:** Core 0 publica snapshots coherentes para que Core 1 responda sin leer directamente estructuras mutables del control ni bloquear el lazo por tráfico USB.

## Demostraciones

Videos del proyecto:

[![Demostración 1](https://img.youtube.com/vi/ud4n6kZlHIc/hqdefault.jpg)](https://www.youtube.com/shorts/ud4n6kZlHIc)
[![Demostración 2](https://img.youtube.com/vi/K2JUceDc0Jg/hqdefault.jpg)](https://www.youtube.com/shorts/K2JUceDc0Jg)

## Procesamiento de gyro y filtros

Cadena aplicada al giroscopio con DShot bidireccional:

`RPM dynamic notches → SDFT Dynamic Notch → Static notch (disabled by default) → PT1 low-pass → biquad low-pass`

| Etapa | Configuración actual |
|---|---|
| RPM filter | Hasta 12 notches por eje (4 motores × 3 armónicos), según telemetría eRPM válida. Frecuencia mínima 80 Hz. |
| Dynamic Notch SDFT | Un notch por eje; SDFT de 72 muestras, bins 4–16, rango 130–420 Hz, Q=5. Actualización/estabilidad y umbral configurables. |
| Notch estático | Desactivado por defecto (`GYRO_STATIC_NOTCH_HZ = 0`). |
| Gyro PT1 | 100 Hz. |
| Gyro biquad LPF | 220 Hz. |
| D-term | Dos etapas PT1 en cascada (PT2), 100 Hz. |
| Feedforward | PT1, 40 Hz. |

El filtro RPM depende de la telemetría DShot; sin eRPM válida no se aplican sus notches. El Dynamic Notch SDFT es independiente del RPM filter y observa la señal después de éste. Utiliza una ventana de 72 muestras y bins 4–16, busca entre 130 y 420 Hz (Q=5) y aplica un notch por eje solo cuando la detección supera los umbrales de magnitud/estabilidad. Es una implementación propia, no el algoritmo de Betaflight.

## Mixer

**Quad-X (4 motores)** con prioridad de control:

1. Roll y pitch tienen prioridad; se escalan juntos si exceden el rango disponible.
2. Yaw utiliza únicamente el margen restante.
3. La mezcla completa se desplaza para respetar los límites DShot, evitando recortar individualmente los motores y deformar la autoridad de roll/pitch.

La asignación física de motores y el sentido de yaw se detallan en la documentación técnica.

## Betaflight Configurator / MSP

La placa expone USB CDC y una implementación parcial de **MSP v1 y MSP v2**, atendida en Core 1 (API anunciada 1.49). Permite consultar información de firmware, estado, sensores, actitud, RC, PID, filtros, batería, mixer, motores y telemetría disponible. También admite setters runtime para PID, rates, PID avanzado (FF/I-term Relax/Anti-Gravity) y parámetros de filtro, mediante mailboxes validados hacia Core 0. Las extensiones privadas MSP2 cubren ajustes que no tienen equivalente estándar.

El identificador de variante usado para habilitar la interfaz del Configurator es un requisito de compatibilidad de la aplicación; **no significa que este firmware sea Betaflight ni que implemente todas sus funciones**. Blackbox y OSD no están implementados. Los cambios runtime de PID/rates/FF/I-term Relax/Anti-Gravity/filtros pueden guardarse mediante `MSP_EEPROM_WRITE` y la persistencia dual-slot en Flash. La implementación cuenta con pruebas host; la validación física completa de escritura, reinicio y restauración sigue pendiente. El soporte MSP es parcial y algunos setters son extensiones privadas. Ver `docs/BETAFLIGHT_MSP_CORE1.md` para API 1.49, comandos y límites.

Documentación y matriz de comandos: [MSP / USB y Betaflight Configurator](docs/BETAFLIGHT_MSP_CORE1.md).

## Programación de ESC (4-Way / Bluejay)

La rama incorpora un modo **4-Way passthrough** activado por `MSP_SET_PASSTHROUGH` desde ESC Configurator. También implementa la operación MSPv2 `MSP2_SEND_DSHOT_COMMAND(0x3003)` usada por el asistente de dirección de motores. El modo usa el USB CDC/TinyUSB que ya atiende Core 1 y reutiliza GP18–GP21 como UART semidúplex de 19200 baudios para ESC BLHeli_S / Bluejay con MCU SiLabs EFM8.

La transición es exclusiva y coordinada: Core 0 valida que el controlador esté desarmado, envía MOTOR_STOP, libera DShot/PIO y confirma el cambio; Core 1 ejecuta 4-Way. Al salir o desconectar USB, Core 0 vuelve a inicializar DShot y mantiene bloqueada la salida de vuelo durante la secuencia de arranque.

**Estado de validación:** la integración está presente en el código, pero la documentación de esta revisión no registra una validación física completa de detección, borrado y flasheo de ESC. El repositorio donante declara pruebas con ESC simulado en PC, no validación física del RP2040. No considerar probado el borrado ni flasheo hasta hacer una prueba real controlada.

Limitado a ESC BLHeli_S / Bluejay con bootloader SiLabs EFM8. No es compatible con AM32 ni BLHeli_32. Para programar, conectar la batería al ESC y mantener el USB al RP2040; nunca conectar VBAT al GPIO. Retirar las hélices y usar resistencia serie en cada línea de señal.

El código propio del proyecto se ofrece bajo MIT ([LICENSE-MIT](LICENSE-MIT)), excepto los componentes identificados con otra licencia. El módulo 4-Way está basado en la interfaz `serial_4way` de Cleanflight/Betaflight, cuyo autor original es 4712, y se distribuye bajo GPL-3.0-or-later ([LICENSE-GPL-3.0](LICENSE-GPL-3.0)). Como está integrado en el mismo ejecutable, la distribución del firmware combinado debe cumplir las condiciones aplicables de GPL-3.0-or-later. Los avisos y el inventario de dependencias de terceros están en [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Hardware objetivo

- Raspberry Pi Pico / RP2040.
- IMU MPU6500.
- Receptor CRSF (en la configuración actual, mediante el puente ESP32 del proyecto).
- Cuatro ESC compatibles con DShot bidireccional.
- Medición de tensión de batería por ADC.

El pinout, cableado, requisitos de compilación, carga del firmware y procedimiento de puesta en marcha están en [Hardware y puesta en marcha](docs/FLIGHT_FIRMWARE.md).

## Documentación

La documentación está separada del overview para mantener este README breve:

- [Índice de documentación](docs/README.md)
- [Arquitectura y funcionamiento del firmware](docs/FLIGHT_FIRMWARE.md)
- [Diagnóstico de IMU y control](docs/IMU_DIAGNOSTICS.md)
- [MSP, USB y Betaflight Configurator](docs/BETAFLIGHT_MSP_CORE1.md)
- [Programación de dirección de motores](docs/motor-direction.md)

## Estado de validación y seguridad

El controlador ha realizado vuelos de prueba con la ruta IMU sin FIFO, control Acro, filtros, PID, mixer, DShot y receptor CRSF. Estas pruebas respaldan el funcionamiento integrado, pero no equivalen a una certificación ni cubren todas las maniobras o condiciones de fallo. GPS y medición de corriente no están validados con hardware; la lectura de tensión de batería requiere calibración/verificación frente al hardware real. La persistencia dispone de regresiones host, pero falta completar la prueba física de guardado y restauración tras reinicio. Consultar [matriz de validación](docs/VALIDATION_STATUS.md) para separar evidencia de vuelo, pruebas host, comprobaciones de interfaz y pendientes.

Retirar siempre las hélices durante pruebas de banco y verificación de motores. No ejecutar pruebas de fallo que requieran desoldar sensores o alterar el cableado si no son representativas o seguras.

## Licencia

El código preexistente conserva su aviso MIT ([licence](licence)). El módulo 4-Way se distribuye bajo GPL-3.0-or-later ([LICENSE-GPL-3.0](LICENSE-GPL-3.0)); el firmware combinado debe distribuirse cumpliendo GPL-3.0-or-later.
