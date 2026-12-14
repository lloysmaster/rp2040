# RP2040 Flight Controller

Firmware de controlador de vuelo para quadcopters, desarrollado en C sobre **Raspberry Pi Pico (RP2040)** y Pico SDK. El proyecto implementa un controlador propio de vuelo en modo **Acro**, con adquisición de sensores por DMA, lazo de control de 2 kHz, salidas DShot bidireccionales y una interfaz MSP para inspección desde Betaflight Configurator.

No es un port de Betaflight: es un firmware independiente que incorpora una capa de compatibilidad parcial con su protocolo MSP para reutilizar herramientas del ecosistema.

> **Estado:** proyecto en desarrollo. Las funciones descritas son las que existen en esta rama; la compatibilidad MSP no implica que todas las funciones o páginas de Betaflight estén disponibles. No realizar pruebas con hélices instaladas.

## Características

- **Control de vuelo:** modo Acro basado en velocidad angular, con PID por eje (roll, pitch y yaw), feedforward y anti-windup.
- **Procesamiento de sensores:** MPU6500 por SPI + DMA, DRDY y adquisición a 8 kHz; promedio/decimación para ejecutar el control a 2 kHz.
- **Arquitectura dual-core:** Core 0 mantiene el camino crítico de vuelo; Core 1 atiende USB, TinyUSB y MSP.
- **Receptor:** CRSF a 420 kbaud, con DMA, validación de tramas y supervisión del enlace.
- **Motores:** cuatro salidas DShot bidireccionales generadas por PIO, con telemetría eRPM.
- **Protecciones:** calibración de IMU, prearm, failsafe de enlace y comprobación de respuesta de ESC al armar.
- **Telemetría:** batería y estado de vuelo por CRSF; datos de sensores, RC, actitud y motores mediante MSP.
- **Configuración:** parámetros de hardware, control y filtros centralizados en `config/config.h`.

## Demostraciones

Videos del proyecto:

[![Demostración 1](https://img.youtube.com/vi/ud4n6kZlHIc/hqdefault.jpg)](https://www.youtube.com/shorts/ud4n6kZlHIc)
[![Demostración 2](https://img.youtube.com/vi/K2JUceDc0Jg/hqdefault.jpg)](https://www.youtube.com/shorts/K2JUceDc0Jg)

## Procesamiento de gyro y filtros

Cadena aplicada al giroscopio con DShot bidireccional:

`RPM dynamic notches → Static notch (disabled by default) → PT1 low-pass → biquad low-pass`

| Etapa | Configuración actual |
|---|---|
| RPM filter | Hasta 12 notches por eje (4 motores × 3 armónicos), según telemetría eRPM válida. Frecuencia mínima 80 Hz. |
| Notch estático | Desactivado por defecto (`GYRO_STATIC_NOTCH_HZ = 0`). |
| Gyro PT1 | 100 Hz. |
| Gyro biquad LPF | 220 Hz. |
| D-term | Dos etapas PT1 en cascada (PT2), 100 Hz. |
| Feedforward | PT1, 40 Hz. |

Las frecuencias son los valores de configuración de esta rama, no parámetros ajustables desde Betaflight Configurator. El filtro dinámico de RPM depende de la telemetría DShot; sin ella no se aplican sus notches. No hay notch dinámico adicional implementado.

## Mixer

**Quad-X (4 motores)** con prioridad de control:

1. Roll y pitch tienen prioridad; se escalan juntos si exceden el rango disponible.
2. Yaw utiliza únicamente el margen restante.
3. La mezcla completa se desplaza para respetar los límites DShot, evitando recortar individualmente los motores y deformar la autoridad de roll/pitch.

La asignación física de motores y el sentido de yaw se detallan en la documentación técnica.

## Betaflight Configurator / MSP

La placa expone USB CDC y una implementación parcial de **MSP v1 y MSP v2**, atendida en Core 1. Permite consultar información de firmware, estado, sensores, actitud, RC, PID, filtros, batería, mixer, motores y telemetría disponible. También admite el envío de parámetros PID mediante el mecanismo seguro de mailbox hacia Core 0, sujeto a las validaciones del firmware.

El identificador de variante usado para habilitar la interfaz del Configurator es un requisito de compatibilidad de la aplicación; **no significa que este firmware sea Betaflight ni que implemente todas sus funciones**. Blackbox, OSD, configuración persistente y numerosos setters/configuraciones de Betaflight no están implementados.

Documentación y matriz de comandos: [MSP / USB y Betaflight Configurator](docs/BETAFLIGHT_MSP_CORE1.md).

## Programación de ESC (4-Way / Bluejay)

La rama incorpora un modo **4-Way passthrough** activado por `MSP_SET_PASSTHROUGH` desde ESC Configurator. El modo usa el USB CDC/TinyUSB que ya atiende Core 1 y reutiliza GP18–GP21 como UART semidúplex de 19200 baudios para ESC BLHeli_S / Bluejay con MCU SiLabs EFM8.

La transición es exclusiva y coordinada: Core 0 valida que el controlador esté desarmado, envía MOTOR_STOP, libera DShot/PIO y confirma el cambio; Core 1 ejecuta 4-Way. Al salir o desconectar USB, Core 0 vuelve a inicializar DShot y mantiene bloqueada la salida de vuelo durante la secuencia de arranque.

**Estado de validación:** integración de código realizada; todavía requiere compilación y prueba en hardware. El repositorio donante declara pruebas con ESC simulado en PC, no validación física del RP2040. No considerar probado el borrado ni flasheo hasta hacer una prueba real controlada.

Limitado a ESC BLHeli_S / Bluejay con bootloader SiLabs EFM8. No es compatible con AM32 ni BLHeli_32. Para programar, conectar la batería al ESC y mantener el USB al RP2040; nunca conectar VBAT al GPIO. Retirar las hélices y usar resistencia serie en cada línea de señal.

El módulo 4-Way contiene código GPL-3.0-or-later; ver [LICENSE-GPL-3.0](LICENSE-GPL-3.0). El resto del firmware conserva los avisos MIT existentes; la distribución del firmware combinado debe respetar GPL-3.0-or-later.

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
- [MSP, USB y Betaflight Configurator](docs/BETAFLIGHT_MSP_CORE1.md)

## Seguridad y estado del proyecto

Este firmware está en desarrollo y no debe considerarse listo para vuelo sin validación del hardware, sensores, receptor, ESC, failsafe y comportamiento de control en un entorno seguro. Retirar siempre las hélices durante pruebas de banco y verificación de motores.

## Licencia

El código preexistente conserva su aviso MIT ([licence](licence)). El módulo 4-Way se distribuye bajo GPL-3.0-or-later ([LICENSE-GPL-3.0](LICENSE-GPL-3.0)); el firmware combinado debe distribuirse cumpliendo GPL-3.0-or-later.
