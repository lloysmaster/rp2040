# Documentación

Esta carpeta contiene la documentación técnica y de funcionamiento del firmware RP2040 Flight Controller.

## Guías

- [Arquitectura y funcionamiento del firmware](FLIGHT_FIRMWARE.md) — hardware, adquisición del MPU6500, cadencia del control, filtros, PID, mixer, receptor, DShot, seguridad, compilación y puesta en marcha.
- [Diagnóstico de IMU y control](IMU_DIAGNOSTICS.md) — adquisición DRDY/SPI-DMA sin FIFO del MPU, cadencia, instrumentación de loop/attitude/DShot y distinción del FIFO PIO de telemetría ESC.
- [MSP / USB y Betaflight Configurator](BETAFLIGHT_MSP_CORE1.md) — arquitectura dual-core, comandos MSP implementados, campos expuestos, limitaciones, pruebas y pendientes de compatibilidad.

## Alcance

El README de la raíz es una presentación del proyecto y un resumen de sus capacidades. Esta carpeta es la referencia para entender cómo funciona, cómo compilarlo y qué partes de MSP están implementadas. Las pruebas registradas distinguen validación de protocolo/USB, pruebas host y validación física: una respuesta MSP correcta no certifica por sí sola el hardware. Los parámetros efectivos se encuentran en `config/config.h`; ante diferencias, el código de la rama de trabajo es la fuente de verdad.
