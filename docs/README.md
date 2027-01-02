# Documentación

Esta carpeta contiene la documentación técnica y de funcionamiento del firmware RP2040 Flight Controller.

## Guías

- [Arquitectura y funcionamiento del firmware](FLIGHT_FIRMWARE.md) — hardware, adquisición del MPU6500, cadencia del control, filtros, PID, mixer, receptor, DShot, seguridad, compilación y puesta en marcha.
- [Diagnóstico de IMU y control](IMU_DIAGNOSTICS.md) — adquisición DRDY/SPI-DMA sin FIFO del MPU, cadencia, instrumentación de loop/attitude/DShot y distinción del FIFO PIO de telemetría ESC.
- [MSP / USB y Betaflight Configurator](BETAFLIGHT_MSP_CORE1.md) — API 1.49, arquitectura dual-core, comandos estándar/privados, setters, auditoría runtime, limitaciones y validaciones.
- [Parámetros de configuración](CONFIGURATION_PARAMETERS.md) — qué ajustes se pueden cambiar por MSP, validaciones, límites y persistencia.
- [Filtros configurables en runtime](MSP_RUNTIME_FILTERS.md) — cadena de filtros, rangos aceptados y setters estándar/privados.
- [Programación de dirección de motores](motor-direction.md) — secuencias MSPv2 del asistente Betaflight, comandos DShot persistentes/temporales, coordinación entre cores y seguridad.
- [Persistencia de configuración](FLASH_CONFIG_PERSISTENCE.md) — formato, slots A/B, transacción de guardado y pruebas host.
- [Matriz de validación](VALIDATION_STATUS.md) — evidencia disponible por subsistema, pruebas de vuelo/host/MSP y pendientes.

## Alcance

El README de la raíz es una presentación del proyecto y un resumen de sus capacidades. Esta carpeta es la referencia para entender cómo funciona, cómo compilarlo y qué partes de MSP están implementadas. Las pruebas registradas distinguen validación de protocolo/USB, pruebas host y validación física: una respuesta MSP correcta no certifica por sí sola el hardware. Los parámetros efectivos se encuentran en `config/config.h`; ante diferencias, el código de la rama de trabajo es la fuente de verdad.
