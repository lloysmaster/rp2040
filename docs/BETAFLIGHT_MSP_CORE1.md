# MSP / USB en RP2040

## Estado actual de esta rama

Esta rama contiene:
- Parser incremental MSP v1 (`$M<`) y MSP v2 nativo (`$X<`), con XOR y CRC-8/DVB-S2.
- TinyUSB CDC device con un único puerto CDC dedicado a MSP.
- Inicialización y bucle `tud_task()` en Core 1.
- Core 0 ya no inicializa pico stdio USB ni hace llamadas `printf` para diagnóstico en el bucle de vuelo.
- El proyecto enlaza `tinyusb_device`; `tusb_config.h` está en la raíz para que el SDK lo encuentre.

## Comandos MSP que responde

- `MSP_API_VERSION` (1)
- `MSP_FC_VARIANT` (2), identidad propia `RPFC`
- `MSP_FC_VERSION` (3), versión de firmware provisional
- `MSP_NAME` (10)

Los comandos restantes devuelven error MSP. No se declara compatibilidad completa con Betaflight Configurator y no se simulan datos de sensores, estado, PID, batería o placa.

## Afinidad y seguridad

- Core 0 conserva IMU/DRDY, SPI/DMA del MPU, filtros, PID, mixer, DShot, failsafe, calibración y actualización de telemetría existente.
- Core 1 es el único propietario de TinyUSB: `tusb_init()`, `tud_task()`, RX y TX CDC.
- No se lee desde Core 1 ninguna estructura mutable de IMU, PID, RC, batería o ESC.
- No hay operaciones USB bloqueantes en el bucle de control.

## Limitaciones conocidas

- No hay todavía cola de comandos Core1->Core0 ni snapshots coherentes Core0->Core1.
- No están implementados MSP_STATUS, RAW_IMU, ATTITUDE, RC, ANALOG, PID ni SET_PID.
- El menú interactivo de `gyro_debug` está desconectado del main; su calibración especial se mantiene en el flujo seguro de Core 0. Requiere un canal de diagnóstico no bloqueante si se quiere recuperar.
- No hay segunda interfaz CDC de logs; se evita mezclar texto con MSP.
- VID/PID USB son identificadores de desarrollo TinyUSB y deben cambiarse por identificadores legítimos antes de distribuir hardware.

## Prueba de banco requerida

1. Retirar hélices.
2. Flashear y comprobar enumeración USB CDC en Windows/Linux.
3. Confirmar que el puerto abre y que las consultas MSP 1, 2, 3 y 10 reciben respuesta válida.
4. Enviar tramas con CRC/checksum incorrecto y payload sobredimensionado.
5. Conectar/desconectar repetidamente y medir P99/max del loop de vuelo, DRDY perdidos y jitter.
6. No volar hasta verificar el comportamiento real del USB, el arranque y el failsafe.

La compilación de esta etapa debe ser confirmada por el usuario con su toolchain; no se ha ejecutado una build local en este entorno.
