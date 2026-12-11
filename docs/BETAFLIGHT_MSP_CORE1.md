# MSP / USB en RP2040

## Arquitectura

- Core 0 conserva IMU/DRDY, SPI/DMA del MPU6500, calibración, filtros, estimador de actitud, PID, mixer, DShot, failsafe y batería.
- Core 1 es propietario de TinyUSB: inicialización, `tud_task()`, RX y TX CDC.
- Core 0 publica snapshots en una cola SPSC acotada. Si se llena, descarta el snapshot nuevo; no espera a USB.
- Core 1 no consulta punteros ni estructuras internas de IMU, RC, batería o PID.
- USB CDC está dedicado a MSP. No se emiten logs de texto en ese canal.
- El firmware no llama `stdio_init_all()` ni habilita stdio USB.

## Comandos implementados

| MSP | Comando | Estado |
|---:|---|---|
| 1 | API_VERSION | Responde |
| 2 | FC_VARIANT | `RPFC` |
| 3 | FC_VERSION | Versión provisional 0.1.0 |
| 10 | NAME | `RP2040-FC` |
| 101 | STATUS | 15 bytes; ciclo nominal, sensores, armado y campos extendidos en cero |
| 102 | RAW_IMU | 18 bytes; acelerómetro, gyro y magnetómetro no presente |
| 105 | RC | 16 canales convertidos de CRSF a 1000–2000 µs |
| 108 | ATTITUDE | Roll/pitch en décimas de grado; heading en grados [0,359] |
| 110 | ANALOG | Voltaje, capacidad consumida y corriente |
| 112 | PID | Nueve bytes P/I/D legacy |
| 202 | SET_PID | Buzón hacia Core 0; sólo se aplica desarmado |

## Unidades y conversiones

- `MSP_STATUS`: ACC es el bit 0 y GYRO el bit 5 de la máscara de sensores Betaflight. La longitud base extendida enviada es 15 bytes. Los contadores/valores no medidos se dejan en cero; el tiempo de ciclo anunciado es el período nominal del PID, no una medición de jitter.
- `MSP_RAW_IMU`: acelerómetro Q16.16 convertido a 2048 cuentas/g (MPU a ±2 g); giroscopio Q16.16 rad/s convertido a grados/s; magnetómetro = 0 porque no hay hardware magnético.
- `MSP_ATTITUDE`: el estimador complementario de Core 0 se actualiza a 500 Hz con promedios de cuatro ciclos PID. Roll/pitch se envían en decigrados y yaw como heading normalizado [0,359] grados.
- `MSP_RC`: valores CRSF 172–1811 se convierten linealmente a 1000–2000 µs.
- `MSP_ANALOG`: voltaje en décimas de voltio, capacidad en mAh y corriente convertida desde décimas de amperio a centiamperios para el payload legacy.

## PID: compatibilidad limitada y seguridad

El controlador usa ganancias `float` propias, no la escala interna Betaflight. El payload legacy de 3 ejes × P/I/D se mapea así:
- P: 0–255 ↔ 0–`PID_KP_MAX` (250).
- I: 0–255 ↔ 0–`PID_KI_MAX` (150).
- D: 0–255 ↔ 0–1,0 para conservar resolución. No equivale a la escala D nativa de Betaflight.
- Feedforward se conserva; no está en el payload legacy.

Core 1 reserva el buzón con estado atómico 0→2, copia los nueve bytes y publica estado 1. Core 0 sólo copia cuando ve estado 1 y después lo libera a 0. La modificación del buzón en la rama evita que Core 1 sobrescriba el payload durante su lectura.

Core 0 vuelve a comprobar que el quad esté desarmado antes de aplicar `attitude_set_pid()`. La respuesta MSP positiva confirma que la solicitud entró en el buzón, no que ya se aplicó. Si cambia el estado armado antes de consumirla, Core 0 la descarta. Los cambios son sólo RAM y se pierden al reiniciar.

## Límites conocidos

- No se implementan todavía MSP_BOARD_INFO, MSP_BUILD_INFO, perfiles, configuración de filtros, rates, modos, Blackbox, OSD ni otros comandos de Betaflight.
- No se anuncia una identidad Betaflight oficial: `RPFC` es una variante propia. La compatibilidad de páginas de Configurator es parcial y depende de los comandos que consulte.
- La estimación yaw no tiene referencia magnética y deriva con el tiempo.
- El campo de corriente depende de que el sensor de corriente esté habilitado y calibrado. En la configuración actual `BATTERY_CURRENT_SENSOR_ENABLED=0`, por lo que el valor puede ser cero/no disponible.
- VID/PID USB son identificadores de desarrollo; reemplazarlos por identificadores legítimos antes de distribuir el hardware.
- No hay una segunda interfaz CDC para diagnóstico. El menú interactivo `gyro_debug` permanece desconectado.

## Validación de banco pendiente

1. Compilar la rama con Pico SDK 2.2.0.
2. Sin hélices, confirmar enumeración USB y abrir el CDC desde Betaflight Configurator.
3. Consultar 1, 2, 3, 10, 101, 102, 105, 108, 110 y 112; verificar longitud, checksum y valores.
4. Probar SET_PID sólo desarmado, confirmar lectura posterior con MSP_PID y comprobar que se rechaza armado.
5. Enviar tramas con checksum/CRC incorrecto y payload sobredimensionado.
6. Desconectar/reconectar USB mientras se registra P99/max del loop, DRDY perdidos y jitter.
7. No volar hasta validar failsafe, latencias y cambios de PID en banco.

La compilación que confirmó el usuario corresponde a una versión anterior a la implementación de ATTITUDE/RAW_IMU y correcciones recientes de STATUS. Esta revisión necesita una nueva compilación y prueba de banco; no se ejecutó una build local en este entorno.
