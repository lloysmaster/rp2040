# MSP / USB en RP2040

## Estado actual de esta rama

- Parser incremental MSP v1 (`$M<`) y MSP v2 nativo (`$X<`), con XOR y CRC-8/DVB-S2.
- TinyUSB CDC device con un único puerto CDC dedicado a MSP.
- Inicialización y bucle `tud_task()` en Core 1.
- Core 0 no inicializa pico stdio USB ni hace `printf` de diagnóstico en el bucle de vuelo.
- El proyecto enlaza `tinyusb_device`; `tusb_config.h` está en la raíz para que TinyUSB lo encuentre.
- Core 0 publica snapshots acotados en una cola SPSC; si se llena, descarta el snapshot nuevo sin bloquear.
- Core 1 consume los snapshots y responde sin leer estructuras internas de IMU, RC, batería o control.

## Comandos implementados

- `MSP_API_VERSION` (1)
- `MSP_FC_VARIANT` (2), identidad propia `RPFC`
- `MSP_FC_VERSION` (3), versión provisional 0.1.0
- `MSP_NAME` (10)
- `MSP_STATUS` (101), ciclo nominal, bit SENSOR_GYRO (bit 0) y armado
- `MSP_RC` (105), 16 canales CRSF convertidos a 1000–2000 us
- `MSP_ANALOG` (110), voltaje, capacidad consumida y corriente
- `MSP_PID` (112), ganancias P/I/D actuales
- `MSP_SET_PID` (202), actualización en RAM, sólo desarmado y aplicada por Core 0

### Escala PID de compatibilidad (no es la escala interna Betaflight)

El firmware usa ganancias `float` propias. Para el payload legacy de 3 ejes × P/I/D se aplica una conversión lineal explícita:
- P: 0–255 ↔ 0–`PID_KP_MAX` (250)
- I: 0–255 ↔ 0–`PID_KI_MAX` (150)
- D: 0–255 ↔ 0–1,0 (límite MSP deliberadamente más estrecho para conservar resolución; el límite interno general del firmware es distinto)

El feedforward no forma parte del payload legacy y se conserva al aplicar un cambio MSP. La actualización reinicializa el PID afectado y su estado dinámico, igual que `attitude_set_pid()`. Los cambios no se guardan en flash y se pierden al reiniciar. La confirmación MSP indica que la petición entró en el buzón; Core 0 vuelve a comprobar el estado armado y puede descartarla si cambió desde el último snapshot.

Los comandos restantes devuelven error MSP. No se declara compatibilidad completa con Betaflight Configurator ni se simulan datos de sensores, PID o placa.

## Afinidad y seguridad

- Core 0 conserva IMU/DRDY, SPI/DMA del MPU, filtros, PID, mixer, DShot, failsafe, calibración y actualización de telemetría existente.
- Core 1 es el único propietario de TinyUSB: `tusb_init()`, `tud_task()`, RX y TX CDC.
- Core 1 nunca accede a punteros internos de MPU, PID, CRSF o batería.
- No hay operaciones USB bloqueantes en el bucle de control.
- No se implementó todavía SET_PID: los cambios deben pasar por una cola de comandos y ser aplicados exclusivamente en Core 0, desarmado.

## Limitaciones conocidas

- No están implementados MSP_RAW_IMU, MSP_ATTITUDE, MSP_BOARD_INFO ni MSP_BUILD_INFO.
- El menú interactivo de `gyro_debug` está desconectado del firmware principal; la calibración automática segura sigue en Core 0. Recuperar el ajuste manual requiere un canal de diagnóstico no bloqueante.
- No hay segunda interfaz CDC de logs; se evita mezclar texto con MSP.
- VID/PID USB son identificadores de desarrollo TinyUSB y deben sustituirse por identificadores legítimos antes de distribuir hardware.
- La variante `RPFC` es propia: Configurator puede no habilitar todas las páginas ni aceptar el firmware como un target Betaflight estándar.

## Prueba de banco requerida

1. Retirar hélices.
2. Compilar con Pico SDK 2.2.0 y confirmar que TinyUSB está disponible en el SDK local.
3. Flashear y comprobar enumeración USB CDC en Windows/Linux.
4. Confirmar que consultas MSP 1, 2, 3, 10, 101, 105, 110 y 112; probar MSP_SET_PID (202) sólo desarmado reciben respuestas válidas.
5. Enviar tramas con checksum/CRC incorrecto y payload sobredimensionado.
6. Conectar/desconectar repetidamente y medir P99/max del loop, DRDY perdidos y jitter.
7. No volar hasta verificar el comportamiento real del USB, el arranque y el failsafe.

El parser inicial ya fue compilado por el usuario. Esta integración de TinyUSB, Core 1 y snapshots es posterior y necesita una nueva compilación y prueba de banco; no se ha ejecutado una build local en este entorno.
