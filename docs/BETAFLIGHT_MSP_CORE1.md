# MSP / USB en RP2040

> **API anunciada: 1.49.** Se implementan las extensiones API 1.49 relevantes para este controlador, sin afirmar compatibilidad funcional completa con Betaflight ni soporte para asignación configurable de puertos. Las extensiones privadas que colisionaban con comandos estándar se trasladan a `0xF00C` (PID_STATUS) y `0xF00D` (SET_MOTOR_DIRECTION). Los antiguos `0x300C` y `0x300D` son comandos estándar desde API 1.47.

## Arquitectura

- Core 0 conserva IMU/DRDY, SPI/DMA, filtros, PID, mixer, DShot, failsafe, calibración y generación de snapshots.
- Core 1 es propietario de TinyUSB y ejecuta `tusb_init()`, `tud_task()`, parser MSP y TX/RX CDC.
- Core 0 publica snapshots mediante una cola SPSC acotada; la solicitud se genera cada 10 ciclos de housekeeping (100 Hz nominales) y la publicación se hace fuera de la rutina de control. Si la cola está llena descarta la muestra nueva y nunca espera al USB.
- Core 1 no lee estructuras internas mutables del control, MPU, RC ni batería.
- La cadena RC usa `CRSF_CHANNELS_PACKED` para los 16 canales y `LINK_STATISTICS` para validar el enlace ESP-NOW real. El receptor ESP32 continúa enviando canales de failsafe cuando pierde el emisor; por eso un flujo RC fresco no basta para considerar conectado el enlace.
- No se usa `stdio_init_all()` ni `printf` USB en el camino de vuelo.

## Comandos implementados

| Comando | Código | Estado |
|---|---:|---|
| API_VERSION | 1 | Responde API 1.49 |
| FC_VARIANT | 2 | `BTFL` como identificador de compatibilidad exigido por la webapp oficial; no certifica compatibilidad funcional completa |
| FC_VERSION | 3 | 4.5.4 como piso de compatibilidad de la UI/CLI: Betaflight App bloquea su transporte CLI por debajo de esa versión; no declara paridad funcional con Betaflight 4.5.4 |
| LOOP_TIME | 73 | Periodo nominal del lazo en microsegundos (`TARGET_LOOP_US`, actualmente 500 us) |
| BLACKBOX_CONFIG | 80 | 11 bytes API 1.46; declara Blackbox no soportado y sin dispositivo/configuración |
| FILTER_CONFIG | 92 | 49 bytes; informa la cadena real gyro/D-term, Dynamic Notch SDFT y filtro RPM; lectura |
| SET_FILTER_CONFIG | 93 | Setter estándar Betaflight de 49 bytes; aplica solo campos soportados, desarmado, preservando los campos no equivalentes |
| NAME | 10 | `RP2040-FC` |
| BOARD_INFO | 4 | Identidad estática disponible incluso antes del primer snapshot; flags dinámicos de calibración/DShot e IMU se informan cuando hay snapshot |
| BUILD_INFO | 5 | Fecha/hora de compilacion y revision local `local00` |
| STATUS | 101 | 24 bytes: ciclo nominal, sensores, ARM y motivos de inhibición de armado (ver «Motivos de inhibición»); carga/temperatura a cero |
| STATUS_EX | 150 | 25 bytes API 1.47; añade cantidad de perfiles de rates; mismos motivos de inhibición que STATUS |
| RAW_IMU | 102 | Acelerómetro 512 cuentas/g, gyro grados/s, mag cero |
| RC | 105 | 16 canales CRSF convertidos a 1000–2000 us |
| ATTITUDE | 108 | Roll/pitch en décimas de grado; yaw en grados |
| ATTITUDE_QUATERNION | 167 | Cuaternión Q15 W/X/Y/Z para orientación Sensors |
| ANALOG | 110 | 9 bytes API 1.46: voltaje, mAh, RSSI derivado de uplink LQ (0..1023), corriente y voltaje en centivoltios; RSSI cero sin enlace válido |
| VOLTAGE_METERS | 128 | Medidor de batería ID 10; tensión en décimas de voltio |
| CURRENT_METERS | 129 | Medidor de batería ID 10; consumo en mAh y corriente en mA; corriente cero mientras el sensor siga deshabilitado |
| PID | 112 | 15 bytes: ROLL/PITCH/YAW y LEVEL/MAG en cero; conversión legacy propia |
| PIDNAMES | 117 | Nombres de las cinco entradas PID legacy |
| RC_TUNING | 111 | Rates legacy Betaflight 4.5.x, 24 bytes API 1.47; incluye throttle_HOVER neutro, derivados de `config.h`; gas lineal (mid 50, expo 0) y sin límite de tasa (1998) |
| MIXER_CONFIG | 42 | Quad-X (mixerMode 3), sin inversión de dirección yaw; solo lectura |
| MOTOR | 104 | 8 valores U16; cuatro motores DShot convertidos a escala externa 1000–2000, cuatro canales restantes en cero |
| MOTOR_TELEMETRY | 139 | RPM mecánicas cacheadas de DShot bidireccional; campos extendidos ESC no disponibles; estadísticas de validez no implementadas (invalidPct 10000) |
| MODE_RANGES | 34 | Un modo ARM en AUX1 (canal RC 5), rango Betaflight 1800..2100 us |
| RX_CONFIG | 44 | 39 bytes API 1.47; proveedor CRSF (9), solo lectura; rango 1000..2000 us y mincheck derivado del umbral real de prearm; maxcheck solo compatibilidad |
| BATTERY_CONFIG | 32 | 13 bytes API 1.46; límites reales 3,4–4,2 V/celda; fuente de tensión ADC; sin capacidad nominal ni umbral de aviso configurados |
| CURRENT_METER_CONFIG | 40 | Un byte con cantidad de sensores 0; el sensor ADC de corriente está deshabilitado |
| RSSI_CONFIG | 50 | RSSI recibido desde CRSF LINK_STATISTICS; ningún canal AUX asignado (0) |
| RX_MAP | 64 | Mapeo AETR directo de ocho canales |
| RC_DEADBAND | 125 | 5 bytes en cero: el firmware no aplica deadband de sticks/yaw, poshold ni throttle 3D |
| SENSOR_ALIGNMENT | 126 | 11 bytes API 1.47: gyro/ACC `CW270_DEG_FLIP` (8), máscara de gyro habilitado y offsets MAG neutros |
| FEATURE_CONFIG | 36 | Máscara de 32 bits; anuncia AIRMODE (bit 22) y ANTI_GRAVITY (bit 28) según la configuración de compilación |
| ACC_TRIM | 240 | Dos trims de acelerómetro (pitch, roll) en cero; no hay ajuste de trim implementado |
| SENSOR_CONFIG | 96 | 6 bytes API 1.49: ACC, BARO, MAG, RANGEFINDER, OPTICALFLOW y PITOT |
| MSP2_SENSOR_CONFIG_ACTIVE | 0x300A | 7 bytes API 1.49: gyro, ACC, BARO, MAG, rangefinder, optical flow y pitot |
| MSP2_MCU_INFO | 0x300C | Nombre de MCU `RP2040`; ID 254 (`MCU_TYPE_ID_PROVIDED_BY_NAME`) |
| MSP2_GYRO_SENSOR_ACTIVE | 0x300D | Cantidad e ID del gyro detectado (MPU6500/MPU9250) |
| MSP2_RP2040_FILTER_STATUS | 0x300B | Extensión propia, 17 bytes; estado por eje del Dynamic Notch SDFT: activo, frecuencia candidata y frecuencia central en décimas de Hz |
| MSP2_RP2040_CONFIG_AUDIT | 0xF00E | Consulta privada de solo lectura, 110 bytes schema 1; snapshot consolidado de PID, rates, filtros, FF, I-term Relax, Anti-Gravity y flags de armado |
| MSP2_RP2040_SET_FILTER_CONFIG | 0x3016 | Setter privado schema 1, 13 bytes; LPF gyro1/gyro2, LPF D-term, Q y rango del Dynamic Notch; solo desarmado |
| MSP2_RP2040_PID_APPLY_DIAG | 0x3015 | Consulta privada de diagnóstico del flujo PID apply; etapa, request, estado de setter y readback |
| MSP2_RP2040_PID_STATUS | 0xF00C | Extensión privada, 44 bytes; Feedforward por eje, límite FF, estado/umbral I-term Relax y multiplicador I actual; Anti-Gravity habilitado, ganancia configurada y decaimiento |
| MSP2_RP2040_SET_MOTOR_DIRECTION | 0xF00D | Extensión privada heredada; reubicada para liberar el ID estándar `MSP2_GYRO_SENSOR_ACTIVE` |
| MSP2_COMMON_SERIAL_CONFIG | 0x1009 | API 1.49: lista VCP (ID 20) y UART0 (ID 50), con máscaras de función en cero; la asignación fija del receptor se expone mediante `get rx_uart` en CLI |
| MSP2_MOTOR_OUTPUT_REORDERING | 0x3001 | 5 bytes: cantidad 4 y orden directo de las cuatro salidas DShot (0,1,2,3) |
| MSP2_SEND_DSHOT_COMMAND | 0x3003 | Comando estándar usado por Motors para dirección Normal/Reversed; operación blocking coordinada con Core 0 |
| MSP2_CLI_COMMAND | 0x3012 | Extensión MSPv2 restringida para `get rx_uart`, `peripherals`, `sensor_hardware` y diagnóstico/programación DShot. No es el transporte CLI que usa Betaflight App para Ports |
| MSP2_GET_TEXT | 0x3006 | Consulta nombres fijos de piloto, craft y perfiles PID/rates; `SET_TEXT` no está implementado |
| BOXNAMES | 116 | Único modo anunciado: `ARM;` |
| BOXIDS | 119 | ID permanente Betaflight `0` (ARM) |
| SET_PID | 202 | P/I/D para Roll/Pitch/Yaw; 15 bytes estándar (LEVEL/MAG se conservan como shadow readback) o 9 bytes de diagnóstico; Core 0 aplica desarmado |
| EEPROM_WRITE | 250 | Solicita guardar la configuración runtime persistible en Flash; payload vacío y FC desarmado. La respuesta de guardado corresponde a la transacción de persistencia, no al ACK previo de cada setter. |
| SET_RC_TUNING | 204 | RC rate, expo y super-rate independiente por eje; Core 0 aplica desarmado |
| SET_PID_ADVANCED | 95 | FF por eje, modo I-term Relax y enable/boost Anti-Gravity; campos no soportados se rechazan |
| SET_MOTOR | 214 | Control MSP de prueba de motores, sujeto a estado/validaciones de seguridad |
| SET_PASSTHROUGH | 245 | Handoff a ESC 4-Way; desarmado y con condiciones de seguridad satisfechas |
| MSP2_RP2040_SET_PID_TUNING | 0x3013 | Setter privado schema v1, 16 bytes: máscara I-term Relax, umbral en 0.1 rad/s y FF gain/cap por eje |
| MSP2_RP2040_SET_ANTI_GRAVITY | 0x3014 | Setter privado schema v1, 8 bytes: enable, throttle delta, boost y decay |

## Transporte CLI de Betaflight App (Ports)

La App no envía `peripherals` como una trama MSP2 `0x3012`. Su
`MSP.send_cli_command()` usa un sobre CDC crudo independiente del framing MSP:

- Solicitud: `STX (0x02) + comando ASCII + LF (0x0A) + ETX (0x03)`.
- Respuesta: `STX (0x02) + texto ASCII con líneas LF + ETX (0x03)`.
- La App exige `FC_VERSION >= 4.5.4` antes de habilitar esta sesión CLI. Por eso
  `FC_VERSION` informa 4.5.4 como piso de compatibilidad de interfaz; no debe
  interpretarse como una declaración de que el RP2040 ejecuta Betaflight 4.5.4.

El transporte CDC implementado reconoce ese sobre sin pasarlo al parser MSP.
Los comandos soportados por esta ruta son `peripherals`, `get rx_uart`,
`set rx_uart = UART0` (idempotente) y `sensor_hardware`; no se anuncia una CLI
general. Cualquier intento de asignar `rx_uart` a otro puerto se rechaza porque
CRSF está cableado físicamente a UART0. `peripherals` informa VCP
con `msp_1*`, UART0 con `rx*` y gyro/ACC cuando existe un snapshot IMU válido.
No inventa GPS, barómetro, magnetómetro ni puertos no inicializados.

La consulta MSPv2 `0x3012` permanece separada para las herramientas que la
utilicen; su test host no sustituye la comprobación del sobre CDC que consume
la App.

Prueba de cable USB real (requiere `python -m pip install pyserial`):

```sh
python tools/msp_ports_probe.py
python tools/msp_ports_probe.py --port /dev/ttyACM0
```

El script comprueba API/variante/versión por MSPv1, CRC y estructura de
`MSP2_COMMON_SERIAL_CONFIG` por MSPv2, y luego envía `peripherals` y
`get rx_uart` mediante el framing STX/ETX de la App. Esta prueba requiere
la placa conectada y el firmware actualizado; una prueba host no simula el
transporte USB CDC ni puede sustituirla.

## Consultas evaluadas y no implementadas

- `MSP_ARMING_CONFIG(61)`: los campos Betaflight de auto-disarm, kill-switch y small-angle no corresponden al prearm actual. El firmware tiene motivos de inhibición propios (`NO_RC`, `IMU`, `CAL`, `DSHOT`, switch alto y throttle bajo), pero aún no los exporta como modelo MSP de configuración.
- `MSP_FAILSAFE_CONFIG(75)` y `MSP_RXFAIL_CONFIG(77)` siguen sin implementarse: el failsafe real es una pérdida de enlace detectada por `LINK_STATISTICS`/LQ o por timeout de tramas, que bloquea el armado y provoca desarme; no existe una tabla Betaflight editable de acciones, tiempos o valores failsafe por canal.
- `MSP_PID_CONTROLLER(59)`: no se anuncia como Betaflight. Betaflight 4.5.2 usa `PID_CONTROLLER_BETAFLIGHT = 1`, pero el lazo RP2040 es un controlador propio con derivada sobre medición, filtros PT2, anti-windup y feedforward propios. Responder 1 sería una identificación falsa; MSP no define un ID estándar para este controlador personalizado.
- `MSP_VOLTAGE_METER_CONFIG(56)`: no implementado. Los valores nominales R1/R2 y constantes del ADC no constituyen una calibración Betaflight validada (`vbatscale`, `vbatresdivval`, `vbatresdivmultiplier`). No convertir el divisor en parámetros MSP supuestos ni tocar la lectura existente.
- `MSP_CURRENT_METER_CONFIG(40)` anuncia cero sensores: el ADC de corriente está deshabilitado y no existe calibración de escala/offset.

## Escala PID legacy

Las ganancias internas son `float` y no tienen la misma escala que Betaflight. Se usa una conversión propia, no una equivalencia matemática con los PID nativos de Betaflight:

- P/I: MSP transmite unidades enteras directamente (0..255); internamente se cuantizan en pasos de 0.25 y la lectura MSP redondea al entero más cercano.
- D: MSP transmite milésimas (1 = 0.001); internamente se cuantiza en pasos de 0.001. El rango representable por el U8 legacy es 0..0.255.
- Los valores internos P/I superiores a 255 no se alteran, pero la lectura MSP satura a 255; no se pueden representar fielmente por este protocolo.
- `MSP_SET_PID` conserva el FF actual de cada eje; FF se modifica por `MSP_SET_PID_ADVANCED` o `0x3013`.

Los setters PID, Rates, FF, I-term Relax y Anti-Gravity actualizan primero el estado runtime de Core 0. En esta rama, esos campos forman parte de la configuración persistible: para conservarlos tras reinicio debe enviarse `MSP_EEPROM_WRITE` (`250`) con payload vacío y el FC desarmado. El ACK del setter no equivale al ACK del guardado; la confirmación de aplicación se obtiene mediante readback y la persistencia se trata como una transacción separada. `MSP_SET_PID_ADVANCED(95)` acepta el payload Betaflight de 61 bytes y traduce únicamente los campos que tienen equivalente en este controlador: FF por eje, modo/tipo I-term Relax y enable/boost Anti-Gravity. Mantiene el umbral I-term Relax, FF caps, throttle delta y decay actuales. Los campos avanzados sin equivalente se rechazan cuando no están en su valor neutro.

La extensión privada `MSP2_RP2040_SET_PID_TUNING(0x3013)` modifica FF gain/cap por eje e I-term Relax en RAM: payload de 16 bytes, schema 1; byte 0 schema, byte 1 máscara de ejes (bit 0 roll, 1 pitch, 2 yaw), bytes 2–3 umbral en 0.1 rad/s y tres registros de 4 bytes `[FF gain milli U16, FF cap U16]`. Rangos: FF gain 0..5.000, FF cap mayor que cero y hasta el límite de cada eje, máscara solo bits 0..2 y umbral 0.1..100.0 rad/s. `0x3014` modifica Anti-Gravity completo: payload de 8 bytes `[schema=1, enabled, throttle_delta U16, boost_milli U16, decay_ms U16]`. Ambos requieren snapshot válido, FC desarmado, longitud/schema/rangos válidos y mailbox disponible. Cada setter construye un bloque avanzado completo de 23 bytes, preservando los campos no modificados desde el snapshot. `MSP_SET_PID_ADVANCED` usa el mismo mailbox. Core 0 consume una única configuración completa y la aplica mediante el setter unificado. El mailbox permanece ocupado hasta que Core 1 recibe un snapshot que coincide con todos los campos aplicados, evitando que el siguiente setter parta de una lectura vieja. La respuesta ACK confirma aceptación y encolado, no que Core 0 ya lo aplicó. Estas extensiones privadas requieren una UI propia para su edición.

## Rates RC

`MSP_RC_TUNING(111)` devuelve el perfil legacy Betaflight 4.5.x (24 bytes API 1.47). `MSP_SET_RC_TUNING(204)` acepta 23 bytes legacy o 24 bytes API 1.47 únicamente con `throttle_HOVER=0`; consume RC rate, expo y super-rate por eje, e ignora curva/TPA que no existen en el modelo propio. El setter modifica el rate curve en Core 0 solo desarmado. La base de 200 deg/s (`RC_BASE_RATE_DPS`) sigue siendo un parámetro interno fijo. La validación también comprueba que la tasa máxima derivada por eje quede por debajo del 85% del fondo de escala del gyro. Los cambios se aplican primero en runtime y se incluyen en la configuración que guarda `MSP_EEPROM_WRITE` (`250`) cuando el FC está desarmado. La respuesta del setter confirma aceptación/encolado, no la escritura en Flash.

## Actitud e IMU

- El estimador complementario corre a 500 Hz, promediando cuatro ciclos del lazo de 2 kHz. Esto añade cálculo en Core 0, pero no trabajo USB.
- `MSP_ATTITUDE` usa los ángulos publicados por Core 0.
- `MSP_ATTITUDE_QUATERNION(167)` publica el cuaternión del estimador en Q15 desde el snapshot Core 0→Core 1.
- `MSP_RAW_IMU` usa los valores Q16.16 del último ciclo de control convertidos a 512 cuentas/g y grados/s. El magnetómetro se informa como cero porque no hay hardware magnético.
- `MSP_STATUS` anuncia ACC/GYRO según `imu_detected`, no según `imu_healthy`: el bit de sensor representa hardware detectado/registrado, mientras que el estado de salud y las inhibiciones se informan por separado. Así se evita que una falla transitoria o un estado de salud momentáneo haga que Configurator oculte la telemetría de sensores.
- API 1.49 agrega el KV al final de `MSP_MOTOR_CONFIG`, extiende `MSP_RAW_GPS` a 23 bytes (sin GPS, todos los campos en cero) y agrega `MSP_PITOT` (8 bytes en cero, sin pitot).
- `MSP_STATUS`/`MSP_STATUS_EX`: ACC bit 0 y GYRO bit 5 solo cuando la IMU está operativa; el único flag de modo es ARM, anunciado mediante BOXNAMES/BOXIDS y MODE_RANGES. Carga y temperatura no medidas se informan en cero. Los motivos de inhibición de armado se exportan como se describe abajo. STATUS_EX anuncia un perfil PID y uno de rates.
- La conexión RC exige tramas de canales recientes (200 ms), estadísticas de enlace recientes (300 ms) y uplink LQ mayor que cero. El receptor ESP32 envía `LINK_STATISTICS` cada 100 ms; al perder ESP-NOW pone LQ a cero aunque siga enviando canales CRSF de failsafe.
- La detección de pérdida ESP-NOW no es instantánea: el receptor original conserva `linkUp` durante `LINK_TIMEOUT_MS = 500 ms` desde el último paquete válido. Luego envía LQ=0 en la siguiente trama de estadísticas (periodo de 100 ms). Sin modificar el `.ino` del receptor, el RP2040 puede tardar aproximadamente 500–600 ms desde el último paquete ESP-NOW en activar `RX_FAILSAFE` y desarmar. Además, el receptor calcula uplink LQ en ventanas de 1 s, por lo que tras el arranque o una reconexión puede tardar hasta el siguiente cierre de ventana en volver a permitir el armado.

## Motivos de inhibición de armado

`MSP_STATUS` y `MSP_STATUS_EX` anuncian `ARMING_DISABLE_FLAGS_COUNT = 30` (Betaflight API 1.47) y una máscara U32 con los motivos que el firmware realmente evalúa. Core 0 calcula `prearm_flags()` (`src/diag/prearm.h`, mismas condiciones que `prearm_check()`, pero todas a la vez) y las publica en el snapshot; Core 1 solo las traduce. Es cero si y solo si el armado no está bloqueado, y siempre cero estando armado o antes del primer snapshot.

| Motivo del firmware | Bit Betaflight |
|---|---|
| IMU sin datos (`PREARM_IMU`) | `NO_GYRO` (0) |
| Sin enlace CRSF (`PREARM_NO_RC`) | `RX_FAILSAFE` (2) |
| Gas no está abajo con el switch alto (`PREARM_THROTTLE`) | `THROTTLE` (7) |
| Calibración de sensores rechazada (`PREARM_CAL`) | `CALIBRATING` (12) |
| ESC sin respuesta DShot bidireccional (`motor_check_silent`) | `DSHOT_TELEM` (20) |
| `dshot_init()` falló (`PREARM_DSHOT`) | `MOTOR_PROTOCOL` (24) |
| Switch alto sin haberlo visto bajo (`PREARM_SWITCH_HIGH`) | `ARM_SWITCH` (29) |

No se informan `FAILSAFE`, `ANGLE`, `LOAD`, `RUNAWAY_TAKEOFF`, `CLI`, etc.: el firmware no evalúa esas condiciones. Un fallo de arranque de motor tras armar (`motor_failed`) desarma pero no es una inhibición previa y no se exporta.

## Limitaciones

- `MSP_FC_VARIANT` devuelve `BTFL` porque la webapp oficial bloquea la interfaz completa para cualquier otro identificador y deriva a CLI. Es una declaración de compatibilidad de interfaz/MSP, no equivale a ejecutar Betaflight ni garantiza que todas sus páginas u operaciones estén implementadas. El identificador de placa en `MSP_BOARD_INFO` permanece `RPFC` y el nombre de placa sigue siendo `RP2040-FC`.
- No están implementados calibración/configuración de sensores, OSD, Blackbox, GPS operativo en el ciclo principal ni modos Betaflight completos. La persistencia de configuración se realiza mediante `MSP_EEPROM_WRITE(250)` y está descrita en `FLASH_CONFIG_PERSISTENCE.md`; su cobertura host está documentada, mientras que la validación física integral sigue siendo parcial.
- `MSP_FILTER_CONFIG` (92) es solo lectura: informa los cortes y tipos de la cadena real del gyro/D-term, el rango/Q/cantidad configurados para Dynamic Notch y los parámetros del filtro RPM. La implementación SDFT es propia, no el algoritmo de Dynamic Notch de Betaflight; las frecuencias candidatas/centrales y el estado activo por eje se consultan con MSP2 `0x300B`. Los campos de yaw LPF, notches estáticos no configurados y LPF dinámicos se informan en cero. `MSP_SET_FILTER_CONFIG(93)` sí está implementado: acepta el payload Betaflight de 49 bytes, solo desarmado, y aplica únicamente los campos con equivalencia real en el firmware; los campos no soportados deben conservar su readback actual. La extensión privada `MSP2_RP2040_SET_FILTER_CONFIG(0x3016)` acepta schema 1 de 13 bytes para escribir LPF1/LPF2 gyro, LPF D-term, Q y rango SDFT. Ambos caminos usan validación/mailbox hacia Core 0; un ACK no equivale a persistencia.
- `MSP_MOTOR` refleja los últimos valores de throttle solicitados a DShot por Core 0; el valor 0 representa motor detenido y los valores activos se convierten desde el rango DShot de throttle 48–2047 a la escala externa MSP 1000–2000. No es una medición física de RPM ni confirma que el ESC haya ejecutado la orden.
- `MSP_MOTOR_TELEMETRY` (139) publica el último RPM mecánico válido decodificado por DShot bidireccional mediante el snapshot Core 0→Core 1. Temperatura, voltaje, corriente y consumo ESC no están disponibles. `invalidPct=10000` indica que no se implementan estadísticas de validez, siguiendo el valor por defecto de Betaflight cuando estas estadísticas no están compiladas; no debe interpretarse como una medición estadística real de pérdida. La trama de consulta fue verificada por USB: cuatro entradas, RPM cero en reposo y campos ESC extendidos en cero.
- `MSP_FILTER_CONFIG` (92) informa la cadena real. El campo `gyro_hardware_lpf=3` corresponde al modo experimental de Betaflight, que en MPU6500 aplica `DLPF_CFG=7` (bypass); no confundirlo con LPF normal de 256 Hz.
- `MSP_PID_ADVANCED(94, 61 bytes)` expone Feedforward por eje en F (offsets 32/34/36), I-term Relax en offsets 27/28 (modo RP/RPY y tipo SETPOINT) y Anti-Gravity en offset 21. `MSP_SET_PID_ADVANCED(95)` está implementado para esos campos: traduce FF gain, modo I-term Relax y enable/boost Anti-Gravity, conservando los parámetros propios que no están representados por el payload estándar. El umbral I-term Relax propio está expresado en rad/s y no se convierte al campo `iterm_relax_cutoff` de Betaflight (Hz), que permanece en cero. `0x3013` y `0x3014` ofrecen setters privados para configurar el umbral/máscara I-term Relax, FF caps y la configuración completa Anti-Gravity. Los setters estándar y privados actualizan el mismo estado runtime avanzado y publican un único bloque completo de configuración. Core 0 lo consume y aplica una sola vez mediante una validación unificada. `MSP_ADVANCED_CONFIG` (90, 20 bytes), `MSP_MOTOR_CONFIG` (131, 12 bytes; incluye KV API 1.49, informado como cero al ser desconocido) y `MSP_SIMPLIFIED_TUNING` (140, 53 bytes) continúan en solo lectura; los sliders simplificados se anuncian desactivados y sus cortes reflejan los filtros reales. En `MOTOR_CONFIG`, minthrottle/maxthrottle/mincommand son valores PWM legacy de compatibilidad (1000/2000/1000), no los límites DShot; el protocolo DShot300, cuatro motores, 14 polos y telemetría bidireccional sí reflejan la configuración real. Sus setters siguen sin implementarse y deben devolver error.
- La escritura PID es una conversión de compatibilidad legacy, no los mismos coeficientes ni el mismo comportamiento que Betaflight.
- El menú interactivo `gyro_debug` no está conectado al firmware principal.
- Solo hay un CDC, dedicado a MSP; no mezclar logs con este canal. `MSP2_COMMON_SERIAL_CONFIG` informa VCP (ID 20) y UART0 (ID 0), con máscaras de función en cero como exige el modelo API 1.49. El CLI mínimo implementa `get rx_uart` y devuelve `rx_uart = UART0`, para que la pestaña Ports de Betaflight App 2026.12 pueda identificar la asignación fija del receptor. No existe todavía selección dinámica ni `set rx_uart`; UART1/GPS no se inicializa en `main.c`. Los índices de baudrate no codifican los 420000 baud de CRSF.
- Los VID/PID actuales son de desarrollo y deben sustituirse por identificadores legítimos antes de distribuir hardware.

## Pruebas de PC

`tools/host_test/msp_host_test.c` compila el parser y los handlers reales de `msp_usb.c` con stubs de TinyUSB y comprueba tramas byte a byte (parser, CRC v1/v2, resincronización, `ATTITUDE_QUATERNION(167)`, `SENSOR_CONFIG(96)` de 6 bytes, `SENSOR_CONFIG_ACTIVE(0x300A)` de 7 bytes, `STATUS`/`STATUS_EX`, `RX_CONFIG`, `BATTERY_CONFIG`, `CURRENT_METER_CONFIG`, `RSSI_CONFIG`, `MODE_RANGES`, `ANALOG`/RSSI, `RC_TUNING` y su setter `204`, `SET_PID(202)`, `SET_PID_ADVANCED(95)`, lecturas `PID_ADVANCED`, `FILTER_CONFIG`, `FEATURE_CONFIG`, `ADVANCED_CONFIG`, `MOTOR_CONFIG` API 1.49, `RAW_GPS`, `PITOT`, `SIMPLIFIED_TUNING` y extensiones MSP2 `0x300B`/`0xF00C`/`0x3013`/`0x3014`; también comprueba los límites y la composición de un único mailbox avanzado de 23 bytes para FF/I-term Relax/Anti-Gravity, además de `prearm_flags()` frente a `prearm_check()`):

```
gcc -std=c11 -Wall -Wextra -I. -Isrc -Itools/host_test/stubs \
    tools/host_test/msp_host_test.c src/msp/msp_protocol.c -o msp_host_test && ./msp_host_test
```

No sustituye las pruebas de banco: no hay USB, tiempos ni Core 0 reales.

## Registro de validaciones USB realizadas

Las siguientes consultas se ejecutaron físicamente contra la placa por USB y sus respuestas fueron revisadas. Se consideran **validadas a nivel de trama/respuesta**; esto no equivale a validar toda la función física que los datos representan.

| Comando | Código | Resultado comprobado | Alcance / observación |
|---|---:|---|---|
| RC_TUNING | 111 | Respuesta de 24 bytes y checksum correcto | Tasas legacy leídas correctamente |
| MOTOR | 104 | Respuesta de 16 bytes y checksum correcto | Validado únicamente en reposo; no es una prueba de ESC/DShot |
| FILTER_CONFIG | 92 | Respuesta USB recibida y estructura revisada | Solo lectura |
| SENSOR_ALIGNMENT | 126 | Respuesta USB recibida y estructura revisada | Alineación reportada por firmware |
| COMMON_SERIAL_CONFIG | 0x1009 | Respuesta API 1.49: dos puertos y máscaras U32 cero | VCP ID 20 y UART0 ID 0 |
| BATTERY_CONFIG | 32 | 13 bytes, campos y checksum correctos | Límites 3,4–4,2 V/celda; ADC; corriente NONE |
| CURRENT_METER_CONFIG | 40 | 1 byte, valor cero y checksum correcto | Cero sensores de corriente |
| ANALOG | 110 | 9 bytes y checksum correctos | Lectura de tensión coherente entre los dos campos de tensión |
| VOLTAGE_METERS | 128 | 2 bytes y checksum correctos | Medidor ID 10 |
| CURRENT_METERS | 129 | 5 bytes y checksum correctos | Medidor ID 10; consumo y corriente en cero |

### Tramas USB registradas

Las siguientes son las respuestas exactas recibidas y decodificadas:

- `MSP_RC_TUNING(111)`: `24 4D 3E 17 6F 64 14 46 46 46 00 00 00 00 00 14 64 64 14 00 64 00 00 00 00 00 00 00 2A`.
- `MSP_MOTOR(104)`, en reposo: `24 4D 3E 10 68 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 78`.
- `MSP_BATTERY_CONFIG(32)`: `24 4D 3E 0D 20 22 2A 00 00 00 01 00 48 0D 68 10 00 00 19`. Payload de 13 bytes; checksum `19`.
- `MSP_CURRENT_METER_CONFIG(40)`: `24 4D 3E 01 28 00 29`. Payload `00`; checksum `29`.
- `MSP_ANALOG(110)`: `24 4D 3E 09 6E BC 00 00 00 00 00 00 58 07 84`. Tensión reportada: 18,8 V en ambos campos.
- `MSP_VOLTAGE_METERS(128)`: `24 4D 3E 02 80 0A BC 34`. Medidor 10, 18,8 V.
- `MSP_CURRENT_METERS(129)`: `24 4D 3E 05 81 0A 00 00 00 00 8E`. Medidor 10, consumo y corriente en cero.

Los checksums de las tramas anteriores coinciden con el cálculo MSP v1. En `ANALOG`, la tensión de 18,8 V también coincide con `VOLTAGE_METERS`; esta validación confirma la codificación y consistencia de MSP, no la exactitud metrológica del ADC.

## Resultado de la primera tanda de consultas agrupadas

Se enviaron 20 consultas MSPv1, tres consultas MSPv2 sin payload y cuatro variantes de `GET_TEXT`. Se recibieron **21 de 27 respuestas**. Todas las respuestas recibidas tienen longitud/framing y checksum o CRC correctos; no se detectaron tramas corruptas.

### MSPv1 recibidos y validados

| Comando | ID | Resultado |
|---|---:|---|
| API_VERSION | 1 | 3 bytes: API 1.49 |
| FC_VARIANT | 2 | 4 bytes: `BTFL` (identificador de compatibilidad de la webapp) |
| FC_VERSION | 3 | 3 bytes: versión 0.1.0 |
| BOARD_INFO | 4 | 74 bytes; identidad de placa RPFC/RP2040-FC, firma vacía, MCU type 254, sample rate 8000, problemas 0, un dispositivo SPI y cero I2C |
| BUILD_INFO | 5 | 26 bytes; fecha/hora de compilación y revisión `local00` |
| NAME | 10 | 9 bytes: `RP2040-FC` |
| MODE_RANGES | 34 | 4 bytes: ARM en AUX1, pasos 36–48 (1800–2100 us) |
| FEATURE_CONFIG | 36 | 4 bytes; bits 22 (AIRMODE) y 28 (ANTI_GRAVITY) según `config.h` |
| MIXER_CONFIG | 42 | 2 bytes: Quad-X (3), yaw no invertido |
| RX_CONFIG | 44 | 39 bytes; CRSF, maxcheck 1900, midrc 1500, mincheck 1001, rango 1000–2000 us |
| RSSI_CONFIG | 50 | 1 byte en cero; sin canal AUX de RSSI |
| RX_MAP | 64 | 8 bytes: mapeo directo 0,1,2,3,4,5,6,7 |
| LOOP_TIME | 73 | 2 bytes `F4 01` = 500 us |
| BOXIDS | 119 | 1 byte: ID ARM = 0 |

### Cierre de las seis respuestas inicialmente pendientes

Se repitieron las seis consultas en una tanda separada. Esta vez se recibieron las seis respuestas; todas tienen framing MSPv1, longitud declarada y XOR correctos. Los payloads coinciden byte por byte con los handlers de `src/msp/msp_usb.c`.

| Comando | Respuesta recibida | Decodificación |
|---|---|---|
| BLACKBOX_CONFIG (80) | `24 4D 3E 0B 50 00 00 00 00 00 00 00 00 00 00 00 5B` | 11 bytes cero; Blackbox no configurado/no soportado. XOR `5B`. |
| SENSOR_CONFIG (96) | `24 4D 3E 04 60 00 00 00 00 64` | 4 selectores genéricos en cero. XOR `64`. |
| BOXNAMES (116) | `24 4D 3E 04 74 41 52 4D 3B 15` | ASCII `ARM;`; único modo anunciado. XOR `15`. |
| PIDNAMES (117) | `24 4D 3E 19 75 52 4F 4C 4C 3B 50 49 54 43 48 3B 59 41 57 3B 4C 45 56 45 4C 3B 4D 41 47 3B 5E` | ASCII `ROLL;PITCH;YAW;LEVEL;MAG;`. XOR `5E`. |
| RC_DEADBAND (125) | `24 4D 3E 05 7D 00 00 00 00 00 78` | 5 bytes cero; sin deadband configurado. XOR `78`. |
| ACC_TRIM (240) | `24 4D 3E 04 F0 00 00 00 00 F4` | 4 bytes cero; trims pitch/roll neutros. XOR `F4`. |

Con esta repetición quedan recibidas y validadas las 27 respuestas de la primera tanda agrupada: 20 consultas MSPv1 y 7 consultas MSPv2/GET_TEXT en total. La primera captura había entregado 21/27; la repetición cerró las seis MSPv1 que faltaban. Esto valida trama y correspondencia del payload con el handler, no la funcionalidad física de subsistemas que no están implementados (por ejemplo Blackbox o trim editable).

### MSPv2 recibidos y validados

- `COMMON_SERIAL_CONFIG(0x1009)`: payload de 21 bytes API 1.49; dos puertos, VCP ID 20 y UART0 ID 0, ambos con máscara de función U32 en cero.
- `SENSOR_CONFIG_ACTIVE(0x300A)`: payload `07 08 FF FF FF`; gyro MPU6500, ACC MPU6500, BARO/MAG/RANGEFINDER no disponibles.
- `MOTOR_OUTPUT_REORDERING(0x3001)`: payload `04 00 01 02 03`; cuatro salidas, orden directo 0,1,2,3.

### MSPv2 GET_TEXT recibidos y validados

- Selección 1 (pilot): payload `01 00`; nombre vacío.
- Selección 2 (craft): payload `02 09 52 50 32 30 34 30 2D 46 43`; `RP2040-FC`.
- Selección 3 (PID profile): payload `03 07 44 65 66 61 75 6C 74`; `Default`.
- Selección 4 (rate profile): payload `04 07 44 65 66 61 75 6C 74`; `Default`.

### Respuestas exactas capturadas

Las siguientes tramas se conservaron tal como fueron recibidas. Cada respuesta MSPv1 tiene XOR correcto y cada respuesta MSPv2 tiene CRC8 DVB-S2 correcto.

```
24 4D 3E 03 01 00 01 2E 2D
24 4D 3E 04 02 52 50 46 43 01
24 4D 3E 03 03 00 01 00 01
24 4D 3E 4A 04 52 50 46 43 00 00 00 01 09 52 50 32 30 34 30 2D 46 43 09 52 50 32 30 34 30 20 46 43 03 44 49 59 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 FE 00 40 1F 00 00 00 00 01 00 B2
24 4D 3E 1A 05 44 65 63 20 31 31 20 32 30 32 36 32 33 3A 32 35 3A 34 39 6C 6F 63 61 6C 30 30 3D
24 4D 3E 09 0A 52 50 32 30 34 30 2D 46 43 2F
24 4D 3E 04 22 00 00 24 30 32
24 4D 3E 04 24 00 00 00 00 20
24 4D 3E 02 2A 03 00 2B
24 4D 3E 26 2C 09 6C 07 DC 05 E9 03 00 E8 03 D0 07 00 00 E8 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 8C
24 4D 3E 01 32 00 33
24 4D 3E 08 40 00 01 02 03 04 05 06 07 48
24 4D 3E 02 49 F4 01 BE
24 4D 3E 01 77 00 76

24 58 3E 00 09 10 14 00 02 14 01 00 00 00 00 00 00 00 00 40 00 00 00 00 00 00 00 00 99
24 58 3E 00 0A 30 05 00 07 08 FF FF FF 03
24 58 3E 00 01 30 05 00 04 00 01 02 03 93

24 58 3E 00 06 30 02 00 01 00 8B
24 58 3E 00 06 30 0B 00 02 09 52 50 32 30 34 30 2D 46 43 B0
24 58 3E 00 06 30 09 00 03 07 44 65 66 61 75 6C 74 29
24 58 3E 00 06 30 09 00 04 07 44 65 66 61 75 6C 74 AC
```

## Resultado de la tanda B — estado y telemetría

Se enviaron las 11 consultas únicas previstas. En la captura inicial, `VOLTAGE_METERS(128)` apareció dos veces y faltó `CURRENT_METERS(129)`; en la captura complementaria se recibió `CURRENT_METERS(129)` y se repitió `FILTER_CONFIG(92)`. Por tanto, quedaron cubiertos los 11 comandos distintos.

**Resultado: 10 respuestas validadas a nivel de trama y payload; 1 respuesta incompleta (RC).** No se declara fallo del handler para RC porque la captura está truncada.

| Comando | Trama recibida | Resultado |
|---|---|---|
| STATUS (101) | `24 4D 3E 18 65 F4 01 00 00 21 00 00 00 00 00 00 00 00 00 00 00 1A 04 00 00 00 00 00 00 B7` | 24 bytes; ciclo 500 us, sensores `0x0021`, flags de armado 0, 26 bits de inhibición y máscara `0x00000004` (captura histórica API 1.46). XOR correcto. |
| STATUS_EX (150) | `24 4D 3E 18 96 F4 01 00 00 21 00 00 00 00 00 00 00 00 01 00 00 1A 04 00 00 00 00 00 00 45` | 24 bytes; coherente con STATUS; un perfil PID y perfil rates 0. XOR correcto. |
| RAW_IMU (102) | `24 4D 3E 12 66 FD FF 06 00 FC FD 00 00 00 00 00 00 00 00 00 00 00 00 71` | 18 bytes; ACC `(-3, 6, -516)`, gyro y magnetómetro en cero. XOR correcto. |
| RC (105) | `24 4D 3E 20 69 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 49` | **Incompleta**: longitud declara 32 bytes, pero solo hay 30 bytes de payload (15 canales); tamaño total 36 en vez de 38. XOR calculado sobre lo capturado `A2`, recibido `49`. Repetir consulta; no clasificar como fallo de firmware. |
| ATTITUDE (108) | `24 4D 3E 06 6C 00 07 06 00 4B 01 21` | 6 bytes; roll 1792 decigrados (179,2°), pitch 6 decigrados (0,6°), yaw 331°. XOR correcto. |
| PID (112) | `24 4D 3E 0F 70 94 AA 14 94 AA 14 B8 88 00 00 00 00 00 00 00 4F` | 15 bytes; cinco tripletas PID. XOR correcto. |
| VOLTAGE_METERS (128) | `24 4D 3E 02 80 0A BC 34` | 2 bytes; medidor 10, 18,8 V. XOR correcto. |
| CURRENT_METERS (129) | `24 4D 3E 05 81 0A 00 00 00 00 8E` | 5 bytes; medidor 10, consumo y corriente cero. XOR correcto. |
| ANALOG (110) | `24 4D 3E 09 6E BC 00 00 00 00 00 00 58 07 84` | 9 bytes; tensión 18,8 V, consumo/RSSI/corriente cero y tensión centivoltios 1880. XOR correcto. |
| FILTER_CONFIG (92) | `24 4D 3E 31 5C 64 64 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 02 03 00 64 00 DC 00 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 03 50 00 00 00 00 86` | 49 bytes; estructura y campos coinciden con el handler de esta rama. XOR correcto. |
| SENSOR_ALIGNMENT (126) | `24 4D 3E 07 7E 08 08 00 01 00 08 00 70` | 7 bytes: `08 08 00 01 00 08 00`. XOR correcto. |

### Coherencia cruzada y alcance

- STATUS y STATUS_EX comparten ciclo de 500 us, sensores `0x0021`, flags de armado cero y máscara de inhibición `0x00000004` (bit RX_FAILSAFE). STATUS_EX informa un perfil PID; STATUS conserva el campo de gyro cycle time no medido. Se registra lo que MSP exporta, sin validar el receptor ni su lógica.
- ANALOG y VOLTAGE_METERS informan 18,8 V. CURRENT_METERS y los campos de corriente/consumo de ANALOG son cero, coherente con el medidor de corriente deshabilitado.
- RAW_IMU y ATTITUDE son respuestas estructuralmente válidas; sus valores no se usan aquí para certificar la calibración física, orientación o precisión del estimador.
- La consulta RC queda pendiente de repetición por truncamiento de la captura.

La tanda valida framing, longitudes, XOR y correspondencia de los payloads con el firmware para las diez respuestas completas. No valida metrología, recepción RC, DShot, ESC ni dinámica de vuelo.

## ESC 4-Way passthrough

La integración añade `MSP_SET_PASSTHROUGH(245)` para ESC 4-Way:

- Formato legacy aceptado: payload vacío.
- Formato Betaflight actual aceptado: dos bytes `[0xFF, argumento]`, donde `0xFF` selecciona ESC 4-Way.
- La respuesta MSP contiene un byte con el número de canales (4). Solo después de liberar DShot desde Core 0, Core 1 entrega el CDC a la máquina de estados 4-Way.
- El protocolo 4-Way usa la misma instancia TinyUSB/CDC; no se crea otro stack USB ni se cambia el descriptor USB.
- Core 0 valida desarmado y, si el receptor está conectado, switch ARM abajo y throttle bajo. Luego envía un burst MOTOR_STOP, deshabilita DShot y libera las GPIO de motor. Core 1 ejecuta el protocolo 4-Way por UART semidúplex software a 19200 baudios.
- Al recibir EXIT o detectar desconexión USB, Core 1 solicita el retorno. Core 0 vuelve a inicializar DShot; la salida de vuelo permanece inhibida durante la secuencia de arranque de ESC.

El módulo de protocolo está orientado a ESC BLHeli_S / Bluejay con bootloader SiLabs EFM8. No admite AM32 ni BLHeli_32. Los GPIO de motor quedan compartidos en exclusión mutua entre DShot PIO y 4-Way SIO.

**Validación pendiente:** esta integración todavía no está compilada ni probada en hardware. El código donante declara pruebas de protocolo en PC con ESC simulado, no una prueba física en RP2040. Antes de flashear, compilar y revisar el handoff PIO/SIO; después probar primero lectura/detección de ESC, y solo luego borrado/escritura con hélices retiradas. Mantener el USB conectado al RP2040 y alimentar el ESC desde su batería; nunca llevar VBAT a un GPIO. El módulo está bajo GPL-3.0-or-later (ver `LICENSE-GPL-3.0`).

## Pruebas de banco pendientes

La próxima ronda se hará por tandas, no mediante consultas sueltas. Se mantiene el alcance en MSP/Configurator: no se incluyen pruebas de vuelo, receptor/RX, DShot ni ESC.

### Tanda A — identificación y configuración general

Consultar en una misma sesión, con payload vacío cuando corresponda:

- V1: `API_VERSION(1)`, `FC_VARIANT(2)`, `FC_VERSION(3)`, `BOARD_INFO(4)`, `BUILD_INFO(5)`, `NAME(10)`.
- V1: `MODE_RANGES(34)`, `FEATURE_CONFIG(36)`, `MIXER_CONFIG(42)`, `RX_CONFIG(44)`, `RSSI_CONFIG(50)`, `RX_MAP(64)`.
- V1: `LOOP_TIME(73)`, `BLACKBOX_CONFIG(80)`, `SENSOR_CONFIG(96)`, `BOXNAMES(116)`, `PIDNAMES(117)`, `BOXIDS(119)`.
- V1: `RC_DEADBAND(125)`, `ACC_TRIM(240)`.
- V2: `COMMON_SERIAL_CONFIG(0x1009)`, `SENSOR_CONFIG_ACTIVE(0x300A)`, `MOTOR_OUTPUT_REORDERING(0x3001)`, `GET_TEXT(0x3006)`.

`COMMON_SERIAL_CONFIG(0x1009)` ya tiene validación USB registrada; repetirlo en esta tanda sirve como comprobación cruzada de regresión. Para MSPv2 se deben generar requests con el framing y CRC8 DVB-S2 correctos; no reutilizar el framing MSPv1.

### Tanda B — telemetría y estado que consume el Configurator

Consultar en una misma sesión:

- `STATUS(101)`, `STATUS_EX(150)`, `RAW_IMU(102)`, `RC(105)`, `ATTITUDE(108)`.
- `PID(112)`, `VOLTAGE_METERS(128)`, `CURRENT_METERS(129)`, `ANALOG(110)`.
- `FILTER_CONFIG(92)`, `SENSOR_ALIGNMENT(126)`, `MOTOR_TELEMETRY(139)`.

Las respuestas de `ANALOG(110)`, `VOLTAGE_METERS(128)`, `CURRENT_METERS(129)`, `FILTER_CONFIG(92)` y `SENSOR_ALIGNMENT(126)` ya tienen validación USB registrada. En esta tanda se repetirán solo para verificar coherencia entre páginas y ausencia de regresiones; no se considerarán nuevas pruebas de DShot/ESC. `MOTOR_TELEMETRY(139)` se limitará a verificar estructura y valores de reposo, sin hacer girar motores.

### Cómo entregar y evaluar la tanda

1. Enviar todas las consultas indicadas en la tanda elegida y copiar las respuestas hexadecimales en el mismo orden.
2. Separar cada respuesta con una línea o etiqueta con el comando consultado. No omitir bytes iniciales/finales.
3. La evaluación se hará sobre el conjunto: framing, longitud, command ID, payload, endianess, checksum/CRC y coherencia entre comandos que exponen el mismo dato.
4. Cada resultado se clasificará como **validado**, **fallido** o **no concluyente**. Una respuesta bien formada no demuestra por sí sola que el sensor o subsistema físico mida correctamente.
5. No se declarará una tanda completa hasta revisar todas las respuestas recibidas; los comandos sin respuesta se anotarán como pendientes, no como aprobados.

## Pruebas de PC

`tools/host_test/msp_host_test.c` compila el parser y los handlers reales de `msp_usb.c` con stubs de TinyUSB y comprueba las consultas y setters PID/Rates/advanced tuning, los límites de FF/I-term Relax/Anti-Gravity, la composición del mailbox avanzado único de 23 bytes, CRC/resincronización y los estados de prearm.

```
gcc -std=c11 -Wall -Wextra -I. -Isrc -Itools/host_test/stubs \\
    tools/host_test/msp_host_test.c src/msp/msp_protocol.c -o msp_host_test && ./msp_host_test
```

No sustituye las pruebas de banco: no hay USB, tiempos ni Core 0 reales.

Las pruebas host están ampliadas para validar longitudes, campos clave, payloads inválidos, framing y XOR de las cuatro consultas nuevas. No se ha ejecutado una compilación local de esta revisión en este entorno; la integración requiere compilar y ejecutar el test host antes de cargar el firmware en la placa.


## Auditoría de configuración runtime en RAM

Se agregó MSP2_RP2040_CONFIG_AUDIT(0xF00E), consulta privada MSPv2 de solo lectura y 110 bytes (schema 1). Devuelve una fotografía consolidada del último snapshot publicado por Core 0:
- PID legacy P/I/D de roll/pitch/yaw en la escala cuantizada que realmente expone MSP.
- Feedforward por eje (ganancia en milésimas y cap), máscara/umbral de I-term Relax y configuración Anti-Gravity.
- Base rate, RC rate, expo y super-rate por eje.
- Los mismos 49 bytes de MSP_FILTER_CONFIG(92) y los 17 bytes de estado dinámico de MSP2_RP2040_FILTER_STATUS(0x300B).

Flags: bit 0 indica snapshot válido; bit 1 indica armado. La consulta no modifica parámetros ni lee directamente variables de control desde Core 1: utiliza exclusivamente el snapshot Core0→Core1. Los filtros reflejan la configuración actualmente compilada/configurada que publica MSP_FILTER_CONFIG; el estado SDFT refleja actividad/frecuencias observadas, no garantiza que cada notch esté activo en reposo.

Herramienta host: tools/msp_config_audit.py (requiere python -m pip install pyserial). Por defecto enumera puertos serie y detecta el FC probando CONFIG_AUDIT(0xF00E); no depende de COM fijo ni solo de VID/PID. Si más de un puerto responde, exige selección manual. --list-ports muestra los puertos disponibles. Captura antes/después, permite transmitir payloads setter arbitrarios en hexadecimal (--set-v1 CMD:HEX, --set-v2 CMD:HEX) y contrasta el comando consolidado con MSP_PID(112), MSP_RC_TUNING(111), MSP_FILTER_CONFIG(92), 0xF00C y 0x300B. Un ACK se informa explícitamente como aceptación por Core 1, no como confirmación de aplicación; la verificación se realiza mediante readback posterior del snapshot.

Ejemplos:
    python tools/msp_config_audit.py
    python tools/msp_config_audit.py --list-ports
    python tools/msp_config_audit.py --port COM6  # selección manual opcional
    python tools/msp_config_audit.py --set-v1 202:PAYLOAD_HEX
    python tools/msp_config_audit.py --set-v2 0x3013:PAYLOAD_HEX

La prueba host test_msp2_runtime_config_audit() valida schema, longitud, flags, campos PID/FF/rates/filtros y estado SDFT. La integración todavía requiere compilar el firmware y ejecutar la prueba host en el entorno Pico SDK/GCC del proyecto, y luego comprobarla por USB en la placa.


## API 1.49 — Sensors y Board Alignment

La respuesta `MSP_SENSOR_CONFIG(96)` usa el orden de Betaflight API 1.49:
`ACC, BARO, MAG, RANGEFINDER, OPTICALFLOW, PITOT`. Los IDs reportados son
`ACC_MPU6500=4`, `BARO_NONE=1`, `MAG_NONE=1`,
`RANGEFINDER_NONE=0`, `OPTICALFLOW_NONE=0` y `PITOT_NONE=1`.
No se usa `DEFAULT=0` para representar hardware ausente.

`MSP2_SENSOR_CONFIG_ACTIVE(0x300A)` mantiene siete bytes en orden
`GYRO, ACC, BARO, MAG, RANGEFINDER, OPTICALFLOW, PITOT`; los sensores
ausentes se representan con `0xFF`. `MSP2_GYRO_SENSOR_ACTIVE(0x300D)`
informa cantidad de gyros seguida por sus IDs.

Se implementan `MSP_BOARD_ALIGNMENT_CONFIG(38)` y
`MSP_SET_BOARD_ALIGNMENT_CONFIG(39)` con tres enteros signed de 16 bits
little-endian (roll, pitch, yaw). Los setters se rechazan si la última
fotografía MSP indica armado, si el payload no mide seis bytes, si los
ángulos salen de -180..360 grados o si el mailbox ya está ocupado.

El setter se transporta mediante un mailbox Core1→Core0. El ACK MSP indica
que la solicitud quedó encolada, no que ya fue aplicada. Core 1 conserva el
último readback confirmado; Core 0 toma el mailbox, aplica la matriz mediante
`attitude_set_board_alignment()` y comunica explícitamente el resultado.
Solo si la aplicación tiene éxito se actualiza el readback de MSP. Si Core 0
rechaza la operación (por ejemplo, porque el FC pasó a armado entre la
validación y el consumo), se conserva el último valor confirmado y se libera
el mailbox. La matriz Q16.16 se precomputa al cambiar la configuración; el
cálculo trigonométrico no ocurre dentro del lazo PID. La rotación se aplica
a las muestras de gyro usadas por el control y a gyro/acelerómetro usados
por el estimador. La función de rotación se ubica en SRAM.

**Persistencia:** los tres ángulos son volátiles en esta implementación.
No se agregaron a la configuración Flash; se perderán al reiniciar. Esto
mantiene separado el trabajo de Sensors de la siguiente etapa de persistencia.

La prueba host `test_sensor_config_and_board_alignment()` comprueba los
seis bytes de hardware, la lectura inicial, el readback diferido hasta la
confirmación de Core 0, el mantenimiento del valor anterior ante un fallo de
aplicación, el consumo único del mailbox y el rechazo de escritura mientras
está armado.
