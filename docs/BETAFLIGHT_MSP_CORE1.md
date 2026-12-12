# MSP / USB en RP2040

## Arquitectura

- Core 0 conserva IMU/DRDY, SPI/DMA, filtros, PID, mixer, DShot, failsafe, calibración y generación de snapshots.
- Core 1 es propietario de TinyUSB y ejecuta `tusb_init()`, `tud_task()`, parser MSP y TX/RX CDC.
- Core 0 publica snapshots mediante una cola SPSC acotada; si está llena descarta la muestra nueva y nunca espera al USB.
- Core 1 no lee estructuras internas mutables del control, MPU, RC ni batería.
- No se usa `stdio_init_all()` ni `printf` USB en el camino de vuelo.

## Comandos implementados

| Comando | Código | Estado |
|---|---:|---|
| API_VERSION | 1 | Responde API 1.46 |
| FC_VARIANT | 2 | Identidad propia `RPFC` |
| FC_VERSION | 3 | Versión provisional 0.1.0 |
| LOOP_TIME | 73 | Periodo nominal del lazo en microsegundos (`TARGET_LOOP_US`, actualmente 500 us) |
| BLACKBOX_CONFIG | 80 | 11 bytes API 1.46; declara Blackbox no soportado y sin dispositivo/configuración |
| FILTER_CONFIG | 92 | 49 bytes API 1.46; lectura de filtros reales: gyro PT1 100 Hz + biquad 220 Hz, D-term PT2 100 Hz y RPM notch (3 armónicos, mínimo 80 Hz); respuesta USB confirmada; sin setters |
| NAME | 10 | `RP2040-FC` |
| BOARD_INFO | 4 | Identidad estática disponible incluso antes del primer snapshot; flags dinámicos de calibración/DShot e IMU se informan cuando hay snapshot |
| BUILD_INFO | 5 | Fecha/hora de compilacion y revision local `local00` |
| STATUS | 101 | 24 bytes API 1.46: ciclo nominal, sensores, ARM y campos no medidos a cero |
| STATUS_EX | 150 | 24 bytes API 1.46; un perfil PID y un perfil de rates |
| RAW_IMU | 102 | Acelerómetro 512 cuentas/g, gyro grados/s, mag cero |
| RC | 105 | 16 canales CRSF convertidos a 1000–2000 us |
| ATTITUDE | 108 | Roll/pitch en décimas de grado; yaw en grados |
| ANALOG | 110 | 9 bytes API 1.46: voltaje, mAh, RSSI cero, corriente y voltaje en centivoltios |
| VOLTAGE_METERS | 128 | Medidor de batería ID 10; tensión en décimas de voltio |
| CURRENT_METERS | 129 | Medidor de batería ID 10; consumo en mAh y corriente en mA; corriente cero mientras el sensor siga deshabilitado |
| PID | 112 | 15 bytes: ROLL/PITCH/YAW y LEVEL/MAG en cero; conversión legacy propia |
| PIDNAMES | 117 | Nombres de las cinco entradas PID legacy |
| RC_TUNING | 111 | Rates legacy Betaflight 4.5.x, 23 bytes; solo lectura, derivados de `config.h` |
| MIXER_CONFIG | 42 | Quad-X (mixerMode 3), sin inversión de dirección yaw; solo lectura |
| MOTOR | 104 | 8 valores U16; cuatro motores DShot convertidos a escala externa 1000–2000, cuatro canales restantes en cero |
| MOTOR_TELEMETRY | 139 | RPM mecánicas cacheadas de DShot bidireccional; campos extendidos ESC no disponibles; estadísticas de validez no implementadas (invalidPct 10000) |
| RX_MAP | 64 | Mapeo AETR directo de ocho canales |
| RC_DEADBAND | 125 | 5 bytes en cero: el firmware no aplica deadband de sticks/yaw, poshold ni throttle 3D |
| SENSOR_ALIGNMENT | 126 | 7 bytes API 1.41+: gyro/ACC `CW270_DEG_FLIP` (8), sin MAG; un gyro detectado/seleccionado; respuesta USB confirmada |
| FEATURE_CONFIG | 36 | Máscara de 32 bits en cero; no se anuncian funciones Betaflight mediante feature flags |
| ACC_TRIM | 240 | Dos trims de acelerómetro (pitch, roll) en cero; no hay ajuste de trim implementado |
| SENSOR_CONFIG | 96 | 4 bytes API 1.46; selectores de hardware genéricos (sin selección explícita) |
| MSP2_SENSOR_CONFIG_ACTIVE | 0x300A | 5 bytes API 1.46; informa MPU6500/MPU9250 y acelerómetro según WHO_AM_I; barómetro, magnetómetro y rangefinder como no disponibles |
| MSP2_COMMON_SERIAL_CONFIG | 0x1009 | Lista USB VCP (MSP) y UART0 (CRSF RX); UART1/GPS no se anuncia porque no está inicializado; respuesta USB confirmada; no implementa SET_SERIAL_CONFIG |
| MSP2_MOTOR_OUTPUT_REORDERING | 0x3001 | 5 bytes: cantidad 4 y orden directo de las cuatro salidas DShot (0,1,2,3) |
| MSP2_GET_TEXT | 0x3006 | Consulta nombres fijos de piloto, craft y perfiles PID/rates; `SET_TEXT` no está implementado |
| BOXNAMES | 116 | Único modo anunciado: `ARM;` |
| BOXIDS | 119 | ID permanente Betaflight `0` (ARM) |
| SET_PID | 202 | Acepta 15 bytes; exige LEVEL/MAG en cero y encola los 9 bytes R/P/Y; Core 0 aplica solo si continúa desarmado |

## Consultas evaluadas y no implementadas

- `MSP_RX_CONFIG(44)`: CRSF está fijado como transporte y el firmware no mantiene un objeto RX configurable con todos los campos requeridos por Betaflight (umbrales, límites de pulso, interpolación y opciones extendidas). No se responde con defaults inventados.
- `MSP_ARMING_CONFIG(61)`: los campos Betaflight de auto-disarm, kill-switch y small-angle no corresponden al prearm actual. El firmware tiene motivos de inhibición propios (`NO_RC`, `IMU`, `CAL`, `DSHOT`, switch alto y throttle bajo), pero aún no los exporta como modelo MSP de configuración.
- `MSP_FAILSAFE_CONFIG(75)` y `MSP_RXFAIL_CONFIG(77)`: actualmente hay timeout CRSF fijo de 200 ms y desarme al perder enlace; no hay configuración MSP de acciones, tiempos ni valores failsafe por canal.
- `MSP_PID_CONTROLLER(59)`: no se anuncia como Betaflight. Betaflight 4.5.2 usa `PID_CONTROLLER_BETAFLIGHT = 1`, pero el lazo RP2040 es un controlador propio con derivada sobre medición, filtros PT2, anti-windup y feedforward propios. Responder 1 sería una identificación falsa; MSP no define un ID estándar para este controlador personalizado.
- `MSP_BATTERY_CONFIG(32)`: no implementado. La configuración actual define cantidad de celdas y límites mínimo/máximo, pero no capacidad nominal ni tensión de advertencia por celda; tampoco hay un objeto de configuración completo con las fuentes de medidores equivalentes a Betaflight.
- `MSP_VOLTAGE_METER_CONFIG(56)`: no implementado. Los valores nominales R1/R2 y constantes del ADC no constituyen una calibración Betaflight validada (`vbatscale`, `vbatresdivval`, `vbatresdivmultiplier`). No convertir el divisor en parámetros MSP supuestos ni tocar la lectura existente.
- `MSP_CURRENT_METER_CONFIG(40)`: no implementado. El sensor de corriente está deshabilitado y no existe una calibración ADC real de tipo/escala/offset que pueda exponerse como configuración de sensor.

## Escala PID legacy

Las ganancias internas son `float` y no tienen la misma escala que Betaflight. Se usa una conversión propia, no una equivalencia matemática con los PID nativos de Betaflight:

- P: 0–255 ↔ 0–`PID_KP_MAX` (250).
- I: 0–255 ↔ 0–`PID_KI_MAX` (150).
- D: 0–255 ↔ 0–1,0.
- Feedforward no está en el payload legacy y se conserva.

Los cambios son volátiles y se pierden al reiniciar.

## Rates RC (solo lectura)

`MSP_RC_TUNING` devuelve el perfil legacy de Betaflight 4.5.x (23 bytes, API 1.43+). Se deriva de `RC_RATE`, `RC_EXPO` y `RC_SUPER_RATE`; roll, pitch y yaw comparten los valores actuales. `rates_type` se anuncia como BETAFLIGHT legacy. Los campos de curva de gas y TPA no están implementados y se informan como neutros; el throttle limit se anuncia desactivado. `MSP_SET_RC_TUNING` (204) no está implementado y debe ser rechazado. La equivalencia presupone la base de 200 deg/s usada por el algoritmo actual (`RC_BASE_RATE_DPS`). La respuesta de SET_PID confirma que la petición entró en el buzón, no que Core 0 haya terminado de aplicarla. Core 0 vuelve a comprobar armado y descarta una petición si el estado ya cambió.

## Actitud e IMU

- El estimador complementario corre a 500 Hz, promediando cuatro ciclos del lazo de 2 kHz. Esto añade cálculo en Core 0, pero no trabajo USB.
- `MSP_ATTITUDE` usa los ángulos publicados por Core 0.
- `MSP_RAW_IMU` usa los valores Q16.16 del último ciclo de control convertidos a 512 cuentas/g y grados/s. El magnetómetro se informa como cero porque no hay hardware magnético.
- `MSP_STATUS`/`MSP_STATUS_EX`: ACC bit 0 y GYRO bit 5 solo cuando la IMU está operativa; el único flag de modo es ARM, anunciado mediante BOXNAMES/BOXIDS. Carga, temperatura y flags de inhibición no medidos se informan en cero. STATUS_EX anuncia un perfil PID y uno de rates.

## Limitaciones

- La variante `RPFC` es propia. Esto no equivale a ejecutar Betaflight ni garantiza que todas las páginas del Configurator acepten el firmware.
- No están implementados calibración/configuración de sensores, OSD, Blackbox, GPS, modos Betaflight ni persistencia de parámetros.
- `MSP_FILTER_CONFIG` (92) es solo lectura: informa los cortes y tipos de la cadena real del gyro/D-term y los parámetros del filtro RPM. Los campos de yaw LPF, notches estáticos, LPF dinámicos y notch dinámico se informan en cero porque no están activos en la configuración actual. `MSP_SET_FILTER_CONFIG` (93) no está implementado.
- `MSP_MOTOR` refleja los últimos valores de throttle solicitados a DShot por Core 0; el valor 0 representa motor detenido y los valores activos se convierten desde el rango DShot de throttle 48–2047 a la escala externa MSP 1000–2000. No es una medición física de RPM ni confirma que el ESC haya ejecutado la orden.
- `MSP_MOTOR_TELEMETRY` (139) publica el último RPM mecánico válido decodificado por DShot bidireccional mediante el snapshot Core 0→Core 1. Temperatura, voltaje, corriente y consumo ESC no están disponibles. `invalidPct=10000` indica que no se implementan estadísticas de validez, siguiendo el valor por defecto de Betaflight cuando estas estadísticas no están compiladas; no debe interpretarse como una medición estadística real de pérdida. La trama de consulta fue verificada por USB: cuatro entradas, RPM cero en reposo y campos ESC extendidos en cero.
- `MSP_FILTER_CONFIG` (92) informa la cadena real. El campo `gyro_hardware_lpf=3` corresponde al modo experimental de Betaflight, que en MPU6500 aplica `DLPF_CFG=7` (bypass); no confundirlo con LPF normal de 256 Hz.
- `MSP_MOTOR_CONFIG` (131) se deja sin implementar: los campos PWM legacy no describen fielmente los límites DShot de este firmware y no se inventan equivalencias.
- La escritura PID es una conversión de compatibilidad legacy, no los mismos coeficientes ni el mismo comportamiento que Betaflight.
- El menú interactivo `gyro_debug` no está conectado al firmware principal.
- Solo hay un CDC, dedicado a MSP; no mezclar logs con este canal. `MSP2_COMMON_SERIAL_CONFIG` informa el VCP como puerto 20 con función MSP y UART0 como primer UART Betaflight (ID 0) con función RX_SERIAL. Los índices de baudrate de esta respuesta no codifican la velocidad CRSF de 420000 baud; no se anuncia UART1/GPS porque no está inicializado. `MSP2_COMMON_SET_SERIAL_CONFIG` no está implementado.
- Los VID/PID actuales son de desarrollo y deben sustituirse por identificadores legítimos antes de distribuir hardware.

## Pruebas de banco pendientes

1. Compilar esta revisión con Pico SDK 2.2.0.
2. Sin hélices, verificar enumeración CDC y consultas 1, 2, 3, 4, 5, 10, 73, 80, 92, 64, 96, 101, 150, 102, 105, 108, 110, 111, 112, 116, 117, 119, 125, 128, 129 y 139.
3. `MSP_MOTOR_TELEMETRY(139)`: consulta USB confirmada. Respuesta de 53 bytes, cuatro entradas de 13 bytes; RPM U32 en cero en esta prueba, `invalidPct=10000` y temperatura/voltaje/corriente/consumo ESC en cero. Falta validar RPM con motores girando de forma segura y la transición a cero tras perder telemetría durante más de 100 ms.
4. `MSP_FILTER_CONFIG(92)`, `MSP_SENSOR_ALIGNMENT(126)` y `MSP2_COMMON_SERIAL_CONFIG(0x1009)` ya fueron consultados y sus respuestas concatenadas fueron confirmadas como correctas por USB.
5. Consultar MSPv2 `0x300A` y comprobar cinco bytes: gyro/ACC correspondientes al WHO_AM_I real y `0xFF` para BARO/MAG/RANGEFINDER. Consultar también `0x3001` (orden de salidas), `0x3006` (nombres fijos) y `0x1009` (VCP + UART0/CRSF).
5. Comprobar escalas y signos de acelerómetro, gyro, roll, pitch y yaw con la placa quieta y rotándola manualmente.
6. Probar SET_PID con 15 bytes desarmado, comprobar lectura posterior y confirmar que LEVEL/MAG no nulos se rechazan y que armado se rechaza/descarta.
7. Inyectar checksum/CRC incorrecto y payload sobredimensionado.
8. Medir P99/max del loop, DRDY perdidos y jitter durante consultas MSP sostenidas y reconexiones USB.
9. No volar hasta verificar el comportamiento de banco y failsafe.

No se ha ejecutado una compilación local en este entorno. La integración requiere que el usuario compile y pruebe esta revisión.
