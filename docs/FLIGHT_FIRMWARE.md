# Arquitectura y funcionamiento del firmware

## 1. Resumen

Firmware propio para quadcopter Quad-X sobre Raspberry Pi Pico (RP2040), escrito en C con Pico SDK. El modo de vuelo activo en el arranque es **Acro**: los sticks definen velocidades angulares y el controlador PID intenta seguirlas usando el giroscopio.

La configuración activa está centralizada en `config/config.h`. Esta guía describe la implementación de `feature/flash-config-persistence`; los valores efectivos se toman del código de esa revisión. Los valores efectivos se toman de `config/config.h`; las mediciones reales pueden variar respecto de las cadencias nominales.

## 2. Arquitectura de ejecución

- **Core 0 — vuelo:** IMU/DRDY, SPI + DMA, promedio de muestras, calibración, estimador de actitud, filtros, PID, mixer, CRSF, DShot, failsafe y publicación de snapshots.
- **Core 1 — USB/MSP:** propietario de TinyUSB; ejecuta el servicio USB CDC, parser MSP y respuestas del Configurator.
- **Core 0 → Core 1:** cola SPSC acotada con snapshots coherentes. Se solicita un snapshot cada 10 ciclos de housekeeping (100 Hz nominales) y se publica fuera de la rutina de control. Core 0 no espera a USB ni entrega punteros a estructuras mutables. Si la cola está llena, descarta la nueva publicación.

Esta separación evita que el tráfico USB o una consulta MSP bloquee el lazo de vuelo.

## 3. Sensores y cadencia

### MPU6500

- Bus SPI1 con DMA; DRDY marca la disponibilidad de muestras.
- Giroscopio configurado a **±2000 °/s** y salida del sensor a **8 kHz** (`MPU_DLPF_CFG = 0x07`).
- El acelerómetro usa su configuración DLPF independiente.
- Se acumulan cuatro muestras del sensor y se promedian para alimentar el control a **2 kHz**.
- Los datos que pasan al procesamiento del gyro se representan en Q16.16.
- La calibración de sesgo se realiza en el bucle principal; se requiere calibración válida para permitir el armado.

### Lazo y estimador

- Frecuencia nominal del control: **2 kHz** (500 µs por iteración).
- El `dt` usado por PID y filtros se mide entre muestras. Si supera `LOOP_MAX_DT_S` (2 ms), se omite esa iteración de control y se rearman los estados derivativos; no se intenta compensar un intervalo anormal con una integración grande.
- La integración del estimador de actitud corre a **500 Hz**, usando el promedio de cuatro ciclos de control. La conversión del cuaternión a ángulos Euler se refresca a **125 Hz** (cada cuatro actualizaciones del estimador); esos ángulos alimentan MSP/CRSF. El housekeeping está configurado a **1 kHz**; la medición de batería se actualiza a **50 Hz**.

## 4. Cadena de filtros

### Giroscopio

Con `DSHOT_BIDIRECTIONAL = 1`, la ruta efectiva por eje es:

```
MPU6500 (8 kHz)
  → promedio/decimación 4:1
  → RPM dynamic notches (hasta 4 motores × 3 armónicos)
  → Dynamic Notch SDFT (un notch por eje, adaptativo)
  → notch estático (opcional; desactivado por defecto)
  → PT1 low-pass 100 Hz
  → biquad low-pass 220 Hz
  → PID
```

Configuración relevante:

| Parámetro | Valor | Observación |
|---|---:|---|
| `MPU_SAMPLE_HZ` | 8000 Hz | Frecuencia de adquisición del sensor. |
| `LOOP_FREQ_HZ` | 2000 Hz | Frecuencia de control y filtros. |
| `RPM_FILTER_HARMONICS` | 3 | Fundamental + segundo + tercer armónico por motor. |
| `RPM_FILTER_MIN_HZ` | 80 Hz | Por debajo de este valor se desactiva el notch correspondiente. |
| `RPM_FILTER_Q_H1/H2/H3` | 3 / 4 / 5 | Q por armónico. |
| `DYNAMIC_NOTCH_ENABLED` | 1 | Dynamic Notch SDFT activo por defecto. |
| `DYNAMIC_NOTCH_MIN_HZ` / `MAX_HZ` | 130 / 420 Hz | Ventana de búsqueda SDFT. |
| `DYNAMIC_NOTCH_Q` | 5 | Q del notch dinámico por eje. |
| `DYNAMIC_NOTCH_UPDATE_DIV` | 4 | Divisor de actualización del análisis. |
| `DYNAMIC_NOTCH_MIN_AMPLITUDE_Q16` | 9830 | Umbral de magnitud aproximado a 0,15 rad/s. |
| `DYNAMIC_NOTCH_STABILITY_SCANS` | 3 | Escaneos estables requeridos antes de aceptar frecuencia. |
| `DYNAMIC_NOTCH_STABILITY_BAND_HZ` | 25 Hz | Banda de estabilidad de frecuencia. |
| `DYNAMIC_NOTCH_MAX_SLEW_HZ` | 5 Hz | Máximo desplazamiento por actualización. |
| `GYRO_STATIC_NOTCH_HZ` | 0 | 0 desactiva el notch estático. |
| `GYRO_PT1_CUTOFF_HZ` | 100 Hz | Primer pasa-bajos del gyro. |
| `GYRO_LPF2_CUTOFF_HZ` | 220 Hz | Segundo pasa-bajos del gyro (biquad). |

El filtro RPM recibe la frecuencia mecánica estimada de cada motor a partir de eRPM de DShot bidireccional. Los coeficientes se actualizan de forma incremental y los notches dejan de aplicarse cuando falta telemetría más allá del tiempo de retención configurado. La frecuencia máxima admitida se limita a una fracción de la frecuencia de control.

Con DShot unidireccional no existe telemetría eRPM y, por tanto, no se aplica el filtro RPM. En la configuración actual el modo bidireccional está habilitado.

El Dynamic Notch SDFT es una implementación propia: ventana de 72 muestras y bins 4–16, con estimación/interpolación de pico y estabilidad antes de mover el notch. No debe describirse como una copia del algoritmo Betaflight.

### Término D y feedforward

- El término D se calcula sobre la medición, no sobre el error, para evitar derivative kick.
- El D-term pasa por **dos PT1 en cascada**, que forman un PT2, con corte configurado en **100 Hz**.
- La derivada del setpoint usada por feedforward pasa por un PT1 de **40 Hz**.
- El término integral tiene límites y anti-windup.

## 5. Control PID y rates

Hay un controlador por eje: roll, pitch y yaw. La curva de sticks utiliza parámetros tipo Betaflight definidos en `config/config.h`:

- `RC_RATE = 1.00`
- `RC_EXPO = 0.20`
- `RC_SUPER_RATE = 0.70`
- `RC_BASE_RATE_DPS = 200`

El máximo teórico resultante es aproximadamente 667 °/s. Las ganancias PID iniciales, límites de salida, feedforward y límites de actualización por radio también se definen en `config/config.h`. Los cambios de PID/rates/FF/I-term Relax/Anti-Gravity/filtros se aplican en runtime mediante mailboxes hacia Core 0. La configuración persistente se serializa en dos slots Flash A/B y se guarda mediante `MSP_EEPROM_WRITE` cuando el FC está desarmado. La capa de persistencia tiene pruebas host; la validación física completa de guardado, reinicio y restauración sigue pendiente. Ver [FLASH_CONFIG_PERSISTENCE.md](FLASH_CONFIG_PERSISTENCE.md).

## 6. Mixer Quad-X

El mixer combina throttle, roll, pitch y yaw para cuatro motores:

| Motor | Posición |
|---|---|
| M1 | Atrás-derecha |
| M2 | Adelante-derecha |
| M3 | Atrás-izquierda |
| M4 | Adelante-izquierda |

La asignación corresponde a Quad-X. La dirección de yaw se configura mediante `MIXER_YAW_CW_DIAGONAL_M1_M4`.

La gestión de saturación respeta este orden:

1. Roll y pitch tienen prioridad. Si la amplitud combinada no cabe en el rango disponible, ambos componentes se escalan proporcionalmente.
2. Yaw se limita al margen que queda después de roll/pitch.
3. Se desplaza el conjunto de salidas para encajarlo en el rango DShot. No se recorta cada motor de forma independiente, preservando la mezcla de roll/pitch.

Rango activo: `DSHOT_MIN_THROTTLE = 158` a `DSHOT_MAX_THROTTLE = 2047`.

## 7. Receptor y failsafe

- CRSF por UART0 a **420000 baudios**, RX/TX según el pinout de abajo.
- Recepción por DMA y parser de tramas CRSF.
- Se decodifican los 16 canales empaquetados de 11 bits.
- El armado requiere enlace válido, calibración IMU válida, estado de sensores/ESC correcto, switch de armado y throttle bajo.
- La pérdida de enlace inhibe el armado y provoca desarme.
- La conexión RC también utiliza estadísticas de enlace (`LINK_STATISTICS`), no solo la llegada continua de paquetes de canales.

El proyecto incluye sketches ESP32 en `working examples/` para el puente ESP-NOW ↔ CRSF. El receptor a bordo reenvía los canales a la FC y devuelve telemetría.

## 8. DShot y telemetría de ESC

- Cuatro salidas DShot generadas por PIO, en GP18–GP21.
- DShot bidireccional habilitado en la configuración actual.
- La telemetría eRPM alimenta el filtro RPM y el chequeo de respuesta de motores durante el armado.
- El firmware verifica que los cuatro motores respondan y giren de forma sostenida; si un motor no cumple los criterios configurados, aborta el armado.

La configuración de polos del motor debe corresponder al motor instalado (`DSHOT_MOTOR_POLE_COUNT`), porque afecta la conversión de eRPM a frecuencia mecánica.

El firmware también integra programación de dirección por `MSP2_SEND_DSHOT_COMMAND(0x3003)` y passthrough 4-Way por MSP. El procedimiento, secuencias y límites de seguridad están documentados en [Programación de dirección de motores](motor-direction.md). La integración de 4-Way en el código no equivale a validar físicamente lectura, borrado o flasheo de ESC.

## 9. Batería y telemetría

- Tensión de batería medida por ADC en GP26, con divisor resistivo.
- El sensor de corriente en GP27 está deshabilitado por defecto (`BATTERY_CURRENT_SENSOR_ENABLED = 0`); no se debe interpretar la corriente reportada como una medición real.
- Batería actual configurada como 3S.
- La telemetría CRSF tiene periodos objetivo de attitude 10 Hz, batería 5 Hz, GPS 2 Hz y modo 1 Hz. El planificador usa prioridades `else if`, por lo que no garantiza que todos los tipos se transmitan a sus frecuencias nominales si una trama prioritaria permanece pendiente. GPS no se inicializa ni actualiza desde `main.c`, así que su periodo es solo una constante configurada, no una función operativa.

## 10. USB y Betaflight Configurator

USB CDC/MSP se ejecuta en Core 1. La implementación anuncia API 1.49 y cubre un subconjunto de MSP v1/v2, incluyendo consultas y setters runtime de PID, rates, PID avanzado y filtros. Los datos de telemetría llegan mediante snapshots de Core 0; los setters usan mailboxes y requieren estado desarmado.

El firmware utiliza el identificador de variante que necesita la interfaz web de Betaflight Configurator para habilitar sus vistas. Esto no convierte al firmware en Betaflight ni garantiza soporte de todas sus páginas, ajustes o comandos.

Consultar [BETAFLIGHT_MSP_CORE1.md](BETAFLIGHT_MSP_CORE1.md) para la lista exacta de comandos, los campos que son solo lectura, las limitaciones y las pruebas registradas.

## 11. Hardware y conexiones

| Función | Pin RP2040 | Detalle |
|---|---|---|
| MPU6500 SPI1 SCK | GP10 | Reloj SPI |
| MPU6500 SPI1 MOSI | GP11 | Datos hacia IMU |
| MPU6500 SPI1 MISO | GP12 | Datos desde IMU |
| MPU6500 CS | GP13 | Chip select |
| MPU6500 DRDY | GP14 | Interrupción de muestra lista |
| CRSF UART0 TX | GP0 | Hacia RX del dispositivo receptor |
| CRSF UART0 RX | GP1 | Desde TX del dispositivo receptor |
| Motores DShot | GP18–GP21 | M1 a M4, en ese orden |
| Tensión de batería | GP26 / ADC0 | Divisor resistivo |
| Corriente | GP27 / ADC1 | Opcional; deshabilitado |

Los pines y parámetros se definen en `config/config.h`. Verificar niveles lógicos, masas comunes, divisor de tensión y compatibilidad eléctrica antes de conectar la batería.

## 12. Compilación y carga

### Requisitos

- CMake 3.13 o superior.
- Toolchain ARM `arm-none-eabi-gcc`.
- Raspberry Pi Pico SDK **2.2.0**.
- Placa objetivo configurada como `pico`.

### Compilar

Desde la raíz del repositorio:

```bash
mkdir build
cd build
cmake ..
make -j4
```

Se genera `build/rp2040.uf2`.

### Cargar

1. Desconectar la alimentación del dron.
2. Mantener presionado BOOTSEL mientras se conecta la Pico por USB.
3. Copiar `build/rp2040.uf2` a la unidad de almacenamiento que aparece.
4. Antes de cualquier prueba de banco, retirar las hélices.

## 13. Estructura relevante

```
config/config.h       Parámetros de hardware, control y filtros
src/main.c            Bucle principal, armado, DShot y snapshots
src/core/             Control de actitud y rates
src/control/          PID, mixer, filtros gyro y RPM
src/hal/mpu/          Driver MPU6500 (SPI + DMA)
src/hal/rx/           CRSF
src/hal/esc/          DShot por PIO y telemetría
src/hal/battery/      Medición de batería
src/msp/              USB CDC y protocolo MSP
src/telemetry/        Planificación de telemetría CRSF
working examples/     Sketches ESP32 emisor/receptor
docs/                 Documentación técnica
```

## 14. Limitaciones conocidas

- Firmware en desarrollo; no se declara listo para vuelo.
- Compatibilidad MSP parcial, no equivalencia funcional con Betaflight.
- Persistencia dual-slot implementada y cubierta por pruebas host; falta completar validación física en la placa.
- Blackbox y OSD no implementados.
- GPS: existe driver y configuración de UART, pero no está integrado al ciclo principal de vuelo ni validado con un módulo GPS.
- Sensor de corriente deshabilitado por defecto; no hay medición de corriente validada.
- El filtro RPM requiere DShot bidireccional y telemetría eRPM válida.
