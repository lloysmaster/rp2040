# Integración MSP / Betaflight Configurator en RP2040

## Estado de esta rama

Esta rama agrega únicamente el parser de tramas MSP v1 y MSP v2, sin conectarlo todavía al USB ni cambiar el firmware de vuelo. Es una primera pieza compilable/aislada, no una afirmación de que Betaflight Configurator ya funcione.

## Decisión de arquitectura

- **Core 0:** IMU/DRDY, filtros, PID, mixer, DShot, failsafe, calibración incremental y actualización de snapshots. Ninguna operación USB, `printf`, `getchar_timeout_us` o espera por el host debe ejecutarse aquí.
- **Core 1:** inicialización y servicio TinyUSB, recepción/transmisión CDC, parser MSP, respuestas y diagnósticos. El servicio USB debe ejecutarse en el mismo core que instala/atiende su IRQ.
- **Cruce entre cores:** colas SPSC para comandos y eventos; snapshots de telemetría publicados por Core 0. Core 1 no debe leer estructuras mutables internas del PID, MPU, CRSF o batería directamente.
- **Cambios de configuración:** Core 1 valida y encola; Core 0 aplica cambios de PID/IMU en un punto controlado y solo cuando se cumplen las restricciones de seguridad (por ejemplo, PID no modificable armado).
- **USB CDC:** interfaz CDC dedicada a MSP. Si se conserva una consola humana, debe ser otra interfaz CDC y no compartir el flujo MSP. No enviar texto de log dentro del puerto MSP.

## Por qué no se mueve simplemente stdio_init_all()

El firmware actual inicializa pico stdio USB desde `main.c` y ejecuta múltiples `printf`/lecturas de consola dentro del mismo superloop que atiende el vuelo. Trasladar solo `stdio_init_all()` al Core 1 no resuelve la propiedad del IRQ ni la afinidad del servicio TinyUSB del Pico SDK. La implementación final debe usar Tinyusb de forma explícita, inicializado y bombeado en Core 1, y quitar pico stdio USB de la ruta crítica.

## Código agregado

- `src/msp/msp_protocol.h`
- `src/msp/msp_protocol.c`

El parser acepta solicitudes MSP v1 (`$M<`) y MSP v2 nativo (`$X<`), limita el payload a 192 bytes, valida XOR v1 y CRC-8/DVB-S2 v2, y no reserva memoria dinámica. El callback recibe solo tramas completas y válidas. No implementa todavía respuestas, descriptores USB, comandos MSP ni compatibilidad funcional con Configurator.

## Siguiente integración necesaria

1. Añadir TinyUSB device y descriptor compuesto CDC (MSP + debug opcional), confirmar la versión/configuración del Pico SDK incluida en el proyecto.
2. Lanzar Core 1 y hacer allí init + `tud_task()`; eliminar `pico_enable_stdio_usb` para evitar dos propietarios del dispositivo USB.
3. Añadir encoder de respuestas MSP y comandos de identificación/estado/actitud/RC/analog/PID que tengan datos reales disponibles.
4. Publicar snapshots coherentes desde Core 0 y una cola de comandos hacia Core 0.
5. Migrar diagnósticos de `printf` a eventos/snapshots de Core 1. La calibración y cualquier cambio de escala del MPU deben seguir siendo operaciones controladas por Core 0; no se deben convertir en comandos USB bloqueantes.
6. Probar con hélices retiradas: conexión/desconexión USB repetida, ráfagas MSP, CRC erróneo, payload máximo, saturación de colas, Configurator y medición de jitter/overruns del loop.

## Advertencia de compatibilidad

El parser de transporte no equivale a compatibilidad completa con Betaflight. Los comandos, versiones, escalas PID y campos de estado deben reflejar exactamente lo que el firmware implementa. No anunciar la variante `BTFL` ni devolver datos ficticios para hacer que Configurator muestre pantallas.
