# Diagnostico de IMU y control

La instrumentacion detallada se selecciona por sectores desde `config/config.h` o mediante defines del compilador. La configuracion normal deja todos los sectores detallados desactivados.

## Capa operativa (siempre activa)

La logica de seguridad no depende de estos defines y nunca se desactiva mediante ellos:

- deteccion de overflow del FIFO y timeout de muestras;
- secuencia y consumo de muestras;
- failsafe y condiciones que impiden armar;
- ejecucion normal del control y salidas.

Esta capa no agrega cronometraje de cada funcion. `IMU_DIAGNOSTICS_ENABLED=0` desactiva la instrumentacion de diagnostico, no las protecciones del firmware.

## Sectores detallados

| Define | Alcance |
|---|---|
| `IMU_DIAG_LOOP_DETAIL` | Informe principal: servicio FIFO, backlog/edad estimada, intervalos, tiempos generales del loop, protocolo, control de alto nivel, seguridad, salidas y housekeeping. |
| `IMU_DIAG_ATTITUDE_DETAIL` | Subfases internas de attitude: RPM, SDFT, filtros, estimador, PID y rates. |
| `IMU_DIAG_DSHOT_DETAIL` | Subfases internas del driver DShot: reconstruccion/decodificacion RX y preparacion/envio TX. |

Los sectores ATTITUDE y DSHOT requieren LOOP porque el informe actual se publica mediante el mailbox de diagnostico del loop. Al desactivar un sector, sus cronometros internos no se ejecutan; sus campos quedan en cero en el informe.

## Ejemplos de compilacion

Medicion general del FIFO y del loop:

```text
-DIMU_DIAG_LOOP_DETAIL=1
```

Investigar el costo interno de attitude/filtros:

```text
-DIMU_DIAG_LOOP_DETAIL=1 -DIMU_DIAG_ATTITUDE_DETAIL=1
```

Investigar DShot:

```text
-DIMU_DIAG_LOOP_DETAIL=1 -DIMU_DIAG_DSHOT_DETAIL=1
```

Medicion completa (solo durante una investigacion):

```text
-DIMU_DIAG_LOOP_DETAIL=1 -DIMU_DIAG_ATTITUDE_DETAIL=1 -DIMU_DIAG_DSHOT_DETAIL=1
```

Desactivar toda instrumentacion detallada:

```text
-DIMU_DIAGNOSTICS_ENABLED=0
```

## Compatibilidad

El define anterior `IMU_FIFO_DIAGNOSTIC=1` se conserva y activa los tres sectores, reproduciendo la compilacion de diagnostico completa que se utilizaba antes de esta separacion. Para nuevas pruebas conviene usar los defines por sector.

## Consideraciones de medicion

- El informe se formatea y transmite desde Core 1; el loop de control no imprime texto por USB.
- Activar LOOP agrega cronometraje de alto nivel en Core 0. ATTITUDE y DSHOT agregan cronometraje interno en sus respectivos subsistemas.
- Para comparar rendimiento, mantener la misma configuracion de defines entre ejecuciones y comparar primero la compilacion normal sin sectores detallados.
- Los valores de sectores desactivados son cero y no deben interpretarse como tiempos reales nulos.
