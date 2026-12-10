#ifndef CONFIG_BATTERY_H
#define CONFIG_BATTERY_H

#define BATTERY_VOLTAGE_ADC_PIN   26
#define BATTERY_VOLTAGE_ADC_INPUT 0

#define BATTERY_CURRENT_ADC_PIN   27
#define BATTERY_CURRENT_ADC_INPUT 1
#define BATTERY_CURRENT_SENSOR_ENABLED 0

#define BATTERY_ADC_VREF_V 3.3f
#define BATTERY_ADC_MAX    4095.0f

// ---- Lo único que hay que tocar ------------------------------------------
#define BATTERY_CELL_COUNT 3          // 3 -> 3S, 4 -> 4S
#define BATTERY_R1_OHMS    47000u     // entre V+ batería y el pin ADC
#define BATTERY_R2_OHMS    10000u     // entre el pin ADC y GND
// --------------------------------------------------------------------------

// Rango por celda (en mV enteros para poder validar en compilación)
#define BATTERY_CELL_MIN_MV 3400u
#define BATTERY_CELL_MAX_MV 4200u
#define BATTERY_CELL_MIN_V  ((float)BATTERY_CELL_MIN_MV / 1000.0f)
#define BATTERY_CELL_MAX_V  ((float)BATTERY_CELL_MAX_MV / 1000.0f)

// Todo lo siguiente lo resuelve el compilador
#define BATTERY_PACK_MAX_V      ((float)BATTERY_CELL_COUNT * BATTERY_CELL_MAX_V)
#define BATTERY_VOLTAGE_DIVIDER ((float)(BATTERY_R1_OHMS + BATTERY_R2_OHMS) / (float)BATTERY_R2_OHMS)

// Voltios de batería por cada cuenta del ADC: Vbat = raw * BATTERY_VOLTS_PER_COUNT
#define BATTERY_VOLTS_PER_COUNT \
    (BATTERY_ADC_VREF_V / BATTERY_ADC_MAX * BATTERY_VOLTAGE_DIVIDER)

// Sensor de corriente
#define BATTERY_CURRENT_OFFSET_V   0.0f
#define BATTERY_CURRENT_SCALE_A_V  40.0f

// Validación: con la batería llena el pin no debe superar 3.3 V
_Static_assert(
    ((unsigned long long)BATTERY_CELL_COUNT * BATTERY_CELL_MAX_MV * BATTERY_R2_OHMS)
        / (BATTERY_R1_OHMS + BATTERY_R2_OHMS) <= 3300ull,
    "Divisor de bateria: el ADC superaria 3.3 V con la bateria llena");

#endif // CONFIG_BATTERY_H