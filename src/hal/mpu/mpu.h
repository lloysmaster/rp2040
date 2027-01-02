#ifndef MPU_H
#define MPU_H

#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "math/fixed_point.h"

// Direcciones de registros clave (MPU6500)
#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_GYRO_XOUT_H  0x43
#define MPU_REG_INT_PIN_CFG   0x37
#define MPU_REG_INT_ENABLE    0x38
#define MPU_REG_SMPLRT_DIV    0x19
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_ACCEL_CONFIG2 0x1D
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_WHO_AM_I      0x75

#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_SIGNAL_RESET  0x68
#define MPU_REG_USER_CTRL     0x6A
#define MPU_REG_FIFO_EN       0x23
#define MPU_REG_INT_STATUS    0x3A
#define MPU_REG_FIFO_COUNT_H  0x72
#define MPU_REG_FIFO_R_W      0x74
#define MPU_FIFO_PACKET_SIZE  12u
#define MPU_FIFO_CAPACITY_BYTES 512u

// Estructura de configuración
typedef struct {
    spi_inst_t *spi;
    uint8_t pin_cs;
    uint8_t pin_sck;
    uint8_t pin_mosi;
    uint8_t pin_miso;
    uint8_t pin_drdy;
    uint16_t gyro_full_scale_dps;
    // LSB por °/s medidos para ese fondo de escala (nominal 131.0, 65.5, 32.8
    // o 16.4). Se ignora si no pertenece al fondo de escala configurado.
    float gyro_sensitivity_lsb_per_dps;
} mpu_config_t;

// Estado de un intento de calibración.
typedef enum {
    MPU_CAL_RUNNING = 0,
    MPU_CAL_OK,
    MPU_CAL_FAIL_MOTION,    // pico a pico o ruido demasiado alto
    MPU_CAL_FAIL_ROTATION,  // el promedio cambia, o es demasiado grande para ser sesgo
    MPU_CAL_FAIL_ACCEL      // aceleracion distinta de 1 g o cambiando (o sensor mudo)
} mpu_cal_status_t;

// Resultado de la última calibración de sensores en reposo.
typedef struct {
    bool valid;                 // true si la calibración terminó sin movimiento
    uint16_t samples;           // muestras promediadas
    float gyro_bias_lsb[3];     // sesgo del giroscopio en LSB
    float accel_bias_lsb[3];    // offsets fijos del acelerómetro (config/config.h)
    int32_t gyro_spread_lsb[3]; // recorrido pico a pico visto en el último intento
    float gyro_std_lsb[3];      // desvío estándar del último intento
    float gyro_mean_lsb[3];     // promedio del último intento (aceptado o no)
    float accel_mean_lsb[3];    // promedio del acelerómetro en el último intento
} mpu_calibration_t;

/**
 * @brief Inicializa el hardware SPI, reserva los canales DMA y configura el MPU6500.
 * @param config Puntero a la estructura de configuración.
 */
// Devuelve false si el sensor no responde o no tomó la configuración.
bool mpu_init(mpu_config_t *config);

/* WHO_AM_I leído durante mpu_init(); cero si aún no se ha leído. */
uint8_t mpu_get_who_am_i(void);

/**
 * @brief Escribe un byte en un registro específico (Bloqueante estándar para configuración).
 */
void mpu_write(uint8_t reg, uint8_t data);

/**
 * @brief Lee varios bytes desde un registro utilizando canales DMA TX y RX en paralelo.
 */
void mpu_read(uint8_t reg, uint8_t *buf, uint8_t len);

/**
 * @brief Lee los 3 ejes del acelerómetro usando DMA y los convierte a Q16_16 (en g).
 * @param output Arreglo de 3 elementos q16_16.
 */
void mpu_read_accel_fixed(q16_16 *output);

/**
 * @brief Lee los 3 ejes del giroscopio usando DMA y los convierte a Q16_16 (en °/s).
 * @param output Arreglo de 3 elementos q16_16.
 */
void mpu_read_gyro_fixed(q16_16 *output);

/**
 * @brief Lee acelerómetro y giroscopio en una sola ráfaga DMA (registros
 *        contiguos) y los convierte a Q16_16. Cuesta la mitad de tiempo de bus
 *        que llamar a las dos lecturas por separado y ambas mitades pertenecen
 *        a la misma muestra del sensor.
 * @param accel_output Arreglo de 3 elementos q16_16 en g.
 * @param gyro_output Arreglo de 3 elementos q16_16 en °/s.
 */
void mpu_read_imu_fixed(q16_16 *accel_output, q16_16 *gyro_output);

/**
 * @brief Lee los 3 ejes crudos del giroscopio, entrega valores en rad/s.
 */
void mpu_read_gyro_raw(int16_t *output);

/**
 * @brief Lee los 3 ejes crudos del acelerómetro, sin escalar ni descontar el sesgo.
 */
void mpu_read_accel_raw(int16_t *output);

/**
 * @brief Devuelve la última lectura cruda del giroscopio hecha por mpu_read_gyro_fixed().
 */
void mpu_get_last_gyro_raw(int16_t *output);

/**
 * @brief Promedia el sensor en reposo para obtener el sesgo del giroscopio y del
 *        acelerómetro. El dron debe estar quieto y nivelado.
 * @param samples Cantidad de muestras a promediar.
 * @param max_spread_lsb Recorrido pico a pico del giroscopio tolerado; si se
 *        supera, se descarta el resultado y se conservan los sesgos anteriores.
 * @return true si la calibración se aplicó.
 */
bool mpu_calibrate(uint16_t samples, uint16_t max_spread_lsb);

/**
 * @brief Devuelve el resultado de la última calibración (nunca NULL).
 */
const mpu_calibration_t *mpu_get_calibration(void);

/**
 * @brief Ajusta en caliente los LSB por °/s usados al convertir el giroscopio.
 *        Solo acepta valores dentro de GYRO_SENSITIVITY_MAX_DEVIATION del
 *        nominal del fondo de escala actual: el fondo de escala no se toca, así
 *        que el sesgo calibrado sigue siendo válido.
 * @return true si el valor se aplicó.
 */
bool mpu_set_gyro_sensitivity(float lsb_per_dps);

/**
 * @brief LSB por °/s en uso.
 */
float mpu_get_gyro_sensitivity(void);

/**
 * @brief Cambia el fondo de escala del giroscopio (250, 500, 1000 o 2000 °/s),
 *        deja la sensibilidad en el nominal de esa escala e invalida el sesgo,
 *        que estaba expresado en LSB de la escala anterior.
 * @return true si la escala pedida es válida y se aplicó.
 */
bool mpu_set_gyro_full_scale(uint16_t full_scale_dps);

/**
 * @brief Fondo de escala del giroscopio en °/s.
 */
uint16_t mpu_get_gyro_full_scale(void);

/**
 * @brief Sensibilidad nominal en LSB/(°/s) del fondo de escala en uso.
 */
float mpu_get_nominal_gyro_sensitivity(void);

/**
 * @brief Configura la interrupción Data Ready en el sensor.
 */
void mpu_enable_drdy(void);
/* Activa FIFO de accel+gyro y limpia datos previos. */
void mpu_enable_fifo(void);
/* Acumula hasta max_samples paquetes FIFO (accel+temp+gyro). */
uint8_t mpu_fifo_accumulate_samples(uint8_t max_samples,
                                    bool *more_samples,
                                    bool *overflowed,
                                    uint8_t *available_samples,
                                    uint32_t *first_sample_sequence,
                                    uint32_t *fifo_count_midpoint_us);

void mpu_accumulate_gyro(void);
void mpu_accumulate_imu(void);
void mpu_take_averaged_imu_fixed(q16_16 *accel_output, q16_16 *gyro_output);

typedef struct {
    uint32_t spi_read_calls, spi_read_total_us, spi_read_max_us;
    uint32_t gyro_accumulate_calls, gyro_accumulate_total_us, gyro_accumulate_max_us;
    uint32_t imu_accumulate_calls, imu_accumulate_total_us, imu_accumulate_max_us;
    uint32_t convert_calls, convert_total_us, convert_max_us;
    uint32_t fifo_status_total_us, fifo_count_total_us;
    uint32_t fifo_data_total_us, fifo_decode_total_us;
    uint32_t fifo_status_calls, fifo_count_calls, fifo_data_calls, fifo_packets;
    uint32_t fifo_empty_calls, fifo_empty_data_ready_calls, fifo_empty_max_bytes;
} mpu_acquisition_diag_t;
void mpu_acquisition_diag_reset(void);
void mpu_acquisition_diag_get(mpu_acquisition_diag_t *out);

// Calibración online: mpu_cal_start() exige ventanas consecutivas estables
// antes de acumular el bias. Llamar mpu_cal_feed() por cada muestra promediada.
void mpu_cal_start(uint16_t samples, uint16_t max_spread_lsb);
mpu_cal_status_t mpu_cal_feed(void);

#endif // MPU_H
