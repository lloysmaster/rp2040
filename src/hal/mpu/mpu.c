#include "mpu.h"
#include "hardware/gpio.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "math/fixed_point.h"
#include "config/config.h"

#if CONTROL_LOOP_DIAGNOSTIC_MODE
#include "pico/time.h"
static mpu_acquisition_diag_t g_acquisition_diag;
#endif
#include <math.h>

static mpu_config_t *g_cfg;

// Canales DMA estáticos para el módulo MPU
static int dma_tx_chan = -1;
static int dma_rx_chan = -1;
static uint8_t dma_dummy_byte = 0x00;

#define DEG_TO_RAD_F 0.01745329252f

static float g_gyro_sensitivity = GYRO_SENSITIVITY_LSB_PER_DPS;
static uint16_t g_gyro_fs_dps = GYRO_FULL_SCALE_DPS;
static uint8_t g_who_am_i;
static mpu_calibration_t g_cal;
static int16_t g_last_gyro_raw[3];

static q16_16 __not_in_flash_func(float_to_q16)(float value) {
    return (q16_16)(value * 65536.0f);
}

static uint8_t mpu_gyro_fs_bits(uint16_t full_scale_dps) {
    switch (full_scale_dps) {
        case 250:  return 0x00;
        case 500:  return 0x08;
        case 1000: return 0x10;
        default:   return 0x18; // 2000 °/s
    }
}

static float mpu_gyro_nominal_sensitivity(uint16_t full_scale_dps) {
    switch (full_scale_dps) {
        case 250:  return 131.0f;
        case 500:  return 65.5f;
        case 1000: return 32.8f;
        default:   return 16.4f; // 2000 °/s
    }
}

static bool mpu_gyro_sensitivity_in_band(float lsb_per_dps, uint16_t full_scale_dps) {
    const float nominal = mpu_gyro_nominal_sensitivity(full_scale_dps);
    const float deviation = (lsb_per_dps - nominal) / nominal;
    const float magnitude = deviation < 0.0f ? -deviation : deviation;
    return lsb_per_dps > 0.0f && magnitude <= GYRO_SENSITIVITY_MAX_DEVIATION;
}

static void __not_in_flash_func(mpu_accel_to_fixed)(const int16_t raw[3], q16_16 *output) {
    // Aplicamos rotación de 90° a la derecha (Yaw +90°)
    float corrected_x = -((float)raw[1] - g_cal.accel_bias_lsb[1]);
    float corrected_y = -((float)raw[0] - g_cal.accel_bias_lsb[0]);
    float corrected_z = -((float)raw[2] - g_cal.accel_bias_lsb[2]);

    output[0] = float_to_q16(corrected_x / ACCEL_SENSITIVITY_LSB_PER_G);
    output[1] = float_to_q16(corrected_y / ACCEL_SENSITIVITY_LSB_PER_G);
    output[2] = float_to_q16(corrected_z / ACCEL_SENSITIVITY_LSB_PER_G);
}

static void mpu_gyro_to_fixed(const int16_t raw[3], q16_16 *output) {
    const float inv_sensitivity = (1.0f / g_gyro_sensitivity) * DEG_TO_RAD_F;

    // Rotación de 90° a la derecha para el giroscopio
    float corrected_x = -((float)raw[1] - g_cal.gyro_bias_lsb[1]);
    float corrected_y = -((float)raw[0] - g_cal.gyro_bias_lsb[0]);
    float corrected_z = -((float)raw[2] - g_cal.gyro_bias_lsb[2]);

    // Guardamos opcionalmente los crudos transformados si se usan externamente
    g_last_gyro_raw[0] = -raw[1];
    g_last_gyro_raw[1] = -raw[0];
    g_last_gyro_raw[2] = -raw[2];

    output[0] = float_to_q16(corrected_x * inv_sensitivity);
    output[1] = float_to_q16(corrected_y * inv_sensitivity);
    output[2] = float_to_q16(corrected_z * inv_sensitivity);
}
static void __not_in_flash_func(mpu_decode_raw)(const uint8_t raw[6], int16_t out[3]) {
    out[0] = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    out[1] = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    out[2] = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
}

// Los registros de configuración solo se pueden leer a 1 MHz.
static uint8_t mpu_read_config(uint8_t reg) {
    uint8_t value = 0;
    spi_set_baudrate(g_cfg->spi, MPU_SPI_WRITE_HZ);
    mpu_read(reg, &value, 1);
    spi_set_baudrate(g_cfg->spi, MPU_SPI_READ_HZ);
    return value;
}

bool mpu_init(mpu_config_t *config) {
    g_cfg = config;

    // Configurar SPI a 1MHz para inicialización segura
    spi_init(g_cfg->spi, MPU_SPI_WRITE_HZ); 
    gpio_set_function(g_cfg->pin_sck, GPIO_FUNC_SPI);
    gpio_set_function(g_cfg->pin_mosi, GPIO_FUNC_SPI);
    gpio_set_function(g_cfg->pin_miso, GPIO_FUNC_SPI);

    // Configurar CS
    gpio_init(g_cfg->pin_cs);
    gpio_set_dir(g_cfg->pin_cs, GPIO_OUT);
    gpio_put(g_cfg->pin_cs, 1);

    // Configurar DRDY como entrada con pull-down
    gpio_init(g_cfg->pin_drdy);
    gpio_set_dir(g_cfg->pin_drdy, GPIO_IN);
    gpio_pull_down(g_cfg->pin_drdy);

    // Solicitar canales DMA libres del sistema
    if (dma_tx_chan < 0) dma_tx_chan = dma_claim_unused_channel(true);
    if (dma_rx_chan < 0) dma_rx_chan = dma_claim_unused_channel(true);

    // Reset completo: un reinicio del RP2040 no reinicia el sensor, así que
    // sin esto podrían quedar valores de una ejecución anterior.
    mpu_write(MPU_REG_PWR_MGMT_1, 0x80);
    sleep_ms(100);
    mpu_write(MPU_REG_SIGNAL_RESET, 0x07);
    sleep_ms(100);
    mpu_write(MPU_REG_USER_CTRL, 0x10);   // solo SPI (I2C deshabilitado)

    // Despertar el sensor antes de configurarlo (reloj interno automático)
    mpu_write(MPU_REG_PWR_MGMT_1, 0x01);
    sleep_ms(50);

    // Filtro interno y tasa de salida: sin escribir estos registros el sensor
    // queda con el DLPF puenteado (salida a 8 kHz, 250 Hz de banda), asi que el
    // bucle muestrea con aliasing todo lo que vibra por encima de su Nyquist.
    mpu_write(MPU_REG_CONFIG, MPU_DLPF_CFG);
    mpu_write(MPU_REG_ACCEL_CONFIG2, MPU_ACCEL_DLPF_CFG);
    mpu_write(MPU_REG_SMPLRT_DIV, MPU_SMPLRT_DIV);

    // Fondo de escala del giroscopio (GYRO_CONFIG) y sensibilidad asociada
    g_gyro_fs_dps = g_cfg->gyro_full_scale_dps;
    mpu_write(MPU_REG_GYRO_CONFIG, mpu_gyro_fs_bits(g_gyro_fs_dps));
    g_gyro_sensitivity = mpu_gyro_sensitivity_in_band(g_cfg->gyro_sensitivity_lsb_per_dps, g_gyro_fs_dps)
        ? g_cfg->gyro_sensitivity_lsb_per_dps
        : mpu_gyro_nominal_sensitivity(g_gyro_fs_dps);

    for (int i = 0; i < 3; ++i) {
        g_cal.gyro_bias_lsb[i] = 0.0f;
        g_cal.accel_bias_lsb[i] = 0.0f;
        g_cal.gyro_spread_lsb[i] = 0;
        g_last_gyro_raw[i] = 0;
    }
    g_cal.valid = false;
    g_cal.samples = 0;
    g_cal.accel_bias_lsb[0] = ACCEL_OFFSET_X_LSB;
    g_cal.accel_bias_lsb[1] = ACCEL_OFFSET_Y_LSB;
    g_cal.accel_bias_lsb[2] = ACCEL_OFFSET_Z_LSB;

    // Escala del acelerómetro explícita (+-2 g), y comprobar que todo quedó escrito
    mpu_write(MPU_REG_ACCEL_CONFIG, 0x00);

    const uint8_t who = mpu_read_config(MPU_REG_WHO_AM_I);
    g_who_am_i = who;
    const bool known = who == 0x70 || who == 0x71 || who == 0x73; // 6500/9250/9255
    const bool config_ok =
        mpu_read_config(MPU_REG_CONFIG) == MPU_DLPF_CFG &&
        mpu_read_config(MPU_REG_GYRO_CONFIG) == mpu_gyro_fs_bits(g_gyro_fs_dps) &&
        mpu_read_config(MPU_REG_ACCEL_CONFIG) == 0x00;
    return known && config_ok;
}

uint8_t mpu_get_who_am_i(void)
{
    return g_who_am_i;
}

void mpu_write(uint8_t reg, uint8_t data) {
    uint8_t buf[2] = { (uint8_t)(reg & 0x7F), data }; // MSB 0 para escritura
    spi_set_baudrate(g_cfg->spi, MPU_SPI_WRITE_HZ);
    gpio_put(g_cfg->pin_cs, 0);
    spi_write_blocking(g_cfg->spi, buf, 2);
    gpio_put(g_cfg->pin_cs, 1);
    spi_set_baudrate(g_cfg->spi, MPU_SPI_READ_HZ);
}

void __not_in_flash_func(mpu_read)(uint8_t reg, uint8_t *buf, uint8_t len) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t diag_start_us = time_us_32();
#endif
    uint8_t addr = reg | 0x80; // MSB 1 para lectura
    
    gpio_put(g_cfg->pin_cs, 0);
    
    // Enviamos la dirección del registro de forma bloqueante rápida (solo 1 byte)
    spi_write_blocking(g_cfg->spi, &addr, 1);

    // Determinar los DREQ (Data Request) correctos según el bloque SPI en uso
    uint dreq_rx = (spi_get_index(g_cfg->spi) == 0) ? DREQ_SPI0_RX : DREQ_SPI1_RX;
    uint dreq_tx = (spi_get_index(g_cfg->spi) == 0) ? DREQ_SPI0_TX : DREQ_SPI1_TX;

    // 1. Configuración DMA RX: Recibe datos desde el registro FIFO de SPI hacia nuestro buffer
    dma_channel_config c_rx = dma_channel_get_default_config(dma_rx_chan);
    channel_config_set_transfer_data_size(&c_rx, DMA_SIZE_8);
    channel_config_set_read_increment(&c_rx, false);  // Dirección fija (registro SPI DR)
    channel_config_set_write_increment(&c_rx, true);   // Incrementar buffer de destino
    channel_config_set_dreq(&c_rx, dreq_rx);

    dma_channel_configure(
        dma_rx_chan,
        &c_rx,
        buf,                             // Destino
        &spi_get_hw(g_cfg->spi)->dr,     // Origen (Registro de datos SPI)
        len,                             // Cantidad de bytes
        false                            // No iniciar de inmediato
    );

    // 2. Configuración DMA TX: Envía bytes nulos para forzar el reloj de SPI (Full-Duplex)
    dma_channel_config c_tx = dma_channel_get_default_config(dma_tx_chan);
    channel_config_set_transfer_data_size(&c_tx, DMA_SIZE_8);
    channel_config_set_read_increment(&c_tx, false);  // Dirección fija (byte dummy constante)
    channel_config_set_write_increment(&c_tx, false); // Dirección fija (registro SPI DR)
    channel_config_set_dreq(&c_tx, dreq_tx);

    dma_channel_configure(
        dma_tx_chan,
        &c_tx,
        &spi_get_hw(g_cfg->spi)->dr,     // Destino
        &dma_dummy_byte,                 // Origen
        len,                             // Cantidad de bytes
        false                            // No iniciar de inmediato
    );

    // Disparar ambos canales en simultáneo usando una máscara de bits
    dma_start_channel_mask((1u << dma_rx_chan) | (1u << dma_tx_chan));

    // RX termina cuando llegaron todos los bytes, pero eso no garantiza por
    // si solo que el DMA TX haya cerrado su contador ni que el periférico SPI
    // haya salido de BUSY. No liberar CS hasta completar ambos lados.
    dma_channel_wait_for_finish_blocking(dma_rx_chan);
    dma_channel_wait_for_finish_blocking(dma_tx_chan);
    while (spi_is_busy(g_cfg->spi)) {
        tight_loop_contents();
    }

    gpio_put(g_cfg->pin_cs, 1);
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t elapsed_us = time_us_32() - diag_start_us;
    ++g_acquisition_diag.spi_read_calls;
    g_acquisition_diag.spi_read_total_us += elapsed_us;
    if (elapsed_us > g_acquisition_diag.spi_read_max_us) g_acquisition_diag.spi_read_max_us = elapsed_us;
#endif
}

void mpu_read_accel_raw(int16_t *output) {
    uint8_t raw[6];
    mpu_read(MPU_REG_ACCEL_XOUT_H, raw, 6); // Lectura por DMA
    mpu_decode_raw(raw, output);
}

void mpu_read_gyro_raw(int16_t *output) {
    uint8_t raw[6];
    // Los registros de velocidad angular comienzan en 0x43 (GYRO_XOUT_H)
    mpu_read(MPU_REG_GYRO_XOUT_H, raw, 6); // Lectura por DMA
    mpu_decode_raw(raw, output);
}

void mpu_get_last_gyro_raw(int16_t *output) {
    for (int i = 0; i < 3; ++i) {
        output[i] = g_last_gyro_raw[i];
    }
}

void mpu_read_accel_fixed(q16_16 *output) {
    int16_t raw[3];
    mpu_read_accel_raw(raw);
    mpu_accel_to_fixed(raw, output);
}

void mpu_read_gyro_fixed(q16_16 *output) {
    int16_t raw[3];
    mpu_read_gyro_raw(raw);
    mpu_gyro_to_fixed(raw, output);
}

void mpu_read_imu_fixed(q16_16 *accel_output, q16_16 *gyro_output) {
    // Acelerometro, temperatura y giroscopio son registros contiguos: una sola
    // rafaga cuesta la mitad de tiempo de bus que dos lecturas separadas, y
    // ademas las dos mitades pertenecen a la misma muestra del sensor.
    uint8_t raw[14];
    mpu_read(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw));

    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    mpu_decode_raw(raw, accel_raw);
    mpu_decode_raw(&raw[8], gyro_raw); // los bytes 6 y 7 son la temperatura

    mpu_accel_to_fixed(accel_raw, accel_output);
    mpu_gyro_to_fixed(gyro_raw, gyro_output);
}

// ---- Promediado de muestras ----
// Con el DLPF puenteado el sensor entrega 8 kHz y el bucle corre a menos: se
// promedian las muestras crudas de cada ciclo (el promedio atenua lo que de
// otro modo se plegaria por debajo de Nyquist). El acelerometro solo se lee en
// la ultima muestra del grupo: se actualiza a 1 kHz y no hace falta mas.
static int32_t g_gyro_sum[3];
static int32_t g_accel_sum[3];
static uint8_t g_accel_count;
static int16_t g_accel_last[3];
static float g_avg_gyro[3];   // último promedio, en ejes del sensor y sin sesgo restado
static uint8_t g_sum_count;
/* Monotonic index of FIFO packets consumed since FIFO initialization. */
static uint32_t g_fifo_sample_sequence;

void __not_in_flash_func(mpu_accumulate_gyro)(void) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t diag_start_us = time_us_32();
#endif
    uint8_t raw[6];
    int16_t gyro_raw[3];
    mpu_read(MPU_REG_GYRO_XOUT_H, raw, sizeof(raw));
    mpu_decode_raw(raw, gyro_raw);
    for (int i = 0; i < 3; ++i) g_gyro_sum[i] += gyro_raw[i];
    ++g_sum_count;
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t elapsed_us = time_us_32() - diag_start_us;
    ++g_acquisition_diag.gyro_accumulate_calls;
    g_acquisition_diag.gyro_accumulate_total_us += elapsed_us;
    if (elapsed_us > g_acquisition_diag.gyro_accumulate_max_us) g_acquisition_diag.gyro_accumulate_max_us = elapsed_us;
#endif
}

void __not_in_flash_func(mpu_accumulate_imu)(void) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t diag_start_us = time_us_32();
#endif
    uint8_t raw[14];
    int16_t gyro_raw[3];
    mpu_read(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw));
    mpu_decode_raw(raw, g_accel_last);
    mpu_decode_raw(&raw[8], gyro_raw);   // los bytes 6 y 7 son la temperatura
    for (int i = 0; i < 3; ++i) {
        g_gyro_sum[i] += gyro_raw[i];
        g_accel_sum[i] += g_accel_last[i];
    }
    ++g_accel_count;
    ++g_sum_count;
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t elapsed_us = time_us_32() - diag_start_us;
    ++g_acquisition_diag.imu_accumulate_calls;
    g_acquisition_diag.imu_accumulate_total_us += elapsed_us;
    if (elapsed_us > g_acquisition_diag.imu_accumulate_max_us) g_acquisition_diag.imu_accumulate_max_us = elapsed_us;
#endif
}

void __not_in_flash_func(mpu_take_averaged_imu_fixed)(q16_16 *accel_output, q16_16 *gyro_output) {
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t diag_start_us = time_us_32();
#endif
    // El productor es la ISR DRDY. Tomar y limpiar los acumuladores bajo una
    // sección crítica corta evita perder incrementos durante el snapshot.
    int32_t gyro_sum[3];
    int32_t accel_sum[3];
    uint32_t irq_state = save_and_disable_interrupts();
    const uint8_t sample_count = g_sum_count ? g_sum_count : 1u;
    const uint8_t accel_sample_count = g_accel_count ? g_accel_count : 1u;
    for (int i = 0; i < 3; ++i) {
        gyro_sum[i] = g_gyro_sum[i];
        accel_sum[i] = g_accel_sum[i];
        g_gyro_sum[i] = 0;
        g_accel_sum[i] = 0;
    }
    g_sum_count = 0u;
    g_accel_count = 0u;
    restore_interrupts(irq_state);

    const float inv_n = 1.0f / (float)sample_count;
    const float inv_sensitivity = (1.0f / g_gyro_sensitivity) * DEG_TO_RAD_F;
    const float avg_x = (float)gyro_sum[1] * inv_n;
    const float avg_y = (float)gyro_sum[0] * inv_n;
    const float avg_z = (float)gyro_sum[2] * inv_n;
    g_avg_gyro[0] = avg_y;
    g_avg_gyro[1] = avg_x;
    g_avg_gyro[2] = avg_z;
    g_last_gyro_raw[0] = (int16_t)(-avg_x);
    g_last_gyro_raw[1] = (int16_t)(-avg_y);
    g_last_gyro_raw[2] = (int16_t)(-avg_z);
    gyro_output[0] = float_to_q16(-(avg_x - g_cal.gyro_bias_lsb[1]) * inv_sensitivity);
    gyro_output[1] = float_to_q16(-(avg_y - g_cal.gyro_bias_lsb[0]) * inv_sensitivity);
    gyro_output[2] = float_to_q16(-(avg_z - g_cal.gyro_bias_lsb[2]) * inv_sensitivity);
    for (int i = 0; i < 3; ++i)
        g_accel_last[i] = (int16_t)(accel_sum[i] / accel_sample_count);
    mpu_accel_to_fixed(g_accel_last, accel_output);

#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t elapsed_us = time_us_32() - diag_start_us;
    ++g_acquisition_diag.convert_calls;
    g_acquisition_diag.convert_total_us += elapsed_us;
    if (elapsed_us > g_acquisition_diag.convert_max_us) g_acquisition_diag.convert_max_us = elapsed_us;
#endif
}

void mpu_acquisition_diag_reset(void)
{
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    g_acquisition_diag = (mpu_acquisition_diag_t){0};
#endif
}

void mpu_acquisition_diag_get(mpu_acquisition_diag_t *out)
{
    if (out == NULL) return;
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    *out = g_acquisition_diag;
#else
    *out = (mpu_acquisition_diag_t){0};
#endif
}

// ---- Calibración del sesgo del giroscopio ----
// Antes de estimar el bias se exige estabilidad sostenida en ventanas cortas.
// Esto descarta transitorios de alimentación/inicialización y movimientos al
// conectar la batería sin depender del estado del receptor.
#define CAL_BLOCKS 10u

static struct {
    uint16_t count, max_spread;
    uint8_t good_blocks;
    float g_sum[3], g_sq[3], a_min[3], a_max[3];
    float g_min[3], g_max[3];
} cal_settle;
static bool cal_settling;

static void cal_settle_reset_window(void) {
    cal_settle.count = 0u;
    for (int i = 0; i < 3; ++i) {
        cal_settle.g_sum[i] = 0.0f;
        cal_settle.g_sq[i] = 0.0f;
        cal_settle.g_min[i] = 1.0e9f;
        cal_settle.g_max[i] = -1.0e9f;
        cal_settle.a_min[i] = 1.0e9f;
        cal_settle.a_max[i] = -1.0e9f;
    }
}

static bool cal_settle_feed(const float gyro[3], const int16_t accel[3]) {
    ++cal_settle.count;
    for (int i = 0; i < 3; ++i) {
        const float g = gyro[i];
        const float a = (float)accel[i];
        cal_settle.g_sum[i] += g;
        cal_settle.g_sq[i] += g * g;
        if (g < cal_settle.g_min[i]) cal_settle.g_min[i] = g;
        if (g > cal_settle.g_max[i]) cal_settle.g_max[i] = g;
        if (a < cal_settle.a_min[i]) cal_settle.a_min[i] = a;
        if (a > cal_settle.a_max[i]) cal_settle.a_max[i] = a;
    }

    if (cal_settle.count < GYRO_CALIBRATION_SETTLE_BLOCK_SAMPLES)
        return false;

    bool stable = true;
    const float inv_n = 1.0f / (float)cal_settle.count;
    for (int i = 0; i < 3; ++i) {
        const float mean = cal_settle.g_sum[i] * inv_n;
        float variance = cal_settle.g_sq[i] * inv_n - mean * mean;
        if (variance < 0.0f) variance = 0.0f;
        const float spread = cal_settle.g_max[i] - cal_settle.g_min[i];
        const float accel_spread = cal_settle.a_max[i] - cal_settle.a_min[i];
        if (spread > (float)cal_settle.max_spread ||
            sqrtf(variance) > GYRO_CALIBRATION_MAX_STD_LSB ||
            accel_spread > ACCEL_CALIBRATION_MAX_DRIFT_G * ACCEL_SENSITIVITY_LSB_PER_G)
            stable = false;
    }

    if (stable) {
        if (cal_settle.good_blocks < GYRO_CALIBRATION_SETTLE_REQUIRED_BLOCKS)
            ++cal_settle.good_blocks;
    } else {
        cal_settle.good_blocks = 0u;
    }
    cal_settle_reset_window();
    return cal_settle.good_blocks >= GYRO_CALIBRATION_SETTLE_REQUIRED_BLOCKS;
}

static struct {
    uint16_t target, count, block_len, max_spread;
    double g_sum[3], g_sq[3], a_sum[3];
    float g_min[3], g_max[3];
    float g_block[3], a_block[3];
    float g_block_min[3], g_block_max[3], a_block_min[3], a_block_max[3];
} cs;

void mpu_cal_start(uint16_t samples, uint16_t max_spread_lsb) {
    cs.target = samples < CAL_BLOCKS ? CAL_BLOCKS : samples - samples % CAL_BLOCKS;
    cs.block_len = cs.target / CAL_BLOCKS;
    cs.max_spread = max_spread_lsb;
    cs.count = 0;
    cal_settle.good_blocks = 0u;
    cal_settle.max_spread = max_spread_lsb;
    cal_settle_reset_window();
    cal_settling = true;
    for (int i = 0; i < 3; ++i) {
        cs.g_sum[i] = cs.g_sq[i] = cs.a_sum[i] = 0.0;
        cs.g_min[i] = cs.g_block_min[i] = cs.a_block_min[i] = 1e9f;
        cs.g_max[i] = cs.g_block_max[i] = cs.a_block_max[i] = -1e9f;
        cs.g_block[i] = cs.a_block[i] = 0.0f;
    }
}

static mpu_cal_status_t cal_add(const float gyro[3], const int16_t accel[3]) {
    if (cs.target == 0) return MPU_CAL_RUNNING;   // falta mpu_cal_start()

    ++cs.count;
    for (int i = 0; i < 3; ++i) {
        const float g = gyro[i];
        cs.g_sum[i] += g;
        cs.g_sq[i] += (double)g * g;
        cs.a_sum[i] += accel[i];
        if (g < cs.g_min[i]) cs.g_min[i] = g;
        if (g > cs.g_max[i]) cs.g_max[i] = g;
        cs.g_block[i] += g;
        cs.a_block[i] += accel[i];
        if (cs.count % cs.block_len == 0) {
            const float gm = cs.g_block[i] / cs.block_len;
            const float am = cs.a_block[i] / cs.block_len;
            if (gm < cs.g_block_min[i]) cs.g_block_min[i] = gm;
            if (gm > cs.g_block_max[i]) cs.g_block_max[i] = gm;
            if (am < cs.a_block_min[i]) cs.a_block_min[i] = am;
            if (am > cs.a_block_max[i]) cs.a_block_max[i] = am;
            cs.g_block[i] = cs.a_block[i] = 0.0f;
        }
    }
    if (cs.count < cs.target) return MPU_CAL_RUNNING;

    bool motion = false, rotation = false, accel_bad = false;
    float norm_sq = 0.0f;
    for (int i = 0; i < 3; ++i) {
        const double mean = cs.g_sum[i] / cs.count;
        double var = cs.g_sq[i] / cs.count - mean * mean;
        if (var < 0.0) var = 0.0;
        g_cal.gyro_mean_lsb[i] = (float)mean;
        g_cal.gyro_std_lsb[i] = sqrtf((float)var);
        g_cal.gyro_spread_lsb[i] = (int32_t)(cs.g_max[i] - cs.g_min[i]);
        g_cal.accel_mean_lsb[i] = (float)(cs.a_sum[i] / cs.count);

        if (g_cal.gyro_spread_lsb[i] > (int32_t)cs.max_spread ||
            g_cal.gyro_std_lsb[i] > GYRO_CALIBRATION_MAX_STD_LSB) motion = true;
        if (fabsf(g_cal.gyro_mean_lsb[i]) > GYRO_CALIBRATION_MAX_BIAS_DPS * g_gyro_sensitivity ||
            cs.g_block_max[i] - cs.g_block_min[i] >
                GYRO_CALIBRATION_MAX_DRIFT_DPS * g_gyro_sensitivity) rotation = true;
        if (cs.a_block_max[i] - cs.a_block_min[i] >
                ACCEL_CALIBRATION_MAX_DRIFT_G * ACCEL_SENSITIVITY_LSB_PER_G) accel_bad = true;
        const float a_g = g_cal.accel_mean_lsb[i] / ACCEL_SENSITIVITY_LSB_PER_G;
        norm_sq += a_g * a_g;
    }
    if (norm_sq < ACCEL_CALIBRATION_MIN_G * ACCEL_CALIBRATION_MIN_G ||
        norm_sq > ACCEL_CALIBRATION_MAX_G * ACCEL_CALIBRATION_MAX_G) accel_bad = true;
    g_cal.samples = cs.count;
    cs.target = 0;

    // Un intento rechazado no toca el sesgo ni la validez anteriores.
    if (motion) return MPU_CAL_FAIL_MOTION;
    if (rotation) return MPU_CAL_FAIL_ROTATION;
    if (accel_bad) return MPU_CAL_FAIL_ACCEL;

    for (int i = 0; i < 3; ++i) g_cal.gyro_bias_lsb[i] = g_cal.gyro_mean_lsb[i];
    g_cal.valid = true;
    return MPU_CAL_OK;
}

mpu_cal_status_t mpu_cal_feed(void) {
    if (cal_settling) {
        if (cal_settle_feed(g_avg_gyro, g_accel_last)) {
            cal_settling = false;
            /* La muestra que cierra el asentamiento se descarta. */
        }
        return MPU_CAL_RUNNING;
    }
    return cal_add(g_avg_gyro, g_accel_last);
}

bool mpu_calibrate(uint16_t samples, uint16_t max_spread_lsb) {
    if (samples == 0) {
        return false;
    }
    mpu_cal_start(samples, max_spread_lsb);
    cal_settling = false; /* La API bloqueante adquiere su propia ventana. */
    mpu_cal_status_t status;
    do {
        int16_t gyro_raw[3], accel[3];
        mpu_read_gyro_raw(gyro_raw);
        mpu_read_accel_raw(accel);
        const float gyro[3] = { gyro_raw[0], gyro_raw[1], gyro_raw[2] };
        status = cal_add(gyro, accel);
        sleep_ms(GYRO_CALIBRATION_SAMPLE_MS);
    } while (status == MPU_CAL_RUNNING);
    return status == MPU_CAL_OK;
}

const mpu_calibration_t *mpu_get_calibration(void) {
    return &g_cal;
}

bool mpu_set_gyro_sensitivity(float lsb_per_dps) {
    if (!mpu_gyro_sensitivity_in_band(lsb_per_dps, g_gyro_fs_dps)) {
        return false;
    }
    g_gyro_sensitivity = lsb_per_dps;
    return true;
}

float mpu_get_gyro_sensitivity(void) {
    return g_gyro_sensitivity;
}

bool mpu_set_gyro_full_scale(uint16_t full_scale_dps) {
    if (full_scale_dps != 250 && full_scale_dps != 500 &&
        full_scale_dps != 1000 && full_scale_dps != 2000) {
        return false;
    }

    g_gyro_fs_dps = full_scale_dps;
    mpu_write(MPU_REG_GYRO_CONFIG, mpu_gyro_fs_bits(g_gyro_fs_dps));
    g_gyro_sensitivity = mpu_gyro_nominal_sensitivity(g_gyro_fs_dps);

    // El sesgo estaba expresado en LSB de la escala anterior.
    for (int i = 0; i < 3; ++i) {
        g_cal.gyro_bias_lsb[i] = 0.0f;
    }
    g_cal.valid = false;
    cs.target = 0;   // descartar un intento a medias en la escala anterior
    return true;
}

uint16_t mpu_get_gyro_full_scale(void) {
    return g_gyro_fs_dps;
}

float mpu_get_nominal_gyro_sensitivity(void) {
    return mpu_gyro_nominal_sensitivity(g_gyro_fs_dps);
}

void mpu_enable_fifo(void)
{
    /* FIFO_EN = 0x78 habilita ACCEL_X/Y/Z y GYRO_X/Y/Z, sin temperatura.
     * Cada paquete FIFO contiene 12 bytes: accel (6) + gyro (6).
     * USER_CTRL bit 6 habilita el acceso al FIFO por SPI. */
    mpu_write(MPU_REG_FIFO_EN, 0x78u);
    mpu_write(MPU_REG_USER_CTRL, 0x44u); /* FIFO_EN + FIFO_RST */
    mpu_write(MPU_REG_USER_CTRL, 0x40u); /* FIFO_EN */
    g_gyro_sum[0] = g_gyro_sum[1] = g_gyro_sum[2] = 0;
    g_accel_sum[0] = g_accel_sum[1] = g_accel_sum[2] = 0;
    g_sum_count = 0u;
    g_accel_count = 0u;
    g_fifo_sample_sequence = 0u;
}

uint8_t __not_in_flash_func(mpu_fifo_accumulate_samples)(uint8_t max_samples,
                                    bool *more_samples,
                                    bool *overflowed,
                                    uint8_t *available_samples,
                                    uint32_t *first_sample_sequence,
                                    uint32_t *fifo_count_midpoint_us)
{
    if (more_samples != NULL) *more_samples = false;
    if (overflowed != NULL) *overflowed = false;
    if (available_samples != NULL) *available_samples = 0u;
    if (fifo_count_midpoint_us != NULL) *fifo_count_midpoint_us = 0u;
    if (max_samples == 0u) return 0u;

    /* FIFO_COUNT es la fuente autoritativa de ocupación. No se usa
     * INT_STATUS.FIFO_OFLOW_INT como disparador: hay variantes MPU en las que
     * ese bit puede quedar permanentemente activo aunque el FIFO no esté lleno.
     * El MPU-6500/9250/9255 tiene 512 bytes de FIFO. */
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    const uint32_t stage_us = time_us_32();
#endif
    uint8_t count_raw[2] = {0u, 0u};
#if IMU_DIAG_AGE_ENABLED || IMU_DIAG_LOOP_ENABLED
    const uint32_t fifo_count_read_start_us = time_us_32();
#endif
    /* Leer H primero enclava ambos bytes de FIFO_COUNT. */
    mpu_read(MPU_REG_FIFO_COUNT_H, count_raw, 2u);
#if IMU_DIAG_AGE_ENABLED || IMU_DIAG_LOOP_ENABLED
    const uint32_t fifo_count_read_end_us = time_us_32();
    if (fifo_count_midpoint_us != NULL) {
        *fifo_count_midpoint_us = fifo_count_read_start_us +
            ((fifo_count_read_end_us - fifo_count_read_start_us) / 2u);
    }
#else
    (void)fifo_count_midpoint_us;
#endif
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    g_acquisition_diag.fifo_count_total_us += time_us_32() - stage_us;
    ++g_acquisition_diag.fifo_count_calls;
#endif
    const uint16_t fifo_bytes =
        (uint16_t)(((uint16_t)count_raw[0] << 8) | count_raw[1]);
    const uint16_t available_total = fifo_bytes / MPU_FIFO_PACKET_SIZE;

    /* FIFO_COUNT mide bytes realmente almacenados. Si alcanzó la capacidad,
     * hubo pérdida/reescritura de muestras: descartar FIFO y promedio parcial.
     * Un bit de estado aislado no basta para afirmar que ocurrió overflow. */
    if (fifo_bytes >= MPU_FIFO_CAPACITY_BYTES) {
        if (available_samples != NULL) {
            *available_samples = (uint8_t)(
                available_total > 255u ? 255u : available_total);
        }
        mpu_write(MPU_REG_USER_CTRL, 0x44u);
        mpu_write(MPU_REG_USER_CTRL, 0x40u);
        g_gyro_sum[0] = g_gyro_sum[1] = g_gyro_sum[2] = 0;
        g_accel_sum[0] = g_accel_sum[1] = g_accel_sum[2] = 0;
        g_sum_count = 0u;
        g_accel_count = 0u;
        if (overflowed != NULL) *overflowed = true;
        return 0u;
    }
#if CONTROL_LOOP_DIAGNOSTIC_MODE
    if (available_total == 0u) {
        ++g_acquisition_diag.fifo_empty_calls;
        if (fifo_bytes > g_acquisition_diag.fifo_empty_max_bytes)
            g_acquisition_diag.fifo_empty_max_bytes = fifo_bytes;
    }
#endif
    if (available_samples != NULL)
        *available_samples = (uint8_t)(available_total > 255u ? 255u : available_total);
    uint16_t available = available_total;
    if (available > max_samples) available = max_samples;
    /* mpu_read() accepts an 8-bit transfer length: 18 complete packets fit
     * in one 252-byte SPI/DMA burst. The public caller normally requests 4. */
    if (available > 18u) available = 18u;

    if (available != 0u) {
        if (first_sample_sequence != NULL)
            *first_sample_sequence = g_fifo_sample_sequence;
        uint8_t raw[18u * MPU_FIFO_PACKET_SIZE];
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        stage_us = time_us_32();
#endif
        mpu_read(MPU_REG_FIFO_R_W, raw, (uint8_t)(available * MPU_FIFO_PACKET_SIZE));
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        g_acquisition_diag.fifo_data_total_us += time_us_32() - stage_us;
        ++g_acquisition_diag.fifo_data_calls;
        stage_us = time_us_32();
#endif
        for (uint16_t sample = 0u; sample < available; ++sample) {
            const uint8_t *packet = &raw[sample * MPU_FIFO_PACKET_SIZE];
            int16_t gyro_raw[3];
            mpu_decode_raw(packet, g_accel_last);
            mpu_decode_raw(&packet[6], gyro_raw); /* temperatura no incluida en FIFO_EN */
            for (uint8_t axis = 0u; axis < 3u; ++axis) {
                g_gyro_sum[axis] += gyro_raw[axis];
                g_accel_sum[axis] += g_accel_last[axis];
            }
            ++g_accel_count;
            ++g_sum_count;
            ++g_fifo_sample_sequence;
        }
#if CONTROL_LOOP_DIAGNOSTIC_MODE
        g_acquisition_diag.fifo_decode_total_us += time_us_32() - stage_us;
        g_acquisition_diag.fifo_packets += available;
#endif
    }

    if (more_samples != NULL) {
        *more_samples = available_total > available;
    }
    return (uint8_t)available;
}

void mpu_enable_drdy(void) {
    // 1. Asegurar que el sensor está despierto (reloj interno automático)
    mpu_write(MPU_REG_PWR_MGMT_1, 0x01);
    
    // 2. Habilitar la interrupción Data Ready en el sensor
    mpu_write(MPU_REG_INT_ENABLE, 0x01); 
}