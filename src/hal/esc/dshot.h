#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>

#include "config/config.h"

/*
 * RP2040 + cuatro ESC en GPIO consecutivos.
 *
 * DSHOT_BIDIRECTIONAL:
 *   1 = Bidirectional DShot, linea invertida y telemetria GCR.
 *   0 = DShot unidireccional, sin telemetria.
 *
 * DSHOT_DEBUG (opcional, por defecto NO definido):
 *   Compila los contadores, capturas crudas y getters de diagnostico de la
 *   telemetria. Sin el, el camino de vuelo no copia ni guarda nada extra.
 */
#define DSHOT_CMD_MOTOR_STOP     0u
#define DSHOT_CMD_BEEP1          1u
#define DSHOT_CMD_BEEP2          2u
#define DSHOT_CMD_BEEP3          3u
#define DSHOT_CMD_BEEP4          4u
#define DSHOT_CMD_BEEP5          5u
#define DSHOT_CMD_ESC_INFO       6u
#define DSHOT_CMD_SPIN_DIRECTION_1 7u
#define DSHOT_CMD_SPIN_DIRECTION_2 8u
#define DSHOT_CMD_SAVE_SETTINGS  12u
#define DSHOT_CMD_RESET          13u
#define DSHOT_CMD_SPIN_DIRECTION_NORMAL   20u
#define DSHOT_CMD_SPIN_DIRECTION_REVERSED 21u

bool dshot_init(uint32_t base_pin);
void dshot_deinit(void);

bool dshot_set_throttle(uint8_t motor, uint16_t throttle);
bool dshot_send_raw_packet(uint8_t motor, uint16_t packet_value, bool telemetry);
bool dshot_send_command(uint16_t command);
/* Programa el sentido persistente de un ESC (comando 7/8 + SAVE_SETTINGS). */
bool dshot_set_motor_direction(uint8_t motor, uint8_t direction_command, bool save);
/* Envia un comando de beep DShot (1..5) a un ESC o a todos (255). */
bool dshot_send_program_beep(uint8_t motor, uint8_t command);

/* Inician secuencias no bloqueantes; dshot_service() debe llamarse periódicamente. */
bool dshot_arm(void);
bool dshot_disarm(void);
void dshot_service(void);
bool dshot_sequence_busy(void);
bool dshot_is_armed(void);

bool dshot_get_erpm(uint8_t motor, uint32_t *erpm);
bool dshot_get_rpm(uint8_t motor, uint32_t *rpm);

#if IMU_DIAG_LOOP_ENABLED || IMU_DIAG_DSHOT_ENABLED
typedef struct {
    uint32_t build_us;
    uint32_t rx_drain_us;
    uint32_t sm_setup_us;
    uint32_t tx_put_us;
    uint32_t total_us;
    uint32_t rx_words;
    uint32_t tx_fifo_level;
} dshot_diag_timing_t;
/* Timing for the most recent dshot_set_throttle() call; diagnostic builds only. */
void dshot_diag_get_last_timing(dshot_diag_timing_t *timing);
typedef struct { uint32_t drain_us, levels_us, decode_us, words, frames; } dshot_rx_diag_timing_t;
void dshot_diag_get_last_rx_timing(dshot_rx_diag_timing_t *timing);
#endif

#ifdef DSHOT_DEBUG
uint32_t dshot_get_valid_telemetry_count(uint8_t motor);
uint32_t dshot_get_invalid_telemetry_count(uint8_t motor);

#if DSHOT_BIDIRECTIONAL
bool     dshot_get_rx_samples(uint8_t motor, uint32_t out[4]);
uint32_t dshot_get_short_count(uint8_t motor);
uint32_t dshot_get_frame_fail_count(uint8_t motor);
uint32_t dshot_get_pol_votes(uint8_t toggle_is_one);
/* Ultima palabra capturada por el PIO, valida o no. */
bool dshot_get_raw_rx(uint8_t motor, uint32_t *raw);

/*
 * Ultima respuesta que supero GCR y CRC.
 * raw: palabra PIO de 21 bits.
 * data: payload de telemetria de 12 bits, sin el CRC.
 */
bool dshot_get_last_valid_telemetry(
    uint8_t motor,
    uint32_t *raw,
    uint16_t *data);
bool dshot_get_rx_capture(
    uint8_t motor,
    uint32_t *buffer,
    uint8_t *count,
    uint8_t *next_index);
#endif /* DSHOT_BIDIRECTIONAL */
#endif /* DSHOT_DEBUG */

#endif