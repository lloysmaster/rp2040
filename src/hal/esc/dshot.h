#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>

/* Aqui vive el define DSHOT_DEBUG (descomentarlo en debugConfig.h), o bien
 * -DDSHOT_DEBUG desde CMake. */
#include "config/debugConfig.h"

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
#ifndef DSHOT_BIDIRECTIONAL
#define DSHOT_BIDIRECTIONAL 1
#endif

#if (DSHOT_BIDIRECTIONAL != 0) && (DSHOT_BIDIRECTIONAL != 1)
#error "DSHOT_BIDIRECTIONAL debe ser 0 o 1"
#endif

/* Ralentí armado y mínimo del mixer. 48 es throttle cero: 158 es ~5,5 %.
 * Con menos, un motor puede no arrancar o frenarse en vuelo. */
#define DSHOT_MIN_THROTTLE       158u
#define DSHOT_MAX_THROTTLE       2047u

#define DSHOT_CMD_MOTOR_STOP     0u
#define DSHOT_CMD_BEEP1          1u
#define DSHOT_CMD_BEEP2          2u
#define DSHOT_CMD_BEEP3          3u
#define DSHOT_CMD_BEEP4          4u
#define DSHOT_CMD_BEEP5          5u
#define DSHOT_CMD_ESC_INFO       6u
#define DSHOT_CMD_SAVE_SETTINGS  12u
#define DSHOT_CMD_RESET          13u

/* MT2204 = 12N14P -> 14 polos. Si este valor esta mal, el filtro RPM cae en la
 * frecuencia equivocada (por ejemplo al doble o a la mitad del pico real). */
#ifndef DSHOT_MOTOR_POLE_COUNT
#define DSHOT_MOTOR_POLE_COUNT 14u
#endif

/* Reloj del PIO en bidireccional. Los ciclos por bit estan en dshot.pio. */
#define DSHOT_BIDIR_PIO_CLOCK_HZ 12000000u

bool dshot_init(uint32_t base_pin);
void dshot_deinit(void);

bool dshot_set_throttle(uint8_t motor, uint16_t throttle);
bool dshot_send_raw_packet(uint8_t motor, uint16_t packet_value, bool telemetry);
bool dshot_send_command(uint16_t command);

bool dshot_arm(void);
bool dshot_disarm(void);
bool dshot_is_armed(void);

bool dshot_get_erpm(uint8_t motor, uint32_t *erpm);
bool dshot_get_rpm(uint8_t motor, uint32_t *rpm);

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