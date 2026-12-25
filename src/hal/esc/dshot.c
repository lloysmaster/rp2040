#include "dshot.h"

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"

#include "dshot.pio.h"

#if (DSHOT_MOTOR_POLE_COUNT < 2u) || ((DSHOT_MOTOR_POLE_COUNT & 1u) != 0u)
#error "DSHOT_MOTOR_POLE_COUNT debe ser un numero par >= 2"
#endif

#if DSHOT_BIDIRECTIONAL
    #define DSHOT_PROGRAM         dshot_program
    #define DSHOT_PROGRAM_CONFIG  dshot_program_get_default_config
#else
    #define DSHOT_PROGRAM         dshot_unidir_program
    #define DSHOT_PROGRAM_CONFIG  dshot_unidir_program_get_default_config
#endif

#define DSHOT_MOTOR_COUNT       4u
#define DSHOT_FRAME_BITS        16u
#define DSHOT_GCR_BITS          20u

#if DSHOT_BIDIRECTIONAL
    #define DSHOT_ACTIVE_PIO_CLOCK_HZ DSHOT_BIDIR_PIO_CLOCK_HZ
#else
    #define DSHOT_ACTIVE_PIO_CLOCK_HZ DSHOT_PIO_CLOCK_HZ
#endif

static PIO s_pio = pio0;
static int s_sm[DSHOT_MOTOR_COUNT] = { -1, -1, -1, -1 };
static uint s_offset;
static bool s_program_loaded;
static bool s_initialized;
static bool s_armed;

#if IMU_DIAG_LOOP_ENABLED || IMU_DIAG_DSHOT_ENABLED
static dshot_diag_timing_t s_diag_last_timing;
static dshot_rx_diag_timing_t s_diag_last_rx_timing;
void dshot_diag_get_last_timing(dshot_diag_timing_t *timing)
{
    if (timing != NULL) *timing = s_diag_last_timing;
}
void dshot_diag_get_last_rx_timing(dshot_rx_diag_timing_t *timing)
{
    if (timing != NULL) *timing = s_diag_last_rx_timing;
}
#endif

typedef enum {
    DSHOT_SEQUENCE_IDLE = 0,
    DSHOT_SEQUENCE_STARTUP,
    DSHOT_SEQUENCE_ARM,
    DSHOT_SEQUENCE_DISARM
} dshot_sequence_state_t;

static dshot_sequence_state_t s_sequence_state;
static uint8_t s_sequence_repeats;
static uint32_t s_sequence_next_us;

#if DSHOT_BIDIRECTIONAL
/* ---- Estado necesario para volar ---- */
static uint32_t s_rx_raw[DSHOT_MOTOR_COUNT];
static bool s_rx_valid[DSHOT_MOTOR_COUNT];

/* Respuesta del ESC sobremuestreada: 4 palabras x 32 muestras, 4 muestras por
 * celda GCR. La muestra 0 es el bit 0 de la palabra 0. */
#define DSHOT_RX_WORDS 4u

/* Polaridad del GCR: se autodetecta votando y, una vez clara, se fija para no
 * decodificar dos veces cada trama (4 motores x cada ciclo de control). */
static uint32_t s_pol_votes[2];                     /* [0]=toggle->0, [1]=toggle->1 */
static int8_t   s_pol_locked = -1;                  /* -1 = aun sin decidir */
#define DSHOT_POL_LOCK_MIN_VOTES 64u
#define DSHOT_POL_LOCK_RATIO     16u

#ifdef DSHOT_DEBUG
/* ---- Solo diagnostico ---- */
static uint32_t s_valid_count[DSHOT_MOTOR_COUNT];
static uint32_t s_invalid_count[DSHOT_MOTOR_COUNT];
static uint32_t s_rx_valid_raw[DSHOT_MOTOR_COUNT];
static uint16_t s_rx_valid_data[DSHOT_MOTOR_COUNT];
static bool s_rx_has_valid_telemetry[DSHOT_MOTOR_COUNT];
#define DSHOT_RX_CAPTURE_COUNT 16u
static uint32_t s_rx_capture[DSHOT_MOTOR_COUNT][DSHOT_RX_CAPTURE_COUNT];
static uint8_t s_rx_capture_index[DSHOT_MOTOR_COUNT];
static uint32_t s_rx_samples[DSHOT_MOTOR_COUNT][DSHOT_RX_WORDS];
static uint32_t s_short_count[DSHOT_MOTOR_COUNT];   /* respuesta incompleta */
static uint32_t s_frame_fail[DSHOT_MOTOR_COUNT];    /* no se pudo recuperar el reloj */
#endif
#endif /* DSHOT_BIDIRECTIONAL */

/*
 * Bidirectional DShot: el CRC de TX va complementado.
 * DShot normal: CRC estandar (sin complementar).
 */
static uint16_t __no_inline_not_in_flash_func(dshot_build_frame)(uint16_t value, bool telemetry)
{
    const uint16_t packet =
        (uint16_t)(((value & 0x07FFu) << 1) | (telemetry ? 1u : 0u));

    uint16_t crc =
        (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0Fu);

#if DSHOT_BIDIRECTIONAL
    crc = (uint16_t)(~crc) & 0x0Fu;
#endif
    return (uint16_t)((packet << 4) | crc);
}

#if DSHOT_BIDIRECTIONAL

/*
 * Recupera las 21 celdas (niveles) de la respuesta a partir de las muestras
 * sobremuestreadas (4 por celda). El reloj de bit se re-sincroniza en CADA
 * flanco: la longitud de cada tramo se redondea a celdas enteras, asi el error
 * de reloj del ESC no se acumula. Devuelve la palabra: bit 20 = primera celda
 * (siempre 0 = linea baja).
 */
static bool __no_inline_not_in_flash_func(dshot_samples_to_levels)(const uint32_t w[DSHOT_RX_WORDS],
                                    uint32_t *levels)
{
    const unsigned total = DSHOT_RX_WORDS * 32u;
    uint32_t transitions[DSHOT_RX_WORDS];
    unsigned pos = 0u;
    unsigned cells = 0u;
    uint32_t level = w[0] & 1u;
    uint32_t out = 0u;

    if (level != 0u) {
        return false;               /* la respuesta debe empezar en bajo */
    }

    /*
     * Marca cada muestra que cambia respecto de la anterior. El bit 0 de
     * cada palabra necesita el ultimo bit de la palabra previa; el bit 0
     * de la primera palabra no representa una transicion util.
     */
    for (unsigned i = 0u; i < DSHOT_RX_WORDS; ++i) {
        transitions[i] = w[i] ^ (w[i] << 1);
        transitions[i] &= ~1u;
        if (i != 0u &&
            ((w[i] & 1u) != ((w[i - 1u] >> 31) & 1u))) {
            transitions[i] |= 1u;
        }
    }

    while (cells < 21u && pos < total) {
        const unsigned first_edge = pos + 1u;
        unsigned edge = total;

        /*
         * Busca el siguiente flanco con operaciones de palabra, evitando
         * volver a leer y comparar cada muestra individualmente.
         */
        for (unsigned word = first_edge >> 5;
             word < DSHOT_RX_WORDS; ++word) {
            const unsigned bit = (word == (first_edge >> 5))
                                     ? (first_edge & 31u)
                                     : 0u;
            const uint32_t candidates = transitions[word] & (0xFFFFFFFFu << bit);
            if (candidates != 0u) {
                edge = (word << 5) + (unsigned)__builtin_ctz(candidates);
                break;
            }
        }

        const unsigned run = edge - pos;
        const bool open_run = edge >= total;
        unsigned n = (run + 2u) / 4u;             /* round(run / 4) */
        if (n == 0u) {
            n = 1u;                               /* glitch corto */
        }
        if (open_run || (cells + n) > 21u) {
            n = 21u - cells;                      /* ultimo tramo */
        }

        for (unsigned i = 0u; i < n; ++i) {
            out = (out << 1) | level;
        }
        cells += n;
        pos = edge;
        level ^= 1u;
    }

    if (cells < 21u) {
        return false;
    }

    *levels = out;
    return true;
}

/*
 * Toma del FIFO PIO las respuestas completas (4 palabras = 128 muestras) y se
 * queda con la ultima. Una respuesta incompleta queda en el FIFO y se descarta
 * al reiniciar la SM.
 */
static uint8_t __no_inline_not_in_flash_func(dshot_drain_rx)(uint8_t motor)
{
    const uint sm = (uint)s_sm[motor];
    uint8_t drained_words = 0u;

    while (pio_sm_get_rx_fifo_level(s_pio, sm) >= DSHOT_RX_WORDS) {
        drained_words = (uint8_t)(drained_words + DSHOT_RX_WORDS);
        uint32_t w[DSHOT_RX_WORDS];
        for (unsigned i = 0; i < DSHOT_RX_WORDS; ++i) {
            w[i] = pio_sm_get(s_pio, sm);
#ifdef DSHOT_DEBUG
            s_rx_samples[motor][i] = w[i];
#endif
        }

#if IMU_DIAG_DSHOT_ENABLED
        const uint32_t levels_start_us = time_us_32();
#endif
        uint32_t raw = 0u;
        if (!dshot_samples_to_levels(w, &raw)) {
#ifdef DSHOT_DEBUG
            ++s_frame_fail[motor];
#endif
            raw = 0u;               /* se contara como invalida al decodificar */
        }
#if IMU_DIAG_DSHOT_ENABLED
        s_diag_last_rx_timing.levels_us += time_us_32() - levels_start_us;
        ++s_diag_last_rx_timing.frames;
#endif

        s_rx_raw[motor] = raw;
        s_rx_valid[motor] = true;

#ifdef DSHOT_DEBUG
        const uint8_t index = s_rx_capture_index[motor];
        s_rx_capture[motor][index] = raw;
        s_rx_capture_index[motor] =
            (uint8_t)((index + 1u) % DSHOT_RX_CAPTURE_COUNT);
#endif
    }
    return drained_words;
}

#endif /* DSHOT_BIDIRECTIONAL */

/*
 * Bidireccional: reinicia la SM para una transaccion nueva. El PIO queda
 * esperando en RX hasta que llegue la respuesta o hasta que esta funcion lo
 * reinicie en el siguiente periodo de control.
 * Unidireccional: la SM queda en bucle esperando (pull block); basta con
 * encolar la trama.
 */
static bool __no_inline_not_in_flash_func(dshot_send_frame_to_sm)(uint8_t motor, uint16_t frame)
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT || s_sm[motor] < 0) {
        return false;
    }

    const uint sm = (uint)s_sm[motor];
#if IMU_DIAG_DSHOT_ENABLED
    uint32_t stage_start_us = time_us_32();
#endif

#if DSHOT_BIDIRECTIONAL
    /* No perder una respuesta que haya terminado desde el ultimo ciclo. */
    const uint8_t drained_words = dshot_drain_rx(motor);
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_timing.rx_drain_us += time_us_32() - stage_start_us;
    s_diag_last_timing.rx_words += drained_words;
    stage_start_us = time_us_32();
#endif
#ifdef DSHOT_DEBUG
    if (pio_sm_get_rx_fifo_level(s_pio, sm) != 0u) {
        ++s_short_count[motor];     /* quedaron palabras sueltas: respuesta cortada */
    }
#endif

    pio_sm_set_enabled(s_pio, sm, false);
    pio_sm_clear_fifos(s_pio, sm);
    pio_sm_restart(s_pio, sm);

    /*
     * El side-set es obligatorio. Dejamos el latch alto mientras saltamos
     * al comienzo; el primer SET PINDIRS del programa toma el bus.
     */
    pio_sm_exec(s_pio, sm,
                pio_encode_jmp(s_offset) | pio_encode_sideset(1, 1));

    pio_sm_set_enabled(s_pio, sm, true);
#endif
#if IMU_DIAG_DSHOT_ENABLED
#if DSHOT_BIDIRECTIONAL
    s_diag_last_timing.sm_setup_us += time_us_32() - stage_start_us;
#endif
    const uint32_t tx_level = pio_sm_get_tx_fifo_level(s_pio, sm);
    if (tx_level > s_diag_last_timing.tx_fifo_level)
        s_diag_last_timing.tx_fifo_level = tx_level;
    stage_start_us = time_us_32();
#endif
    pio_sm_put_blocking(s_pio, sm, (uint32_t)frame << 16);
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_timing.tx_put_us += time_us_32() - stage_start_us;
#endif
    return true;
}

void __no_inline_not_in_flash_func(dshot_service)(void)
{
    if (!s_initialized || s_sequence_state == DSHOT_SEQUENCE_IDLE) {
        return;
    }

    const uint32_t now = time_us_32();
    if (s_sequence_repeats != 0u &&
        (int32_t)(now - s_sequence_next_us) < 0) {
        return;
    }

    const uint16_t stop_frame = dshot_build_frame(0u, false);
    for (uint8_t motor = 0u; motor < DSHOT_MOTOR_COUNT; ++motor) {
        if (!dshot_send_frame_to_sm(motor, stop_frame)) {
            s_sequence_state = DSHOT_SEQUENCE_IDLE;
            s_armed = false;
            return;
        }
    }

    ++s_sequence_repeats;
    const uint8_t repeat_limit =
        (s_sequence_state == DSHOT_SEQUENCE_STARTUP) ? 100u : 5u;
    if (s_sequence_repeats >= repeat_limit) {
        const dshot_sequence_state_t completed = s_sequence_state;
        s_sequence_state = DSHOT_SEQUENCE_IDLE;
        s_armed = (completed == DSHOT_SEQUENCE_ARM);
        return;
    }

    const uint32_t interval_us =
        (s_sequence_state == DSHOT_SEQUENCE_STARTUP) ? 10000u : 20000u;
    s_sequence_next_us = now + interval_us;
}

bool dshot_sequence_busy(void)
{
    return s_sequence_state != DSHOT_SEQUENCE_IDLE;
}

bool dshot_init(uint32_t base_pin)
{
    if (s_initialized) {
        return true;
    }

    /* RP2040: GPIO0..GPIO29; se necesitan cuatro GPIO consecutivos. */
    if (base_pin > 26u) {
        return false;
    }

    s_pio = pio0;

    if (!pio_can_add_program(s_pio, &DSHOT_PROGRAM)) {
        return false;
    }

    s_offset = pio_add_program(s_pio, &DSHOT_PROGRAM);
    s_program_loaded = true;

    for (uint8_t motor = 0; motor < DSHOT_MOTOR_COUNT; ++motor) {
        const uint pin = base_pin + motor;
        const int claimed_sm = pio_claim_unused_sm(s_pio, false);
        if (claimed_sm < 0) {
            dshot_deinit();
            return false;
        }

        s_sm[motor] = claimed_sm;

        pio_gpio_init(s_pio, pin);
#if DSHOT_BIDIRECTIONAL
        gpio_pull_up(pin);      /* reposo en alto */
#else
        gpio_pull_down(pin);    /* reposo en bajo */
#endif

        pio_sm_config cfg = DSHOT_PROGRAM_CONFIG(s_offset);
        sm_config_set_sideset_pins(&cfg, pin);

        /* MSB first para TX; el frame se coloca en los 16 bits altos. */
        sm_config_set_out_shift(&cfg, false, false, DSHOT_FRAME_BITS);

#if DSHOT_BIDIRECTIONAL
        sm_config_set_set_pins(&cfg, pin, 1);
        sm_config_set_in_pins(&cfg, pin);

        /* Sobremuestreo: 32 muestras por palabra, la primera en el bit 0. */
        sm_config_set_in_shift(&cfg, true, true, 32);
#endif

        const float clkdiv =
            (float)clock_get_hz(clk_sys) / (float)DSHOT_ACTIVE_PIO_CLOCK_HZ;
        sm_config_set_clkdiv(&cfg, clkdiv);

        pio_sm_init(s_pio, (uint)claimed_sm, s_offset, &cfg);

#if DSHOT_BIDIRECTIONAL
        /* Estado inicial seguro: salida alta hasta que arranque el PIO. */
        pio_sm_set_pins_with_mask(
            s_pio, (uint)claimed_sm, 1u << pin, 1u << pin);
#else
        /* Estado inicial seguro: salida baja (el programa no toca pindirs). */
        pio_sm_set_pins_with_mask(
            s_pio, (uint)claimed_sm, 0u, 1u << pin);
#endif
        pio_sm_set_consecutive_pindirs(
            s_pio, (uint)claimed_sm, pin, 1, true);

        pio_sm_set_enabled(s_pio, (uint)claimed_sm, true);

#if DSHOT_BIDIRECTIONAL
        s_rx_raw[motor] = 0u;
        s_rx_valid[motor] = false;
#ifdef DSHOT_DEBUG
        s_valid_count[motor] = 0u;
        s_invalid_count[motor] = 0u;
        s_short_count[motor] = 0u;
        s_frame_fail[motor] = 0u;
        s_rx_valid_raw[motor] = 0u;
        s_rx_valid_data[motor] = 0u;
        s_rx_has_valid_telemetry[motor] = false;
        s_rx_capture_index[motor] = 0u;
        for (unsigned i = 0; i < DSHOT_RX_CAPTURE_COUNT; ++i) {
            s_rx_capture[motor][i] = 0u;
        }
        for (unsigned i = 0; i < DSHOT_RX_WORDS; ++i) {
            s_rx_samples[motor][i] = 0u;
        }
#endif
#endif
    }

#if DSHOT_BIDIRECTIONAL
    s_pol_votes[0] = s_pol_votes[1] = 0u;
    s_pol_locked = -1;
#endif

    s_armed = false;
    s_initialized = true;

    /* El burst inicial no bloquea: también se usa al restaurar DShot
     * después del passthrough MSP, con el FIFO del MPU ya activo. */
    s_sequence_state = DSHOT_SEQUENCE_STARTUP;
    s_sequence_repeats = 0u;
    s_sequence_next_us = 0u;
    dshot_service();
    return true;
}

void dshot_deinit(void)
{
    for (uint8_t motor = 0; motor < DSHOT_MOTOR_COUNT; ++motor) {
        if (s_sm[motor] >= 0) {
            pio_sm_set_enabled(s_pio, (uint)s_sm[motor], false);
            pio_sm_clear_fifos(s_pio, (uint)s_sm[motor]);
            pio_sm_unclaim(s_pio, (uint)s_sm[motor]);
            s_sm[motor] = -1;
        }
#if DSHOT_BIDIRECTIONAL
        s_rx_valid[motor] = false;
#endif
    }

    if (s_program_loaded) {
        pio_remove_program(s_pio, &DSHOT_PROGRAM, s_offset);
        s_program_loaded = false;
    }

    s_initialized = false;
    s_armed = false;
    s_sequence_state = DSHOT_SEQUENCE_IDLE;
    s_sequence_repeats = 0u;
    s_sequence_next_us = 0u;
}

bool __no_inline_not_in_flash_func(dshot_send_raw_packet)(uint8_t motor, uint16_t packet_value, bool telemetry)
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT ||
        packet_value > 0x07FFu) {
        return false;
    }

#if IMU_DIAG_DSHOT_ENABLED
    const uint32_t build_start_us = time_us_32();
#endif
    const uint16_t frame = dshot_build_frame(packet_value, telemetry);
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_timing.build_us += time_us_32() - build_start_us;
#endif
    return dshot_send_frame_to_sm(motor, frame);
}

bool __no_inline_not_in_flash_func(dshot_set_throttle)(uint8_t motor, uint16_t throttle)
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT) {
        return false;
    }
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_timing = (dshot_diag_timing_t){0};
    const uint32_t total_start_us = time_us_32();
#endif

    /*
     * En bidireccional, cada trama normal debe solicitar telemetria:
     * main.c consume la respuesta en el siguiente ciclo de control.
     * En DShot unidireccional el bit permanece desactivado.
     */
#if DSHOT_BIDIRECTIONAL
    const bool request_telemetry = true;
#else
    const bool request_telemetry = false;
#endif

    bool sent;
    if (throttle == 0u) {
        sent = dshot_send_raw_packet(
            motor, DSHOT_CMD_MOTOR_STOP, request_telemetry);
    } else {
        if (throttle < DSHOT_MIN_THROTTLE) {
            throttle = DSHOT_MIN_THROTTLE;
        } else if (throttle > DSHOT_MAX_THROTTLE) {
            throttle = DSHOT_MAX_THROTTLE;
        }
        sent = dshot_send_raw_packet(motor, throttle, request_telemetry);
    }
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_timing.total_us = time_us_32() - total_start_us;
#endif
    return sent;
}

bool dshot_arm(void)
{
    if (!s_initialized || s_sequence_state != DSHOT_SEQUENCE_IDLE) {
        return false;
    }

    s_armed = false;
    s_sequence_state = DSHOT_SEQUENCE_ARM;
    s_sequence_repeats = 0u;
    s_sequence_next_us = 0u;
    dshot_service(); /* primera repeticion inmediata */
    return s_sequence_state == DSHOT_SEQUENCE_ARM; /* inicio confirmado */
}

bool dshot_disarm(void)
{
    if (!s_initialized) {
        return false;
    }

    /* Desarmar tiene prioridad y cancela cualquier secuencia de armado. */
    s_armed = false;
    s_sequence_state = DSHOT_SEQUENCE_DISARM;
    s_sequence_repeats = 0u;
    s_sequence_next_us = 0u;
    dshot_service(); /* STOP inmediato; las cuatro repeticiones restantes siguen luego */
    return s_sequence_state == DSHOT_SEQUENCE_DISARM;
}

bool dshot_is_armed(void)
{
    return s_initialized && s_armed;
}

/*
 * Envia una orden DShot a un ESC (o a todos con motor=255) y MOTOR_STOP
 * a los restantes. Betaflight hace esto en cada repeticion del comando.
 */
static bool dshot_send_motor_command_frame(uint8_t motor, uint16_t command)
{
    for (uint8_t output = 0u; output < DSHOT_MOTOR_COUNT; ++output) {
        const uint16_t value =
            (motor == 255u || output == motor) ? command : DSHOT_CMD_MOTOR_STOP;
        if (!dshot_send_raw_packet(output, value, true)) {
            return false;
        }
    }
    return true;
}

/*
 * Comando de diagnóstico audible para comprobar que el ESC recibe DShot
 * commands. Los beacons no requieren diez repeticiones; Betaflight los envía
 * una vez y respeta el tiempo de duración antes de otra orden.
 */
bool dshot_send_program_beep(uint8_t motor, uint8_t command)
{
    if (!s_initialized || s_armed ||
        (motor >= DSHOT_MOTOR_COUNT && motor != 255u) ||
        command < DSHOT_CMD_BEEP1 || command > DSHOT_CMD_BEEP5) {
        return false;
    }

    /* Tiempo idle previo requerido para comandos especiales. */
    for (unsigned repeat = 0u; repeat < 10u; ++repeat) {
        if (!dshot_send_motor_command_frame(255u, DSHOT_CMD_MOTOR_STOP)) {
            return false;
        }
        sleep_ms(1u);
    }

    if (!dshot_send_motor_command_frame(motor, command)) {
        return false;
    }

    /* Evita encadenar otra orden mientras el ESC está reproduciendo el beep. */
    sleep_ms(260u);
    return true;
}

/*
 * Programa direccion persistente (7/8 + SAVE_SETTINGS) o temporal (20/21).
 * Los comandos 20/21 corresponden al selector Normal/Reversed de Betaflight:
 * no escriben flash y se aplican diez veces. El indice 255 programa los cuatro
 * ESC simultaneamente. El llamador garantiza motores detenidos y firmware desarmado.
 */
bool dshot_set_motor_direction(uint8_t motor, uint8_t direction_command, bool save)
{
    if (!s_initialized || s_armed ||
        (motor >= DSHOT_MOTOR_COUNT && motor != 255u) ||
        (direction_command != DSHOT_CMD_SPIN_DIRECTION_1 &&
         direction_command != DSHOT_CMD_SPIN_DIRECTION_2 &&
         direction_command != DSHOT_CMD_SPIN_DIRECTION_NORMAL &&
         direction_command != DSHOT_CMD_SPIN_DIRECTION_REVERSED) ||
        (save && direction_command != DSHOT_CMD_SPIN_DIRECTION_1 &&
         direction_command != DSHOT_CMD_SPIN_DIRECTION_2)) {
        return false;
    }

    /* Garantiza el periodo idle que exigen los ESC antes de comandos especiales. */
    for (unsigned repeat = 0u; repeat < 10u; ++repeat) {
        if (!dshot_send_motor_command_frame(255u, DSHOT_CMD_MOTOR_STOP)) {
            return false;
        }
        sleep_ms(1u);
    }

    for (unsigned repeat = 0u; repeat < 10u; ++repeat) {
        if (!dshot_send_motor_command_frame(motor, direction_command)) {
            return false;
        }
        sleep_ms(1u);
    }

    if (save) {
        for (unsigned repeat = 0u; repeat < 10u; ++repeat) {
            if (!dshot_send_motor_command_frame(motor, DSHOT_CMD_SAVE_SETTINGS)) {
                return false;
            }
            sleep_ms(1u);
        }
        /* El ESC necesita al menos 35 ms para escribir su memoria no volatil. */
        sleep_ms(35u);
    }

    return true;
}

bool dshot_send_command(uint16_t command)
{
    if (!s_initialized || command > 47u) {
        return false;
    }

    for (uint8_t motor = 0; motor < DSHOT_MOTOR_COUNT; ++motor) {
        if (!dshot_send_raw_packet(motor, command, true)) {
            return false;
        }
    }

    return true;
}

#if DSHOT_BIDIRECTIONAL

static int gcr_nibble_to_value(uint32_t gcr)
{
    switch (gcr) {
        case 0x19: return 0x0;
        case 0x1B: return 0x1;
        case 0x12: return 0x2;
        case 0x13: return 0x3;
        case 0x1D: return 0x4;
        case 0x15: return 0x5;
        case 0x16: return 0x6;
        case 0x17: return 0x7;
        case 0x1A: return 0x8;
        case 0x09: return 0x9;
        case 0x0A: return 0xA;
        case 0x0B: return 0xB;
        case 0x1E: return 0xC;
        case 0x0D: return 0xD;
        case 0x0E: return 0xE;
        case 0x0F: return 0xF;
        default:   return -1;
    }
}

/*
 * toggle_is_one = true : GCR 1 = hay transicion entre celdas (estandar).
 * toggle_is_one = false: GCR 1 = NO hay transicion.
 */
static bool gcr_decode(uint32_t raw, bool toggle_is_one, uint16_t *data)
{
    uint32_t transitions = raw ^ (raw >> 1);
    if (!toggle_is_one) {
        transitions = ~transitions;
    }
    transitions &= 0xFFFFFu;

    uint16_t value = 0u;
    for (unsigned nibble_index = 0; nibble_index < 4u; ++nibble_index) {
        const unsigned shift = 15u - (5u * nibble_index);
        const int nibble =
            gcr_nibble_to_value((transitions >> shift) & 0x1Fu);
        if (nibble < 0) {
            return false;
        }
        value = (uint16_t)((value << 4) | (uint16_t)nibble);
    }

    /* CRC: XOR de los cuatro nibbles debe dar 0xF. */
    uint16_t crc_check = (uint16_t)(value ^ (value >> 8));
    crc_check ^= (uint16_t)(crc_check >> 4);
    if ((crc_check & 0x0Fu) != 0x0Fu) {
        return false;
    }

    *data = (uint16_t)(value >> 4);
    return true;
}

static bool __no_inline_not_in_flash_func(dshot_decode_erpm_word)(
    uint8_t motor,
    uint32_t raw,
    uint32_t *erpm)
{
    if (motor >= DSHOT_MOTOR_COUNT || erpm == NULL) {
        return false;
    }

    uint16_t data = 0u;

    if (s_pol_locked >= 0) {
        /* Polaridad ya decidida: una sola decodificacion por trama. */
        if (!gcr_decode(raw, s_pol_locked == 1, &data)) {
            return false;
        }
    } else {
        /*
         * Se prueban las dos polaridades y se vota: con una captura buena la
         * correcta valida casi todas las tramas y la otra ~1/256 por azar.
         * Cuando una gana con claridad se fija y se deja de probar la otra.
         */
        uint16_t d[2] = {0u, 0u};
        const bool ok[2] = {
            gcr_decode(raw, false, &d[0]),
            gcr_decode(raw, true,  &d[1])
        };
        if (ok[0]) { ++s_pol_votes[0]; }
        if (ok[1]) { ++s_pol_votes[1]; }

        const unsigned pol = (s_pol_votes[0] > s_pol_votes[1]) ? 0u : 1u;
        if (s_pol_votes[pol] >= DSHOT_POL_LOCK_MIN_VOTES &&
            s_pol_votes[pol ^ 1u] * DSHOT_POL_LOCK_RATIO <= s_pol_votes[pol]) {
            s_pol_locked = (int8_t)pol;
        }
        if (!ok[pol]) {
            return false;
        }
        data = d[pol];
    }

#ifdef DSHOT_DEBUG
    s_rx_valid_raw[motor] = raw;
    s_rx_valid_data[motor] = data;
    s_rx_has_valid_telemetry[motor] = true;
#endif

    /* Codigo especial: velocidad no disponible/cero. */
    if (data == 0x0FFFu) {
        *erpm = 0u;
        return true;
    }

    const uint32_t mantissa = data & 0x01FFu;
    const uint32_t exponent = (data >> 9) & 0x07u;
    const uint32_t period_us = mantissa << exponent;
    if (period_us == 0u) {
        return false;
    }

    *erpm = 60000000u / period_us;
    return true;
}

bool __no_inline_not_in_flash_func(dshot_get_erpm)(uint8_t motor, uint32_t *erpm)
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT || erpm == NULL) {
        return false;
    }

#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_rx_timing = (dshot_rx_diag_timing_t){0};
    const uint32_t drain_start_us = time_us_32();
#endif
    const uint8_t drained_words = dshot_drain_rx(motor);
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_rx_timing.drain_us = time_us_32() - drain_start_us;
    s_diag_last_rx_timing.words = drained_words;
#endif

    if (!s_rx_valid[motor]) {
        return false;
    }

    const uint32_t raw = s_rx_raw[motor];
    s_rx_valid[motor] = false;

#if IMU_DIAG_DSHOT_ENABLED
    const uint32_t decode_start_us = time_us_32();
#endif
    const bool decoded = dshot_decode_erpm_word(motor, raw, erpm);
#if IMU_DIAG_DSHOT_ENABLED
    s_diag_last_rx_timing.decode_us = time_us_32() - decode_start_us;
#endif
    if (!decoded) {
#ifdef DSHOT_DEBUG
        ++s_invalid_count[motor];
#endif
        return false;
    }

#ifdef DSHOT_DEBUG
    ++s_valid_count[motor];
#endif
    return true;
}

bool __no_inline_not_in_flash_func(dshot_get_rpm)(uint8_t motor, uint32_t *rpm)
{
    if (rpm == NULL) {
        return false;
    }

    uint32_t erpm = 0u;
    if (!dshot_get_erpm(motor, &erpm)) {
        return false;
    }

    *rpm = erpm / (DSHOT_MOTOR_POLE_COUNT / 2u);
    return true;
}

#else /* !DSHOT_BIDIRECTIONAL: sin telemetria */

bool __no_inline_not_in_flash_func(dshot_get_erpm)(uint8_t motor, uint32_t *erpm)
{
    (void)motor;
    (void)erpm;
    return false;
}

bool __no_inline_not_in_flash_func(dshot_get_rpm)(uint8_t motor, uint32_t *rpm)
{
    (void)motor;
    (void)rpm;
    return false;
}

#endif /* DSHOT_BIDIRECTIONAL */

/* =========================================================================
 * Getters de diagnostico (solo con DSHOT_DEBUG)
 * ========================================================================= */
#ifdef DSHOT_DEBUG

#if DSHOT_BIDIRECTIONAL

uint32_t dshot_get_valid_telemetry_count(uint8_t motor)
{
    return (motor < DSHOT_MOTOR_COUNT) ? s_valid_count[motor] : 0u;
}

uint32_t dshot_get_invalid_telemetry_count(uint8_t motor)
{
    return (motor < DSHOT_MOTOR_COUNT) ? s_invalid_count[motor] : 0u;
}

bool dshot_get_rx_capture(
    uint8_t motor,
    uint32_t *buffer,
    uint8_t *count,
    uint8_t *next_index)
{
    if (!s_initialized ||
        motor >= DSHOT_MOTOR_COUNT ||
        buffer == NULL ||
        count == NULL ||
        next_index == NULL) {
        return false;
    }

    dshot_drain_rx(motor);

    for (uint8_t i = 0; i < DSHOT_RX_CAPTURE_COUNT; ++i) {
        buffer[i] = s_rx_capture[motor][i];
    }

    *count = DSHOT_RX_CAPTURE_COUNT;
    *next_index = s_rx_capture_index[motor];
    return true;
}

bool dshot_get_raw_rx(uint8_t motor, uint32_t *raw)
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT || raw == NULL) {
        return false;
    }

    dshot_drain_rx(motor);

    if (!s_rx_valid[motor]) {
        return false;
    }

    *raw = s_rx_raw[motor];
    return true;   /* no se consume: se puede observar repetidamente */
}

bool dshot_get_last_valid_telemetry(
    uint8_t motor,
    uint32_t *raw,
    uint16_t *data)
{
    if (!s_initialized ||
        motor >= DSHOT_MOTOR_COUNT ||
        raw == NULL ||
        data == NULL ||
        !s_rx_has_valid_telemetry[motor]) {
        return false;
    }

    *raw = s_rx_valid_raw[motor];
    *data = s_rx_valid_data[motor];
    return true;
}

bool dshot_get_rx_samples(uint8_t motor, uint32_t out[4])
{
    if (!s_initialized || motor >= DSHOT_MOTOR_COUNT || out == NULL) {
        return false;
    }
    dshot_drain_rx(motor);
    for (unsigned i = 0; i < DSHOT_RX_WORDS; ++i) {
        out[i] = s_rx_samples[motor][i];
    }
    return true;
}

uint32_t dshot_get_short_count(uint8_t motor)
{
    return (motor < DSHOT_MOTOR_COUNT) ? s_short_count[motor] : 0u;
}

uint32_t dshot_get_frame_fail_count(uint8_t motor)
{
    return (motor < DSHOT_MOTOR_COUNT) ? s_frame_fail[motor] : 0u;
}

uint32_t dshot_get_pol_votes(uint8_t toggle_is_one)
{
    return s_pol_votes[toggle_is_one ? 1u : 0u];
}

#else /* !DSHOT_BIDIRECTIONAL */

uint32_t dshot_get_valid_telemetry_count(uint8_t motor)
{
    (void)motor;
    return 0u;
}

uint32_t dshot_get_invalid_telemetry_count(uint8_t motor)
{
    (void)motor;
    return 0u;
}

#endif /* DSHOT_BIDIRECTIONAL */
#endif /* DSHOT_DEBUG */