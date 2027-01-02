#ifndef HOST_STUB_PICO_UNIQUE_ID_H
#define HOST_STUB_PICO_UNIQUE_ID_H

#include <stdint.h>

#define PICO_UNIQUE_BOARD_ID_SIZE_BYTES 8u

typedef struct {
    uint8_t id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES];
} pico_unique_board_id_t;

/* Deterministic host-only ID; the hardware build uses the Pico SDK version. */
static inline void pico_get_unique_board_id(pico_unique_board_id_t *id)
{
    static const uint8_t host_id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES] = {
        0x52u, 0x50u, 0x32u, 0x30u, 0x34u, 0x30u, 0x00u, 0x01u
    };
    if (id != 0) {
        for (uint8_t i = 0u; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; ++i) {
            id->id[i] = host_id[i];
        }
    }
}

#endif
