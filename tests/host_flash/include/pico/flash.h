#ifndef HOST_PICO_FLASH_H
#define HOST_PICO_FLASH_H
#include <stdbool.h>
#include <stdint.h>

/*
 * Host declaration for the Pico SDK flash-safety API.
 * The MSP protocol host test does not execute Flash operations; the
 * RAM-backed Flash behavior is exercised separately by tests/host_flash.
 */
static inline bool flash_safe_execute_core_init(void)
{
    return true;
}

int flash_safe_execute(void (*func)(void *), void *param, uint32_t timeout_ms);
#endif
