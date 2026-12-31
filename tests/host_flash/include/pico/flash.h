#ifndef HOST_PICO_FLASH_H
#define HOST_PICO_FLASH_H
#include <stdint.h>
int flash_safe_execute(void (*func)(void *), void *param, uint32_t timeout_ms);
#endif
