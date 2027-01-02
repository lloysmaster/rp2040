#ifndef FC_CONFIG_FLASH_H
#define FC_CONFIG_FLASH_H

#include <stdbool.h>
#include "config/fc_config.h"

/* Two erase-sector slots are reserved for atomic A/B configuration updates. */
#define FC_FLASH_SLOT_COUNT 2u

/* Call from Core 0 after attitude_init(). False means no valid saved record. */
bool fc_config_flash_load(fc_config_t *config);

/* Core 0 only. Refuses to write unless the caller confirms the FC is disarmed. */
bool fc_config_flash_save(bool disarmed);

#endif
