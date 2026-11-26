#pragma once

#include <stdbool.h>
#include <stddef.h>

#define MODBUS_RELAY_COUNT 8

void modbus_relay_init(void);
void modbus_relay_update_from_climate(void);
bool modbus_relay_get_state(size_t index);
bool modbus_relay_damper_transition_pending(size_t zone_index);
const char *modbus_relay_get_name(size_t index);
