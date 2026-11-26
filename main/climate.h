#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    ZONE_AUTO,
    ZONE_OPEN,
    ZONE_CLOSED,
} zone_mode_t;

typedef enum {
    DAMPER_CLOSED,
    DAMPER_OPEN,
} damper_state_t;

typedef enum {
    SYSTEM_COOLING,
    SYSTEM_HEATING,
    SYSTEM_OFF,
    SYSTEM_DRY,
    SYSTEM_FAN,
    SYSTEM_AUTO,
} system_mode_t;

typedef struct {
    const char *name;
    float temperature;
    float setpoint;
    zone_mode_t mode;
    damper_state_t damper;
    bool demand;
} climate_zone_t;

void climate_init(void);
size_t climate_zone_count(void);
climate_zone_t *climate_zone_at(size_t index);
const char *climate_zone_state_text(zone_mode_t mode);
const char *climate_damper_state_text(damper_state_t state);
const char *climate_system_mode_text(system_mode_t mode);
void climate_adjust_setpoint(climate_zone_t *zone, float delta);
void climate_set_zone_mode(climate_zone_t *zone, zone_mode_t mode);
void climate_set_zone_temperature(size_t index, float temperature);
void climate_set_system_mode(system_mode_t mode);
system_mode_t climate_get_system_mode(void);
void climate_update_control(void);
bool climate_machine_required(void);
void climate_set_last_damper_hold(bool enabled);
