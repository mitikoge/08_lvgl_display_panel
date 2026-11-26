#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    SHELLY_DEVICE_DIMMER,
    SHELLY_DEVICE_SWITCH,
    SHELLY_DEVICE_COVER,
} shelly_device_type_t;

typedef struct {
    const char *name;
    const char *ip;
    bool configured;
    bool on;
    int brightness;
} shelly_dimmer_status_t;

typedef enum {
    SHELLY_COVER_UNKNOWN,
    SHELLY_COVER_STOPPED,
    SHELLY_COVER_OPENING,
    SHELLY_COVER_CLOSING,
} shelly_cover_state_t;

typedef struct {
    const char *name;
    const char *ip;
    bool configured;
    shelly_cover_state_t state;
    bool position_valid;
    int position;
} shelly_cover_status_t;

typedef struct {
    const char *name;
    const char *ip;
    bool configured;
    bool on;
} shelly_switch_status_t;

void shelly_init(void);
void shelly_update(void);
size_t shelly_dimmer_count(void);
const shelly_dimmer_status_t *shelly_dimmer_at(size_t index);
bool shelly_dimmer_control(size_t index, const char *command);
bool shelly_dimmer_set_brightness(size_t index, int brightness);
size_t shelly_cover_count(void);
const shelly_cover_status_t *shelly_cover_at(size_t index);
const char *shelly_cover_state_text(shelly_cover_state_t state);
bool shelly_cover_control(size_t index, const char *command);
size_t shelly_switch_count(void);
const shelly_switch_status_t *shelly_switch_at(size_t index);
bool shelly_switch_toggle(size_t index);

size_t shelly_config_count(shelly_device_type_t type);
const char *shelly_config_name(shelly_device_type_t type, size_t index);
const char *shelly_config_ip(shelly_device_type_t type, size_t index);
bool shelly_config_set_ip(shelly_device_type_t type, size_t index, const char *ip);
