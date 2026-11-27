#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define TRV_SCHEDULE_ZONE_COUNT       4
#define TRV_SCHEDULE_DAY_COUNT        7
#define TRV_SCHEDULE_MAX_BANDS        6
#define TRV_SCHEDULE_DEFAULT_BANDS    4

typedef struct {
    uint16_t start_minute;
    uint16_t end_minute;
    int16_t temperature_half_degrees;
} trv_schedule_band_t;

typedef struct {
    uint8_t count;
    trv_schedule_band_t bands[TRV_SCHEDULE_MAX_BANDS];
} trv_schedule_day_t;

/* Protocol-neutral representation suitable for a future TRV adapter. */
typedef struct {
    uint16_t minute_of_day;
    int16_t temperature_half_degrees;
} trv_schedule_transition_t;

void trv_schedule_init(void);
esp_err_t trv_schedule_get_day(size_t zone_index, size_t day_index,
                               trv_schedule_day_t *day);
esp_err_t trv_schedule_set_day(size_t zone_index, size_t day_index,
                               const trv_schedule_day_t *day);
/** Persist only one day. NVS is read only by trv_schedule_init() at boot. */
esp_err_t trv_schedule_persist_day(size_t zone_index, size_t day_index);

/**
 * Convert the intuitive GUI bands to the transition sequence expected by a
 * future protocol adapter. No Zigbee/MQTT command is generated here.
 */
esp_err_t trv_schedule_convert_day_to_transitions(
    const trv_schedule_day_t *day,
    trv_schedule_transition_t *transitions,
    size_t transition_capacity,
    size_t *transition_count);

bool trv_schedule_day_is_valid(const trv_schedule_day_t *day);
bool trv_schedule_is_auto(size_t zone_index);
esp_err_t trv_schedule_set_auto_enabled(size_t zone_index, bool enabled);
