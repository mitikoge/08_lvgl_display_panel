#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

typedef enum {
    TRV_SCHEDULE_MODE_MANUAL,
    TRV_SCHEDULE_MODE_AUTO,
} trv_schedule_mode_t;

/** Persist and enqueue only the selected day for the associated TRV. */
esp_err_t trv_schedule_save_day(size_t zone_index, size_t day_index);

/** Send only SystemMode=1. */
esp_err_t trv_schedule_set_auto(size_t zone_index);

/** Send only SystemMode=4. */
esp_err_t trv_schedule_set_manual(size_t zone_index);

/** Read the last SystemMode received from the TRV. */
esp_err_t trv_schedule_get_mode(size_t zone_index, trv_schedule_mode_t *mode,
                                bool *known, bool *online);

/**
 * Evaluate the local RTC time against each zone's schedule and apply the
 * active band setpoint to TRVs that are online and in AUTO mode.
 */
void trv_schedule_update(void);
