#include "trv_schedule.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#include "storage.h"

#define TRV_SCHEDULE_MAGIC    0x54525653U
#define TRV_SCHEDULE_VERSION  1U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    trv_schedule_day_t days[TRV_SCHEDULE_DAY_COUNT];
} trv_schedule_zone_blob_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    trv_schedule_day_t day;
} trv_schedule_day_blob_t;

static const char *TAG = "trv_schedule";
static trv_schedule_day_t s_schedules[TRV_SCHEDULE_ZONE_COUNT][TRV_SCHEDULE_DAY_COUNT];
static bool s_auto_enabled[TRV_SCHEDULE_ZONE_COUNT];

static void trv_schedule_make_default_day(trv_schedule_day_t *day)
{
    *day = (trv_schedule_day_t){
        .count = TRV_SCHEDULE_DEFAULT_BANDS,
        .bands = {
            {.start_minute = 0,       .end_minute = 6 * 60 + 30,  .temperature_half_degrees = 34},
            {.start_minute = 6 * 60 + 30, .end_minute = 8 * 60 + 30,  .temperature_half_degrees = 43},
            {.start_minute = 17 * 60, .end_minute = 22 * 60,     .temperature_half_degrees = 42},
            {.start_minute = 22 * 60, .end_minute = 23 * 60 + 50, .temperature_half_degrees = 34},
        },
    };
}


bool trv_schedule_day_is_valid(const trv_schedule_day_t *day)
{
    if (day == NULL || day->count == 0 || day->count > TRV_SCHEDULE_MAX_BANDS) {
        return false;
    }

    for (size_t i = 0; i < day->count; i++) {
        const trv_schedule_band_t *band = &day->bands[i];
        if (band->start_minute >= band->end_minute || band->end_minute >= 24 * 60 ||
            (band->start_minute % 10) != 0 || (band->end_minute % 10) != 0 ||
            band->temperature_half_degrees < 10 ||
            band->temperature_half_degrees > 70) {
            return false;
        }

        for (size_t other = i + 1; other < day->count; other++) {
            const trv_schedule_band_t *candidate = &day->bands[other];
            if (band->start_minute < candidate->end_minute &&
                candidate->start_minute < band->end_minute) {
                return false;
            }
        }
    }
    return true;
}

static void trv_schedule_sort_day(trv_schedule_day_t *day)
{
    for (size_t i = 1; i < day->count; i++) {
        trv_schedule_band_t current = day->bands[i];
        size_t position = i;
        while (position > 0 && day->bands[position - 1].start_minute > current.start_minute) {
            day->bands[position] = day->bands[position - 1];
            position--;
        }
        day->bands[position] = current;
    }
}

void trv_schedule_init(void)
{
    for (size_t zone = 0; zone < TRV_SCHEDULE_ZONE_COUNT; zone++) {
        for (size_t day = 0; day < TRV_SCHEDULE_DAY_COUNT; day++) {
            trv_schedule_make_default_day(&s_schedules[zone][day]);
        }

        /* Import the former weekly blob only as a boot-time compatibility base. */
        char legacy_key[16];
        snprintf(legacy_key, sizeof(legacy_key), "trv_week%u", (unsigned)zone);
        trv_schedule_zone_blob_t legacy_blob;
        bool legacy_valid = storage_load_blob(legacy_key, &legacy_blob,
                                              sizeof(legacy_blob)) &&
                            legacy_blob.magic == TRV_SCHEDULE_MAGIC &&
                            legacy_blob.version == TRV_SCHEDULE_VERSION;
        if (legacy_valid) {
            for (size_t day = 0; day < TRV_SCHEDULE_DAY_COUNT; day++) {
                if (!trv_schedule_day_is_valid(&legacy_blob.days[day])) {
                    legacy_valid = false;
                    break;
                }
            }
        }
        if (legacy_valid) {
            memcpy(s_schedules[zone], legacy_blob.days, sizeof(legacy_blob.days));
        }

        unsigned loaded_days = 0;
        for (size_t day = 0; day < TRV_SCHEDULE_DAY_COUNT; day++) {
            char day_key[16];
            snprintf(day_key, sizeof(day_key), "trv_z%u_d%u",
                     (unsigned)zone, (unsigned)day);
            trv_schedule_day_blob_t day_blob;
            if (storage_load_blob(day_key, &day_blob, sizeof(day_blob)) &&
                day_blob.magic == TRV_SCHEDULE_MAGIC &&
                day_blob.version == TRV_SCHEDULE_VERSION &&
                trv_schedule_day_is_valid(&day_blob.day)) {
                s_schedules[zone][day] = day_blob.day;
                loaded_days++;
            }
        }

        ESP_LOGI(TAG, "Zona %u: programma caricato (%u giorni separati%s)",
                 (unsigned)(zone + 1), loaded_days,
                 legacy_valid ? ", base NVS precedente" : "");

        char auto_key[16];
        snprintf(auto_key, sizeof(auto_key), "trv_auto_%u", (unsigned)zone);
        int32_t auto_val = 0;
        s_auto_enabled[zone] = storage_load_i32(auto_key, &auto_val) && auto_val != 0;
    }
}

bool trv_schedule_is_auto(size_t zone_index)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT) {
        return false;
    }
    return s_auto_enabled[zone_index];
}

esp_err_t trv_schedule_set_auto_enabled(size_t zone_index, bool enabled)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    s_auto_enabled[zone_index] = enabled;
    char auto_key[16];
    snprintf(auto_key, sizeof(auto_key), "trv_auto_%u", (unsigned)zone_index);
    if (!storage_save_i32(auto_key, enabled ? 1 : 0)) {
        ESP_LOGE(TAG, "Zona %u: salvataggio stato AUTO fallito", (unsigned)(zone_index + 1));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Zona %u: cronotermostato %s",
             (unsigned)(zone_index + 1), enabled ? "AUTO" : "MANUALE");
    return ESP_OK;
}

esp_err_t trv_schedule_get_day(size_t zone_index, size_t day_index,
                               trv_schedule_day_t *day)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT || day_index >= TRV_SCHEDULE_DAY_COUNT ||
        day == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *day = s_schedules[zone_index][day_index];
    return ESP_OK;
}

esp_err_t trv_schedule_set_day(size_t zone_index, size_t day_index,
                               const trv_schedule_day_t *day)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT || day_index >= TRV_SCHEDULE_DAY_COUNT ||
        !trv_schedule_day_is_valid(day)) {
        return ESP_ERR_INVALID_ARG;
    }

    s_schedules[zone_index][day_index] = *day;
    trv_schedule_sort_day(&s_schedules[zone_index][day_index]);
    return ESP_OK;
}

esp_err_t trv_schedule_persist_day(size_t zone_index, size_t day_index)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT || day_index >= TRV_SCHEDULE_DAY_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    trv_schedule_day_blob_t blob = {
        .magic = TRV_SCHEDULE_MAGIC,
        .version = TRV_SCHEDULE_VERSION,
        .day = s_schedules[zone_index][day_index],
    };

    char key[16];
    snprintf(key, sizeof(key), "trv_z%u_d%u",
             (unsigned)zone_index, (unsigned)day_index);
    if (!storage_save_blob(key, &blob, sizeof(blob))) {
        ESP_LOGE(TAG, "Zona %u giorno %u: salvataggio NVS fallito",
                 (unsigned)(zone_index + 1), (unsigned)(day_index + 1));
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Zona %u giorno %u: salvato in NVS",
             (unsigned)(zone_index + 1), (unsigned)(day_index + 1));
    return ESP_OK;
}

esp_err_t trv_schedule_convert_day_to_transitions(
    const trv_schedule_day_t *day,
    trv_schedule_transition_t *transitions,
    size_t transition_capacity,
    size_t *transition_count)
{
    if (!trv_schedule_day_is_valid(day) || transition_count == NULL ||
        (day->count > 0 && transitions == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (transition_capacity < day->count) {
        return ESP_ERR_INVALID_SIZE;
    }

    trv_schedule_day_t sorted = *day;
    trv_schedule_sort_day(&sorted);
    for (size_t i = 0; i < sorted.count; i++) {
        transitions[i] = (trv_schedule_transition_t){
            .minute_of_day = sorted.bands[i].start_minute,
            .temperature_half_degrees = sorted.bands[i].temperature_half_degrees,
        };
    }
    *transition_count = sorted.count;
    return ESP_OK;
}
