#include "trv_schedule_transport.h"

#include <stdint.h>
#include <time.h>

#include "esp_log.h"

#include "rtc_time.h"
#include "sonoff_zigbee.h"
#include "trv_schedule.h"

static const char *TAG = "trv_schedule_tx";

static uint8_t trv_schedule_day_bitmap(size_t day_index)
{
    /* ZCL: Sunday bit 0, Monday bit 1 ... Saturday bit 6. */
    return day_index == 6 ? 0x01U : (uint8_t)(1U << (day_index + 1));
}

esp_err_t trv_schedule_save_day(size_t zone_index, size_t day_index)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT || day_index >= TRV_SCHEDULE_DAY_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = trv_schedule_persist_day(zone_index, day_index);
    if (err != ESP_OK) {
        return err;
    }

    trv_schedule_day_t day;
    trv_schedule_transition_t model_transitions[TRV_SCHEDULE_MAX_BANDS];
    size_t transition_count = 0;
    err = trv_schedule_get_day(zone_index, day_index, &day);
    if (err == ESP_OK) {
        err = trv_schedule_convert_day_to_transitions(
            &day, model_transitions, TRV_SCHEDULE_MAX_BANDS, &transition_count);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Zona %u giorno %u: conversione fallita: %s",
                 (unsigned)(zone_index + 1), (unsigned)(day_index + 1),
                 esp_err_to_name(err));
        return err;
    }

    sonoff_trv_schedule_transition_t protocol_transitions[
        SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS];
    for (size_t i = 0; i < transition_count; i++) {
        protocol_transitions[i] = (sonoff_trv_schedule_transition_t){
            .minute_of_day = model_transitions[i].minute_of_day,
            .temperature_centidegrees =
                (uint16_t)(model_transitions[i].temperature_half_degrees * 50),
        };
    }

    err = sonoff_zigbee_set_trv_weekly_schedule(
        zone_index, trv_schedule_day_bitmap(day_index),
        protocol_transitions, transition_count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Zona %u giorno %u: comando non accodato: %s",
                 (unsigned)(zone_index + 1), (unsigned)(day_index + 1),
                 esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "Zona %u giorno %u: salvato, %u transizioni accodate",
             (unsigned)(zone_index + 1), (unsigned)(day_index + 1),
             (unsigned)transition_count);
    return ESP_OK;
}

typedef struct {
    bool has_applied;
    size_t applied_day_index;
    uint16_t applied_start_minute;
    int16_t applied_temp_half_degrees;
} trv_schedule_zone_runtime_t;

static trv_schedule_zone_runtime_t s_zone_runtime[TRV_SCHEDULE_ZONE_COUNT];

esp_err_t trv_schedule_set_auto(size_t zone_index)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = trv_schedule_set_auto_enabled(zone_index, true);
    if (err != ESP_OK) {
        return err;
    }
    s_zone_runtime[zone_index].has_applied = false;
    /* Mantiene la TRV in HEAT/MANUAL (SystemMode=4) per evitare che
     * la scrittura del setpoint 0201/0012 faccia uscire la valvola da AUTO
     * o che il suo orologio interno sovrascriva le fasce del pannello. */
    sonoff_zigbee_zone_state_t state;
    if (sonoff_zigbee_get_zone_state(zone_index, &state) == ESP_OK &&
        state.trv_ieee_address != 0 &&
        (!state.trv_system_mode_valid ||
         state.trv_system_mode != SONOFF_TRV_SYSTEM_MODE_MANUAL)) {
        (void)sonoff_zigbee_set_trv_system_mode(zone_index, SONOFF_TRV_SYSTEM_MODE_MANUAL);
    }
    return ESP_OK;
}

esp_err_t trv_schedule_set_manual(size_t zone_index)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = trv_schedule_set_auto_enabled(zone_index, false);
    if (err != ESP_OK) {
        return err;
    }
    s_zone_runtime[zone_index].has_applied = false;
    sonoff_zigbee_zone_state_t state;
    if (sonoff_zigbee_get_zone_state(zone_index, &state) == ESP_OK &&
        state.trv_ieee_address != 0 &&
        (!state.trv_system_mode_valid ||
         state.trv_system_mode != SONOFF_TRV_SYSTEM_MODE_MANUAL)) {
        (void)sonoff_zigbee_set_trv_system_mode(zone_index, SONOFF_TRV_SYSTEM_MODE_MANUAL);
    }
    return ESP_OK;
}

esp_err_t trv_schedule_get_mode(size_t zone_index, trv_schedule_mode_t *mode,
                                bool *known, bool *online)
{
    if (zone_index >= TRV_SCHEDULE_ZONE_COUNT ||
        mode == NULL || known == NULL || online == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    sonoff_zigbee_zone_state_t state;
    esp_err_t err = sonoff_zigbee_get_zone_state(zone_index, &state);
    if (err != ESP_OK) {
        return err;
    }
    *online = state.mqtt_connected && state.trv_ieee_address != 0 &&
              state.trv_address_valid;
    *known = true;
    *mode = trv_schedule_is_auto(zone_index)
        ? TRV_SCHEDULE_MODE_AUTO : TRV_SCHEDULE_MODE_MANUAL;
    return ESP_OK;
}

void trv_schedule_update(void)
{
    struct tm local_time;
    if (!rtc_time_is_valid() || !rtc_time_get_local(&local_time)) {
        return;
    }

    size_t day_index = local_time.tm_wday == 0
        ? 6 : (size_t)(local_time.tm_wday - 1);
    uint16_t minute_of_day = (uint16_t)(local_time.tm_hour * 60 + local_time.tm_min);

    for (size_t zone_index = 0; zone_index < TRV_SCHEDULE_ZONE_COUNT; zone_index++) {
        trv_schedule_zone_runtime_t *rt = &s_zone_runtime[zone_index];
        sonoff_zigbee_zone_state_t state;
        bool trv_off = sonoff_zigbee_get_zone_state(zone_index, &state) == ESP_OK &&
                       (state.trv_system_mode_valid
                            ? state.trv_system_mode == SONOFF_TRV_SYSTEM_MODE_OFF
                            : state.trv_power_valid && !state.trv_power);
        if (!trv_schedule_is_auto(zone_index) ||
            !state.mqtt_connected || state.trv_ieee_address == 0 ||
            !state.trv_address_valid || !state.trv_online || trv_off) {
            rt->has_applied = false;
            continue;
        }

        trv_schedule_day_t day;
        if (trv_schedule_get_day(zone_index, day_index, &day) != ESP_OK) {
            rt->has_applied = false;
            continue;
        }

        const trv_schedule_band_t *active_band = NULL;
        for (size_t i = 0; i < day.count; i++) {
            const trv_schedule_band_t *band = &day.bands[i];
            if (band->start_minute <= minute_of_day &&
                minute_of_day < band->end_minute) {
                active_band = band;
                break;
            }
        }
        if (active_band == NULL) {
            rt->has_applied = false;
            continue;
        }

        if (rt->has_applied &&
            rt->applied_day_index == day_index &&
            rt->applied_start_minute == active_band->start_minute &&
            rt->applied_temp_half_degrees == active_band->temperature_half_degrees) {
            continue;
        }

        float target_c = active_band->temperature_half_degrees * 0.5f;
        esp_err_t err = sonoff_zigbee_set_trv_setpoint(zone_index, target_c);
        if (err == ESP_OK) {
            rt->has_applied = true;
            rt->applied_day_index = day_index;
            rt->applied_start_minute = active_band->start_minute;
            rt->applied_temp_half_degrees = active_band->temperature_half_degrees;
            ESP_LOGI(TAG,
                     "Zona %u: fascia %02u:%02u-%02u:%02u -> setpoint %.1f C inviato",
                     (unsigned)(zone_index + 1),
                     (unsigned)(active_band->start_minute / 60),
                     (unsigned)(active_band->start_minute % 60),
                     (unsigned)(active_band->end_minute / 60),
                     (unsigned)(active_band->end_minute % 60),
                     (double)target_c);
        } else {
            ESP_LOGW(TAG, "Zona %u: invio setpoint fascia fallito: %s",
                     (unsigned)(zone_index + 1), esp_err_to_name(err));
        }
    }
}
