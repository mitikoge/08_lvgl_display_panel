#include "trv_schedule_transport.h"

#include <stdint.h>

#include "esp_log.h"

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

esp_err_t trv_schedule_set_auto(size_t zone_index)
{
    return sonoff_zigbee_set_trv_system_mode(zone_index, SONOFF_TRV_SYSTEM_MODE_AUTO);
}

esp_err_t trv_schedule_set_manual(size_t zone_index)
{
    return sonoff_zigbee_set_trv_system_mode(zone_index, SONOFF_TRV_SYSTEM_MODE_MANUAL);
}

esp_err_t trv_schedule_get_mode(size_t zone_index, trv_schedule_mode_t *mode,
                                bool *known, bool *online)
{
    if (mode == NULL || known == NULL || online == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    sonoff_zigbee_zone_state_t state;
    esp_err_t err = sonoff_zigbee_get_zone_state(zone_index, &state);
    if (err != ESP_OK) {
        return err;
    }
    /*
     * La TRV a batteria puo non essere ancora marcata online subito dopo
     * l'apertura della pagina, anche se ZbInfo ha gia risolto il suo short
     * address e il comando MQTT e quindi inviabile. Non bloccare i controlli
     * in attesa di una nuova telemetria Zigbee.
     */
    *online = state.mqtt_connected && state.trv_ieee_address != 0 &&
              state.trv_address_valid;
    *known = state.trv_system_mode_valid;
    *mode = state.trv_system_mode == SONOFF_TRV_SYSTEM_MODE_AUTO
        ? TRV_SCHEDULE_MODE_AUTO : TRV_SCHEDULE_MODE_MANUAL;
    return ESP_OK;
}
