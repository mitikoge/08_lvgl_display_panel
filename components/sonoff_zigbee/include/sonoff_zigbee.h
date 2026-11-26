#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SONOFF_ZIGBEE_ZONE_COUNT 4
#define SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT 3
#define SONOFF_ZIGBEE_TASMOTA_RULE_COUNT 3
#define SONOFF_ZIGBEE_NAME_LENGTH 32
#define SONOFF_ZIGBEE_MODEL_LENGTH 32
#define SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS 6
#define SONOFF_ZIGBEE_DAMPER_NONE UINT8_MAX

typedef enum {
    SONOFF_TRV_SENSOR_INTERNAL = 0,
    SONOFF_TRV_SENSOR_EXTERNAL = 1,
} sonoff_trv_sensor_source_t;

typedef enum {
    SONOFF_TRV_SYSTEM_MODE_OFF = 0,
    SONOFF_TRV_SYSTEM_MODE_AUTO = 1,
    SONOFF_TRV_SYSTEM_MODE_MANUAL = 4,
} sonoff_trv_system_mode_t;

typedef struct {
    uint16_t minute_of_day;
    uint16_t temperature_centidegrees;
} sonoff_trv_schedule_transition_t;

typedef enum {
    SONOFF_ZIGBEE_DEVICE_SENSOR = 1,
    SONOFF_ZIGBEE_DEVICE_TRV = 2,
} sonoff_zigbee_device_type_t;

/** Persistent association for one climate zone. Only IEEE addresses are saved. */
typedef struct {
    uint64_t sensor_ieee_address;
    uint64_t trv_ieee_address;
    uint8_t damper_index;
} sonoff_zigbee_zone_config_t;

/** Device discovered in the Tasmota Zigbee registry. */
typedef struct {
    uint64_t ieee_address;
    bool short_address_valid;
    uint16_t short_address;
    uint8_t type_mask;
    char name[SONOFF_ZIGBEE_NAME_LENGTH];
    char model[SONOFF_ZIGBEE_MODEL_LENGTH];
} sonoff_zigbee_device_info_t;

/**
 * Snapshot of one configured sensor/TRV association.
 *
 * Timestamps are monotonic milliseconds since boot. A value must only be used
 * when its matching *_valid flag is true.
 */
typedef struct {
    uint64_t sensor_ieee_address;
    uint64_t trv_ieee_address;
    bool sensor_address_valid;
    uint16_t sensor_address;
    bool trv_address_valid;
    uint16_t trv_address;
    uint8_t damper_index;

    bool mqtt_connected;
    bool sensor_online;
    bool trv_online;

    bool ambient_temperature_valid;
    float ambient_temperature_c;
    int64_t ambient_temperature_timestamp_ms;

    bool humidity_valid;
    float humidity_percent;

    bool sensor_endpoint_valid;
    uint8_t sensor_endpoint;
    bool sensor_link_quality_valid;
    uint8_t sensor_link_quality;
    bool sensor_battery_valid;
    uint8_t sensor_battery_percent;
    bool sensor_reachable_valid;
    bool sensor_reachable;
    bool sensor_zbinfo_last_seen_valid;
    uint32_t sensor_zbinfo_last_seen_seconds;
    int64_t sensor_last_seen_ms;

    bool trv_local_temperature_valid;
    float trv_local_temperature_c;
    bool trv_setpoint_valid;
    float trv_setpoint_c;
    bool trv_power_valid;
    bool trv_power;
    bool trv_system_mode_valid;
    sonoff_trv_system_mode_t trv_system_mode;

    bool trv_sensor_source_valid;
    sonoff_trv_sensor_source_t trv_sensor_source;
    bool trv_external_temperature_valid;
    float trv_external_temperature_c;

    bool trv_endpoint_valid;
    uint8_t trv_endpoint;
    bool trv_link_quality_valid;
    uint8_t trv_link_quality;
    bool trv_battery_valid;
    uint8_t trv_battery_percent;
    bool trv_reachable_valid;
    bool trv_reachable;
    bool trv_zbinfo_last_seen_valid;
    uint32_t trv_zbinfo_last_seen_seconds;
    int64_t trv_last_seen_ms;

    bool external_temperature_sent_valid;
    float external_temperature_sent_c;
    int64_t external_temperature_sent_timestamp_ms;
} sonoff_zigbee_zone_state_t;

esp_err_t sonoff_zigbee_init(void);
size_t sonoff_zigbee_zone_count(void);
esp_err_t sonoff_zigbee_get_zone_state(size_t zone_index,
                                       sonoff_zigbee_zone_state_t *state);
bool sonoff_zigbee_is_mqtt_connected(void);
bool sonoff_zigbee_is_bridge_online(void);
esp_err_t sonoff_zigbee_get_hub_topic(char *topic, size_t topic_size);

/** Read or atomically replace the persistent zone associations. */
esp_err_t sonoff_zigbee_get_zone_config(size_t zone_index,
                                        sonoff_zigbee_zone_config_t *config);
esp_err_t sonoff_zigbee_configure_zones(const sonoff_zigbee_zone_config_t *configs,
                                        size_t count);

/** Device registry used by the installer GUI. */
size_t sonoff_zigbee_device_count(sonoff_zigbee_device_type_t type);
esp_err_t sonoff_zigbee_get_device(sonoff_zigbee_device_type_t type,
                                   size_t index,
                                   sonoff_zigbee_device_info_t *device);
esp_err_t sonoff_zigbee_get_device_by_ieee(uint64_t ieee_address,
                                           sonoff_zigbee_device_info_t *device);
esp_err_t sonoff_zigbee_refresh_devices(void);

/** Change the runtime availability timeout for room sensors. */
esp_err_t sonoff_zigbee_set_sensor_timeout_ms(uint32_t timeout_ms);

/** Write the standard OccupiedHeatingSetpoint attribute (0x0201/0x0012). */
esp_err_t sonoff_zigbee_set_trv_setpoint(size_t zone_index, float temperature_c);

/** Write ZCL Set Weekly Schedule (0x0201 command 0x01) to the configured TRV. */
esp_err_t sonoff_zigbee_set_trv_weekly_schedule(
    size_t zone_index, uint8_t day_bitmap,
    const sonoff_trv_schedule_transition_t *transitions,
    size_t transition_count);

/** Select the TRV manual (4) or automatic weekly schedule (1) mode. */
esp_err_t sonoff_zigbee_set_trv_system_mode(size_t zone_index,
                                            sonoff_trv_system_mode_t mode);

/** Select the internal or external TRV temperature sensor (FC11/600E). */
esp_err_t sonoff_zigbee_select_trv_sensor(size_t zone_index,
                                          sonoff_trv_sensor_source_t source);

#ifdef __cplusplus
}
#endif
