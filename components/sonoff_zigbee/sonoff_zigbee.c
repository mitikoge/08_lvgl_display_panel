#include "sonoff_zigbee.h"

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mongoose.h"
#include "nvs.h"
#include "sdkconfig.h"

#define SONOFF_MQTT_BROKER_URL       "mqtt://127.0.0.1:1883"
#define SONOFF_MQTT_CLIENT_ID        "esp32p4-zigbee-controller"
#define SONOFF_DEFAULT_HUB_TOPIC     "sonoffHub"
#define SONOFF_SENSOR_FILTER         "tele/+/SENSOR"
#define SONOFF_STATE_FILTER          "tele/+/STATE"
#define SONOFF_RESULT_FILTER         "stat/+/RESULT"
#define SONOFF_HUB_TOPIC_LENGTH      33
#define SONOFF_MQTT_RECONNECT_MS     3000
#define SONOFF_MQTT_KEEPALIVE_SEC    60
#define SONOFF_MQTT_PING_AFTER_MS    30000
#define SONOFF_MQTT_PING_TIMEOUT_MS  10000
#define SONOFF_ZBSEND_GAP_MS         1000
#define SONOFF_TASK_STACK_SIZE       8192
#define SONOFF_TASK_PRIORITY         4
#define SONOFF_RX_QUEUE_LENGTH       16
#define SONOFF_COMMAND_QUEUE_LENGTH  48
#define SONOFF_MAX_MQTT_PAYLOAD      3072
#define SONOFF_MAX_DEVICES           24
#define SONOFF_STARTUP_ZBINFO_DELAY_MS 8000
#define SONOFF_STARTUP_ZBINFO_RETRY_MS 10000
#define SONOFF_STARTUP_ZBINFO_MAX_ATTEMPTS 12
#define SONOFF_LEGACY_ZONE_COUNT     3
#define SONOFF_NVS_NAMESPACE         "sonoff_zones"
#define SONOFF_CONFIG_KEY            "config"
#define SONOFF_TEMPERATURE_KEY       "last_temp"
#define SONOFF_SETPOINT_KEY          "last_setpt"
#define SONOFF_DEVICE_CACHE_KEY      "dev_cache"
#define SONOFF_HUB_TOPIC_KEY         "hub_topic"
#define SONOFF_CONFIG_MAGIC          0x5A4F4E45U
#define SONOFF_CONFIG_VERSION        2U
#define SONOFF_TEMPERATURE_MAGIC     0x54454D50U
#define SONOFF_TEMPERATURE_VERSION   2U
#define SONOFF_SETPOINT_MAGIC        0x53455450U
#define SONOFF_SETPOINT_VERSION      2U
#define SONOFF_DEVICE_CACHE_MAGIC    0x5A444556U
#define SONOFF_DEVICE_CACHE_VERSION  1U

static const char *TAG = "sonoff_zigbee";

typedef struct {
    sonoff_zigbee_zone_state_t state;
    sonoff_zigbee_zone_config_t config;
    sonoff_trv_sensor_source_t desired_sensor_source;
    bool source_command_pending;
    sonoff_trv_sensor_source_t pending_sensor_source;
    bool rule_update_pending;
    bool setpoint_hold_active;
    int16_t pending_setpoint_centidegrees;
    int64_t setpoint_hold_until_ms;
} sonoff_zone_context_t;

typedef struct {
    sonoff_zigbee_device_info_t info;
} sonoff_device_context_t;

typedef enum {
    SONOFF_COMMAND_DISCOVER,
    SONOFF_COMMAND_DEVICE_INFO,
    SONOFF_COMMAND_TRV_STATE_READ,
    SONOFF_COMMAND_SETPOINT,
    SONOFF_COMMAND_SENSOR_SOURCE,
    SONOFF_COMMAND_WEEKLY_SCHEDULE,
    SONOFF_COMMAND_SYSTEM_MODE,
    SONOFF_COMMAND_RULE_CONFIG,
} sonoff_command_type_t;

typedef struct {
    sonoff_command_type_t type;
    size_t zone_index;
    uint64_t sensor_ieee_address;
    uint64_t trv_ieee_address;
    uint64_t info_ieee_address;
    int16_t value;
    uint8_t day_bitmap;
    uint8_t transition_count;
    sonoff_trv_schedule_transition_t transitions[SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS];
} sonoff_command_t;

typedef struct {
    size_t length;
    char hub_topic[SONOFF_HUB_TOPIC_LENGTH];
    char payload[SONOFF_MAX_MQTT_PAYLOAD + 1];
} sonoff_rx_message_t;

typedef struct {
    struct mg_mgr manager;
    struct mg_connection *client;
    int64_t next_connect_attempt_ms;
    int64_t last_rx_ms;
    int64_t ping_sent_ms;
    int64_t last_zbsend_publish_ms;
    bool mqtt_open;
    bool ping_outstanding;
} sonoff_transport_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint64_t sensor_ieee[SONOFF_ZIGBEE_ZONE_COUNT];
    uint64_t trv_ieee[SONOFF_ZIGBEE_ZONE_COUNT];
    uint8_t damper_index[SONOFF_ZIGBEE_ZONE_COUNT];
} sonoff_persisted_config_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint64_t sensor_ieee[SONOFF_LEGACY_ZONE_COUNT];
    uint64_t trv_ieee[SONOFF_LEGACY_ZONE_COUNT];
    uint8_t damper_index[SONOFF_LEGACY_ZONE_COUNT];
} sonoff_legacy_config_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint8_t valid_mask;
    uint8_t reserved[3];
    uint64_t sensor_ieee[SONOFF_ZIGBEE_ZONE_COUNT];
    float temperature_c[SONOFF_ZIGBEE_ZONE_COUNT];
} sonoff_persisted_temperatures_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint8_t valid_mask;
    uint8_t reserved[3];
    uint64_t sensor_ieee[SONOFF_LEGACY_ZONE_COUNT];
    float temperature_c[SONOFF_LEGACY_ZONE_COUNT];
} sonoff_legacy_temperatures_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint8_t valid_mask;
    uint8_t reserved[3];
    uint64_t trv_ieee[SONOFF_ZIGBEE_ZONE_COUNT];
    float setpoint_c[SONOFF_ZIGBEE_ZONE_COUNT];
} sonoff_persisted_setpoints_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t zone_count;
    uint8_t valid_mask;
    uint8_t reserved[3];
    uint64_t trv_ieee[SONOFF_LEGACY_ZONE_COUNT];
    float setpoint_c[SONOFF_LEGACY_ZONE_COUNT];
} sonoff_legacy_setpoints_t;

typedef struct __attribute__((packed)) {
    uint64_t ieee_address;
    uint8_t type_mask;
    char name[SONOFF_ZIGBEE_NAME_LENGTH];
    char model[SONOFF_ZIGBEE_MODEL_LENGTH];
} sonoff_persisted_device_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    sonoff_persisted_device_t devices[SONOFF_MAX_DEVICES];
} sonoff_persisted_device_cache_t;

static sonoff_zone_context_t s_zones[SONOFF_ZIGBEE_ZONE_COUNT];
static sonoff_device_context_t s_devices[SONOFF_MAX_DEVICES];
static size_t s_device_count;
static sonoff_transport_t s_transport;
static SemaphoreHandle_t s_state_mutex;
static QueueHandle_t s_rx_queue;
static QueueHandle_t s_command_queue;
static TaskHandle_t s_task;
static bool s_initialized;
static bool s_mqtt_connected;
static bool s_startup_zbinfo_complete;
static uint8_t s_startup_zbinfo_attempts;
static int64_t s_startup_zbinfo_next_ms;
static bool s_bridge_online;
static int64_t s_bridge_last_seen_ms;
static char s_hub_topic[SONOFF_HUB_TOPIC_LENGTH] = SONOFF_DEFAULT_HUB_TOPIC;
static uint32_t s_sensor_timeout_ms = CONFIG_SONOFF_ZIGBEE_SENSOR_TIMEOUT_SECONDS * 1000U;
static uint32_t s_trv_timeout_ms = CONFIG_SONOFF_ZIGBEE_TRV_TIMEOUT_SECONDS * 1000U;

static void sonoff_schedule_zone_restore(size_t zone_index);
static void sonoff_schedule_trv_state_read(size_t zone_index);
static esp_err_t sonoff_save_device_cache(void);

static int64_t sonoff_now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static bool sonoff_extract_hub_topic(struct mg_str topic, const char *prefix,
                                     const char *suffix,
                                     char hub_topic[SONOFF_HUB_TOPIC_LENGTH])
{
    size_t prefix_len = strlen(prefix);
    size_t suffix_len = strlen(suffix);
    if (topic.len <= prefix_len + suffix_len ||
        memcmp(topic.ptr, prefix, prefix_len) != 0 ||
        memcmp(topic.ptr + topic.len - suffix_len, suffix, suffix_len) != 0) {
        return false;
    }
    size_t base_len = topic.len - prefix_len - suffix_len;
    if (base_len == 0 || base_len >= SONOFF_HUB_TOPIC_LENGTH) {
        return false;
    }
    for (size_t i = 0; i < base_len; i++) {
        char c = topic.ptr[prefix_len + i];
        if (c == '/' || c == '+' || c == '#') {
            return false;
        }
    }
    memcpy(hub_topic, topic.ptr + prefix_len, base_len);
    hub_topic[base_len] = '\0';
    return true;
}

static bool sonoff_payload_might_be_zigbee(struct mg_str payload)
{
    static const char marker[] = "\"Zb";
    if (payload.len < sizeof(marker) - 1) {
        return false;
    }
    for (size_t i = 0; i + sizeof(marker) - 1 <= payload.len; i++) {
        if (memcmp(payload.ptr + i, marker, sizeof(marker) - 1) == 0) {
            return true;
        }
    }
    return false;
}

static bool sonoff_format_command_topic(char *topic, size_t topic_size,
                                        const char *command)
{
    char hub_topic[SONOFF_HUB_TOPIC_LENGTH];
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    snprintf(hub_topic, sizeof(hub_topic), "%s", s_hub_topic);
    xSemaphoreGive(s_state_mutex);
    int length = snprintf(topic, topic_size, "cmnd/%s/%s", hub_topic, command);
    return length > 0 && (size_t)length < topic_size;
}

static void sonoff_adopt_hub_topic(const char *hub_topic)
{
    if (hub_topic == NULL || hub_topic[0] == '\0') {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (strcmp(s_hub_topic, hub_topic) != 0) {
        snprintf(s_hub_topic, sizeof(s_hub_topic), "%s", hub_topic);
        changed = true;
    }
    xSemaphoreGive(s_state_mutex);
    if (changed) {
        ESP_LOGW(TAG, "Topic hub Zigbee rilevato automaticamente: %s", hub_topic);
        nvs_handle_t handle;
        esp_err_t err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READWRITE, &handle);
        if (err == ESP_OK) {
            err = nvs_set_str(handle, SONOFF_HUB_TOPIC_KEY, hub_topic);
            if (err == ESP_OK) {
                err = nvs_commit(handle);
            }
            nvs_close(handle);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Salvataggio topic hub fallito: %s", esp_err_to_name(err));
        }
        s_startup_zbinfo_complete = false;
        s_startup_zbinfo_attempts = 0;
        s_startup_zbinfo_next_ms = sonoff_now_ms();
    }
}

static bool sonoff_float_to_centidegrees(float temperature_c, int16_t *value)
{
    if (!isfinite(temperature_c) || value == NULL) {
        return false;
    }
    float scaled = temperature_c * 100.0f;
    if (scaled < -32768.0f || scaled > 32767.0f) {
        return false;
    }
    *value = (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
    return true;
}

static bool sonoff_parse_short_address(const char *text, uint16_t *address)
{
    if (text == NULL || address == NULL) {
        return false;
    }
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, 0);
    if (end == text || *end != '\0' || parsed > UINT16_MAX) {
        return false;
    }
    *address = (uint16_t)parsed;
    return true;
}

static bool sonoff_parse_ieee_address(const char *text, uint64_t *address)
{
    if (text == NULL || address == NULL) {
        return false;
    }
    char *end = NULL;
    unsigned long long parsed = strtoull(text, &end, 0);
    if (end == text || *end != '\0' || parsed == 0) {
        return false;
    }
    *address = (uint64_t)parsed;
    return true;
}

static bool sonoff_device_short_address(const cJSON *entry, uint16_t *address)
{
    const cJSON *device = cJSON_GetObjectItemCaseSensitive(entry, "Device");
    if (cJSON_IsString(device)) {
        return sonoff_parse_short_address(device->valuestring, address);
    }
    if (cJSON_IsNumber(device) && device->valuedouble >= 0 &&
        device->valuedouble <= UINT16_MAX) {
        *address = (uint16_t)device->valueint;
        return true;
    }
    return sonoff_parse_short_address(entry->string, address);
}

static bool sonoff_json_ieee(const cJSON *entry, uint64_t *address)
{
    const cJSON *ieee = cJSON_GetObjectItemCaseSensitive(entry, "IEEEAddr");
    return cJSON_IsString(ieee) && sonoff_parse_ieee_address(ieee->valuestring, address);
}

static bool sonoff_json_number(const cJSON *object, const char *name, double *value)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
    if (!cJSON_IsNumber(item)) {
        return false;
    }
    *value = item->valuedouble;
    return true;
}

static bool sonoff_json_u8(const cJSON *object, const char *name, uint8_t *value)
{
    double number;
    if (!sonoff_json_number(object, name, &number) || number < 0 || number > UINT8_MAX) {
        return false;
    }
    *value = (uint8_t)number;
    return true;
}

static bool sonoff_json_battery_percent(const cJSON *object, uint8_t *value)
{
    uint8_t percent;
    if ((!sonoff_json_u8(object, "BatteryPercentage", &percent) &&
         !sonoff_json_u8(object, "Battery", &percent)) ||
        percent > 100) {
        return false;
    }
    *value = percent;
    return true;
}

static bool sonoff_json_u32(const cJSON *object, const char *name, uint32_t *value)
{
    double number;
    if (!sonoff_json_number(object, name, &number) || number < 0 || number > UINT32_MAX) {
        return false;
    }
    *value = (uint32_t)number;
    return true;
}

static bool sonoff_json_bool(const cJSON *object, const char *name, bool *value)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
    if (cJSON_IsBool(item)) {
        *value = cJSON_IsTrue(item);
        return true;
    }
    if (cJSON_IsNumber(item)) {
        *value = item->valuedouble != 0;
        return true;
    }
    return false;
}

static bool sonoff_json_power(const cJSON *object, bool *value)
{
    const cJSON *power = cJSON_GetObjectItemCaseSensitive(object, "Power");
    if (cJSON_IsBool(power)) {
        *value = cJSON_IsTrue(power);
        return true;
    }
    if (cJSON_IsNumber(power)) {
        *value = power->valuedouble != 0;
        return true;
    }
    if (cJSON_IsString(power)) {
        if (strcasecmp(power->valuestring, "ON") == 0 || strcmp(power->valuestring, "1") == 0) {
            *value = true;
            return true;
        }
        if (strcasecmp(power->valuestring, "OFF") == 0 || strcmp(power->valuestring, "0") == 0) {
            *value = false;
            return true;
        }
    }
    return false;
}

static bool sonoff_json_system_mode(const cJSON *object,
                                    sonoff_trv_system_mode_t *mode)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, "SystemMode");
    if (cJSON_IsNumber(item) &&
        (item->valueint == SONOFF_TRV_SYSTEM_MODE_OFF ||
         item->valueint == SONOFF_TRV_SYSTEM_MODE_AUTO ||
         item->valueint == SONOFF_TRV_SYSTEM_MODE_MANUAL)) {
        *mode = (sonoff_trv_system_mode_t)item->valueint;
        return true;
    }
    if (cJSON_IsString(item)) {
        if (strcasecmp(item->valuestring, "OFF") == 0 ||
            strcmp(item->valuestring, "0") == 0) {
            *mode = SONOFF_TRV_SYSTEM_MODE_OFF;
            return true;
        }
        if (strcasecmp(item->valuestring, "AUTO") == 0 ||
            strcmp(item->valuestring, "1") == 0) {
            *mode = SONOFF_TRV_SYSTEM_MODE_AUTO;
            return true;
        }
        if (strcasecmp(item->valuestring, "HEAT") == 0 ||
            strcasecmp(item->valuestring, "MANUAL") == 0 ||
            strcasecmp(item->valuestring, "MANUALE") == 0 ||
            strcmp(item->valuestring, "4") == 0) {
            *mode = SONOFF_TRV_SYSTEM_MODE_MANUAL;
            return true;
        }
    }
    return false;
}

static bool sonoff_contains_ignore_case(const char *text, const char *needle)
{
    if (text == NULL || needle == NULL || *needle == '\0') {
        return false;
    }
    size_t needle_len = strlen(needle);
    for (const char *cursor = text; *cursor != '\0'; cursor++) {
        size_t i = 0;
        while (i < needle_len && cursor[i] != '\0' &&
               tolower((unsigned char)cursor[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == needle_len) {
            return true;
        }
    }
    return false;
}

static uint8_t sonoff_detect_device_type(const cJSON *device)
{
    uint8_t type = 0;
    if (cJSON_HasObjectItem(device, "Temperature") ||
        cJSON_HasObjectItem(device, "Humidity")) {
        type |= SONOFF_ZIGBEE_DEVICE_SENSOR;
    }
    if (cJSON_HasObjectItem(device, "LocalTemperature") ||
        cJSON_HasObjectItem(device, "OccupiedHeatingSetpoint") ||
        cJSON_HasObjectItem(device, "FC11/600D") ||
        cJSON_HasObjectItem(device, "FC11/600E")) {
        type |= SONOFF_ZIGBEE_DEVICE_TRV;
    }

    const cJSON *name = cJSON_GetObjectItemCaseSensitive(device, "Name");
    const cJSON *model = cJSON_GetObjectItemCaseSensitive(device, "ModelId");
    if (!cJSON_IsString(model)) {
        model = cJSON_GetObjectItemCaseSensitive(device, "ModelID");
    }
    if ((cJSON_IsString(name) && sonoff_contains_ignore_case(name->valuestring, "trv")) ||
        (cJSON_IsString(model) && sonoff_contains_ignore_case(model->valuestring, "trv"))) {
        type |= SONOFF_ZIGBEE_DEVICE_TRV;
    }
    if (cJSON_IsString(model) &&
        (sonoff_contains_ignore_case(model->valuestring, "snzb-02") ||
         sonoff_contains_ignore_case(model->valuestring, "temperature sensor"))) {
        type |= SONOFF_ZIGBEE_DEVICE_SENSOR;
    }
    return type;
}

static int sonoff_find_device_by_ieee_locked(uint64_t ieee_address)
{
    if (ieee_address == 0) {
        return -1;
    }
    for (size_t i = 0; i < s_device_count; i++) {
        if (s_devices[i].info.ieee_address == ieee_address) {
            return (int)i;
        }
    }
    return -1;
}

static int sonoff_find_device_by_short_locked(uint16_t short_address)
{
    for (size_t i = 0; i < s_device_count; i++) {
        if (s_devices[i].info.short_address_valid &&
            s_devices[i].info.short_address == short_address) {
            return (int)i;
        }
    }
    return -1;
}

static void sonoff_sync_zone_runtime_locked(void)
{
    for (size_t zone_index = 0; zone_index < SONOFF_ZIGBEE_ZONE_COUNT; zone_index++) {
        sonoff_zone_context_t *zone = &s_zones[zone_index];
        sonoff_zigbee_zone_state_t *state = &zone->state;
        state->sensor_ieee_address = zone->config.sensor_ieee_address;
        state->trv_ieee_address = zone->config.trv_ieee_address;
        state->damper_index = zone->config.damper_index;
        state->sensor_address_valid = false;
        state->trv_address_valid = false;

        int sensor = sonoff_find_device_by_ieee_locked(zone->config.sensor_ieee_address);
        if (sensor >= 0 && s_devices[sensor].info.short_address_valid) {
            state->sensor_address_valid = true;
            state->sensor_address = s_devices[sensor].info.short_address;
        }
        int trv = sonoff_find_device_by_ieee_locked(zone->config.trv_ieee_address);
        if (trv >= 0 && s_devices[trv].info.short_address_valid) {
            state->trv_address_valid = true;
            state->trv_address = s_devices[trv].info.short_address;
        }
    }
}

static bool sonoff_update_registry(const cJSON *device, uint16_t short_address,
                                   bool short_valid, uint64_t ieee_address)
{
    const cJSON *name = cJSON_GetObjectItemCaseSensitive(device, "Name");
    const cJSON *model = cJSON_GetObjectItemCaseSensitive(device, "ModelId");
    if (!cJSON_IsString(model)) {
        model = cJSON_GetObjectItemCaseSensitive(device, "ModelID");
    }
    uint8_t type = sonoff_detect_device_type(device);
    bool mapping_changed = false;
    bool cache_changed = false;
    uint64_t changed_ieee = 0;
    bool restore_zone[SONOFF_ZIGBEE_ZONE_COUNT] = {false};

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    int index = sonoff_find_device_by_ieee_locked(ieee_address);
    if (index < 0 && short_valid) {
        index = sonoff_find_device_by_short_locked(short_address);
    }
    if (index < 0 && s_device_count < SONOFF_MAX_DEVICES) {
        index = (int)s_device_count++;
        memset(&s_devices[index], 0, sizeof(s_devices[index]));
        cache_changed = ieee_address != 0;
    }
    if (index >= 0) {
        sonoff_zigbee_device_info_t *info = &s_devices[index].info;
        if (ieee_address != 0 && info->ieee_address != ieee_address) {
            info->ieee_address = ieee_address;
            mapping_changed = true;
            cache_changed = true;
        }
        if (short_valid && (!info->short_address_valid || info->short_address != short_address)) {
            info->short_address_valid = true;
            info->short_address = short_address;
            mapping_changed = true;
        }
        uint8_t previous_type = info->type_mask;
        /*
         * Le TRV pubblicano spesso anche "Temperature". Quel campo non deve
         * farle comparire nell'elenco dei sensori ambiente: appena viene
         * riconosciuto un attributo/modello TRV la classificazione diventa
         * esclusivamente TRV. I messaggi parziali successivi non la
         * trasformano nuovamente in sensore.
         */
        if ((type & SONOFF_ZIGBEE_DEVICE_TRV) != 0) {
            info->type_mask = SONOFF_ZIGBEE_DEVICE_TRV;
        } else if ((type & SONOFF_ZIGBEE_DEVICE_SENSOR) != 0 &&
                   (info->type_mask & SONOFF_ZIGBEE_DEVICE_TRV) == 0) {
            info->type_mask |= SONOFF_ZIGBEE_DEVICE_SENSOR;
        }
        cache_changed = cache_changed || info->type_mask != previous_type;
        if (cJSON_IsString(name) && name->valuestring[0] != '\0') {
            cache_changed = cache_changed || strcmp(info->name, name->valuestring) != 0;
            snprintf(info->name, sizeof(info->name), "%s", name->valuestring);
        }
        if (cJSON_IsString(model) && model->valuestring[0] != '\0') {
            cache_changed = cache_changed || strcmp(info->model, model->valuestring) != 0;
            snprintf(info->model, sizeof(info->model), "%s", model->valuestring);
        }
        changed_ieee = info->ieee_address;
        sonoff_sync_zone_runtime_locked();
        if (mapping_changed && changed_ieee != 0) {
            for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
                restore_zone[i] = s_zones[i].config.trv_ieee_address == changed_ieee;
            }
        }
    }
    xSemaphoreGive(s_state_mutex);

    if (cache_changed && changed_ieee != 0) {
        esp_err_t cache_err = sonoff_save_device_cache();
        if (cache_err != ESP_OK) {
            ESP_LOGE(TAG, "Salvataggio cache dispositivi Zigbee fallito: %s",
                     esp_err_to_name(cache_err));
        }
    }

    if (mapping_changed && changed_ieee != 0) {
        ESP_LOGI(TAG, "Mappa Zigbee aggiornata: IEEE 0x%016" PRIX64 "%s short 0x%04X",
                 changed_ieee, short_valid ? "" : " senza", short_address);
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            if (restore_zone[i]) {
                sonoff_schedule_zone_restore(i);
                sonoff_schedule_trv_state_read(i);
            }
        }
    }
    return index >= 0;
}

static bool sonoff_find_zone_for_short(uint16_t address, size_t *zone_index,
                                       bool *is_sensor)
{
    bool found = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    int device = sonoff_find_device_by_short_locked(address);
    uint64_t ieee = device >= 0 ? s_devices[device].info.ieee_address : 0;
    if (ieee != 0) {
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            if (s_zones[i].config.sensor_ieee_address == ieee) {
                *zone_index = i;
                *is_sensor = true;
                found = true;
                break;
            }
            if (s_zones[i].config.trv_ieee_address == ieee) {
                *zone_index = i;
                *is_sensor = false;
                found = true;
                break;
            }
        }
    }
    xSemaphoreGive(s_state_mutex);
    return found;
}

static bool sonoff_configs_valid(const sonoff_zigbee_zone_config_t *configs,
                                 size_t count)
{
    if (configs == NULL || count != SONOFF_ZIGBEE_ZONE_COUNT) {
        return false;
    }
    for (size_t i = 0; i < count; i++) {
        if (i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT &&
            (configs[i].sensor_ieee_address != 0 ||
             configs[i].damper_index != SONOFF_ZIGBEE_DAMPER_NONE)) {
            return false;
        }
        if (configs[i].damper_index != SONOFF_ZIGBEE_DAMPER_NONE &&
            configs[i].damper_index >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT) {
            return false;
        }
        for (size_t other = i + 1; other < count; other++) {
            if (configs[i].sensor_ieee_address != 0 &&
                configs[i].sensor_ieee_address == configs[other].sensor_ieee_address) {
                return false;
            }
            if (configs[i].trv_ieee_address != 0 &&
                configs[i].trv_ieee_address == configs[other].trv_ieee_address) {
                return false;
            }
            if (configs[i].damper_index != SONOFF_ZIGBEE_DAMPER_NONE &&
                configs[i].damper_index == configs[other].damper_index) {
                return false;
            }
        }
    }
    return true;
}

static void sonoff_load_config(void)
{
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        s_zones[i].config.damper_index = i < SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT
            ? (uint8_t)i : SONOFF_ZIGBEE_DAMPER_NONE;
    }

    nvs_handle_t handle;
    if (nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        ESP_LOGI(TAG, "Nessuna associazione SONOFF salvata");
        return;
    }
    size_t size = 0;
    esp_err_t err = nvs_get_blob(handle, SONOFF_CONFIG_KEY, NULL, &size);
    sonoff_zigbee_zone_config_t configs[SONOFF_ZIGBEE_ZONE_COUNT] = {0};
    configs[SONOFF_ZIGBEE_ZONE_COUNT - 1].damper_index = SONOFF_ZIGBEE_DAMPER_NONE;

    if (err == ESP_OK && size == sizeof(sonoff_persisted_config_t)) {
        sonoff_persisted_config_t saved = {0};
        err = nvs_get_blob(handle, SONOFF_CONFIG_KEY, &saved, &size);
        if (err == ESP_OK && saved.magic == SONOFF_CONFIG_MAGIC &&
            saved.version == SONOFF_CONFIG_VERSION &&
            saved.zone_count == SONOFF_ZIGBEE_ZONE_COUNT) {
            for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
                configs[i].sensor_ieee_address = saved.sensor_ieee[i];
                configs[i].trv_ieee_address = saved.trv_ieee[i];
                configs[i].damper_index = saved.damper_index[i];
            }
        } else {
            err = ESP_ERR_INVALID_VERSION;
        }
    } else if (err == ESP_OK && size == sizeof(sonoff_legacy_config_t)) {
        sonoff_legacy_config_t saved = {0};
        err = nvs_get_blob(handle, SONOFF_CONFIG_KEY, &saved, &size);
        if (err == ESP_OK && saved.magic == SONOFF_CONFIG_MAGIC &&
            saved.version == 1U && saved.zone_count == SONOFF_LEGACY_ZONE_COUNT) {
            for (size_t i = 0; i < SONOFF_LEGACY_ZONE_COUNT; i++) {
                configs[i].sensor_ieee_address = saved.sensor_ieee[i];
                configs[i].trv_ieee_address = saved.trv_ieee[i];
                configs[i].damper_index = saved.damper_index[i];
            }
            ESP_LOGI(TAG, "Configurazione delle 3 zone migrata; Bagno inizializzato senza TRV");
        } else {
            err = ESP_ERR_INVALID_VERSION;
        }
    } else if (err == ESP_OK) {
        err = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Configurazione zone SONOFF assente o non compatibile");
        return;
    }
    if (!sonoff_configs_valid(configs, SONOFF_ZIGBEE_ZONE_COUNT)) {
        ESP_LOGW(TAG, "Configurazione zone SONOFF non valida, uso associazione serrande predefinita");
        return;
    }
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        s_zones[i].config = configs[i];
        ESP_LOGW(TAG,
                 "NVS zona %u: sensore IEEE=0x%016" PRIX64
                 " TRV IEEE=0x%016" PRIX64 " serranda=%u",
                 (unsigned)(i + 1), configs[i].sensor_ieee_address,
                 configs[i].trv_ieee_address,
                 configs[i].damper_index == SONOFF_ZIGBEE_DAMPER_NONE ? 0U :
                     (unsigned)(configs[i].damper_index + 1));
    }
    ESP_LOGI(TAG, "Configurazione di %u zone caricata da NVS",
             (unsigned)SONOFF_ZIGBEE_ZONE_COUNT);
}

static esp_err_t sonoff_save_config(const sonoff_zigbee_zone_config_t *configs)
{
    sonoff_persisted_config_t saved = {
        .magic = SONOFF_CONFIG_MAGIC,
        .version = SONOFF_CONFIG_VERSION,
        .zone_count = SONOFF_ZIGBEE_ZONE_COUNT,
    };
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        saved.sensor_ieee[i] = configs[i].sensor_ieee_address;
        saved.trv_ieee[i] = configs[i].trv_ieee_address;
        saved.damper_index[i] = configs[i].damper_index;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, SONOFF_CONFIG_KEY, &saved, sizeof(saved));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    /* A successful commit must also be readable and byte-identical. */
    if (err == ESP_OK) {
        sonoff_persisted_config_t verified = {0};
        size_t verified_size = sizeof(verified);
        err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle);
        if (err == ESP_OK) {
            err = nvs_get_blob(handle, SONOFF_CONFIG_KEY, &verified, &verified_size);
            nvs_close(handle);
        }
        if (err == ESP_OK &&
            (verified_size != sizeof(verified) ||
             memcmp(&verified, &saved, sizeof(saved)) != 0)) {
            err = ESP_ERR_INVALID_RESPONSE;
        }
    }
    return err;
}

static void sonoff_load_device_cache(void)
{
    nvs_handle_t handle;
    if (nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }

    sonoff_persisted_device_cache_t cache = {0};
    size_t size = sizeof(cache);
    esp_err_t err = nvs_get_blob(handle, SONOFF_DEVICE_CACHE_KEY, &cache, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(cache) ||
        cache.magic != SONOFF_DEVICE_CACHE_MAGIC ||
        cache.version != SONOFF_DEVICE_CACHE_VERSION ||
        cache.count > SONOFF_MAX_DEVICES) {
        return;
    }

    s_device_count = 0;
    for (size_t i = 0; i < cache.count; i++) {
        const sonoff_persisted_device_t *saved = &cache.devices[i];
        if (saved->ieee_address == 0 || saved->type_mask == 0) {
            continue;
        }
        sonoff_zigbee_device_info_t *info = &s_devices[s_device_count++].info;
        memset(info, 0, sizeof(*info));
        info->ieee_address = saved->ieee_address;
        info->type_mask = saved->type_mask;
        memcpy(info->name, saved->name, sizeof(info->name));
        memcpy(info->model, saved->model, sizeof(info->model));
        info->name[sizeof(info->name) - 1] = '\0';
        info->model[sizeof(info->model) - 1] = '\0';
        /* Lo short address non viene mai ripristinato: va risolto via ZbInfo. */
        info->short_address_valid = false;
    }
    ESP_LOGI(TAG, "Cache dispositivi Zigbee caricata da NVS: %u dispositivi",
             (unsigned)s_device_count);
}

static void sonoff_load_hub_topic(void)
{
    nvs_handle_t handle;
    if (nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    char saved[SONOFF_HUB_TOPIC_LENGTH] = {0};
    size_t length = sizeof(saved);
    esp_err_t err = nvs_get_str(handle, SONOFF_HUB_TOPIC_KEY, saved, &length);
    nvs_close(handle);
    if (err == ESP_OK && saved[0] != '\0' && strchr(saved, '/') == NULL &&
        strchr(saved, '+') == NULL && strchr(saved, '#') == NULL) {
        snprintf(s_hub_topic, sizeof(s_hub_topic), "%s", saved);
        ESP_LOGI(TAG, "Topic hub Zigbee caricato da NVS: %s", s_hub_topic);
    }
}

static esp_err_t sonoff_save_device_cache(void)
{
    sonoff_persisted_device_cache_t cache = {
        .magic = SONOFF_DEVICE_CACHE_MAGIC,
        .version = SONOFF_DEVICE_CACHE_VERSION,
    };

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < s_device_count && cache.count < SONOFF_MAX_DEVICES; i++) {
        const sonoff_zigbee_device_info_t *info = &s_devices[i].info;
        if (info->ieee_address == 0 || info->type_mask == 0) {
            continue;
        }
        sonoff_persisted_device_t *saved = &cache.devices[cache.count++];
        saved->ieee_address = info->ieee_address;
        saved->type_mask = info->type_mask;
        memcpy(saved->name, info->name, sizeof(saved->name));
        memcpy(saved->model, info->model, sizeof(saved->model));
    }
    xSemaphoreGive(s_state_mutex);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, SONOFF_DEVICE_CACHE_KEY, &cache, sizeof(cache));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static void sonoff_load_last_temperatures(void)
{
    nvs_handle_t handle;
    if (nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    sonoff_persisted_temperatures_t saved = {0};
    size_t size = 0;
    esp_err_t err = nvs_get_blob(handle, SONOFF_TEMPERATURE_KEY, NULL, &size);
    if (err == ESP_OK && size == sizeof(saved)) {
        err = nvs_get_blob(handle, SONOFF_TEMPERATURE_KEY, &saved, &size);
    } else if (err == ESP_OK && size == sizeof(sonoff_legacy_temperatures_t)) {
        sonoff_legacy_temperatures_t legacy = {0};
        err = nvs_get_blob(handle, SONOFF_TEMPERATURE_KEY, &legacy, &size);
        if (err == ESP_OK && legacy.magic == SONOFF_TEMPERATURE_MAGIC &&
            legacy.version == 1U && legacy.zone_count == SONOFF_LEGACY_ZONE_COUNT) {
            saved.magic = legacy.magic;
            saved.version = SONOFF_TEMPERATURE_VERSION;
            saved.zone_count = SONOFF_ZIGBEE_ZONE_COUNT;
            saved.valid_mask = legacy.valid_mask;
            memcpy(saved.sensor_ieee, legacy.sensor_ieee, sizeof(legacy.sensor_ieee));
            memcpy(saved.temperature_c, legacy.temperature_c, sizeof(legacy.temperature_c));
        } else {
            err = ESP_ERR_INVALID_VERSION;
        }
    } else if (err == ESP_OK) {
        err = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(handle);
    if (err != ESP_OK || saved.magic != SONOFF_TEMPERATURE_MAGIC ||
        saved.version != SONOFF_TEMPERATURE_VERSION ||
        saved.zone_count != SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        bool valid = (saved.valid_mask & (1U << i)) != 0;
        if (valid && saved.sensor_ieee[i] != 0 &&
            saved.sensor_ieee[i] == s_zones[i].config.sensor_ieee_address &&
            isfinite(saved.temperature_c[i])) {
            s_zones[i].state.ambient_temperature_valid = true;
            s_zones[i].state.ambient_temperature_c = saved.temperature_c[i];
            /* Il valore e valido per la visualizzazione ma non e una misura
             * fresca: timestamp zero e sensore offline ne vietano l'invio TRV. */
            s_zones[i].state.ambient_temperature_timestamp_ms = 0;
            ESP_LOGI(TAG, "Zona %u: ultima temperatura %.2f C caricata da NVS",
                     (unsigned)(i + 1), (double)saved.temperature_c[i]);
        }
    }
}

static esp_err_t sonoff_save_last_temperatures(void)
{
    sonoff_persisted_temperatures_t saved = {
        .magic = SONOFF_TEMPERATURE_MAGIC,
        .version = SONOFF_TEMPERATURE_VERSION,
        .zone_count = SONOFF_ZIGBEE_ZONE_COUNT,
    };

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        saved.sensor_ieee[i] = s_zones[i].config.sensor_ieee_address;
        if (s_zones[i].state.ambient_temperature_valid &&
            saved.sensor_ieee[i] != 0 &&
            isfinite(s_zones[i].state.ambient_temperature_c)) {
            saved.valid_mask |= (uint8_t)(1U << i);
            saved.temperature_c[i] = s_zones[i].state.ambient_temperature_c;
        }
    }
    xSemaphoreGive(s_state_mutex);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, SONOFF_TEMPERATURE_KEY, &saved, sizeof(saved));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static void sonoff_load_last_setpoints(void)
{
    nvs_handle_t handle;
    if (nvs_open(SONOFF_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    sonoff_persisted_setpoints_t saved = {0};
    size_t size = 0;
    esp_err_t err = nvs_get_blob(handle, SONOFF_SETPOINT_KEY, NULL, &size);
    if (err == ESP_OK && size == sizeof(saved)) {
        err = nvs_get_blob(handle, SONOFF_SETPOINT_KEY, &saved, &size);
    } else if (err == ESP_OK && size == sizeof(sonoff_legacy_setpoints_t)) {
        sonoff_legacy_setpoints_t legacy = {0};
        err = nvs_get_blob(handle, SONOFF_SETPOINT_KEY, &legacy, &size);
        if (err == ESP_OK && legacy.magic == SONOFF_SETPOINT_MAGIC &&
            legacy.version == 1U && legacy.zone_count == SONOFF_LEGACY_ZONE_COUNT) {
            saved.magic = legacy.magic;
            saved.version = SONOFF_SETPOINT_VERSION;
            saved.zone_count = SONOFF_ZIGBEE_ZONE_COUNT;
            saved.valid_mask = legacy.valid_mask;
            memcpy(saved.trv_ieee, legacy.trv_ieee, sizeof(legacy.trv_ieee));
            memcpy(saved.setpoint_c, legacy.setpoint_c, sizeof(legacy.setpoint_c));
        } else {
            err = ESP_ERR_INVALID_VERSION;
        }
    } else if (err == ESP_OK) {
        err = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(handle);
    if (err != ESP_OK || saved.magic != SONOFF_SETPOINT_MAGIC ||
        saved.version != SONOFF_SETPOINT_VERSION ||
        saved.zone_count != SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        bool valid = (saved.valid_mask & (1U << i)) != 0;
        if (valid && saved.trv_ieee[i] != 0 &&
            saved.trv_ieee[i] == s_zones[i].config.trv_ieee_address &&
            isfinite(saved.setpoint_c[i])) {
            s_zones[i].state.trv_setpoint_valid = true;
            s_zones[i].state.trv_setpoint_c = saved.setpoint_c[i];
            ESP_LOGI(TAG, "Zona %u: ultimo setpoint TRV %.2f C caricato da NVS",
                     (unsigned)(i + 1), (double)saved.setpoint_c[i]);
        }
    }
}

static esp_err_t sonoff_save_last_setpoints(void)
{
    sonoff_persisted_setpoints_t saved = {
        .magic = SONOFF_SETPOINT_MAGIC,
        .version = SONOFF_SETPOINT_VERSION,
        .zone_count = SONOFF_ZIGBEE_ZONE_COUNT,
    };

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        saved.trv_ieee[i] = s_zones[i].config.trv_ieee_address;
        if (s_zones[i].state.trv_setpoint_valid &&
            saved.trv_ieee[i] != 0 &&
            isfinite(s_zones[i].state.trv_setpoint_c)) {
            saved.valid_mask |= (uint8_t)(1U << i);
            saved.setpoint_c[i] = s_zones[i].state.trv_setpoint_c;
        }
    }
    xSemaphoreGive(s_state_mutex);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SONOFF_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, SONOFF_SETPOINT_KEY, &saved, sizeof(saved));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static esp_err_t sonoff_enqueue_command(const sonoff_command_t *command)
{
    if (!s_initialized || s_command_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xQueueSend(s_command_queue, command, 0) != pdTRUE) {
        ESP_LOGE(TAG, "Coda comandi MQTT piena");
        return ESP_ERR_NO_MEM;
    }
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
    return ESP_OK;
}

static bool sonoff_associated_addresses_resolved_locked(void)
{
    bool have_associations = false;
    for (size_t zone = 0; zone < SONOFF_ZIGBEE_ZONE_COUNT; zone++) {
        uint64_t addresses[] = {
            s_zones[zone].config.sensor_ieee_address,
            s_zones[zone].config.trv_ieee_address,
        };
        for (size_t i = 0; i < 2; i++) {
            if (addresses[i] == 0) {
                continue;
            }
            have_associations = true;
            int device = sonoff_find_device_by_ieee_locked(addresses[i]);
            if (device < 0 || !s_devices[device].info.short_address_valid) {
                return false;
            }
        }
    }
    return have_associations;
}

static uint64_t sonoff_zone_trv_ieee(size_t zone_index)
{
    uint64_t ieee;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    ieee = s_zones[zone_index].config.trv_ieee_address;
    xSemaphoreGive(s_state_mutex);
    return ieee;
}

static void sonoff_schedule_trv_state_read(size_t zone_index)
{
    if (zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }

    uint64_t trv_ieee = sonoff_zone_trv_ieee(zone_index);
    if (trv_ieee == 0) {
        return;
    }

    sonoff_command_t command = {
        .type = SONOFF_COMMAND_TRV_STATE_READ,
        .zone_index = zone_index,
        .trv_ieee_address = trv_ieee,
    };
    esp_err_t err = sonoff_enqueue_command(&command);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Zona %u: lettura stato TRV non accodata: %s",
                 (unsigned)(zone_index + 1), esp_err_to_name(err));
    }
}

static esp_err_t sonoff_queue_sensor_source(size_t zone_index,
                                            sonoff_trv_sensor_source_t source,
                                            bool force)
{
    (void)force;
    bool should_queue = false;
    bool had_pending;
    sonoff_trv_sensor_source_t previous_pending_source;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zone_context_t *zone = &s_zones[zone_index];
    had_pending = zone->source_command_pending;
    previous_pending_source = zone->pending_sensor_source;
    zone->desired_sensor_source = source;
    if (zone->config.trv_ieee_address != 0 &&
        (!zone->source_command_pending || zone->pending_sensor_source != source)) {
        should_queue = true;
        zone->source_command_pending = true;
        zone->pending_sensor_source = source;
    }
    uint64_t trv_ieee = zone->config.trv_ieee_address;
    xSemaphoreGive(s_state_mutex);

    if (!should_queue) {
        return ESP_OK;
    }
    sonoff_command_t command = {
        .type = SONOFF_COMMAND_SENSOR_SOURCE,
        .zone_index = zone_index,
        .trv_ieee_address = trv_ieee,
        .value = (int16_t)source,
    };
    esp_err_t err = sonoff_enqueue_command(&command);
    if (err != ESP_OK) {
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        if (zone->pending_sensor_source == source) {
            zone->source_command_pending = had_pending;
            zone->pending_sensor_source = previous_pending_source;
        }
        xSemaphoreGive(s_state_mutex);
    }
    return err;
}

static void sonoff_schedule_zone_restore(size_t zone_index)
{
    sonoff_trv_sensor_source_t source;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zone_context_t *zone = &s_zones[zone_index];
    source = zone->desired_sensor_source;
    xSemaphoreGive(s_state_mutex);

    sonoff_queue_sensor_source(zone_index, source, true);
}

static void sonoff_set_mqtt_connected(bool connected)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_mqtt_connected = connected;
    if (!connected) {
        s_bridge_online = false;
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            s_zones[i].state.sensor_online = false;
            s_zones[i].state.trv_online = false;
        }
    }
    xSemaphoreGive(s_state_mutex);
}

static void sonoff_handle_sensor_message(size_t zone_index, const cJSON *device,
                                         uint16_t address, int64_t now_ms,
                                         bool info_message)
{
    double temperature;
    double humidity;
    uint8_t endpoint;
    uint8_t link_quality;
    uint8_t battery_percent;
    uint32_t last_seen_seconds;
    bool reachable;
    bool has_temperature = sonoff_json_number(device, "Temperature", &temperature);
    bool has_humidity = sonoff_json_number(device, "Humidity", &humidity);
    bool has_endpoint = sonoff_json_u8(device, "Endpoint", &endpoint);
    bool has_link_quality = sonoff_json_u8(device, "LinkQuality", &link_quality);
    bool has_battery = sonoff_json_battery_percent(device, &battery_percent);
    bool has_reachable = sonoff_json_bool(device, "Reachable", &reachable);
    bool has_last_seen = sonoff_json_u32(device, "LastSeen", &last_seen_seconds);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zigbee_zone_state_t *state = &s_zones[zone_index].state;
    if (info_message) {
        if (has_reachable) {
            state->sensor_reachable_valid = true;
            state->sensor_reachable = reachable;
            state->sensor_online = reachable;
        }
        if (has_last_seen) {
            int64_t age_ms = (int64_t)last_seen_seconds * 1000LL;
            state->sensor_zbinfo_last_seen_valid = true;
            state->sensor_zbinfo_last_seen_seconds = last_seen_seconds;
            state->sensor_last_seen_ms = age_ms < now_ms ? now_ms - age_ms : 1;
        }
    } else {
        state->sensor_online = true;
        state->sensor_reachable_valid = true;
        state->sensor_reachable = true;
        state->sensor_last_seen_ms = now_ms;
    }
    if (has_temperature) {
        state->ambient_temperature_valid = true;
        state->ambient_temperature_c = (float)temperature;
        if (!info_message) {
            state->ambient_temperature_timestamp_ms = now_ms;
        } else if (has_last_seen) {
            state->ambient_temperature_timestamp_ms = state->sensor_last_seen_ms;
        }
    }
    if (has_humidity) {
        state->humidity_valid = true;
        state->humidity_percent = (float)humidity;
    }
    if (has_endpoint) {
        state->sensor_endpoint_valid = true;
        state->sensor_endpoint = endpoint;
    }
    if (has_link_quality) {
        state->sensor_link_quality_valid = true;
        state->sensor_link_quality = link_quality;
    }
    if (has_battery) {
        state->sensor_battery_valid = true;
        state->sensor_battery_percent = battery_percent;
    }
    xSemaphoreGive(s_state_mutex);

    ESP_LOGI(TAG, "Zona %u sensore 0x%04X ricevuto%s%s%s%s",
             (unsigned)(zone_index + 1), address,
             has_temperature ? " Temperature" : "",
             has_humidity ? " Humidity" : "",
             has_endpoint ? " Endpoint" : "",
             has_link_quality ? " LinkQuality" : "");
    if (has_temperature && !info_message) {
        ESP_LOGI(TAG, "Zona %u temperatura ambiente %.2f C",
                 (unsigned)(zone_index + 1), temperature);
        esp_err_t save_err = sonoff_save_last_temperatures();
        if (save_err != ESP_OK) {
            ESP_LOGE(TAG, "Salvataggio ultima temperatura zona %u fallito: %s",
                     (unsigned)(zone_index + 1), esp_err_to_name(save_err));
        }
    }
}

static void sonoff_handle_trv_message(size_t zone_index, const cJSON *device,
                                      uint16_t address, int64_t now_ms,
                                      bool info_message)
{
    double local_temperature;
    double setpoint;
    double external_raw;
    double source_raw;
    sonoff_trv_system_mode_t system_mode;
    uint8_t endpoint;
    uint8_t link_quality;
    uint8_t battery_percent;
    uint32_t last_seen_seconds;
    bool reachable;
    bool power;
    bool has_local_temperature = sonoff_json_number(device, "LocalTemperature",
                                                     &local_temperature);
    bool has_setpoint = sonoff_json_number(device, "OccupiedHeatingSetpoint", &setpoint);
    bool has_power = sonoff_json_power(device, &power);
    bool has_external = sonoff_json_number(device, "FC11/600D", &external_raw);
    bool has_source = sonoff_json_number(device, "FC11/600E", &source_raw);
    bool has_system_mode = sonoff_json_system_mode(device, &system_mode);
    bool has_endpoint = sonoff_json_u8(device, "Endpoint", &endpoint);
    bool has_link_quality = sonoff_json_u8(device, "LinkQuality", &link_quality);
    bool has_battery = sonoff_json_battery_percent(device, &battery_percent);
    bool has_reachable = sonoff_json_bool(device, "Reachable", &reachable);
    bool has_last_seen = sonoff_json_u32(device, "LastSeen", &last_seen_seconds);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zigbee_zone_state_t *state = &s_zones[zone_index].state;
    if (info_message) {
        if (has_reachable) {
            state->trv_reachable_valid = true;
            state->trv_reachable = reachable;
            state->trv_online = reachable;
        }
        if (has_last_seen) {
            int64_t age_ms = (int64_t)last_seen_seconds * 1000LL;
            state->trv_zbinfo_last_seen_valid = true;
            state->trv_zbinfo_last_seen_seconds = last_seen_seconds;
            state->trv_last_seen_ms = age_ms < now_ms ? now_ms - age_ms : 1;
        }
    } else {
        state->trv_online = true;
        state->trv_reachable_valid = true;
        state->trv_reachable = true;
        state->trv_last_seen_ms = now_ms;
    }
    if (has_local_temperature) {
        state->trv_local_temperature_valid = true;
        state->trv_local_temperature_c = (float)local_temperature;
    }
    if (has_setpoint) {
        int16_t incoming_centidegrees = (int16_t)lround(setpoint * 100.0);
        sonoff_zone_context_t *zone = &s_zones[zone_index];
        if (zone->setpoint_hold_active) {
            bool matches_pending =
                abs((int)incoming_centidegrees - (int)zone->pending_setpoint_centidegrees) <= 5;
            if ((!info_message && matches_pending) ||
                now_ms >= zone->setpoint_hold_until_ms) {
                zone->setpoint_hold_active = false;
                state->trv_setpoint_valid = true;
                state->trv_setpoint_c = (float)setpoint;
            }
        } else {
            state->trv_setpoint_valid = true;
            state->trv_setpoint_c = (float)setpoint;
        }
    }
    if (has_power) {
        state->trv_power_valid = true;
        state->trv_power = power;
    }
    if (has_system_mode) {
        state->trv_system_mode_valid = true;
        state->trv_system_mode = system_mode;
    }
    if (has_external) {
        state->trv_external_temperature_valid = true;
        state->trv_external_temperature_c = (float)(external_raw / 100.0);
    }
    if (has_source && (int)source_raw >= SONOFF_TRV_SENSOR_INTERNAL &&
        (int)source_raw <= SONOFF_TRV_SENSOR_EXTERNAL) {
        state->trv_sensor_source_valid = true;
        state->trv_sensor_source = (sonoff_trv_sensor_source_t)(int)source_raw;
    }
    if (has_endpoint) {
        state->trv_endpoint_valid = true;
        state->trv_endpoint = endpoint;
    }
    if (has_link_quality) {
        state->trv_link_quality_valid = true;
        state->trv_link_quality = link_quality;
    }
    if (has_battery) {
        state->trv_battery_valid = true;
        state->trv_battery_percent = battery_percent;
    }
    xSemaphoreGive(s_state_mutex);

    ESP_LOGI(TAG, "Zona %u TRV 0x%04X aggiornata%s%s%s%s%s%s%s%s",
             (unsigned)(zone_index + 1), address,
             has_local_temperature ? " LocalTemperature" : "",
             has_setpoint ? " OccupiedHeatingSetpoint" : "",
             has_power ? " Power" : "",
             has_external ? " FC11/600D" : "",
             has_source ? " FC11/600E" : "",
             has_system_mode ? " SystemMode" : "",
             has_endpoint ? " Endpoint" : "",
             has_link_quality ? " LinkQuality" : "");
    if (has_setpoint) {
        ESP_LOGW(TAG, "Zona %u: setpoint TRV letto %.2f C",
                 (unsigned)(zone_index + 1), setpoint);
        esp_err_t save_err = sonoff_save_last_setpoints();
        if (save_err != ESP_OK) {
            ESP_LOGE(TAG, "Salvataggio setpoint TRV zona %u fallito: %s",
                     (unsigned)(zone_index + 1), esp_err_to_name(save_err));
        }
    }
}

static void sonoff_process_device_entry(const cJSON *device, bool info_message,
                                        int64_t now_ms)
{
    uint16_t short_address = 0;
    uint64_t ieee_address = 0;
    bool short_valid = sonoff_device_short_address(device, &short_address);
    sonoff_json_ieee(device, &ieee_address);
    sonoff_update_registry(device, short_address, short_valid, ieee_address);

    size_t zone_index;
    bool is_sensor;
    if (!short_valid || !sonoff_find_zone_for_short(short_address, &zone_index, &is_sensor)) {
        return;
    }
    if (is_sensor) {
        sonoff_handle_sensor_message(zone_index, device, short_address, now_ms,
                                     info_message);
    } else {
        sonoff_handle_trv_message(zone_index, device, short_address, now_ms,
                                  info_message);
    }
}

static void sonoff_process_telemetry(const char *payload, size_t length,
                                     const char *hub_topic)
{
    cJSON *root = cJSON_ParseWithLength(payload, length);
    if (root == NULL) {
        ESP_LOGE(TAG, "JSON Tasmota non valido (%u byte)", (unsigned)length);
        return;
    }

    const cJSON *state = cJSON_GetObjectItemCaseSensitive(root, "ZbState");
    const cJSON *info = cJSON_GetObjectItemCaseSensitive(root, "ZbInfo");
    const cJSON *received = cJSON_GetObjectItemCaseSensitive(root, "ZbReceived");
    if (!cJSON_IsObject(state) && !cJSON_IsObject(info) &&
        !cJSON_IsObject(received)) {
        /* Le conferme come {"ZbSend":"Done"} arrivano su RESULT ma non
         * contengono dati di stato da applicare. */
        cJSON_Delete(root);
        return;
    }

    /* Il topic viene adottato solo dopo aver verificato che il payload sia
     * realmente Zigbee. In questo modo altri Tasmota sullo stesso broker non
     * possono deviare i comandi destinati all'hub. */
    sonoff_adopt_hub_topic(hub_topic);

    int64_t now_ms = sonoff_now_ms();
    bool bridge_recovered;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bridge_recovered = !s_bridge_online;
    s_bridge_online = true;
    s_bridge_last_seen_ms = now_ms;
    xSemaphoreGive(s_state_mutex);

    if (cJSON_IsObject(state)) {
        uint64_t ieee = 0;
        uint16_t short_address = 0;
        const cJSON *short_item = cJSON_GetObjectItemCaseSensitive(state, "ShortAddr");
        bool short_valid = cJSON_IsString(short_item) &&
                           sonoff_parse_short_address(short_item->valuestring, &short_address);
        if (sonoff_json_ieee(state, &ieee) && short_valid) {
            sonoff_update_registry(state, short_address, true, ieee);
        }
    }

    if (cJSON_IsObject(info)) {
        for (const cJSON *device = info->child; device != NULL; device = device->next) {
            if (cJSON_IsObject(device)) {
                sonoff_process_device_entry(device, true, now_ms);
            }
        }
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        if (sonoff_associated_addresses_resolved_locked()) {
            ESP_LOGW(TAG, "ZbInfo completato: associazioni runtime risolte");
        }
        xSemaphoreGive(s_state_mutex);
    }

    if (cJSON_IsObject(received)) {
        for (const cJSON *device = received->child; device != NULL; device = device->next) {
            if (cJSON_IsObject(device)) {
                sonoff_process_device_entry(device, false, now_ms);
            }
        }
    } else if (!cJSON_IsObject(info) && !cJSON_IsObject(state)) {
        ESP_LOGW(TAG, "Messaggio SENSOR senza ZbReceived/ZbInfo/ZbState");
    }

    if (bridge_recovered) {
        ESP_LOGI(TAG, "Comunicazione con sonoffHub ripristinata");
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            sonoff_schedule_zone_restore(i);
            sonoff_schedule_trv_state_read(i);
        }
    }
    cJSON_Delete(root);
}

static void sonoff_clear_pending_command(const sonoff_command_t *command)
{
    if (command->zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zone_context_t *zone = &s_zones[command->zone_index];
    if (zone->config.trv_ieee_address == command->trv_ieee_address) {
        if (command->type == SONOFF_COMMAND_SENSOR_SOURCE &&
            zone->pending_sensor_source == (sonoff_trv_sensor_source_t)command->value) {
            zone->source_command_pending = false;
        }
    }
    xSemaphoreGive(s_state_mutex);
}

static bool sonoff_resolve_command_address(const sonoff_command_t *command,
                                           uint16_t *short_address)
{
    bool resolved = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (command->zone_index < SONOFF_ZIGBEE_ZONE_COUNT &&
        s_zones[command->zone_index].config.trv_ieee_address == command->trv_ieee_address) {
        int device = sonoff_find_device_by_ieee_locked(command->trv_ieee_address);
        if (device >= 0 && s_devices[device].info.short_address_valid) {
            *short_address = s_devices[device].info.short_address;
            resolved = true;
        }
    }
    xSemaphoreGive(s_state_mutex);
    return resolved;
}

static bool sonoff_resolve_rule_addresses(const sonoff_command_t *command,
                                          uint16_t *sensor_address,
                                          uint16_t *trv_address)
{
    bool resolved = false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (command->zone_index < SONOFF_ZIGBEE_ZONE_COUNT &&
        s_zones[command->zone_index].config.sensor_ieee_address ==
            command->sensor_ieee_address &&
        s_zones[command->zone_index].config.trv_ieee_address ==
            command->trv_ieee_address) {
        int sensor = sonoff_find_device_by_ieee_locked(command->sensor_ieee_address);
        int trv = sonoff_find_device_by_ieee_locked(command->trv_ieee_address);
        if (sensor >= 0 && trv >= 0 &&
            s_devices[sensor].info.short_address_valid &&
            s_devices[trv].info.short_address_valid) {
            *sensor_address = s_devices[sensor].info.short_address;
            *trv_address = s_devices[trv].info.short_address;
            resolved = true;
        }
    }
    xSemaphoreGive(s_state_mutex);
    return resolved;
}

static bool sonoff_rule_command_is_current(const sonoff_command_t *command)
{
    bool current;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    current = command->zone_index < SONOFF_ZIGBEE_ZONE_COUNT &&
              s_zones[command->zone_index].config.sensor_ieee_address ==
                  command->sensor_ieee_address &&
              s_zones[command->zone_index].config.trv_ieee_address ==
                  command->trv_ieee_address;
    xSemaphoreGive(s_state_mutex);
    return current;
}

static bool sonoff_format_weekly_raw(const sonoff_command_t *command,
                                     char *raw, size_t raw_size)
{
    if (command == NULL || raw == NULL ||
        command->transition_count == 0 ||
        command->transition_count > SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS) {
        return false;
    }

    int raw_length = snprintf(raw, raw_size, "%02X%02X01",
                              (unsigned)command->transition_count,
                              (unsigned)command->day_bitmap);
    for (size_t i = 0; i < command->transition_count && raw_length > 0; i++) {
        uint16_t minute = command->transitions[i].minute_of_day;
        uint16_t temperature = command->transitions[i].temperature_centidegrees;
        int written = snprintf(raw + raw_length, raw_size - (size_t)raw_length,
                               "%02X%02X%02X%02X",
                               (unsigned)(minute & 0xFFU), (unsigned)(minute >> 8),
                               (unsigned)(temperature & 0xFFU),
                               (unsigned)(temperature >> 8));
        if (written != 8 || (size_t)written >= raw_size - (size_t)raw_length) {
            return false;
        }
        raw_length += written;
    }
    return raw_length > 0;
}

static bool sonoff_weekly_encoder_self_test(void)
{
    static const char verified_expected[] =
        "0502010000A40686016608FE010807FC0334082805A406";
    sonoff_command_t verified_test = {
        .type = SONOFF_COMMAND_WEEKLY_SCHEDULE,
        .day_bitmap = 0x02,
        .transition_count = 5,
        .transitions = {
            {.minute_of_day = 0,    .temperature_centidegrees = 1700},
            {.minute_of_day = 390,  .temperature_centidegrees = 2150},
            {.minute_of_day = 510,  .temperature_centidegrees = 1800},
            {.minute_of_day = 1020, .temperature_centidegrees = 2100},
            {.minute_of_day = 1320, .temperature_centidegrees = 1700},
        },
    };
    char raw[7 + SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS * 8];
    if (!sonoff_format_weekly_raw(&verified_test, raw, sizeof(raw)) ||
        strcmp(raw, verified_expected) != 0) {
        return false;
    }

    /* Quattro fasce predefinite, bitmap domenica. Nessun valore e 19.0 C. */
    static const char four_band_expected[] =
        "0401010000A40686016608FC0334082805A406";
    sonoff_command_t four_band_test = {
        .type = SONOFF_COMMAND_WEEKLY_SCHEDULE,
        .day_bitmap = 0x01,
        .transition_count = 4,
        .transitions = {
            {.minute_of_day = 0,    .temperature_centidegrees = 1700},
            {.minute_of_day = 390,  .temperature_centidegrees = 2150},
            {.minute_of_day = 1020, .temperature_centidegrees = 2100},
            {.minute_of_day = 1320, .temperature_centidegrees = 1700},
        },
    };
    return sonoff_format_weekly_raw(&four_band_test, raw, sizeof(raw)) &&
           strcmp(raw, four_band_expected) == 0;
}

static bool sonoff_publish_command(const sonoff_command_t *command)
{
    if (!s_transport.mqtt_open || s_transport.client == NULL) {
        return false;
    }
    if (command->type == SONOFF_COMMAND_DISCOVER) {
        char topic[64];
        if (!sonoff_format_command_topic(topic, sizeof(topic), "ZbInfo")) {
            return true;
        }
        mg_mqtt_pub(s_transport.client, mg_str(topic), mg_str(""), 0, false);
        ESP_LOGI(TAG, "MQTT PUB %s: richiesta elenco dispositivi", topic);
        return true;
    }
    if (command->type == SONOFF_COMMAND_DEVICE_INFO) {
        char topic[64];
        if (!sonoff_format_command_topic(topic, sizeof(topic), "ZbInfo")) {
            return true;
        }
        char ieee[19];
        int length = snprintf(ieee, sizeof(ieee), "0x%016" PRIX64,
                              command->info_ieee_address);
        if (length != 18) {
            ESP_LOGE(TAG, "Impossibile formattare IEEE per ZbInfo");
            return true;
        }
        mg_mqtt_pub(s_transport.client, mg_str(topic),
                    mg_str_n(ieee, (size_t)length), 0, false);
        ESP_LOGI(TAG, "MQTT PUB %s: %s", topic, ieee);
        return true;
    }
    if (command->type == SONOFF_COMMAND_RULE_CONFIG) {
        if (command->zone_index >= SONOFF_ZIGBEE_TASMOTA_RULE_COUNT) {
            ESP_LOGE(TAG, "Rule Tasmota non prevista per la zona %u",
                     (unsigned)(command->zone_index + 1));
            return true;
        }
        if (!sonoff_rule_command_is_current(command)) {
            ESP_LOGI(TAG, "Aggiornamento Rule zona %u superato da una nuova associazione",
                     (unsigned)(command->zone_index + 1));
            return true;
        }
        char command_name[12];
        int command_length = snprintf(command_name, sizeof(command_name), "Rule%u",
                                      (unsigned)(command->zone_index + 1));
        char topic[64];
        if (command_length <= 0 || command_length >= (int)sizeof(command_name) ||
            !sonoff_format_command_topic(topic, sizeof(topic), command_name)) {
            ESP_LOGE(TAG, "Impossibile formattare il topic Rule della zona %u",
                     (unsigned)(command->zone_index + 1));
            return true;
        }
        size_t topic_length = strlen(topic);

        if (command->sensor_ieee_address == 0 || command->trv_ieee_address == 0) {
            mg_mqtt_pub(s_transport.client, mg_str_n(topic, (size_t)topic_length),
                        mg_str("0"), 0, false);
            ESP_LOGI(TAG, "MQTT PUB %s: 0 (Rule zona %u disabilitata)", topic,
                     (unsigned)(command->zone_index + 1));
            return true;
        }

        uint16_t sensor_address;
        uint16_t trv_address;
        if (!sonoff_resolve_rule_addresses(command, &sensor_address, &trv_address)) {
            ESP_LOGW(TAG,
                     "Rule zona %u in attesa: short address SNZB/TRV non ancora risolti",
                     (unsigned)(command->zone_index + 1));
            return false;
        }

        unsigned zone_num = (unsigned)(command->zone_index + 1);
        char rule[256];
        int rule_length = snprintf(
            rule, sizeof(rule),
            "ON ZbReceived#0x%04X#Temperature DO Backlog CalcRes 0; Var%u %%value%%; "
            "Mult%u 100; Event SendTRV%u ENDON ON Event#SendTRV%u DO ZbSend "
            "{\"Device\":\"0x%04X\",\"Write\":{\"FC11/600D%%29\":%%var%u%%}} ENDON",
            sensor_address, zone_num, zone_num, zone_num, zone_num, trv_address,
            zone_num);
        if (rule_length <= 0 || rule_length >= (int)sizeof(rule)) {
            ESP_LOGE(TAG, "Impossibile formattare Rule%u",
                     (unsigned)(command->zone_index + 1));
            return true;
        }
        mg_mqtt_pub(s_transport.client, mg_str_n(topic, (size_t)topic_length),
                    mg_str_n(rule, (size_t)rule_length), 0, false);
        mg_mqtt_pub(s_transport.client, mg_str_n(topic, (size_t)topic_length),
                    mg_str("1"), 0, false);
        ESP_LOGI(TAG, "MQTT PUB %s: %s", topic, rule);
        ESP_LOGI(TAG, "MQTT PUB %s: 1 (Rule zona %u abilitata)", topic,
                 (unsigned)(command->zone_index + 1));
        return true;
    }

    uint16_t trv_address;
    if (!sonoff_resolve_command_address(command, &trv_address)) {
        ESP_LOGW(TAG, "Comando zona %u rinviato: short address TRV non ancora risolto",
                 (unsigned)(command->zone_index + 1));
        sonoff_clear_pending_command(command);
        return true;
    }

    char payload[192];
    int length = -1;
    switch (command->type) {
        case SONOFF_COMMAND_TRV_STATE_READ:
            length = snprintf(payload, sizeof(payload),
                              "{\"Device\":\"0x%04X\",\"Read\":{"
                              "\"LocalTemperature\":true,"
                              "\"OccupiedHeatingSetpoint\":true,"
                              "\"SystemMode\":true}}",
                              trv_address);
            break;
        case SONOFF_COMMAND_SETPOINT: {
            bool superseded = false;
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            const sonoff_zone_context_t *zone = &s_zones[command->zone_index];
            if (zone->config.trv_ieee_address == command->trv_ieee_address &&
                zone->setpoint_hold_active &&
                command->value != zone->pending_setpoint_centidegrees) {
                superseded = true;
            }
            xSemaphoreGive(s_state_mutex);
            if (superseded) {
                return true;
            }
            length = snprintf(payload, sizeof(payload),
                              "{\"Device\":\"0x%04X\",\"Write\":{\"0201/0012%%29\":%d}}",
                              trv_address, command->value);
            break;
        }
        case SONOFF_COMMAND_SENSOR_SOURCE:
            length = snprintf(payload, sizeof(payload),
                              "{\"Device\":\"0x%04X\",\"Write\":{\"FC11/600E%%20\":%d}}",
                              trv_address, command->value);
            break;
        case SONOFF_COMMAND_SYSTEM_MODE:
            length = snprintf(payload, sizeof(payload),
                              "{\"Device\":\"0x%04X\",\"Write\":{\"SystemMode\":%d}}",
                              trv_address, command->value);
            break;
        case SONOFF_COMMAND_WEEKLY_SCHEDULE: {
            char raw[7 + SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS * 8];
            if (sonoff_format_weekly_raw(command, raw, sizeof(raw))) {
                length = snprintf(payload, sizeof(payload),
                                  "{\"Device\":\"0x%04X\",\"Endpoint\":1,"
                                  "\"Send\":\"0201!01/%s\"}",
                                  trv_address, raw);
            }
            break;
        }
        default:
            return true;
    }
    if (length <= 0 || length >= (int)sizeof(payload)) {
        ESP_LOGE(TAG, "Impossibile formattare il comando ZbSend");
        sonoff_clear_pending_command(command);
        return true;
    }

    char topic[64];
    if (!sonoff_format_command_topic(topic, sizeof(topic), "ZbSend")) {
        ESP_LOGE(TAG, "Impossibile formattare il topic ZbSend");
        sonoff_clear_pending_command(command);
        return true;
    }
    mg_mqtt_pub(s_transport.client, mg_str(topic),
                mg_str_n(payload, (size_t)length), 0, false);
    s_transport.last_zbsend_publish_ms = sonoff_now_ms();
    ESP_LOGI(TAG, "MQTT PUB %s: %s", topic, payload);

    if (command->type == SONOFF_COMMAND_TRV_STATE_READ) {
        ESP_LOGW(TAG, "Zona %u: richiesta lettura stato TRV 0x%04X inviata",
                 (unsigned)(command->zone_index + 1), trv_address);
    }

    if (command->type == SONOFF_COMMAND_WEEKLY_SCHEDULE) {
        ESP_LOGI(TAG,
                 "ZbSend WEEKLY zona=%u trv=0x%04X giorno=0x%02X comando=%s",
                 (unsigned)(command->zone_index + 1), trv_address,
                 (unsigned)command->day_bitmap, payload);
        for (size_t i = 0; i < command->transition_count; i++) {
            uint16_t minute = command->transitions[i].minute_of_day;
            uint16_t temperature = command->transitions[i].temperature_centidegrees;
            ESP_LOGI(TAG, "  transizione %u: %02u:%02u -> %u.%02u C",
                     (unsigned)(i + 1), (unsigned)(minute / 60),
                     (unsigned)(minute % 60), (unsigned)(temperature / 100),
                     (unsigned)(temperature % 100));
        }
    } else if (command->type == SONOFF_COMMAND_SYSTEM_MODE) {
        ESP_LOGI(TAG, "ZbSend SYSTEM_MODE zona=%u trv=0x%04X modo=%s comando=%s",
                 (unsigned)(command->zone_index + 1), trv_address,
                 command->value == SONOFF_TRV_SYSTEM_MODE_AUTO ? "AUTO" : "MANUALE",
                 payload);
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    sonoff_zone_context_t *zone = &s_zones[command->zone_index];
    if (zone->config.trv_ieee_address == command->trv_ieee_address) {
        if (command->type == SONOFF_COMMAND_SENSOR_SOURCE) {
            if (zone->pending_sensor_source == (sonoff_trv_sensor_source_t)command->value) {
                zone->source_command_pending = false;
            }
        }
    }
    xSemaphoreGive(s_state_mutex);

    if (command->type == SONOFF_COMMAND_WEEKLY_SCHEDULE) {
        ESP_LOGI(TAG, "Zona %u: schedule TRV inviato, bitmap 0x%02X, %u transizioni",
                 (unsigned)(command->zone_index + 1), command->day_bitmap,
                 command->transition_count);
    } else if (command->type == SONOFF_COMMAND_SYSTEM_MODE) {
        ESP_LOGI(TAG, "Zona %u: SystemMode TRV richiesto: %d",
                 (unsigned)(command->zone_index + 1), command->value);
    }
    return true;
}

static void sonoff_mqtt_event(struct mg_connection *connection, int event,
                              void *event_data, void *handler_data)
{
    (void)handler_data;
    if (event == MG_EV_MQTT_OPEN) {
        uint8_t status = *(uint8_t *)event_data;
        if (status != 0) {
            ESP_LOGE(TAG, "Connessione MQTT rifiutata, codice %u", status);
            connection->is_closing = 1;
            return;
        }
        s_transport.mqtt_open = true;
        s_transport.last_rx_ms = sonoff_now_ms();
        s_transport.ping_outstanding = false;
        sonoff_set_mqtt_connected(true);
        mg_mqtt_sub(connection, mg_str(SONOFF_SENSOR_FILTER), 0);
        mg_mqtt_sub(connection, mg_str(SONOFF_STATE_FILTER), 0);
        mg_mqtt_sub(connection, mg_str(SONOFF_RESULT_FILTER), 0);
        ESP_LOGI(TAG, "MQTT connesso; SUB %s, %s e %s",
                 SONOFF_SENSOR_FILTER, SONOFF_STATE_FILTER, SONOFF_RESULT_FILTER);
        s_startup_zbinfo_complete = false;
        s_startup_zbinfo_attempts = 0;
        s_startup_zbinfo_next_ms = sonoff_now_ms() + SONOFF_STARTUP_ZBINFO_DELAY_MS;
        ESP_LOGI(TAG, "Scansione ZbInfo pianificata tra %u secondi",
                 (unsigned)(SONOFF_STARTUP_ZBINFO_DELAY_MS / 1000));
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            sonoff_schedule_zone_restore(i);
            sonoff_schedule_trv_state_read(i);
        }
    } else if (event == MG_EV_MQTT_MSG) {
        struct mg_mqtt_message *message = (struct mg_mqtt_message *)event_data;
        s_transport.last_rx_ms = sonoff_now_ms();
        s_transport.ping_outstanding = false;
        char hub_topic[SONOFF_HUB_TOPIC_LENGTH] = {0};
        bool sensor_topic = sonoff_extract_hub_topic(message->topic, "tele/", "/SENSOR",
                                                     hub_topic);
        bool state_topic = !sensor_topic &&
            sonoff_extract_hub_topic(message->topic, "tele/", "/STATE", hub_topic);
        bool result_topic = !sensor_topic && !state_topic &&
            sonoff_extract_hub_topic(message->topic, "stat/", "/RESULT", hub_topic);
        if (!sensor_topic && !state_topic && !result_topic) {
            return;
        }
        if (!sonoff_payload_might_be_zigbee(message->data)) {
            return;
        }
        if (message->data.len > SONOFF_MAX_MQTT_PAYLOAD) {
            ESP_LOGE(TAG, "Payload MQTT Zigbee troppo grande: %u byte",
                     (unsigned)message->data.len);
            return;
        }
        sonoff_rx_message_t rx = {.length = message->data.len};
        snprintf(rx.hub_topic, sizeof(rx.hub_topic), "%s", hub_topic);
        memcpy(rx.payload, message->data.ptr, message->data.len);
        rx.payload[message->data.len] = '\0';
        if (xQueueSend(s_rx_queue, &rx, 0) != pdTRUE) {
            ESP_LOGE(TAG, "Coda telemetria piena: messaggio scartato");
        }
    } else if (event == MG_EV_MQTT_CMD) {
        struct mg_mqtt_message *message = (struct mg_mqtt_message *)event_data;
        if (message->cmd == MQTT_CMD_PINGRESP) {
            s_transport.last_rx_ms = sonoff_now_ms();
            s_transport.ping_outstanding = false;
        }
    } else if (event == MG_EV_ERROR) {
        ESP_LOGE(TAG, "Errore client MQTT: %s", (const char *)event_data);
    } else if (event == MG_EV_CLOSE && connection == s_transport.client) {
        bool was_open = s_transport.mqtt_open;
        s_transport.client = NULL;
        s_transport.mqtt_open = false;
        s_transport.ping_outstanding = false;
        s_transport.next_connect_attempt_ms = sonoff_now_ms() + SONOFF_MQTT_RECONNECT_MS;
        sonoff_set_mqtt_connected(false);
        ESP_LOGW(TAG, "%s", was_open ? "MQTT disconnesso; riconnessione automatica"
                                      : "Broker locale non ancora disponibile; nuovo tentativo");
    }
}

static void sonoff_connect_if_needed(int64_t now_ms)
{
    if (s_transport.client != NULL || now_ms < s_transport.next_connect_attempt_ms) {
        return;
    }
    struct mg_mqtt_opts options = {
        .client_id = mg_str(SONOFF_MQTT_CLIENT_ID),
        .keepalive = SONOFF_MQTT_KEEPALIVE_SEC,
        .clean = true,
        .version = 4,
    };
    s_transport.client = mg_mqtt_connect(&s_transport.manager, SONOFF_MQTT_BROKER_URL,
                                         &options, sonoff_mqtt_event, NULL);
    if (s_transport.client == NULL) {
        s_transport.next_connect_attempt_ms = now_ms + SONOFF_MQTT_RECONNECT_MS;
        ESP_LOGE(TAG, "Avvio connessione MQTT fallito; retry tra %d ms",
                 SONOFF_MQTT_RECONNECT_MS);
    }
}

static void sonoff_update_timeouts(int64_t now_ms)
{
    bool bridge_timed_out = false;
    bool sensor_timed_out[SONOFF_ZIGBEE_ZONE_COUNT] = {false};
    bool trv_timed_out[SONOFF_ZIGBEE_ZONE_COUNT] = {false};
    uint16_t sensor_address[SONOFF_ZIGBEE_ZONE_COUNT] = {0};
    uint16_t trv_address[SONOFF_ZIGBEE_ZONE_COUNT] = {0};

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_bridge_online && now_ms - s_bridge_last_seen_ms > (int64_t)s_sensor_timeout_ms) {
        s_bridge_online = false;
        bridge_timed_out = true;
    }
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        sonoff_zigbee_zone_state_t *state = &s_zones[i].state;
        bool sensor_online = s_mqtt_connected && state->sensor_last_seen_ms > 0 &&
            now_ms - state->sensor_last_seen_ms <= (int64_t)s_sensor_timeout_ms &&
            (!state->sensor_reachable_valid || state->sensor_reachable);
        bool trv_online = s_mqtt_connected && state->trv_last_seen_ms > 0 &&
            now_ms - state->trv_last_seen_ms <= (int64_t)s_trv_timeout_ms &&
            (!state->trv_reachable_valid || state->trv_reachable);
        sensor_timed_out[i] = state->sensor_online && !sensor_online;
        trv_timed_out[i] = state->trv_online && !trv_online;
        sensor_address[i] = state->sensor_address;
        trv_address[i] = state->trv_address;
        state->sensor_online = sensor_online;
        state->trv_online = trv_online;
    }
    xSemaphoreGive(s_state_mutex);

    if (bridge_timed_out) {
        ESP_LOGW(TAG, "Timeout comunicazione sonoffHub");
    }
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        if (sensor_timed_out[i]) {
            ESP_LOGW(TAG, "Zona %u sensore 0x%04X unavailable: timeout",
                     (unsigned)(i + 1), sensor_address[i]);
        }
        if (trv_timed_out[i]) {
            ESP_LOGW(TAG, "Zona %u TRV 0x%04X offline: timeout",
                     (unsigned)(i + 1), trv_address[i]);
        }
    }
}

static void sonoff_schedule_pending_rule_updates(void)
{
    for (size_t i = 0; i < SONOFF_ZIGBEE_TASMOTA_RULE_COUNT; i++) {
        sonoff_command_t command = {
            .type = SONOFF_COMMAND_RULE_CONFIG,
            .zone_index = i,
        };
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        bool pending = s_zones[i].rule_update_pending;
        command.sensor_ieee_address = s_zones[i].config.sensor_ieee_address;
        command.trv_ieee_address = s_zones[i].config.trv_ieee_address;
        xSemaphoreGive(s_state_mutex);
        if (!pending) {
            continue;
        }

        if (command.sensor_ieee_address != 0 && command.trv_ieee_address != 0) {
            uint16_t sensor_address;
            uint16_t trv_address;
            if (!sonoff_resolve_rule_addresses(&command, &sensor_address, &trv_address)) {
                continue;
            }
        }

        esp_err_t err = sonoff_enqueue_command(&command);
        if (err == ESP_OK) {
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            if (s_zones[i].config.sensor_ieee_address == command.sensor_ieee_address &&
                s_zones[i].config.trv_ieee_address == command.trv_ieee_address) {
                s_zones[i].rule_update_pending = false;
            }
            xSemaphoreGive(s_state_mutex);
            ESP_LOGI(TAG, "Zona %u: aggiornamento Rule%u accodato",
                     (unsigned)(i + 1), (unsigned)(i + 1));
        } else {
            ESP_LOGE(TAG, "Zona %u: aggiornamento Rule non accodato: %s",
                     (unsigned)(i + 1), esp_err_to_name(err));
        }
    }
}

static void sonoff_update_startup_zbinfo(int64_t now_ms)
{
    if (s_startup_zbinfo_complete) {
        return;
    }

    bool resolved;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    resolved = sonoff_associated_addresses_resolved_locked();
    xSemaphoreGive(s_state_mutex);
    if (resolved) {
        s_startup_zbinfo_complete = true;
        s_startup_zbinfo_next_ms = 0;
        ESP_LOGI(TAG, "Scansione ZbInfo iniziale completata dopo %u tentativi",
                 (unsigned)s_startup_zbinfo_attempts);
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            sonoff_schedule_zone_restore(i);
            sonoff_schedule_trv_state_read(i);
        }
        return;
    }

    if (!s_transport.mqtt_open || s_startup_zbinfo_next_ms == 0 ||
        now_ms < s_startup_zbinfo_next_ms) {
        return;
    }
    if (s_startup_zbinfo_attempts >= SONOFF_STARTUP_ZBINFO_MAX_ATTEMPTS) {
        ESP_LOGW(TAG,
                 "Dispositivi non ancora tutti risolti; continuo la scansione ZbInfo in background");
        s_startup_zbinfo_attempts = 0;
    }

    esp_err_t err = sonoff_zigbee_refresh_devices();
    if (err == ESP_OK) {
        s_startup_zbinfo_attempts++;
        ESP_LOGI(TAG, "Tentativo ZbInfo iniziale %u/%u accodato",
                 (unsigned)s_startup_zbinfo_attempts,
                 (unsigned)SONOFF_STARTUP_ZBINFO_MAX_ATTEMPTS);
    } else {
        ESP_LOGW(TAG, "Tentativo ZbInfo iniziale non accodato: %s",
                 esp_err_to_name(err));
    }
    s_startup_zbinfo_next_ms = now_ms + SONOFF_STARTUP_ZBINFO_RETRY_MS;
}

static void sonoff_controller_task(void *arg)
{
    (void)arg;
    mg_mgr_init(&s_transport.manager);
    int64_t last_maintenance_ms = 0;
    while (true) {
        int64_t now_ms = sonoff_now_ms();
        sonoff_connect_if_needed(now_ms);
        mg_mgr_poll(&s_transport.manager, 25);

        sonoff_rx_message_t rx;
        for (int i = 0; i < 4 && xQueueReceive(s_rx_queue, &rx, 0) == pdTRUE; i++) {
            sonoff_process_telemetry(rx.payload, rx.length, rx.hub_topic);
        }
        if (s_transport.mqtt_open) {
            sonoff_command_t command;
            for (int i = 0; i < 4 && xQueuePeek(s_command_queue, &command, 0) == pdTRUE; i++) {
                bool is_zbsend = command.type != SONOFF_COMMAND_DISCOVER &&
                                 command.type != SONOFF_COMMAND_DEVICE_INFO &&
                                 command.type != SONOFF_COMMAND_RULE_CONFIG;
                now_ms = sonoff_now_ms();
                if (is_zbsend && s_transport.last_zbsend_publish_ms > 0 &&
                    now_ms - s_transport.last_zbsend_publish_ms < SONOFF_ZBSEND_GAP_MS) {
                    break;
                }
                if (!sonoff_publish_command(&command)) {
                    break;
                }
                xQueueReceive(s_command_queue, &command, 0);
            }
            now_ms = sonoff_now_ms();
            if (!s_transport.ping_outstanding &&
                now_ms - s_transport.last_rx_ms >= SONOFF_MQTT_PING_AFTER_MS) {
                mg_mqtt_ping(s_transport.client);
                s_transport.ping_outstanding = true;
                s_transport.ping_sent_ms = now_ms;
            } else if (s_transport.ping_outstanding &&
                       now_ms - s_transport.ping_sent_ms >= SONOFF_MQTT_PING_TIMEOUT_MS) {
                ESP_LOGE(TAG, "Timeout PING MQTT; forzo la riconnessione");
                s_transport.client->is_closing = 1;
            }
        }
        now_ms = sonoff_now_ms();
        if (now_ms - last_maintenance_ms >= 1000) {
            sonoff_update_timeouts(now_ms);
            sonoff_update_startup_zbinfo(now_ms);
            sonoff_schedule_pending_rule_updates();
            last_maintenance_ms = now_ms;
        }
    }
}

esp_err_t sonoff_zigbee_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    if (!sonoff_weekly_encoder_self_test()) {
        ESP_LOGE(TAG, "SELF-TEST encoder weekly schedule FALLITO");
        return ESP_ERR_INVALID_RESPONSE;
    }
    ESP_LOGW(TAG, "SELF-TEST encoder weekly schedule OK");

    s_state_mutex = xSemaphoreCreateMutex();
    s_rx_queue = xQueueCreate(SONOFF_RX_QUEUE_LENGTH, sizeof(sonoff_rx_message_t));
    s_command_queue = xQueueCreate(SONOFF_COMMAND_QUEUE_LENGTH, sizeof(sonoff_command_t));
    if (s_state_mutex == NULL || s_rx_queue == NULL || s_command_queue == NULL) {
        if (s_state_mutex != NULL) vSemaphoreDelete(s_state_mutex);
        if (s_rx_queue != NULL) vQueueDelete(s_rx_queue);
        if (s_command_queue != NULL) vQueueDelete(s_command_queue);
        s_state_mutex = NULL;
        s_rx_queue = NULL;
        s_command_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    sonoff_load_config();
    sonoff_load_device_cache();
    sonoff_load_hub_topic();
    sonoff_load_last_temperatures();
    sonoff_load_last_setpoints();
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        s_zones[i].desired_sensor_source = i < SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT
            ? SONOFF_TRV_SENSOR_EXTERNAL : SONOFF_TRV_SENSOR_INTERNAL;
    }
    sonoff_sync_zone_runtime_locked();

    s_initialized = true;
    if (xTaskCreate(sonoff_controller_task, "sonoff_zigbee", SONOFF_TASK_STACK_SIZE,
                    NULL, SONOFF_TASK_PRIORITY, &s_task) != pdPASS) {
        s_initialized = false;
        vSemaphoreDelete(s_state_mutex);
        vQueueDelete(s_rx_queue);
        vQueueDelete(s_command_queue);
        s_state_mutex = NULL;
        s_rx_queue = NULL;
        s_command_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Modulo avviato: %u zone, SUB %s",
             (unsigned)SONOFF_ZIGBEE_ZONE_COUNT, SONOFF_SENSOR_FILTER);
    return ESP_OK;
}

size_t sonoff_zigbee_zone_count(void)
{
    return SONOFF_ZIGBEE_ZONE_COUNT;
}

esp_err_t sonoff_zigbee_get_zone_state(size_t zone_index,
                                       sonoff_zigbee_zone_state_t *state)
{
    if (state == NULL || zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *state = s_zones[zone_index].state;
    state->mqtt_connected = s_mqtt_connected;
    xSemaphoreGive(s_state_mutex);
    return ESP_OK;
}

bool sonoff_zigbee_is_mqtt_connected(void)
{
    if (!s_initialized) return false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool connected = s_mqtt_connected;
    xSemaphoreGive(s_state_mutex);
    return connected;
}

bool sonoff_zigbee_is_bridge_online(void)
{
    if (!s_initialized) return false;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool online = s_bridge_online;
    xSemaphoreGive(s_state_mutex);
    return online;
}

esp_err_t sonoff_zigbee_get_hub_topic(char *topic, size_t topic_size)
{
    if (topic == NULL || topic_size == 0) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    int length = snprintf(topic, topic_size, "%s", s_hub_topic);
    xSemaphoreGive(s_state_mutex);
    return length >= 0 && (size_t)length < topic_size ? ESP_OK : ESP_ERR_INVALID_SIZE;
}

esp_err_t sonoff_zigbee_get_zone_config(size_t zone_index,
                                        sonoff_zigbee_zone_config_t *config)
{
    if (config == NULL || zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *config = s_zones[zone_index].config;
    xSemaphoreGive(s_state_mutex);
    return ESP_OK;
}

esp_err_t sonoff_zigbee_configure_zones(const sonoff_zigbee_zone_config_t *configs,
                                        size_t count)
{
    if (!sonoff_configs_valid(configs, count)) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    esp_err_t err = sonoff_save_config(configs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Salvataggio configurazione zone fallito: %s", esp_err_to_name(err));
        return err;
    }

    bool association_changed[SONOFF_ZIGBEE_ZONE_COUNT] = {false};
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        association_changed[i] =
            s_zones[i].config.sensor_ieee_address != configs[i].sensor_ieee_address ||
            s_zones[i].config.trv_ieee_address != configs[i].trv_ieee_address;
        s_zones[i].config = configs[i];
        if (association_changed[i]) {
            sonoff_zigbee_zone_state_t cleared = {0};
            s_zones[i].state = cleared;
            s_zones[i].source_command_pending = false;
            s_zones[i].rule_update_pending = i < SONOFF_ZIGBEE_TASMOTA_RULE_COUNT;
        }
        s_zones[i].desired_sensor_source = i < SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT
            ? SONOFF_TRV_SENSOR_EXTERNAL : SONOFF_TRV_SENSOR_INTERNAL;
    }
    sonoff_sync_zone_runtime_locked();
    xSemaphoreGive(s_state_mutex);

    /* Una nuova associazione puo arrivare dopo che la scansione iniziale era
     * terminata. Riarmarla rende la scoperta indipendente dall'ordine con cui
     * sensori e TRV diventano disponibili. */
    s_startup_zbinfo_complete = false;
    s_startup_zbinfo_attempts = 0;
    s_startup_zbinfo_next_ms = sonoff_now_ms() + SONOFF_STARTUP_ZBINFO_DELAY_MS;

    err = sonoff_save_last_temperatures();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Aggiornamento temperature persistenti fallito: %s",
                 esp_err_to_name(err));
    }
    esp_err_t setpoint_err = sonoff_save_last_setpoints();
    if (setpoint_err != ESP_OK) {
        ESP_LOGE(TAG, "Aggiornamento setpoint persistenti fallito: %s",
                 esp_err_to_name(setpoint_err));
    }

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        sonoff_schedule_zone_restore(i);
        sonoff_schedule_trv_state_read(i);
    }
    sonoff_schedule_pending_rule_updates();
    ESP_LOGI(TAG, "Associazioni delle quattro zone termostatiche salvate in NVS");
    return ESP_OK;
}

size_t sonoff_zigbee_device_count(sonoff_zigbee_device_type_t type)
{
    if (!s_initialized) return 0;
    size_t count = 0;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < s_device_count; i++) {
        if (s_devices[i].info.ieee_address != 0 && (s_devices[i].info.type_mask & type) != 0) count++;
    }
    xSemaphoreGive(s_state_mutex);
    return count;
}

esp_err_t sonoff_zigbee_get_device(sonoff_zigbee_device_type_t type,
                                   size_t index,
                                   sonoff_zigbee_device_info_t *device)
{
    if (device == NULL || (type != SONOFF_ZIGBEE_DEVICE_SENSOR && type != SONOFF_ZIGBEE_DEVICE_TRV)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    size_t found = 0;
    esp_err_t result = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < s_device_count; i++) {
        if (s_devices[i].info.ieee_address == 0 || (s_devices[i].info.type_mask & type) == 0) continue;
        if (found++ == index) {
            *device = s_devices[i].info;
            result = ESP_OK;
            break;
        }
    }
    xSemaphoreGive(s_state_mutex);
    return result;
}

esp_err_t sonoff_zigbee_get_device_by_ieee(uint64_t ieee_address,
                                           sonoff_zigbee_device_info_t *device)
{
    if (ieee_address == 0 || device == NULL) return ESP_ERR_INVALID_ARG;
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    esp_err_t result = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    int index = sonoff_find_device_by_ieee_locked(ieee_address);
    if (index >= 0) {
        *device = s_devices[index].info;
        result = ESP_OK;
    }
    xSemaphoreGive(s_state_mutex);
    return result;
}

esp_err_t sonoff_zigbee_refresh_devices(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint64_t addresses[SONOFF_MAX_DEVICES + SONOFF_ZIGBEE_ZONE_COUNT * 2] = {0};
    size_t address_count = 0;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (size_t i = 0; i < s_device_count; i++) {
        uint64_t ieee = s_devices[i].info.ieee_address;
        if (ieee != 0) {
            addresses[address_count++] = ieee;
        }
    }
    for (size_t zone = 0; zone < SONOFF_ZIGBEE_ZONE_COUNT; zone++) {
        uint64_t configured[] = {
            s_zones[zone].config.sensor_ieee_address,
            s_zones[zone].config.trv_ieee_address,
        };
        for (size_t candidate = 0; candidate < 2; candidate++) {
            uint64_t ieee = configured[candidate];
            if (ieee == 0) {
                continue;
            }
            bool duplicate = false;
            for (size_t existing = 0; existing < address_count; existing++) {
                if (addresses[existing] == ieee) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) {
                addresses[address_count++] = ieee;
            }
        }
    }
    xSemaphoreGive(s_state_mutex);

    sonoff_command_t discover = {.type = SONOFF_COMMAND_DISCOVER};
    esp_err_t err = sonoff_enqueue_command(&discover);
    if (err != ESP_OK) {
        return err;
    }

    for (size_t i = 0; i < address_count; i++) {
        sonoff_command_t info = {
            .type = SONOFF_COMMAND_DEVICE_INFO,
            .info_ieee_address = addresses[i],
        };
        err = sonoff_enqueue_command(&info);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ZbInfo IEEE 0x%016" PRIX64 " non accodato: %s",
                     addresses[i], esp_err_to_name(err));
            return err;
        }
    }

    ESP_LOGI(TAG, "Scansione ZbInfo one-shot: %u IEEE richiesti una sola volta",
             (unsigned)address_count);
    return ESP_OK;
}

esp_err_t sonoff_zigbee_set_sensor_timeout_ms(uint32_t timeout_ms)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (timeout_ms < 1000) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_sensor_timeout_ms = timeout_ms;
    xSemaphoreGive(s_state_mutex);
    return ESP_OK;
}

esp_err_t sonoff_zigbee_set_trv_setpoint(size_t zone_index, float temperature_c)
{
    if (zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) return ESP_ERR_INVALID_ARG;
    int16_t centidegrees;
    if (!sonoff_float_to_centidegrees(temperature_c, &centidegrees)) return ESP_ERR_INVALID_ARG;
    uint64_t trv_ieee = sonoff_zone_trv_ieee(zone_index);
    if (trv_ieee == 0) return ESP_ERR_INVALID_STATE;
    sonoff_command_t command = {
        .type = SONOFF_COMMAND_SETPOINT,
        .zone_index = zone_index,
        .trv_ieee_address = trv_ieee,
        .value = centidegrees,
    };
    esp_err_t err = sonoff_enqueue_command(&command);
    if (err == ESP_OK) {
        /* Aggiornamento ottimistico con finestra di hold per evitare rimbalzi
         * quando l'utente preme + / - piu volte in rapida sequenza. */
        int64_t now_ms = sonoff_now_ms();
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        if (s_zones[zone_index].config.trv_ieee_address == trv_ieee) {
            s_zones[zone_index].state.trv_setpoint_valid = true;
            s_zones[zone_index].state.trv_setpoint_c = centidegrees / 100.0f;
            s_zones[zone_index].setpoint_hold_active = true;
            s_zones[zone_index].pending_setpoint_centidegrees = centidegrees;
            s_zones[zone_index].setpoint_hold_until_ms = now_ms + 10000;
        }
        xSemaphoreGive(s_state_mutex);
    }
    return err;
}

esp_err_t sonoff_zigbee_set_trv_weekly_schedule(
    size_t zone_index, uint8_t day_bitmap,
    const sonoff_trv_schedule_transition_t *transitions,
    size_t transition_count)
{
    if (zone_index >= SONOFF_ZIGBEE_ZONE_COUNT || day_bitmap == 0 ||
        transitions == NULL || transition_count == 0 ||
        transition_count > SONOFF_TRV_MAX_SCHEDULE_TRANSITIONS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    for (size_t i = 0; i < transition_count; i++) {
        if (transitions[i].minute_of_day >= 24 * 60 ||
            (i > 0 && transitions[i].minute_of_day <= transitions[i - 1].minute_of_day)) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    uint64_t trv_ieee = sonoff_zone_trv_ieee(zone_index);
    if (trv_ieee == 0) return ESP_ERR_INVALID_STATE;
    sonoff_command_t command = {
        .type = SONOFF_COMMAND_WEEKLY_SCHEDULE,
        .zone_index = zone_index,
        .trv_ieee_address = trv_ieee,
        .day_bitmap = day_bitmap,
        .transition_count = (uint8_t)transition_count,
    };
    memcpy(command.transitions, transitions,
           transition_count * sizeof(command.transitions[0]));
    return sonoff_enqueue_command(&command);
}

esp_err_t sonoff_zigbee_set_trv_system_mode(size_t zone_index,
                                            sonoff_trv_system_mode_t mode)
{
    if (zone_index >= SONOFF_ZIGBEE_ZONE_COUNT ||
        (mode != SONOFF_TRV_SYSTEM_MODE_OFF &&
         mode != SONOFF_TRV_SYSTEM_MODE_AUTO &&
         mode != SONOFF_TRV_SYSTEM_MODE_MANUAL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    uint64_t trv_ieee = sonoff_zone_trv_ieee(zone_index);
    if (trv_ieee == 0) return ESP_ERR_INVALID_STATE;
    sonoff_command_t command = {
        .type = SONOFF_COMMAND_SYSTEM_MODE,
        .zone_index = zone_index,
        .trv_ieee_address = trv_ieee,
        .value = (int16_t)mode,
    };
    esp_err_t err = sonoff_enqueue_command(&command);
    if (err == ESP_OK) {
        /* Riscontro immediato in GUI; la successiva telemetria della TRV
         * conferma o corregge lo stato effettivo. */
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        if (s_zones[zone_index].config.trv_ieee_address == trv_ieee) {
            s_zones[zone_index].state.trv_system_mode_valid = true;
            s_zones[zone_index].state.trv_system_mode = mode;
            s_zones[zone_index].state.trv_power_valid = true;
            s_zones[zone_index].state.trv_power = mode != SONOFF_TRV_SYSTEM_MODE_OFF;
        }
        xSemaphoreGive(s_state_mutex);
    }
    return err;
}

esp_err_t sonoff_zigbee_select_trv_sensor(size_t zone_index,
                                          sonoff_trv_sensor_source_t source)
{
    if (zone_index >= SONOFF_ZIGBEE_ZONE_COUNT ||
        (source != SONOFF_TRV_SENSOR_INTERNAL && source != SONOFF_TRV_SENSOR_EXTERNAL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (zone_index >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT &&
        source != SONOFF_TRV_SENSOR_INTERNAL) {
        return ESP_ERR_INVALID_ARG;
    }
    return sonoff_queue_sensor_source(zone_index, source, true);
}
