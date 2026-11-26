#include "storage.h"

#include <stdio.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "climate.h"

static const char *TAG = "storage";
static const char *NVS_NAMESPACE = "canal";

static bool storage_commit_and_close(nvs_handle_t handle)
{
    esp_err_t err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Unable to commit NVS: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

void storage_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "Storage module ready");
}

void storage_load_climate(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No saved climate settings, using defaults");
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Unable to open NVS for read: %s", esp_err_to_name(err));
        return;
    }

    int32_t value = 0;
    if (nvs_get_i32(handle, "sysmode", &value) == ESP_OK &&
        value >= SYSTEM_COOLING && value <= SYSTEM_AUTO) {
        climate_set_system_mode((system_mode_t)value);
    }

    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL) {
            continue;
        }

        char key[16];
        snprintf(key, sizeof(key), "set%u", (unsigned)i);
        if (nvs_get_i32(handle, key, &value) == ESP_OK) {
            zone->setpoint = (float)value / 10.0f;
        }

        snprintf(key, sizeof(key), "mode%u", (unsigned)i);
        if (nvs_get_i32(handle, key, &value) == ESP_OK && value >= ZONE_AUTO && value <= ZONE_CLOSED) {
            zone->mode = (zone_mode_t)value;
        }
    }

    nvs_close(handle);
    climate_update_control();
    ESP_LOGI(TAG, "Climate settings loaded");
}

void storage_save_climate(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Unable to open NVS for write: %s", esp_err_to_name(err));
        return;
    }

    nvs_set_i32(handle, "sysmode", (int32_t)climate_get_system_mode());

    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL) {
            continue;
        }

        char key[16];
        snprintf(key, sizeof(key), "set%u", (unsigned)i);
        nvs_set_i32(handle, key, (int32_t)(zone->setpoint * 10.0f));

        snprintf(key, sizeof(key), "mode%u", (unsigned)i);
        nvs_set_i32(handle, key, (int32_t)zone->mode);
    }

    err = nvs_commit(handle);
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Climate settings saved");
    } else {
        ESP_LOGW(TAG, "Unable to commit NVS: %s", esp_err_to_name(err));
    }
}

bool storage_load_blob(const char *key, void *data, size_t expected_size)
{
    if (key == NULL || data == NULL || expected_size == 0) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    size_t size = expected_size;
    esp_err_t err = nvs_get_blob(handle, key, data, &size);
    nvs_close(handle);
    return err == ESP_OK && size == expected_size;
}

bool storage_save_blob(const char *key, const void *data, size_t size)
{
    if (key == NULL || data == NULL || size == 0) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }

    esp_err_t err = nvs_set_blob(handle, key, data, size);
    if (err != ESP_OK) {
        nvs_close(handle);
        return false;
    }
    return storage_commit_and_close(handle);
}

bool storage_load_string(const char *key, char *value, size_t value_size)
{
    if (key == NULL || value == NULL || value_size == 0) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    size_t size = value_size;
    esp_err_t err = nvs_get_str(handle, key, value, &size);
    nvs_close(handle);
    return err == ESP_OK;
}

bool storage_save_string(const char *key, const char *value)
{
    if (key == NULL || value == NULL) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }

    esp_err_t err = nvs_set_str(handle, key, value);
    if (err != ESP_OK) {
        nvs_close(handle);
        return false;
    }
    return storage_commit_and_close(handle);
}

bool storage_load_i32(const char *key, int32_t *value)
{
    if (key == NULL || value == NULL) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    esp_err_t err = nvs_get_i32(handle, key, value);
    nvs_close(handle);
    return err == ESP_OK;
}

bool storage_save_i32(const char *key, int32_t value)
{
    if (key == NULL) {
        return false;
    }

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }

    esp_err_t err = nvs_set_i32(handle, key, value);
    if (err != ESP_OK) {
        nvs_close(handle);
        return false;
    }
    return storage_commit_and_close(handle);
}
