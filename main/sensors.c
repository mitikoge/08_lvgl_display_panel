#include "sensors.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "climate.h"
#include "storage.h"

static const char *TAG = "sensors";

/*
 * Pin usato dal bus OneWire dei DS18B20.
 * Tutti i sensori sono collegati in parallelo sullo stesso filo DATA.
 */
#define DS18B20_GPIO GPIO_NUM_4
#define DS18B20_MAX_SENSORS 3
#define DS18B20_CONVERT_DELAY_MS 750

/*
 * Valori usati solo se non vengono trovati i sensori reali.
 * Servono per poter provare UI e logica anche senza DS18 collegati.
 */
static const float ROOM_WARM_DRIFT_C = 0.04f;
static const float ROOM_COOLING_STEP_C = 0.12f;
static const float ROOM_AMBIENT_C = 26.0f;

// Sensori DS18B20 trovati fisicamente sul bus durante l'avvio.
static uint8_t ds18_roms[DS18B20_MAX_SENSORS][8];
static float ds18_temperatures[DS18B20_MAX_SENSORS];
static bool ds18_temperature_valid[DS18B20_MAX_SENSORS];
static size_t ds18_count;
static SemaphoreHandle_t sensors_mutex;

// Protegge i tempi OneWire dalle interruzioni/task durante i bit piu delicati.
static portMUX_TYPE onewire_mux = portMUX_INITIALIZER_UNLOCKED;

/*
 * Mappatura fissa stanza -> ROM sensore.
 *
 * Cosi anche se il bus trova i sensori in ordine diverso, Camera/Sala/Open-space
 * restano sempre abbinate al sensore corretto.
 */
static uint8_t zone_ds18_roms[DS18B20_MAX_SENSORS][8] = {
    {0x28, 0x26, 0xFA, 0x0C, 0x00, 0x03, 0x24, 0x04}, // Camera
    {0x28, 0x83, 0xA3, 0x0B, 0x00, 0x03, 0x24, 0x53}, // Sala
    {0x28, 0xF3, 0xB4, 0x0B, 0x00, 0x03, 0x24, 0xE6}, // Open-space
};

static void onewire_drive_low(void)
{
    // Il bus OneWire viene tirato basso dal microcontrollore.
    gpio_set_direction(DS18B20_GPIO, GPIO_MODE_OUTPUT_OD);
    gpio_set_level(DS18B20_GPIO, 0);
}

static void onewire_release(void)
{
    // Rilascia il bus: la resistenza pull-up lo riporta alto.
    gpio_set_level(DS18B20_GPIO, 1);
    gpio_set_direction(DS18B20_GPIO, GPIO_MODE_INPUT);
}

static bool onewire_reset(void)
{
    /*
     * Reset OneWire.
     * Il master tira basso il bus, poi lo rilascia.
     * Se un sensore risponde, produce un impulso di presenza.
     */
    portENTER_CRITICAL(&onewire_mux);
    onewire_drive_low();
    esp_rom_delay_us(480);
    onewire_release();
    esp_rom_delay_us(70);

    bool present = gpio_get_level(DS18B20_GPIO) == 0;
    esp_rom_delay_us(410);
    portEXIT_CRITICAL(&onewire_mux);
    return present;
}

static void onewire_write_bit(bool bit)
{
    portENTER_CRITICAL(&onewire_mux);
    onewire_drive_low();
    if (bit) {
        esp_rom_delay_us(6);
        onewire_release();
        esp_rom_delay_us(64);
    } else {
        esp_rom_delay_us(60);
        onewire_release();
        esp_rom_delay_us(10);
    }
    portEXIT_CRITICAL(&onewire_mux);
}

static bool onewire_read_bit(void)
{
    portENTER_CRITICAL(&onewire_mux);
    onewire_drive_low();
    esp_rom_delay_us(6);
    onewire_release();
    esp_rom_delay_us(9);
    bool bit = gpio_get_level(DS18B20_GPIO) != 0;
    esp_rom_delay_us(55);
    portEXIT_CRITICAL(&onewire_mux);
    return bit;
}

static void onewire_write_byte(uint8_t value)
{
    for (int i = 0; i < 8; i++) {
        onewire_write_bit((value & 0x01) != 0);
        value >>= 1;
    }
}

static uint8_t onewire_read_byte(void)
{
    uint8_t value = 0;

    for (int i = 0; i < 8; i++) {
        if (onewire_read_bit()) {
            value |= (uint8_t)(1U << i);
        }
    }

    return value;
}

static uint8_t onewire_crc8(const uint8_t *data, size_t len)
{
    // CRC Dallas/Maxim: controlla che ROM e scratchpad non siano corrotti.
    uint8_t crc = 0;

    for (size_t i = 0; i < len; i++) {
        uint8_t inbyte = data[i];
        for (int bit = 0; bit < 8; bit++) {
            uint8_t mix = (crc ^ inbyte) & 0x01;
            crc >>= 1;
            if (mix) {
                crc ^= 0x8C;
            }
            inbyte >>= 1;
        }
    }

    return crc;
}

static bool ds18_rom_equal(const uint8_t a[8], const uint8_t b[8])
{
    for (size_t i = 0; i < 8; i++) {
        if (a[i] != b[i]) {
            return false;
        }
    }

    return true;
}

static const uint8_t *ds18_find_discovered_rom(const uint8_t target_rom[8])
{
    // Cerca sul bus un sensore con la ROM prevista per una stanza.
    for (size_t i = 0; i < ds18_count; i++) {
        if (ds18_rom_equal(ds18_roms[i], target_rom)) {
            return ds18_roms[i];
        }
    }

    return NULL;
}

static void sensors_load_saved_roms(void)
{
    for (size_t i = 0; i < DS18B20_MAX_SENSORS; i++) {
        char key[8];
        snprintf(key, sizeof(key), "rom%u", (unsigned)i);
        if (storage_load_blob(key, zone_ds18_roms[i], sizeof(zone_ds18_roms[i]))) {
            ESP_LOGI(TAG, "Loaded saved ROM for zone %u", (unsigned)i);
        }
    }
}

static void ds18_log_rom(size_t index, const uint8_t rom[8])
{
    ESP_LOGI(TAG, "DS18 #%u ROM %02X-%02X%02X%02X%02X%02X%02X%02X",
             (unsigned)index,
             rom[0],
             rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
}

static void ds18_log_temperature(size_t index, const uint8_t rom[8], const char *zone_name, float temperature)
{
    ESP_LOGI(TAG, "DS18 #%u %-10s ROM %02X-%02X%02X%02X%02X%02X%02X%02X temp %.2f C",
             (unsigned)index,
             zone_name,
             rom[0],
             rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7],
             (double)temperature);
}

static bool ds18_search_next(uint8_t rom[8], uint8_t *last_discrepancy, bool *last_device)
{
    /*
     * Algoritmo standard OneWire Search ROM.
     * Permette di scoprire tutti i dispositivi collegati allo stesso DATA.
     */
    uint8_t id_bit_number = 1;
    uint8_t last_zero = 0;
    uint8_t rom_byte_number = 0;
    uint8_t rom_byte_mask = 1;

    if (*last_device || !onewire_reset()) {
        return false;
    }

    onewire_write_byte(0xF0);

    do {
        bool id_bit = onewire_read_bit();
        bool cmp_id_bit = onewire_read_bit();
        bool search_direction;

        if (id_bit && cmp_id_bit) {
            return false;
        }

        if (id_bit != cmp_id_bit) {
            search_direction = id_bit;
        } else {
            if (id_bit_number < *last_discrepancy) {
                search_direction = (rom[rom_byte_number] & rom_byte_mask) != 0;
            } else {
                search_direction = id_bit_number == *last_discrepancy;
            }

            if (!search_direction) {
                last_zero = id_bit_number;
            }
        }

        if (search_direction) {
            rom[rom_byte_number] |= rom_byte_mask;
        } else {
            rom[rom_byte_number] &= (uint8_t)~rom_byte_mask;
        }

        onewire_write_bit(search_direction);

        id_bit_number++;
        rom_byte_mask <<= 1;
        if (rom_byte_mask == 0) {
            rom_byte_number++;
            rom_byte_mask = 1;
        }
    } while (rom_byte_number < 8);

    *last_discrepancy = last_zero;
    if (*last_discrepancy == 0) {
        *last_device = true;
    }

    return onewire_crc8(rom, 7) == rom[7];
}

static void ds18_search_bus(void)
{
    // Scansione iniziale del bus: trova e memorizza fino a 3 DS18B20.
    uint8_t last_discrepancy = 0;
    bool last_device = false;
    uint8_t rom[8] = {0};

    ds18_count = 0;

    onewire_release();
    esp_rom_delay_us(100);
    if (gpio_get_level(DS18B20_GPIO) == 0) {
        ESP_LOGW(TAG, "OneWire GPIO%d idle LOW: check DATA wiring and 4.7k pull-up to 3V3", DS18B20_GPIO);
        ESP_LOGI(TAG, "DS18 sensors found: 0");
        return;
    }

    if (!onewire_reset()) {
        ESP_LOGW(TAG, "No OneWire presence detected on GPIO%d", DS18B20_GPIO);
        ESP_LOGI(TAG, "DS18 sensors found: 0");
        return;
    }

    while (ds18_count < DS18B20_MAX_SENSORS && ds18_search_next(rom, &last_discrepancy, &last_device)) {
        if (rom[0] == 0x28) {
            for (size_t i = 0; i < sizeof(rom); i++) {
                ds18_roms[ds18_count][i] = rom[i];
            }
            ds18_log_rom(ds18_count, rom);
            ds18_count++;
        } else {
            ESP_LOGW(TAG, "Ignoring OneWire device family 0x%02X", rom[0]);
        }
    }

    ESP_LOGI(TAG, "DS18 sensors found: %u", (unsigned)ds18_count);
}

static bool ds18_start_conversion_all(void)
{
    /*
     * Avvia la conversione temperatura su tutti i sensori insieme.
     * Il comando SKIP ROM (0xCC) parla a tutti i dispositivi del bus.
     */
    if (!onewire_reset()) {
        return false;
    }

    onewire_write_byte(0xCC);
    onewire_write_byte(0x44);
    return true;
}

static bool ds18_read_temperature(const uint8_t rom[8], float *temperature)
{
    /*
     * Legge lo scratchpad di un sensore specifico tramite MATCH ROM (0x55).
     * I primi due byte contengono la temperatura in formato DS18B20.
     */
    uint8_t scratchpad[9];

    if (!onewire_reset()) {
        return false;
    }

    onewire_write_byte(0x55);
    for (int i = 0; i < 8; i++) {
        onewire_write_byte(rom[i]);
    }
    onewire_write_byte(0xBE);

    for (int i = 0; i < 9; i++) {
        scratchpad[i] = onewire_read_byte();
    }

    if (onewire_crc8(scratchpad, 8) != scratchpad[8]) {
        return false;
    }

    int16_t raw = (int16_t)((scratchpad[1] << 8) | scratchpad[0]);
    *temperature = (float)raw / 16.0f;
    return true;
}

static bool ds18_measure_all_discovered(void)
{
    memset(ds18_temperature_valid, 0, sizeof(ds18_temperature_valid));
    if (ds18_count == 0 || !ds18_start_conversion_all()) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(DS18B20_CONVERT_DELAY_MS));
    for (size_t i = 0; i < ds18_count; i++) {
        float temperature;
        if (ds18_read_temperature(ds18_roms[i], &temperature)) {
            ds18_temperatures[i] = temperature;
            ds18_temperature_valid[i] = true;
        }
    }
    return true;
}

static void sensors_update_simulated(void)
{
    /*
     * Fallback senza sensori.
     * Simula una temperatura che sale/scende in base allo stato della serranda.
     */
    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL) {
            continue;
        }

        float temperature = zone->temperature;
        if (zone->damper == DAMPER_OPEN && climate_get_system_mode() == SYSTEM_COOLING) {
            temperature -= ROOM_COOLING_STEP_C;
        } else if (zone->damper == DAMPER_OPEN && climate_get_system_mode() == SYSTEM_HEATING) {
            temperature += ROOM_COOLING_STEP_C;
        } else if (temperature < ROOM_AMBIENT_C) {
            temperature += ROOM_WARM_DRIFT_C;
        }

        climate_set_zone_temperature(i, temperature);
    }
}

void sensors_init(void)
{
    // Configura il pin OneWire in open-drain con pull-up interna abilitata.
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << DS18B20_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(DS18B20_GPIO, 1);

    sensors_mutex = xSemaphoreCreateMutex();
    sensors_load_saved_roms();
    ds18_search_bus();
    ESP_LOGI(TAG, "Sensors module ready on GPIO%d", DS18B20_GPIO);
}

void sensors_update(void)
{
    /*
     * Aggiornamento periodico temperature.
     *
     * Se i DS18B20 sono presenti:
     * - avvia una conversione comune
     * - aspetta 750 ms
     * - legge ogni ROM associata alla rispettiva stanza
     *
     * Se non sono presenti, usa la simulazione.
     */
    if (sensors_mutex != NULL && xSemaphoreTake(sensors_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGW(TAG, "Sensors busy, update skipped");
        return;
    }

    if (ds18_count == 0) {
        sensors_update_simulated();
        if (sensors_mutex != NULL) {
            xSemaphoreGive(sensors_mutex);
        }
        return;
    }

    size_t count = climate_zone_count();
    if (count > DS18B20_MAX_SENSORS) {
        count = DS18B20_MAX_SENSORS;
    }

    if (!ds18_measure_all_discovered()) {
        ESP_LOGW(TAG, "DS18 conversion start failed");
        if (sensors_mutex != NULL) {
            xSemaphoreGive(sensors_mutex);
        }
        return;
    }

    for (size_t i = 0; i < count; i++) {
        const uint8_t *rom = ds18_find_discovered_rom(zone_ds18_roms[i]);
        if (rom == NULL) {
            climate_zone_t *zone = climate_zone_at(i);
            ESP_LOGW(TAG, "DS18 for %s not found on bus", zone != NULL ? zone->name : "Zona");
            continue;
        }

        size_t sensor_index = (size_t)(rom - &ds18_roms[0][0]) / sizeof(ds18_roms[0]);
        if (sensor_index < ds18_count && ds18_temperature_valid[sensor_index]) {
            float temperature = ds18_temperatures[sensor_index];
            climate_zone_t *zone = climate_zone_at(i);
            ds18_log_temperature(i, rom, zone != NULL ? zone->name : "Zona", temperature);
            climate_set_zone_temperature(i, temperature);
        } else {
            ESP_LOGW(TAG, "DS18 #%u read failed", (unsigned)i);
        }
    }

    if (sensors_mutex != NULL) {
        xSemaphoreGive(sensors_mutex);
    }
}

size_t sensors_scan(void)
{
    if (sensors_mutex != NULL && xSemaphoreTake(sensors_mutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
        return ds18_count;
    }

    ds18_search_bus();
    ds18_measure_all_discovered();
    size_t count = ds18_count;

    if (sensors_mutex != NULL) {
        xSemaphoreGive(sensors_mutex);
    }
    return count;
}

size_t sensors_discovered_count(void)
{
    return ds18_count;
}

bool sensors_get_discovered(size_t index, uint8_t rom[8], float *temperature, bool *temperature_valid)
{
    if (index >= ds18_count || rom == NULL) {
        return false;
    }

    memcpy(rom, ds18_roms[index], 8);
    if (temperature != NULL) {
        *temperature = ds18_temperatures[index];
    }
    if (temperature_valid != NULL) {
        *temperature_valid = ds18_temperature_valid[index];
    }
    return true;
}

bool sensors_get_zone_rom(size_t zone_index, uint8_t rom[8])
{
    if (zone_index >= DS18B20_MAX_SENSORS || rom == NULL) {
        return false;
    }
    memcpy(rom, zone_ds18_roms[zone_index], 8);
    return true;
}

bool sensors_assign_zone(size_t zone_index, size_t sensor_index)
{
    if (zone_index >= DS18B20_MAX_SENSORS || sensor_index >= ds18_count) {
        return false;
    }

    for (size_t i = 0; i < DS18B20_MAX_SENSORS; i++) {
        if (i != zone_index && ds18_rom_equal(zone_ds18_roms[i], ds18_roms[sensor_index])) {
            ESP_LOGW(TAG, "DS18 already assigned to zone %u", (unsigned)i);
            return false;
        }
    }

    memcpy(zone_ds18_roms[zone_index], ds18_roms[sensor_index], 8);
    char key[8];
    snprintf(key, sizeof(key), "rom%u", (unsigned)zone_index);
    bool saved = storage_save_blob(key, zone_ds18_roms[zone_index], 8);
    ESP_LOGI(TAG, "DS18 sensor %u assigned to zone %u%s",
             (unsigned)sensor_index,
             (unsigned)zone_index,
             saved ? "" : " (save failed)");
    return saved;
}

bool sensors_assign_all(const size_t *zone_sensor_indices, size_t zone_count)
{
    if (zone_sensor_indices == NULL || zone_count != DS18B20_MAX_SENSORS ||
        ds18_count < zone_count) {
        return false;
    }

    for (size_t zone = 0; zone < zone_count; zone++) {
        if (zone_sensor_indices[zone] >= ds18_count) {
            return false;
        }
        for (size_t other = zone + 1; other < zone_count; other++) {
            if (zone_sensor_indices[zone] == zone_sensor_indices[other]) {
                return false;
            }
        }
    }

    uint8_t new_roms[DS18B20_MAX_SENSORS][8];
    for (size_t zone = 0; zone < zone_count; zone++) {
        memcpy(new_roms[zone], ds18_roms[zone_sensor_indices[zone]], 8);
    }

    bool saved = true;
    for (size_t zone = 0; zone < zone_count; zone++) {
        memcpy(zone_ds18_roms[zone], new_roms[zone], 8);
        char key[8];
        snprintf(key, sizeof(key), "rom%u", (unsigned)zone);
        saved = storage_save_blob(key, zone_ds18_roms[zone], 8) && saved;
    }

    ESP_LOGI(TAG, "All DS18 zone associations %s", saved ? "saved" : "save failed");
    return saved;
}

void sensors_format_rom(const uint8_t rom[8], char *text, size_t text_size)
{
    if (rom == NULL || text == NULL || text_size == 0) {
        return;
    }

    snprintf(text, text_size,
             "%02X-%02X%02X%02X%02X%02X%02X%02X",
             rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
}
