#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "lvgl.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"

#include "climate.h"
#include "display_power.h"
#include "lg_bus.h"
#include "modbus_relay.h"
#include "mqtt_broker_service.h"
#include "rtc_time.h"
#include "shelly.h"
#include "sonoff_zigbee.h"
#include "storage.h"
#include "trv_schedule.h"
#include "trv_schedule_transport.h"
#include "ui.h"
#include "wifi_web.h"

static const char *TAG = "canalizzato";

#define APP_WATCHDOG_TIMEOUT_MS 15000

static int64_t s_zone_temperature_timestamps[SONOFF_ZIGBEE_ZONE_COUNT];

static void update_climate_temperatures_from_zigbee(void)
{
    size_t count = climate_zone_count();
    if (count > SONOFF_ZIGBEE_ZONE_COUNT) {
        count = SONOFF_ZIGBEE_ZONE_COUNT;
    }
    for (size_t i = 0; i < count; i++) {
        sonoff_zigbee_zone_state_t state;
        if (sonoff_zigbee_get_zone_state(i, &state) != ESP_OK ||
            !state.ambient_temperature_valid ||
            state.ambient_temperature_timestamp_ms == s_zone_temperature_timestamps[i]) {
            continue;
        }
        s_zone_temperature_timestamps[i] = state.ambient_temperature_timestamp_ms;
        climate_set_zone_temperature(i, state.ambient_temperature_c);
        ESP_LOGI(TAG, "Zona %u: temperatura clima aggiornata da SONOFF a %.2f C",
                 (unsigned)(i + 1), (double)state.ambient_temperature_c);
    }
}

static void app_watchdog_init(void)
{
    /*
     * Watchdog software sul ciclo principale.
     *
     * Se il task app_main resta bloccato per piu di 15 secondi, ESP-IDF
     * genera un errore watchdog e resetta la scheda. Il tempo e largo per
     * non interferire con Modbus RS485, WiFi, MQTT e display.
     */
    const esp_task_wdt_config_t config = {
        .timeout_ms = APP_WATCHDOG_TIMEOUT_MS,
        .idle_core_mask = (1 << 0) | (1 << 1),
        .trigger_panic = true,
    };

    esp_err_t err = esp_task_wdt_reconfigure(&config);
    if (err == ESP_ERR_INVALID_STATE) {
        err = esp_task_wdt_init(&config);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Watchdog init failed: %s", esp_err_to_name(err));
        return;
    }

    err = esp_task_wdt_status(NULL);
    if (err == ESP_ERR_NOT_FOUND) {
        err = esp_task_wdt_add(NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Watchdog task add failed: %s", esp_err_to_name(err));
        return;
    }

    esp_task_wdt_reset();
    ESP_LOGI(TAG, "Main watchdog enabled: %d ms", APP_WATCHDOG_TIMEOUT_MS);
}

void app_main(void)
{
    /* Mantiene sempre visibile la diagnostica MQTT/TRV sul monitor seriale. */
    esp_log_level_set("sonoff_zigbee", ESP_LOG_INFO);
    esp_log_level_set("trv_schedule_tx", ESP_LOG_INFO);
    ESP_LOGW(TAG, "Log diagnostica SONOFF/TRV abilitati (livello INFO)");

    /*
     * Sequenza di avvio dell'applicazione.
     *
     * Ogni modulo ha una responsabilita precisa:
     * - storage: salva/carica impostazioni persistenti
     * - climate: decide cosa deve fare ogni stanza
     * - sonoff_zigbee: fornisce le temperature ambiente delle zone
     * - modbus_relay: comanda la scheda rele RS485
     * - shelly: prepara i comandi per luci/tapparelle Shelly
     * - wifi_web: avvia WiFi e pagina web
     * - ui: crea la grafica sul display LVGL
     */
    app_watchdog_init();
    storage_init();
    rtc_time_init();
    trv_schedule_init();
    climate_init();
    storage_load_climate();

    /*
     * Se lo spegnimento manuale era gia terminato prima del riavvio, tutte
     * le zone risultano salvate come CHIUSE. Non riaprire temporaneamente la
     * Camera come serranda di sicurezza: la macchina e gia spenta e i rele
     * devono partire direttamente con tutte le serrande chiuse.
     */
    bool all_zones_closed = climate_zone_count() > 0;
    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL || zone->mode != ZONE_CLOSED) {
            all_zones_closed = false;
            break;
        }
    }
    if (all_zones_closed) {
        climate_set_last_damper_hold(false);
    }

    lg_bus_config_t lg_config = LG_BUS_CONFIG_DEFAULT();
    esp_err_t lg_err = lg_bus_init(&lg_config);
    if (lg_err != ESP_OK) {
        ESP_LOGW(TAG, "LG bus init failed: %s", esp_err_to_name(lg_err));
    } else {
        int32_t saved_lg_auto;
        if (storage_load_i32("lg_auto", &saved_lg_auto)) {
            lg_bus_set_climate_control_enabled(saved_lg_auto != 0);
        } else {
            /*
             * Migrazione dalle versioni che non salvavano questa scelta:
             * se tutte le zone sono gia manuali, conserva il comportamento
             * manuale atteso anche dopo il primo riavvio.
             */
            bool any_zone_auto = false;
            for (size_t i = 0; i < climate_zone_count(); i++) {
                climate_zone_t *zone = climate_zone_at(i);
                if (zone != NULL && zone->mode == ZONE_AUTO) {
                    any_zone_auto = true;
                    break;
                }
            }
            lg_bus_set_climate_control_enabled(any_zone_auto);
            storage_save_i32("lg_auto", any_zone_auto ? 1 : 0);
        }
        if (all_zones_closed) {
            climate_set_last_damper_hold(false);
        }
    }
    shelly_init();
    wifi_web_init();

    esp_err_t mqtt_broker_err = mqtt_broker_service_init();
    if (mqtt_broker_err != ESP_OK) {
        ESP_LOGE(TAG, "MQTT broker service init failed: %s",
                 esp_err_to_name(mqtt_broker_err));
    }

    esp_err_t zigbee_err = sonoff_zigbee_init();
    if (zigbee_err != ESP_OK) {
        ESP_LOGE(TAG, "SONOFF Zigbee init failed: %s", esp_err_to_name(zigbee_err));
    }
    modbus_relay_init();

    bsp_display_cfg_t cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size = BSP_LCD_DRAW_BUFF_SIZE,
        .double_buffer = BSP_LCD_DRAW_BUFF_DOUBLE,
        .flags = {
            .buff_dma = true,
            .buff_spiram = false,
            .sw_rotate = false,
        },
    };

    lv_display_t *disp = bsp_display_start_with_config(&cfg);
    ESP_RETURN_ON_FALSE(disp != NULL, , TAG, "Display init failed");

    bsp_display_lock(0);
    display_power_init(disp);
    ui_create();
    bsp_display_unlock();

    while (true) {
        // Nutre il watchdog: se il ciclo resta bloccato, questa chiamata non avviene piu.
        esp_task_wdt_reset();

        /*
         * Ciclo principale.
         *
         * 1. Acquisisce le nuove temperature SONOFF Zigbee.
         * 2. Aggiorna la logica clima.
         * 3. Sincronizza i rele con lo stato deciso dalla logica.
         * 4. Aggiorna display e gestione spegnimento retroilluminazione.
         */
        update_climate_temperatures_from_zigbee();
        trv_schedule_update();
        climate_update_control();
        modbus_relay_update_from_climate();
        lg_bus_update_from_climate();
        shelly_update();

        if (bsp_display_lock(pdMS_TO_TICKS(1000))) {
            ui_refresh();
            display_power_update();
            bsp_display_unlock();
        }

        // Il ciclo e arrivato in fondo: resettiamo di nuovo il timer watchdog.
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
