#include "mqtt_broker_service.h"

#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "lwip/ip4_addr.h"

#include "mqtt_broker_core.h"

#define MQTT_BROKER_NETWORK_READY_BIT BIT0
#define MQTT_BROKER_TASK_STACK_SIZE   6144
#define MQTT_BROKER_TASK_PRIORITY     4
#define MQTT_BROKER_RETRY_MS          5000
#define MQTT_BROKER_POLL_MS           20

static const char *TAG = "mqtt_broker";

static EventGroupHandle_t s_network_events;
static TaskHandle_t s_broker_task;
static esp_event_handler_instance_t s_wifi_handler;
static esp_event_handler_instance_t s_ip_handler;
static bool s_initialized;

static void mqtt_broker_wake_task(void)
{
    if (s_broker_task != NULL) {
        xTaskNotifyGive(s_broker_task);
    }
}

static void mqtt_broker_network_event(void *arg, esp_event_base_t event_base,
                                      int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_data;

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_network_events, MQTT_BROKER_NETWORK_READY_BIT);
        mqtt_broker_wake_task();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_network_events, MQTT_BROKER_NETWORK_READY_BIT);
        mqtt_broker_wake_task();
    }
}

static bool mqtt_broker_network_is_ready(void)
{
    return (xEventGroupGetBits(s_network_events) & MQTT_BROKER_NETWORK_READY_BIT) != 0;
}

static void mqtt_broker_task(void *arg)
{
    (void)arg;
    mqtt_broker_core_t *broker = NULL;

    while (true) {
        if (!mqtt_broker_network_is_ready()) {
            if (broker != NULL) {
                ESP_LOGI(TAG, "Rete non disponibile: arresto broker MQTT");
                mqtt_broker_core_stop(broker);
                broker = NULL;
            }
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        if (broker == NULL) {
            broker = mqtt_broker_core_start();
            if (broker == NULL) {
                ESP_LOGE(TAG, "Avvio broker fallito; nuovo tentativo tra %d ms",
                         MQTT_BROKER_RETRY_MS);
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MQTT_BROKER_RETRY_MS));
                continue;
            }
            ESP_LOGI(TAG, "Broker MQTT attivo su 0.0.0.0:1883 (senza autenticazione/TLS)");
        }

        mqtt_broker_core_poll(broker, MQTT_BROKER_POLL_MS);
        if (mqtt_broker_core_restart_required(broker)) {
            ESP_LOGE(TAG, "Listener MQTT terminato; riavvio programmato");
            mqtt_broker_core_stop(broker);
            broker = NULL;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MQTT_BROKER_RETRY_MS));
        }
    }
}

esp_err_t mqtt_broker_service_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    s_network_events = xEventGroupCreate();
    if (s_network_events == NULL) {
        ESP_LOGE(TAG, "Impossibile creare l'event group del broker");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(mqtt_broker_task, "mqtt_broker", MQTT_BROKER_TASK_STACK_SIZE,
                    NULL, MQTT_BROKER_TASK_PRIORITY, &s_broker_task) != pdPASS) {
        vEventGroupDelete(s_network_events);
        s_network_events = NULL;
        ESP_LOGE(TAG, "Impossibile creare il task del broker");
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, mqtt_broker_network_event, NULL,
        &s_wifi_handler);
    if (err != ESP_OK) {
        vTaskDelete(s_broker_task);
        s_broker_task = NULL;
        vEventGroupDelete(s_network_events);
        s_network_events = NULL;
        ESP_LOGE(TAG, "Registrazione evento Wi-Fi fallita: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, mqtt_broker_network_event, NULL, &s_ip_handler);
    if (err != ESP_OK) {
        esp_event_handler_instance_unregister(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                              s_wifi_handler);
        vTaskDelete(s_broker_task);
        s_broker_task = NULL;
        vEventGroupDelete(s_network_events);
        s_network_events = NULL;
        ESP_LOGE(TAG, "Registrazione evento IP fallita: %s", esp_err_to_name(err));
        return err;
    }

    /* Close the small race between Wi-Fi setup and event registration. */
    esp_netif_t *sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip_info = {0};
    if (sta_netif != NULL && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK &&
        !ip4_addr_isany_val(ip_info.ip)) {
        xEventGroupSetBits(s_network_events, MQTT_BROKER_NETWORK_READY_BIT);
        mqtt_broker_wake_task();
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Servizio inizializzato; attendo un indirizzo IP");
    return ESP_OK;
}

