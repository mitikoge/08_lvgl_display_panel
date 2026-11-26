#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/uart.h"
#include "esp_err.h"

#define LG_BUS_FRAME_SIZE 13
#define LG_BUS_BAUD_RATE 104
#define LG_BUS_KEEPALIVE_INTERVAL_MS 0

typedef enum {
    LG_MODE_COOL,
    LG_MODE_DRY,
    LG_MODE_FAN,
    LG_MODE_AUTO,
    LG_MODE_HEAT,
} lg_mode_t;

typedef enum {
    LG_FAN_LOW,
    LG_FAN_MEDIUM,
    LG_FAN_HIGH,
    LG_FAN_POWER,
    LG_FAN_AUTO,
} lg_fan_t;

typedef struct {
    uart_port_t uart_port;
    int tx_gpio;
    int rx_gpio;
    uint32_t baud_rate;
    uint32_t keepalive_interval_ms;
} lg_bus_config_t;

typedef struct {
    bool initialized;
    bool online;
    bool frame_valid;
    bool power_on;
    lg_mode_t mode;
    lg_fan_t fan;
    uint8_t set_temperature;
    float room_temperature;
    bool room_temperature_valid;
    uint32_t last_rx_ms;
    uint8_t frame[LG_BUS_FRAME_SIZE];
} lg_bus_status_t;

/*
 * Configurazione di partenza.
 *
 * Il bus LG usa due pin liberi del connettore di espansione:
 * - GPIO29 = TX del display
 * - GPIO28 = RX del display
 *
 * Il connettore PH2.0 UART non viene usato perche il suo GPIO19 e condiviso
 * con il comando SDIO del coprocessore Wi-Fi ESP32-C6.
 *
 * UART2 e indipendente da UART1, gia usata dalla scheda rele RS485, e da
 * UART0, riservata alla console seriale di programmazione e debug.
 */
#define LG_BUS_CONFIG_DEFAULT()            \
    {                                      \
        .uart_port = UART_NUM_2,           \
        .tx_gpio = 29,                     \
        .rx_gpio = 28,                     \
        .baud_rate = LG_BUS_BAUD_RATE,     \
        .keepalive_interval_ms = LG_BUS_KEEPALIVE_INTERVAL_MS, \
    }

esp_err_t lg_bus_init(const lg_bus_config_t *config);
esp_err_t lg_bus_get_status(lg_bus_status_t *status);

esp_err_t lg_bus_set_power(bool on);
esp_err_t lg_bus_set_temperature(uint8_t temperature);
esp_err_t lg_bus_set_fan(lg_fan_t fan);
esp_err_t lg_bus_set_mode(lg_mode_t mode);

/* Regola automaticamente il setpoint LG in base alle richieste delle zone. */
void lg_bus_update_from_climate(void);
void lg_bus_set_climate_control_enabled(bool enabled);
bool lg_bus_climate_control_enabled(void);
bool lg_bus_get_manual_shutdown_countdown(size_t *zone_index,
                                          uint32_t *remaining_ms,
                                          uint32_t *total_ms);

bool lg_bus_temperature_allowed(lg_mode_t mode);
const char *lg_bus_mode_text(lg_mode_t mode);
const char *lg_bus_fan_text(lg_fan_t fan);
