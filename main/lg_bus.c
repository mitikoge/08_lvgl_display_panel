#include "lg_bus.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "climate.h"

static const char *TAG = "lg_bus";

#define LG_POWER_BIT 0x02
#define LG_FRAME_HEADER 0xA8
#define LG_RX_FRAME_TIMEOUT_MS 150
#define LG_COMMAND_GUARD_TIME_MS 2000
#define LG_COMMAND_REPEAT_DELAY_MS 200
#define LG_ONLINE_TIMEOUT_MS 75000
#define LG_MANUAL_SHUTDOWN_DAMPER_DELAY_MS 30000
#define LG_COMMAND_QUEUE_LENGTH 8
#define LG_TASK_STACK_SIZE 4096

/*
 * Frame reale acquisito dalla macchina LG.
 *
 * Viene usato solo prima della ricezione del primo frame dal bus, esattamente
 * come nella versione Arduino collaudata.
 */

static const uint8_t startup_frame[LG_BUS_FRAME_SIZE] = {
    0xA8, 0x43, 0x00, 0x00, 0x00, 0x00, 0x18,
    0x29, 0x40, 0x00, 0x84, 0x00, 0xA5,
};

/*
// A banco
static const uint8_t startup_frame[LG_BUS_FRAME_SIZE] = {
    0xA8, 0x43, 0x00, 0x00, 0x00, 0x00, 0x17,
    0x20, 0x40, 0x00, 0x80, 0x00, 0xB7,
};
*/


/*
 * Righe protocollo: COOL, DRY, FAN, HEAT, AUTO.
 * Colonne ventola: LOW, MEDIUM, HIGH, POWER, AUTO.
 */
static const uint8_t fan_table[5][5] = {
    {0x03, 0x23, 0x43, 0xE3, 0x63},
    {0x07, 0x27, 0x47, 0x47, 0x67},
    {0x0B, 0x2B, 0x4B, 0x4B, 0x6B},
    {0x13, 0x33, 0x53, 0x53, 0x73},
    {0x0F, 0x2F, 0x4F, 0x4F, 0x6F},
};

typedef enum {
    LG_COMMAND_POWER,
    LG_COMMAND_TEMPERATURE,
    LG_COMMAND_FAN,
    LG_COMMAND_MODE,
} lg_command_type_t;

typedef struct {
    lg_command_type_t type;
    int value;
} lg_command_t;

typedef struct {
    bool initialized;
    lg_bus_config_t config;
    lg_bus_status_t status;
    uint8_t current_frame[LG_BUS_FRAME_SIZE];
    uint8_t rx_frame[LG_BUS_FRAME_SIZE];
    size_t rx_count;
    TickType_t last_rx_byte_tick;
    TickType_t last_valid_rx_tick;
    TickType_t last_keepalive_tick;
    bool received_real_frame;
    bool climate_control_enabled;
    bool manual_demand_initialized;
    bool manual_previous_demand;
    bool manual_shutdown_pending;
    size_t manual_shutdown_zone;
    TickType_t manual_damper_close_tick;
    bool temp_hold_active;
    uint8_t pending_set_temperature;
    TickType_t temp_hold_until_tick;
    bool fan_hold_active;
    lg_fan_t pending_fan;
    TickType_t fan_hold_until_tick;
    QueueHandle_t command_queue;
    SemaphoreHandle_t lock;
    TaskHandle_t task;
} lg_bus_context_t;

static lg_bus_context_t bus;

static uint8_t lg_frame_checksum(const uint8_t *frame)
{
    uint16_t sum = 0;
    for (size_t i = 0; i < LG_BUS_FRAME_SIZE - 1; i++) {
        sum += frame[i];
    }
    return (uint8_t)((sum & 0xFFU) ^ 0x55U);
}

static bool lg_frame_is_valid(const uint8_t *frame)
{
    return frame[0] == LG_FRAME_HEADER &&
           frame[LG_BUS_FRAME_SIZE - 1] == lg_frame_checksum(frame);
}

static uint8_t lg_mode_to_table_row(lg_mode_t mode)
{
    switch (mode) {
    case LG_MODE_DRY:
        return 1;
    case LG_MODE_FAN:
        return 2;
    case LG_MODE_HEAT:
        return 3;
    case LG_MODE_AUTO:
        return 4;
    case LG_MODE_COOL:
    default:
        return 0;
    }
}

static lg_mode_t lg_mode_from_frame(const uint8_t *frame)
{
    switch (frame[1] & 0x1C) {
    case 0x04:
        return LG_MODE_DRY;
    case 0x08:
        return LG_MODE_FAN;
    case 0x0C:
        return LG_MODE_AUTO;
    case 0x10:
        return LG_MODE_HEAT;
    case 0x00:
    default:
        return LG_MODE_COOL;
    }
}

static lg_fan_t lg_fan_from_frame(const uint8_t *frame)
{
    switch (frame[1] & 0xE0) {
    case 0x00:
        return LG_FAN_LOW;
    case 0x20:
        return LG_FAN_MEDIUM;
    case 0x40:
        return LG_FAN_HIGH;
    case 0xE0:
        return LG_FAN_POWER;
    case 0x60:
        return LG_FAN_AUTO;
    default:
        return LG_FAN_HIGH;
    }
}

static void lg_update_status_from_frame_locked(const uint8_t *frame, bool from_rx)
{
    memcpy(bus.current_frame, frame, LG_BUS_FRAME_SIZE);
    memcpy(bus.status.frame, frame, LG_BUS_FRAME_SIZE);
    bus.status.frame_valid = true;
    bus.status.power_on = (frame[1] & LG_POWER_BIT) != 0;
    bus.status.mode = lg_mode_from_frame(frame);
    lg_fan_t frame_fan = lg_fan_from_frame(frame);
    if (bus.fan_hold_active) {
        bool expired = (int32_t)(xTaskGetTickCount() - bus.fan_hold_until_tick) >= 0;
        if ((from_rx && frame_fan == bus.pending_fan) || expired) {
            bus.fan_hold_active = false;
            bus.status.fan = frame_fan;
        } else {
            bus.status.fan = bus.pending_fan;
        }
    } else {
        bus.status.fan = frame_fan;
    }
    uint8_t frame_temp = (uint8_t)(15U + (frame[6] & 0x0FU));
    if (bus.temp_hold_active) {
        bool expired = (int32_t)(xTaskGetTickCount() - bus.temp_hold_until_tick) >= 0;
        if ((from_rx && frame_temp == bus.pending_set_temperature) || expired) {
            bus.temp_hold_active = false;
            bus.status.set_temperature = frame_temp;
        } else {
            bus.status.set_temperature = bus.pending_set_temperature;
        }
    } else {
        bus.status.set_temperature = frame_temp;
    }
    bus.status.room_temperature =
        10.0f + (float)(frame[7] & 0x3FU) * 0.5f;
}

static void lg_log_frame(const char *label, const uint8_t *frame)
{
    char text[LG_BUS_FRAME_SIZE * 3 + 1];
    size_t offset = 0;

    for (size_t i = 0; i < LG_BUS_FRAME_SIZE; i++) {
        int written = snprintf(text + offset, sizeof(text) - offset,
                               "%02X%s", frame[i],
                               i + 1 < LG_BUS_FRAME_SIZE ? " " : "");
        if (written <= 0) {
            break;
        }
        offset += (size_t)written;
    }

    ESP_LOGI(TAG, "%s %s", label, text);
}

static esp_err_t lg_uart_send_frame(const uint8_t *frame)
{
    int written = uart_write_bytes(bus.config.uart_port,
                                   (const char *)frame,
                                   LG_BUS_FRAME_SIZE);
    if (written != LG_BUS_FRAME_SIZE) {
        ESP_LOGW(TAG, "UART write failed: %d/%d", written, LG_BUS_FRAME_SIZE);
        return ESP_FAIL;
    }

    esp_err_t err = uart_wait_tx_done(bus.config.uart_port, pdMS_TO_TICKS(3000));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART TX timeout: %s", esp_err_to_name(err));
    }
    return err;
}

static bool lg_apply_command_locked(const lg_command_t *command, uint8_t *frame)
{
    memcpy(frame, bus.current_frame, LG_BUS_FRAME_SIZE);
    frame[0] = LG_FRAME_HEADER;
    frame[8] = 0x00;

    bool power_on = (frame[1] & LG_POWER_BIT) != 0;
    lg_mode_t mode = lg_mode_from_frame(frame);
    lg_fan_t fan = lg_fan_from_frame(frame);

    switch (command->type) {
    case LG_COMMAND_POWER:
        if (command->value != 0) {
            frame[1] |= LG_POWER_BIT;
        } else {
            frame[1] &= (uint8_t)~LG_POWER_BIT;
        }
        break;

    case LG_COMMAND_TEMPERATURE:
        if (!lg_bus_temperature_allowed(mode)) {
            ESP_LOGW(TAG, "Temperature ignored in %s mode", lg_bus_mode_text(mode));
            return false;
        }
        frame[6] = (uint8_t)(0x10U | ((command->value - 15) & 0x0F));
        /*
         * La temperatura non deve mai cambiare lo stato Power. In
         * particolare, una richiesta delle zone non deve riaccendere una
         * macchina che il comando LG ha spento esplicitamente.
         */
        if (!power_on) {
            frame[1] &= (uint8_t)~LG_POWER_BIT;
        }
        break;

    case LG_COMMAND_FAN: {
        uint8_t row = lg_mode_to_table_row(mode);
        frame[1] = fan_table[row][command->value];
        if (!power_on) {
            frame[1] &= (uint8_t)~LG_POWER_BIT;
        }
        break;
    }

    case LG_COMMAND_MODE: {
        uint8_t row = lg_mode_to_table_row((lg_mode_t)command->value);
        frame[1] = fan_table[row][fan];
        if (!power_on) {
            frame[1] &= (uint8_t)~LG_POWER_BIT;
        }
        break;
    }
    }

    frame[LG_BUS_FRAME_SIZE - 1] = lg_frame_checksum(frame);
    lg_update_status_from_frame_locked(frame, false);
    return true;
}

static void lg_send_command(const lg_command_t *command)
{
    if (command->type == LG_COMMAND_TEMPERATURE ||
        command->type == LG_COMMAND_FAN) {
        xSemaphoreTake(bus.lock, portMAX_DELAY);
        bool superseded =
            (command->type == LG_COMMAND_TEMPERATURE && bus.temp_hold_active &&
             (uint8_t)command->value != bus.pending_set_temperature) ||
            (command->type == LG_COMMAND_FAN && bus.fan_hold_active &&
             (lg_fan_t)command->value != bus.pending_fan);
        xSemaphoreGive(bus.lock);
        if (superseded) {
            return;
        }
    }

    TickType_t now = xTaskGetTickCount();
    TickType_t guard = pdMS_TO_TICKS(LG_COMMAND_GUARD_TIME_MS);
    TickType_t elapsed = now - bus.last_valid_rx_tick;

    /*
     * Replica l'attesa presente nel codice Arduino. Durante questa pausa il
     * task non aggiorna last_valid_rx_tick, quindi il comando non resta
     * bloccato se il controller originale continua a trasmettere.
     */
    if (elapsed < guard) {
        vTaskDelay(guard - elapsed);
    }

    uint8_t frame[LG_BUS_FRAME_SIZE];
    xSemaphoreTake(bus.lock, portMAX_DELAY);
    bool valid = lg_apply_command_locked(command, frame);
    xSemaphoreGive(bus.lock);
    if (!valid) {
        return;
    }

    lg_log_frame("TX:", frame);
    if (lg_uart_send_frame(frame) == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(LG_COMMAND_REPEAT_DELAY_MS));
        lg_uart_send_frame(frame);
    }

    uart_flush_input(bus.config.uart_port);
    bus.rx_count = 0;
}

static void lg_send_keepalive(void)
{
    uint8_t frame[LG_BUS_FRAME_SIZE];

    xSemaphoreTake(bus.lock, portMAX_DELAY);
    memcpy(frame, bus.current_frame, LG_BUS_FRAME_SIZE);
    frame[0] = LG_FRAME_HEADER;
    frame[8] = 0x00;
    frame[LG_BUS_FRAME_SIZE - 1] = lg_frame_checksum(frame);
    xSemaphoreGive(bus.lock);

    lg_log_frame("TX KEE:", frame);
    lg_uart_send_frame(frame);
    uart_flush_input(bus.config.uart_port);
    bus.rx_count = 0;
}

static void lg_accept_rx_frame(const uint8_t *frame)
{
    if (!lg_frame_is_valid(frame)) {
        ESP_LOGW(TAG, "Invalid A8 frame checksum");
        lg_log_frame("RX BAD:", frame);
        return;
    }

    lg_log_frame("RX:", frame);

    xSemaphoreTake(bus.lock, portMAX_DELAY);
    lg_update_status_from_frame_locked(frame, true);
    bus.status.online = true;
    bus.status.room_temperature_valid = true;
    bus.last_valid_rx_tick = xTaskGetTickCount();
    bus.status.last_rx_ms =
        (uint32_t)(bus.last_valid_rx_tick * portTICK_PERIOD_MS);
    bus.received_real_frame = true;
    xSemaphoreGive(bus.lock);
}

static void lg_process_rx_byte(uint8_t value)
{
    TickType_t now = xTaskGetTickCount();
    if (bus.rx_count > 0 &&
        now - bus.last_rx_byte_tick > pdMS_TO_TICKS(LG_RX_FRAME_TIMEOUT_MS)) {
        bus.rx_count = 0;
    }
    bus.last_rx_byte_tick = now;

    if (bus.rx_count == 0 && value != LG_FRAME_HEADER) {
        return;
    }

    bus.rx_frame[bus.rx_count++] = value;
    if (bus.rx_count == LG_BUS_FRAME_SIZE) {
        lg_accept_rx_frame(bus.rx_frame);
        bus.rx_count = 0;
    }
}

static void lg_bus_task(void *arg)
{
    (void)arg;
    uint8_t rx_data[32];

    while (true) {
        int received = uart_read_bytes(bus.config.uart_port,
                                       rx_data,
                                       sizeof(rx_data),
                                       pdMS_TO_TICKS(20));
        for (int i = 0; i < received; i++) {
            lg_process_rx_byte(rx_data[i]);
        }

        lg_command_t command;
        if (xQueueReceive(bus.command_queue, &command, 0) == pdTRUE) {
            lg_send_command(&command);
        }

        TickType_t now = xTaskGetTickCount();
        /* Il keepalive evita l'errore CH03 per perdita comunicazione. */
        if (bus.config.keepalive_interval_ms > 0 &&
            now - bus.last_keepalive_tick >=
                pdMS_TO_TICKS(bus.config.keepalive_interval_ms)) {
            bus.last_keepalive_tick = now;
            lg_send_keepalive();
        }

        if (bus.received_real_frame &&
            now - bus.last_valid_rx_tick > pdMS_TO_TICKS(LG_ONLINE_TIMEOUT_MS)) {
            xSemaphoreTake(bus.lock, portMAX_DELAY);
            bus.status.online = false;
            xSemaphoreGive(bus.lock);
        }
    }
}

static esp_err_t lg_queue_command(lg_command_type_t type, int value)
{
    if (!bus.initialized || bus.command_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    lg_command_t command = {
        .type = type,
        .value = value,
    };

    if (xQueueSend(bus.command_queue, &command, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Command queue full");
        return ESP_ERR_NO_MEM;
    }

    /*
     * Aggiorna subito lo stato mostrato dalla UI. La trasmissione reale resta
     * affidata al task LG, che rispetta il tempo di guardia del bus.
     */
    xSemaphoreTake(bus.lock, portMAX_DELAY);
    switch (type) {
    case LG_COMMAND_POWER:
        bus.status.power_on = value != 0;
        break;
    case LG_COMMAND_TEMPERATURE:
        bus.status.set_temperature = (uint8_t)value;
        bus.temp_hold_active = true;
        bus.pending_set_temperature = (uint8_t)value;
        bus.temp_hold_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
        break;
    case LG_COMMAND_FAN:
        bus.status.fan = (lg_fan_t)value;
        bus.fan_hold_active = true;
        bus.pending_fan = (lg_fan_t)value;
        bus.fan_hold_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(10000);
        break;
    case LG_COMMAND_MODE:
        bus.status.mode = (lg_mode_t)value;
        break;
    }
    xSemaphoreGive(bus.lock);

    return ESP_OK;
}

esp_err_t lg_bus_init(const lg_bus_config_t *config)
{
    if (config == NULL || config->tx_gpio < 0 || config->rx_gpio < 0 ||
        config->baud_rate == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (bus.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(&bus, 0, sizeof(bus));
    bus.config = *config;
    bus.climate_control_enabled = true;

    uart_config_t uart_config = {
        .baud_rate = (int)config->baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(config->uart_port, 256, 256, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_param_config(config->uart_port, &uart_config);
    if (err == ESP_OK) {
        err = uart_set_pin(config->uart_port,
                           config->tx_gpio,
                           config->rx_gpio,
                           UART_PIN_NO_CHANGE,
                           UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK) {
        uart_driver_delete(config->uart_port);
        return err;
    }

    bus.lock = xSemaphoreCreateMutex();
    bus.command_queue = xQueueCreate(LG_COMMAND_QUEUE_LENGTH, sizeof(lg_command_t));
    if (bus.lock == NULL || bus.command_queue == NULL) {
        uart_driver_delete(config->uart_port);
        return ESP_ERR_NO_MEM;
    }

    memcpy(bus.current_frame, startup_frame, LG_BUS_FRAME_SIZE);
    memcpy(bus.status.frame, startup_frame, LG_BUS_FRAME_SIZE);
    bus.status.initialized = true;
    bus.status.frame_valid = true;
    bus.status.mode = lg_mode_from_frame(startup_frame);
    bus.status.fan = lg_fan_from_frame(startup_frame);
    bus.status.power_on = (startup_frame[1] & LG_POWER_BIT) != 0;
    bus.status.set_temperature = (uint8_t)(15U + (startup_frame[6] & 0x0FU));
    bus.last_valid_rx_tick = xTaskGetTickCount();
    bus.last_keepalive_tick = bus.last_valid_rx_tick;
    bus.initialized = true;

    if (xTaskCreate(lg_bus_task, "lg_bus", LG_TASK_STACK_SIZE,
                    NULL, 5, &bus.task) != pdPASS) {
        bus.initialized = false;
        uart_driver_delete(config->uart_port);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "LG bus ready: UART%d TX=%d RX=%d baud=%lu keepalive=%lu ms",
             config->uart_port,
             config->tx_gpio,
             config->rx_gpio,
             (unsigned long)config->baud_rate,
             (unsigned long)config->keepalive_interval_ms);
    return ESP_OK;
}

esp_err_t lg_bus_get_status(lg_bus_status_t *status)
{
    if (status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!bus.initialized || bus.lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(bus.lock, portMAX_DELAY);
    *status = bus.status;
    xSemaphoreGive(bus.lock);
    return ESP_OK;
}

esp_err_t lg_bus_set_power(bool on)
{
    if (on && bus.lock != NULL) {
        xSemaphoreTake(bus.lock, portMAX_DELAY);
        bus.manual_shutdown_pending = false;
        xSemaphoreGive(bus.lock);
        climate_set_last_damper_hold(true);
    }
    return lg_queue_command(LG_COMMAND_POWER, on ? 1 : 0);
}

esp_err_t lg_bus_set_temperature(uint8_t temperature)
{
    if (temperature < 18 || temperature > 30) {
        return ESP_ERR_INVALID_ARG;
    }
    return lg_queue_command(LG_COMMAND_TEMPERATURE, temperature);
}

esp_err_t lg_bus_set_fan(lg_fan_t fan)
{
    if (fan < LG_FAN_LOW || fan > LG_FAN_AUTO) {
        return ESP_ERR_INVALID_ARG;
    }
    return lg_queue_command(LG_COMMAND_FAN, fan);
}

esp_err_t lg_bus_set_mode(lg_mode_t mode)
{
    if (mode < LG_MODE_COOL || mode > LG_MODE_HEAT) {
        return ESP_ERR_INVALID_ARG;
    }
    return lg_queue_command(LG_COMMAND_MODE, mode);
}

void lg_bus_update_from_climate(void)
{
    /*
     * Il comando originale LG resta acceso: la richiesta del nostro sistema
     * viene trasferita alla macchina modificando esclusivamente il setpoint.
     *
     * Con richiesta usiamo un valore estremo nella direzione desiderata.
     * Senza richiesta allineiamo il setpoint alla temperatura letta dal
     * comando originale, in modo da neutralizzare caldo/freddo.
     */
    bool demand = climate_machine_required();

    if (!lg_bus_climate_control_enabled()) {
        TickType_t now = xTaskGetTickCount();
        bool start_machine = false;
        bool start_shutdown = false;
        bool close_last_damper = false;
        bool held_damper_open = false;

        for (size_t i = 0; i < climate_zone_count(); i++) {
            climate_zone_t *zone = climate_zone_at(i);
            if (zone != NULL && zone->damper == DAMPER_OPEN) {
                held_damper_open = true;
                break;
            }
        }

        xSemaphoreTake(bus.lock, portMAX_DELAY);
        if (!bus.manual_demand_initialized) {
            bus.manual_demand_initialized = true;
            /*
             * Dopo un riavvio tutte le zone possono essere gia CHIUSE, ma
             * climate mantiene ancora aperta l'ultima serranda di sicurezza.
             * Trattala come il fronte finale da spegnere e chiudere.
             */
            bus.manual_previous_demand = demand || held_damper_open;
        }

        if (demand) {
            start_machine = !bus.manual_previous_demand;
            bus.manual_shutdown_pending = false;
        } else if (bus.manual_previous_demand &&
                   !bus.manual_shutdown_pending) {
            bus.manual_shutdown_pending = true;
            bus.manual_shutdown_zone = 0;
            for (size_t i = 0; i < climate_zone_count(); i++) {
                climate_zone_t *zone = climate_zone_at(i);
                if (zone != NULL && zone->damper == DAMPER_OPEN) {
                    bus.manual_shutdown_zone = i;
                    break;
                }
            }
            bus.manual_damper_close_tick =
                now + pdMS_TO_TICKS(LG_MANUAL_SHUTDOWN_DAMPER_DELAY_MS);
            start_shutdown = true;
        } else if (bus.manual_shutdown_pending &&
                   (int32_t)(now - bus.manual_damper_close_tick) >= 0) {
            bus.manual_shutdown_pending = false;
            close_last_damper = true;
        }
        bus.manual_previous_demand = demand;
        xSemaphoreGive(bus.lock);

        if (start_machine) {
            climate_set_last_damper_hold(true);
            esp_err_t err = lg_bus_set_power(true);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Manual damper opened: LG ON");
            } else {
                ESP_LOGW(TAG, "Manual LG ON command failed: %s", esp_err_to_name(err));
            }
        } else if (demand) {
            climate_set_last_damper_hold(true);
        } else if (start_shutdown) {
            climate_set_last_damper_hold(true);
            esp_err_t err = lg_bus_set_power(false);
            if (err == ESP_OK) {
                ESP_LOGI(TAG,
                         "Manual last damper: LG OFF, close in %u ms",
                         (unsigned)LG_MANUAL_SHUTDOWN_DAMPER_DELAY_MS);
            } else {
                xSemaphoreTake(bus.lock, portMAX_DELAY);
                bus.manual_shutdown_pending = false;
                /* Mantiene il fronte di chiusura attivo per ritentare. */
                bus.manual_previous_demand = true;
                xSemaphoreGive(bus.lock);
                ESP_LOGW(TAG, "Manual LG OFF command failed: %s", esp_err_to_name(err));
            }
        } else if (close_last_damper) {
            climate_set_last_damper_hold(false);
            ESP_LOGI(TAG, "Manual shutdown delay elapsed: closing last damper");
        }
        return;
    }

    climate_set_last_damper_hold(true);

    lg_bus_status_t status;
    if (lg_bus_get_status(&status) != ESP_OK ||
        !status.room_temperature_valid) {
        return;
    }

    /*
     * Lo spegnimento dal comando LG ha priorita assoluta sulle richieste
     * delle zone. Solo un comando Power esplicito puo riaccendere la macchina.
     */
    if (!status.power_on) {
        return;
    }

    int target;

    if (status.mode == LG_MODE_COOL) {
        if (demand) {
            target = 20;
        } else {
            /* Arrotonda verso l'alto per non lasciare richiesta di freddo. */
            target = (int)status.room_temperature;
            if ((float)target < status.room_temperature) {
                target++;
            }
        }
    } else if (status.mode == LG_MODE_HEAT) {
        if (demand) {
            target = 30;
        } else {
            /* Per il caldo l'intero inferiore neutralizza la richiesta. */
            target = (int)status.room_temperature;
        }
    } else {
        /* Dry, Fan e Auto restano sotto il controllo del comando originale. */
        return;
    }

    if (target < 18) {
        target = 18;
    } else if (target > 30) {
        target = 30;
    }

    if (status.set_temperature != (uint8_t)target) {
        esp_err_t err = lg_bus_set_temperature((uint8_t)target);
        if (err == ESP_OK) {
            ESP_LOGI(TAG,
                     "Climate setpoint: room=%.1f C demand=%s mode=%s -> %d C",
                     (double)status.room_temperature,
                     demand ? "YES" : "NO",
                     lg_bus_mode_text(status.mode),
                     target);
        } else {
            ESP_LOGW(TAG, "Climate setpoint command failed: %s", esp_err_to_name(err));
        }
    }

    /*
     * Ventola automatica:
     * - una serranda aperta  -> LOW;
     * - due serrande aperte  -> MEDIUM;
     * - tre serrande aperte  -> HIGH;
     * - oltre 2 C dal setpoint sale di un livello;
     * - entro 0,5 C dal setpoint scende a LOW per terminare dolcemente.
     *
     * La serranda lasciata aperta per il flusso minimo non costituisce una
     * richiesta: in assenza di domanda la ventola resta al minimo.
     */
    size_t open_count = 0;
    float greatest_error = 0.0f;
    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL) {
            continue;
        }
        if (zone->damper == DAMPER_OPEN) {
            open_count++;
        }
        if (zone->mode != ZONE_AUTO || !zone->demand) {
            continue;
        }

        float error = status.mode == LG_MODE_COOL
                          ? zone->temperature - zone->setpoint
                          : zone->setpoint - zone->temperature;
        if (error > greatest_error) {
            greatest_error = error;
        }
    }

    lg_fan_t requested_fan = LG_FAN_LOW;
    if (demand && greatest_error > 0.5f) {
        if (open_count >= 3) {
            requested_fan = LG_FAN_HIGH;
        } else if (open_count == 2) {
            requested_fan = LG_FAN_MEDIUM;
        }

        if (greatest_error > 2.0f && requested_fan < LG_FAN_POWER) {
            requested_fan = (lg_fan_t)((int)requested_fan + 1);
        }
    }

    if (status.fan != requested_fan) {
        esp_err_t err = lg_bus_set_fan(requested_fan);
        if (err == ESP_OK) {
            ESP_LOGI(TAG,
                     "Climate fan: dampers=%u max_error=%.1f C demand=%s -> %s",
                     (unsigned)open_count,
                     (double)greatest_error,
                     demand ? "YES" : "NO",
                     lg_bus_fan_text(requested_fan));
        } else {
            ESP_LOGW(TAG, "Climate fan command failed: %s", esp_err_to_name(err));
        }
    }
}

void lg_bus_set_climate_control_enabled(bool enabled)
{
    if (bus.lock != NULL) {
        xSemaphoreTake(bus.lock, portMAX_DELAY);
        bus.climate_control_enabled = enabled;
        bus.manual_demand_initialized = false;
        bus.manual_shutdown_pending = false;
        xSemaphoreGive(bus.lock);
    } else {
        bus.climate_control_enabled = enabled;
        bus.manual_demand_initialized = false;
        bus.manual_shutdown_pending = false;
    }
    climate_set_last_damper_hold(true);
    ESP_LOGI(TAG, "Climate control -> %s", enabled ? "AUTO ZONE" : "MANUALE LG");
}

bool lg_bus_climate_control_enabled(void)
{
    bool enabled;
    if (bus.lock != NULL) {
        xSemaphoreTake(bus.lock, portMAX_DELAY);
        enabled = bus.climate_control_enabled;
        xSemaphoreGive(bus.lock);
    } else {
        enabled = bus.climate_control_enabled;
    }
    return enabled;
}

bool lg_bus_get_manual_shutdown_countdown(size_t *zone_index,
                                          uint32_t *remaining_ms,
                                          uint32_t *total_ms)
{
    if (!bus.initialized || bus.lock == NULL) {
        return false;
    }

    TickType_t now = xTaskGetTickCount();
    TickType_t close_tick;
    bool pending;
    size_t zone;

    xSemaphoreTake(bus.lock, portMAX_DELAY);
    pending = bus.manual_shutdown_pending;
    close_tick = bus.manual_damper_close_tick;
    zone = bus.manual_shutdown_zone;
    xSemaphoreGive(bus.lock);

    if (!pending) {
        return false;
    }

    TickType_t remaining_ticks =
        (int32_t)(close_tick - now) > 0 ? close_tick - now : 0;
    if (zone_index != NULL) {
        *zone_index = zone;
    }
    if (remaining_ms != NULL) {
        *remaining_ms = (uint32_t)(remaining_ticks * portTICK_PERIOD_MS);
    }
    if (total_ms != NULL) {
        *total_ms = LG_MANUAL_SHUTDOWN_DAMPER_DELAY_MS;
    }
    return true;
}

bool lg_bus_temperature_allowed(lg_mode_t mode)
{
    return mode != LG_MODE_DRY && mode != LG_MODE_FAN;
}

const char *lg_bus_mode_text(lg_mode_t mode)
{
    switch (mode) {
    case LG_MODE_DRY:
        return "Deumidifica";
    case LG_MODE_FAN:
        return "Ventola";
    case LG_MODE_AUTO:
        return "Auto";
    case LG_MODE_HEAT:
        return "Inverno";
    case LG_MODE_COOL:
    default:
        return "Estate";
    }
}

const char *lg_bus_fan_text(lg_fan_t fan)
{
    switch (fan) {
    case LG_FAN_LOW:
        return "Bassa";
    case LG_FAN_MEDIUM:
        return "Media";
    case LG_FAN_HIGH:
        return "Alta";
    case LG_FAN_POWER:
        return "Power";
    case LG_FAN_AUTO:
    default:
        return "Auto";
    }
}
