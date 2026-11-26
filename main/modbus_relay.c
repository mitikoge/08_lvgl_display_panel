#include "modbus_relay.h"

#include <stdint.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_ldo_regulator.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "climate.h"
#include "sonoff_zigbee.h"

static const char *TAG = "modbus_relay";

/*
 * Parametri della scheda rele RS485 Modbus RTU.
 *
 * La scheda Waveshare risponde all'indirizzo 1, baud 9600.
 * Ogni rele viene comandato come una "coil" Modbus con funzione 0x05.
 */
#define MODBUS_RELAY_UART_PORT UART_NUM_1
#define MODBUS_RELAY_TX_GPIO 27
#define MODBUS_RELAY_RX_GPIO 26
#define MODBUS_RELAY_BAUDRATE 9600
#define MODBUS_RELAY_SLAVE_ADDR 1
#define MODBUS_RELAY_FIRST_COIL 0
#define MODBUS_RELAY_RESPONSE_TIMEOUT_MS 120
#define MODBUS_RELAY_RETRY_COUNT 1
#define MODBUS_RELAY_DIRECTION_DEAD_TIME_MS 400
#define MODBUS_RELAY_KEEPALIVE_MS 10000
#define MODBUS_RELAY_TIMED_DURATION_100MS 50
#define MODBUS_RELAY_DAMPER_RUN_TIME_MS 10000

typedef struct {
    const char *name;
    // Stato desiderato secondo la logica clima.
    bool active;
    // Ultimo stato confermato dalla scheda rele.
    bool last_sent;
    // true dopo il primo comando confermato.
    bool sent_once;
} relay_output_t;

/*
 * Mappa fisica rele:
 * R1/R2 = Serranda 1 apri/chiudi
 * R3/R4 = Serranda 2 apri/chiudi
 * R5/R6 = Serranda 3 apri/chiudi
 * R7 = consenso macchina a soffitto
 * R8 = libero
 */
static relay_output_t relays[MODBUS_RELAY_COUNT] = {
    {.name = "R1 Serranda 1 APRI"},
    {.name = "R2 Serranda 1 CHIUDI"},
    {.name = "R3 Serranda 2 APRI"},
    {.name = "R4 Serranda 2 CHIUDI"},
    {.name = "R5 Serranda 3 APRI"},
    {.name = "R6 Serranda 3 CHIUDI"},
    {.name = "R7 Macchina"},
    {.name = "R8 Libero"},
};

typedef struct {
    bool initialized;
    damper_state_t last_state;
    TickType_t pulse_until;
} damper_drive_t;

static damper_drive_t damper_drives[3];
static bool rs485_ready;
static bool relay_communication_lost;
static esp_ldo_channel_handle_t rs485_ldo;
static uint8_t rx_buffer[32];
static TickType_t last_keepalive_tick;

static bool modbus_relay_zone_damper(size_t zone_index, size_t *damper_index)
{
    sonoff_zigbee_zone_config_t config;
    esp_err_t err = sonoff_zigbee_get_zone_config(zone_index, &config);
    if (err == ESP_OK && config.damper_index < 3) {
        *damper_index = config.damper_index;
        return true;
    }
    if (err != ESP_OK && zone_index < 3) {
        *damper_index = zone_index;
        return true;
    }
    return false;
}

static void modbus_relay_note_communication_failed(void)
{
    if (!relay_communication_lost) {
        relay_communication_lost = true;
        ESP_LOGW(TAG, "RS485 relay communication lost");
    }
}

static void modbus_relay_note_communication_restored(void)
{
    if (!relay_communication_lost) {
        return;
    }

    relay_communication_lost = false;

    /* Ripete la posizione desiderata dopo un possibile riavvio dei rele. */
    for (size_t i = 0; i < sizeof(damper_drives) / sizeof(damper_drives[0]); i++) {
        damper_drives[i].initialized = false;
    }
    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        relays[i].sent_once = false;
    }

    ESP_LOGI(TAG, "RS485 restored: damper resync scheduled");
}

static uint16_t modbus_crc16(const uint8_t *data, size_t len)
{
    // CRC16 Modbus: la scheda rifiuta i frame con CRC errato.
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x0001) != 0) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }

    return crc;
}

static void modbus_append_crc(uint8_t *frame, size_t payload_len)
{
    uint16_t crc = modbus_crc16(frame, payload_len);
    frame[payload_len] = (uint8_t)(crc & 0xFF);
    frame[payload_len + 1] = (uint8_t)(crc >> 8);
}

static bool modbus_relay_enable_power(void)
{
    // Abilita VO4 a 3.3 V: alimenta la parte RS485 del display.
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = 4,
        .voltage_mv = 3300,
    };

    esp_err_t err = esp_ldo_acquire_channel(&ldo_cfg, &rs485_ldo);
    if (err == ESP_ERR_INVALID_STATE) {
        return true;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LDO VO4 enable failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "LDO VO4 set to 3300mV for RS485");
    return true;
}

static bool modbus_relay_uart_init(void)
{
    // Inizializza UART1 sui pin collegati al transceiver RS485.
    if (!modbus_relay_enable_power()) {
        return false;
    }

    uart_config_t uart_config = {
        .baud_rate = MODBUS_RELAY_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(MODBUS_RELAY_UART_PORT, 256, 256, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "UART install failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_param_config(MODBUS_RELAY_UART_PORT, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART config failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_set_pin(MODBUS_RELAY_UART_PORT,
                       MODBUS_RELAY_TX_GPIO,
                       MODBUS_RELAY_RX_GPIO,
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "UART pin config failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "RS485 UART ready: port=%d tx=%d rx=%d baud=%d addr=%d",
             MODBUS_RELAY_UART_PORT,
             MODBUS_RELAY_TX_GPIO,
             MODBUS_RELAY_RX_GPIO,
             MODBUS_RELAY_BAUDRATE,
             MODBUS_RELAY_SLAVE_ADDR);
    return true;
}

static int modbus_exchange(const uint8_t *request, size_t request_len, uint8_t *response, size_t response_size)
{
    /*
     * Scambio Modbus base:
     * - pulisce eventuali byte vecchi
     * - invia il frame
     * - aspetta la risposta della scheda rele
     */
    uart_flush_input(MODBUS_RELAY_UART_PORT);
    int written = uart_write_bytes(MODBUS_RELAY_UART_PORT, (const char *)request, request_len);
    uart_wait_tx_done(MODBUS_RELAY_UART_PORT, pdMS_TO_TICKS(100));

    if (written != request_len) {
        ESP_LOGW(TAG, "RS485 write failed (%d/%u)", written, (unsigned)request_len);
        return 0;
    }

    return uart_read_bytes(MODBUS_RELAY_UART_PORT,
                           response,
                           response_size,
                           pdMS_TO_TICKS(MODBUS_RELAY_RESPONSE_TIMEOUT_MS));
}

static bool modbus_relay_send_coil(size_t index, bool active)
{
    /*
     * Comando singolo rele.
     *
     * Funzione Modbus 0x05:
     * - value 0xFF00 = rele ON
     * - value 0x0000 = rele OFF
     */
    if (!rs485_ready || index >= MODBUS_RELAY_COUNT) {
        return false;
    }

    uint16_t coil = MODBUS_RELAY_FIRST_COIL + index;
    uint16_t value = active ? 0xFF00 : 0x0000;
    uint8_t frame[8] = {
        MODBUS_RELAY_SLAVE_ADDR,
        0x05,
        (uint8_t)(coil >> 8),
        (uint8_t)(coil & 0xFF),
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF),
        0,
        0,
    };
    modbus_append_crc(frame, 6);

    for (int attempt = 0; attempt <= MODBUS_RELAY_RETRY_COUNT; attempt++) {
        int len = modbus_exchange(frame, sizeof(frame), rx_buffer, sizeof(frame));
        if (len == sizeof(frame) && memcmp(rx_buffer, frame, sizeof(frame)) == 0) {
            modbus_relay_note_communication_restored();
            ESP_LOGI(TAG, "Relay %u -> %s OK", (unsigned)(index + 1), active ? "ON" : "OFF");
            return true;
        }

        ESP_LOGW(TAG, "Relay %u no/invalid reply len=%d attempt=%d",
                 (unsigned)(index + 1), len, attempt + 1);
    }

    modbus_relay_note_communication_failed();
    return false;
}

static bool modbus_relay_uses_timed_output(size_t index)
{
    /*
     * Uscita fail-safe.
     *
     * R7 non viene piu usato: il consenso passa dal setpoint sul bus LG.
     * La gestione temporizzata rimane disponibile nel caso venga riattivato:
     * resta attivo per 5 secondi e il firmware rinnova il comando ogni ciclo.
     *
     * Se ESP/display/RS485 si bloccano, il consenso macchina cade da solo
     * allo scadere del timer interno della scheda rele.
     *
     * Le serrande R1-R6 restano con comando classico perche hanno finecorsa
     * integrato e non sono il punto critico di sicurezza dell'impianto.
     */
    return index == 6;
}

static bool modbus_relay_send_timed_coil(size_t index)
{
    /*
     * Comando Waveshare "Open relay in current time".
     *
     * Frame:
     * - byte 0: indirizzo scheda
     * - byte 1: funzione 0x05
     * - byte 2: comando speciale 0x02 = attiva temporizzato
     * - byte 3: numero rele
     * - byte 4/5: durata in passi da 100 ms
     *
     * Con 50 passi il rele resta ON per 5 secondi.
     */
    if (!rs485_ready || index >= MODBUS_RELAY_COUNT) {
        return false;
    }

    uint16_t duration = MODBUS_RELAY_TIMED_DURATION_100MS;
    uint8_t frame[8] = {
        MODBUS_RELAY_SLAVE_ADDR,
        0x05,
        0x02,
        (uint8_t)index,
        (uint8_t)(duration >> 8),
        (uint8_t)(duration & 0xFF),
        0,
        0,
    };
    modbus_append_crc(frame, 6);

    for (int attempt = 0; attempt <= MODBUS_RELAY_RETRY_COUNT; attempt++) {
        int len = modbus_exchange(frame, sizeof(frame), rx_buffer, sizeof(frame));
        if (len == sizeof(frame) && memcmp(rx_buffer, frame, sizeof(frame)) == 0) {
            modbus_relay_note_communication_restored();
            ESP_LOGI(TAG,
                     "Relay %u -> timed ON %u ms OK",
                     (unsigned)(index + 1),
                     (unsigned)(MODBUS_RELAY_TIMED_DURATION_100MS * 100));
            return true;
        }

        ESP_LOGW(TAG,
                 "Relay %u timed no/invalid reply len=%d attempt=%d",
                 (unsigned)(index + 1),
                 len,
                 attempt + 1);
    }

    modbus_relay_note_communication_failed();
    return false;
}

static bool modbus_relay_read_all_states(uint8_t *states)
{
    /*
     * Lettura stato rele.
     *
     * Oltre a dirci lo stato reale della scheda, questa richiesta funziona
     * anche come "sono vivo" per il watchdog interno della scheda rele,
     * se quel watchdog e stato configurato sul modulo.
     */
    if (!rs485_ready || states == NULL) {
        return false;
    }

    uint8_t frame[8] = {
        MODBUS_RELAY_SLAVE_ADDR,
        0x01,
        0x00,
        0x00,
        0x00,
        MODBUS_RELAY_COUNT,
        0,
        0,
    };
    modbus_append_crc(frame, 6);

    int len = modbus_exchange(frame, sizeof(frame), rx_buffer, 6);
    if (len != 6) {
        modbus_relay_note_communication_failed();
        ESP_LOGW(TAG, "Relay keepalive failed len=%d", len);
        return false;
    }

    uint16_t expected_crc = modbus_crc16(rx_buffer, 4);
    uint16_t actual_crc = (uint16_t)rx_buffer[4] | ((uint16_t)rx_buffer[5] << 8);
    if (expected_crc != actual_crc || rx_buffer[0] != MODBUS_RELAY_SLAVE_ADDR || rx_buffer[1] != 0x01 || rx_buffer[2] != 0x01) {
        modbus_relay_note_communication_failed();
        ESP_LOGW(TAG, "Relay keepalive invalid reply");
        return false;
    }

    modbus_relay_note_communication_restored();
    *states = rx_buffer[3];
    return true;
}

static void modbus_relay_keepalive(void)
{
    /*
     * Interrogazione periodica della scheda.
     *
     * Il ciclo principale passa di qui ogni 2 secondi, ma la richiesta RS485
     * viene inviata solo ogni 10 secondi. In questo modo il bus resta leggero
     * e la scheda riceve comunque una comunicazione regolare.
     */
    TickType_t now = xTaskGetTickCount();
    if (last_keepalive_tick != 0 &&
        now - last_keepalive_tick < pdMS_TO_TICKS(MODBUS_RELAY_KEEPALIVE_MS)) {
        return;
    }

    last_keepalive_tick = now;

    uint8_t states = 0;
    if (!modbus_relay_read_all_states(&states)) {
        return;
    }

    ESP_LOGI(TAG, "Relay keepalive OK states=0x%02X", states);

    /*
     * Se qualcuno ha cambiato i rele fuori dal nostro codice, o se la scheda
     * li ha spenti per watchdog, aggiorniamo la memoria locale. Al giro
     * successivo la normale sincronizzazione rimandera i comandi necessari.
     */
    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        bool real_state = (states & (1U << i)) != 0;
        relays[i].last_sent = real_state;
        relays[i].sent_once = true;
    }
}

static void modbus_relay_sync_one(size_t index, bool active)
{
    // Invia un rele solo se lo stato desiderato e diverso dall'ultimo confermato.
    if (index >= MODBUS_RELAY_COUNT) {
        return;
    }

    if (active && modbus_relay_uses_timed_output(index)) {
        bool ok = modbus_relay_send_timed_coil(index);
        if (ok) {
            relays[index].last_sent = true;
            relays[index].sent_once = true;
        } else {
            ESP_LOGW(TAG, "Relay %u timed command failed, will retry", (unsigned)(index + 1));
        }
        return;
    }

    if (relays[index].sent_once && relays[index].last_sent == active) {
        return;
    }

    bool ok = modbus_relay_send_coil(index, active);
    if (ok) {
        relays[index].last_sent = active;
        relays[index].sent_once = true;
    } else {
        ESP_LOGW(TAG, "Relay %u command failed, will retry", (unsigned)(index + 1));
    }
}

static void modbus_relay_sync_direction_pair(size_t open_index, size_t close_index)
{
    /*
     * Protezione motore serranda.
     *
     * APRI e CHIUDI non devono mai stare attivi insieme.
     * Quando si cambia direzione, prima spegne il rele opposto,
     * aspetta 400 ms, poi accende quello nuovo.
     */
    bool want_open = relays[open_index].active;
    bool want_close = relays[close_index].active;

    if (want_open && want_close) {
        ESP_LOGW(TAG, "Invalid relay pair request %u/%u: forcing both OFF",
                 (unsigned)(open_index + 1), (unsigned)(close_index + 1));
        want_open = false;
        want_close = false;
    }

    if (want_open && relays[close_index].last_sent) {
        modbus_relay_sync_one(close_index, false);
        vTaskDelay(pdMS_TO_TICKS(MODBUS_RELAY_DIRECTION_DEAD_TIME_MS));
    } else if (want_close && relays[open_index].last_sent) {
        modbus_relay_sync_one(open_index, false);
        vTaskDelay(pdMS_TO_TICKS(MODBUS_RELAY_DIRECTION_DEAD_TIME_MS));
    }

    modbus_relay_sync_one(open_index, want_open);
    modbus_relay_sync_one(close_index, want_close);
}

static void modbus_relay_sync_outputs(void)
{
    // Sincronizza prima le tre coppie apri/chiudi, poi i rele singoli.
    for (size_t zone_index = 0; zone_index < 3; zone_index++) {
        modbus_relay_sync_direction_pair(zone_index * 2, zone_index * 2 + 1);
    }

    for (size_t i = 6; i < MODBUS_RELAY_COUNT; i++) {
        modbus_relay_sync_one(i, relays[i].active);
    }
}

static void modbus_relay_prepare_damper_outputs(void)
{
    /*
     * Comando motori serranda a tempo.
     *
     * La logica clima conserva lo stato desiderato della serranda:
     * aperta oppure chiusa. Il motore pero non deve restare alimentato
     * per sempre; ha bisogno solo del tempo fisico per arrivare a finecorsa.
     *
     * Quando una stanza cambia stato, accendiamo APRI o CHIUDI per 7 secondi.
     * Scaduto il tempo, spegniamo entrambi i rele di quella serranda.
     *
     * Per cambiare il tempo basta modificare MODBUS_RELAY_DAMPER_RUN_TIME_MS.
     */
    TickType_t now = xTaskGetTickCount();

    for (size_t zone_index = 0; zone_index < climate_zone_count() && zone_index < 3; zone_index++) {
        climate_zone_t *zone = climate_zone_at(zone_index);
        if (zone == NULL) {
            continue;
        }

        size_t damper_index;
        if (!modbus_relay_zone_damper(zone_index, &damper_index)) {
            continue;
        }
        damper_drive_t *drive = &damper_drives[damper_index];
        if (!drive->initialized || drive->last_state != zone->damper) {
            drive->initialized = true;
            drive->last_state = zone->damper;
            drive->pulse_until = now + pdMS_TO_TICKS(MODBUS_RELAY_DAMPER_RUN_TIME_MS);
            ESP_LOGI(TAG,
                     "%s damper %s pulse %u ms",
                     zone->name,
                     zone->damper == DAMPER_OPEN ? "OPEN" : "CLOSE",
                     (unsigned)MODBUS_RELAY_DAMPER_RUN_TIME_MS);
        }

        bool pulse_active = now < drive->pulse_until;
        size_t open_relay = damper_index * 2;
        size_t close_relay = open_relay + 1;

        relays[open_relay].active = pulse_active && zone->damper == DAMPER_OPEN;
        relays[close_relay].active = pulse_active && zone->damper == DAMPER_CLOSED;
    }
}

void modbus_relay_init(void)
{
    rs485_ready = modbus_relay_uart_init();
    modbus_relay_update_from_climate();
    ESP_LOGI(TAG, "Modbus relay module ready%s", rs485_ready ? "" : " without RS485 hardware");
}

void modbus_relay_update_from_climate(void)
{
    /*
     * Traduce lo stato clima in uscite rele.
     *
     * La logica clima decide solo "serranda aperta/chiusa" e
     * "macchina richiesta". Questo modulo trasforma quelle decisioni
     * nei rele fisici della scheda RS485.
     */
    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        relays[i].active = false;
    }

    modbus_relay_prepare_damper_outputs();

    /* R7 disabilitato: la macchina viene regolata tramite il bus LG. */
    relays[6].active = false;

    modbus_relay_sync_outputs();
    modbus_relay_keepalive();
}

bool modbus_relay_get_state(size_t index)
{
    if (index >= MODBUS_RELAY_COUNT) {
        return false;
    }

    return relays[index].active;
}

bool modbus_relay_damper_transition_pending(size_t zone_index)
{
    if (zone_index >= climate_zone_count()) {
        return false;
    }

    climate_zone_t *zone = climate_zone_at(zone_index);
    size_t damper_index;
    if (zone == NULL || !modbus_relay_zone_damper(zone_index, &damper_index)) {
        return false;
    }
    damper_drive_t *drive = &damper_drives[damper_index];
    return drive->initialized && drive->last_state != zone->damper;
}

const char *modbus_relay_get_name(size_t index)
{
    if (index >= MODBUS_RELAY_COUNT) {
        return "";
    }

    return relays[index].name;
}
